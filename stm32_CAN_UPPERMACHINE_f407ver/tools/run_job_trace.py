"""通过F407调试串口执行完整Job，并记录慢步骤；不自动重试或清故障。"""
import argparse
import csv
import datetime as dt
import json
import math
from pathlib import Path
import re
import sys
import time
import struct

PROMPT = re.compile(r"(?:^|\n)> ?$")
TERMINAL = {"DONE", "FAULT", "CANCELLED"}
ACTIVE = {"Y_CLEAR", "HELLO", "DETECT", "Y_RETURN", "EXECUTING", "STOPPING"}
PID_PARAMETERS = {
    "profile": ("2107", "u32"), "microstep": ("2001", "u32"),
    "kp": ("2002", "f32"), "ki": ("2003", "f32"), "kd": ("2004", "f32"),
    "deadband_enter_deg": ("2007", "f32"), "deadband_exit_deg": ("2008", "f32"),
    "hold_velocity_threshold_dps": ("200e", "f32"), "settle_time_s": ("200b", "f32"),
    "stiction_dps": ("200a", "f32"), "comp_max_error_deg": ("200d", "f32"),
    "step_count_start": ("2104", "u32"),
}
INTERNAL_FIELDS = ("vel_cmd_dps", "vel_ref_dps", "step_count", "settle_acc_ms", "pid_diag_age_ms")
EXPECTED_PITCH_MM = {"X": 8.0, "Y": 8.0, "Z": 2.0}


def axis_pitches(reply):
    m = re.search(r"pitch mm/rev X=([\d.]+) Y=([\d.]+) Z=([\d.]+)", reply)
    return dict(zip(("X", "Y", "Z"), map(float, m.groups()))) if m else None


class CommandRejected(RuntimeError):
    pass


def fields(text):
    return dict(re.findall(r"\b([A-Za-z][A-Za-z0-9_]*)=([^\s]+)", text))


def status_line(reply, prefix):
    for line in reply.splitlines():
        line = re.sub(r"^>\s*", "", line.strip())
        if line.startswith(prefix):
            return fields(line)
    raise RuntimeError(f"缺少{prefix}状态行：{reply!r}")


def target_mdeg(reply, node=None):
    pattern = r"\(i32=(-?\d+)\)" if node is None else rf"SDO {node} 0x2100\.0 OK [^\r\n]*\(i32=(-?\d+)\)"
    m = re.search(pattern, reply, re.I)
    return int(m[1]) if m else None


def sdo_value(reply, node, index, kind="u32"):
    match = re.search(rf"SDO {node} 0x{int(index, 16):04X}\.0 OK (0x[0-9A-F]+|\d+)\b", reply, re.I)
    if not match:
        return None
    bits = int(match[1], 0) if match[1].lower().startswith("0x") else int(match[1], 10)
    if kind == "f32":
        value = struct.unpack("<f", struct.pack("<I", bits))[0]
        return value if math.isfinite(value) else None
    return bits


def capture_pid_config(link, trace):
    """仅在启动前读取；活动任务中不发SDO，也不修改参数。"""
    configs = {}
    for node in range(1, 6):
        params = {}
        for name, (index, kind) in PID_PARAMETERS.items():
            try:
                params[name] = sdo_value(link.text(f"rd {node} {index}", sdo=True), node, index, kind)
            except CommandRejected as exc:
                params[name] = None
                trace.emit("pid_parameter_unavailable", node=node, name=name, error=str(exc))
            # 超时不能当不支持：此时串口可能已失步，须中止，不自动重发。
        configs[node] = params
        trace.emit("pid_config", node=node, params=params)
    trace.pid_config = configs
    trace.analyzer.pid_config = configs
    (trace.root / "pid_config.json").write_text(json.dumps(configs, ensure_ascii=False, indent=2), encoding="utf-8")


def capture_step_end(link, trace):
    for node, cfg in trace.pid_config.items():
        if cfg.get("step_count_start") is None:
            continue
        value = sdo_value(link.text(f"rd {node} 2104", sdo=True), node, "2104")
        delta = None if value is None else (value - cfg["step_count_start"] + 2**31) % 2**32 - 2**31
        trace.emit("step_counter_window", node=node, start=cfg["step_count_start"], end=value,
                   reported_delta=delta, note="仅整轮起止读回，不是卡顿期间的脉冲记录")
        trace.step_windows[node] = dict(start=cfg["step_count_start"], end=value, reported_delta=delta)


def phase_key(job, pick):
    if job.get("job") == "EXECUTING":
        return f"EXECUTING/row={pick.get('row', '?')}/{pick.get('step', '?')}"
    return job.get("job", "UNKNOWN")


DIAGNOSTIC_COLUMNS = ["host_s", "phase", "classification", "waiting_nodes", "axis_state",
                      "observed_s", "warning", "remaining_hint_s", "coherent", "evidence"]


def required_nodes(phase):
    if phase in {"Y_CLEAR", "Y_RETURN"}:
        return [3]
    step = phase.rsplit("/", 1)[-1]
    if step.startswith("Z_"):
        return [4]
    if step in {"R_HOME", "R_UNWIND"}:
        return [5]
    if step == "XY_GRAB":
        return [1, 2, 3]
    if step in {"XYR_PLACE", "XY_HOME"}:
        return [1, 2, 3, 5]
    return []


class WaitAnalyzer:
    """仅作诊断；不发命令、不替代固件到位条件。"""
    def __init__(self, dwell=5.0):
        self.dwell = dwell
        self.key, self.since, self.warned = None, 0.0, False
        self.previous = {}
        self.pid_config = {}
        self.near_degrees = {1: 2.0, 2: 2.0, 3: 0.5, 4: 2.0, 5: 0.4}

    def configure_mechanics(self, pitches):
        if not pitches or any(not math.isfinite(pitches.get(a, 0)) or pitches.get(a, 0) <= 0 for a in ("X", "Y", "Z")):
            return
        self.near_degrees.update({1: (2/45)*360/pitches['X'], 2: (2/45)*360/pitches['X'],
                                  3: (1/90)*360/pitches['Y'], 4: (1/90)*360/pitches['Z']})

    def update(self, now, phase, samples, axis_state="UNKNOWN", coherent=True, axis_detail=None):
        evidence, waiting, traveling, uncertain = [], [], [], []
        kind, remaining = "WAIT_CONTROL", []
        needed = required_nodes(phase)
        for node in needed:
            s = samples.get(node)
            if not s:
                uncertain.append(node)
                evidence.append(dict(node=node, reason="missing_sample"))
                continue
            error = s.get("error_deg")
            target = s.get("target_mdeg")
            n = s["fields"]
            velocity = abs(float(n.get("vel", "0")) / 10)
            age = int(n.get("fb_age", "999999ms").removesuffix("ms"))
            item = dict(node=node, error_deg=error, vel_deg_s=velocity, pstate=n.get("pstate"),
                        fault=n.get("fault"), feedback_age_ms=age, target_source=s.get("target_source"))
            evidence.append(item)
            cfg = self.pid_config.get(node, {})
            item["pid_config"] = cfg
            item["internal_telemetry"] = {key: n.get(key) for key in INTERNAL_FIELDS}
            item["cause_hints"] = []
            if axis_detail and node <= 4:
                bit = {1: 1, 2: 1, 3: 2, 4: 4}[node]
                mask, started = axis_detail.get("mask"), axis_detail.get("started")
                if mask is not None and started is not None and int(mask) & bit and not int(started) & bit:
                    item["host_axis_not_started"] = True
                    item["cause_hints"].append("HOST_AXIS_NOT_STARTED")
            if n.get("fault") not in {"0x0000", "0", None}:
                item["reason"] = "node_fault"
                waiting.append(node)
                continue
            if age > 100 or n.get("nmt", "OP") != "OP":
                item["reason"] = "feedback_or_nmt"
                uncertain.append(node)
                continue
            if error is None or target is None:
                item["reason"] = "unknown_target"
                uncertain.append(node)
                continue
            band = cfg.get("deadband_enter_deg")
            hold_v = cfg.get("hold_velocity_threshold_dps")
            kp = cfg.get("kp")
            if band is not None:
                item["within_pid_enter_band"] = abs(error) < band
                if abs(error) >= band:
                    item["cause_hints"].append("OUTSIDE_PID_ENTER_BAND")
            if kp is not None:
                item["p_only_velocity_hint_dps"] = kp * error
                if band is not None and abs(error) < band and hold_v is not None and abs(kp * error) >= hold_v:
                    item["cause_hints"].append("P_ONLY_SPEED_MAY_BLOCK_HOLD_NOT_MEASURED")
            # 未来固件提供带单位和年龄的内部量时自动记录；当前固件留空，不用P项冒充vel_ref。
            if n.get("pid_diag_age_ms") is not None and float(n["pid_diag_age_ms"]) <= 100:
                if n.get("vel_ref_dps") is not None and hold_v is not None and abs(float(n["vel_ref_dps"])) >= hold_v:
                    item["cause_hints"].append("MEASURED_REF_SPEED_ABOVE_HOLD_THRESHOLD")
            old = self.previous.get((phase, node))
            progressing = old is not None and old[0] == target and abs(old[1]) - abs(error) > 0.1
            self.previous[(phase, node)] = (target, error)
            # 按毫米要求与日志导程换算诊断阈值，旧Y=2日志回放仍采用2度。
            tolerance = self.near_degrees[node]
            if abs(error) > tolerance:
                if velocity > 2 or progressing:
                    item["reason"] = "traveling"
                    traveling.append(node)
                    if velocity > 2:
                        remaining.append(abs(error) / velocity)
                else:
                    item["reason"] = "far_without_observed_progress"
                    waiting.append(node)
            elif velocity > 2:
                item["reason"] = "near_but_moving"
                traveling.append(node)
            elif n.get("pstate") != "HOLDING":
                item["reason"] = "near_waiting_holding"
                waiting.append(node)
            else:
                item["reason"] = "holding"
        reasons = {e.get("reason") for e in evidence}
        if not coherent:
            kind = "PHASE_CHANGED"
        elif "node_fault" in reasons:
            kind = "NODE_FAULT"
        elif traveling:
            kind = "TRAVEL"  # 其他轴还在正常行进时，不把已到位轴等待算作卡住。
        elif uncertain:
            kind = "INSUFFICIENT_DATA"
        elif any(e.get("host_axis_not_started") for e in evidence):
            kind = "WAIT_START"
        elif "far_without_observed_progress" in reasons:
            kind = "NO_PROGRESS"
        elif "near_waiting_holding" in reasons:
            kind = "WAIT_HOLD"
        elif needed:
            kind = "WAIT_OTHER_GUARD"  # 全部已保持仍未推进：不能据此猜测ACK等内部原因。
        elif phase in {"HELLO", "DETECT"}:
            kind = "WAIT_VISION"
        targets = tuple((node, samples.get(node, {}).get("target_mdeg")) for node in needed)
        key = (phase, kind, tuple(waiting), targets)
        if key != self.key:
            self.key, self.since, self.warned = key, now, False
        duration = max(0.0, now - self.since)
        warnable = kind in {"WAIT_HOLD", "WAIT_START", "NO_PROGRESS", "WAIT_OTHER_GUARD", "INSUFFICIENT_DATA", "NODE_FAULT"}
        warning = coherent and warnable and not self.warned and duration >= self.dwell
        if warning:
            self.warned = True
        return dict(host_s=now, phase=phase, classification=kind, waiting_nodes=waiting,
                    axis_state=axis_state, observed_s=duration, warning=warning,
                    remaining_hint_s=max(remaining) if remaining else None,
                    coherent=coherent, evidence=evidence)


def diagnostic_row(result):
    return {**result, "waiting_nodes": ",".join(map(str, result["waiting_nodes"])),
            "evidence": json.dumps(result["evidence"], ensure_ascii=False)}


def replay(root, output=None, dwell=5.0):
    """回放既有events.jsonl；不导入pyserial，不改变原日志。"""
    root = Path(root)
    output = Path(output) if output else root / ("analysis_" + dt.datetime.now().strftime("%Y%m%d_%H%M%S_%f"))
    output.mkdir(parents=True, exist_ok=False)
    events = [json.loads(line) for line in (root / "events.jsonl").read_text(encoding="utf-8").splitlines()]
    analyzer, results = WaitAnalyzer(dwell), []
    phase, current, snapshot_axis, snapshot_axis_detail = "UNKNOWN", None, "UNKNOWN", None
    # 用前后相邻的快速状态确认快照没有跨步骤；旧脚本未采到完整边界时保守放弃分类。
    next_status = {}
    following = None
    for i in range(len(events) - 1, -1, -1):
        next_status[i] = following
        if events[i]["kind"] == "status":
            following = phase_key(events[i]["job"], events[i]["pick"])
    for i, e in enumerate(events):
        if e["kind"] == "pid_config":
            analyzer.pid_config[int(e["node"])] = e["params"]
        elif e["kind"] == "status":
            phase = phase_key(e["job"], e["pick"])
        elif e["kind"] == "snapshot":
            current = dict(phase=phase, samples={}, reason=e["reason"])
            snapshot_axis = "UNKNOWN"
            snapshot_axis_detail = None
        elif e["kind"] == "reply" and e.get("command") == "axis status" and current:
            analyzer.configure_mechanics(axis_pitches(e['text']))
            snapshot_axis_detail = status_line(e["text"], "axis req=")
            snapshot_axis = snapshot_axis_detail.get("state", "UNKNOWN")
        elif e["kind"] == "node_sample" and current:
            current["samples"][int(e["node"])] = e
            if len(current["samples"]) == 5:
                if current["reason"].startswith("terminal") or current["phase"] not in ACTIVE and not current["phase"].startswith("EXECUTING/"):
                    current = None
                    continue
                stable = next_status[i] == current["phase"]
                result = analyzer.update(e["host_s"], current["phase"], current["samples"], snapshot_axis, stable, snapshot_axis_detail)
                results.append(result)
                current = None
    with (output / "diagnostics.csv").open("w", encoding="utf-8-sig", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=DIAGNOSTIC_COLUMNS)
        writer.writeheader()
        writer.writerows(diagnostic_row(r) for r in results)
    summary = dict(source=str(root.resolve()), dwell_seconds=dwell, snapshots=len(results),
                   warnings=[r for r in results if r["warning"]],
                   classification_counts={k: sum(r["classification"] == k for r in results) for k in sorted({r["classification"] for r in results})},
                   note="诊断为采样证据，不是根因证明；旧快照跨阶段时不计入持续等待。缺失的内部量无法补回，P项推算不等于实测参考速度。")
    (output / "analysis.json").write_text(json.dumps(summary, ensure_ascii=False, indent=2), encoding="utf-8")
    print(json.dumps(summary, ensure_ascii=False, indent=2))
    print(f"回放结果：{output.resolve()}")
    return summary


class Trace:
    def __init__(self, root, clock=time.monotonic):
        self.root, self.clock = Path(root), clock
        self.root.mkdir(parents=True, exist_ok=False)
        self.origin = clock()
        self.events = (self.root / "events.jsonl").open("w", encoding="utf-8", buffering=1)
        self.serial = (self.root / "serial.log").open("w", encoding="utf-8", buffering=1)
        self.current, self.phases, self.slow_steps = None, [], []
        self.node_file = (self.root / "nodes.csv").open("w", encoding="utf-8-sig", newline="")
        self.nodes = csv.DictWriter(self.node_file, fieldnames=[
            "host_s", "node", "pos_mdeg", "target_mdeg", "error_deg", "vel_deg_s",
            "pstate", "status", "fault", "reg", "lastemcy", "fb_age_ms", "hb_age_ms",
            "tpdo1", "sdo_err", "target_source", "target_host_s", "phase", "response_ms",
            *INTERNAL_FIELDS])
        self.nodes.writeheader()
        self.can_file = (self.root / "can.csv").open("w", encoding="utf-8-sig", newline="")
        self.can = csv.DictWriter(self.can_file, fieldnames=["host_s", "busoff", "tec", "rec", "epv", "rx", "tx",
            "txq_drop", "tx_busy", "tx_err", "txfail", "response_ms"])
        self.can.writeheader()
        self.analyzer = WaitAnalyzer()
        self.pid_config = {}
        self.mechanics = None
        self.step_windows = {}
        self.internal_available = set()
        self.diagnostics = []
        self.diagnostic_file = (self.root / "diagnostics.csv").open("w", encoding="utf-8-sig", newline="")
        self.diagnostic_writer = csv.DictWriter(self.diagnostic_file, fieldnames=DIAGNOSTIC_COLUMNS)
        self.diagnostic_writer.writeheader()

    def diagnose(self, phase, samples, axis_state, coherent, axis_detail=None):
        result = self.analyzer.update(self.clock() - self.origin, phase, samples, axis_state, coherent, axis_detail)
        self.diagnostics.append(result)
        self.diagnostic_writer.writerow(diagnostic_row(result))
        self.diagnostic_file.flush()
        self.emit("diagnostic", result=result)
        if result["warning"]:
            self.emit("slow_step", phase=phase, observed_s=result["observed_s"],
                      classification=result["classification"], waiting_nodes=result["waiting_nodes"])
            print(f"持续等待：{phase} {result['classification']} nodes={result['waiting_nodes']} "
                  f"已观测{result['observed_s']:.1f}s；axis={axis_state}", flush=True)

    def emit(self, kind, **data):
        item = dict(kind=kind, host_s=round(self.clock() - self.origin, 6),
                    wall=dt.datetime.now().astimezone().isoformat(), **data)
        self.events.write(json.dumps(item, ensure_ascii=False) + "\n")
        if kind == "slow_step":
            self.slow_steps.append(item)

    def observe(self, job, pick):
        now, key = self.clock() - self.origin, phase_key(job, pick)
        changed = not self.current or self.current["phase"] != key
        if changed:
            if self.current:
                self.current.update(end_s=now, duration_s=now - self.current["start_s"], complete=True)
                self.phases.append(self.current)
            self.current = dict(phase=key, start_s=now, first_job_elapsed=job.get("elapsed"),
                                last_job_elapsed=job.get("elapsed"))
            self.emit("phase", phase=key)
            print(f"[{now:8.2f}s] {key}", flush=True)
        self.current["last_job_elapsed"] = job.get("elapsed")
        self.emit("status", job=job, pick=pick)
        return changed, now - self.current["start_s"]

    def finish(self, outcome, error=None):
        now = self.clock() - self.origin
        if self.current:
            self.current.update(end_s=now, duration_s=now - self.current["start_s"], complete=False)
            self.phases.append(self.current)
            self.current = None
        names = ["phase", "start_s", "end_s", "duration_s", "complete", "first_job_elapsed", "last_job_elapsed"]
        with (self.root / "steps.csv").open("w", encoding="utf-8-sig", newline="") as f:
            writer = csv.DictWriter(f, fieldnames=names)
            writer.writeheader()
            writer.writerows(self.phases)
        summary = dict(outcome=outcome, error=error, duration_s=now, phases=self.phases, slow_steps=self.slow_steps,
                       diagnostic_warnings=[r for r in self.diagnostics if r["warning"]],
                       pid_config=self.pid_config,
                       mechanics_pitch_mm=self.mechanics,
                       step_counter_windows=self.step_windows,
                       internal_fields_seen=sorted(self.internal_available),
                       internal_fields_missing=sorted(set(INTERNAL_FIELDS) - self.internal_available),
                       timing_note="串口轮询观测时间；短步骤可能漏采，节点/目标为顺序读回，非同一时刻。",
                       log_directory=str(self.root.resolve()))
        (self.root / "summary.json").write_text(json.dumps(summary, indent=2, ensure_ascii=False), encoding="utf-8")
        for f in (self.events, self.serial, self.node_file, self.can_file, self.diagnostic_file):
            f.close()


class Link:
    def __init__(self, port, trace, timeout=2.0, clock=time.monotonic):
        self.port, self.trace, self.timeout, self.clock = port, trace, timeout, clock

    def drain(self):
        # 只在首次启动清空旧提示符，全部字节仍写入原始日志。
        deadline = self.clock() + 0.3
        while self.clock() < deadline:
            raw = self.port.read(max(1, self.port.in_waiting))
            if raw:
                self.trace.serial.write(raw.decode("ascii", errors="replace"))
                self.trace.emit("initial_rx", hex=raw.hex())

    def command(self, cmd, sdo=False):
        start = self.clock()
        self.trace.emit("tx", command=cmd)
        self.trace.serial.write(f"\n>>> {cmd}\n")
        self.port.write((cmd + "\n").encode("ascii"))
        reply, expected = "", None
        if sdo:
            parts = cmd.split()
            expected = re.compile(rf"SDO {int(parts[1])} 0x{int(parts[2], 16):04X}\.0\b", re.I)
        while self.clock() - start < self.timeout:
            raw = self.port.read(max(1, self.port.in_waiting))
            if not raw:
                continue
            text = raw.decode("ascii", errors="replace")
            self.trace.serial.write(text)
            self.trace.emit("rx", command=cmd, hex=raw.hex())
            reply += text
            if "=== CAN UPPER MACHINE" in reply:
                raise RuntimeError("检测到主机启动横幅，可能发生复位；中止本轮")
            # rd先打印提示符，SDO回调稍后返回；等待匹配的SDO，不能提前发下一条。
            if PROMPT.search(reply) and (not expected or expected.search(reply) or "ERR" in reply):
                elapsed = round((self.clock() - start) * 1000, 3)
                self.trace.emit("reply", command=cmd, response_ms=elapsed, text=reply)
                if re.search(r"\bERR\b", reply):
                    raise CommandRejected(f"命令失败 {cmd}: {reply.strip()}")
                return reply, elapsed
        self.trace.emit("reply_timeout", command=cmd, text=reply)
        raise TimeoutError(f"串口响应超时：{cmd}；不自动重发")

    def text(self, cmd, **kwargs):
        return self.command(cmd, **kwargs)[0]


def snapshot(link, trace, reason, terminal=False):
    # 活动Job不允许rd；使用管理器/控制缓存并标记来源，终态才SDO读回。
    trace.emit("snapshot", reason=reason)
    axis_targets, axis_mask, axis_state, samples, axis_detail = {}, 0, "UNKNOWN", {}, None
    phase = trace.current["phase"] if trace.current else "PREFLIGHT"
    guard_before = None
    if trace.current and not terminal:
        j = status_line(link.text("job status"), "job=")
        p = status_line(link.text("pick status"), "pick state=")
        guard_before = (phase_key(j, p), j.get("session"), j.get("result_id"), p.get("job"))
    for cmd in ("init status", "axis status", "group status", "can", "vision status"):
        reply, latency = link.command(cmd)
        if cmd == "can":
            values = fields(reply)
            trace.can.writerow(dict(host_s=trace.clock() - trace.origin, response_ms=latency,
                **{k: values.get(k) for k in trace.can.fieldnames if k not in {"host_s", "response_ms"}}))
            trace.can_file.flush()
        if cmd == "axis status":
            af = status_line(reply, "axis req=")
            pitches = axis_pitches(reply)
            if pitches:
                trace.analyzer.configure_mechanics(pitches)
                if trace.mechanics != pitches:
                    trace.mechanics = pitches
                    trace.emit('mechanics', pitch_mm=pitches)
            axis_detail = af
            axis_state = af.get("state", "UNKNOWN")
            axis_mask = int(af.get("mask", "0"))
            axis_targets = {int(n): int(t) for n, t in re.findall(r"\bn(\d+) tgt=(-?\d+)", reply)}
    for node in range(1, 6):
        reply, latency = link.command(f"node {node}")
        n = fields(reply)
        trace.internal_available.update(key for key in INTERNAL_FIELDS if n.get(key) is not None)
        sampled = trace.clock() - trace.origin
        target, source = None, "unknown"
        axis_bit = {1: 1, 2: 1, 3: 2, 4: 4}.get(node, 0)
        if axis_mask & axis_bit and node in axis_targets:
            target, source = axis_targets[node], "motion_manager"
        if n.get("ctrl") == "1" and n.get("sent") == "1":
            target, source = int(n["tgt"]), "sent_control_cache"
        if terminal:
            target = target_mdeg(link.text(f"rd {node} 2100", sdo=True), node)
            source = "slave_sdo_2100"
        target_at = trace.clock() - trace.origin
        error = (target - int(n["pos_cont"])) / 1000 if target is not None and "pos_cont" in n else None
        trace.nodes.writerow(dict(host_s=sampled, node=node, pos_mdeg=n.get("pos_cont"),
            target_mdeg=target, error_deg=error, vel_deg_s=int(n.get("vel", "0")) / 10,
            pstate=n.get("pstate"), status=n.get("status"), fault=n.get("fault"),
            reg=n.get("reg"), lastemcy=n.get("lastemcy"), fb_age_ms=n.get("fb_age"),
            hb_age_ms=n.get("hb_age"), tpdo1=n.get("tpdo1"), sdo_err=n.get("sdo_err"),
            target_source=source, target_host_s=target_at, phase=trace.current["phase"] if trace.current else "PREFLIGHT",
            response_ms=latency, **{key: n.get(key) for key in INTERNAL_FIELDS}))
        trace.node_file.flush()
        trace.emit("node_sample", node=node, fields=n, target_mdeg=target, error_deg=error,
                   target_source=source, position_host_s=sampled, target_host_s=target_at)
        samples[node] = dict(fields=n, target_mdeg=target, error_deg=error, target_source=source)
    if guard_before:
        j = status_line(link.text("job status"), "job=")
        p = status_line(link.text("pick status"), "pick state=")
        guard_after = (phase_key(j, p), j.get("session"), j.get("result_id"), p.get("job"))
        trace.diagnose(phase, samples, axis_state, guard_before == guard_after and guard_before[0] == phase, axis_detail)


def preflight(link, initialize=False, zero=False):
    job = status_line(link.text("job status"), "job=")
    pick = status_line(link.text("pick status"), "pick state=")
    axis_reply = link.text("axis status")
    axis = status_line(axis_reply, "axis req=")
    if job["job"] in ACTIVE or pick.get("state") in {"RUNNING", "INITIALIZING", "STOPPING"} or axis.get("active") == "1":
        raise RuntimeError("已有活动任务/运动；不抢占、不自动停止")
    if job["job"] in {"FAULT", "CANCELLED"} or pick.get("state") == "FAULT" or axis.get("state") == "FAULT":
        raise RuntimeError("现有故障未恢复；请先保留现场并手动处理，本脚本不清故障")
    group = link.text("group status")
    members = [int(n) for n in re.findall(r"\bid=(\d+) state=", group)]
    if members != [1, 2]:
        raise RuntimeError(f"自动流程要求X组成员依次为1、2，当前为{members}；不自动改组")
    if re.search(r"state=(?:FAULT|PREPARING|COMMITTING|RUNNING)\b", group):
        raise RuntimeError("X组忙或故障；请手动处理")
    pitches = axis_pitches(axis_reply)
    if pitches != EXPECTED_PITCH_MM:
        raise RuntimeError(f"主机导程与当前实装不符：读回{pitches}，应为{EXPECTED_PITCH_MM}；先更新主机，禁止按旧Y导程启动")
    if initialize:
        link.text("init")
        deadline = link.clock() + 30
        while True:
            init = status_line(link.text("init status"), "init=")
            if init["init"] == "READY":
                break
            if init["init"] == "FAILED" or link.clock() > deadline:
                raise RuntimeError(f"INIT未成功：{init}")
            time.sleep(0.2)
    else:
        init = status_line(link.text("init status"), "init=")
        if init["init"] != "READY":
            raise RuntimeError("INIT未READY；先手动处理，或用--init显式请求一次初始化")
    if zero:
        link.text("pick zero")
    pick = status_line(link.text("pick status"), "pick state=")
    if pick.get("zeroXYZ") != "1" or pick.get("zeroZ") != "1":
        raise RuntimeError("XYZ未设零；确认机构位于机械零点且Z在吸附高度后再设零")
    can = link.text("can")
    # 累计BUSOFF只作为历史基线；当前TEC/REC异常则拒绝启动。
    counters = fields(can)
    if int(counters.get("tec", "0")) or int(counters.get("rec", "0")) or counters.get("epv", "0") != "0":
        raise RuntimeError("当前CAN错误计数非零，保留现场，不启动新任务")


def stop_best_effort(link, trace):
    # 仅一次停止请求，无回零、无释放；断线时不能保证请求送达。
    try:
        link.text("job stop")
        deadline = link.clock() + 5
        while link.clock() < deadline:
            state = status_line(link.text("job status"), "job=")
            if state.get("job") in TERMINAL:
                trace.emit("stop_observed", job=state)
                return
            time.sleep(0.2)
        trace.emit("stop_unconfirmed", reason="5秒内未看到终态")
    except Exception as exc:
        trace.emit("stop_unconfirmed", reason=str(exc))


def run(link, trace, args):
    owned, completed = False, False
    try:
        if not args.monitor_only:
            preflight(link, args.initialize, args.zero_current)
        snapshot(link, trace, "before_start" if not args.monitor_only else "monitor_attached")
        if not args.monitor_only:
            if not getattr(args, "skip_pid_baseline", False):
                print("读取运行前PID参数及STEP计数；不会写参数。", flush=True)
                capture_pid_config(link, trace)
            trace.emit("telemetry_limit", missing=sorted(set(INTERNAL_FIELDS) - trace.internal_available),
                       note="当前固件未输出的内部量留空；推算P项不是实测参考速度")
            # 超时也可能已受理，异常时须尝试停止，而不是重复job start。
            owned = True
            try:
                link.text("job start")
            except CommandRejected:
                owned = False  # 明确拒绝，没有取得任务所有权，不取消别的控制流程。
                raise
        deadline = link.clock() + args.max_seconds
        last_detail, plan_saved = link.clock(), False
        trace.analyzer.dwell = args.slow_seconds
        while True:
            cycle = link.clock()
            job = status_line(link.text("job status"), "job=")
            pick = status_line(link.text("pick status"), "pick state=")
            changed, duration = trace.observe(job, pick)
            state = job["job"]
            if state == "EXECUTING" and not plan_saved:
                link.text("vision result")
                link.text("pick table")
                plan_saved = True
            if state in TERMINAL:
                completed = True  # 不额外停止覆盖已冻结的故障现场。
                trace.emit("terminal", job=job, pick=pick)
                # 诊断失败不应掩盖已知的任务终态和原始首次故障。
                try:
                    snapshot(link, trace, "terminal_" + state, terminal=True)
                    capture_step_end(link, trace)
                    for cmd in ("vision result", "pick table", "job status", "pick status"):
                        link.text(cmd)
                except Exception as exc:
                    trace.emit("terminal_diagnostic_error", error=str(exc))
                return state
            if state not in ACTIVE and not args.monitor_only:
                raise RuntimeError(f"自动任务意外退出到{state}，不重试")
            if link.clock() >= deadline:
                raise TimeoutError("超过脚本最长监控时间")
            if (changed and link.clock() - last_detail >= 1) or link.clock() - last_detail >= args.detail_seconds:
                snapshot(link, trace, "phase_change" if changed else "periodic")
                last_detail = link.clock()
            time.sleep(max(0, args.poll_seconds - (link.clock() - cycle)))
    finally:
        if owned and not completed:
            stop_best_effort(link, trace)


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--port", help="例如COM14，先关闭其他串口工具")
    p.add_argument("--analyze", type=Path, help="仅回放已有日志目录，不打开串口")
    p.add_argument("--baud", type=int, default=115200)
    p.add_argument("--output", type=Path, help="新建日志目录，必须尚不存在")
    p.add_argument("--init", dest="initialize", action="store_true", help="启动前显式请求一次INIT")
    p.add_argument("--zero-current", action="store_true", help="仅当当前位置是XYZ机械零点、Z是吸附高度时使用")
    p.add_argument("--monitor-only", action="store_true", help="只读；不启动、不INIT、不设零、不发停止")
    p.add_argument("--skip-pid-baseline", action="store_true", help="跳过启动前PID参数和STEP计数读取")
    p.add_argument("--poll-seconds", type=float, default=0.5)
    p.add_argument("--detail-seconds", type=float, default=2.0)
    p.add_argument("--slow-seconds", type=float, default=5.0, help="同类近目标等待/无进展持续多久提醒；正常长行程不提醒")
    p.add_argument("--max-seconds", type=float, default=900.0)
    args = p.parse_args(argv)
    if args.monitor_only and (args.initialize or args.zero_current):
        p.error("--monitor-only不能与--init/--zero-current同时使用")
    for key in ("poll_seconds", "detail_seconds", "slow_seconds", "max_seconds"):
        value = getattr(args, key)
        if not math.isfinite(value) or value <= 0:
            p.error(f"{key}必须为有限正数")
    if args.poll_seconds < 0.2 or args.detail_seconds < 1:
        p.error("为限制串口负载，轮询至少0.2秒，完整快照间隔至少1秒")
    if args.analyze:
        if args.port or args.initialize or args.zero_current or args.monitor_only:
            p.error("--analyze不能与串口运行选项同时使用")
        replay(args.analyze, args.output, args.slow_seconds)
        return 0
    if not args.port:
        p.error("实机运行需要--port；离线回放使用--analyze")
    try:
        import serial
    except ImportError:
        p.error("缺少pyserial：python -m pip install pyserial")
    output = args.output or Path.home() / "Documents" / ("Job_Trace_" + dt.datetime.now().strftime("%Y%m%d_%H%M%S_%f"))
    trace = Trace(output)
    port, outcome, error = None, "ERROR", None
    try:
        port = serial.Serial(port=None, baudrate=args.baud, timeout=0.02, write_timeout=1,
                             bytesize=8, parity="N", stopbits=1, xonxoff=False, rtscts=False, dsrdtr=False)
        port.dtr, port.rts = False, False
        port.port = args.port
        port.open()
        trace.emit("config", args={k: str(v) if isinstance(v, Path) else v for k, v in vars(args).items()})
        link = Link(port, trace)
        link.drain()
        outcome = run(link, trace, args)
    except KeyboardInterrupt:
        outcome, error = "INTERRUPTED", "用户中断；自动启动模式已尝试停止，请确认机构停稳"
    except Exception as exc:
        error = str(exc)
        trace.emit("script_error", error=error)
    finally:
        if port is not None:
            port.close()
        trace.finish(outcome, error)
    print(f"结果：{outcome}；日志：{output.resolve()}")
    if error:
        print(error, file=sys.stderr)
    return 0 if outcome == "DONE" else 1


if __name__ == "__main__":
    raise SystemExit(main())
