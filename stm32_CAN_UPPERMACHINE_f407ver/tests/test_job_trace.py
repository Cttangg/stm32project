"""无串口、无运动的脚本测试。"""
import importlib.util
import json
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

SPEC = importlib.util.spec_from_file_location("job_trace", Path(__file__).resolve().parents[1] / "tools/run_job_trace.py")
m = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(m)


class Clock:
    def __init__(self):
        self.value = 0.0

    def __call__(self):
        return self.value


class Port:
    def __init__(self, chunks, clock):
        self.chunks, self.clock, self.writes = list(chunks), clock, []

    @property
    def in_waiting(self):
        return 1

    def read(self, _):
        self.clock.value += 0.01
        return self.chunks.pop(0) if self.chunks else b""

    def write(self, data):
        self.writes.append(data)


class ScriptTest(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.clock = Clock()
        self.trace = m.Trace(Path(self.tmp.name) / "log", self.clock)

    def tearDown(self):
        if not self.trace.events.closed:
            self.trace.finish("TEST")
        self.tmp.cleanup()

    def test_fragmented_prompt_and_target_signed(self):
        port = Port([b"> ", b"SDO 5 0x2100.0 OK 0xFFFFFC18 (i32=-1000)\r\n", b">", b" "], self.clock)
        link = m.Link(port, self.trace, clock=self.clock)
        reply, _ = link.command("rd 5 2100", sdo=True)
        self.assertEqual(m.target_mdeg(reply), -1000)
        self.assertEqual(port.writes, [b"rd 5 2100\n"])

    def test_waits_matching_sdo_not_unrelated(self):
        port = Port([b"> SDO 1 0x2100.0 OK 0x0 (i32=0)\r\n> ",
                     b"SDO 5 0x2100.0 OK 0x64 (i32=100)\r\n> "], self.clock)
        link = m.Link(port, self.trace, clock=self.clock)
        reply, _ = link.command("rd 5 2100", sdo=True)
        self.assertIn("SDO 5", reply)
        self.assertEqual(m.target_mdeg(reply, 5), 100)

    def test_error_and_timeout_no_retry(self):
        for chunks, exception in [([b"ERR job rc=-3\r\n> "], RuntimeError), ([], TimeoutError)]:
            port = Port(chunks, self.clock)
            link = m.Link(port, self.trace, timeout=0.05, clock=self.clock)
            with self.assertRaises(exception):
                link.command("job start")
            self.assertEqual(len(port.writes), 1)

    def test_boot_banner_aborts(self):
        port = Port([b"=== CAN UPPER MACHINE (F407) ===\r\n> "], self.clock)
        with self.assertRaisesRegex(RuntimeError, "复位"):
            m.Link(port, self.trace, clock=self.clock).text("job status")

    def test_first_fault_does_not_override_job_state(self):
        reply = "job=FAULT count=4 error=-8\r\n  first_fault phase=EXECUTING source=PICK status=0x0000\r\n> "
        self.assertEqual(m.status_line(reply, "job=")["job"], "FAULT")

    def test_sdo_float_readback_and_nonfinite(self):
        self.assertEqual(m.sdo_value("SDO 4 0x2002.0 OK 0x41700000 (i32=1097859072)", 4, '2002', 'f32'), 15)
        self.assertIsNone(m.sdo_value("SDO 4 0x2002.0 OK 0x7FC00000 (i32=2143289344)", 4, '2002', 'f32'))
        self.assertIsNone(m.sdo_value("SDO 3 0x2002.0 OK 0x41700000", 4, '2002', 'f32'))
        self.assertEqual(m.sdo_value("SDO 4 0x2001.0 OK 8", 4, '2001'), 8)

    def test_pid_baseline_timeout_does_not_start_or_stop(self):
        calls = []
        link = SimpleNamespace(clock=self.clock, text=lambda cmd: calls.append(cmd))
        with patch.object(m, 'preflight'), patch.object(m, 'snapshot'), patch.object(m, 'capture_pid_config', side_effect=TimeoutError('SDO timeout')), patch.object(m, 'stop_best_effort') as stop:
            with self.assertRaises(TimeoutError):
                m.run(link, self.trace, self.args())
            stop.assert_not_called()
        self.assertEqual(calls, [])

    def test_missing_internal_values_remain_missing(self):
        self.trace.finish('TEST')
        data = json.loads((self.trace.root/'summary.json').read_text(encoding='utf-8'))
        self.assertIn('vel_ref_dps', data['internal_fields_missing'])
        self.assertEqual(data['internal_fields_seen'], [])

    def test_same_step_in_new_row_is_new_phase(self):
        self.trace.observe({"job": "EXECUTING", "elapsed": "1000ms"}, {"row": "1", "step": "XYR_PLACE"})
        self.clock.value = 3
        self.trace.observe({"job": "EXECUTING", "elapsed": "4000ms"}, {"row": "2", "step": "XYR_PLACE"})
        self.assertEqual(self.trace.phases[0]["duration_s"], 3)
        self.assertIn("row=2", self.trace.current["phase"])
        self.trace.finish("FAULT")
        data = json.loads((self.trace.root / "summary.json").read_text(encoding="utf-8"))
        self.assertEqual(data["outcome"], "FAULT")
        self.assertTrue(data["phases"][0]["complete"])
        self.assertFalse(data["phases"][-1]["complete"])

    def args(self, **overrides):
        return SimpleNamespace(**(dict(monitor_only=False, initialize=False, zero_current=False,
            max_seconds=10, detail_seconds=2, slow_seconds=5, poll_seconds=0.5) | overrides))

    def test_task_fault_preserved_no_stop_or_retry(self):
        class Link:
            def __init__(self, clock):
                self.clock, self.calls = clock, []

            def text(self, cmd):
                self.calls.append(cmd)
                return {"job start": "OK job\r\n> ", "job status": "job=FAULT error=-8\r\n> ",
                        "pick status": "pick state=FAULT row=1 step=XYR_PLACE\r\n> "}.get(cmd, "OK\r\n> ")
        link = Link(self.clock)
        with patch.object(m, "preflight"), patch.object(m, "capture_pid_config"), patch.object(m, "snapshot") as snap:
            outcome = m.run(link, self.trace, self.args())
        self.assertEqual(outcome, "FAULT")
        self.assertEqual(link.calls.count("job start"), 1)
        self.assertNotIn("job stop", link.calls)
        self.assertTrue(snap.call_args.kwargs["terminal"])

    def test_failed_terminal_diagnostics_keep_fault_outcome(self):
        link = SimpleNamespace(clock=self.clock, text=lambda c: "job=FAULT error=-8\r\n> " if c == "job status" else "pick state=FAULT row=1 step=XYR_PLACE\r\n> ")
        with patch.object(m, "preflight"), patch.object(m, "capture_pid_config"), patch.object(m, "snapshot", side_effect=[None, TimeoutError("SDO")]):
            self.assertEqual(m.run(link, self.trace, self.args()), "FAULT")

    def test_ambiguous_start_timeout_requests_one_stop(self):
        calls = []
        def text(cmd):
            calls.append(cmd)
            raise TimeoutError("ambiguous start")
        link = SimpleNamespace(clock=self.clock, text=text)
        with patch.object(m, "preflight"), patch.object(m, "capture_pid_config"), patch.object(m, "snapshot"), patch.object(m, "stop_best_effort") as stop:
            with self.assertRaises(TimeoutError):
                m.run(link, self.trace, self.args())
            stop.assert_called_once()
        self.assertEqual(calls, ["job start"])

    def test_explicit_start_rejection_does_not_stop_other_work(self):
        def text(cmd):
            raise m.CommandRejected("ERR job rc=-2")
        link = SimpleNamespace(clock=self.clock, text=text)
        with patch.object(m, "preflight"), patch.object(m, "capture_pid_config"), patch.object(m, "snapshot"), patch.object(m, "stop_best_effort") as stop:
            with self.assertRaises(m.CommandRejected):
                m.run(link, self.trace, self.args())
            stop.assert_not_called()

    def test_monitor_only_never_writes_control(self):
        calls = []
        def text(cmd):
            calls.append(cmd)
            if cmd == "job status":
                return "job=DONE\r\n> "
            return "pick state=DONE row=4 step=END\r\n> "
        link = SimpleNamespace(clock=self.clock, text=text)
        with patch.object(m, "preflight") as preflight, patch.object(m, "snapshot"), patch.object(m, "stop_best_effort") as stop:
            self.assertEqual(m.run(link, self.trace, self.args(monitor_only=True)), "DONE")
            preflight.assert_not_called()
            stop.assert_not_called()
        self.assertNotIn("job start", calls)

    def test_preflight_rejects_three_node_group_without_rebind(self):
        calls = []
        replies = {"job status": "job=IDLE\r\n> ", "pick status": "pick state=IDLE zeroXYZ=1 zeroZ=1\r\n> ",
                   "axis status": "axis req=0 state=IDLE active=0\r\n> ", "init status": "init=READY\r\n> ",
                   "group status": "group=2 state=IDLE\r\n id=1 state=OP\r\n id=2 state=OP\r\n id=3 state=OP\r\n> "}
        def text(cmd):
            calls.append(cmd)
            return replies[cmd]
        with self.assertRaisesRegex(RuntimeError, "1、2"):
            m.preflight(SimpleNamespace(text=text))
        self.assertFalse(any(c in {"init", "pick zero", "job start", "job clear"} for c in calls))

    def test_old_y_pitch_rejected_before_init_or_zero(self):
        calls=[]
        replies={'job status':'job=IDLE\r\n> ', 'pick status':'pick state=IDLE zeroXYZ=1 zeroZ=1\r\n> ',
                 'axis status':'axis req=0 state=IDLE active=0\r\n pitch mm/rev X=8.000 Y=2.000 Z=2.000\r\n> ',
                 'group status':'group=1 state=IDLE\r\n id=1 state=OP\r\n id=2 state=OP\r\n> '}
        def text(cmd):calls.append(cmd);return replies[cmd]
        with self.assertRaisesRegex(RuntimeError,'导程'):
            m.preflight(SimpleNamespace(text=text),initialize=True,zero=True)
        self.assertNotIn('init',calls);self.assertNotIn('pick zero',calls)

    def test_active_job_snapshot_uses_only_allowed_queries(self):
        calls = []
        class Link:
            def text(inner, cmd, **kwargs):
                calls.append(cmd)
                if cmd == "axis status":
                    return "axis req=1 state=RUNNING mask=3\r\n n1 tgt=1000 fb=900 mdeg\r\n n2 tgt=2000 fb=1900 mdeg\r\n n3 tgt=3000 fb=2900 mdeg\r\n> "
                return "OK\r\n> "
            def command(inner, cmd):
                if not cmd.startswith("node "):
                    return inner.text(cmd), 1
                calls.append(cmd)
                return "pos_cont=900 vel=-10 status=0x0477 pstate=HOLDING ctrl=0 sent=0 tgt=0 fault=0x0000 fb_age=2ms\r\n> ", 1
        m.snapshot(Link(), self.trace, "periodic")
        self.assertFalse(any(c.startswith("rd ") for c in calls))
        self.trace.node_file.flush()
        import csv
        with (self.trace.root / "nodes.csv").open(encoding="utf-8-sig", newline="") as f:
            rows = list(csv.DictReader(f))
        self.assertEqual(rows[0]["error_deg"], "0.1")
        self.assertEqual(rows[0]["vel_deg_s"], "-1.0")
        self.assertEqual(rows[0]["target_source"], "motion_manager")
        self.assertEqual(rows[-1]["target_source"], "unknown")

    def test_complete_run_with_real_serial_parser_and_snapshots(self):
        clock = self.clock
        class Board(Port):
            def __init__(inner):
                super().__init__([], clock)
                inner.started, inner.index = False, 0
            def write(inner, data):
                inner.writes.append(data)
                cmd = data.decode().strip()
                if cmd == "job start":
                    inner.started = True
                    reply = "OK job; use job status"
                elif cmd == "job status":
                    states = ["Y_CLEAR", "HELLO", "DETECT", "Y_RETURN", "EXECUTING", "EXECUTING", "DONE"]
                    state = states[min(inner.index, len(states) - 1)] if inner.started else "DONE"
                    if inner.started:
                        inner.index += 1
                    reply = f"job={state} error=0 elapsed={inner.index * 500}ms"
                elif cmd == "pick status":
                    row = 2 if inner.index >= 6 else 1
                    reply = f"pick state=DONE zeroXYZ=1 zeroZ=1 row={row} step=XYR_PLACE"
                elif cmd == "axis status":
                    reply = "axis req=1 state=DONE active=0 mask=3\r\n n1 tgt=1000 fb=900 mdeg\r\n n2 tgt=2000 fb=1900 mdeg\r\n n3 tgt=3000 fb=2900 mdeg\r\n unit=cm; pitch mm/rev X=8.000 Y=8.000 Z=2.000"
                elif cmd == "init status":
                    reply = "init=READY"
                elif cmd == "group status":
                    reply = "group=1 state=COMPLETE\r\n id=1 state=OP\r\n id=2 state=OP"
                elif cmd == "can":
                    reply = "rx=10 txq_drop=0 tx_err=0 busoff=0\r\n busoff=0 tec=0 rec=0 epv=0"
                elif cmd.startswith("node "):
                    reply = "node 5 R\r\n pos_cont=900 vel=0 status=0x0477 pstate=HOLDING ctrl=1 sent=1 tgt=1000 fault=0x0000 fb_age=2ms"
                elif cmd.startswith("rd "):
                    if inner.started and inner.index < 7:
                        raise AssertionError("Active task must not receive SDO reads")
                    node, index = cmd.split()[1:]
                    floats = dict(kp=15, ki=0, kd=0.703125, deadband_enter_deg=0.45,
                        deadband_exit_deg=0.5, hold_velocity_threshold_dps=2, settle_time_s=0.1,
                        stiction_dps=50, comp_max_error_deg=10)
                    value = 1000
                    for name, (ix, kind) in m.PID_PARAMETERS.items():
                        if ix == index and kind == "f32":
                            value = m.struct.unpack('<I', m.struct.pack('<f', floats[name]))[0]
                    inner.chunks += [b"> ", f"SDO {node} 0x{int(index,16):04X}.0 OK 0x{value:08X} (i32={value})\r\n> ".encode()]
                    return
                else:
                    reply = "OK"
                inner.chunks.append((reply + "\r\n> ").encode())
        board = Board()
        link = m.Link(board, self.trace, clock=clock)
        def sleep(seconds):
            clock.value += seconds
        with patch.object(m.time, "sleep", side_effect=sleep):
            self.assertEqual(m.run(link, self.trace, self.args()), "DONE")
        commands = [b.decode().strip() for b in board.writes]
        self.assertEqual(commands.count("job start"), 1)
        self.assertNotIn("job stop", commands)
        self.assertNotIn("pick zero", commands)
        self.assertEqual(sum(c.startswith("rd ") and c.endswith(" 2100") for c in commands), 5)
        self.assertEqual(sum(c.startswith("rd ") and c.endswith(" 2104") for c in commands), 10)
        self.assertAlmostEqual(self.trace.pid_config[4]['kp'], 15)
        self.trace.finish("DONE")
        self.assertTrue((self.trace.root / "can.csv").read_text(encoding="utf-8-sig").count("0,0,0") > 0)


class WaitAnalyzerTest(unittest.TestCase):
    def test_y_pitch_changes_angle_hint_without_rewriting_old_logs(self):
        a=m.WaitAnalyzer()
        self.assertEqual(a.near_degrees[3],0.5)
        a.configure_mechanics(m.axis_pitches('pitch mm/rev X=8.000 Y=2.000 Z=2.000'))
        self.assertEqual(a.near_degrees[3],2.0)
        a.configure_mechanics(m.axis_pitches('pitch mm/rev X=8.000 Y=8.000 Z=2.000'))
        self.assertEqual(a.near_degrees[3],0.5)
    def samples(self, errors=None, states=None, velocities=None, ages=None):
        errors = errors or [0.1, 0.1, 0.1, 0.1, 0.1]
        states = states or ["HOLDING"] * 5
        velocities = velocities or [0] * 5
        ages = ages or [5] * 5
        return {i + 1: dict(error_deg=errors[i], target_mdeg=100000, target_source="motion_manager",
            fields=dict(pstate=states[i], vel=str(velocities[i]), fb_age=f"{ages[i]}ms", fault="0x0000", nmt="OP")) for i in range(5)}

    def test_long_y_travel_never_warns_as_hold_wait(self):
        analyzer = m.WaitAnalyzer(5)
        for t, e in [(0, 20000), (10, 10000), (20, 1000)]:
            r = analyzer.update(t, "EXECUTING/row=1/XY_GRAB",
                self.samples(errors=[0.1, 0.1, e, 0.1, 0.1], velocities=[0, 0, 14400, 0, 0]))
            self.assertEqual(r["classification"], "TRAVEL")
            self.assertFalse(r["warning"])

    def test_done_axis_node2_still_approaching(self):
        analyzer = m.WaitAnalyzer(5)
        samples = self.samples(errors=[0.11, 0.33, 0, 0, 0.022], states=["HOLDING", "APPROACHING", "HOLDING", "HOLDING", "HOLDING"])
        analyzer.update(0, "EXECUTING/row=4/XY_HOME", samples, "DONE")
        result = analyzer.update(6, "EXECUTING/row=4/XY_HOME", samples, "DONE")
        self.assertEqual(result["classification"], "WAIT_HOLD")
        self.assertEqual(result["waiting_nodes"], [2])
        self.assertTrue(result["warning"])
        self.assertFalse(analyzer.update(9, "EXECUTING/row=4/XY_HOME", samples, "DONE")["warning"])

    def test_z_near_target_waiting_holding(self):
        a = m.WaitAnalyzer(5)
        samples = self.samples(errors=[0, 0, 0, -0.242, 0], states=["HOLDING"] * 3 + ["APPROACHING", "HOLDING"])
        a.update(0, "EXECUTING/row=4/Z_PLACE", samples, "DONE")
        result = a.update(5, "EXECUTING/row=4/Z_PLACE", samples, "DONE")
        self.assertEqual(result["waiting_nodes"], [4])
        self.assertTrue(result["warning"])

    def test_normal_travel_does_not_count_as_holding_dwell(self):
        a = m.WaitAnalyzer(5)
        phase = "EXECUTING/row=1/XY_GRAB"
        s = self.samples(errors=[0.33, 0, 10000, 0, 0], states=["APPROACHING", "HOLDING", "MOVING", "HOLDING", "HOLDING"], velocities=[0, 0, 14400, 0, 0])
        a.update(0, phase, s)
        a.update(20, phase, s)
        s[3]["error_deg"], s[3]["fields"]["vel"], s[3]["fields"]["pstate"] = 0, "0", "HOLDING"
        self.assertFalse(a.update(21, phase, s)["warning"])
        self.assertTrue(a.update(26, phase, s)["warning"])

    def test_target_change_and_phase_change_reset_timer(self):
        a = m.WaitAnalyzer(5)
        phase = "EXECUTING/row=1/Z_PLACE"
        s = self.samples(states=["APPROACHING"] * 5)
        a.update(0, phase, s)
        s[4]["target_mdeg"] += 1
        self.assertFalse(a.update(6, phase, s)["warning"])
        self.assertFalse(a.update(10, "EXECUTING/row=2/Z_PLACE", s)["warning"])

    def test_cross_phase_snapshot_cannot_establish_continuous_wait(self):
        a = m.WaitAnalyzer(5)
        s = self.samples(states=["APPROACHING"] * 5)
        a.update(0, "EXECUTING/row=1/Z_PLACE", s)
        self.assertEqual(a.update(6, "EXECUTING/row=1/Z_PLACE", s, coherent=False)["classification"], "PHASE_CHANGED")
        self.assertFalse(a.update(7, "EXECUTING/row=1/Z_PLACE", s)["warning"])

    def test_stale_or_unknown_data_not_claimed_as_hold_failure(self):
        for s in [self.samples(ages=[5, 5, 5, 105, 5]), self.samples()]:
            if s[4]["fields"]["fb_age"] == "5ms":
                s[4]["error_deg"], s[4]["target_mdeg"] = None, None
            r = m.WaitAnalyzer().update(0, "EXECUTING/row=1/Z_PLACE", s)
            self.assertEqual(r["classification"], "INSUFFICIENT_DATA")

    def test_stationary_far_target_is_no_progress(self):
        a = m.WaitAnalyzer()
        s = self.samples(errors=[0, 0, 0, 100, 0])
        a.update(0, "EXECUTING/row=1/Z_PLACE", s)
        self.assertEqual(a.update(6, "EXECUTING/row=1/Z_PLACE", s)["classification"], "NO_PROGRESS")
        self.assertTrue(a.warned)

    def test_visual_wait_not_treated_as_motor_stall(self):
        a = m.WaitAnalyzer()
        for t in [0, 10, 30]:
            r = a.update(t, "DETECT", {})
            self.assertEqual(r["classification"], "WAIT_VISION")
            self.assertFalse(r["warning"])

    def test_host_axis_not_started_distinguished(self):
        r = m.WaitAnalyzer().update(0, 'EXECUTING/row=1/Z_PLACE', self.samples(), 'PREPARING',
                                   axis_detail=dict(mask='4', started='0'))
        self.assertEqual(r['classification'], 'WAIT_START')
        self.assertIn('HOST_AXIS_NOT_STARTED', r['evidence'][0]['cause_hints'])

    def test_outside_actual_pid_deadband_not_blame_reference_gate(self):
        a = m.WaitAnalyzer()
        a.pid_config[4] = dict(kp=15, deadband_enter_deg=0.45, hold_velocity_threshold_dps=2)
        r = a.update(0, 'EXECUTING/row=1/Z_PLACE', self.samples(errors=[0,0,0,-0.53,0]))
        e = r['evidence'][0]
        self.assertIn('OUTSIDE_PID_ENTER_BAND', e['cause_hints'])
        self.assertNotIn('P_ONLY_SPEED_MAY_BLOCK_HOLD_NOT_MEASURED', e['cause_hints'])

    def test_p_only_hint_not_fabricated_measurement(self):
        a = m.WaitAnalyzer()
        a.pid_config[4] = dict(kp=15, deadband_enter_deg=0.45, hold_velocity_threshold_dps=2)
        r = a.update(0, 'EXECUTING/row=1/Z_PLACE', self.samples(errors=[0,0,0,0.264,0]))
        e = r['evidence'][0]
        self.assertAlmostEqual(e['p_only_velocity_hint_dps'], 3.96)
        self.assertIn('P_ONLY_SPEED_MAY_BLOCK_HOLD_NOT_MEASURED', e['cause_hints'])
        self.assertIsNone(e['internal_telemetry']['vel_ref_dps'])

    def test_internal_reference_used_only_with_fresh_age(self):
        a = m.WaitAnalyzer()
        a.pid_config[4] = dict(kp=15, deadband_enter_deg=0.45, hold_velocity_threshold_dps=2)
        s = self.samples()
        s[4]['fields'].update(vel_ref_dps='4.0', pid_diag_age_ms='250')
        r = a.update(0, 'EXECUTING/row=1/Z_PLACE', s)
        self.assertNotIn('MEASURED_REF_SPEED_ABOVE_HOLD_THRESHOLD', r['evidence'][0]['cause_hints'])
        s[4]['fields']['pid_diag_age_ms']='5'
        r = a.update(1, 'EXECUTING/row=1/Z_PLACE', s)
        self.assertIn('MEASURED_REF_SPEED_ABOVE_HOLD_THRESHOLD', r['evidence'][0]['cause_hints'])


if __name__ == "__main__":
    unittest.main()
