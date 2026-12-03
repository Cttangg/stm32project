# XYZ 实机故障修复报告（第 2 轮最终）

范围：`stm32_CAN_UPPERMACHINE_f407ver` 主站修复与行为回归；从机项目仅阅读，未修改源码、未烧录、未打开串口、未执行运动。报告中的“已复现”均指 host 真实模块 + HAL/CAN stub 回归，不代表实机已经通过。第 2 轮只做 R1～R4 定向修正，未再扩大重构。

## 1. 根因证据与结论边界

### 1.1 X 组启动竞态

实机记录（从机 `docs/COM19_XYZ实机验证记录.md`、`docs/XYZ回程故障原因排查.md`）给出的直接证据：

- 回程 `req=2` 在 147ms 失败，组日志为 `NODE_FAULT`、`src=TASK`、`node=2`、`code=0`、`sw=0x1030`、`fb_age=2ms`。
- `0x1030 = SYNC_ARMED(0x1000) + CAN_ONLINE(0x20) + ENC_OK(0x10)`，不含 `ENABLED`、`PID_ACTIVE`、`FAULT`、`GROUP_FAULT`。
- 旧 `can_group.c` 在 `CanGroup_OnSyncAck()` 收齐 `COMMITTED` 后立即进入 `RUNNING`；随后 `CanGroup_Task()` 直接用缓存 `status_word` 要求 `ENABLED|PID_ACTIVE`，于是用预装载/未使能旧 TPDO 判 `NODE_FAULT`。
- 旧 `CanGroup_MovePTP()` 同时排入 `ENABLE` 和 `STAGE`，没有等待 ENABLE 实际提交及提交后的新健康反馈；主站也没有“COMMIT 后运行确认”阶段。
- 这段因果链由源码与日志快照共同支持，属于**静态推断 + 实机快照吻合**；本轮没有逐帧抓取 ENABLE/STAGE/COMMIT/TPDO，因此不能断言实机当时完整时序的每一个报文先后。

### 1.2 空闲看门狗与 0x4002 阻断

- 从机默认 `link_timeout=1000ms`，且默认 `cmd_mode=TRACKING`；组内控制参考超时默认 50ms，未分组时使用 200ms 控制参考超时。超时会上报 `0x4002` 并置 `FAULT`。
- 旧主站只在 `ctrl_active=1` 时周期发送控制/NOP；初始空闲和停止后 `ctrl_active=0`，不再发控制帧，从机进入 `0x4002`。
- 旧 `motion_manager.c` 的 `node_fault_free()` 虽允许 `fault_code=0x4002`，但紧接着无条件拒绝 `status_word` 的 `FAULT` 位，导致置零/受理被阻断。
- 这不是“应该忽略 FAULT”的问题，而是缺少会话保活和“控制参考超时 vs 主站会话在线”的区分。该结论与 COM19 中“先 stop 1..4 再 zero 成功”的现象一致。

### 1.3 发送统计混合

- 旧 `CanPort_SendTagged()` 在三个邮箱都忙时也增加 `tx_fail`；`tx_pump` 再把任何发送失败都算作 `tx_busy` 并保留重试。
- 因此 `txfail/tx_busy` 暴涨不能证明物理总线错误，`txq_drop` 也混合了取消、驱逐和真实队列满。

## 2. 修复后的状态机

### 2.1 X 组启动

`IDLE/COMPLETE -> PREPARING(ENABLE 确认) -> PREPARING(STAGE/READY) -> COMMITTING -> COMMITTING(运行确认) -> RUNNING -> COMPLETE/FAULT`

- `MovePTP` 只先发 `ENABLE`，记录每成员 `rpdo_enable_submit_count`、`motion_gen`、`tpdo1_count`、`last_fb_ms` 基线。
- 等待条件：ENABLE 计数增加且代次匹配 -> 取实际提交时刻 -> 必须有**严格晚于提交时刻**的新 TPDO，且 `ENABLED|PID_ACTIVE|ENC_OK` 同时成立、无 `SYNC_ARMED`、无 `FAULT`、无组锁存。未满足前绝不发 STAGE。
- 已确认成员不再永久沿用成功位：每次 Task 都用最新反馈复查；STAGE 前再对全员做一次显式复查，任一成员出现新的未使能/失能样本即停组，绝不下发 STAGE。
- ENABLE 确认期间主站以 NOP 保活，NOP 不使能、不改目标、不清故障。
- 全部确认后才发 STAGE；STAGE 等待 READY 和 COMMIT 等待 ACK 时都保留 `ENABLED|PID_ACTIVE|ENC_OK` 健康门禁，不只等 ACK。
- COMMITTED 全部到齐后仍保持 `COMMITTING`，记录 `startup_commit_ms` 和每成员 `tpdo1_count` 基线；重复 COMMITTED 只幂等置位，不会重置/延长确认窗口。
- 只有收到本次 COMMIT 之后的新样本、`ENABLED|PID_ACTIVE|ENC_OK`、无 `SYNC_ARMED`、无 `FAULT` 才发布 `RUNNING`。健康位全有但 `SYNC_ARMED` 仍为 1 的延迟 TPDO 只允许有界等待，不能当作运行确认。
- 启动确认阶段旧预装载 `0x1030` 样本存在时不据此判失能；但编码器丢失、组锁存、Bus-Off、其它故障码、非 CAN 故障寄存器位、未知 FAULT（code=0/fault_reg=0）立即停整组。
- `ENABLE` 确认超时 `500ms`，`COMMIT` 后运行确认超时 `500ms`，超时都走 `CanGroup_Stop()` 停全组并记录新原因 `ENABLE_TIMEOUT` / `STARTUP_TIMEOUT`。
- STOP/取消会清 `start_phase`、`enable_ok_mask`、`startup_pending`、提交基线；STOP 后迟到 ACK/TPDO 不能把状态推回 RUNNING。
- 计数使用“计数不等 + 代次相等”，时间使用有符号差；seq 为 16 位，回绕由从机既有比较规则处理。

### 2.2 空闲会话保活

- 新增每节点 `session_keepalive` 配置；产品 `main.c` 对 4 个节点置 1。
- 节点 `NMT=OP` 且当前没有活动控制调度时，主站每 `20ms` 发送一次 `NOP`（`CAN_MASTER_IDLE_KEEPALIVE_MS`）。
- NOP 只喂从机控制/链路看门狗，不改变目标、不使能、不恢复旧运动、不关闭看门狗、不清组锁存/本地锁存。
- `STOP` 待重试、NMT 停机待重试期间跳过 NOP，保证 STOP 保留槽优先。
- 新增 `CanMaster_SessionOnline()`：NMT OP + 反馈新鲜 + 最近确有 RPDO 实际提交，阈值随控制周期收紧（50..500ms）。仅用于组启动确认中判断“已证实的 0x4002 过渡态”，不作为运动受理的健康证明。
- `Motion_Manager` 的 `node_fault_free()` 现在严格拒绝任何 `status FAULT`（包括 0x4002），并要求故障寄存器没有非 CAN 位；恢复必须由从机在 NOP 保活之后的新 TPDO 中真实清除 FAULT。邮箱提交本身不再被当作“已恢复”。

### 2.3 发送统计

- 移植层区分：`CANPORT_BUSY`（无空闲邮箱，计 `stats.tx_busy`）与真实错误（HAL 失败/非法邮箱映射，计 `stats.tx_fail`）。
- 主站新增 `tx_error`、`tx_cancelled`、`tx_overflow`；保留 `tx_dropped` 总量，CLI 明确显示 `txq_drop(total) (cancel=... overflow=...)`、`tx_busy`、`tx_err`、`hw_busy`、`txfail`。
- BUSY 不算成功，也不膨胀真实错误；STOP 仍使用最高优先级和保留槽。

### 2.4 显式恢复

- 新增 CLI `clear`，并提供 `axis clear` 同义入口，调用既有支持健康门禁的 `Motion_ClearFault()`；仍受健康条件约束，不自动重跑旧任务。
- 组锁存继续由 `group reset` 显式清除；`clear`/`axis clear` 在组锁存/停止在途时会拒绝并提示。
- `Motion_Manager` 在 X 组进入 `RUNNING` 后把 `need_closed_loop` 置位，新 TPDO 失能立即停全部参与轴。

### 2.5 第 2 轮 R1～R4 定向修正

- R1：重复 `COMMITTED` 仅在首次全员确认时初始化运行确认窗口；重复 ACK 幂等，不再重置 `startup_commit_ms/startup_deadline_ms/startup_fb_base`，不能延长超时。
- R2：运行确认新增无 `SYNC_ARMED`、无 `FAULT` 条件；健康位全有但 ARMED 仍置位的延迟 TPDO 只等待、不发布 `RUNNING`。
- R3：ENABLE 成功位每次 Task 复查，STAGE 前全员再复查；已确认成员出现新的未使能样本立即停组。STAGE/READY 与 COMMIT/ACK 等待阶段也检查闭环健康。
- R4：`group_start_fault` 不再忽略 FAULT 位；code=0/reg=0 的 FAULT 立即停组，只有 CAN_ONLINE + CAN-only 0x4002 + 在线会话的明确过渡态允许有界等待，且永远不会成为启动成功条件。Motion 侧改为“FAULT 必须由新 TPDO 清除后才受理”。

## 3. 改动文件

主站：

- `Core/Lib/can_bus/can_group.h`、`can_group.c`：ENABLE 确认、STAGE 门禁、COMMIT 后运行确认、超时/取消、故障原因、启动阶段字段。
- `Core/Lib/can_bus/can_master.h`、`can_master.c`：空闲 NOP 保活、会话在线判定、BUSY/错误统计、RPDo 提交时间戳有效位。
- `Core/Lib/can_bus/can_bus_port.h`、`can_bus_port.c`：`CANPORT_BUSY` 与真实错误分离。
- `Core/Lib/can_bus/can_cli.c`：`clear`/`axis clear` 入口、`can` 统计明细、组 `phase/startup` 显示。
- `Core/Lib/motion/motion_manager.c`：FAULT 严格门禁、X 组 RUNNING 后闭环健康、`node_fault_free` 不再接受旧故障快照。
- `Core/Src/main.c`：4 节点开启 `session_keepalive`。
- `tests/host/test_master.c`、`tests/host/stubs/port_stub.[ch]`、`tests/host_motion/test_motion.c`、`tests/host_cli/test_cli.c`、`tests/host_port/test_port.c`：新增/更新回归。

从机：**未修改**。依据：F103 的 RPDO1 NOP 已有 `cmd<=DISABLE` 接受路径，会更新 `g_last_ctrl_rx/g_last_any_rx` 且不改变 PID/目标；主机保活即可解决 TRACKING 参考超时。未改从机的资源影响为 0。

### 3.1 第 2 轮具体改动

- `Core/Lib/can_bus/can_group.c`：R1 重复 COMMITTED 幂等保护；R2 启动成功排除 `SYNC_ARMED`/`FAULT`；R3 已确认成员最新状态复查、STAGE 前全员复查、STAGE/READY 与 COMMIT/ACK 健康门禁；R4 `group_start_fault` 处理未知 FAULT 与已证实 0x4002 过渡态。
- `Core/Lib/motion/motion_manager.c`：`node_fault_free()` 改为严格拒绝任何 `status FAULT`，恢复必须来自从机新 TPDO 清除 FAULT。
- `Core/Lib/can_bus/can_cli.c`：新增 `axis clear` 与 `clear` 共用健康门禁恢复入口。
- `tests/host_motion/test_motion.c`：新增重复 COMMITTED 超时、ARMED 健康位延迟样本、已确认成员失能阻断 STAGE、未知 FAULT 启动失败；加强空闲 0x4002 严格恢复。
- `tests/host_cli/test_cli.c`：验证 `clear` 与 `axis clear` 两个入口。
- `docs/XYZ实机故障修复报告.md`：更新第 2 轮最终结果、断言数、资源占用、编码校验和残留边界。

## 4. 测试与断言

已运行（host GCC，`C:/mingw64/bin`）：

```powershell
./tests/host/run_tests.ps1
./tests/host_motion/run_motion_tests.ps1
./tests/host_cli/run_cli_tests.ps1
./tests/host_port/run_port_tests.ps1
./tests/host_uart/run_uart_tests.ps1
```

结果：

- `host`：292 checks，0 failures
- `host_motion`：642 checks，0 failures
- `host_cli`：191 checks，0 failures
- `host_port`：124 checks，0 failures
- `host_uart`：88 checks，0 failures

合计 1337 条断言，全部通过。第 2 轮新增/加强的行为回归：

- 重复 COMMITTED 持续到达、TPDO 始终为预装载状态：仍在原始确认窗口超时，不被重复 ACK 延长。
- 健康位全有但 `SYNC_ARMED=1` 的延迟 TPDO：不发布 RUNNING；随后无 ARMED 健康样本才发布。
- 已确认成员随后新反馈失能、另一成员随后确认：不允许 STAGE，组进入 `NODE_FAULT`。
- 新 TPDO 只有 FAULT 位、EMCY code/reg 尚未到达：启动立即失败，不把未知故障当过渡态。
- 控制提交后 FAULT 仍为 1 时，置零/受理继续拒绝；只有从机新 TPDO 真实清除 FAULT 后才恢复。
- 空闲 NOP 保活、DONE 停留超过看门狗周期后再次往返、停止后 NOP 不复活旧目标等首轮回归继续通过。
- `clear` 与 `axis clear` CLI 入口均实际返回健康门禁恢复结果。
- 邮箱 BUSY 只增 `tx_busy`、不增 `tx_fail`，STOP 仍可优先发送。

## 5. ARM 构建与资源

使用 `%LOCALAPPDATA%/stm32cube/bundles` 内 `gnu-tools-for-stm32 14.3.1+st.2`、`cmake 4.3.1+st.1`、`ninja 1.13.2+st.1` 执行：

```powershell
cmake --preset Debug
cmake --build --preset Debug --clean-first
```

产物：`build/Debug/stm32_CAN_UPPERMACHINE_f407ver.elf`

- RAM：21344 B / 128 KB（16.28%）
- CCMRAM：0 B / 64 KB
- FLASH：110468 B / 512 KB（21.07%）

### 5.1 编码与中文注释校验

- 对全部改动源码、测试和本报告执行严格 UTF-8 解码（非法字节抛错）：全部通过，未发现 U+FFFD。
- 除 U+FFFD 计数外，还把第 1 轮前基线中的每个中日韩统一表意文字与当前文件做包含性比较：原基线中的中文字符全部仍存在，未发现中文注释或用户改动丢失。
- 第 2 轮写回全部通过编辑器完成，未再使用会改变编码的批量 `Set-Content` 路径。

## 6. 串口恢复与运动步骤（待实机执行）

1. 上电后打开串口（115200-8N1），等待四节点心跳为 `OP`，用 `nodes`、`node 1..4` 确认 `fb_age` 持续更新。
2. 用 `can` 查看：`tx_busy` 为邮箱忙，`tx_err` 才是真实错误；`txq_drop(cancel/overflow)` 分开显示。`busoff/tec/rec` 仍为硬证据。
3. 若组故障锁存，先 `group reset`；普通运动故障/终态可 `clear` 或 `axis clear`，但必须满足反馈新鲜、轴已停、无停止在途；若从机仍报 FAULT，先让 NOP 保活把真实 FAULT 清掉再重试，不能靠旧故障快照启动。
4. `axis zero all` 置临时零点；若被拒绝，不要用停止帧“抢时间窗”，先检查 `axis status` 和 `node` 的反馈/故障/模式。
5. 小行程：`axis 0.01 0 0`，等待 `DONE` 后再 `axis 0 0 0`；首次回程前建议先 `axis status` 确认 `zero=YES`、无 FAULT。
6. 若回程仍在启动阶段失败，用 `group status` 查看 `phase`、`startup`、`stop`，用 `group fault` 查看 `src/node/ack/sw`，不要仅凭 `txfail` 判断物理总线故障。

## 7. 剩余边界

- 协议 TPDO 没有事务编号；本轮用“提交计数 + 代次 + 可见样本 tick + 状态变化”建立相关性。若旧 TPDO 在 COMMIT 之后才到达且恰好携带健康位、且接收 tick 更新，主站仍无法从协议上绝对区分；这是协议边界，不是本轮可完全消除的。
- ACK 与 TPDO 是不同优先级/不同队列，不能保证 ACK 一定晚于对应状态 TPDO；本轮通过“新样本严格晚于提交时刻 + 健康位 + 无 ARMED/FAULT”降低误判，但不宣称逐包绑定。
- 0x4002 的“明确过渡态”仍依赖从机 TPDO 的 CAN_ONLINE、CAN-only 故障源和主站会话在线；如果 TPDO 长期不更新，最终会由确认超时停组，不会无限等待。
- FAULT 现在必须在从机新 TPDO 中真实清除后才允许运动受理；如果 EMCY/NOP 链路本身失效，主站会保持拒绝而不是“乐观恢复”。
- 空闲保活增加少量总线负载（默认每节点 20ms 一帧 NOP）；未改动从机看门狗和锁存语义。
- 实机未连接、未烧录、未发送串口/运动命令；第 2 轮同样没有实机复验，本报告不能作为 XYZ 实机通过结论。
- 若后续提高控制周期或改变 F103 `g_group_ref_to`，需同步复核 `CAN_MASTER_IDLE_KEEPALIVE_MS` 必须小于控制参考超时。
