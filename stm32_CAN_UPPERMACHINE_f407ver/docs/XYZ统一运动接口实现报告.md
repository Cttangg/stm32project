# XYZ 统一运动接口实现报告（第 1 轮 + 第 2 轮最终定向修正）

- 日期：2026-11-05
- 范围：仅 `stm32_CAN_UPPERMACHINE_f407ver`（F407 上位机）
- 模型：`opencode-go/deepseek-v4.1-flash`，variant=`high`
- 约束：未修改 F103 从机源码；未修改供应商 HAL、startup、链接脚本；未烧录；未提交/推送；保留既有未提交修改。
- 第 2 轮开始前备份：`C:\Users\39347\AppData\Local\Temp\stm32_upper_xyz_round2_backup_20261105_224437`（Core/tests/docs/CMakeLists.txt）
- 第 1 轮开始前备份：`C:\Users\39347\AppData\Local\Temp\stm32_upper_xyz_round1_backup_20261105_211808`

## 1. 交付内容

| 文件 | 作用 |
|---|---|
| `Core/Lib/motion/motion_manager.h/.c` | XYZ 请求受理、准备、使能、提交证据、完成判断、超时/故障/取消、仲裁 |
| `Core/Lib/motion/xyz_motion_config.h` | 机械映射、方向/范围、自动配置值、稳定窗口、静默期 |
| `Core/Lib/can_bus/can_master.h/.c` | 位置参考代次统一入口、逐帧 TPDO 观察、按命令归属的提交证据、逐节点 NMT pending |
| `Core/Lib/can_bus/can_cli.c/.h` | `axis` 消费者、`axis status`、按真实组成员仲裁手动入口 |
| `Core/Src/main.c` | 初始化 manager，主循环 UART→CAN→group→manager |
| `CMakeLists.txt` | motion 源码与包含路径 |
| `tests/host_motion/` | 新增真实 manager/master/group 主机测试 |
| `tests/host_cli/test_cli.c` | 新增真实 CLI mode ACK、组成员仲裁、CLI 单位/状态测试 |
| `tests/host/test_master.c` | 新增逐节点 NMT pending 回归测试 |

公开 API：

```c
int  Motion_Init(CanMaster *m, CanGroup *g);
int  Motion_Submit(const MotionRequest *req, uint32_t *request_id);
void Motion_Task(uint32_t now_ms);
int  Motion_GetStatus(MotionStatus *out);
int  Motion_SetZero(uint8_t axis_mask);
int  Motion_Stop(void);
int  Motion_ClearFault(void);

uint8_t Motion_IsActive(void);
uint8_t Motion_IsAxisBusy(uint8_t axis_mask);
uint8_t Motion_NodeIsParticipating(uint8_t node_id);
uint8_t Motion_NodeConfigured(uint8_t node_id);
uint8_t Motion_ManualMotionAllowed(uint8_t node_id);
uint8_t Motion_ManualSdoAllowed(uint8_t node_id);
void    Motion_ManualStopNode(uint8_t node_id);
void    Motion_ManualStopAll(void);
uint8_t Motion_GroupMembersConflict(const uint8_t *members, uint8_t count);
void    Motion_ManualStopGroup(const uint8_t *members, uint8_t count);
```

状态：`IDLE / PREPARING / RUNNING / SETTLING / DONE / CANCELLED / FAULT`。
一次只允许一个活动自动请求；`Submit` 成功只表示受理；忙时返回 `BUSY` 且不覆盖旧目标；`request_id` 单调递增；终态/故障保留到新请求或 `ClearFault`。

## 2. R1–R8 完成情况

### R1 / P1：显式 mode ACK 递增位置代次；直线轴拒绝 WRAP

完成。

- 新增唯一后端入口 `CanMaster_InvalidatePositionRef()`：递增 `position_epoch` 并清 `have_pos/pos_prev_mdeg`。
- BOOTUP、自动模式探测变化、自动/显式 mode 写 ACK 成功均走该入口；`cli_mode_write_done()` 不再只改 `pos_mode/have_pos`。
- Manager 的受理/准备/置零统一要求 `pos_mode == CAN_POS_CONT`；WRAP/UNKNOWN 明确拒绝，不实现 WRAP 分段规划。
- `Motion_SetZero` 拒绝 `mode_pending`。
- 测试：
  - `test_r1_wrap_rejected`：任一成员 WRAP 时整个 XYZ 请求拒绝且无 SET_ANGLE；mode_pending 时置零整体拒绝。
  - CLI `test_mode_ack_invalidates_manager_zero`：真实 CLI `mode` + SDO ACK + 新 TPDO，manager 机械零点失效，后续 Y 请求因 WRAP 拒绝。

### R2 / P1：运行健康监测与只读 SDO 解耦

完成。

- 拆分门禁：
  - 受理/准备：在线、真实反馈年龄、CONT、ENC、故障、mode_pending、SDO 冲突、未完成手动运动。
  - 运行健康：在线、真实反馈年龄、ENC、故障全程检查；ENABLED/PID 仅在使能确认/已启动后要求。
- `request_monitor()` 不再依赖 `fb_stale` 标志，而是每周期用真实年龄检查；已确认使能/已启动轴丢失 ENC/ENABLED/PID 立即 FAULT 并停止全部参与轴。
- `stable_update()` 使用运行健康，不再因运行中的普通 SDO Read 的 `sdo_inflight` 失效；危险写入仍由仲裁拒绝。
- 测试：
  - `test_r2_runtime_health`：Y/Z 运行中分别丢 ENC、ENABLED、PID，立即 FAULT，Y/Z 均收到 DISABLE。
  - `test_r2_real_feedback_age`：`fb_stale` 尚未置位但真实年龄超时，立即 FAULT。
  - `test_r2_read_sdo_does_not_block_stability`：运行中 SDO Read 在途仍可完成稳定判断/到 DONE。
  - 原使能测试继续验证 disabled→enable 准备阶段合法。

### R3 / P1：批量反馈/HB 时间戳不能伪造稳定

完成。

- `handle_tpdo1()` 逐帧计数所有合法 TPDO；只有 tick 更新（或尚无位置参考）的帧才更新可见状态/位置/速度/健康与 `last_fb_ms`。乱序/同 tick 旧帧不覆盖可见样本。
- Manager 用 `tpdo1_count` 差额识别一个 Task 内隐藏多帧：差额不为 1 时清除旧稳定窗口，不跨不可见样本累计。
- 同一 tick 重复样本不推进稳定计时；重复 Task 调用不推进。
- 心跳不再刷新 `last_fb_ms`；HB/TPDO 时间语义分离。
- 测试：
  - `test_r3_batch_hidden_sample_resets`：同一 CAN 批次“坏 TPDO→好 TPDO”不得沿用旧窗口完成。
  - `test_r3_same_tick_duplicate_no_progress`：同 tick 重复样本不推进。
  - `test_r3_hb_does_not_refresh_feedback`：过期 TPDO + 新 HB 不满足到位，直接反馈超时 FAULT。

### R4 / P1：deadline 优先与统一新鲜时刻

完成。

- `request_task()` 在监测/准备/运行前先检查总 deadline；`prepare_task()` 在发目标前再次检查；`run_task()` 在 DONE 结论前再次检查。到期时即使最后稳定样本到达也进入 `TIMEOUT`，不是 DONE。
- `Motion_Task()` 使用 `max(调用时刻, CanPort_TickMs())` 的 wrap-safe 新时刻，覆盖本次 CAN 批次已处理帧时间。
- `node_fresh`、Master HB/FB 超时改用有符号 wrap-safe 年龄；未来 1ms 样本按年龄 0 处理，不因无符号下溢误报超龄。
- 测试：
  - `test_r4_deadline_before_done`：期限后到达的最后稳定反馈得到 TIMEOUT。
  - `test_r4_preparing_deadline_no_target`：PREPARING 超期不发目标。
  - `test_r4_future_rx_tick_not_stale`：未来 1ms RX tick 不误 FAULT。
  - 原后半周期/回绕测试保留通过。

### R5 / P1：按真实组成员仲裁

完成。

- 新增 manager 公共适配接口：`Motion_GroupMembersConflict(members,count)`、`Motion_ManualStopGroup(members,count)`。
- CLI `group init/move/cfg/hb/limit` 按真实 `s_g->members` 与活动请求交集判断冲突；`group stop/reset` 先取消任何重叠自动请求，再执行组操作。
- 非参与节点/组的手动操作仍允许；读状态不被一律禁止。
- 测试（真实 CLI/公开接口）：
  - `test_group_arbitration_actual_members`：组成员 3/4 + Y-only 自动请求，`group move/cfg/hb/limit` 均拒绝；`group reset` 取消重叠请求。
  - `test_group_12_stop_keeps_independent_y`：组 1/2 停机不影响独立 Y 请求。

### R6 / P1：受理/置零识别旧手动运动与排队目标

完成。

- 新增 `node_manual_pending()`：检查 `ctrl_pending/ctrl_repeat/pending_target/stop_pending`、`ctrl_active && !have_sent`、开环 `SET_VEL` 保持。
- `Motion_Submit` 受理前与 `Motion_SetZero` 均拒绝未完成手动运动/排队目标，不静默清标志。
- Manager 自有 ENABLE/保持保活阶段不在“目标提交前全量校验”里误拒绝（受理前已锁冲突入口）。
- 正常 DONE/HOLDING 保活不算手动 pending，下一自动请求可受理。
- 测试：
  - `test_r6_manual_pending_blocks_takeover`：真实 `CanMaster_SendTarget`/`SetOpenLoopDps` 建立排队/速度运动，Submit/SetZero 均拒绝；非参与节点独立运动不阻止 Y-only 请求。
  - 原有 DONE 后新请求测试继续通过。

### R7 / P1：按请求归属的提交证据

完成。

- `CanNode` 新增 ENABLE/SET_ANGLE 分开的最近实际提交时间、运动代次、目标、SEQ；仅 `tx_pump` 真正成功进入硬件邮箱时更新。
- NOP/其他 RPDO 不再覆盖 SET_ANGLE 提交时间；manager 不再用 `last_rpdo_submit_ms` 判断目标。
- Y/Z started 要求：计数变化 + `motion_gen` 匹配 + 目标匹配；X 要求：计数变化 + 组 `seq` 匹配 + 两成员目标匹配。
- 计数比较使用变化判据（`!=`），支持 0xFFFFFFFF→0 回绕。
- 测试：
  - `test_r7_submit_evidence_and_counter_wrap`：计数回绕仍确认启动；多次 NOP 后 SET_ANGLE 提交时间/代次/目标不变。
  - `test_r7_target_waiting_mailbox_not_started`：目标仅软件排队/邮箱失败不算启动。
  - `test_r7_old_evidence_does_not_start`：旧代/其他目标 SET_ANGLE 不使当前 started 置位。
- 边界：TPDO 不带请求号，仍只能提供“提交后新鲜反馈 + 代次/目标 + 稳定窗口”的保证，不宣称从机内部逐包绑定。

### R8 / P1：ClearFault 恢复校验与配置安全

完成。

- `ClearFault` 现在要求：
  - 非活动请求；
  - 无广播/逐节点 NMT 待重试、无节点停止待重试；
  - 相关节点在线、无故障、真实反馈新鲜、ENC_OK、无停止帧排队、无组占用；
  - FAULT/CANCELLED 恢复还要求 `ctrl_active=0`、速度低于阈值（停止确认）。
- 只有条件满足才清除 DONE/FAULT/CANCELLED 终态；保留零点失效与首故障信息直到清除；不自动重跑旧任务。
- 配置耗尽有界显式恢复：`ClearFault` 在条件满足时重置 `s_cfg.failed`，允许重新自动配置，不必整机重启。
- `cfg_idle_task` 仅在 IDLE/DONE 运行；`cfg_start` 跳过未完成手动目标、速度运动、最近 SET_ANGLE 静默期（500ms）内的节点，避免与手动运动交叉改速度。
- 测试：
  - `test_r8_clear_fault_requires_recovery`：节点仍故障、反馈丢失时 ClearFault 拒绝；恢复后成功，旧目标不复活。
  - `test_r8_clear_fault_rejects_stop_pending`：停止帧仍排队时拒绝；补发后成功。
  - `test_r8_config_does_not_touch_manual_motion`：手动排队目标期间不对该节点写 0x200C/0x2005。
  - `test_r8_config_recovery_via_clear`：配置耗尽后不会静默重试；ClearFault 后重新配置成功。

## 3. 单位与机械默认值

- 对外统一 mm；`axis` CLI 保持 cm，CLI 适配层乘 10。
- X = 节点 1 + 2（v1.4 组 1）；Y = 节点 3；Z = 节点 4。
- 导程 2 mm/rev；`mdeg_per_mm = 360000 / 2 = 180000`。
- 方向：X=-1，Y=-1，Z=+1（沿用当前实机取反结果）。
- 各电机独立原点；仅 CONT 模式支持直线 mm 定位与置零。
- 默认安全范围沿用旧 CLI（非实测行程）：X/Y `0..10000 mm`，Z `-10000..10000 mm`。
- 自动配置：`0x200C=2000`、`0x2005=1440`，不自动写 `0x2305`；ACK 成功才算配置。

## 4. 完成判断边界

区分并分别处理：

1. `Submit` 受理；
2. 自动配置/使能确认；
3. 目标软件入队；
4. `tx_pump` 实际成功进入硬件邮箱（带命令、时间、代次/目标/SEQ）；
5. 提交后的新 TPDO（真实接收 tick 前进）；
6. 位置误差/速度/ENABLED/PID/ENC 持续满足稳定窗口，至少两个独立样本；
7. 所有所选轴稳定才 DONE。

仅使用 `INPOS`、组 `COMPLETE`、`ctrl_pending==0`、`ctrl_tx` 增加都不能宣布完成。X 使用本次组 `seq` 与两成员目标/反馈；不复用旧组 COMPLETE。X 先到位而 Y/Z 仍在动时整请求保持忙。

## 5. 测试结果（最终真实执行）

| 套件 | 结果 |
|---|---|
| `tests/host/run_tests.ps1`（master + group） | `checks=284 failures=0` |
| `tests/host_port/run_port_tests.ps1` | `checks=112 failures=0` |
| `tests/host_uart/run_uart_tests.ps1` | `checks=88 failures=0` |
| `tests/host_cli/run_cli_tests.ps1`（真实 CLI+UART+master+group+manager） | `checks=184 failures=0` |
| `tests/host_motion/run_motion_tests.ps1`（真实 manager/master/group） | `checks=518 failures=0` |
| 合计 | `1186 checks / 0 failures` |

第 1 轮的 870 项回归全部保留；新增/加强用例覆盖 R1–R8。测试均调用真实生产入口，未复制 manager 实现。

## 6. ARM 构建与符号

- 构建目录：`build/opencode_UPPER_Debug`
- 工具链：STM32Cube bundle `cmake` / `ninja` / `gnu-tools-for-stm32`
- 产物：`build/opencode_UPPER_Debug/stm32_CAN_UPPERMACHINE_f407ver.elf`
- 内存：
  - RAM `21096 B / 128 KB = 16.09%`
  - FLASH `104732 B / 512 KB = 19.98%`
  - `arm-none-eabi-size`：`text=104256 data=468 bss=20624`
- 符号：
  - `CAN1_TX_IRQHandler`：`080050ac T`（强符号，非 weak）

## 7. 纠正第 1 轮过强声明

- 第 1 轮“带代次的提交证据”当时只有累计计数，`last_rpdo_submit_ms` 会被 NOP 覆盖；本轮已改为按命令、时间、motion_gen、目标/SEQ 归属记录。报告不再声称旧实现已具备该保证。
- 第 1 轮未拒绝 WRAP；本轮直线 mm 定位/置零仅接受已确认 CONT，WRAP 明确拒绝。
- 第 1 轮运行健康复用准备门禁，运行中只读 SDO 会干扰稳定判断；本轮已拆分。
- 第 1 轮 batch 内多帧只看到最后样本，可能跨隐藏坏样本累计稳定；本轮已用计数差额保守重置。
- 第 1 轮 ClearFault 未验证恢复；本轮已按真实节点/停止/反馈条件校验，并提供配置耗尽的有界显式恢复。
- 前文所有完成声明仅代表主机测试与 ARM 构建，不代表实机验证。

## 8. 已知边界与未实机项

- 未烧录、未上总线运行；不宣称仿真等价实机。
- TPDO 无请求号，无法证明从机内部逐包绑定；完成保证为“实际提交 + 提交后新鲜反馈 + 代次/目标 + 稳定窗口”。
- X 仍使用 v1.4 组 READY/COMMIT 同步，不声称 XYZ 公共插补或同时到达。
- 未实现视觉数组协议、拼图取放状态机、Roll 节点 5、吸合 GPIO/专用 CAN 包。
- 默认行程范围沿用旧 CLI 安全截断，不是已验证机械行程。
- 自动配置失败 3 次后锁定；需 `ClearFault` 或节点重启后重新自动配置。
- 最近 SET_ANGLE 后 500ms 静默期用于避免运动中改参数；极慢/长行程仍依赖真实速度与反馈健康判断。
