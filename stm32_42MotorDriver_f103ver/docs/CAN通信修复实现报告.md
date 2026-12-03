# CAN 通信修复实现报告

日期：2026-11-04。实现模型：opencode-go/deepseek-v4.1-flash（high）。范围仅限 CAN 从机（F103）与 F407 主机通信层、必要中断入口和 host 回归；底层 PID/MT6701/STEP/TMC2209/I2C/HAL/CubeMX/链接脚本未继续改动。未提交、未烧录、未做硬件波形或真实总线验证。

## 一、本轮收尾修复

### 0. P0 主机 CAN1_TX 中断入口

- `stm32_CAN_UPPERMACHINE_f407ver/Core/Src/stm32f4xx_it.c` 的 `USER CODE BEGIN 1` 内新增强定义 `CAN1_TX_IRQHandler()`，调用 `HAL_CAN_IRQHandler(&hcan1)`。
- 双工程构建后用 `arm-none-eabi-nm -n` 核对：
  - 主机 `CAN1_TX_IRQHandler` 为 `T 0x08004dd8`，`Default_Handler` 为 `T 0x08005244`，地址不同。
  - 从机 `USB_HP_CAN1_TX_IRQHandler` 为 `T 0x080060ac`，`Default_Handler` 为 `T 0x08006528`，地址不同。
- 该验证只证明符号入口存在且不是默认死循环，不等同于硬件中断实测。

### 1. 本地故障立即停机回归

`Core/Lib/motor_can.c` 的 `MotorCAN_RaiseFault()`：

- 编码器/I2C/位置类故障进入本地锁存分支时立即调用 `mcan_emergency_stop()`（关闭 PID、停止 STEP），并清 `g_pending_valid`。
- 通信类故障仍只登记，由 `MotorCAN_Task()` 按 PTP/组运行模式决定是否停机，未恢复“所有故障无条件停机”。
- 组内本地故障同步置 `g_group_fault`。
- `MotorCAN_Init()` 显式清除本地锁存、组故障和 Bus-Off 边沿，避免重新初始化后继承旧锁存。
- 新增 host 测试：实际使能并启动 STEP 后分别注入 `MCAN_FAULT_ENC_DATA`、`MCAN_FAULT_POS_ERR`，断言 PID 立即关闭、STEP 立即停止、门禁拒绝后续 `SET_ANGLE`。

### 2. 中文注释编码恢复

- 依据 `D:/stm32project/STM32_2026E/opencode-can-baseline.txt` 指向的 `slave-Core/Lib/motor_can.c` 备份恢复受损注释。
- 只替换注释内容，代码行未改；用去注释后的代码行对比得到 `1159` 行对 `1159` 行、`0` 个差异 hunk。
- 恢复后文件为 UTF-8（保留 BOM），`U+FFFD` 计数为 0；新增说明均按正常 UTF-8 写入。
- 无法由备份精确对齐的少量新注释按原意手工重写（如 `mark_time`、`MotorCAN_Task` 时间快照说明）。
- 主机 CAN 文件检查无 `U+FFFD`、无典型乱码序列，未做整文件忽略错误转码。

### 3. 测试脚本编译失败处理

四个 `run_*.ps1` 均在 `gcc` 后检查 `$LASTEXITCODE`，编译失败立即退出，不会运行旧 exe。测试 exe 改为写入系统临时目录的唯一文件名（含 `$PID`），删除前用 `[IO.Path]::GetFullPath()` 解析并确认位于临时目录内，再按字面路径删除；不再覆盖或删除仓库内旧测试产物。

## 二、前序阻断项处理结果

1. **从机 HAL 邮箱映射**：`can.c` 用 `tx_mb_index()` 将 HAL 返回的 `1/2/4` 位掩码映射为 `0/1/2` 索引；`HAL_CAN_AddTxMessage` 与槽元数据填写处于同一短临界区，避免完成中断先于元数据。
2. **从机重试/取消策略**：重试预算随 `CanTxItem.retry` 保存，上限 `CAN_TX_MAX_RETRY`；STOP/PREOP/Reset/Bus-Off 调用 `CAN_TxCancel()`/`CAN_TxAbortAll()` 丢弃旧 ACK、TPDO 和过期 EMCY，避免恢复后发送过期应答。新增真实 `can.c` 测试覆盖掩码映射、提交竞争、重试预算、逐邮箱超时和取消。
3. **主机 SDO 逐事务确认**：删除全局 `sdo_sent_count`，每代请求分配唯一 `token`；`tx_pump` 只确认令牌匹配且仍排队的请求。排队态与已发送态分离，未进邮箱不启动响应超时；超时/取消会移除该代尚未提交的软件排队项。Bus-Off 以 `CAN_SDO_BUSY` 结束在途 SDO。新增多节点、队满延迟、重试预算和 Bus-Off 取消测试。
4. **主机逐邮箱 watchdog**：`CanPort` 为 3 个邮箱分别记录 `used/tag/since_ms`；完成、中止和 ALST/TERR 分别释放对应槽；`CanPort_TxWatchdog()` 只中止真正超过 100 ms 的邮箱，不再以“总线上一直有健康流量”误判单请求卡死。新增真实 `can_bus_port.c` 测试。
5. **真实传输层测试**：新增 `tests/host_can/`（真实 `can.c` + HAL fake）和 `tests/host_port/`（真实 `can_bus_port.c` + HAL fake），不复制实现。
6. **时间基准/序号/组语义**：从机消费积压帧使用 ISR 到达 tick；COMMIT 应用前校验 pending 过期；STAGE 拒绝旧序号并支持回绕；ABORT 仅在 `seq == pending seq` 时取消本事务；主机 HB/FB 独立评估；组 RUNNING 校验使能/PID/编码器/故障状态。

## 三、测试结果（本轮最终源码）

全部为 host 回归，无硬件参与：

| 组 | 命令 | 断言数 | 失败 |
|---|---|---:|---:|
| 从机协议/组/故障 | `stm32_42MotorDriver_f103ver/tests/host/run_tests.ps1` | 206 | 0 |
| 真实从机 can.c | `stm32_42MotorDriver_f103ver/tests/host_can/run_can_tests.ps1` | 68 | 0 |
| 真实主机 port | `stm32_CAN_UPPERMACHINE_f407ver/tests/host_port/run_port_tests.ps1` | 39 | 0 |
| 主机协议/组/SDO | `stm32_CAN_UPPERMACHINE_f407ver/tests/host/run_tests.ps1` | 102 | 0 |

合计 415 项断言，0 失败。测试数量与最终源码一致。

## 四、双工程 ARM 构建

工具链：STM32Cube bundle `gnu-tools-for-stm32 14.3.1+st.2`，CMake `4.3.1+st.1`，Ninja `1.13.2+st.1`；构建目录 `build/opencode_CAN_Debug`，`CMAKE_BUILD_TYPE=Debug`。

| 工程 | ELF | RAM | FLASH |
|---|---|---:|---:|
| F103 从机 | `stm32_42MotorDriver_f103ver.elf` | 12576 / 20480 B (61.41%) | 60980 / 65536 B (93.05%) |
| F407 主机 | `stm32_CAN_UPPERMACHINE_f407ver.elf` | 19056 / 131072 B (14.54%) | 78820 / 524288 B (15.03%) |

F103 FLASH 已接近容量上限（3.95 KB 余量），后续增加功能需先评估空间。

## 五、主要变更文件

从机 F103：

- `Core/Lib/can.c`、`Core/Lib/can.h`：邮箱位掩码映射、提交/槽元数据临界区、逐事务重试预算、逐邮箱 watchdog、按标签取消/全部中止。
- `Core/Lib/motor_can.c`：本地故障立即停机、NMT/组停止取消旧应答、Bus-Off 清队列、EMCY 在途恢复、ABORT 事务匹配、注释恢复。
- `Core/Lib/motor_can.h`：host 测试序号注入接口（仅 `MOTOR_CAN_TEST`）。
- `tests/host/*`、`tests/host_can/*`：协议/故障回归和真实 can.c 传输层回归。

主机 F407：

- `Core/Lib/can_bus/can_bus_port.c/.h`：逐邮箱驻留计时、`CanPort_SendTagged`、完成/中止/错误回调释放、Bus-Off 中止。
- `Core/Lib/can_bus/can_master.c/.h`：SDO 唯一令牌确认、排队/已发状态分离、取消该代排队项、Bus-Off SDO 结束。
- `Core/Src/stm32f4xx_it.c`：`CAN1_TX_IRQHandler` 强定义。
- `tests/host/*`、`tests/host_port/*`：协议/SDO 回归和真实 port 层回归。

## 六、实际限制与未覆盖项（不宣称已解决硬件掉线）

1. **未做硬件验证**：无波形、无真实总线掉线复现、无仲裁/错误帧注入实测；不能宣称真实掉线已消除。
2. **ISR 内仍有有界队列操作**：从机发送中止回调会经 `tx_requeue_slot()` 调用 `tx_enqueue_item()`，可能执行合并、删除或驱逐；操作有界但并非纯指针入队。未测量最坏关中断/ISR 执行时间。
3. **全关键帧队满时 STOP 无专用保留槽**：关键命令可驱逐普通 NOP/非关键项；若队列全部是关键帧，`STOP/ENABLE` 仍可能返回失败，需上层重试或 Reset。
4. **无线上事务 ID**：SDO 响应只能按节点/index/sub/命令类型匹配；同一节点同一对象的迟到响应无法与本次重试从协议上区分。
5. **主机被 watchdog 中止的帧不会自动重发**：采用“硬件自动重传 + 逐邮箱超时中止”策略；被中止的单帧不会由 port 层恢复，组 STAGE/COMMIT 依靠组层周期重试，STOP/ENABLE 等单发关键帧仍存在丢失窗口。
6. **`max_gap_ms` 仍表示软件入队间隔**，不是线上实际发送间隔；`tx_done` 只代表 TXOK。
7. **8 节点 Reset/Start 顺序**仅有 host 模拟覆盖，未做 8 台实机并发确认；Reset 事务依赖心跳/反馈异步确认，实机时序余量未测。
8. **Bus-Off 恢复**依赖 HAL `AutoBusOff` 与重新入队；未验证错误计数器场景下的长期恢复行为。
9. **注释恢复的残留**：`motor_can.c` 代码等价性已用去注释对比确认，但少数新增说明为按原意重写，不是逐字备份原文；未对其他历史文档做全仓转码。
