# CAN 总线管理机制架构文档（上位机 / STM32F407）

> 状态：**当前实现版**（按最新代码重写；历史设计过程见 git 提交记录）
> 日期：2026-10-23
> 协议基准：从机 `CAN_Protocol.md` **v1.3** + `CAN_Synchronization_Architecture_Proposal.md` **v1.4 同步扩展（阶段 1）**
> 代码位置：`Core/Lib/can_bus/`（含 `can_group.c/.h`）+ `Core/Lib/uart.c`
> 目标：一套**与业务解耦、可整包移植**的 CAN 主站管理机制

---

## 1. 概述

本工程是 42 电机 CAN 总线的**上位机（主站）**：

- 管理 4 个从机节点（节点 1~4），每节点独立的心跳、反馈、SDO、故障与状态机；
- 周期下发控制帧（只在目标变化时发 `SET_ANGLE`，其余时间发 `NOP` 保活）；
- 接收 `TPDO1` 实时反馈、`EMCY` 故障、心跳；
- 通过 `SDO` 在线读写参数（PID、细分、profile、软限位、命令模式、链路超时等）；
- 提供 USART1 调试命令行与总线诊断。

核心设计原则：

1. **主站不逐周期计算位置**：目标只在变化时下发一次，从机 PID 自己闭环；主站只做保活与监管。
2. **协议无关的核心 + 电机语义 profile + 平台 port**，换 MCU / 换设备只改对应层。
3. **全静态内存、非阻塞**：ISR 只搬帧，解析/调度/SDO 都在 `CanMaster_Task()` 中推进。
4. **安全优先**：反馈中断只告警不切断控制；心跳丢失 / Bus-Off 才停控；从机侧 200ms 看门狗兜底。
5. **v1.3 物理单位**：速度 `°/s`、加速度 `°/s²`，细分只影响从机内部脉冲换算。

---

## 2. 协议基线（v1.3）

### 2.1 标识符与报文

`COB-ID = 功能码(4bit) << 7 | 节点号(7bit)`，500 kbps，11-bit 标准帧，小端。

| 功能码 | COB-ID | 方向 | 报文 |
|---|---|---|---|
| 0x0 | `0x000` | 主→广播 | NMT |
| 0x1 | `0x080` | 主→广播 | SYNC |
| 0x1 | `0x080+ID` | 从→主 | EMCY |
| 0x3 | `0x180+ID` | 从→主 | TPDO1 |
| 0x4 | `0x200+ID` | 主→从 | RPDO1 |
| 0x5 | `0x280+ID` | 从→主 | TPDO2 |
| 0x6 | `0x300+ID` | 主→从 | RPDO2 |
| 0xB | `0x580+ID` | 从→主 | SDO 响应 |
| 0xC | `0x600+ID` | 主→从 | SDO 请求 |
| 0xE | `0x700+ID` | 从→主 | 心跳 |

### 2.2 单位（v1.3）

| 物理量 | 单位 | 编码 |
|---|---|---|
| 角度 | 0.001°（mdeg） | PDO `int32`；单圈 0~359999 或连续角 |
| 速度命令 | **°/s** | RPDO1 CMD02：`int32` 0.001 °/s；RPDO2：`int16` 0.1 °/s |
| 加速度 | **°/s²** | SDO `f32` |
| TPDO1 角速度 | v1.3: 0.01 °/s；**v1.4: 0.1 °/s**（量程 ±3276.7°/s） | `int16` |
| 位置误差 | 0.01° | TPDO2 `int16` |

> 不再用步频换算 `max_speed`；`rpm → °/s` 直接 `rpm × 6`。

### 2.3 RPDO1（主→从，8B）

```
Byte0    CMD
Byte1-4  int32 参数 (LE)
Byte5-6  uint16 SEQ
Byte7    FLAG (bit0=立即使能)
```

| CMD | 含义 | Byte1-4 |
|---|---|---|
| 0x00 | NOP / 保活 | — |
| 0x01 | 设目标角 | int32 mdeg（单圈 mod 360000 / 连续原样） |
| 0x02 | **纯开环速度** | int32 **0.001 °/s**（带符号） |
| 0x03 | 使能 + 锁定当前角 | — |
| 0x04 | 停止 + 失能 | — |

### 2.4 TPDO1（从→主，默认 10 ms）

```
Byte0-1  uint16 状态字
Byte2-5  int32 当前角 0.001°
Byte6-7  int16 角速度 0.01 °/s
```

状态字位：0 ENABLED、1 PID_ACTIVE、2 IN_POSITION、3 FAULT、4 ENC_OK、5 CAN_ONLINE、6 TARGET_SET、7 BUS_OFF、8-11 PID 状态机：

```
0=DISABLED 1=MOVING 2=APPROACHING 3=SETTLING 4=HOLDING
```

### 2.5 SDO / 心跳 / NMT

- SDO：`0x600+ID` 请求，`0x580+ID` 响应；读 `0x40`，写 1/2/3/4 字节 `0x2F/0x2B/0x27/0x23`；中止码 `0x06020000/0x06090011/0x06010002/0x06090030/0x06070010`。
- 心跳：`0x700+ID`，状态 `0x00 BOOTUP / 0x04 STOPPED / 0x05 OPERATIONAL / 0x7F PRE-OP`。
- NMT：`0x000`，`Byte0 命令`，`Byte1 目标节点`（0=全部）。

### 2.6 v1.3 新增 OD

| Index | 名称 | 类型 | 说明 |
|---|---|---|---|
| 0x2107 | profile | u8 | 0=云台 1=龙门；写入会先停机、切细分/参数（RAM） |
| 0x2108 | soft_min | i32 | 软下限 0.001° |
| 0x2109 | soft_max | i32 | 软上限 0.001° |
| 0x210A | soft_en | u8 | 软限位使能 |
| 0x210C | cmd_mode | u8 | 0=PTP 1=TRACKING |
| 0x2305 | link_timeout | u16 | 任意主机帧超时（默认 1000ms） |

原有：`0x2005 max_speed`（0~3600 °/s）、`0x2006 max_accel`（0~360000 °/s²）、`0x200A stiction`（°/s）、`0x200B settle_time`、`0x200C vel_meas_clamp`、`0x200D comp_max_err`、`0x200E hold_vel_thresh`。

### 2.7 分级看门狗

- **控制帧超时**（`0x2303`，默认 200ms）：只认 RPDO1/RPDO2/SYNC；超时停脉冲 + 禁 PID + EMCY `0x4002`（TRACKING）。
- **链路超时**（`0x2305`，默认 1000ms）：任意主机帧超时 → `CAN_ONLINE=0` + EMCY `0x4002`；**PTP 模式只上报，不打断已锁存运动**。

---

## 3. 分层架构

```
┌──────────────────────────────────────────────────────────────┐
│ app / CLI                                                    │
│  main.c 节点表 · can_cli.c 命令解析 · 外环/轨迹(后续)          │
└───────────────▲──────────────────────────────▲───────────────┘
                │ 回调/查询                     │ API 调用
┌───────────────┴──────────────────────────────┴───────────────┐
│ can_master.c/.h                                              │
│  节点注册表 · 状态机 · 心跳/反馈监管 · PDO 调度 · SDO 客户端   │
│  EMCY · 双模式/版本/profile 握手 · 自愈 · 开环速度             │
├──────────────────────────────────────────────────────────────┤
│ can_bus.h（COB-ID/字节序）  motor_profile.c/.h（电机语义）    │
├──────────────────────────────────────────────────────────────┤
│ can_bus_port.c/.h                                            │
│  bxCAN 位时序/过滤/中断/RX 环形队列/单次发送/总线统计          │
└───────────────────────────▲──────────────────────────────────┘
                            │ HAL
                     STM32F407 bxCAN / USART1 DMA
```

### 3.1 文件职责

| 文件 | 职责 |
|---|---|
| `Core/Lib/can_bus/can_bus_port.c/.h` | 平台层：位时序自动计算、功能码块过滤、RX 环形队列、单次发送、Bus-Off/错误统计 |
| `Core/Lib/can_bus/can_bus.h` | COB-ID/NMT/SDO 宏 + 小端编解码内联 |
| `Core/Lib/can_bus/motor_profile.c/.h` | 42 电机语义：RPDO 命令、状态字、故障码、OD、角度换算、PDO 编解码、版本常量 |
| `Core/Lib/can_bus/can_master.c/.h` | 主站核心：节点表、状态机、心跳/反馈、调度、SDO、EMCY、握手、自愈、速度/方向/开环 |
| `Core/Lib/can_bus/can_group.c/.h` | v1.4 组同步：组成员/组号/序号、PREPARING→READY→COMMIT→RUNNING、组停、同步误差记录 |
| `Core/Lib/can_bus/can_cli.c/.h` | USART1 调试命令行 |
| `Core/Lib/can_bus/can_bus_config.h` | 队列深度、超时、波特率、节点容量等工程配置 |
| `Core/Lib/uart.c/.h` | 通用串口库：DMA 环形收 + 链式发 |
| `Core/Src/main.c` | 节点表、初始化顺序、主循环 |

---

## 4. 初始化与运行时

### 4.1 初始化顺序

```
MX_GPIO_Init / MX_DMA_Init / MX_CAN1_Init / MX_USART1_UART_Init
        │
CanMaster_Init(&g_can, &port_cfg, g_can_nodes, N, &cb, 0)
        │  CanPort_Init：HAL_CAN_Init(500k 自动位时序)
        │  → 功能码块过滤 → HAL_CAN_Start → 中断使能
        │
UART_Init(); UART_Open(UART_P1); CanCli_Init(&g_can)
        │
主循环: UART_Task(); CanMaster_Task(&g_can, HAL_GetTick());
```

### 4.2 接收路径

```
CAN1_RX0 ISR → HAL_CAN_RxFifo0MsgPendingCallback
    → 逐帧搬入 CanPort.rx[] 环形队列 (单生产者)
CanMaster_Task → CanPort_Poll
    → 按功能码分发:
        HB     → handle_hb
        TPDO1  → handle_tpdo1 (位置展开/状态/自愈)
        TPDO2  → handle_tpdo2 (诊断, 语义 0.1°/s)
        EMCY   → handle_emcy (fault/reg, 锁存 lastemcy)
        TSDO   → handle_sdo_resp (匹配请求/中止码/回调)
```

### 4.3 发送路径

```
CanMaster API / 调度器
    → TX 优先级队列 (CTRL > SDO > NMT, 深度 16)
CanMaster_Task → tx_pump
    → CanPort_Send → HAL_CAN_AddTxMessage
```

- `AutoRetransmission = DISABLE`（单次发送）：失联节点不会因无限重传拖垮总线；SDO 用软件重试。
- `AutoBusOff = ENABLE`：硬件自动恢复 Bus-Off。

### 4.4 节点状态机

```
OFFLINE ──心跳(0x00/0x05)──► BOOTUP/OP
   ▲                              │ 心跳超时(3×HB)/Bus-Off
   └────────── LOST ◄─────────────┘
OP ──TPDO1 超时──► 仅 stale=1 告警 (保持 RPDO 下发)
任意 ──EMCY 非零──► 记录 fault_code/fault_reg (不强制停控)
```

- 心跳超时（默认 3×1000ms）→ `LOST` + 停控；
- 反馈超时（默认 10×10ms=100ms）→ 只置 `fb_stale`，**不切断控制**；
- 节点重启（心跳 BOOTUP）→ 清目标/发送/探测状态，重新握手。

---

## 5. 关键机制

### 5.1 控制模型：目标锁存 + NOP 保活（核心）

主站**不逐周期计算位置**：

1. 应用调用 `CanMaster_SendTarget()` / `MoveTurns()` / `MoveTurnsRpm()` 设定目标；
2. 目标变化时发 `SET_ANGLE` 首帧 + 2 次重发（抗丢帧）；
3. 其余每个控制周期（10ms）发 `CMD_NOP` 保活；
4. 从机 PID 自己加速/闭环到目标；主站仅在 `TPDO1` 看到 `PID_ACTIVE=0` 且仍有目标时，连续 5 帧后**自愈重发目标**。

> 早期版本每 10ms 重发 `SET_ANGLE`，会反复调用从机 `MotorPID_SetTarget()` 复位加速度斜坡（`vel_ref=0`），导致电机爬行；现已修正。

关键字段（`CanNode`）：

- `ctrl_active`：是否周期发送；
- `ctrl_target_mdeg`：最终目标（连续角框）；
- `ctrl_pending / ctrl_repeat / have_sent`：目标发送状态；
- `pid_off_cnt`：自愈计数；
- `tx / last_cmd / maxgap / lastemcy`：诊断。

### 5.2 双模式（WRAP / CONT）

启动握手：

1. SDO 读 `0x2105` 位置模式；
2. 若从机支持且 `want_cont=1`，写 `0x2105=1`（连续多圈）；
3. 不支持（老固件）→ `WRAP`，由主站用 `Motor_WrapDiffMdeg()` 把 TPDO1 单圈角展开为连续角，下发时再 `Motor_WrapMdeg()` 折回单圈。

### 5.3 版本 / Profile 握手

每个节点进入 `OP` 后按顺序：

1. 位置模式探测（`0x2105`）；
2. 协议版本探测（`0x1018.3`，期望 `0x00010003`）；
3. 如果 `CanNodeConfig.want_profile <= 1`，写 `0x2107`（0=云台 1=龙门）。

> 从机复位会回到编译期默认 profile（云台），主站自动写 profile 避免"复位后变慢/推不动"。

### 5.4 SDO 客户端（异步）

- 请求队列深度 8，**每节点单条在途**；
- 超时 50ms，重试 3 次；
- 支持读 1/2/4 字节、写 1/2/4 字节、中止码映射；
- 读回调 `CanSdoDone`；CLI 的 `rd/rf/wf/wb/w16` 均走此客户端；
- SDO 只写 RAM；掉电/切 profile 会恢复从机表。

### 5.5 速度 / 方向 / 开环

- `cw/ccw <id> <n> [rpm]`：相对圈数，`cw` 为负、`ccw` 为正；
- `move <id> <signed_turns> [rpm]`：带符号相对圈数；
- `rpm`：v1.3 下 `dps = rpm×6`，通过 SDO 写从机 `0x2005 max_speed`，写确认后再下发目标；v1.2 回退为步频换算；
- `ol <id> <deg/s>`：RPDO1 `CMD=0x02` 纯开环（从机 `MotorPID_Disable` + 直接步进速度），主站继续发 NOP 保活；`0` 为停；
- `pos <id> <deg>`：绝对目标（连续坐标）。

### 5.6 故障 / EMCY / Bus-Off

- EMCY 解析 fault_code / fault_reg / 状态 / I2C 错误计数；
- `lastemcy_*` 锁存最近一次非零故障，便于事后排查；
- 主站以 `fault_reg` 位图判断故障集合，`fault_code` 仅展示；
- Bus-Off：停止所有 PDO、节点置 LOST、计数；恢复后等心跳再逐步恢复。

### 5.7 v1.4 组同步（阶段 1：GROUP_PTP）

> 依据 `CAN_Synchronization_Architecture_Proposal.md`；从机需 v1.4 固件（当前从机仍是 v1.3，组同步会被能力门控拒绝）。

协议扩展：

- 版本 `0x1018.3 = 0x00010004`；
- RPDO1 `FLAG bit1 = STAGE_SYNC`：只缓存目标，不立即执行；
- `SYNC 0x080` 负载 `DLC=4`：`{group_id, seq(u16), action}`，
  `action 0x01 COMMIT / 0x02 ABORT / 0x03 GROUP_STOP`；
- `SYNC_ACK 0x380+ID` 负载 `DLC=4`：`{group_id, seq, status}`，
  `status 0 REJECTED / 1 READY / 2 COMMITTED / 3 RUNNING / 4 STOPPED / 5 FAULT`；
- 新 OD：`0x2110 group_id`、`0x2111 sync_capability`、`0x2112 group_sync_timeout_ms`；
- TPDO1 角速度量程改为 `int16 × 0.1 °/s`；
- 主站 RX 过滤新增功能码 `0x7`（`0x380+ID`）。

主站流程（`can_group.c`）：

1. `group init <gid> <id...>` → 成员表 + 异步写 `0x2110`；
2. `group move <id> <turns> ...` → 计算各成员连续目标 → `PREPARING`，
   逐节点发 `SET_ANGLE + STAGE_SYNC + 同 seq`；
3. 收齐所有 `SYNC_ACK=READY` → 广播 `SYNC COMMIT` → `RUNNING`；
4. 运行期监测心跳/EMCY/TPDO stale；全部 HOLDING → `COMPLETE`；
5. 任一故障/超时/同步误差硬超限 → `GROUP_STOP` + 每节点单轴 STOP → `FAULT`
   （需 `group reset`）。

门控：

- 仅当成员 `ver ≥ 0x00010004`、`0x2111` 能力非零、`0x2110` 配置成功、在线且无故障时，
  `group move` 才允许；
- 任一 v1.3 节点 → 组同步禁用；普通单轴 `move/pos/ol` 不受影响；
- `GROUP_TRACKING`（公共轨迹/交叉修正）尚未实现，当前只做 GROUP_PTP 与 `e_sync` 记录。

CLI：

```
group init <gid> <id...>
group move <id> <turns> ...
group status
group stop
group reset
group cfg
group limit <mdeg>
```

---

## 6. 配置与移植

### 6.1 工程配置（`can_bus_config.h`）

| 宏 | 值 | 说明 |
|---|---|---|
| `CAN_BUS_RX_RING` | 64 | RX 环形队列 |
| `CAN_MASTER_MAX_NODES` | 8 | 节点表容量 |
| `CAN_MASTER_TX_QUEUE` | 16 | 发送优先级队列 |
| `CAN_MASTER_SDO_DEPTH` | 8 | SDO 槽 |
| `CAN_MASTER_SDO_TIMEOUT_MS` | 50 | SDO 单次超时 |
| `CAN_MASTER_SDO_RETRIES` | 3 | 重试次数 |
| `CAN_APP_PCLK_HZ` | 42 MHz | CAN1 所在 APB1 |
| `CAN_APP_BITRATE` | 500000 | 总线速率 |
| `CAN_APP_SLAVE_START_BANK` | 14 | F4 双 CAN：CAN2 起始 bank |

### 6.2 节点表（`Core/Src/main.c`）

```c
{ id, name, hb_ms, fb_ms, ctrl_ms, hb_to, fb_to, want_cont, want_profile }
{  1, "M1", 1000, 10, 10, 0, 0, 1, 0xFF },  /* 不强制 profile */
{  2, "M2", 1000, 10, 10, 0, 0, 1, 0xFF },
{  3, "M3", 1000, 10, 10, 0, 0, 1, 0xFF },
{  4, "M4", 1000, 10, 10, 0, 0, 1, 1    },  /* 龙门 */
```

### 6.3 移植到其他工程

1. 拷贝 `Core/Lib/can_bus/` 与 `uart.c/.h`；
2. 根 `CMakeLists.txt` 加源与 include；
3. CubeMX：CAN 引脚/时钟/NVIC、USART1 DMA（RX Circular / TX Normal）；
4. 改 `can_bus_config.h`（PCLK/波特率/队列）；
5. 改 `main.c` 节点表与初始化；
6. 编译、上板联调。

平台后端只依赖 `can_bus_port.h`；换 FDCAN 时另写一份后端即可，core/master 不动。

---

## 7. F407 适配要点

### 7.1 位时序

- CAN1 在 APB1 = **42 MHz**；
- 500 kbps：`Prescaler=6, BS1=11TQ, BS2=2TQ, SJW=1TQ` → `42MHz/6/14 = 500k`，采样点 85.7%；
- port 层另做自动计算兜底（从 `pclk+bitrate` 选择整数分频与最接近 87.5% 的采样点）。

### 7.2 过滤器

- **功能码块掩码**，不按节点精确匹配：
  - bank0 功能码 0x1（EMCY/SYNC）、bank1 0x3（TPDO1）、bank2 0x5（TPDO2）、bank3 0xB（TSDO）、bank4 0xE（HB）；
  - `FilterIdHigh=(func<<7)<<5`，`FilterMaskIdHigh=0x780<<5`，32-bit mask 模式；
- 节点号匹配在软件层；F407 14 个 bank 足够，扩展节点不受 bank 限制。

### 7.3 发送与中断

- 3 个 TX 邮箱；单次发送；TX 队列按 `CTRL > SDO > NMT` 排空；
- CAN1_RX0/SCE 中断优先级 2；
- `HAL_CAN_RxFifo0MsgPendingCallback` 只搬帧；解析在主循环。

### 7.4 USART1 调试口

- 115200-8N1，DMA 环形收 + TX DMA 链式发；
- 逐字节帧回调组行；`UART_Task()` 是唯一 RX 消费者，避免双消费者丢命令。

---

## 8. 线程/时序模型

| 任务 | 周期 | 说明 |
|---|---|---|
| CAN RX ISR | 事件 | 搬帧到环形队列，极短 |
| `CanMaster_Task` | 主循环 | 收帧分发、超时、握手、控制调度、SDO、TX 排空 |
| `UART_Task` | 主循环 | RX 字节 → CLI 组行/解析 |
| 从机 PID | 5ms | 从机内部；主站不参与 |
| 控制/反馈 | 10ms | RPDO1（目标/NOP）、TPDO1 |
| 心跳 | 1000ms | 从机 → 主站 |

---

## 9. 调参（龙门 / 1/8 实测）

从机 `motor_profile.c` 的 `k_gantry` 已按电机 4 实机整定：

| 参数 | 值 |
|---|---|
| microstep | **8** |
| kp / ki / kd | **15.0 / 0 / 0.703** |
| max_speed | **1800 °/s** |
| max_accel | 10800 °/s² |
| deadband_enter / exit | **0.45 / 0.5 °** |
| stiction_comp | **50 °/s** |
| comp_max_err | **10 °** |
| vel_meas_clamp | **3000 °/s** |
| settle_time / hold_vel | 0.1 s / 2.0 °/s |

实测（电机 4，v1.3）：

- 3 圈：**1.54s**，巡航 **1868°/s**，末误差 **0.048°**，HOLDING；
- 30° 阶跃：残差 0.1~0.3°，HOLDING；
- 2400/3000°/s：扭矩不足，掉速/走不完 → **1/8 实用上限 1800°/s**；
- 1/16 对比：3 圈 2.17s，末误差 0.09°。

> 1/8 一步 = 0.225°，死区必须 ≥0.45°；`vel_meas_clamp` 必须 ≥1.2× 实际最高速，否则 D 项被削平。

---

## 10. 调试流程

### 10.1 上电自检

```
nodes
scan
node 4
can
```

- `nodes`：4 台应 `OP`、`mode=CONT`、`fault=0`；
- `node 4`：`ver=0x00010003`、`pstate`；
- `scan`：未注册心跳 ID（排查节点号）；
- `can`：`drop=0 err=0 busoff=0`，`tec/rec` 接近 0。

### 10.2 龙门参数与运动

```
profile 4 1        # 主站启动已自动写; 手动亦可
rd 4 2001          # 应为 8 (1/8)
rf 4 2005          # 1800 °/s
rf 4 2007          # 0.45
rf 4 200A          # 50
vmax 4 1800
move 4 3           # 3 圈, ~1.5s
move 4 0.0833333   # +30° 阶跃
ol 4 360           # 纯开环 360°/s; ol 4 0 停
stop 4

# v1.4 组同步 (需 v1.4 从机 + 0x2111 能力)
group init 1 4     # 组 1, 成员节点 4
group status
group move 4 1     # 预装载 1 圈, 全 READY 后 COMMIT
group stop
group reset
```

### 10.3 排障

| 现象 | 排查 |
|---|---|
| 缺节点 | `scan` 看实际心跳 ID；查节点号/供电/接线/120Ω |
| 复位后变慢/推不动 | 从机回到默认 profile；确认主站自动写 `0x2107` 或手动 `profile 4 1` |
| 到目标附近停很久 | 死区/静摩擦/vel_clamp 不合适；按 §9 调参 |
| 运动中停止又恢复 | 从机 PID 被自身看门狗禁用；看 `lastemcy=0x4002`，主站自愈会重发；查从机 RX/I2C 卡顿 |
| 高速走不完 | 扭矩上限；降到 1800°/s 或减小负载/提高供电电流 |
| `move` 少走一点 | 运动中发下一条 `move`，基准是最后一次 TPDO1；等 HOLDING 再发 |
| 开环丢位置 | `ol` 无位置修正，属正常；闭环用 `move/pos` |
| `group move` 被拒绝 | `group status` 看 ver/cap/cfg/fault；v1.3 节点不能进 v1.4 组同步 |
| 组同步只有一侧动 / 不 COMMIT | 检查 `SYNC_ACK 0x380+ID` 是否收到（过滤功能码 0x7）、成员是否全部 READY、组号/序号是否一致 |

---

## 11. 已知限制 / 待办

1. **从机偶发 `0x4002`**：主站 `maxgap=10ms`，总线无错误；高转速/复位时从机自身 RX 或主循环短时卡顿会触发，主站自愈可恢复。建议后续优化从机 I2C/看门狗余量。
2. **从机固件需重烧**：调好的 1/8 gantry 表在 `motor_profile.c`，需把更新后的 `stm32_42MotorDriver_f103ver.elf` 烧到电机 4，否则主站自动 profile 会加载旧表（ms=16、max=1440、stiction=0）。
3. **`rpm` 会持久修改从机 `max_speed`**（RAM）；之后不带 rpm 的 `move` 继承该值。
4. **连续角 int32 上限**约 ±5833 圈；长时间连续旋转需注意。
5. SDO 为简化版（≤4 字节，无分段）；无 LSS/时间同步。
6. `move` 在运动中连续下发时，基准最多滞后一个 TPDO 周期（10ms）；1800°/s 下约 18°。
7. **v1.4 组同步目前只实现 GROUP_PTP**：`GROUP_TRACKING`（公共轨迹/交叉修正）未实现；`e_sync` 仅记录两成员角度差，未做机械坐标换算，硬停阈值默认关闭。
8. **v1.4 从机固件尚未提供/实测**：当前从机为 v1.3，`group move` 会被能力门控拒绝；需从机实现 v1.4（STAGE/ACK/COMMIT + 0x2110/11/12）后才能联调。
9. v1.4 TPDO1 角速度按版本切换为 `0.1 °/s`；v1.3 仍是 `0.01 °/s`，混用固件时以各自版本解析。

---

## 12. 变更记录

| 版本 | 内容 |
|---|---|
| v1.0 | port/core/master/CLI 首版；500k；3 节点；SDO/EMCY/心跳 |
| v1.1 | 反馈短暂中断不切断控制；主站自愈；TX/NOP 诊断 |
| v1.2 | 4 节点；`cw/ccw/move [rpm]`；速度受限轨迹（后被 v1.3 控制模型替代） |
| v1.3 | 从机协议 v1.3（°/s、°/s²、新 OD、SETTLING）；`wf/wb/w16/rf`；版本探测；启动自动 profile；1/8 龙门整定；目标锁存 + NOP 保活 + 自愈 |
| v1.4 | 同步扩展（阶段 1）：`0x00010004`、RPDO1 `STAGE_SYNC`、`SYNC 0x080` COMMIT/ABORT/GROUP_STOP、`SYNC_ACK 0x380+ID`、OD `0x2110/11/12`、TPDO1 `0.1°/s`；新增 `can_group`（GROUP_PTP）与 `group` CLI；v1.3 单轴路径保持不变 |

---

## 附录 A：关键 API

```c
int  CanMaster_Init(CanMaster *m, const CanPortConfig *port_cfg,
                    const CanNodeConfig *nodes, uint8_t count,
                    const CanMasterCallbacks *cb, void *ctx);
void CanMaster_Task(CanMaster *m, uint32_t now_ms);

void CanMaster_SendTarget(CanMaster *m, uint8_t id, int32_t target_mdeg);
void CanMaster_MoveTurns(CanMaster *m, uint8_t id, float turns);
void CanMaster_MoveTurnsRpm(CanMaster *m, uint8_t id, float turns, float rpm);
void CanMaster_SetOpenLoopDps(CanMaster *m, uint8_t id, float dps);
void CanMaster_Enable(CanMaster *m, uint8_t id);
void CanMaster_Stop(CanMaster *m, uint8_t id);
void CanMaster_SendNmt(CanMaster *m, uint8_t cmd, uint8_t id);

int  CanMaster_SdoRead(CanMaster *m, uint8_t id, uint16_t index, uint8_t sub,
                       CanSdoDone done, void *ctx);
int  CanMaster_SdoWrite(CanMaster *m, uint8_t id, uint16_t index, uint8_t sub,
                        const void *data, uint8_t len, CanSdoDone done, void *ctx);

/* v1.4 组同步 */
uint8_t CanMaster_IsV14(const CanMaster *m, uint8_t id);
void CanMaster_StageTarget(CanMaster *m, uint8_t id, int32_t target_mdeg, uint16_t seq);
void CanMaster_SendSync(CanMaster *m, uint8_t group, uint16_t seq, uint8_t action);

bool CanGroup_Init(CanGroup *g, CanMaster *m, uint8_t group_id,
                   const uint8_t *member_ids, uint8_t count);
bool CanGroup_SetMembers(CanGroup *g, const uint8_t *member_ids, uint8_t count);
void CanGroup_Configure(CanGroup *g);
bool CanGroup_MovePTP(CanGroup *g, const int32_t *targets_mdeg, uint32_t now_ms);
bool CanGroup_MoveTurns(CanGroup *g, const float *turns, uint32_t now_ms);
void CanGroup_Stop(CanGroup *g, CanGroupStopReason reason, uint32_t now_ms);
void CanGroup_Reset(CanGroup *g);
void CanGroup_Task(CanGroup *g, uint32_t now_ms);
void CanGroup_OnSyncAck(CanGroup *g, CanNode *n, uint8_t group, uint16_t seq,
                        uint8_t status);
```

## 附录 B：CLI 速查

```
nodes | node <id> | scan | can | help
pos <id> <deg>
cw|ccw <id> <n> [rpm]
move <id> <signed_turns> [rpm]
ol <id> <deg/s>
stop|enable <id>            (id=0 → NMT 广播)
start|preop <id>
pkp|pki|pkd <id> <v>
vmax <id> <deg/s>
ms <id> <8|16|32|64>
mode <id> <0|1>
profile <id> <0|1>
cmdmode <id> <0|1>
softmin|softmax <id> <deg>
soften <id> <0|1>
linkto <id> <ms>
rd <id> <idx_hex> [sub]
wr <id> <idx_hex> <int32>
wf <id> <idx_hex> <float>
wb <id> <idx_hex> <byte>
w16 <id> <idx_hex> <u16>
rf <id> <idx_hex> [sub]
group init <gid> <id...>
group move <id> <turns> ...
group status | group stop | group reset | group cfg | group limit <mdeg>
```

## 附录 C：关键常量

```
NMT=0x000  SYNC=0x080  EMCY=0x080+n  TPDO1=0x180+n  RPDO1=0x200+n
TPDO2=0x280+n  RPDO2=0x300+n  SYNC_ACK=0x380+n  TSDO=0x580+n  RSDO=0x600+n  HB=0x700+n
v1.4: version=0x00010004, FLAG bit1=STAGE_SYNC, OD 0x2110 group_id/0x2111 sync_cap/0x2112 group_timeout
SYNC action: 1 COMMIT 2 ABORT 3 GROUP_STOP;  ACK status: 0 REJECTED 1 READY 2 COMMITTED 3 RUNNING 4 STOPPED 5 FAULT

RPDO1 CMD: NOP=0x00  SET_ANGLE=0x01  SET_VEL=0x02  ENABLE=0x03  DISABLE=0x04
状态字: 0 EN 1 PID 2 INPOS 3 FAULT 4 ENC_OK 5 ONLINE 6 TGT 7 BUSOFF 8-11 STATE
PID STATE: 0 DISABLED 1 MOVING 2 APPROACHING 3 SETTLING 4 HOLDING
SDO: 读=0x40  写1/2/3/4=0x2F/0x2B/0x27/0x23  读响应=0x4F/0x4B/0x43  写确认=0x60  中止=0x80
心跳: 0x00 BOOTUP  0x04 STOPPED  0x05 OPERATIONAL  0x7F PRE-OP
版本: 0x1018.3 = 0x00010003 (v1.3)
```
