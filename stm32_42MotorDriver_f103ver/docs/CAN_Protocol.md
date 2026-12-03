# 42 电机 CAN 总线协议设计说明 (v1.5)

> 平台: STM32F103C8T6 + TMC2209 + MT6701 磁编码器
> 角色: 从机负责本地闭环执行；主站下发目标并管理任务及组同步。
> 协议风格: 参考 CANopen (CiA301) 预定义连接集 + 对象字典。

---

## v1.5 运行报文精简

版本 `0x1018.3 = 0x00010005`。新增 MOVE 自动使能并运行到位、SPEED 中途修改速度上限、DONE 带序号到位事件；运行保活改为全总线一帧 FEED。组运动复用 MOVE 的预装载标志和原 COMMIT，不再单独 ENABLE。

完整帧布局、幂等规则、超时、兼容策略及验证边界见 [CAN v1.5 运行协议](CAN_v1.5_Runtime.md)。下文保留 v1.4 及更早的配置、诊断和兼容报文说明；与 v1.5 运行路径冲突时以该文档为准。

## v1.4 变更摘要

1. **组同步**：新增 `group_id`、`STAGE_SYNC` 预装载、`SYNC` COMMIT/ABORT/GROUP_STOP、`SYNC_ACK`。
2. **版本** `0x1018.3` → **`0x00010004`**；新增能力对象 `0x2111`。
3. **TPDO1 角速度量程**：`0.01 °/s` → **`0.1 °/s`**（±3276.7 °/s，覆盖高速龙门）。
4. 新增 OD：`0x2110 group_id`、`0x2111 sync_capability`、`0x2112 group_sync_timeout_ms`、`0x2113 group_ref_timeout_ms`。
5. TPDO1 状态字新增：bit12 `SYNC_ARMED`、bit13 `GROUP_FAULT`。
6. 单节点 v1.3 行为（0 字节 SYNC、普通 RPDO）保持兼容。

> 注意：v1.4 的 `SYNC` DLC=4 与 v1.3 的 `SYNC` DLC=0 靠 DLC 区分；旧主站不会发 DLC=4，因此不受影响。TPDO1 速度单位变化需主站按版本号解析。

---

## v1.3 变更摘要

1. **速度/加速度改物理单位**：`steps/s` → `°/s`；`steps/s²` → `°/s²`。细分不再影响 PID 参数。
2. RPDO1 `CMD=0x02` 单位改为 `0.001 °/s`；RPDO2 前馈改为 `0.1 °/s`；TPDO2 `vel_cmd/vel_ref` 改为 `0.1 °/s`。
3. 新增 OD：`0x2107` 应用 profile、`0x2108/09/0A` 软限位、`0x210C` 命令模式、`0x2305` 链路超时。
4. 看门狗分级：链路超时 / 控制帧超时 / 编码器新鲜度。
5. PID 状态机新增 `SETTLING`：`0=DISABLED 1=MOVING 2=APPROACHING 3=SETTLING 4=HOLDING`。
6. 版本 `0x1018.3` → `0x00010003`。**不向下兼容 v1.2 的速度单位，主机需同步升级。**

---

## 1. 物理层 / 数据链路层

| 项 | 取值 |
|---|---|
| 控制器 | CAN1, PA11(RX) / PA12(TX), 外部 CAN 收发器 |
| 波特率 | **500 kbps** |
| 位时序 | APB1=36MHz, `Prescaler=9`, `BS1=CAN_BS1_6TQ`, `BS2=CAN_BS2_1TQ`, `SJW=1TQ` |
| 帧类型 | **仅 11-bit 标准帧**, 数据帧 (忽略远程帧/扩展帧) |
| 字节序 | **小端 (Little-Endian)** |
| RX | 中断 → 软件环形队列 (32 帧), 主循环消费 |
| TX | 直写空闲邮箱 (非阻塞, 失败计 `tx_fail`) |
| Bus-Off | `AutoBusOff` 硬件自动恢复, 计数并上报 |

**波特率复核** (关键, 易算错):
STM32F1 HAL 在 `stm32f1xx_hal_can.c` 中把参数写为 `(Prescaler - 1)` 再进 BTR 寄存器, 因此**实际分频系数 = Prescaler**.

```
tq  = Prescaler / PCLK1 = 9 / 36MHz = 250 ns
bit = (1 + TS1 + TS2) × tq = (1 + 6 + 1) × 250 ns = 2000 ns
波特率 = 1 / 2us = 500 kbit/s
采样点 = (1 + TS1) / 8 = 7/8 = 87.5%
```

> 若误把 Prescaler 当成 BRP 原始值, 会算成 `36/(9+1)/8 = 450kbps`. 正确值为 **9**.

---

## 2. 节点模型与标识符

11-bit 标识符拆分为: **`ID[10:7] = 功能码(4bit)`**, **`ID[6:0] = 节点号(7bit, 1~127)`**。
即 `COB-ID = 功能码 << 7 | 节点号`。节点号 `0` 保留给广播 (NMT/SYNC)。

| 功能码 | COB-ID | 方向 | 报文 | 用途 |
|---|---|---|---|---|
| 0x0 | `0x000` | 主→广播 | **NMT** | 启停/复位 |
| 0x1 | `0x080` | 主→广播 | **SYNC** | 同步节拍 |
| 0x1 | `0x080+ID` | 从→主 | **EMCY** | 故障/报警 |
| 0x3 | `0x180+ID` | 从→主 | **TPDO1** | 周期实时反馈 |
| 0x4 | `0x200+ID` | 主→从 | **RPDO1** | 实时控制 |
| 0x5 | `0x280+ID` | 从→主 | **TPDO2** | 诊断反馈 |
| 0x6 | `0x300+ID` | 主→从 | **RPDO2** | 位置 + 速度前馈 |
| 0x7 | `0x380+ID` | 从→主 | **SYNC_ACK** | v1.4 同步预装载/提交应答 |
| 0xB | `0x580+ID` | 从→主 | **SDO 响应** | 参数读回 / 写确认 |
| 0xC | `0x600+ID` | 主→从 | **SDO 请求** | 在线调参 |
| 0xE | `0x700+ID` | 从→主 | **心跳** | 在线状态 |

> 例: 节点 1 → RPDO1=`0x201`, TPDO1=`0x181`, SDO 请求=`0x601`, 心跳=`0x701`。

**硬件过滤** (`can.c`): 只接收 5 个精确 ID — `0x000`(NMT), `0x080`(SYNC), `0x200+n`, `0x300+n`, `0x600+n`。其余报文由硬件丢弃, 降低 CPU 负载。运行时改节点号会同步重配过滤。

---

## 3. 单位与编码约定 (总线统一)

| 物理量 | 单位 | 编码 |
|---|---|---|
| **角度 (mode 0 单圈)** | 0.001° (mdeg) | PDO: `uint32` 0~359999 (循环); SDO: `int32` |
| **连续角 (mode 1)** | 0.001° (mdeg) | `int32`, 可负 / 可 >360000; 见 §4.9 |
| **角速度 (测量, TPDO1)** | 0.1 °/s (v1.4; v1.3 为 0.01) | `int16` (有符号), 范围 ±3276.7 °/s |
| **角速度 (控制/前馈)** | °/s | RPDO1 CMD02: `int32` 0.001°/s; RPDO2: `int16` 0.1°/s; SDO: `f32` |
| **角加速度** | °/s² | SDO `f32` |
| **位置误差** | 0.01° | `int16` (有符号; mode 1 下大误差会饱和, 仅诊断) |

> **v1.3 起全总线速度/加速度统一为物理单位**，不再使用 steps/s；细分只影响从机内部 STEP 换算。

**角度回绕约定**: 角度是循环位置量, 取值范围恒为 `0 ~ 359999 mdeg`, **不出现负角**。跨 0°/360° 自然回绕, 主机用 `wrapped_diff(target, current)` 自行解算, 协议不传误差符号。

---

## 4. 帧格式

### 4.1 RPDO1 `0x200+ID` — 实时控制 (主机外环, 最高优先级) 8B
```
Byte0    CMD  控制字
Byte1-4  int32 参数 (LE)
Byte5-6  uint16 序号 SEQ (主机递增, 从机不校验, 供主机追踪)
Byte7    FLAG (bit0=立即使能; bit1=STAGE_SYNC 仅预装载; 其余保留写 0)
```
| CMD | 含义 | Byte1-4 单位 |
|---|---|---|
| 0x00 | NOP / 保活 | — |
| 0x01 | 设目标角度 | int32, 0.001° (0~359999; 越界按 mod 360000 回绕) |
| 0x02 | 设开环速度 | int32, 0.001 °/s (带符号) |
| 0x03 | 使能 + 锁定当前角 | — |
| 0x04 | 停止 + 失能 | — |

**v1.4 预装载语义（FLAG.bit1 = STAGE_SYNC）**
- 仅当 `CMD=0x01` 时有效。节点校验 `group_id`（OD `0x2110`）、序号、命令合法性后，只保存
  `pending_target/seq/group/time`，**不启动电机**，并回 `SYNC_ACK(status=READY)`。
- 必须收到匹配 `group_id + seq` 的 `SYNC(COMMIT)` 才执行：
  - `cmd_mode=PTP` → `MotorPID_SetTarget()`；
  - `cmd_mode=TRACKING` → `MotorPID_UpdateReference()`。
- 重复相同 `seq` 幂等；旧序号/已提交序号/错组/超时 → `SYNC_ACK(REJECTED)`。
- 预装载超时由 OD `0x2112` 控制（默认 100ms）。
- 未设置 STAGE 位时保持 v1.3 立即执行语义。

### 4.2 RPDO2 `0x300+ID` — 位置 + 速度前馈 8B
```
Byte0    CMD = 0x01
Byte1-4  int32  目标角 0.001°
Byte5-6  int16  速度前馈 0.1 °/s
Byte7    保留 (写 0)
```
> 前馈写入 `MotorPID.vel_ff`, 与 PID 输出叠加, 用于抵消重力/惯量等已知扰动。

### 4.3 TPDO1 `0x180+ID` — 周期实时反馈 (默认 10ms) 8B
```
Byte0-1  uint16 状态字 STATE_WORD
Byte2-5  uint32 当前角 0.001° (0~359999, 循环)
Byte6-7  int16  角速度 0.1 °/s (v1.4)
```
**状态字位定义**
| 位 | 名称 | 含义 |
|---|---|---|
| 0 | ENABLED | 驱动使能 |
| 1 | PID_ACTIVE | 闭环运行 |
| 2 | IN_POSITION | 到位锁定 (HOLDING) |
| 3 | FAULT | 存在故障 |
| 4 | ENC_OK | 编码器数据有效 |
| 5 | CAN_ONLINE | 控制链路在线 |
| 6 | TARGET_SET | 已设目标 |
| 7 | BUS_OFF | CAN 总线离线 |
| 8-11 | STATE | PID 状态机: 0=DISABLED 1=MOVING 2=APPROACHING 3=SETTLING 4=HOLDING |
| 12 | SYNC_ARMED | v1.4: 已预装载, 等待 COMMIT |
| 13 | GROUP_FAULT | v1.4: 组停止/组故障锁存 |

### 4.4 TPDO2 `0x280+ID` — 诊断反馈 (默认关) 8B
```
Byte0-1  uint16 故障码
Byte2-3  int16  PID 误差 0.01°
Byte4-5  int16  vel_cmd 0.1 °/s
Byte6-7  int16  vel_ref 0.1 °/s
```

### 4.5 EMCY `0x080+ID` — 故障上报 (故障变化时发, 清除时再发一次) 8B
```
Byte0-1  uint16 故障码
Byte2    uint8  故障寄存器低字节
Byte3    uint8  节点状态 (NMT)
Byte4-7  uint32 厂商信息 = 编码器 I2C 累计读失败次数
```

### 4.6 SDO 请求 `0x600+ID` / 响应 `0x580+ID` — 在线调参 8B
```
请求: Byte0 = 0x40 读 | 0x2F/0x2B/0x27/0x23 写 1/2/3/4 字节
      Byte1-2 uint16 Index   Byte3 uint8 Sub   Byte4-7 data (LE)
响应: Byte0 = 0x4F/0x4B/0x43 读响应(1/2/4B) | 0x60 写确认 | 0x80 中止
      Byte1-2 Index   Byte3 Sub   Byte4-7 data 或 4 字节中止码
```
中止码: `0x06020000` 对象不存在 / `0x06090011` 子索引不存在 / `0x06010002` 只读 / `0x06090030` 越界 / `0x06070010` 类型不符。

### 4.7 NMT `0x000` (广播, 2B)
```
Byte0 命令: 0x01=Start(运行) 0x02=Stop(停止) 0x80=PreOp 0x81=ResetNode 0x82=ResetComm
Byte1 目标节点 (0=全部)
```

### 4.8 SYNC `0x080` / 心跳 `0x700+ID` (1B)

**SYNC 按 DLC 区分版本：**

- **v1.3：DLC=0**，仅用于同步 TPDO1（`0x2304=1` 时收到即发一帧 TPDO1）。
- **v1.4：DLC=4**，组同步控制帧：
```
Byte0    group_id (u8)
Byte1-2  sequence (u16 LE)
Byte3    action (u8)
```
| action | 名称 | 行为 |
|---|---|---|
| 0x01 | COMMIT | 应用 `group_id + sequence` 对应的预装载目标 |
| 0x02 | ABORT_PENDING | 取消该组指定序号的待执行目标 |
| 0x03 | GROUP_STOP | 本地立即停止 + 锁存组故障（需 NMT Reset 清除） |

- 节点只处理 `group_id == OD 0x2110` 的帧；未分组（0）忽略。
- 收到 SYNC 会刷新控制帧看门狗；组跟踪模式下优先使用 OD `0x2113` 的参考超时。

**心跳**
```
心跳 Byte0 状态: 0x00=BOOTUP 0x04=STOPPED 0x05=OPERATIONAL 0x7F=PRE-OP
```

### 4.11 SYNC_ACK `0x380+ID`（v1.4，从→主，4B）
```
Byte0    group_id (u8)
Byte1-2  sequence (u16 LE)
Byte3    status (u8)
```
| status | 含义 |
|---|---|
| 0 | REJECTED |
| 1 | READY（已缓存预装载） |
| 2 | COMMITTED |
| 3 | RUNNING |
| 4 | STOPPED |
| 5 | FAULT |

- ACK 是**应用层**确认，与 CAN 链路层 ACK 位无关。
- 主机必须确认同组所有成员对同一 `group_id + seq` 返回 `READY`，才能广播 COMMIT。
- 预装载超时后从机回 `REJECTED`。

### 4.9 位置模式 (OD 0x2105) — v1.2 新增
默认 `0` = 单圈卷绕, 与 v1.1 **字节级兼容**; `1` = 连续多圈。

| 模式 | RPDO1/RPDO2 目标角 | TPDO1 当前角 | 误差语义 |
|---|---|---|---|
| 0 单圈 | int32 0~359999 mdeg, 越界 mod 360000 | uint32 0~359999 mdeg | 卷绕 ±180° |
| 1 连续 | int32 连续角 mdeg (可负/可 >360000) | int32 连续角 mdeg | 不卷绕 |

说明:
- 连续角 = 累计圈数 × 360° + 圈内角, **参考点为编码器上电时刻**; "正转 x 圈" = 上位机在当前目标上叠加 `x × 360000` mdeg。
- 对象字典 `0x2100 目标角`/`0x2101 当前角` **恒为单圈语义**; 连续角请读 `0x2106`。
- `0x2105` 为 RAM 参数, 复位恢复 `MOTOR_CAN_POS_MODE` (编译期默认 0)。
- 切模式瞬间从机会把目标对齐当前角, 无突跳; 建议上位机先读 `0x2105` 探测是否支持, 不支持 (中止码 `0x06020000`) 则自行展开单圈角。
- I2C 读失败时从机**不更新圈数**(无效读数保护), 避免误判回绕跳圈。

### 4.10 应用配置 / 软限位 / 命令模式 — v1.3 新增

- **应用 profile (OD `0x2107`)**: `0`=云台, `1`=龙门。切换时会**先安全停机**, 再设置细分(32/16)、STEP 换算层与 PID 参数。RAM 生效, 复位恢复 `MOTOR_APP_PROFILE`。
- **软限位 (OD `0x2108`/`0x2109`/`0x210A`)**: `soft_min`/`soft_max` 单位 0.001° (i32), `soft_en` 使能。目标角超出时从机**钳位**（不报错）。建议连续模式启用以保护机械行程。
- **命令模式 (OD `0x210C`)**:
  - `0` = **PTP**: 目标锁存, 不要求周期重发; 链路超时只上报, 不打断点到点运动。
  - `1` = **TRACKING**: 需要周期 RPDO/SYNC; 控制帧超时会安全停机。
- **物理单位**: 速度 °/s、加速度 °/s²；细分只影响从机内部 `steps/s` 换算，**不改变 PID 参数**。

---

## 5. 状态机与看门狗

```
上电 → OPERATIONAL (默认, 开箱即可被控制)
NMT Stop   → STOPPED     (停脉冲 + 失能)
NMT PreOp  → PRE-OP      (只收 SDO/NMT/心跳)
NMT Start  → OPERATIONAL (使能)
NMT Reset  → BOOTUP      (停运动, 状态回 BOOTUP)
```

- **心跳**: 默认 1000ms 发一次 (OD `0x2300`)。
- **TPDO1 触发模式** (OD `0x2304`): `0`=周期(默认, 每 `0x2301`=10ms); `1`=同步(仅收 SYNC 时发, 周期关闭)。两种模式**二选一, 不叠加**。
- **分级看门狗**:
  - **链路超时** (OD `0x2305`, 默认 **1000ms**): 任意主机帧 (NMT/SYNC/RPDO/SDO) 超时 → `CAN_ONLINE=0` + 报 `0x4002`。**PTP 模式下只上报, 不打断已锁存的点到点运动。**
  - **控制帧超时** (OD `0x2303`, 默认 **200ms**): 仅 `TRACKING` 模式生效, 只认 RPDO1/RPDO2/SYNC → 安全停机 (停脉冲 + 禁 PID) + 报 `0x4002`。
  - **组参考超时** (OD `0x2113`, 默认 **50ms**): 已分组且 TRACKING 时**优先于** `0x2303`；用于组跟踪的短超时。
  - **预装载超时** (OD `0x2112`, 默认 **100ms**): 收到 STAGE 后未等到 COMMIT → 丢弃缓存并回 `SYNC_ACK(REJECTED)`。
  - **编码器新鲜度**: 由 MT6701 健康检测判定; 失效时立即停 STEP + 禁用闭环 + 报编码器故障。

---

## 6. 故障码 / 故障寄存器

| 故障码 | 含义 | 寄存器位 |
|---|---|---|
| 0x0000 | 无 | — |
| 0x1000 | 通用 | — |
| 0x2000 | **I2C 总线锁死** | `FR_I2C` bit0 |
| 0x2001 | 编码器无应答 | `FR_ENC_MISS` bit1 |
| 0x2002 | 编码器数据/磁铁异常 | `FR_ENC_DATA` bit2 |
| 0x3000 | 位置误差过大 (失步堵转) | `FR_POS_ERR` bit3 |
| 0x4000 | CAN 总线离线 (Bus-Off) | `FR_CAN` bit4 |
| 0x4002 | CAN 通信看门狗超时 | `FR_CAN` bit4 |
| 0x5000 | 参数越界 | `FR_PARAM` bit5 |

**I2C 锁死检测**: `main` 每 50ms 调 `MT6701_CheckHealth()`; 连续读失败 ≥3 次判异常, 区分:
- `HAL_I2C_STATE_BUSY` → **I2C 锁死** (`0x2000`), 执行 9 脉冲 + STOP 总线恢复;
- 器件无应答 → **编码器缺失** (`0x2001`)。

**堵转检测**: PID 使能 + 误差 >30° + 近静止(|v|<2°/s) 持续 1.5s → `0x3000`。

---

## 7. 对象字典 (SDO 访问)

| Index | Sub | 名称 | 类型 | 访问 | 默认 | 范围 |
|---|---|---|---|---|---|---|
| 0x1000 | 0 | 设备类型 | u32 | RO | 0x00010042 | — |
| 0x1018 | 1 | 厂商 | u32 | RO | 0x00000001 | — |
| 0x1018 | 2 | 产品码 | u32 | RO | 0x00420100 | — |
| 0x1018 | 3 | 版本 | u32 | RO | 0x00010004 | — |
| 0x1018 | 4 | 序列号 | u32 | RO | 芯片 UID 低 32 位 | — |
| 0x2000 | 0 | 节点 ID | u8 | RW | `MOTOR_CAN_NODE_ID` | 1~127 (RAM, 复位失效) |
| 0x2001 | 0 | 细分 | u8 | RW | 32 | {8,16,32,64} |
| 0x2002 | 0 | kp | f32 | RW | profile | ≥0 (deg/s)/deg |
| 0x2003 | 0 | ki | f32 | RW | profile | ≥0 (deg/s)/(deg·s) |
| 0x2004 | 0 | kd | f32 | RW | profile | ≥0 无量纲 |
| 0x2005 | 0 | max_speed | f32 | RW | profile | 0~3600 °/s |
| 0x2006 | 0 | max_accel | f32 | RW | profile | 0~360000 °/s² |
| 0x2007 | 0 | deadband_enter | f32 | RW | 0.05 | ≥0 ° |
| 0x2008 | 0 | deadband_exit | f32 | RW | 0.5 | ≥0 ° |
| 0x2009 | 0 | d_alpha | f32 | RW | 0.8 | 0~1 |
| 0x200A | 0 | stiction_comp | f32 | RW | profile | 0~1000 °/s |
| 0x200B | 0 | settle_time | f32 | RW | profile | 0~10 s |
| 0x200C | 0 | vel_meas_clamp | f32 | RW | profile | 1~5000 °/s |
| 0x200D | 0 | comp_max_err | f32 | RW | 0.5 | 0~180 ° |
| 0x200E | 0 | hold_vel_thresh | f32 | RW | 2.0 | 0~1000 °/s |
| 0x2100 | 0 | 目标角 | i32 | RW | 0 | 0~359999 mdeg |
| 0x2101 | 0 | 当前角 | u32 | RO | — | 0~359999 mdeg |
| 0x2102 | 0 | 角速度 | i32 | RO | — | 0.01 °/s |
| 0x2103 | 0 | PID 误差 | i32 | RO | — | 0.01 ° |
| 0x2104 | 0 | 累计步数 | u32 | RO | — | — |
| 0x2105 | 0 | 位置模式 | u8 | RW | 0 | 0=单圈 1=连续 (RAM) |
| 0x2106 | 0 | 连续角 | i32 | RO | — | 0.001° (mode=1) |
| 0x2107 | 0 | 应用 profile | u8 | RW | `MOTOR_APP_PROFILE` | 0=云台 1=龙门 (RAM) |
| 0x2108 | 0 | 软下限 | i32 | RW | -360000 | 0.001° |
| 0x2109 | 0 | 软上限 | i32 | RW | 360000 | 0.001° |
| 0x210A | 0 | 软限位使能 | u8 | RW | 0 | 0/1 |
| 0x210C | 0 | 命令模式 | u8 | RW | 1 | 0=PTP 1=TRACKING |
| 0x2110 | 0 | 组 ID | u8 | RW | 0 | 0=未分组 (RAM) |
| 0x2111 | 0 | 同步能力 | u8 | RO | 0x03 | bit0=GROUP_PTP bit1=GROUP_TRACKING |
| 0x2112 | 0 | 预装载超时 | u16 | RW | 100 | 0~65535 ms |
| 0x2113 | 0 | 组参考超时 | u16 | RW | 50 | ms; 0=用 0x2303 |
| 0x2200 | 0 | 状态字 | u16 | RO | — | — |
| 0x2201 | 0 | 故障码 | u16 | RO | — | — |
| 0x2202 | 0 | 故障寄存器 | u16 | RO | — | — |
| 0x2300 | 0 | 心跳周期 | u16 | RW | 1000 | 0~65535 ms (0=关) |
| 0x2301 | 0 | TPDO1 周期 | u16 | RW | 10 | 1~65535 ms |
| 0x2302 | 0 | TPDO2 周期 | u16 | RW | 0 | 0~65535 ms (0=关) |
| 0x2303 | 0 | 控制帧超时 | u16 | RW | 200 | 0~65535 ms (0=关, 仅 TRACKING) |
| 0x2304 | 0 | TPDO1 模式 | u8 | RW | 0 | 0=周期 1=SYNC |
| 0x2305 | 0 | 链路超时 | u16 | RW | 1000 | 0~65535 ms (0=关) |

> 浮点对象 SDO 读写均 4 字节 IEEE754; 整数对象按上表字节数 (u8→1, u16→2, u32/i32→4)。

---

## 8. 主机侧典型交互 (外环控制)

```
1) 通信检查:  从机 0x701 周期心跳 0x05(OPERATIONAL)
2) 使能+设角: 主→ 0x201  [01 | target_mdeg(int32) | seq | 00]   (0.001°)
3) 反馈:      从→ 0x181  [status | cur_mdeg(int32,0.001°) | v(0.1°/s, v1.4)]
4) 外环:      主机状态观测器/轨迹规划算出 target, 每 10ms 重发步骤 2
5) 在线调参:  主→ 0x601  [23 | 02 20 | 00 | kp(float)]   从→ 0x581 写确认(0x60)
6) 异常:      从→ 0x081  EMCY [fault | reg | state | i2c_errcount]
7) 停机:      主→ 0x000  [02 | node]  (NMT Stop)  或 [04] 当 CMD
8) 组同步:    主→ 0x201 [01 | target | seq | FLAG.STAGE=1]  从→ 0x381 SYNC_ACK(READY)
              主→ 0x080 [group_id | seq(u16) | 01(COMMIT)]   从→ 0x381 SYNC_ACK(COMMITTED)
```

> 主机掉线: TRACKING 模式下 >200ms 无控制帧即安全停机; PTP 模式只上报链路超时(默认 1s)不打断锁存运动。详见 §5。

---

## 9. 代码结构

| 文件 | 职责 |
|---|---|
| `Core/Lib/can.c/.h` | CAN 底层: 500k 初始化、硬件过滤、收发、环形队列、总线统计 |
| `Core/Lib/motor_can.c/.h` | 协议层: NMT/SYNC/RPDO/TPDO/SDO/EMCY/心跳、v1.4 组同步、对象字典、看门狗 |
| `Core/Lib/mt6701.c/.h` | 新增 `MT6701_CheckHealth/IsHealthy/GetErrorCount` (I2C 健康) |
| `Core/Lib/motor_pid.c/.h` | 物理单位 PID、SETTLING、软限位、`SetTarget/UpdateReference` |
| `Core/Lib/motor_profile.c/.h` | 云台/龙门两套参数表 (`MOTOR_APP_PROFILE`) |
| `Core/Lib/motor_stepper.c/.h` | STEP 换算层 (deg/s → steps/s)、方向、脉冲引擎 |
| `Core/Src/main.c` | 初始化、5ms 控制环、编码器失效停机、串口 `can`/`node`/`profile`/`group`/`cantx` |
| `Core/Src/stm32f1xx_it.c` | `USB_HP_CAN1_TX` / `USB_LP_CAN1_RX0` / `CAN1_RX1` / `CAN1_SCE` 中断 |

**调用时序**: `MX_CAN_Init()` (GPIO/时钟) → `CAN_Init(node)` (500k + 过滤 + 启动) → `MotorPID_Init()` → `MotorCAN_Init(&motor, &pid, node)` → 主循环 `MotorCAN_Task()`。

---

## 10. 设计要点与取舍

1. **CANopen 式 COB-ID**: 用成熟的功能码+节点号布局, 主机可套用现成 CANopen 思路, 且 ID 越低的报文仲裁优先级越高 (RPDO1=0x200 优先于 SDO=0x600)。
2. **PDO/SDO 分离**: 实时控制走 RPDO (无握手、最低开销), 参数走 SDO (可靠、带中止码)。这是实时性与可靠性的经典折中。
3. **单位物理化**: 角度 0.001°、速度 °/s、加速度 °/s²；细分只影响从机内部 `steps/s` 换算，切换细分不再需要缩放 PID 参数。
4. **TPDO1 不携带目标角**: 目标是主机自己下发的, 无需回告; 腾出的字节让当前角达到 0.001° 精度。
5. **分级看门狗**: 链路超时判断在线、控制帧超时仅在 TRACKING 生效; PTP 不因低频保活误杀已锁存运动。
6. **硬件过滤 + 软件队列**: ISR 只做搬运, 解析在主循环, 保证 ISR 极短, 不干扰 STEP 脉冲中断 (TIM3)。
7. **角度循环语义**: 编码器为单圈绝对量, 总线按 0~360 循环传输, 误差解算交给主机, 避免从机做多圈跟踪的状态复杂化。
8. **节点 ID 运行时可变(RAM)**: 便于多板区分调试; 不做 Flash 持久化以规避擦写风险 (可选扩展)。
9. **v1.4 组同步采用“唯一节点 ID + 组 ID + 广播 SYNC”**: 不通过重复节点 ID 实现组播; 预装载/提交分离, 保证“全部成员 READY 才一起启动”。

---

## 11. 已知限制 / 待扩展

- 位置支持 **单圈 (默认) / 连续多圈** 双模式 (OD `0x2105`, 见 §4.9); 连续角参考点为上电时刻, **掉电丢失圈数**, 绝对回零需后续扩展。多轴联动由主机侧管理。
- 节点 ID 修改 **不持久化** (复位恢复 `MOTOR_CAN_NODE_ID`)。
- CAN 无应用层 CRC/重传确认 (依赖 CAN 自身 CRC 与自动重传); SDO 为简化版 (无分段传输)。
- `0x2000` 之外的厂家对象可继续扩展。
- **v1.4 组同步第一版只同步位置**：RPDO2 速度前馈尚未纳入 STAGE/COMMIT；组跟踪如需前馈，需先冻结 RPDO2 序号化布局。
- **同步启动精度**：COMMIT 在主循环中处理，保证“下一个控制周期生效”，不承诺亚毫秒级同时启动；严格同步需时间戳/定时器比较并由主机实测偏差。
- **组 ID/节点 ID 都不持久化**：复位恢复默认（节点 `MOTOR_CAN_NODE_ID`、组 0）。
- 组运行下任一侧故障/反馈过期/同步误差超限的**联动停机由主机负责**；从机提供本地 `GROUP_STOP` 与组参考超时兜底。
- **Debug 构建 Flash 约 81%**, Release 约 72%；增量开发可用 Release。
- **闭环方向**: `motor_stepper.h` 的 `MOTOR_DIR_INVERT` 已设为 `0` (正速度→CCW)。若实机仍反向, 改回 `1` 即可。

## INIT会话扩展

详见[CAN INIT会话初始化](CAN_INIT_Session.md)：自定义NMT命令0x83使用DLC=8，原有NMT命令保持。能力对象0x2111新增0x04位；0x2114只读返回已建立的会话号。



## 通用GPIO输出对象

新增`0x2400:01/02`，所有节点均支持；详见[Node_Output.md](Node_Output.md)。
