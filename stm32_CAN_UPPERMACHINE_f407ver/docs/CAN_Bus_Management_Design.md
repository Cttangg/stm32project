# CAN 总线管理机制设计说明书（上位机 / STM32F407）

> 文档状态：**方案评审稿**（本次仅做只读分析 + 设计，尚未改动任何代码）
> 日期：2026-10-18
> 协议基准：`stm32_42MotorDriver_f103ver/docs/CAN_Protocol.md`（v1.1）+ 对该项目源码逐行核对
> 目标：在本工程（`stm32_CAN_UPPERMACHINE_f407ver`）实现一套**与业务解耦、可整包移植**的 CAN 总线管理机制（主站角色）

---

## 0. 结论摘要

1. **协议已吃透**：从机（42 电机 F103）走的是「简化 CANopen（CiA301）预定义连接集」风格，
   `COB-ID = 功能码(4bit) << 7 | 节点号(7bit)`，500 kbps / 11-bit 标准帧 / 小端；
   实时控制走 RPDO（无握手）、参数走 SDO（带中止码）、周期反馈走 TPDO、故障走 EMCY、在线状态走心跳。
2. **上位机需要补的能力**：从机侧只有"单节点从机"逻辑，本工程必须实现**主站**：多节点注册与心跳监管、
   RPDO 周期调度、TPDO 解析、SDO 客户端（异步/超时/重试）、EMCY 汇总、总线错误与 Bus-Off 恢复、诊断统计。
3. **必须先修的硬伤**：当前 F407 的 CAN 位时序是错的。
   `.ioc` 里 `Prescaler=16 / BS1=1TQ / BS2=1TQ`，APB1=42 MHz → **875 kbps**，与从机 500 kbps 无法通信。
   正确值见 §8.1（`Prescaler=6, BS1=11TQ, BS2=2TQ`，采样点 85.7%）。
4. **移植策略**：分三层 `port（平台相关） / core（纯协议，无 HAL） / master+profile（业务相关）`，
   全部静态分配、非阻塞、时间基准注入，可整目录拷贝到任意 STM32 工程（bxCAN）或 PC 做单元测试。
5. **从机侧 4 个需要在主站侧兜底的实现细节**见 §3（尤其是 SDO 改节点号后 ACK 用新 ID、NMT Reset 不真正复位 MCU、看门狗只认控制帧）。

---

## 1. 从机协议梳理（已按源码核对）

### 1.1 物理层 / 数据链路层

| 项 | 取值 | 源码位置 |
|---|---|---|
| 控制器 | CAN1，PA11(RX)/PA12(TX)，外接收发器 | `stm32_42MotorDriver_f103ver/Core/Src/stm32f1xx_hal_msp.c:96` |
| 波特率 | **500 kbps**（APB1=36 MHz，Prescaler=9，8 TQ/bit，采样点 87.5%） | `Core/Lib/can.c:75` |
| 帧类型 | 11-bit 标准帧、数据帧（忽略扩展帧/远程帧） | `Core/Lib/can.c:177` |
| 字节序 | 小端（LE） | `Core/Lib/motor_can.c:35-44` |
| RX | 中断 → 软件环形队列 32 帧 → 主循环消费（ISR 只搬运） | `Core/Lib/can.c:21-31,171-180` |
| TX | 直写空闲邮箱，非阻塞，失败计 `tx_fail` | `Core/Lib/can.c:112-136` |
| Bus-Off | `AutoBusOff=ENABLE`（硬件自动恢复），错误事件计数 | `Core/Lib/can.c:83,182-186` |
| 硬件过滤 | 精确匹配 5 个 ID：`0x000 / 0x080 / 0x200+n / 0x300+n / 0x600+n` | `Core/Lib/can.c:53-65` |

> 注意：从机 HAL 在写 BTR 时把参数写成 `(Prescaler-1)`，因此**实际分频比 = `Init.Prescaler`**。
> 公式：`bit = (1 + BS1 + BS2) / (PCLK1 / Prescaler)`。

### 1.2 标识符（COB-ID）

`ID[10:7] = 功能码(4bit)`，`ID[6:0] = 节点号(7bit, 1~127)`，节点 0 保留给广播。

| 功能码 | COB-ID | 方向 | 报文 | 用途 |
|---|---|---|---|---|
| 0x0 | `0x000` | 主→广播 | NMT | 启停/复位 |
| 0x1 | `0x080` | 主→广播 | SYNC | 同步节拍 |
| 0x1 | `0x080+ID` | 从→主 | EMCY | 故障/报警 |
| 0x3 | `0x180+ID` | 从→主 | TPDO1 | 周期实时反馈 |
| 0x4 | `0x200+ID` | 主→从 | RPDO1 | 实时控制 |
| 0x5 | `0x280+ID` | 从→主 | TPDO2 | 诊断反馈 |
| 0x6 | `0x300+ID` | 主→从 | RPDO2 | 位置+速度前馈 |
| 0xB | `0x580+ID` | 从→主 | SDO 响应 | 参数读回/写确认 |
| 0xC | `0x600+ID` | 主→从 | SDO 请求 | 在线调参 |
| 0xE | `0x700+ID` | 从→主 | 心跳 | 在线状态 |

例：节点 1 → RPDO1=`0x201`、TPDO1=`0x181`、SDO 请求=`0x601`、心跳=`0x701`。

### 1.3 单位与编码（全总线统一）

| 物理量 | 单位 | PDO 编码 | SDO 编码 |
|---|---|---|---|
| 角度 | 0.001°（mdeg） | `uint32` 0~359999（循环，无负角，跨 0°/360° 自然回绕） | `int32` |
| 角速度 | 0.01 °/s | `int16` | `int32` |
| 步进速度 | 1 步/s | `int16` | `int32` |
| 位置误差 | 0.01° | — | `int32`（wrapped） |

> 主机负责用 `wrapped_diff(target, current)` 解算误差符号，总线不传误差符号。

### 1.4 帧格式

**RPDO1 `0x200+ID`（主→从，实时控制，8B）**

```
Byte0    CMD
Byte1-4  int32 参数 (LE)
Byte5-6  uint16 SEQ (主机递增, 从机不校验)
Byte7    FLAG  (bit0=立即使能, 其余保留)
```

| CMD | 含义 | Byte1-4 |
|---|---|---|
| 0x00 | NOP/保活 | — |
| 0x01 | 设目标角度 | int32, 0.001°（越界按 mod 360000 回绕） |
| 0x02 | 设开环速度 | int32, 1 步/s（带符号） |
| 0x03 | 使能 + 锁定当前角 | — |
| 0x04 | 停止 + 失能 | — |

**RPDO2 `0x300+ID`（主→从，位置+速度前馈，8B）**

```
Byte0    CMD = 0x01
Byte1-4  int32  目标角 0.001°
Byte5-6  int16  速度前馈 1 步/s（写入 PID.vel_ff）
Byte7    保留
```

**TPDO1 `0x180+ID`（从→主，默认 10 ms，8B）**

```
Byte0-1  uint16 状态字 STATE_WORD
Byte2-5  uint32 当前角 0.001°（0~359999）
Byte6-7  int16  角速度 0.01 °/s
```

状态字位定义：

| 位 | 名称 | 含义 |
|---|---|---|
| 0 | ENABLED | 驱动使能 |
| 1 | PID_ACTIVE | 闭环运行 |
| 2 | IN_POSITION | 到位锁定（HOLDING） |
| 3 | FAULT | 存在故障 |
| 4 | ENC_OK | 编码器数据有效 |
| 5 | CAN_ONLINE | 控制链路在线 |
| 6 | TARGET_SET | 已设目标 |
| 7 | BUS_OFF | CAN 总线离线 |
| 8-11 | STATE | PID 状态机：0=DISABLED 1=MOVING 2=APPROACHING 3=HOLDING |

**TPDO2 `0x280+ID`（从→主，默认关，8B）**

```
Byte0-1  uint16 故障码
Byte2-3  int16  PID 误差 0.01°
Byte4-5  int16  vel_cmd 1 步/s
Byte6-7  int16  vel_ref 1 步/s
```

**EMCY `0x080+ID`（从→主，故障变化时发，清除时再发一次，8B）**

```
Byte0-1  uint16 故障码
Byte2    uint8  故障寄存器低字节
Byte3    uint8  节点 NMT 状态
Byte4-7  uint32 厂商信息 = 编码器 I2C 累计读失败次数
```

**SDO 请求 `0x600+ID` / 响应 `0x580+ID`（8B）**

```
请求: Byte0 = 0x40 读 | 0x2F/0x2B/0x27/0x23 写 1/2/3/4 字节
      Byte1-2 uint16 Index   Byte3 uint8 Sub   Byte4-7 data (LE)
响应: Byte0 = 0x4F/0x4B/0x43 读响应(1/2/4B) | 0x60 写确认 | 0x80 中止
      Byte1-2 Index   Byte3 Sub   Byte4-7 data 或 4 字节中止码
```

中止码：`0x06020000` 对象不存在 / `0x06090011` 子索引不存在 / `0x06010002` 只读 / `0x06090030` 越界 / `0x06070010` 类型不符。

**NMT `0x000`（广播，2B）**：`Byte0 命令`（`0x01`Start `0x02`Stop `0x80`PreOp `0x81`ResetNode `0x82`ResetComm`），`Byte1 目标节点`（0=全部）。

**SYNC `0x080`（0B）/ 心跳 `0x700+ID`（1B）**：心跳状态 `0x00`BOOTUP `0x04`STOPPED `0x05`OPERATIONAL `0x7F`PRE-OP。

### 1.5 状态机与看门狗

```
上电 → OPERATIONAL（默认，开箱即可被控制）
NMT Stop   → STOPPED     (停脉冲 + 失能)
NMT PreOp  → PRE-OP      (只收 SDO/NMT/心跳)
NMT Start  → OPERATIONAL (使能)
NMT Reset  → BOOTUP      (停运动, 状态回 BOOTUP)
```

- 心跳默认 **1000 ms**；TPDO1 默认 **10 ms**；TPDO2 默认关。
- TPDO1 触发模式（OD `0x2304`）：`0`=周期（默认）；`1`=同步（仅收 SYNC 时发）。二者二选一。
- **通信看门狗**（OD `0x2303`，默认 **200 ms**）：**只认控制帧（RPDO1/RPDO2/SYNC）**，不认 NMT/SDO/心跳。
  超时 → 停脉冲 + 禁用 PID + `CAN_ONLINE=0` + EMCY `0x4002`。

### 1.6 故障码 / 故障寄存器

| 故障码 | 含义 | 寄存器位 |
|---|---|---|
| 0x0000 | 无 | — |
| 0x1000 | 通用 | — |
| 0x2000 | I2C 总线锁死 | `FR_I2C` bit0 |
| 0x2001 | 编码器无应答 | `FR_ENC_MISS` bit1 |
| 0x2002 | 编码器数据/磁铁异常 | `FR_ENC_DATA` bit2 |
| 0x3000 | 位置误差过大（失步堵转） | `FR_POS_ERR` bit3 |
| 0x4000 | CAN 总线离线（Bus-Off） | `FR_CAN` bit4 |
| 0x4002 | CAN 通信看门狗超时 | `FR_CAN` bit4 |
| 0x5000 | 参数越界 | `FR_PARAM` bit5 |

### 1.7 对象字典（SDO 访问，节选）

| Index | Sub | 名称 | 类型 | 访问 | 默认/范围 |
|---|---|---|---|---|---|
| 0x1000 | 0 | 设备类型 | u32 | RO | `0x00010042` |
| 0x1018 | 1-4 | 厂商/产品码/版本/序列号 | u32 | RO | — |
| 0x2000 | 0 | 节点 ID | u8 | RW | 1~127，RAM，复位失效 |
| 0x2001 | 0 | 细分 | u8 | RW | {8,16,32,64} |
| 0x2002/3/4 | 0 | kp/ki/kd | f32 | RW | ≥0 |
| 0x2005 | 0 | max_speed | f32 | RW | 0~50000 步/s |
| 0x2006 | 0 | max_accel | f32 | RW | 0~500000 步/s² |
| 0x2007/8 | 0 | deadband_enter/exit | f32 | RW | ≥0 ° |
| 0x2009 | 0 | d_alpha | f32 | RW | 0~1 |
| 0x200A | 0 | stiction_comp | f32 | RW | 0~5000 步/s |
| 0x2100 | 0 | 目标角 | i32 | RW | 0~359999 mdeg |
| 0x2101 | 0 | 当前角 | u32 | RO | 0~359999 mdeg |
| 0x2102 | 0 | 角速度 | i32 | RO | 0.01 °/s |
| 0x2103 | 0 | PID 误差 | i32 | RO | 0.01° |
| 0x2104 | 0 | 累计步数 | u32 | RO | — |
| 0x2200 | 0 | 状态字 | u16 | RO | — |
| 0x2201 | 0 | 故障码 | u16 | RO | — |
| 0x2202 | 0 | 故障寄存器 | u16 | RO | — |
| 0x2300 | 0 | 心跳周期 | u16 | RW | 1000 ms（0=关） |
| 0x2301 | 0 | TPDO1 周期 | u16 | RW | 10 ms |
| 0x2302 | 0 | TPDO2 周期 | u16 | RW | 0（关） |
| 0x2303 | 0 | 通信看门狗 | u16 | RW | 200 ms（0=关） |
| 0x2304 | 0 | TPDO1 模式 | u8 | RW | 0=周期 1=SYNC |

### 1.8 主机侧典型交互时序

```
1) 通信检查:  从机 0x701 周期心跳 0x05(OPERATIONAL)
2) 使能+设角: 主→ 0x201  [01 | target_mdeg(int32) | seq | 00]
3) 反馈:      从→ 0x181  [status | cur_mdeg(int32) | v(int16)]
4) 外环:      主机状态观测器/轨迹规划算出 target, 每 10ms 重发步骤 2
5) 在线调参:  主→ 0x601  [23 | 02 20 | 00 | kp(float)]  从→ 0x581 写确认(0x60)
6) 异常:      从→ 0x081  EMCY [fault | reg | state | i2c_errcount]
7) 停机:      主→ 0x000  [02 | node] 或 RPDO1 CMD=0x04
```

> 主机掉线 > 200 ms：从机自动安全停机并报 `0x4002`。

---

## 2. 上位机（主站）职责与边界

| 能力 | 从机已有 | 上位机需新增 |
|---|---|---|
| COB-ID 编解码 / 单位换算 | ✔ | 复用同一套宏与工具函数 |
| 单节点收发环形队列 | ✔（但 `hcan` 硬编码、ID 过滤固定 5 个） | 参数化 port + 多 ID 过滤 |
| NMT 发送 | 收 | 发（广播/定向） |
| RPDO 解析 | 收 | **发**（周期调度器） |
| TPDO1 发送 | 发 | **收 + 解析 + 超时监管** |
| SDO 服务端 | 从机实现 | **SDO 客户端**（异步、超时、重试、中止码） |
| EMCY 发送 | 发 | **收 + 汇总 + 日志** |
| 心跳发送 | 发 | **收 + 在线判定 / bootup 检测** |
| 看门狗 | 从机侧 | 主机侧反馈超时（更快的安全联锁） |
| Bus-Off 恢复 | 有 | 有 + 统计上报 |
| 多节点管理 | 无 | **节点注册表 + 状态机 + 诊断** |

**边界**：本机制只负责"总线上有什么、和谁怎么说话、谁在线/故障"，不含运动学/轨迹规划。轨迹规划与多轴协调属于上层 `app`。

---

## 3. 从机实现核对结论 / 主站需兜底的点

> 以下均经源码确认，直接影响主站实现，务必知晓。

| # | 发现 | 证据 | 对主站的影响 / 对策 |
|---|---|---|---|
| R1 | **F407 当前位时序错误**：`.ioc` `Prescaler=16/BS1=1/BS2=1` = 875 kbps | `.ioc:5-8`、`Core/Src/main.c:176-180` | 必须先改 500 kbps（§8.1），否则完全收不到从机 |
| R2 | 从机 `can.c` 硬编码 `extern CAN_HandleTypeDef hcan` 并重写位时序 | `Core/Lib/can.c:10,70-95` | 不可直接拷贝；port 层须以句柄/配置为参数，支持 `hcan1/hcan2` |
| R3 | **SDO 写节点号 `0x2000` 后，写确认用"新 ID"发出** | `motor_can.c:230` 改 `g_info.node_id` → `motor_can.c:440/456` 用新 ID 发响应 | 客户端若在旧 ID 等 ACK 会超时。对策：节点号变更走专用流程（改完按新 ID 重新登记），或禁止在线改号 |
| R4 | **NMT Reset(0x81/0x82) 不会真正复位 MCU**，只置 `state=BOOTUP` 并停运动 | `motor_can.c:350-355` | 主站不能依赖它做恢复；`BOOTUP` 心跳可能长期保持。恢复流程应改为：NMT Stop→改参→NMT Start |
| R5 | 通信看门狗**只认 RPDO1/RPDO2/SYNC** | `motor_can.c:527-529`、`docs/CAN_Protocol.md:168` | 主站若停发控制帧，200 ms 后从机自停——这正是安全联锁手段，不要用 SDO/心跳"假保活" |
| R6 | 多故障语义：`fault_code` 只保留"最后置位"的码，`ClearFault` 仅在寄存器全清零时才清码 | `motor_can.c:130-137` | 主站以 `fault_reg` 位图为准判断故障集合，`fault_code` 仅作展示 |
| R7 | TPDO1 不含目标角/序号，无反馈序号字段 | `docs/CAN_Protocol.md:270` | 主站无法从 TPDO1 直接检测丢帧；只能靠 TPDO1 超时与 SEQ（仅下行）近似判断 |
| R8 | 从机 `HAL_CAN_ConfigFilter` 在 LISTENING 态可调用（HAL 内部置 FINIT） | `stm32f1xx_hal_can.c` `HAL_CAN_ConfigFilter` | 在线改节点号时过滤短暂中断，可能丢帧，属可接受；主站改号应放在非关键时段 |
| R9 | Bus load：8 字节标准帧≈111 bit；每节点 10 ms 下 RPDO1+TPDO1 ≈ 4.4% 总线 | 计算 | 10 节点 @10 ms ≈ 44%；超过 8 节点建议把 TPDO1 周期调到 20 ms 或降低控制频率 |

---

## 4. 设计目标与原则

1. **可移植**：`core` 不 include 任何 HAL/STM32 头文件；换芯片只改 `port` 与 `config`。
2. **非阻塞**：所有收发、超时、重试都在 `Task()` 中推进；ISR 只搬运。
3. **静态内存**：无 `malloc`；节点表/队列长度编译期可配。
4. **单实例可多总线**：以句柄（`CAN_Bus *`）为参数，支持 CAN1/CAN2 两条独立总线。
5. **时间基准注入**：`CAN_Bus_Task(bus, now_ms)`，便于 PC 单元测试与 RTOS 接入。
6. **协议不破坏**：与 v1.1 从机 100% 兼容；扩展只走新 Index/新功能码，绝不改既有字节布局。
7. **安全优先**：反馈超时/总线掉线 → 主站停止下发并告警；宁可停，不可失控。
8. **可观测**：每个节点状态、计数、故障、总线统计都可通过 UART CLI 查询。

---

## 5. 总体架构

```
┌────────────────────────────────────────────────────────────┐
│  app (轨迹/外环/多轴协调/命令行)                            │
└───────────────▲───────────────────────────▲────────────────┘
                │ 回调(TPDO1/EMCY/SDO完成/状态变化)          │ 下发
┌───────────────┴───────────────────────────┴────────────────┐
│  can_master   节点注册表 · 心跳监管 · PDO调度 · SDO客户端    │  ← 可复用(角色通用)
│  motor_profile  电机专用封装: 角度/速度/故障/OD → 业务语义  │  ← 换设备只换这层
├────────────────────────────────────────────────────────────┤
│  can_bus_core  COB-ID编解码 · RX分发 · TX优先级队列 · 统计   │  ← 纯C, 无HAL
├────────────────────────────────────────────────────────────┤
│  can_port     HAL初始化/位时序/过滤器/ISR→环形队列/Bus-Off   │  ← 唯一平台相关
└────────────────────────────────────────────────────────────┘
```

### 5.1 目录与文件布局（建议）

```
Core/Lib/can_bus/
    can_bus_port.h            # 平台接口声明（唯一"移植点"）
    can_bus_port_hal.c/.h     # bxCAN 后端 (F1/F4 通用), HAL 回调, 环形队列
    can_bus_core.h/.c         # COB-ID/帧/分发/TX队列/统计, 无 HAL
    can_master.h/.c           # 节点管理/心跳/调度/SDO/EMCY
    motor_profile.h/.c        # 42 电机语义封装(单位/状态字/故障/OD)
    can_bus_config.h          # 本工程配置: 节点表/周期/回调/队列长度
```

> 移植 = 拷贝 `can_bus/` + 在根 `CMakeLists.txt` 的 `target_sources`/`target_include_directories` 加条目 + 改 `can_bus_config.h`。参考从机工程做法：`stm32_42MotorDriver_f103ver/CMakeLists.txt:46-61`。

---

## 6. 模块设计

### 6.1 port 层（平台相关，唯一需要改 HAL 的地方）

```c
typedef struct {
    uint32_t id;              /* 11-bit 标准 ID */
    uint8_t  dlc;
    uint8_t  data[8];
    uint32_t tick_ms;         /* 接收时刻, 由 port 填 */
} CanFrame;

typedef struct {
    CAN_HandleTypeDef *hcan;      /* 由 CubeMX 提供 (hcan1 / hcan2) */
    uint32_t pclk_hz;             /* CAN 所在 APB 时钟, 如 42 MHz */
    uint32_t bitrate;             /* 目标波特率, 如 500000 */
    uint32_t prescaler, bs1_tq, bs2_tq, sjw_tq;  /* 计算或直接给定 */
    const uint32_t *filter_blocks;/* 允许的功能码(高4位)集合 */
    uint8_t  filter_block_count;
    uint8_t  slave_start_bank;    /* F4 双CAN时 CAN2 起始 bank, 单CAN填 0 */
    uint16_t rx_ring_size;        /* 建议 64~128 */
    uint32_t (*get_tick_ms)(void);/* 默认 HAL_GetTick, 可替换 */
} CanPortConfig;

CanStatus CanPort_Init(CanPort *p, const CanPortConfig *cfg);
CanStatus CanPort_Send(CanPort *p, uint32_t id, const uint8_t *data, uint8_t len, uint8_t one_shot);
uint8_t   CanPort_Read(CanPort *p, CanFrame *out);       /* 主循环消费 */
uint16_t  CanPort_Available(const CanPort *p);
void      CanPort_RecoverBusOff(CanPort *p);
const CanPortStats *CanPort_Stats(CanPort *p);
```

要点：
- **位时序自动计算**：给定 `pclk_hz + bitrate`，在 `{16,8,4} TQ` 组合中选采样点最接近 87.5% 的整数解；失败则返回错误，避免再次出现 875 kbps 这类事故。
- **过滤器**：主站用"功能码块"掩码匹配（见 §8.2），**不做逐节点精确匹配**；节点号在 core 软件层过滤。这样 F407 只需固定 5~7 个 bank，节点数不受硬件 bank 限制。
- **ISR**：`HAL_CAN_RxFifo0MsgPendingCallback` 中循环取空 FIFO → 写环形队列（单生产者），主循环单消费者，`__DMB()` 保证顺序。沿用从机成熟做法 `Core/Lib/can.c:21-31`。
- **TX**：`CanPort_Send` 只是"写邮箱"；队列/优先级/重试在 core。`one_shot` 映射到 bxCAN 的 NART（见 §8.3）。

### 6.2 core 层（纯协议，无 HAL）

```c
/* COB-ID: 功能码 << 7 | 节点号 */
#define COB(func, node)  ((((uint32_t)(func)) << 7) | ((uint32_t)(node) & 0x7Fu))
#define COB_FUNC(id)     (((id) >> 7) & 0x0Fu)
#define COB_NODE(id)     ((id) & 0x7Fu)

typedef enum { COB_NMT=0x0, COB_SYNC=0x1, COB_EMCY=0x1, COB_TPDO1=0x3,
               COB_RPDO1=0x4, COB_TPDO2=0x5, COB_RPDO2=0x6,
               COB_TSDO=0xB, COB_RSDO=0xC, COB_HB=0xE } CanFunc;
```

- 统一小端编解码工具（`put_i16/get_i32/put_f32/...`，直接移植 `motor_can.c:35-44`）。
- **TX 队列**：定长环形队列（建议 16~32），元素带优先级 `{CTRL, SDO, NMT}`；
  `CAN_Bus_Task` 在邮箱空闲时按优先级出队。周期性控制帧只入队一次、由调度器按周期生成，不做软件重发。
- **RX 分发**：按功能码拆帧 → 交给 `can_master` 对应 handler；未注册节点/未知功能码丢弃并计数。
- **统计**：`rx/tx/dropped/tx_fail/busoff/tec/rec`（沿用从机 `CAN_Stats` 结构，`Core/Lib/can.h:54-66`）。

### 6.3 can_master 节点管理

```c
typedef enum {
    NODE_OFFLINE = 0,   /* 从未/长时间无心跳 */
    NODE_BOOTUP,        /* 收到心跳 0x00 */
    NODE_PREOP,
    NODE_OP,            /* 心跳 0x05 */
    NODE_LOST,          /* 曾在线, 心跳/反馈超时 */
    NODE_FAULT
} CanNodeState;

typedef struct {
    uint8_t  id;                 /* 1~127 */
    const char *name;
    uint16_t hb_period_ms;       /* 期望心跳(默认 1000) */
    uint16_t fb_period_ms;       /* 期望 TPDO1(默认 10) */
    uint16_t ctrl_period_ms;     /* RPDO1 下发周期(默认 10) */
    uint8_t  ctrl_mode;          /* 0=角度(RPDO1) 1=角度+前馈(RPDO2) */
    uint16_t hb_timeout_ms;      /* 默认 3×hb_period */
    uint16_t fb_timeout_ms;      /* 默认 3×fb_period */
} CanNodeCfg;
```

节点状态机（每节点一个实例）：

```
OFFLINE ──心跳(0x00/0x05)──► BOOTUP/OP
   ▲                              │ 超时
   └────────── LOST ◄─────────────┘
OP ──TPDO1 超时──► LOST(主站停止下发 + 告警, 由从机看门狗完成安全停机)
任意 ──EMCY 非零──► FAULT(记录 fault_code/fault_reg, 周期内可自动清除)
```

- **心跳监管**：更新 `last_hb`；状态变化触发 `on_state`；`BOOTUP` → 触发一次"节点上线配置流程"（可选：SDO 写参数 → NMT Start）。
- **反馈监管**：`last_tpdo1` 超时 → 标记控制链路丢失。**主站随即停止对该节点的 RPDO 下发**，让从机 200 ms 看门狗自停；可选再发 NMT Stop。
- **在线/离线通知**：通过 `on_state(bus, node, old, new)` 回调给 app，用于联锁。
- **节点表静态**：`CanNodeCfg nodes[]` 编译期定义，`CAN_MASTER_MAX_NODES` 可配（当前 5~8 台 @10 ms，总线负载约 22%~36%）。

### 6.4 SDO 客户端（异步）

```c
typedef struct {
    uint8_t  node, sub, write, len;     /* write: 0=读, 1=写; len=1/2/4 */
    uint16_t index;
    uint8_t  data[4];
    uint32_t deadline_ms;               /* now + timeout */
    uint8_t  retries;
    void   (*done)(CanBus*, uint8_t node, uint16_t index, uint8_t sub,
                   CanSdoResult r, const uint8_t *data, uint8_t len);
} CanSdoReq;

uint8_t CanMaster_SdoRead (CanBus*, uint8_t node, uint16_t index, uint8_t sub, CanSdoDone cb);
uint8_t CanMaster_SdoWrite(CanBus*, uint8_t node, uint16_t index, uint8_t sub,
                           const void *data, uint8_t len, CanSdoDone cb);
```

- 请求环形队列（建议 8），**每节点同时最多 1 个在途**；全局串行化即可。
- 超时默认 50 ms、重试 2~3 次；收到响应校验 `node/index/sub/命令字`。
- 中止码映射为枚举（对象不存在/子索引/只读/越界/类型不符）。
- **节点号变更（0x2000）特殊处理**：按 §3-R3，改号后按新 ID 重新登记并等待新 ID 的 ACK；建议封装成 `CanMaster_ChangeNodeId()` 专用流程，不暴露给普通 SDO 调用。

### 6.5 PDO 调度器

```c
void CanBus_Task(CanBus *bus, uint32_t now_ms) {
    /* 1) 收帧: 取空 port 队列, 按功能码分发 */
    /* 2) 每节点: 到 ctrl_period → 生成 RPDO1/RPDO2 入 TX 队列(优先级 CTRL) */
    /* 3) 每节点: 心跳/反馈超时检查, 更新状态机 */
    /* 4) SDO 客户端推进(超时/重试) */
    /* 5) TX 队列排空(邮箱空闲时) */
    /* 6) Bus-Off 检测/恢复计数 */
}
```

- 控制帧生成回调化：`void (*build_rpdo1)(CanBus*, uint8_t node, uint8_t out[8])`，
  由 app 决定下发什么（角度/速度），core 只负责封装 SEQ/FLAG 与发送。SEQ 每节点独立递增。
- **SYNC 模式（可选）**：若使用"同步触发 TPDO1"（从机 OD `0x2304=1`），主站按周期广播 `0x080`；
  从机收到 SYNC 即回 TPDO1。注意 SYNC 只同步"采样/上报时刻"，**不改变各从机 RPDO 生效时刻**，
  要真正同步执行需 app 层配合（先广播 SYNC 再紧跟着发各节点 RPDO）。默认仍用周期模式。
- 调度精度：F407 @168 MHz 主循环轻松支撑；10 节点 @10 ms 仅 1 帧/ms 级别。
- **多圈/连续角度（重要）**：从机总线角度恒为单圈 `0~359999 mdeg`，`0/360°` 自然回绕、不出现负角。
  "正转 x 圈"这类连续运动必须由**主站 app 侧维护圈数与展开角**（`unwrapped += wrapped_diff(target, cur)`），
  再把每周期目标折回单圈下发；协议与从机都不做多圈跟踪（见 §1.3、协议文档 §11）。

### 6.6 EMCY / 故障

- 收到 `0x080+node` → 存 `fault_code/fault_reg/state/i2c_errcount`，计数，触发 `on_emcy`。
- **以 `fault_reg` 位图为准**（§3-R6），`fault_code` 仅展示。
- 可配"故障自动处理"：如 `0x3000` 阻塞 → NMT Stop；`0x4002` 通信超时 → 标记 LOST。
- 清除：从机故障清除时会再发一次 EMCY（code=0），主站据此复位。

### 6.7 总线错误与恢复

- 持续读 `ESR`：`bus_off / error_passive / error_warning / tec / rec`（`Core/Lib/can.c:158-166`）。
- `AutoBusOff=ENABLE`（硬件自动恢复）+ 计数；必要时软件 `Stop→Start` 强制恢复。
- 主站侧安全策略：Bus-Off 期间停止所有 PDO 调度并置全节点 `LOST`，恢复后等待心跳再逐步恢复下发。

---

## 7. 可移植性设计与移植步骤

### 7.1 可移植性设计

| 关注点 | 方案 |
|---|---|
| HAL 依赖 | 只在 `can_bus_port_hal.c` 出现；core/master 无 HAL 头文件 |
| 时间基准 | core 的 `Task(now_ms)` 注入；port 的 `get_tick_ms` 可替换 |
| 内存 | 全静态；节点数/队列长度用 `#define` 配置 |
| 多总线 | 以 `CanBus*` 句柄传参，无全局单例 |
| 多角色 | core 的 COB-ID/编解码/收发与"主/从"无关，从机工程也可复用（后续重构） |
| 日志 | 通过 `log` 回调输出，不直接 `printf` |
| 单元测试 | 可在 PC 端用一个假 port（内存队列）驱动 core，验证 COB 解析/SDO/超时 |
| 后端可替换 | 若迁到 FDCAN（G0/H7/G4），新增 `can_bus_port_fdcan.c` 实现同一接口即可 |

### 7.2 移植到其他工程的步骤

1. 拷贝 `Core/Lib/can_bus/` 到目标工程 `Core/Lib/`。
2. 根 `CMakeLists.txt`：`target_sources` 加 `can_bus/*.c`，`target_include_directories` 加 `Core/Lib/can_bus`。
3. CubeMX：使能 CAN、配引脚/GPIO/时钟/NVIC（**位时序与过滤器由 port 覆盖，CubeMX 值仅作占位**）。
4. 确认 `pclk_hz`（CAN 所在 APB 时钟）与 `bitrate` 填对；核对 `Init` 生成的 GPIO/时钟不被重配坏。
5. 编辑 `can_bus_config.h`：节点表、周期、回调、队列长度。
6. `main.c`：`CanPort_Init()` → `CanMaster_Init()` → 主循环 `CanBus_Task(now_ms)`。
7. 上板自测（见 §10 验收）。

---

## 8. F407 适配要点

### 8.1 位时序（必须先修）

- CAN1 位于 **APB1 = 42 MHz**（`RCC.APB1CLKDivider=HCLK/4`，HCLK=168 MHz）。
- 目标 500 kbps，取 14 TQ/bit：`Prescaler=6, BS1=11TQ, BS2=2TQ, SJW=1TQ`
  → `42 MHz / 6 / 14 = 500 000`，采样点 `(1+11)/14 = 85.7%`。
- 复核当前错误配置：`42 MHz / 16 / 3 = 875 kbps`（`.ioc:5-8`）。
- 注意 HAL 写 BTR 时用 `(Prescaler-1)`，所以**实际分频比等于 `Init.Prescaler`**（与从机 F1 一致）。

### 8.2 过滤器（主站）

主站接收 5 类报文，用**功能码掩码**而非逐节点精确匹配：

| bank | 匹配功能码 | ID 模板 | 掩码 | 收到内容 |
|---|---|---|---|---|
| 0 | 0x1 | `0x080` | `0x780<<5` | EMCY（含 SYNC，无害） |
| 1 | 0x3 | `0x180` | 同上 | TPDO1 |
| 2 | 0x5 | `0x280` | 同上 | TPDO2 |
| 3 | 0xB | `0x580` | 同上 | SDO 响应 |
| 4 | 0xE | `0x700` | 同上 | 心跳 |

- `FilterIdHigh = (id << 5) & 0xFFFF`，`FilterMaskIdHigh = (0x780 << 5) = 0xF000`，`FilterIdLow=FilterMaskIdLow=0`。
- `FilterMode=CAN_FILTERMODE_IDMASK`，`FilterScale=CAN_FILTERSCALE_32BIT`，`FilterFIFOAssignment=CAN_FILTER_FIFO0`。
- F407 共 28 个 filter bank（CAN1 用 0~13，CAN2 用 14~27）。只跑 CAN1 时：
  `SlaveStartFilterBank=14`，只占 bank 0~4，**节点扩展不受 bank 数量限制**（节点过滤在软件层）。
- 好处：无论 1 个还是 16 个从机，过滤器配置固定，移植时无需按节点数改写。

### 8.3 TX 模式（重要安全项）

- **`AutoRetransmission` 建议设为 DISABLE（单次发送 / one-shot）**：
  若某节点缺席且开启自动重传，该帧会一直抢占邮箱并让 TEC 快速上涨（≈32 帧即 Bus-Off），
  **一个失联节点可能拖垮整条总线**。单次发送下，丢帧由上层（SDO 重试）兜底，PDO 本就允许丢失。
- 从机侧当前 `AutoRetransmission=ENABLE`（`Core/Lib/can.c:85`），主站不要照抄。
- `AutoBusOff=ENABLE`（硬件自恢复）+ 软件监控计数。
- 邮箱 3 个；core 的 TX 队列按优先级 `CTRL > SDO > NMT` 排空。

### 8.4 其他

- **NVIC**：`CAN1_RX0_IRQn` / `CAN1_SCE_IRQn` 使能，抢占优先级建议 1~2（SysTick 保持 15）；本工程无 STEP 脉冲中断冲突，但仍保持 ISR 极短。
- **CAN2（可选）**：如需双总线（例如一路控制、一路调试），同一 core 建两个 `CanBus` 实例即可，注意两实例共用 filter bank 资源（§8.2）。
- **RAM**：128 KB 充足，RX 环形队列可放大到 128 帧；`CanFrame` 16 B → 2 KB。
- **时钟**：CAN1 时钟使能与 GPIO（PA11/PA12）保持 CubeMX 生成，port 只重配位时序/过滤器/中断。

---

## 9. 与从机协议的兼容性与扩展规则

- **兼容优先**：主站严格实现 v1.1 现有帧格式，不改任何既有字节。
- **扩展规则**：
  - 新增功能一律用**未占用功能码**或**新增 OD Index**（建议 `0x2400+` 段留给主站扩展、`0x200B+` 留给从机参数）。
  - RPDO1 的 FLAG 保留位、RPDO2 Byte7、TPDO2 可增字段——**只在双方都升级时启用**。
  - 广播控制（一帧控多节点）不属现有协议，如需请单独立项（会破坏 PDO 语义）。
- **不做的事**（当前协议无）：应用层 CRC/重传（依赖 CAN 自身 CRC + 自动重传/单次）、SDO 分段、LSS 自动分配节点号、时间同步（SYNC 仅节拍）。
- **节点号分配（已定）**：**静态配置**（每板一拍，简单可靠）；暂不做上电扫描发现，也不开放普通在线改号（R3 陷阱）。

---

## 10. 实施计划与验收

| 阶段 | 内容 | 验收标准 |
|---|---|---|
| P1 底层打通 | port 层 + 位时序修正 + 过滤器 + RX/TX + 统计 | 与从机 500 kbps 通；无错误帧；`bus` 统计正确 |
| P2 单节点闭环 | 节点表 + 心跳监管 + TPDO1 解析 + RPDO1 周期下发 | 单电机跟随目标角；拔线 200 ms 内从机自停并报 EMCY `0x4002` |
| P3 配置与诊断 | SDO 客户端（读 PID/写 PID）+ EMCY + UART CLI | SDO 读 `0x2002`=kp；越界返回 `0x06090030`；超时重试生效 |
| P4 多节点/健壮 | 多节点调度 + LOST/BOOTUP 恢复 + Bus-Off 恢复 + 总线负载监控 | 5~8 节点 @10 ms 稳定；节点上下线自动识别；Bus-Off 后自动恢复 |
| P5 抽象外环接口 | `build_rpdo` 回调 + 多圈展开工具（正转 x 圈）+ 安全联锁接口 | 透传模式下 PC 可经 UART 指定目标；后续外环只填回调，不动 core |
| P6 移植验证 | 整目录拷贝到另一工程（如 `STM32_2026E` 或从机工程） | 只改 port 配置 + config 节点表即可跑通，core 零改动 |
| P7 主从统一 core | 从机 `can.c/motor_can.c` 重构到同一 core（从机角色） | 从机功能回归通过（回环 + 与主站联调），Flash/RAM 不超限 |

**测试用例清单**：位时序复核（示波器/逻辑分析仪测位宽）、过滤器命中/误收统计、SEQ 递增、
SDO 全中止码路径、心跳丢失→LOST、BOOTUP→自动配置、EMCY 汇总、Bus-Off 注入（断开 CANH/CANL）、
多节点总线负载 <50% 无 `rx_dropped`。

---

## 11. 已确认决策（2026-10-18）

| # | 议题 | 决策 | 对设计的影响 |
|---|---|---|---|
| D1 | 节点规模/周期 | **5~8 台 @10 ms** | 总线负载约 22%~36%，无需降速；RX 队列 64 足够（§6.3、§8.4） |
| D2 | 控制模式 | 外环从**其他外设**取控制量，输出**连续闭环角度**（如"正转 x 圈"） | core 保持透传；**多圈展开由 app 侧维护**（§6.5）；暂不用 RPDO2 前馈 |
| D3 | F407 外环职责 | **先透传**（PC/UART → CAN），后续再加外环 | `build_rpdo` 回调先给透传实现，core 不感知业务（§6.5） |
| D4 | SYNC | **不用**，周期模式 | 从机 OD `0x2304` 保持 0；主站不发 `0x080`（§6.5） |
| D5 | 节点号 | **静态配置** | `can_bus_config.h` 维护节点表；不做扫描/在线改号（§9） |
| D6 | USART1 | **PC 调试命令行** | 参考从机 CLI 风格（§附录 A）；命令：`bus/nodes/node/pos/stop/start/sdo/fault` |
| D7 | 主从统一 core | **是**，从机后续也重构到同一 core | core 设计须同时支持主/从角色（§5、§7.1）；新增 P7 阶段（§10） |

> 仍待你后续补充：透传模式下 **PC↔F407 的 UART 报文格式**（D3/D6 的接口细节）。
> 在此之前 P1~P4 不受影响，可先按本文档开工。

---

## 附录 A：与从机源码的对照表

| 从机文件 | 作用 | 上位机如何复用 |
|---|---|---|
| `Core/Lib/can.c/.h` | bxCAN 传输 + 环形队列 + 统计 | **重写为 `can_bus_port_hal.c`**（参数化句柄/位时序/过滤器） |
| `Core/Lib/motor_can.c/.h` | 从机协议服务端 + OD | 帧格式/单位/状态字/故障码**照抄**到 `motor_profile` |
| `docs/CAN_Protocol.md` | 协议权威说明 | 本设计书的依据，扩展时同步更新 |
| `Core/Src/main.c` | 调用时序 + CLI | 参考 `main.c:392-413` 的 Init/Task 顺序与 CLI 风格 |

## 附录 B：关键常量速查

```
NMT=0x000  SYNC=0x080  EMCY=0x080+n  TPDO1=0x180+n  RPDO1=0x200+n
TPDO2=0x280+n  RPDO2=0x300+n  TSDO=0x580+n  RSDO=0x600+n  HB=0x700+n
RPDO1 CMD: NOP=0x00  SET_ANGLE=0x01  SET_VEL=0x02  ENABLE=0x03  DISABLE=0x04
状态字: 0 EN 1 PID 2 INPOS 3 FAULT 4 ENC_OK 5 ONLINE 6 TGT 7 BUSOFF 8-11 STATE
SDO: 读=0x40  写1/2/4=0x2F/0x2B/0x23  读响应=0x4F/0x4B/0x43  写确认=0x60  中止=0x80
心跳: 0x00 BOOTUP  0x04 STOPPED  0x05 OPERATIONAL  0x7F PRE-OP
看门狗只认: RPDO1 / RPDO2 / SYNC, 默认 200ms
```
