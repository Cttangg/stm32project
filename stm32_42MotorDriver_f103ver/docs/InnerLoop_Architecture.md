# 42 电机内环架构（v1.3 物理单位 + 双 profile）

> 适用工程：`stm32_42MotorDriver_f103ver`
> 范围：**单个电机节点的本地内环**——反馈 → 位置控制 → 速度/加速度限制 → STEP 换算 → 硬件脉冲 → TMC2209。
> 外环（轨迹规划、多轴同步）在主机侧；CAN 协议见 `docs/CAN_Protocol.md` v1.3；校准见 `docs/PID_Tuning_Guide.md`。
> 本文描述的是**已实现**的架构，不是提案。

---

## 1. 一句话概括

内环 = **5ms 周期、物理单位（°/s）的位置控制器**，输出「期望角速度」；细分换算与 STEP 脉冲生成完全下沉到 `motor_stepper`，
所以 **切换细分不需要重调 PID**。云台/龙门共用同一套控制算法，仅换两套参数 profile。

```
                 ┌──────────── 5ms 主循环 ────────────┐
 目标角(°) ─────►│ 误差 → PID(物理单位) → 限幅/斜坡    │──► 期望角速度 (°/s)
 (CAN/SDO/串口)  └────────────────────────────────────┘
                          ▲                              │
                          │                              ▼
                 MT6701 角度(°)              MotorStepper_SetVelocityDeg()
                 + 逐样本有效性                          │
                          │                              ▼
                          │                    steps/s = °/s × N/360
                          │                              │
                          │                              ▼
                          │                    TIM3 更新中断 (2×步率)
                          │                              │
                          └──────── 电机/编码器 ◄── TMC2209 ◄── STEP
```

---

## 2. 分层架构

```
┌─────────────────────────────────────────────────────────────┐
│ 配置层   motor_profile (云台/龙门参数表)                     │
│          + CAN SDO 0x2107 / 串口 profile / MOTOR_APP_PROFILE │
├─────────────────────────────────────────────────────────────┤
│ 协议层   motor_can: RPDO/SDO/命令模式/看门狗/TPDO/EMCY       │
│          把主机命令翻译成“目标角 / 前馈 / 模式”              │
├─────────────────────────────────────────────────────────────┤
│ 控制层   motor_pid: 物理单位位置环                           │
│          P + 条件积分 + D-on-measurement + 死区/滞回          │
│          + 静摩擦补偿 + 前馈 + 速度/加速度限制 + 软限位       │
├─────────────────────────────────────────────────────────────┤
│ 换算层   motor_stepper: °/s → steps/s                        │
│          steps_per_rev 由当前细分决定，与 PID 解耦           │
├─────────────────────────────────────────────────────────────┤
│ 脉冲层   TIM3 更新中断：翻转 STEP、计步、到达目标自动停       │
├─────────────────────────────────────────────────────────────┤
│ 驱动层   tmc2209: EN/DIR/MS1/MS2 (GPIO)                      │
├─────────────────────────────────────────────────────────────┤
│ 反馈层   mt6701: I²C 绝对角、单圈/多圈、健康检测              │
└─────────────────────────────────────────────────────────────┘
```

**关键边界**：TMC2209 的 STEP/DIR 不是 MCU 能直接操纵的电流环。这里的“内环”是
**MCU 基于编码器的位置/速度闭环**，输出量是 STEP 频率；TMC2209 内部负责绕组驱动与电流调节。

---

## 3. 模块与职责

| 模块 | 文件 | 职责 |
|---|---|---|
| 反馈 | `mt6701.c/.h` | I²C 读 14-bit 绝对角；单圈/多圈；健康检测与总线恢复 |
| 控制 | `motor_pid.c/.h` | 物理单位误差、P/I/D、状态机、死区、补偿、限幅、软限位 |
| 配置 | `motor_profile.c/.h` | 云台/龙门两套参数表 |
| 换算/脉冲 | `motor_stepper.c/.h` | `deg/s → steps/s`、TIM3 PSC/ARR、STEP ISR、方向 |
| 驱动 | `tmc2209.c/.h` | EN/DIR/MS1/MS2 GPIO |
| 协议 | `motor_can.c/.h` | RPDO/SDO/TPDO/EMCY/心跳、命令模式、看门狗、profile 切换 |
| 调度 | `main.c` | 5ms 控制环、反馈有效性、健康巡检、遥测 |

---

## 4. 单位与坐标

### 4.1 全链路物理单位

| 量 | 内部单位 | 说明 |
|---|---|---|
| 位置 `target/current/err` | `deg` | 单圈 `0~360`；连续模式可负/可多圈 |
| 角速度 `vel_cmd/vel_ref` | `deg/s` | 控制器输出 |
| 角加速度 `max_accel` | `deg/s²` | 速度斜坡 |
| `kp` | `(deg/s)/deg` | |
| `ki` | `(deg/s)/(deg·s)` | |
| `kd` | `(deg/s)/(deg/s)` = 无量纲 | |
| `stiction_comp` / `vel_ff` | `deg/s` | |
| 积分状态 `integral` | `deg·s` | |
| 死区 `deadband_*` / `comp_max_err` | `deg` | |

> **细分不进入 PID**。`motor_pid.h` 里的 `STEPS_PER_REV` 等常量只作为默认/显示用；运行时真正的每圈步数在 `motor_stepper` 的 `steps_per_rev`。

### 4.2 角度语义（单圈 / 连续）

- **单圈 `MOTOR_PID_WRAP`（默认）**：反馈 `0~360`，误差卷绕到 `[-180,180]`，走最短角路径。
- **连续 `MOTOR_PID_CONT`**：反馈由 `MT6701_ReadMultiTurn() + turns×360` 得到连续角，误差不卷绕，适合“转 N 圈”。
- 两种模式的误差由 `axis_error()` 统一处理；软限位在两种模式下都可启用。

### 4.3 步数换算

```
N = 200 × 细分          (每圈步数)
steps/s = (°/s) × N / 360
°/s     = steps/s × 360 / N
```

脉冲引擎上限 **50000 steps/s**，因此：

| 细分 | N | ω 上限 |
|---|---|---|
| 1/8 | 1600 | 11250 °/s |
| 1/16 | 3200 | 5625 °/s |
| 1/32 | 6400 | 2812.5 °/s |
| 1/64 | 12800 | 1406.25 °/s |

直线系统：`v(mm/s) = ω/360 × L`，`v_max = 50000 × L / N`（L=丝杆导程 mm/rev）。

---

## 5. 时间调度

| 任务 | 周期 | 上下文 | 说明 |
|---|---|---|---|
| `UART_Task()` | 每主循环 | 主循环 | 非阻塞串口命令 |
| `MotorCAN_Task()` | 每主循环 | 主循环 | 收帧、TPDO/心跳/看门狗 |
| 编码器健康巡检 | 50ms | 主循环 | `MT6701_CheckHealth()`，异常时可能阻塞约 20ms |
| **位置控制** | **5ms** | 主循环 | 读角度 → PID → 更新 `vel_ref` |
| VOFA 遥测 | 10ms | 主循环 | 串口曲线 |
| TPDO1 | 10ms（默认） | 主循环 | CAN 实时反馈 |
| 心跳 | 1000ms（默认） | 主循环 | CAN 在线 |
| **STEP 脉冲** | 2×步率 | **TIM3 ISR** | 与主循环解耦 |
| CAN 看门狗 | 链路 1s / 控制 200ms | 主循环 | 分级安全策略 |

**核心**：主循环只改“速度/方向”，脉冲由硬件定时器发；5ms 抖动不会直接造成脉冲抖动。

---

## 6. 反馈链

```
MT6701 原始 14-bit
   ↓ I²C 读
单圈角 (0~360°)
   ↓ 按 pos_mode
连续角 (可负/多圈)
   ↓ 差分 / dt
raw_vel (deg/s)
   ↓ 一阶低通 α=d_alpha
filtered_vel (deg/s, 限幅 ±vel_meas_clamp)
```

- 每 5ms 采一次；`dt` 用实测毫秒数，不假定恰好 5ms。
- **逐样本有效性**：`main.c` 比较读取前后 `MT6701_GetErrorCount()` 增量，失败样本**直接拒收**（`ReadDegrees` 失败会返回 0.0，是合法角，不能当真实位置）。
- 持续失效（`!MT6701_IsHealthy()`）→ 禁用 PID + 停 STEP + 上报编码器故障。
- 单圈/连续切换由 `MotorPID_SetMode()` 处理，切模式时目标对齐当前角，避免跳变。

---

## 7. 位置控制器（`motor_pid.c`）

### 7.1 参数（物理单位）

```c
kp, ki, kd          /* 见 §4 */
d_alpha             /* D 低通 0~1 */
max_speed           /* deg/s 输出限幅 */
max_accel           /* deg/s² 斜坡 */
deadband_enter/exit /* deg, 滞回 */
comp_max_err        /* deg, 静摩擦补偿窗口 */
stiction_comp       /* deg/s */
hold_velocity       /* deg/s, HOLDING 输出, 默认 0 */
vel_ff              /* deg/s 前馈 */
vel_meas_clamp      /* deg/s 测量异常限幅 */
settle_time         /* s 到位确认 */
hold_vel_thresh     /* deg/s 保持判定阈值 */
soft_enable/min/max /* 软限位 */
pos_mode            /* WRAP / CONT */
```

### 7.2 单次更新流程

```c
err = axis_error(target - angle);                    // 单圈卷绕 / 连续不卷绕

// D: 测量速度微分 + 低通 + 限幅
if (dt > 0) {
    raw_vel = (angle - last_angle) / dt;
    filtered_vel = α*filtered_vel + (1-α)*raw_vel;
}
filtered_vel = clamp(filtered_vel, ±vel_meas_clamp);

// 状态机（见 7.3）

p_term = kp * err;

// I: 条件积分（HOLDING / 饱和时不积）
if (!HOLDING && !output_saturated) integral += err*dt;
integral = clamp(integral, ±100);
i_term = ki * integral;

d_term = -kd * filtered_vel;

// 输出
if (HOLDING) out = hold_velocity;
else {
    out = p_term + i_term + d_term;
    if (enter < |err| < comp_max_err) out += sign(err)*stiction_comp;
}
out += vel_ff;
out = clamp(out, ±max_speed);            // vel_cmd
vel_ref += clamp(out - vel_ref, ±max_accel*dt);   // 加速度斜坡
```

### 7.3 状态机（5 态）

```
                 SetTarget / UpdateReference
 DISABLED ─────────────────────────────► MOVING
    ▲                                       │  ▲
    │ Disable                               │  │ |err|≥deadband_exit
    └───────────────────────────────────────┘  │
                                            HOLDING
                                               ▲
                    |err|<enter 且 速度/参考/前馈 都小
                                               │
                                          SETTLING ──(settle_time)──┘
                                               │
         |err|<enter 但仍在动 → APPROACHING ────┘
```

| 状态 | 条件 | 输出 | 积分 |
|---|---|---|---|
| DISABLED | 未使能 | 0 | 清零 |
| MOVING | `\|err\| ≥ deadband_enter` | PID+补偿+前馈 | 累积（未饱和） |
| APPROACHING | 进入死区但仍在动 | 同上 | 累积 |
| SETTLING | 误差/实测速度/`vel_ref`/`vel_ff` 均小，计时中 | 同上（仍可修正） | 累积 |
| HOLDING | SETTLING 持续 `settle_time` | `hold_velocity + vel_ff`（默认 0） | 冻结 |

- **进入 HOLDING 必须同时满足**：`|err|<deadband_enter`、`|filtered_vel|<hold_vel_thresh`、`|vel_ref|<hold_vel_thresh`、`|vel_ff|<hold_vel_thresh`，并持续 `settle_time`。
- **退出 HOLDING**：`|err| ≥ deadband_exit`（滞回，防边界抖动）。
- 因此跟踪模式下即使误差很小，只要前馈要求运动，也不会误入 HOLDING。

### 7.4 两个目标更新 API

| API | 用途 | 行为 |
|---|---|---|
| `MotorPID_SetTarget()` | 点到点新运动 / SDO 目标 / 串口 pos | 清积分、滤波、斜坡、settle；`state=MOVING` |
| `MotorPID_UpdateReference()` | TRACKING 周期更新参考 | **只改目标**（未使能时使能），保留控制器历史状态 |

> 这样龙门每周期下发轨迹参考时，不会反复清空积分/斜坡/滤波。

### 7.5 软限位

`MotorPID_SetSoftLimits(en, min, max)`：目标角超出 `[min,max]` 时**钳位**（不报错）。
建议受限位轴启用，配合连续模式使用。

---

## 8. 应用配置（profile）

### 8.1 两套参数（同一算法）

| 参数 | 云台 `GIMBAL` | 龙门 `GANTRY` |
|---|---|---|
| 细分 | 32 | 16 |
| `kp` | 8.4375 | 8.4375 |
| `ki` | 0.5625 | **0**（PD + 前馈） |
| `kd` | 0.703125 | 0.703125 |
| `max_speed` | 1080 °/s | 1440 °/s |
| `max_accel` | 5400 °/s² | 10800 °/s² |
| `deadband_enter/exit` | 0.05 / 0.5° | 0.05 / 0.5° |
| `stiction_comp` | 8.4375 °/s | 0 |
| `vel_meas_clamp` | 150 °/s | 400 °/s |
| `settle_time` | 0.15s | 0.10s |
| `hold_vel_thresh` | 2.0 °/s | 2.0 °/s |

> 均为**初始试验值**，需按实机整定；详见 `docs/PID_Tuning_Guide.md`。

### 8.2 选择与切换

- 编译期默认：`MOTOR_APP_PROFILE`（`motor_profile.h`）。
- 运行时：CAN SDO `0x2107`（0=云台 1=龙门）或串口 `profile 0/1`。
- 切换流程（`MotorCAN_SetProfile`）：
  1. `MotorPID_Disable` + `MotorStepper_Stop`（先安全停机）；
  2. `TMC2209_SetMicrostep`；
  3. `MotorStepper_SetStepsPerRev(200×细分)`；
  4. `MotorProfile_LoadPID`；
  5. 同步位置模式、清前馈。
- **RAM 生效**，复位恢复 `MOTOR_APP_PROFILE`；量产值应写回 `motor_profile.c` 重新编译。

### 8.3 为什么细分与 PID 解耦

PID 输出是 `°/s`，细分只改变 `°/s → steps/s` 的比例。因此：

- 1/16 或 1/32 下，同样的物理增益产生同样的物理运动；
- 不需要在切细分时缩放 `kp/ki/kd/max_speed/max_accel/stiction/vel_ff`；
- 真正决定增益的仍是惯量、负载、摩擦、传动与共振。

---

## 9. STEP 换算层（`motor_stepper.c`）

```c
void MotorStepper_SetStepsPerRev(uint32_t n);   // 切细分时调用
void MotorStepper_SetVelocityDeg(float deg_s);  // PID 用
void MotorStepper_SetVelocity(float steps_s);   // 开环用
```

```c
/* 换算 */
steps_s = deg_s * g_steps_per_rev / 360.0f;
```

- `g_steps_per_rev` 默认 6400（1/32），由 profile / `ms` / SDO `0x2001` 更新。
- 换算后的步率再进入脉冲引擎；所有 PID 参数保持物理单位不变。

---

## 10. 脉冲引擎

### 10.1 速度 → 定时器参数

```
TIM3 时钟 72MHz
更新率 = 2 × 步率
d   = 72e6 / (2 × rate)
psc = ceil(d / 65536) - 1     // 保证 ARR ≤ 65535
arr = d / (psc+1) - 1
```

- 步率上限 50000 steps/s（更新率 100kHz）。
- 改速度时：停表 → 写 PSC/ARR → `EGR` 装载 → 清标志 → 重启 → 相位归零。

### 10.2 ISR

```c
if (phase == 0) { STEP=高; step_count++; 到达目标则停表; }
else            { STEP=低; }
phase ^= 1;
```

- 一高一低 = 一步；ISR 只做 GPIO 翻转 + 计数，不读编码器、不跑 PID、不发 CAN。

### 10.3 方向

```c
正速度: dir = MOTOR_DIR_INVERT ? CW : CCW
负速度: dir = MOTOR_DIR_INVERT ? CCW : CW
```

- 当前 `MOTOR_DIR_INVERT = 0`：正速度 → CCW（应使编码器角度增大）。
- 方向变化：**停表 → 写 DIR → 重启**；首个更新周期提供 DIR setup time。

### 10.4 停止语义

`MotorStepper_Stop()`：关 TIM3、STEP 拉低、步率清零。
**只停脉冲，不拉高 EN**，因此电机仍通电保持转矩。需要释放力矩用 NMT Stop / `enable 0`。

---

## 11. 与 CAN / 外环的接口

| 方向 | 报文 | 内容 |
|---|---|---|
| 主→从 | RPDO1 `0x200+ID` | `CMD` + 参数（目标角 0.001° / 开环速度 0.001°/s）+ SEQ + FLAGS |
| 主→从 | RPDO2 `0x300+ID` | 目标角 + 速度前馈（0.1 °/s/LSB） |
| 主→从 | SDO `0x600+ID` | 参数读写（物理单位） |
| 从→主 | TPDO1 `0x180+ID` | 状态字 + 当前角（0.001°）+ 角速度（0.1 °/s, v1.4） |
| 从→主 | TPDO2 `0x280+ID` | 故障 + 误差 + `vel_cmd/vel_ref`（0.1 °/s） |
| 从→主 | EMCY `0x080+ID` | 故障码 + 寄存器 + I²C 错误计数 |

### 11.1 命令模式（OD `0x210C`）

| 模式 | RPDO1 更新方式 | 控制帧超时 |
|---|---|---|
| `PTP` (0) | `MotorPID_SetTarget`（新运动） | 不生效；链路超时只上报，不打断锁存运动 |
| `TRACKING` (1，默认) | `MotorPID_UpdateReference`（不清状态） | 200ms 无 RPDO/SYNC → 安全停机 |

### 11.2 分级看门狗

| 监测 | OD | 默认 | 动作 |
|---|---|---|---|
| 链路（任意主机帧） | `0x2305` | 1000ms | `CAN_ONLINE=0` + 报 `0x4002`；PTP 下不停机 |
| 控制帧（RPDO/SYNC） | `0x2303` | 200ms | 仅 TRACKING：停脉冲 + 禁 PID + 报 `0x4002` |
| 组参考（v1.4，已分组+TRACKING） | `0x2113` | 50ms | 优先于 `0x2303`，超时安全停机 |
| 预装载（v1.4 STAGE） | `0x2112` | 100ms | 未等到 COMMIT → 丢缓存 + `SYNC_ACK(REJECTED)` |
| 编码器新鲜度 | — | 连续失败阈值 | 停 STEP + 报编码器故障 |

### 11.4 v1.4 组同步（从机侧）

- 节点保持**唯一节点 ID**；组控制通过 `group_id`（OD `0x2110`）+ 广播 `SYNC 0x080` 实现。
- RPDO1 `FLAG.bit1=STAGE_SYNC`：只缓存目标，回 `SYNC_ACK(READY)`，不运动。
- `SYNC[group, seq, action]`：
  - `COMMIT` → 按 `cmd_mode` 调 `SetTarget` 或 `UpdateReference`，回 `COMMITTED`；
  - `ABORT_PENDING` → 丢缓存；
  - `GROUP_STOP` → 停脉冲 + 锁存 `GROUP_FAULT`（NMT Reset 清除）。
- `SYNC_ACK = 0x380+ID`，状态 `0=REJECTED 1=READY 2=COMMITTED 4=STOPPED 5=FAULT`。
- 第一版只同步位置；RPDO2 速度前馈尚未纳入 STAGE/COMMIT。

### 11.3 遥测

- **TPDO1**：`STATE[11:8]` = `0 DISABLED / 1 MOVING / 2 APPROACHING / 3 SETTLING / 4 HOLDING`；
  v1.4 新增 `bit12=SYNC_ARMED`（已预装载）、`bit13=GROUP_FAULT`（组故障锁存）。
- **TPDO2**（默认关，`0x2302` 设周期）：`vel_cmd/vel_ref` 单位 0.1 °/s。
- **串口 VOFA**（10ms）：`angle,target,error,vel_cmd,vel_ref,d_term,i_term`（全物理单位）。

---

## 12. 安全与故障

| 机制 | 位置 | 行为 |
|---|---|---|
| 逐样本有效性 | `main.c` 5ms 环 | 读失败样本拒收，不喂 PID |
| 持续编码器失效 | `main.c` | 禁用 PID + 停 STEP |
| I²C 锁死恢复 | `mt6701.c` | 连续失败≥3 → 9 脉冲 + STOP 恢复；失败保持“不健康” |
| 堵转/失步 | `motor_can.c` | PID 使能 + `\|err\|>30°` + `\|v\|<2°/s` 持续 1.5s → `0x3000` |
| CAN 看门狗 | `motor_can.c` | 分级停机/上报 |
| 软限位 | `motor_pid.c` | 目标钳位 |
| 速度/加速度限幅 | `motor_pid.c` | 防过速/丢步 |
| 积分限幅 | `motor_pid.c` | 防 windup |

> 故障时默认“停脉冲 + 禁 PID”，但**不释放 EN**，保持力矩；是否断电按机械风险决定。

---

## 13. 实时性与已知限制

- 控制周期 5ms，主循环还跑 CAN/UART/健康巡检，节拍有抖动；PID 用实测 `dt` 补偿。
- 编码器异常时 `MT6701_CheckHealth()` 可能阻塞约 20ms（I²C 恢复）；后续可改非阻塞状态机。
- 脉冲抖动与主循环无关（TIM3 独立）。
- 连续模式参考点为上电时刻，掉电丢圈；绝对回零未实现。
- TPDO2 误差为 int16 0.01°（±327°），连续模式大误差会饱和，仅诊断。
- `vel_meas_clamp` 是测量异常限幅，不等于 `max_speed`；高速运行时应 ≥1.2× 实际最高速。
- 开环 `CMD=0x02` 的方向切换未强制零速（闭环由斜坡保证经过零速）。

---

## 14. 文件索引

| 功能 | 文件 |
|---|---|
| 角度读取 / 多圈 / 健康 | `Core/Lib/mt6701.c/.h` |
| PID / 状态机 / 软限位 | `Core/Lib/motor_pid.c/.h` |
| 云台/龙门参数 | `Core/Lib/motor_profile.c/.h` |
| 换算层 / 脉冲引擎 | `Core/Lib/motor_stepper.c/.h` |
| GPIO 驱动 | `Core/Lib/tmc2209.c/.h` |
| CAN 协议 | `Core/Lib/motor_can.c/.h`、`Core/Lib/can.c/.h` |
| 5ms 调度 / 反馈有效性 | `Core/Src/main.c` |
| CAN 中断 | `Core/Src/stm32f1xx_it.c` |

---

## 15. 典型运行示例（TRACKING）

1. 主机写 `0x2107=1` 选龙门 → 从机停机、切 1/16、装龙门参数。
2. 主机每 10ms 发 RPDO1：`CMD=0x01`，目标角（0.001°）。
3. 从机 `UpdateReference()` 更新目标；每 5ms：
   - 读角度（逐样本校验）→ `filtered_vel`；
   - 计算 `err` → P/I/D + 前馈 → 限幅 → 加速度斜坡 → `vel_ref`（°/s）；
   - `SetVelocityDeg()` → 换算 steps/s → TIM3 发脉冲。
4. 主机可选 RPDO2 下发速度前馈（0.1 °/s）。
5. TPDO1 每 10ms 回角度/速度/状态；主机据此做外环。
6. 主机断流 → TRACKING 看门狗 200ms → 停脉冲 + EMCY `0x4002`。
7. 到位：`SETTLING` 持续 `settle_time` → `HOLDING`，停脉冲、保持转矩。

---

## 16. 调参与验证

- 参数整定步骤、命令与记录模板：`docs/PID_Tuning_Guide.md`。
- 协议字段/对象字典：`docs/CAN_Protocol.md` v1.3。
- 协议迁移（上位机）：`stm32_CAN_UPPERMACHINE_f407ver/docs/CAN_v1.3_Migration.md`。

**验收不看“能到位置”，而看**：阶跃上升/过冲/稳定时间、静止噪声与 HOLDING 稳定性、高速跟随误差、`vel_cmd` 饱和、是否丢步、故障是否按设计停机上报。
