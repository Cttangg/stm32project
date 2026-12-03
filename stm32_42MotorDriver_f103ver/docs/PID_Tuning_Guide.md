# 42 电机双模式 PID / 细分 / 速度校准指南

> 适用：`stm32_42MotorDriver_f103ver`（从机固件，协议 v1.3，物理单位）
> 目标：分别整定 **云台 `GIMBAL`** 与 **龙门 `GANTRY`** 两套参数。
> 前置：先按 `docs/CAN_v1.3_Migration.md` 完成上位机单位升级（或使用本文的原始 SDO 方法）。

---

## 0. 校准原则（务必按顺序）

1. **先定机械/脉冲层**：细分 → 方向 → `max_speed` → `max_accel`。
2. **再调控制层**：死区 → P → D →（必要时）I → 静摩擦 → settle。
3. **两套 profile 分开整定**，不共用一组数值。
4. **在线调参只写 RAM**；切 profile / 复位会还原 `motor_profile.c` 的表。调好后必须写回表并重编译。

---

## 1. 三种下发命令的入口

### 1.1 从机串口（USART1，115200，Linux tty 风格）
| 命令 | 作用 |
|---|---|
| `help` / `?` | 命令列表 |
| `can` | CAN 状态 + 寄存器 |
| `node <1-127>` | 节点号（RAM） |
| `profile <0\|1>` | 选云台/龙门（会先停机，设细分+参数） |
| `ms <8\|16\|32\|64>` | 手动改细分（与 profile 会互相覆盖） |
| `enable <0\|1>` | 使能/失能 |
| `dir <0\|1>` | 方向 |
| `step <N>` | 开环走 N 步（500 步/s） |
| `pos <deg>` | 单圈定位（PTP） |
| `pid on\|off` | 闭环开关 |
| `pkp <v>` / `pki <v>` / `pkd <v>` | 直接写增益（物理单位） |
| `cantx` | 立即发一帧 TPDO1（TX 自检） |

### 1.2 上位机 CLI（CAN）
| 命令 | 作用 |
|---|---|
| `pos <id> <deg>` | 目标角 |
| `cw <id> <turns> [rpm]` / `ccw ...` | 相对转动 |
| `move <id> <±turns> [rpm]` | 带符号相对转动 |
| `enable <id>` / `stop <id>` / `start <id>` / `preop <id>` | 使能/停止/NMT |
| `pkp <id> <v>` / `pki` / `pkd` | 写增益（float → 0x2002/03/04） |
| `vmax <id> <°/s>` | 写 `max_speed`（0x2005）**按 °/s 填** |
| `ms <id> <8\|16\|32\|64>` | 写细分（0x2001） |
| `mode <id> <0\|1>` | 单圈/连续（0x2105） |
| `rd <id> <index_hex> [sub]` | 读对象（4B 显示 hex + i32；2B/1B 显示十进制） |
| `wr <id> <index_hex> <int32>` | 写 4 字节整数（软限位等） |
| `nodes` / `scan` / `can` | 诊断 |

> **注意**：`cw/ccw/move` 带 `rpm` 时，旧上位机会把 rpm 换算成 **steps/s** 写 `max_speed`。在完成 v1.3 迁移前，**不要用 `rpm` 参数**；请先用 `vmax` 显式设 `max_speed`，再 `move <id> <turns>`（不带 rpm）。

### 1.3 通用 SDO（任意 CAN 工具/自己上位机）
请求帧 COB-ID = `0x600 + id`，8 字节：
```
写 f32  : [0x23, idx_lo, idx_hi, sub, b0,b1,b2,b3]   (IEEE754 小端)
写 i32  : [0x23, idx_lo, idx_hi, sub, b0,b1,b2,b3]
写 u16  : [0x2B, idx_lo, idx_hi, sub, b0,b1, 0,0]
写 u8   : [0x2F, idx_lo, idx_hi, sub, v, 0,0,0]
读      : [0x40, idx_lo, idx_hi, sub, 0,0,0,0]
```
响应 COB-ID = `0x580 + id`，`[0x60,...]`=写确认，`[0x4F/0x4B/0x43,...]`=读 1/2/4 字节，`[0x80,...]`=中止。

> 若上位机没有通用 float/byte 写命令，先按 **§9 附录** 加 `wf/wb/w16/rf`，后面命令即可直接使用。

---

## 2. 校准步骤（逐步 + 命令）

以下以 **节点 1** 为例。先确认通信：

```
# 上位机
nodes
scan
rd 1 1018 3          # 版本，应为 0x00010003
# 从机串口
can                  # state=5 online=1, tx 递增
```

### 步骤 1：选 profile + 细分

```
# 从机串口
profile 0            # 云台: ms=32 + 云台参数
profile 1            # 龙门: ms=16 + 龙门参数

# 或上位机（需 wb 命令）
wb 1 2107 0          # 0=云台 1=龙门

# 验证
rd 1 2001            # 细分 (8/16/32/64)
rd 1 2002            # kp
```

> 手动改细分（会与 profile 冲突）：
> ```
> ms 32                # 从机串口
> ms 1 32              # 上位机
> ```
> 量产建议：直接改 `motor_profile.c` 的 `microstep`，不要手动 `ms`。

**细分选择参考**

| 细分 | N=200×ms | 脉冲上限 50000 步/s 对应 ω | 适用 |
|---|---|---|---|
| 1/8 | 1600 | 11250 °/s | 龙门高速、脉冲紧张 |
| 1/16 | 3200 | 5625 °/s | 龙门起点 |
| 1/32 | 6400 | 2812.5 °/s | 云台起点 |
| 1/64 | 12800 | 1406.25 °/s | 云台极低速平滑 |

直线速度上限：`v_max = 50000 × L / N`（L=丝杆导程 mm/rev）。
例：L=2mm，1/16 → 31.25 mm/s；1/32 → 15.6 mm/s。

### 步骤 2：方向与开环

```
# 从机串口
dir 0
enable 1
step 200             # 应看到正向转动约 200 步
dir 1
step 200             # 应反向
```
确认“正速度 → 编码器角度增大”。若反了，改 `motor_stepper.h` 的 `MOTOR_DIR_INVERT`。

### 步骤 3：max_speed（°/s）

```
# 上位机：显式设速度上限（单位 °/s）
vmax 1 1080
# 或通用 SDO：wf 1 2005 1080
```

测试（不要带 rpm）：
```
move 1 3             # 相对转 3 圈
pos 1 0
pos 1 180
```
逐级提高 `vmax`（如 300 → 600 → 900 → 1200），观察：
- 角度累计误差（`rd 1 2101`）、异响、堵转、TMC 温升；
- 是否丢步。

**取实测无丢步速度的 70~80%**。校核 `vmax × N / 360 ≤ 50000`。

### 步骤 4：max_accel（°/s²）

```
# 上位机（需 wf）
wf 1 2006 5400       # 云台起点
wf 1 2006 10800      # 龙门起点
```

反复 `pos 1 0` / `pos 1 90`，逐级提高 `max_accel`，直到出现丢步/过冲；**取 50~70%**。
龙门：`max_accel` 应 ≥ 主机轨迹加速度，避免节点先饱和。

### 步骤 5：死区

先测静止噪声：
```
pos 1 90
# 停稳后连续读/看 TPDO1 角度抖动（0.001°）
rd 1 2101
```

```
wf 1 2007 0.10       # deadband_enter (°)
wf 1 2008 0.50       # deadband_exit (°)
```
建议：
- `enter` ≈ 3~5 倍静止噪声，且 ≥ 0.022°（1 LSB）；
- `exit` ≈ 3~5 × enter，但 ≤ 允许定位误差；
- 龙门按 `Δθ = 360·Δx/L` 折算。

验证到位：TPDO1 状态 `STATE=4 (HOLDING)`、`IN_POSITION=1`。

### 步骤 6：PID（P → D → I）

**起点：`ki=0, kd=0, stiction=0`**
```
pkp 1 4
pki 1 0
pkd 1 0
wf 1 200A 0
```

- **P**：`pkp 1 4` → `6` → `8` → `10`，每档做 `pos 1 30` / `pos 1 0`。出现 10~20% 过冲或临界振荡 → 回退 20~30%。
- **D**：`pkd 1 0` → `0.3` → `0.7` → `1.0`，抑制过冲；过大则噪声/抖振。
- **I（仅云台）**：有持续静差时 `pki 1 0.1` → `0.3` → `0.56`。龙门 **保持 0**。
- **静摩擦**：仅小误差长时间不动时 `wf 1 200A 2~8`；出现正反来回脉冲立刻减小。

**单位提醒**：`kp` = (deg/s)/deg；`ki` = (deg/s)/(deg·s)；`kd` 无量纲。

### 步骤 7：settle / 测量限幅 / 补偿窗口

```
wf 1 200B 0.15       # settle_time (s)
wf 1 200C 1200       # vel_meas_clamp (°/s), 取 ≥1.2× 实际最高速
wf 1 200D 0.5        # comp_max_err (°)
wf 1 200E 2.0        # hold_vel_thresh (°/s)
```

### 步骤 8：前馈（龙门）

主机通过 RPDO2 下发 `vel_ff`（int16，**0.1 °/s/LSB**）：
```
COB 0x300+id: [01 | target_mdeg(int32) | ff_01dps(int16) | 00]
```
先纯 P 跟踪测稳态误差，再用前馈抵消，最后微调 `kp`。**不要用速度积分硬顶**。

### 步骤 9：保存

把最终值写回 `Core/Lib/motor_profile.c`：
```c
static const MotorProfileCfg k_gimbal = { ... };
static const MotorProfileCfg k_gantry = { ... };
```
重新 `cmake --build --preset Debug/Release` 并烧录。

---

## 3. 两套参数记录模板

### 3.1 云台 `GIMBAL`（节点 __，细分建议 32）
| 参数 | OD | 单位 | 起点 | 实测/最终 | 备注 |
|---|---|---|---|---|---|
| microstep | 0x2001 | — | 32 | | |
| kp | 0x2002 | (deg/s)/deg | 8.4375 | | |
| ki | 0x2003 | (deg/s)/(deg·s) | 0.5625 | | |
| kd | 0x2004 | — | 0.703125 | | |
| max_speed | 0x2005 | °/s | 1080 | | ≤ 50000·360/N |
| max_accel | 0x2006 | °/s² | 5400 | | |
| deadband_enter | 0x2007 | ° | 0.05 | | ≥噪声 |
| deadband_exit | 0x2008 | ° | 0.5 | | |
| d_alpha | 0x2009 | 0~1 | 0.8 | | |
| stiction_comp | 0x200A | °/s | 8.4375 | | 有爬行才加 |
| settle_time | 0x200B | s | 0.15 | | |
| vel_meas_clamp | 0x200C | °/s | 150 | | ≥1.2×最高速 |
| comp_max_err | 0x200D | ° | 0.5 | | |
| hold_vel_thresh | 0x200E | °/s | 2.0 | | |
| 阶跃 5° 上升/过冲/稳定 | — | — | — | | |
| 静止抖动 | — | ° | — | | |

### 3.2 龙门 `GANTRY`（节点 __，细分建议 16）
| 参数 | OD | 单位 | 起点 | 实测/最终 | 备注 |
|---|---|---|---|---|---|
| microstep | 0x2001 | — | 16 | | |
| kp | 0x2002 | (deg/s)/deg | 8.4375 | | |
| ki | 0x2003 | (deg/s)/(deg·s) | **0** | | 先 PD+FF |
| kd | 0x2004 | — | 0.703125 | | |
| max_speed | 0x2005 | °/s | 1440 | | 按导程反算 |
| max_accel | 0x2006 | °/s² | 10800 | | ≥主机轨迹 |
| deadband_enter | 0x2007 | ° | 0.05 | | 按线性误差折算 |
| deadband_exit | 0x2008 | ° | 0.5 | | |
| d_alpha | 0x2009 | 0~1 | 0.8 | | |
| stiction_comp | 0x200A | °/s | 0 | | |
| settle_time | 0x200B | s | 0.10 | | |
| vel_meas_clamp | 0x200C | °/s | 400 | | ≥1.2×最高速 |
| comp_max_err | 0x200D | ° | 0.5 | | |
| hold_vel_thresh | 0x200E | °/s | 2.0 | | |
| 最大/RMS 跟随误差 | — | ° | — | | 高速段测 |
| 限幅发生次数 | — | 次 | — | | `vel_cmd` 顶到 max_speed |

---

## 4. 常用换算

```
N = 200 × 细分
ω(°/s) = steps/s × 360 / N
steps/s = ω × N / 360
rpm = ω / 6
ω = rpm × 6
直线速度 v(mm/s) = ω/360 × L
按直线误差反算角误差：Δθ = 360·Δx / L
RPDO2/TPDO2 原始 LSB → °/s：×0.1
TPDO1 角速度原始 LSB → °/s：×0.01
```

---

## 5. 常见现象与处理

| 现象 | 处理 |
|---|---|
| 到位来回抖 | 加大 `deadband_enter`；减小 `ki`/`stiction`；`kd` 过大也会抖 |
| 持续静差 | 小量加 `ki`（云台）或 `stiction_comp` |
| 阶跃过冲大 | 加 `kd` 或降 `kp` |
| 跟踪滞后（龙门） | 加 RPDO2 前馈；再微调 `kp` |
| 高速丢步/异响 | 降 `max_accel`/`max_speed`，查 TMC 电流与温升，或降细分 |
| `vel_cmd` 常顶到 `max_speed` | 提高 `max_speed` 或降增益 |
| D 项被削平 | `vel_meas_clamp` 太小（≥1.2×实际最高速） |
| 静止时单步来回 | 死区太小或 `stiction` 过大 |
| 复位后参数变了 | SDO 只写 RAM；写回 `motor_profile.c` |

---

## 6. 验收指标

- 阶跃：上升时间、最大过冲、稳定时间；
- 静止：角度噪声、是否反复正反脉冲、HOLDING 稳定性；
- 高速：最大/RMS 跟随误差、`vel_cmd` 饱和次数、丢步；
- 脉冲：最高频率下 ISR 占用/延迟、换向毛刺；
- 安全：拔编码器停 STEP、CAN 断流停机、软限位钳位。

---

## 7. 新 OD 速查（v1.3 调参用）

| OD | 名称 | 类型 | 单位 |
|---|---|---|---|
| 0x2002/03/04 | kp/ki/kd | f32 | 见 §2 |
| 0x2005 | max_speed | f32 | °/s |
| 0x2006 | max_accel | f32 | °/s² |
| 0x2007/08 | deadband_enter/exit | f32 | ° |
| 0x2009 | d_alpha | f32 | 0~1 |
| 0x200A | stiction_comp | f32 | °/s |
| 0x200B | settle_time | f32 | s |
| 0x200C | vel_meas_clamp | f32 | °/s |
| 0x200D | comp_max_err | f32 | ° |
| 0x200E | hold_vel_thresh | f32 | °/s |
| 0x2107 | profile | u8 | 0/1 |
| 0x2108/09/0A | soft_min/max/en | i32/i32/u8 | 0.001° |
| 0x210C | cmd_mode | u8 | 0=PTP 1=TRACKING |
| 0x2302 | TPDO2 周期 | u16 | ms（0=关） |
| 0x2303 | 控制帧超时 | u16 | ms |
| 0x2305 | 链路超时 | u16 | ms |

---

## 8. 上位机需要补的通用 SDO 命令（推荐）

现有 `wr` 只能写 4 字节整数，无法写 float/u16。建议在 `can_cli.c` 加 `wf/wb/w16/rf`（代码见 §9）。加完后本文所有 `wf/wb/w16` 命令可直接使用。

---

## 9. 附录：上位机通用 SDO 命令代码

在 `can_cli.c` 的 `sdo_write_i32` 之后加：

```c
static void sdo_write_u16(uint32_t id, uint16_t index, uint16_t v)
{
    if (CanMaster_SdoWrite(s_m, (uint8_t)id, index, 0, &v, 2, cli_sdo_done, 0) != 0)
        cli_sendl("ERR: SDO busy/no node");
}

static void cli_sdo_float_done(void *ctx, uint8_t node, uint16_t index, uint8_t sub,
                               CanSdoResult res, const uint8_t *data, uint8_t len)
{
    (void)ctx; (void)sub;
    if (res == CAN_SDO_OK && len == 4u) {
        float f; memcpy(&f, data, 4);
        cli_str("SDO "); cli_dec(node); cli_str(" "); cli_hex16(index);
        cli_str(" = "); cli_float(f); cli_sendl("");
    } else {
        cli_sendl("SDO ERR");
    }
}
```

在 `cli_process()` 末尾、`ERR: unknown command` 之前加：

```c
if (!strcmp(cmd, "wf")) {
    p = arg; t1 = tok(&p); t2 = tok(&p); t3 = tok(&p);
    if (t1 && t2 && t3)
        sdo_write_float((uint32_t)strtoul(t1,0,0),
                        (uint16_t)strtoul(t2,0,16), strtof(t3,0));
    else cli_sendl("usage: wf <id> <index_hex> <float>");
    return;
}
if (!strcmp(cmd, "wb")) {
    p = arg; t1 = tok(&p); t2 = tok(&p); t3 = tok(&p);
    if (t1 && t2 && t3)
        sdo_write_byte((uint32_t)strtoul(t1,0,0),
                       (uint16_t)strtoul(t2,0,16), (uint8_t)strtoul(t3,0,0));
    else cli_sendl("usage: wb <id> <index_hex> <byte>");
    return;
}
if (!strcmp(cmd, "w16")) {
    p = arg; t1 = tok(&p); t2 = tok(&p); t3 = tok(&p);
    if (t1 && t2 && t3)
        sdo_write_u16((uint32_t)strtoul(t1,0,0),
                      (uint16_t)strtoul(t2,0,16), (uint16_t)strtoul(t3,0,0));
    else cli_sendl("usage: w16 <id> <index_hex> <u16>");
    return;
}
if (!strcmp(cmd, "rf")) {
    p = arg; t1 = tok(&p); t2 = tok(&p); t3 = tok(&p);
    if (t1 && t2)
        CanMaster_SdoRead(s_m, (uint8_t)strtoul(t1,0,0),
                          (uint16_t)strtoul(t2,0,16),
                          t3 ? (uint8_t)strtoul(t3,0,0) : 0,
                          cli_sdo_float_done, 0);
    else cli_sendl("usage: rf <id> <index_hex> [sub]");
    return;
}
```

并在 `cli_help()` 中补充：
```c
cli_sendl("  wf <id> <idx_hex> <float> | wb <id> <idx_hex> <byte> | w16 <id> <idx_hex> <u16>");
cli_sendl("  rf <id> <idx_hex> [sub]   read as float");
```
