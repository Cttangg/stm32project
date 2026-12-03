# 上位机迁移指南：CAN 协议 v1.2 → v1.3

> 目标：让本上位机（`stm32_CAN_UPPERMACHINE_f407ver`）适配从机
> `stm32_42MotorDriver_f103ver` 的 **CAN 协议 v1.3**。
> 协议基准：从机 `docs/CAN_Protocol.md` v1.3。
> 影响面：**速度/加速度单位从 `steps/s` 改为物理单位 `°/s`、`°/s²`**；新增 profile / 软限位 / 命令模式 / 分级看门狗；PID 状态机新增 `SETTLING`。

---

## 0. 一句话结论

角度帧格式**不变**；**所有速度/加速度数值的含义变了**。上位机必须：
1. 把 `max_speed/max_accel/stiction/vel_ff/vel_cmd/vel_ref` 从步频单位改为物理单位；
2. 可选地支持新的 OD（profile、软限位、命令模式、链路超时）；
3. 建议启动时读版本 `0x1018.3`，据此选择新旧单位，兼容存量 v1.2 从机。

---

## 1. 协议差异速查（v1.2 → v1.3）

| 项 | v1.2 | v1.3 |
|---|---|---|
| RPDO1 `CMD=0x02` 开环速度 | int32 **1 步/s** | int32 **0.001 °/s** |
| RPDO2 速度前馈 | int16 **1 步/s** | int16 **0.1 °/s** |
| TPDO2 `vel_cmd` | int16 **1 步/s** | int16 **0.1 °/s** |
| TPDO2 `vel_ref` | int16 **1 步/s** | int16 **0.1 °/s** |
| TPDO1 角速度 `vel_01dps` | int16 0.01 °/s | **不变** |
| SDO `0x2005 max_speed` | f32 步/s | f32 **°/s**（0~3600） |
| SDO `0x2006 max_accel` | f32 步/s² | f32 **°/s²**（0~360000） |
| SDO `0x200A stiction_comp` | f32 步/s | f32 **°/s**（0~1000） |
| TPDO1 STATE[11:8] | 0..3 | **0=DISABLED 1=MOVING 2=APPROACHING 3=SETTLING 4=HOLDING** |
| 看门狗 | 单一 200ms | 链路超时(0x2305, 1s) + 控制帧超时(0x2303, 200ms) + 编码器 |
| 版本 `0x1018.3` | 0x00010002 | **0x00010003** |

新增 OD：

| Index | 名称 | 类型 | 说明 |
|---|---|---|---|
| 0x2107 | profile | u8 | 0=云台 1=龙门；写入会先停机再切细分/参数 |
| 0x2108 | soft_min | i32 0.001° | 软下限 |
| 0x2109 | soft_max | i32 0.001° | 软上限 |
| 0x210A | soft_en | u8 | 软限位使能 |
| 0x210C | cmd_mode | u8 | 0=PTP 1=TRACKING |
| 0x2305 | link_timeout | u16 ms | 任意主机帧超时 |

---

## 2. 必改点（上位机代码）

### 2.1 `Core/Lib/can_bus/motor_profile.h`

1) `MOTOR_CMD_SET_VEL` 注释改为物理单位：
```c
#define MOTOR_CMD_SET_VEL    0x02u   /* int32 = 0.001 °/s (开环, 带符号) */
```

2) `MOTOR_STEPS_PER_REV` 仅用于诊断；**不要再拿它换算 max_speed**。可保留并注明：
```c
/* 仅诊断/显示用; v1.3 起 max_speed 已是 °/s, 不再需要步频换算 */
#define MOTOR_STEPS_PER_REV  6400.0f
```

3) 补充新 OD 与常量：
```c
#define MOTOR_OD_PROFILE       0x2107u
#define MOTOR_OD_SOFT_MIN      0x2108u
#define MOTOR_OD_SOFT_MAX      0x2109u
#define MOTOR_OD_SOFT_EN       0x210Au
#define MOTOR_OD_CMD_MODE      0x210Cu
#define MOTOR_OD_LINK_TIMEOUT  0x2305u

#define MOTOR_PROFILE_GIMBAL   0u
#define MOTOR_PROFILE_GANTRY   1u
#define MOTOR_CMDMODE_PTP      0u
#define MOTOR_CMDMODE_TRACKING 1u

#define MOTOR_RPDO2_FF_SCALE   0.1f   /* RPDO2 前馈: 0.1 °/s/LSB */
#define MOTOR_TPDO2_VEL_SCALE  0.1f   /* TPDO2 vel_cmd/vel_ref: 0.1 °/s/LSB */
```

4) TPDO2 结构体语义更新（字段名建议一起改，避免误用）：
```c
typedef struct {
    uint16_t fault_code;
    int16_t  pid_err_01deg;
    int16_t  vel_cmd_01dps;   /* 0.1 °/s */
    int16_t  vel_ref_01dps;   /* 0.1 °/s */
} MotorTpdo2;
```

5) RPDO2 编组参数改为 °/s：
```c
/* ff_01dps: 0.1 °/s/LSB */
void Motor_EncodeRpdo2(uint8_t out[8], int32_t target_mdeg,
                       int16_t ff_01dps, uint16_t seq);
```

6) 顶部协议版本注释改为 v1.3。

### 2.2 `Core/Lib/can_bus/motor_profile.c`

1) TPDO2 解码保持原样（原始 LSB 不变），但**使用处**要乘 `0.1`：
```c
void Motor_DecodeTpdo2(const CanFrame *f, MotorTpdo2 *out)
{
    ...
    out->vel_cmd_01dps = can_get_i16(&f->data[4]);  /* ×0.1 = °/s */
    out->vel_ref_01dps = can_get_i16(&f->data[6]);  /* ×0.1 = °/s */
}
```

2) RPDO2 编码改参数名/单位（若上位机暂未用 RPDO2，可只改注释）：
```c
void Motor_EncodeRpdo2(uint8_t out[8], int32_t target_mdeg,
                       int16_t ff_01dps, uint16_t seq)
{
    ...
    can_put_i16(&out[5], ff_01dps);   /* 0.1 °/s */
}
```

### 2.3 `Core/Lib/can_bus/can_master.c` —— 关键：`MoveTurnsRpm`

当前（v1.2，错误）：
```c
float sps = rpm * MOTOR_STEPS_PER_REV / 60.0f;   /* steps/s (按 1/32) */
CanMaster_SdoWrite(m, node_id, MOTOR_OD_MAX_SPEED, 0, &sps, 4, ...);
```

改为（v1.3）：
```c
/* rpm → °/s:  1 rev = 360°, 1 min = 60s → °/s = rpm * 6 */
float dps = rpm * 6.0f;
CanMaster_SdoWrite(m, node_id, MOTOR_OD_MAX_SPEED, 0, &dps, 4, ...);
```

> 这样 `max_speed` 与细分彻底解耦：1/16、1/32、1/64 下同样的 `rpm` 下发同一个 `°/s`。

### 2.4 `Core/Lib/can_bus/can_cli.c`

1) 帮助与用法里的 `vmax ... steps/s` 改为 `deg/s`：
```c
cli_sendl("  vmax <id> <deg/s> | ms <id> <8|16|32|64> | mode <id> <0|1>");
...
else cli_sendl("usage: vmax <id> <deg/s>");
```

2) `vmax` 本身无需改代码（仍是 f32 写入 `0x2005`），只是单位变了。

3) 若 CLI 里有打印 TPDO2 `vel_cmd/vel_ref`，乘以 `0.1` 显示 °/s。

### 2.5 建议：启动时探测协议版本（兼容存量从机）

在 `CanNode` 增加版本字段与探测结果，例如：
```c
uint32_t proto_ver;      /* 0x1018.3, 0=未知 */
uint8_t  ver_probed;
```

探测（放在 `probe_mode` 之后，读 `0x1018` sub 3，4 字节）：
```c
static void ver_probe_done(void *ctx, uint8_t node, uint16_t index, uint8_t sub,
                           CanSdoResult res, const uint8_t *data, uint8_t len)
{
    CanMaster *m = (CanMaster *)ctx;
    CanNode *n = find_node(m, node);
    (void)index; (void)sub;
    if (!n) return;
    n->proto_ver = (res == CAN_SDO_OK && len >= 4u) ? can_get_u32(data) : 0u;
    n->ver_probed = 1u;
}
```

`MoveTurnsRpm` 中按版本分支：
```c
float dps;
if (n->proto_ver >= 0x00010003u) {
    dps = rpm * 6.0f;                       /* v1.3: 物理单位 */
} else {
    /* v1.2/更早: max_speed 是步/s, 需要按微步数折算 */
    uint8_t ms = 32;   /* 若已知从机细分则用实际值 */
    float npr = 200.0f * (float)ms;
    dps = rpm * npr / 60.0f;                /* 旧协议: steps/s */
}
CanMaster_SdoWrite(m, node_id, MOTOR_OD_MAX_SPEED, 0, &dps, 4, ...);
```

> 如果不想做双版本兼容，可只支持 v1.3，并在 `ver_probed` 后拒绝 `<0x00010003` 的从机。

---

## 3. 推荐改动（用上 v1.3 新能力）

### 3.1 Profile 选择（云台/龙门）
在 `CanNodeConfig` 增加：
```c
uint8_t want_profile;    /* 0=云台 1=龙门; 0xFF=不设置 */
```
启动握手时写 `0x2107`：
```c
if (cfg.want_profile <= 1u) {
    uint8_t v = cfg.want_profile;
    CanMaster_SdoWrite(m, id, MOTOR_OD_PROFILE, 0, &v, 1, profile_done, m);
}
```
注意：写 profile 会**先停机**再切换细分与参数，请在使能/发目标之前做。

### 3.2 软限位
```c
int32_t lo = Motor_DegToMdeg(min_deg);
int32_t hi = Motor_DegToMdeg(max_deg);
uint8_t en = 1;
CanMaster_SdoWrite(m, id, MOTOR_OD_SOFT_MIN, 0, &lo, 4, 0, 0);
CanMaster_SdoWrite(m, id, MOTOR_OD_SOFT_MAX, 0, &hi, 4, 0, 0);
CanMaster_SdoWrite(m, id, MOTOR_OD_SOFT_EN,  0, &en, 1, 0, 0);
```
> 从机对越界目标做**钳位**，不返回错误。

### 3.3 命令模式（PTP / TRACKING）
- 当前上位机“目标变化才发 SET_ANGLE + 周期 NOP 保活”属于 **TRACKING** 用法（默认 `0x210C=1`），无需改。
- 若要“一次下发、从机自主走完、不要求周期控制帧”：
```c
uint8_t v = MOTOR_CMDMODE_PTP;   /* 0 */
CanMaster_SdoWrite(m, id, MOTOR_OD_CMD_MODE, 0, &v, 1, 0, 0);
```
> PTP 下链路超时只上报，不会打断已锁存的运动。

### 3.4 链路超时
默认 1000ms；如现场总线安静但主机仍在工作，可保持默认。需要更长/更短时写 `0x2305`（u16 ms，0=关）。

### 3.5 PID 状态机新增 SETTLING
若 CLI/日志里把 STATE 映射成字符串，更新为：
```c
0 DISABLED
1 MOVING
2 APPROACHING
3 SETTLING     /* 新增: 误差/速度小, 等待 settle_time 确认 */
4 HOLDING
```

---

## 4. 兼容矩阵

| 从机版本 | 上位机行为 | 结果 |
|---|---|---|
| v1.1 (无 0x2105) | 探测失败 → 单圈展开 | 可用（但速度仍按旧步频） |
| v1.2 | `proto_ver=0x00010002` → 用旧步频换算 | 兼容 |
| v1.3 | `proto_ver=0x00010003` → 用 °/s | 目标 |
| 未知/超时 | 保守按旧协议 | 不会写坏参数 |

---

## 5. 联调测试清单

1. **版本**：`rd 1 1018 3` 应返回 `0x00010003`。
2. **单位**：`vmax 1 360`（°/s）后 `move 1 1 60`（1 圈 @60rpm）应约 1s 走完；若明显不对，检查是否仍按步频下发。
3. **角度**：`pos 1 90` 到位；TPDO1 角度 0.001° 不变。
4. **profile**：`wr 1 2107 1` 后读 `0x2001` 应为 16；再切回 0 应为 32。
5. **软限位**：设 `soft_min=-90°`、`soft_max=90°`、`soft_en=1`，`pos 1 180` 应停在 90°。
6. **看门狗**：
   - TRACKING：停发控制帧 200ms → 从机停 + EMCY `0x4002`；
   - PTP：停发后运动不被打断（链路超时 1s 只上报）。
7. **TPDO2**：若启用，确认 `vel_cmd/vel_ref` 按 0.1°/s 解析。
8. **状态字**：到位时应看到 `STATE=4 (HOLDING)`、`IN_POSITION=1`。

---

## 6. 单位换算速查

```c
/* rpm → °/s (v1.3) */
dps = rpm * 6.0f;

/* °/s → rpm */
rpm = dps / 6.0f;

/* v1.2 max_speed(steps/s) → v1.3 °/s, N = 200 × microstep */
dps = sps * 360.0f / N;

/* RPDO2 / TPDO2 原始 LSB → °/s */
dps = raw_01dps * 0.1f;

/* TPDO1 角速度原始 LSB → °/s */
dps = raw_01dps * 0.01f;
```

---

## 7. 建议改动顺序

1. `motor_profile.h`：单位常量/OD/TPDO2 字段/函数签名。
2. `motor_profile.c`：RPDO2 编组字段、TPDO2 注释。
3. `can_master.c`：`MoveTurnsRpm` 改 `rpm*6`；加版本探测与分支。
4. `can_cli.c`：`vmax` 单位文案；STATE 映射加 SETTLING；可选加 `profile`/`soft`/`cmdmode` 命令。
5. 编译 → 联调测试清单。
6. 更新上位机 `docs/CAN_Bus_Management_Design.md` 的协议版本引用为 v1.3。

---

## 8. 注意

- **不要**再用 `MOTOR_STEPS_PER_REV` 去换算 `max_speed`；细分只影响从机内部 STEP 换算。
- `0x2001` 手动写细分仍可用，但与 `0x2107` profile 会互相覆盖：建议二选一（量产用 profile）。
- v1.3 **不向下兼容** v1.2 的速度单位；同一总线上不要混用两种固件，除非上位机做了版本分支。
