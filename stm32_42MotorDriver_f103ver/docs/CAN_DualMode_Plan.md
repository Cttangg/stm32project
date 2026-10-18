# 从机 CAN 双模式改造方案（单圈卷绕 / 连续多圈）

> 适用工程：`stm32_42MotorDriver_f103ver`
> 目标：从机在**不改变默认行为**的前提下，新增"连续多圈闭环"能力，使上位机可直接下发"连续角 / 正转 x 圈"。
> 参照实现：`STM32_2026E`（龙门架）—— `MT6701_ReadMultiTurn` + PID 不卷绕。
> 文档状态：**待实施**（本文档只描述改动，尚未改代码）。
> 协议基准：`docs/CAN_Protocol.md` v1.1，本方案产出 **v1.2**。

---

## 0. 结论摘要

1. 现状只能单圈：PID 误差恒 `wrap180`（`motor_pid.c:91,106`），RPDO1 目标 `% 360000`（`motor_can.c:379`），反馈用单圈 `MT6701_ReadDegrees`（`main.c:439`）。
2. 新增一个贯穿全链路的开关 **`pos_mode`**：`0 = 单圈卷绕（默认，现状）`，`1 = 连续多圈`。
3. 默认值 0 → **字节布局与现有上位机完全兼容**；只有显式切到 1 才启用连续语义。
4. 新增对象字典 `0x2105 PosMode`；PDO 中 4 字节角度字段**按模式重解释**（不改帧结构）：模式 1 下为带符号 `int32` 连续角（0.001°），可负、可 >360000。
5. 关键坑：本工程 `MT6701_ReadDegrees()` 读失败会返回 **0.0°（合法角度!）**，多圈累计会误判"回绕"跳圈，必须加无效读数保护。

---

## 1. 兼容原则（必须遵守）

1. **默认 = 现状**：`pos_mode` 初始 `0`，老上位机、老协议文档、老测试全部零改动。
2. **不新增帧、不改字节布局**：仅重解释既有 4 字节角度字段（`int32` 与 `uint32` 在同一正数区间字节相同）。
3. **SDO 语义不冲突**：`0x2100 目标角 / 0x2101 当前角` 在**两种模式下都保持"单圈 0~359999"**；连续角新增 `0x2106`。这样老上位机 SDO 读法不受影响。
4. **可探测**：主站通过 SDO 读/写 `0x2105` 判断从机是否支持连续模式；不支持则回退"主站自行展开"。
5. 版本号 `0x1018.3`：`0x00010001` → **`0x00010002`**。

---

## 2. 改动总览

| # | 文件 | 改动 | 优先级 |
|---|---|---|---|
| 1 | `Core/Lib/motor_pid.h/.c` | 新增 `pos_mode` 字段 + `MotorPID_SetMode()`；误差按模式卷绕/不卷绕 | P0 |
| 2 | `Core/Lib/mt6701.h/.c` | `ReadMultiTurn` 无效读数保护；新增 `MT6701_GetTurns()`/`MT6701_ResetTurns()` | P0 |
| 3 | `Core/Lib/motor_can.h/.c` | 新增 `g_pos_mode` + OD `0x2105`(RW)/`0x2106`(RO)；RPDO1/RPDO2/TPDO1 按模式处理；Init 时设定 PID 模式 | P0 |
| 4 | `Core/Src/main.c` | 5ms 控制环按模式选反馈源 + 健康保护 | P0 |
| 5 | `docs/CAN_Protocol.md` | 增补 v1.2 章节（§3 文本可直接粘贴） | P0 |
| 6 | （可选）OD `0x2107 SoftTurns`、状态字 bit12 | 软限位 / 模式上报 | P1 |

---

## 3. 逐文件改动

### 3.1 `motor_pid.h`

在 `MotorPID` 结构体中新增字段（放在参数区或状态区均可）：

```c
/* ── 位置模式 ── */
#define MOTOR_PID_WRAP  1u   /* 单圈: 误差卷绕 ±180° (原行为, 默认) */
#define MOTOR_PID_CONT  0u   /* 连续: 多圈/直线, 不卷绕 */

uint8_t pos_mode;            /* MOTOR_PID_WRAP / MOTOR_PID_CONT */
```

新增 API 声明：

```c
/**
 * @brief 设置位置模式 (须在 SetTarget 之前 / 切模式时调用)
 * @param pos_mode MOTOR_PID_WRAP(单圈) / MOTOR_PID_CONT(连续)
 */
void MotorPID_SetMode(MotorPID *p, uint8_t pos_mode);
```

同时把 `MotorPID_GetError()` 的注释从"已卷绕 [-180,180]"改为"按 `pos_mode` 卷绕/不卷绕"。

### 3.2 `motor_pid.c`

1) 新增统一的误差函数（`wrap180` 之后）：

```c
/* 按模式决定误差是否卷绕 */
static float axis_error(const MotorPID *p, float e) {
    return (p->pos_mode == MOTOR_PID_WRAP) ? wrap180(e) : e;
}
```

2) `MotorPID_Init()` 内增加默认值：

```c
p->pos_mode = MOTOR_PID_WRAP;   /* 兼容默认: 单圈 */
```

3) 新增 `MotorPID_SetMode()`：

```c
void MotorPID_SetMode(MotorPID *p, uint8_t pos_mode) {
    if (pos_mode == p->pos_mode) return;
    p->pos_mode = (pos_mode == MOTOR_PID_CONT) ? MOTOR_PID_CONT : MOTOR_PID_WRAP;
    /* 切模式防跳变: 目标对齐当前, 清积分/斜坡, 避免误差突变满速 */
    p->target       = p->current;
    p->last_current = p->current;
    p->integral     = 0.0f;
    p->filtered_vel = 0.0f;
    p->vel_cmd      = 0.0f;
    p->vel_ref      = 0.0f;
}
```

4) 改 `MotorPID_GetError()`（原 `motor_pid.c:90-92`）：

```c
float MotorPID_GetError(const MotorPID *p) {
    return axis_error(p, p->target - p->current);
}
```

5) 改 `MotorPID_Update()` 中的误差（原 `motor_pid.c:106`）：

```c
err = axis_error(p, p->target - angle_deg);
```

> 其余逻辑（D-on-measurement、死区滞回、stiction、前馈、加速度限制）**一律不动**。

### 3.3 `mt6701.h`

新增声明：

```c
/** @brief 当前累计圈数 (带符号, 多圈跟踪状态) */
int32_t MT6701_GetTurns(void);

/** @brief 把当前圈数清零 (以当前点重新作为 0 圈参考) */
void MT6701_ResetTurns(void);
```

（`MT6701_ReadMultiTurn()` 声明不变。）

### 3.4 `mt6701.c`

问题：当前 `MT6701_ReadMultiTurn()`（`mt6701.c:122-144`）用函数内 `static` 且**未判读失败**；
而 `MT6701_ReadDegrees()` 读失败返回 `0.0°`（`ReadRaw()` 失败返回 0），会被多圈算法误判为
`360°→0°` 的回绕，产生假圈数。必须改为：

```c
static float   s_last_angle = 0.0f;
static int32_t s_turn_cnt   = 0;
static uint8_t s_turn_first = 1;

float MT6701_ReadMultiTurn(int32_t *turns) {
    float current = MT6701_ReadDegrees();

    /* 无效读数保护: I2C 读失败时 ReadDegrees 返回 0.0 (合法角度!),
       不能用于圈数判定, 否则会误判回绕跳圈 */
    if (MT6701_GetConsecutiveErrors() > 0) {
        if (turns) *turns = s_turn_cnt;
        return current;                 /* 不更新 last_angle / turn_cnt */
    }

    if (s_turn_first) {
        s_last_angle = current;
        s_turn_first = 0;
    } else {
        float delta = current - s_last_angle;
        if (delta >  180.0f)      s_turn_cnt--;
        else if (delta < -180.0f) s_turn_cnt++;
        s_last_angle = current;
    }

    if (turns) *turns = s_turn_cnt;
    return current;                     /* 圈内角 0~360 */
}

int32_t MT6701_GetTurns(void) { return s_turn_cnt; }

void MT6701_ResetTurns(void) {
    s_turn_cnt   = 0;
    s_turn_first = 1;                   /* 下次读取重新建立参考 */
}
```

> 连续角（deg）= `s_turn_cnt * 360 + 圈内角`，**参考点为编码器上电时刻**。
> 相对运动（"正转 x 圈"）与该参考无关；绝对回零属可选扩展（P1）。

### 3.5 `motor_can.h`

新增常量：

```c
/* 位置模式 (OD 0x2105) */
#define MCAN_POSMODE_WRAP   0u   /* 单圈卷绕 (默认, 兼容 v1.1) */
#define MCAN_POSMODE_CONT   1u   /* 连续多圈 */

/* 编译期默认模式; 运行时可经 SDO 0x2105 修改 (RAM, 复位失效) */
#ifndef MOTOR_CAN_POS_MODE
#define MOTOR_CAN_POS_MODE  MCAN_POSMODE_WRAP
#endif
```

对象字典索引新增：

```c
#define MCAN_OD_POS_MODE      0x2105u   /* u8  RW 0=单圈 1=连续 */
#define MCAN_OD_CONT_ANGLE    0x2106u   /* i32 RO 连续角 0.001° (mode=1) */
```

版本：把 `0x1018.3` 返回值由 `0x00010001` 改为 `0x00010002`（`motor_can.c:153`）。

### 3.6 `motor_can.c`

1) 实例状态新增：

```c
static uint8_t g_pos_mode = MOTOR_CAN_POS_MODE;
```

2) `MotorCAN_Init()` 末尾（`motor_can.c:482-500` 内）同步 PID 模式：

```c
MotorPID_SetMode(g_pid, (g_pos_mode == MCAN_POSMODE_CONT)
                         ? MOTOR_PID_CONT : MOTOR_PID_WRAP);
```

3) `handle_rpdo1()` 的 `MCAN_CMD_SET_ANGLE`（`motor_can.c:378-384`）改为按模式处理：

```c
case MCAN_CMD_SET_ANGLE: {
    int32_t m = val;
    if (g_pos_mode == MCAN_POSMODE_WRAP) {   /* 单圈: 保持原回绕 */
        m %= 360000;
        if (m < 0) m += 360000;
    }
    /* 连续: 原样使用 (可负 / 可 >360000) */
    if (!g_motor->enabled || (flags & MCAN_FLAG_FORCE_EN)) TMC2209_Enable(g_motor);
    MotorPID_SetTarget(g_pid, (float)m / 1000.0f);
    break;
}
```

4) `handle_rpdo2()`（`motor_can.c:405-417`）同样加条件回绕：

```c
if (cmd == MCAN_RPDO2_POS_FF) {
    int32_t m  = f->dlc >= 5 ? get_i32(&f->data[1]) : 0;
    int16_t ff = f->dlc >= 7 ? get_i16(&f->data[5]) : 0;
    if (g_pos_mode == MCAN_POSMODE_WRAP) { m %= 360000; if (m < 0) m += 360000; }
    TMC2209_Enable(g_motor);
    MotorPID_SetTarget(g_pid, (float)m / 1000.0f);
    g_pid->vel_ff = (float)ff;
}
```

5) `send_tpdo1()`（`motor_can.c:101-107`）角度字段按模式编码：

```c
if (g_pos_mode == MCAN_POSMODE_WRAP)
    put_u32(&b[2], ang_to_u32(g_pid->current));                 /* 保持 v1.1 字节 */
else
    put_i32(&b[2], (int32_t)(g_pid->current * 1000.0f));        /* 连续角, 可负 */
```

6) `send_tpdo2()` 不变（误差 `int16 0.01°`，连续模式下大误差会饱和，仅诊断用）。

7) OD 读 `sdo_read_obj()`：

- 在 `MCAN_OD_CURRENT_ANGLE` 分支**保持单圈语义**（先对负值归一）：
  ```c
  case MCAN_OD_CURRENT_ANGLE:
      if (sub) return MCAN_ABORT_SUB_NOT_EXIST;
      put_u32(out, ang_to_u32(g_pid->current));   /* ang_to_u32 内部已把负值折回 0~360 */
      *olen = 4; return 0;
  ```
- 新增连续角与模式：
  ```c
  case MCAN_OD_POS_MODE:
      if (sub) return MCAN_ABORT_SUB_NOT_EXIST;
      out[0] = g_pos_mode; *olen = 1; return 0;
  case MCAN_OD_CONT_ANGLE:
      if (sub) return MCAN_ABORT_SUB_NOT_EXIST;
      put_i32(out, (int32_t)(g_pid->current * 1000.0f)); *olen = 4; return 0;
  ```
- `0x2100 目标角` 读保持 `put_i32(target*1000)`（单圈模式下本就 0~360000）。

8) OD 写 `sdo_write_obj()`：

- `MCAN_OD_TARGET_ANGLE`（`motor_can.c:277-286`）按模式校验：
  ```c
  case MCAN_OD_TARGET_ANGLE: {
      int32_t m;
      if (sub) return MCAN_ABORT_SUB_NOT_EXIST;
      if (len != 4) return MCAN_ABORT_TYPE;
      m = get_i32(in);
      if (g_pos_mode == MCAN_POSMODE_WRAP && (m < 0 || m >= 360000))
          return MCAN_ABORT_RANGE;
      TMC2209_Enable(g_motor);
      MotorPID_SetTarget(g_pid, (float)m / 1000.0f);
      return 0;
  }
  ```
- 新增 `0x2105` 写：
  ```c
  case MCAN_OD_POS_MODE:
      if (sub) return MCAN_ABORT_SUB_NOT_EXIST;
      if (len != 1) return MCAN_ABORT_TYPE;
      if (in[0] > 1) return MCAN_ABORT_RANGE;
      g_pos_mode = in[0];
      MotorPID_SetMode(g_pid, (g_pos_mode == MCAN_POSMODE_CONT)
                               ? MOTOR_PID_CONT : MOTOR_PID_WRAP);
      return 0;
  ```
- 在只读列表（`motor_can.c:310-319`）中加入 `MCAN_OD_CONT_ANGLE`。

> 注意：`0x2105` 修改 **RAM 生效、复位失效**（与节点号一致）。切模式时 `MotorPID_SetMode()` 已把目标对齐当前，不会跳变。

### 3.7 `main.c`

把 5ms 控制环（`main.c:436-443`）的反馈源改为按模式选择，并加读失败保护：

```c
if (HAL_GetTick() - g_last_ctrl >= 5) {
    uint32_t dt_ms = HAL_GetTick() - g_last_ctrl;
    float fb = 0.0f;
    g_last_ctrl = HAL_GetTick();

    if (g_pid.pos_mode == MOTOR_PID_CONT) {
        int32_t turns = 0;
        fb = MT6701_ReadMultiTurn(&turns) + (float)turns * 360.0f;  /* 连续角 deg */
    } else {
        fb = MT6701_ReadDegrees();                                   /* 单圈角 deg */
    }

    /* 无效读数不喂 PID (连续失败时, ReadDegrees 会返回 0.0, 不可当有效角) */
    if (MT6701_GetConsecutiveErrors() == 0) {
        MotorPID_Update(&g_pid, fb, (float)dt_ms * 0.001f);
        if (g_pid.enabled) {
            MotorStepper_SetVelocity(g_pid.vel_ref);
        }
    }
}
```

> VOFA+ 遥测（`main.c:449`）在连续模式下建议把 `MT6701_ReadDegrees()` 换成同一 `fb`，避免视觉上跳变；单圈模式保持原样即可。

---

## 4. 协议文档增补（`docs/CAN_Protocol.md` → v1.2）

把下面文本追加为 **§4.9 位置模式**（并在 §3 单位表、§7 对象字典处各加一行引用）：

```
### 4.9 位置模式 (OD 0x2105) — v1.2 新增

默认 0 = 单圈卷绕, 与 v1.1 完全一致; 1 = 连续多圈。

| 模式 | RPDO1/RPDO2 目标角 | TPDO1 当前角 | 误差语义 |
|---|---|---|---|
| 0 单圈 | int32 0~359999 mdeg, 越界 mod 360000 | uint32 0~359999 mdeg | 卷绕 ±180° |
| 1 连续 | int32 连续角 mdeg (可负/可 >360000) | int32 连续角 mdeg | 不卷绕 |

说明:
- 连续角 = 累计圈数×360° + 圈内角, 参考点为编码器上电时刻; "正转 x 圈" =
  上位机在当前目标上叠加 x×360000 mdeg。
- 对象字典 0x2100/0x2101 恒为单圈语义; 连续角请读 0x2106。
- 0x2105 为 RAM 参数, 复位恢复 MOTOR_CAN_POS_MODE。
- 建议先读 0x2105 确认从机支持, 再切换; 不支持(中止码 0x06020000)则由上位机自行展开单圈角。
```

对象字典新增行：

```
| 0x2105 | 0 | 位置模式 | u8  | RW | 0 | 0=单圈 1=连续 |
| 0x2106 | 0 | 连续角   | i32 | RO | — | 0.001° (mode=1) |
```

---

## 5. 兼容矩阵与回归

| 从机固件 | 上位机行为 | 结果 |
|---|---|---|
| 旧（无 0x2105） | 0x2105 读/写返回 `0x06020000` → 按单圈控制 | 不变 |
| 新 + 模式 0 | 按单圈控制 | 与 v1.1 字节级一致 |
| 新 + 模式 1 | 直传连续角 / 叠加圈数 | 真多圈闭环 |

**回归用例**：
1. 默认模式：位时序、NMT/心跳/RPDO/TPDO/SDO 全部与 v1.1 相同（示波器 + 老上位机）。
2. `SDO 写 0x2105=1`：写确认 0x60；随后 `RPDO1 SET_ANGLE=720000`（2 圈），观察到连续转到第 2 圈。
3. `TPDO1` 在模式 1 下角度连续单调跨过 360000，不跳回 0。
4. `SDO 读 0x2101`（单圈）与 `0x2106`（连续）数值关系正确：`0x2106 ≈ turns*360000 + 0x2101`。
5. 拔编码器：`GetConsecutiveErrors()>0`，PID 不被刷新、圈数不跳变，上报编码器故障。
6. 切模式瞬间：`SetMode` 使目标=当前，无突跳/满速。
7. `MotorPID_GetError()` 在模式 1 下不再被卷绕（误差可 >180）。

---

## 6. 风险与注意事项

1. **读失败返回 0°** 是本工程最大陷阱（§3.4、§3.7 已处理），务必先改 `mt6701` 再开连续模式。
2. **圈数范围**：`int32 mdeg` 上限 ≈ ±2.1e9 mdeg ≈ ±5833 圈，足够；超过会溢出。
3. **圈数掉电丢失**：参考点是上电时刻；需要绝对零点的场景后续加 OD（可选 `0x2108 零偏` / Home）。
4. **连续模式无软限位**：默认不限制行程。需要时加 `0x2107 SoftTurns`（P1），或上位机侧限位。
5. **闭环方向**：多圈下方向错误会持续发散，验收时先小目标试转确认极性（必要时改 `MOTOR_DIR_INVERT` 或反馈符号）。
6. **TPDO2 误差**：`int16 0.01°` 上限 ±327°；连续模式大误差会饱和，仅作诊断。
7. **速度限幅**：`filtered_vel` 限幅 ±150°/s（`motor_pid.c:116`），多圈快速运动时按需放宽。
8. **SDO 参数不持久化**：模式和节点号一样，复位恢复编译期默认。

---

## 7. 实施顺序（建议）

1. `motor_pid`：加 `pos_mode` / `SetMode` / `axis_error`（不影响默认行为，可先合入回归）。
2. `mt6701`：无效读数保护 + `GetTurns`/`ResetTurns`（独立改动，先验证单圈不回归）。
3. `motor_can`：`g_pos_mode` + OD `0x2105`/`0x2106` + PDO 条件处理 + Init 同步 PID 模式。
4. `main.c`：反馈源按模式 + 健康保护。
5. 更新 `docs/CAN_Protocol.md` → v1.2，`0x1018.3` 版本号 +1。
6. 单节点联调：模式 0 回归 → 模式 1 "转 x 圈" → 拔线/掉电/切模式边界。

> 上位机（`stm32_CAN_UPPERMACHINE_f407ver`）握手逻辑：启动 SDO 读 `0x2105`；
> 成功 → 按从机模式配置 `CanNodeCfg.pos_mode`；中止 → 回退"主站自行 unwrap 单圈角"。
