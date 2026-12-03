/**
 ******************************************************************************
 * @file    motor_pid.c
 * @brief   步进电机位置闭环 PID 实现 (物理单位: deg / deg/s / deg/s²)
 ******************************************************************************
 */
#include "motor_pid.h"
#include "motor_limits.h"

#define PID_FF_EPS  1.0e-6f

static float clampf(float v, float lo, float hi) {
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

static float absf(float v) {
    return (v < 0.0f) ? -v : v;
}

/* 误差卷绕到 [-180, 180] */
static float wrap180(float deg) {
    while (deg >  180.0f) deg -= 360.0f;
    while (deg < -180.0f) deg += 360.0f;
    return deg;
}

/* 按位置模式决定误差是否卷绕: 单圈卷绕, 连续不卷绕 */
static float axis_error(const MotorPID *p, float e) {
    return (p->pos_mode == MOTOR_PID_WRAP) ? wrap180(e) : e;
}

/* 软限位钳位 (未启用或区间非法则不限制) */
static float clamp_target(const MotorPID *p, float t) {
    if (p->soft_enable && MotorPID_IsFinite(p->soft_min) &&
        MotorPID_IsFinite(p->soft_max) && p->soft_max > p->soft_min) {
        if (t < p->soft_min) t = p->soft_min;
        if (t > p->soft_max) t = p->soft_max;
    }
    return t;
}

static void clear_motion_history(MotorPID *p) {
    p->integral     = 0.0f;
    p->filtered_vel = 0.0f;
    p->vel_cmd      = 0.0f;
    p->vel_ref      = 0.0f;
    p->settle_acc   = 0.0f;
    p->output_saturated = 0;
    p->vel_ff       = 0.0f;
}

uint8_t MotorPID_IsFinite(float v) {
    union { float f; uint32_t u; } x;
    x.f = v;
    /* exponent 全 1 → Inf/NaN */
    return (uint8_t)(((x.u >> 23) & 0xFFu) != 0xFFu);
}

uint8_t MotorPID_Validate(const MotorPID *p) {
    if (!p) return 0;
    if (!MotorPID_IsFinite(p->kp) || !MotorPID_IsFinite(p->ki) ||
        !MotorPID_IsFinite(p->kd) || !MotorPID_IsFinite(p->d_alpha) ||
        !MotorPID_IsFinite(p->max_speed) || !MotorPID_IsFinite(p->max_accel) ||
        !MotorPID_IsFinite(p->deadband_enter) ||
        !MotorPID_IsFinite(p->deadband_exit) ||
        !MotorPID_IsFinite(p->comp_max_err) ||
        !MotorPID_IsFinite(p->stiction_comp) ||
        !MotorPID_IsFinite(p->hold_velocity) ||
        !MotorPID_IsFinite(p->vel_ff) ||
        !MotorPID_IsFinite(p->vel_meas_clamp) ||
        !MotorPID_IsFinite(p->settle_time) ||
        !MotorPID_IsFinite(p->hold_vel_thresh))
        return 0;

    if (p->kp < 0.0f || p->ki < 0.0f || p->kd < 0.0f) return 0;
    if (p->max_speed <= 0.0f || p->max_speed > MOTOR_HW_MAX_SPEED_DPS || p->max_accel <= 0.0f) return 0;
    if (p->deadband_enter <= 0.0f) return 0;
    if (p->deadband_exit <= p->deadband_enter) return 0;   /* exit 必须 > enter */
    /* d_alpha=0: 合法, 不做低通; d_alpha=1: 合法, 冻结滤波速度(D 保持初值) */
    if (p->d_alpha < 0.0f || p->d_alpha > 1.0f) return 0;
    if (p->comp_max_err < 0.0f || p->stiction_comp < 0.0f) return 0;
    if (p->settle_time < 0.0f) return 0;
    if (p->hold_vel_thresh <= 0.0f) return 0;
    if (p->vel_meas_clamp <= 0.0f) return 0;

    if (p->soft_enable) {
        if (!MotorPID_IsFinite(p->soft_min) || !MotorPID_IsFinite(p->soft_max))
            return 0;
        if (p->soft_max <= p->soft_min) return 0;
    }
    return 1;
}

void MotorPID_Init(MotorPID *p) {
    /* 默认值 = 云台物理基线 (1/32 下由旧步频参数折算).
       实际应用参数由 MotorProfile 覆盖. */
    p->kp = 8.4375f;        /* (deg/s)/deg */
    p->ki = 0.5625f;        /* (deg/s)/(deg·s) */
    p->kd = 0.703125f;      /* 无量纲 */
    p->d_alpha        = 0.8f;
    p->max_speed      = 1080.0f;   /* deg/s (=19200 steps/s @1/32) */
    p->max_accel      = 5400.0f;   /* deg/s² (=96000 steps/s² @1/32) */
    p->deadband_enter = 0.05f;     /* deg */
    p->deadband_exit  = 0.5f;      /* deg */
    p->comp_max_err   = 0.5f;      /* deg */
    p->stiction_comp  = 8.4375f;   /* deg/s (=150 steps/s @1/32) */
    p->hold_velocity  = 0.0f;      /* deg/s */
    p->vel_ff         = 0.0f;      /* deg/s */
    p->vel_meas_clamp = 150.0f;    /* deg/s, 测量异常限幅 */
    p->settle_time    = 0.15f;     /* s */
    p->hold_vel_thresh = MOTOR_PID_HOLD_VEL_THRESH;

    p->soft_enable = 0;
    p->soft_min    = -360.0f;
    p->soft_max    =  360.0f;

    p->pos_mode   = MOTOR_PID_WRAP;  /* 兼容默认: 单圈 */
    p->enabled    = 0;
    p->state      = MOTOR_PID_DISABLED;
    p->target     = 0.0f;
    p->current    = 0.0f;
    p->integral   = 0.0f;
    p->last_current = 0.0f;
    p->filtered_vel = 0.0f;
    p->vel_cmd    = 0.0f;
    p->vel_ref    = 0.0f;
    p->p_term = p->i_term = p->d_term = 0.0f;
    p->settle_acc = 0.0f;
    p->output_saturated = 0;
    p->coord_dirty = 0;
}

int MotorPID_SetGains(MotorPID *p, float kp, float ki, float kd) {
    if (!p) return -1;
    if (!MotorPID_IsFinite(kp) || !MotorPID_IsFinite(ki) || !MotorPID_IsFinite(kd))
        return -1;
    if (kp < 0.0f || ki < 0.0f || kd < 0.0f) return -1;
    p->kp = kp; p->ki = ki; p->kd = kd;
    return 0;
}

void MotorPID_SetTarget(MotorPID *p, float target_deg) {
    if (!p || !MotorPID_IsFinite(target_deg)) return;
    p->target = clamp_target(p, target_deg);
    /* 消除 derivative kick: D 作用在测量值, 目标改变不产生冲击 */
    p->last_current = p->current;
    clear_motion_history(p);          /* 含 vel_ff: 新定位不沿用旧前馈 */
    p->state        = MOTOR_PID_MOVING;
    p->enabled      = 1;
}

void MotorPID_UpdateReference(MotorPID *p, float target_deg) {
    float old_target;
    if (!p || !MotorPID_IsFinite(target_deg)) return;

    old_target = p->target;
    p->target = clamp_target(p, target_deg);

    /* 跟踪模式: 只更新目标, 保留积分/滤波/斜坡与上次测量, 保证输出连续 */
    if (!p->enabled) {
        p->enabled    = 1;
        p->state      = MOTOR_PID_MOVING;
        clear_motion_history(p);
    } else if ((p->state == MOTOR_PID_HOLDING || p->state == MOTOR_PID_SETTLING) &&
               (p->target != old_target || absf(p->vel_ff) > PID_FF_EPS)) {
        /* 新参考或非零前馈出现: 退出保持/制动确认，不能沿用旧目标稳定计时。 */
        p->state      = MOTOR_PID_MOVING;
        p->settle_acc = 0.0f;
    }
}

void MotorPID_SetFeedforward(MotorPID *p, float ff_deg_per_sec) {
    if (!p || !MotorPID_IsFinite(ff_deg_per_sec)) return;
    p->vel_ff = ff_deg_per_sec;
    if (p->enabled && absf(ff_deg_per_sec) > PID_FF_EPS &&
        (p->state == MOTOR_PID_SETTLING || p->state == MOTOR_PID_HOLDING)) {
        p->state = MOTOR_PID_MOVING;
        p->settle_acc = 0.0f;
    }
}

void MotorPID_ClearFeedforward(MotorPID *p) {
    if (p) p->vel_ff = 0.0f;
}

void MotorPID_Disable(MotorPID *p) {
    if (!p) return;
    p->enabled    = 0;
    p->state      = MOTOR_PID_DISABLED;
    clear_motion_history(p);
    /* 不再自动追旧目标: 重启时以当前测量为基准 */
    p->target       = p->current;
    p->last_current = p->current;
}

void MotorPID_SetMode(MotorPID *p, uint8_t pos_mode) {
    if (!p) return;
    if ((pos_mode == MOTOR_PID_CONT ? MOTOR_PID_CONT : MOTOR_PID_WRAP) == p->pos_mode)
        return;
    p->pos_mode = (pos_mode == MOTOR_PID_CONT) ? MOTOR_PID_CONT : MOTOR_PID_WRAP;
    /* 切模式防跳变: 目标对齐当前坐标, 清积分/斜坡/前馈 */
    p->target       = p->current;
    p->last_current = p->current;
    clear_motion_history(p);
    p->coord_dirty  = 1;      /* 需用新坐标表示重基准; 重基准前禁止闭环启动 */
    if (p->enabled) p->state = MOTOR_PID_MOVING;
}

void MotorPID_RebasePosition(MotorPID *p, float angle_deg) {
    if (!p || !MotorPID_IsFinite(angle_deg)) return;
    p->current      = angle_deg;
    p->last_current = angle_deg;
    p->target       = clamp_target(p, angle_deg);
    clear_motion_history(p);
    p->coord_dirty  = 0;
    p->state = p->enabled ? MOTOR_PID_MOVING : MOTOR_PID_DISABLED;
}

void MotorPID_ResetFeedback(MotorPID *p, float angle_deg) {
    if (!p || !MotorPID_IsFinite(angle_deg)) return;
    p->current      = angle_deg;
    p->last_current = angle_deg;
    p->filtered_vel = 0.0f;
    p->settle_acc   = 0.0f;
    if (p->enabled) p->state = MOTOR_PID_MOVING;
}

int MotorPID_SetSoftLimits(MotorPID *p, uint8_t en, float min_deg, float max_deg) {
    if (!p) return -1;
    /* 非法区间一律拒绝, 不能因为当前未使能就静默存入 */
    if (!MotorPID_IsFinite(min_deg) || !MotorPID_IsFinite(max_deg) ||
        max_deg <= min_deg)
        return -1;

    p->soft_enable = en ? 1u : 0u;
    p->soft_min = min_deg;
    p->soft_max = max_deg;

    /* 在线收紧: 旧目标立即钳入新区间 (不是完整物理安全保护) */
    if (p->soft_enable) {
        float t = clamp_target(p, p->target);
        if (t != p->target) {
            p->target = t;
            if (p->enabled && p->state == MOTOR_PID_HOLDING) {
                p->state = MOTOR_PID_MOVING;
                p->settle_acc = 0.0f;
            }
        }
    }
    return 0;
}

float MotorPID_GetTarget(const MotorPID *p) { return p->target; }

float MotorPID_GetError(const MotorPID *p) {
    return axis_error(p, p->target - p->current);
}

void MotorPID_Update(MotorPID *p, float angle_deg, float dt) {
    float err, raw_vel, out, dv, vel_limit, delta, speed_limit;
    int small_err, slow_meas, slow_ref, ff_zero;

    if (!p) return;
    if (!MotorPID_IsFinite(angle_deg) || !MotorPID_IsFinite(dt) || dt < 0.0f)
        return;   /* 无效反馈不推进控制器 */

    p->current = angle_deg;

    if (!p->enabled) {
        p->state = MOTOR_PID_DISABLED;
        p->vel_cmd = 0.0f; p->vel_ref = 0.0f;
        p->filtered_vel = 0.0f;
        p->settle_acc = 0.0f;
        return;
    }

    err = axis_error(p, p->target - angle_deg);

    /* ── D 项: 测量速度微分 (D-on-measurement) + 低通 + 异常限幅 ──
       单圈模式必须对测量差分同样卷绕, 否则 359.9°→0.1° 会产生 ~360°/dt 尖峰 */
    if (dt > 0.0001f) {
        delta = angle_deg - p->last_current;
        if (p->pos_mode == MOTOR_PID_WRAP) delta = wrap180(delta);
        raw_vel = delta / dt;                               /* deg/s */
        if (!MotorPID_IsFinite(raw_vel)) raw_vel = 0.0f;
        p->filtered_vel = p->d_alpha * p->filtered_vel
                        + (1.0f - p->d_alpha) * raw_vel;
    }
    p->last_current = angle_deg;
    p->filtered_vel = clampf(p->filtered_vel,
                             -p->vel_meas_clamp, p->vel_meas_clamp);

    ff_zero = (absf(p->vel_ff) <= PID_FF_EPS);

    /* ── 状态机 (SETTLING先制动，再连续确认；HOLDING保留滞回) ── */
    small_err = (absf(err) < p->deadband_enter);
    slow_meas = (absf(p->filtered_vel) < p->hold_vel_thresh);
    slow_ref  = (absf(p->vel_ref)      < p->hold_vel_thresh);

    if (p->state == MOTOR_PID_HOLDING) {
        /* 误差超出退出阈值, 或出现非零前馈 → 退出保持 */
        if (err <= -p->deadband_exit || err >= p->deadband_exit || !ff_zero) {
            p->state = MOTOR_PID_MOVING;
            p->settle_acc = 0.0f;
        }
    } else if (p->state == MOTOR_PID_SETTLING) {
        if (!(small_err && slow_meas && ff_zero)) {
            p->settle_acc = 0.0f;
            p->state = small_err ? MOTOR_PID_APPROACHING : MOTOR_PID_MOVING;
        } else if (!slow_ref) {
            /* 已基本静止但参考仍大：保持制动，不能提前计时或报告HOLDING。 */
            p->settle_acc = 0.0f;
        } else {
            p->settle_acc += dt;
            if (p->settle_acc >= p->settle_time) {
                p->settle_acc = 0.0f;
                p->state = MOTOR_PID_HOLDING;
            }
        }
    } else {
        if (small_err && slow_meas && ff_zero) {
            /* 不能先要求参考很小：P修正会在允许的位置死区内持续阻止保持。 */
            p->state = MOTOR_PID_SETTLING;
            p->settle_acc = 0.0f;
        } else if (small_err) {
            p->state = MOTOR_PID_APPROACHING;
        } else {
            p->state = MOTOR_PID_MOVING;
        }
    }

    /* ── P ── */
    p->p_term = p->kp * err;

    /* ── I: 条件积分 (anti-windup) ── */
    if (p->state == MOTOR_PID_HOLDING || p->state == MOTOR_PID_SETTLING) {
        /* 保持/制动确认期间冻结积分，避免输出被屏蔽时继续累积。 */
    } else if (p->output_saturated) {
        /* 输出饱和: 不积分, 防 windup */
    } else if (dt > 0.0f) {
        p->integral += err * dt;
    }
    p->integral = clampf(p->integral, -100.0f, 100.0f);   /* deg·s */
    p->i_term = p->ki * p->integral;

    /* ── D: -kd × 滤波测量速度 (阻尼) ── */
    p->d_term = -p->kd * p->filtered_vel;

    /* ── 输出 + 死区补偿 + 前馈 + 限幅 ── */
    if (p->state == MOTOR_PID_HOLDING) {
        out = p->hold_velocity;    /* 停步, 允许静态误差 */
    } else if (p->state == MOTOR_PID_SETTLING) {
        out = 0.0f;               /* 仍经过下方加速度限制，让vel_ref收敛到零。 */
    } else {
        out = p->p_term + p->i_term + p->d_term;
        if (err >  p->deadband_enter && err <  p->comp_max_err) out += p->stiction_comp;
        else if (err < -p->deadband_enter && err > -p->comp_max_err) out -= p->stiction_comp;
    }

    out += p->vel_ff;

    speed_limit = p->max_speed > MOTOR_HW_MAX_SPEED_DPS ? MOTOR_HW_MAX_SPEED_DPS : p->max_speed;
    if (out >  speed_limit) { out =  speed_limit; p->output_saturated = 1; }
    else if (out < -speed_limit) { out = -speed_limit; p->output_saturated = 1; }
    else p->output_saturated = 0;
    p->vel_cmd = out;

    /* ── 加速度限制: vel_ref 连续斜坡 (deg/s) ── */
    if (dt > 0.0f) {
        vel_limit = p->max_accel * dt;
        dv = out - p->vel_ref;
        dv = clampf(dv, -vel_limit, vel_limit);
        p->vel_ref += dv;
        p->vel_ref = clampf(p->vel_ref, -MOTOR_HW_MAX_SPEED_DPS, MOTOR_HW_MAX_SPEED_DPS);
    }
}
