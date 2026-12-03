/**
 ******************************************************************************
 * @file    motor_profile.c
 * @brief   云台/龙门两套应用参数 (均为初始试验值, 需按实机整定)
 ******************************************************************************
 */
#include "motor_profile.h"

/* R轴: 1/32, 2026-11-26当前负载实测PD参数; 任务限速180度/s */
static const MotorProfileCfg k_gimbal = {
    .microstep       = 32,
    .kp              = 16.0f,       /* (deg/s)/deg */
    .ki              = 0.0f,        /* 避免当前负载下积分导致的长尾收敛 */
    .kd              = 0.25f,
    .max_speed       = 1080.0f,     /* deg/s (=19200 steps/s @1/32) */
    .max_accel       = 5400.0f,     /* deg/s² (=96000 steps/s² @1/32) */
    .deadband_enter  = 0.30f,
    .deadband_exit   = 0.38f,
    .comp_max_err    = 0.5f,
    .stiction_comp   = 8.4375f,     /* deg/s (=150 steps/s @1/32) */
    .vel_meas_clamp  = 150.0f,
    .settle_time     = 0.15f,
    .hold_vel_thresh = 2.0f,
};

/* 龙门: 1/8 细分, 速度/协同优先, 默认不加位置积分 (PD + 前馈)
 * 实机整定 (电机 4, 2026-10-22):
 *   - 1/8 一步=0.225°, 死区须 >= 0.45° 才不来回打
 *   - max_speed 1800°/s 稳定 (3 圈 1.54s, 巡航 1868°/s); 2400/3000 扭矩不足
 *   - stiction 50°/s + comp_max_err 10°: 克服丝杆静摩擦
 *   - vel_meas_clamp 3000°/s: 必须 >=1.2x 实际最高速, 否则 D 项被削平
 *   - 30° 阶跃残差 0.1~0.3°, 3 圈末误差 ~0.05°, HOLDING */
static const MotorProfileCfg k_gantry = {
    .microstep       = 8,
    .kp              = 15.0f,
    .ki              = 0.0f,        /* 先 PD + 前馈, 按实测再决定 */
    .kd              = 0.703125f,
    .max_speed       = MOTOR_HW_MAX_SPEED_DPS,     /* deg/s (=6400 steps/s @1/8), 硬上限 1440 */
    .max_accel       = 10800.0f,    /* deg/s² (=48000 steps/s² @1/8) */
    .deadband_enter  = 0.45f,
    .deadband_exit   = 0.5f,
    .comp_max_err    = 10.0f,
    .stiction_comp   = 50.0f,       /* deg/s, 丝杆静摩擦补偿 */
    .vel_meas_clamp  = 3000.0f,
    .settle_time     = 0.10f,
    .hold_vel_thresh = 2.0f,
};

uint8_t MotorProfile_DefaultForNode(uint8_t node) {
    if (MOTOR_APP_PROFILE <= 1u) return MOTOR_APP_PROFILE;
    return (node >= 1u && node <= 4u) ? MOTOR_PROFILE_GANTRY : MOTOR_PROFILE_GIMBAL;
}

const MotorProfileCfg *MotorProfile_Get(uint8_t profile) {
    return (profile == MOTOR_PROFILE_GANTRY) ? &k_gantry : &k_gimbal;
}

void MotorProfile_LoadPID(MotorPID *p, const MotorProfileCfg *cfg) {
    if (!p || !cfg) return;
    p->kp              = cfg->kp;
    p->ki              = cfg->ki;
    p->kd              = cfg->kd;
    p->max_speed       = cfg->max_speed;
    p->max_accel       = cfg->max_accel;
    p->deadband_enter  = cfg->deadband_enter;
    p->deadband_exit   = cfg->deadband_exit;
    p->comp_max_err    = cfg->comp_max_err;
    p->stiction_comp   = cfg->stiction_comp;
    p->vel_meas_clamp  = cfg->vel_meas_clamp;
    p->settle_time     = cfg->settle_time;
    p->hold_vel_thresh = cfg->hold_vel_thresh;
}

