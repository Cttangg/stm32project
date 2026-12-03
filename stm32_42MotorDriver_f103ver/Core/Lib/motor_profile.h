/**
 ******************************************************************************
 * @file    motor_profile.h
 * @brief   应用参数配置 (云台定位 / 龙门跟踪) — 同一套算法, 两套参数
 *
 * 单位全部为物理单位: deg / deg/s / deg/s².
 * 细分只影响 STEP 换算, 不进入 PID, 因此切换 profile 不需要缩放 PID 参数.
 *
 * 选择:
 *   - 编译期默认: MOTOR_APP_PROFILE
 *   - 运行时覆盖: CAN SDO 0x2107 (0=云台 1=龙门), RAM, 复位恢复默认
 ******************************************************************************
 */
#ifndef __MOTOR_PROFILE_H
#define __MOTOR_PROFILE_H

#include <stdint.h>
#include "motor_pid.h"
#include "motor_limits.h"

#ifdef __cplusplus
extern "C" {
#endif

#define MOTOR_PROFILE_GIMBAL   0u   /* 云台: 精度/低抖动优先 */
#define MOTOR_PROFILE_GANTRY   1u   /* 龙门: 速度/协同优先 */

#ifndef MOTOR_APP_PROFILE
#define MOTOR_APP_PROFILE      0xFFu /* 按节点号选择: 1~4=pf1, 5=pf0 */
#endif

typedef struct {
    uint8_t microstep;        /* 8/16/32/64 */
    float   kp, ki, kd;       /* 物理单位 */
    float   max_speed;        /* deg/s */
    float   max_accel;        /* deg/s² */
    float   deadband_enter;   /* deg */
    float   deadband_exit;    /* deg */
    float   comp_max_err;     /* deg */
    float   stiction_comp;    /* deg/s */
    float   vel_meas_clamp;   /* deg/s */
    float   settle_time;      /* s */
    float   hold_vel_thresh;  /* deg/s */
} MotorProfileCfg;

/** @brief 取得配置 (非法 id 返回云台配置) */
const MotorProfileCfg *MotorProfile_Get(uint8_t profile);
uint8_t MotorProfile_DefaultForNode(uint8_t node);

/** @brief 把 profile 的 PID 参数写入控制器 (不动 pos_mode/软限位/目标) */
void MotorProfile_LoadPID(MotorPID *p, const MotorProfileCfg *cfg);

#ifdef __cplusplus
}
#endif

#endif /* __MOTOR_PROFILE_H */
