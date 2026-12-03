/**
 ******************************************************************************
 * @file    motor_feedback.h
 * @brief   应用层反馈调度 — 相邻有效样本 dt / 长间隔 / 坐标可信度判定
 *
 * 该模块不依赖 HAL, 只消费 MT6701_Sample, 供 main 与 host 测试共用,
 * 避免把同一套反馈有效性逻辑复制到测试里.
 ******************************************************************************
 */
#ifndef __MOTOR_FEEDBACK_H
#define __MOTOR_FEEDBACK_H

#include <stdint.h>
#include "mt6701.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint32_t last_valid_ms;   /* 最近一次原始有效样本时刻 */
    uint8_t  have_valid;      /* 是否已有有效样本 */
} MotorFeedback;

typedef struct {
    uint8_t raw_valid;        /* 本次 I2C 样本是否有效 */
    uint8_t usable;           /* 可用于闭环 (有效 + 无长间隔 + 坐标可信) */
    uint8_t long_gap;         /* 与上次有效样本间隔超限 */
    uint8_t coordinate_bad;   /* CONT 模式下多圈坐标不可信 */
    float   value;            /* 当前模式对应的反馈角 (deg) */
    float   dt;               /* 与上次有效样本的 dt (s); 无效时为 0 */
} MotorFeedbackResult;

void MotorFeedback_Reset(MotorFeedback *f);

/**
 * @brief 处理一个样本
 * @param fallback_dt 首次无历史时使用的标称周期 (s)
 * @note  无效样本不推进 last_valid_ms; 恢复后的 dt 覆盖整个失败间隔.
 *        长间隔样本会推进时间基准, 但 usable=0, 且 MT6701 内多圈锁存
 *        仍需显式 Reestablish 才能恢复.
 */
void MotorFeedback_Process(MotorFeedback *f, const MT6701_Sample *s,
                           uint8_t pos_mode, float fallback_dt,
                           MotorFeedbackResult *r);

#ifdef __cplusplus
}
#endif

#endif /* __MOTOR_FEEDBACK_H */
