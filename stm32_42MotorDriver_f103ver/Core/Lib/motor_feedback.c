/**
 ******************************************************************************
 * @file    motor_feedback.c
 * @brief   应用层反馈调度 (无 HAL 依赖)
 ******************************************************************************
 */
#include "motor_feedback.h"
#include "motor_pid.h"

void MotorFeedback_Reset(MotorFeedback *f) {
    if (!f) return;
    f->last_valid_ms = 0;
    f->have_valid    = 0;
}

void MotorFeedback_Process(MotorFeedback *f, const MT6701_Sample *s,
                           uint8_t pos_mode, float fallback_dt,
                           MotorFeedbackResult *r) {
    uint32_t gap;
    uint8_t is_cont;

    if (!f || !s || !r) return;

    is_cont = (uint8_t)(pos_mode == MOTOR_PID_CONT);
    r->raw_valid      = s->valid ? 1u : 0u;
    r->usable         = 0;
    r->long_gap       = 0;
    r->coordinate_bad = 0;
    r->value          = is_cont ? s->continuous_deg : s->angle_deg;
    r->dt             = 0.0f;

    if (!s->valid) {
        /* 不推进时间基准: 下一次有效样本的 dt 覆盖失败间隔 */
        if (f->have_valid) {
            gap = (uint32_t)(s->tick_ms - f->last_valid_ms);
            r->long_gap = (uint8_t)(gap > MT6701_TURN_GAP_MS);
        }
        return;
    }

    gap = f->have_valid ? (uint32_t)(s->tick_ms - f->last_valid_ms) : 0u;
    r->long_gap       = (uint8_t)(f->have_valid && gap > MT6701_TURN_GAP_MS);
    r->coordinate_bad = (uint8_t)(is_cont && !s->turns_trusted);
    r->usable         = (uint8_t)(!r->long_gap && !r->coordinate_bad);

    if (r->usable) {
        if (f->have_valid) {
            r->dt = (float)gap * 0.001f;
        } else {
            r->dt = fallback_dt;
        }
    }

    /* 有效原始样本推进基准; 长间隔本周期不可用, 但下一周期从新基准计时 */
    f->last_valid_ms = s->tick_ms;
    f->have_valid    = 1;
}
