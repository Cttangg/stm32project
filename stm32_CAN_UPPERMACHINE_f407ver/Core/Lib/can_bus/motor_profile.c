/**
 ******************************************************************************
 * @file    motor_profile.c
 * @brief   42 电机设备语义层实现
 ******************************************************************************
 */
#include "motor_profile.h"
#include <string.h>

void Motor_DecodeTpdo1(const CanFrame *f, MotorTpdo1 *out)
{
    if (f == 0 || out == 0) return;
    memset(out, 0, sizeof(*out));
    if (f->dlc < 8u) return;
    out->status    = can_get_u16(&f->data[0]);
    out->pos_mdeg  = can_get_i32(&f->data[2]);
    out->vel_01dps = can_get_i16(&f->data[6]);
}

void Motor_DecodeTpdo2(const CanFrame *f, MotorTpdo2 *out)
{
    if (f == 0 || out == 0) return;
    memset(out, 0, sizeof(*out));
    if (f->dlc < 8u) return;
    out->fault_code     = can_get_u16(&f->data[0]);
    out->pid_err_01deg  = can_get_i16(&f->data[2]);
    out->vel_cmd        = can_get_i16(&f->data[4]);
    out->vel_ref        = can_get_i16(&f->data[6]);
}

void Motor_DecodeEmcy(const CanFrame *f, MotorEmcy *out)
{
    if (f == 0 || out == 0) return;
    memset(out, 0, sizeof(*out));
    if (f->dlc < 4u) return;
    out->fault_code   = can_get_u16(&f->data[0]);
    out->fault_reg_low = f->data[2];
    out->node_state    = f->data[3];
    if (f->dlc >= 8u) out->i2c_err_count = can_get_u32(&f->data[4]);
}

void Motor_EncodeRpdo1(uint8_t out[8], uint8_t cmd, int32_t param_mdeg,
                       uint16_t seq, uint8_t flags)
{
    if (out == 0) return;
    memset(out, 0, 8);
    out[0] = cmd;
    can_put_i32(&out[1], param_mdeg);
    can_put_u16(&out[5], seq);
    out[7] = flags;
}

void Motor_EncodeRpdo2(uint8_t out[8], int32_t target_mdeg, int16_t ff_steps,
                       uint16_t seq)
{
    if (out == 0) return;
    memset(out, 0, 8);
    out[0] = MOTOR_RPDO2_POS_FF;
    can_put_i32(&out[1], target_mdeg);
    can_put_i16(&out[5], ff_steps);
    (void)seq;   /* RPDO2 无 SEQ 字段 */
}
