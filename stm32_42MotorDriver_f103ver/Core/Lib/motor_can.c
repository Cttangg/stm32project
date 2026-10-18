/**
 ******************************************************************************
 * @file    motor_can.c
 * @brief   42 电机 CAN 从机协议层实现 (NMT/SYNC/RPDO/TPDO/SDO/EMCY/心跳)
 *          详细协议见 docs/CAN_Protocol.md
 ******************************************************************************
 */
#include "motor_can.h"
#include "motor_stepper.h"
#include "mt6701.h"
#include "can.h"
#include <string.h>

/* ========================================================================= */
/*  实例状态                                                                  */
/* ========================================================================= */
static TMC2209_HandleTypeDef *g_motor = 0;
static MotorPID              *g_pid   = 0;
static MotorCAN_Info          g_info;

static uint32_t g_hb_period    = 1000;   /* ms */
static uint32_t g_tpdo1_period = 10;     /* ms */
static uint32_t g_tpdo2_period = 0;      /* ms, 0=关 */
static uint32_t g_wd_period    = 200;    /* ms, 0=关 */
static uint8_t  g_tpdo1_mode   = 0;      /* 0=周期 1=SYNC */
static uint8_t  g_pos_mode     = MOTOR_CAN_POS_MODE;  /* 0=单圈 1=连续 */

static uint32_t g_hb_last = 0, g_tpdo1_last = 0, g_tpdo2_last = 0;
static uint32_t g_last_ctrl_rx = 0;      /* 最近控制帧 (RPDO/SYNC) */
static uint32_t g_stall_since  = 0;      /* 堵转检测起始时刻 */
static uint16_t g_last_emcy    = 0;      /* 上次 EMCY 的故障码 */

/* ========================================================================= */
/*  小端编解码                                                                */
/* ========================================================================= */
static void     put_u16(uint8_t *b, uint16_t v){ b[0]=(uint8_t)v; b[1]=(uint8_t)(v>>8); }
static uint16_t get_u16(const uint8_t *b){ return (uint16_t)(b[0] | ((uint16_t)b[1]<<8)); }
static void     put_i16(uint8_t *b, int16_t v){ put_u16(b,(uint16_t)v); }
static int16_t  get_i16(const uint8_t *b){ return (int16_t)get_u16(b); }
static void     put_u32(uint8_t *b, uint32_t v){ b[0]=(uint8_t)v; b[1]=(uint8_t)(v>>8); b[2]=(uint8_t)(v>>16); b[3]=(uint8_t)(v>>24); }
static uint32_t get_u32(const uint8_t *b){ return (uint32_t)b[0] | ((uint32_t)b[1]<<8) | ((uint32_t)b[2]<<16) | ((uint32_t)b[3]<<24); }
static void     put_i32(uint8_t *b, int32_t v){ put_u32(b,(uint32_t)v); }
static int32_t  get_i32(const uint8_t *b){ return (int32_t)get_u32(b); }
static void     put_f32(uint8_t *b, float f){ memcpy(b,&f,4); }
static float    get_f32(const uint8_t *b){ float f; memcpy(&f,b,4); return f; }

static float clampf(float v, float lo, float hi){ return v < lo ? lo : (v > hi ? hi : v); }

/* ========================================================================= */
/*  辅助                                                                      */
/* ========================================================================= */
static uint32_t ang_to_u32(float deg) {
    while (deg < 0.0f)    deg += 360.0f;
    while (deg >= 360.0f) deg -= 360.0f;
    return ((uint32_t)(deg * 1000.0f + 0.5f)) % 360000u;
}

static uint8_t microstep_to_num(TMC2209_Microstep ms) {
    switch (ms) {
    case TMC2209_MICROSTEP_8:  return 8;
    case TMC2209_MICROSTEP_16: return 16;
    case TMC2209_MICROSTEP_32: return 32;
    case TMC2209_MICROSTEP_64: return 64;
    default:                   return 32;
    }
}
static uint8_t num_to_microstep(uint8_t n, TMC2209_Microstep *out) {
    switch (n) {
    case 8:  *out = TMC2209_MICROSTEP_8;  return 1;
    case 16: *out = TMC2209_MICROSTEP_16; return 1;
    case 32: *out = TMC2209_MICROSTEP_32; return 1;
    case 64: *out = TMC2209_MICROSTEP_64; return 1;
    default: return 0;
    }
}

static void mcan_send(uint32_t id, const uint8_t *d, uint8_t len) {
    if (CAN_Send(id, d, len) == CAN_OK) g_info.tx_count++;
}

static uint16_t build_status(void) {
    uint16_t s = 0;
    if (g_motor->enabled)                 s |= MCAN_ST_ENABLED;
    if (g_pid->enabled)                   s |= MCAN_ST_PID_ACTIVE | MCAN_ST_TARGET_SET;
    if (g_pid->state == MOTOR_PID_HOLDING) s |= MCAN_ST_INPOS;
    if (g_info.fault_code)                s |= MCAN_ST_FAULT;
    if (MT6701_IsHealthy())               s |= MCAN_ST_ENC_OK;
    if (g_info.online)                    s |= MCAN_ST_CAN_ONLINE;
    if (CAN_GetStats()->bus_off)          s |= MCAN_ST_BUSOFF;
    s |= (uint16_t)(((uint16_t)g_pid->state & 0x0Fu) << 8);
    return s;
}

/* ========================================================================= */
/*  发送                                                                      */
/* ========================================================================= */
static void send_heartbeat(void) {
    uint8_t b = g_info.state;
    mcan_send(MCAN_COB(MCAN_FUNC_HB, g_info.node_id), &b, 1);
}

static void send_tpdo1(void) {
    uint8_t b[8];
    put_u16(b, build_status());
    if (g_pos_mode == MCAN_POSMODE_WRAP)
        put_u32(&b[2], ang_to_u32(g_pid->current));            /* 单圈 0~359999 */
    else
        put_i32(&b[2], (int32_t)(g_pid->current * 1000.0f));   /* 连续角, 可负 */
    put_i16(&b[6], (int16_t)clampf(g_pid->filtered_vel * 100.0f, -32768.0f, 32767.0f));
    mcan_send(MCAN_COB(MCAN_FUNC_TPDO1, g_info.node_id), b, 8);
}

static void send_tpdo2(void) {
    uint8_t b[8];
    put_u16(b, g_info.fault_code);
    put_i16(&b[2], (int16_t)clampf(MotorPID_GetError(g_pid) * 100.0f, -32768.0f, 32767.0f));
    put_i16(&b[4], (int16_t)clampf(g_pid->vel_cmd, -32768.0f, 32767.0f));
    put_i16(&b[6], (int16_t)clampf(g_pid->vel_ref, -32768.0f, 32767.0f));
    mcan_send(MCAN_COB(MCAN_FUNC_TPDO2, g_info.node_id), b, 8);
}

void MotorCAN_SendTpdo1Now(void) { send_tpdo1(); }

void MotorCAN_SendEmcy(void) {
    uint8_t b[8];
    put_u16(b, g_info.fault_code);
    b[2] = (uint8_t)(g_info.fault_reg & 0xFFu);
    b[3] = g_info.state;
    put_u32(&b[4], MT6701_GetErrorCount());   /* 厂商信息: I2C 累计错误 */
    mcan_send(MCAN_COB(MCAN_FUNC_EMCY, g_info.node_id), b, 8);
}

/* ========================================================================= */
/*  故障                                                                      */
/* ========================================================================= */
void MotorCAN_RaiseFault(uint16_t code, uint16_t reg_bit) {
    g_info.fault_reg  |= reg_bit;
    g_info.fault_code  = code;
}
void MotorCAN_ClearFault(uint16_t reg_bit) {
    g_info.fault_reg &= (uint16_t)~reg_bit;
    if (g_info.fault_reg == 0u) g_info.fault_code = 0;
}

/* ========================================================================= */
/*  对象字典                                                                  */
/* ========================================================================= */
static uint32_t sdo_read_obj(uint16_t index, uint8_t sub, uint8_t out[4], uint8_t *olen) {
    float f;
    switch (index) {
    case MCAN_OD_DEVICE_TYPE:
        if (sub) return MCAN_ABORT_SUB_NOT_EXIST;
        put_u32(out, 0x00010042u); *olen = 4; return 0;
    case MCAN_OD_IDENTITY:
        if (sub < 1 || sub > 4) return MCAN_ABORT_SUB_NOT_EXIST;
        switch (sub) {
        case 1:  put_u32(out, 0x00000001u); break;
        case 2:  put_u32(out, 0x00420100u); break;
        case 3:  put_u32(out, 0x00010002u); break;
        default: put_u32(out, HAL_GetUIDw0()); break;
        }
        *olen = 4; return 0;
    case MCAN_OD_NODE_ID:
        if (sub) return MCAN_ABORT_SUB_NOT_EXIST;
        out[0] = g_info.node_id; *olen = 1; return 0;
    case MCAN_OD_MICROSTEP:
        if (sub) return MCAN_ABORT_SUB_NOT_EXIST;
        out[0] = microstep_to_num(g_motor->microstep); *olen = 1; return 0;
    case MCAN_OD_PID_KP:       if (sub) return MCAN_ABORT_SUB_NOT_EXIST; f = g_pid->kp; break;
    case MCAN_OD_PID_KI:       if (sub) return MCAN_ABORT_SUB_NOT_EXIST; f = g_pid->ki; break;
    case MCAN_OD_PID_KD:       if (sub) return MCAN_ABORT_SUB_NOT_EXIST; f = g_pid->kd; break;
    case MCAN_OD_MAX_SPEED:    if (sub) return MCAN_ABORT_SUB_NOT_EXIST; f = g_pid->max_speed; break;
    case MCAN_OD_MAX_ACCEL:    if (sub) return MCAN_ABORT_SUB_NOT_EXIST; f = g_pid->max_accel; break;
    case MCAN_OD_DEADBAND_IN:  if (sub) return MCAN_ABORT_SUB_NOT_EXIST; f = g_pid->deadband_enter; break;
    case MCAN_OD_DEADBAND_OUT: if (sub) return MCAN_ABORT_SUB_NOT_EXIST; f = g_pid->deadband_exit; break;
    case MCAN_OD_D_ALPHA:      if (sub) return MCAN_ABORT_SUB_NOT_EXIST; f = g_pid->d_alpha; break;
    case MCAN_OD_STICTION:     if (sub) return MCAN_ABORT_SUB_NOT_EXIST; f = g_pid->stiction_comp; break;
    case MCAN_OD_TARGET_ANGLE:
        if (sub) return MCAN_ABORT_SUB_NOT_EXIST;
        put_i32(out, (int32_t)(g_pid->target * 1000.0f + 0.5f)); *olen = 4; return 0;
    case MCAN_OD_CURRENT_ANGLE:
        if (sub) return MCAN_ABORT_SUB_NOT_EXIST;
        put_u32(out, ang_to_u32(g_pid->current)); *olen = 4; return 0;
    case MCAN_OD_CURRENT_VEL:
        if (sub) return MCAN_ABORT_SUB_NOT_EXIST;
        put_i32(out, (int32_t)(g_pid->filtered_vel * 100.0f)); *olen = 4; return 0;
    case MCAN_OD_PID_ERROR:
        if (sub) return MCAN_ABORT_SUB_NOT_EXIST;
        put_i32(out, (int32_t)(MotorPID_GetError(g_pid) * 100.0f)); *olen = 4; return 0;
    case MCAN_OD_STEP_COUNT:
        if (sub) return MCAN_ABORT_SUB_NOT_EXIST;
        put_u32(out, MotorStepper_GetSteps()); *olen = 4; return 0;
    case MCAN_OD_POS_MODE:
        if (sub) return MCAN_ABORT_SUB_NOT_EXIST;
        out[0] = g_pos_mode; *olen = 1; return 0;
    case MCAN_OD_CONT_ANGLE:
        if (sub) return MCAN_ABORT_SUB_NOT_EXIST;
        put_i32(out, (int32_t)(g_pid->current * 1000.0f)); *olen = 4; return 0;
    case MCAN_OD_STATUS_WORD:
        if (sub) return MCAN_ABORT_SUB_NOT_EXIST;
        put_u16(out, build_status()); *olen = 2; return 0;
    case MCAN_OD_FAULT_CODE:
        if (sub) return MCAN_ABORT_SUB_NOT_EXIST;
        put_u16(out, g_info.fault_code); *olen = 2; return 0;
    case MCAN_OD_FAULT_REG:
        if (sub) return MCAN_ABORT_SUB_NOT_EXIST;
        put_u16(out, g_info.fault_reg); *olen = 2; return 0;
    case MCAN_OD_HB_PERIOD:
        if (sub) return MCAN_ABORT_SUB_NOT_EXIST;
        put_u16(out, (uint16_t)g_hb_period); *olen = 2; return 0;
    case MCAN_OD_TPDO1_PERIOD:
        if (sub) return MCAN_ABORT_SUB_NOT_EXIST;
        put_u16(out, (uint16_t)g_tpdo1_period); *olen = 2; return 0;
    case MCAN_OD_TPDO2_PERIOD:
        if (sub) return MCAN_ABORT_SUB_NOT_EXIST;
        put_u16(out, (uint16_t)g_tpdo2_period); *olen = 2; return 0;
    case MCAN_OD_RX_WATCHDOG:
        if (sub) return MCAN_ABORT_SUB_NOT_EXIST;
        put_u16(out, (uint16_t)g_wd_period); *olen = 2; return 0;
    case MCAN_OD_TPDO1_MODE:
        if (sub) return MCAN_ABORT_SUB_NOT_EXIST;
        out[0] = g_tpdo1_mode; *olen = 1; return 0;
    default:
        return MCAN_ABORT_NOT_EXIST;
    }
    put_f32(out, f); *olen = 4; return 0;
}

static void microstep_rescale(TMC2209_Microstep ms) {
    uint8_t old_ms = microstep_to_num(g_motor->microstep);
    uint8_t new_ms = microstep_to_num(ms);
    if (old_ms != new_ms) MotorPID_RescaleMicrostep(g_pid, (float)old_ms, (float)new_ms);
}

static uint32_t sdo_write_obj(uint16_t index, uint8_t sub, const uint8_t *in, uint8_t len) {
    float f;
    switch (index) {
    case MCAN_OD_NODE_ID:
        if (sub) return MCAN_ABORT_SUB_NOT_EXIST;
        if (len != 1) return MCAN_ABORT_TYPE;
        if (in[0] < 1 || in[0] > 127) return MCAN_ABORT_RANGE;
        MotorCAN_SetNodeId(in[0]);
        return 0;
    case MCAN_OD_MICROSTEP: {
        TMC2209_Microstep ms;
        if (sub) return MCAN_ABORT_SUB_NOT_EXIST;
        if (len != 1) return MCAN_ABORT_TYPE;
        if (!num_to_microstep(in[0], &ms)) return MCAN_ABORT_RANGE;
        microstep_rescale(ms);
        TMC2209_SetMicrostep(g_motor, ms);
        return 0;
    }
    case MCAN_OD_PID_KP:
        if (sub) return MCAN_ABORT_SUB_NOT_EXIST;
        if (len != 4) return MCAN_ABORT_TYPE;
        f = get_f32(in); if (f < 0.0f) return MCAN_ABORT_RANGE; g_pid->kp = f; return 0;
    case MCAN_OD_PID_KI:
        if (sub) return MCAN_ABORT_SUB_NOT_EXIST;
        if (len != 4) return MCAN_ABORT_TYPE;
        f = get_f32(in); if (f < 0.0f) return MCAN_ABORT_RANGE; g_pid->ki = f; return 0;
    case MCAN_OD_PID_KD:
        if (sub) return MCAN_ABORT_SUB_NOT_EXIST;
        if (len != 4) return MCAN_ABORT_TYPE;
        f = get_f32(in); if (f < 0.0f) return MCAN_ABORT_RANGE; g_pid->kd = f; return 0;
    case MCAN_OD_MAX_SPEED:
        if (sub) return MCAN_ABORT_SUB_NOT_EXIST;
        if (len != 4) return MCAN_ABORT_TYPE;
        f = get_f32(in); if (f < 0.0f || f > 50000.0f) return MCAN_ABORT_RANGE; g_pid->max_speed = f; return 0;
    case MCAN_OD_MAX_ACCEL:
        if (sub) return MCAN_ABORT_SUB_NOT_EXIST;
        if (len != 4) return MCAN_ABORT_TYPE;
        f = get_f32(in); if (f < 0.0f || f > 500000.0f) return MCAN_ABORT_RANGE; g_pid->max_accel = f; return 0;
    case MCAN_OD_DEADBAND_IN:
        if (sub) return MCAN_ABORT_SUB_NOT_EXIST;
        if (len != 4) return MCAN_ABORT_TYPE;
        f = get_f32(in); if (f < 0.0f) return MCAN_ABORT_RANGE; g_pid->deadband_enter = f; return 0;
    case MCAN_OD_DEADBAND_OUT:
        if (sub) return MCAN_ABORT_SUB_NOT_EXIST;
        if (len != 4) return MCAN_ABORT_TYPE;
        f = get_f32(in); if (f < 0.0f) return MCAN_ABORT_RANGE; g_pid->deadband_exit = f; return 0;
    case MCAN_OD_D_ALPHA:
        if (sub) return MCAN_ABORT_SUB_NOT_EXIST;
        if (len != 4) return MCAN_ABORT_TYPE;
        f = get_f32(in); if (f < 0.0f || f > 1.0f) return MCAN_ABORT_RANGE; g_pid->d_alpha = f; return 0;
    case MCAN_OD_STICTION:
        if (sub) return MCAN_ABORT_SUB_NOT_EXIST;
        if (len != 4) return MCAN_ABORT_TYPE;
        f = get_f32(in); if (f < 0.0f || f > 5000.0f) return MCAN_ABORT_RANGE; g_pid->stiction_comp = f; return 0;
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
    case MCAN_OD_POS_MODE:
        if (sub) return MCAN_ABORT_SUB_NOT_EXIST;
        if (len != 1) return MCAN_ABORT_TYPE;
        if (in[0] > 1) return MCAN_ABORT_RANGE;
        g_pos_mode = in[0];
        MotorPID_SetMode(g_pid, (g_pos_mode == MCAN_POSMODE_CONT)
                                 ? MOTOR_PID_CONT : MOTOR_PID_WRAP);
        return 0;
    case MCAN_OD_HB_PERIOD:
        if (sub) return MCAN_ABORT_SUB_NOT_EXIST;
        if (len != 2) return MCAN_ABORT_TYPE;
        g_hb_period = get_u16(in); return 0;
    case MCAN_OD_TPDO1_PERIOD:
        if (sub) return MCAN_ABORT_SUB_NOT_EXIST;
        if (len != 2) return MCAN_ABORT_TYPE;
        g_tpdo1_period = get_u16(in);
        if (g_tpdo1_period == 0) g_tpdo1_period = 1;
        return 0;
    case MCAN_OD_TPDO2_PERIOD:
        if (sub) return MCAN_ABORT_SUB_NOT_EXIST;
        if (len != 2) return MCAN_ABORT_TYPE;
        g_tpdo2_period = get_u16(in); return 0;
    case MCAN_OD_RX_WATCHDOG:
        if (sub) return MCAN_ABORT_SUB_NOT_EXIST;
        if (len != 2) return MCAN_ABORT_TYPE;
        g_wd_period = get_u16(in); return 0;
    case MCAN_OD_TPDO1_MODE:
        if (sub) return MCAN_ABORT_SUB_NOT_EXIST;
        if (len != 1) return MCAN_ABORT_TYPE;
        if (in[0] > 1) return MCAN_ABORT_RANGE;
        g_tpdo1_mode = in[0]; return 0;
    case MCAN_OD_DEVICE_TYPE:
    case MCAN_OD_IDENTITY:
    case MCAN_OD_CURRENT_ANGLE:
    case MCAN_OD_CURRENT_VEL:
    case MCAN_OD_PID_ERROR:
    case MCAN_OD_STEP_COUNT:
    case MCAN_OD_CONT_ANGLE:
    case MCAN_OD_STATUS_WORD:
    case MCAN_OD_FAULT_CODE:
    case MCAN_OD_FAULT_REG:
        return MCAN_ABORT_READ_ONLY;
    default:
        return MCAN_ABORT_NOT_EXIST;
    }
}

/* ========================================================================= */
/*  帧处理                                                                    */
/* ========================================================================= */
static void handle_nmt(const CAN_Frame *f) {
    uint8_t cmd    = f->dlc > 0 ? f->data[0] : 0;
    uint8_t target = f->dlc > 1 ? f->data[1] : 0;

    if (target != 0 && target != g_info.node_id) return;

    switch (cmd) {
    case MCAN_NMT_START:
        g_info.state = MCAN_STATE_OPERATIONAL;
        TMC2209_Enable(g_motor);
        break;
    case MCAN_NMT_STOP:
        g_info.state = MCAN_STATE_STOPPED;
        MotorPID_Disable(g_pid);
        MotorStepper_Stop();
        TMC2209_Disable(g_motor);
        break;
    case MCAN_NMT_PREOP:
        g_info.state = MCAN_STATE_PREOP;
        MotorPID_Disable(g_pid);
        MotorStepper_Stop();
        break;
    case MCAN_NMT_RESET_NODE:
    case MCAN_NMT_RESET_COMM:
        MotorPID_Disable(g_pid);
        MotorStepper_Stop();
        g_info.state = MCAN_STATE_BOOTUP;
        break;
    default:
        break;
    }
}

static void handle_sync(const CAN_Frame *f, uint32_t now) {
    (void)f;
    g_last_ctrl_rx = now;                       /* SYNC 喂看门狗 */
    if (g_info.state == MCAN_STATE_OPERATIONAL && g_tpdo1_mode == 1) {
        send_tpdo1();
        g_tpdo1_last = now;
    }
}

static void handle_rpdo1(const CAN_Frame *f) {
    uint8_t cmd   = f->dlc > 0 ? f->data[0] : 0;
    int32_t val   = f->dlc >= 5 ? get_i32(&f->data[1]) : 0;
    uint8_t flags = f->dlc >= 8 ? f->data[7] : 0;

    g_info.rx_cmd_count++;

    switch (cmd) {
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
    case MCAN_CMD_SET_VEL:
        MotorPID_Disable(g_pid);
        TMC2209_Enable(g_motor);
        MotorStepper_SetVelocity((float)val);   /* 1 步/s */
        break;
    case MCAN_CMD_ENABLE:
        TMC2209_Enable(g_motor);
        MotorPID_SetTarget(g_pid, g_pid->current);   /* 锁定当前角 */
        break;
    case MCAN_CMD_DISABLE:
        MotorPID_Disable(g_pid);
        MotorStepper_Stop();
        TMC2209_Disable(g_motor);
        break;
    case MCAN_CMD_NOP:
    default:
        break;
    }
}

static void handle_rpdo2(const CAN_Frame *f) {
    uint8_t cmd = f->dlc > 0 ? f->data[0] : 0;

    if (cmd == MCAN_RPDO2_POS_FF) {
        int32_t m  = f->dlc >= 5 ? get_i32(&f->data[1]) : 0;
        int16_t ff = f->dlc >= 7 ? get_i16(&f->data[5]) : 0;
        if (g_pos_mode == MCAN_POSMODE_WRAP) { m %= 360000; if (m < 0) m += 360000; }
        TMC2209_Enable(g_motor);
        MotorPID_SetTarget(g_pid, (float)m / 1000.0f);
        g_pid->vel_ff = (float)ff;              /* 1 步/s 前馈 */
    }
}

static void handle_sdo(const CAN_Frame *f) {
    uint8_t  cmd   = f->dlc > 0 ? f->data[0] : 0;
    uint16_t index = f->dlc >= 3 ? get_u16(&f->data[1]) : 0;
    uint8_t  sub   = f->dlc >= 4 ? f->data[3] : 0;
    uint8_t  resp[8] = {0};

    if (cmd == MCAN_SDO_READ) {
        uint8_t  out[4] = {0};
        uint8_t  olen = 0;
        uint32_t abort = sdo_read_obj(index, sub, out, &olen);
        resp[1] = (uint8_t)(index & 0xFF);
        resp[2] = (uint8_t)(index >> 8);
        resp[3] = sub;
        if (abort) {
            resp[0] = MCAN_SDO_ABORT;
            put_u32(&resp[4], abort);
        } else {
            resp[0] = (olen == 1) ? MCAN_SDO_READ_RESP_1 :
                      (olen == 2) ? MCAN_SDO_READ_RESP_2 : MCAN_SDO_READ_RESP_4;
            memcpy(&resp[4], out, 4);
        }
        mcan_send(MCAN_COB(MCAN_FUNC_TSDO, g_info.node_id), resp, 8);
        return;
    }

    {
        uint8_t  wlen = (cmd == MCAN_SDO_WRITE_1) ? 1 :
                        (cmd == MCAN_SDO_WRITE_2) ? 2 :
                        (cmd == MCAN_SDO_WRITE_3) ? 3 :
                        (cmd == MCAN_SDO_WRITE_4) ? 4 : 0;
        uint32_t abort = (wlen == 0) ? MCAN_ABORT_NOT_EXIST
                                     : sdo_write_obj(index, sub, &f->data[4], wlen);
        resp[0] = abort ? MCAN_SDO_ABORT : MCAN_SDO_WRITE_ACK;
        resp[1] = (uint8_t)(index & 0xFF);
        resp[2] = (uint8_t)(index >> 8);
        resp[3] = sub;
        if (abort) put_u32(&resp[4], abort);
        mcan_send(MCAN_COB(MCAN_FUNC_TSDO, g_info.node_id), resp, 8);
    }
}

static void handle_frame(const CAN_Frame *f) {
    uint32_t id   = f->id;
    uint8_t  func = (uint8_t)((id >> 7) & 0x0Fu);
    uint8_t  node = (uint8_t)(id & 0x7Fu);
    uint32_t now  = HAL_GetTick();

    if (id == MCAN_COB_NMT)  { handle_nmt(f); return; }
    if (id == MCAN_COB_SYNC) { handle_sync(f, now); return; }

    if (node != g_info.node_id) return;   /* 非本机 */

    switch (func) {
    case MCAN_FUNC_RPDO1: g_last_ctrl_rx = now; handle_rpdo1(f); break;
    case MCAN_FUNC_RPDO2: g_last_ctrl_rx = now; handle_rpdo2(f); break;
    case MCAN_FUNC_RSDO:  handle_sdo(f); break;
    default: break;
    }
}

/* ========================================================================= */
/*  公开 API                                                                  */
/* ========================================================================= */
void MotorCAN_Init(TMC2209_HandleTypeDef *motor, MotorPID *pid, uint8_t node_id) {
    g_motor = motor;
    g_pid   = pid;

    memset(&g_info, 0, sizeof(g_info));
    g_info.node_id = (node_id >= 1 && node_id <= 127) ? node_id : 1;
    g_info.state   = MCAN_STATE_OPERATIONAL;   /* 默认可直接控制 */

    g_hb_period    = 1000;
    g_tpdo1_period = 10;
    g_tpdo2_period = 0;
    g_wd_period    = 200;
    g_tpdo1_mode   = 0;
    g_pos_mode     = MOTOR_CAN_POS_MODE;

    g_hb_last = g_tpdo1_last = g_tpdo2_last = HAL_GetTick();
    g_last_ctrl_rx = HAL_GetTick();
    g_stall_since  = 0;
    g_last_emcy    = 0;

    /* 位置模式同步到 PID */
    MotorPID_SetMode(g_pid, (g_pos_mode == MCAN_POSMODE_CONT)
                             ? MOTOR_PID_CONT : MOTOR_PID_WRAP);
}

void MotorCAN_Task(void) {
    CAN_Frame f;
    uint32_t  now = HAL_GetTick();

    while (CAN_Read(&f)) handle_frame(&f);

    /* ── 定时上报 ── */
    if (g_hb_period && (now - g_hb_last) >= g_hb_period) {
        g_hb_last = now;
        send_heartbeat();
    }
    if (g_info.state == MCAN_STATE_OPERATIONAL && g_tpdo1_mode == 0 &&
        g_tpdo1_period && (now - g_tpdo1_last) >= g_tpdo1_period) {
        g_tpdo1_last = now;
        send_tpdo1();
    }
    if (g_info.state == MCAN_STATE_OPERATIONAL && g_tpdo2_period &&
        (now - g_tpdo2_last) >= g_tpdo2_period) {
        g_tpdo2_last = now;
        send_tpdo2();
    }

    /* ── CAN 总线错误 / 通信看门狗 (仅认 RPDO/SYNC) ── */
    {
        uint8_t busoff  = CAN_GetStats()->bus_off;
        uint8_t timeout = (g_wd_period > 0) &&
                          (g_info.state == MCAN_STATE_OPERATIONAL) &&
                          ((now - g_last_ctrl_rx) > (uint32_t)g_wd_period);
        uint8_t online  = (uint8_t)(!(busoff || timeout));

        if (!online && g_info.online &&
            g_info.state == MCAN_STATE_OPERATIONAL) {
            MotorPID_Disable(g_pid);      /* 控制链路丢失 → 安全停机 */
            MotorStepper_Stop();
        }
        if (busoff)       MotorCAN_RaiseFault(MCAN_FAULT_CAN_BUSOFF, MCAN_FR_CAN);
        else if (timeout) MotorCAN_RaiseFault(MCAN_FAULT_CAN_TIMEOUT, MCAN_FR_CAN);
        else              MotorCAN_ClearFault(MCAN_FR_CAN);

        g_info.online = (g_wd_period == 0) ? (busoff ? 0u : 1u) : online;
    }

    /* ── 堵转/失步检测: PID 使能 + 误差大 + 近静止, 持续 1.5s ── */
    {
        float aerr = MotorPID_GetError(g_pid);
        if (aerr < 0.0f) aerr = -aerr;
        if (g_pid->enabled && aerr > 30.0f &&
            g_pid->filtered_vel < 2.0f && g_pid->filtered_vel > -2.0f) {
            if (g_stall_since == 0) g_stall_since = now;
            else if ((now - g_stall_since) > 1500u)
                MotorCAN_RaiseFault(MCAN_FAULT_POS_ERR, MCAN_FR_POS_ERR);
        } else if (g_stall_since) {
            g_stall_since = 0;
            MotorCAN_ClearFault(MCAN_FR_POS_ERR);
        }
    }

    /* ── 故障变化 → EMCY ── */
    if (g_info.fault_code != g_last_emcy) {
        g_last_emcy = g_info.fault_code;
        MotorCAN_SendEmcy();
    }
}

uint8_t MotorCAN_GetNodeId(void) { return g_info.node_id; }
uint8_t MotorCAN_GetState(void)  { return g_info.state; }
const MotorCAN_Info *MotorCAN_GetInfo(void) { return &g_info; }

void MotorCAN_SetNodeId(uint8_t node_id) {
    if (node_id < 1 || node_id > 127) return;
    g_info.node_id = node_id;
    CAN_SetNodeFilter(node_id);
}
