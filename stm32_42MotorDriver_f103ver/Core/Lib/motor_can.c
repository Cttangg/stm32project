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
#include "relay_control.h"
#include <string.h>

/* ========================================================================= */
/*  实例状态                                                                  */
/* ========================================================================= */
static TMC2209_HandleTypeDef *g_motor = 0;
static MotorPID              *g_pid   = 0;
static MotorCAN_Info          g_info;

static uint32_t g_hb_period    = 1000;   /* ms */
static uint32_t g_tpdo1_period = 10;     /* ms */
static uint32_t g_tpdo2_period = 0;      /* ms, 0=关*/
static uint32_t g_wd_period    = 200;    /* ms, 控制帧新鲜度, 0=关*/
static uint32_t g_link_timeout = 1000;   /* ms, 任意主机帧超时, 0=关*/
static uint8_t  g_tpdo1_mode   = 0;      /* 0=周期 1=SYNC */
static uint8_t  g_pos_mode     = MOTOR_CAN_POS_MODE;  /* 0=单圈 1=连续 */
static uint8_t  g_profile      = MOTOR_APP_PROFILE;   /* 0=云台 1=龙门 */
static uint8_t  g_cmd_mode     = MCAN_CMDMODE_TRACKING;

static uint32_t g_hb_last = 0, g_tpdo1_last = 0, g_tpdo2_last = 0;
static uint32_t g_last_ctrl_rx = 0;      /* 最近有效控制帧到达时间 (ISR tick) */
static uint32_t g_last_any_rx  = 0;      /* 最近有效主机帧到达时间 (ISR tick) */
static uint32_t g_stall_since  = 0;      /* 堵转检测起始时刻*/
static uint8_t  g_local_latched = 0;     /* 本地故障锁存, NMT Reset 清*/
static uint16_t g_local_latched_code = 0;
static uint16_t g_last_emcy    = 0;      /* 已确认发出的 EMCY 故障码*/
static uint16_t g_emcy_code_tx = 0;      /* 当前在途 EMCY 故障码*/
static uint8_t  g_emcy_inflight = 0;
static uint32_t g_hb_done_seen = 0, g_tpdo1_done_seen = 0, g_tpdo2_done_seen = 0;
static uint32_t g_emcy_done_seen = 0;
static uint8_t  g_busoff_last = 0;

/* ── v1.4 组同步 ──*/
static uint8_t  g_group_id          = 0;    /* 0=未分组 */
static uint16_t g_group_sync_to     = 100;  /* 预装载超时 ms*/
static uint16_t g_group_ref_to      = 50;   /* 组跟踪参考超时 ms, 0=用 0x2303*/
static uint8_t  g_group_fault       = 0;    /* 组故障锁存*/

static uint8_t  g_pending_valid     = 0;    /* 有预装载目标*/
static uint8_t  g_pending_group     = 0;
static uint16_t g_pending_seq       = 0;
static int32_t  g_pending_target_mdeg = 0;
static uint32_t g_pending_time      = 0;
static uint8_t  g_pending_auto      = 0;
static int32_t  g_commit_target_mdeg = 0;
static uint8_t  g_commit_auto = 0;

/* v1.5: 直接运动和组运动使用独立序号空间, STOP 保留序号防止重放 */
static uint8_t  g_direct_have = 0;
static uint16_t g_direct_seq = 0;
static int32_t  g_direct_target = 0;
static uint8_t  g_compact_active = 0;
static uint8_t  g_compact_done = 0;
static uint8_t  g_compact_group = 0;
static uint16_t g_compact_seq = 0;

/* INIT独立于运动序号；等待静止期间关闭所有运动入口。 */
static uint8_t g_init_have, g_init_pending, g_init_blocked;
static uint32_t g_init_session, g_init_requested, g_init_started;
static uint16_t g_init_seq;
static uint8_t g_init_sample_valid, g_init_reply_pending, g_init_reply_status;
static uint32_t g_init_stable_tick, g_init_sample_tick, g_init_reply_session;
static uint16_t g_init_reply_seq;
static float g_init_min_angle, g_init_max_angle;

/* ── 诊断计数, SDO 0x2201 只读 ──*/
static uint32_t g_diag_enc_ok = 0;
static uint32_t g_diag_enc_bad = 0;
static uint32_t g_diag_tpdo1_sent = 0;
static uint32_t g_diag_tpdo1_fail = 0;
static uint32_t g_diag_link_faults = 0;
static uint32_t g_diag_last_link_ms = 0;
static uint32_t g_diag_last_link_age = 0;
static uint32_t g_diag_commit_count = 0;
static uint32_t g_last_rx_id = 0;

void MotorCAN_DiagEncoder(uint8_t ok)
{
    if (ok) g_diag_enc_ok++;
    else    g_diag_enc_bad++;
}

static uint16_t g_last_commit_seq   = 0;
static uint8_t  g_have_commit       = 0;

/* ========================================================================= */
/*  小端编解码                                                               */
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
static uint8_t seq_is_newer(uint16_t seq, uint16_t ref);

/* ========================================================================= */
/*  门禁 / 故障停机                                                           */
/* ========================================================================= */
uint8_t MotorCAN_IsMotionAllowed(void) {
    return (uint8_t)(g_info.state == MCAN_STATE_OPERATIONAL &&
                     !g_group_fault && !g_local_latched && !g_init_blocked);
}

static uint8_t mcan_feedback_fresh(void) {
    MT6701_Sample s;

    if (!MT6701_IsHealthy()) return 0;
    if (!MT6701_GetLastSample(&s) || !s.valid) return 0;
    if (g_pid && g_pid->pos_mode == MOTOR_PID_CONT && !s.turns_trusted) return 0;
    return (uint8_t)((uint32_t)(HAL_GetTick() - s.tick_ms) <= MT6701_TURN_GAP_MS);
}

uint8_t MotorCAN_IsClosedLoopAllowed(void) {
    return (uint8_t)(MotorCAN_IsMotionAllowed() &&
                     g_motor && g_motor->enabled &&
                     g_pid && !g_pid->coord_dirty &&
                     mcan_feedback_fresh());
}

uint8_t MotorCAN_GetControlFeedback(float *angle_deg) {
    MT6701_Sample s;

    if (!angle_deg || !g_pid || g_pid->coord_dirty ||
        !mcan_feedback_fresh()) return 0;
    if (!MT6701_GetLastSample(&s) || !s.valid) return 0;
    *angle_deg = (g_pid->pos_mode == MOTOR_PID_CONT)
                 ? s.continuous_deg : s.angle_deg;
    return 1;
}

/* 模式切换后立即按传感器最后样本重基准; 失败则保留 coord_dirty,
   由应用层在下一次有效样本重基准, 期间闭环启动被门禁拒绝.*/
static uint8_t mcan_rebase_from_sensor(void) {
    MT6701_Sample s;

    if (!g_pid || !MT6701_GetLastSample(&s) || !s.valid) return 0;
    if ((uint32_t)(HAL_GetTick() - s.tick_ms) > MT6701_TURN_GAP_MS) return 0;
    if (g_pid->pos_mode == MOTOR_PID_CONT) {
        if (!s.turns_trusted) return 0;
        MotorPID_RebasePosition(g_pid, s.continuous_deg);
    } else {
        MotorPID_RebasePosition(g_pid, s.angle_deg);
    }
    return 1;
}

static void mcan_emergency_stop(void) {
    if (g_pending_valid && (!g_have_commit || seq_is_newer(g_pending_seq, g_last_commit_seq))) {
        g_last_commit_seq = g_pending_seq;
        g_have_commit = 1u;
    }
    g_pending_valid = 0;
    g_compact_active = 0;
    if (g_pid) {
        MotorPID_Disable(g_pid);       /* 清前馈/目标并进入 DISABLED*/
    }
    MotorStepper_Stop();
}

/* 接收时间只前进不后退: 队列里的老帧不能把“最近到达”刷新成未来 */
static void mark_time(uint32_t *dst, uint32_t tick) {
    if ((int32_t)(tick - *dst) > 0) *dst = tick;
}

static uint8_t seq_is_newer(uint16_t seq, uint16_t ref) {
    return (uint8_t)((int16_t)(seq - ref) > 0);
}

static uint16_t reg_bit_to_code(uint16_t reg) {
    if (reg & MCAN_FR_I2C)      return MCAN_FAULT_I2C_LOCK;
    if (reg & MCAN_FR_ENC_MISS) return MCAN_FAULT_ENC_MISSING;
    if (reg & MCAN_FR_ENC_DATA) return MCAN_FAULT_ENC_DATA;
    if (reg & MCAN_FR_POS_ERR)  return MCAN_FAULT_POS_ERR;
    if (reg & MCAN_FR_CAN)      return MCAN_FAULT_CAN_TIMEOUT;
    if (reg & MCAN_FR_PARAM)    return MCAN_FAULT_PARAM;
    return MCAN_FAULT_NONE;
}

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

static uint8_t mcan_send(uint32_t id, const uint8_t *d, uint8_t len,
                         uint8_t prio, uint8_t tag) {
    if (CAN_SendPrio(id, d, len, prio, tag) == CAN_OK) {
        g_info.tx_count++;
        return 1u;
    }
    return 0u;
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
    if (g_pending_valid)                  s |= MCAN_ST_SYNC_ARMED;
    if (g_group_fault)                    s |= MCAN_ST_GROUP_FAULT;
    s |= (uint16_t)(((uint16_t)g_pid->state & 0x0Fu) << 8);
    return s;
}

/* ========================================================================= */
/*  发送                                                                      */
/* ========================================================================= */
static uint8_t send_heartbeat(void) {
    uint8_t b = g_info.state;
    return mcan_send(MCAN_COB(MCAN_FUNC_HB, g_info.node_id), &b, 1,
                     CAN_TXPRIO_HB, CAN_TXTAG_HB);
}

static uint8_t send_tpdo1(void) {
    uint8_t b[8];
    uint8_t ok;
    put_u16(b, build_status());
    if (g_pos_mode == MCAN_POSMODE_WRAP)
        put_u32(&b[2], ang_to_u32(g_pid->current));            /* 单圈 0~359999 */
    else
        put_i32(&b[2], (int32_t)(MT6701_GetContinuousDegrees() * 1000.0f)); /* 连续角, 可负*/
    put_i16(&b[6], (int16_t)clampf(g_pid->filtered_vel * 10.0f, -32768.0f, 32767.0f)); /* v1.4: 0.1°/s */
    ok = mcan_send(MCAN_COB(MCAN_FUNC_TPDO1, g_info.node_id), b, 8,
                   CAN_TXPRIO_TPDO, CAN_TXTAG_TPDO1);
    if (ok) g_diag_tpdo1_sent++; else g_diag_tpdo1_fail++;
    return ok;
}

static uint8_t send_tpdo2(void) {
    uint8_t b[8];
    put_u16(b, g_info.fault_code);
    put_i16(&b[2], (int16_t)clampf(MotorPID_GetError(g_pid) * 100.0f, -32768.0f, 32767.0f));
    put_i16(&b[4], (int16_t)clampf(g_pid->vel_cmd * 10.0f, -32768.0f, 32767.0f));  /* 0.1°/s */
    put_i16(&b[6], (int16_t)clampf(g_pid->vel_ref * 10.0f, -32768.0f, 32767.0f)); /* 0.1°/s */
    return mcan_send(MCAN_COB(MCAN_FUNC_TPDO2, g_info.node_id), b, 8,
                     CAN_TXPRIO_TPDO, CAN_TXTAG_TPDO2);
}

/* v1.4 SYNC_ACK = 0x380+ID: [group_id, seq(u16), status] */
static uint8_t send_sync_ack(uint8_t group, uint16_t seq, uint8_t status) {
    uint8_t b[4];
    b[0] = group;
    put_u16(&b[1], seq);
    b[3] = status;
    return mcan_send(MCAN_COB(MCAN_FUNC_SYNCACK, g_info.node_id), b, 4,
                     CAN_TXPRIO_CRITICAL, CAN_TXTAG_ACK);
}

static void init_reply(uint32_t session, uint16_t seq, uint8_t status) {
    g_init_reply_session = session;
    g_init_reply_seq = seq;
    g_init_reply_status = status;
    g_init_reply_pending = 1u;
}

static void init_begin(const CAN_Frame *f) {
    uint32_t session;
    uint16_t seq;
    if (f->dlc != 8u) return;
    session = get_u32(&f->data[2]);
    seq = get_u16(&f->data[6]);
    if (!session) { init_reply(session, seq, MCAN_ACK_INIT_REJECTED); return; }
    if (g_init_pending) {
        /* 同会话重试不延长停机期限，不重复停机。 */
        if (session != g_init_requested)
            init_reply(session, seq, MCAN_ACK_INIT_BUSY);
        else g_init_seq = seq;
        return;
    }
    if (g_init_have && session == g_init_session) {
        /* 已完成INIT的重发只补ACK，不能清除后来接受的新运动。 */
        init_reply(session, seq, g_init_blocked || g_group_fault || g_local_latched
                   ? MCAN_ACK_INIT_REJECTED : MCAN_ACK_INIT_READY);
        return;
    }
    if (g_init_have && (int32_t)(session - g_init_session) <= 0) {
        init_reply(session, seq, MCAN_ACK_INIT_REJECTED);
        return;
    }
    g_init_blocked = 1u;
    g_init_pending = 1u;
    g_init_requested = session;
    g_init_seq = seq;
    g_init_started = HAL_GetTick();
    g_init_sample_valid = 0u;
    g_init_reply_pending = 0u;
    CAN_TxCancel((uint8_t)((1u << CAN_TXTAG_ACK) |
                         (1u << CAN_TXTAG_TPDO1) | (1u << CAN_TXTAG_TPDO2)));
    mcan_emergency_stop();
    if (g_motor) TMC2209_Disable(g_motor);
    g_stall_since = 0u;
    mark_time(&g_last_ctrl_rx, f->tick);
}

static void init_task(uint32_t now) {
    if (g_init_pending) {
        MT6701_Sample sample;
        uint8_t fault = (uint8_t)(!g_motor || !g_pid || g_group_fault ||
            g_local_latched || CAN_GetStats()->bus_off ||
            (g_info.fault_reg & (uint16_t)~MCAN_FR_CAN) ||
            !MT6701_IsHealthy() || (g_pid && g_pid->coord_dirty));
        if (fault || (uint32_t)(now - g_init_started) >= MCAN_INIT_TIMEOUT_MS) {
            g_init_pending = 0u;
            init_reply(g_init_requested, g_init_seq, MCAN_ACK_INIT_REJECTED);
            /* 失败仍关闭运动门禁，不能继续使用旧事务。 */
        } else if (mcan_feedback_fresh() && MT6701_GetLastSample(&sample) &&
                   (int32_t)(sample.tick_ms - g_init_started) > 0 &&
                   !g_motor->enabled && !g_pid->enabled && !MotorStepper_IsRunning()) {
            float angle = sample.continuous_deg;
            if (!g_init_sample_valid) {
                g_init_sample_valid = 1u;
                g_init_stable_tick = g_init_sample_tick = sample.tick_ms;
                g_init_min_angle = g_init_max_angle = angle;
            } else if ((int32_t)(sample.tick_ms - g_init_sample_tick) > 0) {
                if ((uint32_t)(sample.tick_ms - g_init_sample_tick) > MT6701_TURN_GAP_MS) {
                    g_init_stable_tick = sample.tick_ms;
                    g_init_min_angle = g_init_max_angle = angle;
                }
                g_init_sample_tick = sample.tick_ms;
                if (angle < g_init_min_angle) g_init_min_angle = angle;
                if (angle > g_init_max_angle) g_init_max_angle = angle;
                if (g_init_max_angle - g_init_min_angle > 0.2f) {
                    g_init_stable_tick = sample.tick_ms;
                    g_init_min_angle = g_init_max_angle = angle;
                } else if ((uint32_t)(sample.tick_ms - g_init_stable_tick) >= MCAN_INIT_STABLE_MS) {
                    /* 只清通信事务，不重置编码器、profile、PID参数或故障锁存。 */
                    g_pending_valid = g_pending_auto = g_pending_group = 0u;
                    g_pending_seq = 0u; g_pending_target_mdeg = 0; g_pending_time = 0u;
                    g_have_commit = g_commit_auto = 0u;
                    g_last_commit_seq = 0u; g_commit_target_mdeg = 0;
                    g_direct_have = 0u; g_direct_seq = 0u; g_direct_target = 0;
                    g_compact_active = g_compact_done = g_compact_group = 0u;
                    g_compact_seq = 0u;
                    g_init_session = g_init_requested; g_init_have = 1u;
                    g_init_pending = g_init_blocked = 0u;
                    g_last_ctrl_rx = g_last_any_rx = now;
                    g_info.state = MCAN_STATE_OPERATIONAL;
                    init_reply(g_init_session, g_init_seq, MCAN_ACK_INIT_READY);
                }
            }
        }
    }
    if (g_init_reply_pending && !CAN_TxPending(CAN_TXTAG_ACK)) {
        uint8_t b[8];
        b[0] = 0u; put_u16(&b[1], g_init_reply_seq); b[3] = g_init_reply_status;
        put_u32(&b[4], g_init_reply_session);
        if (mcan_send(MCAN_COB(MCAN_FUNC_SYNCACK, g_info.node_id), b, 8,
                      CAN_TXPRIO_CRITICAL, CAN_TXTAG_ACK)) g_init_reply_pending = 0u;
    }
}

static void init_cancel_pending(void) {
    if (!g_init_pending) return;
    g_init_pending = 0u;
    init_reply(g_init_requested, g_init_seq, MCAN_ACK_INIT_REJECTED);
}

/* 自动运动只要求启动条件成立, 驱动使能在提交动作时一次性完成 */
static uint8_t compact_can_start(void) {
    return (uint8_t)(MotorCAN_IsMotionAllowed() && g_motor && g_pid &&
                     !g_pid->coord_dirty && mcan_feedback_fresh());
}

static uint8_t committed_running(void) {
    return (uint8_t)(g_pid->enabled && g_motor->enabled &&
        (!g_commit_auto || (g_compact_active && g_compact_group == g_group_id &&
                            g_compact_seq == g_last_commit_seq)));
}

static uint8_t compact_start(uint8_t group, uint16_t seq, int32_t target) {
    if (!compact_can_start()) return 0;
    TMC2209_Enable(g_motor);
    MotorPID_SetTarget(g_pid, (float)target / 1000.0f);
    g_compact_group = group;
    g_compact_seq = seq;
    g_compact_active = 1u;
    g_compact_done = 0u;
    g_stall_since = 0;
    return 1;
}

static void handle_compact_move(const CAN_Frame *f) {
    int32_t target = get_i32(&f->data[1]);
    uint16_t seq = get_u16(&f->data[5]);
    if (g_pos_mode == MCAN_POSMODE_WRAP) {
        target %= 360000;
        if (target < 0) target += 360000;
    }
    if ((g_wd_period && (uint32_t)(HAL_GetTick() - f->tick) > g_wd_period) ||
        g_pending_valid || (g_compact_active && !g_compact_done && g_compact_group != 0u)) {
        (void)send_sync_ack(0, seq, MCAN_ACK_REJECTED);
        return;
    }
    if (g_direct_have && seq == g_direct_seq) {
        uint8_t status = MCAN_ACK_REJECTED;
        if (target == g_direct_target && g_compact_active &&
            g_compact_group == 0u && g_pid->enabled && g_motor->enabled)
            status = g_compact_done ? MCAN_ACK_DONE : MCAN_ACK_COMMITTED;
        (void)send_sync_ack(0, seq, status);
        return;
    }
    if ((g_direct_have && !seq_is_newer(seq, g_direct_seq)) ||
        !compact_start(0, seq, target)) {
        (void)send_sync_ack(0, seq, MCAN_ACK_REJECTED);
        return;
    }
    g_direct_have = 1u;
    g_direct_seq = seq;
    g_direct_target = target;
    (void)send_sync_ack(0, seq, MCAN_ACK_COMMITTED);
}

static void handle_compact_speed(const CAN_Frame *f) {
    int32_t speed = get_i32(&f->data[1]);
    uint16_t seq = get_u16(&f->data[5]);
    if (speed <= 0 || speed > MOTOR_HW_MAX_SPEED_MDEG_S || !g_compact_active ||
        g_compact_done || seq != g_compact_seq ||
        !MotorCAN_IsClosedLoopAllowed()) {
        (void)send_sync_ack(g_compact_group, seq, MCAN_ACK_REJECTED);
        return;
    }
    /* 只改速度上限, 保留目标/积分/测量历史/当前速度, 下一周期按加速度平滑过渡 */
    g_pid->max_speed = (float)speed / 1000.0f;
    (void)send_sync_ack(g_compact_group, seq, MCAN_ACK_RUNNING);
}

void MotorCAN_SendTpdo1Now(void) { (void)send_tpdo1(); }

static uint8_t send_emcy_now(uint16_t code) {
    uint8_t b[8];
    put_u16(b, code);
    b[2] = (uint8_t)(g_info.fault_reg & 0xFFu);
    b[3] = g_info.state;
    put_u32(&b[4], MT6701_GetErrorCount());   /* 厂商信息: I2C 累计错误*/
    return mcan_send(MCAN_COB(MCAN_FUNC_EMCY, g_info.node_id), b, 8,
                     CAN_TXPRIO_CRITICAL, CAN_TXTAG_EMCY);
}

void MotorCAN_SendEmcy(void) {
    (void)send_emcy_now(g_info.fault_code);
}

/* ========================================================================= */
/*  故障                                                                      */
/* ========================================================================= */
void MotorCAN_RaiseFault(uint16_t code, uint16_t reg_bit) {
    g_info.fault_reg  |= reg_bit;
    g_info.fault_code  = code;
    /* 编码器/位置类本地故障锁存; 只能 NMT Reset 清除*/
    if (code == MCAN_FAULT_I2C_LOCK || code == MCAN_FAULT_ENC_MISSING ||
        code == MCAN_FAULT_ENC_DATA || code == MCAN_FAULT_POS_ERR) {
        g_local_latched = 1u;
        g_local_latched_code = code;
        g_pending_valid = 0;
        /* 本地运动类故障立即停 PID/STEP, 不能只锁存等下一个 Task */
        mcan_emergency_stop();
        /* 组内任何运动相关故障都升级为组故障, 防止其他入口继续下发 */
        if (g_group_id != 0u) g_group_fault = 1u;
    }
    /* 通信类故障只登记; 由 Task 按 CAN 模式决定是否停机, 不在本函数无条件停机 */
}
void MotorCAN_ClearFault(uint16_t reg_bit) {
    g_info.fault_reg &= (uint16_t)~reg_bit;
    if (g_local_latched) {
        g_info.fault_code = g_local_latched_code;   /* 锁存码优先*/
    } else if (g_info.fault_reg == 0u) {
        g_info.fault_code = 0;
    } else {
        g_info.fault_code = reg_bit_to_code(g_info.fault_reg);
    }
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
        case 3:  put_u32(out, 0x00010005u); break;
        default: put_u32(out, HAL_GetUIDw0()); break;
        }
        *olen = 4; return 0;
    case MCAN_OD_DIAG: {
        uint32_t v;
        if (sub > 15u) return MCAN_ABORT_SUB_NOT_EXIST;
        switch (sub) {
        case 0:  v = g_diag_enc_ok; break;
        case 1:  v = g_diag_enc_bad; break;
        case 2:  v = g_diag_tpdo1_sent; break;
        case 3:  v = g_diag_tpdo1_fail; break;
        case 4:  v = g_diag_link_faults; break;
        case 5:  v = g_diag_last_link_ms; break;
        case 6:  v = g_diag_last_link_age; break;
        case 7:  v = g_last_rx_id; break;
        case 8:  v = g_diag_commit_count; break;
        case 9:  v = g_tpdo1_period; break;
        case 10: v = g_tpdo1_mode; break;
        case 11: v = g_group_id; break;
        case 12: v = g_group_fault; break;
        case 13: v = (uint32_t)g_pid->state; break;
        case 14: v = g_pid->enabled; break;
        default: v = HAL_GetTick() - g_last_any_rx; break;
        }
        put_u32(out, v); *olen = 4; return 0;
    }
    case MCAN_OD_OUTPUT:
        if (sub != 1u && sub != 2u) return MCAN_ABORT_SUB_NOT_EXIST;
        out[0] = (uint8_t)(sub == 1u ? RelayControl_GetOut0() : RelayControl_GetOut1());
        *olen = 1u; return 0;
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
    case MCAN_OD_SETTLE_TIME:  if (sub) return MCAN_ABORT_SUB_NOT_EXIST; f = g_pid->settle_time; break;
    case MCAN_OD_VEL_MEAS_CLAMP: if (sub) return MCAN_ABORT_SUB_NOT_EXIST; f = g_pid->vel_meas_clamp; break;
    case MCAN_OD_COMP_MAX_ERR: if (sub) return MCAN_ABORT_SUB_NOT_EXIST; f = g_pid->comp_max_err; break;
    case MCAN_OD_HOLD_VEL_THRESH: if (sub) return MCAN_ABORT_SUB_NOT_EXIST; f = g_pid->hold_vel_thresh; break;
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
        put_i32(out, (int32_t)(MT6701_GetContinuousDegrees() * 1000.0f));
        *olen = 4; return 0;
    case MCAN_OD_PROFILE:
        if (sub) return MCAN_ABORT_SUB_NOT_EXIST;
        out[0] = g_profile; *olen = 1; return 0;
    case MCAN_OD_SOFT_MIN:
        if (sub) return MCAN_ABORT_SUB_NOT_EXIST;
        put_i32(out, (int32_t)(g_pid->soft_min * 1000.0f)); *olen = 4; return 0;
    case MCAN_OD_SOFT_MAX:
        if (sub) return MCAN_ABORT_SUB_NOT_EXIST;
        put_i32(out, (int32_t)(g_pid->soft_max * 1000.0f)); *olen = 4; return 0;
    case MCAN_OD_SOFT_EN:
        if (sub) return MCAN_ABORT_SUB_NOT_EXIST;
        out[0] = g_pid->soft_enable; *olen = 1; return 0;
    case MCAN_OD_CMD_MODE:
        if (sub) return MCAN_ABORT_SUB_NOT_EXIST;
        out[0] = g_cmd_mode; *olen = 1; return 0;
    case MCAN_OD_GROUP_ID:
        if (sub) return MCAN_ABORT_SUB_NOT_EXIST;
        out[0] = g_group_id; *olen = 1; return 0;
    case MCAN_OD_SYNC_CAP:
        if (sub) return MCAN_ABORT_SUB_NOT_EXIST;
        out[0] = (uint8_t)(MCAN_SYNCCAP_GROUP_PTP | MCAN_SYNCCAP_GROUP_TRACKING |
                           MCAN_SYNCCAP_SESSION_INIT);
        *olen = 1; return 0;
    case MCAN_OD_INIT_SESSION:
        if (sub) return MCAN_ABORT_SUB_NOT_EXIST;
        put_u32(out, g_init_have ? g_init_session : 0u); *olen = 4; return 0;
    case MCAN_OD_GROUP_SYNC_TO:
        if (sub) return MCAN_ABORT_SUB_NOT_EXIST;
        put_u16(out, g_group_sync_to); *olen = 2; return 0;
    case MCAN_OD_GROUP_REF_TO:
        if (sub) return MCAN_ABORT_SUB_NOT_EXIST;
        put_u16(out, g_group_ref_to); *olen = 2; return 0;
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
    case MCAN_OD_LINK_TIMEOUT:
        if (sub) return MCAN_ABORT_SUB_NOT_EXIST;
        put_u16(out, (uint16_t)g_link_timeout); *olen = 2; return 0;
    case MCAN_OD_TPDO1_MODE:
        if (sub) return MCAN_ABORT_SUB_NOT_EXIST;
        out[0] = g_tpdo1_mode; *olen = 1; return 0;
    default:
        return MCAN_ABORT_NOT_EXIST;
    }
    put_f32(out, f); *olen = 4; return 0;
}

static uint32_t sdo_write_obj(uint16_t index, uint8_t sub, const uint8_t *in, uint8_t len) {
    float f;
    /* 输出OFF在故障、STOP、INIT期间仍可执行；ON必须成功完成INIT且门禁正常。 */
    if (index == MCAN_OD_OUTPUT) {
        if (sub != 1u && sub != 2u) return MCAN_ABORT_SUB_NOT_EXIST;
        if (len != 1u) return MCAN_ABORT_TYPE;
        if (in[0] > 1u) return MCAN_ABORT_RANGE;
        if (in[0] && (!g_init_have || g_init_pending || !MotorCAN_IsMotionAllowed() ||
                      g_info.fault_code || g_info.fault_reg)) return MCAN_ABORT_STATE;
        if (sub == 1u) RelayControl_SetOut0(in[0] != 0u);
        else RelayControl_SetOut1(in[0] != 0u);
        return 0;
    }
    if (g_init_pending) return MCAN_ABORT_STATE;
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
        /* 运动/闭环中改细分 = 改变物理位移换算, 必须先停*/
        if (g_pid->enabled || MotorStepper_IsRunning()) return MCAN_ABORT_STATE;
        TMC2209_SetMicrostep(g_motor, ms);
        /* 细分只更新换算层, 不动 PID 参数*/
        MotorStepper_SetStepsPerRev((uint32_t)(MOTOR_FULL_STEPS_PER_REV * (float)in[0]));
        return 0;
    }
    case MCAN_OD_PID_KP:
        if (sub) return MCAN_ABORT_SUB_NOT_EXIST;
        if (len != 4) return MCAN_ABORT_TYPE;
        f = get_f32(in);
        if (!MotorPID_IsFinite(f) || f < 0.0f) return MCAN_ABORT_RANGE;
        g_pid->kp = f; return 0;
    case MCAN_OD_PID_KI:
        if (sub) return MCAN_ABORT_SUB_NOT_EXIST;
        if (len != 4) return MCAN_ABORT_TYPE;
        f = get_f32(in);
        if (!MotorPID_IsFinite(f) || f < 0.0f) return MCAN_ABORT_RANGE;
        g_pid->ki = f; return 0;
    case MCAN_OD_PID_KD:
        if (sub) return MCAN_ABORT_SUB_NOT_EXIST;
        if (len != 4) return MCAN_ABORT_TYPE;
        f = get_f32(in);
        if (!MotorPID_IsFinite(f) || f < 0.0f) return MCAN_ABORT_RANGE;
        g_pid->kd = f; return 0;
    case MCAN_OD_MAX_SPEED:
        if (sub) return MCAN_ABORT_SUB_NOT_EXIST;
        if (len != 4) return MCAN_ABORT_TYPE;
        f = get_f32(in);
        if (!MotorPID_IsFinite(f) || f <= 0.0f || f > MOTOR_HW_MAX_SPEED_DPS) return MCAN_ABORT_RANGE;
        g_pid->max_speed = f; return 0;
    case MCAN_OD_MAX_ACCEL:
        if (sub) return MCAN_ABORT_SUB_NOT_EXIST;
        if (len != 4) return MCAN_ABORT_TYPE;
        f = get_f32(in);
        if (!MotorPID_IsFinite(f) || f <= 0.0f || f > 360000.0f) return MCAN_ABORT_RANGE;
        g_pid->max_accel = f; return 0;
    case MCAN_OD_DEADBAND_IN:
        if (sub) return MCAN_ABORT_SUB_NOT_EXIST;
        if (len != 4) return MCAN_ABORT_TYPE;
        f = get_f32(in);
        if (!MotorPID_IsFinite(f) || f <= 0.0f || f >= g_pid->deadband_exit)
            return MCAN_ABORT_RANGE;
        g_pid->deadband_enter = f; return 0;
    case MCAN_OD_DEADBAND_OUT:
        if (sub) return MCAN_ABORT_SUB_NOT_EXIST;
        if (len != 4) return MCAN_ABORT_TYPE;
        f = get_f32(in);
        if (!MotorPID_IsFinite(f) || f <= g_pid->deadband_enter)
            return MCAN_ABORT_RANGE;
        g_pid->deadband_exit = f; return 0;
    case MCAN_OD_D_ALPHA:
        if (sub) return MCAN_ABORT_SUB_NOT_EXIST;
        if (len != 4) return MCAN_ABORT_TYPE;
        f = get_f32(in);
        if (!MotorPID_IsFinite(f) || f < 0.0f || f > 1.0f) return MCAN_ABORT_RANGE;
        g_pid->d_alpha = f; return 0;
    case MCAN_OD_STICTION:
        if (sub) return MCAN_ABORT_SUB_NOT_EXIST;
        if (len != 4) return MCAN_ABORT_TYPE;
        f = get_f32(in);
        if (!MotorPID_IsFinite(f) || f < 0.0f || f > 1000.0f) return MCAN_ABORT_RANGE;
        g_pid->stiction_comp = f; return 0;
    case MCAN_OD_SETTLE_TIME:
        if (sub) return MCAN_ABORT_SUB_NOT_EXIST;
        if (len != 4) return MCAN_ABORT_TYPE;
        f = get_f32(in);
        if (!MotorPID_IsFinite(f) || f < 0.0f || f > 10.0f) return MCAN_ABORT_RANGE;
        g_pid->settle_time = f; return 0;
    case MCAN_OD_VEL_MEAS_CLAMP:
        if (sub) return MCAN_ABORT_SUB_NOT_EXIST;
        if (len != 4) return MCAN_ABORT_TYPE;
        f = get_f32(in);
        if (!MotorPID_IsFinite(f) || f <= 0.0f || f > 5000.0f) return MCAN_ABORT_RANGE;
        g_pid->vel_meas_clamp = f; return 0;
    case MCAN_OD_COMP_MAX_ERR:
        if (sub) return MCAN_ABORT_SUB_NOT_EXIST;
        if (len != 4) return MCAN_ABORT_TYPE;
        f = get_f32(in);
        if (!MotorPID_IsFinite(f) || f < 0.0f || f > 180.0f) return MCAN_ABORT_RANGE;
        g_pid->comp_max_err = f; return 0;
    case MCAN_OD_HOLD_VEL_THRESH:
        if (sub) return MCAN_ABORT_SUB_NOT_EXIST;
        if (len != 4) return MCAN_ABORT_TYPE;
        f = get_f32(in);
        if (!MotorPID_IsFinite(f) || f <= 0.0f || f > 1000.0f) return MCAN_ABORT_RANGE;
        g_pid->hold_vel_thresh = f; return 0;
    case MCAN_OD_TARGET_ANGLE: {
        int32_t m;
        if (sub) return MCAN_ABORT_SUB_NOT_EXIST;
        if (len != 4) return MCAN_ABORT_TYPE;
        if (g_compact_active || g_pending_valid) return MCAN_ABORT_STATE;
        m = get_i32(in);
        if (g_pos_mode == MCAN_POSMODE_WRAP && (m < 0 || m >= 360000))
            return MCAN_ABORT_RANGE;
        /* 禁止 SDO 绕过 NMT/驱动使能/故障/反馈门禁自动启动*/
        if (!MotorCAN_IsClosedLoopAllowed()) return MCAN_ABORT_STATE;
        MotorPID_SetTarget(g_pid, (float)m / 1000.0f);
        g_stall_since = 0;
        return 0;
    }
    case MCAN_OD_POS_MODE: {
        uint8_t old_mode = g_pos_mode;
        if (sub) return MCAN_ABORT_SUB_NOT_EXIST;
        if (len != 1) return MCAN_ABORT_TYPE;
        if (in[0] > 1) return MCAN_ABORT_RANGE;
        g_pos_mode = in[0];
        MotorPID_SetMode(g_pid, (g_pos_mode == MCAN_POSMODE_CONT)
                                 ? MOTOR_PID_CONT : MOTOR_PID_WRAP);
        /* 只有真正切换才重基准, 重复写同值不能吞掉当前目标*/
        if (g_pos_mode != old_mode) (void)mcan_rebase_from_sensor();
        return 0;
    }
    case MCAN_OD_PROFILE:
        if (sub) return MCAN_ABORT_SUB_NOT_EXIST;
        if (len != 1) return MCAN_ABORT_TYPE;
        if (in[0] > 1) return MCAN_ABORT_RANGE;
        MotorCAN_SetProfile(in[0]);
        return 0;
    case MCAN_OD_SOFT_MIN:
        if (sub) return MCAN_ABORT_SUB_NOT_EXIST;
        if (len != 4) return MCAN_ABORT_TYPE;
        if (MotorPID_SetSoftLimits(g_pid, g_pid->soft_enable,
                                   (float)get_i32(in) / 1000.0f,
                                   g_pid->soft_max) != 0)
            return MCAN_ABORT_RANGE;
        return 0;
    case MCAN_OD_SOFT_MAX:
        if (sub) return MCAN_ABORT_SUB_NOT_EXIST;
        if (len != 4) return MCAN_ABORT_TYPE;
        if (MotorPID_SetSoftLimits(g_pid, g_pid->soft_enable,
                                   g_pid->soft_min,
                                   (float)get_i32(in) / 1000.0f) != 0)
            return MCAN_ABORT_RANGE;
        return 0;
    case MCAN_OD_SOFT_EN:
        if (sub) return MCAN_ABORT_SUB_NOT_EXIST;
        if (len != 1) return MCAN_ABORT_TYPE;
        if (MotorPID_SetSoftLimits(g_pid, in[0] ? 1u : 0u,
                                   g_pid->soft_min, g_pid->soft_max) != 0)
            return MCAN_ABORT_RANGE;
        return 0;
    case MCAN_OD_MULTITURN_RESET:
        if (sub) return MCAN_ABORT_SUB_NOT_EXIST;
        if (len != 1) return MCAN_ABORT_TYPE;
        if (in[0] != 1u) return MCAN_ABORT_RANGE;
        /* 显式重建坐标: 先停机, 清掉基于旧坐标的预装载, 再以当前点为零*/
        mcan_emergency_stop();
        g_pending_valid = 0;
        MT6701_ResetTurns();
        (void)mcan_rebase_from_sensor();
        return 0;
    case MCAN_OD_CMD_MODE:
        if (sub) return MCAN_ABORT_SUB_NOT_EXIST;
        if (len != 1) return MCAN_ABORT_TYPE;
        if (in[0] > 1) return MCAN_ABORT_RANGE;
        g_cmd_mode = in[0];
        g_last_ctrl_rx = HAL_GetTick();   /* 切换后重新计时, 避免立即超时*/
        return 0;
    case MCAN_OD_GROUP_ID:
        if (sub) return MCAN_ABORT_SUB_NOT_EXIST;
        if (len != 1) return MCAN_ABORT_TYPE;
        g_group_id = in[0];
        g_pending_valid = 0;              /* 改组后清掉旧缓存 */
        return 0;
    case MCAN_OD_GROUP_SYNC_TO:
        if (sub) return MCAN_ABORT_SUB_NOT_EXIST;
        if (len != 2) return MCAN_ABORT_TYPE;
        g_group_sync_to = get_u16(in); return 0;
    case MCAN_OD_GROUP_REF_TO:
        if (sub) return MCAN_ABORT_SUB_NOT_EXIST;
        if (len != 2) return MCAN_ABORT_TYPE;
        g_group_ref_to = get_u16(in); return 0;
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
    case MCAN_OD_LINK_TIMEOUT:
        if (sub) return MCAN_ABORT_SUB_NOT_EXIST;
        if (len != 2) return MCAN_ABORT_TYPE;
        g_link_timeout = get_u16(in); return 0;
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
    case MCAN_OD_SYNC_CAP:
    case MCAN_OD_INIT_SESSION:
    case MCAN_OD_STATUS_WORD:
    case MCAN_OD_FAULT_CODE:
    case MCAN_OD_FAULT_REG:
        return MCAN_ABORT_READ_ONLY;
    default:
        return MCAN_ABORT_NOT_EXIST;
    }
}

/* ========================================================================= */
/*  帧处理                                                                   */
/* ========================================================================= */
static void handle_nmt(const CAN_Frame *f) {
    uint8_t cmd    = f->dlc > 0 ? f->data[0] : 0;
    uint8_t target = f->dlc > 1 ? f->data[1] : 0;

    if (target != 0 && target != g_info.node_id) return;

    switch (cmd) {
    case MCAN_NMT_INIT:
        init_begin(f);
        break;
    case MCAN_NMT_START:
        if (g_init_blocked) break;
        g_info.state = MCAN_STATE_OPERATIONAL;
        /* 故障锁存期间不得借 NMT START 重新使能/启动*/
        if (!g_group_fault && !g_local_latched) TMC2209_Enable(g_motor);
        break;
    case MCAN_NMT_STOP:
        init_cancel_pending();
        /* 停止后不得再发出旧的组 ACK/运动反馈, 避免主机误判仍在运行 */
        CAN_TxCancel((uint8_t)((1u << CAN_TXTAG_ACK) |
                               (1u << CAN_TXTAG_TPDO1) |
                               (1u << CAN_TXTAG_TPDO2)));
        g_info.state = MCAN_STATE_STOPPED;
        mcan_emergency_stop();
        TMC2209_Disable(g_motor);
        break;
    case MCAN_NMT_PREOP:
        init_cancel_pending();
        CAN_TxCancel((uint8_t)((1u << CAN_TXTAG_ACK) |
                               (1u << CAN_TXTAG_TPDO1) |
                               (1u << CAN_TXTAG_TPDO2)));
        g_info.state = MCAN_STATE_PREOP;
        mcan_emergency_stop();
        break;
    case MCAN_NMT_RESET_NODE:
    case MCAN_NMT_RESET_COMM:
        g_init_have = g_init_pending = g_init_blocked = g_init_reply_pending = 0u;
        g_init_session = g_init_requested = 0u;
        /* Reset: 旧事务/ACK 全部作废, 不随恢复后的邮件箱重发 */
        CAN_TxCancel((uint8_t)((1u << CAN_TXTAG_ACK) |
                               (1u << CAN_TXTAG_TPDO1) |
                               (1u << CAN_TXTAG_TPDO2) |
                               (1u << CAN_TXTAG_EMCY)));
        g_emcy_inflight = 0u;
        mcan_emergency_stop();
        TMC2209_Disable(g_motor);
        g_pending_valid = 0;
        g_group_fault   = 0;
        g_have_commit   = 0;
        g_direct_have = 0;
        g_last_commit_seq = 0;
        g_local_latched = 0;
        g_local_latched_code = 0;
        g_stall_since = 0;
        g_info.fault_reg = 0;
        g_info.fault_code = 0;
        g_info.state = MCAN_STATE_BOOTUP;
        g_hb_last = 0u;            /* 立即上报 BOOTUP 心跳, 便于主站确认 Reset */
        /* 只解除软件锁存; 闭环仍需后续显式 ENABLE + 健康反馈*/
        break;
    default:
        break;
    }
}

static void handle_sync(const CAN_Frame *f, uint32_t now) {
    if (f->dlc == 4u && f->data[3] == MCAN_SYNC_FEED &&
        (f->data[0] == 0u || f->data[0] == g_group_id)) {
        mark_time(&g_last_ctrl_rx, f->tick);
        return;
    }
    /* v1.3 SYNC: DLC=0, 仅同步 TPDO1*/
    if (f->dlc == 0u) {
        if (g_group_id == 0u) mark_time(&g_last_ctrl_rx, f->tick);
        if (g_info.state == MCAN_STATE_OPERATIONAL && g_tpdo1_mode == 1)
            (void)send_tpdo1();
        return;
    }

    /* v1.4 SYNC: DLC>=4, [group_id, seq(u16 LE), action] */
    if (f->dlc >= 4u) {
        uint8_t  group  = f->data[0];
        uint16_t seq    = get_u16(&f->data[1]);
        uint8_t  action = f->data[3];

        /* 组号/action 校验通过后才喂控制看门狗 */
        if (g_group_id == 0u || group != g_group_id) return;
        if (action != MCAN_SYNC_COMMIT && action != MCAN_SYNC_ABORT_PENDING &&
            action != MCAN_SYNC_GROUP_STOP) return;
        mark_time(&g_last_ctrl_rx, f->tick);

        /* 新的组动作取代尚未发出的旧应答 */
        CAN_TxCancel((uint8_t)(1u << CAN_TXTAG_ACK));

        switch (action) {
        case MCAN_SYNC_COMMIT:
            if (g_group_fault) {
                send_sync_ack(group, seq, MCAN_ACK_FAULT);
                return;
            }
            if (!(g_pending_auto ? compact_can_start() : MotorCAN_IsClosedLoopAllowed())) {
                send_sync_ack(group, seq, MCAN_ACK_FAULT);
                return;
            }
            /* COMMIT 应用前校验 pending 是否已过期 (队列积压也按真实年龄算) */
            if (g_pending_valid && g_group_sync_to > 0u &&
                (uint32_t)(now - g_pending_time) > (uint32_t)g_group_sync_to) {
                uint16_t exp_seq = g_pending_seq;
                g_pending_valid = 0;
                send_sync_ack(group, exp_seq, MCAN_ACK_REJECTED);
                if (seq == exp_seq) return;
            }
            /* 幂等: 同一 seq 已提交且驱动/PID 仍有效 → 只重发 COMMITTED;
               若 PID 已被停掉, 说明这是残留 commit, 不能伪造成功*/
            if (g_have_commit && seq == g_last_commit_seq) {
                if (committed_running()) {
                    send_sync_ack(group, seq, MCAN_ACK_COMMITTED);
                } else {
                    send_sync_ack(group, seq, MCAN_ACK_REJECTED);
                }
                return;
            }
            if (!g_pending_valid || g_pending_group != group || g_pending_seq != seq) {
                send_sync_ack(group, seq, MCAN_ACK_REJECTED);
                return;
            }
            if (g_pending_auto) {
                if (!compact_start(group, seq, g_pending_target_mdeg)) {
                    (void)send_sync_ack(group, seq, MCAN_ACK_REJECTED);
                    return;
                }
            } else if (g_cmd_mode == MCAN_CMDMODE_TRACKING)
                MotorPID_UpdateReference(g_pid, (float)g_pending_target_mdeg / 1000.0f);
            else
                MotorPID_SetTarget(g_pid, (float)g_pending_target_mdeg / 1000.0f);
            g_pid->vel_ff = 0.0f;       /* v1.4 第一版只同步位置*/
            g_stall_since = 0;          /* 新事务开始, 堵转计时从 0 开始*/

            g_pending_valid   = 0;
            g_commit_target_mdeg = g_pending_target_mdeg;
            g_commit_auto = g_pending_auto;
            g_last_commit_seq = seq;
            g_have_commit     = 1;
            g_diag_commit_count++;
            send_sync_ack(group, seq, MCAN_ACK_COMMITTED);
            break;

        case MCAN_SYNC_ABORT_PENDING:
            /* 只取消本事务: 旧 seq 的 ABORT 不得清掉更新的 pending */
            if (g_pending_valid && g_pending_group == group &&
                seq == g_pending_seq)
                g_pending_valid = 0;
            send_sync_ack(group, seq, MCAN_ACK_STOPPED);
            break;

        case MCAN_SYNC_GROUP_STOP:
            mcan_emergency_stop();
            g_pending_valid = 0;
            g_group_fault   = 1;        /* 锁存, 需 NMT Reset 清除*/
            /* 丢弃旧 STAGE/COMMIT 应答, 只让本次 STOP 的 ACK 发出 */
            CAN_TxCancel((uint8_t)(1u << CAN_TXTAG_ACK));
            send_sync_ack(group, seq, MCAN_ACK_STOPPED);
            break;

        default:
            send_sync_ack(group, seq, MCAN_ACK_REJECTED);
            break;
        }
    }
}

static void handle_rpdo1(const CAN_Frame *f) {
    uint8_t cmd   = f->dlc > 0 ? f->data[0] : 0;
    int32_t val   = f->dlc >= 5 ? get_i32(&f->data[1]) : 0;
    uint8_t flags = f->dlc >= 8 ? f->data[7] : 0;

    g_info.rx_cmd_count++;

    /* v1.4: STAGE_SYNC — 只预装载, 等 SYNC/COMMIT 再执行*/
    if ((flags & MCAN_FLAG_STAGE_SYNC) &&
        (cmd == MCAN_CMD_SET_ANGLE || cmd == MCAN_CMD_MOVE)) {
        int32_t  m   = val;
        uint16_t seq = f->dlc >= 7 ? get_u16(&f->data[5]) : 0;

        if (g_group_id == 0u) {                       /* 未分组 */
            send_sync_ack(0u, seq, MCAN_ACK_REJECTED);
            return;
        }
        if (g_group_fault) {                          /* 组故障锁存*/
            send_sync_ack(g_group_id, seq, MCAN_ACK_FAULT);
            return;
        }
        if (g_local_latched) {                        /* 组故障锁存*/
            send_sync_ack(g_group_id, seq, MCAN_ACK_FAULT);
            return;
        }
        if (g_info.state != MCAN_STATE_OPERATIONAL) { /* STOPPED/PREOP 不接收新运动 */
            send_sync_ack(g_group_id, seq, MCAN_ACK_REJECTED);
            return;
        }
        if (cmd == MCAN_CMD_MOVE && !compact_can_start()) {
            (void)send_sync_ack(g_group_id, seq, MCAN_ACK_REJECTED);
            return;
        }
        if (g_pos_mode == MCAN_POSMODE_WRAP) { m %= 360000; if (m < 0) m += 360000; }
        /* 已提交的重复预装载必须与原目标/模式一致, 停止后不能复活。 */
        if (g_have_commit && seq == g_last_commit_seq) {
            if (committed_running() &&
                m == g_commit_target_mdeg && g_commit_auto == (cmd == MCAN_CMD_MOVE)) {
                send_sync_ack(g_group_id, seq, MCAN_ACK_COMMITTED);
                return;
            }
            (void)send_sync_ack(g_group_id, seq, MCAN_ACK_REJECTED);
            return;
        }
        /* 超时的 pending 不再阻挡新组 seq; 否则旧组残留会让新 STAGE 被拒*/
        if (g_pending_valid && g_group_sync_to > 0u &&
            (HAL_GetTick() - g_pending_time) > (uint32_t)g_group_sync_to) {
            g_pending_valid = 0;
        }
        if (g_pending_valid && seq == g_pending_seq) {
            if (g_pos_mode == MCAN_POSMODE_WRAP) { m %= 360000; if (m < 0) m += 360000; }
            send_sync_ack(g_group_id, seq,
                          (m == g_pending_target_mdeg &&
                           g_pending_auto == (cmd == MCAN_CMD_MOVE))
                              ? MCAN_ACK_READY : MCAN_ACK_REJECTED);
            return;
        }
        /* 非回绕序号拒绝: STAGE 必须严格新于已提交或当前 pending 序号 */
        if (g_pending_valid && !seq_is_newer(seq, g_pending_seq)) {
            send_sync_ack(g_group_id, seq, MCAN_ACK_REJECTED);
            return;
        }
        if (g_have_commit && !seq_is_newer(seq, g_last_commit_seq)) {
            send_sync_ack(g_group_id, seq, MCAN_ACK_REJECTED);
            return;
        }
        if (g_pos_mode == MCAN_POSMODE_WRAP) { m %= 360000; if (m < 0) m += 360000; }

        g_pending_target_mdeg = m;
        g_pending_group       = g_group_id;
        g_pending_seq         = seq;
        g_pending_time        = f->tick;      /* 真实到达时刻, 不含队列等待 */
        g_pending_valid       = 1;
        g_pending_auto        = (uint8_t)(cmd == MCAN_CMD_MOVE);
        send_sync_ack(g_group_id, seq, MCAN_ACK_READY);
        return;
    }

    if (cmd == MCAN_CMD_MOVE) { handle_compact_move(f); return; }
    if (cmd == MCAN_CMD_SPEED) { handle_compact_speed(f); return; }
    if ((g_compact_active || g_pending_valid) &&
        cmd != MCAN_CMD_DISABLE && cmd != MCAN_CMD_NOP) return;

    /* 组故障/本地锁存: 只允许 NOP / DISABLE, 拒绝任何新的运动命令; 需 NMT Reset 清除*/
    if (g_group_fault && cmd != MCAN_CMD_DISABLE && cmd != MCAN_CMD_NOP)
        return;
    if (g_local_latched && cmd != MCAN_CMD_DISABLE && cmd != MCAN_CMD_NOP)
        return;

    switch (cmd) {
    case MCAN_CMD_SET_ANGLE: {
        int32_t m = val;
        /* STOPPED/PREOP/故障/驱动失能/反馈无效: 禁止借运动命令绕过启动*/
        if (!MotorCAN_IsClosedLoopAllowed()) break;
        if (g_pos_mode == MCAN_POSMODE_WRAP) {   /* 单圈: 保持原回绕*/
            m %= 360000;
            if (m < 0) m += 360000;
        }
        /* 连续: 原样使用 (可负 / 可 >360000)*/
        if (g_cmd_mode == MCAN_CMDMODE_TRACKING) {
            MotorPID_ClearFeedforward(g_pid);                     /* 无前馈定位*/
            MotorPID_UpdateReference(g_pid, (float)m / 1000.0f);  /* 不清状态*/
        } else {
            MotorPID_SetTarget(g_pid, (float)m / 1000.0f);        /* 新运动, 清前馈*/
        }
        g_stall_since = 0;                                        /* 新目标, 重置堵转计时*/
        break;
    }
    case MCAN_CMD_SET_VEL:
        if (val > MOTOR_HW_MAX_SPEED_MDEG_S || val < -MOTOR_HW_MAX_SPEED_MDEG_S) break;
        /* 开环: 不要求编码器有效, 但仍受 NMT/故障锁存/驱动使能门禁*/
        if (!MotorCAN_IsMotionAllowed() || !g_motor->enabled) break;
        MotorPID_Disable(g_pid);
        MotorStepper_SetVelocityDeg((float)val / 1000.0f);   /* 0.001 °/s */
        break;
    case MCAN_CMD_ENABLE: {
        float lock_deg;
        /* 显式使能入口: 仍不得绕过 NMT/故障/反馈有效性;
           用新鲜样本锁定当前位置, 不用可能滞后的 MotorPID.current*/
        if (!MotorCAN_IsMotionAllowed()) break;
        if (!MotorCAN_GetControlFeedback(&lock_deg)) break;
        TMC2209_Enable(g_motor);
        MotorPID_SetTarget(g_pid, lock_deg);
        g_stall_since = 0;
        break;
    }
    case MCAN_CMD_DISABLE:
        init_cancel_pending();
        mcan_emergency_stop();
        TMC2209_Disable(g_motor);
        /* 正常停止: 清组事务残留, 避免随后链路超时被误判为组运行丢失 */
        g_pending_valid = 0;
        break;
    case MCAN_CMD_NOP:
    default:
        break;
    }
}

static void handle_rpdo2(const CAN_Frame *f) {
    uint8_t cmd = f->dlc > 0 ? f->data[0] : 0;
    if (g_compact_active || g_pending_valid) return;

    if (g_group_fault) return;   /* 组故障锁存: 拒绝新运动/前馈*/
    if (g_local_latched) return; /* 组故障锁存*/

    if (cmd == MCAN_RPDO2_POS_FF) {
        int32_t m  = f->dlc >= 5 ? get_i32(&f->data[1]) : 0;
        int16_t ff = f->dlc >= 7 ? get_i16(&f->data[5]) : 0;
        /* 位置+前馈属于闭环; 不得自动使能驱动/绕过故障与反馈门禁*/
        if (!MotorCAN_IsClosedLoopAllowed()) return;
        if (g_pos_mode == MCAN_POSMODE_WRAP) { m %= 360000; if (m < 0) m += 360000; }
        if (g_cmd_mode == MCAN_CMDMODE_TRACKING) {
            MotorPID_UpdateReference(g_pid, (float)m / 1000.0f);
        } else {
            MotorPID_SetTarget(g_pid, (float)m / 1000.0f);   /* 新运动先清旧前馈*/
        }
        MotorPID_SetFeedforward(g_pid, (float)ff * MCAN_RPDO2_FF_SCALE); /* 0.1°/s */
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
        mcan_send(MCAN_COB(MCAN_FUNC_TSDO, g_info.node_id), resp, 8, CAN_TXPRIO_CRITICAL, CAN_TXTAG_SDO);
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
        mcan_send(MCAN_COB(MCAN_FUNC_TSDO, g_info.node_id), resp, 8, CAN_TXPRIO_CRITICAL, CAN_TXTAG_SDO);
    }
}

static void handle_frame(const CAN_Frame *f, uint32_t proc_now) {
    uint32_t id   = f->id;
    uint8_t  func = (uint8_t)((id >> 7) & 0x0Fu);
    uint8_t  node = (uint8_t)(id & 0x7Fu);

    if (id == MCAN_COB_NMT) {
        uint8_t target = (f->dlc > 1u) ? f->data[1] : 0u;
        if (f->dlc < 2u) return;
        if (f->data[0] == MCAN_NMT_INIT && f->dlc != 8u) return;
        if (target != 0u && target != g_info.node_id) return;
        g_last_rx_id = id;
        mark_time(&g_last_any_rx, f->tick);
        handle_nmt(f);
        return;
    }
    if (id == MCAN_COB_SYNC) {
        uint8_t accept = 0u;
        if (f->dlc == 0u) {
            accept = (uint8_t)(g_group_id == 0u);
        } else if (f->dlc == 4u && f->data[3] == MCAN_SYNC_FEED &&
                   (f->data[0] == 0u || f->data[0] == g_group_id)) {
            accept = 1u;
        } else if (f->dlc >= 4u && g_group_id != 0u &&
                   f->data[0] == g_group_id &&
                   (f->data[3] == MCAN_SYNC_COMMIT ||
                    f->data[3] == MCAN_SYNC_ABORT_PENDING ||
                    f->data[3] == MCAN_SYNC_GROUP_STOP)) {
            accept = 1u;
        }
        if (accept) {
            g_last_rx_id = id;
            mark_time(&g_last_any_rx, f->tick);
        }
        handle_sync(f, proc_now);
        return;
    }

    if (node != g_info.node_id) return;   /* 非本机*/

    switch (func) {
    case MCAN_FUNC_RPDO1: {
        uint8_t cmd = f->data[0];
        if (f->dlc != 8u) return;
        if (cmd > MCAN_CMD_SPEED) return;
        g_last_rx_id = id;
        mark_time(&g_last_any_rx, f->tick);
        mark_time(&g_last_ctrl_rx, f->tick);
        handle_rpdo1(f);
        break;
    }
    case MCAN_FUNC_RPDO2:
        if (f->dlc != 8u || f->data[0] != MCAN_RPDO2_POS_FF) return;
        g_last_rx_id = id;
        mark_time(&g_last_any_rx, f->tick);
        mark_time(&g_last_ctrl_rx, f->tick);
        handle_rpdo2(f);
        break;
    case MCAN_FUNC_RSDO: {
        uint8_t cmd = f->data[0];
        if (f->dlc != 8u) return;
        if (cmd != MCAN_SDO_READ && cmd != MCAN_SDO_WRITE_1 &&
            cmd != MCAN_SDO_WRITE_2 && cmd != MCAN_SDO_WRITE_3 &&
            cmd != MCAN_SDO_WRITE_4) return;
        g_last_rx_id = id;
        mark_time(&g_last_any_rx, f->tick);
        handle_sdo(f);
        break;
    }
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
    g_info.state   = MCAN_STATE_OPERATIONAL;   /* 默认可直接控制*/

    g_hb_period    = 1000;
    g_tpdo1_period = 10;
    g_tpdo2_period = 0;
    g_wd_period    = 200;
    g_link_timeout = 1000;
    g_tpdo1_mode   = 0;
    g_pos_mode     = MOTOR_CAN_POS_MODE;
    g_cmd_mode     = MCAN_CMDMODE_TRACKING;

    /* v1.4 组同步默认: 未分组, 预装载 100ms, 组参考 50ms*/
    g_group_id      = 0;
    g_group_sync_to = 100;
    g_group_ref_to  = 50;
    g_group_fault   = 0;
    g_local_latched = 0;
    g_local_latched_code = 0;
    g_busoff_last   = 0;
    g_pending_valid = 0;
    g_pending_auto = 0;
    g_direct_have = 0;
    g_compact_active = 0;
    g_compact_done = 0;
    g_have_commit   = 0;
    g_last_commit_seq = 0;
    g_init_have = g_init_pending = g_init_blocked = g_init_reply_pending = 0u;
    g_init_session = g_init_requested = 0u;
    g_init_sample_valid = 0u;

    g_hb_last = g_tpdo1_last = g_tpdo2_last = HAL_GetTick();
    g_last_ctrl_rx = HAL_GetTick();
    g_last_any_rx  = HAL_GetTick();
    g_stall_since  = 0;
    g_last_emcy    = 0;
    g_emcy_code_tx = 0;
    g_emcy_inflight = 0;
    g_hb_done_seen = CAN_TxDoneCount(CAN_TXTAG_HB);
    g_tpdo1_done_seen = CAN_TxDoneCount(CAN_TXTAG_TPDO1);
    g_tpdo2_done_seen = CAN_TxDoneCount(CAN_TXTAG_TPDO2);
    g_emcy_done_seen = CAN_TxDoneCount(CAN_TXTAG_EMCY);

    /* 应用默认 profile (细分 + 换算层 + PID 参数 + 位置模式)*/
    MotorCAN_SetProfile(MotorProfile_DefaultForNode(node_id));
}

void MotorCAN_SetProfile(uint8_t profile) {
    const MotorProfileCfg *cfg;
    TMC2209_Microstep ms;

    if (profile > 1u) return;

    /* 先安全停机, 避免带速切换细分/参数*/
    mcan_emergency_stop();
    g_pending_valid = 0;   /* 丢弃未提交的预装载*/

    g_profile = profile;
    cfg = MotorProfile_Get(profile);

    if (num_to_microstep(cfg->microstep, &ms))
        TMC2209_SetMicrostep(g_motor, ms);
    MotorStepper_SetStepsPerRev((uint32_t)(MOTOR_FULL_STEPS_PER_REV * (float)cfg->microstep));

    MotorProfile_LoadPID(g_pid, cfg);
    MotorPID_SetMode(g_pid, (g_pos_mode == MCAN_POSMODE_CONT)
                             ? MOTOR_PID_CONT : MOTOR_PID_WRAP);
    g_pid->vel_ff = 0.0f;
    (void)mcan_rebase_from_sensor();

    g_last_ctrl_rx = HAL_GetTick();
    g_last_any_rx  = g_last_ctrl_rx;
}

uint8_t MotorCAN_GetProfile(void) { return g_profile; }

uint8_t MotorCAN_GetGroupId(void) { return g_group_id; }

void MotorCAN_SetGroupId(uint8_t group_id) {
    g_group_id = group_id;
    g_pending_valid = 0;
    g_have_commit   = 0;
    g_last_commit_seq = 0;
    /* 注意: 不清 g_group_fault; 组故障锁存只能 NMT Reset / group reset 解除*/
}

uint8_t MotorCAN_GetGroupStatus(void) {
    return (uint8_t)((g_pending_valid ? 0x01u : 0u) | (g_group_fault ? 0x02u : 0u));
}

#ifdef MOTOR_CAN_TEST
void MotorCAN_TestSetCommitSeq(uint16_t seq, uint8_t have_commit) {
    g_last_commit_seq = seq;
    g_have_commit = have_commit ? 1u : 0u;
    g_pending_valid = 0u;
}
#endif

void MotorCAN_Task(void) {
    CAN_Frame f;
    uint32_t  now;

    /* 消费积压帧: 每帧用其 ISR 到达时间更新新鲜度; 处理时刻取当前 Tick,
       绝不能用“先取的 now”去减“处理时更新的 last”。 */
    while (CAN_Read(&f)) handle_frame(&f, HAL_GetTick());
    now = HAL_GetTick();
    CAN_TxWatchdog(now);

    /* TX 完成确认: 只有 TXOK 后才推进周期起点 */
    {
        uint32_t d;
        d = CAN_TxDoneCount(CAN_TXTAG_HB);
        if (d != g_hb_done_seen) { g_hb_done_seen = d; g_hb_last = now; }
        d = CAN_TxDoneCount(CAN_TXTAG_TPDO1);
        if (d != g_tpdo1_done_seen) { g_tpdo1_done_seen = d; g_tpdo1_last = now; }
        d = CAN_TxDoneCount(CAN_TXTAG_TPDO2);
        if (d != g_tpdo2_done_seen) { g_tpdo2_done_seen = d; g_tpdo2_last = now; }
        d = CAN_TxDoneCount(CAN_TXTAG_EMCY);
        if (d != g_emcy_done_seen) {
            g_emcy_done_seen = d;
            g_emcy_inflight  = 0u;
            g_last_emcy      = g_emcy_code_tx;
        }
    }

    /* ── 定时上报: 同标签最多一个排队/在途帧 ── */
    if (g_hb_period && (now - g_hb_last) >= g_hb_period &&
        !CAN_TxPending(CAN_TXTAG_HB)) {
        (void)send_heartbeat();
    }
    if (g_info.state == MCAN_STATE_OPERATIONAL && g_tpdo1_mode == 0 &&
        g_tpdo1_period && (now - g_tpdo1_last) >= g_tpdo1_period &&
        !CAN_TxPending(CAN_TXTAG_TPDO1)) {
        (void)send_tpdo1();
    }
    if (g_info.state == MCAN_STATE_OPERATIONAL && g_tpdo2_period &&
        (now - g_tpdo2_last) >= g_tpdo2_period &&
        !CAN_TxPending(CAN_TXTAG_TPDO2)) {
        (void)send_tpdo2();
    }

    /* ── v1.4 预装载超时: 未等到 COMMIT 则丢弃并回 REJECTED ──*/
    if (g_pending_valid && g_group_sync_to > 0u &&
        (now - g_pending_time) > (uint32_t)g_group_sync_to) {
        uint8_t  grp = g_pending_group;
        uint16_t seq = g_pending_seq;
        g_pending_valid = 0;
        send_sync_ack(grp, seq, MCAN_ACK_REJECTED);
    }

    /* ── CAN 总线错误 / 分级看门狗 ──
       1) link: 任意主机帧超时 (在线判定/上报)
       2) ctrl: 控制帧 (RPDO/SYNC) 超时, 仅 TRACKING 模式生效
       未分组 PTP: 链路超时只上报;
       已分组 PTP/TRACKING: 链路/bus-off 超时安全停机并锁存组故障
       (STOP 可能因断线未送达, 从机必须能本地停, 需 NMT Reset 清锁存)*/
    {
        uint32_t ctrl_to_ms = g_wd_period;
        uint8_t  busoff;
        uint8_t  link_to;
        uint8_t  ctrl_to;
        uint8_t  online;
        uint8_t  group_moving;
        uint8_t  group_loss;

        /* 已分组且 TRACKING: 组参考超时优先 (默认 50ms), 0 则回退 0x2303*/
        if (g_group_id != 0u && g_cmd_mode == MCAN_CMDMODE_TRACKING &&
            g_group_ref_to > 0u)
            ctrl_to_ms = g_group_ref_to;

        busoff  = CAN_GetStats()->bus_off;
        if (busoff && !g_busoff_last) {
            /* Bus-Off: 旧的运动 ACK/反馈/EMCY 已过期, 恢复后不得重发误导主机 */
            CAN_TxAbortAll();
            g_emcy_inflight = 0u;
        }
        g_busoff_last = busoff;
        /*
         * 组模式下 link 只认可控制帧 (RPDO/SYNC, 含主站 NOP);
         * SDO/诊断读只更新 g_last_any_rx, 不能喂组 link 看门狗,
         * 否则会掩盖真正的控制帧中断.
         */
        {
            uint32_t link_ref = (g_group_id != 0u) ? g_last_ctrl_rx : g_last_any_rx;
            link_to = (g_link_timeout > 0) &&
                      ((now - link_ref) > (uint32_t)g_link_timeout);
        }
        if (g_compact_active) ctrl_to_ms = g_wd_period;
        ctrl_to = (g_compact_active || g_cmd_mode == MCAN_CMDMODE_TRACKING) &&
                  (ctrl_to_ms > 0u) &&
                  (g_info.state == MCAN_STATE_OPERATIONAL) &&
                  ((now - g_last_ctrl_rx) > ctrl_to_ms);
        online  = (uint8_t)(!(busoff || link_to || ctrl_to));
        /* 仅组运动进行中才把链路/参考超时升级为组故障:
           已 COMMIT 且 PID 正在 MOVING/APPROACHING/SETTLING;
           空闲/已 HOLDING 时不锁存, 避免主机空闲停发 NOP 造成误锁*/
        group_moving = (uint8_t)((g_group_id != 0u) &&
                        (g_have_commit || g_pending_valid) &&
                        (g_pid->state == MOTOR_PID_MOVING ||
                         g_pid->state == MOTOR_PID_APPROACHING ||
                         g_pid->state == MOTOR_PID_SETTLING));
        group_loss = (uint8_t)(group_moving && (busoff || link_to || ctrl_to));
        uint8_t compact_to = (uint8_t)(g_compact_active && g_wd_period &&
                                      (now - g_last_ctrl_rx) > g_wd_period);
        uint8_t fatal   = (uint8_t)(busoff || group_loss || compact_to ||
                          ((!g_compact_active && g_cmd_mode == MCAN_CMDMODE_TRACKING) &&
                           (link_to || ctrl_to)));

        /* 按协议模式执行安全动作: 不依赖 g_info.online 的跳变沿.
           未分组 PTP: fatal 不包含 link/ctrl 超时, 只报告 */
        if (fatal && g_info.state == MCAN_STATE_OPERATIONAL) {
            mcan_emergency_stop();
            if (group_loss) g_group_fault = 1u;  /* 锁存, NMT Reset 清*/
        }
        if ((busoff || link_to) && g_info.online) {
            g_diag_link_faults++;
            g_diag_last_link_ms  = now;
            g_diag_last_link_age = now - g_last_any_rx;
        }
        if (busoff)                  MotorCAN_RaiseFault(MCAN_FAULT_CAN_BUSOFF, MCAN_FR_CAN);
        else if (link_to || ctrl_to || compact_to) MotorCAN_RaiseFault(MCAN_FAULT_CAN_TIMEOUT, MCAN_FR_CAN);
        else                         MotorCAN_ClearFault(MCAN_FR_CAN);

        g_info.online = online;
    }

    /* v1.5 完成事件带执行序号, 不再靠上层猜测哪次目标已经到位 */
    if (g_compact_active && !g_compact_done &&
        g_pid->enabled && g_pid->state == MOTOR_PID_HOLDING &&
        !CAN_TxPending(CAN_TXTAG_ACK)) {
        if (send_sync_ack(g_compact_group, g_compact_seq, MCAN_ACK_DONE))
            g_compact_done = 1u;
    }

    /* ── 堵转/失步检测: PID 使能 + 误差大 + 近静止, 持续 1.5s ──*/
    {
            float aerr = MotorPID_GetError(g_pid);
            float vexp = g_pid->vel_ref;
            if (aerr < 0.0f) aerr = -aerr;
            if (vexp < 0.0f) vexp = -vexp;
            /* 必须存在明确的期望运动, 且实际速度明显低于期望, 才判堵转*/
            if (g_pid->enabled && aerr > 30.0f && vexp > 10.0f &&
                g_pid->filtered_vel <  (0.15f * vexp) &&
                g_pid->filtered_vel > (-0.15f * vexp)) {
                if (g_stall_since == 0) {
                    g_stall_since = now;
                } else if ((now - g_stall_since) > 1500u) {
                    MotorCAN_RaiseFault(MCAN_FAULT_POS_ERR, MCAN_FR_POS_ERR);
                    MotorPID_Disable(g_pid);
                    MotorStepper_Stop();
                    if (g_group_id != 0u) g_group_fault = 1u;
                    g_stall_since = 0;
                }
            } else if (g_stall_since) {
                g_stall_since = 0;
                if (!g_local_latched) MotorCAN_ClearFault(MCAN_FR_POS_ERR);
            }
    }

    /* 在本轮故障评估之后处理INIT，故障不能被初始化掩盖。 */
    init_task(now);

    /* EMCY 若被中止/丢弃, 不再假装在途, 下轮可重发 */
    if (g_emcy_inflight && !CAN_TxPending(CAN_TXTAG_EMCY))
        g_emcy_inflight = 0u;

    /* ── 故障变化 → EMCY ──*/
    if (g_info.fault_code != g_last_emcy &&
        !g_emcy_inflight && !CAN_TxPending(CAN_TXTAG_EMCY)) {
        g_emcy_code_tx = g_info.fault_code;
        if (send_emcy_now(g_emcy_code_tx)) g_emcy_inflight = 1u;
    }

    /* 排空软件发送队列 */
    CAN_TxTask();
}

uint8_t MotorCAN_GetNodeId(void) { return g_info.node_id; }
uint8_t MotorCAN_GetState(void)  { return g_info.state; }
const MotorCAN_Info *MotorCAN_GetInfo(void) { return &g_info; }

void MotorCAN_SetNodeId(uint8_t node_id) {
    if (node_id < 1 || node_id > 127) return;
    if (node_id != g_info.node_id && MOTOR_APP_PROFILE > 1u)
        MotorCAN_SetProfile(MotorProfile_DefaultForNode(node_id));
    g_info.node_id = node_id;
    CAN_SetNodeFilter(node_id);
}
