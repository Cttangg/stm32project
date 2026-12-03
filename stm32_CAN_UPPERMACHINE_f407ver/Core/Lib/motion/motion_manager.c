/**
 ******************************************************************************
 * @file    motion_manager.c
 * @brief   XYZ 统一运动接口实现
 *
 * 关键事实分离:
 *   1) Submit 受理        -> PREPARING
 *   2) 自动配置/使能确认   -> PREPARING
 *   3) 目标软件入队        -> 仍是 PREPARING/RUNNING, 不算开始
 *   4) 目标真正进入邮箱    -> started_mask (tx_pump 记账)
 *   5) 收到提交后的新反馈  -> 稳定窗口计时
 *   6) 全部所选轴稳定      -> DONE
 ******************************************************************************
 */
#include "motion_manager.h"
#include "motor_profile.h"
#include "motion_params.h"
#include <string.h>
#include <math.h>

/* ========================================================================= */
/*  内部类型                                                                  */
/* ========================================================================= */
typedef struct {
    uint8_t  step;        /* 0=空闲，1=测速限幅，2=最大速度，3=最大加速度 */
    uint8_t  retry;
    uint8_t  inflight;
    uint8_t  done;
    uint8_t  failed;
    uint32_t gen;
    uint32_t pending_gen;
    uint32_t params_revision;
    uint32_t next_ms;
} MotionCfg;

typedef struct {
    uint8_t     accepted;
    uint32_t    id;
    uint8_t     axis_mask;
    MotionState state;
    MotionRequest req;

    uint32_t    start_ms;
    uint32_t    deadline_ms;
    uint32_t    config_deadline_ms;
    uint32_t    enable_deadline_ms;

    uint8_t     submitted;
    uint8_t     yz_submitted;
    uint8_t     started_mask;
    uint8_t     inpos_mask;
    uint16_t    x_seq;
    uint8_t     x_running;
    uint32_t    x_commit_ms;

    uint8_t     enable_req[MOTION_NODE_COUNT];
    uint8_t     enable_ok[MOTION_NODE_COUNT];
    uint32_t    enable_req_gen[MOTION_NODE_COUNT];
    uint32_t    enable_rpdo_base[MOTION_NODE_COUNT];
    uint32_t    enable_enable_base[MOTION_NODE_COUNT];
    uint32_t    enable_fb_base[MOTION_NODE_COUNT];
    uint8_t     enable_submit_valid[MOTION_NODE_COUNT];
    uint32_t    enable_submit_ms[MOTION_NODE_COUNT];

    uint32_t    target_rpdo_base[MOTION_NODE_COUNT];
    uint32_t    target_req_gen[MOTION_NODE_COUNT];
    uint32_t    target_submit_ms[MOTION_NODE_COUNT];

    int32_t     target_mdeg[MOTION_NODE_COUNT];

    uint32_t    seen_fb_count[MOTION_NODE_COUNT];
    uint32_t    seen_fb_tick[MOTION_NODE_COUNT];
    uint8_t     stable_valid[MOTION_NODE_COUNT];
    uint32_t    stable_start_ms[MOTION_NODE_COUNT];
    uint16_t    stable_samples[MOTION_NODE_COUNT];
    uint8_t     node_stable[MOTION_NODE_COUNT];

    uint8_t     fault;
    uint8_t     fault_axis;
    uint8_t     fault_node;
    uint16_t    fault_detail;
    uint32_t    busoff_base;
} MotionReq;

/* ========================================================================= */
/*  静态状态                                                                  */
/* ========================================================================= */
static CanMaster *s_m;
static CanGroup  *s_g;
static uint8_t    s_inited;

static MotionReq  s_r;
static MotionCfg  s_cfg[MOTION_NODE_COUNT];
static MotionAngularParams s_limits[3];
static const MotionAngularParams *axis_limits(uint8_t axis)
{
    return &s_limits[axis==MOTION_AXIS_X?0u:(axis==MOTION_AXIS_Y?1u:2u)];
}

static int32_t    s_origin_mdeg[MOTION_NODE_COUNT];
static uint8_t    s_origin_ok[MOTION_NODE_COUNT];
static uint8_t    s_zero_ok[MOTION_NODE_COUNT];
static uint32_t   s_zero_epoch[MOTION_NODE_COUNT];

static uint32_t   s_epoch[MOTION_NODE_COUNT];
static uint8_t    s_epoch_valid[MOTION_NODE_COUNT];

static uint32_t   s_next_id;

/* 默认 X 组成员 */
static const uint8_t s_x_members[2] = { MOTION_NODE_X1, MOTION_NODE_X2 };

/* ========================================================================= */
/*  小工具                                                                    */
/* ========================================================================= */
static uint8_t node_bit(uint8_t node_idx)
{
    return (uint8_t)(1u << node_idx);
}

static uint8_t axis_node_mask(uint8_t axis_mask)
{
    uint8_t mask = 0u;
    if (axis_mask & MOTION_AXIS_X) mask |= 0x03u;
    if (axis_mask & MOTION_AXIS_Y) mask |= 0x04u;
    if (axis_mask & MOTION_AXIS_Z) mask |= 0x08u;
    return mask;
}

static uint8_t axis_of_node_index(uint8_t idx)
{
    if (idx <= 1u) return MOTION_AXIS_X;
    if (idx == 2u) return MOTION_AXIS_Y;
    if (idx == 3u) return MOTION_AXIS_Z;
    return 0u;
}

static uint8_t node_index_of_id(uint8_t node_id)
{
    if (node_id < 1u || node_id > MOTION_NODE_COUNT) return 0xFFu;
    return (uint8_t)(node_id - 1u);
}

static CanNode *node_by_index(uint8_t idx)
{
    static const uint8_t ids[MOTION_NODE_COUNT] = {
        MOTION_NODE_X1, MOTION_NODE_X2, MOTION_NODE_Y, MOTION_NODE_Z
    };
    if (!s_m || idx >= MOTION_NODE_COUNT) return 0;
    return CanMaster_Find(s_m, ids[idx]);
}

static uint8_t request_active(void)
{
    return (uint8_t)(s_r.state == MOTION_STATE_PREPARING ||
                     s_r.state == MOTION_STATE_RUNNING ||
                     s_r.state == MOTION_STATE_SETTLING);
}

static uint8_t selected_node_mask(void)
{
    return axis_node_mask(s_r.axis_mask);
}

static double mdeg_per_mm(uint8_t axis)
{
    return (double)MOTOR_MDEG_PER_REV / AxisMechanics_PitchMmPerRev(axis);
}

static double axis_sign(uint8_t axis)
{
    if (axis == MOTION_AXIS_X) return XYZ_SIGN_X;
    if (axis == MOTION_AXIS_Y) return XYZ_SIGN_Y;
    return XYZ_SIGN_Z;
}

static double axis_min_mm(uint8_t axis)
{
    if (axis == MOTION_AXIS_X) return XYZ_X_MIN_MM;
    if (axis == MOTION_AXIS_Y) return XYZ_Y_MIN_MM;
    return XYZ_Z_MIN_MM;
}

static double axis_max_mm(uint8_t axis)
{
    if (axis == MOTION_AXIS_X) return XYZ_X_MAX_MM;
    if (axis == MOTION_AXIS_Y) return XYZ_Y_MAX_MM;
    return XYZ_Z_MAX_MM;
}

/* 反馈超时: 节点配置了周期就用周期, 否则只要求时间戳有效且未标 stale */
static uint8_t node_fresh(const CanNode *n, uint32_t now)
{
    uint32_t to;
    int32_t age;
    if (!n || !n->have_pos || !n->last_fb_valid || n->fb_stale) return 0u;
    to = n->cfg.fb_timeout_ms ? n->cfg.fb_timeout_ms
                              : (uint16_t)(n->cfg.fb_period_ms * 10u);
    if (!n->cfg.fb_period_ms || !to) return 1u;

    /* wrap-safe: 未来 1ms 样本 age<0 不能当成无符号巨大超龄 */
    age = (int32_t)(now - n->last_fb_ms);
    if (age < 0) age = 0;
    return (uint8_t)((uint32_t)age <= to);
}

static uint8_t node_fault_free(const CanNode *n)
{
    if (!n) return 0u;
    if (n->fault_code != 0u && n->fault_code != MOTOR_FAULT_CAN_TIMEOUT) return 0u;
    if (n->fault_reg & (uint16_t)~MOTOR_FR_CAN) return 0u;
    /*
     * Any FAULT bit blocks normal acceptance, including 0x4002. Recovery must
     * be proven by the slave clearing FAULT in a new TPDO after idle NOP
     * keepalive; a recent master mailbox submission is not proof. This avoids
     * turning an old fault snapshot into motion-healthy state.
     */
    if (n->status_word & MOTOR_ST_FAULT) return 0u;
    if (n->status_word & MOTOR_ST_BUSOFF) return 0u;
    if (n->status_word & MOTOR_ST_GROUP_FAULT) return 0u;
    return 1u;
}

static uint8_t node_online(const CanNode *n)
{
    return (uint8_t)(n && n->nmt_state == CAN_NODE_OP && n->state == CAN_NODE_OP);
}

/* 产生运动目标前的完整节点检查 (enabled 不在初始检查中, 因为 Y/Z 需要先使能) */
static uint8_t node_ready_common(const CanNode *n, uint32_t now)
{
    if (!node_online(n)) return 0u;
    if (!node_fresh(n, now)) return 0u;
    /* 直线 mm 定位只支持已确认的连续模式; 不实现 WRAP 分段规划. */
    if (!n->mode_probed || n->pos_mode != CAN_POS_CONT) return 0u;
    if (!(n->status_word & MOTOR_ST_ENC_OK)) return 0u;
    if (!node_fault_free(n)) return 0u;
    if (n->mode_pending) return 0u;
    if (n->sdo_inflight) return 0u;
    return 1u;
}

/* 手动运动仍有未完成意图/排队目标: 不允许被自动请求或置零静默接管. */
static uint8_t node_manual_pending(const CanNode *n)
{
    if (!n) return 1u;
    if (n->ctrl_pending || n->ctrl_repeat || n->pending_target || n->stop_pending)
        return 1u;
    if (n->ctrl_active && !n->have_sent) return 1u;
    if (n->ctrl_active && n->last_cmd == MOTOR_CMD_SET_VEL) return 1u;
    return 0u;
}

/* 运行健康: 不检查 sdo_inflight/mode_pending, 只读 SDO 不得中断稳定判断. */
static uint8_t node_runtime_healthy(const CanNode *n, uint32_t now,
                                    uint8_t require_closed_loop)
{
    if (!node_online(n)) return 0u;
    if (!node_fresh(n, now)) return 0u;
    if (!(n->status_word & MOTOR_ST_ENC_OK)) return 0u;
    if (!node_fault_free(n)) return 0u;
    if (require_closed_loop) {
        if (!(n->status_word & MOTOR_ST_ENABLED)) return 0u;
        if (!(n->status_word & MOTOR_ST_PID_ACTIVE)) return 0u;
    }
    return 1u;
}

static uint8_t node_zero_epoch_ok(uint8_t idx)
{
    CanNode *n = node_by_index(idx);
    return (uint8_t)(n && s_zero_ok[idx] && s_zero_epoch[idx] == n->position_epoch);
}

static uint8_t axis_zero_ok(uint8_t axis)
{
    if (axis == MOTION_AXIS_X)
        return (uint8_t)(node_zero_epoch_ok(0u) && node_zero_epoch_ok(1u));
    if (axis == MOTION_AXIS_Y) return node_zero_epoch_ok(2u);
    if (axis == MOTION_AXIS_Z) return node_zero_epoch_ok(3u);
    return 0u;
}

static void origins_capture(uint32_t now)
{
    uint8_t i;
    for (i = 0; i < MOTION_NODE_COUNT; i++) {
        CanNode *n = node_by_index(i);
        if (!n || !node_fresh(n, now) || n->state == CAN_NODE_BOOTUP) continue;
        if (!s_origin_ok[i]) {
            s_origin_mdeg[i] = n->pos_cont_mdeg;
            s_origin_ok[i] = 1u;
        }
    }
}

static uint8_t axis_len_mm(uint8_t axis, double *out)
{
    uint8_t idx;
    CanNode *n;
    double d;

    if (!out) return 0u;
    idx = (axis == MOTION_AXIS_X) ? 0u :
          (axis == MOTION_AXIS_Y) ? 2u : 3u;
    n = node_by_index(idx);
    if (!n || !n->have_pos || !s_origin_ok[idx]) return 0u;
    d = (double)n->pos_cont_mdeg - (double)s_origin_mdeg[idx];
    *out = d / mdeg_per_mm(axis) * axis_sign(axis);
    return 1u;
}

/* mm -> 单节点 mdeg; 失败说明零点/范围/溢出 */
static uint8_t axis_compute_target(uint8_t axis, double mm, int32_t *targets, uint8_t clearance)
{
    uint8_t first, count, k;
    double per_mm = mdeg_per_mm(axis);
    double sign = axis_sign(axis);

    if (!targets) return 0u;
    if (!isfinite(mm)) return 0u;
    if (mm < (clearance && axis==MOTION_AXIS_Y ? XYZ_Y_CLEARANCE_MM:axis_min_mm(axis)) || mm > axis_max_mm(axis)) return 0u;

    if (axis == MOTION_AXIS_X) { first = 0u; count = 2u; }
    else if (axis == MOTION_AXIS_Y) { first = 2u; count = 1u; }
    else { first = 3u; count = 1u; }

    for (k = 0; k < count; k++) {
        uint8_t idx = (uint8_t)(first + k);
        double t;
        if (!s_origin_ok[idx]) return 0u;
        t = (double)s_origin_mdeg[idx] + sign * mm * per_mm;
        if (!isfinite(t) || t > (double)INT32_MAX || t < (double)INT32_MIN) return 0u;
        targets[idx] = (int32_t)((t >= 0.0) ? (t + 0.5) : (t - 0.5));
    }
    return 1u;
}

/* ========================================================================= */
/*  NMT 有界重试辅助 (CanMaster 已逐节点实现)                                 */
/* ========================================================================= */
static uint32_t busoff_count_now(void)
{
    return s_m ? s_m->busoff_count : 0u;
}

/* ========================================================================= */
/*  自动配置                                                                  */
/* ========================================================================= */
static void cfg_invalidate(uint8_t idx, uint32_t now)
{
    if (idx >= MOTION_NODE_COUNT) return;
    s_cfg[idx].gen++;
    if (s_cfg[idx].gen == 0u) s_cfg[idx].gen = 1u;
    s_cfg[idx].step = 0u;
    s_cfg[idx].retry = 0u;
    s_cfg[idx].inflight = 0u;
    s_cfg[idx].done = 0u;
    s_cfg[idx].failed = 0u;
    s_cfg[idx].next_ms = now;
}

static void cfg_fail(uint8_t idx, uint32_t now)
{
    MotionCfg *c = &s_cfg[idx];
    c->inflight = 0u;
    c->step = 0u;
    c->retry++;
    if (c->retry >= XYZ_CFG_MAX_RETRIES) {
        c->failed = 1u;
        c->next_ms = now;
    } else {
        c->next_ms = now + XYZ_CFG_RETRY_DELAY_MS;
    }
}

static int cfg_send(uint8_t idx);
static void cfg_done_cb(void *ctx,uint8_t node,uint16_t index,uint8_t sub,
                        CanSdoResult res,const uint8_t *data,uint8_t len)
{
    static const uint16_t objects[]={MOTOR_OD_VEL_MEAS_CLAMP,MOTOR_OD_MAX_SPEED,MOTOR_OD_MAX_ACCEL};
    uint8_t idx=node_index_of_id(node);
    MotionCfg *c;CanNode *n;
    (void)data;(void)len;
    if(idx>=MOTION_NODE_COUNT)return;
    c=&s_cfg[idx];n=node_by_index(idx);
    if(!n || !c->inflight || (uint32_t)(uintptr_t)ctx!=c->gen ||
       c->pending_gen!=c->gen || c->step<1u || c->step>3u || sub || index!=objects[c->step-1u])return;
    c->inflight=0u;
    if(res!=CAN_SDO_OK){cfg_fail(idx,CanPort_TickMs());return;}
    if(c->step==3u){
        c->step=0u;c->done=1u;c->failed=c->retry=0u;c->params_revision=n->motion_params_revision;
    }else{c->step++;(void)cfg_send(idx);}
}
static int cfg_send(uint8_t idx)
{
    MotionCfg *c=&s_cfg[idx];CanNode *n=node_by_index(idx);
    const MotionAngularParams *limits=axis_limits(axis_of_node_index(idx));
    uint16_t index;float v;
    if(c->step==1u){index=MOTOR_OD_VEL_MEAS_CLAMP;v=XYZ_CFG_VEL_MEAS_CLAMP;}
    else if(c->step==2u){index=MOTOR_OD_MAX_SPEED;v=limits->max_speed_dps;}
    else if(c->step==3u){index=MOTOR_OD_MAX_ACCEL;v=limits->max_accel_dps2;}
    else return -1;
    c->inflight=1u;
    if(!n || CanMaster_SdoWrite(s_m,n->cfg.id,index,0u,&v,4u,cfg_done_cb,(void *)(uintptr_t)c->gen)!=0){
        cfg_fail(idx,CanPort_TickMs());return -1;
    }
    return 0;
}

static void cfg_start(uint8_t idx, uint32_t now)
{
    MotionCfg *c;
    CanNode *n;

    if (idx >= MOTION_NODE_COUNT) return;
    c = &s_cfg[idx];
    if (c->done || c->failed || c->inflight || c->step != 0u) return;
    if ((int32_t)(now - c->next_ms) < 0) return;

    n = node_by_index(idx);
    if (!n || !CanMaster_ConfigReady(n) || !node_online(n) || !n->have_pos) return;
    if (n->sdo_inflight) return;
    /* 不在运行中改速度/参数: 有目标/速度运动/待停止意图时拒绝 */
    if (node_manual_pending(n)) return;
    if(n->ctrl_active && (n->status_word&MOTOR_ST_PID_ACTIVE) &&
       ((n->status_word>>MOTOR_ST_STATE_SHIFT)&MOTOR_ST_STATE_MASK)!=4u)return;
    if (n->vel_dps > XYZ_ZERO_VEL_DPS || n->vel_dps < -XYZ_ZERO_VEL_DPS) return;
    /* 最近提交过目标: 等一个静默期, 不假设刚发完 SET_ANGLE 就已静止. */
    if (n->last_setangle_submit_valid &&
        (int32_t)(now - n->last_setangle_submit_ms) < (int32_t)XYZ_CFG_QUIET_MS)
        return;
    if (CanMaster_IsGroupOwned(s_m, n->cfg.id)) return;
    if (CanMaster_IsGroupActive(s_m)) return;

    c->gen++;
    if (c->gen == 0u) c->gen = 1u;
    c->pending_gen = c->gen;
    c->step = 1u;
    c->inflight = 1u;

    (void)cfg_send(idx);
}

/* 活动请求准备阶段: 只配置参与节点 */
static uint8_t cfg_wait_selected(uint32_t now)
{
    uint8_t i;
    uint8_t pmask = selected_node_mask();
    uint8_t all_done = 1u;

    for (i = 0; i < MOTION_NODE_COUNT; i++) {
        CanNode *n;
        if (!(pmask & node_bit(i))) continue;
        if (s_cfg[i].done) continue;
        if (s_cfg[i].failed) return 0u;
        all_done = 0u;
        n = node_by_index(i);
        if (!n || !node_online(n) || !n->have_pos) return 0u;
        cfg_start(i, now);
    }
    return all_done;
}

static void cfg_idle_task(uint32_t now)
{
    uint8_t i;
    /* FAULT/CANCELLED 期间不自动写参数; 等 ClearFault 或新请求显式恢复. */
    if (s_r.state != MOTION_STATE_IDLE && s_r.state != MOTION_STATE_DONE)
        return;
    for (i = 0; i < MOTION_NODE_COUNT; i++) {
        if (s_cfg[i].done || s_cfg[i].failed) continue;
        cfg_start(i, now);
    }
}

/* ========================================================================= */
/*  故障 / 停止                                                               */
/* ========================================================================= */
static void stop_axis_outputs(uint8_t axis_mask, uint8_t fault_mode)
{
    uint32_t now = CanPort_TickMs();

    if (!s_m) return;

    if (axis_mask & MOTION_AXIS_X) {
        if (s_g && s_g->count == 2u &&
            (s_g->state == CAN_GROUP_PREPARING ||
             s_g->state == CAN_GROUP_COMMITTING ||
             s_g->state == CAN_GROUP_ARMED ||
             s_g->state == CAN_GROUP_RUNNING) &&
            (!s_r.x_seq || s_g->seq == s_r.x_seq)) {
            CanGroupStopReason reason = fault_mode
                ? CAN_GROUP_STOP_NODE_FAULT : CAN_GROUP_STOP_USER;
            CanGroup_Stop(s_g, reason, now);
        } else {
            (void)CanMaster_StopEx(s_m, MOTION_NODE_X1, 1u);
            (void)CanMaster_StopEx(s_m, MOTION_NODE_X2, 1u);
        }
    }
    if (axis_mask & MOTION_AXIS_Y) (void)CanMaster_StopEx(s_m, MOTION_NODE_Y, 1u);
    if (axis_mask & MOTION_AXIS_Z) (void)CanMaster_StopEx(s_m, MOTION_NODE_Z, 1u);
}

static void request_fail(uint8_t fault, uint8_t axis, uint8_t node, uint16_t detail)
{
    if (!request_active()) return;
    s_r.fault = fault;
    s_r.fault_axis = axis;
    s_r.fault_node = node;
    s_r.fault_detail = detail;
    s_r.inpos_mask = 0u;
    s_r.state = MOTION_STATE_FAULT;
    stop_axis_outputs(s_r.axis_mask, 1u);
}

static void request_cancel(void)
{
    if (!request_active()) return;
    s_r.state = MOTION_STATE_CANCELLED;
    s_r.fault = MOTION_FAULT_CANCELLED;
    s_r.fault_axis = 0u;
    s_r.fault_node = 0u;
    s_r.fault_detail = 0u;
    s_r.inpos_mask = 0u;
    stop_axis_outputs(s_r.axis_mask, 0u);
}

/* ========================================================================= */
/*  准备 / 提交                                                               */
/* ========================================================================= */
static uint8_t x_group_shape_ok(void)
{
    if (!s_g) return 0u;
    if (s_g->count != 2u) return 0u;
    if (s_g->members[0] != MOTION_NODE_X1 || s_g->members[1] != MOTION_NODE_X2) return 0u;
    if (s_g->reset_pending || s_g->fault_latched) return 0u;
    if (s_g->state == CAN_GROUP_FAULT) return 0u;
    if (s_g->state == CAN_GROUP_PREPARING || s_g->state == CAN_GROUP_COMMITTING ||
        s_g->state == CAN_GROUP_ARMED || s_g->state == CAN_GROUP_RUNNING) return 0u;
    return 1u;
}

static uint8_t x_group_ready(void)
{
    uint8_t i;
    if (!x_group_shape_ok()) return 0u;
    if (s_g->unsupported_mask != 0u) return 0u;
    if (s_g->cfg_mask != 0x03u) return 0u;
    for (i = 0; i < 2u; i++) {
        CanNode *n = node_by_index(i);
        if (!n) return 0u;
        if (n->proto_ver < MOTOR_PROTO_V14) return 0u;
        if (!(n->status_word & MOTOR_ST_ENC_OK)) return 0u;
        if (n->status_word & MOTOR_ST_SYNC_ARMED) return 0u;
        if (!n->group_cfg_done || n->group_id != s_g->group_id) return 0u;
        if (!node_ready_common(n, CanPort_TickMs())) return 0u;
    }
    return 1u;
}

static uint8_t validation_axis_common(uint8_t axis, uint32_t now,
                                      uint8_t check_manual)
{
    uint8_t base = (axis == MOTION_AXIS_X) ? 0u :
                   (axis == MOTION_AXIS_Y) ? 2u : 3u;
    uint8_t count = (axis == MOTION_AXIS_X) ? 2u : 1u;
    uint8_t k;

    if (!axis_zero_ok(axis)) return 0u;
    for (k = 0; k < count; k++) {
        CanNode *n = node_by_index((uint8_t)(base + k));
        if (!n || !node_ready_common(n, now)) return 0u;
        if (check_manual && node_manual_pending(n)) return 0u;
        if (CanMaster_IsGroupOwned(s_m, n->cfg.id)) return 0u;
    }
    if (axis == MOTION_AXIS_X) {
        if (CanMaster_IsGroupActive(s_m)) return 0u;
        if (!x_group_shape_ok()) return 0u;
    }
    return 1u;
}

/* 受理前: 不要求自动配置/组配置已经完成, 但节点/反馈/零点/故障必须完整,
   且不得静默接管未完成的手动目标/速度运动. */
static uint8_t request_validate_initial(uint32_t now)
{
    uint8_t mask = s_r.axis_mask;
    uint8_t axes[3] = { MOTION_AXIS_X, MOTION_AXIS_Y, MOTION_AXIS_Z };
    uint8_t i;

    /* 不允许与正在进行的组事务并行; X 请求在提交时才自己取得组占用权 */
    if (CanMaster_IsGroupActive(s_m) ||
        (s_g && s_g->reset_pending)) return 0u;

    for (i = 0; i < 3u; i++) {
        if (!(mask & axes[i])) continue;
        if (!validation_axis_common(axes[i], now, 1u)) return 0u;
    }
    return 1u;
}

/* 任何目标提交前: 自动配置与 X 组配置也必须完成.
   这里不重复手动 pending 检查, 因为 manager 自己的 ENABLE 保活会短暂
   呈现 ctrl_active=1/have_sent=0; 受理前已检查并已锁住冲突入口. */
static uint8_t request_validate(uint32_t now)
{
    uint8_t mask = s_r.axis_mask;
    uint8_t axes[3] = { MOTION_AXIS_X, MOTION_AXIS_Y, MOTION_AXIS_Z };
    uint8_t i;
    if (CanMaster_IsGroupActive(s_m) ||
        (s_g && s_g->reset_pending)) return 0u;
    for (i = 0; i < 3u; i++) {
        if (!(mask & axes[i])) continue;
        if (!validation_axis_common(axes[i], now, 0u)) return 0u;
    }
    if (s_r.axis_mask & MOTION_AXIS_X) {
        if (!x_group_ready()) return 0u;
    }
    return 1u;
}

/* Y/Z 使能确认: ENABLE 实际提交 + 提交后的新鲜 TPDO 表明 enabled/PID/enc */
static uint8_t enable_wait(uint32_t now)
{
    uint8_t i;
    uint8_t all_ok = 1u;
    uint8_t pmask = selected_node_mask();

    for (i = 2u; i < MOTION_NODE_COUNT; i++) {
        CanNode *n;
        if (!(pmask & node_bit(i))) continue;
        n = node_by_index(i);
        if (!n) return 0u;

        /* v1.5 MOVE 在从机内原子完成启动, 无需单独 ENABLE 与反馈握手 */
        if (n->proto_ver >= MOTOR_PROTO_V15) continue;

        if (s_r.enable_ok[i]) continue;
        all_ok = 0u;

        if (!s_r.enable_req[i]) {
            /* 取消该节点旧自动/手动目标与排队, 防止 ENABLE 后又复活旧目标 */
            CanMaster_CancelNodeMotion(s_m, n->cfg.id);
            if (CanMaster_EnableEx(s_m, n->cfg.id, 0u) != 0) {
                request_fail(MOTION_FAULT_ENABLE, axis_of_node_index(i),
                             n->cfg.id, 0u);
                return 0u;
            }
            /* 使能后到目标下发之间保持控制帧保活; ENABLE 本身已锁定当前位置 */
            n->ctrl_active = 1u;
            n->next_ctrl_ms = CanPort_TickMs();
            s_r.enable_req[i] = 1u;
            s_r.enable_req_gen[i] = n->motion_gen;
            s_r.enable_rpdo_base[i] = n->rpdo_submit_count;
            s_r.enable_enable_base[i] = n->rpdo_enable_submit_count;
            s_r.enable_fb_base[i] = n->tpdo1_count;
            s_r.enable_submit_valid[i] = 0u;
            s_r.enable_submit_ms[i] = 0u;
            s_r.enable_deadline_ms = now + XYZ_ENABLE_TIMEOUT_MS;
            continue;
        }

        if (!s_r.enable_submit_valid[i]) {
            /* 只认本请求代次的 ENABLE 实际提交; NOP 不覆盖该记录. */
            if (n->rpdo_enable_submit_count != s_r.enable_enable_base[i] &&
                n->last_enable_motion_gen == s_r.enable_req_gen[i]) {
                s_r.enable_submit_valid[i] = 1u;
                s_r.enable_submit_ms[i] = n->last_enable_submit_ms;
            }
        }

        if (s_r.enable_submit_valid[i]) {
            uint8_t after_submit =
                (uint8_t)((int32_t)(n->last_fb_ms - s_r.enable_submit_ms[i]) > 0);
            if (n->tpdo1_count != s_r.enable_fb_base[i] && after_submit &&
                !n->fb_stale &&
                (n->status_word & MOTOR_ST_ENABLED) &&
                (n->status_word & MOTOR_ST_PID_ACTIVE) &&
                (n->status_word & MOTOR_ST_ENC_OK)) {
                s_r.enable_ok[i] = 1u;
                s_r.seen_fb_count[i] = n->tpdo1_count;
                s_r.seen_fb_tick[i] = n->last_fb_ms;
                continue;
            }
        }

        if ((int32_t)(now - s_r.enable_deadline_ms) >= 0) {
            request_fail(MOTION_FAULT_ENABLE, axis_of_node_index(i), n->cfg.id, 0u);
            return 0u;
        }
    }
    return all_ok;
}

static void submit_yz_targets(void)
{
    if (s_r.yz_submitted) return;
    s_r.yz_submitted = 1u;
    if (s_r.axis_mask & MOTION_AXIS_Y) {
        CanNode *n = node_by_index(2u);
        if (!n || CanMaster_SendTarget(s_m, n->cfg.id, s_r.target_mdeg[2]) != 0) {
            request_fail(MOTION_FAULT_SUBMIT, MOTION_AXIS_Y, n ? n->cfg.id : 0u, 0u);
            return;
        }
        s_r.target_req_gen[2] = n->motion_gen;   /* SendTarget 已推进代次 */
    }
    if (s_r.axis_mask & MOTION_AXIS_Z) {
        CanNode *n = node_by_index(3u);
        if (!n || CanMaster_SendTarget(s_m, n->cfg.id, s_r.target_mdeg[3]) != 0) {
            request_fail(MOTION_FAULT_SUBMIT, MOTION_AXIS_Z, n ? n->cfg.id : 0u, 0u);
            return;
        }
        s_r.target_req_gen[3] = n->motion_gen;
    }
}

static void submit_targets(uint32_t now)
{
    uint8_t i;

    s_r.submitted = 1u;
    s_r.yz_submitted = 0u;
    s_r.started_mask = 0u;
    s_r.inpos_mask = 0u;
    s_r.state = MOTION_STATE_RUNNING;

    for (i = 0; i < MOTION_NODE_COUNT; i++) {
        CanNode *n = node_by_index(i);
        s_r.target_rpdo_base[i] = n ? n->rpdo_setangle_submit_count : 0u;
        s_r.target_req_gen[i] = n ? n->motion_gen : 0u;
        s_r.target_submit_ms[i] = 0u;
        s_r.seen_fb_count[i] = n ? n->tpdo1_count : 0u;
        s_r.seen_fb_tick[i] = n ? n->last_fb_ms : 0u;
        s_r.stable_valid[i] = 0u;
        s_r.stable_start_ms[i] = 0u;
        s_r.stable_samples[i] = 0u;
        s_r.node_stable[i] = 0u;
    }

    if (s_r.axis_mask & MOTION_AXIS_X) {
        int32_t targets[2];
        targets[0] = s_r.target_mdeg[0];
        targets[1] = s_r.target_mdeg[1];
        s_g->complete_tol_mdeg=axis_limits(MOTION_AXIS_X)->position_tol_mdeg;
        s_g->complete_vel_dps=axis_limits(MOTION_AXIS_X)->settle_speed_dps;
        if (!CanGroup_MovePTP(s_g, targets, now)) {
            request_fail(MOTION_FAULT_GROUP, MOTION_AXIS_X, 0u,
                         (uint16_t)s_g->stop_reason);
            return;
        }
        s_r.x_seq = s_g->seq;
        s_r.x_running = 0u;
        s_r.x_commit_ms = 0u;
    }

    /* X提交是异步的；先取得双节点启动确认，再放行其余轴。 */
    if (!(s_r.axis_mask & MOTION_AXIS_X)) submit_yz_targets();
}

/* ========================================================================= */
/*  运行 / 完成判定                                                           */
/* ========================================================================= */
static uint8_t axis_has_started(uint8_t axis)
{
    return (uint8_t)((s_r.started_mask & axis) != 0u);
}

static void mark_started(uint8_t axis)
{
    s_r.started_mask |= axis;
}

static void started_update(uint32_t now)
{
    (void)now;
    /* 组拒绝可能退回IDLE而非FAULT；即使已经开始也不能忽略。 */
    if ((s_r.axis_mask & MOTION_AXIS_X) &&
        (!s_g || s_g->state == CAN_GROUP_FAULT || s_g->state == CAN_GROUP_IDLE ||
         s_g->seq != s_r.x_seq)) {
        request_fail(MOTION_FAULT_GROUP, MOTION_AXIS_X, 0u,
                     s_g ? (uint16_t)s_g->stop_reason : 0u);
        return;
    }
    if ((s_r.axis_mask & MOTION_AXIS_X) && !axis_has_started(MOTION_AXIS_X)) {
        CanNode *n1 = node_by_index(0u);
        CanNode *n2 = node_by_index(1u);
        if (!n1 || !n2) {
            request_fail(MOTION_FAULT_NODE, MOTION_AXIS_X, 0u, 0u);
            return;
        }
        if (s_g->state == CAN_GROUP_FAULT) {
            request_fail(MOTION_FAULT_GROUP, MOTION_AXIS_X, 0u,
                         (uint16_t)s_g->stop_reason);
            return;
        }
        if (s_g->seq != s_r.x_seq) {
            request_fail(MOTION_FAULT_GROUP, MOTION_AXIS_X, 0u, s_g->seq);
            return;
        }
        if (s_g->state == CAN_GROUP_RUNNING || s_g->state == CAN_GROUP_COMPLETE) {
            if (!s_r.x_running) {
                s_r.x_running = 1u;
                s_r.x_commit_ms = s_g->commit_ms;
                s_r.target_submit_ms[0] = s_g->commit_ms;
                s_r.target_submit_ms[1] = s_g->commit_ms;
            }
            if (n1->rpdo_setangle_submit_count != s_r.target_rpdo_base[0] &&
                n2->rpdo_setangle_submit_count != s_r.target_rpdo_base[1] &&
                n1->last_setangle_seq == s_r.x_seq &&
                n2->last_setangle_seq == s_r.x_seq &&
                n1->last_setangle_target_mdeg == s_r.target_mdeg[0] &&
                n2->last_setangle_target_mdeg == s_r.target_mdeg[1]) {
                s_r.seen_fb_count[0] = n1->tpdo1_count;
                s_r.seen_fb_count[1] = n2->tpdo1_count;
                s_r.seen_fb_tick[0] = n1->last_fb_ms;
                s_r.seen_fb_tick[1] = n2->last_fb_ms;
                mark_started(MOTION_AXIS_X);
            }
        }
    }

    if ((s_r.axis_mask & MOTION_AXIS_Y) && !axis_has_started(MOTION_AXIS_Y)) {
        CanNode *n = node_by_index(2u);
        if (!n) {
            request_fail(MOTION_FAULT_NODE, MOTION_AXIS_Y, 0u, 0u);
            return;
        }
        if (n->proto_ver >= MOTOR_PROTO_V15 &&
            (!n->motion_ack_valid || n->motion_ack_seq != n->motion_seq ||
             (n->motion_ack_status != MOTOR_SYNC_ACK_COMMITTED &&
              n->motion_ack_status != MOTOR_SYNC_ACK_RUNNING &&
              n->motion_ack_status != MOTOR_SYNC_ACK_DONE))) {
            if (n->motion_ack_valid && n->motion_ack_seq == n->motion_seq)
                request_fail(MOTION_FAULT_SUBMIT, MOTION_AXIS_Y, n->cfg.id,
                             n->motion_ack_status);
            return;
        }
        if (n->proto_ver >= MOTOR_PROTO_V15 &&
            (((n->status_word & (MOTOR_ST_ENABLED | MOTOR_ST_PID_ACTIVE)) !=
              (MOTOR_ST_ENABLED | MOTOR_ST_PID_ACTIVE)) ||
             (int32_t)(n->last_fb_ms - n->motion_ack_ms) < 0)) return;
        if (n->rpdo_setangle_submit_count != s_r.target_rpdo_base[2] &&
            n->last_setangle_motion_gen == s_r.target_req_gen[2] &&
            n->last_setangle_target_mdeg == s_r.target_mdeg[2]) {
            s_r.target_submit_ms[2] = n->last_setangle_submit_ms;
            s_r.seen_fb_count[2] = n->tpdo1_count;
            s_r.seen_fb_tick[2] = n->last_fb_ms;
            mark_started(MOTION_AXIS_Y);
        }
    }

    if ((s_r.axis_mask & MOTION_AXIS_Z) && !axis_has_started(MOTION_AXIS_Z)) {
        CanNode *n = node_by_index(3u);
        if (!n) {
            request_fail(MOTION_FAULT_NODE, MOTION_AXIS_Z, 0u, 0u);
            return;
        }
        if (n->proto_ver >= MOTOR_PROTO_V15 &&
            (!n->motion_ack_valid || n->motion_ack_seq != n->motion_seq ||
             (n->motion_ack_status != MOTOR_SYNC_ACK_COMMITTED &&
              n->motion_ack_status != MOTOR_SYNC_ACK_RUNNING &&
              n->motion_ack_status != MOTOR_SYNC_ACK_DONE))) {
            if (n->motion_ack_valid && n->motion_ack_seq == n->motion_seq)
                request_fail(MOTION_FAULT_SUBMIT, MOTION_AXIS_Z, n->cfg.id,
                             n->motion_ack_status);
            return;
        }
        if (n->proto_ver >= MOTOR_PROTO_V15 &&
            (((n->status_word & (MOTOR_ST_ENABLED | MOTOR_ST_PID_ACTIVE)) !=
              (MOTOR_ST_ENABLED | MOTOR_ST_PID_ACTIVE)) ||
             (int32_t)(n->last_fb_ms - n->motion_ack_ms) < 0)) return;
        if (n->rpdo_setangle_submit_count != s_r.target_rpdo_base[3] &&
            n->last_setangle_motion_gen == s_r.target_req_gen[3] &&
            n->last_setangle_target_mdeg == s_r.target_mdeg[3]) {
            s_r.target_submit_ms[3] = n->last_setangle_submit_ms;
            s_r.seen_fb_count[3] = n->tpdo1_count;
            s_r.seen_fb_tick[3] = n->last_fb_ms;
            mark_started(MOTION_AXIS_Z);
        }
    }
}

static void stable_update(uint32_t now)
{
    uint8_t i;
    uint8_t started = s_r.started_mask;

    for (i = 0; i < MOTION_NODE_COUNT; i++) {
        CanNode *n = node_by_index(i);
        uint8_t axis = axis_of_node_index(i);
        uint8_t axis_started;

        if (!n) continue;
        if (!(selected_node_mask() & node_bit(i))) continue;
        axis_started = (uint8_t)((started & axis) != 0u);
        if (axis == MOTION_AXIS_X) {
            /* X 轴: 两个成员都开始后才进入判定 */
            if (started & MOTION_AXIS_X) axis_started = 1u;
        }
        if (!axis_started) continue;

        /* 只有真实新反馈帧才能推进稳定窗口; 重复 Task/旧样本不累加.
           若一个 Task 内隐藏了多帧, 不能跨不可见样本沿用旧窗口. */
        if (n->tpdo1_count == s_r.seen_fb_count[i]) continue;
        {
            uint32_t delta = n->tpdo1_count - s_r.seen_fb_count[i];
            s_r.seen_fb_count[i] = n->tpdo1_count;
            if (delta != 1u) {
                s_r.stable_valid[i] = 0u;
                s_r.stable_samples[i] = 0u;
                s_r.node_stable[i] = 0u;
            }
        }

        /* 同一 tick 重复样本不推进计时; 乱序帧不会成为可见样本. */
        if (n->last_fb_ms == s_r.seen_fb_tick[i]) continue;
        s_r.seen_fb_tick[i] = n->last_fb_ms;

        if ((int32_t)(n->last_fb_ms - s_r.target_submit_ms[i]) < 0) {
            s_r.stable_valid[i] = 0u;
            s_r.stable_samples[i] = 0u;
            s_r.node_stable[i] = 0u;
            continue;
        }

        {
            int64_t err = (int64_t)s_r.target_mdeg[i] - (int64_t)n->pos_cont_mdeg;
            uint8_t stable;

            if (err < 0) err = -err;
            stable = (uint8_t)(node_runtime_healthy(n, now, 1u) &&
                               err <= (int64_t)axis_limits(axis)->position_tol_mdeg &&
                               n->vel_dps <= axis_limits(axis)->settle_speed_dps &&
                               n->vel_dps >= -axis_limits(axis)->settle_speed_dps);

            if (!stable) {
                s_r.stable_valid[i] = 0u;
                s_r.stable_samples[i] = 0u;
                s_r.node_stable[i] = 0u;
                continue;
            }

            if (!s_r.stable_valid[i]) {
                s_r.stable_valid[i] = 1u;
                s_r.stable_start_ms[i] = n->last_fb_ms;
                s_r.stable_samples[i] = 1u;
                s_r.node_stable[i] = 0u;
            } else if (s_r.stable_samples[i] < 0xFFFFu) {
                s_r.stable_samples[i]++;
            }

            if (s_r.stable_samples[i] >= XYZ_SETTLE_SAMPLES &&
                (int32_t)(n->last_fb_ms - s_r.stable_start_ms[i]) >=
                    (int32_t)XYZ_SETTLE_WINDOW_MS) {
                s_r.node_stable[i] = 1u;
            }
        }
    }
}

static uint8_t axes_all_stable(void)
{
    uint8_t mask = s_r.axis_mask;
    if ((mask & MOTION_AXIS_X) &&
        !(s_r.node_stable[0] && s_r.node_stable[1])) return 0u;
    if ((mask & MOTION_AXIS_Y) && !s_r.node_stable[2]) return 0u;
    if ((mask & MOTION_AXIS_Z) && !s_r.node_stable[3]) return 0u;
    return 1u;
}

static void inpos_update(void)
{
    uint8_t mask = 0u;
    if ((s_r.axis_mask & MOTION_AXIS_X) &&
        s_r.node_stable[0] && s_r.node_stable[1]) mask |= MOTION_AXIS_X;
    if ((s_r.axis_mask & MOTION_AXIS_Y) && s_r.node_stable[2]) mask |= MOTION_AXIS_Y;
    if ((s_r.axis_mask & MOTION_AXIS_Z) && s_r.node_stable[3]) mask |= MOTION_AXIS_Z;
    s_r.inpos_mask = mask;
}

/* 公共异常监测: 返回 1 表示已进入 FAULT/取消, 调用方应停止推进 */
static uint8_t request_monitor(uint32_t now)
{
    uint8_t i;
    uint8_t pmask = selected_node_mask();

    if (busoff_count_now() != s_r.busoff_base) {
        request_fail(MOTION_FAULT_BUSOFF, 0u, 0u, 0u);
        return 1u;
    }
    {
        const CanPortStats *ps = CanPort_GetStats(&s_m->port);
        if (ps && ps->bus_off) {
            request_fail(MOTION_FAULT_BUSOFF, 0u, 0u, 0u);
            return 1u;
        }
    }

    for (i = 0; i < MOTION_NODE_COUNT; i++) {
        CanNode *n;
        uint8_t axis;
        if (!(pmask & node_bit(i))) continue;
        n = node_by_index(i);
        axis = axis_of_node_index(i);
        uint8_t need_closed_loop;
        if (!n) { request_fail(MOTION_FAULT_NODE, axis, 0u, 0u); return 1u; }
        if (!node_online(n)) {
            request_fail(MOTION_FAULT_NODE, axis, n->cfg.id, (uint16_t)n->nmt_state);
            return 1u;
        }
        if (!node_fault_free(n)) {
            request_fail(MOTION_FAULT_NODE, axis, n->cfg.id, n->fault_code);
            return 1u;
        }
        if (!(n->status_word & MOTOR_ST_ENC_OK)) {
            request_fail(MOTION_FAULT_NODE, axis, n->cfg.id, n->fault_code);
            return 1u;
        }
        /* 真实反馈年龄全程检查, 不依赖 fb_stale 是否已被 Master 置位. */
        if (!node_fresh(n, now)) {
            request_fail(MOTION_FAULT_FEEDBACK, axis, n->cfg.id, 0u);
            return 1u;
        }
        /* 已确认使能/已启动的轴丢失 ENABLED/PID 立即停全部参与轴. */
        need_closed_loop = (uint8_t)((s_r.started_mask & axis) != 0u);
        if (i >= 2u && s_r.enable_ok[i]) need_closed_loop = 1u;
        if (axis == MOTION_AXIS_X && s_g && s_g->state == CAN_GROUP_RUNNING)
            need_closed_loop = 1u;
        if (need_closed_loop &&
            (!(n->status_word & MOTOR_ST_ENABLED) ||
             !(n->status_word & MOTOR_ST_PID_ACTIVE))) {
            request_fail(MOTION_FAULT_NODE, axis, n->cfg.id, n->status_word);
            return 1u;
        }
        if ((s_r.axis_mask & MOTION_AXIS_X) && i <= 1u &&
            (s_g->reset_pending || s_g->fault_latched || s_g->state == CAN_GROUP_FAULT)) {
            request_fail(MOTION_FAULT_GROUP, MOTION_AXIS_X, 0u,
                         (uint16_t)s_g->stop_reason);
            return 1u;
        }
    }
    return 0u;
}

/* ========================================================================= */
/*  请求推进                                                                  */
/* ========================================================================= */
static uint8_t deadline_expired(uint32_t now)
{
    return (uint8_t)((int32_t)(now - s_r.deadline_ms) >= 0);
}

static void prepare_task(uint32_t now)
{
    uint8_t pmask = selected_node_mask();

    /* 总期限已过时绝不先发新目标 */
    if (deadline_expired(now)) {
        request_fail(MOTION_FAULT_TIMEOUT, 0u, 0u, 0u);
        return;
    }

    /* 1) 节点自动配置 (0x200C / 0x2005, ACK 后才算成功) */
    if (!cfg_wait_selected(now)) {
        if ((int32_t)(now - s_r.config_deadline_ms) >= 0) {
            request_fail(MOTION_FAULT_CONFIG, 0u, 0u, 0u);
        }
        return;
    }

    /* 2) X 组配置 (0x2110 / 0x210C), 由 CanGroup_Task 异步推进 */
    if (s_r.axis_mask & MOTION_AXIS_X) {
        if (!s_g || !x_group_shape_ok()) {
            request_fail(MOTION_FAULT_GROUP, MOTION_AXIS_X, 0u, 0u);
            return;
        }
        if (s_g->unsupported_mask != 0u) {
            request_fail(MOTION_FAULT_GROUP, MOTION_AXIS_X, 0u,
                         s_g->unsupported_mask);
            return;
        }
        if (s_g->cfg_mask != 0x03u) {
            CanGroup_Configure(s_g);
            return;      /* 等 CanGroup_Task / SDO ACK */
        }
    }

    /* 3) 任何目标提交前再次全量校验 */
    if (!request_validate(now)) {
        request_fail(MOTION_FAULT_NOT_READY, 0u, 0u, 0u);
        return;
    }

    /* 4) Y/Z 必须先得到使能后的新鲜反馈, 才能下发目标 */
    if (pmask & 0x0Cu) {
        if (!enable_wait(now)) return;
        if (!request_active()) return;
        if (!request_validate(now)) {
            request_fail(MOTION_FAULT_NOT_READY, 0u, 0u, 0u);
            return;
        }
    }

    /* 5) 提交目标; 中途任何失败都会停止全部参与轴并进入 FAULT */
    if (deadline_expired(now)) {
        request_fail(MOTION_FAULT_TIMEOUT, 0u, 0u, 0u);
        return;
    }
    submit_targets(now);
}

static void run_task(uint32_t now)
{
    if (deadline_expired(now)) {
        request_fail(MOTION_FAULT_TIMEOUT, 0u, 0u, 0u);
        return;
    }

    started_update(now);
    if (!request_active()) return;

    if ((s_r.axis_mask & MOTION_AXIS_X) && axis_has_started(MOTION_AXIS_X) &&
        !s_r.yz_submitted) {
        submit_yz_targets();
        if (!request_active()) return;
    }

    stable_update(now);
    inpos_update();

    if (s_r.started_mask == s_r.axis_mask) {
        if (s_r.state == MOTION_STATE_RUNNING) s_r.state = MOTION_STATE_SETTLING;
        if (axes_all_stable()) {
            /* 期限已过的最后一个稳定样本不能变成 DONE */
            if (deadline_expired(now)) {
                request_fail(MOTION_FAULT_TIMEOUT, 0u, 0u, 0u);
                return;
            }
            s_r.inpos_mask = s_r.axis_mask;
            s_r.state = MOTION_STATE_DONE;
        }
    }
}

static void request_task(uint32_t now)
{
    if (!request_active()) return;

    /* 先判总期限: 到期当次不允许再发目标或宣布 DONE */
    if (deadline_expired(now)) {
        request_fail(MOTION_FAULT_TIMEOUT, 0u, 0u, 0u);
        return;
    }

    if (request_monitor(now)) return;

    if (s_r.state == MOTION_STATE_PREPARING) {
        prepare_task(now);
    } else {
        run_task(now);
    }
}

/* ========================================================================= */
/*  公开 API                                                                  */
/* ========================================================================= */
int Motion_Init(CanMaster *m, CanGroup *g)
{
    uint8_t i;

    s_inited=0u;
    if (!m || !g) return -1;
    {
        const uint8_t axes[]={MOTION_AXIS_X,MOTION_AXIS_Y,MOTION_AXIS_Z};
        for(uint8_t k=0;k<3u;k++)if(MotionParams_Convert(axes[k],MotionParams_Get(axes[k]),&s_limits[k]))return -1;
    }
    memset(&s_r, 0, sizeof(s_r));
    memset(s_cfg, 0, sizeof(s_cfg));
    memset(s_origin_mdeg, 0, sizeof(s_origin_mdeg));
    memset(s_origin_ok, 0, sizeof(s_origin_ok));
    memset(s_zero_ok, 0, sizeof(s_zero_ok));
    memset(s_zero_epoch, 0, sizeof(s_zero_epoch));
    memset(s_epoch, 0, sizeof(s_epoch));
    memset(s_epoch_valid, 0, sizeof(s_epoch_valid));

    s_m = m;
    s_g = g;
    s_next_id = 0u;
    s_r.state = MOTION_STATE_IDLE;
    for (i = 0; i < MOTION_NODE_COUNT; i++) {
        s_cfg[i].gen = 1u;
        s_cfg[i].pending_gen = 1u;
        s_cfg[i].next_ms = CanPort_TickMs();
    }

    /* 默认把 X 组绑定到节点 1/2; 已有显式组配置时保持用户设置, X 请求会校验 */
    if (s_g->count == 0u) {
        (void)CanGroup_SetMembers(s_g, s_x_members, 2u);
        CanGroup_Configure(s_g);
    }

    s_inited = 1u;
    return 0;
}

static int submit(const MotionRequest *req, uint32_t *request_id, uint8_t clearance)
{
    uint32_t now;
    uint8_t axes[3] = { MOTION_AXIS_X, MOTION_AXIS_Y, MOTION_AXIS_Z };
    uint8_t i;
    int32_t targets[MOTION_NODE_COUNT];
    memset(targets, 0, sizeof(targets));

    if (!s_inited || !req) return MOTION_ERR_PARAM;
    if (!CanMaster_SessionReady(s_m)) return MOTION_ERR_NOT_READY;
    if (request_active()) return MOTION_ERR_BUSY;
    if (s_r.state == MOTION_STATE_FAULT || s_r.state == MOTION_STATE_CANCELLED) {
        uint8_t prior = selected_node_mask();
        for (i = 0; i < MOTION_NODE_COUNT; i++) {
            CanNode *n = node_by_index(i);
            if ((prior & node_bit(i)) && n && n->proto_ver >= MOTOR_PROTO_V15)
                return MOTION_ERR_STATE; /* 新动作必须先确认上一次停止并显式 clear */
        }
    }
    if (req->axis_mask == 0u || (req->axis_mask & (uint8_t)~MOTION_AXIS_MASK)) {
        return MOTION_ERR_PARAM;
    }

    /* 参数/范围先全部校验, 不允许任一轴非法却让其它轴先动 */
    for (i = 0; i < 3u; i++) {
        uint8_t axis = axes[i];
        double mm;
        if (!(req->axis_mask & axis)) continue;
        mm = (axis == MOTION_AXIS_X) ? req->x_mm :
             (axis == MOTION_AXIS_Y) ? req->y_mm : req->z_mm;
        if (!isfinite(mm)) return MOTION_ERR_PARAM;
        if (mm < (clearance && axis==MOTION_AXIS_Y ? XYZ_Y_CLEARANCE_MM:axis_min_mm(axis)) || mm > axis_max_mm(axis)) return MOTION_ERR_PARAM;
        if (!axis_compute_target(axis, mm, targets, clearance)) {
            if (!axis_zero_ok(axis)) return MOTION_ERR_NOT_READY;
            return MOTION_ERR_PARAM;   /* int32 溢出/换算越界 */
        }
    }

    if (req->timeout_ms > 3600000u) return MOTION_ERR_PARAM;
    now = CanPort_TickMs();

    /* 若零点尚未建立, 先给出明确 NOT_READY (axis_compute_target 已守护) */
    for (i = 0; i < 3u; i++) {
        if ((req->axis_mask & axes[i]) && !axis_zero_ok(axes[i]))
            return MOTION_ERR_NOT_READY;
    }

    /* 受理前先做一次完整校验, 避免明显不可行请求占用 request_id.
       非法请求不得覆盖上一次终态/故障来源. */
    {
        MotionReq saved = s_r;
        s_r.req = *req;
        s_r.req.timeout_ms = req->timeout_ms ? req->timeout_ms : XYZ_DEFAULT_TIMEOUT_MS;
        s_r.axis_mask = req->axis_mask;
        s_r.target_mdeg[0] = targets[0];
        s_r.target_mdeg[1] = targets[1];
        s_r.target_mdeg[2] = targets[2];
        s_r.target_mdeg[3] = targets[3];
        s_r.state = MOTION_STATE_PREPARING;
        s_r.accepted = 1u;

        if (!request_validate_initial(now)) {
            s_r = saved;
            return MOTION_ERR_NOT_READY;
        }
    }

    s_next_id++;
    if (s_next_id == 0u) s_next_id = 1u;
    s_r.id = s_next_id;
    s_r.start_ms = now;
    s_r.deadline_ms = now + s_r.req.timeout_ms;
    s_r.config_deadline_ms = now + XYZ_CONFIG_TIMEOUT_MS;
    if ((int32_t)(s_r.config_deadline_ms - s_r.deadline_ms) > 0)
        s_r.config_deadline_ms = s_r.deadline_ms;
    s_r.enable_deadline_ms = 0u;
    s_r.submitted = 0u;
    s_r.started_mask = 0u;
    s_r.inpos_mask = 0u;
    s_r.x_seq = 0u;
    s_r.x_running = 0u;
    s_r.x_commit_ms = 0u;
    s_r.fault = MOTION_FAULT_NONE;
    s_r.fault_axis = 0u;
    s_r.fault_node = 0u;
    s_r.fault_detail = 0u;
    s_r.busoff_base = busoff_count_now();
    memset(s_r.enable_req, 0, sizeof(s_r.enable_req));
    memset(s_r.enable_ok, 0, sizeof(s_r.enable_ok));
    memset(s_r.enable_rpdo_base, 0, sizeof(s_r.enable_rpdo_base));
    memset(s_r.enable_enable_base, 0, sizeof(s_r.enable_enable_base));
    memset(s_r.enable_fb_base, 0, sizeof(s_r.enable_fb_base));
    memset(s_r.enable_submit_valid, 0, sizeof(s_r.enable_submit_valid));
    memset(s_r.enable_submit_ms, 0, sizeof(s_r.enable_submit_ms));
    memset(s_r.target_rpdo_base, 0, sizeof(s_r.target_rpdo_base));
    memset(s_r.target_submit_ms, 0, sizeof(s_r.target_submit_ms));
    memset(s_r.seen_fb_count, 0, sizeof(s_r.seen_fb_count));
    memset(s_r.stable_valid, 0, sizeof(s_r.stable_valid));
    memset(s_r.stable_start_ms, 0, sizeof(s_r.stable_start_ms));
    memset(s_r.stable_samples, 0, sizeof(s_r.stable_samples));
    memset(s_r.node_stable, 0, sizeof(s_r.node_stable));
    s_r.state = MOTION_STATE_PREPARING;

    if (request_id) *request_id = s_r.id;
    return MOTION_OK;
}

void Motion_Task(uint32_t now_ms)
{
    if (s_m && !CanMaster_SessionReady(s_m)) return;
    uint32_t now = now_ms;
    uint32_t tick = CanPort_TickMs();
    uint8_t i;

    if (!s_inited || !s_m) return;

    /* 使用足够新的统一时刻, 覆盖本次 CAN 批次已处理的 RX tick; wrap-safe. */
    if ((int32_t)(tick - now) > 0) now = tick;

    /* 位置参考代次: BOOTUP / 成功模式切换 => 机械零点失效, 配置失效 */
    for (i = 0; i < MOTION_NODE_COUNT; i++) {
        CanNode *n = node_by_index(i);
        if (!n) continue;
        if(s_cfg[i].done && s_cfg[i].params_revision!=n->motion_params_revision)cfg_invalidate(i,now);
        if (!s_epoch_valid[i]) {
            s_epoch[i] = n->position_epoch;
            s_epoch_valid[i] = 1u;
        } else if (s_epoch[i] != n->position_epoch) {
            s_epoch[i] = n->position_epoch;
            s_zero_ok[i] = 0u;
            s_origin_ok[i] = 0u;
            cfg_invalidate(i, now);
            if (request_active() && (selected_node_mask() & node_bit(i))) {
                request_fail(MOTION_FAULT_RESTART, axis_of_node_index(i),
                             n->cfg.id, n->position_epoch);
                return;
            }
        }
        if (s_zero_ok[i] && s_zero_epoch[i] != n->position_epoch)
            s_zero_ok[i] = 0u;
    }

    origins_capture(now);

    if (!request_active()) {
        cfg_idle_task(now);
        return;
    }
    request_task(now);
}

int Motion_GetStatus(MotionStatus *out)
{
    uint8_t i;
    uint32_t now;

    if (!out) return -1;
    memset(out, 0, sizeof(*out));
    now = CanPort_TickMs();

    out->request_id = s_r.id;
    out->axis_mask = s_r.axis_mask;
    out->state = s_r.state;
    out->active = request_active();
    out->started_mask = s_r.started_mask;
    out->inpos_mask = s_r.inpos_mask;
    out->fault = s_r.fault;
    out->fault_axis = s_r.fault_axis;
    out->fault_node = s_r.fault_node;
    out->fault_detail = s_r.fault_detail;
    out->target_mm[0] = s_r.req.x_mm;
    out->target_mm[1] = s_r.req.y_mm;
    out->target_mm[2] = s_r.req.z_mm;
    out->elapsed_ms = (s_r.accepted) ? (uint32_t)(now - s_r.start_ms) : 0u;

    for (i = 0; i < MOTION_NODE_COUNT; i++) {
        CanNode *n = node_by_index(i);
        out->target_mdeg[i] = s_r.target_mdeg[i];
        out->feedback_mdeg[i] = (n && n->have_pos) ? n->pos_cont_mdeg : 0;
    }
    if (axis_zero_ok(MOTION_AXIS_X)) out->zero_valid_mask |= MOTION_AXIS_X;
    if (axis_zero_ok(MOTION_AXIS_Y)) out->zero_valid_mask |= MOTION_AXIS_Y;
    if (axis_zero_ok(MOTION_AXIS_Z)) out->zero_valid_mask |= MOTION_AXIS_Z;
    (void)axis_len_mm(MOTION_AXIS_X, &out->feedback_mm[0]);
    (void)axis_len_mm(MOTION_AXIS_Y, &out->feedback_mm[1]);
    (void)axis_len_mm(MOTION_AXIS_Z, &out->feedback_mm[2]);
    return 0;
}

int Motion_SetZero(uint8_t axis_mask)
{
    if (!CanMaster_SessionReady(s_m)) return MOTION_ERR_NOT_READY;
    uint8_t i;
    uint8_t pmask;
    uint32_t now = CanPort_TickMs();

    if (!s_inited) return MOTION_ERR_STATE;
    if (axis_mask == 0u || (axis_mask & (uint8_t)~MOTION_AXIS_MASK))
        return MOTION_ERR_PARAM;
    if (request_active()) return MOTION_ERR_BUSY;
    if (CanMaster_IsGroupActive(s_m) || (s_g && s_g->reset_pending))
        return MOTION_ERR_BUSY;

    pmask = axis_node_mask(axis_mask);

    /* 先验证全部所选轴, 不允许只置零一半却报成功.
       CONT/mode_pending/反馈/故障由 node_ready_common 统一检查. */
    for (i = 0; i < MOTION_NODE_COUNT; i++) {
        CanNode *n;
        if (!(pmask & node_bit(i))) continue;
        n = node_by_index(i);
        if (!n || !node_ready_common(n, now)) return MOTION_ERR_NOT_READY;
        if (node_manual_pending(n)) return MOTION_ERR_BUSY;
        if (n->vel_dps > XYZ_ZERO_VEL_DPS || n->vel_dps < -XYZ_ZERO_VEL_DPS)
            return MOTION_ERR_NOT_READY;
    }

    /* 一次性提交: 所有验证通过后才写 origin/zero */
    for (i = 0; i < MOTION_NODE_COUNT; i++) {
        CanNode *n;
        if (!(pmask & node_bit(i))) continue;
        n = node_by_index(i);
        s_origin_mdeg[i] = n->pos_cont_mdeg;
        s_origin_ok[i] = 1u;
        s_zero_ok[i] = 1u;
        s_zero_epoch[i] = n->position_epoch;
    }
    return MOTION_OK;
}

int Motion_Stop(void)
{
    if (!s_inited) return MOTION_ERR_STATE;
    if (!request_active()) return MOTION_OK;
    request_cancel();
    return MOTION_OK;
}

static uint8_t stop_frame_queued(uint8_t node_id)
{
    uint8_t i;
    for (i = 0; i < s_m->tx_count; i++) {
        CanTxItem *q = &s_m->txq[(uint8_t)((s_m->tx_tail + i) % CAN_MASTER_TX_QUEUE)];
        if (q->id == CAN_COB(CAN_FUNC_RPDO1, node_id) && q->len >= 1u &&
            q->data[0] == MOTOR_CMD_DISABLE) return 1u;
    }
    return 0u;
}

static uint8_t clear_recovery_ready(uint32_t now)
{
    uint8_t check_mask = selected_node_mask();
    uint8_t init_stopped=CanMaster_StoppedByInitAfter(s_m,s_r.start_ms);
    uint8_t confirm_stopped =
        (uint8_t)(s_r.state == MOTION_STATE_FAULT ||
                  s_r.state == MOTION_STATE_CANCELLED);
    uint8_t i;

    /* 停止/复位意图仍在排队时不算恢复. */
    if (s_m->stop_pending_mask || s_m->nmt_node_pending_mask ||
        s_m->nmt_stop_pending) return 0u;

    for (i = 0; i < MOTION_NODE_COUNT; i++) {
        if (s_cfg[i].failed) check_mask |= node_bit(i);
    }
    if (s_r.fault_node >= 1u && s_r.fault_node <= MOTION_NODE_COUNT)
        check_mask |= node_bit((uint8_t)(s_r.fault_node - 1u));

    if (s_r.axis_mask & MOTION_AXIS_X) {
        if (!s_g || s_g->reset_pending || s_g->fault_latched ||
            s_g->state == CAN_GROUP_FAULT ||
            CanMaster_IsGroupActive(s_m)) return 0u;
    }
    if (check_mask == 0u) return 1u;

    for (i = 0; i < MOTION_NODE_COUNT; i++) {
        CanNode *n;
        if (!(check_mask & node_bit(i))) continue;
        n = node_by_index(i);
        if (!n || !node_online(n) || !node_fault_free(n)) return 0u;
        if (!node_fresh(n, now)) return 0u;
        if (!(n->status_word & MOTOR_ST_ENC_OK)) return 0u;
        /* 普通只读 SDO 在途不算运动冲突; 危险写入仍由仲裁拒绝. */
        if (n->stop_pending) return 0u;
        if (CanMaster_IsGroupOwned(s_m, n->cfg.id)) return 0u;
        if (confirm_stopped) {
            if (!init_stopped && n->proto_ver >= MOTOR_PROTO_V15 &&
                ((n->status_word & (MOTOR_ST_ENABLED | MOTOR_ST_PID_ACTIVE)) ||
                 !n->last_rpdo_submit_valid || n->last_rpdo_cmd != MOTOR_CMD_DISABLE ||
                 (int32_t)(n->last_fb_ms - n->last_rpdo_submit_ms) <= 0)) return 0u;
            if (n->ctrl_active) return 0u;
            if (!init_stopped && stop_frame_queued(n->cfg.id)) return 0u;
            if (n->vel_dps > XYZ_ZERO_VEL_DPS ||
                n->vel_dps < -XYZ_ZERO_VEL_DPS) return 0u;
        }
    }
    return 1u;
}

int Motion_ClearFault(void)
{
    uint32_t now = CanPort_TickMs();
    uint8_t i;

    if (!s_inited) return MOTION_ERR_STATE;
    if (request_active()) return MOTION_ERR_BUSY;
    if (!clear_recovery_ready(now)) return MOTION_ERR_NOT_READY;

    /* 显式恢复已满足条件的配置耗尽; 不自动重跑旧任务. */
    for (i = 0; i < MOTION_NODE_COUNT; i++) {
        if (!s_cfg[i].failed) continue;
        s_cfg[i].failed = 0u;
        s_cfg[i].retry = 0u;
        s_cfg[i].done = 0u;
        s_cfg[i].step = 0u;
        s_cfg[i].inflight = 0u;
        s_cfg[i].gen++;
        if (s_cfg[i].gen == 0u) s_cfg[i].gen = 1u;
        s_cfg[i].next_ms = now;
    }

    if (s_r.state == MOTION_STATE_FAULT || s_r.state == MOTION_STATE_CANCELLED ||
        s_r.state == MOTION_STATE_DONE) {
        s_r.state = MOTION_STATE_IDLE;
        s_r.fault = MOTION_FAULT_NONE;
        s_r.fault_axis = 0u;
        s_r.fault_node = 0u;
        s_r.fault_detail = 0u;
        s_r.inpos_mask = 0u;
        s_r.started_mask = 0u;
    }
    return MOTION_OK;
}

uint8_t Motion_IsActive(void)
{
    return request_active();
}

uint8_t Motion_IsAxisBusy(uint8_t axis_mask)
{
    return (uint8_t)(request_active() && (s_r.axis_mask & axis_mask));
}

uint8_t Motion_NodeIsParticipating(uint8_t node_id)
{
    uint8_t idx = node_index_of_id(node_id);
    if (!request_active() || idx >= MOTION_NODE_COUNT) return 0u;
    return (uint8_t)((selected_node_mask() & node_bit(idx)) != 0u);
}

uint8_t Motion_NodeConfigured(uint8_t node_id)
{
    uint8_t idx = node_index_of_id(node_id);
    if (idx >= MOTION_NODE_COUNT) return 0u;
    CanNode *n=node_by_index(idx);
    return (uint8_t)(n && s_cfg[idx].done && s_cfg[idx].params_revision==n->motion_params_revision);
}

uint8_t Motion_ManualMotionAllowed(uint8_t node_id)
{
    return (uint8_t)(!Motion_NodeIsParticipating(node_id));
}

uint8_t Motion_ManualSdoAllowed(uint8_t node_id)
{
    return (uint8_t)(!Motion_NodeIsParticipating(node_id));
}

void Motion_ManualStopNode(uint8_t node_id)
{
    if (Motion_NodeIsParticipating(node_id)) (void)Motion_Stop();
}

void Motion_ManualStopAll(void)
{
    if (request_active()) (void)Motion_Stop();
}

uint8_t Motion_GroupMembersConflict(const uint8_t *members, uint8_t count)
{
    uint8_t i;
    if (!request_active() || !members) return 0u;
    for (i = 0; i < count; i++) {
        if (Motion_NodeIsParticipating(members[i])) return 1u;
    }
    return 0u;
}

void Motion_ManualStopGroup(const uint8_t *members, uint8_t count)
{
    if (Motion_GroupMembersConflict(members, count)) (void)Motion_Stop();
}

const char *Motion_StateStr(MotionState s)
{
    switch (s) {
    case MOTION_STATE_IDLE:      return "IDLE";
    case MOTION_STATE_PREPARING: return "PREPARING";
    case MOTION_STATE_RUNNING:   return "RUNNING";
    case MOTION_STATE_SETTLING:  return "SETTLING";
    case MOTION_STATE_DONE:      return "DONE";
    case MOTION_STATE_CANCELLED: return "CANCELLED";
    case MOTION_STATE_FAULT:     return "FAULT";
    default:                     return "?";
    }
}

const char *Motion_FaultStr(uint8_t fault)
{
    switch (fault) {
    case MOTION_FAULT_NONE:      return "NONE";
    case MOTION_FAULT_PARAM:     return "PARAM";
    case MOTION_FAULT_NOT_READY: return "NOT_READY";
    case MOTION_FAULT_CONFIG:    return "CONFIG";
    case MOTION_FAULT_ENABLE:    return "ENABLE";
    case MOTION_FAULT_SUBMIT:    return "SUBMIT";
    case MOTION_FAULT_GROUP:     return "GROUP";
    case MOTION_FAULT_NODE:      return "NODE";
    case MOTION_FAULT_FEEDBACK:  return "FEEDBACK";
    case MOTION_FAULT_TIMEOUT:   return "TIMEOUT";
    case MOTION_FAULT_BUSOFF:    return "BUSOFF";
    case MOTION_FAULT_RESTART:   return "RESTART";
    case MOTION_FAULT_CANCELLED: return "CANCELLED";
    default:                     return "?";
    }
}

int Motion_Submit(const MotionRequest *req,uint32_t *request_id)
{
    return submit(req,request_id,0u);
}
int Motion_SubmitYClearance(double y_mm,uint32_t *request_id)
{
    MotionRequest req={0};
    if (!isfinite(y_mm) || y_mm<XYZ_Y_CLEARANCE_MM || y_mm>0.0) return MOTION_ERR_PARAM;
    req.axis_mask=MOTION_AXIS_Y;req.y_mm=y_mm;
    return submit(&req,request_id,1u);
}

uint8_t Motion_NodeReferenceMatches(uint8_t node_id,int32_t reference_mdeg,double tolerance_mm)
{
    uint8_t axis=AxisMechanics_AxisForNode(node_id);
    CanNode *n;
    double displacement;
    if(!s_inited || !axis || !isfinite(tolerance_mm) || tolerance_mm<0.0) return 0u;
    n=CanMaster_Find(s_m,node_id);
    if(!n || !n->have_pos) return 0u;
    displacement=((double)n->pos_cont_mdeg-(double)reference_mdeg)/mdeg_per_mm(axis);
    return (uint8_t)(fabs(displacement)<=tolerance_mm);
}

uint8_t Motion_NodePositionWithinTolerance(uint8_t node_id,int32_t target_mdeg)
{
    const MotionAxisParams *p=MotionParams_Get(AxisMechanics_AxisForNode(node_id));
    return p?Motion_NodeReferenceMatches(node_id,target_mdeg,p->position_tol_mm):0u;
}
