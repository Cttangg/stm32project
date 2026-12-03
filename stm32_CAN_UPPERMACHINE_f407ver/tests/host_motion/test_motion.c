/*
 * Real Motion_Manager + CanMaster + CanGroup host tests.
 * Only HAL/time/CAN bus are stubbed; no manager/group/master logic is copied.
 */
#include "port_stub.h"
#include "can_master.h"
#include "can_group.h"
#include "motion_manager.h"
#include "motion_params.h"
#include "motor_profile.h"
#include <stdio.h>
#include <string.h>
#include <math.h>

static int g_fail, g_checks;
static uint8_t reject_accel_node;
#define CHECK(c) do { g_checks++; if (!(c)) { g_fail++; printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); } } while (0)

static CanMaster m;
static CanGroup  g;

#define HEALTHY_STATUS (MOTOR_ST_ENABLED | MOTOR_ST_PID_ACTIVE | MOTOR_ST_ENC_OK)
#define ENABLED_MASK   (MOTOR_ST_ENABLED | MOTOR_ST_PID_ACTIVE | MOTOR_ST_ENC_OK)
#define OLD_PRELOAD_STATUS (MOTOR_ST_SYNC_ARMED | MOTOR_ST_CAN_ONLINE | MOTOR_ST_ENC_OK)
#define IDLE_CAN_TIMEOUT_STATUS (MOTOR_ST_CAN_ONLINE | MOTOR_ST_ENC_OK | MOTOR_ST_FAULT)

static void push_hb(uint8_t id, uint8_t st, uint32_t tick)
{
    uint8_t d[1] = { st };
    stub_rx_push(CAN_COB(CAN_FUNC_HB, id), d, 1, tick);
}

static void push_tpdo(uint8_t id, uint16_t status, int32_t pos, int16_t vel_raw, uint32_t tick)
{
    uint8_t d[8];
    can_put_u16(d, status);
    can_put_i32(&d[2], pos);
    can_put_i16(&d[6], vel_raw);
    stub_rx_push(CAN_COB(CAN_FUNC_TPDO1, id), d, 8, tick);
}

static void push_sync_ack(uint8_t node, uint8_t group, uint16_t seq, uint8_t status)
{
    uint8_t d[4];
    d[0] = group;
    can_put_u16(&d[1], seq);
    d[3] = status;
    stub_rx_push(CAN_COB(CAN_FUNC_SYNC_ACK, node), d, 4, stub_now());
}

static void prep_node(uint8_t id)
{
    CanNode *n = CanMaster_Find(&m, id);
    n->state = CAN_NODE_OP;
    n->nmt_state = CAN_NODE_OP;
    n->mode_probed = 1u;
    n->pos_mode = CAN_POS_CONT;
    n->ver_probed = 1u;
    n->proto_ver = id <= 2u ? MOTOR_PROTO_V15 : MOTOR_PROTO_V14;
    n->sync_cap_probed = 1u;
    n->profile_set = 1u;
    n->group_cfg_done = 1u;
    n->group_mode_done = 1u;
    n->group_id = 1u;
    n->position_epoch = 1u;
    n->have_pos = 1u;
    n->pos_cont_mdeg = 0;
    n->pos_mdeg = 0;
    n->vel_dps = 0.0f;
    n->hb_count = 1u;
    n->last_hb_ms = stub_now();
    n->last_fb_ms = stub_now();
    n->last_hb_valid = 1u;
    n->last_fb_valid = 1u;
    n->hb_stale = 0u;
    n->fb_stale = 0u;
    n->status_word = HEALTHY_STATUS;
    n->fault_code = 0u;
    n->ctrl_active = 0u;
    n->rpdo_submit_count = 0u;
}

static void test_sync_ack(void *ctx, CanNode *n, uint8_t group, uint16_t seq, uint8_t status)
{
    (void)ctx;
    CanGroup_OnSyncAck(&g, n, group, seq, status);
}

static void setup_all(void)
{
    const CanMasterCallbacks cb = { 0, 0, 0, test_sync_ack };
    /* Heartbeat supervision is disabled here; feedback timeout stays active. */
    CanNodeConfig cfg[4] = {
        { 1, "n1", 0, 10, 10, 0, 100, 0, 0xFF, 0 },
        { 2, "n2", 0, 10, 10, 0, 100, 0, 0xFF, 0 },
        { 3, "n3", 0, 10, 10, 0, 100, 0, 0xFF, 0 },
        { 4, "n4", 0, 10, 10, 0, 100, 0, 0xFF, 0 },
    };
    uint8_t members[2] = { 1u, 2u };
    uint8_t i;

    stub_port_reset();
    CHECK(CanMaster_Init(&m, &(CanPortConfig){0}, cfg, 4u, &cb, 0) == 0);
    CHECK(CanGroup_Init(&g, &m, 1u, members, 2u));
    g.cfg_mask = 0x03u;
    g.unsupported_mask = 0u;
    g.state = CAN_GROUP_IDLE;
    g.fault_latched = 0u;
    g.reset_pending = 0u;
    for (i = 0; i < 4u; i++) prep_node((uint8_t)(i + 1u));
    CHECK(Motion_Init(&m, &g) == 0);
    stub_tx_clear();
}

static void ack_pending_sdo(void)
{
    uint8_t i;
    for (i = 0; i < CAN_MASTER_SDO_DEPTH; i++) {
        CanSdoReq *r = &m.sdo[i];
        uint8_t resp[8] = { 0 };
        if (!r->in_use || !r->sent) continue;
        can_put_u16(&resp[1], r->index);
        resp[3] = r->sub;
        if (r->write) {
            resp[0] = CAN_SDO_WRITE_ACK;
            if(r->node==reject_accel_node && r->index==MOTOR_OD_MAX_ACCEL) {
                resp[0]=CAN_SDO_ABORT;can_put_u32(resp+4,CAN_ABORT_RANGE);
            }
        } else if (r->index == MOTOR_OD_POS_MODE) {
            resp[0] = CAN_SDO_READ_RESP_1;
            resp[4] = MOTOR_POSMODE_CONT;
        } else if (r->index == MOTOR_OD_SYNC_CAP) {
            resp[0] = CAN_SDO_READ_RESP_1;
            resp[4] = 0u;
        } else if (r->index == MOTOR_OD_IDENTITY) {
            resp[0] = CAN_SDO_READ_RESP_4;
            can_put_u32(&resp[4], 0x00010001u);
        } else {
            resp[0] = CAN_SDO_READ_RESP_4;
        }
        stub_rx_push(CAN_COB(CAN_FUNC_TSDO, r->node), resp, 8, stub_now());
    }
}

static void configure_all(void)
{
    uint8_t k;
    for (k = 0; k < 40u; k++) {
        Motion_Task(stub_now());
        CanMaster_Task(&m, stub_now());
        ack_pending_sdo();
        CanMaster_Task(&m, stub_now());
        ack_pending_sdo();
        CanMaster_Task(&m, stub_now());
        stub_advance(1u);
    }
    CHECK(Motion_NodeConfigured(1u));
    CHECK(Motion_NodeConfigured(2u));
    CHECK(Motion_NodeConfigured(3u));
    CHECK(Motion_NodeConfigured(4u));
    stub_tx_clear();
}

static void set_node_pos(uint8_t id, int32_t pos)
{
    CanNode *n = CanMaster_Find(&m, id);
    n->pos_cont_mdeg = pos;
    n->pos_mdeg = pos;
    n->have_pos = 1u;
    n->last_fb_ms = stub_now();
    n->last_fb_valid = 1u;
    n->fb_stale = 0u;
    n->vel_dps = 0.0f;
}

static int zero_all(void)
{
    return Motion_SetZero(MOTION_AXIS_MASK);
}

static void run_once(void)
{
    CanMaster_Task(&m, stub_now());
    CanGroup_Task(&g, stub_now());
    Motion_Task(stub_now());
}

static MotionState state_now(MotionStatus *st)
{
    (void)Motion_GetStatus(st);
    return st->state;
}

static int has_rpdo_cmd(uint8_t id, uint8_t cmd)
{
    uint32_t i;
    for (i = 0; i < stub_tx_count(); i++) {
        const CanFrame *f = stub_tx_at(i);
        if (f->id == CAN_COB(CAN_FUNC_RPDO1, id) && f->dlc >= 1u &&
            f->data[0] == cmd) return 1;
    }
    return 0;
}

static int any_set_angle(void)
{
    uint32_t i;
    for (i = 0; i < stub_tx_count(); i++) {
        const CanFrame *f = stub_tx_at(i);
        if (CAN_COB_FUNC(f->id) == CAN_FUNC_RPDO1 && f->dlc >= 1u &&
            f->data[0] == MOTOR_CMD_SET_ANGLE) return 1;
    }
    return 0;
}

static uint32_t count_rpdo_cmd(uint8_t id, uint8_t cmd)
{
    uint32_t i, n = 0;
    for (i = 0; i < stub_tx_count(); i++) {
        const CanFrame *f = stub_tx_at(i);
        if (f->id == CAN_COB(CAN_FUNC_RPDO1, id) && f->dlc >= 1u &&
            f->data[0] == cmd) n++;
    }
    return n;
}

static int tx_has_stage(uint8_t id, uint16_t seq)
{
    uint32_t i;
    for (i = 0; i < stub_tx_count(); i++) {
        const CanFrame *f = stub_tx_at(i);
        if (f->id == CAN_COB(CAN_FUNC_RPDO1, id) && f->dlc >= 8u &&
            f->data[0] == MOTOR_CMD_MOVE &&
            (f->data[7] & MOTOR_FLAG_STAGE_SYNC) &&
            can_get_u16(&f->data[5]) == seq) return 1;
    }
    return 0;
}

/* Y/Z: drive enable confirmation and target submission.
   X: group target is staged; group state is advanced separately. */
static void pump_until_running(uint8_t mask)
{
    uint8_t k;
    for (k = 0; k < 30u; k++) {
        MotionStatus st;
        uint8_t i;
        run_once();
        if (Motion_GetStatus(&st) == 0 &&
            (st.state == MOTION_STATE_RUNNING ||
             st.state == MOTION_STATE_SETTLING ||
             st.state == MOTION_STATE_DONE)) return;

        /* Keep freshness for enable confirmation; position stays current. */
        for (i = 0; i < 4u; i++) {
            CanNode *n = CanMaster_Find(&m, (uint8_t)(i + 1u));
            uint8_t axis = (i <= 1u) ? MOTION_AXIS_X :
                           (i == 2u) ? MOTION_AXIS_Y : MOTION_AXIS_Z;
            if (!(mask & axis)) continue;
            if (i <= 1u) continue;
            push_tpdo((uint8_t)(i + 1u), ENABLED_MASK, n->pos_cont_mdeg, 0, stub_now() + 1u);
        }
        stub_advance(1u);
    }
}

static void drive_group_running(void)
{
    uint8_t k;
    for (k = 0; k < 80u; k++) {
        run_once();
        if (g.state == CAN_GROUP_PREPARING) {
            push_sync_ack(1u, g.group_id, g.seq, MOTOR_SYNC_ACK_READY);
            push_sync_ack(2u, g.group_id, g.seq, MOTOR_SYNC_ACK_READY);
        } else if (g.state == CAN_GROUP_COMMITTING) {
            if (!g.startup_pending) {
                push_sync_ack(1u, g.group_id, g.seq, MOTOR_SYNC_ACK_COMMITTED);
                push_sync_ack(2u, g.group_id, g.seq, MOTOR_SYNC_ACK_COMMITTED);
            } else {
                /* new TPDO after COMMITTED; old preload is not runtime proof */
                CanNode *a = CanMaster_Find(&m, 1u);
                CanNode *b = CanMaster_Find(&m, 2u);
                if (a) push_tpdo(1u, HEALTHY_STATUS, a->pos_cont_mdeg, 0, stub_now());
                if (b) push_tpdo(2u, HEALTHY_STATUS, b->pos_cont_mdeg, 0, stub_now());
            }
        } else if (g.state == CAN_GROUP_RUNNING || g.state == CAN_GROUP_COMPLETE) {
            return;
        }
        stub_advance(2u);
    }
}

static void push_target_feedback(uint8_t mask)
{
    MotionStatus st;
    (void)Motion_GetStatus(&st);
    if (mask & MOTION_AXIS_X) {
        push_tpdo(1u, HEALTHY_STATUS, st.target_mdeg[0], 0, stub_now());
        push_tpdo(2u, HEALTHY_STATUS, st.target_mdeg[1], 0, stub_now());
    }
    if (mask & MOTION_AXIS_Y)
        push_tpdo(3u, HEALTHY_STATUS, st.target_mdeg[2], 0, stub_now());
    if (mask & MOTION_AXIS_Z)
        push_tpdo(4u, HEALTHY_STATUS, st.target_mdeg[3], 0, stub_now());
}

static void pump_until_started(uint8_t mask)
{
    uint8_t k;
    MotionStatus st;
    pump_until_running(mask);
    if (mask & MOTION_AXIS_X) drive_group_running();
    for (k = 0; k < 20u; k++) {
        run_once();
        if (Motion_GetStatus(&st) == 0 &&
            (st.started_mask & mask) == mask) return;
    }
}

static void drive_to_done(uint8_t mask)
{
    uint8_t k;
    pump_until_running(mask);
    if (mask & MOTION_AXIS_X) drive_group_running();
    for (k = 0; k < 20u; k++) {
        MotionStatus st;
        push_target_feedback(mask);
        stub_advance(60u);
        run_once();
        if (Motion_GetStatus(&st) == 0 && st.state == MOTION_STATE_DONE) return;
    }
}

/* ------------------------------------------------------------------------- */
/* 1. mm mapping / direction / independent origins / range / int32 bounds    */
/* ------------------------------------------------------------------------- */
static void test_mapping_and_validation(void)
{
    MotionRequest req;
    MotionStatus st;
    uint32_t id0;

    setup_all();
    configure_all();
    set_node_pos(1u, 100000);
    set_node_pos(2u, 200000);
    set_node_pos(3u, 300000);
    set_node_pos(4u, 400000);
    CHECK(zero_all() == MOTION_OK);

    memset(&req, 0, sizeof(req));
    req.axis_mask = MOTION_AXIS_MASK;
    req.x_mm = 10.0;
    req.y_mm = 20.0;
    req.z_mm = -5.0;
    CHECK(Motion_Submit(&req, &id0) == MOTION_OK);
    CHECK(id0 >= 1u);
    CHECK(Motion_GetStatus(&st) == 0);
    CHECK(st.target_mdeg[0] == 100000 - 450000);
    CHECK(st.target_mdeg[1] == 200000 - 450000);
    CHECK(st.target_mdeg[2] == 300000 - 900000);
    CHECK(st.target_mdeg[3] == 400000 - 900000);
    CHECK(fabs(st.target_mm[0] - 10.0) < 1e-9);
    CHECK(fabs(st.target_mm[2] + 5.0) < 1e-9);
    CHECK(Motion_IsActive() == 1u);
    CHECK(Motion_Stop() == MOTION_OK);
    CHECK(Motion_GetStatus(&st) == 0 && st.state == MOTION_STATE_CANCELLED);

    /* 参数边界独立验证; 取消后的恢复门禁由专门用例覆盖。 */
    setup_all();
    configure_all();
    CHECK(zero_all() == MOTION_OK);
    memset(&req, 0, sizeof(req));
    req.axis_mask = MOTION_AXIS_X;
    req.x_mm = -1.0;
    CHECK(Motion_Submit(&req, 0) == MOTION_ERR_PARAM);
    req.axis_mask = MOTION_AXIS_Z;
    req.z_mm = 10000.1;
    CHECK(Motion_Submit(&req, 0) == MOTION_ERR_PARAM);
    req.axis_mask = 0u;
    CHECK(Motion_Submit(&req, 0) == MOTION_ERR_PARAM);
    req.axis_mask = MOTION_AXIS_Y;
    req.y_mm = 10.0;
    req.timeout_ms = 3600001u;
    CHECK(Motion_Submit(&req, 0) == MOTION_ERR_PARAM);

    /* int32 overflow: Z origin near upper bound plus 1 mm must be rejected. */
    set_node_pos(4u, INT32_MAX - 1000);
    CHECK(Motion_SetZero(MOTION_AXIS_Z) == MOTION_OK);
    memset(&req, 0, sizeof(req));
    req.axis_mask = MOTION_AXIS_Z;
    req.z_mm = 1.0;
    CHECK(Motion_Submit(&req, 0) == MOTION_ERR_PARAM);
}

/* ------------------------------------------------------------------------- */
/* 2. offline / stale feedback / no zero / fault => reject, no SET_ANGLE      */
/* ------------------------------------------------------------------------- */
static void test_reject_before_motion(void)
{
    MotionRequest req;
    MotionStatus st;
    CanNode *n3;
    uint32_t id0;

    setup_all();
    configure_all();
    set_node_pos(1u, 0);
    set_node_pos(2u, 0);
    set_node_pos(3u, 0);
    set_node_pos(4u, 0);
    CHECK(zero_all() == MOTION_OK);

    memset(&req, 0, sizeof(req));
    req.axis_mask = MOTION_AXIS_MASK;
    req.x_mm = 1.0; req.y_mm = 1.0; req.z_mm = 1.0;

    n3 = CanMaster_Find(&m, 3u);
    n3->state = CAN_NODE_OFFLINE;
    stub_tx_clear();
    (void)Motion_GetStatus(&st);
    id0 = st.request_id;
    CHECK(Motion_Submit(&req, 0) == MOTION_ERR_NOT_READY);
    CHECK(Motion_GetStatus(&st) == 0 && st.request_id == id0);
    CHECK(!any_set_angle());
    n3->state = CAN_NODE_OP;

    n3->last_fb_ms = stub_now() - 1000u;
    CHECK(Motion_Submit(&req, 0) == MOTION_ERR_NOT_READY);
    n3->last_fb_ms = stub_now();

    n3->fault_code = MOTOR_FAULT_POS_ERR;
    CHECK(Motion_Submit(&req, 0) == MOTION_ERR_NOT_READY);
    n3->fault_code = 0;

    /* No zero: whole request rejected. */
    setup_all();
    configure_all();
    set_node_pos(1u, 0); set_node_pos(2u, 0);
    set_node_pos(3u, 0); set_node_pos(4u, 0);
    CHECK(Motion_Submit(&req, 0) == MOTION_ERR_NOT_READY);
    CHECK(!any_set_angle());

    /* Zero must validate all selected axes before committing any origin. */
    CanMaster_Find(&m, 3u)->vel_dps = 10.0f;
    CHECK(Motion_SetZero(MOTION_AXIS_MASK) == MOTION_ERR_NOT_READY);
    CHECK(Motion_GetStatus(&st) == 0 && st.zero_valid_mask == 0u);
    CanMaster_Find(&m, 3u)->vel_dps = 0.0f;

    /* Busy: new request must not overwrite the old target. */
    CHECK(zero_all() == MOTION_OK);
    req.axis_mask = MOTION_AXIS_Y;
    req.y_mm = 3.0;
    CHECK(Motion_Submit(&req, &id0) == MOTION_OK);
    CHECK(Motion_GetStatus(&st) == 0);
    {
        int32_t old_target = st.target_mdeg[2];
        uint32_t old_id = st.request_id;
        MotionRequest req2 = req;
        req2.y_mm = 9.0;
        CHECK(Motion_Submit(&req2, 0) == MOTION_ERR_BUSY);
        CHECK(Motion_GetStatus(&st) == 0);
        CHECK(st.request_id == old_id);
        CHECK(st.target_mdeg[2] == old_target);
    }
    CHECK(Motion_Stop() == MOTION_OK);
}

/* ------------------------------------------------------------------------- */
/* 3. Y/Z must enable and wait for fresh feedback before target; failure     */
/*    must not start remaining axes.                                         */
/* ------------------------------------------------------------------------- */
static void test_enable_before_target_and_failure(void)
{
    MotionRequest req;
    MotionStatus st;

    setup_all();
    configure_all();
    set_node_pos(1u, 0); set_node_pos(2u, 0);
    set_node_pos(3u, 0); set_node_pos(4u, 0);
    CHECK(zero_all() == MOTION_OK);

    memset(&req, 0, sizeof(req));
    req.axis_mask = MOTION_AXIS_Y | MOTION_AXIS_Z;
    req.y_mm = 5.0;
    req.z_mm = -5.0;
    req.timeout_ms = 5000u;
    CHECK(Motion_Submit(&req, 0) == MOTION_OK);

    /* ENABLE is queued; no target may appear before enable confirmation. */
    run_once();
    run_once();
    CHECK(!has_rpdo_cmd(3u, MOTOR_CMD_SET_ANGLE));
    CHECK(!has_rpdo_cmd(4u, MOTOR_CMD_SET_ANGLE));

    drive_to_done(MOTION_AXIS_Y | MOTION_AXIS_Z);
    CHECK(state_now(&st) == MOTION_STATE_DONE);

    /* Never confirm enable (only ENC_OK, no ENABLED/PID) => FAULT, no target. */
    setup_all();
    configure_all();
    set_node_pos(3u, 0);
    CHECK(Motion_SetZero(MOTION_AXIS_Y) == MOTION_OK);
    memset(&req, 0, sizeof(req));
    req.axis_mask = MOTION_AXIS_Y;
    req.y_mm = 2.0;
    req.timeout_ms = 5000u;
    CHECK(Motion_Submit(&req, 0) == MOTION_OK);
    stub_tx_clear();
    {
        uint8_t k;
        for (k = 0; k < 40u; k++) {
            push_tpdo(3u, MOTOR_ST_ENC_OK, 0, 0, stub_now());
            run_once();
            stub_advance(100u);
            if (Motion_GetStatus(&st) == 0 && st.state == MOTION_STATE_FAULT) break;
        }
    }
    CHECK(Motion_GetStatus(&st) == 0);
    CHECK(st.state == MOTION_STATE_FAULT);
    CHECK(st.fault == MOTION_FAULT_ENABLE);
    CHECK(!any_set_angle());
}

/* ------------------------------------------------------------------------- */
/* 4. X done while Y/Z still moving => request remains busy.                 */
/* ------------------------------------------------------------------------- */
static void test_x_done_yz_still_busy(void)
{
    MotionRequest req;
    MotionStatus st;
    uint8_t k;

    setup_all();
    configure_all();
    set_node_pos(1u, 100000); set_node_pos(2u, 100000);
    set_node_pos(3u, 100000); set_node_pos(4u, 100000);
    CHECK(zero_all() == MOTION_OK);

    memset(&req, 0, sizeof(req));
    req.axis_mask = MOTION_AXIS_MASK;
    req.x_mm = 5.0;
    req.y_mm = 5.0;
    req.z_mm = 5.0;
    req.timeout_ms = 10000u;
    CHECK(Motion_Submit(&req, 0) == MOTION_OK);

    pump_until_running(MOTION_AXIS_MASK);
    drive_group_running();
    for (k = 0; k < 3u; k++) run_once();

    /* X in position; Y/Z remain at origin (far from target). */
    for (k = 0; k < 4u; k++) {
        push_target_feedback(MOTION_AXIS_X);
        push_tpdo(3u, HEALTHY_STATUS, 100000, 0, stub_now());
        push_tpdo(4u, HEALTHY_STATUS, 100000, 0, stub_now());
        stub_advance(60u);
        run_once();
    }
    CHECK(Motion_GetStatus(&st) == 0);
    CHECK(st.state != MOTION_STATE_DONE);
    CHECK(st.inpos_mask & MOTION_AXIS_X);
    CHECK(!(st.inpos_mask & MOTION_AXIS_Y));
    CHECK(!(st.inpos_mask & MOTION_AXIS_Z));

    for (k = 0; k < 8u; k++) {
        push_target_feedback(MOTION_AXIS_MASK);
        stub_advance(60u);
        run_once();
        if (Motion_GetStatus(&st) == 0 && st.state == MOTION_STATE_DONE) break;
    }
    CHECK(Motion_GetStatus(&st) == 0);
    CHECK(st.state == MOTION_STATE_DONE);
    CHECK(st.inpos_mask == MOTION_AXIS_MASK);
}

/* ------------------------------------------------------------------------- */
/* 5. Pre-submit TPDO and repeated Task calls must not complete the request. */
/* ------------------------------------------------------------------------- */
static void test_stale_feedback_does_not_complete(void)
{
    MotionRequest req;
    MotionStatus st;
    uint8_t k;

    setup_all();
    configure_all();
    set_node_pos(3u, 0);
    CHECK(Motion_SetZero(MOTION_AXIS_Y) == MOTION_OK);

    memset(&req, 0, sizeof(req));
    req.axis_mask = MOTION_AXIS_Y;
    req.y_mm = 4.0;
    req.timeout_ms = 10000u;
    CHECK(Motion_Submit(&req, 0) == MOTION_OK);

    /* "Target position" feedback before target submission must not complete. */
    push_tpdo(3u, HEALTHY_STATUS, -720000, 0, stub_now());
    push_tpdo(3u, HEALTHY_STATUS, -720000, 0, stub_now());
    run_once();

    pump_until_running(MOTION_AXIS_Y);
    CHECK(Motion_GetStatus(&st) == 0 && st.state == MOTION_STATE_RUNNING);

    /* Refresh non-target feedback but never target feedback: repeated Task
       calls must not accumulate a stable window. */
    for (k = 0; k < 30u; k++) {
        push_tpdo(3u, HEALTHY_STATUS, 0, 0, stub_now());
        stub_advance(10u);
        run_once();
    }
    CHECK(Motion_GetStatus(&st) == 0);
    CHECK(st.state != MOTION_STATE_DONE);

    for (k = 0; k < 8u; k++) {
        push_target_feedback(MOTION_AXIS_Y);
        stub_advance(60u);
        run_once();
        if (Motion_GetStatus(&st) == 0 && st.state == MOTION_STATE_DONE) break;
    }
    CHECK(state_now(&st) == MOTION_STATE_DONE);
}

/* ------------------------------------------------------------------------- */
/* 6. Manual arbitration / STOP / late feedback must not revive old motion.  */
/* ------------------------------------------------------------------------- */
static void test_arbitration_stop_and_late_feedback(void)
{
    MotionRequest req;
    MotionStatus st;
    uint32_t id1;
    uint8_t k;

    setup_all();
    configure_all();
    set_node_pos(3u, 0);
    CHECK(Motion_SetZero(MOTION_AXIS_Y) == MOTION_OK);

    memset(&req, 0, sizeof(req));
    req.axis_mask = MOTION_AXIS_Y;
    req.y_mm = 5.0;
    req.timeout_ms = 10000u;
    CHECK(Motion_Submit(&req, &id1) == MOTION_OK);
    CHECK(Motion_NodeIsParticipating(3u) == 1u);
    CHECK(Motion_ManualMotionAllowed(3u) == 0u);
    CHECK(Motion_ManualSdoAllowed(3u) == 0u);
    CHECK(Motion_ManualMotionAllowed(1u) == 1u);
    CHECK(Motion_IsAxisBusy(MOTION_AXIS_Y) == 1u);
    CHECK(Motion_IsAxisBusy(MOTION_AXIS_X) == 0u);

    drive_to_done(MOTION_AXIS_Y);
    CHECK(state_now(&st) == MOTION_STATE_DONE);

    /* New request after DONE; STOP cancels and late feedback cannot revive. */
    req.y_mm = 6.0;
    CHECK(Motion_Submit(&req, &id1) == MOTION_OK);
    pump_until_running(MOTION_AXIS_Y);
    CHECK(Motion_Stop() == MOTION_OK);
    CHECK(Motion_GetStatus(&st) == 0 && st.state == MOTION_STATE_CANCELLED);
    for (k = 0; k < 5u; k++) {
        MotionStatus st2;
        push_target_feedback(MOTION_AXIS_Y);
        stub_advance(60u);
        run_once();
        CHECK(Motion_GetStatus(&st2) == 0);
        CHECK(st2.state == MOTION_STATE_CANCELLED);
    }
    CHECK(Motion_ClearFault() == MOTION_OK);
    CHECK(Motion_GetStatus(&st) == 0 && st.state == MOTION_STATE_IDLE);
}

/* ------------------------------------------------------------------------- */
/* 6b. A new request must not resurrect the previous request's target.       */
/* ------------------------------------------------------------------------- */
static void test_new_request_does_not_resurrect_old_target(void)
{
    MotionRequest req;
    MotionStatus st;
    int32_t old_target;
    uint32_t i;
    int saw_new = 0, saw_old = 0;

    setup_all();
    configure_all();
    set_node_pos(3u, 0);
    CHECK(Motion_SetZero(MOTION_AXIS_Y) == MOTION_OK);

    memset(&req, 0, sizeof(req));
    req.axis_mask = MOTION_AXIS_Y;
    req.y_mm = 5.0;
    req.timeout_ms = 10000u;
    CHECK(Motion_Submit(&req, 0) == MOTION_OK);
    drive_to_done(MOTION_AXIS_Y);
    CHECK(Motion_GetStatus(&st) == 0 && st.state == MOTION_STATE_DONE);
    old_target = st.target_mdeg[2];

    stub_tx_clear();
    req.y_mm = 9.0;
    CHECK(Motion_Submit(&req, 0) == MOTION_OK);
    pump_until_running(MOTION_AXIS_Y);
    for (i = 0; i < 4u; i++) run_once();

    CHECK(Motion_GetStatus(&st) == 0);
    for (i = 0; i < stub_tx_count(); i++) {
        const CanFrame *f = stub_tx_at(i);
        if (f->id == CAN_COB(CAN_FUNC_RPDO1, 3u) && f->dlc >= 5u &&
            f->data[0] == MOTOR_CMD_SET_ANGLE) {
            int32_t t = can_get_i32(&f->data[1]);
            if (t == old_target) saw_old = 1;
            if (t == st.target_mdeg[2]) saw_new = 1;
        }
    }
    CHECK(!saw_old);
    CHECK(saw_new);
    CHECK(Motion_Stop() == MOTION_OK);
}

/* ------------------------------------------------------------------------- */
/* 7. Node fault / Bus-Off cancels the request and stops all participants.   */
/* ------------------------------------------------------------------------- */
static void test_fault_and_busoff_cancel(void)
{
    MotionRequest req;
    MotionStatus st;

    setup_all();
    configure_all();
    set_node_pos(3u, 0); set_node_pos(4u, 0);
    CHECK(Motion_SetZero(MOTION_AXIS_Y | MOTION_AXIS_Z) == MOTION_OK);

    memset(&req, 0, sizeof(req));
    req.axis_mask = MOTION_AXIS_Y | MOTION_AXIS_Z;
    req.y_mm = 5.0; req.z_mm = 5.0;
    req.timeout_ms = 10000u;
    CHECK(Motion_Submit(&req, 0) == MOTION_OK);
    pump_until_running(MOTION_AXIS_Y | MOTION_AXIS_Z);
    CHECK(state_now(&st) == MOTION_STATE_RUNNING);

    CanMaster_Find(&m, 3u)->fault_code = MOTOR_FAULT_POS_ERR;
    stub_tx_clear();
    run_once();
    CHECK(Motion_GetStatus(&st) == 0 && st.state == MOTION_STATE_FAULT);
    CHECK(st.fault == MOTION_FAULT_NODE);
    CanMaster_Task(&m, stub_now());
    CHECK(has_rpdo_cmd(3u, MOTOR_CMD_DISABLE));
    CHECK(has_rpdo_cmd(4u, MOTOR_CMD_DISABLE));

    setup_all();
    configure_all();
    set_node_pos(3u, 0);
    CHECK(Motion_SetZero(MOTION_AXIS_Y) == MOTION_OK);
    memset(&req, 0, sizeof(req));
    req.axis_mask = MOTION_AXIS_Y;
    req.y_mm = 5.0;
    req.timeout_ms = 10000u;
    CHECK(Motion_Submit(&req, 0) == MOTION_OK);
    pump_until_running(MOTION_AXIS_Y);
    stub_set_bus_off(1);
    run_once();
    CHECK(Motion_GetStatus(&st) == 0 && st.state == MOTION_STATE_FAULT);
    CHECK(st.fault == MOTION_FAULT_BUSOFF);
}

/* ------------------------------------------------------------------------- */
/* 8. BOOTUP->OP in one batch invalidates zero; feedback alone cannot heal.  */
/* ------------------------------------------------------------------------- */
static void test_bootup_invalidates_zero(void)
{
    MotionRequest req;
    MotionStatus st;
    uint8_t k;

    setup_all();
    configure_all();
    set_node_pos(3u, 1000);
    CHECK(Motion_SetZero(MOTION_AXIS_MASK) == MOTION_OK);
    CHECK(Motion_GetStatus(&st) == 0);
    CHECK(st.zero_valid_mask == MOTION_AXIS_MASK);

    memset(&req, 0, sizeof(req));
    req.axis_mask = MOTION_AXIS_Y;
    req.y_mm = 3.0;
    req.timeout_ms = 10000u;
    CHECK(Motion_Submit(&req, 0) == MOTION_OK);

    /* BOOTUP followed by OP in the same Task batch must still be detected. */
    push_hb(3u, CAN_ST_BOOTUP, stub_now());
    push_hb(3u, CAN_ST_OPERATIONAL, stub_now());
    CanMaster_Task(&m, stub_now());
    run_once();

    CHECK(Motion_GetStatus(&st) == 0);
    CHECK(st.state == MOTION_STATE_FAULT);
    CHECK(st.fault == MOTION_FAULT_RESTART);
    CHECK(!(st.zero_valid_mask & MOTION_AXIS_Y));

    /* Fresh feedback alone must not restore zero_valid. */
    for (k = 0; k < 2u; k++) {
        push_tpdo(3u, HEALTHY_STATUS, 1000, 0, stub_now());
        run_once();
    }
    CHECK(Motion_GetStatus(&st) == 0);
    CHECK(!(st.zero_valid_mask & MOTION_AXIS_Y));

    /* Simulate completed post-reboot handshake; still needs explicit re-zero. */
    {
        CanNode *ny = CanMaster_Find(&m, 3u);
        ny->mode_probed = 1u;
        ny->pos_mode = CAN_POS_CONT;
        ny->ver_probed = 1u;
        ny->proto_ver = MOTOR_PROTO_V14;
        ny->status_word = HEALTHY_STATUS;
        ny->state = CAN_NODE_OP;
        ny->nmt_state = CAN_NODE_OP;
    }
    /* Explicit recovery is required before idle reconfiguration runs again. */
    CHECK(Motion_ClearFault() == MOTION_OK);
    configure_all();
    CHECK(Motion_SetZero(MOTION_AXIS_Y) == MOTION_OK);
    CHECK(Motion_GetStatus(&st) == 0 && (st.zero_valid_mask & MOTION_AXIS_Y));
}

/* ------------------------------------------------------------------------- */
/* 9. Single-axis masks must not require unselected axes to be online.       */
/* ------------------------------------------------------------------------- */
static void test_single_axis_masks(void)
{
    MotionRequest req;
    MotionStatus st;

    setup_all();
    configure_all();
    set_node_pos(3u, 0);
    CHECK(Motion_SetZero(MOTION_AXIS_Y) == MOTION_OK);

    CanMaster_Find(&m, 1u)->state = CAN_NODE_OFFLINE;
    CanMaster_Find(&m, 2u)->state = CAN_NODE_OFFLINE;
    CanMaster_Find(&m, 4u)->state = CAN_NODE_OFFLINE;

    memset(&req, 0, sizeof(req));
    req.axis_mask = MOTION_AXIS_Y;
    req.y_mm = 2.0;
    req.timeout_ms = 10000u;
    CHECK(Motion_Submit(&req, 0) == MOTION_OK);
    drive_to_done(MOTION_AXIS_Y);
    CHECK(state_now(&st) == MOTION_STATE_DONE);

    /* X-only with Y/Z offline. */
    setup_all();
    configure_all();
    set_node_pos(1u, 0); set_node_pos(2u, 0);
    CHECK(Motion_SetZero(MOTION_AXIS_X) == MOTION_OK);
    CanMaster_Find(&m, 3u)->state = CAN_NODE_OFFLINE;
    CanMaster_Find(&m, 4u)->state = CAN_NODE_OFFLINE;
    memset(&req, 0, sizeof(req));
    req.axis_mask = MOTION_AXIS_X;
    req.x_mm = 2.0;
    req.timeout_ms = 10000u;
    CHECK(Motion_Submit(&req, 0) == MOTION_OK);
    drive_to_done(MOTION_AXIS_X);
    CHECK(state_now(&st) == MOTION_STATE_DONE);
}

/* ------------------------------------------------------------------------- */
/* 10. tick second half / wrap: stable window and deadlines.                 */
/* ------------------------------------------------------------------------- */
static void test_tick_wrap(void)
{
    MotionRequest req;
    MotionStatus st;
    uint8_t k;

    setup_all();
    configure_all();
    set_node_pos(3u, 0);
    CHECK(Motion_SetZero(MOTION_AXIS_Y) == MOTION_OK);

    stub_set_tick(0xFFFFFF00u);
    /* Last frame must also be near the wrap point before the new frame. */
    {
        CanNode *n3 = CanMaster_Find(&m, 3u);
        n3->last_fb_ms = 0xFFFFFEC0u;
        n3->last_fb_valid = 1u;
    }
    push_tpdo(3u, HEALTHY_STATUS, 0, 0, 0xFFFFFF00u);
    run_once();
    memset(&req, 0, sizeof(req));
    req.axis_mask = MOTION_AXIS_Y;
    req.y_mm = 5.0;
    req.timeout_ms = 5000u;
    CHECK(Motion_Submit(&req, 0) == MOTION_OK);

    pump_until_running(MOTION_AXIS_Y);
    for (k = 0; k < 8u; k++) {
        push_target_feedback(MOTION_AXIS_Y);
        stub_advance(0x40u);
        run_once();
        if (Motion_GetStatus(&st) == 0 && st.state == MOTION_STATE_DONE) break;
    }
    CHECK(Motion_GetStatus(&st) == 0 && st.state == MOTION_STATE_DONE);
}

/* ------------------------------------------------------------------------- */
/* R1: WRAP is not supported for linear mm targets; whole request rejected.  */
/* ------------------------------------------------------------------------- */
static void test_r1_wrap_rejected(void)
{
    MotionRequest req;
    MotionStatus st;

    setup_all();
    configure_all();
    set_node_pos(1u, 0); set_node_pos(2u, 0);
    set_node_pos(3u, 0); set_node_pos(4u, 0);
    CHECK(zero_all() == MOTION_OK);

    CanMaster_Find(&m, 2u)->pos_mode = CAN_POS_WRAP;
    memset(&req, 0, sizeof(req));
    req.axis_mask = MOTION_AXIS_MASK;
    req.x_mm = 1.0; req.y_mm = 1.0; req.z_mm = 1.0;
    stub_tx_clear();
    CHECK(Motion_Submit(&req, 0) == MOTION_ERR_NOT_READY);
    CHECK(!any_set_angle());
    CHECK(Motion_SetZero(MOTION_AXIS_MASK) == MOTION_ERR_NOT_READY);

    /* mode_pending must reject zero before any origin is written. */
    setup_all();
    configure_all();
    set_node_pos(3u, 0);
    CanMaster_Find(&m, 3u)->mode_pending = 1u;
    CHECK(Motion_SetZero(MOTION_AXIS_Y) == MOTION_ERR_NOT_READY);
    CHECK(Motion_GetStatus(&st) == 0 && !(st.zero_valid_mask & MOTION_AXIS_Y));
    CanMaster_Find(&m, 3u)->mode_pending = 0u;
}

/* ------------------------------------------------------------------------- */
/* R2: runtime health loss stops all selected axes immediately.              */
/* ------------------------------------------------------------------------- */
static void health_fault_case(uint16_t clear_bits)
{
    MotionRequest req;
    MotionStatus st;

    setup_all();
    configure_all();
    set_node_pos(3u, 0); set_node_pos(4u, 0);
    CHECK(Motion_SetZero(MOTION_AXIS_Y | MOTION_AXIS_Z) == MOTION_OK);
    memset(&req, 0, sizeof(req));
    req.axis_mask = MOTION_AXIS_Y | MOTION_AXIS_Z;
    req.y_mm = 5.0; req.z_mm = 5.0;
    req.timeout_ms = 10000u;
    CHECK(Motion_Submit(&req, 0) == MOTION_OK);
    pump_until_started(MOTION_AXIS_Y | MOTION_AXIS_Z);

    CanMaster_Find(&m, 3u)->status_word &= (uint16_t)~clear_bits;
    stub_tx_clear();
    Motion_Task(stub_now());
    CHECK(Motion_GetStatus(&st) == 0 && st.state == MOTION_STATE_FAULT);
    CHECK(st.fault == MOTION_FAULT_NODE);
    CanMaster_Task(&m, stub_now());
    CHECK(has_rpdo_cmd(3u, MOTOR_CMD_DISABLE));
    CHECK(has_rpdo_cmd(4u, MOTOR_CMD_DISABLE));
}

static void test_r2_runtime_health(void)
{
    health_fault_case(MOTOR_ST_ENC_OK);
    health_fault_case(MOTOR_ST_ENABLED);
    health_fault_case(MOTOR_ST_PID_ACTIVE);
}

static void test_r2_real_feedback_age(void)
{
    MotionRequest req;
    MotionStatus st;

    setup_all();
    configure_all();
    set_node_pos(3u, 0);
    CHECK(Motion_SetZero(MOTION_AXIS_Y) == MOTION_OK);
    memset(&req, 0, sizeof(req));
    req.axis_mask = MOTION_AXIS_Y;
    req.y_mm = 5.0;
    req.timeout_ms = 10000u;
    CHECK(Motion_Submit(&req, 0) == MOTION_OK);
    pump_until_started(MOTION_AXIS_Y);

    CanMaster_Find(&m, 3u)->last_fb_ms = stub_now() - 200u;
    CanMaster_Find(&m, 3u)->fb_stale = 0u;
    Motion_Task(stub_now());   /* no Master Task: flag not set yet */
    CHECK(Motion_GetStatus(&st) == 0);
    CHECK(st.state == MOTION_STATE_FAULT);
    CHECK(st.fault == MOTION_FAULT_FEEDBACK);
}

static void test_r2_read_sdo_does_not_block_stability(void)
{
    MotionRequest req;
    MotionStatus st;
    uint8_t k;

    setup_all();
    configure_all();
    set_node_pos(3u, 0);
    CHECK(Motion_SetZero(MOTION_AXIS_Y) == MOTION_OK);
    memset(&req, 0, sizeof(req));
    req.axis_mask = MOTION_AXIS_Y;
    req.y_mm = 5.0;
    req.timeout_ms = 10000u;
    CHECK(Motion_Submit(&req, 0) == MOTION_OK);
    pump_until_started(MOTION_AXIS_Y);

    CHECK(CanMaster_SdoRead(&m, 3u, MOTOR_OD_CURRENT_ANGLE, 0, 0, 0) == 0);
    run_once();
    CHECK(m.sdo_count > 0u);   /* read is in flight; must not block stability */

    for (k = 0; k < 8u; k++) {
        push_target_feedback(MOTION_AXIS_Y);
        stub_advance(60u);
        run_once();
        if (Motion_GetStatus(&st) == 0 && st.state == MOTION_STATE_DONE) break;
    }
    CHECK(Motion_GetStatus(&st) == 0 && st.state == MOTION_STATE_DONE);
}

/* ------------------------------------------------------------------------- */
/* R3: hidden multi-frame batches / same tick / HB must not fake in-position */
/* ------------------------------------------------------------------------- */
static void test_r3_batch_hidden_sample_resets(void)
{
    MotionRequest req;
    MotionStatus st;
    int32_t target;
    uint32_t base;

    setup_all();
    configure_all();
    set_node_pos(3u, 0);
    CHECK(Motion_SetZero(MOTION_AXIS_Y) == MOTION_OK);
    memset(&req, 0, sizeof(req));
    req.axis_mask = MOTION_AXIS_Y;
    req.y_mm = 4.0;
    req.timeout_ms = 10000u;
    CHECK(Motion_Submit(&req, 0) == MOTION_OK);
    pump_until_started(MOTION_AXIS_Y);
    CHECK(Motion_GetStatus(&st) == 0);
    target = st.target_mdeg[2];
    base = stub_now();

    push_tpdo(3u, HEALTHY_STATUS, target, 0, base);
    run_once();
    stub_advance(60u);

    /* One CAN batch contains a bad sample then a good sample: the hidden
       sample invalidates the old stable window. */
    push_tpdo(3u, HEALTHY_STATUS, target + 500000, 0, stub_now());
    push_tpdo(3u, HEALTHY_STATUS, target, 0, stub_now() + 1u);
    run_once();
    CHECK(Motion_GetStatus(&st) == 0);
    CHECK(st.state != MOTION_STATE_DONE);

    stub_advance(60u);
    push_tpdo(3u, HEALTHY_STATUS, target, 0, stub_now());
    run_once();
    stub_advance(60u);
    push_tpdo(3u, HEALTHY_STATUS, target, 0, stub_now());
    run_once();
    CHECK(Motion_GetStatus(&st) == 0 && st.state == MOTION_STATE_DONE);
}

static void test_r3_same_tick_duplicate_no_progress(void)
{
    MotionRequest req;
    MotionStatus st;
    int32_t target;

    setup_all();
    configure_all();
    set_node_pos(3u, 0);
    CHECK(Motion_SetZero(MOTION_AXIS_Y) == MOTION_OK);
    memset(&req, 0, sizeof(req));
    req.axis_mask = MOTION_AXIS_Y;
    req.y_mm = 4.0;
    req.timeout_ms = 10000u;
    CHECK(Motion_Submit(&req, 0) == MOTION_OK);
    pump_until_started(MOTION_AXIS_Y);
    CHECK(Motion_GetStatus(&st) == 0);
    target = st.target_mdeg[2];

    push_tpdo(3u, HEALTHY_STATUS, target, 0, stub_now());
    run_once();
    stub_advance(200u);
    push_tpdo(3u, HEALTHY_STATUS, target, 0, stub_now());
    push_tpdo(3u, HEALTHY_STATUS, target, 0, stub_now());
    run_once();
    CHECK(Motion_GetStatus(&st) == 0);
    CHECK(st.state != MOTION_STATE_DONE);
    CHECK(!(st.inpos_mask & MOTION_AXIS_Y));

    stub_advance(60u);
    push_tpdo(3u, HEALTHY_STATUS, target, 0, stub_now());
    run_once();
    stub_advance(60u);
    push_tpdo(3u, HEALTHY_STATUS, target, 0, stub_now());
    run_once();
    CHECK(Motion_GetStatus(&st) == 0 && st.state == MOTION_STATE_DONE);
}

static void test_r3_hb_does_not_refresh_feedback(void)
{
    MotionRequest req;
    MotionStatus st;

    setup_all();
    configure_all();
    set_node_pos(3u, 0);
    CHECK(Motion_SetZero(MOTION_AXIS_Y) == MOTION_OK);
    memset(&req, 0, sizeof(req));
    req.axis_mask = MOTION_AXIS_Y;
    req.y_mm = 5.0;
    req.timeout_ms = 10000u;
    CHECK(Motion_Submit(&req, 0) == MOTION_OK);
    pump_until_started(MOTION_AXIS_Y);

    CanMaster_Find(&m, 3u)->last_fb_ms = stub_now() - 200u;
    CanMaster_Find(&m, 3u)->fb_stale = 0u;
    push_hb(3u, CAN_ST_OPERATIONAL, stub_now());
    CanMaster_Task(&m, stub_now());
    Motion_Task(stub_now());
    CHECK(Motion_GetStatus(&st) == 0);
    CHECK(st.state == MOTION_STATE_FAULT);
    CHECK(st.fault == MOTION_FAULT_FEEDBACK);
}

/* ------------------------------------------------------------------------- */
/* R4: deadline wins over target/done; future RX tick is not stale.          */
/* ------------------------------------------------------------------------- */
static void test_r4_deadline_before_done(void)
{
    MotionRequest req;
    MotionStatus st;

    setup_all();
    configure_all();
    set_node_pos(3u, 0);
    CHECK(Motion_SetZero(MOTION_AXIS_Y) == MOTION_OK);
    memset(&req, 0, sizeof(req));
    req.axis_mask = MOTION_AXIS_Y;
    req.y_mm = 5.0;
    req.timeout_ms = 1000u;
    CHECK(Motion_Submit(&req, 0) == MOTION_OK);
    pump_until_started(MOTION_AXIS_Y);

    stub_advance(2000u);
    CanMaster_Find(&m, 3u)->last_fb_ms = stub_now() - 1u;
    CanMaster_Find(&m, 3u)->fb_stale = 0u;
    push_target_feedback(MOTION_AXIS_Y);
    run_once();
    CHECK(Motion_GetStatus(&st) == 0);
    CHECK(st.state == MOTION_STATE_FAULT);
    CHECK(st.fault == MOTION_FAULT_TIMEOUT);
}

static void test_r4_preparing_deadline_no_target(void)
{
    MotionRequest req;
    MotionStatus st;

    setup_all();   /* intentionally no config */
    set_node_pos(3u, 0);
    CHECK(Motion_SetZero(MOTION_AXIS_Y) == MOTION_OK);
    memset(&req, 0, sizeof(req));
    req.axis_mask = MOTION_AXIS_Y;
    req.y_mm = 5.0;
    req.timeout_ms = 50u;
    stub_tx_clear();
    CHECK(Motion_Submit(&req, 0) == MOTION_OK);
    stub_advance(60u);
    Motion_Task(stub_now());
    CHECK(Motion_GetStatus(&st) == 0);
    CHECK(st.state == MOTION_STATE_FAULT);
    CHECK(st.fault == MOTION_FAULT_TIMEOUT);
    CHECK(!any_set_angle());
}

static void test_r4_future_rx_tick_not_stale(void)
{
    MotionRequest req;
    MotionStatus st;

    setup_all();
    configure_all();
    set_node_pos(3u, 0);
    CHECK(Motion_SetZero(MOTION_AXIS_Y) == MOTION_OK);
    memset(&req, 0, sizeof(req));
    req.axis_mask = MOTION_AXIS_Y;
    req.y_mm = 5.0;
    req.timeout_ms = 10000u;
    CHECK(Motion_Submit(&req, 0) == MOTION_OK);
    pump_until_started(MOTION_AXIS_Y);

    CanMaster_Find(&m, 3u)->last_fb_ms = stub_now() + 5u;
    CanMaster_Find(&m, 3u)->last_fb_valid = 1u;
    CanMaster_Find(&m, 3u)->fb_stale = 0u;
    run_once();   /* CAN Task + manager use a newer/wrap-safe time */
    CHECK(Motion_GetStatus(&st) == 0);
    CHECK(st.state != MOTION_STATE_FAULT);
    CHECK(Motion_Stop() == MOTION_OK);
}

/* ------------------------------------------------------------------------- */
/* R6: unfinished manual motion blocks automatic takeover/zero.              */
/* ------------------------------------------------------------------------- */
static void test_r6_manual_pending_blocks_takeover(void)
{
    MotionRequest req;
    MotionStatus st;
    uint32_t id0;

    setup_all();
    configure_all();
    set_node_pos(3u, 0);
    CHECK(Motion_SetZero(MOTION_AXIS_Y) == MOTION_OK);
    (void)Motion_GetStatus(&st);
    id0 = st.request_id;

    CHECK(CanMaster_SendTarget(&m, 3u, 12345) == 0);
    memset(&req, 0, sizeof(req));
    req.axis_mask = MOTION_AXIS_Y;
    req.y_mm = 2.0;
    CHECK(Motion_Submit(&req, 0) == MOTION_ERR_NOT_READY);
    CHECK(Motion_SetZero(MOTION_AXIS_Y) != MOTION_OK);
    CHECK(Motion_GetStatus(&st) == 0 && st.request_id == id0);
    CHECK(CanMaster_Stop(&m, 3u) == 0);

    setup_all();
    configure_all();
    set_node_pos(3u, 0);
    CHECK(Motion_SetZero(MOTION_AXIS_Y) == MOTION_OK);
    CHECK(CanMaster_SetOpenLoopDps(&m, 3u, 100.0f) == 0);
    CHECK(Motion_Submit(&req, 0) == MOTION_ERR_NOT_READY);
    CHECK(Motion_SetZero(MOTION_AXIS_Y) != MOTION_OK);
    CHECK(CanMaster_Stop(&m, 3u) == 0);

    /* Non-participating manual motion must not block a Y-only request. */
    setup_all();
    configure_all();
    set_node_pos(3u, 0);
    CHECK(Motion_SetZero(MOTION_AXIS_Y) == MOTION_OK);
    CHECK(CanMaster_SetOpenLoopDps(&m, 1u, 50.0f) == 0);
    CHECK(Motion_Submit(&req, 0) == MOTION_OK);
    CHECK(Motion_Stop() == MOTION_OK);
    CHECK(CanMaster_Stop(&m, 1u) == 0);
}

/* ------------------------------------------------------------------------- */
/* R7: submission evidence belongs to the request; NOP cannot overwrite it.  */
/* ------------------------------------------------------------------------- */
static void test_r7_submit_evidence_and_counter_wrap(void)
{
    MotionRequest req;
    MotionStatus st;
    CanNode *n3;
    uint32_t count, gen, ms;
    int32_t target;
    uint8_t k;

    setup_all();
    configure_all();
    set_node_pos(3u, 0);
    CHECK(Motion_SetZero(MOTION_AXIS_Y) == MOTION_OK);
    n3 = CanMaster_Find(&m, 3u);
    n3->rpdo_setangle_submit_count = 0xFFFFFFFFu;   /* force wrap */

    memset(&req, 0, sizeof(req));
    req.axis_mask = MOTION_AXIS_Y;
    req.y_mm = 5.0;
    req.timeout_ms = 10000u;
    CHECK(Motion_Submit(&req, 0) == MOTION_OK);
    pump_until_started(MOTION_AXIS_Y);
    CHECK(Motion_GetStatus(&st) == 0);
    CHECK((st.started_mask & MOTION_AXIS_Y) != 0u);
    CHECK(n3->rpdo_setangle_submit_count == 0u);   /* wrapped */

    /* Let the 2 extra SET_ANGLE repeats finish, then capture the evidence. */
    for (k = 0; k < 10u && (n3->ctrl_repeat || n3->ctrl_pending); k++) {
        stub_advance(20u);
        run_once();
    }
    count = n3->rpdo_setangle_submit_count;
    gen = n3->last_setangle_motion_gen;
    ms = n3->last_setangle_submit_ms;
    target = n3->last_setangle_target_mdeg;
    CHECK(target == st.target_mdeg[2]);

    /* NOP keepalive must not overwrite the target submission record. */
    for (k = 0; k < 10u; k++) {
        stub_advance(20u);
        run_once();
    }
    CHECK(n3->rpdo_setangle_submit_count == count);
    CHECK(n3->last_setangle_motion_gen == gen);
    CHECK(n3->last_setangle_submit_ms == ms);
    CHECK(n3->last_setangle_target_mdeg == target);
}

static void test_r7_target_waiting_mailbox_not_started(void)
{
    MotionRequest req;
    MotionStatus st;

    setup_all();
    configure_all();
    set_node_pos(3u, 0);
    CHECK(Motion_SetZero(MOTION_AXIS_Y) == MOTION_OK);
    memset(&req, 0, sizeof(req));
    req.axis_mask = MOTION_AXIS_Y;
    req.y_mm = 5.0;
    req.timeout_ms = 10000u;
    CHECK(Motion_Submit(&req, 0) == MOTION_OK);
    pump_until_running(MOTION_AXIS_Y);

    stub_set_send_fail(1);
    stub_tx_clear();
    run_once();
    CHECK(Motion_GetStatus(&st) == 0);
    CHECK((st.started_mask & MOTION_AXIS_Y) == 0u);
    CHECK(st.state == MOTION_STATE_RUNNING);

    stub_set_send_fail(0);
    run_once();
    CHECK(Motion_GetStatus(&st) == 0);
    CHECK((st.started_mask & MOTION_AXIS_Y) != 0u);
    CHECK(Motion_Stop() == MOTION_OK);
}

static void test_r7_old_evidence_does_not_start(void)
{
    MotionRequest req;
    MotionStatus st;
    CanNode *n3;

    setup_all();
    configure_all();
    set_node_pos(3u, 0);
    CHECK(Motion_SetZero(MOTION_AXIS_Y) == MOTION_OK);
    memset(&req, 0, sizeof(req));
    req.axis_mask = MOTION_AXIS_Y;
    req.y_mm = 5.0;
    req.timeout_ms = 10000u;
    CHECK(Motion_Submit(&req, 0) == MOTION_OK);
    pump_until_running(MOTION_AXIS_Y);
    CHECK(Motion_GetStatus(&st) == 0);

    /* Simulate an old/other SET_ANGLE submission: count changed, but the
       generation/target do not match this request. */
    n3 = CanMaster_Find(&m, 3u);
    n3->rpdo_setangle_submit_count++;
    n3->last_setangle_submit_ms = stub_now();
    n3->last_setangle_motion_gen = n3->motion_gen - 1u;
    n3->last_setangle_target_mdeg = st.target_mdeg[2] + 1;
    Motion_Task(stub_now());
    CHECK(Motion_GetStatus(&st) == 0);
    CHECK((st.started_mask & MOTION_AXIS_Y) == 0u);

    stub_set_send_fail(0);
    run_once();
    CHECK(Motion_GetStatus(&st) == 0);
    CHECK((st.started_mask & MOTION_AXIS_Y) != 0u);
    CHECK(Motion_Stop() == MOTION_OK);
}

/* ------------------------------------------------------------------------- */
/* R8: ClearFault requires real recovery; config does not touch manual motion */
/* ------------------------------------------------------------------------- */
static void test_r8_clear_fault_requires_recovery(void)
{
    MotionRequest req;
    MotionStatus st;
    uint8_t k;

    setup_all();
    configure_all();
    set_node_pos(3u, 0);
    CHECK(Motion_SetZero(MOTION_AXIS_Y) == MOTION_OK);
    memset(&req, 0, sizeof(req));
    req.axis_mask = MOTION_AXIS_Y;
    req.y_mm = 5.0;
    req.timeout_ms = 10000u;
    CHECK(Motion_Submit(&req, 0) == MOTION_OK);
    pump_until_started(MOTION_AXIS_Y);
    CanMaster_Find(&m, 3u)->fault_code = MOTOR_FAULT_POS_ERR;
    Motion_Task(stub_now());
    CHECK(Motion_GetStatus(&st) == 0 && st.state == MOTION_STATE_FAULT);
    CHECK(Motion_ClearFault() == MOTION_ERR_NOT_READY);

    CanMaster_Find(&m, 3u)->fault_code = 0u;
    CanMaster_Find(&m, 3u)->last_fb_ms = stub_now() - 200u;
    CanMaster_Find(&m, 3u)->fb_stale = 1u;
    CHECK(Motion_ClearFault() == MOTION_ERR_NOT_READY);
    for (k = 0; k < 4u; k++) {
        push_tpdo(3u, HEALTHY_STATUS, 0, 0, stub_now());
        stub_advance(20u);
        run_once();
    }
    CHECK(Motion_ClearFault() == MOTION_OK);
    CHECK(Motion_GetStatus(&st) == 0 && st.state == MOTION_STATE_IDLE);

    /* Old target must not be revived after ClearFault. */
    stub_tx_clear();
    for (k = 0; k < 5u; k++) {
        stub_advance(20u);
        run_once();
    }
    CHECK(!has_rpdo_cmd(3u, MOTOR_CMD_SET_ANGLE));
}

static void test_r8_clear_fault_rejects_stop_pending(void)
{
    uint8_t i;

    setup_all();
    configure_all();
    for (i = 0; i < CAN_MASTER_TX_QUEUE; i++) {
        m.txq[i].id = CAN_COB_NMT;
        m.txq[i].len = 2;
        m.txq[i].prio = CAN_TX_PRIO_STOP;
        m.txq[i].critical = 1;
        m.txq[i].is_sdo = 0;
        m.txq[i].token = 0;
        m.txq[i].data[0] = CAN_NMT_STOP;
        m.txq[i].data[1] = 0;
    }
    m.tx_tail = 0; m.tx_head = 0; m.tx_count = CAN_MASTER_TX_QUEUE;
    CHECK(CanMaster_Stop(&m, 3u) == -3);
    CHECK(Motion_ClearFault() == MOTION_ERR_NOT_READY);

    m.tx_tail = 0; m.tx_head = 0; m.tx_count = 0;
    CanMaster_Task(&m, stub_now());
    CHECK(Motion_ClearFault() == MOTION_OK);
}

static void test_r8_config_does_not_touch_manual_motion(void)
{
    uint8_t k;
    int cfg_seen = 0;

    setup_all();   /* no configure_all */
    CHECK(CanMaster_SendTarget(&m, 3u, 5000) == 0);
    stub_tx_clear();
    for (k = 0; k < 20u; k++) {
        Motion_Task(stub_now());
        CanMaster_Task(&m, stub_now());
        stub_advance(10u);
    }
    for (k = 0; k < stub_tx_count(); k++) {
        const CanFrame *f = stub_tx_at(k);
        if (CAN_COB_FUNC(f->id) == CAN_FUNC_RSDO &&
            CAN_COB_NODE(f->id) == 3u && f->dlc >= 3u) {
            uint16_t ix = can_get_u16(&f->data[1]);
            if (ix == MOTOR_OD_VEL_MEAS_CLAMP || ix == MOTOR_OD_MAX_SPEED)
                cfg_seen = 1;
        }
    }
    CHECK(!cfg_seen);
    CHECK(CanMaster_Stop(&m, 3u) == 0);
}

static void test_r8_config_recovery_via_clear(void)
{
    uint16_t k;

    setup_all();   /* no configure_all */
    stub_set_send_fail(1);
    for (k = 0; k < 320u; k++) {
        Motion_Task(stub_now());
        CanMaster_Task(&m, stub_now());
        stub_advance(10u);
    }
    stub_set_send_fail(0);
    stub_tx_clear();

    /* Failed config is latched: idle retry must not silently resume. */
    for (k = 0; k < 20u; k++) {
        Motion_Task(stub_now());
        CanMaster_Task(&m, stub_now());
        stub_advance(10u);
    }
    CHECK(!Motion_NodeConfigured(3u));

    /* ClearFault requires real recovery: refresh feedback first. */
    {
        uint8_t n;
        for (n = 1u; n <= 4u; n++)
            push_tpdo(n, HEALTHY_STATUS, 0, 0, stub_now());
        CanMaster_Task(&m, stub_now());
    }
    CHECK(Motion_ClearFault() == MOTION_OK);
    configure_all();
    CHECK(Motion_NodeConfigured(3u));
}

/* R9: idle session keepalive recovers 0x4002, but not without a live session */
static void test_idle_session_keepalive_recovers_comm_timeout(void)
{
    uint8_t i, k;

    setup_all();
    configure_all();
    for (i = 0; i < 4u; i++) {
        CanNode *n = &m.nodes[i];
        n->cfg.session_keepalive = 1u;
        n->next_keepalive_ms = stub_now();
        n->status_word = IDLE_CAN_TIMEOUT_STATUS;
        n->fault_code = MOTOR_FAULT_CAN_TIMEOUT;
        n->fault_reg = MOTOR_FR_CAN;
        n->last_fb_ms = stub_now();
        n->last_fb_valid = 1u;
        n->fb_stale = 0u;
        n->vel_dps = 0.0f;
    }
    stub_tx_clear();
    for (k = 0; k < 6u; k++) {
        CanMaster_Task(&m, stub_now());
        stub_advance(10u);
    }
    CHECK(m.bus_feed_valid);
    CHECK(count_rpdo_cmd(1u, MOTOR_CMD_NOP) == 0u);
    for (i = 0; i < 4u; i++) {
        uint8_t id = (uint8_t)(i + 1u);
        CHECK(count_rpdo_cmd(id, MOTOR_CMD_ENABLE) == 0u);
        CHECK(count_rpdo_cmd(id, MOTOR_CMD_SET_ANGLE) == 0u);
        m.nodes[i].last_fb_ms = stub_now();
        m.nodes[i].last_fb_valid = 1u;
        m.nodes[i].fb_stale = 0u;
    }
    /* old FAULT snapshot must NOT become motion-healthy even with keepalive */
    CHECK(Motion_SetZero(MOTION_AXIS_MASK) == MOTION_ERR_NOT_READY);

    /* simulate the slave clearing FAULT in a new TPDO after NOP keepalive */
    stub_advance(20u);
    for (i = 0; i < 4u; i++) {
        push_tpdo((uint8_t)(i + 1u), MOTOR_ST_ENC_OK | MOTOR_ST_CAN_ONLINE,
                  0, 0, stub_now());
        m.nodes[i].fault_code = 0u;
        m.nodes[i].fault_reg = 0u;
    }
    CanMaster_Task(&m, stub_now());
    CHECK(Motion_SetZero(MOTION_AXIS_MASK) == MOTION_OK);

    /* if FAULT is still set after a control submission, keep rejecting */
    for (i = 0; i < 4u; i++) {
        CanNode *n = &m.nodes[i];
        n->status_word = IDLE_CAN_TIMEOUT_STATUS;
        n->fault_code = MOTOR_FAULT_CAN_TIMEOUT;
        n->fault_reg = MOTOR_FR_CAN;
        n->last_fb_ms = stub_now();
        n->last_fb_valid = 1u;
        n->fb_stale = 0u;
    }
    CHECK(Motion_SetZero(MOTION_AXIS_MASK) == MOTION_ERR_NOT_READY);
}

/* R10: X group ENABLE confirm -> STAGE -> COMMIT -> post-commit run confirm */
static void test_x_stage_and_commit_startup_confirm(void)
{
    int32_t targets[2] = { 100000, 100000 };
    CanNode *a, *b;

    setup_all();
    a = CanMaster_Find(&m, 1u);
    b = CanMaster_Find(&m, 2u);
    a->status_word = MOTOR_ST_ENC_OK | MOTOR_ST_CAN_ONLINE;
    b->status_word = MOTOR_ST_ENC_OK | MOTOR_ST_CAN_ONLINE;
    a->fault_code = b->fault_code = MOTOR_FAULT_CAN_TIMEOUT;
    a->fault_reg = b->fault_reg = MOTOR_FR_CAN;

    stub_tx_clear();
    CHECK(CanGroup_MovePTP(&g, targets, stub_now()));
    CHECK(g.state == CAN_GROUP_PREPARING);
    CanMaster_Task(&m, stub_now());
    CanGroup_Task(&g, stub_now());
    CHECK(count_rpdo_cmd(1u, MOTOR_CMD_ENABLE) == 0u);
    CHECK(count_rpdo_cmd(2u, MOTOR_CMD_ENABLE) == 0u);
    CHECK(tx_has_stage(1u, g.seq));
    CHECK(tx_has_stage(2u, g.seq));

    push_sync_ack(1u, g.group_id, g.seq, MOTOR_SYNC_ACK_READY);
    push_sync_ack(2u, g.group_id, g.seq, MOTOR_SYNC_ACK_READY);
    CanMaster_Task(&m, stub_now());
    CanGroup_Task(&g, stub_now());
    CHECK(g.state == CAN_GROUP_COMMITTING);

    /* COMMITTED first, new TPDO not yet seen: no RUNNING yet */
    push_sync_ack(1u, g.group_id, g.seq, MOTOR_SYNC_ACK_COMMITTED);
    push_sync_ack(2u, g.group_id, g.seq, MOTOR_SYNC_ACK_COMMITTED);
    CanMaster_Task(&m, stub_now());
    CanGroup_Task(&g, stub_now());
    CHECK(g.state == CAN_GROUP_COMMITTING);
    CHECK(g.startup_pending == 1u);

    /* old preload after COMMIT must not be a disabled fault */
    stub_advance(5u);
    push_tpdo(1u, OLD_PRELOAD_STATUS, 0, 0, stub_now());
    push_tpdo(2u, OLD_PRELOAD_STATUS, 0, 0, stub_now());
    CanMaster_Task(&m, stub_now());
    CanGroup_Task(&g, stub_now());
    CHECK(g.state == CAN_GROUP_COMMITTING);
    CHECK(!g.fault_latched);

    /* same tick / older tick out-of-order must not override visible state */
    push_tpdo(1u, MOTOR_ST_ENC_OK, 0, 0, a->last_fb_ms);
    push_tpdo(1u, MOTOR_ST_ENC_OK, 0, 0, a->last_fb_ms - 1u);
    CanMaster_Task(&m, stub_now());
    CanGroup_Task(&g, stub_now());
    CHECK(g.state == CAN_GROUP_COMMITTING);
    CHECK(!g.fault_latched);

    /* healthy bits but still SYNC_ARMED: new sample must not prove RUNNING */
    stub_advance(5u);
    push_tpdo(1u, HEALTHY_STATUS | MOTOR_ST_SYNC_ARMED, 0, 0, stub_now());
    push_tpdo(2u, HEALTHY_STATUS | MOTOR_ST_SYNC_ARMED, 0, 0, stub_now());
    CanMaster_Task(&m, stub_now());
    CanGroup_Task(&g, stub_now());
    CHECK(g.state == CAN_GROUP_COMMITTING);
    CHECK(!g.fault_latched);

    /* new healthy sample after COMMIT publishes RUNNING */
    stub_advance(5u);
    push_tpdo(1u, HEALTHY_STATUS, 0, 0, stub_now());
    push_tpdo(2u, HEALTHY_STATUS, 0, 0, stub_now());
    CanMaster_Task(&m, stub_now());
    CanGroup_Task(&g, stub_now());
    CHECK(g.state == CAN_GROUP_RUNNING);

    /* after RUNNING, a new disabled sample stops the whole group */
    stub_advance(5u);
    push_tpdo(1u, MOTOR_ST_ENC_OK | MOTOR_ST_PID_ACTIVE, 0, 0, stub_now());
    push_tpdo(2u, HEALTHY_STATUS, 0, 0, stub_now());
    CanMaster_Task(&m, stub_now());
    CanGroup_Task(&g, stub_now());
    CHECK(g.state == CAN_GROUP_FAULT);
    CHECK(g.stop_reason == CAN_GROUP_STOP_NODE_FAULT);
    CHECK(g.fault_latched == 1u);
}

static void x_drive_to_committed(void)
{
    int32_t targets[2] = { 100000, 100000 };
    CanNode *a = CanMaster_Find(&m, 1u);
    CanNode *b = CanMaster_Find(&m, 2u);
    uint8_t k;

    a->status_word = MOTOR_ST_ENC_OK | MOTOR_ST_CAN_ONLINE;
    b->status_word = MOTOR_ST_ENC_OK | MOTOR_ST_CAN_ONLINE;
    a->fault_code = b->fault_code = MOTOR_FAULT_CAN_TIMEOUT;
    a->fault_reg = b->fault_reg = MOTOR_FR_CAN;
    stub_tx_clear();
    CHECK(CanGroup_MovePTP(&g, targets, stub_now()));

    for (k = 0; k < 80u && g.state != CAN_GROUP_COMMITTING; k++) {
        CanMaster_Task(&m, stub_now());
        CanGroup_Task(&g, stub_now());
        if (g.state == CAN_GROUP_PREPARING) {
            push_sync_ack(1u, g.group_id, g.seq, MOTOR_SYNC_ACK_READY);
            push_sync_ack(2u, g.group_id, g.seq, MOTOR_SYNC_ACK_READY);
        }
        stub_advance(2u);
    }
    CHECK(g.state == CAN_GROUP_COMMITTING);
    push_sync_ack(1u, g.group_id, g.seq, MOTOR_SYNC_ACK_COMMITTED);
    push_sync_ack(2u, g.group_id, g.seq, MOTOR_SYNC_ACK_COMMITTED);
    CanMaster_Task(&m, stub_now());
    CanGroup_Task(&g, stub_now());
    CHECK(g.startup_pending == 1u);
}

static void test_x_duplicate_committed_does_not_extend_window(void)
{
    uint8_t k;

    setup_all();
    x_drive_to_committed();
    CHECK(g.startup_pending == 1u);
    for (k = 0; k < 80u; k++) {
        push_sync_ack(1u, g.group_id, g.seq, MOTOR_SYNC_ACK_COMMITTED);
        push_sync_ack(2u, g.group_id, g.seq, MOTOR_SYNC_ACK_COMMITTED);
        push_tpdo(1u, OLD_PRELOAD_STATUS, 0, 0, stub_now());
        push_tpdo(2u, OLD_PRELOAD_STATUS, 0, 0, stub_now());
        stub_advance(20u);
        CanMaster_Task(&m, stub_now());
        CanGroup_Task(&g, stub_now());
        if (g.state == CAN_GROUP_FAULT) break;
    }
    CHECK(g.state == CAN_GROUP_FAULT);
    CHECK(g.stop_reason == CAN_GROUP_STOP_STARTUP_TIMEOUT);
}

static void test_x_ready_member_encoder_loss_stops_group(void)
{
    int32_t targets[2] = {100000, 100000};
    setup_all();
    CanMaster_Find(&m, 1u)->status_word = MOTOR_ST_ENC_OK;
    CanMaster_Find(&m, 2u)->status_word = MOTOR_ST_ENC_OK;
    CHECK(CanGroup_MovePTP(&g, targets, stub_now()));
    CanMaster_Task(&m, stub_now());
    push_sync_ack(1u, g.group_id, g.seq, MOTOR_SYNC_ACK_READY);
    CanMaster_Task(&m, stub_now());
    CHECK(g.ready_mask == 1u && g.state == CAN_GROUP_PREPARING);
    stub_advance(5u);
    push_tpdo(1u, MOTOR_ST_CAN_ONLINE, 0, 0, stub_now());
    push_tpdo(2u, MOTOR_ST_ENC_OK, 0, 0, stub_now());
    CanMaster_Task(&m, stub_now());
    CanGroup_Task(&g, stub_now());
    CHECK(g.state == CAN_GROUP_FAULT);
    CHECK(g.stop_reason == CAN_GROUP_STOP_NODE_FAULT);
}

static void test_x_fault_bit_without_emcy_stops_start(void)
{
    int32_t targets[2] = { 100000, 100000 };
    CanNode *a, *b;
    uint8_t k;

    setup_all();
    a = CanMaster_Find(&m, 1u);
    b = CanMaster_Find(&m, 2u);
    a->status_word = MOTOR_ST_ENC_OK | MOTOR_ST_CAN_ONLINE;
    b->status_word = MOTOR_ST_ENC_OK | MOTOR_ST_CAN_ONLINE;
    a->fault_code = b->fault_code = MOTOR_FAULT_CAN_TIMEOUT;
    a->fault_reg = b->fault_reg = MOTOR_FR_CAN;
    CHECK(CanGroup_MovePTP(&g, targets, stub_now()));
    for (k = 0; k < 3u; k++) {
        CanMaster_Task(&m, stub_now());
        CanGroup_Task(&g, stub_now());
        stub_advance(2u);
    }

    /* new TPDO shows FAULT but EMCY has not arrived (code/reg still zero) */
    stub_advance(5u);
    a->fault_code = 0u;
    a->fault_reg = 0u;
    push_tpdo(1u, MOTOR_ST_ENC_OK | MOTOR_ST_CAN_ONLINE | MOTOR_ST_FAULT,
              0, 0, stub_now());
    push_tpdo(2u, MOTOR_ST_ENC_OK | MOTOR_ST_CAN_ONLINE, 0, 0, stub_now());
    CanMaster_Task(&m, stub_now());
    CanGroup_Task(&g, stub_now());
    CHECK(g.state == CAN_GROUP_FAULT);
    CHECK(g.stop_reason == CAN_GROUP_STOP_NODE_FAULT);
    CHECK(count_rpdo_cmd(1u, MOTOR_CMD_ENABLE) == 0u);
}

static void test_x_startup_confirm_timeout_stops_group(void)
{
    uint8_t k;

    setup_all();
    x_drive_to_committed();
    for (k = 0; k < 80u; k++) {
        /* fresh feedback, but always old preload/not enabled */
        push_tpdo(1u, OLD_PRELOAD_STATUS, 0, 0, stub_now());
        push_tpdo(2u, OLD_PRELOAD_STATUS, 0, 0, stub_now());
        stub_advance(20u);
        CanMaster_Task(&m, stub_now());
        CanGroup_Task(&g, stub_now());
        if (g.state == CAN_GROUP_FAULT) break;
    }
    CHECK(g.state == CAN_GROUP_FAULT);
    CHECK(g.stop_reason == CAN_GROUP_STOP_STARTUP_TIMEOUT);
    CHECK(g.fault_latched == 1u);
    CanMaster_Task(&m, stub_now());
    CHECK(count_rpdo_cmd(1u, MOTOR_CMD_DISABLE) > 0u);
    CHECK(count_rpdo_cmd(2u, MOTOR_CMD_DISABLE) > 0u);
}

static void test_x_ready_timeout_without_commit(void)
{
    int32_t targets[2] = { 100000, 100000 };
    CanNode *a, *b;
    uint8_t k;

    setup_all();
    a = CanMaster_Find(&m, 1u);
    b = CanMaster_Find(&m, 2u);
    a->status_word = MOTOR_ST_ENC_OK | MOTOR_ST_CAN_ONLINE;
    b->status_word = MOTOR_ST_ENC_OK | MOTOR_ST_CAN_ONLINE;
    a->fault_code = b->fault_code = MOTOR_FAULT_CAN_TIMEOUT;
    a->fault_reg = b->fault_reg = MOTOR_FR_CAN;
    CHECK(CanGroup_MovePTP(&g, targets, stub_now()));
    stub_tx_clear();
    for (k = 0; k < 80u; k++) {
        push_tpdo(1u, MOTOR_ST_ENC_OK | MOTOR_ST_CAN_ONLINE, 0, 0, stub_now());
        push_tpdo(2u, MOTOR_ST_ENC_OK | MOTOR_ST_CAN_ONLINE, 0, 0, stub_now());
        stub_advance(20u);
        CanMaster_Task(&m, stub_now());
        CanGroup_Task(&g, stub_now());
        if (g.state == CAN_GROUP_FAULT) break;
    }
    CHECK(g.state == CAN_GROUP_FAULT);
    CHECK(g.stop_reason == CAN_GROUP_STOP_PREPARE_TIMEOUT);
    CHECK(tx_has_stage(1u, g.seq));
    CHECK(tx_has_stage(2u, g.seq));
}

static void test_x_stop_during_startup_cancels_confirmation(void)
{
    setup_all();
    x_drive_to_committed();
    CHECK(g.startup_pending == 1u);
    CanGroup_Stop(&g, CAN_GROUP_STOP_USER, stub_now());
    CHECK(g.state == CAN_GROUP_IDLE);
    CHECK(g.startup_pending == 0u);
    CHECK(g.ready_mask == 0u);
    stub_advance(5u);
    push_tpdo(1u, HEALTHY_STATUS, 0, 0, stub_now());
    push_tpdo(2u, HEALTHY_STATUS, 0, 0, stub_now());
    CanMaster_Task(&m, stub_now());
    CanGroup_Task(&g, stub_now());
    CHECK(g.state == CAN_GROUP_IDLE);
    CHECK(!g.fault_latched);
}

/* R11: DONE dwell beyond watchdog, stop, then round trip; NOP does not revive */
static void test_done_stop_wait_roundtrip_keepalive(void)
{
    MotionRequest req;
    MotionStatus st;
    CanNode *n3;
    uint8_t k;

    setup_all();
    configure_all();
    set_node_pos(3u, 0);
    CHECK(Motion_SetZero(MOTION_AXIS_Y) == MOTION_OK);
    n3 = CanMaster_Find(&m, 3u);
    n3->cfg.session_keepalive = 1u;

    memset(&req, 0, sizeof(req));
    req.axis_mask = MOTION_AXIS_Y;
    req.y_mm = 5.0;
    req.timeout_ms = 10000u;
    CHECK(Motion_Submit(&req, 0) == MOTION_OK);
    drive_to_done(MOTION_AXIS_Y);
    CHECK(Motion_GetStatus(&st) == 0 && st.state == MOTION_STATE_DONE);

    CHECK(CanMaster_Stop(&m, 3u) == 0);
    n3->status_word = MOTOR_ST_ENC_OK | MOTOR_ST_CAN_ONLINE;
    n3->fault_code = 0u;
    n3->fault_reg = 0u;
    n3->next_keepalive_ms = stub_now();
    stub_tx_clear();
    for (k = 0; k < 100u; k++) {
        push_tpdo(3u, MOTOR_ST_ENC_OK | MOTOR_ST_CAN_ONLINE, n3->pos_cont_mdeg,
                  0, stub_now());
        stub_advance(20u);
        run_once();
    }
    CHECK(n3->keepalive_tx > 0u);
    CHECK(count_rpdo_cmd(3u, MOTOR_CMD_NOP) > 0u);
    CHECK(count_rpdo_cmd(3u, MOTOR_CMD_ENABLE) == 0u);
    CHECK(count_rpdo_cmd(3u, MOTOR_CMD_SET_ANGLE) == 0u);

    /* after stop/idle, a new request must enable again and complete */
    req.y_mm = 6.0;
    CHECK(Motion_Submit(&req, 0) == MOTION_OK);
    drive_to_done(MOTION_AXIS_Y);
    CHECK(Motion_GetStatus(&st) == 0 && st.state == MOTION_STATE_DONE);
}

static void compact_nodes(void)
{
    uint8_t id;
    for (id = 1u; id <= 4u; id++)
        CanMaster_Find(&m, id)->proto_ver = MOTOR_PROTO_V15;
}

static unsigned count_feed(void)
{
    unsigned i, count = 0;
    for (i = 0; i < stub_tx_count(); i++) {
        const CanFrame *f = stub_tx_at(i);
        if (f->id == CAN_COB_SYNC && f->dlc == 4u &&
            f->data[0] == 0u && f->data[3] == MOTOR_SYNC_FEED) count++;
    }
    return count;
}

static void test_compact_runtime(void)
{
    CanNode *n;
    uint16_t seq;
    uint32_t gen;
    unsigned i;
    setup_all();
    configure_all();
    compact_nodes();
    n = CanMaster_Find(&m, 3u);
    n->status_word = MOTOR_ST_ENC_OK;
    CHECK(CanMaster_SendTarget(&m, 3u, 12345) == 0);
    CanMaster_Task(&m, stub_now());
    seq = n->motion_seq;
    gen = n->motion_gen;
    CHECK(count_rpdo_cmd(3u, MOTOR_CMD_MOVE) == 1u);
    CHECK(count_rpdo_cmd(3u, MOTOR_CMD_ENABLE) == 0u);
    CHECK(count_feed() == 1u);
    CHECK(CanMaster_SessionOnline(n, stub_now()));
    n->fb_stale = 1u;
    CHECK(!CanMaster_SessionOnline(n, stub_now()));
    n->fb_stale = 0u;
    n->nmt_state = CAN_NODE_PREOP;
    CHECK(!CanMaster_SessionOnline(n, stub_now()));
    n->nmt_state = CAN_NODE_OP;
    CHECK(CanMaster_UpdateSpeed(&m, 3u, 20.0f) != 0);
    push_sync_ack(3u, 0u, (uint16_t)(seq - 1u), MOTOR_SYNC_ACK_COMMITTED);
    CanMaster_Task(&m, stub_now());
    CHECK(!n->motion_ack_valid);
    push_sync_ack(3u, 0u, seq, MOTOR_SYNC_ACK_COMMITTED);
    CanMaster_Task(&m, stub_now());
    CHECK(n->motion_ack_valid);
    CHECK(CanMaster_UpdateSpeed(&m, 3u, 20.0f) == 0);
    CanMaster_Task(&m, stub_now());
    CHECK(count_rpdo_cmd(3u, MOTOR_CMD_SPEED) == 1u);
    CHECK(n->motion_gen == gen && n->motion_seq == seq);
    for (i = 0; i < stub_tx_count(); i++) {
        const CanFrame *f = stub_tx_at(i);
        if (f->id == CAN_COB(CAN_FUNC_RPDO1, 3u) && f->data[0] == MOTOR_CMD_SPEED) {
            CHECK(can_get_u16(&f->data[5]) == seq);
            CHECK(can_get_i32(&f->data[1]) == 20000);
        }
    }
    stub_advance(20u);
    CanMaster_Task(&m, stub_now());
    CHECK(count_feed() == 2u);
    CHECK(count_rpdo_cmd(3u, MOTOR_CMD_MOVE) == 1u);
    CHECK(count_rpdo_cmd(3u, MOTOR_CMD_NOP) == 0u);
    /* 四个活动节点共用一帧保活，不能退回逐节点 NOP。 */
    for (i = 1u; i <= 4u; i++) CanMaster_Find(&m, (uint8_t)i)->ctrl_active = 1u;
    stub_tx_clear();
    stub_advance(20u);
    CanMaster_Task(&m, stub_now());
    CHECK(count_feed() == 1u);
    for (i = 1u; i <= 4u; i++) CHECK(count_rpdo_cmd((uint8_t)i, MOTOR_CMD_NOP) == 0u);
    CHECK(CanMaster_SendTarget(&m, 3u, 12345) == 0);
    CanMaster_Task(&m, stub_now());
    CHECK(n->motion_seq != seq);
    CHECK(count_rpdo_cmd(3u, MOTOR_CMD_MOVE) == 1u);
}

static void test_compact_group(void)
{
    int32_t targets[2] = { 90000, 90000 };
    setup_all();
    configure_all();
    compact_nodes();
    CanMaster_Find(&m, 1u)->status_word = MOTOR_ST_ENC_OK;
    CanMaster_Find(&m, 2u)->status_word = MOTOR_ST_ENC_OK;
    CHECK(CanGroup_MovePTP(&g, targets, stub_now()));
    CHECK(g.state == CAN_GROUP_PREPARING);
    CanMaster_Task(&m, stub_now());
    CHECK(count_rpdo_cmd(1u, MOTOR_CMD_MOVE) == 1u);
    CHECK(count_rpdo_cmd(2u, MOTOR_CMD_MOVE) == 1u);
    CHECK(count_rpdo_cmd(1u, MOTOR_CMD_ENABLE) == 0u);
    CHECK(count_rpdo_cmd(2u, MOTOR_CMD_ENABLE) == 0u);
    drive_group_running();
    CHECK(g.state == CAN_GROUP_RUNNING);
    CHECK(CanMaster_UpdateSpeed(&m, 1u, 10.0f) != 0);
    /* 到位反馈不能覆盖已经过期的任务期限。 */
    g.deadline_ms = stub_now() - 1u;
    set_node_pos(1u, targets[0]);
    set_node_pos(2u, targets[1]);
    CanGroup_Task(&g, stub_now());
    CHECK(g.state == CAN_GROUP_FAULT);
    CHECK(g.stop_reason == CAN_GROUP_STOP_RUN_TIMEOUT);
}

static void test_compact_motion_and_cancel(void)
{
    MotionRequest req = {0};
    MotionStatus st;
    CanNode *n;
    unsigned i;
    setup_all();
    configure_all();
    compact_nodes();
    n = CanMaster_Find(&m, 3u);
    n->status_word = MOTOR_ST_ENC_OK;
    CHECK(Motion_SetZero(MOTION_AXIS_Y) == MOTION_OK);
    req.axis_mask = MOTION_AXIS_Y;
    req.y_mm = 5.0;
    req.timeout_ms = 10000u;
    CHECK(Motion_Submit(&req, 0) == MOTION_OK);
    run_once();
    run_once();
    CHECK(count_rpdo_cmd(3u, MOTOR_CMD_MOVE) == 1u);
    CHECK(count_rpdo_cmd(3u, MOTOR_CMD_ENABLE) == 0u);
    push_sync_ack(3u, 0u, n->motion_seq, MOTOR_SYNC_ACK_COMMITTED);
    stub_advance(1u);
    push_tpdo(3u, HEALTHY_STATUS, 0, 0, stub_now());
    run_once();
    CHECK(Motion_GetStatus(&st) == 0 && st.started_mask == MOTION_AXIS_Y &&
          (st.state == MOTION_STATE_RUNNING || st.state == MOTION_STATE_SETTLING));
    CHECK(Motion_Stop() == MOTION_OK);
    CHECK(Motion_Submit(&req, 0) == MOTION_ERR_STATE);
    CHECK(Motion_ClearFault() == MOTION_ERR_NOT_READY);
    CanMaster_Task(&m, stub_now());
    CHECK(count_rpdo_cmd(3u, MOTOR_CMD_DISABLE) > 0u);
    stub_advance(1u);
    push_tpdo(3u, MOTOR_ST_ENC_OK, 0, 0, stub_now());
    run_once();
    CHECK(Motion_ClearFault() == MOTION_OK);
    CHECK(Motion_Submit(&req, 0) == MOTION_OK);
    run_once();
    run_once();
    push_sync_ack(3u, 0u, n->motion_seq, MOTOR_SYNC_ACK_COMMITTED);
    stub_advance(1u);
    push_tpdo(3u, HEALTHY_STATUS, 0, 0, stub_now());
    run_once();
    for (i = 0u; i < 12u; i++) {
        stub_advance(20u);
        push_target_feedback(MOTION_AXIS_Y);
        run_once();
    }
    CHECK(Motion_GetStatus(&st) == 0 && st.state == MOTION_STATE_DONE);
}

static void test_reset_requires_bootup(void)
{
    setup_all();
    configure_all();
    CanGroup_Reset(&g);
    stub_advance(g.reset_timeout_ms / 2u + 1u);
    CanGroup_Task(&g, stub_now());
    CHECK(g.reset_pending && g.reset_phase == 0u);
    stub_advance(g.reset_timeout_ms);
    CanGroup_Task(&g, stub_now());
    CHECK(g.state == CAN_GROUP_FAULT && g.stop_reason == CAN_GROUP_STOP_RESET_TIMEOUT);
}

static unsigned queued_frame(uint32_t id, int action)
{
    unsigned i, count = 0u;
    for (i = 0u; i < m.tx_count; i++) {
        CanTxItem *q = &m.txq[(m.tx_tail + i) % CAN_MASTER_TX_QUEUE];
        if (action < 0 && CAN_COB_FUNC(id) == CAN_FUNC_RPDO1 &&
            q->len && q->data[0] == MOTOR_CMD_NOP) continue;
        if (q->id == id && (action < 0 || (q->len == 4u && q->data[3] == action))) count++;
    }
    return count;
}

static void test_group_retry_coalescing(void)
{
    unsigned i, version;
    const uint8_t members[2] = {1u, 2u};
    for (version = MOTOR_PROTO_V15; version <= MOTOR_PROTO_V15; version++) {
        uint32_t gen;
        setup_all();
        configure_all();
        CanMaster_Find(&m, 1u)->proto_ver = version;
        CanMaster_Find(&m, 2u)->proto_ver = version;
        CHECK(CanMaster_GroupAcquire(&m, members, 2u) == 0);
        CHECK(CanMaster_StageTargetEx(&m, 1u, 90000, 101u, 1u) == 0);
        gen = CanMaster_Find(&m, 1u)->motion_gen;
        for (i = 0u; i < 100u; i++) {
            CHECK(CanMaster_StageTargetEx(&m, 1u, 90000, 101u, 1u) == 0);
            CHECK(CanMaster_SendSync(&m, 1u, 101u, MOTOR_SYNC_COMMIT) == 0);
        }
        CHECK(CanMaster_Find(&m, 1u)->motion_gen == gen);
        CHECK(queued_frame(CAN_COB(CAN_FUNC_RPDO1, 1u), -1) == 1u);
        CHECK(queued_frame(CAN_COB_SYNC, MOTOR_SYNC_COMMIT) == 1u);
        CHECK(m.tx_overflow == 0u);
        CanMaster_Task(&m, stub_now());
        CHECK(count_rpdo_cmd(1u, version == MOTOR_PROTO_V15 ? MOTOR_CMD_MOVE : MOTOR_CMD_SET_ANGLE) == 1u);
        CHECK(CanMaster_StageTargetEx(&m, 1u, 90000, 101u, 1u) == 0);
        CHECK(CanMaster_SendSync(&m, 1u, 101u, MOTOR_SYNC_COMMIT) == 0);
        /* 新序号必须独立保存; 旧 READY 只能取消旧序号、该节点的 STAGE。 */
        CHECK(CanMaster_StageTargetEx(&m, 1u, 180000, 102u, 1u) == 0);
        CHECK(CanMaster_StageTargetEx(&m, 2u, 90000, 101u, 1u) == 0);
        stub_set_send_busy(1);
        push_sync_ack(1u, 1u, 101u, MOTOR_SYNC_ACK_READY);
        CanMaster_Task(&m, stub_now());
        CHECK(queued_frame(CAN_COB(CAN_FUNC_RPDO1, 1u), -1) == 1u);
        CHECK(queued_frame(CAN_COB(CAN_FUNC_RPDO1, 2u), -1) >= 1u);
        CHECK(CanMaster_SendSync(&m, 2u, 101u, MOTOR_SYNC_COMMIT) == 0);
        CHECK(CanMaster_SendSync(&m, 1u, 102u, MOTOR_SYNC_COMMIT) == 0);
        CanMaster_CancelCommit(&m, 1u, 101u);
        CHECK(queued_frame(CAN_COB_SYNC, MOTOR_SYNC_COMMIT) == 2u);
        stub_set_send_busy(0);
    }
}

static void test_group_confirmation_cancels_retry(void)
{
    const int32_t targets[2] = {90000, 90000};
    setup_all();
    configure_all();
    compact_nodes();
    CHECK(CanGroup_MovePTP(&g, targets, stub_now()));
    CanMaster_Task(&m, stub_now());
    CHECK(count_rpdo_cmd(1u, MOTOR_CMD_MOVE) == 1u);
    CHECK(count_rpdo_cmd(2u, MOTOR_CMD_MOVE) == 1u);
    push_sync_ack(1u, 1u, g.seq, MOTOR_SYNC_ACK_READY);
    push_sync_ack(2u, 1u, g.seq, MOTOR_SYNC_ACK_READY);
    CanMaster_Task(&m, stub_now());
    CHECK(g.state == CAN_GROUP_COMMITTING);
    stub_set_send_busy(1);
    CHECK(CanMaster_SendSync(&m, 1u, g.seq, MOTOR_SYNC_COMMIT) == 0);
    push_sync_ack(1u, 1u, g.seq, MOTOR_SYNC_ACK_COMMITTED);
    CanMaster_Task(&m, stub_now());
    CHECK(queued_frame(CAN_COB_SYNC, MOTOR_SYNC_COMMIT) == 1u);
    push_sync_ack(2u, 1u, g.seq, MOTOR_SYNC_ACK_COMMITTED);
    CanMaster_Task(&m, stub_now());
    CHECK(g.startup_pending);
    CHECK(queued_frame(CAN_COB_SYNC, MOTOR_SYNC_COMMIT) == 0u);
    CHECK(CanMaster_SendSync(&m, 1u, g.seq, MOTOR_SYNC_COMMIT) == 0);
    CanGroup_Stop(&g, CAN_GROUP_STOP_USER, stub_now());
    CHECK(queued_frame(CAN_COB_SYNC, MOTOR_SYNC_COMMIT) == 0u);
    CHECK(queued_frame(CAN_COB(CAN_FUNC_RPDO1, 1u), -1) > 0u);
    stub_set_send_busy(0);
}

static void test_group_retry_only_missing_member(void)
{
    const int32_t targets[2] = {90000, 90000};
    setup_all();
    configure_all();
    CHECK(CanGroup_MovePTP(&g, targets, stub_now()));
    CanMaster_Task(&m, stub_now());
    push_sync_ack(1u, 1u, g.seq, MOTOR_SYNC_ACK_READY);
    CanMaster_Task(&m, stub_now());
    CHECK(g.state == CAN_GROUP_PREPARING && g.ready_mask == 1u);
    CHECK(queued_frame(CAN_COB_SYNC, MOTOR_SYNC_COMMIT) == 0u);
    stub_advance(g.commit_retry_ms);
    CanGroup_Task(&g, stub_now());
    CanMaster_Task(&m, stub_now());
    CHECK(count_rpdo_cmd(1u, MOTOR_CMD_MOVE) == 1u);
    CHECK(count_rpdo_cmd(2u, MOTOR_CMD_MOVE) == 2u);
    CHECK(count_rpdo_cmd(1u, MOTOR_CMD_ENABLE) == 0u);
    CHECK(count_rpdo_cmd(1u, MOTOR_CMD_NOP) == 0u);
    CHECK(g.state == CAN_GROUP_PREPARING);
}

static void test_group_rejects_old_firmware(void)
{
    const int32_t targets[2] = {90000, 90000};
    setup_all();
    configure_all();
    CanMaster_Find(&m, 1u)->proto_ver = MOTOR_PROTO_V14;
    CHECK(!CanGroup_MovePTP(&g, targets, stub_now()));
    CHECK(CanMaster_StageTargetEx(&m, 1u, targets[0], 1u, 1u) != 0);
    CHECK(!CanMaster_IsGroupActive(&m));
    CHECK(stub_tx_count() == 0u);
}

/* X启动失败不得放行Y/Z；已放行后X异常也必须立即停全部。 */
static void test_x_rejection_guards_other_axes(void)
{
    MotionRequest req;
    MotionStatus st;
    for(unsigned reason=0;reason<2;reason++) {
        setup_all();configure_all();CHECK(zero_all()==MOTION_OK);
        memset(&req,0,sizeof(req));req.axis_mask=MOTION_AXIS_MASK;
        req.x_mm=5;req.y_mm=5;req.z_mm=5;
        CHECK(Motion_Submit(&req,0)==MOTION_OK);
        pump_until_running(MOTION_AXIS_MASK);
        CHECK(CanMaster_Find(&m,3u)->rpdo_setangle_submit_count==0u);
        CHECK(CanMaster_Find(&m,4u)->rpdo_setangle_submit_count==0u);
        if(reason) {
            drive_group_running();
            for(unsigned k=0;k<5;k++)run_once();
            CHECK(CanMaster_Find(&m,3u)->rpdo_setangle_submit_count>0u);
        }
        g.state=CAN_GROUP_IDLE;g.stop_reason=CAN_GROUP_STOP_ACK_REJECTED;
        Motion_Task(stub_now());
        CHECK(Motion_GetStatus(&st)==0 && st.state==MOTION_STATE_FAULT);
        CHECK(st.fault==MOTION_FAULT_GROUP);
        CHECK(!Motion_IsActive());
        CHECK(!CanMaster_Find(&m,3u)->ctrl_active);
        CHECK(!CanMaster_Find(&m,4u)->ctrl_active);
        if(!reason) {
            CHECK(CanMaster_Find(&m,3u)->rpdo_setangle_submit_count==0u);
            CHECK(CanMaster_Find(&m,4u)->rpdo_setangle_submit_count==0u);
        }
    }
}

#include "test_session.inc"

static void test_y_clearance_bounded_entry(void)
{
    MotionStatus ms;MotionRequest req={0};uint32_t id;
    setup_all();CHECK(zero_all()==MOTION_OK);
    req.axis_mask=MOTION_AXIS_Y;req.y_mm=-16.0;
    CHECK(Motion_Submit(&req,&id)==MOTION_ERR_PARAM);
    CHECK(Motion_SubmitYClearance(-16.01,&id)==MOTION_ERR_PARAM);
    CHECK(Motion_SubmitYClearance(0.01,&id)==MOTION_ERR_PARAM);
    CHECK(Motion_SubmitYClearance(-16.0,&id)==MOTION_OK);
    CHECK(Motion_GetStatus(&ms)==0 && ms.target_mdeg[2]==720000); /* 16mm=2圈 */
    CHECK(ms.axis_mask==MOTION_AXIS_Y && ms.request_id==id);
}

static void test_per_axis_mechanics(void)
{
    MotionStatus st;MotionRequest req={0};
    setup_all();configure_all();CHECK(zero_all()==MOTION_OK);
    set_node_pos(1u,360000);set_node_pos(2u,360000);
    set_node_pos(3u,360000);set_node_pos(4u,360000);
    CHECK(Motion_GetStatus(&st)==0);
    CHECK(fabs(st.feedback_mm[0]+8.0)<1e-9);
    CHECK(fabs(st.feedback_mm[1]+8.0)<1e-9);
    CHECK(fabs(st.feedback_mm[2]-2.0)<1e-9);
    CHECK(Motion_NodeReferenceMatches(1u,0,8.0));
    CHECK(Motion_NodeReferenceMatches(2u,0,8.0));
    CHECK(!Motion_NodeReferenceMatches(1u,0,7.99));
    CHECK(Motion_NodeReferenceMatches(3u,0,8.0));
    CHECK(Motion_NodeReferenceMatches(4u,0,2.0));
    CHECK(!Motion_NodeReferenceMatches(3u,0,7.99));
    set_node_pos(1u,1350);CHECK(Motion_NodeReferenceMatches(1u,0,0.03));
    set_node_pos(1u,1351);CHECK(!Motion_NodeReferenceMatches(1u,0,0.03));
    set_node_pos(3u,1350);CHECK(Motion_NodeReferenceMatches(3u,0,0.03));
    set_node_pos(3u,1351);CHECK(!Motion_NodeReferenceMatches(3u,0,0.03));
    CHECK(!Motion_NodeReferenceMatches(5u,0,1.0));
    CHECK(!Motion_NodeReferenceMatches(0u,0,1.0));
    CHECK(!Motion_NodeReferenceMatches(1u,0,-1.0));
    CHECK(!Motion_NodeReferenceMatches(1u,0,NAN));
    set_node_pos(1u,INT32_MAX);
    CHECK(!Motion_NodeReferenceMatches(1u,INT32_MIN,1.0));
    setup_all();configure_all();CHECK(zero_all()==MOTION_OK);
    req.axis_mask=MOTION_AXIS_X;req.x_mm=30.0;
    CHECK(Motion_Submit(&req,0)==MOTION_OK);
    CHECK(Motion_GetStatus(&st)==0);
    CHECK(st.target_mdeg[0]==-1350000 && st.target_mdeg[1]==-1350000);
    setup_all();configure_all();CHECK(zero_all()==MOTION_OK);
    req.axis_mask=MOTION_AXIS_Y;req.y_mm=30.0;
    CHECK(Motion_Submit(&req,0)==MOTION_OK);CHECK(Motion_GetStatus(&st)==0);
    CHECK(st.target_mdeg[2]==-1350000); /* 30mm=3.75圈，保持Y方向映射 */
}

static unsigned count_param_writes(uint8_t node,uint16_t index)
{
    unsigned count=0;
    for(uint32_t i=0;i<stub_tx_count();i++) {
        const CanFrame *f=stub_tx_at(i);
        if(f->id==CAN_COB(CAN_FUNC_RSDO,node) && f->data[0]==CAN_SDO_WRITE_4 &&
           can_get_u16(f->data+1)==index)count++;
    }
    return count;
}
static void test_linear_parameter_table_and_limits(void)
{
    const uint8_t axes[]={MOTION_AXIS_X,MOTION_AXIS_Y,MOTION_AXIS_Z};
    MotionAngularParams converted={0},unchanged;
    MotionAxisParams custom;
    CHECK(MotionParams_Get(0u)==0);
    for(unsigned i=0;i<3;i++) {
        CHECK(MotionParams_Convert(axes[i],MotionParams_Get(axes[i]),&converted)==0);
        CHECK(converted.max_speed_dps==1440.0f && converted.max_accel_dps2==10800.0f);
        CHECK(converted.position_tol_mdeg==(axes[i]==MOTION_AXIS_Y?500:2000));
        CHECK(converted.settle_speed_dps==(axes[i]==MOTION_AXIS_Y?12.5f:50.0f));
    }
    custom=*MotionParams_Get(MOTION_AXIS_X);custom.max_speed_mm_s=8.0;custom.max_accel_mm_s2=60.0;
    CHECK(MotionParams_Convert(MOTION_AXIS_X,&custom,&converted)==0);
    CHECK(converted.max_speed_dps==360.0f && converted.max_accel_dps2==2700.0f);
    custom=*MotionParams_Get(MOTION_AXIS_Y);custom.max_speed_mm_s=32.01;
    CHECK(MotionParams_Convert(MOTION_AXIS_Y,&custom,&converted)<0);
    custom=*MotionParams_Get(MOTION_AXIS_X);custom.max_speed_mm_s=8;custom.max_accel_mm_s2=60;
    CHECK(MotionParams_Convert(MOTION_AXIS_X,&custom,&converted)==0);
    unchanged=converted;custom.max_speed_mm_s=32.01;
    CHECK(MotionParams_Convert(MOTION_AXIS_X,&custom,&converted)<0);
    CHECK(memcmp(&unchanged,&converted,sizeof(converted))==0);
    custom=*MotionParams_Get(MOTION_AXIS_Y);custom.max_accel_mm_s2=NAN;
    CHECK(MotionParams_Convert(MOTION_AXIS_Y,&custom,&converted)<0);
    custom=*MotionParams_Get(MOTION_AXIS_Z);custom.position_tol_mm=0;
    CHECK(MotionParams_Convert(MOTION_AXIS_Z,&custom,&converted)<0);
    CHECK(MotionParams_Convert(0,MotionParams_Get(MOTION_AXIS_X),&converted)<0);
    custom=*MotionParams_Get(MOTION_AXIS_X);custom.settle_speed_mm_s=33;
    CHECK(MotionParams_Convert(MOTION_AXIS_X,&custom,&converted)<0);
}
static void test_config_cache_and_manual_change(void)
{
    float manual=600.0f;
    setup_all();
    for(unsigned k=0;k<40;k++) {
        Motion_Task(stub_now());CanMaster_Task(&m,stub_now());ack_pending_sdo();
        CanMaster_Task(&m,stub_now());stub_advance(1);
    }
    for(uint8_t id=1;id<=4;id++) {
        CHECK(Motion_NodeConfigured(id));
        CHECK(count_param_writes(id,MOTOR_OD_VEL_MEAS_CLAMP)==1);
        CHECK(count_param_writes(id,MOTOR_OD_MAX_SPEED)==1);
        CHECK(count_param_writes(id,MOTOR_OD_MAX_ACCEL)==1);
    }
    stub_tx_clear();
    for(unsigned k=0;k<20;k++){Motion_Task(stub_now());CanMaster_Task(&m,stub_now());stub_advance(1);}
    CHECK(stub_tx_count()==0);
    CHECK(CanMaster_SdoWrite(&m,3u,MOTOR_OD_MAX_SPEED,0,&manual,4,0,0)==0);
    CHECK(!Motion_NodeConfigured(3u) && Motion_NodeConfigured(1u));
    for(unsigned k=0;k<40;k++) {
        Motion_Task(stub_now());CanMaster_Task(&m,stub_now());ack_pending_sdo();
        CanMaster_Task(&m,stub_now());stub_advance(1);
    }
    CHECK(Motion_NodeConfigured(3u));
    CHECK(count_param_writes(3u,MOTOR_OD_MAX_SPEED)==2);
    CHECK(count_param_writes(3u,MOTOR_OD_MAX_ACCEL)==1);
    CHECK(count_param_writes(1u,MOTOR_OD_MAX_SPEED)==0);
    for(uint32_t i=0;i<stub_tx_count();i++) {
        const CanFrame *f=stub_tx_at(i);
        if(CAN_COB_FUNC(f->id)==CAN_FUNC_RSDO && can_get_u16(f->data+1)==MOTOR_OD_MAX_ACCEL) {
            float value;memcpy(&value,f->data+4,4);CHECK(value==10800.0f);
        }
    }
}
static void test_accel_rejection_stops_before_motion(void)
{
    MotionRequest req={0};MotionStatus st;
    setup_all();CHECK(zero_all()==0);reject_accel_node=3;
    req.axis_mask=MOTION_AXIS_Y;req.y_mm=1;
    CHECK(Motion_Submit(&req,0)==0);
    for(unsigned k=0;k<160;k++) {
        Motion_Task(stub_now());CanMaster_Task(&m,stub_now());ack_pending_sdo();
        CanMaster_Task(&m,stub_now());stub_advance(10);
        Motion_GetStatus(&st);if(st.state==MOTION_STATE_FAULT)break;
    }
    CHECK(st.state==MOTION_STATE_FAULT && !Motion_NodeConfigured(3u));
    CHECK(!any_set_angle());reject_accel_node=0;
}
static void test_old_config_callback_cannot_complete_new_generation(void)
{
    CanSdoDone old=0;void *old_context=0;
    setup_all();Motion_Task(stub_now());CanMaster_Task(&m,stub_now());
    for(unsigned i=0;i<CAN_MASTER_SDO_DEPTH;i++)if(m.sdo[i].in_use && m.sdo[i].node==3) {
        old=m.sdo[i].done;old_context=m.sdo[i].done_ctx;
    }
    CHECK(old!=0);CanMaster_CancelNodeMotion(&m,3u);m.nodes[2].position_epoch++;
    Motion_Task(stub_now());CanMaster_Task(&m,stub_now());
    if(old)old(old_context,3u,MOTOR_OD_VEL_MEAS_CLAMP,0,CAN_SDO_OK,0,0);
    CHECK(!Motion_NodeConfigured(3u));
    for(unsigned i=0;i<CAN_MASTER_SDO_DEPTH;i++)if(m.sdo[i].in_use && m.sdo[i].node==3) {
        CHECK(m.sdo[i].index==MOTOR_OD_VEL_MEAS_CLAMP && m.sdo[i].done_ctx!=old_context);
    }
}

static void test_x_group_uses_motion_parameter_tolerances(void)
{
    MotionRequest req={0};
    setup_all();configure_all();CHECK(zero_all()==0);
    g.complete_tol_mdeg=123456;g.complete_vel_dps=999.0f;
    req.axis_mask=MOTION_AXIS_X;req.x_mm=1.0;
    CHECK(Motion_Submit(&req,0)==0);Motion_Task(stub_now());
    CHECK(g.complete_tol_mdeg==2000 && g.complete_vel_dps==50.0f);
}

static void test_clear_uses_new_verified_init_when_disable_history_lost(void)
{
    MotionRequest req={0};MotionStatus st;uint32_t accepted;
    setup_all();configure_all();CHECK(zero_all()==0);
    req.axis_mask=MOTION_AXIS_Y;req.y_mm=1;CHECK(Motion_Submit(&req,0)==0);
    accepted=stub_now();CHECK(Motion_Stop()==0);CanMaster_Task(&m,stub_now());
    m.tx_count=0;m.stop_pending_mask=m.nmt_stop_pending=m.nmt_node_pending_mask=0;
    m.session.required=1;m.session.state=CAN_SESSION_READY;m.session.verified_mask=15u;
    m.session.started=accepted+1u;stub_advance(10u);
    for(unsigned i=0;i<4;i++) {
        CanNode *n=&m.nodes[i];n->status_word=MOTOR_ST_ENC_OK;
        n->last_fb_ms=stub_now();n->last_fb_valid=1;n->fb_stale=n->hb_stale=0;
        n->ctrl_active=n->ctrl_pending=n->ctrl_repeat=n->pending_target=n->stop_pending=0;
        n->last_rpdo_submit_valid=0;
        m.session.ack_ms[i]=accepted+2u;m.session.epoch[i]=n->position_epoch;
    }
    CHECK(CanMaster_StoppedByInitAfter(&m,accepted));
    CHECK(Motion_ClearFault()==0);Motion_GetStatus(&st);CHECK(st.state==MOTION_STATE_IDLE);
    CHECK(!any_set_angle());
}

int main(void)
{
    test_clear_uses_new_verified_init_when_disable_history_lost();
    test_linear_parameter_table_and_limits();
    test_config_cache_and_manual_change();
    test_accel_rejection_stops_before_motion();
    test_old_config_callback_cannot_complete_new_generation();
    test_x_group_uses_motion_parameter_tolerances();
    test_per_axis_mechanics();
    test_y_clearance_bounded_entry();
    printf("== XYZ motion manager host tests ==\n");
    test_session_success_and_gates();
    test_session_bad_or_missing_ack();
    test_session_feedback_stop_epoch_and_wrap();
    test_session_readback_and_busy_transport();
    test_x_rejection_guards_other_axes();
    test_mapping_and_validation();
    test_reject_before_motion();
    test_enable_before_target_and_failure();
    test_x_done_yz_still_busy();
    test_stale_feedback_does_not_complete();
    test_arbitration_stop_and_late_feedback();
    test_new_request_does_not_resurrect_old_target();
    test_fault_and_busoff_cancel();
    test_bootup_invalidates_zero();
    test_single_axis_masks();
    test_tick_wrap();
    test_r1_wrap_rejected();
    test_r2_runtime_health();
    test_r2_real_feedback_age();
    test_r2_read_sdo_does_not_block_stability();
    test_r3_batch_hidden_sample_resets();
    test_r3_same_tick_duplicate_no_progress();
    test_r3_hb_does_not_refresh_feedback();
    test_r4_deadline_before_done();
    test_r4_preparing_deadline_no_target();
    test_r4_future_rx_tick_not_stale();
    test_r6_manual_pending_blocks_takeover();
    test_r7_submit_evidence_and_counter_wrap();
    test_r7_target_waiting_mailbox_not_started();
    test_r7_old_evidence_does_not_start();
    test_r8_clear_fault_requires_recovery();
    test_r8_clear_fault_rejects_stop_pending();
    test_r8_config_does_not_touch_manual_motion();
    test_r8_config_recovery_via_clear();
    test_idle_session_keepalive_recovers_comm_timeout();
    test_x_stage_and_commit_startup_confirm();
    test_x_duplicate_committed_does_not_extend_window();
    test_x_ready_member_encoder_loss_stops_group();
    test_x_fault_bit_without_emcy_stops_start();
    test_x_startup_confirm_timeout_stops_group();
    test_x_ready_timeout_without_commit();
    test_x_stop_during_startup_cancels_confirmation();
    test_done_stop_wait_roundtrip_keepalive();
    test_compact_runtime();
    test_compact_group();
    test_compact_motion_and_cancel();
    test_reset_requires_bootup();
    test_group_retry_coalescing();
    test_group_confirmation_cancels_retry();
    test_group_retry_only_missing_member();
    test_group_rejects_old_firmware();
    printf("checks=%d failures=%d\n", g_checks, g_fail);
    return g_fail ? 1 : 0;
}
