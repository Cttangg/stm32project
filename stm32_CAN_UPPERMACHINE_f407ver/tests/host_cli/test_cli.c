/* Host integration tests for the real CLI + master + group + UART path. */
#include "main.h"
#include "fake_hal_uart.h"
#include "uart.h"
#include "can_master.h"
#include "can_group.h"
#include "can_cli.h"
#include "motion_manager.h"
#include "pick_task.h"
#include "job_manager.h"
#include "vision_link.h"
#include "trajectory_generator.h"
#include "motor_profile.h"
#include "port_stub.h"
#include <stdio.h>
#include <string.h>

UART_HandleTypeDef huart1;
UART_HandleTypeDef huart2;
DMA_HandleTypeDef hdma_usart1_rx;
DMA_HandleTypeDef hdma_usart1_tx;

static uint32_t g_primask;
uint32_t fake_irq_save(void) { return g_primask; }
void fake_irq_disable(void) { g_primask = 1u; }
void fake_irq_enable(void) { g_primask = 0u; }

static int g_fail, g_checks;
#define CHECK(c) do { g_checks++; if (!(c)) { g_fail++; printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); } } while (0)

static CanMaster m;
static CanGroup g;
static uint16_t g_rxpos;

static void flush_cli(void)
{
    int i;
    for (i = 0; i < 400; i++) {
        (void)fake_uart_complete_tx();
        UART_Task();
        CanMaster_Task(&m, stub_now());
    }
}

static int out_has(const char *s)
{
    uint32_t n = fake_uart_tx_stream_len();
    const uint8_t *b = fake_uart_tx_stream();
    size_t mlen = strlen(s);
    uint32_t i;
    if (mlen == 0u || n < mlen) return 0;
    for (i = 0; i + mlen <= n; i++)
        if (memcmp(b + i, s, mlen) == 0) return 1;
    return 0;
}

static void feed(const char *s)
{
    size_t n = strlen(s);
    fake_uart_fill_rx(g_rxpos, (const uint8_t *)s, (uint16_t)n);
    g_rxpos = (uint16_t)(g_rxpos + n);
    fake_uart_fire_rx(HAL_UART_RXEVENT_IDLE, g_rxpos);
    flush_cli();
}

static void prep_node(uint8_t id)
{
    CanNode *n = CanMaster_Find(&m, id);
    n->state = CAN_NODE_OP;
    n->nmt_state = CAN_NODE_OP;
    n->mode_probed = 1u;
    n->pos_mode = CAN_POS_CONT;
    n->ver_probed = 1u;
    n->proto_ver = MOTOR_PROTO_V15;
    n->sync_cap_probed = 1u;
    n->profile_set = 1u;
    n->group_cfg_done = 1u;
    n->group_mode_done = 1u;
    n->group_id = 1u;
    n->have_pos = 1u;
    n->pos_cont_mdeg = 0;
    n->pos_mdeg = 0;
    n->hb_count = 1u;
    n->last_hb_ms = stub_now();
    n->last_fb_ms = stub_now();
    n->last_hb_valid = 1u;
    n->last_fb_valid = 1u;
    n->hb_stale = 0u;
    n->fb_stale = 0u;
    n->status_word = MOTOR_ST_ENABLED | MOTOR_ST_PID_ACTIVE | MOTOR_ST_ENC_OK;
    n->ctrl_active = 0u;
}

static void push_tpdo1(uint8_t id, uint16_t status, int32_t pos)
{
    uint8_t d[8];
    can_put_u16(d, status);
    can_put_i32(&d[2], pos);
    can_put_i16(&d[6], 0);
    stub_rx_push(CAN_COB(CAN_FUNC_TPDO1, id), d, 8, stub_now());
}

static void sdo_ack_write(uint8_t node, uint16_t index, uint8_t val)
{
    uint8_t r[8] = { 0 };
    r[0] = CAN_SDO_WRITE_ACK;
    can_put_u16(&r[1], index);
    r[3] = 0;
    r[4] = val;
    stub_rx_push(CAN_COB(CAN_FUNC_TSDO, node), r, 8, stub_now());
    CanMaster_Task(&m, stub_now());
}

static void sdo_abort(uint8_t node, uint16_t index)
{
    uint8_t r[8] = { 0 };
    r[0] = CAN_SDO_ABORT;
    can_put_u16(&r[1], index);
    r[3] = 0;
    can_put_u32(&r[4], CAN_ABORT_RANGE);
    stub_rx_push(CAN_COB(CAN_FUNC_TSDO, node), r, 8, stub_now());
    CanMaster_Task(&m, stub_now());
}

static void ack_all_pending_sdo(void)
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
        } else if (r->index == MOTOR_OD_POS_MODE) {
            resp[0] = CAN_SDO_READ_RESP_1;
            resp[4] = MOTOR_POSMODE_CONT;
        } else if (r->index == MOTOR_OD_SYNC_CAP) {
            resp[0] = CAN_SDO_READ_RESP_1;
            resp[4] = 0u;
        } else {
            resp[0] = CAN_SDO_READ_RESP_4;
        }
        stub_rx_push(CAN_COB(CAN_FUNC_TSDO, r->node), resp, 8, stub_now());
    }
}

static void pump_sdo_acks(void)
{
    uint8_t k;
    for (k = 0; k < 12u; k++) {
        ack_all_pending_sdo();
        CanMaster_Task(&m, stub_now());
    }
}

static void all_setup(void)
{
    CanNodeConfig cfg[4] = {
        { 1, "n1", 100, 10, 10, 50, 100, 0, 0xFF, 0 },
        { 2, "n2", 100, 10, 10, 50, 100, 0, 0xFF, 0 },
        { 3, "n3", 100, 10, 10, 50, 100, 0, 0xFF, 0 },
        { 4, "n4", 100, 10, 10, 50, 100, 0, 0xFF, 0 },
    };
    uint8_t members[2] = { 1u, 2u };
    uint8_t i;

    stub_port_reset();
    CHECK(CanMaster_Init(&m, &(CanPortConfig){0}, cfg, 4u, 0, 0) == 0);
    CHECK(CanGroup_Init(&g, &m, 1u, members, 2u));
    g.cfg_mask = 0x03u;
    g.state = CAN_GROUP_IDLE;
    g.fault_latched = 0u;
    for (i = 0; i < 4u; i++) prep_node((uint8_t)(i + 1u));
    CHECK(Motion_Init(&m, &g) == 0);
    Pick_Init(&m, &g);
    Vision_Init(0);
    Trajectory_Init(&m);
    Job_Init(&m);

    fake_uart_reset();
    UART_Init();
    CHECK(UART_Open(UART_P1) == UART_OK);
    CanCli_Init(&m, &g);
    g_rxpos = 0u;
    flush_cli();
    CHECK(out_has("NOT auto-disabled"));
    fake_uart_tx_stream_clear();
}

static void test_long_line_discarded(void)
{
    char line[160];
    uint32_t gen0;

    all_setup();
    gen0 = CanMaster_Find(&m, 1u)->motion_gen;
    strcpy(line, "move 1 1 ");
    while (strlen(line) < 80u) strcat(line, " ");
    feed(line);                                  /* 无换行前不能执行 */
    CHECK(!out_has("OK move"));
    CHECK(CanMaster_Find(&m, 1u)->motion_gen == gen0);
    feed("                                                                ");
    feed("\n");
    CHECK(out_has("line too long"));
    CHECK(!out_has("OK move"));
    CHECK(CanMaster_Find(&m, 1u)->motion_gen == gen0);
}

static void test_invalid_values_rejected(void)
{
    uint32_t gen0;

    all_setup();
    gen0 = CanMaster_Find(&m, 1u)->motion_gen;
    feed("move 1 nan\n");
    CHECK(out_has("turns must be finite"));
    feed("move 1 inf\n");
    feed("move 1 1e30\n");
    CHECK(out_has("move rejected"));
    feed("move 257 1\n");
    CHECK(out_has("node id must be 1..127"));
    feed("ol 1 1e3000\n");
    CHECK(out_has("deg/s must be finite"));
    CHECK(CanMaster_Find(&m, 1u)->motion_gen == gen0);
}

static void test_ok_reflects_api(void)
{
    int rc;

    all_setup();
    feed("move 1 1\n");
    CHECK(out_has("OK move 1"));
    CHECK(CanMaster_Find(&m, 1u)->motion_gen > 1u);

    feed("stop 1 2\n");
    CHECK(out_has("usage: stop"));
    rc = CanMaster_Stop(&m, 2u);
    CHECK(rc == 0);
}

static void test_group_lock_and_linked_stop(void)
{
    uint8_t members[2] = { 1u, 2u };

    all_setup();
    CHECK(CanMaster_GroupAcquire(&m, members, 2u) == 0);
    g.state = CAN_GROUP_RUNNING;

    feed("move 1 1\n");
    CHECK(out_has("group locked"));
    feed("stop 1\n");
    CHECK(out_has("OK group stop (linked node 1)"));
    CHECK(g.state == CAN_GROUP_IDLE);
    CHECK(CanMaster_IsGroupActive(&m) == 0u);
}

static void test_group_init_atomic(void)
{
    uint8_t saved0 = g.members[0], saved1 = g.members[1];

    all_setup();
    g.state = CAN_GROUP_RUNNING;
    feed("group init 9 3 4\n");
    CHECK(out_has("identity unchanged"));
    CHECK(g.group_id == 1u);
    CHECK(g.members[0] == saved0 && g.members[1] == saved1);

    g.state = CAN_GROUP_IDLE;
    feed("group init 5 1 1\n");
    CHECK(out_has("duplicate member"));
    feed("group init 5 1 257\n");
    CHECK(out_has("member id must be 1..127"));
    feed("group init 5 1 2 3 4 5\n");
    CHECK(out_has("too many members"));
    feed("group init 5 1 2 3 9\n");
    CHECK(g.group_id == 5u && g.members[3] == 9u);

    feed("group move 1 nan 2 1\n");
    CHECK(out_has("turns must be finite"));
    CHECK(g.state == CAN_GROUP_IDLE);
}

static void test_linkto_zero_warns(void)
{
    all_setup();
    feed("linkto 1 0\n");
    CHECK(out_has("WARN: user disables 0x2305"));
}

static void test_mode_clears_position_reference(void)
{
    CanNode *n;
    all_setup();
    n = CanMaster_Find(&m, 1u);
    n->have_pos = 1u;
    feed("mode 1 1\n");
    CHECK(out_has("MODE write pending"));
    CHECK(n->mode_pending == 1u);
    CHECK(n->have_pos == 1u);   /* 仅 ACK 成功后才清参考 */
}

static void test_mode_commit_only_after_ack(void)
{
    CanNode *n;

    all_setup();
    n = CanMaster_Find(&m, 1u);
    n->pos_mode = CAN_POS_WRAP;
    n->have_pos = 1u;
    feed("mode 1 1\n");
    CHECK(n->mode_pending == 1u);
    CHECK(n->pos_mode == CAN_POS_WRAP);          /* 未 ACK 不改元数据 */
    CHECK(CanMaster_MoveTurns(&m, 1u, 1.0f) == -2);
    CHECK(!out_has("OK move"));

    /* ACK 前旧模式 TPDO 可以到, 但相对运动仍被锁 */
    push_tpdo1(1u, MOTOR_ST_ENABLED | MOTOR_ST_PID_ACTIVE | MOTOR_ST_ENC_OK, 0);
    CanMaster_Task(&m, stub_now());
    CHECK(n->have_pos == 1u);
    CHECK(CanMaster_MoveTurns(&m, 1u, 1.0f) == -2);

    sdo_ack_write(1u, MOTOR_OD_POS_MODE, 1u);
    CHECK(n->mode_pending == 0u);
    CHECK(n->pos_mode == CAN_POS_CONT);
    CHECK(n->have_pos == 0u);                    /* ACK 后重新等反馈 */

    push_tpdo1(1u, MOTOR_ST_ENABLED | MOTOR_ST_PID_ACTIVE | MOTOR_ST_ENC_OK, 1000);
    CanMaster_Task(&m, stub_now());
    CHECK(CanMaster_MoveTurns(&m, 1u, 1.0f) == 0);
}

static void test_mode_failure_keeps_metadata(void)
{
    CanNode *n;

    all_setup();
    n = CanMaster_Find(&m, 1u);
    n->pos_mode = CAN_POS_WRAP;
    n->have_pos = 1u;
    feed("mode 1 0\n");
    CHECK(n->mode_pending == 1u);
    sdo_abort(1u, MOTOR_OD_POS_MODE);
    CHECK(n->mode_pending == 0u);
    CHECK(n->pos_mode == CAN_POS_WRAP);
    CHECK(CanMaster_MoveTurns(&m, 1u, 1.0f) == 0); /* 旧元数据仍可用 */
}

static void test_profile_commit_only_after_ack(void)
{
    CanNode *n;

    all_setup();
    n = CanMaster_Find(&m, 1u);
    n->profile_set = 0u;
    n->profile_manual = 0u;
    feed("profile 1 1\n");
    CHECK(n->profile_manual == 1u);
    CHECK(n->profile_set == 0u);                 /* 入队即成功是旧缺陷 */
    sdo_abort(1u, MOTOR_OD_PROFILE);
    CHECK(n->profile_set == 0u);

    feed("profile 1 1\n");
    sdo_ack_write(1u, MOTOR_OD_PROFILE, 1u);
    CHECK(n->profile_set == 1u);
    CHECK(n->profile_failed == 0u);
}

static void test_reserved_od_bypass_rejected(void)
{
    all_setup();
    feed("wr 1 0x2105 1\n");
    CHECK(out_has("use mode/profile command"));
    feed("wr 1 0x2107 1\n");
    CHECK(out_has("use mode/profile command"));
}

static void test_overflow_inputs_rejected(void)
{
    CanNode *n;

    all_setup();
    n = CanMaster_Find(&m, 1u);
    n->have_pos = 1u;
    feed("pos 1 1e30\n");
    CHECK(out_has("out of int32 mdeg range"));
    feed("softmin 1 1e30\n");
    CHECK(out_has("out of int32 mdeg range"));
    feed("move 1 1000000000000\n");
    CHECK(out_has("move rejected"));
    CHECK(n->motion_gen >= 1u);
}

static void test_axis_pending_cancelled_by_stop(void)
{
    all_setup();
    feed("axis zero\n");
    feed("axis 1 0 0\n");
    CHECK(CanCli_PendingMotion() == 1u);
    feed("stop 0\n");
    CHECK(CanCli_PendingMotion() == 0u);
    CHECK(CanMaster_Find(&m, 3u)->ctrl_active == 0u);
}

static void test_axis_first_config_at_tick_half(void)
{
    uint32_t i;
    int cfg_seen = 0;

    all_setup();
    stub_set_tick(0u);
    CanCli_Init(&m, &g);              /* 显式首次标志在 tick=0 初始化 */
    stub_set_tick(0x80000010u);
    fake_uart_tx_stream_clear();
    stub_tx_clear();
    CanCli_Task();
    CanMaster_Task(&m, stub_now());
    for (i = 0; i < stub_tx_count(); i++) {
        const CanFrame *f = stub_tx_at(i);
        if (f->id == CAN_COB(CAN_FUNC_RSDO, 1) && f->dlc == 8u &&
            can_get_u16(&f->data[1]) == MOTOR_OD_VEL_MEAS_CLAMP)
            cfg_seen = 1;
    }
    CHECK(cfg_seen);
}

static void test_stop_all_queue_full_print_consistent(void)
{
    uint8_t i;
    all_setup();
    for (i = 0; i < CAN_MASTER_TX_QUEUE; i++) {
        m.txq[i].id = CAN_COB_NMT;
        m.txq[i].len = 2;
        m.txq[i].prio = CAN_TX_PRIO_STOP;
        m.txq[i].critical = 1;
        m.txq[i].data[0] = CAN_NMT_STOP;
        m.txq[i].data[1] = 0;
    }
    m.tx_tail = 0; m.tx_head = 0; m.tx_count = CAN_MASTER_TX_QUEUE;
    feed("stop 0\n");
    CHECK(out_has("WARN: stop ALL pending retry"));
    CHECK(!out_has("OK stop ALL"));
}

static void test_axis_cli_units_and_status(void)
{
    all_setup();
    feed("axis status\n");
    CHECK(out_has("pitch mm/rev X=8.000 Y=8.000 Z=2.000"));
    feed("axis zero\n");
    CHECK(out_has("ZERO done"));
    feed("axis 1 2 3\n");
    CHECK(out_has("ACCEPTED axis req="));
    CHECK(out_has("state=PREPARING"));
    feed("axis status\n");
    CHECK(out_has("state=PREPARING"));
    CHECK(out_has("target cm: X=1.000 Y=2.000 Z=3.000"));
    feed("stop 0\n");
    CHECK(CanCli_PendingMotion() == 0u);
}

/* R1: real CLI mode write + SDO ACK + new TPDO must invalidate manager zero. */
static void test_mode_ack_invalidates_manager_zero(void)
{
    MotionStatus st;
    MotionRequest req;

    all_setup();
    feed("axis zero\n");
    CHECK(out_has("ZERO done"));
    CHECK(Motion_GetStatus(&st) == 0);
    CHECK(st.zero_valid_mask == MOTION_AXIS_MASK);

    feed("mode 3 0\n");
    CHECK(out_has("MODE write pending"));
    sdo_ack_write(3u, MOTOR_OD_POS_MODE, 0u);
    push_tpdo1(3u, MOTOR_ST_ENABLED | MOTOR_ST_PID_ACTIVE | MOTOR_ST_ENC_OK, 1000);
    CanMaster_Task(&m, stub_now());
    CanCli_Task();

    CHECK(Motion_GetStatus(&st) == 0);
    CHECK(!(st.zero_valid_mask & MOTION_AXIS_Y));

    memset(&req, 0, sizeof(req));
    req.axis_mask = MOTION_AXIS_Y;
    req.y_mm = 1.0;
    CHECK(Motion_Submit(&req, 0) == MOTION_ERR_NOT_READY);   /* WRAP rejected */
}

/* R5: arbitration follows the real group member set, not hard-coded X. */
static void test_group_arbitration_actual_members(void)
{
    MotionRequest req;

    all_setup();
    feed("group init 1 3 4\n");
    CHECK(out_has("OK group 1"));
    pump_sdo_acks();
    feed("axis zero y\n");
    CHECK(out_has("ZERO done"));

    memset(&req, 0, sizeof(req));
    req.axis_mask = MOTION_AXIS_Y;
    req.y_mm = 2.0;
    req.timeout_ms = 10000u;
    CHECK(Motion_Submit(&req, 0) == MOTION_OK);

    feed("group move 3 1 4 1\n");
    CHECK(out_has("conflict"));
    feed("group cfg\n");
    CHECK(out_has("conflict"));
    feed("group hb 1\n");
    CHECK(out_has("conflict"));
    feed("group limit 100\n");
    CHECK(out_has("conflict"));

    feed("group reset\n");
    CHECK(Motion_IsActive() == 0u);
}

static void test_group_12_stop_keeps_independent_y(void)
{
    MotionRequest req;

    all_setup();
    feed("axis zero y\n");
    CHECK(out_has("ZERO done"));
    memset(&req, 0, sizeof(req));
    req.axis_mask = MOTION_AXIS_Y;
    req.y_mm = 2.0;
    req.timeout_ms = 10000u;
    CHECK(Motion_Submit(&req, 0) == MOTION_OK);

    feed("group stop\n");
    CHECK(out_has("OK group stop"));
    CHECK(Motion_IsActive() == 1u);
    CHECK(Motion_Stop() == MOTION_OK);
}

static void test_clear_command_entry(void)
{
    all_setup();
    fake_uart_tx_stream_clear();
    feed("clear\n");
    CHECK(out_has("OK clear"));
    fake_uart_tx_stream_clear();
    feed("axis clear\n");
    CHECK(out_has("OK clear"));
}

static void test_pick_table_and_start_guards(void)
{
    PickRow row;
    uint32_t gen;
    all_setup();
    gen = CanMaster_Find(&m, 1u)->motion_gen;
    feed("pick row 1 20 30 -45 80 60\n");
    CHECK(out_has("OK pick"));
    CHECK(Pick_RowCount() == 1u);
    CHECK(Pick_GetRow(0u, &row) == PICK_OK);
    CHECK(row.x_mm == 20 && row.y_mm == 30 && row.deg == -45);
    CHECK(row.place_x_mm == 80 && row.place_y_mm == 60);
    {
        PickRow batch[2] = {row, row};
        batch[1].x_mm = -1;
        CHECK(Pick_LoadRows(batch, 2) == PICK_ERR_PARAM);
        CHECK(Pick_RowCount() == 1u);
        CHECK(Pick_GetRow(0, &row) == PICK_OK && row.x_mm == 20);
    }
    feed("pick row 3 20 30 0 80 60\n");
    CHECK(Pick_RowCount() == 1u);
    feed("pick row 2 nan 30 0 80 60\n");
    CHECK(Pick_RowCount() == 1u);
    feed("pick row 2 20 30 181 80 60\n");
    CHECK(Pick_RowCount() == 1u);
    feed("pick row 2 20 30 45 80 60\n");
    CHECK(Pick_RowCount() == 2u);
    feed("pick plan\n");
    CHECK(out_has("PREVIEW ONLY"));
    CHECK(out_has("Z work=0mm (pick zero); travel=6mm"));
    CHECK(out_has("R uses encoder zero"));
    CHECK(Pick_StepCount() == 15u);
    CHECK(strcmp(Pick_StepName(13u), "XY_HOME") == 0);
    CHECK(strcmp(Pick_StepName(14u), "Z_ZERO_END") == 0);
    CHECK(strcmp(Pick_StepName(7u), "XYR_PLACE") == 0);
    CHECK(strcmp(Pick_StepName(11u), "Z_CLEAR_AFTER_RELEASE") == 0);
    CHECK(strcmp(Pick_StepName(12u), "R_UNWIND") == 0);
    CHECK(Pick_MagnetReady() == 1);
    /* 本测试仅注册节点1..4，不能再将未注册电磁铁当空操作成功。 */
    CHECK(Pick_MagnetNotify(&m, 5u, 1u) == PICK_ERR_MAGNET);
    CHECK(Pick_MagnetNotify(&m, 5u, 0u) == PICK_ERR_MAGNET);
    feed("pick start\n");
    CHECK(!Pick_IsActive());
    CHECK(CanMaster_Find(&m, 1u)->motion_gen == gen);
    feed("pick clearrows\n");
    CHECK(Pick_RowCount() == 0u);
}

static void test_completed_group_accepts_next_xy(void)
{
    MotionRequest req;
    uint8_t i;
    all_setup();
    CHECK(Motion_SetZero(MOTION_AXIS_X | MOTION_AXIS_Y) == MOTION_OK);
    stub_set_tick(300u);
    g.state = CAN_GROUP_RUNNING;
    g.commit_ms = 1u;
    g.deadline_ms = 20000u;
    m.group_active = 1u;
    m.group_member_mask = 3u;
    for (i = 1u; i <= 3u; i++) {
        CanNode *n = CanMaster_Find(&m, i);
        n->last_fb_ms = stub_now();
        n->last_hb_ms = stub_now();
        n->status_word |= (4u << MOTOR_ST_STATE_SHIFT);
        n->sdo_inflight = 0u;
        if (i <= 2u) {
            n->group_owned = 1u;
            n->ctrl_active = 1u;
            n->have_sent = 0u;
            g.targets[i - 1u] = n->pos_cont_mdeg;
        }
    }
    CanGroup_Task(&g, stub_now());
    CHECK(g.state == CAN_GROUP_COMPLETE);
    CHECK(!CanMaster_IsGroupActive(&m));
    for (i = 1u; i <= 2u; i++) {
        CanNode *n = CanMaster_Find(&m, i);
        CHECK(!n->ctrl_active && !n->group_owned);
        CHECK(n->status_word & MOTOR_ST_PID_ACTIVE);
    }
    memset(&req, 0, sizeof(req));
    req.axis_mask = MOTION_AXIS_X | MOTION_AXIS_Y;
    req.x_mm = 20;
    req.y_mm = 20;
    CHECK(Motion_Submit(&req, 0) == MOTION_OK);
}

static int vision_test_send(const uint8_t *data, uint16_t length, uint16_t *written)
{
    (void)data; *written = length; return 0;
}
static void test_vision_cli_owns_axes_while_waiting(void)
{
    uint32_t generation;
    all_setup();
    Vision_Init(vision_test_send);
    generation = CanMaster_Find(&m, 1)->motion_gen;
    feed("vision hello 1234\n");
    CHECK(out_has("OK vision request queued"));
    CHECK(Vision_IsWaiting());
    fake_uart_tx_stream_clear();
    feed("move 1 1\n");
    CHECK(out_has("vision/trajectory owns axes"));
    CHECK(CanMaster_Find(&m, 1)->motion_gen == generation);
    feed("pick zero\n");
    CHECK(!out_has("OK pick"));
    feed("vision status\n");
    CHECK(out_has("HANDSHAKE"));
    feed("vision stop\n");
    CHECK(!Vision_IsWaiting());
    fake_uart_tx_stream_clear();
    feed("vision detect\n");
    CHECK(out_has("trajectory not ready"));
    CHECK(!Motion_IsActive());
}

static void test_preview_without_zero_keeps_task_and_axes(void)
{
    uint8_t frame[VISION_MAX_FRAME],payload[12]={0,1};
    uint16_t length;
    VisionResult result;
    MotionStatus motion;
    PickRow seed={20,30,45,80,60},saved;
    uint32_t generations[4];
    unsigned i;
    all_setup(); Vision_Init(vision_test_send);
    CHECK(Pick_SetRow(0,&seed)==PICK_OK);
    for(i=0;i<4;i++) generations[i]=CanMaster_Find(&m,(uint8_t)(i+1))->motion_gen;
    feed("vision hello 5678\n");Vision_Task(stub_now());
    length=Vision_Encode(frame,sizeof(frame),VISION_HELLO_ACK,5678,0,0,0);
    Vision_Feed(frame,length,stub_now());
    fake_uart_tx_stream_clear();
    feed("vision preview\n");
    CHECK(out_has("OK vision request queued"));
    CHECK(!out_has("trajectory not ready"));
    Vision_Task(stub_now());
    Vision_PutU16(payload+6,3000);Vision_PutU16(payload+8,3000);
    Vision_PutU16(payload+10,(uint16_t)-9000);
    length=Vision_Encode(frame,sizeof(frame),VISION_RESULT,5678,1,payload,sizeof(payload));
    Vision_Feed(frame,length,stub_now());Vision_Task(stub_now());
    CHECK(Vision_GetResult(&result)==1 && result.targets[0].deg==-9000);
    CHECK(!Vision_TakeResult(&result)); /* main的执行入口得不到预览结果 */
    CHECK(Motion_GetStatus(&motion)==0 && !motion.active && motion.request_id==0);
    CHECK(!Trajectory_IsActive() && !Pick_IsActive());
    CHECK(Pick_RowCount()==1 && Pick_GetRow(0,&saved)==0);
    CHECK(saved.x_mm==20 && saved.deg==45 && saved.place_x_mm==80);
    for(i=0;i<4;i++) CHECK(CanMaster_Find(&m,(uint8_t)(i+1))->motion_gen==generations[i]);
    feed("vision result\n");
    CHECK(out_has("validated=1 mode=PREVIEW"));
    CHECK(out_has("result_status=0 count=1"));
    CHECK(out_has("30.000") && out_has("-90.000"));
    CHECK(Vision_GetResult(&result)==1);
}

static void test_init_cli_and_motion_gate(void)
{
    all_setup();
    for(uint8_t i=0;i<m.node_count;i++)m.nodes[i].status_word|=(4u<<MOTOR_ST_STATE_SHIFT);
    feed("init nonsense\n");CHECK(out_has("usage: init [status]"));
    fake_uart_tx_stream_clear();feed("init status\n");CHECK(out_has("init=OFF"));
    fake_uart_tx_stream_clear();feed("init\n");CHECK(out_has("OK init requested"));
    CHECK(CanMaster_SessionBusy(&m));
    fake_uart_tx_stream_clear();feed("init status\n");CHECK(out_has("init=STOPPING"));
    fake_uart_tx_stream_clear();feed("move 3 1\n");CHECK(out_has("ERR: move rejected rc=-5"));
    CHECK(!CanMaster_Find(&m,3u)->ctrl_active);
    fake_uart_tx_stream_clear();feed("stop 0\n");CHECK(m.session.state==CAN_SESSION_FAILED);
    fake_uart_tx_stream_clear();feed("init status\n");CHECK(out_has("init=FAILED"));
}

static void test_output_cli(void)
{
    all_setup();stub_tx_clear();
    feed("output 3 1 1\n");
    CHECK(out_has("OK output queued"));
    CHECK(!out_has("SDO 3 0x2400.2 OK"));
    {
        uint8_t found=0;
        for(uint32_t i=0;i<stub_tx_count();i++) {
            const CanFrame *f=stub_tx_at(i);
            if(f->id==0x603u && f->data[0]==0x2fu && can_get_u16(f->data+1)==0x2400u) {
                CHECK(f->dlc==8u && f->data[3]==2u && f->data[4]==1u);found=1;
            }
        }
        CHECK(found);
    }
    pump_sdo_acks();flush_cli();CHECK(out_has("SDO 3 0x2400.2 OK"));
    fake_uart_tx_stream_clear();feed("output 3 2 1\n");CHECK(out_has("usage: output"));
    fake_uart_tx_stream_clear();feed("output 3 0 2\n");CHECK(out_has("usage: output"));
    fake_uart_tx_stream_clear();feed("output 0 0 1\n");CHECK(out_has("usage: output"));
}

static void test_job_cli(void)
{
    all_setup();feed("job status\n");CHECK(out_has("job=IDLE"));
    fake_uart_tx_stream_clear();feed("job capture\n");CHECK(out_has("ERR job"));
    fake_uart_tx_stream_clear();feed("job execute\n");CHECK(out_has("ERR job"));
    fake_uart_tx_stream_clear();feed("job nonsense\n");CHECK(out_has("usage: job"));
}

static void test_first_failure_cli_fields(void)
{
    all_setup();m.session.required=1;m.session.state=CAN_SESSION_FAILED;
    m.session.error=-3;m.session.fault_node=1;m.session.failed_from=CAN_SESSION_CONFIG;
    m.session.failed_code=MOTOR_FAULT_CAN_BUSOFF;m.session.failed_reg=MOTOR_FR_CAN;
    m.session.failed_status=MOTOR_ST_BUSOFF;m.session.failed_at=123u;
    feed("init status\n");
    CHECK(out_has("first_failure from=CONFIG code=0x4000 reg=0x0010"));
    m.nodes[0].first_emcy_valid=1;m.nodes[0].first_emcy_code=MOTOR_FAULT_CAN_BUSOFF;
    m.nodes[0].first_emcy_reg=MOTOR_FR_CAN;m.nodes[0].first_emcy_ms=123u;
    fake_uart_tx_stream_clear();feed("node 1\n");CHECK(out_has("first_emcy=0x4000/0x0010 at=123ms"));
    fake_uart_tx_stream_clear();feed("job status\n");
    CHECK(out_has("consumed=0 result_id=0"));
}

int main(void)
{
    test_first_failure_cli_fields();
    test_job_cli();
    test_output_cli();
    printf("== real CLI integration tests ==\n");
    test_long_line_discarded();
    test_init_cli_and_motion_gate();
    test_invalid_values_rejected();
    test_ok_reflects_api();
    test_group_lock_and_linked_stop();
    test_group_init_atomic();
    test_linkto_zero_warns();
    test_mode_clears_position_reference();
    test_mode_commit_only_after_ack();
    test_mode_failure_keeps_metadata();
    test_profile_commit_only_after_ack();
    test_reserved_od_bypass_rejected();
    test_overflow_inputs_rejected();
    test_axis_pending_cancelled_by_stop();
    test_axis_first_config_at_tick_half();
    test_axis_cli_units_and_status();
    test_mode_ack_invalidates_manager_zero();
    test_group_arbitration_actual_members();
    test_group_12_stop_keeps_independent_y();
    test_stop_all_queue_full_print_consistent();
    test_clear_command_entry();
    test_pick_table_and_start_guards();
    test_completed_group_accepts_next_xy();
    test_vision_cli_owns_axes_while_waiting();
    test_preview_without_zero_keeps_task_and_axes();
    printf("checks=%d failures=%d\n", g_checks, g_fail);
    return g_fail ? 1 : 0;
}
