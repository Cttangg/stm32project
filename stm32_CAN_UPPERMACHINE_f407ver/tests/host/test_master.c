#include "port_stub.h"
#include "can_master.h"
#include "node_output.h"
#include "can_group.h"
#include "motor_profile.h"
#include <stdio.h>
#include <string.h>
#include <math.h>

static int g_fail, g_checks;
#define CHECK(c) do { g_checks++; if (!(c)) { g_fail++; printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); } } while (0)

static CanMaster m;
static CanGroup grp;

static void push_hb(uint8_t id, uint8_t st, uint32_t tick)
{
    uint8_t d[1] = { st };
    stub_rx_push(CAN_COB(CAN_FUNC_HB, id), d, 1, tick);
}
static void push_tpdo1(uint8_t id, uint16_t status, int32_t pos, uint32_t tick)
{
    uint8_t d[8];
    can_put_u16(d, status);
    can_put_i32(&d[2], pos);
    can_put_i16(&d[6], 0);
    stub_rx_push(CAN_COB(CAN_FUNC_TPDO1, id), d, 8, tick);
}
static void prep_node(uint8_t id)
{
    CanNode *n = CanMaster_Find(&m, id);
    n->state = CAN_NODE_OP;
    n->nmt_state = CAN_NODE_OP;
    n->mode_probed = 1;
    n->ver_probed = 1;
    n->proto_ver = MOTOR_PROTO_V15;
    n->sync_cap_probed = 1;
    n->profile_set = 1;
    n->group_mode_done = 1;
    n->have_pos = 1;
    n->pos_cont_mdeg = 0;
    n->pos_mdeg = 0;
    n->hb_count = 1;
    n->last_hb_ms = stub_now();
    n->last_fb_ms = stub_now();
    n->last_hb_valid = 1u;
    n->last_fb_valid = 1u;
    n->hb_stale = 0;
    n->fb_stale = 0;
    n->status_word = MOTOR_ST_ENABLED | MOTOR_ST_PID_ACTIVE | MOTOR_ST_ENC_OK;
    n->ctrl_active = 0;
}
static void master_setup(uint8_t nodes)
{
    CanNodeConfig cfg[4] = {
        { 1, "n1", 100, 10, 10, 50, 100, 0, 0xFF, 0 },
        { 2, "n2", 100, 10, 10, 50, 100, 0, 0xFF, 0 },
        { 3, "n3", 100, 10, 10, 50, 100, 0, 0xFF, 0 },
        { 4, "n4", 100, 10, 10, 50, 100, 0, 0xFF, 0 },
    };
    uint8_t i;
    stub_port_reset();
    CHECK(nodes <= 4u);
    CHECK(CanMaster_Init(&m, &(CanPortConfig){0}, cfg, nodes, 0, 0) == 0);
    for (i = 0; i < nodes; i++) prep_node((uint8_t)(i + 1));
    stub_tx_clear();
}

static void test_tick_snapshot_no_false_timeout(void)
{
    master_setup(1);
    stub_set_tick(1001);
    push_hb(1, CAN_ST_OPERATIONAL, 1001);
    push_tpdo1(1, MOTOR_ST_ENABLED | MOTOR_ST_PID_ACTIVE | MOTOR_ST_ENC_OK, 0, 1001);
    CanMaster_Task(&m, 1000);
    CanNode *n = CanMaster_Find(&m, 1);
    CHECK(n->hb_stale == 0);
    CHECK(n->fb_stale == 0);
    CHECK(n->state == CAN_NODE_OP);
}

static void test_backlog_old_frame_does_not_refresh(void)
{
    CanNode *n;
    master_setup(1);
    n = CanMaster_Find(&m, 1);
    n->last_hb_ms = 5000;
    n->last_hb_valid = 1u;
    n->hb_count = 2;
    stub_set_tick(5001);
    push_hb(1, CAN_ST_OPERATIONAL, 1000);   /* 积压老帧 */
    CanMaster_Task(&m, 5001);
    CHECK(n->last_hb_ms == 5000);           /* 不得回退/刷新 */
}

static void test_stable_priority_order(void)
{
    uint32_t i;
    master_setup(2);
    /* 同类 NMT: Reset1 Reset2 Start1 Start2, 应保持 FIFO */
    CHECK(CanMaster_SendNmt(&m, CAN_NMT_RESET_NODE, 1) == 0);
    CHECK(CanMaster_SendNmt(&m, CAN_NMT_RESET_NODE, 2) == 0);
    CHECK(CanMaster_SendNmt(&m, CAN_NMT_START, 1) == 0);
    CHECK(CanMaster_SendNmt(&m, CAN_NMT_START, 2) == 0);
    CanMaster_Task(&m, stub_now());
    CHECK(stub_tx_count() == 4);
    for (i = 0; i < 4; i++) CHECK(stub_tx_at(i)->id == CAN_COB_NMT);
    CHECK(stub_tx_at(0)->data[1] == 1 && stub_tx_at(0)->data[0] == CAN_NMT_RESET_NODE);
    CHECK(stub_tx_at(1)->data[1] == 2 && stub_tx_at(1)->data[0] == CAN_NMT_RESET_NODE);
    CHECK(stub_tx_at(2)->data[1] == 1 && stub_tx_at(2)->data[0] == CAN_NMT_START);
    CHECK(stub_tx_at(3)->data[1] == 2 && stub_tx_at(3)->data[0] == CAN_NMT_START);
}

static void test_queue_full_stop_reserved(void)
{
    int i;
    uint32_t k;
    master_setup(1);
    CanNode *n = CanMaster_Find(&m, 1);
    n->ctrl_active = 1;
    n->ctrl_pending = 0;
    n->next_ctrl_ms = 0;
    stub_set_send_fail(1);
    for (i = 0; i < 40; i++) {
        stub_advance(1);
        CanMaster_Task(&m, stub_now());
    }
    /* 队列已满; 关键 STOP 仍应入队并驱逐 NOP */
    CHECK(CanMaster_Stop(&m, 1) == 0);
    stub_set_send_fail(0);
    CanMaster_Task(&m, stub_now());
    {
        int found = 0;
        for (k = 0; k < stub_tx_count(); k++) {
            const CanFrame *f = stub_tx_at(k);
            if (f->id == CAN_COB(CAN_FUNC_RPDO1, 1) && f->dlc == 8 &&
                f->data[0] == MOTOR_CMD_DISABLE) found = 1;
        }
        CHECK(found);
    }
}

static void test_enqueue_fail_does_not_advance(void)
{
    int i;
    uint32_t before;
    master_setup(1);
    CanNode *n = CanMaster_Find(&m, 1);
    n->ctrl_active = 1;
    n->ctrl_pending = 0;
    n->next_ctrl_ms = 0;
    stub_set_send_fail(1);
    for (i = 0; i < 20; i++) CanMaster_SendNmt(&m, CAN_NMT_START, 1);

    CanMaster_SendTarget(&m, 1, 123000);
    before = n->ctrl_tx;
    CanMaster_Task(&m, stub_now());         /* 队列满 → SET_ANGLE 入队失败 */
    CHECK(n->ctrl_pending == 1);            /* 不能清 pending */
    CHECK(n->ctrl_tx == before);            /* 不能伪增成功 */
    CHECK(n->ctrl_repeat == 2);
}

static int g_sdo_done;
static CanSdoResult g_sdo_res;
static void sdo_cb(void *ctx, uint8_t node, uint16_t index, uint8_t sub,
                   CanSdoResult res, const uint8_t *data, uint8_t len)
{
    (void)ctx; (void)node; (void)index; (void)sub; (void)data; (void)len;
    g_sdo_done++;
    g_sdo_res = res;
}
static void sdo_cb_ctx(void *ctx, uint8_t node, uint16_t index, uint8_t sub,
                       CanSdoResult res, const uint8_t *data, uint8_t len)
{
    (void)node; (void)index; (void)sub; (void)data; (void)len;
    if (ctx) (*(int *)ctx)++;
    g_sdo_res = res;
}
static CanSdoReq *sdo_req_by_node(uint8_t node)
{
    uint8_t i;
    for (i = 0; i < CAN_MASTER_SDO_DEPTH; i++)
        if (m.sdo[i].in_use && m.sdo[i].node == node) return &m.sdo[i];
    return 0;
}
static uint32_t count_sdo_tx(uint8_t node)
{
    uint32_t i, n = 0;
    for (i = 0; i < stub_tx_count(); i++) {
        const CanFrame *f = stub_tx_at(i);
        if (f->id == CAN_COB(CAN_FUNC_RSDO, node)) n++;
    }
    return n;
}

static void test_sdo_timer_after_actual_send(void)
{
    uint8_t resp[8] = {0};
    master_setup(1);
    g_sdo_done = 0;
    stub_set_send_fail(1);
    CHECK(CanMaster_SdoRead(&m, 1, MOTOR_OD_POS_MODE, 0, sdo_cb, 0) == 0);
    stub_advance(60);
    CanMaster_Task(&m, stub_now());         /* 尚未入邮箱: 不能超时 */
    CHECK(g_sdo_done == 0);

    stub_set_send_fail(0);
    stub_advance(2);
    CanMaster_Task(&m, stub_now());         /* tx_pump 实际提交 */
    stub_advance(2);
    CanMaster_Task(&m, stub_now());         /* 开始 SDO 超时计时 */
    CHECK(g_sdo_done == 0);

    /* 正确响应 (index/sub/read type) 应完成 */
    resp[0] = CAN_SDO_READ_RESP_1;
    can_put_u16(&resp[1], MOTOR_OD_POS_MODE);
    resp[3] = 0;
    resp[4] = 0;
    stub_rx_push(CAN_COB(CAN_FUNC_TSDO, 1), resp, 8, stub_now());
    CanMaster_Task(&m, stub_now());
    CHECK(g_sdo_done == 1);
    CHECK(g_sdo_res == CAN_SDO_OK);
}

static void test_sdo_wrong_sub_ignored(void)
{
    uint8_t resp[8] = {0};
    master_setup(1);
    g_sdo_done = 0;
    CHECK(CanMaster_SdoRead(&m, 1, MOTOR_OD_POS_MODE, 0, sdo_cb, 0) == 0);
    CanMaster_Task(&m, stub_now());
    resp[0] = CAN_SDO_READ_RESP_1;
    can_put_u16(&resp[1], MOTOR_OD_POS_MODE);
    resp[3] = 7;                            /* 错误 sub */
    resp[4] = 0;
    stub_rx_push(CAN_COB(CAN_FUNC_TSDO, 1), resp, 8, stub_now());
    CanMaster_Task(&m, stub_now());
    CHECK(g_sdo_done == 0);

    resp[3] = 0;
    resp[0] = CAN_SDO_WRITE_ACK;            /* 读请求收到写 ACK: 拒绝 */
    stub_rx_push(CAN_COB(CAN_FUNC_TSDO, 1), resp, 8, stub_now());
    CanMaster_Task(&m, stub_now());
    CHECK(g_sdo_done == 0);
}

static void test_sdo_per_transaction_submit(void)
{
    uint8_t resp[8] = {0};
    int done1 = 0, done2 = 0;
    CanSdoReq *r, *r2;

    master_setup(2);
    stub_set_send_budget(1);       /* 只允许 1 个 SDO 真正进入邮箱 */

    CHECK(CanMaster_SdoRead(&m, 1, MOTOR_OD_POS_MODE, 0, sdo_cb_ctx, &done1) == 0);
    CHECK(CanMaster_SdoRead(&m, 2, MOTOR_OD_POS_MODE, 0, sdo_cb_ctx, &done2) == 0);
    CanMaster_Task(&m, stub_now());   /* 节点1提交, 节点2仅排队 */

    r = sdo_req_by_node(1);
    r2 = sdo_req_by_node(2);
    CHECK(r && r->sent == 1);
    CHECK(r2 && r2->sent == 0 && r2->queued == 1);

    /* 节点1的正确响应只完成节点1 */
    resp[0] = CAN_SDO_READ_RESP_1;
    can_put_u16(&resp[1], MOTOR_OD_POS_MODE);
    resp[3] = 0;
    resp[4] = 0;
    stub_rx_push(CAN_COB(CAN_FUNC_TSDO, 1), resp, 8, stub_now());
    CanMaster_Task(&m, stub_now());
    CHECK(done1 == 1);
    CHECK(done2 == 0);

    /* 节点2仍未被任何其他节点的提交计数“带成功” */
    stub_advance(60);
    CanMaster_Task(&m, stub_now());
    CHECK(done2 == 0);
    r2 = sdo_req_by_node(2);
    CHECK(r2 && r2->sent == 0);

    stub_set_send_budget(-1);
    CanMaster_Task(&m, stub_now());   /* 现在才真正提交节点2 */
    r2 = sdo_req_by_node(2);
    CHECK(r2 && r2->sent == 1);
    stub_advance(10);
    CanMaster_Task(&m, stub_now());
    CHECK(done2 == 0);

    stub_rx_push(CAN_COB(CAN_FUNC_TSDO, 2), resp, 8, stub_now());
    CanMaster_Task(&m, stub_now());
    CHECK(done2 == 1);
    CHECK(g_sdo_res == CAN_SDO_OK);
}

static void test_sdo_retry_budget_not_burned_queued(void)
{
    uint8_t resp[8] = {0};
    CanSdoReq *r;
    uint32_t n0;

    master_setup(1);
    g_sdo_done = 0;
    stub_set_send_fail(1);
    CHECK(CanMaster_SdoRead(&m, 1, MOTOR_OD_POS_MODE, 0, sdo_cb, 0) == 0);

    /* 队列满期间反复调度不得消耗重试次数 */
    {
        int i;
        for (i = 0; i < 5; i++) {
            stub_advance(2);
            CanMaster_Task(&m, stub_now());
        }
    }
    r = sdo_req_by_node(1);
    CHECK(r && r->queued == 1 && r->sent == 0);
    CHECK(r->retries == CAN_MASTER_SDO_RETRIES);
    CHECK(g_sdo_done == 0);

    stub_set_send_fail(0);
    CanMaster_Task(&m, stub_now());
    r = sdo_req_by_node(1);
    CHECK(r && r->sent == 1);
    n0 = count_sdo_tx(1);

    /* 首次响应超时: 消耗一次重试并真正重新提交 */
    stub_advance(CAN_MASTER_SDO_TIMEOUT_MS + 1u);
    CanMaster_Task(&m, stub_now());
    r = sdo_req_by_node(1);
    CHECK(r && r->sent == 1 && r->retries == CAN_MASTER_SDO_RETRIES - 1u);
    CHECK(count_sdo_tx(1) == n0 + 1u);

    /* 2ms 内不得重复排队 */
    stub_advance(2);
    CanMaster_Task(&m, stub_now());
    CHECK(count_sdo_tx(1) == n0 + 1u);

    resp[0] = CAN_SDO_READ_RESP_1;
    can_put_u16(&resp[1], MOTOR_OD_POS_MODE);
    resp[3] = 0;
    resp[4] = 0;
    stub_rx_push(CAN_COB(CAN_FUNC_TSDO, 1), resp, 8, stub_now());
    CanMaster_Task(&m, stub_now());
    CHECK(g_sdo_done == 1);
}

static void test_busoff_cancels_queued_sdo(void)
{
    master_setup(1);
    g_sdo_done = 0;
    stub_set_send_fail(1);
    CHECK(CanMaster_SdoWrite(&m, 1, MOTOR_OD_POS_MODE, 0, (uint8_t[]){ 1 }, 1,
                             sdo_cb, 0) == 0);
    CanMaster_Task(&m, stub_now());
    CHECK(g_sdo_done == 0);
    CHECK(sdo_req_by_node(1) != 0);

    stub_set_bus_off(1);
    CanMaster_Task(&m, stub_now());
    CHECK(g_sdo_done == 1);
    CHECK(g_sdo_res == CAN_SDO_BUSY);
    CHECK(sdo_req_by_node(1) == 0);

    /* Bus-Off 恢复后, 已结束的旧写请求不得重新发出 */
    stub_tx_clear();
    stub_set_bus_off(0);
    stub_set_send_fail(0);
    stub_advance(10);
    CanMaster_Task(&m, stub_now());
    CanMaster_Task(&m, stub_now());
    CHECK(count_sdo_tx(1) == 0u);
}

static void test_hb_fb_independent(void)
{
    master_setup(1);
    CanNode *n = CanMaster_Find(&m, 1);
    n->last_hb_ms = 1000; n->last_fb_ms = 1000;
    n->last_hb_valid = 1u; n->last_fb_valid = 1u;
    stub_set_tick(1060);
    CanMaster_Task(&m, 1060);
    CHECK(n->hb_stale == 1);
    CHECK(n->state == CAN_NODE_LOST);
    CHECK(n->fb_stale == 0);                /* 反馈尚未到 100ms */

    stub_set_tick(1110);
    CanMaster_Task(&m, 1110);
    CHECK(n->fb_stale == 1);                /* LOST 后仍独立评估 FB */
}

static void test_short_tpdo_ignored(void)
{
    uint8_t d[4] = {0};
    master_setup(1);
    CanNode *n = CanMaster_Find(&m, 1);
    n->have_pos = 0;
    n->last_fb_ms = 1000;
    stub_set_tick(1001);
    stub_rx_push(CAN_COB(CAN_FUNC_TPDO1, 1), d, 4, 1001);
    CanMaster_Task(&m, 1001);
    CHECK(n->have_pos == 0);
    CHECK(n->last_fb_ms == 1000);
}

static void group_setup(void)
{
    uint8_t members[2] = { 1, 2 };
    master_setup(2);
    CHECK(CanGroup_Init(&grp, &m, 1, members, 2));
}

static void test_group_stop_semantics(void)
{
    uint32_t i;
    int has_group_stop_sync = 0;
    group_setup();
    grp.state = CAN_GROUP_RUNNING;
    grp.fault_latched = 0;
    CanGroup_Stop(&grp, CAN_GROUP_STOP_USER, stub_now());
    CHECK(grp.state == CAN_GROUP_IDLE);
    CHECK(grp.fault_latched == 0);
    CanMaster_Task(&m, stub_now());
    for (i = 0; i < stub_tx_count(); i++) {
        const CanFrame *f = stub_tx_at(i);
        if (f->id == CAN_COB_SYNC && f->dlc >= 4 && f->data[3] == MOTOR_SYNC_GROUP_STOP)
            has_group_stop_sync = 1;
    }
    CHECK(!has_group_stop_sync);

    grp.state = CAN_GROUP_RUNNING;
    CanGroup_Stop(&grp, CAN_GROUP_STOP_NODE_FAULT, stub_now());
    CHECK(grp.state == CAN_GROUP_FAULT);
    CHECK(grp.fault_latched == 1);
}

static void test_group_running_node_fault(void)
{
    group_setup();
    CanNode *a = CanMaster_Find(&m, 1);
    CanNode *b = CanMaster_Find(&m, 2);
    a->status_word = MOTOR_ST_ENABLED | MOTOR_ST_PID_ACTIVE | MOTOR_ST_ENC_OK;
    b->status_word = MOTOR_ST_ENABLED | MOTOR_ST_PID_ACTIVE | MOTOR_ST_ENC_OK;
    a->fb_stale = b->fb_stale = 0;
    a->nmt_state = b->nmt_state = CAN_NODE_OP;
    b->status_word |= MOTOR_ST_FAULT;
    b->fault_code = MOTOR_FAULT_POS_ERR;

    grp.state = CAN_GROUP_RUNNING;
    grp.fault_latched = 0;
    grp.commit_ms = 1000;
    grp.deadline_ms = 60000;
    CanGroup_Task(&grp, 1200);
    CHECK(grp.state == CAN_GROUP_FAULT);
    CHECK(grp.fault_latched == 1);
    CHECK(grp.stop_reason == CAN_GROUP_STOP_NODE_FAULT);
}

static int tx_has_nmt(uint8_t cmd, uint8_t node)
{
    uint32_t i;
    for (i = 0; i < stub_tx_count(); i++) {
        const CanFrame *f = stub_tx_at(i);
        if (f->id == CAN_COB_NMT && f->dlc >= 2 &&
            f->data[0] == cmd && f->data[1] == node) return 1;
    }
    return 0;
}

static void test_group_reset_transaction(void)
{
    group_setup();
    CanNode *a = CanMaster_Find(&m, 1);
    CanNode *b = CanMaster_Find(&m, 2);
    stub_set_tick(1000);
    CanGroup_Reset(&grp);
    CanMaster_Task(&m, 1000);
    CHECK(tx_has_nmt(CAN_NMT_RESET_NODE, 1));
    CHECK(tx_has_nmt(CAN_NMT_RESET_NODE, 2));
    CHECK(!tx_has_nmt(CAN_NMT_START, 1));    /* 先等 Reset 确认, 不抢跑 Start */

    /* 两个成员上报 BOOTUP (tick 晚于 reset 起始) */
    stub_set_tick(1100);
    push_hb(1, CAN_ST_BOOTUP, 1100);
    push_hb(2, CAN_ST_BOOTUP, 1100);
    CanMaster_Task(&m, 1100);
    stub_tx_clear();
    stub_set_tick(1400);                     /* > settle */
    CanGroup_Task(&grp, 1400);
    CanMaster_Task(&m, 1400);
    CHECK(tx_has_nmt(CAN_NMT_START, 1));
    CHECK(tx_has_nmt(CAN_NMT_START, 2));

    /* 成员 OP + 新鲜反馈 → Reset 完成 */
    a->nmt_state = b->nmt_state = CAN_NODE_OP;
    a->state = b->state = CAN_NODE_OP;
    a->status_word = b->status_word = MOTOR_ST_ENABLED | MOTOR_ST_PID_ACTIVE | MOTOR_ST_ENC_OK;
    a->fault_code = b->fault_code = 0;
    a->fb_stale = b->fb_stale = 0;
    a->last_fb_ms = b->last_fb_ms = 1500;
    a->last_hb_ms = b->last_hb_ms = 1500;
    a->nmt_state = b->nmt_state = CAN_NODE_OP;
    stub_set_tick(1900);
    CanGroup_Task(&grp, 1900);
    CHECK(grp.reset_pending == 0);
    CHECK(grp.state == CAN_GROUP_IDLE);
    CHECK(grp.fault_latched == 0);
}

static void test_busoff_clears_pending(void)
{
    master_setup(1);
    CanNode *n = CanMaster_Find(&m, 1);
    n->ctrl_active = 1;
    CanMaster_SendTarget(&m, 1, 1000);
    stub_set_bus_off(1);
    CanMaster_Task(&m, stub_now());
    CHECK(n->ctrl_active == 0);
    CHECK(n->ctrl_pending == 0);
    CHECK(m.tx_count == 0);
}

/* ------------------------------------------------------------------------- */
/*  第 1 轮新增: 失败关闭 / 代次 / 组占用 / BOOTUP / 时间戳 / 输入校验        */
/* ------------------------------------------------------------------------- */
static int tx_has_rpdo_cmd(uint8_t node, uint8_t cmd)
{
    uint32_t i;
    for (i = 0; i < stub_tx_count(); i++) {
        const CanFrame *f = stub_tx_at(i);
        if (f->id == CAN_COB(CAN_FUNC_RPDO1, node) && f->dlc == 8u &&
            f->data[0] == cmd) return 1;
    }
    return 0;
}

static int txq_has_rpdo(uint8_t node, uint8_t cmd)
{
    uint8_t i;
    for (i = 0; i < m.tx_count; i++) {
        CanTxItem *q = &m.txq[(uint8_t)((m.tx_tail + i) % CAN_MASTER_TX_QUEUE)];
        if (q->id == CAN_COB(CAN_FUNC_RPDO1, node) && q->len >= 1u &&
            q->data[0] == cmd) return 1;
    }
    return 0;
}

static int txq_has_nmt_start(uint8_t node)
{
    uint8_t i;
    for (i = 0; i < m.tx_count; i++) {
        CanTxItem *q = &m.txq[(uint8_t)((m.tx_tail + i) % CAN_MASTER_TX_QUEUE)];
        if (q->id == CAN_COB_NMT && q->len >= 2u &&
            q->data[0] == CAN_NMT_START &&
            (q->data[1] == node || q->data[1] == 0u)) return 1;
    }
    return 0;
}

static void test_group_preparing_retry_same_seq(void)
{
    uint32_t i;
    int stage1 = 0, stage2 = 0;

    group_setup();
    grp.state = CAN_GROUP_PREPARING;
    grp.seq = 7u;
    grp.targets[0] = 1000;
    grp.targets[1] = 2000;
    grp.ready_mask = 0u;
    grp.deadline_ms = stub_now() + 1000u;
    grp.commit_tx_ms = stub_now() - 20u;

    CanGroup_Task(&grp, stub_now());
    CanMaster_Task(&m, stub_now());
    for (i = 0; i < stub_tx_count(); i++) {
        const CanFrame *f = stub_tx_at(i);
        if (f->id != CAN_COB(CAN_FUNC_RPDO1, 1) &&
            f->id != CAN_COB(CAN_FUNC_RPDO1, 2)) continue;
        if (f->data[0] == MOTOR_CMD_MOVE &&
            (f->data[7] & MOTOR_FLAG_STAGE_SYNC) &&
            can_get_u16(&f->data[5]) == 7u) {
            if (f->id == CAN_COB(CAN_FUNC_RPDO1, 1)) stage1 = 1;
            else stage2 = 1;
        }
    }
    CHECK(stage1 && stage2);   /* 20ms 后同 seq STAGE 确实重新上线 */
}

static void test_group_acquire_cancels_member_requests(void)
{
    uint8_t members[2] = { 1, 2 };
    CanNode *n;

    master_setup(2);
    stub_set_send_fail(1);
    CHECK(CanMaster_SendTarget(&m, 1, 5000) == 0);
    CHECK(CanMaster_SendTarget(&m, 2, 6000) == 0);
    CHECK(CanMaster_SendNmt(&m, CAN_NMT_START, 1) == 0);
    CanMaster_Task(&m, stub_now());
    CHECK(txq_has_rpdo(1, MOTOR_CMD_MOVE));
    CHECK(txq_has_rpdo(2, MOTOR_CMD_MOVE));
    CHECK(txq_has_nmt_start(1));

    CHECK(CanMaster_GroupAcquire(&m, members, 2u) == 0);
    CHECK(!txq_has_rpdo(1, MOTOR_CMD_MOVE));
    CHECK(!txq_has_rpdo(2, MOTOR_CMD_MOVE));
    CHECK(!txq_has_nmt_start(1));
    n = CanMaster_Find(&m, 1);
    CHECK(n->ctrl_active == 0 && n->ctrl_pending == 0);
    CHECK(stub_abort_tag_calls() >= 4u);       /* 每节点控制+SDO tag */
    stub_set_send_fail(0);
}

static void test_group_acquire_rejects_sdo_inflight(void)
{
    uint8_t members[2] = { 1, 2 };
    master_setup(2);
    CanMaster_Find(&m, 1)->sdo_inflight = 1u;
    CHECK(CanMaster_GroupAcquire(&m, members, 2u) == -2);
    CHECK(CanMaster_IsGroupActive(&m) == 0u);
}

static void test_speed_sdo_enqueue_fail_closes(void)
{
    master_setup(1);
    CanNode *n = CanMaster_Find(&m, 1);
    uint32_t before = stub_tx_count();

    n->have_pos = 1;
    n->pos_mode = CAN_POS_CONT;
    n->ver_probed = 1;
    n->proto_ver = MOTOR_PROTO_V15;
    m.sdo_count = CAN_MASTER_SDO_DEPTH;      /* 强制 SDO 入队失败 */

    CHECK(CanMaster_MoveTurnsRpm(&m, 1, 1.0f, 60.0f) == -3);
    CHECK(n->ctrl_active == 0);
    CHECK(n->ctrl_pending == 0);
    CHECK(n->pending_target == 0);
    CHECK(n->motion_err == CAN_MOTION_ERR_SPEED_SDO);
    CHECK(stub_tx_count() == before);        /* 不降级到不限速目标 */
    m.sdo_count = 0;
}

static void test_stop_invalidates_pending_sdo(void)
{
    master_setup(1);
    CanNode *n = CanMaster_Find(&m, 1);
    uint32_t gen;

    n->have_pos = 1;
    n->pos_mode = CAN_POS_CONT;
    stub_set_send_fail(1);
    CHECK(CanMaster_MoveTurnsRpm(&m, 1, 1.0f, 60.0f) == 0);
    CHECK(n->pending_target == 1);
    gen = n->motion_gen;
    CHECK(CanMaster_Stop(&m, 1) == 0);
    CHECK(n->motion_gen != gen);
    CHECK(n->pending_target == 0);
    CHECK(n->ctrl_active == 0);

    stub_advance(250);                        /* queued SDO 超时 -> 迟到回调 */
    CanMaster_Task(&m, stub_now());
    CHECK(n->ctrl_active == 0);               /* 不得重新启动旧目标 */
    stub_set_send_fail(0);
    CanMaster_Task(&m, stub_now());
    CHECK(!tx_has_rpdo_cmd(1, MOTOR_CMD_MOVE));
}

static void test_stop_cancels_queued_motion(void)
{
    uint8_t i;
    master_setup(1);
    CanNode *n = CanMaster_Find(&m, 1);

    n->have_pos = 1;
    n->pos_mode = CAN_POS_CONT;
    stub_set_send_fail(1);
    CHECK(CanMaster_SendTarget(&m, 1, 123000) == 0);
    CanMaster_Task(&m, stub_now());           /* SET_ANGLE 进入软件队列 */
    CHECK(m.tx_count >= 1);

    CHECK(CanMaster_Stop(&m, 1) == 0);
    for (i = 0; i < m.tx_count; i++) {
        CanTxItem *q = &m.txq[(uint8_t)((m.tx_tail + i) % CAN_MASTER_TX_QUEUE)];
        CHECK(!(q->id == CAN_COB(CAN_FUNC_RPDO1, 1) && q->data[0] == MOTOR_CMD_MOVE));
    }
    stub_set_send_fail(0);
    CanMaster_Task(&m, stub_now());
    CHECK(tx_has_rpdo_cmd(1, MOTOR_CMD_DISABLE));
    CHECK(!tx_has_rpdo_cmd(1, MOTOR_CMD_MOVE));
}

static void test_stop_reserved_when_queue_full(void)
{
    uint8_t i;
    master_setup(1);
    CanNode *n = CanMaster_Find(&m, 1);

    n->ctrl_active = 1;
    stub_set_send_fail(1);
    for (i = 0; i < CAN_MASTER_TX_QUEUE; i++)
        (void)CanMaster_SendNmt(&m, 0x55u, 1);   /* 非 START, 不被 Stop 取消 */
    CHECK(m.tx_count == CAN_MASTER_TX_QUEUE - CAN_MASTER_STOP_RESERVE);

    CHECK(CanMaster_Stop(&m, 1) == 0);         /* 使用保留槽 */
    CHECK(n->ctrl_active == 0);
    CHECK(m.tx_count == CAN_MASTER_TX_QUEUE);
    stub_set_send_fail(0);
}

static void test_stop_local_when_all_slots_are_stop(void)
{
    uint8_t i;
    master_setup(1);
    CanNode *n = CanMaster_Find(&m, 1);

    n->ctrl_active = 1;
    for (i = 0; i < CAN_MASTER_TX_QUEUE; i++) {
        m.txq[i].id = CAN_COB_NMT;
        m.txq[i].len = 2;
        m.txq[i].prio = CAN_TX_PRIO_STOP;
        m.txq[i].critical = 1;
        m.txq[i].is_sdo = 0;
        m.txq[i].token = 0;
    }
    m.tx_tail = 0; m.tx_head = 0; m.tx_count = CAN_MASTER_TX_QUEUE;

    CHECK(CanMaster_Stop(&m, 1) == -3);        /* 全 STOP 无法再加 */
    CHECK(n->ctrl_active == 0);                /* 但本地调度必须已停 */
    CHECK(n->stop_pending == 1);
    CHECK(m.stop_pending_mask != 0);

    m.tx_tail = 0; m.tx_head = 0; m.tx_count = 0;
    CanMaster_Task(&m, stub_now());            /* 有界重试补发 DISABLE */
    CHECK(n->stop_pending == 0);
    CHECK(m.stop_pending_mask == 0);
}

static int tx_has_nmt_cmd(uint8_t cmd, uint8_t node)
{
    uint32_t i;
    for (i = 0; i < stub_tx_count(); i++) {
        const CanFrame *f = stub_tx_at(i);
        if (f->id == CAN_COB_NMT && f->dlc >= 2u &&
            f->data[0] == cmd && f->data[1] == node) return 1;
    }
    return 0;
}

static void test_stop_all_invalidates_all_nodes(void)
{
    master_setup(4);
    stub_set_send_fail(1);
    CHECK(CanMaster_SendTarget(&m, 3, 3000) == 0);
    CHECK(CanMaster_SendTarget(&m, 4, 4000) == 0);
    CHECK(CanMaster_SendNmt(&m, CAN_NMT_START, 0) == 0);
    CanMaster_Task(&m, stub_now());
    CHECK(txq_has_rpdo(3, MOTOR_CMD_MOVE));
    CHECK(txq_has_rpdo(4, MOTOR_CMD_MOVE));

    CHECK(CanMaster_BroadcastStop(&m) == 0);
    CHECK(CanMaster_Find(&m, 3)->ctrl_active == 0);
    CHECK(CanMaster_Find(&m, 4)->ctrl_active == 0);
    CHECK(!txq_has_rpdo(3, MOTOR_CMD_MOVE));
    CHECK(!txq_has_rpdo(4, MOTOR_CMD_MOVE));
    CHECK(!txq_has_nmt_start(0));
    /* STOP 已在软件队列, 等待 tx_pump */
    CHECK(m.tx_count >= 1u);
    stub_set_send_fail(0);
    CanMaster_Task(&m, stub_now());
    CHECK(tx_has_nmt_cmd(CAN_NMT_STOP, 0));

    /* 显式 START 不得复活旧目标 */
    stub_tx_clear();
    CHECK(CanMaster_SendNmt(&m, CAN_NMT_START, 0) == 0);
    CanMaster_Task(&m, stub_now());
    CHECK(!tx_has_rpdo_cmd(3, MOTOR_CMD_MOVE));
    CHECK(!tx_has_rpdo_cmd(4, MOTOR_CMD_MOVE));
}

static void test_broadcast_stop_persistent_when_queue_full(void)
{
    uint8_t i;
    master_setup(1);
    for (i = 0; i < CAN_MASTER_TX_QUEUE; i++) {
        m.txq[i].id = CAN_COB_NMT;
        m.txq[i].len = 2;
        m.txq[i].prio = CAN_TX_PRIO_STOP;
        m.txq[i].critical = 1;
        m.txq[i].data[0] = CAN_NMT_STOP;
        m.txq[i].data[1] = 0;
    }
    m.tx_tail = 0; m.tx_head = 0; m.tx_count = CAN_MASTER_TX_QUEUE;

    CHECK(CanMaster_BroadcastStop(&m) == -3);
    CHECK(m.nmt_stop_pending == 1u);
    CHECK(CanMaster_Find(&m, 1)->ctrl_active == 0);

    m.tx_tail = 0; m.tx_head = 0; m.tx_count = 0;
    CanMaster_Task(&m, stub_now());
    CHECK(m.nmt_stop_pending == 0u);
    CHECK(tx_has_nmt_cmd(CAN_NMT_STOP, 0));
}

static void test_profile_failure_not_success(void)
{
    int i;
    master_setup(1);
    CanNode *n = CanMaster_Find(&m, 1);

    n->profile_set = 0;
    n->profile_retry = 0;
    n->profile_failed = 0;
    n->profile_next_ms = 0;
    n->cfg.want_profile = 0;
    n->state = CAN_NODE_OP;
    n->mode_probed = 1;
    n->ver_probed = 1;
    n->sdo_inflight = 0;
    n->cfg.hb_period_ms = 0;      /* 本测试只观察 profile, 不触发心跳超时降级 */
    n->cfg.fb_period_ms = 0;
    stub_set_send_fail(1);

    for (i = 0; i < 10; i++) {
        stub_advance(250);
        CanMaster_Task(&m, stub_now());
    }
    CHECK(n->profile_set == 0);                /* 失败不得冒充成功 */
    CHECK(n->profile_failed == 1);             /* 有界重试后锁定 */
    stub_set_send_fail(0);
}

static void test_group_blocks_single_axis_without_nop(void)
{
    uint8_t members[2] = { 1, 2 };
    uint32_t i;
    int saw_nop = 0;

    group_setup();
    CHECK(CanMaster_GroupAcquire(&m, members, 2u) == 0);
    CHECK(CanMaster_SendTarget(&m, 1, 1000) == -2);
    CHECK(CanMaster_MoveTurnsRpm(&m, 1, 1.0f, 30.0f) == -2);
    CHECK(CanMaster_Enable(&m, 1) == -2);
    CHECK(CanMaster_StageTarget(&m, 1, 1000, 1) == -2);

    {
        CanNode *n = CanMaster_Find(&m, 1);
        n->ctrl_active = 1;
        n->ctrl_pending = 1;
        n->ctrl_repeat = 2;
        n->next_ctrl_ms = 0;
    }
    stub_tx_clear();
    CanMaster_Task(&m, stub_now());
    for (i = 0; i < stub_tx_count(); i++) {
        const CanFrame *f = stub_tx_at(i);
        if (f->id == CAN_COB(CAN_FUNC_RPDO1, 1) && f->data[0] == MOTOR_CMD_NOP)
            saw_nop = 1;
        CHECK(!(f->id == CAN_COB(CAN_FUNC_RPDO1, 1) &&
                f->data[0] == MOTOR_CMD_MOVE));
    }
    CHECK(!saw_nop);
}

static void test_nmt_per_node_pending(void)
{
    uint8_t i;

    master_setup(2);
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

    CHECK(CanMaster_SendNmt(&m, CAN_NMT_STOP, 1) == -3);
    CHECK(CanMaster_SendNmt(&m, CAN_NMT_RESET_NODE, 2) == -3);
    CHECK((m.nmt_node_pending_mask & 0x03u) == 0x03u);

    /* 单节点 START 只清自己的 pending, 不覆盖另一节点的待停止意图 */
    CHECK(CanMaster_SendNmt(&m, CAN_NMT_START, 1) == -3);
    CHECK((m.nmt_node_pending_mask & 0x01u) == 0u);
    CHECK((m.nmt_node_pending_mask & 0x02u) != 0u);

    m.tx_tail = 0; m.tx_head = 0; m.tx_count = 0;
    stub_tx_clear();
    CanMaster_Task(&m, stub_now());
    CHECK(tx_has_nmt_cmd(CAN_NMT_RESET_NODE, 2));
    CHECK(!tx_has_nmt_cmd(CAN_NMT_RESET_NODE, 1));
    CHECK((m.nmt_node_pending_mask & 0x02u) == 0u);
}

static void test_bootup_cancels_transactions(void)
{
    master_setup(1);
    CanNode *n = CanMaster_Find(&m, 1);
    uint32_t gen0;

    n->have_pos = 1;
    n->pos_mode = CAN_POS_CONT;
    stub_set_send_fail(1);
    CHECK(CanMaster_SendTarget(&m, 1, 5000) == 0);
    CanMaster_Task(&m, stub_now());
    g_sdo_done = 0;
    CHECK(CanMaster_SdoRead(&m, 1, MOTOR_OD_POS_MODE, 0, sdo_cb, 0) == 0);
    CHECK(CanMaster_SendNmt(&m, CAN_NMT_START, 1) == 0);
    CanMaster_Task(&m, stub_now());
    CHECK(txq_has_rpdo(1, MOTOR_CMD_MOVE));
    CHECK(txq_has_nmt_start(1));
    gen0 = n->motion_gen;

    push_hb(1, CAN_ST_BOOTUP, stub_now());
    CanMaster_Task(&m, stub_now());
    CHECK(n->motion_gen != gen0);
    CHECK(n->ctrl_active == 0 && n->ctrl_pending == 0);
    CHECK(n->have_pos == 0);
    CHECK(sdo_req_by_node(1) == 0);
    CHECK(!txq_has_rpdo(1, MOTOR_CMD_MOVE));
    CHECK(!txq_has_nmt_start(1));
    CHECK(stub_abort_tag_calls() >= 2u);   /* 控制 tag + SDO tag 均取消 */

    /* 节点重启后迟到的 SDO 响应不得再完成/污染新配置 */
    {
        uint8_t resp[8] = {0};
        int done0 = g_sdo_done;
        resp[0] = CAN_SDO_READ_RESP_1;
        can_put_u16(&resp[1], MOTOR_OD_POS_MODE);
        stub_rx_push(CAN_COB(CAN_FUNC_TSDO, 1), resp, 8, stub_now());
        CanMaster_Task(&m, stub_now());
        CHECK(g_sdo_done == done0);
    }
    stub_set_send_fail(0);
}

static void test_hb_invalid_not_op(void)
{
    master_setup(1);
    CanNode *n = CanMaster_Find(&m, 1);
    push_hb(1, 0x55u, stub_now());
    CanMaster_Task(&m, stub_now());
    CHECK(n->state != CAN_NODE_OP);
    CHECK(n->nmt_state == CAN_NODE_PREOP);
    CHECK(n->hb_invalid_count == 1u);
}

static void test_mode_switch_clears_pos_reference(void)
{
    uint8_t resp[8] = {0};
    master_setup(1);
    CanNode *n = CanMaster_Find(&m, 1);

    n->mode_probed = 0;
    n->pos_mode = CAN_POS_UNKNOWN;
    n->have_pos = 1;
    n->pos_cont_mdeg = 1000;
    n->state = CAN_NODE_OP;
    n->sdo_inflight = 0;
    CanMaster_Task(&m, stub_now());           /* probe 0x2105 实际发出 */

    resp[0] = CAN_SDO_READ_RESP_1;
    can_put_u16(&resp[1], MOTOR_OD_POS_MODE);
    resp[3] = 0;
    resp[4] = 1;                              /* 连续模式 */
    stub_rx_push(CAN_COB(CAN_FUNC_TSDO, 1), resp, 8, stub_now());
    CanMaster_Task(&m, stub_now());
    CHECK(n->mode_probed == 1);
    CHECK(n->pos_mode == CAN_POS_CONT);
    CHECK(n->have_pos == 0);                  /* 旧展开参考已清 */
    CHECK(CanMaster_MoveTurns(&m, 1, 1.0f) == -1);
}

static void test_tick_half_period_and_wrap(void)
{
    master_setup(1);
    CanNode *n = CanMaster_Find(&m, 1);

    n->last_hb_valid = 0;
    n->last_hb_ms = 0;
    stub_set_tick(0x90000000u);
    push_hb(1, CAN_ST_OPERATIONAL, 0x90000000u);
    CanMaster_Task(&m, 0x90000000u);
    CHECK(n->last_hb_valid == 1u);
    CHECK(n->last_hb_ms == 0x90000000u);      /* 后半周期首帧也必须接受 */

    n->last_hb_ms = 0xFFFFFF00u;
    n->last_hb_valid = 1u;
    stub_set_tick(0x00000020u);
    push_hb(1, CAN_ST_OPERATIONAL, 0x00000020u);
    CanMaster_Task(&m, 0x00000020u);
    CHECK(n->last_hb_ms == 0x00000020u);      /* tick 回绕 */
}

static void test_tick_half_period_immediate_motion_and_profile(void)
{
    uint8_t i;
    int profile_seen = 0;
    CanNode *n;

    master_setup(1);
    n = CanMaster_Find(&m, 1);
    stub_set_tick(0x80000010u);

    /* 0 作为“立即”在 tick 后半周期会失败; 新动作应立即入队 */
    n->have_pos = 1;
    n->pos_mode = CAN_POS_CONT;
    CHECK(CanMaster_SendTarget(&m, 1, 123000) == 0);
    CanMaster_Task(&m, stub_now());
    CHECK(tx_has_rpdo_cmd(1, MOTOR_CMD_MOVE));

    /* BOOTUP 在 tick 后半周期重新初始化 profile deadline, 首次配置可推进 */
    push_hb(1, CAN_ST_BOOTUP, stub_now());
    CanMaster_Task(&m, stub_now());
    n->state = CAN_NODE_OP;
    n->mode_probed = 1;
    n->ver_probed = 1;
    n->proto_ver = MOTOR_PROTO_V15;
    n->sync_cap_probed = 1;
    n->sync_cap = 0;
    n->profile_set = 0;
    n->cfg.want_profile = 0;
    n->cfg.hb_period_ms = 0;
    n->cfg.fb_period_ms = 0;
    stub_tx_clear();
    CanMaster_Task(&m, stub_now());
    for (i = 0; i < stub_tx_count(); i++) {
        const CanFrame *f = stub_tx_at(i);
        if (f->id == CAN_COB(CAN_FUNC_RSDO, 1) && f->dlc == 8u &&
            can_get_u16(&f->data[1]) == MOTOR_OD_PROFILE)
            profile_seen = 1;
    }
    CHECK(profile_seen);
}

static void test_input_validation_no_can_motion(void)
{
    master_setup(1);
    CanNode *n = CanMaster_Find(&m, 1);
    uint32_t gen0;

    n->have_pos = 1;
    n->pos_mode = CAN_POS_CONT;
    gen0 = n->motion_gen;
    stub_tx_clear();

    CHECK(CanMaster_MoveTurnsRpm(&m, 1, NAN, 10.0f) == -2);
    CHECK(CanMaster_MoveTurnsRpm(&m, 1, INFINITY, 10.0f) == -2);
    CHECK(CanMaster_MoveTurnsRpm(&m, 1, 1.0e30f, 10.0f) == -2);
    CHECK(CanMaster_MoveTurnsRpm(&m, 1, 1.0f, NAN) == -2);
    CHECK(CanMaster_SetOpenLoopDps(&m, 1, NAN) == -2);
    CHECK(CanMaster_SetOpenLoopDps(&m, 1, 1.0e30f) == -2);
    CHECK(CanMaster_SetOpenLoopDps(&m, 1, INFINITY) == -2);
    CHECK(stub_tx_count() == 0u);
    CHECK(n->motion_gen == gen0);
}

static void test_group_move_nan_rejected(void)
{
    float turns[2] = { NAN, 1.0f };
    float huge[2] = { 1.0e30f, 0.0f };

    group_setup();
    CHECK(!CanGroup_MoveTurns(&grp, turns, stub_now()));
    CHECK(grp.state == CAN_GROUP_IDLE);
    CHECK(!CanGroup_MoveTurns(&grp, huge, stub_now()));
    CHECK(grp.state == CAN_GROUP_IDLE);
}

static void test_mailbox_busy_is_not_real_error(void)
{
    uint8_t i;
    CanNode *n;

    master_setup(1);
    n = CanMaster_Find(&m, 1);
    n->have_pos = 1u;
    n->pos_mode = CAN_POS_CONT;
    n->ctrl_active = 0u;
    n->cfg.session_keepalive = 1u;
    n->next_keepalive_ms = stub_now();

    stub_set_send_busy(1);
    for (i = 0; i < 4u; i++) {
        CanMaster_Task(&m, stub_now());
        stub_advance(5u);
    }
    CHECK(m.tx_busy > 0u);
    CHECK(m.tx_error == 0u);
    CHECK(CanPort_GetStats(&m.port)->tx_busy > 0u);
    CHECK(CanPort_GetStats(&m.port)->tx_fail == 0u);

    /* STOP still wins once the mailbox is free again */
    stub_set_send_busy(0);
    CHECK(CanMaster_Stop(&m, 1u) == 0);
    CanMaster_Task(&m, stub_now());
    CHECK(tx_has_rpdo_cmd(1u, MOTOR_CMD_DISABLE) == 1);
}

static float reply_hold_enter=MOTOR_PROFILE0_HOLD_ENTER_DEG;
static float reply_hold_exit=MOTOR_PROFILE0_HOLD_EXIT_DEG;
static float reply_pid[3]={MOTOR_PROFILE0_PID_KP,MOTOR_PROFILE0_PID_KI,MOTOR_PROFILE0_PID_KD};
static void startup_reply(uint8_t profile, float speed, float accel)
{
    unsigned i;
    for (i=0u; i<CAN_MASTER_SDO_DEPTH; i++) {
        CanSdoReq *r=&m.sdo[i];
        uint8_t data[8]={0};
        if (!r->in_use || !r->sent) continue;
        can_put_u16(&data[1],r->index);
        data[3]=r->sub;
        if (r->write) {
            CHECK(r->index==MOTOR_OD_PROFILE); /* 启动只能选profile，禁止覆盖参数 */
            data[0]=CAN_SDO_WRITE_ACK;
        }
        else if (r->index==MOTOR_OD_PROFILE) {
            data[0]=CAN_SDO_READ_RESP_1; data[4]=profile;
        } else {
            float value = r->index==MOTOR_OD_MAX_SPEED ? speed :
                (r->index==MOTOR_OD_DEADBAND_IN ? reply_hold_enter :
                (r->index==MOTOR_OD_DEADBAND_OUT ? reply_hold_exit :
                (r->index>=MOTOR_OD_PID_KP && r->index<=MOTOR_OD_PID_KD ? reply_pid[r->index-MOTOR_OD_PID_KP] : accel)));
            data[0]=CAN_SDO_READ_RESP_4;
            memcpy(&data[4],&value,4u);
        }
        stub_rx_push(CAN_COB(CAN_FUNC_TSDO,r->node),data,8,stub_now());
        return;
    }
    CHECK(0); /* 必须存在真正提交的配置请求 */
}

static void test_startup_readback_gate(void)
{
    unsigned i;
    CanNode *n;
    master_setup(1);
    n=CanMaster_Find(&m,1u);
    n->cfg.want_profile=1u;
    n->profile_set=0u;
    n->cfg.hb_period_ms=0u;
    n->cfg.fb_period_ms=0u;
    CHECK(CanMaster_SendTarget(&m,1u,90000)!=0);
    CHECK(CanMaster_MoveTurnsRpm(&m,1u,1,10)!=0);
    CHECK(CanMaster_Enable(&m,1u)!=0);
    CHECK(CanMaster_SetOpenLoopDps(&m,1u,10)!=0);
    CHECK(CanMaster_StageTargetEx(&m,1u,90000,1,1)!=0);
    for (i=0u;i<4u;i++) {
        CanMaster_Task(&m,stub_now());
        CHECK(!CanMaster_ConfigReady(n));
        startup_reply(1u,1440.0f,10800.0f);
        CanMaster_Task(&m,stub_now());
        CHECK((n->profile_set!=0u)==(i==3u));
    }
    CHECK(CanMaster_ConfigReady(n));
    CHECK(CanMaster_SendTarget(&m,1u,90000)==0);
    CanMaster_Task(&m,stub_now());
    CHECK(tx_has_rpdo_cmd(1u,MOTOR_CMD_MOVE));
    n->profile_manual=1u;
    push_hb(1u,CAN_ST_BOOTUP,stub_now());
    CanMaster_Task(&m,stub_now());
    CHECK(!CanMaster_ConfigReady(n));
    CHECK(!n->profile_manual);
    CHECK(CanMaster_SendTarget(&m,1u,90000)!=0);

    master_setup(1);
    n=CanMaster_Find(&m,1u);
    n->cfg.want_profile=1u;
    n->profile_set=0u;
    CanMaster_Task(&m,stub_now());
    startup_reply(1u,1440,10800);
    CanMaster_Task(&m,stub_now());
    startup_reply(0u,1440,10800); /* ACK 成功但读回 profile 不一致 */
    CanMaster_Task(&m,stub_now());
    CHECK(!CanMaster_ConfigReady(n));
    CHECK(n->profile_retry==1u);
    CHECK(CanMaster_SendTarget(&m,1u,90000)!=0);
}

static void test_command_speed_ceiling(void)
{
    float speed=1440.01f;
    master_setup(1);
    CHECK(CanMaster_SdoWrite(&m,1u,MOTOR_OD_MAX_SPEED,0u,&speed,4u,0,0)!=0);
    CHECK(CanMaster_MoveTurnsRpm(&m,1u,1,240.01f)!=0);
    CHECK(CanMaster_SetOpenLoopDps(&m,1u,1440.01f)!=0);
    CHECK(CanMaster_SetOpenLoopDps(&m,1u,-1440.01f)!=0);
    CHECK(CanMaster_UpdateSpeed(&m,1u,1440.01f)!=0);
    CHECK(stub_tx_count()==0u);
    speed=1440.0f;
    CHECK(CanMaster_SdoWrite(&m,1u,MOTOR_OD_MAX_SPEED,0u,&speed,4u,0,0)==0);
}

static void test_readback_speed_accel_and_r_axis(void)
{
    unsigned bad, i;
    CanNode *n;
    for (bad=0u;bad<2u;bad++) {
        master_setup(1);
        n=CanMaster_Find(&m,1u);
        n->cfg.want_profile=1u;
        n->profile_set=0u;
        for(i=0u;i<(bad ? 4u:3u);i++) {
            CanMaster_Task(&m,stub_now());
            startup_reply(1u,bad ? 1440.0f:1800.0f,bad ? 5400.0f:10800.0f);
            CanMaster_Task(&m,stub_now());
        }
        CHECK(!CanMaster_ConfigReady(n));
        CHECK(n->profile_retry==1u);
    }
    {
        CanNodeConfig cfg[5] = {
            {1,"X1",0,10,10,0,100,1,1,1}, {2,"X2",0,10,10,0,100,1,1,1},
            {3,"Y",0,10,10,0,100,1,1,1}, {4,"Z",0,10,10,0,100,1,1,1},
            {5,"R",0,10,10,0,100,1,0,1}
        };
        stub_port_reset();
        CHECK(CanMaster_Init(&m,&(CanPortConfig){0},cfg,5u,0,0)==0);
        for(i=1u;i<=5u;i++) prep_node((uint8_t)i);
        n=CanMaster_Find(&m,5u);
        n->profile_set=0u;
        CHECK(CanMaster_ConfigReady(CanMaster_Find(&m,1u)));
        CHECK(!CanMaster_ConfigReady(n));
        for(i=0u;i<9u;i++) {
            CanMaster_Task(&m,stub_now());
            CHECK(!CanMaster_ConfigReady(n));
            startup_reply(0u,1080.0f,5400.0f);
            CanMaster_Task(&m,stub_now());
            CHECK((n->profile_set!=0u)==(i==8u));
        }
        CHECK(CanMaster_ConfigReady(n));
        CHECK(n->cfg.want_profile==0u);
    }
}

static void test_profile0_hold_readback_mismatch(void)
{
    unsigned bad,i;
    for(bad=0;bad<2;bad++) {
        CanNode *n;
        master_setup(1);n=CanMaster_Find(&m,1);
        n->cfg.want_profile=0;n->profile_set=0;
        reply_hold_enter=bad?0.05f:MOTOR_PROFILE0_HOLD_ENTER_DEG;
        reply_hold_exit=bad?MOTOR_PROFILE0_HOLD_EXIT_DEG:0.50f;
        for(i=0;i<(bad?6u:5u);i++) {
            CanMaster_Task(&m,stub_now());startup_reply(0,1080,5400);CanMaster_Task(&m,stub_now());
        }
        CHECK(!CanMaster_ConfigReady(n));CHECK(n->profile_retry==1);
        CHECK(CanMaster_SendTarget(&m,1,90000)!=0);
    }
    reply_hold_enter=MOTOR_PROFILE0_HOLD_ENTER_DEG;
    reply_hold_exit=MOTOR_PROFILE0_HOLD_EXIT_DEG;
}

static void test_profile0_pid_readback_gate(void)
{
    unsigned bad,i;
    const float good[3]={MOTOR_PROFILE0_PID_KP,MOTOR_PROFILE0_PID_KI,MOTOR_PROFILE0_PID_KD};
    for(bad=0u;bad<6u;bad++) {
        CanNode *n;
        unsigned axis=bad%3u;
        master_setup(1);n=CanMaster_Find(&m,1);
        n->cfg.want_profile=0;n->profile_set=0;
        memcpy(reply_pid,good,sizeof(good));
        reply_pid[axis]=bad<3u?good[axis]+1.0f:NAN;
        for(i=0u;i<7u+axis;i++) {
            CanMaster_Task(&m,stub_now());startup_reply(0,1080,5400);CanMaster_Task(&m,stub_now());
        }
        CHECK(!CanMaster_ConfigReady(n));CHECK(n->profile_retry==1u);
        CHECK(CanMaster_SendTarget(&m,1,90000)!=0);
    }
    memcpy(reply_pid,good,sizeof(good));
}

static void test_node_output_address_and_ack(void)
{
    NodeOutput out={3u,1u};
    uint8_t ack[8]={CAN_SDO_WRITE_ACK,0x00,0x24,2,0,0,0,0};
    CanSdoReq *r;
    master_setup(3);g_sdo_done=0;
    CHECK(NodeOutput_Set(&m,&out,1u,sdo_cb,0)==0);
    CHECK(g_sdo_done==0);
    r=sdo_req_by_node(3u);
    CHECK(r && r->index==0x2400u && r->sub==2u && r->data[0]==1u);
    CHECK(!sdo_req_by_node(1u));
    CanMaster_Task(&m,stub_now());
    ack[3]=1;stub_rx_push(0x583u,ack,8u,stub_now());CanMaster_Task(&m,stub_now());
    CHECK(g_sdo_done==0);
    ack[3]=2;stub_rx_push(0x581u,ack,8u,stub_now());CanMaster_Task(&m,stub_now());
    CHECK(g_sdo_done==0);
    stub_rx_push(0x583u,ack,8u,stub_now());CanMaster_Task(&m,stub_now());
    CHECK(g_sdo_done==1 && g_sdo_res==CAN_SDO_OK);
    CHECK(NodeOutput_Set(&m,&out,2u,0,0)<0);
    out.channel=2;CHECK(NodeOutput_Set(&m,&out,1u,0,0)<0);
    out.channel=0;out.node_id=0;CHECK(NodeOutput_Set(&m,&out,1u,0,0)<0);
    out.node_id=3;
    m.session.required=1;m.session.state=CAN_SESSION_VERIFY;
    CHECK(NodeOutput_Set(&m,&out,1u,0,0)==-5);
    CHECK(NodeOutput_Set(&m,&out,0u,0,0)==0); /* INIT期间仍允许提交OFF。 */
    CanMaster_CancelNodeMotion(&m,3u);CHECK(!sdo_req_by_node(3u));
    m.session.required=0;
    CHECK(NodeOutput_Read(&m,&out,0,0)==0);
}

static void test_motion_parameter_revision(void)
{
    CanNode *n;float value=600.0f;uint8_t off=0;
    master_setup(1);n=CanMaster_Find(&m,1u);
    CHECK(n->motion_params_revision==0);
    CHECK(CanMaster_SdoWrite(&m,1u,MOTOR_OD_MAX_ACCEL,0,&value,4,0,0)==0);
    CHECK(n->motion_params_revision==1);
    CanMaster_CancelNodeMotion(&m,1u);
    CHECK(CanMaster_SdoWrite(&m,1u,MOTOR_OD_OUTPUT,1,&off,1,0,0)==0);
    CHECK(n->motion_params_revision==1);
    CanMaster_CancelNodeMotion(&m,1u);
    n->motion_params_revision=0xffffffffu;
    n->ctrl_active=1;n->motion_ack_valid=1;n->motion_ack_seq=n->motion_seq;
    n->motion_ack_status=MOTOR_SYNC_ACK_RUNNING;
    CHECK(CanMaster_UpdateSpeed(&m,1u,600.0f)==0);
    CHECK(n->motion_params_revision==1u);
    CHECK(CanMaster_UpdateSpeed(&m,1u,1440.01f)!=0);
    CHECK(n->motion_params_revision==1u);
}

static void test_first_failure_survives_timeout_and_old_emcy(void)
{
    CanNode *n;uint8_t fault[8]={0};
    master_setup(1);n=CanMaster_Find(&m,1);
    m.session.required=1;m.session.state=CAN_SESSION_CONFIG;
    m.session.started=stub_now();m.session.deadline=stub_now()+15000;
    can_put_u16(fault,MOTOR_FAULT_CAN_BUSOFF);fault[2]=MOTOR_FR_CAN;
    stub_rx_push(CAN_COB(CAN_FUNC_EMCY,1u),fault,8u,stub_now());CanMaster_Task(&m,stub_now());
    CHECK(m.session.state==CAN_SESSION_FAILED && m.session.failed_from==CAN_SESSION_CONFIG);
    CHECK(m.session.failed_code==MOTOR_FAULT_CAN_BUSOFF && m.session.failed_reg==MOTOR_FR_CAN);
    CHECK(n->first_emcy_valid && n->first_emcy_code==MOTOR_FAULT_CAN_BUSOFF);
    can_put_u16(fault,MOTOR_FAULT_CAN_TIMEOUT);
    stub_rx_push(CAN_COB(CAN_FUNC_EMCY,1u),fault,8u,stub_now());CanMaster_Task(&m,stub_now());
    CHECK(n->fault_code==MOTOR_FAULT_CAN_TIMEOUT && n->last_emcy_code==MOTOR_FAULT_CAN_TIMEOUT);
    CHECK(m.session.failed_code==MOTOR_FAULT_CAN_BUSOFF && n->first_emcy_code==MOTOR_FAULT_CAN_BUSOFF);
    n->status_word=MOTOR_ST_ENC_OK;stub_advance(10u);
    CHECK(CanMaster_RequestInit(&m,stub_now())==0);
    CHECK(!n->first_emcy_valid && m.session.failed_code==0);
    can_put_u16(fault,0x3000u);
    stub_rx_push(CAN_COB(CAN_FUNC_EMCY,1u),fault,8u,stub_now()-1u);CanMaster_Task(&m,stub_now());
    CHECK(m.session.state==CAN_SESSION_STOPPING && !n->first_emcy_valid);
    stub_rx_push(CAN_COB(CAN_FUNC_EMCY,1u),fault,8u,stub_now());CanMaster_Task(&m,stub_now());
    CHECK(m.session.state==CAN_SESSION_FAILED && m.session.failed_code==0x3000u);
}
static void test_verify_fault_readback_is_snapshotted(void)
{
    uint8_t response[8]={CAN_SDO_READ_RESP_2};
    master_setup(1);
    m.session.required=1;m.session.state=CAN_SESSION_VERIFY;m.session.field=1;
    m.session.started=stub_now();m.session.deadline=stub_now()+5000u;
    CanMaster_Task(&m,stub_now());CanMaster_Task(&m,stub_now());
    can_put_u16(response+1,MOTOR_OD_FAULT_CODE);can_put_u16(response+4,0x2001u);
    stub_rx_push(CAN_COB(CAN_FUNC_TSDO,1u),response,8u,stub_now());CanMaster_Task(&m,stub_now());
    CHECK(m.session.state==CAN_SESSION_FAILED && m.session.failed_code==0x2001u);
    CHECK(m.session.failed_from==CAN_SESSION_VERIFY);
}

static void test_preop_init_recovery_without_old_position(void)
{
    for(unsigned cold=0;cold<2;cold++) {
        CanNode *n;unsigned sent_init=0;
        master_setup(1);n=CanMaster_Find(&m,1u);n->status_word=MOTOR_ST_ENC_OK;n->sync_cap=7u;
        n->nmt_state=n->state=CAN_NODE_PREOP;n->have_pos=n->last_fb_valid=0;
        if(cold)n->mode_probed=n->ver_probed=n->sync_cap_probed=0;
        CHECK(CanMaster_RequestInit(&m,stub_now())==0);
        stub_advance(1u);push_hb(1u,CAN_ST_PREOP,stub_now());CanMaster_Task(&m,stub_now());
        for(unsigned k=0;k<30 && m.session.state!=CAN_SESSION_ACK;k++) {
            CanMaster_Task(&m,stub_now());
            for(unsigned i=0;i<CAN_MASTER_SDO_DEPTH;i++) {
                CanSdoReq *r=&m.sdo[i];uint8_t reply[8]={0};
                if(!r->in_use || !r->sent)continue;
                can_put_u16(reply+1,r->index);reply[3]=r->sub;
                if(r->index==MOTOR_OD_POS_MODE){reply[0]=CAN_SDO_READ_RESP_1;reply[4]=MOTOR_POSMODE_CONT;}
                else if(r->index==MOTOR_OD_SYNC_CAP){reply[0]=CAN_SDO_READ_RESP_1;reply[4]=7u;}
                else {reply[0]=CAN_SDO_READ_RESP_4;can_put_u32(reply+4,r->index==MOTOR_OD_IDENTITY?MOTOR_PROTO_V15:7u);}
                stub_rx_push(CAN_COB(CAN_FUNC_TSDO,1u),reply,8u,stub_now());
            }
            CanMaster_Task(&m,stub_now());stub_advance(1u);
        }
        CHECK(m.session.state==CAN_SESSION_ACK && m.session.session==8u);
        CHECK(!CanMaster_SessionReady(&m) && !n->last_fb_valid);
        CHECK(CanMaster_SendTarget(&m,1u,1000)==-5);
        for(uint32_t i=0;i<stub_tx_count();i++) {
            const CanFrame *f=stub_tx_at(i);
            if(f->id==CAN_COB_NMT && f->dlc==8u && f->data[0]==MOTOR_NMT_INIT)sent_init++;
        }
        CHECK(sent_init>0);
        {uint8_t ack[8]={0};can_put_u16(ack+1,m.session.cookie);ack[3]=MOTOR_SYNC_ACK_INIT_READY;
         can_put_u32(ack+4,m.session.session);stub_rx_push(CAN_COB(CAN_FUNC_SYNC_ACK,1u),ack,8u,stub_now());}
        CanMaster_Task(&m,stub_now());
        for(unsigned k=0;k<12;k++) {
            for(unsigned i=0;i<CAN_MASTER_SDO_DEPTH;i++) {
                CanSdoReq *r=&m.sdo[i];uint8_t reply[8]={0};
                if(!r->in_use || !r->sent)continue;
                reply[0]=r->index==MOTOR_OD_INIT_SESSION?CAN_SDO_READ_RESP_4:CAN_SDO_READ_RESP_2;
                can_put_u16(reply+1,r->index);reply[3]=r->sub;
                if(r->index==MOTOR_OD_INIT_SESSION)can_put_u32(reply+4,m.session.session);
                stub_rx_push(CAN_COB(CAN_FUNC_TSDO,1u),reply,8u,stub_now());
            }
            CanMaster_Task(&m,stub_now());stub_advance(1u);
        }
        CHECK(m.session.verified_mask==1u && !CanMaster_SessionReady(&m));
        push_hb(1u,CAN_ST_OPERATIONAL,stub_now());push_tpdo1(1u,MOTOR_ST_ENC_OK,0,stub_now());
        CanMaster_Task(&m,stub_now());
        CHECK(CanMaster_SessionReady(&m));
        CHECK(!(n->status_word&(MOTOR_ST_ENABLED|MOTOR_ST_PID_ACTIVE)));
        CHECK(CanMaster_StoppedByInitAfter(&m,m.session.started));
        CHECK(!CanMaster_StoppedByInitAfter(&m,m.session.started+1u));
        n->status_word|=MOTOR_ST_PID_ACTIVE;CHECK(!CanMaster_StoppedByInitAfter(&m,m.session.started));
        n->status_word=MOTOR_ST_ENC_OK;n->last_fb_ms=m.session.ack_ms[0];
        CHECK(!CanMaster_StoppedByInitAfter(&m,m.session.started));
    }
}

int main(void)
{
    test_preop_init_recovery_without_old_position();
    test_first_failure_survives_timeout_and_old_emcy();
    test_verify_fault_readback_is_snapshotted();
    test_motion_parameter_revision();
    test_node_output_address_and_ack();
    printf("== CAN master host tests ==\n");
    test_tick_snapshot_no_false_timeout();
    test_backlog_old_frame_does_not_refresh();
    test_stable_priority_order();
    test_queue_full_stop_reserved();
    test_enqueue_fail_does_not_advance();
    test_sdo_timer_after_actual_send();
    test_sdo_wrong_sub_ignored();
    test_sdo_per_transaction_submit();
    test_sdo_retry_budget_not_burned_queued();
    test_busoff_cancels_queued_sdo();
    test_hb_fb_independent();
    test_short_tpdo_ignored();
    test_group_stop_semantics();
    test_group_running_node_fault();
    test_group_reset_transaction();
    test_busoff_clears_pending();
    test_speed_sdo_enqueue_fail_closes();
    test_stop_invalidates_pending_sdo();
    test_stop_cancels_queued_motion();
    test_stop_reserved_when_queue_full();
    test_stop_local_when_all_slots_are_stop();
    test_group_preparing_retry_same_seq();
    test_group_acquire_cancels_member_requests();
    test_group_acquire_rejects_sdo_inflight();
    test_stop_all_invalidates_all_nodes();
    test_broadcast_stop_persistent_when_queue_full();
    test_profile_failure_not_success();
    test_group_blocks_single_axis_without_nop();
    test_nmt_per_node_pending();
    test_bootup_cancels_transactions();
    test_hb_invalid_not_op();
    test_mode_switch_clears_pos_reference();
    test_tick_half_period_and_wrap();
    test_tick_half_period_immediate_motion_and_profile();
    test_input_validation_no_can_motion();
    test_group_move_nan_rejected();
    test_mailbox_busy_is_not_real_error();
    test_startup_readback_gate();
    test_command_speed_ceiling();
    test_readback_speed_accel_and_r_axis();
    test_profile0_hold_readback_mismatch();
    test_profile0_pid_readback_gate();
    printf("checks=%d failures=%d\n", g_checks, g_fail);
    return g_fail ? 1 : 0;
}
