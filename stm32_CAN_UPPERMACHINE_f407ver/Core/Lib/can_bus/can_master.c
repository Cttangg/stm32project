/**
 ******************************************************************************
 * @file    can_master.c
 * @brief   CAN 主站管理机制实现 (第一版)
 *
 * 链路: 心跳监管 → OP → 探测位置模式 (OD 0x2105) → RPDO1 周期下发
 *       TPDO1 反馈 (WRAP 节点主站展开为连续角) / EMCY 汇总 / SDO 异步调参
 ******************************************************************************
 */
#include "can_master.h"
#include <string.h>
#include <math.h>

static void session_fail(CanMaster *m,int error,uint8_t node);
static void session_ack(CanMaster *m,CanNode *n,const CanFrame *f);

/* ========================================================================= */
/*  内部辅助                                                                  */
/* ========================================================================= */
static CanNode *find_node(CanMaster *m, uint8_t id)
{
    uint8_t i;
    for (i = 0; i < m->node_count; i++) {
        if (m->nodes[i].cfg.id == id) return &m->nodes[i];
    }
    return 0;
}

static void node_mark_ms(uint32_t *dst, uint8_t *valid, uint32_t tick)
{
    if (!*valid) {
        /* 显式初值: dst=0 与 tick>INT32_MAX 的有符号比较会永远失败 */
        *dst = tick;
        *valid = 1u;
        return;
    }
    /* 只允许时间前进: 积压老帧不能把最近到达时间倒退/刷新 */
    if ((int32_t)(tick - *dst) > 0) *dst = tick;
}

static int32_t clamp_i32(int64_t v)
{
    if (v > (int64_t)INT32_MAX) return INT32_MAX;
    if (v < (int64_t)INT32_MIN) return INT32_MIN;
    return (int32_t)v;
}

static uint8_t node_index(CanMaster *m, uint8_t id)
{
    uint8_t i;
    for (i = 0; i < m->node_count; i++)
        if (m->nodes[i].cfg.id == id) return i;
    return 0xFFu;
}

static uint8_t node_group_owned(const CanMaster *m, uint8_t id)
{
    uint8_t i;
    if (!m) return 0u;
    for (i = 0; i < m->node_count; i++) {
        if (m->nodes[i].cfg.id == id)
            return (uint8_t)((m->group_member_mask & (uint8_t)(1u << i)) ? 1u : 0u);
    }
    return 0u;
}

static void node_clear_pos_ref(CanNode *n)
{
    /* 位置模式切换后旧 unwrap 参考无效; 等新的 TPDO1 再允许相对运动 */
    n->have_pos = 0u;
    n->pos_prev_mdeg = 0;
}

void CanMaster_InvalidatePositionRef(CanNode *n)
{
    if (!n) return;
    n->position_epoch++;
    if (n->position_epoch == 0u) n->position_epoch = 1u;
    node_clear_pos_ref(n);
}

static void node_new_motion(CanNode *n)
{
    n->motion_gen++;
    if (n->motion_gen == 0u) n->motion_gen = 1u;
    n->pending_target = 0u;
    n->pending_target_gen = 0u;
    n->stop_pending = 0u;
    n->motion_seq = ++n->ctrl_seq;
    n->motion_ack_valid = 0u;
    if (n->proto_ver >= MOTOR_PROTO_V15) n->have_sent = 0u;
}

static void node_set_error(CanNode *n, CanMotionErr err)
{
    if (!n) return;
    n->motion_err = (uint8_t)err;
    n->motion_err_count++;
}

static void set_state(CanMaster *m, CanNode *n, CanNodeState ns)
{
    CanNodeState old = n->state;
    if (old == ns) return;
    n->state = ns;
    if (m->cb.on_state) m->cb.on_state(m->ctx, n, old, ns);
}

static void sdo_finish(CanMaster *m, CanSdoReq *r, CanSdoResult res,
                       const uint8_t *data, uint8_t len);
static void tx_cancel_token(CanMaster *m, uint32_t token);

/* ========================================================================= */
/*  TX 优先级队列                                                             */
/* ========================================================================= */
static CanTxItem *tx_at(CanMaster *m, uint8_t i)
{
    return &m->txq[(uint8_t)((m->tx_tail + i) % CAN_MASTER_TX_QUEUE)];
}

/* 稳定删除: 后续项前移, 保持同优先级 FIFO */
static void tx_remove_at(CanMaster *m, uint8_t idx)
{
    uint8_t i;
    for (i = idx; i + 1u < m->tx_count; i++) *tx_at(m, i) = *tx_at(m, i + 1u);
    m->tx_head = (uint8_t)((m->tx_head + CAN_MASTER_TX_QUEUE - 1u) % CAN_MASTER_TX_QUEUE);
    m->tx_count--;
}

/* 同一事务的重试尚在软件队列时复用原项, 不改变顺序或运动代次。 */
static uint8_t tx_contains(CanMaster *m, uint32_t id, const uint8_t *data, uint8_t len)
{
    uint8_t i;
    for (i = 0u; i < m->tx_count; i++) {
        CanTxItem *q = tx_at(m, i);
        if (!q->is_sdo && q->id == id && q->len == len &&
            memcmp(q->data, data, len) == 0) return 1u;
    }
    return 0u;
}

static void tx_cancel_stage(CanMaster *m, const CanNode *n, uint16_t seq)
{
    uint8_t i = 0u;
    while (i < m->tx_count) {
        CanTxItem *q = tx_at(m, i);
        if (q->id == CAN_COB(CAN_FUNC_RPDO1, n->cfg.id) && q->len == 8u &&
            (q->data[0] == MOTOR_CMD_SET_ANGLE || q->data[0] == MOTOR_CMD_MOVE) &&
            (q->data[7] & MOTOR_FLAG_STAGE_SYNC) && can_get_u16(&q->data[5]) == seq &&
            can_get_i32(&q->data[1]) == n->last_setangle_target_mdeg) {
            tx_remove_at(m, i);
            m->tx_dropped++;
            m->tx_cancelled++;
        } else i++;
    }
}

void CanMaster_CancelCommit(CanMaster *m, uint8_t group, uint16_t seq)
{
    uint8_t i = 0u;
    if (!m) return;
    while (i < m->tx_count) {
        CanTxItem *q = tx_at(m, i);
        if (q->id == CAN_COB_SYNC && q->len == 4u && q->data[0] == group &&
            can_get_u16(&q->data[1]) == seq && q->data[3] == MOTOR_SYNC_COMMIT) {
            tx_remove_at(m, i);
            m->tx_dropped++;
            m->tx_cancelled++;
        } else i++;
    }
}

static int tx_enqueue_ex(CanMaster *m, uint32_t id, const uint8_t *data,
                         uint8_t len, uint8_t prio, uint8_t critical,
                         uint8_t is_sdo, uint32_t token)
{
    CanTxItem *it;
    uint8_t i;
    uint8_t is_stop = (uint8_t)(prio == CAN_TX_PRIO_STOP);
    uint8_t capacity = (uint8_t)(CAN_MASTER_TX_QUEUE -
                                 ((is_stop) ? 0u : CAN_MASTER_STOP_RESERVE));

    if (m->tx_count >= capacity) {
        /* STOP 有保留容量: 普通项/关键 SDO 不得挤掉它.
           队列满时普通关键命令仍可驱逐最老 NOP/非关键项, 但绝不越过保留槽. */
        int victim_nop = -1, victim_any = -1;
        for (i = 0; i < m->tx_count; i++) {
            CanTxItem *q = tx_at(m, i);
            if (q->critical || q->prio == CAN_TX_PRIO_STOP) continue;
            if (victim_any < 0) victim_any = (int)i;
            if (q->id == CAN_COB(CAN_FUNC_RPDO1, CAN_COB_NODE(q->id)) &&
                q->len >= 1u && q->data[0] == 0u && victim_nop < 0)
                victim_nop = (int)i;
        }
        if (is_stop && m->tx_count >= CAN_MASTER_TX_QUEUE) {
            /* 连保留槽都满了: STOP 可驱逐优先级最低的任何非 STOP 项 */
            int victim = -1;
            uint8_t worst = 0u;
            for (i = 0; i < m->tx_count; i++) {
                CanTxItem *q = tx_at(m, i);
                if (q->prio == CAN_TX_PRIO_STOP) continue;
                if (victim < 0 || q->prio >= worst) { victim = (int)i; worst = q->prio; }
            }
            if (victim >= 0) {
                tx_remove_at(m, (uint8_t)victim);
                m->tx_dropped++;
                m->tx_overflow++;
            } else {
                m->tx_dropped++;
                m->tx_overflow++;
                return -3;
            }
        } else if (critical && (victim_nop >= 0 || victim_any >= 0)) {
            tx_remove_at(m, (uint8_t)((victim_nop >= 0) ? victim_nop : victim_any));
            m->tx_dropped++;
            m->tx_overflow++;
        } else {
            m->tx_dropped++;
            m->tx_overflow++;
            return -3;
        }
    }

    it = tx_at(m, m->tx_count);
    it->id       = id;
    it->len      = (len > 8u) ? 8u : len;
    it->prio     = prio;
    it->critical = critical;
    it->is_sdo   = is_sdo;
    it->token    = token;
    memset(it->data, 0, 8);
    if (data) memcpy(it->data, data, it->len);
    m->tx_head = (uint8_t)((m->tx_head + 1u) % CAN_MASTER_TX_QUEUE);
    m->tx_count++;
    return 0;
}

/* 取消某一代 SDO 的软件排队项 (已被硬件取走的不在队列中) */
static void tx_cancel_token(CanMaster *m, uint32_t token)
{
    uint8_t i = 0;

    if (token == 0u) return;
    while (i < m->tx_count) {
        CanTxItem *q = tx_at(m, i);
        if (q->is_sdo && q->token == token) {
            tx_remove_at(m, i);
            m->tx_dropped++;
            m->tx_cancelled++;
        } else {
            i++;
        }
    }
}

/* 取消某节点仍在软件队列里的 RPDO1 运动/使能/保活项 (不动 NMT/SDO) */
static void tx_cancel_node_rpdo(CanMaster *m, uint8_t node)
{
    uint8_t i = 0;

    while (i < m->tx_count) {
        CanTxItem *q = tx_at(m, i);
        if (CAN_COB_FUNC(q->id) == CAN_FUNC_RPDO1 &&
            CAN_COB_NODE(q->id) == node) {
            tx_remove_at(m, i);
            m->tx_dropped++;
            m->tx_cancelled++;
        } else {
            i++;
        }
    }
}

/* 取消可能“复活”旧目标的排队 NMT START (含广播 START) */
static void tx_cancel_nmt_start(CanMaster *m, uint8_t node)
{
    uint8_t i = 0;

    while (i < m->tx_count) {
        CanTxItem *q = tx_at(m, i);
        if (q->id == CAN_COB_NMT && q->len >= 2u &&
            q->data[0] == CAN_NMT_START &&
            (q->data[1] == node || q->data[1] == 0u)) {
            tx_remove_at(m, i);
            m->tx_dropped++;
            m->tx_cancelled++;
        } else {
            i++;
        }
    }
}

/* tx_pump 实际提交后, 只确认对应令牌的 SDO 请求 */
static void sdo_on_submitted(CanMaster *m, uint32_t token, uint32_t now)
{
    uint8_t i;
    if (token == 0u) return;
    for (i = 0; i < CAN_MASTER_SDO_DEPTH; i++) {
        CanSdoReq *r = &m->sdo[i];
        if (r->in_use && r->queued && r->token == token) {
            r->queued = 0u;
            r->sent   = 1u;
            r->deadline_ms = now + CAN_MASTER_SDO_TIMEOUT_MS;
            return;
        }
    }
}

static void tx_pump(CanMaster *m, uint32_t now)
{
    while (m->tx_count > 0u) {
        uint8_t best = 0;
        uint8_t i;
        CanTxItem it;

        for (i = 1; i < m->tx_count; i++) {
            if (tx_at(m, i)->prio < tx_at(m, best)->prio) best = i;
        }
        it = *tx_at(m, best);
        /* tag = 节点号(控制) / 0x80|节点号(SDO), 供 Stop 只取消本轴在途帧 */
        {
            CanPortStatus ps = CanPort_SendTagged(&m->port, it.id, it.data, it.len,
                                   it.is_sdo ? (uint8_t)(0x80u | CAN_COB_NODE(it.id))
                                             : (uint8_t)CAN_COB_NODE(it.id));
            if (ps != CANPORT_OK) {
                if (ps == CANPORT_BUSY) {
                    m->tx_busy++;   /* 邮箱暂时无空位: 保留队首, 不是错误 */
                } else {
                    m->tx_error++;  /* 真实 HAL/参数错误 */
                }
                return;
            }
        }
        if (it.is_sdo) sdo_on_submitted(m, it.token, now);
        if (it.id == CAN_COB_SYNC && it.len == 4u && it.data[3] == MOTOR_SYNC_FEED) {
            m->last_bus_feed_ms = now;
            m->bus_feed_valid = 1u;
        }
        /* 只有真正提交到硬件邮箱才记 RPDO1 证据; ctrl_tx 只代表软件入队 */
        if (CAN_COB_FUNC(it.id) == CAN_FUNC_RPDO1 && it.len >= 1u) {
            CanNode *n = find_node(m, (uint8_t)CAN_COB_NODE(it.id));
            if (n) {
                uint16_t seq = (it.len >= 7u) ? can_get_u16(&it.data[5]) : 0u;
                n->rpdo_submit_count++;
                n->last_rpdo_cmd = it.data[0];
                n->last_rpdo_seq = seq;
                n->last_rpdo_submit_ms = now;
                n->last_rpdo_submit_valid = 1u;
                if (it.data[0] == MOTOR_CMD_ENABLE) {
                    n->rpdo_enable_submit_count++;
                    n->last_enable_submit_ms = now;
                    n->last_enable_motion_gen = n->motion_gen;
                    n->last_enable_seq = seq;
                } else if (it.data[0] == MOTOR_CMD_SET_ANGLE || it.data[0] == MOTOR_CMD_MOVE) {
                    n->rpdo_setangle_submit_count++;
                    n->last_setangle_submit_valid = 1u;
                    n->last_setangle_submit_ms = now;
                    n->last_setangle_motion_gen = n->motion_gen;
                    n->last_setangle_target_mdeg =
                        (it.len >= 5u) ? can_get_i32(&it.data[1]) : 0;
                    n->last_setangle_seq = seq;
                }
            }
        }
        tx_remove_at(m, best);
    }
}

/* ========================================================================= */
/*  位置: WRAP 节点由主站展开为连续角                                         */
/* ========================================================================= */
static void node_update_pos(CanNode *n, int32_t raw_mdeg)
{
    int32_t old = n->pos_cont_mdeg;

    n->pos_mdeg = raw_mdeg;
    if (n->pos_mode == CAN_POS_CONT) {
        n->pos_cont_mdeg = raw_mdeg;
    } else {   /* WRAP / UNKNOWN: 主站展开, int32 边界饱和 */
        if (n->have_pos) {
            int64_t v = (int64_t)n->pos_cont_mdeg +
                        (int64_t)Motor_WrapDiffMdeg(raw_mdeg, n->pos_prev_mdeg);
            n->pos_cont_mdeg = clamp_i32(v);
        } else {
            n->pos_cont_mdeg = raw_mdeg;
        }
        n->pos_prev_mdeg = raw_mdeg;
    }
    if (!n->have_pos || n->pos_cont_mdeg != old) n->pos_updates++;
    n->have_pos = 1u;
}

/* ========================================================================= */
/*  SDO 客户端                                                                */
/* ========================================================================= */
static CanSdoReq *sdo_find(CanMaster *m, uint8_t node)
{
    uint8_t i;
    for (i = 0; i < CAN_MASTER_SDO_DEPTH; i++) {
        if (m->sdo[i].in_use && m->sdo[i].node == node) return &m->sdo[i];
    }
    return 0;
}

static int sdo_send_req(CanMaster *m, CanSdoReq *r, uint32_t now)
{
    uint8_t b[8];
    uint32_t token;

    memset(b, 0, 8);
    if (r->write) {
        b[0] = (r->len == 1u) ? CAN_SDO_WRITE_1 :
               (r->len == 2u) ? CAN_SDO_WRITE_2 :
               (r->len == 3u) ? CAN_SDO_WRITE_3 : CAN_SDO_WRITE_4;
        memcpy(&b[4], r->data, 4);
    } else {
        b[0] = CAN_SDO_READ;
    }
    b[1] = (uint8_t)(r->index & 0xFFu);
    b[2] = (uint8_t)(r->index >> 8);
    b[3] = r->sub;

    /* 每个事务/每一代唯一令牌, 只由 tx_pump 的实际提交确认 */
    token = ++m->sdo_token_seq;
    if (token == 0u) token = ++m->sdo_token_seq;

    if (tx_enqueue_ex(m, CAN_COB(CAN_FUNC_RSDO, r->node), b, 8,
                      CAN_TX_PRIO_SDO, 1u, 1u, token) != 0) {
        return -3;
    }
    r->token      = token;
    r->queued     = 1u;
    r->sent       = 0u;
    r->queued_ms  = now;
    return 0;
}

static void sdo_finish(CanMaster *m, CanSdoReq *r, CanSdoResult res,
                       const uint8_t *data, uint8_t len)
{
    uint8_t  node = r->node;
    uint16_t index = r->index;
    uint8_t  sub = r->sub;
    CanSdoDone done = r->done;
    void    *dctx = r->done_ctx;
    CanNode *n = find_node(m, node);

    /* 超时/取消: 移除该代尚未提交的排队项, 防止结束后旧请求仍上线 */
    tx_cancel_token(m, r->token);
    r->token = 0u;
    r->queued = 0u;
    r->sent = 0u;
    r->in_use = 0u;
    if (m->sdo_count > 0u) m->sdo_count--;
    if (n) {
        n->sdo_inflight = 0u;
        if (res == CAN_SDO_OK) n->sdo_ok++; else n->sdo_err++;
    }
    if (done) done(dctx, node, index, sub, res, data, len);
}

/* 节点重启/停止: 结束该节点所有在途 SDO, 迟到响应不再污染新配置 */
static void sdo_cancel_node(CanMaster *m, uint8_t node)
{
    uint8_t i;
    for (i = 0; i < CAN_MASTER_SDO_DEPTH; i++) {
        if (m->sdo[i].in_use && m->sdo[i].node == node)
            sdo_finish(m, &m->sdo[i], CAN_SDO_BUSY, 0, 0);
    }
}

/*
 * 统一“停止意图”: 先作废运动代次, 再取消软件队列 RPDO/NMT START、硬件控制/SDO
 * 在途帧和 SDO 事务. 不排新的 DISABLE/NMT 帧, 由调用方决定停机方式.
 */
static void node_local_cancel(CanMaster *m, CanNode *n)
{
    uint8_t idx;

    if (!m || !n) return;
    node_new_motion(n);
    tx_cancel_node_rpdo(m, n->cfg.id);
    tx_cancel_nmt_start(m, n->cfg.id);
    CanPort_AbortTag(&m->port, n->cfg.id);
    CanPort_AbortTag(&m->port, (uint8_t)(0x80u | n->cfg.id));
    sdo_cancel_node(m, n->cfg.id);

    n->ctrl_active = 0u;
    n->ctrl_pending = 0u;
    n->ctrl_repeat = 0u;
    n->have_sent = 0u;
    n->pending_target = 0u;
    n->pending_target_gen = 0u;
    n->stop_pending = 0u;
    n->mode_pending = 0u;
    idx = node_index(m, n->cfg.id);
    if (idx < 8u) m->stop_pending_mask &= (uint8_t)~(1u << idx);
}

void CanMaster_CancelNodeMotion(CanMaster *m, uint8_t node_id)
{
    CanNode *n = find_node(m, node_id);
    if (n) node_local_cancel(m, n);
}

static int sdo_enqueue(CanMaster *m, uint8_t node, uint8_t write, uint16_t index,
                       uint8_t sub, const uint8_t *data, uint8_t len,
                       CanSdoDone done, void *done_ctx)
{
    uint8_t i;
    CanSdoReq *r = 0;

    if (m->sdo_count >= CAN_MASTER_SDO_DEPTH) return -3;
    for (i = 0; i < CAN_MASTER_SDO_DEPTH; i++) {
        if (!m->sdo[i].in_use) { r = &m->sdo[i]; break; }
    }
    if (!r) return -3;

    memset(r, 0, sizeof(*r));
    r->in_use   = 1u;
    r->node     = node;
    r->write    = write;
    r->index    = index;
    r->sub      = sub;
    r->len      = len;
    r->retries  = CAN_MASTER_SDO_RETRIES;
    r->done     = done;
    r->done_ctx = done_ctx;
    r->next_attempt_ms = CanPort_TickMs();
    if (data && len <= 4u) memcpy(r->data, data, len);
    m->sdo_count++;
    return 0;
}

static void sdo_task(CanMaster *m, uint32_t now)
{
    uint8_t i;
    for (i = 0; i < CAN_MASTER_SDO_DEPTH; i++) {
        CanSdoReq *r = &m->sdo[i];
        if (!r->in_use) continue;

        if (r->sent) {
            /* 计时从真正进入邮箱开始; 响应由 handle_sdo_resp 完成 */
            if ((int32_t)(now - r->deadline_ms) >= 0) {
                if (r->retries > 0u) {
                    r->retries--;
                    r->sent = 0u;
                    r->queued = 0u;
                    if (sdo_send_req(m, r, now) != 0)
                        r->next_attempt_ms = now + 2u;
                } else {
                    sdo_finish(m, r, CAN_SDO_TIMEOUT, 0, 0);
                }
            }
            continue;
        }

        if (r->queued) {
            /* 尚未被 tx_pump 提交: 开始发送超时, 不能算作已发/响应超时 */
            if ((uint32_t)(now - r->queued_ms) > 200u) {
                sdo_finish(m, r, CAN_SDO_BUSY, 0, 0);
            }
            continue;
        }

        if ((int32_t)(now - r->next_attempt_ms) < 0) continue;
        if (sdo_send_req(m, r, now) != 0) {
            r->next_attempt_ms = now + 2u;   /* 队列满: 保留事务, 稍后重试 */
        }
    }
}

static CanSdoResult abort_to_result(uint32_t code)
{
    switch (code) {
    case CAN_ABORT_NOT_EXIST:     return CAN_SDO_ABORT_NOT_EXIST;
    case CAN_ABORT_SUB_NOT_EXIST: return CAN_SDO_ABORT_SUB;
    case CAN_ABORT_READ_ONLY:     return CAN_SDO_ABORT_READONLY;
    case CAN_ABORT_RANGE:         return CAN_SDO_ABORT_RANGE;
    case CAN_ABORT_TYPE:          return CAN_SDO_ABORT_TYPE;
    default:                      return CAN_SDO_ABORT_OTHER;
    }
}

/* ========================================================================= */
/*  帧处理                                                                    */
/* ========================================================================= */
static void handle_hb(CanMaster *m, CanNode *n, const CanFrame *f)
{
    uint8_t st = (f->dlc > 0u) ? f->data[0] : 0u;
    CanNodeState ns;

    node_mark_ms(&n->last_hb_ms, &n->last_hb_valid, f->tick_ms);
    n->hb_count++;
    n->hb_state = st;
    n->hb_stale = 0u;

    switch (st) {
    case CAN_ST_BOOTUP:
        ns = CAN_NODE_BOOTUP;
        /* 节点重启: 位置参考代次必变. 即使同一 Task 批次内 BOOTUP→OP,
           上层也不能漏掉机械零点失效. */
        CanMaster_InvalidatePositionRef(n);
        /* 节点重启: 先作废旧运动代次, 取消软件队列/硬件在途控制与 SDO,
           再清协议握手状态; 迟到回调不能追加旧配置链. */
        node_local_cancel(m, n);
        n->mode_probed = 0u;
        n->ver_probed  = 0u;
        n->proto_ver   = 0u;
        n->profile_set = 0u;
        n->profile_verify_step = 0u;
        n->profile_manual = 0u;
        n->profile_retry = 0u;
        n->profile_failed = 0u;
        n->profile_next_ms = CanPort_TickMs();
        n->sync_cap_probed = 0u;
        n->sync_cap_retry  = 0u;
        n->sync_cap    = 0u;
        n->group_cfg_done = 0u;
        n->group_mode_done = 0u;
        n->have_pos    = 0u;
        n->last_fb_valid = 0u;
        n->ctrl_active = 0u;
        n->ctrl_pending = 0u;
        n->ctrl_repeat  = 0u;
        n->have_sent    = 0u;
        n->pending_target = 0u;
        n->stop_pending = 0u;
        break;
    case CAN_ST_OPERATIONAL:
        ns = CAN_NODE_OP;
        break;
    case CAN_ST_STOPPED:
    case CAN_ST_PREOP:
        ns = CAN_NODE_PREOP;
        break;
    default:
        /* 非法心跳状态不得当成 OP; 保守降级为 PREOP */
        ns = CAN_NODE_PREOP;
        n->hb_invalid_count++;
        break;
    }

    /* 心跳不得刷新 TPDO 观测时间: 反馈新鲜度只能由真实 TPDO1 推进. */
    n->nmt_state = ns;
    set_state(m, n, ns);
}

static void handle_tpdo1(CanMaster *m, CanNode *n, const CanFrame *f)
{
    MotorTpdo1 t;
    uint8_t accept;

    Motor_DecodeTpdo1(f, &t);

    /* 计数所有合法 TPDO1 帧; 乱序/同 tick 老帧只增加计数, 不覆盖可见样本.
       manager 用计数差额识别一个 Task 内隐藏了多个样本. */
    n->tpdo1_count++;
    accept = (uint8_t)(!n->last_fb_valid || !n->have_pos ||
                       ((int32_t)(f->tick_ms - n->last_fb_ms) > 0));
    if (!accept) return;

    n->status_word = t.status;
    n->vel_01dps   = t.vel_01dps;
    n->vel_dps     = (float)t.vel_01dps *
                     ((n->proto_ver >= MOTOR_PROTO_V14) ? MOTOR_TPDO1_VEL_SCALE_V14
                                                        : MOTOR_TPDO1_VEL_SCALE_V13);
    node_update_pos(n, t.pos_mdeg);
    n->last_fb_ms    = f->tick_ms;
    n->last_fb_valid = 1u;
    n->fb_stale      = 0u;

    /* 自愈: 有目标但从机 PID 被关闭 (常见于它自己的看门狗瞬断) → 重发目标.
       组运动期间禁止自愈注入 SET_ANGLE, 否则会破坏 COMMIT 同步. */
    if (n->group_owned || n->proto_ver >= MOTOR_PROTO_V15) {
        n->pid_off_cnt = 0u;
    } else if (n->ctrl_active && n->have_sent && !(t.status & MOTOR_ST_PID_ACTIVE)) {
        if (++n->pid_off_cnt >= 5u) {     /* 连续 5 帧 (~50ms) 仍未使能 */
            n->pid_off_cnt  = 0u;
            n->ctrl_pending = 1u;
            n->ctrl_repeat  = 2u;
        }
    } else {
        n->pid_off_cnt = 0u;
    }

    /* TPDO1 只更新反馈; NMT/通信状态只由有效心跳维护, 不在这里把 LOST 恢复成 OP */
    if (m->cb.on_tpdo1) m->cb.on_tpdo1(m->ctx, n);
}

static void handle_tpdo2(CanMaster *m, CanNode *n, const CanFrame *f)
{
    MotorTpdo2 t;
    Motor_DecodeTpdo2(f, &t);
    (void)n; (void)m;
    (void)t;
}

static void handle_emcy(CanMaster *m, CanNode *n, const CanFrame *f)
{
    MotorEmcy e;
    Motor_DecodeEmcy(f, &e);

    n->fault_reg  = (uint16_t)((n->fault_reg & 0xFF00u) | e.fault_reg_low);
    n->fault_code = e.fault_code;
    if (e.fault_code != 0u) {          /* 锁存最近一次非零故障, 便于排查 */
        n->last_emcy_code = e.fault_code;
        n->last_emcy_reg  = n->fault_reg;
    }
    if(!n->first_emcy_valid && e.fault_code && e.fault_code!=MOTOR_FAULT_CAN_TIMEOUT &&
       (!m->session.required || (int32_t)(f->tick_ms-m->session.started)>=0)) {
        n->first_emcy_valid=1u;n->first_emcy_code=e.fault_code;
        n->first_emcy_reg=n->fault_reg;n->first_emcy_ms=f->tick_ms;
    }
    n->emcy_count++;
    if (CanMaster_SessionBusy(m) && (int32_t)(f->tick_ms-m->session.started)>=0 &&
        e.fault_code && e.fault_code!=MOTOR_FAULT_CAN_TIMEOUT)
        session_fail(m,-3,n->cfg.id);
    if (m->cb.on_emcy) m->cb.on_emcy(m->ctx, n, e.fault_code, n->fault_reg);
}

static void handle_sdo_resp(CanMaster *m, CanNode *n, const CanFrame *f)
{
    CanSdoReq *r = sdo_find(m, n->cfg.id);
    uint8_t  cmd, data[4], len = 0u;
    uint16_t idx;
    CanSdoResult res;

    if (!r || f->dlc != 8u) return;
    if (!r->sent || r->token == 0u) return;   /* 尚未真正发出: 不接受提前/迟到响应 */

    cmd = f->data[0];
    idx = can_get_u16(&f->data[1]);
    if (idx != r->index) return;           /* 非本次请求的响应 */
    if (f->data[3] != r->sub) return;      /* sub 必须匹配 */

    memset(data, 0, sizeof(data));

    if (cmd == CAN_SDO_ABORT) {
        res = abort_to_result(can_get_u32(&f->data[4]));
    } else if (r->write) {
        if (cmd != CAN_SDO_WRITE_ACK) return;      /* 写请求不接受读响应 */
        res = CAN_SDO_OK;
    } else {
        if (cmd != CAN_SDO_READ_RESP_1 && cmd != CAN_SDO_READ_RESP_2 &&
            cmd != CAN_SDO_READ_RESP_4) return;    /* 读请求不接受写 ACK */
        len = (cmd == CAN_SDO_READ_RESP_1) ? 1u :
              (cmd == CAN_SDO_READ_RESP_2) ? 2u : 4u;
        memcpy(data, &f->data[4], 4);
        res = CAN_SDO_OK;
    }

    sdo_finish(m, r, res, data, len);
}

static void handle_sync_ack(CanMaster *m, CanNode *n, const CanFrame *f)
{
    MotorSyncAck ack;
    Motor_DecodeSyncAck(f, &ack);
    if (n->group_owned && n->group_id == ack.group &&
        n->last_setangle_submit_valid && n->last_setangle_seq == ack.seq &&
        (ack.status == MOTOR_SYNC_ACK_READY || ack.status == MOTOR_SYNC_ACK_COMMITTED ||
         ack.status == MOTOR_SYNC_ACK_DONE))
        tx_cancel_stage(m, n, ack.seq);
    if (n->proto_ver >= MOTOR_PROTO_V15 && ack.group == 0u &&
        n->ctrl_active && ack.seq == n->motion_seq) {
        n->motion_ack_seq = ack.seq;
        n->motion_ack_status = ack.status;
        n->motion_ack_valid = 1u;
        n->motion_ack_ms = f->tick_ms;
        if (ack.status == MOTOR_SYNC_ACK_COMMITTED ||
            ack.status == MOTOR_SYNC_ACK_RUNNING || ack.status == MOTOR_SYNC_ACK_DONE) {
            n->ctrl_pending = 0u;
            n->ctrl_repeat = 0u;
        }
    }
    if (m->cb.on_sync_ack) m->cb.on_sync_ack(m->ctx, n, ack.group, ack.seq, ack.status);
}

static void on_frame(CanMaster *m, const CanFrame *f)
{
    uint8_t func, node;
    CanNode *n;

    m->rx_frames++;
    if (f->id == CAN_COB_NMT || f->id == CAN_COB_SYNC) return;

    func = (uint8_t)CAN_COB_FUNC(f->id);
    node = (uint8_t)CAN_COB_NODE(f->id);
    n = find_node(m, node);
    if (!n) {
        uint8_t i;
        m->rx_unknown++;
        /* 记录未配置节点的心跳 ID, 便于 CLI 'scan' 发现节点号配错的从机 */
        if (func == CAN_FUNC_HB && m->seen_count < sizeof(m->seen_ids)) {
            for (i = 0; i < m->seen_count; i++)
                if (m->seen_ids[i] == node) break;
            if (i == m->seen_count) m->seen_ids[m->seen_count++] = node;
        }
        return;
    }

    /* 先验证帧长度/类型, 再接受状态或刷新看门狗 */
    switch (func) {
    case CAN_FUNC_HB:
        if (f->dlc == 1u) handle_hb(m, n, f);
        break;
    case CAN_FUNC_TPDO1:
        if (f->dlc == 8u) handle_tpdo1(m, n, f);
        break;
    case CAN_FUNC_TPDO2:
        if (f->dlc == 8u) handle_tpdo2(m, n, f);
        break;
    case CAN_FUNC_EMCY:
        if (f->dlc == 8u) handle_emcy(m, n, f);
        break;
    case CAN_FUNC_TSDO:
        if (f->dlc == 8u) handle_sdo_resp(m, n, f);
        break;
    case CAN_FUNC_SYNC_ACK:
        if (f->dlc == 8u) session_ack(m,n,f);
        else if (f->dlc == 4u && f->data[3] <= MOTOR_SYNC_ACK_DONE && CanMaster_SessionReady(m)) handle_sync_ack(m, n, f);
        break;
    default: break;
    }
}

/* ========================================================================= */
/*  位置模式握手 (0x2105)                                                     */
/* ========================================================================= */
static void mode_set_done(void *ctx, uint8_t node, uint16_t index, uint8_t sub,
                          CanSdoResult res, const uint8_t *data, uint8_t len)
{
    CanMaster *m = (CanMaster *)ctx;
    CanNode *n = find_node(m, node);
    CanPosMode old_mode;
    (void)index; (void)sub; (void)data; (void)len;
    if (!n) return;
    old_mode = n->pos_mode;
    n->pos_mode = (res == CAN_SDO_OK) ? CAN_POS_CONT : CAN_POS_WRAP;
    n->mode_pending = 0u;
    if (res == CAN_SDO_OK || old_mode != n->pos_mode)
        CanMaster_InvalidatePositionRef(n);   /* 模式元数据变化: 零点失效 */
    else
        node_clear_pos_ref(n);
    n->mode_probed = 1u;
}

static void mode_probe_done(void *ctx, uint8_t node, uint16_t index, uint8_t sub,
                            CanSdoResult res, const uint8_t *data, uint8_t len)
{
    CanMaster *m = (CanMaster *)ctx;
    CanNode *n = find_node(m, node);
    (void)index; (void)sub;

    if (!n) return;

    if (res == CAN_SDO_OK && len >= 1u) {
        CanPosMode old_mode = n->pos_mode;
        n->pos_mode = (data[0] != 0u) ? CAN_POS_CONT : CAN_POS_WRAP;
        if (old_mode != n->pos_mode)
            CanMaster_InvalidatePositionRef(n);  /* 观察到模式变化 */
        if (n->cfg.want_cont && n->pos_mode == CAN_POS_WRAP) {
            uint8_t v = MOTOR_POSMODE_CONT;
            if (CanMaster_SdoWrite(m, node, MOTOR_OD_POS_MODE, 0, &v, 1,
                                   mode_set_done, m) == 0) {
                return;   /* 等写确认再把 mode_probed 置位 */
            }
        }
    } else if (res == CAN_SDO_ABORT_NOT_EXIST) {
        n->pos_mode = CAN_POS_WRAP;   /* 老固件: 主站展开单圈角 */
    } else {
        n->pos_mode = CAN_POS_WRAP;   /* 超时/错误: 回退单圈 */
    }
    n->mode_probed = 1u;
}

static void probe_mode(CanMaster *m, CanNode *n)
{
    if (CanMaster_SdoRead(m, n->cfg.id, MOTOR_OD_POS_MODE, 0,
                          mode_probe_done, m) == 0) {
        /* in-flight 由 SdoRead 置位 */
    } else {
        /* 队列满等: 下个周期再试 */
    }
}

/* ========================================================================= */
/*  协议版本握手 (0x1018.3) — v1.3 速度单位与 v1.2 不同                      */
/* ========================================================================= */
static void ver_probe_done(void *ctx, uint8_t node, uint16_t index, uint8_t sub,
                           CanSdoResult res, const uint8_t *data, uint8_t len)
{
    CanMaster *m = (CanMaster *)ctx;
    CanNode *n = find_node(m, node);
    (void)index; (void)sub;
    if (!n) return;
    n->proto_ver  = (res == CAN_SDO_OK && len >= 4u) ? can_get_u32(data) : 0u;
    n->ver_probed = 1u;
}

static void probe_version(CanMaster *m, CanNode *n)
{
    (void)CanMaster_SdoRead(m, n->cfg.id, MOTOR_OD_IDENTITY, MOTOR_OD_VERSION_SUB,
                            ver_probe_done, m);
}

/* v1.4 同步能力 (0x2111) */
static void sync_cap_done(void *ctx, uint8_t node, uint16_t index, uint8_t sub,
                          CanSdoResult res, const uint8_t *data, uint8_t len)
{
    CanMaster *m = (CanMaster *)ctx;
    CanNode *n = find_node(m, node);
    (void)index; (void)sub;
    if (!n) return;

    if (res == CAN_SDO_OK && len >= 1u) {
        /* 从机是 u8; 若以后扩展为 u16 也兼容 */
        n->sync_cap = (len >= 2u) ? can_get_u16(data) : (uint16_t)data[0];
        n->sync_cap_probed = 1u;
        n->sync_cap_retry = 0u;
    } else if (res == CAN_SDO_ABORT_NOT_EXIST) {
        n->sync_cap = 0u;             /* 老固件没有该对象 */
        n->sync_cap_probed = 1u;
        n->sync_cap_retry = 0u;
    } else if (n->sync_cap_retry < 3u) {
        n->sync_cap_retry++;          /* 超时/忙: 允许重试 */
        n->sync_cap_probed = 0u;
    } else {
        n->sync_cap = 0u;
        n->sync_cap_probed = 1u;
        n->sync_cap_retry = 0u;
    }
}

static void probe_sync_cap(CanMaster *m, CanNode *n)
{
    (void)CanMaster_SdoRead(m, n->cfg.id, MOTOR_OD_SYNC_CAP, 0, sync_cap_done, m);
}

/* ========================================================================= */
/*  启动时应用 profile (0x2107) — 从机复位后会回默认 profile                  */
/* ========================================================================= */
uint8_t CanMaster_ConfigReady(const CanNode *n)
{
    return (uint8_t)(n && (n->cfg.want_profile > 1u ||
                          (n->profile_set && !n->profile_failed)));
}

static void profile_failed(CanNode *n)
{
    n->profile_set = 0u;
    n->profile_verify_step = 0u;
    if (n->profile_retry < CAN_MASTER_PROFILE_RETRIES) {
        n->profile_retry++;
        n->profile_next_ms = CanPort_TickMs() + 20u * n->profile_retry;
    } else n->profile_failed = 1u;
}

/* ACK 只证明写请求被接受; 读回 profile/速度/加速度一致才放行运动。 */
static void profile_ready(CanNode *n)
{
    n->profile_set=1u; n->profile_verify_step=0u; n->profile_retry=0u;
    n->profile_failed=0u; n->profile_next_ms=0u;
}
/* 从机profile保存应用参数；主机只选择profile并读回核验，不覆盖PID/死区。 */
static void profile_done(void *ctx, uint8_t node, uint16_t index, uint8_t sub,
                         CanSdoResult res, const uint8_t *data, uint8_t len)
{
    CanMaster *m=(CanMaster *)ctx;
    CanNode *n=find_node(m,node);
    uint16_t next;
    float value;
    if(!n) return;
    if(res!=CAN_SDO_OK || sub!=0u) {profile_failed(n);return;}
    switch(n->profile_verify_step) {
    case 0u:
        if(index!=MOTOR_OD_PROFILE) {profile_failed(n);return;}
        next=MOTOR_OD_PROFILE;break;
    case 1u:
        if(index!=MOTOR_OD_PROFILE || len!=1u || !data || data[0]!=n->cfg.want_profile) {profile_failed(n);return;}
        next=MOTOR_OD_MAX_SPEED;break;
    case 2u:
    case 3u:
        if(!data || len!=4u) {profile_failed(n);return;}
        memcpy(&value,data,4u);
        if(!isfinite(value) ||
           (n->profile_verify_step==2u && (index!=MOTOR_OD_MAX_SPEED || value!=(n->cfg.want_profile?MOTOR_MAX_COMMAND_DPS:1080.0f))) ||
           (n->profile_verify_step==3u && (index!=MOTOR_OD_MAX_ACCEL || value!=(n->cfg.want_profile?10800.0f:5400.0f)))) {
            profile_failed(n);return;
        }
        if(n->profile_verify_step==3u) {
            if(n->cfg.want_profile!=0u) {profile_ready(n);return;}
            next=MOTOR_OD_DEADBAND_OUT;
        } else next=MOTOR_OD_MAX_ACCEL;
        break;
    case 4u:
    case 5u:
    case 6u:
    case 7u:
    case 8u:
        if(!data || len!=4u) {profile_failed(n);return;}
        memcpy(&value,data,4u);
        if(!isfinite(value) ||
           (n->profile_verify_step==4u && (index!=MOTOR_OD_DEADBAND_OUT || value!=MOTOR_PROFILE0_HOLD_EXIT_DEG)) ||
           (n->profile_verify_step==5u && (index!=MOTOR_OD_DEADBAND_IN || value!=MOTOR_PROFILE0_HOLD_ENTER_DEG)) ||
           (n->profile_verify_step==6u && (index!=MOTOR_OD_PID_KP || value!=MOTOR_PROFILE0_PID_KP)) ||
           (n->profile_verify_step==7u && (index!=MOTOR_OD_PID_KI || value!=MOTOR_PROFILE0_PID_KI)) ||
           (n->profile_verify_step==8u && (index!=MOTOR_OD_PID_KD || value!=MOTOR_PROFILE0_PID_KD))) {
            profile_failed(n);return;
        }
        if(n->profile_verify_step==8u) {profile_ready(n);return;}
        next=n->profile_verify_step==4u?MOTOR_OD_DEADBAND_IN:
             n->profile_verify_step==5u?MOTOR_OD_PID_KP:
             n->profile_verify_step==6u?MOTOR_OD_PID_KI:MOTOR_OD_PID_KD;
        break;
    default:
        profile_failed(n);return;
    }
    n->profile_verify_step++;
    if(CanMaster_SdoRead(m,node,next,0u,profile_done,m)!=0) profile_failed(n);
}

static int apply_profile(CanMaster *m, CanNode *n)
{
    uint8_t v = n->cfg.want_profile;
    n->profile_verify_step = 0u;
    if (CanMaster_SdoWrite(m, n->cfg.id, MOTOR_OD_PROFILE, 0, &v, 1,
                           profile_done, m) != 0) {
        profile_failed(n);
        return -3;
    }
    return 0;
}

/* ========================================================================= */
/*  Bus-Off 处理                                                              */
/* ========================================================================= */
static void handle_busoff(CanMaster *m, uint8_t busoff)
{
    uint8_t i;
    if (busoff && !m->bus_off_last) {
        m->busoff_count++;
        /* Bus-Off: 取消过期运动命令, 恢复后不把旧队列全发出去 */
        if (m->tx_count) {
            m->tx_dropped += m->tx_count;
            m->tx_cancelled += m->tx_count;
        }
        m->tx_head = 0u;
        m->tx_tail = 0u;
        m->tx_count = 0u;
        CanPort_AbortTx(&m->port);
        /* 在途/排队 SDO 也不再有效, 明确以 BUSY 结束, 不静默保留 */
        for (i = 0; i < CAN_MASTER_SDO_DEPTH; i++) {
            if (m->sdo[i].in_use)
                sdo_finish(m, &m->sdo[i], CAN_SDO_BUSY, 0, 0);
        }
        m->stop_pending_mask = 0u;
        for (i = 0; i < m->node_count; i++) {
            CanNode *n = &m->nodes[i];
            n->motion_gen++;
            if (n->motion_gen == 0u) n->motion_gen = 1u;
            n->ctrl_active    = 0u;
            n->ctrl_pending   = 0u;
            n->ctrl_repeat    = 0u;
            n->pending_target = 0u;
            n->stop_pending   = 0u;
            if (n->state == CAN_NODE_OP) set_state(m, n, CAN_NODE_LOST);
        }
    }
    if (busoff && m->session.required && m->session.state!=CAN_SESSION_FAILED) session_fail(m,-4,0u);
    m->bus_off_last = busoff;
}

/* ========================================================================= */
/*  控制 API                                                                  */
/* ========================================================================= */
CanNode *CanMaster_Find(CanMaster *m, uint8_t node_id)
{
    return m ? find_node(m, node_id) : 0;
}

const char *CanMaster_StateStr(CanNodeState s)
{
    switch (s) {
    case CAN_NODE_OFFLINE: return "OFFLINE";
    case CAN_NODE_BOOTUP: return "BOOTUP";
    case CAN_NODE_PREOP:  return "PREOP";
    case CAN_NODE_OP:     return "OP";
    case CAN_NODE_LOST:   return "LOST";
    default:              return "?";
    }
}

/* 设定最终目标: 只在目标变化时安排一次 SET_ANGLE (带重发), 之后由从机自己跑 */
static void node_apply_target(CanNode *n, int32_t target_mdeg)
{
    if (!n->have_sent || n->ctrl_target_mdeg != target_mdeg) {
        n->ctrl_target_mdeg = target_mdeg;
        n->ctrl_pending     = 1u;
        n->ctrl_repeat      = 2u;   /* 首帧 + 2 次重发, 抗单帧丢失 */
    }
    n->ctrl_active  = 1u;
    n->stop_pending = 0u;
    n->next_ctrl_ms = CanPort_TickMs();
    n->last_tx_ms   = 0u;
    n->max_gap_ms   = 0u;
}

/*
 * 立即本地停调度: 取消旧运动代次/排队 RPDO1 目标, 再尝试把关键 DISABLE
 * 放入保留槽. 入队失败也不恢复 ctrl_active; 由 Task 重试 stop_pending.
 */
static int node_request_stop(CanMaster *m, CanNode *n)
{
    uint8_t b[8];
    uint8_t idx = node_index(m, n->cfg.id);

    tx_cancel_node_rpdo(m, n->cfg.id);
    tx_cancel_nmt_start(m, n->cfg.id);
    CanPort_AbortTag(&m->port, n->cfg.id);   /* 只取消本节点在途控制帧 */
    n->motion_gen++;
    if (n->motion_gen == 0u) n->motion_gen = 1u;
    n->pending_target = 0u;
    n->pending_target_gen = 0u;
    n->ctrl_active    = 0u;
    n->ctrl_pending   = 0u;
    n->ctrl_repeat    = 0u;
    n->have_sent      = 0u;

    Motor_EncodeRpdo1(b, MOTOR_CMD_DISABLE, 0, n->ctrl_seq, 0);
    if (tx_enqueue_ex(m, CAN_COB(CAN_FUNC_RPDO1, n->cfg.id), b, 8,
                      CAN_TX_PRIO_STOP, 1u, 0u, 0u) != 0) {
        n->stop_pending = 1u;
        if (idx < 8u) m->stop_pending_mask |= (uint8_t)(1u << idx);
        m->stop_retry++;
        node_set_error(n, CAN_MOTION_ERR_QUEUE);
        return -3;
    }
    n->stop_pending = 0u;
    if (idx < 8u) m->stop_pending_mask &= (uint8_t)~(1u << idx);
    return 0;
}

static void node_motion_fail(CanMaster *m, CanNode *n, CanMotionErr err)
{
    node_set_error(n, err);
    if (m) (void)node_request_stop(m, n);
    else {
        n->motion_gen++;
        n->pending_target = 0u;
        n->ctrl_active = 0u;
        n->ctrl_pending = 0u;
        n->ctrl_repeat = 0u;
        n->have_sent = 0u;
    }
}

int CanMaster_SendTarget(CanMaster *m, uint8_t node_id, int32_t target_mdeg)
{
    if (!CanMaster_SessionReady(m)) return -5;
    CanNode *n = find_node(m, node_id);
    if (!n) return -1;
    if (!CanMaster_ConfigReady(n)) return -4;
    if (node_group_owned(m, node_id)) {
        node_set_error(n, CAN_MOTION_ERR_GROUP_BUSY);
        return -2;
    }
    node_new_motion(n);
    node_apply_target(n, target_mdeg);
    n->motion_err = CAN_MOTION_ERR_NONE;
    return 0;
}

int CanMaster_UpdateSpeed(CanMaster *m, uint8_t node_id, float max_dps)
{
    if (!CanMaster_SessionReady(m)) return -5;
    CanNode *n = m ? find_node(m, node_id) : 0;
    uint8_t b[8];
    if (!n || n->proto_ver < MOTOR_PROTO_V15 || !isfinite(max_dps) ||
        max_dps <= 0.0f || max_dps > MOTOR_MAX_COMMAND_DPS) return -1;
    if (n->group_owned || !n->ctrl_active || !n->motion_ack_valid ||
        n->motion_ack_seq != n->motion_seq ||
        (n->motion_ack_status != MOTOR_SYNC_ACK_COMMITTED &&
         n->motion_ack_status != MOTOR_SYNC_ACK_RUNNING)) return -2;
    Motor_EncodeRpdo1(b, MOTOR_CMD_SPEED, (int32_t)(max_dps * 1000.0f + 0.5f),
                     n->motion_seq, 0);
    int rc=tx_enqueue_ex(m,CAN_COB(CAN_FUNC_RPDO1,node_id),b,8,CAN_TX_PRIO_CTRL,1u,0u,0u);
    if(!rc && ++n->motion_params_revision==0u)n->motion_params_revision=1u;
    return rc;
}

int CanMaster_MoveTurns(CanMaster *m, uint8_t node_id, float turns)
{
    return CanMaster_MoveTurnsRpm(m, node_id, turns, 0.0f);
}

/* max_speed SDO 写完成后, 再下发目标 (一次性; 之后从机 PID 自己跑) */
static void max_speed_done(void *ctx, uint8_t node, uint16_t index, uint8_t sub,
                           CanSdoResult res, const uint8_t *data, uint8_t len)
{
    CanNode *n = (CanNode *)ctx;
    (void)node; (void)index; (void)sub; (void)data; (void)len;
    (void)ctx;
    if (!n) return;
    if (!n->pending_target || n->pending_target_gen != n->motion_gen) {
        n->pending_target = 0u;   /* 迟到/已作废的 SDO 回调不得重启运动 */
        return;
    }
    n->pending_target = 0u;
    if (res != CAN_SDO_OK) {
        /* 限速写失败必须失败关闭, 不得降级到旧速度继续跑 */
        node_motion_fail((CanMaster *)n->owner, n, CAN_MOTION_ERR_SPEED_SDO);
        return;
    }
    node_apply_target(n, n->pending_target_mdeg);
    n->motion_err = CAN_MOTION_ERR_NONE;
}

int CanMaster_MoveTurnsRpm(CanMaster *m, uint8_t node_id, float turns, float rpm)
{
    if (!CanMaster_SessionReady(m)) return -5;
    CanNode *n = find_node(m, node_id);
    double tgt;
    int32_t target;

    if (!n || !n->have_pos) return -1;
    if (!CanMaster_ConfigReady(n)) return -4;
    if (node_group_owned(m, node_id)) {
        node_set_error(n, CAN_MOTION_ERR_GROUP_BUSY);
        return -2;
    }
    if (n->mode_pending) {
        node_set_error(n, CAN_MOTION_ERR_PARAM);
        return -2;   /* mode ACK 前禁止相对运动 */
    }
    if (!isfinite(turns) || !isfinite(rpm) || rpm > 240.0f) {
        node_set_error(n, CAN_MOTION_ERR_PARAM);
        return -2;
    }
    if (rpm < 0.0f) rpm = -rpm;
    if (rpm > CAN_MASTER_MAX_RPM) {
        node_set_error(n, CAN_MOTION_ERR_PARAM);
        return -2;
    }

    /* int64/浮点中间量: 拒绝 NaN/Inf/超量程, 不让 float->int32 溢出 */
    tgt = (double)n->pos_cont_mdeg + (double)turns * (double)MOTOR_MDEG_PER_REV;
    if (tgt > (double)INT32_MAX || tgt < (double)INT32_MIN) {
        node_set_error(n, CAN_MOTION_ERR_PARAM);
        return -2;
    }
    target = (int32_t)tgt;

    node_new_motion(n);
    if (rpm > 0.0f) {
        /* 把转速一次性写到从机 max_speed, 之后由从机内部加速/闭环 */
        double spd;
        float spd_f;
        if (n->ver_probed && n->proto_ver < MOTOR_PROTO_V13) {
            /* v1.2 及更早: max_speed 单位 steps/s (默认 1/32 细分) */
            spd = (double)rpm * (double)MOTOR_STEPS_PER_REV / 60.0;
            if (spd > 50000.0) spd = 50000.0;
        } else {
            spd = (double)rpm * 6.0;   /* v1.3: rpm → °/s */
            if (spd > MOTOR_MAX_COMMAND_DPS) spd = MOTOR_MAX_COMMAND_DPS;
        }
        spd_f = (float)spd;
        n->pending_target_mdeg = target;
        n->pending_target_gen  = n->motion_gen;
        n->pending_target      = 1u;
        if (CanMaster_SdoWrite(m, node_id, MOTOR_OD_MAX_SPEED, 0, &spd_f, 4,
                               max_speed_done, n) != 0) {
            n->pending_target = 0u;
            node_motion_fail(m, n, CAN_MOTION_ERR_SPEED_SDO);
            return -3;
        }
    } else {
        node_apply_target(n, target);
    }
    n->motion_err = CAN_MOTION_ERR_NONE;
    return 0;
}

int CanMaster_SetOpenLoopDps(CanMaster *m, uint8_t node_id, float dps)
{
    if (!CanMaster_SessionReady(m)) return -5;
    CanNode *n = find_node(m, node_id);
    uint8_t b[8];
    int32_t param;
    double p;

    if (!n) return -1;
    if (!CanMaster_ConfigReady(n)) return -4;
    if (node_group_owned(m, node_id)) {
        node_set_error(n, CAN_MOTION_ERR_GROUP_BUSY);
        return -2;
    }
    if (!isfinite(dps) || dps > MOTOR_MAX_COMMAND_DPS || dps < -MOTOR_MAX_COMMAND_DPS) {
        node_set_error(n, CAN_MOTION_ERR_PARAM);
        return -2;
    }

    if (n->ver_probed && n->proto_ver < MOTOR_PROTO_V13) {
        /* v1.2 及更早: CMD02 单位 1 step/s (默认 1/32) */
        p = (double)dps * (double)MOTOR_STEPS_PER_REV / 360.0;
    } else {
        /* v1.3: CMD02 单位 0.001 °/s */
        p = (double)dps * 1000.0;
    }
    if (p > (double)INT32_MAX || p < (double)INT32_MIN) {
        node_set_error(n, CAN_MOTION_ERR_PARAM);
        return -2;
    }
    param = (int32_t)p;

    node_new_motion(n);
    Motor_EncodeRpdo1(b, MOTOR_CMD_SET_VEL, param, n->ctrl_seq, 0);
    if (tx_enqueue_ex(m, CAN_COB(CAN_FUNC_RPDO1, n->cfg.id), b, 8,
                      CAN_TX_PRIO_CTRL, 1u, 0u, 0u) != 0) {
        node_set_error(n, CAN_MOTION_ERR_QUEUE);
        return -3;
    }
    n->ctrl_seq++;

    /* 之后只发 NOP 保活; have_sent=0 防止自愈又发 SET_ANGLE 把 PID 打开 */
    n->ctrl_active  = 1u;
    n->ctrl_pending = 0u;
    n->ctrl_repeat  = 0u;
    n->have_sent    = 0u;
    n->pid_off_cnt  = 0u;
    n->next_ctrl_ms = CanPort_TickMs();
    n->last_tx_ms   = 0u;
    n->max_gap_ms   = 0u;
    n->motion_err   = CAN_MOTION_ERR_NONE;
    return 0;
}

int CanMaster_EnableEx(CanMaster *m, uint8_t node_id, uint8_t group_ctx)
{
    if (!CanMaster_SessionReady(m)) return -5;
    uint8_t b[8];
    CanNode *n = find_node(m, node_id);
    if (!n) return -1;
    if (!CanMaster_ConfigReady(n)) return -4;
    if (!group_ctx && node_group_owned(m, node_id)) {
        node_set_error(n, CAN_MOTION_ERR_GROUP_BUSY);
        return -2;
    }
    node_new_motion(n);
    Motor_EncodeRpdo1(b, MOTOR_CMD_ENABLE, 0, 0, 0);
    if (tx_enqueue_ex(m, CAN_COB(CAN_FUNC_RPDO1, node_id), b, 8,
                      CAN_TX_PRIO_CTRL, 1u, 0u, 0u) != 0) {
        node_set_error(n, CAN_MOTION_ERR_QUEUE);
        return -3;
    }
    /* 使能后再重发一次目标 (ENABLE 会锁定当前角) */
    n->have_sent = 0u;
    n->ctrl_pending = n->ctrl_active ? 1u : 0u;
    n->ctrl_repeat = n->ctrl_pending ? 2u : 0u;
    return 0;
}

int CanMaster_Enable(CanMaster *m, uint8_t node_id)
{
    return CanMaster_EnableEx(m, node_id, 0u);
}

int CanMaster_StopEx(CanMaster *m, uint8_t node_id, uint8_t group_ctx)
{
    if(CanMaster_SessionBusy(m)) session_fail(m,-6,node_id);
    CanNode *n = find_node(m, node_id);
    if (!n) return -1;
    if (!group_ctx && node_group_owned(m, node_id)) {
        node_set_error(n, CAN_MOTION_ERR_GROUP_BUSY);
        return -2;   /* CLI 应改为联动 group stop, 不得悄悄继续另一轴 */
    }
    return node_request_stop(m, n);
}

int CanMaster_Stop(CanMaster *m, uint8_t node_id)
{
    return CanMaster_StopEx(m, node_id, 0u);
}

static uint8_t nmt_is_stop_like(uint8_t cmd)
{
    return (uint8_t)(cmd == CAN_NMT_STOP || cmd == CAN_NMT_PREOP ||
                     cmd == CAN_NMT_RESET_NODE || cmd == CAN_NMT_RESET_COMM);
}

int CanMaster_SendNmt(CanMaster *m, uint8_t cmd, uint8_t node_id)
{
    uint8_t b[2];
    uint8_t i;
    uint8_t stop_like;
    uint8_t prio;

    if (!m) return -1;
    stop_like = nmt_is_stop_like(cmd);
    if (stop_like && CanMaster_SessionBusy(m)) session_fail(m,-6,node_id);
    if (cmd==CAN_NMT_START && CanMaster_SessionBusy(m)) return -5;
    prio = stop_like ? CAN_TX_PRIO_STOP : CAN_TX_PRIO_NMT;

    if (stop_like) {
        /* 统一取消语义: 受影响的节点本地运动/待执行命令/M 在途 RPDO 全部失效;
           START 不会复活旧目标. node=0 表示广播. */
        if (node_id == 0u) {
            for (i = 0; i < m->node_count; i++)
                node_local_cancel(m, &m->nodes[i]);
            tx_cancel_nmt_start(m, 0u);
        } else {
            CanNode *n = find_node(m, node_id);
            if (n) node_local_cancel(m, n);
            tx_cancel_nmt_start(m, node_id);
        }
    } else if (cmd == CAN_NMT_START) {
        /* 明确的 START 只清除本节点待重试 STOP; 不得清掉其他节点的停机意图.
           node=0 只清广播待重试槽. */
        if (node_id == 0u) {
            m->nmt_stop_pending = 0u;
        } else {
            uint8_t idx = node_index(m, node_id);
            if (idx < CAN_MASTER_MAX_NODES)
                m->nmt_node_pending_mask &= (uint8_t)~(1u << idx);
        }
    }

    b[0] = cmd;
    b[1] = node_id;
    if (tx_enqueue_ex(m, CAN_COB_NMT, b, 2, prio, 1u, 0u, 0u) != 0) {
        if (stop_like) {
            /* 本地已失效; NMT 停机帧逐节点持久等待重试, 不假装入队成功.
               不同节点的 STOP/RESET/PREOP 使用独立槽, 不互相覆盖. */
            if (node_id == 0u) {
                m->nmt_stop_pending = 1u;
                m->nmt_stop_cmd = cmd;
                m->nmt_stop_node = node_id;
            } else {
                uint8_t idx = node_index(m, node_id);
                if (idx < CAN_MASTER_MAX_NODES) {
                    m->nmt_node_pending_mask |= (uint8_t)(1u << idx);
                    m->nmt_node_pending_cmd[idx] = cmd;
                }
            }
        }
        return -3;
    }
    if (stop_like) {
        if (node_id == 0u) {
            m->nmt_stop_pending = 0u;
        } else {
            uint8_t idx = node_index(m, node_id);
            if (idx < CAN_MASTER_MAX_NODES)
                m->nmt_node_pending_mask &= (uint8_t)~(1u << idx);
        }
    }
    return 0;
}

int CanMaster_BroadcastStop(CanMaster *m)
{
    if (!m) return -1;
    return CanMaster_SendNmt(m, CAN_NMT_STOP, 0u);
}

uint8_t CanMaster_IsV14(const CanMaster *m, uint8_t node_id)
{
    uint8_t i;
    if (!m) return 0;
    for (i = 0; i < m->node_count; i++) {
        if (m->nodes[i].cfg.id == node_id)
            return (uint8_t)(m->nodes[i].proto_ver >= MOTOR_PROTO_V14);
    }
    return 0;
}

uint8_t CanMaster_SessionOnline(const CanNode *n, uint32_t now_ms)
{
    uint32_t limit;
    int32_t age;

    if (!n) return 0u;
    if (n->nmt_state != CAN_NODE_OP) return 0u;
    if (!n->last_fb_valid || n->fb_stale) return 0u;
    if (n->proto_ver >= MOTOR_PROTO_V15 && n->owner) {
        const CanMaster *m = (const CanMaster *)n->owner;
        return (uint8_t)(m->bus_feed_valid &&
                         (uint32_t)(now_ms - m->last_bus_feed_ms) <= 200u);
    }
    if (!n->last_rpdo_submit_valid) return 0u;

    /* 只认可最近确有控制帧实际提交的会话; 阈值随控制周期收紧. */
    limit = n->cfg.ctrl_period_ms ? (uint32_t)n->cfg.ctrl_period_ms * 4u : 150u;
    if (limit < 50u) limit = 50u;
    if (limit > 500u) limit = 500u;
    age = (int32_t)(now_ms - n->last_rpdo_submit_ms);
    if (age < 0) age = 0;
    return (uint8_t)((uint32_t)age <= limit);
}

int CanMaster_StageTargetEx(CanMaster *m, uint8_t node_id, int32_t target_mdeg,
                            uint16_t seq, uint8_t group_ctx)
{
    if (!CanMaster_SessionReady(m)) return -5;
    CanNode *n = find_node(m, node_id);
    uint8_t b[8];
    int32_t param;

    if (!n) return -1;
    if (!CanMaster_ConfigReady(n)) return -4;
    if (!group_ctx && node_group_owned(m, node_id)) {
        node_set_error(n, CAN_MOTION_ERR_GROUP_BUSY);
        return -2;
    }
    if (!n->ver_probed || n->proto_ver < MOTOR_PROTO_V15) {
        node_set_error(n, CAN_MOTION_ERR_PARAM);
        return -2;
    }
    param = target_mdeg;
    if (n->pos_mode != CAN_POS_CONT) param = Motor_WrapMdeg(param);

    Motor_EncodeRpdo1(b, MOTOR_CMD_MOVE,
                     param, seq, MOTOR_FLAG_STAGE_SYNC);
    if (tx_contains(m, CAN_COB(CAN_FUNC_RPDO1, node_id), b, 8u)) return 0;
    node_new_motion(n);
    if (tx_enqueue_ex(m, CAN_COB(CAN_FUNC_RPDO1, node_id), b, 8,
                      CAN_TX_PRIO_CTRL, 1u, 0u, 0u) != 0) {
        node_set_error(n, CAN_MOTION_ERR_QUEUE);
        return -3;
    }

    /* 组运行共用广播 FEED, 不发送逐节点 NOP 或单轴目标。 */
    n->ctrl_active  = 1u;
    n->ctrl_pending = 0u;
    n->ctrl_repeat  = 0u;
    n->have_sent    = 0u;
    n->pid_off_cnt  = 0u;
    n->next_ctrl_ms = CanPort_TickMs();
    n->last_tx_ms   = 0u;   /* maxgap 只统计本次组运动内的控制间隔 */
    n->max_gap_ms   = 0u;
    n->motion_err   = CAN_MOTION_ERR_NONE;
    return 0;
}

int CanMaster_StageTarget(CanMaster *m, uint8_t node_id, int32_t target_mdeg, uint16_t seq)
{
    return CanMaster_StageTargetEx(m, node_id, target_mdeg, seq, 0u);
}

/* ========================================================================= */
/*  组占用权仲裁                                                              */
/* ========================================================================= */
int CanMaster_GroupAcquire(CanMaster *m, const uint8_t *node_ids, uint8_t count)
{
    uint8_t i;
    uint8_t new_mask = 0u;

    if (!m || !node_ids || count == 0u) return -1;

    /* 先完整验证, 避免留下半占用状态.
       成员仍有 SDO 配置在途时明确拒绝, 防止 axis 配置链在组运动中继续写参数. */
    for (i = 0; i < count; i++) {
        uint8_t idx = node_index(m, node_ids[i]);
        if (idx == 0xFFu || idx >= 8u) return -1;
        if (m->nodes[idx].sdo_inflight) return -2;
        new_mask |= (uint8_t)(1u << idx);
    }

    CanMaster_GroupRelease(m);
    /* 取消成员旧运动意图: 软件队列 RPDO、在途控制/SDO 邮箱 */
    for (i = 0; i < count; i++) {
        CanNode *n = find_node(m, node_ids[i]);
        if (n) node_local_cancel(m, n);
    }
    m->group_active = 1u;
    m->group_member_mask = new_mask;
    for (i = 0; i < m->node_count; i++) {
        if (new_mask & (uint8_t)(1u << i)) {
            CanNode *n = &m->nodes[i];
            n->group_owned = 1u;
            n->ctrl_pending = 0u;
            n->ctrl_repeat  = 0u;
            n->pid_off_cnt  = 0u;
            n->pending_target = 0u;
        }
    }
    return 0;
}

void CanMaster_GroupRelease(CanMaster *m)
{
    uint8_t i;
    if (!m) return;
    for (i = 0; i < m->node_count; i++) {
        CanNode *n = &m->nodes[i];
        if ((m->group_member_mask & (uint8_t)(1u << i)) || n->group_owned) {
            n->group_owned = 0u;
            n->ctrl_pending = 0u;
            n->ctrl_repeat  = 0u;
            n->pid_off_cnt  = 0u;
        }
    }
    m->group_member_mask = 0u;
    m->group_active = 0u;
}

uint8_t CanMaster_IsGroupOwned(const CanMaster *m, uint8_t node_id)
{
    return node_group_owned(m, node_id);
}

uint8_t CanMaster_IsGroupActive(const CanMaster *m)
{
    return (uint8_t)((m && m->group_active) ? 1u : 0u);
}

int CanMaster_SendSync(CanMaster *m, uint8_t group, uint16_t seq, uint8_t action)
{
    if (action==MOTOR_SYNC_COMMIT && !CanMaster_SessionReady(m)) return -5;
    uint8_t b[4];
    Motor_EncodeSync(b, group, seq, action);
    if (action == MOTOR_SYNC_COMMIT && tx_contains(m, CAN_COB_SYNC, b, 4u)) return 0;
    return (tx_enqueue_ex(m, CAN_COB_SYNC, b, 4, CAN_TX_PRIO_CTRL, 1u, 0u, 0u) == 0)
           ? 0 : -3;
}

int32_t CanMaster_GetPosContMdeg(const CanMaster *m, uint8_t node_id)
{
    uint8_t i;
    for (i = 0; i < m->node_count; i++) {
        if (m->nodes[i].cfg.id == node_id)
            return m->nodes[i].have_pos ? m->nodes[i].pos_cont_mdeg : 0;
    }
    return 0;
}

/* ========================================================================= */
/*  SDO 公开 API                                                              */
/* ========================================================================= */
int CanMaster_SdoRead(CanMaster *m, uint8_t node_id, uint16_t index, uint8_t sub,
                      CanSdoDone done, void *done_ctx)
{
    CanNode *n = find_node(m, node_id);
    if (!n) return -1;
    if (n->sdo_inflight) return -2;
    if (sdo_enqueue(m, node_id, 0u, index, sub, 0, 0, done, done_ctx) != 0) return -3;
    n->sdo_inflight = 1u;
    return 0;
}

int CanMaster_SdoWrite(CanMaster *m, uint8_t node_id, uint16_t index, uint8_t sub,
                       const void *data, uint8_t len, CanSdoDone done, void *done_ctx)
{
    CanNode *n = find_node(m, node_id);
    if (!n || !data || len < 1u || len > 4u) return -1;
    if (index == MOTOR_OD_TARGET_ANGLE && !CanMaster_ConfigReady(n)) return -4;
    if (index==MOTOR_OD_TARGET_ANGLE && !CanMaster_SessionReady(m)) return -5;
    if (index==MOTOR_OD_OUTPUT && len==1u && *(const uint8_t *)data==1u && !CanMaster_SessionReady(m)) return -5;
    if (CanMaster_SessionBusy(m) && m->session.state!=CAN_SESSION_STOPPING && m->session.state!=CAN_SESSION_CONFIG &&
        !(index==MOTOR_OD_OUTPUT && (sub==1u || sub==2u) && len==1u && *(const uint8_t *)data==0u)) return -5;
    if (index == MOTOR_OD_MAX_SPEED && sub == 0u) {
        float speed;
        if (len != 4u) return -1;
        memcpy(&speed, data, 4u);
        if (!isfinite(speed) || speed <= 0.0f || speed > MOTOR_MAX_COMMAND_DPS) return -1;
    }
    if (n->sdo_inflight) return -2;
    if (sdo_enqueue(m, node_id, 1u, index, sub, (const uint8_t *)data, len,
                    done, done_ctx) != 0) return -3;
    if(sub==0u && (index==MOTOR_OD_MAX_SPEED || index==MOTOR_OD_MAX_ACCEL ||
       index==MOTOR_OD_VEL_MEAS_CLAMP || index==MOTOR_OD_PROFILE)) {
        if(++n->motion_params_revision==0u)n->motion_params_revision=1u;
    }
    n->sdo_inflight = 1u;
    return 0;
}

/* ========================================================================= */
/*  初始化 / 周期任务                                                         */
/* ========================================================================= */
int CanMaster_Init(CanMaster *m, const CanPortConfig *port_cfg,
                   const CanNodeConfig *nodes, uint8_t count,
                   const CanMasterCallbacks *cb, void *ctx)
{
    uint8_t i;

    if (!m || !port_cfg || !nodes || count > CAN_MASTER_MAX_NODES) return -1;
    memset(m, 0, sizeof(*m));

    if (cb) m->cb = *cb;
    m->ctx = ctx;

    if (CanPort_Init(&m->port, port_cfg) != CANPORT_OK) return -2;

    m->node_count = count;
    for (i = 0; i < count; i++) {
        m->nodes[i].cfg       = nodes[i];
        m->nodes[i].owner     = m;
        m->nodes[i].state     = CAN_NODE_OFFLINE;
        m->nodes[i].pos_mode  = CAN_POS_UNKNOWN;
        m->nodes[i].mode_probed = 0u;
        m->nodes[i].motion_gen = 1u;
        m->nodes[i].profile_next_ms = CanPort_TickMs();
        m->nodes[i].next_keepalive_ms = CanPort_TickMs();
    }
    return 0;
}

/*
 * 空闲/停止后的独立会话保活: 只发 NOP, 不改变目标、不使能、不清故障锁存.
 * 用于让从机 TRACKING 控制参考与链路看门狗保持在线, 避免静止时 0x4002
 * 反锁主站受理门禁. STOP 未送达时不抢占 STOP 的保留槽.
 */
static int send_session_keepalive(CanMaster *m, CanNode *n, uint32_t now)
{
    uint8_t b[8];

    if (!m || !n || !n->cfg.session_keepalive) return -1;
    Motor_EncodeRpdo1(b, MOTOR_CMD_NOP, 0, n->ctrl_seq, 0);
    if (tx_enqueue_ex(m, CAN_COB(CAN_FUNC_RPDO1, n->cfg.id), b, 8,
                      CAN_TX_PRIO_CTRL, 0u, 0u, 0u) != 0) {
        /* 队列满: 适度退避, 不把暂时忙记成运动/发送错误 */
        n->next_keepalive_ms = now + 5u;
        return -3;
    }
    n->ctrl_seq++;
    n->keepalive_tx++;
    n->next_keepalive_ms = now + CAN_MASTER_IDLE_KEEPALIVE_MS;
    return 0;
}

static void send_ctrl(CanMaster *m, CanNode *n, uint32_t now)
{
    uint8_t b[8];
    uint8_t cmd;
    uint8_t critical = 0u;
    int32_t param = 0;
    uint16_t seq = n->ctrl_seq;
    uint16_t period = n->cfg.ctrl_period_ms ? n->cfg.ctrl_period_ms : 10u;

    if (!CanMaster_ConfigReady(n) || n->group_owned) return;
    if (n->proto_ver >= MOTOR_PROTO_V15) {
        if (n->group_owned || (!n->ctrl_pending && !n->ctrl_repeat)) return;
        Motor_EncodeRpdo1(b, MOTOR_CMD_MOVE,
                         n->pos_mode == CAN_POS_CONT ? n->ctrl_target_mdeg
                                                    : Motor_WrapMdeg(n->ctrl_target_mdeg),
                         n->motion_seq, 0);
        if (tx_enqueue_ex(m, CAN_COB(CAN_FUNC_RPDO1, n->cfg.id), b, 8,
                          CAN_TX_PRIO_CTRL, 1u, 0u, 0u) != 0) {
            n->next_ctrl_ms = now + 1u;
            return;
        }
        n->ctrl_pending = 0u;
        if (n->ctrl_repeat) n->ctrl_repeat--;
        n->have_sent = 1u;
        n->last_cmd = MOTOR_CMD_MOVE;
        n->ctrl_tx++;
        n->next_ctrl_ms = now + period;
        return;
    }

    if (n->ctrl_pending || n->ctrl_repeat) {
        /* 目标只在变化时发送 (首帧 + 少量重发), 之后从机 PID 自己跑 */
        cmd = MOTOR_CMD_SET_ANGLE;
        param = n->ctrl_target_mdeg;
        if (n->pos_mode != CAN_POS_CONT) param = Motor_WrapMdeg(param);
        critical = 1u;
    } else {
        /* 保活: NOP 也是控制帧; 队满时可被关键命令驱逐 */
        cmd = MOTOR_CMD_NOP;
    }

    Motor_EncodeRpdo1(b, cmd, param, seq, 0);

    /* 只有真正进入软件队列后才推进 pending/repeat/统计.
       max_gap_ms 是“控制帧软件入队间隔”, 不是线上实际间隔. */
    if (tx_enqueue_ex(m, CAN_COB(CAN_FUNC_RPDO1, n->cfg.id), b, 8,
                      CAN_TX_PRIO_CTRL, critical, 0u, 0u) != 0) {
        n->next_ctrl_ms = now + 1u;   /* 队列满: 保留 pending, 尽快重试 */
        return;
    }

    n->ctrl_seq++;
    n->last_cmd = cmd;
    n->ctrl_tx++;
    if (n->last_tx_ms) {
        uint32_t gap = now - n->last_tx_ms;
        if (gap > n->max_gap_ms) n->max_gap_ms = gap;
    }
    n->last_tx_ms = now;
    n->next_ctrl_ms = now + period;

    if (n->ctrl_pending) {
        n->ctrl_pending = 0u;
        n->ctrl_repeat  = 2u;
        n->have_sent    = 1u;
    } else if (n->ctrl_repeat) {
        n->ctrl_repeat--;
        n->have_sent = 1u;
    }
}

#include "can_master_session.inc"

void CanMaster_Task(CanMaster *m, uint32_t now_ms)
{
    CanFrame f;
    const CanPortStats *ps;
    uint8_t i;
    uint16_t budget = CAN_MASTER_RX_BUDGET;
    uint32_t now = now_ms ? now_ms : CanPort_TickMs();

    /* 1) 收帧: 入口预算有界, 防止 RX 洪泛饿死 CAN 控制/组状态推进 */
    while (budget-- && CanPort_Poll(&m->port, &f)) on_frame(m, &f);
    {
        uint32_t after = CanPort_TickMs();
        if ((int32_t)(after - now) > 0) now = after;
    }

    /* 2) Bus-Off + 邮箱卡死监控 */
    ps = CanPort_GetStats(&m->port);
    if (ps) handle_busoff(m, ps->bus_off);
    CanPort_TxWatchdog(&m->port, now);

    /* 3) 每节点: 超时监管 + 模式握手 + 控制调度 */
    for (i = 0; i < m->node_count; i++) {
        CanNode *n = &m->nodes[i];
        uint16_t hb_to, fb_to;

        /* 用户已发新目标并成功时, 不再需要补发旧的 STOP */
        if (!n->stop_pending && (m->stop_pending_mask & (uint8_t)(1u << i)))
            m->stop_pending_mask &= (uint8_t)~(1u << i);

        /* HB/FB 独立评估: 不因 state=LOST 跳过反馈超时.
           只有收到过对应帧 (valid) 才能判超时, 避免初始 0 误判. */
        hb_to = n->cfg.hb_timeout_ms ? n->cfg.hb_timeout_ms
                                     : (uint16_t)(n->cfg.hb_period_ms * 3u);
        {
            int32_t age = (int32_t)(now - n->last_hb_ms);
            if (age < 0) age = 0;        /* 未来/回绕样本不当作超龄 */
            if (n->cfg.hb_period_ms && hb_to && n->last_hb_valid &&
                (uint32_t)age > hb_to) {
                if (!n->hb_stale) {      /* 边沿计数 */
                    n->hb_stale = 1u;
                    n->hb_stale_events++;
                }
                if (n->state == CAN_NODE_OP) set_state(m, n, CAN_NODE_LOST);
            }
        }

        fb_to = n->cfg.fb_timeout_ms ? n->cfg.fb_timeout_ms
                                     : (uint16_t)(n->cfg.fb_period_ms * 10u);
        {
            int32_t age = (int32_t)(now - n->last_fb_ms);
            if (age < 0) age = 0;
            if (n->cfg.fb_period_ms && fb_to && n->last_fb_valid &&
                n->nmt_state == CAN_NODE_OP &&
                (uint32_t)age > fb_to) {
                if (!n->fb_stale) {
                    n->fb_stale = 1u;
                    n->fb_lost_count++;
                }
            }
        }

        /* INIT配置阶段允许PREOP的SDO发现，避免从机运动门禁关闭时等待OP死锁。
           这不授予运动许可，READY仍要求INIT应答和新的OP静止反馈。 */
        uint8_t config_access=(uint8_t)(n->state==CAN_NODE_OP ||
            (m->session.required && m->session.state==CAN_SESSION_CONFIG &&
             n->nmt_state==CAN_NODE_PREOP && n->last_hb_valid && !n->hb_stale &&
             (int32_t)(n->last_hb_ms-m->session.started)>=0));
        if (config_access && !n->mode_probed && !n->sdo_inflight) {
            probe_mode(m, n);
        }
        /* 协议版本探测 (模式探测完成后, 决定速度单位) */
        if (config_access && n->mode_probed && !n->ver_probed &&
            !n->sdo_inflight) {
            probe_version(m, n);
        }
        /* v1.4 同步能力探测 */
        if (config_access && n->ver_probed &&
            n->proto_ver >= MOTOR_PROTO_V14 && !n->sync_cap_probed &&
            !n->sdo_inflight) {
            probe_sync_cap(m, n);
        }
        /* 应用 profile: 失败不置成功, 有界重试, 耗尽后锁定 */
        if (config_access && n->mode_probed && n->ver_probed &&
            !n->profile_set && !n->profile_failed && !n->profile_manual &&
            n->cfg.want_profile <= 1u && !n->sdo_inflight &&
            (int32_t)(now - n->profile_next_ms) >= 0) {
            (void)apply_profile(m, n);
        }

        /* PDO 周期下发: 用 NMT 状态而不是心跳聚合状态, 避免 HB_STALE 停保活 */
        if (n->ctrl_active && n->nmt_state == CAN_NODE_OP &&
            (int32_t)(now - n->next_ctrl_ms) >= 0) {
            send_ctrl(m, n, now);
        } else if (n->proto_ver < MOTOR_PROTO_V15 &&
                   n->cfg.session_keepalive && n->nmt_state == CAN_NODE_OP &&
                   !n->ctrl_active && !n->stop_pending &&
                   !(m->stop_pending_mask & (uint8_t)(1u << i)) &&
                   !(m->nmt_node_pending_mask & (uint8_t)(1u << i)) &&
                   (int32_t)(now - n->next_keepalive_ms) >= 0) {
            (void)send_session_keepalive(m, n, now);
        }
    }

    /* 3b) 有界重试未入队的 DISABLE: 本地已停, 只补关键 STOP */
    if (m->stop_pending_mask) {
        for (i = 0; i < m->node_count; i++) {
            if (m->stop_pending_mask & (uint8_t)(1u << i)) {
                CanNode *n = &m->nodes[i];
                uint8_t b[8];
                Motor_EncodeRpdo1(b, MOTOR_CMD_DISABLE, 0, n->ctrl_seq, 0);
                if (tx_enqueue_ex(m, CAN_COB(CAN_FUNC_RPDO1, n->cfg.id), b, 8,
                                  CAN_TX_PRIO_STOP, 1u, 0u, 0u) == 0) {
                    n->stop_pending = 0u;
                    m->stop_pending_mask &= (uint8_t)~(1u << i);
                } else {
                    m->stop_retry++;
                }
            }
        }
    }

    /* 3c) NMT 停机帧满队列: 逐节点独立重试, 不互相覆盖 */
    if (m->nmt_stop_pending) {
        uint8_t b[2];
        b[0] = m->nmt_stop_cmd;
        b[1] = m->nmt_stop_node;
        if (tx_enqueue_ex(m, CAN_COB_NMT, b, 2, CAN_TX_PRIO_STOP,
                          1u, 0u, 0u) == 0) {
            m->nmt_stop_pending = 0u;
        } else {
            m->stop_retry++;
        }
    }
    if (m->nmt_node_pending_mask) {
        for (i = 0; i < m->node_count && i < CAN_MASTER_MAX_NODES; i++) {
            uint8_t b[2];
            if (!(m->nmt_node_pending_mask & (uint8_t)(1u << i))) continue;
            b[0] = m->nmt_node_pending_cmd[i];
            b[1] = m->nodes[i].cfg.id;
            if (tx_enqueue_ex(m, CAN_COB_NMT, b, 2, CAN_TX_PRIO_STOP,
                              1u, 0u, 0u) == 0) {
                m->nmt_node_pending_mask &= (uint8_t)~(1u << i);
            } else {
                m->stop_retry++;
            }
        }
    }

    /* 4) SDO 推进 (超时/重试) */
    if ((int32_t)(now - m->next_bus_feed_ms) >= 0) {
        uint8_t needed = 0u;
        for (i = 0; i < m->node_count; i++) {
            CanNode *n = &m->nodes[i];
            if (n->proto_ver >= MOTOR_PROTO_V15 && n->nmt_state == CAN_NODE_OP &&
                (n->ctrl_active || n->cfg.session_keepalive || CanMaster_SessionBusy(m))) needed = 1u;
        }
        if (needed) {
            uint8_t b[4] = {0, 0, 0, MOTOR_SYNC_FEED};
            uint8_t pending = 0u;
            for (i = 0; i < m->tx_count; i++) {
                CanTxItem *q = tx_at(m, i);
                if (q->id == CAN_COB_SYNC && q->len == 4u &&
                    q->data[3] == MOTOR_SYNC_FEED) pending = 1u;
            }
            if (pending || tx_enqueue_ex(m, CAN_COB_SYNC, b, 4, CAN_TX_PRIO_CTRL,
                                         0u, 0u, 0u) == 0)
                m->next_bus_feed_ms = now + CAN_MASTER_IDLE_KEEPALIVE_MS;
        }
    }
    session_task(m,now);
    sdo_task(m, now);

    /* 5) 排空 TX 队列 (实际提交后回写 SDO 令牌状态) */
    tx_pump(m, now);
}
