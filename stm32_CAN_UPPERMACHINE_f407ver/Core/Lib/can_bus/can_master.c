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

static void set_state(CanMaster *m, CanNode *n, CanNodeState ns)
{
    CanNodeState old = n->state;
    if (old == ns) return;
    n->state = ns;
    if (m->cb.on_state) m->cb.on_state(m->ctx, n, old, ns);
}

/* ========================================================================= */
/*  TX 优先级队列                                                             */
/* ========================================================================= */
static int tx_enqueue(CanMaster *m, uint32_t id, const uint8_t *data,
                      uint8_t len, uint8_t prio)
{
    CanTxItem *it;
    if (m->tx_count >= CAN_MASTER_TX_QUEUE) { m->tx_dropped++; return -3; }
    it = &m->txq[m->tx_head];
    it->id   = id;
    it->len  = (len > 8u) ? 8u : len;
    it->prio = prio;
    memset(it->data, 0, 8);
    if (data) memcpy(it->data, data, it->len);
    m->tx_head = (uint8_t)((m->tx_head + 1u) % CAN_MASTER_TX_QUEUE);
    m->tx_count++;
    return 0;
}

static void tx_pump(CanMaster *m)
{
    while (m->tx_count > 0u) {
        uint8_t best = m->tx_tail;
        uint8_t k, i;

        for (i = 0; i < m->tx_count; i++) {
            k = (uint8_t)((m->tx_tail + i) % CAN_MASTER_TX_QUEUE);
            if (m->txq[k].prio < m->txq[best].prio) best = k;
        }
        if (CanPort_Send(&m->port, m->txq[best].id,
                         m->txq[best].data, m->txq[best].len) != CANPORT_OK) {
            m->tx_busy++;      /* 邮箱满/失败: 保留, 下次再发 */
            return;
        }
        if (best != m->tx_tail) {          /* 换到队首再弹出 */
            CanTxItem tmp = m->txq[m->tx_tail];
            m->txq[m->tx_tail] = m->txq[best];
            m->txq[best] = tmp;
        }
        m->tx_tail = (uint8_t)((m->tx_tail + 1u) % CAN_MASTER_TX_QUEUE);
        m->tx_count--;
    }
}

/* ========================================================================= */
/*  位置: WRAP 节点由主站展开为连续角                                         */
/* ========================================================================= */
static void node_update_pos(CanNode *n, int32_t raw_mdeg)
{
    n->pos_mdeg = raw_mdeg;
    if (n->pos_mode == CAN_POS_CONT) {
        n->pos_cont_mdeg = raw_mdeg;
    } else {   /* WRAP / UNKNOWN: 主站展开 */
        if (n->have_pos) n->pos_cont_mdeg += Motor_WrapDiffMdeg(raw_mdeg, n->pos_prev_mdeg);
        else             n->pos_cont_mdeg = raw_mdeg;
        n->pos_prev_mdeg = raw_mdeg;
    }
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

static void sdo_send_req(CanMaster *m, CanSdoReq *r)
{
    uint8_t b[8];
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
    tx_enqueue(m, CAN_COB(CAN_FUNC_RSDO, r->node), b, 8, CAN_TX_PRIO_SDO);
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

    r->in_use = 0u;
    if (m->sdo_count > 0u) m->sdo_count--;
    if (n) {
        n->sdo_inflight = 0u;
        if (res == CAN_SDO_OK) n->sdo_ok++; else n->sdo_err++;
    }
    if (done) done(dctx, node, index, sub, res, data, len);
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
        if (!r->sent) {
            sdo_send_req(m, r);
            r->sent = 1u;
            r->deadline_ms = now + CAN_MASTER_SDO_TIMEOUT_MS;
        } else if ((int32_t)(now - r->deadline_ms) >= 0) {
            if (r->retries > 0u) {
                r->retries--;
                sdo_send_req(m, r);
                r->deadline_ms = now + CAN_MASTER_SDO_TIMEOUT_MS;
            } else {
                sdo_finish(m, r, CAN_SDO_TIMEOUT, 0, 0);
            }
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

    n->last_hb_ms = f->tick_ms;
    n->hb_count++;
    n->hb_state = st;

    switch (st) {
    case CAN_ST_BOOTUP:
        ns = CAN_NODE_BOOTUP;
        n->mode_probed = 0u;    /* 从机重启: 重新探测模式/反馈 */
        n->have_pos    = 0u;
        n->ctrl_active = 0u;
        break;
    case CAN_ST_OPERATIONAL:
        ns = CAN_NODE_OP;
        break;
    case CAN_ST_STOPPED:
    case CAN_ST_PREOP:
        ns = CAN_NODE_PREOP;
        break;
    default:
        ns = CAN_NODE_OP;
        break;
    }

    if (ns == CAN_NODE_OP && n->state != CAN_NODE_OP) {
        n->last_fb_ms = f->tick_ms;   /* 进入 OP 起算反馈超时 */
    }
    set_state(m, n, ns);
}

static void handle_tpdo1(CanMaster *m, CanNode *n, const CanFrame *f)
{
    MotorTpdo1 t;
    Motor_DecodeTpdo1(f, &t);

    n->status_word = t.status;
    n->vel_01dps   = t.vel_01dps;
    node_update_pos(n, t.pos_mdeg);
    n->last_fb_ms  = f->tick_ms;
    n->fb_stale    = 0u;
    n->tpdo1_count++;

    if (n->state == CAN_NODE_OFFLINE || n->state == CAN_NODE_LOST) {
        set_state(m, n, CAN_NODE_OP);
    }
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
    n->emcy_count++;
    if (m->cb.on_emcy) m->cb.on_emcy(m->ctx, n, e.fault_code, n->fault_reg);
}

static void handle_sdo_resp(CanMaster *m, CanNode *n, const CanFrame *f)
{
    CanSdoReq *r = sdo_find(m, n->cfg.id);
    uint8_t  cmd, data[4], len = 0u;
    uint16_t idx;
    CanSdoResult res;

    if (!r || f->dlc < 4u) return;

    cmd = f->data[0];
    idx = can_get_u16(&f->data[1]);
    if (idx != r->index) return;           /* 非本次请求的响应 */

    memset(data, 0, sizeof(data));

    if (cmd == CAN_SDO_ABORT) {
        res = (f->dlc >= 8u) ? abort_to_result(can_get_u32(&f->data[4])) : CAN_SDO_ABORT_OTHER;
    } else if (cmd == CAN_SDO_WRITE_ACK) {
        res = CAN_SDO_OK;
    } else if (cmd == CAN_SDO_READ_RESP_1 || cmd == CAN_SDO_READ_RESP_2 ||
               cmd == CAN_SDO_READ_RESP_4) {
        len = (cmd == CAN_SDO_READ_RESP_1) ? 1u :
              (cmd == CAN_SDO_READ_RESP_2) ? 2u : 4u;
        if (f->dlc >= 8u) memcpy(data, &f->data[4], 4);
        res = CAN_SDO_OK;
    } else {
        res = CAN_SDO_ERROR;
    }

    sdo_finish(m, r, res, data, len);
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

    switch (func) {
    case CAN_FUNC_HB:    handle_hb(m, n, f);    break;
    case CAN_FUNC_TPDO1: handle_tpdo1(m, n, f); break;
    case CAN_FUNC_TPDO2: handle_tpdo2(m, n, f); break;
    case CAN_FUNC_EMCY:  handle_emcy(m, n, f);  break;
    case CAN_FUNC_TSDO:  handle_sdo_resp(m, n, f); break;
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
    (void)index; (void)sub; (void)data; (void)len;
    if (!n) return;
    n->pos_mode = (res == CAN_SDO_OK) ? CAN_POS_CONT : CAN_POS_WRAP;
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
        n->pos_mode = (data[0] != 0u) ? CAN_POS_CONT : CAN_POS_WRAP;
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
/*  Bus-Off 处理                                                              */
/* ========================================================================= */
static void handle_busoff(CanMaster *m, uint8_t busoff)
{
    uint8_t i;
    if (busoff && !m->bus_off_last) {
        m->busoff_count++;
        for (i = 0; i < m->node_count; i++) {
            CanNode *n = &m->nodes[i];
            n->ctrl_active = 0u;
            if (n->state == CAN_NODE_OP) set_state(m, n, CAN_NODE_LOST);
        }
    }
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

void CanMaster_SendTarget(CanMaster *m, uint8_t node_id, int32_t target_mdeg)
{
    CanNode *n = find_node(m, node_id);
    if (!n) return;
    n->ctrl_target_mdeg = target_mdeg;
    n->ctrl_active = 1u;
    n->next_ctrl_ms = 0u;
}

void CanMaster_MoveTurns(CanMaster *m, uint8_t node_id, float turns)
{
    CanNode *n = find_node(m, node_id);
    if (!n || !n->have_pos) return;
    n->ctrl_target_mdeg = n->pos_cont_mdeg + (int32_t)(turns * (float)MOTOR_MDEG_PER_REV);
    n->ctrl_active = 1u;
    n->next_ctrl_ms = 0u;
}

void CanMaster_Enable(CanMaster *m, uint8_t node_id)
{
    uint8_t b[8];
    CanNode *n = find_node(m, node_id);
    if (!n) return;
    Motor_EncodeRpdo1(b, MOTOR_CMD_ENABLE, 0, 0, 0);
    tx_enqueue(m, CAN_COB(CAN_FUNC_RPDO1, node_id), b, 8, CAN_TX_PRIO_CTRL);
}

void CanMaster_Stop(CanMaster *m, uint8_t node_id)
{
    uint8_t b[8];
    CanNode *n = find_node(m, node_id);
    if (!n) return;
    n->ctrl_active = 0u;   /* 停止周期下发, 让从机看门狗接管 */
    Motor_EncodeRpdo1(b, MOTOR_CMD_DISABLE, 0, 0, 0);
    tx_enqueue(m, CAN_COB(CAN_FUNC_RPDO1, node_id), b, 8, CAN_TX_PRIO_CTRL);
}

void CanMaster_SendNmt(CanMaster *m, uint8_t cmd, uint8_t node_id)
{
    uint8_t b[2];
    b[0] = cmd;
    b[1] = node_id;
    tx_enqueue(m, CAN_COB_NMT, b, 2, CAN_TX_PRIO_NMT);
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
    if (n->sdo_inflight) return -2;
    if (sdo_enqueue(m, node_id, 1u, index, sub, (const uint8_t *)data, len,
                    done, done_ctx) != 0) return -3;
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
        m->nodes[i].state     = CAN_NODE_OFFLINE;
        m->nodes[i].pos_mode  = CAN_POS_UNKNOWN;
        m->nodes[i].mode_probed = 0u;
    }
    return 0;
}

static void send_ctrl(CanMaster *m, CanNode *n, uint32_t now)
{
    uint8_t b[8];
    int32_t param = n->ctrl_target_mdeg;
    uint16_t period = n->cfg.ctrl_period_ms ? n->cfg.ctrl_period_ms : 10u;

    if (n->pos_mode != CAN_POS_CONT) param = Motor_WrapMdeg(param);

    Motor_EncodeRpdo1(b, MOTOR_CMD_SET_ANGLE, param, n->ctrl_seq++, 0);
    tx_enqueue(m, CAN_COB(CAN_FUNC_RPDO1, n->cfg.id), b, 8, CAN_TX_PRIO_CTRL);
    n->next_ctrl_ms = now + period;
}

void CanMaster_Task(CanMaster *m, uint32_t now_ms)
{
    CanFrame f;
    const CanPortStats *ps;
    uint8_t i;
    uint32_t now = now_ms ? now_ms : CanPort_TickMs();

    /* 1) 收帧 */
    while (CanPort_Poll(&m->port, &f)) on_frame(m, &f);

    /* 2) Bus-Off */
    ps = CanPort_GetStats(&m->port);
    if (ps) handle_busoff(m, ps->bus_off);

    /* 3) 每节点: 超时监管 + 模式握手 + 控制调度 */
    for (i = 0; i < m->node_count; i++) {
        CanNode *n = &m->nodes[i];
        uint16_t hb_to, fb_to;

        if (n->state == CAN_NODE_OP || n->state == CAN_NODE_BOOTUP ||
            n->state == CAN_NODE_PREOP) {
            hb_to = n->cfg.hb_timeout_ms ? n->cfg.hb_timeout_ms
                                         : (uint16_t)(n->cfg.hb_period_ms * 3u);
            if (n->cfg.hb_period_ms && hb_to &&
                (now - n->last_hb_ms) > hb_to) {
                n->ctrl_active = 0u;
                set_state(m, n, CAN_NODE_LOST);
            }

            fb_to = n->cfg.fb_timeout_ms ? n->cfg.fb_timeout_ms
                                         : (uint16_t)(n->cfg.fb_period_ms * 10u);
            if (n->cfg.fb_period_ms && fb_to && n->state == CAN_NODE_OP &&
                (now - n->last_fb_ms) > fb_to) {
                /* 反馈暂时中断: 只置告警, 不切断控制 —— 保持 RPDO1 下发,
                   链路恢复后自动续动 (避免一次丢帧就把控制永久停掉) */
                n->fb_stale = 1u;
                n->fb_lost_count++;
            }
        }

        /* 模式探测 (仅 OP 且无 SDO 在途) */
        if (n->state == CAN_NODE_OP && !n->mode_probed && !n->sdo_inflight) {
            probe_mode(m, n);
        }

        /* PDO 周期下发 */
        if (n->ctrl_active && n->state == CAN_NODE_OP &&
            (int32_t)(now - n->next_ctrl_ms) >= 0) {
            send_ctrl(m, n, now);
        }
    }

    /* 4) SDO 推进 (超时/重试) */
    sdo_task(m, now);

    /* 5) 排空 TX 队列 */
    tx_pump(m);
}
