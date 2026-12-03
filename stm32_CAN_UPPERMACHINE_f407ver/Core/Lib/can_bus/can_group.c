/**
 ******************************************************************************
 * @file    can_group.c
 * @brief   CAN v1.5 组同步 (阶段 1: GROUP_PTP)
 *
 * 状态机:
 *   IDLE → PREPARING (逐节点预装载 STAGE_SYNC)
 *        → 全部 READY → COMMIT → RUNNING
 *        → 全部 HOLDING → COMPLETE
 *   任一成员故障/反馈丢失/准备超时/运行超时 → GROUP_STOP + 单轴 STOP → FAULT
 ******************************************************************************
 */
#include "can_group.h"
#include "motor_profile.h"
#include "can_bus_port.h"
#include <string.h>
#include <math.h>

/* ========================================================================= */
/*  内部辅助                                                                  */
/* ========================================================================= */
static int32_t group_clamp_i32(int64_t v)
{
    if (v > (int64_t)INT32_MAX) return INT32_MAX;
    if (v < (int64_t)INT32_MIN) return INT32_MIN;
    return (int32_t)v;
}

static uint8_t member_bit(uint8_t i) { return (uint8_t)(1u << i); }
static uint8_t all_mask(const CanGroup *g) { return (uint8_t)((1u << g->count) - 1u); }

static CanNode *member_node(const CanGroup *g, uint8_t i)
{
    if (!g || !g->m || i >= g->count) return 0;
    return CanMaster_Find(g->m, g->members[i]);
}

static void group_fault_note(CanGroup *g, uint8_t source, uint8_t node, uint8_t ack)
{
    if (!g) return;
    g->fault_ctx_source = source;
    g->fault_ctx_node   = node;
    g->fault_ctx_ack    = ack;
    g->fault_ctx_valid  = 1u;
}

/* 记录一次组故障的首发上下文; 调用前 group_fault_note 可带节点/ACK 来源 */
static void group_fault_record(CanGroup *g, CanGroupStopReason reason, uint32_t now_ms)
{
    CanGroupFaultLog *l;
    uint8_t i;

    if (!g) return;
    l = &g->fault_log[g->fault_log_head];
    memset(l, 0, sizeof(*l));

    l->ms          = now_ms;
    l->seq         = g->seq;
    l->reason      = (uint8_t)reason;
    l->source      = g->fault_ctx_valid ? g->fault_ctx_source : 0u;
    l->node        = g->fault_ctx_valid ? g->fault_ctx_node   : 0u;
    l->ack         = g->fault_ctx_valid ? g->fault_ctx_ack    : 0xFFu;
    l->group_state = (uint8_t)g->state;
    l->sync_err    = g->sync_err_valid ? g->sync_err_mdeg : 0;

    for (i = 0; i < g->count; i++) {
        CanNode *n = member_node(g, i);
        if (!n) continue;
        if (i == 0u) l->pos0 = n->pos_cont_mdeg;
        if (i == 1u) l->pos1 = n->pos_cont_mdeg;
        /* 组级故障 (node=0) 用第一个成员做摘要, 避免日志全空 */
        if ((g->fault_ctx_node == 0u && i == 0u) ||
            (g->fault_ctx_valid && g->members[i] == g->fault_ctx_node)) {
            l->node_state  = (uint8_t)n->state;
            l->nmt_state   = (uint8_t)n->nmt_state;
            l->hb_stale    = n->hb_stale;
            l->hb_count    = n->hb_count;
            l->fault_code  = n->fault_code;
            l->status_word = n->status_word;
            l->hb_age_ms   = now_ms - n->last_hb_ms;
            l->fb_age_ms   = now_ms - n->last_fb_ms;
        }
    }

    g->fault_log_head = (uint8_t)((g->fault_log_head + 1u) % CAN_GROUP_FAULT_LOG_DEPTH);
    if (g->fault_log_count < CAN_GROUP_FAULT_LOG_DEPTH) g->fault_log_count++;
    g->fault_ctx_valid = 0u;
}

static bool node_ready_for_group(CanGroup *g, uint8_t i)
{
    CanNode *n = member_node(g, i);
    if (!n || !CanMaster_ConfigReady(n)) return false;
    if (n->nmt_state != CAN_NODE_OP) return false;      /* 真实 NMT 状态 */
    if (n->proto_ver < MOTOR_PROTO_V15) return false;
    /* 0x2111 仅作诊断; 能力以 v1.5 版本 + 0x2110 配置成功为准 */
    /* 0x4002 是 CAN 空闲超时: 组预装载帧会喂看门狗并自动清除, 允许启动 */
    if (n->fault_code != 0u && n->fault_code != MOTOR_FAULT_CAN_TIMEOUT) return false;
    if ((n->status_word & MOTOR_ST_FAULT) &&
        n->fault_code != MOTOR_FAULT_CAN_TIMEOUT) return false;
    if (!(n->status_word & MOTOR_ST_ENC_OK)) return false;     /* 闭环必须有编码器 */
    if (n->status_word & MOTOR_ST_GROUP_FAULT) return false;  /* 需 NMT Reset */
    if (n->status_word & MOTOR_ST_SYNC_ARMED) return false;   /* 仍有未提交预装载 */
    if (n->fb_stale) return false;                      /* 反馈必须新鲜 */
    if (n->mode_pending) return false;                  /* 显式 mode 写未 ACK */
    if (n->sdo_inflight) return false;                  /* 参数配置链仍在途 */
    if (g->stop_on_hb_stale && n->hb_stale) return false;
    if (!n->group_cfg_done || n->group_id != g->group_id) return false;
    return true;
}

/*
 * Real-fault check during startup confirmation. 0x4002 is control-reference/
 * link timeout and may wait only when it is explicitly proven transitional:
 * CAN-only fault source, CAN_ONLINE set, and a live master session. Any other
 * FAULT bit (including code=0/fault_reg=0 before EMCY) stops immediately.
 * Encoder loss, group latch and busoff also stop immediately.
 */
static uint8_t group_start_fault(const CanNode *n, uint32_t now_ms,
                                 CanGroupStopReason *why)
{
    if (!n) { *why = CAN_GROUP_STOP_LINK_LOST; return 1u; }
    if (n->nmt_state != CAN_NODE_OP) {
        *why = CAN_GROUP_STOP_LINK_LOST; return 1u;
    }
    if (n->status_word & MOTOR_ST_BUSOFF) {
        *why = CAN_GROUP_STOP_NODE_FAULT; return 1u;
    }
    if (n->status_word & MOTOR_ST_GROUP_FAULT) {
        *why = CAN_GROUP_STOP_NODE_FAULT; return 1u;
    }
    if (n->fault_code != 0u && n->fault_code != MOTOR_FAULT_CAN_TIMEOUT) {
        *why = CAN_GROUP_STOP_NODE_FAULT; return 1u;
    }
    if (n->fault_reg & (uint16_t)~MOTOR_FR_CAN) {
        *why = CAN_GROUP_STOP_NODE_FAULT; return 1u;
    }
    if (n->status_word & MOTOR_ST_FAULT) {
        uint8_t proven_can_timeout =
            (uint8_t)((n->fault_code == MOTOR_FAULT_CAN_TIMEOUT) &&
                      ((n->fault_reg & (uint16_t)~MOTOR_FR_CAN) == 0u) &&
                      (n->status_word & MOTOR_ST_CAN_ONLINE) &&
                      CanMaster_SessionOnline(n, now_ms));
        if (!proven_can_timeout) {
            *why = CAN_GROUP_STOP_NODE_FAULT; return 1u;
        }
        /* proven 0x4002 transition: may wait, but never counts as success */
    }
    if (!(n->status_word & MOTOR_ST_ENC_OK)) {
        *why = CAN_GROUP_STOP_NODE_FAULT; return 1u;
    }
    if (n->fb_stale) {
        *why = CAN_GROUP_STOP_FEEDBACK_LOST; return 1u;
    }
    return 0u;
}

static uint8_t group_members_start_health(CanGroup *g, uint32_t now_ms)
{
    uint8_t i;

    for (i = 0; i < g->count; i++) {
        CanNode *n = member_node(g, i);
        CanGroupStopReason why;

        if (group_start_fault(n, now_ms, &why)) {
            group_fault_note(g, CAN_GROUP_FAULT_SRC_TASK, n ? n->cfg.id : g->members[i],
                             (uint8_t)why);
            CanGroup_Stop(g, why, now_ms);
            return 0u;
        }
    }
    return 1u;
}

static void group_mode_done(void *ctx, uint8_t node, uint16_t index, uint8_t sub,
                            CanSdoResult res, const uint8_t *data, uint8_t len)
{
    CanGroup *g = (CanGroup *)ctx;
    CanNode *n;
    uint8_t i;

    (void)index; (void)sub; (void)data; (void)len;
    if (!g) return;
    for (i = 0; i < g->count; i++) if (g->members[i] == node) break;
    if (i >= g->count) return;

    if (res == CAN_SDO_OK) {
        n = CanMaster_Find(g->m, node);
        if (n) n->group_mode_done = 1u;
        g->cfg_mask |= member_bit(i);
    } else {
        /* 无法切 PTP: 组 PTP 不可用 */
        g->unsupported_mask |= member_bit(i);
        g->cfg_mask |= member_bit(i);
    }
}

static void group_sync_to_done(void *ctx, uint8_t node, uint16_t index, uint8_t sub,
                               CanSdoResult res, const uint8_t *data, uint8_t len)
{
    CanGroup *g = (CanGroup *)ctx;
    CanNode *n;
    uint8_t i, v;

    (void)index; (void)sub; (void)data; (void)len;
    if (!g) return;
    for (i = 0; i < g->count; i++) if (g->members[i] == node) break;
    if (i >= g->count) return;

    n = CanMaster_Find(g->m, node);
    if (!n) return;
    if (res != CAN_SDO_OK) {
        n->group_cfg_done = 0u;   /* 下次 Task 从 0x2110 重新配置 */
        return;
    }

    v = MOTOR_CMDMODE_PTP;
    if (CanMaster_SdoWrite(g->m, node, MOTOR_OD_CMD_MODE, 0, &v, 1,
                           group_mode_done, g) != 0) {
        n->group_cfg_done = 0u;
    }
}

static void group_cfg_done(void *ctx, uint8_t node, uint16_t index, uint8_t sub,
                           CanSdoResult res, const uint8_t *data, uint8_t len)
{
    CanGroup *g = (CanGroup *)ctx;
    CanNode *n;
    uint8_t i;

    (void)index; (void)sub; (void)data; (void)len;
    if (!g) return;
    for (i = 0; i < g->count; i++) if (g->members[i] == node) break;
    if (i >= g->count) return;

    if (res == CAN_SDO_OK) {
        uint16_t to = 5000u;   /* 预装载超时 > 主机 prepare 超时, 抗 STAGE/ACK 延迟 */
        n = CanMaster_Find(g->m, node);
        if (n) { n->group_id = g->group_id; n->group_cfg_done = 1u; n->group_mode_done = 0u; }
        if (CanMaster_SdoWrite(g->m, node, MOTOR_OD_GROUP_TIMEOUT, 0, &to, 2,
                               group_sync_to_done, g) != 0) {
            if (n) n->group_cfg_done = 0u;
        }
    } else {
        /* v1.3 / 不支持 0x2110: 标记不支持, 不再重试 */
        g->unsupported_mask |= member_bit(i);
        g->cfg_mask |= member_bit(i);
    }
}

/* ========================================================================= */
/*  公开 API                                                                  */
/* ========================================================================= */
bool CanGroup_Init(CanGroup *g, CanMaster *m, uint8_t group_id,
                   const uint8_t *member_ids, uint8_t count)
{
    if (!g || !m) return false;
    memset(g, 0, sizeof(*g));
    g->m = m;
    g->group_id = group_id;
    g->state = CAN_GROUP_IDLE;
    g->prepare_timeout_ms = 1000u;
    g->commit_timeout_ms = 1000u;
    g->startup_timeout_ms = 500u;
    g->commit_retry_ms = 20u;
    g->run_timeout_ms = 60000u;
    g->reset_timeout_ms = 1000u;
    g->reset_settle_ms = 400u;
    g->stop_on_hb_stale = 0u;     /* 默认: 心跳超时降级, TPDO1 新鲜则继续 */
    g->complete_tol_mdeg = 2000;  /* 2.0° 到位容差 (实测末端残差约 1°) */
    g->complete_vel_dps  = 50.0f; /* 低于此速度才认为停稳 */
    g->sync_err_limit_mdeg = 0;   /* 阶段 1 默认只记录不硬停 */
    return CanGroup_SetMembers(g, member_ids, count);
}

bool CanGroup_SetMembers(CanGroup *g, const uint8_t *member_ids, uint8_t count)
{
    uint8_t i, j;

    if (!g) return false;
    if (count > CAN_GROUP_MAX_MEMBERS) return false;
    if (g->state == CAN_GROUP_PREPARING || g->state == CAN_GROUP_COMMITTING ||
        g->state == CAN_GROUP_ARMED || g->state == CAN_GROUP_RUNNING) return false;
    if (g->state == CAN_GROUP_FAULT || g->fault_latched || g->reset_pending) return false;

    if (member_ids && count) {
        for (i = 0; i < count; i++) {
            if (member_ids[i] == 0u) return false;
            for (j = 0; j < i; j++) if (member_ids[j] == member_ids[i]) return false;
        }
    }

    g->count = count;
    for (i = 0; i < CAN_GROUP_MAX_MEMBERS; i++)
        g->members[i] = (i < count && member_ids) ? member_ids[i] : 0u;

    /* 重新组初始化: 强制重写 0x2110, 让从机清掉上一组的 pending/commit 残留 */
    for (i = 0; i < g->count; i++) {
        CanNode *n = CanMaster_Find(g->m, g->members[i]);
        if (n) { n->group_cfg_done = 0u; n->group_mode_done = 0u; }
    }

    memset(g->targets, 0, sizeof(g->targets));
    g->ready_mask = 0u;
    g->committed_mask = 0u;
    g->hb_stale_mask = 0u;
    g->cfg_mask = 0u;
    g->unsupported_mask = 0u;
    g->startup_pending = 0u;
    g->startup_deadline_ms = 0u;
    g->startup_commit_ms = 0u;
    memset(g->startup_fb_base, 0, sizeof(g->startup_fb_base));
    g->fault_latched = 0u;
    g->reset_pending = 0u;
    g->stop_reason = CAN_GROUP_STOP_NONE;
    g->state = CAN_GROUP_IDLE;
    /* 避免主站复位后 seq 从 1 重来, 与从机 last_commit_seq 冲突 */
    g->seq = (uint16_t)(CanPort_TickMs() & 0xFFFFu);
    if (g->seq == 0u) g->seq = 1u;
    g->sync_err_mdeg = 0;
    g->sync_err_valid = 0u;
    return true;
}

void CanGroup_Configure(CanGroup *g)
{
    uint8_t i;

    if (!g || !g->m || g->count == 0u) return;

    for (i = 0; i < g->count; i++) {
        uint8_t bit = member_bit(i);
        CanNode *n;
        uint8_t v;

        if (g->cfg_mask & bit) continue;
        n = member_node(g, i);
        if (!n || n->nmt_state != CAN_NODE_OP || !n->ver_probed) continue;

        if (n->proto_ver < MOTOR_PROTO_V15) {
            g->unsupported_mask |= bit;   /* v1.3 节点不能进 v1.5 组同步 */
            g->cfg_mask |= bit;
            continue;
        }
        if (n->group_cfg_done && n->group_id == g->group_id) {
            if (n->group_mode_done) {
                g->cfg_mask |= bit;
                continue;
            }
            {   /* 补写 PTP */
                uint8_t m = MOTOR_CMDMODE_PTP;
                (void)CanMaster_SdoWrite(g->m, g->members[i], MOTOR_OD_CMD_MODE, 0,
                                         &m, 1, group_mode_done, g);
            }
            continue;
        }

        v = g->group_id;
        if (CanMaster_SdoWrite(g->m, g->members[i], MOTOR_OD_GROUP_ID, 0,
                               &v, 1, group_cfg_done, g) != 0) {
            /* 节点 SDO 忙: 下一个 Task 再试 */
        }
    }
}

bool CanGroup_MovePTP(CanGroup *g, const int32_t *targets_mdeg, uint32_t now_ms)
{
    if (g && !CanMaster_SessionReady(g->m)) return false;
    uint8_t i;
    if (!g || !targets_mdeg || g->count == 0u) return false;
    if (g->state != CAN_GROUP_IDLE && g->state != CAN_GROUP_COMPLETE) return false;
    if (g->reset_pending || g->fault_latched || g->unsupported_mask) return false;
    if (g->cfg_mask != all_mask(g)) return false;
    for (i = 0u; i < g->count; i++) {
        if (!node_ready_for_group(g, i)) return false;
    }
    if (CanMaster_GroupAcquire(g->m, g->members, g->count) != 0) {
        g->stop_reason = CAN_GROUP_STOP_ACK_REJECTED;
        return false;
    }

    g->seq++;
    g->ready_mask = 0u;
    g->committed_mask = 0u;
    g->startup_pending = 0u;
    g->startup_deadline_ms = 0u;
    g->startup_commit_ms = 0u;
    memset(g->startup_fb_base, 0, sizeof(g->startup_fb_base));
    for (i = 0u; i < g->count; i++) g->targets[i] = targets_mdeg[i];
    g->state = CAN_GROUP_PREPARING;
    g->stop_reason = CAN_GROUP_STOP_NONE;
    g->deadline_ms = now_ms + g->prepare_timeout_ms;
    g->commit_tx_ms = now_ms;

    /* v1.5: 只预装载; READY 全到后广播 COMMIT, 从机才使能执行。 */
    for (i = 0u; i < g->count; i++) {
        if (CanMaster_StageTargetEx(g->m, g->members[i], g->targets[i], g->seq, 1u) != 0) {
            CanGroup_Stop(g, CAN_GROUP_STOP_ACK_REJECTED, now_ms);
            return false;
        }
    }
    return true;
}

bool CanGroup_MoveTurns(CanGroup *g, const float *turns, uint32_t now_ms)
{
    int32_t targets[CAN_GROUP_MAX_MEMBERS];
    uint8_t i;

    if (!g || !turns || g->count == 0u) return false;
    /* 先完整验证 (有限值/int32 范围), 任一非法则不产生任何 CAN 运动 */
    for (i = 0; i < g->count; i++) {
        CanNode *n = member_node(g, i);
        double tgt;
        if (!n || !n->have_pos) return false;
        if (!isfinite(turns[i])) return false;
        tgt = (double)n->pos_cont_mdeg +
              (double)turns[i] * (double)MOTOR_MDEG_PER_REV;
        if (tgt > (double)INT32_MAX || tgt < (double)INT32_MIN) return false;
        targets[i] = (int32_t)tgt;
    }
    return CanGroup_MovePTP(g, targets, now_ms);
}

void CanGroup_Stop(CanGroup *g, CanGroupStopReason reason, uint32_t now_ms)
{
    uint8_t i;

    if (!g || !g->m) return;

    CanMaster_CancelCommit(g->m, g->group_id, g->seq);

    {
        uint8_t is_fault = (uint8_t)(reason != CAN_GROUP_STOP_USER &&
                                     reason != CAN_GROUP_STOP_COMPLETE);
        if (is_fault) group_fault_record(g, reason, now_ms);

        /* 只有故障停才广播 GROUP_STOP (从机会锁存组故障);
           用户正常停车只发单轴 DISABLE, 主从都可直接回到 IDLE. */
        if (g->count && is_fault)
            (void)CanMaster_SendSync(g->m, g->group_id, g->seq, MOTOR_SYNC_GROUP_STOP);
        for (i = 0; i < g->count; i++)
            (void)CanMaster_StopEx(g->m, g->members[i], 1u);
        CanMaster_GroupRelease(g->m);

        g->stop_reason = reason;
        g->ready_mask = 0u;
        g->committed_mask = 0u;
        g->hb_stale_mask = 0u;
        g->reset_pending = 0u;
        g->startup_pending = 0u;
        g->startup_deadline_ms = 0u;
        if (!is_fault) {
            g->state = (reason == CAN_GROUP_STOP_COMPLETE) ? CAN_GROUP_COMPLETE : CAN_GROUP_IDLE;
            g->fault_latched = 0u;
        } else {
            g->state = CAN_GROUP_FAULT;
            g->fault_latched = 1u;
        }
    }
}

void CanGroup_Reset(CanGroup *g)
{
    uint8_t i;
    uint32_t now;

    if (!g) return;

    CanMaster_CancelCommit(g->m, g->group_id, g->seq);

    CanMaster_GroupRelease(g->m);
    g->ready_mask = 0u;
    g->committed_mask = 0u;
    g->hb_stale_mask = 0u;
    g->cfg_mask = 0u;
    g->unsupported_mask = 0u;
    g->startup_pending = 0u;
    g->startup_deadline_ms = 0u;
    g->sync_err_valid = 0u;
    g->sync_err_mdeg = 0;
    g->stop_reason = CAN_GROUP_STOP_NONE;
    g->seq++;

    if (!g->m || g->count == 0u) {
        g->state = CAN_GROUP_IDLE;
        g->fault_latched = 0u;
        g->reset_pending = 0u;
        return;
    }

    /* 可靠 GROUP_RESET: Reset 一次, 等 BOOTUP 确认后再 Start 一次;
       Task 内有界重试, 不再同一轮排 3 倍 NMT 碰运气. */
    now = CanPort_TickMs();
    for (i = 0; i < g->count; i++) {
        CanNode *n = member_node(g, i);
        if (n) { n->group_cfg_done = 0u; n->group_mode_done = 0u; }
    }
    for (i = 0; i < g->count; i++)
        (void)CanMaster_SendNmt(g->m, CAN_NMT_RESET_NODE, g->members[i]);
    g->reset_pending = 1u;
    g->reset_phase = 0u;
    g->reset_start_ms = now;
    g->reset_tx_ms = now;
    g->reset_deadline_ms = now + g->reset_timeout_ms;
    g->state = CAN_GROUP_FAULT;   /* 确认所有成员恢复前保持锁定 */
    g->fault_latched = 1u;
}

void CanGroup_OnSyncAck(CanGroup *g, CanNode *n, uint8_t group, uint16_t seq,
                        uint8_t status)
{
    uint8_t i;
    uint32_t now;

    if (!g || !n || g->count == 0u) return;
    if (group != g->group_id || seq != g->seq) return;

    now = CanPort_TickMs();

    /* 按节点号找成员位 */
    for (i = 0; i < g->count; i++) if (g->members[i] == n->cfg.id) break;
    if (i >= g->count) return;

    if (g->state == CAN_GROUP_PREPARING) {
        if (status == MOTOR_SYNC_ACK_REJECTED || status == MOTOR_SYNC_ACK_FAULT) {
            CanGroupStopReason why = (status == MOTOR_SYNC_ACK_FAULT)
                                   ? CAN_GROUP_STOP_NODE_FAULT : CAN_GROUP_STOP_ACK_REJECTED;
            /* 尚未开始运动: 只 ABORT 清 pending, 不锁从机组故障 */
            group_fault_note(g, CAN_GROUP_FAULT_SRC_ACK, n->cfg.id, status);
            group_fault_record(g, why, now);
            CanMaster_SendSync(g->m, g->group_id, g->seq, MOTOR_SYNC_ABORT);
            for (i = 0; i < g->count; i++)
                (void)CanMaster_StopEx(g->m, g->members[i], 1u);
            CanMaster_GroupRelease(g->m);
            g->ready_mask = 0u;
            g->fault_latched = (status == MOTOR_SYNC_ACK_FAULT) ? 1u : 0u;
            g->state = (status == MOTOR_SYNC_ACK_FAULT) ? CAN_GROUP_FAULT : CAN_GROUP_IDLE;
            g->stop_reason = why;
            return;
        }
        if (status != MOTOR_SYNC_ACK_READY) return;

        g->ready_mask |= member_bit(i);

        if (g->ready_mask == all_mask(g)) {
            /* all READY -> COMMIT; RUNNING still waits for post-commit feedback */
            CanMaster_SendSync(g->m, g->group_id, g->seq, MOTOR_SYNC_COMMIT);
            g->state = CAN_GROUP_COMMITTING;
            g->committed_mask = 0u;
            g->startup_pending = 0u;
            g->commit_tx_ms = now;
            g->deadline_ms = now + g->commit_timeout_ms;
        }
    } else if (g->state == CAN_GROUP_COMMITTING) {
        if (status == MOTOR_SYNC_ACK_FAULT) {
            group_fault_note(g, CAN_GROUP_FAULT_SRC_ACK, n->cfg.id, status);
            CanGroup_Stop(g, CAN_GROUP_STOP_NODE_FAULT, now);
            return;
        }
        if (status == MOTOR_SYNC_ACK_REJECTED) {
            group_fault_note(g, CAN_GROUP_FAULT_SRC_ACK, n->cfg.id, status);
            CanGroup_Stop(g, CAN_GROUP_STOP_ACK_REJECTED, now);
            return;
        }
        if (status != MOTOR_SYNC_ACK_COMMITTED && status != MOTOR_SYNC_ACK_DONE) return;

        g->committed_mask |= member_bit(i);
        if (g->committed_mask == all_mask(g) && !g->startup_pending) {
            CanMaster_CancelCommit(g->m, g->group_id, g->seq);
            /* initialize the confirmation window exactly once: duplicate
               COMMITTED ACKs must be idempotent and cannot extend the deadline */
            g->startup_pending = 1u;
            g->startup_commit_ms = now;
            g->startup_deadline_ms = now + g->startup_timeout_ms;
            g->deadline_ms = g->startup_deadline_ms;
            for (i = 0; i < g->count; i++) {
                CanNode *mn = member_node(g, i);
                g->startup_fb_base[i] = mn ? mn->tpdo1_count : 0u;
            }
        }
    } else if (g->state == CAN_GROUP_RUNNING) {
        if (status == MOTOR_SYNC_ACK_FAULT || status == MOTOR_SYNC_ACK_STOPPED) {
            group_fault_note(g, CAN_GROUP_FAULT_SRC_ACK, n->cfg.id, status);
            CanGroup_Stop(g, CAN_GROUP_STOP_NODE_FAULT, now);
        }
    }
}

void CanGroup_Task(CanGroup *g, uint32_t now_ms)
{
    if (g && !CanMaster_SessionReady(g->m) && !g->reset_pending) return;
    uint8_t i;
    uint8_t all_in_pos = 1u;

    if (!g || !g->m || g->count == 0u) return;

    /* 可靠 GROUP_RESET: 每次 NMT Reset+Start 后等 settle, 再确认成员 OP 且 GROUP_FAULT 清;
       未清则重发, 总超时后进入 RESET_TIMEOUT 锁定 */
    if (g->reset_pending) {
        if ((int32_t)(now_ms - g->reset_tx_ms) >= (int32_t)g->reset_settle_ms) {
            uint8_t all_confirmed = 1u;

            for (i = 0; i < g->count; i++) {
                CanNode *n = member_node(g, i);
                if (!n) { all_confirmed = 0u; break; }

                if (g->reset_phase == 0u) {
                    /* 等 Reset 生效: 收到本阶段之后的心跳且处于 BOOTUP/PREOP */
                    if ((int32_t)(n->last_hb_ms - g->reset_start_ms) < 0 ||
                        (n->nmt_state != CAN_NODE_BOOTUP &&
                         n->nmt_state != CAN_NODE_PREOP)) {
                        all_confirmed = 0u;
                        break;
                    }
                } else {
                    /* 等 Start 生效: OP + 新鲜反馈 + 无组故障 */
                    if (n->nmt_state != CAN_NODE_OP || n->fb_stale ||
                        (int32_t)(n->last_fb_ms - g->reset_start_ms) < 0 ||
                        (n->status_word & MOTOR_ST_GROUP_FAULT)) {
                        all_confirmed = 0u;
                        break;
                    }
                }
            }

            if (all_confirmed && g->reset_phase == 0u) {
                /* Reset 已确认: 发一次 Start, 进入 Start 确认阶段 */
                for (i = 0; i < g->count; i++)
                    (void)CanMaster_SendNmt(g->m, CAN_NMT_START, g->members[i]);
                g->reset_phase = 1u;
                g->reset_start_ms = now_ms;
                g->reset_tx_ms = now_ms;
                g->reset_deadline_ms = now_ms + g->reset_timeout_ms;
            } else if (all_confirmed) {
                /* Reset+Start 均已确认: 清主站旧故障缓存, 回到可用状态 */
                for (i = 0; i < g->count; i++) {
                    CanNode *n = member_node(g, i);
                    if (n) { n->fault_code = 0u; n->fault_reg = 0u; }
                }
                g->reset_pending = 0u;
                g->reset_phase = 0u;
                g->state = CAN_GROUP_IDLE;
                g->fault_latched = 0u;
                g->stop_reason = CAN_GROUP_STOP_NONE;
                g->cfg_mask = 0u;
            } else if ((int32_t)(now_ms - g->reset_deadline_ms) >= 0) {
                group_fault_note(g, CAN_GROUP_FAULT_SRC_RESET, 0u, 0xFFu);
                group_fault_record(g, CAN_GROUP_STOP_RESET_TIMEOUT, now_ms);
                g->reset_pending = 0u;
                g->reset_phase = 0u;
                g->state = CAN_GROUP_FAULT;
                g->fault_latched = 1u;
                g->stop_reason = CAN_GROUP_STOP_RESET_TIMEOUT;
            } else {
                /* 有界重试当前阶段, 不提前跳到 Start */
                for (i = 0; i < g->count; i++) {
                    if (g->reset_phase == 0u)
                        (void)CanMaster_SendNmt(g->m, CAN_NMT_RESET_NODE, g->members[i]);
                    else
                        (void)CanMaster_SendNmt(g->m, CAN_NMT_START, g->members[i]);
                }
                g->reset_tx_ms = now_ms;
            }
        }
        return;
    }

    /* 节点重启后 group_cfg_done 被清, 允许重新配置 */
    for (i = 0; i < g->count; i++) {
        CanNode *n = member_node(g, i);
        if ((g->cfg_mask & member_bit(i)) && n && !n->group_cfg_done) {
            g->cfg_mask &= (uint8_t)~member_bit(i);
        }
    }

    if (g->state == CAN_GROUP_IDLE || g->state == CAN_GROUP_COMPLETE) {
        if (g->cfg_mask != all_mask(g)) CanGroup_Configure(g);
    }

    if (g->state == CAN_GROUP_PREPARING) {
        /* STAGE sent: bounded retry for members without READY, keep checking faults */
        if ((int32_t)(now_ms - g->deadline_ms) >= 0) {
            group_fault_note(g, CAN_GROUP_FAULT_SRC_TASK, 0u, 0xFFu);
            CanGroup_Stop(g, CAN_GROUP_STOP_PREPARE_TIMEOUT, now_ms);
            return;
        }
        if (!group_members_start_health(g, now_ms)) return;
        if ((int32_t)(now_ms - g->commit_tx_ms) >= (int32_t)g->commit_retry_ms) {
            for (i = 0; i < g->count; i++) {
                if (!(g->ready_mask & member_bit(i)))
                    (void)CanMaster_StageTargetEx(g->m, g->members[i],
                                                  g->targets[i], g->seq, 1u);
            }
            g->commit_tx_ms = now_ms;
        }
        return;
    }

    if (g->state == CAN_GROUP_COMMITTING || g->state == CAN_GROUP_RUNNING) {
        for (i = 0; i < g->count; i++) {
            CanNode *n = member_node(g, i);
            if (n) {
                n->ctrl_active = 1u;
                n->have_sent = 0u;
                /* 组自己的 STAGE/COMMIT 流程之外, 任何旧 ctrl_pending 都不许
                   变成单轴 SET_ANGLE 破坏同步 */
                n->ctrl_pending = 0u;
                n->ctrl_repeat = 0u;
                n->pid_off_cnt = 0u;
            }
        }
    }

    if (g->state == CAN_GROUP_COMMITTING) {
        if (g->startup_pending) {
            uint8_t all_healthy = 1u;

            if ((int32_t)(now_ms - g->startup_deadline_ms) >= 0) {
                group_fault_note(g, CAN_GROUP_FAULT_SRC_TASK, 0u, 0xFFu);
                CanGroup_Stop(g, CAN_GROUP_STOP_STARTUP_TIMEOUT, now_ms);
                return;
            }
            if (!group_members_start_health(g, now_ms)) return;

            for (i = 0; i < g->count; i++) {
                CanNode *n = member_node(g, i);
                uint8_t new_sample;
                if (!n) { all_healthy = 0u; break; }
                new_sample = (uint8_t)((n->tpdo1_count != g->startup_fb_base[i]) &&
                                       ((int32_t)(n->last_fb_ms - g->startup_commit_ms) > 0));
                if (!new_sample) {
                    /* old/pre-commit sample: wait, never treat as runtime proof */
                    all_healthy = 0u;
                    continue;
                }
                if (n->status_word & MOTOR_ST_SYNC_ARMED) {
                    /* new but still preloaded: not RUNNING proof, bounded wait */
                    all_healthy = 0u;
                    continue;
                }
                if (n->status_word & MOTOR_ST_FAULT) {
                    /* only proven 0x4002 transition reaches here; wait for clear */
                    all_healthy = 0u;
                    continue;
                }
                if ((n->status_word & (MOTOR_ST_ENABLED | MOTOR_ST_PID_ACTIVE |
                                       MOTOR_ST_ENC_OK)) !=
                    (MOTOR_ST_ENABLED | MOTOR_ST_PID_ACTIVE | MOTOR_ST_ENC_OK)) {
                    /* unarmed new sample without closed-loop health is a real loss */
                    group_fault_note(g, CAN_GROUP_FAULT_SRC_TASK, n->cfg.id, 0xFFu);
                    CanGroup_Stop(g, CAN_GROUP_STOP_NODE_FAULT, now_ms);
                    return;
                }
                /* new, unarmed, enabled/PID/ENC, no FAULT: runtime proof */
            }
            if (all_healthy) {
                g->startup_pending = 0u;
                g->state = CAN_GROUP_RUNNING;
                g->commit_ms = now_ms;
                g->deadline_ms = now_ms + g->run_timeout_ms;
            }
            return;
        }

        if (!group_members_start_health(g, now_ms)) return;
        if ((int32_t)(now_ms - g->deadline_ms) >= 0) {
            group_fault_note(g, CAN_GROUP_FAULT_SRC_TASK, 0u, 0xFFu);
            CanGroup_Stop(g, CAN_GROUP_STOP_COMMIT_TIMEOUT, now_ms);
        } else if ((int32_t)(now_ms - g->commit_tx_ms) >= (int32_t)g->commit_retry_ms) {
            CanMaster_SendSync(g->m, g->group_id, g->seq, MOTOR_SYNC_COMMIT);
            g->commit_tx_ms = now_ms;
        }
        return;
    }

    if (g->state != CAN_GROUP_RUNNING) return;

    if ((int32_t)(now_ms - g->deadline_ms) >= 0) {
        CanGroup_Stop(g, CAN_GROUP_STOP_RUN_TIMEOUT, now_ms);
        return;
    }

    /* 成员健康 + 完成判定 */
    g->hb_stale_mask = 0u;
    for (i = 0; i < g->count; i++) {
        CanNode *n = member_node(g, i);

        if (!n || n->nmt_state != CAN_NODE_OP) {
            group_fault_note(g, CAN_GROUP_FAULT_SRC_TASK, g->members[i], 0xFFu);
            CanGroup_Stop(g, CAN_GROUP_STOP_LINK_LOST, now_ms);
            return;
        }
        if (n->fault_code != 0u && n->fault_code != MOTOR_FAULT_CAN_TIMEOUT) {
            group_fault_note(g, CAN_GROUP_FAULT_SRC_TASK, n->cfg.id, 0xFFu);
            CanGroup_Stop(g, CAN_GROUP_STOP_NODE_FAULT, now_ms);
            return;
        }
        /* 不仅看 0x4002 文本: RUNNING 期间必须确有使能/PID/编码器健康 */
        if ((n->status_word & MOTOR_ST_FAULT) &&
            n->fault_code != MOTOR_FAULT_CAN_TIMEOUT) {
            group_fault_note(g, CAN_GROUP_FAULT_SRC_TASK, n->cfg.id, 0xFFu);
            CanGroup_Stop(g, CAN_GROUP_STOP_NODE_FAULT, now_ms);
            return;
        }
        if (!(n->status_word & MOTOR_ST_ENABLED) ||
            !(n->status_word & MOTOR_ST_PID_ACTIVE) ||
            !(n->status_word & MOTOR_ST_ENC_OK)) {
            group_fault_note(g, CAN_GROUP_FAULT_SRC_TASK, n->cfg.id, 0xFFu);
            CanGroup_Stop(g, CAN_GROUP_STOP_NODE_FAULT, now_ms);
            return;
        }
        if (n->status_word & MOTOR_ST_GROUP_FAULT) {
            group_fault_note(g, CAN_GROUP_FAULT_SRC_TASK, n->cfg.id, 0xFFu);
            CanGroup_Stop(g, CAN_GROUP_STOP_NODE_FAULT, now_ms);
            return;
        }
        if (n->fb_stale) {
            group_fault_note(g, CAN_GROUP_FAULT_SRC_TASK, n->cfg.id, 0xFFu);
            CanGroup_Stop(g, CAN_GROUP_STOP_FEEDBACK_LOST, now_ms);
            return;
        }
        if (n->hb_stale) {
            g->hb_stale_mask |= member_bit(i);
            if (g->stop_on_hb_stale) {
                group_fault_note(g, CAN_GROUP_FAULT_SRC_TASK, n->cfg.id, 0xFFu);
                CanGroup_Stop(g, CAN_GROUP_STOP_HEARTBEAT_LOST, now_ms);
                return;
            }
        }

        {   /* 按目标误差 + 速度判定到位 (不强制 PID 进 HOLDING) */
            int64_t err64 = (int64_t)g->targets[i] - (int64_t)n->pos_cont_mdeg;
            if (err64 < 0) err64 = -err64;
            if (err64 > (int64_t)g->complete_tol_mdeg ||
                n->vel_dps >  g->complete_vel_dps ||
                n->vel_dps < -g->complete_vel_dps) {
                all_in_pos = 0u;
            }
        }
    }

    /* 同步误差: 阶段 1 只记录两成员的角度差 (未做机械坐标换算) */
    if (g->count == 2u) {
        CanNode *a = member_node(g, 0);
        CanNode *b = member_node(g, 1);
        if (a && b && a->have_pos && b->have_pos) {
            int64_t diff = (int64_t)a->pos_cont_mdeg - (int64_t)b->pos_cont_mdeg;
            g->sync_err_mdeg = group_clamp_i32(diff);
            g->sync_err_valid = 1u;
            if (g->sync_err_limit_mdeg > 0 &&
                (diff > (int64_t)g->sync_err_limit_mdeg ||
                 diff < -(int64_t)g->sync_err_limit_mdeg)) {
                group_fault_note(g, CAN_GROUP_FAULT_SRC_TASK, 0u, 0xFFu);
                CanGroup_Stop(g, CAN_GROUP_STOP_SYNC_ERROR, now_ms);
                return;
            }
        }
    }

    if (all_in_pos && (int32_t)(now_ms - g->commit_ms) > 200) {
        g->state = CAN_GROUP_COMPLETE;
        g->stop_reason = CAN_GROUP_STOP_COMPLETE;
        g->fault_latched = 0u;
        /* Group STAGE/COMMIT owns its own transmission evidence. It leaves
         * have_sent=0, which is not an unsent manual command after COMPLETE.
         * Retire the host intent; the slave remains in closed-loop hold and
         * the shared bus FEED continues independently. */
        for (i = 0u; i < g->count; i++) {
            CanNode *n = member_node(g, i);
            if (n) n->ctrl_active = 0u;
        }
        CanMaster_GroupRelease(g->m);   /* COMPLETE 后恢复单轴命令 */
        return;
    }

    if ((int32_t)(now_ms - g->deadline_ms) >= 0) {
        group_fault_note(g, CAN_GROUP_FAULT_SRC_TASK, 0u, 0xFFu);
        CanGroup_Stop(g, CAN_GROUP_STOP_RUN_TIMEOUT, now_ms);
    }
}

const char *CanGroup_StateStr(CanGroupState s)
{
    switch (s) {
    case CAN_GROUP_IDLE:       return "IDLE";
    case CAN_GROUP_CONFIG:     return "CONFIG";
    case CAN_GROUP_PREPARING:  return "PREPARING";
    case CAN_GROUP_COMMITTING: return "COMMITTING";
    case CAN_GROUP_ARMED:      return "ARMED";
    case CAN_GROUP_RUNNING:   return "RUNNING";
    case CAN_GROUP_COMPLETE:  return "COMPLETE";
    case CAN_GROUP_FAULT:     return "FAULT";
    default:                  return "?";
    }
}

const char *CanGroup_FaultSrcStr(uint8_t source)
{
    switch (source) {
    case CAN_GROUP_FAULT_SRC_TASK:  return "TASK";
    case CAN_GROUP_FAULT_SRC_ACK:   return "ACK";
    case CAN_GROUP_FAULT_SRC_RESET: return "RESET";
    case CAN_GROUP_FAULT_SRC_USER:  return "USER";
    default:                        return "GROUP";
    }
}

const char *CanGroup_StopStr(CanGroupStopReason r)
{
    switch (r) {
    case CAN_GROUP_STOP_NONE:            return "NONE";
    case CAN_GROUP_STOP_USER:            return "USER";
    case CAN_GROUP_STOP_PREPARE_TIMEOUT: return "PREP_TIMEOUT";
    case CAN_GROUP_STOP_COMMIT_TIMEOUT:  return "COMMIT_TIMEOUT";
    case CAN_GROUP_STOP_STARTUP_TIMEOUT: return "STARTUP_TIMEOUT";
    case CAN_GROUP_STOP_RESET_TIMEOUT:   return "RESET_TIMEOUT";
    case CAN_GROUP_STOP_ACK_REJECTED:    return "ACK_REJECTED";
    case CAN_GROUP_STOP_NODE_FAULT:      return "NODE_FAULT";
    case CAN_GROUP_STOP_LINK_LOST:       return "LINK_LOST";
    case CAN_GROUP_STOP_HEARTBEAT_LOST:  return "HB_LOST";
    case CAN_GROUP_STOP_FEEDBACK_LOST:   return "FB_LOST";
    case CAN_GROUP_STOP_RUN_TIMEOUT:     return "RUN_TIMEOUT";
    case CAN_GROUP_STOP_SYNC_ERROR:      return "SYNC_ERROR";
    case CAN_GROUP_STOP_COMPLETE:        return "COMPLETE";
    default:                             return "?";
    }
}
