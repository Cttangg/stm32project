/**
 ******************************************************************************
 * @file    can.c
 * @brief   CAN 底层驱动实现 (STM32F1 bxCAN, 500kbps)
 *
 * 接收: ISR → 软件环形队列 (单生产者/单消费者).
 * 发送: 软件有界优先队列 → 主循环写入空闲邮箱 → TX 完成/中止回调确认.
 *       返回“入队成功”不等于线上送达; HB/TPDO/EMCY 的周期推进由上层
 *       依据 CAN_TxDoneCount() 确认. 关键帧可在队满时驱逐低优先级旧项.
 ******************************************************************************
 */
#include "can.h"
#include <string.h>

extern CAN_HandleTypeDef hcan;

/* ========================================================================= */
/*  RX 环形队列 (ISR 生产者 / 主循环消费者)                                    */
/* ========================================================================= */
static CAN_Frame        g_rx[CAN_RX_RING_SIZE];
static volatile uint16_t g_rx_head = 0;
static volatile uint16_t g_rx_tail = 0;
static CAN_Stats        g_stats;
static uint8_t          g_node = 1;

static void rx_push(uint32_t id, uint8_t dlc, const uint8_t *d) {
    uint16_t next = (uint16_t)((g_rx_head + 1u) % CAN_RX_RING_SIZE);
    if (next == g_rx_tail) { g_stats.rx_dropped++; return; }
    g_rx[g_rx_head].id   = id;
    g_rx[g_rx_head].dlc  = dlc;
    memcpy(g_rx[g_rx_head].data, d, (dlc > 8u) ? 8u : dlc);
    g_rx[g_rx_head].tick = HAL_GetTick();
    __DMB();
    g_rx_head = next;
    g_stats.rx_frames++;
}

/* ========================================================================= */
/*  TX 优先队列 + 邮箱完成跟踪                                                 */
/* ========================================================================= */
typedef struct {
    uint32_t id;
    uint8_t  len;
    uint8_t  prio;
    uint8_t  tag;
    uint8_t  retry;      /* 本事务已重入队次数, 随帧保存 */
    uint8_t  data[8];
} CanTxItem;

typedef struct {
    uint8_t   used;
    uint8_t   tag;
    uint32_t  enq_ms;
    CanTxItem item;
} CanTxSlot;

static CanTxItem        g_txq[CAN_TX_RING_SIZE];
static uint8_t          g_tx_head = 0;   /* 下一个写入位置 */
static uint8_t          g_tx_count = 0;
static CanTxSlot        g_slots[3];
static volatile uint32_t g_tx_done[CAN_TXTAG_COUNT];

static uint32_t can_lock(void) {
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    return primask;
}
static void can_unlock(uint32_t primask) {
    if (!primask) __enable_irq();
}

static CanTxItem *tx_at(uint8_t i) {
    return &g_txq[(uint8_t)((g_tx_head + CAN_TX_RING_SIZE - g_tx_count + i)
                            % CAN_TX_RING_SIZE)];
}

static void tx_remove_at(uint8_t idx) {
    uint8_t i;
    for (i = idx; i + 1u < g_tx_count; i++) {
        *tx_at(i) = *tx_at(i + 1u);
    }
    g_tx_head = (uint8_t)((g_tx_head + CAN_TX_RING_SIZE - 1u) % CAN_TX_RING_SIZE);
    g_tx_count--;
}

static int tx_enqueue_item(const CanTxItem *it, uint8_t coalesce, uint8_t evictable) {
    uint8_t i;
    uint32_t primask = can_lock();

    /* 周期帧合并: 同 tag 在队列中尚未发出时只保留最新值 */
    if (coalesce && it->tag != CAN_TXTAG_NONE) {
        for (i = 0; i < g_tx_count; i++) {
            CanTxItem *q = tx_at(i);
            if (q->tag == it->tag) {
                *q = *it;
                can_unlock(primask);
                return CAN_OK;
            }
        }
    }

    if (g_tx_count >= CAN_TX_RING_SIZE) {
        if (evictable) {
            /* 驱逐优先级最低的最旧项 (同等优先级取最早) */
            uint8_t victim = 0xFFu, best = 0u;
            for (i = 0; i < g_tx_count; i++) {
                uint8_t p = tx_at(i)->prio;
                if (victim == 0xFFu || p > best) { victim = i; best = p; }
            }
            if (victim != 0xFFu && best > it->prio) {
                tx_remove_at(victim);
                g_stats.tx_dropped++;
            }
        }
        if (g_tx_count >= CAN_TX_RING_SIZE) {
            g_stats.tx_fail++;
            can_unlock(primask);
            return CAN_ERR_TX;
        }
    }

    *tx_at(g_tx_count) = *it;
    g_tx_head = (uint8_t)((g_tx_head + 1u) % CAN_TX_RING_SIZE);
    g_tx_count++;
    can_unlock(primask);
    return CAN_OK;
}

CAN_Status CAN_SendPrio(uint32_t id, const uint8_t *data, uint8_t len,
                        uint8_t prio, uint8_t tag) {
    CanTxItem it;
    uint8_t coalesce;

    if (len > 8u) return CAN_ERR_PARAM;
    memset(&it, 0, sizeof(it));
    it.id = id & 0x7FFu;
    it.len = len;
    it.prio = prio;
    it.tag = tag;
    if (data) memcpy(it.data, data, len);

    coalesce = (uint8_t)(tag == CAN_TXTAG_HB || tag == CAN_TXTAG_TPDO1 ||
                         tag == CAN_TXTAG_TPDO2 || tag == CAN_TXTAG_EMCY);
    return (tx_enqueue_item(&it, coalesce, (uint8_t)(prio == CAN_TXPRIO_CRITICAL))
            == CAN_OK) ? CAN_OK : CAN_ERR_TX;
}

CAN_Status CAN_Send(uint32_t id, const uint8_t *data, uint8_t len) {
    return CAN_SendPrio(id, data, len, CAN_TXPRIO_TPDO, CAN_TXTAG_NONE);
}

static void tx_slot_clear(uint8_t mb) {
    g_slots[mb].used = 0u;
}

/* HAL_CAN_AddTxMessage 返回的是 CAN_TX_MAILBOX0/1/2 位掩码(1/2/4), 不是索引 */
static uint8_t tx_mb_index(uint32_t mb_mask) {
    if (mb_mask & CAN_TX_MAILBOX0) return 0u;
    if (mb_mask & CAN_TX_MAILBOX1) return 1u;
    if (mb_mask & CAN_TX_MAILBOX2) return 2u;
    return 0xFFu;
}

uint8_t CAN_TxPending(uint8_t tag) {
    uint8_t i;
    uint8_t pending = 0u;
    uint32_t primask = can_lock();
    for (i = 0; i < g_tx_count; i++) {
        if (tx_at(i)->tag == tag) { pending = 1u; break; }
    }
    if (!pending) {
        for (i = 0; i < 3u; i++) {
            if (g_slots[i].used && g_slots[i].tag == tag) { pending = 1u; break; }
        }
    }
    can_unlock(primask);
    return pending;
}

uint32_t CAN_TxDoneCount(uint8_t tag) {
    return (tag < CAN_TXTAG_COUNT) ? g_tx_done[tag] : 0u;
}

void CAN_TxTask(void) {
    uint32_t primask;
    uint8_t i;

    while (HAL_CAN_GetTxMailboxesFreeLevel(&hcan) > 0u) {
        CanTxItem it;
        CAN_TxHeaderTypeDef hdr;
        uint32_t mb = 0;
        uint8_t best = 0xFFu, best_prio = 0xFFu;
        uint8_t idx;

        primask = can_lock();
        if (g_tx_count == 0u) { can_unlock(primask); return; }
        for (i = 0; i < g_tx_count; i++) {
            uint8_t p = tx_at(i)->prio;
            if (p < best_prio) { best = i; best_prio = p; }
        }
        it = *tx_at(best);
        tx_remove_at(best);
        can_unlock(primask);

        memset(&hdr, 0, sizeof(hdr));
        hdr.StdId = it.id & 0x7FFu;
        hdr.ExtId = 0;
        hdr.IDE   = CAN_ID_STD;
        hdr.RTR   = CAN_RTR_DATA;
        hdr.DLC   = it.len;
        hdr.TransmitGlobalTime = DISABLE;

        /* AddTxMessage 会使能邮箱, 完成中断可能在返回前挂起/触发;
           槽元数据必须与提交处于同一短临界区, 否则完成回调看不到归属. */
        primask = can_lock();
        if (HAL_CAN_AddTxMessage(&hcan, &hdr, it.data, &mb) != HAL_OK) {
            can_unlock(primask);
            /* 邮箱状态变化: 放回队首等待下次; 不计为线上失败 */
            (void)tx_enqueue_item(&it, 0u, 0u);
            g_stats.tx_fail++;
            return;
        }

        idx = tx_mb_index(mb);
        if (idx < 3u) {
            g_slots[idx].used   = 1u;
            g_slots[idx].tag    = it.tag;
            g_slots[idx].enq_ms = HAL_GetTick();
            g_slots[idx].item   = it;
        }
        can_unlock(primask);
        if (idx < 3u) g_stats.tx_frames++;
        else          g_stats.tx_fail++;
    }
}

static void tx_requeue_slot(uint8_t mb) {
    uint32_t primask = can_lock();
    CanTxSlot *s = &g_slots[mb];
    if (s->used && s->item.retry < CAN_TX_MAX_RETRY) {
        CanTxItem it = s->item;
        it.retry++;                 /* 预算随事务保存, TxTask 不会清零 */
        tx_slot_clear(mb);
        can_unlock(primask);
        if (tx_enqueue_item(&it, 0u, 1u) == CAN_OK) g_stats.tx_retry++;
        else                                      g_stats.tx_dropped++;
        return;
    }
    tx_slot_clear(mb);
    can_unlock(primask);
    g_stats.tx_dropped++;
}

void CAN_TxWatchdog(uint32_t now_ms) {
    uint8_t i;
    uint32_t primask = can_lock();
    for (i = 0; i < 3u; i++) {
        if (g_slots[i].used &&
            (uint32_t)(now_ms - g_slots[i].enq_ms) > 100u) {
            if (HAL_CAN_AbortTxRequest(&hcan, (1u << i)) == HAL_OK) {
                /* 中止回调会重新入队或丢弃; 不在主循环重复处理 */
                g_stats.tx_stuck_abort++;
            } else {
                /* 邮箱已不处于请求状态: 清理陈旧记录, 防止永久卡死 */
                tx_slot_clear(i);
            }
        }
    }
    can_unlock(primask);
}

void CAN_TxCancel(uint8_t tag_mask) {
    uint8_t i;
    uint32_t primask = can_lock();

    i = 0;
    while (i < g_tx_count) {
        CanTxItem *q = tx_at(i);
        if (q->tag < CAN_TXTAG_COUNT &&
            (tag_mask & (uint8_t)(1u << q->tag))) {
            tx_remove_at(i);
            g_stats.tx_dropped++;
        } else {
            i++;
        }
    }
    for (i = 0; i < 3u; i++) {
        if (g_slots[i].used && g_slots[i].tag < CAN_TXTAG_COUNT &&
            (tag_mask & (uint8_t)(1u << g_slots[i].tag))) {
            (void)HAL_CAN_AbortTxRequest(&hcan, (1u << i));
            tx_slot_clear(i);
            g_stats.tx_dropped++;
        }
    }
    can_unlock(primask);
}

void CAN_TxAbortAll(void) {
    uint8_t i;
    uint32_t primask = can_lock();

    for (i = 0; i < 3u; i++) {
        (void)HAL_CAN_AbortTxRequest(&hcan, (1u << i));
        tx_slot_clear(i);
    }
    if (g_tx_count) g_stats.tx_dropped += g_tx_count;
    g_tx_head = 0u;
    g_tx_count = 0u;
    can_unlock(primask);
}

/* ========================================================================= */
/*  硬件过滤: 一个 bank 精确匹配一个标准 ID                                    */
/* ========================================================================= */
static CAN_Status can_filter_id(uint8_t bank, uint32_t id) {
    CAN_FilterTypeDef f;
    memset(&f, 0, sizeof(f));
    f.FilterIdHigh         = (uint16_t)((id & 0x7FFu) << 5);
    f.FilterIdLow          = 0x0000;
    f.FilterMaskIdHigh     = (uint16_t)(0x7FFu << 5);   /* 11 位 STID 全匹配 */
    f.FilterMaskIdLow      = 0x0000;
    f.FilterFIFOAssignment = CAN_FILTER_FIFO0;
    f.FilterBank           = bank;
    f.FilterMode           = CAN_FILTERMODE_IDMASK;
    f.FilterScale          = CAN_FILTERSCALE_32BIT;
    f.FilterActivation     = CAN_FILTER_ENABLE;
    f.SlaveStartFilterBank = 0;
    return (HAL_CAN_ConfigFilter(&hcan, &f) == HAL_OK) ? CAN_OK : CAN_ERR_INIT;
}

/* 接收: NMT(0x000) SYNC(0x080) RPDO1(0x200+n) RPDO2(0x300+n) SDO请求(0x600+n) */
static CAN_Status can_config_filters(uint8_t node) {
    uint32_t ids[5];
    uint8_t  i;
    ids[0] = 0x000u;
    ids[1] = 0x080u;
    ids[2] = 0x200u | (node & 0x7Fu);
    ids[3] = 0x300u | (node & 0x7Fu);
    ids[4] = 0x600u | (node & 0x7Fu);
    for (i = 0; i < 5u; i++) {
        if (can_filter_id(i, ids[i]) != CAN_OK) return CAN_ERR_INIT;
    }
    return CAN_OK;
}

/* ========================================================================= */
/*  公开 API                                                                  */
/* ========================================================================= */
CAN_Status CAN_Init(uint8_t node_id) {
    uint8_t i;

    g_node = node_id & 0x7Fu;
    memset(&g_stats, 0, sizeof(g_stats));
    g_rx_head = g_rx_tail = 0;
    g_tx_head = g_tx_count = 0;
    for (i = 0; i < 3u; i++) tx_slot_clear(i);
    for (i = 0; i < CAN_TXTAG_COUNT; i++) g_tx_done[i] = 0u;

    /* 500kbps: 36MHz / (9 × (1+6+1)) = 500000 */
    hcan.Instance             = CAN1;
    hcan.Init.Prescaler       = 9;
    hcan.Init.Mode            = CAN_MODE_NORMAL;
    hcan.Init.SyncJumpWidth   = CAN_SJW_1TQ;
    hcan.Init.TimeSeg1        = CAN_BS1_6TQ;
    hcan.Init.TimeSeg2        = CAN_BS2_1TQ;
    hcan.Init.TimeTriggeredMode = DISABLE;
    hcan.Init.AutoBusOff      = ENABLE;    /* 硬件自动恢复 Bus-Off */
    hcan.Init.AutoWakeUp      = DISABLE;
    hcan.Init.AutoRetransmission = ENABLE; /* 硬件重传 + 邮箱超时中止 */
    hcan.Init.ReceiveFifoLocked  = DISABLE;
    hcan.Init.TransmitFifoPriority = DISABLE;

    if (HAL_CAN_Init(&hcan) != HAL_OK)            return CAN_ERR_INIT;
    if (can_config_filters(g_node) != CAN_OK)     return CAN_ERR_INIT;
    if (HAL_CAN_Start(&hcan) != HAL_OK)           return CAN_ERR_INIT;
    if (HAL_CAN_ActivateNotification(&hcan,
            CAN_IT_RX_FIFO0_MSG_PENDING | CAN_IT_TX_MAILBOX_EMPTY |
            CAN_IT_BUSOFF | CAN_IT_ERROR_WARNING | CAN_IT_ERROR_PASSIVE |
            CAN_IT_LAST_ERROR_CODE) != HAL_OK)    return CAN_ERR_INIT;

    HAL_NVIC_SetPriority(CAN1_RX0_IRQn, 1, 0);
    HAL_NVIC_EnableIRQ(CAN1_RX0_IRQn);
    HAL_NVIC_SetPriority(CAN1_SCE_IRQn, 1, 0);
    HAL_NVIC_EnableIRQ(CAN1_SCE_IRQn);
    HAL_NVIC_SetPriority(CAN1_TX_IRQn, 1, 0);
    HAL_NVIC_EnableIRQ(CAN1_TX_IRQn);
    return CAN_OK;
}

CAN_Status CAN_SetNodeFilter(uint8_t node_id) {
    g_node = node_id & 0x7Fu;
    if (can_config_filters(g_node) != CAN_OK) return CAN_ERR_INIT;
    return CAN_OK;
}

uint8_t CAN_Available(void) {
    __DMB();
    return (uint8_t)((g_rx_head + CAN_RX_RING_SIZE - g_rx_tail) % CAN_RX_RING_SIZE);
}

uint8_t CAN_Read(CAN_Frame *out) {
    if (!out) return 0;
    if (g_rx_tail == g_rx_head) return 0;
    *out = g_rx[g_rx_tail];
    __DMB();
    g_rx_tail = (uint16_t)((g_rx_tail + 1u) % CAN_RX_RING_SIZE);
    return 1;
}

void CAN_RecoverBusOff(void) {
    HAL_CAN_Stop(&hcan);
    HAL_CAN_Start(&hcan);
    HAL_CAN_ActivateNotification(&hcan, CAN_IT_RX_FIFO0_MSG_PENDING);
}

const CAN_Stats *CAN_GetStats(void) {
    uint32_t esr = hcan.Instance->ESR;
    g_stats.bus_off       = (esr & CAN_ESR_BOFF) ? 1u : 0u;
    g_stats.error_passive = (esr & CAN_ESR_EPVF) ? 1u : 0u;
    g_stats.error_warning = (esr & CAN_ESR_EWGF) ? 1u : 0u;
    g_stats.tec = (uint8_t)((esr >> 16) & 0xFFu);
    g_stats.rec = (uint8_t)((esr >> 24) & 0xFFu);
    return &g_stats;
}

/* ========================================================================= */
/*  HAL 回调 (CAN ISR 触发)                                                   */
/* ========================================================================= */
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *can) {
    CAN_RxHeaderTypeDef hdr;
    uint8_t d[8];

    while (HAL_CAN_GetRxFifoFillLevel(can, CAN_RX_FIFO0) > 0u) {
        if (HAL_CAN_GetRxMessage(can, CAN_RX_FIFO0, &hdr, d) != HAL_OK) break;
        if (hdr.IDE != CAN_ID_STD || hdr.RTR != CAN_RTR_DATA) continue;
        rx_push(hdr.StdId, (uint8_t)hdr.DLC, d);
    }
    if ((can->Instance->RF0R & CAN_RF0R_FOVR0) != 0u) {
        g_stats.rx_hw_overflow++;
        can->Instance->RF0R |= CAN_RF0R_FOVR0;   /* 写 1 清除 */
    }
}

static void tx_mailbox_done(uint8_t mb) {
    uint32_t primask = can_lock();
    if (g_slots[mb].used) {
        uint8_t tag = g_slots[mb].tag;
        if (tag < CAN_TXTAG_COUNT) g_tx_done[tag]++;
        g_stats.tx_done++;
        tx_slot_clear(mb);
    }
    can_unlock(primask);
}

void HAL_CAN_TxMailbox0CompleteCallback(CAN_HandleTypeDef *can) { (void)can; tx_mailbox_done(0u); }
void HAL_CAN_TxMailbox1CompleteCallback(CAN_HandleTypeDef *can) { (void)can; tx_mailbox_done(1u); }
void HAL_CAN_TxMailbox2CompleteCallback(CAN_HandleTypeDef *can) { (void)can; tx_mailbox_done(2u); }

void HAL_CAN_TxMailbox0AbortCallback(CAN_HandleTypeDef *can) { (void)can; tx_requeue_slot(0u); g_stats.tx_abort++; }
void HAL_CAN_TxMailbox1AbortCallback(CAN_HandleTypeDef *can) { (void)can; tx_requeue_slot(1u); g_stats.tx_abort++; }
void HAL_CAN_TxMailbox2AbortCallback(CAN_HandleTypeDef *can) { (void)can; tx_requeue_slot(2u); g_stats.tx_abort++; }

void HAL_CAN_ErrorCallback(CAN_HandleTypeDef *can) {
    uint32_t err = HAL_CAN_GetError(can);
    uint8_t mb;

    g_stats.error_count++;
    if (err & HAL_CAN_ERROR_BOF) g_stats.busoff_count++;

    /* 仲裁丢失/发送错误: 对应邮箱重新入队 (有界) */
    for (mb = 0; mb < 3u; mb++) {
        uint32_t bit = 0u;
        if (mb == 0u) bit = HAL_CAN_ERROR_TX_ALST0 | HAL_CAN_ERROR_TX_TERR0;
        else if (mb == 1u) bit = HAL_CAN_ERROR_TX_ALST1 | HAL_CAN_ERROR_TX_TERR1;
        else bit = HAL_CAN_ERROR_TX_ALST2 | HAL_CAN_ERROR_TX_TERR2;
        if (err & bit) {
            g_stats.tx_abort++;
            tx_requeue_slot(mb);
        }
    }
    (void)CAN_GetStats();
}
