/**
 ******************************************************************************
 * @file    can_bus_port.c
 * @brief   CAN 移植层实现 (STM32 bxCAN / F1/F4 通用)
 ******************************************************************************
 */
#include "can_bus_port.h"
#include <string.h>

/* 单实例路由: HAL 回调是全局的, 用最近的实例指针分发 (v1 单总线) */
static CanPort *s_port = 0;

static uint32_t port_lock(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    return primask;
}
static void port_unlock(uint32_t primask)
{
    if (!primask) __enable_irq();
}

/* HAL_CAN_AddTxMessage 返回 CAN_TX_MAILBOX0/1/2 位掩码(1/2/4) */
static uint8_t tx_mb_index(uint32_t mb_mask)
{
    if (mb_mask & CAN_TX_MAILBOX0) return 0u;
    if (mb_mask & CAN_TX_MAILBOX1) return 1u;
    if (mb_mask & CAN_TX_MAILBOX2) return 2u;
    return 0xFFu;
}

/* bxCAN TSR: RQCP/TXOK/ALST/TERR 每个邮箱占 4bit, TME 在 bit26+i */
#define TSR_RQCP_BIT(i)   (1u << (8u * (i)))
#define TSR_TXOK_BIT(i)   (1u << (8u * (i) + 1u))
#define TSR_ALST_BIT(i)   (1u << (8u * (i) + 2u))
#define TSR_TERR_BIT(i)   (1u << (8u * (i) + 3u))
#define TSR_TME_BIT(i)    (1u << (26u + (i)))

/* 清除某邮箱 RQCP(同时清 TXOK/ALST/TERR); 调用者持锁 */
static void tsr_clear_rqcp(CanPort *p, uint8_t idx)
{
    if (!p->hcan || !p->hcan->Instance) return;
    /* bxCAN: 向 RQCP 写 1 清 TXOK/ALST/TERR. 用 HAL 宏保证位语义. */
    if (idx == 0u)      __HAL_CAN_CLEAR_FLAG(p->hcan, CAN_FLAG_RQCP0);
    else if (idx == 1u) __HAL_CAN_CLEAR_FLAG(p->hcan, CAN_FLAG_RQCP1);
    else                __HAL_CAN_CLEAR_FLAG(p->hcan, CAN_FLAG_RQCP2);
}

/*
 * 提交前同步回收“硬件已完成但 HAL 回调尚未执行”的槽.
 * 目的: 避免稍后迟到的旧回调清掉新帧; 回收时按 TXOK/ALST/TERR 记账.
 * 调用者必须持锁 (IRQ 关闭), 因此 HAL ISR 不会与本函数并发.
 */
static void tx_reap_hw(CanPort *p)
{
    uint32_t tsr;
    uint8_t i;

    if (!p->hcan || !p->hcan->Instance) return;
    tsr = p->hcan->Instance->TSR;
    for (i = 0; i < CANPORT_TX_SLOTS; i++) {
        if ((tsr & TSR_RQCP_BIT(i)) == 0u) continue;
        if (p->tx_slot[i].used) {
            if (tsr & TSR_TXOK_BIT(i)) p->stats.tx_done++;
            else                       p->stats.tx_abort++;
            p->tx_slot[i].used = 0u;
            p->tx_slot[i].aborting = 0u;
        }
        tsr_clear_rqcp(p, i);
    }
}

/* 某槽硬件已完成: 回收旧代后登记新代 (调用者持锁) */
static void tx_slot_record(CanPort *p, uint8_t idx, uint8_t tag, uint32_t now)
{
    uint16_t gen = ++p->tx_gen;
    if (gen == 0u) gen = ++p->tx_gen;
    p->tx_slot[idx].used     = 1u;
    p->tx_slot[idx].aborting = 0u;
    p->tx_slot[idx].tag      = tag;
    p->tx_slot[idx].gen      = gen;
    p->tx_slot[idx].since_ms = now;
    p->tx_slot[idx].abort_ms = 0u;
    p->stats.tx_frames++;
}

/* ========================================================================= */
/*  位时序自动计算                                                            */
/* ========================================================================= */
/* 选择总 TQ 使 prescaler 为整数, 采样点尽量接近 87.5% */
static CanPortStatus calc_timing(uint32_t pclk, uint32_t bitrate,
                                 uint32_t *presc, uint32_t *ts1, uint32_t *ts2)
{
    uint32_t tq;

    for (tq = 16u; tq >= 8u; tq--) {
        uint32_t div = bitrate * tq;
        uint32_t p;
        uint32_t s1, s2;

        if (div == 0u) continue;
        if ((pclk % div) != 0u) continue;      /* 需要整除 */
        p = pclk / div;
        if (p < 1u || p > 1024u) continue;

        /* 采样点 = (1 + ts1) / tq ≈ 87.5% → ts1 = 0.875*tq - 1 */
        s1 = (tq * 7u) / 8u;
        if (s1 > 0u) s1 -= 1u;
        if (s1 < 1u) s1 = 1u;
        if (s1 > 16u) s1 = 16u;               /* TS1 字段 4bit */
        s2 = tq - 1u - s1;
        if (s2 < 1u || s2 > 8u) continue;     /* TS2 字段 3bit */

        *presc = p;
        *ts1   = s1;
        *ts2   = s2;
        return CANPORT_OK;
    }
    return CANPORT_ERR_PARAM;
}

/* ========================================================================= */
/*  RX 环形队列 (ISR 生产者 / 主循环消费者)                                    */
/* ========================================================================= */
static void rx_push(CanPort *p, uint32_t id, uint8_t dlc, const uint8_t *d)
{
    uint16_t next = (uint16_t)((p->head + 1u) % CAN_BUS_RX_RING);

    if (next == p->tail) { p->stats.rx_dropped++; return; }
    p->rx[p->head].id   = id;
    p->rx[p->head].dlc  = dlc;
    memcpy(p->rx[p->head].data, d, (dlc > 8u) ? 8u : dlc);
    p->rx[p->head].tick_ms = CanPort_TickMs();
    __DMB();
    p->head = next;
    p->stats.rx_frames++;
}

/* ========================================================================= */
/*  过滤器: 一个 bank 匹配一个"功能码块"(ID[10:7])                            */
/* ========================================================================= */
static CanPortStatus config_filter(CanPort *p, uint8_t bank, uint8_t func,
                                   uint8_t slave_bank)
{
    CAN_FilterTypeDef f;

    memset(&f, 0, sizeof(f));
    f.FilterIdHigh         = (uint16_t)(((uint32_t)func << 12) & 0xFFFFu); /* (func<<7)<<5 */
    f.FilterIdLow          = 0x0000u;
    f.FilterMaskIdHigh     = (uint16_t)((0x780u << 5) & 0xFFFFu);          /* 0xF000: 只比 ID[10:7] */
    f.FilterMaskIdLow      = 0x0000u;
    f.FilterFIFOAssignment = CAN_FILTER_FIFO0;
    f.FilterBank           = bank;
    f.FilterMode           = CAN_FILTERMODE_IDMASK;
    f.FilterScale          = CAN_FILTERSCALE_32BIT;
    f.FilterActivation     = CAN_FILTER_ENABLE;
    f.SlaveStartFilterBank = slave_bank;

    return (HAL_CAN_ConfigFilter(p->hcan, &f) == HAL_OK) ? CANPORT_OK : CANPORT_ERR_INIT;
}

/* ========================================================================= */
/*  公开 API                                                                  */
/* ========================================================================= */
CanPortStatus CanPort_Init(CanPort *p, const CanPortConfig *cfg)
{
    uint32_t presc = 1, ts1 = 1, ts2 = 1;
    uint8_t  bank;
    uint8_t  i;

    if (p == 0 || cfg == 0 || cfg->hcan == 0) return CANPORT_ERR_PARAM;

    memset(p, 0, sizeof(*p));
    p->hcan = cfg->hcan;

    if (calc_timing(cfg->pclk_hz, cfg->bitrate, &presc, &ts1, &ts2) != CANPORT_OK)
        return CANPORT_ERR_PARAM;

    cfg->hcan->Init.Prescaler         = presc;
    cfg->hcan->Init.Mode              = CAN_MODE_NORMAL;
    cfg->hcan->Init.SyncJumpWidth     = CAN_SJW_1TQ;
    cfg->hcan->Init.TimeSeg1          = (uint32_t)((ts1 - 1u) << CAN_BTR_TS1_Pos);
    cfg->hcan->Init.TimeSeg2          = (uint32_t)((ts2 - 1u) << CAN_BTR_TS2_Pos);
    cfg->hcan->Init.TimeTriggeredMode = DISABLE;
    cfg->hcan->Init.AutoBusOff        = ENABLE;
    cfg->hcan->Init.AutoWakeUp        = DISABLE;
    /* 明确重传策略: 硬件重传 + 邮箱超时中止 (Watchdog) */
    cfg->hcan->Init.AutoRetransmission = ENABLE;
    cfg->hcan->Init.ReceiveFifoLocked  = DISABLE;
    cfg->hcan->Init.TransmitFifoPriority = DISABLE;

    if (HAL_CAN_Init(cfg->hcan) != HAL_OK) return CANPORT_ERR_INIT;

    /* 功能码块过滤 (bank 0..n) */
    bank = 0;
    for (i = 0; i < cfg->func_block_count; i++) {
        if (config_filter(p, bank, cfg->func_blocks[i], cfg->slave_start_bank) != CANPORT_OK)
            return CANPORT_ERR_INIT;
        bank++;
    }

    if (HAL_CAN_Start(cfg->hcan) != HAL_OK) return CANPORT_ERR_INIT;

    /* 路由必须在任何 RX 通知/IRQ 生效前建立, 否则首个回调会被丢弃 */
    s_port = p;

    if (HAL_CAN_ActivateNotification(cfg->hcan,
            CAN_IT_RX_FIFO0_MSG_PENDING | CAN_IT_TX_MAILBOX_EMPTY |
            CAN_IT_BUSOFF | CAN_IT_ERROR_WARNING | CAN_IT_ERROR_PASSIVE |
            CAN_IT_LAST_ERROR_CODE) != HAL_OK) {
        if (s_port == p) s_port = 0;
        return CANPORT_ERR_INIT;
    }

    HAL_NVIC_SetPriority(CAN1_RX0_IRQn, 2, 0);
    HAL_NVIC_EnableIRQ(CAN1_RX0_IRQn);
    HAL_NVIC_SetPriority(CAN1_SCE_IRQn, 2, 0);
    HAL_NVIC_EnableIRQ(CAN1_SCE_IRQn);
    HAL_NVIC_SetPriority(CAN1_TX_IRQn, 2, 0);
    HAL_NVIC_EnableIRQ(CAN1_TX_IRQn);

    return CANPORT_OK;
}

CanPortStatus CanPort_Send(CanPort *p, uint32_t id, const uint8_t *data, uint8_t len)
{
    return CanPort_SendTagged(p, id, data, len, 0u);
}

CanPortStatus CanPort_SendTagged(CanPort *p, uint32_t id, const uint8_t *data,
                                 uint8_t len, uint8_t tag)
{
    CAN_TxHeaderTypeDef hdr;
    uint32_t mb = 0;
    uint32_t primask;
    uint32_t now;
    uint8_t  idx;
    uint8_t  dummy = 0;

    if (p == 0 || p->hcan == 0) return CANPORT_ERR_PARAM;
    if (len > 8u) return CANPORT_ERR_PARAM;
    if (HAL_CAN_GetTxMailboxesFreeLevel(p->hcan) == 0u) {
        p->stats.tx_busy++;      /* 暂时无邮箱: 不是物理发送错误 */
        return CANPORT_BUSY;
    }

    hdr.StdId = id & 0x7FFu;
    hdr.ExtId = 0;
    hdr.IDE   = CAN_ID_STD;
    hdr.RTR   = CAN_RTR_DATA;
    hdr.DLC   = len;
    hdr.TransmitGlobalTime = DISABLE;

    now = HAL_GetTick();

    /* 提交、回收旧代、登记新代同一临界区: 完成中断不会看到无归属的邮箱 */
    primask = port_lock();

    /* 先同步回收已完成但回调未处理的上一代, 防止迟到回调清新帧 */
    tx_reap_hw(p);

    if (HAL_CAN_GetTxMailboxesFreeLevel(p->hcan) == 0u) {
        port_unlock(primask);
        p->stats.tx_busy++;
        return CANPORT_BUSY;
    }

    if (HAL_CAN_AddTxMessage(p->hcan, &hdr, (uint8_t *)(data ? data : &dummy),
                             &mb) != HAL_OK) {
        port_unlock(primask);
        p->stats.tx_fail++;
        return CANPORT_ERR_TX;
    }
    idx = tx_mb_index(mb);
    if (idx < CANPORT_TX_SLOTS) {
        /* 检查/Add 之间硬件可能刚好完成上一帧: 再次回收对应槽 */
        if (p->tx_slot[idx].used) {
            uint32_t tsr_now;
            p->stats.tx_slot_race++;
            tsr_now = p->hcan->Instance ? p->hcan->Instance->TSR : 0u;
            if (tsr_now & TSR_RQCP_BIT(idx)) {
                if (tsr_now & TSR_TXOK_BIT(idx)) p->stats.tx_done++;
                else                             p->stats.tx_abort++;
                tsr_clear_rqcp(p, idx);
            }
            p->tx_slot[idx].used = 0u;
            p->tx_slot[idx].aborting = 0u;
        }
        tx_slot_record(p, idx, tag, now);
    } else {
        p->stats.tx_fail++;
    }
    port_unlock(primask);
    return (idx < CANPORT_TX_SLOTS) ? CANPORT_OK : CANPORT_ERR_TX;
}

static void tx_slot_complete(CanPort *p, uint8_t idx)
{
    uint32_t primask = port_lock();
    if (idx < CANPORT_TX_SLOTS && p->tx_slot[idx].used) {
        p->tx_slot[idx].used = 0u;
        p->stats.tx_done++;
    }
    port_unlock(primask);
}

static void tx_slot_abort(CanPort *p, uint8_t idx)
{
    uint32_t primask = port_lock();
    if (idx < CANPORT_TX_SLOTS && p->tx_slot[idx].used) {
        p->tx_slot[idx].used = 0u;
        p->stats.tx_abort++;
    }
    port_unlock(primask);
}

uint8_t CanPort_Poll(CanPort *p, CanFrame *out)
{
    if (p == 0 || out == 0) return 0;
    if (p->tail == p->head) return 0;
    *out = p->rx[p->tail];
    __DMB();
    p->tail = (uint16_t)((p->tail + 1u) % CAN_BUS_RX_RING);
    return 1;
}

uint16_t CanPort_Available(const CanPort *p)
{
    if (p == 0) return 0;
    __DMB();
    return (uint16_t)((p->head + CAN_BUS_RX_RING - p->tail) % CAN_BUS_RX_RING);
}

const CanPortStats *CanPort_GetStats(CanPort *p)
{
    uint32_t esr;

    if (p == 0 || p->hcan == 0) return 0;
    esr = p->hcan->Instance->ESR;
    p->stats.bus_off       = (esr & CAN_ESR_BOFF) ? 1u : 0u;
    p->stats.error_passive = (esr & CAN_ESR_EPVF) ? 1u : 0u;
    p->stats.error_warning = (esr & CAN_ESR_EWGF) ? 1u : 0u;
    p->stats.tec = (uint8_t)((esr >> 16) & 0xFFu);
    p->stats.rec = (uint8_t)((esr >> 24) & 0xFFu);
    return &p->stats;
}

void CanPort_RecoverBusOff(CanPort *p)
{
    uint8_t i;
    uint32_t primask;
    uint32_t tsr;

    if (p == 0 || p->hcan == 0) return;

    /* HAL Stop/Start 的超时依赖 SysTick: 必须在中断开启下执行, 且检查返回 */
    if (HAL_CAN_Stop(p->hcan) != HAL_OK) {
        p->stats.recover_fail++;
        return;
    }
    if (HAL_CAN_Start(p->hcan) != HAL_OK) {
        p->stats.recover_fail++;
        return;
    }
    if (HAL_CAN_ActivateNotification(p->hcan,
            CAN_IT_RX_FIFO0_MSG_PENDING | CAN_IT_TX_MAILBOX_EMPTY |
            CAN_IT_BUSOFF | CAN_IT_ERROR_WARNING | CAN_IT_ERROR_PASSIVE |
            CAN_IT_LAST_ERROR_CODE) != HAL_OK) {
        p->stats.recover_fail++;
        return;
    }

    /* 只有硬件确实回到空邮箱状态才交还槽; 否则保留 used 交给 watchdog */
    primask = port_lock();
    tsr = p->hcan->Instance ? p->hcan->Instance->TSR : 0u;
    for (i = 0; i < CANPORT_TX_SLOTS; i++) {
        if (!p->tx_slot[i].used) continue;
        if (tsr & TSR_TME_BIT(i)) {
            p->tx_slot[i].used = 0u;
            p->tx_slot[i].aborting = 0u;
            p->stats.tx_abort_reclaim++;
        }
    }
    port_unlock(primask);
    p->stats.recover_ok++;
}

void CanPort_AbortTx(CanPort *p)
{
    uint8_t i;
    uint32_t mask = 0u;
    uint32_t now;
    uint32_t primask;

    if (p == 0 || p->hcan == 0) return;
    now = HAL_GetTick();
    primask = port_lock();
    for (i = 0; i < CANPORT_TX_SLOTS; i++)
        if (p->tx_slot[i].used) mask |= (uint32_t)1u << i;

    if (mask != 0u &&
        HAL_CAN_AbortTxRequest(p->hcan, mask) == HAL_OK) {
        for (i = 0; i < CANPORT_TX_SLOTS; i++) {
            if ((mask & ((uint32_t)1u << i)) && p->tx_slot[i].used) {
                p->tx_slot[i].aborting = 1u;
                p->tx_slot[i].abort_ms = now;
            }
        }
    }
    /* 不在这里清 used: 等中止回调; 超时由 watchdog 有界回收 */
    port_unlock(primask);
}

void CanPort_AbortTag(CanPort *p, uint8_t tag)
{
    uint8_t i;
    uint32_t mask = 0u;
    uint32_t now;
    uint32_t primask;

    if (p == 0 || p->hcan == 0) return;
    now = HAL_GetTick();
    primask = port_lock();
    for (i = 0; i < CANPORT_TX_SLOTS; i++) {
        if (p->tx_slot[i].used && !p->tx_slot[i].aborting &&
            p->tx_slot[i].tag == tag)
            mask |= (uint32_t)1u << i;
    }
    if (mask != 0u &&
        HAL_CAN_AbortTxRequest(p->hcan, mask) == HAL_OK) {
        for (i = 0; i < CANPORT_TX_SLOTS; i++) {
            if (mask & ((uint32_t)1u << i)) {
                p->tx_slot[i].aborting = 1u;
                p->tx_slot[i].abort_ms = now;
            }
        }
    }
    port_unlock(primask);
}

void CanPort_TxWatchdog(CanPort *p, uint32_t now_ms)
{
    uint8_t i;
    uint32_t primask;

    if (p == 0 || p->hcan == 0) return;
    primask = port_lock();

    /* 先回收硬件已完成但回调未处理的槽, 避免把“已完成”误判为卡死 */
    tx_reap_hw(p);

    /* 每个邮箱单独计时: 健康流量下某个旧请求超龄只撤销该邮箱 */
    {
        uint32_t stale_mask = 0u;

        for (i = 0; i < CANPORT_TX_SLOTS; i++) {
            CanPortTxSlot *s = &p->tx_slot[i];

            if (!s->used) continue;

            if (s->aborting) {
                /* 已请求中止: 不立即重用; 回调迟迟不到时才超时回收 */
                if ((uint32_t)(now_ms - s->abort_ms) > 1000u) {
                    s->used = 0u;
                    s->aborting = 0u;
                    p->stats.tx_abort_reclaim++;
                }
                continue;
            }

            if ((uint32_t)(now_ms - s->since_ms) > 100u)
                stale_mask |= (uint32_t)1u << i;
        }

        if (stale_mask != 0u &&
            HAL_CAN_AbortTxRequest(p->hcan, stale_mask) == HAL_OK) {
            for (i = 0; i < CANPORT_TX_SLOTS; i++) {
                if (stale_mask & ((uint32_t)1u << i)) {
                    p->tx_slot[i].aborting = 1u;
                    p->tx_slot[i].abort_ms = now_ms;
                    p->stats.tx_stuck_abort++;
                }
            }
        }
        /* 失败也保持 used, 下个周期重试, 不把在途槽当可重用 */
    }
    port_unlock(primask);
}

uint32_t CanPort_TickMs(void) { return HAL_GetTick(); }

/* ========================================================================= */
/*  HAL 回调 (CAN ISR)                                                        */
/* ========================================================================= */
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    CAN_RxHeaderTypeDef hdr;
    uint8_t d[8];

    if (s_port == 0 || hcan != s_port->hcan) return;

    while (HAL_CAN_GetRxFifoFillLevel(hcan, CAN_RX_FIFO0) > 0u) {
        if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &hdr, d) != HAL_OK) break;
        if (hdr.IDE != CAN_ID_STD || hdr.RTR != CAN_RTR_DATA) continue;
        rx_push(s_port, hdr.StdId, (uint8_t)hdr.DLC, d);
    }
    if ((hcan->Instance->RF0R & CAN_RF0R_FOVR0) != 0u) {
        s_port->stats.rx_hw_overflow++;
        hcan->Instance->RF0R |= CAN_RF0R_FOVR0;
    }
}

void HAL_CAN_TxMailbox0CompleteCallback(CAN_HandleTypeDef *hcan)
{
    if (s_port == 0 || hcan != s_port->hcan) return;
    tx_slot_complete(s_port, 0u);
}
void HAL_CAN_TxMailbox1CompleteCallback(CAN_HandleTypeDef *hcan)
{
    if (s_port == 0 || hcan != s_port->hcan) return;
    tx_slot_complete(s_port, 1u);
}
void HAL_CAN_TxMailbox2CompleteCallback(CAN_HandleTypeDef *hcan)
{
    if (s_port == 0 || hcan != s_port->hcan) return;
    tx_slot_complete(s_port, 2u);
}

void HAL_CAN_TxMailbox0AbortCallback(CAN_HandleTypeDef *hcan)
{
    if (s_port == 0 || hcan != s_port->hcan) return;
    tx_slot_abort(s_port, 0u);
}
void HAL_CAN_TxMailbox1AbortCallback(CAN_HandleTypeDef *hcan)
{
    if (s_port == 0 || hcan != s_port->hcan) return;
    tx_slot_abort(s_port, 1u);
}
void HAL_CAN_TxMailbox2AbortCallback(CAN_HandleTypeDef *hcan)
{
    if (s_port == 0 || hcan != s_port->hcan) return;
    tx_slot_abort(s_port, 2u);
}

void HAL_CAN_ErrorCallback(CAN_HandleTypeDef *hcan)
{
    uint32_t err;

    if (s_port == 0 || hcan != s_port->hcan) return;
    err = HAL_CAN_GetError(hcan);
    s_port->stats.error_count++;
    if (err & HAL_CAN_ERROR_BOF) s_port->stats.busoff_count++;
    /* HAL 在 ALST/TERR 分支只走 ErrorCallback, 必须按邮箱各自释放 */
    if (err & (HAL_CAN_ERROR_TX_ALST0 | HAL_CAN_ERROR_TX_TERR0)) tx_slot_abort(s_port, 0u);
    if (err & (HAL_CAN_ERROR_TX_ALST1 | HAL_CAN_ERROR_TX_TERR1)) tx_slot_abort(s_port, 1u);
    if (err & (HAL_CAN_ERROR_TX_ALST2 | HAL_CAN_ERROR_TX_TERR2)) tx_slot_abort(s_port, 2u);

    /* ErrorCode 在 HAL 中会累积: 本回调处理后立即清零,
       防止上一代 ALST/TERR 黏滞到新提交的帧. */
    (void)HAL_CAN_ResetError(hcan);
}
