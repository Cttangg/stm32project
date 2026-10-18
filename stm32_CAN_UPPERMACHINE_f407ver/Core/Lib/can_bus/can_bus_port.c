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
    cfg->hcan->Init.AutoRetransmission = DISABLE;   /* 单次发送: 防失联节点拖垮总线 */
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

    if (HAL_CAN_ActivateNotification(cfg->hcan,
            CAN_IT_RX_FIFO0_MSG_PENDING | CAN_IT_BUSOFF |
            CAN_IT_ERROR_WARNING | CAN_IT_ERROR_PASSIVE |
            CAN_IT_LAST_ERROR_CODE) != HAL_OK) return CANPORT_ERR_INIT;

    HAL_NVIC_SetPriority(CAN1_RX0_IRQn, 2, 0);
    HAL_NVIC_EnableIRQ(CAN1_RX0_IRQn);
    HAL_NVIC_SetPriority(CAN1_SCE_IRQn, 2, 0);
    HAL_NVIC_EnableIRQ(CAN1_SCE_IRQn);

    s_port = p;
    return CANPORT_OK;
}

CanPortStatus CanPort_Send(CanPort *p, uint32_t id, const uint8_t *data, uint8_t len)
{
    CAN_TxHeaderTypeDef hdr;
    uint32_t mb;
    uint8_t  dummy = 0;

    if (p == 0) return CANPORT_ERR_PARAM;
    if (len > 8u) return CANPORT_ERR_PARAM;
    if (HAL_CAN_GetTxMailboxesFreeLevel(p->hcan) == 0u) { p->stats.tx_fail++; return CANPORT_ERR_TX; }

    hdr.StdId = id & 0x7FFu;
    hdr.ExtId = 0;
    hdr.IDE   = CAN_ID_STD;
    hdr.RTR   = CAN_RTR_DATA;
    hdr.DLC   = len;
    hdr.TransmitGlobalTime = DISABLE;

    if (HAL_CAN_AddTxMessage(p->hcan, &hdr, (uint8_t *)(data ? data : &dummy), &mb) != HAL_OK) {
        p->stats.tx_fail++;
        return CANPORT_ERR_TX;
    }
    p->stats.tx_frames++;
    return CANPORT_OK;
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
    if (p == 0) return;
    HAL_CAN_Stop(p->hcan);
    HAL_CAN_Start(p->hcan);
    HAL_CAN_ActivateNotification(p->hcan, CAN_IT_RX_FIFO0_MSG_PENDING);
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
}

void HAL_CAN_ErrorCallback(CAN_HandleTypeDef *hcan)
{
    uint32_t err;

    if (s_port == 0 || hcan != s_port->hcan) return;
    err = HAL_CAN_GetError(hcan);
    s_port->stats.error_count++;
    if (err & HAL_CAN_ERROR_BOF) s_port->stats.busoff_count++;
}
