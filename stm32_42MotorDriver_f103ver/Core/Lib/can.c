/**
 ******************************************************************************
 * @file    can.c
 * @brief   CAN 底层驱动实现 (STM32F1 bxCAN, 500kbps)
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
    g_node = node_id & 0x7Fu;
    memset(&g_stats, 0, sizeof(g_stats));
    g_rx_head = g_rx_tail = 0;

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
    hcan.Init.AutoRetransmission = ENABLE;
    hcan.Init.ReceiveFifoLocked  = DISABLE;
    hcan.Init.TransmitFifoPriority = DISABLE;

    if (HAL_CAN_Init(&hcan) != HAL_OK)            return CAN_ERR_INIT;
    if (can_config_filters(g_node) != CAN_OK)     return CAN_ERR_INIT;
    if (HAL_CAN_Start(&hcan) != HAL_OK)           return CAN_ERR_INIT;
    if (HAL_CAN_ActivateNotification(&hcan,
            CAN_IT_RX_FIFO0_MSG_PENDING | CAN_IT_BUSOFF |
            CAN_IT_ERROR_WARNING | CAN_IT_ERROR_PASSIVE |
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

CAN_Status CAN_Send(uint32_t id, const uint8_t *data, uint8_t len) {
    CAN_TxHeaderTypeDef hdr;
    uint32_t mb;
    uint8_t  dummy = 0;

    if (len > 8u) return CAN_ERR_PARAM;
    if (HAL_CAN_GetTxMailboxesFreeLevel(&hcan) == 0u) {
        g_stats.tx_fail++;
        return CAN_ERR_TX;
    }
    hdr.StdId = id & 0x7FFu;
    hdr.ExtId = 0;
    hdr.IDE   = CAN_ID_STD;
    hdr.RTR   = CAN_RTR_DATA;
    hdr.DLC   = len;
    hdr.TransmitGlobalTime = DISABLE;

    if (HAL_CAN_AddTxMessage(&hcan, &hdr,
                             (uint8_t *)(data ? data : &dummy), &mb) != HAL_OK) {
        g_stats.tx_fail++;
        return CAN_ERR_TX;
    }
    g_stats.tx_frames++;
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
}

void HAL_CAN_ErrorCallback(CAN_HandleTypeDef *can) {
    uint32_t err = HAL_CAN_GetError(can);
    g_stats.error_count++;
    if (err & HAL_CAN_ERROR_BOF) g_stats.busoff_count++;
    (void)CAN_GetStats();   /* 刷新总线状态位 */
}
