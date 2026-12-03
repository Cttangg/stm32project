#include "fake_hal_can.h"
#include "can_bus_port.h"
#include <string.h>

CAN_TypeDef g_fake_hal_regs;

static uint32_t g_tick = 1000u;
static uint32_t g_submit_count;
static uint32_t g_abort_calls;
static uint32_t g_last_abort_mask;
static uint32_t g_irq_primask;
static uint32_t g_error;
static CAN_HandleTypeDef *g_fake_hcan;
static int g_add_complete_slot = -1;
static HAL_StatusTypeDef g_can_stop_status = HAL_OK;
static HAL_StatusTypeDef g_can_start_status = HAL_OK;

void HAL_CAN_TxMailbox0CompleteCallback(CAN_HandleTypeDef *hcan);
void HAL_CAN_TxMailbox1CompleteCallback(CAN_HandleTypeDef *hcan);
void HAL_CAN_TxMailbox2CompleteCallback(CAN_HandleTypeDef *hcan);
void HAL_CAN_TxMailbox0AbortCallback(CAN_HandleTypeDef *hcan);
void HAL_CAN_TxMailbox1AbortCallback(CAN_HandleTypeDef *hcan);
void HAL_CAN_TxMailbox2AbortCallback(CAN_HandleTypeDef *hcan);
void HAL_CAN_ErrorCallback(CAN_HandleTypeDef *hcan);

#define TME_ALL (CAN_TSR_TME0 | CAN_TSR_TME1 | CAN_TSR_TME2)
#define RQCP_BIT(i)  (1u << (8u * (i)))
#define TXOK_BIT(i)  (1u << (8u * (i) + 1u))
#define TME_BIT(i)   (1u << (26u + (i)))

void fake_port_reset(void)
{
    memset(&g_fake_hal_regs, 0, sizeof(g_fake_hal_regs));
    /* 复位后 3 个邮箱全空; 与真实 bxCAN 一致 */
    g_fake_hal_regs.TSR = TME_ALL;
    g_tick = 1000u;
    g_submit_count = 0u;
    g_abort_calls = 0u;
    g_last_abort_mask = 0u;
    g_irq_primask = 0u;
    g_error = 0u;
    g_fake_hcan = 0;
    g_add_complete_slot = -1;
    g_can_stop_status = HAL_OK;
    g_can_start_status = HAL_OK;
}

void fake_port_set_tick(uint32_t t) { g_tick = t; }
void fake_port_advance(uint32_t d) { g_tick += d; }
uint32_t HAL_GetTick(void) { return g_tick; }
void HAL_Delay(uint32_t ms) { g_tick += ms; }

uint32_t fake_irq_save(void) { return g_irq_primask; }
void fake_irq_disable(void) { g_irq_primask = 1u; }
void fake_irq_enable(void) { g_irq_primask = 0u; }

void HAL_NVIC_SetPriority(IRQn_Type irq, uint32_t preempt, uint32_t sub)
{
    (void)irq; (void)preempt; (void)sub;
}
void HAL_NVIC_EnableIRQ(IRQn_Type irq) { (void)irq; }

HAL_StatusTypeDef HAL_CAN_Init(CAN_HandleTypeDef *h)
{
    g_fake_hcan = h;
    if (h && h->Instance == 0) h->Instance = &g_fake_hal_regs;
    g_fake_hal_regs.TSR |= TME_ALL;
    return HAL_OK;
}
HAL_StatusTypeDef HAL_CAN_ConfigFilter(CAN_HandleTypeDef *h, CAN_FilterTypeDef *f)
{
    (void)h; (void)f; return HAL_OK;
}
HAL_StatusTypeDef HAL_CAN_Start(CAN_HandleTypeDef *h)
{
    (void)h;
    return g_can_start_status;
}
HAL_StatusTypeDef HAL_CAN_Stop(CAN_HandleTypeDef *h)
{
    (void)h;
    return g_can_stop_status;
}
HAL_StatusTypeDef HAL_CAN_ActivateNotification(CAN_HandleTypeDef *h, uint32_t it)
{
    (void)h; (void)it; return HAL_OK;
}

HAL_StatusTypeDef HAL_CAN_AddTxMessage(CAN_HandleTypeDef *h, CAN_TxHeaderTypeDef *hdr,
                                       uint8_t data[], uint32_t *pTxMailbox)
{
    uint32_t i;
    (void)h; (void)hdr; (void)data;

    /* 模拟“提交瞬间上一代刚好完成”: 在 HAL 选邮箱前把指定槽置为 TXOK 完成 */
    if (g_add_complete_slot >= 0 && g_add_complete_slot < 3) {
        i = (uint32_t)g_add_complete_slot;
        g_fake_hal_regs.TSR |= TME_BIT(i) | RQCP_BIT(i) | TXOK_BIT(i);
        g_add_complete_slot = -1;
    }

    for (i = 0; i < 3u; i++) if (g_fake_hal_regs.TSR & TME_BIT(i)) break;
    if (i >= 3u) return HAL_ERROR;
    /* 真实 HAL_AddTxMessage 不自行清完成标志; 由上层 reap 或 W1C 清除 */
    g_fake_hal_regs.TSR &= ~TME_BIT(i);
    *pTxMailbox = 1u << i;
    g_submit_count++;
    return HAL_OK;
}

uint32_t HAL_CAN_GetTxMailboxesFreeLevel(CAN_HandleTypeDef *h)
{
    uint32_t i, n = 0;
    (void)h;
    for (i = 0; i < 3u; i++) if (g_fake_hal_regs.TSR & TME_BIT(i)) n++;
    return n;
}
uint32_t HAL_CAN_GetRxFifoFillLevel(CAN_HandleTypeDef *h, uint32_t fifo)
{
    (void)h; (void)fifo; return 0u;
}
HAL_StatusTypeDef HAL_CAN_GetRxMessage(CAN_HandleTypeDef *h, uint32_t fifo,
                                       CAN_RxHeaderTypeDef *hdr, uint8_t data[])
{
    (void)h; (void)fifo; (void)hdr; (void)data; return HAL_ERROR;
}
HAL_StatusTypeDef HAL_CAN_AbortTxRequest(CAN_HandleTypeDef *h, uint32_t mask)
{
    (void)h;
    g_abort_calls++;
    g_last_abort_mask = mask;
    /* 只登记中止请求; 真正的 RQCP/回调由 fake_port_fire_abort 模拟 */
    return HAL_OK;
}
uint32_t HAL_CAN_GetError(CAN_HandleTypeDef *h) { (void)h; return g_error; }
HAL_StatusTypeDef HAL_CAN_ResetError(CAN_HandleTypeDef *h)
{
    (void)h;
    g_error = 0u;
    return HAL_OK;
}

int fake_port_mailbox_free(uint32_t i)
{
    return (i < 3u) ? ((g_fake_hal_regs.TSR & TME_BIT(i)) ? 1 : 0) : 0;
}
uint32_t fake_port_submit_count(void) { return g_submit_count; }
uint32_t fake_port_last_abort_mask(void) { return g_last_abort_mask; }
int fake_port_abort_calls(void) { return (int)g_abort_calls; }

/* 硬件已完成 (TXOK) 但 HAL 回调尚未执行: 邮箱 TME=1, RQCP/TXOK=1 */
void fake_port_complete_hw(uint32_t i)
{
    if (i >= 3u) return;
    g_fake_hal_regs.TSR |= TME_BIT(i) | RQCP_BIT(i) | TXOK_BIT(i);
}

/* 模拟 HAL TX 中断: 有 RQCP 才回调; 已被上层同步回收则不回调 (迟到回调) */
void fake_port_fire_complete(uint32_t i)
{
    uint32_t tsr;
    if (i >= 3u) return;
    g_fake_hal_regs.TSR |= TME_BIT(i) | RQCP_BIT(i) | TXOK_BIT(i);
    tsr = g_fake_hal_regs.TSR;
    if ((tsr & RQCP_BIT(i)) == 0u) return;      /* HAL 已看不到完成事件 */
    g_fake_hal_regs.TSR &= ~(RQCP_BIT(i) | TXOK_BIT(i));
    if (i == 0u) HAL_CAN_TxMailbox0CompleteCallback(g_fake_hcan);
    else if (i == 1u) HAL_CAN_TxMailbox1CompleteCallback(g_fake_hcan);
    else HAL_CAN_TxMailbox2CompleteCallback(g_fake_hcan);
}
/* 只处理已存在的 RQCP: 模拟被上层同步回收后的迟到 HAL 回调 */
void fake_port_dispatch_complete(uint32_t i)
{
    uint32_t tsr;
    if (i >= 3u) return;
    tsr = g_fake_hal_regs.TSR;
    if ((tsr & RQCP_BIT(i)) == 0u) return;
    g_fake_hal_regs.TSR &= ~(RQCP_BIT(i) | TXOK_BIT(i));
    if (i == 0u) HAL_CAN_TxMailbox0CompleteCallback(g_fake_hcan);
    else if (i == 1u) HAL_CAN_TxMailbox1CompleteCallback(g_fake_hcan);
    else HAL_CAN_TxMailbox2CompleteCallback(g_fake_hcan);
}

void fake_port_fire_abort(uint32_t i)
{
    if (i >= 3u) return;
    g_fake_hal_regs.TSR |= TME_BIT(i) | RQCP_BIT(i);
    g_fake_hal_regs.TSR &= ~TXOK_BIT(i);
    if ((g_fake_hal_regs.TSR & RQCP_BIT(i)) == 0u) return;
    g_fake_hal_regs.TSR &= ~RQCP_BIT(i);
    if (i == 0u) HAL_CAN_TxMailbox0AbortCallback(g_fake_hcan);
    else if (i == 1u) HAL_CAN_TxMailbox1AbortCallback(g_fake_hcan);
    else HAL_CAN_TxMailbox2AbortCallback(g_fake_hcan);
}
void fake_port_set_add_complete(uint32_t i) { g_add_complete_slot = (int)i; }
void fake_port_set_can_stop_status(HAL_StatusTypeDef st) { g_can_stop_status = st; }
void fake_port_set_can_start_status(HAL_StatusTypeDef st) { g_can_start_status = st; }
void fake_port_set_tsr(uint32_t tsr) { g_fake_hal_regs.TSR = tsr; }
void fake_port_set_error(uint32_t err) { g_error = err; }
void fake_port_fire_error(void)
{
    /* ALST/TERR 表示对应邮箱请求结束, 真实硬件会释放 TME */
    if (g_error & (HAL_CAN_ERROR_TX_ALST0 | HAL_CAN_ERROR_TX_TERR0))
        g_fake_hal_regs.TSR |= TME_BIT(0u);
    if (g_error & (HAL_CAN_ERROR_TX_ALST1 | HAL_CAN_ERROR_TX_TERR1))
        g_fake_hal_regs.TSR |= TME_BIT(1u);
    if (g_error & (HAL_CAN_ERROR_TX_ALST2 | HAL_CAN_ERROR_TX_TERR2))
        g_fake_hal_regs.TSR |= TME_BIT(2u);
    HAL_CAN_ErrorCallback(g_fake_hcan);
}
