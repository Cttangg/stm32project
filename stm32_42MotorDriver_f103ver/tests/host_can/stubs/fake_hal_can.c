#include "fake_hal_can.h"
#include "can.h"
#include <string.h>

CAN_TypeDef g_fake_can_regs;
CAN_HandleTypeDef hcan;

static FakeCanMailbox g_mb[FAKE_CAN_SLOTS];
static uint32_t g_tick = 1000u;
static uint32_t g_submit_count;
static uint32_t g_abort_calls;
static uint32_t g_irq_primask;
static int g_race_on;
static uint32_t g_race_mb;
static int g_race_irq_disabled;
static int g_race_fired;
static uint32_t g_error;

/* Callbacks implemented by Core/Lib/can.c */
void HAL_CAN_TxMailbox0CompleteCallback(CAN_HandleTypeDef *hcan);
void HAL_CAN_TxMailbox1CompleteCallback(CAN_HandleTypeDef *hcan);
void HAL_CAN_TxMailbox2CompleteCallback(CAN_HandleTypeDef *hcan);
void HAL_CAN_TxMailbox0AbortCallback(CAN_HandleTypeDef *hcan);
void HAL_CAN_TxMailbox1AbortCallback(CAN_HandleTypeDef *hcan);
void HAL_CAN_TxMailbox2AbortCallback(CAN_HandleTypeDef *hcan);

void fake_can_reset(void)
{
    memset(&g_fake_can_regs, 0, sizeof(g_fake_can_regs));
    memset(&hcan, 0, sizeof(hcan));
    memset(g_mb, 0, sizeof(g_mb));
    g_tick = 1000u;
    g_submit_count = 0u;
    g_abort_calls = 0u;
    g_irq_primask = 0u;
    g_race_on = 0;
    g_race_irq_disabled = 0;
    g_race_fired = 0;
    g_error = 0u;
    for (uint32_t i = 0; i < FAKE_CAN_SLOTS; i++) g_mb[i].free = 1;
}

void fake_can_set_tick(uint32_t t) { g_tick = t; }
void fake_can_advance(uint32_t d) { g_tick += d; }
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

HAL_StatusTypeDef HAL_CAN_Init(CAN_HandleTypeDef *h) { (void)h; return HAL_OK; }
HAL_StatusTypeDef HAL_CAN_ConfigFilter(CAN_HandleTypeDef *h, const CAN_FilterTypeDef *f)
{
    (void)h; (void)f; return HAL_OK;
}
HAL_StatusTypeDef HAL_CAN_Start(CAN_HandleTypeDef *h) { (void)h; return HAL_OK; }
HAL_StatusTypeDef HAL_CAN_Stop(CAN_HandleTypeDef *h) { (void)h; return HAL_OK; }
HAL_StatusTypeDef HAL_CAN_ActivateNotification(CAN_HandleTypeDef *h, uint32_t it)
{
    (void)h; (void)it; return HAL_OK;
}

HAL_StatusTypeDef HAL_CAN_AddTxMessage(CAN_HandleTypeDef *h, CAN_TxHeaderTypeDef *hdr,
                                       const uint8_t data[], uint32_t *pTxMailbox)
{
    uint32_t i;
    (void)h;
    for (i = 0; i < FAKE_CAN_SLOTS; i++) {
        if (g_mb[i].free) break;
    }
    if (i >= FAKE_CAN_SLOTS) return HAL_ERROR;

    g_mb[i].free = 0;
    g_mb[i].id = hdr->StdId;
    g_mb[i].len = (uint8_t)hdr->DLC;
    memset(g_mb[i].data, 0, 8);
    memcpy(g_mb[i].data, data, hdr->DLC > 8u ? 8u : hdr->DLC);
    *pTxMailbox = 1u << i;
    g_submit_count++;

    if (g_race_on && i == g_race_mb) {
        if (g_irq_primask) {
            g_race_irq_disabled = 1;
        } else {
            /* Simulate an ISR firing before can.c records the slot metadata. */
            g_race_fired = 1;
            fake_can_fire_complete(i);
        }
    }
    return HAL_OK;
}

uint32_t HAL_CAN_GetTxMailboxesFreeLevel(CAN_HandleTypeDef *h)
{
    uint32_t i, n = 0;
    (void)h;
    for (i = 0; i < FAKE_CAN_SLOTS; i++) if (g_mb[i].free) n++;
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
    /* Mark mailboxes free; the abort callback is delivered separately. */
    if (mask & CAN_TX_MAILBOX0) g_mb[0].free = 1;
    if (mask & CAN_TX_MAILBOX1) g_mb[1].free = 1;
    if (mask & CAN_TX_MAILBOX2) g_mb[2].free = 1;
    return HAL_OK;
}
uint32_t HAL_CAN_GetError(CAN_HandleTypeDef *h) { (void)h; return g_error; }

uint32_t fake_can_submit_count(void) { return g_submit_count; }
const FakeCanMailbox *fake_can_mailbox(uint32_t i)
{
    return (i < FAKE_CAN_SLOTS) ? &g_mb[i] : 0;
}
int fake_can_abort_mask_calls(void) { return (int)g_abort_calls; }

void fake_can_fire_complete(uint32_t i)
{
    g_mb[i].free = 1;
    if (i == 0u) HAL_CAN_TxMailbox0CompleteCallback(&hcan);
    else if (i == 1u) HAL_CAN_TxMailbox1CompleteCallback(&hcan);
    else HAL_CAN_TxMailbox2CompleteCallback(&hcan);
}

void fake_can_fire_abort(uint32_t i)
{
    g_mb[i].free = 1;
    g_mb[i].abort_calls++;
    if (i == 0u) HAL_CAN_TxMailbox0AbortCallback(&hcan);
    else if (i == 1u) HAL_CAN_TxMailbox1AbortCallback(&hcan);
    else HAL_CAN_TxMailbox2AbortCallback(&hcan);
}

void fake_can_enable_add_race(int on, uint32_t mailbox_index)
{
    g_race_on = on;
    g_race_mb = mailbox_index;
    g_race_irq_disabled = 0;
    g_race_fired = 0;
}
int fake_can_add_race_irq_was_disabled(void) { return g_race_irq_disabled; }
int fake_can_add_race_fired(void) { return g_race_fired; }
