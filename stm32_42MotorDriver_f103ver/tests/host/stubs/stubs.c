/* Host regression-test HAL/CAN stubs. */
#include "stub.h"
#include <string.h>

GPIO_TypeDef stub_gpio_a = { 0 };
GPIO_TypeDef stub_gpio_b = { 0 };

static I2C_TypeDef g_i2c_regs;
I2C_HandleTypeDef hi2c1 = { &g_i2c_regs, HAL_I2C_STATE_READY, 0 };

StubI2C stub_i2c = { 1, 0, 0, 0 };

static uint32_t g_tick = 1000;
static uint32_t g_uid = 0;

void stub_reset(void) {
    g_tick = 1000;
    stub_i2c.device_ready = 1;
    stub_i2c.mem_read_fail = 0;
    stub_i2c.raw = 0;
    stub_i2c.read_delay_ms = 0;
    g_i2c_regs.CR1 = 0;
    g_i2c_regs.CR2 = 0;
    g_i2c_regs.SR2 = 0;
    hi2c1.State = HAL_I2C_STATE_READY;
    hi2c1.ErrorCode = 0;
}

void stub_set_tick(uint32_t t) { g_tick = t; }
void stub_advance_tick(uint32_t d) { g_tick += d; }
uint32_t stub_get_tick(void) { return g_tick; }

uint32_t HAL_GetTick(void) { return g_tick; }
void HAL_Delay(uint32_t ms) { g_tick += ms; }
uint32_t HAL_GetUIDw0(void) { return g_uid; }

void HAL_NVIC_SetPriority(IRQn_Type irq, uint32_t preempt, uint32_t sub) {
    (void)irq; (void)preempt; (void)sub;
}
void HAL_NVIC_EnableIRQ(IRQn_Type irq) { (void)irq; }
void HAL_NVIC_ClearPendingIRQ(IRQn_Type irq) { (void)irq; }

uint32_t test_stub_get_primask(void) { return 0; }
void test_stub_disable_irq(void) {}
void test_stub_enable_irq(void) {}

/* ---- GPIO: record last write per (port,pin) ---- */
typedef struct {
    GPIO_TypeDef *port;
    uint16_t pin;
    int state;
} GpioWrite;
#define GPIO_LOG_MAX 64
static GpioWrite g_gpio_log[GPIO_LOG_MAX];
static uint32_t g_gpio_log_n = 0;

void HAL_GPIO_Init(GPIO_TypeDef *port, GPIO_InitTypeDef *init) {
    (void)port; (void)init;
}
void HAL_GPIO_WritePin(GPIO_TypeDef *port, uint16_t pin, int state) {
    uint32_t i;
    for (i = 0; i < g_gpio_log_n; i++) {
        if (g_gpio_log[i].port == port && g_gpio_log[i].pin == pin) {
            g_gpio_log[i].state = state;
            return;
        }
    }
    if (g_gpio_log_n < GPIO_LOG_MAX) {
        g_gpio_log[g_gpio_log_n].port = port;
        g_gpio_log[g_gpio_log_n].pin = pin;
        g_gpio_log[g_gpio_log_n].state = state;
        g_gpio_log_n++;
    }
}
int stub_gpio_last(GPIO_TypeDef *port, uint16_t pin) {
    uint32_t i;
    for (i = 0; i < g_gpio_log_n; i++) {
        if (g_gpio_log[i].port == port && g_gpio_log[i].pin == pin)
            return g_gpio_log[i].state;
    }
    return -1;
}

/* ---- I2C ---- */
HAL_StatusTypeDef HAL_I2C_Mem_Read(I2C_HandleTypeDef *h, uint16_t addr,
                                   uint16_t reg, uint16_t size,
                                   uint8_t *buf, uint16_t len, uint32_t timeout) {
    (void)h; (void)addr; (void)size; (void)timeout;
    g_tick += stub_i2c.read_delay_ms;      /* 读取阻塞耗时计入时间戳 */
    if (!stub_i2c.device_ready) return HAL_ERROR;
    if (stub_i2c.mem_read_fail) {
        g_i2c_regs.SR2 |= I2C_SR2_BUSY;   /* 模拟总线卡死 */
        return HAL_ERROR;
    }
    g_i2c_regs.SR2 &= ~I2C_SR2_BUSY;
    if (reg == 0x03 && len >= 2) {
        buf[0] = (uint8_t)(stub_i2c.raw >> 6);
        buf[1] = (uint8_t)((stub_i2c.raw & 0x3Fu) << 2);
    } else {
        memset(buf, 0, len);
    }
    return HAL_OK;
}

HAL_StatusTypeDef HAL_I2C_Mem_Write(I2C_HandleTypeDef *h, uint16_t addr,
                                    uint16_t reg, uint16_t size,
                                    uint8_t *buf, uint16_t len, uint32_t timeout) {
    (void)h; (void)addr; (void)reg; (void)size; (void)buf; (void)len; (void)timeout;
    return stub_i2c.device_ready ? HAL_OK : HAL_ERROR;
}

HAL_StatusTypeDef HAL_I2C_IsDeviceReady(I2C_HandleTypeDef *h, uint16_t addr,
                                        uint32_t trials, uint32_t timeout) {
    (void)h; (void)addr; (void)trials; (void)timeout;
    return stub_i2c.device_ready ? HAL_OK : HAL_ERROR;
}

/* ---- CAN ---- */
#define STUB_CAN_RX_MAX 32
static CAN_Frame g_rx[STUB_CAN_RX_MAX];
static uint32_t  g_rx_head, g_rx_tail;

#define STUB_CAN_TX_MAX 64
static CAN_Frame g_tx[STUB_CAN_TX_MAX];
static uint32_t  g_tx_n;

static CAN_Stats g_stats;
static uint8_t g_fail_next_ack;
void stub_can_fail_next_ack(void) { g_fail_next_ack = 1u; }

void stub_can_push(uint32_t id, const uint8_t *data, uint8_t len) {
    uint32_t next = (g_rx_head + 1u) % STUB_CAN_RX_MAX;
    if (next == g_rx_tail) return;
    g_rx[g_rx_head].id = id;
    g_rx[g_rx_head].dlc = len;
    memset(g_rx[g_rx_head].data, 0, 8);
    if (data) memcpy(g_rx[g_rx_head].data, data, len > 8 ? 8 : len);
    g_rx[g_rx_head].tick = g_tick;
    g_rx_head = next;
}
void stub_can_clear_tx(void) { g_tx_n = 0; }
uint32_t stub_can_tx_count(void) { return g_tx_n; }
const CAN_Frame *stub_can_tx_last(void) {
    return g_tx_n ? &g_tx[g_tx_n - 1] : 0;
}

CAN_Status CAN_Send(uint32_t id, const uint8_t *data, uint8_t len) {
    if (g_fail_next_ack && id >= 0x380u && id <= 0x3FFu) {
        g_fail_next_ack = 0u; return CAN_ERR_TX;
    }
    if (g_tx_n < STUB_CAN_TX_MAX) {
        g_tx[g_tx_n].id = id;
        g_tx[g_tx_n].dlc = len;
        memset(g_tx[g_tx_n].data, 0, 8);
        if (data) memcpy(g_tx[g_tx_n].data, data, len > 8 ? 8 : len);
        g_tx[g_tx_n].tick = g_tick;
        g_tx_n++;
    }
    return CAN_OK;
}
uint8_t CAN_Read(CAN_Frame *out) {
    if (!out || g_rx_tail == g_rx_head) return 0;
    *out = g_rx[g_rx_tail];
    g_rx_tail = (g_rx_tail + 1u) % STUB_CAN_RX_MAX;
    return 1;
}
uint8_t CAN_Available(void) {
    return (uint8_t)((g_rx_head + STUB_CAN_RX_MAX - g_rx_tail) % STUB_CAN_RX_MAX);
}
const CAN_Stats *CAN_GetStats(void) { return &g_stats; }
CAN_Status CAN_SetNodeFilter(uint8_t node_id) { (void)node_id; return CAN_OK; }
CAN_Status CAN_Init(uint8_t node_id) { (void)node_id; return CAN_OK; }
void CAN_RecoverBusOff(void) {}

void stub_can_clear(void) {
    g_fail_next_ack = 0u;
    g_rx_head = g_rx_tail = 0;
    g_tx_n = 0;
    memset(&g_stats, 0, sizeof(g_stats));
}

const CAN_Frame *stub_can_tx_last_id(uint32_t id) {
    uint32_t i = g_tx_n;
    while (i > 0u) {
        i--;
        if (g_tx[i].id == id) return &g_tx[i];
    }
    return 0;
}

/* ---- Slave transport TX queue stubs: immediate send + completion ---- */
static uint32_t g_tag_done[CAN_TXTAG_COUNT];

CAN_Status CAN_SendPrio(uint32_t id, const uint8_t *data, uint8_t len,
                        uint8_t prio, uint8_t tag)
{
    CAN_Status st;
    (void)prio;
    st = CAN_Send(id, data, len);
    if (st == CAN_OK && tag < CAN_TXTAG_COUNT) g_tag_done[tag]++;
    return st;
}
void CAN_TxTask(void) {}
uint8_t CAN_TxPending(uint8_t tag) { (void)tag; return 0u; }
uint32_t CAN_TxDoneCount(uint8_t tag)
{
    return (tag < CAN_TXTAG_COUNT) ? g_tag_done[tag] : 0u;
}
void CAN_TxWatchdog(uint32_t now_ms) { (void)now_ms; }
void CAN_TxCancel(uint8_t tag_mask) { (void)tag_mask; }
void CAN_TxAbortAll(void) {}

void stub_can_push_tick(uint32_t id, const uint8_t *data, uint8_t len, uint32_t tick)
{
    uint32_t next = (g_rx_head + 1U) % STUB_CAN_RX_MAX;
    if (next == g_rx_tail) return;
    g_rx[g_rx_head].id = id;
    g_rx[g_rx_head].dlc = len;
    memset(g_rx[g_rx_head].data, 0, 8);
    if (data) memcpy(g_rx[g_rx_head].data, data, len > 8 ? 8 : len);
    g_rx[g_rx_head].tick = tick;
    g_rx_head = next;
}
