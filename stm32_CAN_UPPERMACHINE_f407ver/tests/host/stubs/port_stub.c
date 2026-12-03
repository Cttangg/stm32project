#include "port_stub.h"
#include <string.h>

static uint32_t g_tick = 1000;
static int g_send_fail = 0;
static int g_send_busy = 0;
static int g_send_budget = -1;   /* -1=不限次数; >=0=最多成功次数 */
static CanPortStats g_stats;
static uint8_t g_bus_off = 0;
static int g_rx_tick_override = 0;
static uint32_t g_rx_override_tick = 0;
static uint32_t g_abort_tag_calls = 0;

#define RX_MAX 128
static CanFrame g_rx[RX_MAX];
static uint32_t g_rx_head, g_rx_tail;

#define TX_MAX 256
static CanFrame g_tx[TX_MAX];
static uint32_t g_tx_n;

void stub_port_reset(void)
{
    g_tick = 1000;
    g_send_fail = 0;
    g_send_busy = 0;
    g_send_budget = -1;
    g_bus_off = 0;
    g_rx_head = g_rx_tail = 0;
    g_tx_n = 0;
    g_rx_tick_override = 0;
    g_abort_tag_calls = 0;
    memset(&g_stats, 0, sizeof(g_stats));
}
void stub_set_tick(uint32_t t) { g_tick = t; }
void stub_advance(uint32_t d) { g_tick += d; }
uint32_t stub_now(void) { return g_tick; }

void stub_rx_push(uint32_t id, const uint8_t *data, uint8_t len, uint32_t tick)
{
    uint32_t next = (g_rx_head + 1u) % RX_MAX;
    if (next == g_rx_tail) return;
    g_rx[g_rx_head].id = id;
    g_rx[g_rx_head].dlc = len;
    memset(g_rx[g_rx_head].data, 0, 8);
    if (data) memcpy(g_rx[g_rx_head].data, data, len > 8 ? 8 : len);
    g_rx[g_rx_head].tick_ms = tick;
    g_rx_head = next;
}
void stub_tx_clear(void) { g_tx_n = 0; }
uint32_t stub_tx_count(void) { return g_tx_n; }
const CanFrame *stub_tx_at(uint32_t i) { return (i < g_tx_n) ? &g_tx[i] : 0; }
void stub_set_send_fail(int fail) { g_send_fail = fail; }
void stub_set_send_busy(int busy) { g_send_busy = busy; }
void stub_set_send_budget(int n) { g_send_budget = n; }
void stub_set_bus_off(uint8_t off) { g_bus_off = off; }
void stub_set_rx_tick_override(int enable, uint32_t tick)
{
    g_rx_tick_override = enable;
    g_rx_override_tick = tick;
}

CanPortStatus CanPort_Init(CanPort *p, const CanPortConfig *cfg)
{
    (void)cfg;
    if (!p) return CANPORT_ERR_PARAM;
    memset(p, 0, sizeof(*p));
    return CANPORT_OK;
}

CanPortStatus CanPort_Send(CanPort *p, uint32_t id, const uint8_t *data, uint8_t len)
{
    return CanPort_SendTagged(p, id, data, len, 0u);
}

CanPortStatus CanPort_SendTagged(CanPort *p, uint32_t id, const uint8_t *data,
                                 uint8_t len, uint8_t tag)
{
    (void)p; (void)tag;
    if (g_send_busy) {
        g_stats.tx_busy++;
        return CANPORT_BUSY;
    }
    if (g_send_fail || g_send_budget == 0) {
        g_stats.tx_fail++;
        return CANPORT_ERR_TX;
    }
    if (g_send_budget > 0) g_send_budget--;
    if (g_tx_n < TX_MAX) {
        g_tx[g_tx_n].id = id;
        g_tx[g_tx_n].dlc = len;
        memset(g_tx[g_tx_n].data, 0, 8);
        if (data) memcpy(g_tx[g_tx_n].data, data, len > 8 ? 8 : len);
        g_tx[g_tx_n].tick_ms = g_tick;
        g_tx_n++;
    }
    g_stats.tx_frames++;
    g_stats.tx_done++;
    return CANPORT_OK;
}

uint8_t CanPort_Poll(CanPort *p, CanFrame *out)
{
    (void)p;
    if (g_rx_tail == g_rx_head) return 0;
    *out = g_rx[g_rx_tail];
    g_rx_tail = (g_rx_tail + 1u) % RX_MAX;
    if (g_rx_tick_override) out->tick_ms = g_rx_override_tick;
    g_stats.rx_frames++;
    return 1;
}
uint16_t CanPort_Available(const CanPort *p)
{
    (void)p;
    return (uint16_t)((g_rx_head + RX_MAX - g_rx_tail) % RX_MAX);
}
const CanPortStats *CanPort_GetStats(CanPort *p)
{
    (void)p;
    g_stats.bus_off = g_bus_off;
    return &g_stats;
}
void CanPort_RecoverBusOff(CanPort *p) { (void)p; }
void CanPort_AbortTx(CanPort *p) { (void)p; }
void CanPort_AbortTag(CanPort *p, uint8_t tag) { (void)p; (void)tag; g_abort_tag_calls++; }
uint32_t stub_abort_tag_calls(void) { return g_abort_tag_calls; }
void CanPort_TxWatchdog(CanPort *p, uint32_t now_ms)
{
    (void)p; (void)now_ms;
}
uint32_t CanPort_TickMs(void) { return g_tick; }
