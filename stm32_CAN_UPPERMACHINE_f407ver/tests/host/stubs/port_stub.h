#ifndef TEST_PORT_STUB_H
#define TEST_PORT_STUB_H

#include "can_bus_port.h"

void stub_port_reset(void);
void stub_set_tick(uint32_t t);
void stub_advance(uint32_t d);
uint32_t stub_now(void);

void stub_rx_push(uint32_t id, const uint8_t *data, uint8_t len, uint32_t tick);
void stub_tx_clear(void);
uint32_t stub_tx_count(void);
const CanFrame *stub_tx_at(uint32_t i);
void stub_set_send_fail(int fail);
void stub_set_send_busy(int busy);
void stub_set_send_budget(int n);
void stub_set_bus_off(uint8_t off);
void stub_set_rx_tick_override(int enable, uint32_t tick);
uint32_t stub_abort_tag_calls(void);

#endif
