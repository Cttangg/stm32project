#ifndef TEST_FAKE_HAL_UART_H
#define TEST_FAKE_HAL_UART_H

#include <main.h>
#include <stdint.h>

void fake_uart_reset(void);
void fake_uart_set_tick(uint32_t t);
void fake_uart_advance(uint32_t d);

void fake_uart_push_tx_status(HAL_StatusTypeDef s);
void fake_uart_push_rx_status(HAL_StatusTypeDef s);

uint32_t fake_uart_tx_stream_len(void);
const uint8_t *fake_uart_tx_stream(void);
void fake_uart_tx_stream_clear(void);
uint32_t fake_uart_tx_calls(void);
uint32_t fake_uart_complete_tx(void);
uint32_t fake_uart_rearm_calls(void);
uint32_t fake_uart_abort_calls(void);

void fake_uart_fill_rx(uint16_t start, const uint8_t *data, uint16_t len);
void fake_uart_fire_rx(uint32_t event, uint16_t size);
void fake_uart_fire_rx_live(uint32_t event, uint16_t size, uint16_t live_pos);
void fake_uart_set_dmarx_state(HAL_DMA_StateTypeDef s);
void fake_uart_set_dmatx_state(HAL_DMA_StateTypeDef s);
void fake_uart_set_states(HAL_UART_StateTypeDef g, HAL_UART_StateTypeDef rx);
void fake_uart_set_cr3(uint32_t cr3);
void fake_uart_set_error(uint32_t err);
void fake_uart_fire_error(void);
uint32_t fake_uart_abort_rx_calls(void);
uint32_t fake_uart_abort_tx_calls(void);

#endif
