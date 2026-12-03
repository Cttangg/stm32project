#include "fake_hal_uart.h"
#include <string.h>

extern UART_HandleTypeDef huart1;
extern DMA_HandleTypeDef hdma_usart1_rx;
extern DMA_HandleTypeDef hdma_usart1_tx;

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart);
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size);
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart);

static USART_TypeDef g_usart;
static uint32_t g_tick = 1000u;
static HAL_StatusTypeDef g_tx_status[32];
static uint8_t g_tx_si, g_tx_so;
static HAL_StatusTypeDef g_rx_status[16];
static uint8_t g_rx_si, g_rx_so;
static uint8_t g_tx_stream[8192];
static uint32_t g_tx_stream_n;
static uint32_t g_tx_calls;
static uint32_t g_tx_pending_len;
static uint32_t g_rearm_calls;
static uint32_t g_abort_calls;
static uint32_t g_abort_rx_calls;
static uint32_t g_abort_tx_calls;
static uint8_t *g_rx_buf;
static uint16_t g_rx_size;

void fake_uart_reset(void)
{
    g_tick = 1000u;
    g_tx_si = g_tx_so = 0u;
    g_rx_si = g_rx_so = 0u;
    g_tx_stream_n = 0u;
    g_tx_calls = 0u;
    g_tx_pending_len = 0u;
    g_rearm_calls = 0u;
    g_abort_calls = 0u;
    g_abort_rx_calls = 0u;
    g_abort_tx_calls = 0u;
    g_rx_buf = 0;
    g_rx_size = 0u;
    memset(&g_usart, 0, sizeof(g_usart));
    memset(&huart1, 0, sizeof(huart1));
    memset(&hdma_usart1_rx, 0, sizeof(hdma_usart1_rx));
    memset(&hdma_usart1_tx, 0, sizeof(hdma_usart1_tx));
    huart1.Instance = &g_usart;
    huart1.hdmarx = &hdma_usart1_rx;
    huart1.hdmatx = &hdma_usart1_tx;
    huart1.gState = HAL_UART_STATE_READY;
    huart1.RxState = HAL_UART_STATE_READY;
    hdma_usart1_rx.State = HAL_DMA_STATE_READY;
    hdma_usart1_tx.State = HAL_DMA_STATE_READY;
}

void fake_uart_set_tick(uint32_t t) { g_tick = t; }
void fake_uart_advance(uint32_t d) { g_tick += d; }
uint32_t HAL_GetTick(void) { return g_tick; }

void fake_uart_push_tx_status(HAL_StatusTypeDef s)
{
    g_tx_status[g_tx_si++ & 31u] = s;
}
void fake_uart_push_rx_status(HAL_StatusTypeDef s)
{
    g_rx_status[g_rx_si++ & 15u] = s;
}

uint32_t fake_uart_tx_stream_len(void) { return g_tx_stream_n; }
const uint8_t *fake_uart_tx_stream(void) { return g_tx_stream; }
void fake_uart_tx_stream_clear(void) { g_tx_stream_n = 0u; }
uint32_t fake_uart_tx_calls(void) { return g_tx_calls; }
uint32_t fake_uart_rearm_calls(void) { return g_rearm_calls; }
uint32_t fake_uart_abort_calls(void) { return g_abort_calls; }
uint32_t fake_uart_abort_rx_calls(void) { return g_abort_rx_calls; }
uint32_t fake_uart_abort_tx_calls(void) { return g_abort_tx_calls; }

HAL_StatusTypeDef HAL_UART_Transmit_DMA(UART_HandleTypeDef *huart,
                                        uint8_t *data, uint16_t len)
{
    HAL_StatusTypeDef st = HAL_OK;
    (void)huart;
    g_tx_calls++;
    if (g_tx_so != g_tx_si) st = g_tx_status[g_tx_so++ & 31u];
    if (st != HAL_OK) return st;
    if (g_tx_stream_n + len <= sizeof(g_tx_stream)) {
        memcpy(&g_tx_stream[g_tx_stream_n], data, len);
        g_tx_stream_n += len;
    }
    g_tx_pending_len = len;
    huart->gState = HAL_UART_STATE_BUSY_TX;
    huart->Instance->CR3 |= USART_CR3_DMAT;
    hdma_usart1_tx.State = HAL_DMA_STATE_BUSY;
    return HAL_OK;
}

uint32_t fake_uart_complete_tx(void)
{
    if (g_tx_pending_len == 0u) return 0u;
    g_tx_pending_len = 0u;
    huart1.gState = HAL_UART_STATE_READY;
    huart1.Instance->CR3 &= ~USART_CR3_DMAT;
    hdma_usart1_tx.State = HAL_DMA_STATE_READY;
    HAL_UART_TxCpltCallback(&huart1);
    return 1u;
}

HAL_StatusTypeDef HAL_UARTEx_ReceiveToIdle_DMA(UART_HandleTypeDef *huart,
                                               uint8_t *data, uint16_t len)
{
    HAL_StatusTypeDef st = HAL_OK;
    (void)huart;
    g_rearm_calls++;
    if (huart->RxState != HAL_UART_STATE_READY) return HAL_BUSY;
    if (g_rx_so != g_rx_si) st = g_rx_status[g_rx_so++ & 15u];
    if (st != HAL_OK) return st;
    g_rx_buf = data;
    g_rx_size = len;
    huart->RxState = HAL_UART_STATE_BUSY_RX;
    huart->Instance->CR3 |= USART_CR3_DMAR;
    hdma_usart1_rx.State = HAL_DMA_STATE_BUSY;
    hdma_usart1_rx.NDTR = len;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_UART_AbortReceive(UART_HandleTypeDef *huart)
{
    g_abort_rx_calls++;
    huart->Instance->CR3 &= ~USART_CR3_DMAR;
    huart->RxState = HAL_UART_STATE_READY;
    hdma_usart1_rx.State = HAL_DMA_STATE_READY;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_UART_AbortTransmit(UART_HandleTypeDef *huart)
{
    g_abort_tx_calls++;
    huart->Instance->CR3 &= ~USART_CR3_DMAT;
    huart->gState = HAL_UART_STATE_READY;
    hdma_usart1_tx.State = HAL_DMA_STATE_READY;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_UART_Abort(UART_HandleTypeDef *huart)
{
    g_abort_calls++;
    (void)HAL_UART_AbortReceive(huart);
    (void)HAL_UART_AbortTransmit(huart);
    return HAL_OK;
}

void fake_uart_fill_rx(uint16_t start, const uint8_t *data, uint16_t len)
{
    uint16_t i;
    if (!g_rx_buf) return;
    for (i = 0; i < len; i++) {
        uint16_t pos = (uint16_t)((start + i) % g_rx_size);
        g_rx_buf[pos] = data[i];
    }
}

void fake_uart_fire_rx_live(uint32_t event, uint16_t size, uint16_t live_pos)
{
    huart1.RxEventType = event;
    if (live_pos == 0u) hdma_usart1_rx.NDTR = g_rx_size;
    else hdma_usart1_rx.NDTR = (uint16_t)(g_rx_size - live_pos);
    HAL_UARTEx_RxEventCallback(&huart1, size);
}

void fake_uart_fire_rx(uint32_t event, uint16_t size)
{
    uint16_t live;
    if (event == HAL_UART_RXEVENT_TC) live = 0u;
    else if (event == HAL_UART_RXEVENT_HT) live = (uint16_t)(g_rx_size / 2u);
    else live = size;
    fake_uart_fire_rx_live(event, size, live);
}

void fake_uart_set_dmarx_state(HAL_DMA_StateTypeDef s)
{
    hdma_usart1_rx.State = s;
}
void fake_uart_set_dmatx_state(HAL_DMA_StateTypeDef s)
{
    hdma_usart1_tx.State = s;
}
void fake_uart_set_states(HAL_UART_StateTypeDef g, HAL_UART_StateTypeDef rx)
{
    huart1.gState = g;
    huart1.RxState = rx;
}
void fake_uart_set_cr3(uint32_t cr3) { huart1.Instance->CR3 = cr3; }
void fake_uart_set_error(uint32_t err) { huart1.ErrorCode = err; }
void fake_uart_fire_error(void) { HAL_UART_ErrorCallback(&huart1); }
