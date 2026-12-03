/* Host regression tests for the real Core/Lib/uart.c with a HAL fake. */
#include "main.h"
#include "fake_hal_uart.h"
#include "uart.h"
#include <stdio.h>
#include <string.h>

UART_HandleTypeDef huart1;
UART_HandleTypeDef huart2;
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t size);
DMA_HandleTypeDef hdma_usart1_rx;
DMA_HandleTypeDef hdma_usart1_tx;

static int g_fail, g_checks;
#define CHECK(c) do { g_checks++; if (!(c)) { g_fail++; printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); } } while (0)

static uint8_t g_rxcap[1024];
static uint16_t g_rxcnt;

static void rx_byte_cb(UART_Port port, uint8_t *data, uint16_t len)
{
    uint16_t i;
    (void)port;
    for (i = 0u; i < len; i++) {
        if (g_rxcnt < sizeof(g_rxcap)) g_rxcap[g_rxcnt++] = data[i];
    }
}

static void uart_setup(void)
{
    fake_uart_reset();
    UART_Init();
    CHECK(UART_Open(UART_P1) == UART_OK);
}

static void uart_rx_capture_enable(void)
{
    UART_Frame f;
    memset(&f, 0, sizeof(f));
    f.header_len = 0u;
    f.callback = rx_byte_cb;
    f.timeout_ms = 100u;
    CHECK(UART_RegisterFrame(UART_P1, &f) == UART_OK);
    g_rxcnt = 0u;
}

static void test_tx_busy_then_ok_no_loss(void)
{
    uint8_t data[6] = { 'A', 'B', 'C', 'D', 'E', 'F' };

    uart_setup();
    fake_uart_push_tx_status(HAL_BUSY);
    CHECK(UART_Send(UART_P1, data, 6u, 0) == UART_OK);
    CHECK(fake_uart_tx_stream_len() == 0u);
    CHECK(UART_GetStats(UART_P1)->tx_bytes == 0u);
    CHECK(UART_GetStats(UART_P1)->tx_bytes_queued == 6u);

    fake_uart_advance(2u);
    UART_Task();
    CHECK(fake_uart_tx_stream_len() == 6u);
    CHECK(memcmp(fake_uart_tx_stream(), data, 6u) == 0);
    CHECK(UART_GetStats(UART_P1)->tx_bytes == 6u);
    CHECK(UART_GetStats(UART_P1)->tx_kick_retry == 1u);

    CHECK(fake_uart_complete_tx() == 1u);
    CHECK(UART_GetStats(UART_P1)->tx_bytes_done == 6u);
    CHECK(!UART_IsSending(UART_P1));
}

static void test_tx_tail_retry_without_new_send(void)
{
    uint8_t data[100];
    uint16_t i;

    for (i = 0; i < sizeof(data); i++) data[i] = (uint8_t)(i * 3u + 1u);
    uart_setup();
    CHECK(UART_Send(UART_P1, data, sizeof(data), 0) == UART_OK);
    CHECK(fake_uart_tx_stream_len() == 64u);      /* 首块 UART_TX_CHUNK */
    CHECK(fake_uart_complete_tx() == 1u);

    UART_Task();                                   /* 没有新 Send, Task 续发 */
    CHECK(fake_uart_tx_stream_len() == 100u);
    CHECK(memcmp(fake_uart_tx_stream(), data, sizeof(data)) == 0);
    CHECK(fake_uart_complete_tx() == 1u);
    CHECK(!UART_IsSending(UART_P1));
}

static void test_tx_send_interleaved_with_completion(void)
{
    uint8_t a[64], b[64];
    uint16_t i;

    for (i = 0; i < 64u; i++) { a[i] = (uint8_t)i; b[i] = (uint8_t)(0x80u + i); }
    uart_setup();
    CHECK(UART_Send(UART_P1, a, sizeof(a), 0) == UART_OK);
    CHECK(fake_uart_tx_stream_len() == 64u);

    /* 忙时追加发送, 不得覆盖正在 DMA 的块 */
    CHECK(UART_Send(UART_P1, b, sizeof(b), 0) == UART_OK);
    CHECK(fake_uart_tx_stream_len() == 64u);
    CHECK(fake_uart_complete_tx() == 1u);
    UART_Task();
    CHECK(fake_uart_tx_stream_len() == 128u);
    CHECK(memcmp(fake_uart_tx_stream(), a, 64u) == 0);
    CHECK(memcmp(fake_uart_tx_stream() + 64u, b, 64u) == 0);
    CHECK(fake_uart_complete_tx() == 1u);
}

static void test_rx_size_dup_and_wrap(void)
{
    uint8_t d0[128], d1[128], d2[128], d3[128];
    uint16_t i;

    for (i = 0; i < 128u; i++) {
        d0[i] = (uint8_t)(i ^ 0x5Au);
        d1[i] = (uint8_t)(i + 0x11u);
        d2[i] = (uint8_t)(i * 3u + 0x22u);
        d3[i] = (uint8_t)(i ^ 0xA5u);
    }

    /* 1) IDLE70 -> 迟到 HT64 (live NDTR 仍在 70): 不得重复 */
    uart_setup();
    uart_rx_capture_enable();
    fake_uart_fill_rx(0u, d0, 70u);
    fake_uart_fire_rx_live(HAL_UART_RXEVENT_IDLE, 70u, 70u);
    UART_Task();
    CHECK(g_rxcnt == 70u && memcmp(g_rxcap, d0, 70u) == 0);
    fake_uart_fire_rx_live(HAL_UART_RXEVENT_HT, 64u, 70u);
    UART_Task();
    CHECK(g_rxcnt == 70u);

    /* 2) 新圈 IDLE8 -> 迟到 TC128 (live 仍在 8): 只搬旧尾 70..127 + 新头 0..7 */
    fake_uart_fill_rx(70u, d1 + 70u, 58u);
    fake_uart_fill_rx(0u, d2, 8u);
    fake_uart_fire_rx_live(HAL_UART_RXEVENT_IDLE, 8u, 8u);
    UART_Task();
    CHECK(g_rxcnt == 136u);
    CHECK(memcmp(g_rxcap + 70u, d1 + 70u, 58u) == 0);
    CHECK(memcmp(g_rxcap + 128u, d2, 8u) == 0);
    fake_uart_fire_rx_live(HAL_UART_RXEVENT_TC, 128u, 8u);
    UART_Task();
    CHECK(g_rxcnt == 136u);                         /* 迟到 TC 不复制 */

    /* 3) TC -> 重复 TC/IDLE128: 整圈只复制一次 */
    uart_setup();
    uart_rx_capture_enable();
    fake_uart_fill_rx(0u, d0, 128u);
    fake_uart_fire_rx_live(HAL_UART_RXEVENT_TC, 128u, 0u);
    UART_Task();
    CHECK(g_rxcnt == 128u && memcmp(g_rxcap, d0, 128u) == 0);
    fake_uart_fire_rx_live(HAL_UART_RXEVENT_TC, 128u, 0u);
    UART_Task();
    CHECK(g_rxcnt == 128u);
    fake_uart_fire_rx_live(HAL_UART_RXEVENT_IDLE, 128u, 0u);
    UART_Task();
    CHECK(g_rxcnt == 128u);

    /* 4) 正常 HT/TC 连续两圈: 精确比较完整字节流 */
    uart_setup();
    uart_rx_capture_enable();
    fake_uart_fill_rx(0u, d0, 64u);
    fake_uart_fire_rx_live(HAL_UART_RXEVENT_HT, 64u, 64u);
    UART_Task();
    fake_uart_fill_rx(64u, d1, 64u);
    fake_uart_fire_rx_live(HAL_UART_RXEVENT_TC, 128u, 0u);
    UART_Task();
    fake_uart_fill_rx(0u, d2, 64u);
    fake_uart_fire_rx_live(HAL_UART_RXEVENT_HT, 64u, 64u);
    UART_Task();
    fake_uart_fill_rx(64u, d3, 64u);
    fake_uart_fire_rx_live(HAL_UART_RXEVENT_TC, 128u, 0u);
    UART_Task();
    CHECK(g_rxcnt == 256u);
    CHECK(memcmp(g_rxcap, d0, 64u) == 0);
    CHECK(memcmp(g_rxcap + 64u, d1, 64u) == 0);
    CHECK(memcmp(g_rxcap + 128u, d2, 64u) == 0);
    CHECK(memcmp(g_rxcap + 192u, d3, 64u) == 0);
}
static void test_rx_task_budget(void)
{
    uint8_t buf[200];
    uint16_t i;

    for (i = 0; i < sizeof(buf); i++) buf[i] = (uint8_t)i;
    uart_setup();
    uart_rx_capture_enable();
    fake_uart_fill_rx(0u, buf, 128u);
    fake_uart_fire_rx(HAL_UART_RXEVENT_TC, 128u);
    fake_uart_fill_rx(0u, buf + 128u, 8u);
    fake_uart_fire_rx(HAL_UART_RXEVENT_IDLE, 8u);

    UART_Task();
    CHECK(g_rxcnt == 128u);  /* 单次预算 */
    UART_Task();
    CHECK(g_rxcnt == 136u);
}

static void test_error_running_vs_abort_and_rearm(void)
{
    uint8_t txd[4] = { 'A', 'B', 'C', 'D' };
    uint8_t more[2] = { 'E', 'F' };
    uint8_t rxbuf[6] = { 1, 2, 3, 4, 5, 6 };

    uart_setup();
    uart_rx_capture_enable();

    /* RX 错误但 RX DMA 真在运行, 且 TX 也在途: 不重启/不宣布 TX 完成 */
    CHECK(UART_Send(UART_P1, txd, 4u, 0) == UART_OK);
    fake_uart_set_states(HAL_UART_STATE_BUSY_TX, HAL_UART_STATE_BUSY_RX);
    fake_uart_set_cr3(USART_CR3_DMAT | USART_CR3_DMAR);
    fake_uart_set_dmarx_state(HAL_DMA_STATE_BUSY);
    fake_uart_set_dmatx_state(HAL_DMA_STATE_BUSY);
    fake_uart_set_error(HAL_UART_ERROR_ORE);
    fake_uart_fire_error();
    CHECK(UART_GetStats(UART_P1)->rx_error_running == 1u);
    CHECK(fake_uart_rearm_calls() == 1u);          /* 仅 Open 的一次 */
    CHECK(UART_IsSending(UART_P1));
    CHECK(UART_GetStats(UART_P1)->tx_bytes_done == 0u);

    /* 本地 HAL DMAError: gState/RxState 已 READY, 但两条 DMA stream 仍 BUSY */
    fake_uart_set_states(HAL_UART_STATE_READY, HAL_UART_STATE_READY);
    fake_uart_set_cr3(USART_CR3_DMAT | USART_CR3_DMAR);
    fake_uart_set_dmarx_state(HAL_DMA_STATE_BUSY);
    fake_uart_set_dmatx_state(HAL_DMA_STATE_BUSY);
    fake_uart_set_error(HAL_UART_ERROR_DMA);
    fake_uart_fire_error();
    CHECK(UART_GetStats(UART_P1)->rx_rearm_req == 1u);
    CHECK(fake_uart_rearm_calls() == 1u);          /* ISR 不重启 */
    CHECK(UART_IsSending(UART_P1));                /* TX 也还没在软件侧恢复 */

    fake_uart_push_rx_status(HAL_OK);
    fake_uart_advance(3u);
    UART_Task();                                    /* AbortReceive + 恢复 RX/TX */
    CHECK(fake_uart_abort_rx_calls() == 1u);
    CHECK(fake_uart_abort_tx_calls() == 1u);
    CHECK(fake_uart_rearm_calls() == 2u);
    CHECK(UART_GetStats(UART_P1)->rx_rearm_ok == 1u);
    CHECK(UART_GetStats(UART_P1)->tx_recover == 1u);
    CHECK(UART_GetStats(UART_P1)->tx_error_blocks == 1u);
    CHECK(UART_GetStats(UART_P1)->tx_bytes_error == 4u);
    CHECK(!UART_IsSending(UART_P1));

    /* 之后 RX 与 TX 都能继续工作 */
    fake_uart_fill_rx(0u, rxbuf, sizeof(rxbuf));
    fake_uart_fire_rx_live(HAL_UART_RXEVENT_IDLE, (uint16_t)sizeof(rxbuf),
                           (uint16_t)sizeof(rxbuf));
    UART_Task();
    CHECK(g_rxcnt == sizeof(rxbuf));
    CHECK(memcmp(g_rxcap, rxbuf, sizeof(rxbuf)) == 0);

    CHECK(UART_Send(UART_P1, more, sizeof(more), 0) == UART_OK);
    CHECK(fake_uart_tx_stream_len() == 4u + sizeof(more));
    CHECK(memcmp(fake_uart_tx_stream() + 4u, more, sizeof(more)) == 0);
    CHECK(fake_uart_complete_tx() == 1u);
}

static uint32_t g_len_calls, g_frame_calls;
static uint16_t g_last_len;
static uint16_t frame_get_len(const uint8_t *buf)
{
    g_len_calls++;
    return buf[2];
}
static void frame_cb(UART_Port port, uint8_t *data, uint16_t len)
{
    (void)port; (void)data;
    g_frame_calls++;
    g_last_len = len;
}

static void test_frame_length_not_stale_and_registration_limits(void)
{
    UART_Frame f;
    uint8_t b[8];

    uart_setup();
    memset(&f, 0, sizeof(f));
    f.header[0] = 0xAAu;
    f.header_len = 1u;
    f.max_len = 16u;
    f.length_offset = 2u;
    f.length_size = 1u;
    f.get_length = frame_get_len;
    f.callback = frame_cb;
    CHECK(UART_RegisterFrame(UART_P1, &f) == UART_OK);

    g_len_calls = g_frame_calls = 0;
    b[0] = 0xAAu; b[1] = 0x00u;
    fake_uart_fill_rx(0u, b, 2u);
    fake_uart_fire_rx(HAL_UART_RXEVENT_IDLE, 2u);
    UART_Task();
    CHECK(g_len_calls == 0u);                       /* 长度字段未到, 不得读陈旧 buf */

    b[0] = 5u;
    fake_uart_fill_rx(2u, b, 1u);
    fake_uart_fire_rx(HAL_UART_RXEVENT_IDLE, 3u);
    UART_Task();
    CHECK(g_len_calls == 1u);
    CHECK(g_frame_calls == 0u);

    b[0] = 0x11u; b[1] = 0x22u; b[2] = 0x33u; b[3] = 0x44u;
    fake_uart_fill_rx(3u, b, 4u);
    fake_uart_fire_rx(HAL_UART_RXEVENT_IDLE, 7u);
    UART_Task();
    CHECK(g_frame_calls == 1u);
    CHECK(g_last_len == 5u);

    /* 非法注册必须显式拒绝 */
    memset(&f, 0, sizeof(f));
    f.header_len = 5u; f.max_len = 16u;
    CHECK(UART_RegisterFrame(UART_P1, &f) == UART_ERR_PARAM);
    memset(&f, 0, sizeof(f));
    f.header_len = 1u; f.max_len = 129u;
    CHECK(UART_RegisterFrame(UART_P1, &f) == UART_ERR_PARAM);
    memset(&f, 0, sizeof(f));
    f.header_len = 1u; f.max_len = 16u; f.get_length = frame_get_len;
    CHECK(UART_RegisterFrame(UART_P1, &f) == UART_ERR_PARAM);
}

static void test_uart2_rx_isolated_from_cli(void)
{
    static USART_TypeDef usart2;
    static DMA_HandleTypeDef rx2, tx2;
    const uint8_t input[] = {0xAA, 0x55, 0x00, 0xFF};
    uint8_t output[4];
    uart_setup();
    memset(&huart2, 0, sizeof(huart2));
    memset(&usart2, 0, sizeof(usart2));
    memset(&rx2, 0, sizeof(rx2));
    memset(&tx2, 0, sizeof(tx2));
    huart2.Instance = &usart2;
    huart2.hdmarx = &rx2;
    huart2.hdmatx = &tx2;
    huart2.gState = HAL_UART_STATE_READY;
    huart2.RxState = HAL_UART_STATE_READY;
    CHECK(UART_Open(UART_P2) == UART_OK);
    CHECK(UART_Open(UART_P2) == UART_ERR_BUSY);
    fake_uart_fill_rx(0, input, sizeof(input));
    rx2.NDTR = 128u - sizeof(input);
    huart2.RxEventType = HAL_UART_RXEVENT_IDLE;
    HAL_UARTEx_RxEventCallback(&huart2, sizeof(input));
    CHECK(UART_Available(UART_P2) == sizeof(input));
    CHECK(UART_Available(UART_P1) == 0u);
    CHECK(UART_Read(UART_P2, output, sizeof(output)) == sizeof(output));
    CHECK(memcmp(output, input, sizeof(input)) == 0);
    CHECK(UART_GetStats(UART_P1)->rx_events == 0u);
    CHECK(UART_GetStats(UART_P2)->rx_events == 1u);
    CHECK(UART_Close(UART_P2) == UART_OK);
}

int main(void)
{
    printf("== real uart.c host tests ==\n");
    test_tx_busy_then_ok_no_loss();
    test_tx_tail_retry_without_new_send();
    test_tx_send_interleaved_with_completion();
    test_rx_size_dup_and_wrap();
    test_rx_task_budget();
    test_error_running_vs_abort_and_rearm();
    test_frame_length_not_stale_and_registration_limits();
    test_uart2_rx_isolated_from_cli();
    printf("checks=%d failures=%d\n", g_checks, g_fail);
    return g_fail ? 1 : 0;
}
