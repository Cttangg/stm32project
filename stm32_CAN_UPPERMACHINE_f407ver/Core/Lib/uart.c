/**
 ******************************************************************************
 * @file    uart.c
 * @brief   STM32 通用串口库实现 — HAL_UART + DMA 环形接收
 *
 * RX:  DMA CIRCULAR 持续写入 rx_dma_buf, IDLE/HT/TC 事件在
 *      HAL_UARTEx_RxEventCallback 中通过 NDTR 计算写入位置, 增量搬运到软件环形.
 * TX:  TX 环形缓冲 → DMA NORMAL 分块; 主循环预览-提交-消费, TxCplt ISR
 *      只清 busy, 下一块和失败重试均由 UART_Task 推进.
 *
 * 底层 DMA 由 CubeMX 配置: RX=CIRCULAR, TX=NORMAL.
 ******************************************************************************
 */
#include "uart.h"
#include <string.h>

extern UART_HandleTypeDef huart1;   /* USART1: PA9/PA10, DMA2-S7/S2 */
extern UART_HandleTypeDef huart2;   /* USART2: PA2/PA3, DMA1-S6/S5 */

/* ========================================================================= */
/*  常量                                                                      */
/* ========================================================================= */
#define UART_RX_DMA_SIZE  128
#define UART_RX_RING_SIZE 512
#define UART_TX_RING_SIZE 1024
#define UART_TX_CHUNK     64
#define UART_FRAME_BUF    128
#define UART_FRAME_MAX    4
/* 单次 UART_Task 最多处理的 RX 字节: 防止 CLI 高负载无限占用主循环 */
#define UART_RX_TASK_BUDGET 128u

/* ========================================================================= */
/*  软件环形缓冲 (单生产者-单消费者, ISR 安全)                                 */
/* ========================================================================= */
typedef struct {
    uint8_t           *buf;
    uint16_t           size;    /* 2^n */
    volatile uint16_t  write;
    volatile uint16_t  read;
    volatile uint32_t  overflow;
} UART_RingBuf;

static void rb_init(UART_RingBuf *rb, uint8_t *buf, uint16_t size) {
    rb->buf = buf; rb->size = size;
    rb->write = 0; rb->read = 0; rb->overflow = 0;
}
static uint16_t rb_avail(const UART_RingBuf *rb) {
    __DMB();
    return (uint16_t)(rb->write - rb->read) & (rb->size - 1);
}
static uint16_t rb_free(const UART_RingBuf *rb) {
    return (rb->size - 1 - rb_avail(rb));
}
static void rb_reset(UART_RingBuf *rb) {
    rb->write = 0; rb->read = 0; rb->overflow = 0;
}
static uint16_t rb_write_isr(UART_RingBuf *rb, const uint8_t *d, uint16_t n) {
    uint16_t f = rb_free(rb), i;
    if (n > f) { n = f; rb->overflow++; }
    for (i = 0; i < n; i++) {
        rb->buf[rb->write] = d[i];
        rb->write = (rb->write + 1) & (rb->size - 1);
    }
    __DMB();
    return n;
}
static uint16_t rb_read(UART_RingBuf *rb, uint8_t *dst, uint16_t max) {
    uint16_t a = rb_avail(rb), n = (a < max) ? a : max, i;
    for (i = 0; i < n; i++) {
        dst[i] = rb->buf[rb->read];
        rb->read = (rb->read + 1) & (rb->size - 1);
    }
    __DMB();
    return n;
}
/* 只预览不消费: TX DMA 启动失败时数据仍留在环形里, 不会丢字节 */
static uint16_t rb_peek(const UART_RingBuf *rb, uint8_t *dst, uint16_t max) {
    uint16_t a = rb_avail(rb), n = (a < max) ? a : max, i;
    uint16_t pos = rb->read;
    for (i = 0; i < n; i++) {
        dst[i] = rb->buf[pos];
        pos = (pos + 1) & (rb->size - 1);
    }
    return n;
}
/* HAL 已确认接收后才推进读指针 (提交语义) */
static void rb_skip(UART_RingBuf *rb, uint16_t n) {
    rb->read = (uint16_t)((rb->read + n) & (rb->size - 1));
    __DMB();
}

/* ========================================================================= */
/*  端口实例                                                                  */
/* ========================================================================= */
typedef struct {
    UART_HandleTypeDef *huart;     /* NULL = 未注册端口 */
    uint8_t             opened;

    /* RX */
    uint8_t             rx_dma_buf[UART_RX_DMA_SIZE];
    volatile uint16_t   rx_last_pos;      /* 上一次已搬运到的 DMA 位置 [0, SIZE) */
    UART_RingBuf        rx_rb;
    uint8_t             rx_rb_buf[UART_RX_RING_SIZE];
    volatile uint8_t    rx_rearm_pending; /* ErrorCallback 只置位, Task 负责重启 */
    volatile uint8_t    rx_at_boundary;   /* 已处理到环起点, 防重复 TC 整圈复制 */
    uint32_t            rx_rearm_at_ms;
    uint16_t            rx_rearm_attempts;

    /* TX */
    UART_RingBuf        tx_rb;
    uint8_t             tx_rb_buf[UART_TX_RING_SIZE];
    uint8_t             tx_temp[UART_TX_CHUNK];
    volatile uint8_t    tx_busy;          /* 仅主循环置 1, ISR 只清 0 */
    volatile uint8_t    tx_dma_len;       /* 当前 DMA 块长度 (完成统计用) */
    volatile uint8_t    tx_recover_pending; /* DMA 错误已停 TX, Task 恢复 */
    uint32_t            tx_retry_at_ms;

    /* Frame */
    uint8_t             frame_buf[UART_FRAME_BUF];
    uint16_t            frame_idx;
    UART_Frame         *frame_list;
    UART_Frame          frame_pool[UART_FRAME_MAX];
    uint8_t             frame_used;

    UART_Stats          stats;
} UART_Instance;

static UART_Instance g_uart[UART_PMAX];

static UART_Instance *find_inst(UART_HandleTypeDef *huart) {
    uint8_t i;
    for (i = 0; i < UART_PMAX; i++)
        if (g_uart[i].huart == huart) return &g_uart[i];
    return NULL;
}

/* ========================================================================= */
/*  TX: DMA 链式发送                                                          */
/* ========================================================================= */
/*
 * 仅主循环调用. 顺序:
 *   1. 预览环形数据到 tx_temp (不消费)
 *   2. 置 tx_busy 并启动 DMA
 *   3. 仅 HAL_OK 后推进读指针 (提交/完成分离)
 * HAL_BUSY/ERROR 时数据原样保留, 由 UART_Task 有界重试;
 * TxCplt ISR 只清 tx_busy, 不碰环形和 tx_temp, 避免与主循环竞争.
 */
static void tx_kick(UART_Instance *u) {
    uint16_t n;
    if (!u->opened || u->tx_busy) return;
    if (u->tx_retry_at_ms &&
        (int32_t)(HAL_GetTick() - u->tx_retry_at_ms) < 0) return;
    n = rb_peek(&u->tx_rb, u->tx_temp, UART_TX_CHUNK);
    if (n == 0) return;
    u->tx_busy = 1;
    u->tx_dma_len = (uint8_t)n;
    if (HAL_UART_Transmit_DMA(u->huart, u->tx_temp, n) != HAL_OK) {
        u->tx_busy = 0;
        u->tx_dma_len = 0;
        u->tx_retry_at_ms = HAL_GetTick() + 1u;
        u->stats.tx_kick_retry++;
        return;
    }
    rb_skip(&u->tx_rb, n);
    u->stats.tx_bytes += n;
    u->tx_retry_at_ms = 0;
}

/* ========================================================================= */
/*  Frame 解析 (链表)                                                         */
/* ========================================================================= */
static int frame_add(UART_Instance *u, UART_Frame *f) {
    UART_Frame *s;
    if (u->frame_used >= UART_FRAME_MAX) return UART_ERR_BUSY;
    s = &u->frame_pool[u->frame_used++];
    memcpy(s, f, sizeof(UART_Frame));
    s->next = u->frame_list;
    u->frame_list = s;
    s->state = 0; s->recv_count = 0;
    return UART_OK;
}

static void frame_feed(UART_Instance *u, uint8_t byte) {
    UART_Frame *f;
    if (u->frame_idx < UART_FRAME_BUF) u->frame_buf[u->frame_idx++] = byte;
    else { u->frame_idx = 0; return; }

    for (f = u->frame_list; f; f = f->next) {
        uint8_t hl = f->header_len;

        if (hl == 0) {  /* 逐字节回调 */
            if (f->callback) f->callback((UART_Port)(u - g_uart), &byte, 1);
            continue;
        }
        if (hl > 4 || u->frame_idx < hl) continue;

        if (f->state == 0) {  /* HEADER */
            uint8_t m = 1, j; uint16_t s = u->frame_idx - hl;
            for (j = 0; j < hl; j++)
                if (u->frame_buf[s + j] != f->header[j]) { m = 0; break; }
            if (!m) continue;
            if (s > 0) { memmove(u->frame_buf, &u->frame_buf[s], hl); u->frame_idx = hl; }
            f->recv_count = hl; f->state = 1; f->last_tick = HAL_GetTick();
        }
        if (f->state == 1) {  /* LENGTH */
            uint16_t el;
            if (f->get_length) {
                uint16_t need = (uint16_t)f->length_offset + f->length_size;
                /* 长度字段尚未收全时绝不能读陈旧 buf */
                if (f->length_size == 0u || u->frame_idx < need) continue;
                el = f->get_length(u->frame_buf);
            } else {
                el = hl;
            }
            if (el == 0 || el > f->max_len || el < hl) {
                f->state = 0; f->recv_count = 0; continue;
            }
            f->expected_len = el; f->state = 2;
        }
        if (f->state == 2 && u->frame_idx >= f->expected_len) f->state = 3;
        if (f->state == 3) {  /* CHECK */
            uint8_t ok = f->check ? f->check(u->frame_buf, f->expected_len) : 1;
            if (ok && f->callback)
                f->callback((UART_Port)(u - g_uart), u->frame_buf, f->expected_len);
            f->state = 0; f->recv_count = 0;
        }
    }
    if (u->frame_idx >= UART_FRAME_BUF) u->frame_idx = 0;
}

/* ========================================================================= */
/*  公开 API                                                                  */
/* ========================================================================= */

void UART_Init(void) {
    uint8_t i;
    for (i = 0; i < UART_PMAX; i++) {
        UART_Instance *u = &g_uart[i];
        memset(u, 0, sizeof(UART_Instance));
        rb_init(&u->rx_rb, u->rx_rb_buf, UART_RX_RING_SIZE);
        rb_init(&u->tx_rb, u->tx_rb_buf, UART_TX_RING_SIZE);
    }
    /* USART1: 调试命令行；USART2: 树莓派视觉通信。 */
    g_uart[UART_P1].huart = &huart1;
    g_uart[UART_P2].huart = &huart2;
}

UART_Status UART_Open(UART_Port port) {
    UART_Instance *u;
    UART_HandleTypeDef *hu;
    if (port >= UART_PMAX) return UART_ERR_PARAM;
    u = &g_uart[port];
    if (!u->huart) return UART_ERR_PARAM;   /* 端口未注册 */
    if (u->opened) return UART_ERR_BUSY;
    hu = u->huart;

    /* 清理状态 */
    rb_reset(&u->rx_rb); rb_reset(&u->tx_rb);
    u->rx_last_pos = 0;
    u->rx_rearm_pending = 0; u->rx_at_boundary = 0;
    u->rx_rearm_at_ms = 0; u->rx_rearm_attempts = 0;
    u->tx_busy = 0; u->tx_dma_len = 0; u->tx_retry_at_ms = 0;
    u->tx_recover_pending = 0;
    u->frame_list = NULL; u->frame_used = 0; u->frame_idx = 0;
    memset(&u->stats, 0, sizeof(u->stats));

    /* 启动 RX: DMA CIRCULAR + IDLE, 数据在 RxEventCallback 中搬运 */
    if (HAL_UARTEx_ReceiveToIdle_DMA(hu, u->rx_dma_buf, UART_RX_DMA_SIZE) != HAL_OK) {
        return UART_ERR_BUSY;
    }

    u->opened = 1;
    return UART_OK;
}

UART_Status UART_Close(UART_Port port) {
    UART_Instance *u;
    if (port >= UART_PMAX) return UART_ERR_PARAM;
    u = &g_uart[port];
    if (!u->opened) return UART_ERR_NOTOPEN;
    HAL_UART_Abort(u->huart);
    rb_reset(&u->rx_rb); rb_reset(&u->tx_rb);
    u->rx_rearm_pending = 0; u->tx_busy = 0; u->tx_dma_len = 0;
    u->tx_retry_at_ms = 0;
    u->opened = 0;
    return UART_OK;
}

UART_Status UART_Send(UART_Port port, const uint8_t *data, uint16_t len,
                      uint16_t *written) {
    UART_Instance *u;
    uint16_t w;
    if (port >= UART_PMAX) return UART_ERR_PARAM;
    u = &g_uart[port];
    if (!u->opened) return UART_ERR_NOTOPEN;
    if (!data || !len) return UART_ERR_PARAM;

    w = rb_write_isr(&u->tx_rb, data, len);
    u->stats.tx_bytes_queued += w;
    u->stats.tx_overflow = u->tx_rb.overflow;
    if (written) *written = w;
    tx_kick(u);   /* 主循环上下文, 与 TxCplt ISR 通过 tx_busy 串行 */
    return (w == len) ? UART_OK : UART_ERR_FULL;
}

uint8_t UART_IsSending(UART_Port port) {
    if (port >= UART_PMAX) return 0;
    return g_uart[port].tx_busy || (rb_avail(&g_uart[port].tx_rb) > 0);
}

uint16_t UART_Available(UART_Port port) {
    if (port >= UART_PMAX) return 0;
    return rb_avail(&g_uart[port].rx_rb);
}

uint16_t UART_Read(UART_Port port, uint8_t *buf, uint16_t max_len) {
    if (port >= UART_PMAX || !buf || !max_len) return 0;
    return rb_read(&g_uart[port].rx_rb, buf, max_len);
}

UART_Status UART_RegisterFrame(UART_Port port, UART_Frame *frame) {
    UART_Instance *u;
    if (port >= UART_PMAX || !frame) return UART_ERR_PARAM;
    u = &g_uart[port];
    if (!u->opened) return UART_ERR_NOTOPEN;

    /* 显式限制: 帧头最多 4 字节; 整帧不得超出解析缓冲; get_length 的长度字段必须
       完整落在已接收的帧头/前缀内, 否则报参数错误而不是读陈旧数据. */
    if (frame->header_len > 4u || frame->max_len > UART_FRAME_BUF) return UART_ERR_PARAM;
    if (frame->header_len && frame->max_len < frame->header_len) return UART_ERR_PARAM;
    if (frame->get_length) {
        uint16_t need;
        if (frame->length_size == 0u || frame->length_size > 4u) return UART_ERR_PARAM;
        need = (uint16_t)frame->length_offset + frame->length_size;
        if (need > UART_FRAME_BUF || need > frame->max_len) return UART_ERR_PARAM;
    }
    if (frame->timeout_ms == 0) frame->timeout_ms = 100;
    return (UART_Status)frame_add(u, frame);
}

void UART_Task(void) {
    uint8_t i;
    uint32_t now = HAL_GetTick();

    for (i = 0; i < UART_PMAX; i++) {
        UART_Instance *u = &g_uart[i];
        UART_Frame *f;
        uint16_t budget;
        uint8_t byte;
        if (!u->opened) continue;

        /* 入口快照 + 预算: 本次最多处理 budget 字节, 剩余留到下次 Task.
           CLI 解析仍在本函数 (帧回调) 中执行, 绝不在 ISR 中执行. */
        budget = rb_avail(&u->rx_rb);
        if (budget > UART_RX_TASK_BUDGET) budget = UART_RX_TASK_BUDGET;
        while (budget-- && rb_read(&u->rx_rb, &byte, 1)) {
            frame_feed(u, byte);
            u->stats.rx_bytes++;
        }

        /* TX DMA 错误恢复: HAL 已结束 TX, 当前已提交块可能部分上线, 计数后丢弃,
           之后队列继续; 正常 TxCplt 路径不受影响. */
        if (u->tx_recover_pending) {
            if (HAL_UART_AbortTransmit(u->huart) == HAL_OK) {
                if (u->tx_dma_len != 0u) {
                    u->stats.tx_error_blocks++;
                    u->stats.tx_bytes_error += u->tx_dma_len;
                }
                u->tx_dma_len = 0u;
                u->tx_busy = 0u;
                u->tx_recover_pending = 0u;
                u->tx_retry_at_ms = 0u;
                u->stats.tx_recover++;
            }
        }

        /* RX 错误后的有界重启: 先停/复位旧 DMA, 再在关中断窗口内
           启动并同时清 cursor, 防止首个 RX 事件读到旧 cursor. */
        if (u->rx_rearm_pending &&
            (int32_t)(now - u->rx_rearm_at_ms) >= 0) {
            if (HAL_UART_AbortReceive(u->huart) == HAL_OK) {
                uint32_t primask;
                HAL_StatusTypeDef st;
                u->stats.rx_rearm_abort++;
                primask = __get_PRIMASK();
                __disable_irq();
                st = HAL_UARTEx_ReceiveToIdle_DMA(u->huart, u->rx_dma_buf,
                                                  UART_RX_DMA_SIZE);
                if (st == HAL_OK) {
                    u->rx_last_pos = 0;
                    u->rx_at_boundary = 0;
                }
                if (!primask) __enable_irq();
                if (st == HAL_OK) {
                    u->rx_rearm_pending = 0;
                    u->rx_rearm_attempts = 0;
                    u->rx_rearm_at_ms = 0;
                    u->stats.rx_rearm_ok++;
                } else {
                    if (u->rx_rearm_attempts < 0xFFFFu) u->rx_rearm_attempts++;
                    u->rx_rearm_at_ms = now +
                        ((u->rx_rearm_attempts > 5u) ? 50u : 2u);
                    u->stats.rx_rearm_fail++;
                }
            } else {
                if (u->rx_rearm_attempts < 0xFFFFu) u->rx_rearm_attempts++;
                u->rx_rearm_at_ms = now +
                    ((u->rx_rearm_attempts > 5u) ? 50u : 2u);
                u->stats.rx_rearm_fail++;
            }
        }

        for (f = u->frame_list; f; f = f->next) {
            if (f->state != 0) {   /* 非 HEADER 态, 超时复位 */
                if (now - f->last_tick > f->timeout_ms) {
                    f->state = 0; f->recv_count = 0;
                }
            }
        }

        /* 尾包/启动失败重试: 不依赖新的 UART_Send */
        tx_kick(u);
    }
}

const UART_Stats *UART_GetStats(UART_Port port) {
    if (port >= UART_PMAX) return NULL;
    g_uart[port].stats.rx_overflow = g_uart[port].rx_rb.overflow;
    return &g_uart[port].stats;
}

/* ========================================================================= */
/*  HAL 回调 (弱函数覆盖, 由 USART/DMA ISR 触发)                              */
/* ========================================================================= */
/*
 * RX 事件只作为“现在该搬运”的触发; 位置以回调时刻的实时 NDTR 为准.
 * 这样即使 IDLE/HT/TC 因同优先级中断延迟而乱序, 也不会把历史事件位置
 * 当成新回绕. 规则:
 *   - live == last: 无新增; 仅当 TC 且 last==0 且尚未在边界时按整圈处理
 *   - live > last: 搬 [last, live)
 *   - live < last: 搬 [last,SIZE) + [0,live), 记一次回绕
 * 整圈覆盖仍不可检测; 连续 TC 在无中间位置时只算一次 (rx_at_boundary).
 */
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size) {
    UART_Instance *u = find_inst(huart);
    uint16_t lpos, live;
    uint32_t evt;
    uint16_t ndtr;

    (void)Size;
    if (!u || !u->opened || !huart->hdmarx) return;

    u->stats.rx_events++;
    evt = huart->RxEventType;
    lpos = u->rx_last_pos;
    ndtr = (uint16_t)__HAL_DMA_GET_COUNTER(huart->hdmarx);
    live = (uint16_t)((UART_RX_DMA_SIZE - ndtr) & (UART_RX_DMA_SIZE - 1u));

    if (live == lpos) {
        if (evt == HAL_UART_RXEVENT_TC && live == 0u && !u->rx_at_boundary) {
            /* 首个完整圈, 或中间没有可观测 HT/IDLE 的整圈 */
            rb_write_isr(&u->rx_rb, u->rx_dma_buf, UART_RX_DMA_SIZE);
            u->rx_at_boundary = 1u;
            u->stats.rx_wrap_events++;
        } else {
            u->stats.rx_event_dup++;
        }
        return;
    }

    if (live > lpos) {
        rb_write_isr(&u->rx_rb, &u->rx_dma_buf[lpos],
                     (uint16_t)(live - lpos));
    } else {
        rb_write_isr(&u->rx_rb, &u->rx_dma_buf[lpos],
                     (uint16_t)(UART_RX_DMA_SIZE - lpos));
        if (live > 0u) rb_write_isr(&u->rx_rb, u->rx_dma_buf, live);
        u->stats.rx_wrap_events++;
    }
    u->rx_last_pos = live;
    u->rx_at_boundary = (uint8_t)((live == 0u) ? 1u : 0u);
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart) {
    UART_Instance *u = find_inst(huart);
    if (!u || !u->opened) return;
    /* 短路径: 只清忙碌并记账; 下一块由 UART_Task 启动 */
    u->stats.tx_bytes_done += u->tx_dma_len;
    u->tx_dma_len = 0u;
    u->tx_busy = 0u;
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart) {
    UART_Instance *u = find_inst(huart);
    uint32_t err;
    uint8_t dma_err, rx_active, tx_active;

    if (!u) return;

    err = huart->ErrorCode;
    u->stats.uart_errors++;
    if (err & (HAL_UART_ERROR_PE | HAL_UART_ERROR_NE |
               HAL_UART_ERROR_FE | HAL_UART_ERROR_ORE))
        u->stats.rx_errors++;
    if (err & HAL_UART_ERROR_DMA) u->stats.rx_dma_errors++;
    if (!u->opened) return;

    /* DMAError 会结束 TX/RX 并改 gState/RxState, 但 DMA stream State 可能仍 BUSY. */
    dma_err = (uint8_t)((err & HAL_UART_ERROR_DMA) ? 1u : 0u);
    rx_active = (uint8_t)((!dma_err) &&
        (huart->RxState == HAL_UART_STATE_BUSY_RX ||
         huart->RxState == HAL_UART_STATE_BUSY_TX_RX) &&
        huart->Instance && (huart->Instance->CR3 & USART_CR3_DMAR) &&
        huart->hdmarx && huart->hdmarx->State == HAL_DMA_STATE_BUSY);
    tx_active = (uint8_t)((!dma_err) &&
        (huart->gState == HAL_UART_STATE_BUSY_TX ||
         huart->gState == HAL_UART_STATE_BUSY_TX_RX) &&
        huart->Instance && (huart->Instance->CR3 & USART_CR3_DMAT) &&
        huart->hdmatx && huart->hdmatx->State == HAL_DMA_STATE_BUSY);

    if (rx_active) {
        u->stats.rx_error_running++;
    } else {
        if (!u->rx_rearm_pending) {
            u->stats.rx_rearm_req++;
            u->rx_rearm_attempts = 0u;
        }
        u->rx_rearm_pending = 1u;
        u->rx_rearm_at_ms = HAL_GetTick() + 2u;
    }

    if (!tx_active && (u->tx_busy || u->tx_dma_len || u->tx_recover_pending)) {
        u->tx_recover_pending = 1u;
    }
}
