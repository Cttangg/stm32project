/**
 ******************************************************************************
 * @file    uart.h
 * @brief   STM32 通用串口库 — 基于 HAL_UART + DMA 环形接收
 *
 * 设计目标:
 *   - Linux tty 式抽象: 应用只调 UART_Init/Open/Send/Read/Task/RegisterFrame
 *   - 非阻塞收发: TX 环形缓冲 + DMA 链式; RX DMA CIRCULAR + IDLE → 软件环形
 *   - 帧协议可插拔: get_length / check / callback, 多协议链表共存
 *   - 多串口: 端口表预留 UART1~UART6, 本工程注册 USART1/USART2
 *   - 零 malloc / ISR 安全 / 裸机 RTOS 双栖 / 统一错误码 + 统计
 *
 * 硬件: STM32F407VET6, 底层 DMA 由 CubeMX 配置 (RX CIRCULAR, TX NORMAL).
 ******************************************************************************
 */
#ifndef __UART_H
#define __UART_H

#include "main.h"
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ========================================================================= */
/*  一、端口枚举 (预留多串口, 命名带 P 前缀避开 CMSIS 外设宏 UART4/UART5)       */
/* ========================================================================= */
typedef enum {
    UART_P1 = 0,   /* USART1  PA9(TX) PA10(RX)  APB2  DMA2-S7(TX) DMA2-S2(RX) */
    UART_P2 = 1,   /* USART2  */
    UART_P3 = 2,   /* USART3  */
    UART_P4 = 3,   /* UART4   */
    UART_P5 = 4,   /* UART5   */
    UART_P6 = 5,   /* USART6  */
    UART_PMAX
} UART_Port;

/* ========================================================================= */
/*  二、错误码                                                                */
/* ========================================================================= */
typedef enum {
    UART_OK       =  0,
    UART_ERR_PARAM = -1,
    UART_ERR_BUSY  = -2,
    UART_ERR_FULL  = -3,
    UART_ERR_NOTOPEN = -4,
} UART_Status;

/* ========================================================================= */
/*  三、帧协议                                                                */
/* ========================================================================= */
typedef uint16_t (*UART_FrameGetLength)(const uint8_t *buf);
typedef uint8_t  (*UART_FrameCheck)(const uint8_t *buf, uint16_t len);
typedef void     (*UART_FrameCallback)(UART_Port port, uint8_t *data, uint16_t len);

typedef struct UART_Frame {
    /* ── 用户配置 ── */
    uint8_t            header[4];
    uint8_t            header_len;      /* 0=逐字节回调; 1..4=帧头长度 */
    uint16_t           max_len;         /* 整帧最大长度, 不得超过 UART_FRAME_BUF(128) */
    uint8_t            length_offset;   /* get_length 读取的长度字段偏移 (相对帧首) */
    uint8_t            length_size;     /* 长度字段字节数 1..4; 使用 get_length 时必须非 0 */
    UART_FrameGetLength get_length;
    UART_FrameCheck     check;
    UART_FrameCallback  callback;
    uint32_t           timeout_ms;

    /* ── 内部状态 (勿改) ── */
    uint8_t            state;
    uint16_t           expected_len;
    uint16_t           recv_count;
    uint32_t           last_tick;
    struct UART_Frame *next;
} UART_Frame;

/* ========================================================================= */
/*  四、统计                                                                  */
/* ========================================================================= */
typedef struct {
    uint32_t rx_bytes;
    uint32_t tx_bytes;          /* 已由 HAL 接受并提交到 DMA 的字节 */
    uint32_t tx_bytes_queued;   /* UART_Send 实际写入 TX 环形的字节 */
    uint32_t tx_bytes_done;     /* TxCplt 确认完成的字节 */
    uint32_t rx_overflow;
    uint32_t tx_overflow;
    uint32_t uart_errors;
    uint32_t rx_errors;         /* PE/NE/FE/ORE */
    uint32_t rx_dma_errors;
    uint32_t rx_events;
    uint32_t rx_event_dup;      /* 同一位置重复/空增量 RxEvent */
    uint32_t rx_wrap_events;    /* 记录到回绕搬运的次数 */
    uint32_t rx_rearm_req;      /* ErrorCallback 请求主循环重启接收 */
    uint32_t rx_rearm_ok;       /* 主循环成功重启接收 */
    uint32_t rx_rearm_fail;     /* 主循环重启失败次数 */
    uint32_t rx_error_running;  /* 错误发生时 RX DMA 仍在运行, 未重启 */
    uint32_t tx_kick_retry;     /* HAL_BUSY/ERROR 后保留数据重试次数 */
    uint32_t tx_error_blocks;   /* DMA 错误时已提交但可能只发出一部分的块数 */
    uint32_t tx_bytes_error;    /* 上述块计入丢弃的字节 (可能已部分上线) */
    uint32_t tx_recover;        /* TX DMA 错误后成功恢复软件状态次数 */
    uint32_t rx_rearm_abort;    /* 恢复前成功停/复位旧 RX DMA 的次数 */
} UART_Stats;

/* ========================================================================= */
/*  五、公开 API                                                              */
/* ========================================================================= */

/** @brief 初始化端口表 (HAL_Init + 外设 Init 之后调用一次) */
void UART_Init(void);

/** @brief 打开串口 (使用 CubeMX 已初始化的 huart 句柄) */
UART_Status UART_Open(UART_Port port);

/** @brief 关闭串口, 停止 DMA */
UART_Status UART_Close(UART_Port port);

/** @brief 非阻塞发送, 实际入队字节数写入 *written */
UART_Status UART_Send(UART_Port port, const uint8_t *data, uint16_t len,
                      uint16_t *written);

/** @brief 是否正在发送 (1=忙 0=空闲) */
uint8_t UART_IsSending(UART_Port port);

/** @brief 查询 RX 环形缓冲可读字节数 */
uint16_t UART_Available(UART_Port port);

/** @brief 读取原始字节 */
uint16_t UART_Read(UART_Port port, uint8_t *buf, uint16_t max_len);

/** @brief 注册帧协议和回调 */
UART_Status UART_RegisterFrame(UART_Port port, UART_Frame *frame);

/** @brief 主循环周期调用: 环形→帧解析→回调 + 帧超时处理 */
void UART_Task(void);

/** @brief 调试统计 */
const UART_Stats *UART_GetStats(UART_Port port);

#ifdef __cplusplus
}
#endif

#endif /* __UART_H */
