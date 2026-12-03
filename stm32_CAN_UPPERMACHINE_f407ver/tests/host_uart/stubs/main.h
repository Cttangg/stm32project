/* Minimal fake HAL for compiling the real Core/Lib/uart.c on the host. */
#ifndef TEST_UART_MAIN_H
#define TEST_UART_MAIN_H

#include <stdint.h>
#include <stddef.h>

typedef enum { HAL_OK = 0, HAL_ERROR, HAL_BUSY, HAL_TIMEOUT } HAL_StatusTypeDef;
typedef enum { HAL_DMA_STATE_RESET = 0, HAL_DMA_STATE_READY, HAL_DMA_STATE_BUSY } HAL_DMA_StateTypeDef;
typedef enum {
    HAL_UART_STATE_RESET = 0x00u,
    HAL_UART_STATE_READY = 0x20u,
    HAL_UART_STATE_BUSY_TX = 0x21u,
    HAL_UART_STATE_BUSY_RX = 0x22u,
    HAL_UART_STATE_BUSY_TX_RX = 0x23u,
    HAL_UART_STATE_TIMEOUT = 0x24u,
    HAL_UART_STATE_ERROR = 0x25u
} HAL_UART_StateTypeDef;

typedef struct {
    volatile uint32_t CR3;
} USART_TypeDef;

typedef struct {
    uint16_t NDTR;
    HAL_DMA_StateTypeDef State;
} DMA_HandleTypeDef;

#define USART_CR3_DMAT 0x00000080u
#define USART_CR3_DMAR 0x00000040u

#define HAL_UART_RXEVENT_TC   0u
#define HAL_UART_RXEVENT_HT   1u
#define HAL_UART_RXEVENT_IDLE 2u

#define HAL_UART_ERROR_PE   0x00000001u
#define HAL_UART_ERROR_NE   0x00000002u
#define HAL_UART_ERROR_FE   0x00000004u
#define HAL_UART_ERROR_ORE  0x00000008u
#define HAL_UART_ERROR_DMA  0x00000010u

typedef struct {
    USART_TypeDef *Instance;
    DMA_HandleTypeDef *hdmarx;
    DMA_HandleTypeDef *hdmatx;
    HAL_UART_StateTypeDef gState;
    HAL_UART_StateTypeDef RxState;
    uint32_t ErrorCode;
    uint32_t RxEventType;
} UART_HandleTypeDef;

#define __HAL_DMA_GET_COUNTER(hdma) ((hdma)->NDTR)
#define __DMB() do { } while (0)
#define __get_PRIMASK() 0u
#define __disable_irq() do { } while (0)
#define __enable_irq()  do { } while (0)

uint32_t HAL_GetTick(void);
HAL_StatusTypeDef HAL_UART_Transmit_DMA(UART_HandleTypeDef *huart,
                                        uint8_t *data, uint16_t len);
HAL_StatusTypeDef HAL_UARTEx_ReceiveToIdle_DMA(UART_HandleTypeDef *huart,
                                               uint8_t *data, uint16_t len);
HAL_StatusTypeDef HAL_UART_Abort(UART_HandleTypeDef *huart);
HAL_StatusTypeDef HAL_UART_AbortTransmit(UART_HandleTypeDef *huart);
HAL_StatusTypeDef HAL_UART_AbortReceive(UART_HandleTypeDef *huart);

#endif
