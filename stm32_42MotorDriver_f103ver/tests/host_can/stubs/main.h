/* Host fake HAL CAN types for testing the real Core/Lib/can.c. */
#ifndef TEST_CAN_MAIN_H
#define TEST_CAN_MAIN_H

#include <stdint.h>
#include <stddef.h>

typedef enum { HAL_OK = 0, HAL_ERROR, HAL_BUSY, HAL_TIMEOUT } HAL_StatusTypeDef;
typedef enum { DISABLE = 0, ENABLE = 1 } FunctionalState;
typedef enum { RESET = 0, SET = 1 } FlagStatus;

typedef struct {
    volatile uint32_t ESR;
    volatile uint32_t RF0R;
    volatile uint32_t TSR;
} CAN_TypeDef;

typedef struct {
    uint32_t Prescaler;
    uint32_t Mode;
    uint32_t SyncJumpWidth;
    uint32_t TimeSeg1;
    uint32_t TimeSeg2;
    FunctionalState TimeTriggeredMode;
    FunctionalState AutoBusOff;
    FunctionalState AutoWakeUp;
    FunctionalState AutoRetransmission;
    FunctionalState ReceiveFifoLocked;
    FunctionalState TransmitFifoPriority;
} CAN_InitTypeDef;

typedef struct {
    CAN_TypeDef *Instance;
    CAN_InitTypeDef Init;
} CAN_HandleTypeDef;

typedef struct {
    uint32_t StdId;
    uint32_t ExtId;
    uint32_t IDE;
    uint32_t RTR;
    uint32_t DLC;
    FunctionalState TransmitGlobalTime;
} CAN_TxHeaderTypeDef;

typedef struct {
    uint32_t StdId;
    uint32_t ExtId;
    uint32_t IDE;
    uint32_t RTR;
    uint32_t DLC;
    uint32_t Timestamp;
    uint32_t FilterMatchIndex;
} CAN_RxHeaderTypeDef;

typedef struct {
    uint32_t FilterIdHigh;
    uint32_t FilterIdLow;
    uint32_t FilterMaskIdHigh;
    uint32_t FilterMaskIdLow;
    uint32_t FilterFIFOAssignment;
    uint32_t FilterBank;
    uint32_t FilterMode;
    uint32_t FilterScale;
    uint32_t FilterActivation;
    uint32_t SlaveStartFilterBank;
} CAN_FilterTypeDef;

extern CAN_TypeDef g_fake_can_regs;
#define CAN1 (&g_fake_can_regs)

#define CAN_MODE_NORMAL 0u
#define CAN_SJW_1TQ 0u
#define CAN_BS1_6TQ 5u
#define CAN_BS2_1TQ 0u
#define CAN_ID_STD 0u
#define CAN_RTR_DATA 0u

#define CAN_TX_MAILBOX0 0x00000001u
#define CAN_TX_MAILBOX1 0x00000002u
#define CAN_TX_MAILBOX2 0x00000004u

#define CAN_IT_RX_FIFO0_MSG_PENDING 0x00000001u
#define CAN_IT_TX_MAILBOX_EMPTY     0x00000002u
#define CAN_IT_BUSOFF               0x00000004u
#define CAN_IT_ERROR_WARNING        0x00000008u
#define CAN_IT_ERROR_PASSIVE        0x00000010u
#define CAN_IT_LAST_ERROR_CODE      0x00000020u

#define CAN_RX_FIFO0 0u
#define CAN_FILTER_FIFO0 0u
#define CAN_FILTERMODE_IDMASK 0u
#define CAN_FILTERSCALE_32BIT 0u
#define CAN_FILTER_ENABLE 1u

#define CAN_ESR_BOFF 0x00000004u
#define CAN_ESR_EPVF 0x00000002u
#define CAN_ESR_EWGF 0x00000001u
#define CAN_RF0R_FOVR0 0x00000010u

#define HAL_CAN_ERROR_TX_ALST0 0x00000001u
#define HAL_CAN_ERROR_TX_TERR0 0x00000002u
#define HAL_CAN_ERROR_TX_ALST1 0x00000004u
#define HAL_CAN_ERROR_TX_TERR1 0x00000008u
#define HAL_CAN_ERROR_TX_ALST2 0x00000010u
#define HAL_CAN_ERROR_TX_TERR2 0x00000020u
#define HAL_CAN_ERROR_BOF      0x00000040u

typedef enum {
    CAN1_RX0_IRQn = 20,
    CAN1_SCE_IRQn = 21,
    CAN1_TX_IRQn = 19
} IRQn_Type;

void HAL_NVIC_SetPriority(IRQn_Type irq, uint32_t preempt, uint32_t sub);
void HAL_NVIC_EnableIRQ(IRQn_Type irq);

uint32_t HAL_GetTick(void);
void HAL_Delay(uint32_t ms);

HAL_StatusTypeDef HAL_CAN_Init(CAN_HandleTypeDef *hcan);
HAL_StatusTypeDef HAL_CAN_ConfigFilter(CAN_HandleTypeDef *hcan, const CAN_FilterTypeDef *f);
HAL_StatusTypeDef HAL_CAN_Start(CAN_HandleTypeDef *hcan);
HAL_StatusTypeDef HAL_CAN_Stop(CAN_HandleTypeDef *hcan);
HAL_StatusTypeDef HAL_CAN_ActivateNotification(CAN_HandleTypeDef *hcan, uint32_t it);
HAL_StatusTypeDef HAL_CAN_AddTxMessage(CAN_HandleTypeDef *hcan, CAN_TxHeaderTypeDef *hdr,
                                       const uint8_t data[], uint32_t *pTxMailbox);
uint32_t HAL_CAN_GetTxMailboxesFreeLevel(CAN_HandleTypeDef *hcan);
uint32_t HAL_CAN_GetRxFifoFillLevel(CAN_HandleTypeDef *hcan, uint32_t fifo);
HAL_StatusTypeDef HAL_CAN_GetRxMessage(CAN_HandleTypeDef *hcan, uint32_t fifo,
                                       CAN_RxHeaderTypeDef *hdr, uint8_t data[]);
HAL_StatusTypeDef HAL_CAN_AbortTxRequest(CAN_HandleTypeDef *hcan, uint32_t mask);
uint32_t HAL_CAN_GetError(CAN_HandleTypeDef *hcan);

/* PRIMASK simulation (shared with the fake HAL to detect the TX race window) */
uint32_t fake_irq_save(void);
void fake_irq_disable(void);
void fake_irq_enable(void);
#define __get_PRIMASK() fake_irq_save()
#define __disable_irq() fake_irq_disable()
#define __enable_irq()  fake_irq_enable()
#define __DMB()         do { } while (0)

#endif
