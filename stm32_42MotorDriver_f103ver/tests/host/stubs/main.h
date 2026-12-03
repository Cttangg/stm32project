/* Host regression-test HAL stub (not part of firmware build). */
#ifndef TEST_STUB_MAIN_H
#define TEST_STUB_MAIN_H

#include <stdint.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum { HAL_OK = 0, HAL_ERROR, HAL_BUSY, HAL_TIMEOUT } HAL_StatusTypeDef;

typedef struct { uint32_t id; } GPIO_TypeDef;
extern GPIO_TypeDef stub_gpio_a;
extern GPIO_TypeDef stub_gpio_b;
#define GPIOA (&stub_gpio_a)
#define GPIOB (&stub_gpio_b)

#define GPIO_PIN_0   (1u << 0)
#define GPIO_PIN_5   (1u << 5)
#define GPIO_PIN_6   (1u << 6)
#define GPIO_PIN_7   (1u << 7)
#define GPIO_PIN_8   (1u << 8)
#define GPIO_PIN_9   (1u << 9)
#define GPIO_PIN_10  (1u << 10)
#define GPIO_PIN_11  (1u << 11)
#define GPIO_PIN_12  (1u << 12)

#define OUT0_Pin GPIO_PIN_10
#define OUT1_Pin GPIO_PIN_11
#define OUT0_GPIO_Port GPIOB
#define OUT1_GPIO_Port GPIOB
#define GPIO_PIN_RESET 0
#define GPIO_PIN_SET   1

#define GPIO_MODE_OUTPUT_PP 1
#define GPIO_MODE_OUTPUT_OD 2
#define GPIO_MODE_AF_OD     3
#define GPIO_PULLUP         1
#define GPIO_NOPULL         0
#define GPIO_SPEED_FREQ_LOW  0
#define GPIO_SPEED_FREQ_HIGH 3

typedef struct {
    uint32_t Pin;
    uint32_t Mode;
    uint32_t Pull;
    uint32_t Speed;
} GPIO_InitTypeDef;

void HAL_GPIO_Init(GPIO_TypeDef *port, GPIO_InitTypeDef *init);
void HAL_GPIO_WritePin(GPIO_TypeDef *port, uint16_t pin, int state);

typedef struct {
    volatile uint32_t CR1;
    volatile uint32_t CR2;
    volatile uint32_t SR2;
} I2C_TypeDef;

#define I2C_CR1_PE   (1u << 0)
#define I2C_SR2_BUSY (1u << 1)
#define I2C_MEMADD_SIZE_8BIT 1u
#define HAL_I2C_STATE_READY  0x20u

typedef struct {
    I2C_TypeDef *Instance;
    uint32_t     State;
    uint32_t     ErrorCode;
} I2C_HandleTypeDef;

extern I2C_HandleTypeDef hi2c1;

HAL_StatusTypeDef HAL_I2C_Mem_Read(I2C_HandleTypeDef *h, uint16_t addr,
                                   uint16_t reg, uint16_t size,
                                   uint8_t *buf, uint16_t len, uint32_t timeout);
HAL_StatusTypeDef HAL_I2C_Mem_Write(I2C_HandleTypeDef *h, uint16_t addr,
                                    uint16_t reg, uint16_t size,
                                    uint8_t *buf, uint16_t len, uint32_t timeout);
HAL_StatusTypeDef HAL_I2C_IsDeviceReady(I2C_HandleTypeDef *h, uint16_t addr,
                                        uint32_t trials, uint32_t timeout);

typedef struct {
    volatile uint32_t CR1;
    volatile uint32_t DIER;
    volatile uint32_t SR;
    volatile uint32_t EGR;
    volatile uint32_t CNT;
    volatile uint32_t PSC;
    volatile uint32_t ARR;
} TIM_TypeDef;

typedef struct { TIM_TypeDef *Instance; } TIM_HandleTypeDef;

#define TIM_CR1_CEN   (1u << 0)
#define TIM_CR1_ARPE  (1u << 7)
#define TIM_EGR_UG    (1u << 0)
#define TIM_FLAG_UPDATE (1u << 0)
#define TIM_IT_UPDATE   (1u << 0)

#define __HAL_TIM_ENABLE(h)          ((h)->Instance->CR1 |= TIM_CR1_CEN)
#define __HAL_TIM_DISABLE(h)         ((h)->Instance->CR1 &= ~TIM_CR1_CEN)
#define __HAL_TIM_SET_PRESCALER(h,v) ((h)->Instance->PSC = (v))
#define __HAL_TIM_SET_AUTORELOAD(h,v)((h)->Instance->ARR = (v))
#define __HAL_TIM_SET_COUNTER(h,v)   ((h)->Instance->CNT = (v))
#define __HAL_TIM_GET_COUNTER(h)     ((h)->Instance->CNT)
#define __HAL_TIM_GET_FLAG(h,f)      (((h)->Instance->SR & (f)) != 0u)
#define __HAL_TIM_CLEAR_FLAG(h,f)    ((h)->Instance->SR &= ~(f))
#define __HAL_TIM_ENABLE_IT(h,i)     ((h)->Instance->DIER |= (i))

typedef enum { TIM3_IRQn = 29 } IRQn_Type;
void HAL_NVIC_SetPriority(IRQn_Type irq, uint32_t preempt, uint32_t sub);
void HAL_NVIC_EnableIRQ(IRQn_Type irq);
void HAL_NVIC_ClearPendingIRQ(IRQn_Type irq);

/* Host has no PRIMASK; critical-section stubs are no-ops. */
uint32_t test_stub_get_primask(void);
void test_stub_disable_irq(void);
void test_stub_enable_irq(void);
#define __get_PRIMASK()      test_stub_get_primask()
#define __disable_irq()      test_stub_disable_irq()
#define __enable_irq()       test_stub_enable_irq()

uint32_t HAL_GetTick(void);
void HAL_Delay(uint32_t ms);
uint32_t HAL_GetUIDw0(void);

#ifdef __cplusplus
}
#endif

#endif /* TEST_STUB_MAIN_H */
