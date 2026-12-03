#ifndef MAIN_H
#define MAIN_H
#include <stdint.h>
typedef enum { GPIO_PIN_RESET = 0, GPIO_PIN_SET = 1 } GPIO_PinState;
#define OUT0_GPIO_Port ((void *)1)
#define OUT1_GPIO_Port ((void *)1)
#define OUT0_Pin (1u << 10)
#define OUT1_Pin (1u << 11)
void HAL_GPIO_WritePin(void *port, uint16_t pin, GPIO_PinState state);
#endif
