#include "output_gpio.h"
#include "main.h"

void OutputGPIO_SetOut0(bool high)
{
    HAL_GPIO_WritePin(OUT0_GPIO_Port, OUT0_Pin,
                      high ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

void OutputGPIO_SetOut1(bool high)
{
    HAL_GPIO_WritePin(OUT1_GPIO_Port, OUT1_Pin,
                      high ? GPIO_PIN_SET : GPIO_PIN_RESET);
}
