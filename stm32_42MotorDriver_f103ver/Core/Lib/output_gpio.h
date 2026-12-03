#ifndef OUTPUT_GPIO_H
#define OUTPUT_GPIO_H

#include <stdbool.h>

/* 物理电平接口：true 为高，false 为低；不处理继电器有效极性。 */
void OutputGPIO_SetOut0(bool high);
void OutputGPIO_SetOut1(bool high);

#endif
