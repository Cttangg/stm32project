#ifndef RELAY_CONTROL_H
#define RELAY_CONTROL_H

#include <stdbool.h>

/* 上层极性配置：0=高电平有效，1=低电平有效；可通过编译宏覆盖。 */
#ifndef RELAY_OUT0_INVERT
#define RELAY_OUT0_INVERT 0
#endif
#ifndef RELAY_OUT1_INVERT
#define RELAY_OUT1_INVERT 0
#endif
#if (RELAY_OUT0_INVERT != 0 && RELAY_OUT0_INVERT != 1) ||     (RELAY_OUT1_INVERT != 0 && RELAY_OUT1_INVERT != 1)
#error "Relay inversion must be 0 or 1"
#endif

/* 逻辑状态缓存，不代表继电器触点或负载反馈。 */
bool RelayControl_GetOut0(void);
bool RelayControl_GetOut1(void);
/* GPIO 初始化后调用，按各路极性输出逻辑关闭。 */
void RelayControl_Init(void);
void RelayControl_SetOut0(bool on);
void RelayControl_SetOut1(bool on);

#endif
