#include "vision_port.h"
#include "vision_link.h"
#include "uart.h"
#include <string.h>

static int transmit(const uint8_t *data,uint16_t length,uint16_t *written)
{
    return UART_Send(UART_P2,data,length,written);
}
static void receive(UART_Port port,uint8_t *data,uint16_t length)
{
    if(port==UART_P2) Vision_Feed(data,length,HAL_GetTick());
}
int VisionPort_Init(void)
{
    UART_Frame frame;
    Vision_Init(transmit);
    memset(&frame,0,sizeof(frame));
    /* 独立流解析器负责帧同步和CRC，避免UART通用帧缓冲128字节的限制。 */
    frame.callback=receive;
    return UART_RegisterFrame(UART_P2,&frame);
}
