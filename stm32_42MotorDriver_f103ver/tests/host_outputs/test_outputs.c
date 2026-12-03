#include <assert.h>
#include <stdio.h>
#include "main.h"
#include "output_gpio.h"
#include "relay_control.h"

static uint16_t outputs = 0xffffu;
static unsigned writes;
void HAL_GPIO_WritePin(void *port, uint16_t pin, GPIO_PinState state)
{
    assert(port == OUT0_GPIO_Port);
    assert(pin == OUT0_Pin || pin == OUT1_Pin);
    if (state == GPIO_PIN_SET) outputs |= pin;
    else outputs &= (uint16_t)~pin;
    writes++;
}

int main(void)
{
    const uint16_t unrelated = (uint16_t)~(OUT0_Pin | OUT1_Pin);
    OutputGPIO_SetOut0(false);
    assert(!(outputs & OUT0_Pin) && (outputs & OUT1_Pin));
    OutputGPIO_SetOut1(false);
    assert(!(outputs & (OUT0_Pin | OUT1_Pin)));
    OutputGPIO_SetOut0(true);
    assert((outputs & OUT0_Pin) && !(outputs & OUT1_Pin));
    OutputGPIO_SetOut1(true);
    assert((outputs & (OUT0_Pin | OUT1_Pin)) == (OUT0_Pin | OUT1_Pin));
    RelayControl_Init();
    assert(!!(outputs & OUT0_Pin) == RELAY_OUT0_INVERT);
    assert(!!(outputs & OUT1_Pin) == RELAY_OUT1_INVERT);
    for (unsigned a = 0; a < 2; a++) {
        for (unsigned b = 0; b < 2; b++) {
            RelayControl_SetOut0(a != 0);
            RelayControl_SetOut1(b != 0);
            assert(!!(outputs & OUT0_Pin) == (a ^ RELAY_OUT0_INVERT));
            assert(!!(outputs & OUT1_Pin) == (b ^ RELAY_OUT1_INVERT));
            assert((outputs & unrelated) == unrelated);
        }
    }
    assert(writes == 14);
    puts("GPIO isolation, startup-off and polarity: PASS");
    return 0;
}
