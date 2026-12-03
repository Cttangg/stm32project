#include "relay_control.h"
#include "output_gpio.h"

static bool state0, state1;

bool RelayControl_GetOut0(void) { return state0; }
bool RelayControl_GetOut1(void) { return state1; }

void RelayControl_SetOut0(bool on)
{
    OutputGPIO_SetOut0(on != (RELAY_OUT0_INVERT != 0));
    state0 = on;
}

void RelayControl_SetOut1(bool on)
{
    OutputGPIO_SetOut1(on != (RELAY_OUT1_INVERT != 0));
    state1 = on;
}

void RelayControl_Init(void)
{
    RelayControl_SetOut0(false);
    RelayControl_SetOut1(false);
}
