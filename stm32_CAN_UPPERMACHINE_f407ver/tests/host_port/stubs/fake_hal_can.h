#ifndef TEST_PORT_FAKE_HAL_CAN_H
#define TEST_PORT_FAKE_HAL_CAN_H

#include "main.h"

void fake_port_reset(void);
void fake_port_set_tick(uint32_t t);
void fake_port_advance(uint32_t d);

int fake_port_mailbox_free(uint32_t i);
uint32_t fake_port_submit_count(void);
uint32_t fake_port_last_abort_mask(void);
int fake_port_abort_calls(void);

void fake_port_complete_hw(uint32_t i);
void fake_port_fire_complete(uint32_t i);
void fake_port_dispatch_complete(uint32_t i);
void fake_port_fire_abort(uint32_t i);
void fake_port_set_add_complete(uint32_t i);
void fake_port_set_can_stop_status(HAL_StatusTypeDef st);
void fake_port_set_can_start_status(HAL_StatusTypeDef st);
void fake_port_set_tsr(uint32_t tsr);
void fake_port_set_error(uint32_t err);
void fake_port_fire_error(void);

#endif
