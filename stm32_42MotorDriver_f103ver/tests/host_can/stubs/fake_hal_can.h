#ifndef TEST_FAKE_HAL_CAN_H
#define TEST_FAKE_HAL_CAN_H

#include "main.h"

#define FAKE_CAN_SLOTS 3

typedef struct {
    int      free;
    uint32_t id;
    uint8_t  len;
    uint8_t  data[8];
    int      abort_calls;
} FakeCanMailbox;

void fake_can_reset(void);
void fake_can_set_tick(uint32_t t);
void fake_can_advance(uint32_t d);

uint32_t fake_can_submit_count(void);
const FakeCanMailbox *fake_can_mailbox(uint32_t i);
int fake_can_abort_mask_calls(void);

/* Fire HAL callbacks directly, as the real CAN ISR would. */
void fake_can_fire_complete(uint32_t i);
void fake_can_fire_abort(uint32_t i);

/* If enabled, AddTxMessage tries to fire completion from inside the call. */
void fake_can_enable_add_race(int on, uint32_t mailbox_index);
int  fake_can_add_race_irq_was_disabled(void);
int  fake_can_add_race_fired(void);

#endif
