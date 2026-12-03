#ifndef TEST_STUB_H
#define TEST_STUB_H

#include "main.h"
#include "can.h"

typedef struct {
    int      device_ready;
    int      mem_read_fail;
    uint16_t raw;
    uint32_t read_delay_ms;   /* 模拟阻塞读取耗时 */
} StubI2C;

extern StubI2C stub_i2c;

void stub_reset(void);
void stub_set_tick(uint32_t t);
void stub_advance_tick(uint32_t d);
uint32_t stub_get_tick(void);

void stub_can_push(uint32_t id, const uint8_t *data, uint8_t len);
void stub_can_clear_tx(void);
uint32_t stub_can_tx_count(void);
const CAN_Frame *stub_can_tx_last(void);

int stub_gpio_last(GPIO_TypeDef *port, uint16_t pin);

#endif
void stub_can_clear(void);
const CAN_Frame *stub_can_tx_last_id(uint32_t id);
void stub_can_push_tick(uint32_t id, const uint8_t *data, uint8_t len, uint32_t tick);
void stub_can_fail_next_ack(void);
