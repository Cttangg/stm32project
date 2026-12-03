/* Host regression tests for the real Core/Lib/can.c transport queue. */
#include "fake_hal_can.h"
#include "can.h"
#include <stdio.h>
#include <string.h>

static int g_fail, g_checks;
#define CHECK(c) do { g_checks++; if (!(c)) { g_fail++; printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); } } while (0)

static void can_setup(void)
{
    fake_can_reset();
    CHECK(CAN_Init(4u) == CAN_OK);
}

static void enqueue_tag(uint32_t id, uint8_t tag, uint8_t prio, uint8_t value)
{
    uint8_t d[2] = { value, (uint8_t)(value + 1u) };
    CHECK(CAN_SendPrio(id, d, 2, prio, tag) == CAN_OK);
}

static void test_mailbox_mask_mapping(void)
{
    can_setup();
    enqueue_tag(0x101u, CAN_TXTAG_HB,    CAN_TXPRIO_HB,     0x11);
    enqueue_tag(0x201u, CAN_TXTAG_TPDO1, CAN_TXPRIO_TPDO,   0x22);
    enqueue_tag(0x381u, CAN_TXTAG_ACK,   CAN_TXPRIO_CRITICAL, 0x33);

    CAN_TxTask();
    CHECK(fake_can_submit_count() == 3u);
    CHECK(fake_can_mailbox(0)->id == 0x381u);   /* critical first */
    CHECK(fake_can_mailbox(1)->id == 0x101u);
    CHECK(fake_can_mailbox(2)->id == 0x201u);

    /* HAL returns 1/2/4; completion callbacks use index 0/1/2. */
    fake_can_fire_complete(0);
    fake_can_fire_complete(1);
    fake_can_fire_complete(2);
    CHECK(CAN_TxDoneCount(CAN_TXTAG_ACK) == 1u);
    CHECK(CAN_TxDoneCount(CAN_TXTAG_HB) == 1u);
    CHECK(CAN_TxDoneCount(CAN_TXTAG_TPDO1) == 1u);
    CHECK(CAN_GetStats()->tx_done == 3u);
}

static void test_submit_completion_race_locked(void)
{
    can_setup();
    fake_can_enable_add_race(1, 0u);
    enqueue_tag(0x101u, CAN_TXTAG_HB, CAN_TXPRIO_HB, 1u);

    CAN_TxTask();
    CHECK(fake_can_add_race_irq_was_disabled());  /* metadata protected */
    CHECK(!fake_can_add_race_fired());
    CHECK(CAN_TxDoneCount(CAN_TXTAG_HB) == 0u);

    fake_can_fire_complete(0u);
    CHECK(CAN_TxDoneCount(CAN_TXTAG_HB) == 1u);
}

static void test_retry_budget_persists(void)
{
    uint8_t i;
    can_setup();
    enqueue_tag(0x201u, CAN_TXTAG_TPDO1, CAN_TXPRIO_TPDO, 1u);
    CAN_TxTask();
    CHECK(fake_can_mailbox(0)->id == 0x201u);

    /* 1st and 2nd abort may requeue; the 3rd must drop, not loop forever. */
    for (i = 0; i < 3u; i++) {
        fake_can_fire_abort(0u);
        CAN_TxTask();
    }
    CHECK(CAN_GetStats()->tx_retry == 2u);
    CHECK(CAN_TxDoneCount(CAN_TXTAG_TPDO1) == 0u);
    CHECK(CAN_GetStats()->tx_dropped >= 1u);
    CHECK(fake_can_mailbox(0)->free == 1);
}

static void test_watchdog_only_aborts_aged_mailbox(void)
{
    can_setup();
    enqueue_tag(0x101u, CAN_TXTAG_HB,    CAN_TXPRIO_HB,   0x10);
    enqueue_tag(0x201u, CAN_TXTAG_TPDO1, CAN_TXPRIO_TPDO, 0x20);
    enqueue_tag(0x202u, CAN_TXTAG_TPDO2, CAN_TXPRIO_TPDO, 0x30);
    CAN_TxTask();
    CHECK(fake_can_submit_count() == 3u);

    /* 完成 0 号邮箱, 新提交的帧年龄更新; 1/2 号仍停在 t=1000 */
    fake_can_fire_complete(0u);
    fake_can_set_tick(1050u);
    enqueue_tag(0x203u, CAN_TXTAG_ACK, CAN_TXPRIO_CRITICAL, 0x40);
    CAN_TxTask();
    CHECK(fake_can_mailbox(0)->id == 0x203u);

    fake_can_set_tick(1101u);
    CAN_TxWatchdog(1101u);
    /* 仅两个超龄邮箱被中止, 新入邮箱不误伤 */
    CHECK(fake_can_abort_mask_calls() == 2);   /* only the two aged mailboxes */
    CHECK(CAN_GetStats()->tx_stuck_abort == 2u);
    CHECK(fake_can_mailbox(0)->free == 0);
    CHECK(fake_can_mailbox(1)->free == 1);
    CHECK(fake_can_mailbox(2)->free == 1);

    /* 回调重新入队, 由 TxTask 再次提交 */
    fake_can_fire_abort(1u);
    fake_can_fire_abort(2u);
    CAN_TxTask();
    CHECK(fake_can_submit_count() == 6u);

    fake_can_fire_complete(0u);
    CHECK(CAN_TxDoneCount(CAN_TXTAG_ACK) == 1u);
}

static void test_cancel_tags_queued_and_inflight(void)
{
    can_setup();
    enqueue_tag(0x201u, CAN_TXTAG_TPDO1, CAN_TXPRIO_TPDO, 1u);
    enqueue_tag(0x381u, CAN_TXTAG_ACK,   CAN_TXPRIO_CRITICAL, 2u);
    enqueue_tag(0x101u, CAN_TXTAG_HB,    CAN_TXPRIO_HB, 3u);

    CAN_TxCancel((uint8_t)((1u << CAN_TXTAG_ACK) | (1u << CAN_TXTAG_TPDO1)));
    CAN_TxTask();
    CHECK(fake_can_submit_count() == 1u);
    CHECK(fake_can_mailbox(0)->id == 0x101u);   /* only HB survives */

    /* 在途取消: 不得在回调后重新入队 */
    fake_can_fire_complete(0u);
    fake_can_set_tick(1010u);
    enqueue_tag(0x381u, CAN_TXTAG_ACK, CAN_TXPRIO_CRITICAL, 4u);
    CAN_TxTask();
    CHECK(fake_can_mailbox(0)->id == 0x381u);
    CAN_TxCancel((uint8_t)(1u << CAN_TXTAG_ACK));
    fake_can_fire_abort(0u);
    CAN_TxTask();
    CHECK(fake_can_mailbox(0)->free == 1);
}

static void test_queue_full_critical_evicts(void)
{
    uint8_t i;
    can_setup();
    for (i = 0; i < CAN_TX_RING_SIZE; i++) {
        uint8_t d[1] = { i };
        CHECK(CAN_Send(0x300u + i, d, 1) == CAN_OK);
    }
    enqueue_tag(0x381u, CAN_TXTAG_ACK, CAN_TXPRIO_CRITICAL, 0x55);
    CHECK(CAN_GetStats()->tx_dropped == 1u);
    CAN_TxTask();
    CHECK(fake_can_mailbox(0)->id == 0x381u);
}

int main(void)
{
    printf("== real can.c transport tests ==\n");
    test_mailbox_mask_mapping();
    test_submit_completion_race_locked();
    test_retry_budget_persists();
    test_watchdog_only_aborts_aged_mailbox();
    test_cancel_tags_queued_and_inflight();
    test_queue_full_critical_evicts();
    printf("checks=%d failures=%d\n", g_checks, g_fail);
    return g_fail ? 1 : 0;
}
