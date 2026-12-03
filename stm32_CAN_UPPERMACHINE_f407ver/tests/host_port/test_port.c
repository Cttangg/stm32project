/* Host regression tests for the real can_bus_port.c mailbox tracking. */
#include "fake_hal_can.h"
#include "can_bus_port.h"
#include <stdio.h>
#include <string.h>

static int g_fail, g_checks;
#define CHECK(c) do { g_checks++; if (!(c)) { g_fail++; printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); } } while (0)

static CanPort p;
static CAN_HandleTypeDef hcan_obj;

static void port_setup(void)
{
    static const uint8_t blocks[] = { 0x0u, 0x1u, 0x3u, 0x4u, 0x5u, 0x6u, 0x7u, 0xBu, 0xCu, 0xEu };
    CanPortConfig cfg;

    fake_port_reset();
    memset(&hcan_obj, 0, sizeof(hcan_obj));
    memset(&p, 0, sizeof(p));
    cfg.hcan = &hcan_obj;
    cfg.pclk_hz = 42000000u;
    cfg.bitrate = 500000u;
    cfg.slave_start_bank = 14u;
    cfg.func_blocks = blocks;
    cfg.func_block_count = (uint8_t)(sizeof(blocks) / sizeof(blocks[0]));
    CHECK(CanPort_Init(&p, &cfg) == CANPORT_OK);
}

static void send_tag(uint32_t id, uint8_t tag)
{
    uint8_t d[2] = { tag, (uint8_t)(tag + 1u) };
    CHECK(CanPort_SendTagged(&p, id, d, 2, tag) == CANPORT_OK);
}

static void test_mailbox_mask_mapping(void)
{
    port_setup();
    send_tag(0x101u, 1u);
    send_tag(0x201u, 2u);
    send_tag(0x381u, 3u);

    CHECK(fake_port_submit_count() == 3u);
    CHECK(p.tx_slot[0].used && p.tx_slot[0].tag == 1u && p.tx_slot[0].gen != 0u);
    CHECK(p.tx_slot[1].used && p.tx_slot[1].tag == 2u && p.tx_slot[1].gen != 0u);
    CHECK(p.tx_slot[2].used && p.tx_slot[2].tag == 3u && p.tx_slot[2].gen != 0u);
    CHECK(p.tx_slot[0].gen != p.tx_slot[1].gen &&
          p.tx_slot[1].gen != p.tx_slot[2].gen);
    CHECK(p.stats.tx_frames == 3u);

    fake_port_fire_complete(0u);
    fake_port_fire_complete(1u);
    fake_port_fire_complete(2u);
    CHECK(p.stats.tx_done == 3u);
    CHECK(!p.tx_slot[0].used && !p.tx_slot[1].used && !p.tx_slot[2].used);
}

static void test_watchdog_per_mailbox_not_global(void)
{
    uint32_t mask;

    port_setup();
    fake_port_set_tick(1000u);
    send_tag(0x101u, 1u);
    send_tag(0x201u, 2u);
    send_tag(0x301u, 3u);

    fake_port_fire_complete(0u);
    fake_port_set_tick(1050u);
    send_tag(0x401u, 4u);              /* slot0 新提交, 年龄从 1050 起算 */
    CHECK(p.tx_slot[0].used && p.tx_slot[0].tag == 4u);

    fake_port_set_tick(1101u);
    CanPort_TxWatchdog(&p, 1101u);
    mask = fake_port_last_abort_mask();
    CHECK(p.stats.tx_stuck_abort == 2u);
    CHECK(mask == (CAN_TX_MAILBOX1 | CAN_TX_MAILBOX2));
    CHECK(p.tx_slot[0].used && !p.tx_slot[0].aborting);
    CHECK(p.tx_slot[1].used && p.tx_slot[1].aborting);
    CHECK(p.tx_slot[2].used && p.tx_slot[2].aborting);
    CHECK(fake_port_abort_calls() == 1);

    /* 中止回调延迟期间不能把槽当可重用 */
    CHECK(CanPort_SendTagged(&p, 0x501u, (uint8_t[]){ 9u }, 1u, 9u) != CANPORT_OK);
    CHECK(p.tx_slot[1].used && p.tx_slot[2].used);

    fake_port_fire_abort(1u);
    fake_port_fire_abort(2u);
    CHECK(!p.tx_slot[1].used && !p.tx_slot[2].used);
    CHECK(p.stats.tx_abort == 2u);

    fake_port_fire_complete(0u);
    CHECK(p.stats.tx_done == 2u);
}

static void test_abort_timeout_reclaims(void)
{
    port_setup();
    fake_port_set_tick(2000u);
    send_tag(0x101u, 1u);
    CanPort_TxWatchdog(&p, 2101u);
    CHECK(p.tx_slot[0].used && p.tx_slot[0].aborting);
    CanPort_TxWatchdog(&p, 3102u);
    CHECK(!p.tx_slot[0].used);
    CHECK(p.stats.tx_abort_reclaim == 1u);
}

static void test_error_callback_clears_own_slot(void)
{
    port_setup();
    send_tag(0x101u, 1u);
    send_tag(0x201u, 2u);

    fake_port_set_error(HAL_CAN_ERROR_TX_TERR0);
    fake_port_fire_error();
    CHECK(!p.tx_slot[0].used);
    CHECK(p.tx_slot[1].used);
    CHECK(p.stats.tx_abort == 1u);

    /* 旧 ErrorCode 不得黏滞到新帧 */
    send_tag(0x301u, 3u);
    CHECK(p.tx_slot[0].used && p.tx_slot[0].tag == 3u);
    fake_port_fire_error();              /* 驱动层应已清零 ErrorCode */
    CHECK(p.tx_slot[0].used);
    CHECK(p.stats.tx_abort == 1u);
}

static void test_abort_all_for_busoff_delayed(void)
{
    port_setup();
    send_tag(0x101u, 1u);
    send_tag(0x201u, 2u);
    send_tag(0x301u, 3u);

    CanPort_AbortTx(&p);
    CHECK(p.tx_slot[0].used && p.tx_slot[1].used && p.tx_slot[2].used);
    CHECK(p.tx_slot[0].aborting && p.tx_slot[1].aborting && p.tx_slot[2].aborting);
    CHECK(fake_port_abort_calls() == 1);
    CHECK(fake_port_last_abort_mask() ==
          (CAN_TX_MAILBOX0 | CAN_TX_MAILBOX1 | CAN_TX_MAILBOX2));

    /* 中止回调未到前不得当完成/重用 */
    fake_port_fire_abort(0u);
    CHECK(!p.tx_slot[0].used);
    CHECK(p.stats.tx_done == 0u);
    CHECK(p.stats.tx_abort == 1u);
}

static void test_completion_pending_before_reuse(void)
{
    port_setup();
    send_tag(0x101u, 1u);
    fake_port_complete_hw(0u);          /* 硬件 TXOK, HAL 回调挂起 */

    /* 新提交同步回收旧代, 新 tag 不得被迟到回调清掉 */
    send_tag(0x201u, 2u);
    CHECK(p.tx_slot[0].used && p.tx_slot[0].tag == 2u);
    CHECK(p.stats.tx_done == 1u);

    fake_port_dispatch_complete(0u);    /* 迟到 ISR: RQCP 已被清, 不应回调 */
    CHECK(p.tx_slot[0].used && p.tx_slot[0].tag == 2u);
    CHECK(p.stats.tx_done == 1u);

    fake_port_fire_complete(0u);        /* 新帧真正完成 */
    CHECK(!p.tx_slot[0].used);
    CHECK(p.stats.tx_done == 2u);
}

static void test_abort_by_tag_only_target(void)
{
    port_setup();
    send_tag(0x101u, 1u);
    send_tag(0x201u, 2u);
    send_tag(0x301u, 3u);

    CanPort_AbortTag(&p, 2u);
    CHECK(!p.tx_slot[0].aborting && !p.tx_slot[2].aborting);
    CHECK(p.tx_slot[1].aborting && p.tx_slot[1].used);
    CHECK(fake_port_last_abort_mask() == CAN_TX_MAILBOX1);

    fake_port_fire_abort(1u);
    CHECK(!p.tx_slot[1].used);
    CHECK(p.tx_slot[0].used && p.tx_slot[2].used);   /* 其它轴不受影响 */
}

static void test_watchdog_slot_race_reclaim(void)
{
    port_setup();
    send_tag(0x101u, 1u);
    fake_port_complete_hw(0u);
    /* 只送达 slot0, 下一帧在 SendTagged 内回收上一代 */
    send_tag(0x201u, 2u);
    CHECK(p.tx_slot[0].tag == 2u && p.tx_slot[0].used);
    CHECK(p.stats.tx_done == 1u);
}

static void test_all_mailboxes_pending_completion(void)
{
    port_setup();
    send_tag(0x101u, 1u);
    send_tag(0x201u, 2u);
    send_tag(0x301u, 3u);
    fake_port_complete_hw(0u);
    fake_port_complete_hw(1u);
    fake_port_complete_hw(2u);
    CHECK(p.stats.tx_done == 0u);

    send_tag(0x401u, 4u);
    CHECK(p.stats.tx_done == 3u);
    send_tag(0x501u, 5u);
    send_tag(0x601u, 6u);
    CHECK(p.tx_slot[0].tag == 4u && p.tx_slot[1].tag == 5u && p.tx_slot[2].tag == 6u);
    CHECK(p.tx_slot[0].used && p.tx_slot[1].used && p.tx_slot[2].used);

    /* 同步回收后, 迟到的 HAL 完成分派不应清新 tag */
    fake_port_dispatch_complete(0u);
    fake_port_dispatch_complete(1u);
    fake_port_dispatch_complete(2u);
    CHECK(p.tx_slot[0].tag == 4u && p.tx_slot[1].tag == 5u && p.tx_slot[2].tag == 6u);
    CHECK(p.stats.tx_done == 3u);

    fake_port_fire_complete(0u);
    fake_port_fire_complete(1u);
    fake_port_fire_complete(2u);
    CHECK(!p.tx_slot[0].used && !p.tx_slot[1].used && !p.tx_slot[2].used);
    CHECK(p.stats.tx_done == 6u);
}

static void test_submit_moment_completion_race(void)
{
    port_setup();
    send_tag(0x101u, 1u);
    fake_port_set_add_complete(0u);   /* HAL 选邮箱前, 上一代刚好 TXOK */
    send_tag(0x201u, 2u);
    CHECK(p.stats.tx_slot_race == 1u);
    CHECK(p.stats.tx_done == 1u);
    CHECK(p.tx_slot[0].used && p.tx_slot[0].tag == 2u);

    fake_port_dispatch_complete(0u);
    CHECK(p.tx_slot[0].used && p.tx_slot[0].tag == 2u);
    fake_port_fire_complete(0u);
    CHECK(!p.tx_slot[0].used);
    CHECK(p.stats.tx_done == 2u);
}

static void test_recover_busoff_bounded(void)
{
    port_setup();
    send_tag(0x101u, 1u);
    send_tag(0x201u, 2u);

    fake_port_set_can_stop_status(HAL_ERROR);
    CanPort_RecoverBusOff(&p);
    CHECK(p.stats.recover_fail == 1u);
    CHECK(p.tx_slot[0].used && p.tx_slot[1].used);

    fake_port_set_can_stop_status(HAL_OK);
    fake_port_set_can_start_status(HAL_OK);
    fake_port_set_tsr(CAN_TSR_TME0);          /* 只有 slot0 确认空 */
    CanPort_RecoverBusOff(&p);
    CHECK(p.stats.recover_ok == 1u);
    CHECK(!p.tx_slot[0].used);
    CHECK(p.tx_slot[1].used);                  /* 未确认空的槽不交还 */

    fake_port_set_tsr(CAN_TSR_TME0 | CAN_TSR_TME1 | CAN_TSR_TME2);
    CanPort_RecoverBusOff(&p);
    CHECK(!p.tx_slot[1].used);
    CHECK(p.stats.tx_abort_reclaim == 2u);
}

static void test_mailbox_busy_is_not_tx_fail(void)
{
    port_setup();
    send_tag(0x101u, 1u);
    send_tag(0x201u, 2u);
    send_tag(0x301u, 3u);

    /* all 3 hardware mailboxes occupied: temporary busy, not line error */
    {
        uint8_t d[1] = { 0 };
        CHECK(CanPort_SendTagged(&p, 0x401u, d, 1u, 4u) == CANPORT_BUSY);
    }
    CHECK(p.stats.tx_busy == 1u);
    CHECK(p.stats.tx_fail == 0u);
    CHECK(p.stats.tx_frames == 3u);

    fake_port_fire_complete(0u);
    send_tag(0x501u, 5u);
    CHECK(p.stats.tx_busy == 1u);
    CHECK(p.stats.tx_fail == 0u);
    CHECK(p.stats.tx_frames == 4u);
}

int main(void)
{
    printf("== real can_bus_port tests ==\n");
    test_mailbox_mask_mapping();
    test_watchdog_per_mailbox_not_global();
    test_abort_timeout_reclaims();
    test_error_callback_clears_own_slot();
    test_abort_all_for_busoff_delayed();
    test_completion_pending_before_reuse();
    test_abort_by_tag_only_target();
    test_all_mailboxes_pending_completion();
    test_submit_moment_completion_race();
    test_recover_busoff_bounded();
    test_watchdog_slot_race_reclaim();
    test_mailbox_busy_is_not_tx_fail();
    printf("checks=%d failures=%d\n", g_checks, g_fail);
    return g_fail ? 1 : 0;
}
