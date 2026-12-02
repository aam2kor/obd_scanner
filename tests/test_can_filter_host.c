/**
 * @file test_can_filter_host.c
 * @brief Host-side pure-C unit tests for src/can_filter.c (ICD v1.1 SET_FILTER 0x21).
 *
 * Build & Run:
 *   gcc -std=c11 -Wall -Wextra -Werror -DCAN_FILTER_HOST_TEST -Isrc \
 *       src/can_filter.c tests/test_can_filter_host.c -o /tmp/test_can_filter_host && \
 *       /tmp/test_can_filter_host
 */

#include "can_filter.h"
#include <assert.h>
#include <stdio.h>

static void test_direct_slot_and_bounds(void)
{
    can_filter_reset_all();
    can_filter_stats_t st;

    /* Invalid CLL IDs and slot numbers must be rejected */
    assert(!can_filter_set_slot(0U, 0U, true, 0x800007FFUL, 0x00000500UL));
    assert(!can_filter_set_slot(9U, 0U, true, 0x800007FFUL, 0x00000500UL));
    assert(!can_filter_set_slot(1U, 16U, true, 0x800007FFUL, 0x00000500UL));

    /* Enable slot 0 and slot 15 */
    assert(can_filter_set_slot(1U, 0U, true, 0x800007FFUL, 0x00000500UL));
    assert(can_filter_set_slot(1U, 15U, true, 0x800007FFUL, 0x000005FFUL));
    can_filter_get_stats(&st);
    assert(st.active_pass_count == 2U);

    assert(can_filter_accept(0x500UL, false, false));
    assert(can_filter_accept(0x5FFUL, false, false));
    assert(!can_filter_accept(0x501UL, false, false));

    /* Overwrite own slot 0 in place (count must remain 2) */
    assert(can_filter_set_slot(1U, 0U, true, 0x800007FFUL, 0x00000501UL));
    can_filter_get_stats(&st);
    assert(st.active_pass_count == 2U);
    assert(!can_filter_accept(0x500UL, false, false));
    assert(can_filter_accept(0x501UL, false, false));

    /* Disable own slot 0 (and idempotent second disable) */
    assert(can_filter_set_slot(1U, 0U, false, 0UL, 0UL));
    assert(can_filter_set_slot(1U, 0U, false, 0UL, 0UL));
    can_filter_get_stats(&st);
    assert(st.active_pass_count == 1U);
    assert(!can_filter_accept(0x501UL, false, false));
}

static void test_bit31_ide_enforcement_and_dont_care(void)
{
    can_filter_reset_all();

    /* Invalid unused upper bits must be rejected */
    assert(!can_filter_set_slot(1U, 0U, true, 0x800007FFUL, 0x00000800UL)); /* 11-bit pattern > 0x7FF */
    assert(!can_filter_set_slot(1U, 0U, true, 0x80000FFFUL, 0x000007E8UL)); /* 11-bit mask > 0x7FF when IDE enforced */
    assert(!can_filter_set_slot(1U, 0U, true, 0x800007FFUL, 0xA0000001UL)); /* 29-bit pattern with bit 29 set */
    assert(!can_filter_set_slot(1U, 0U, true, 0x20000000UL, 0x00000123UL)); /* don't-care mask with bit 29 set */

    /* 29-bit pattern <= 0x7FF with Bit-31 IDE enforced: must ONLY match 29-bit 0x123, NOT 11-bit 0x123 */
    assert(can_filter_set_slot(1U, 1U, true, 0x9FFFFFFFUL, 0x80000123UL));
    assert(can_filter_accept(0x123UL, true, false));
    assert(!can_filter_accept(0x123UL, false, false));

    /* 11-bit pattern with Bit-31 IDE enforced: must ONLY match 11-bit 0x456, NOT 29-bit 0x456 */
    assert(can_filter_set_slot(1U, 2U, true, 0x800007FFUL, 0x00000456UL));
    assert(can_filter_accept(0x456UL, false, false));
    assert(!can_filter_accept(0x456UL, true, false));

    /* Mask_ID Bit 31 == 0 (IDE don't-care): matches BOTH 11-bit and 29-bit frames with matching ID */
    assert(can_filter_set_slot(1U, 3U, true, 0x000007FFUL, 0x00000321UL));
    assert(can_filter_accept(0x321UL, false, false));
    assert(can_filter_accept(0x321UL, true, false));
    assert(!can_filter_accept(0x322UL, false, false));
}

static void test_cross_cll_ownership_and_cleanup(void)
{
    can_filter_reset_all();
    can_filter_stats_t st;

    /* CLL 1 claims slot 4 */
    assert(can_filter_set_slot(1U, 4U, true, 0x800007FFUL, 0x00000600UL));
    /* CLL 2 cannot overwrite or disable CLL 1's active slot 4 */
    assert(!can_filter_set_slot(2U, 4U, true, 0x800007FFUL, 0x00000601UL));
    assert(!can_filter_set_slot(2U, 4U, false, 0UL, 0UL));
    assert(can_filter_accept(0x600UL, false, false));

    /* CLL 1 auto-binding + CLL_DISCONNECT clears binding ONLY, keeping dynamic slot 4 */
    can_filter_set_cll_binding(1U, 0x7E0UL, false, 0x7E8UL, false, 0U);
    assert(can_filter_accept(0x7E8UL, false, false));
    can_filter_clear_cll_binding(1U);
    assert(!can_filter_accept(0x7E8UL, false, false));
    assert(can_filter_accept(0x600UL, false, false));

    /* CLL_DESTROY clears both auto-binding and owned dynamic slot 4 */
    can_filter_clear_cll(1U);
    assert(!can_filter_accept(0x600UL, false, false));
    can_filter_get_stats(&st);
    assert(st.active_pass_count == 0U);

    /* Now CLL 2 can claim slot 4 */
    assert(can_filter_set_slot(2U, 4U, true, 0x800007FFUL, 0x00000601UL));
    assert(can_filter_accept(0x601UL, false, false));
}

static void test_rtr_and_explicit_extd_binding(void)
{
    can_filter_reset_all();
    can_filter_stats_t st;

    /* Explicit 29-bit binding with ID <= 0x7FF */
    can_filter_set_cll_binding(1U, 0x100UL, true, 0x200UL, true, 1U);
    assert(can_filter_accept(0x200UL, true, false));
    assert(!can_filter_accept(0x200UL, false, false));

    /* RTR frames must always be dropped */
    assert(!can_filter_accept(0x200UL, true, true));
    can_filter_get_stats(&st);
    assert(st.rx_accepted == 1U);
    assert(st.rx_dropped_rtr == 1U);
    assert(st.rx_dropped_filter == 1U);
}

int main(void)
{
    test_direct_slot_and_bounds();
    test_bit31_ide_enforcement_and_dont_care();
    test_cross_cll_ownership_and_cleanup();
    test_rtr_and_explicit_extd_binding();
    printf("PASS: all can_filter host unit tests succeeded.\n");
    return 0;
}
