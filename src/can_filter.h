/**
 * @file can_filter.h
 * @brief Layer 4: Pure-C Deterministic CAN RX Acceptance Filter Engine (ICD v1.1 SET_FILTER 0x21).
 *
 * Zero dynamic allocation (.bss static storage), O(1) RTR rejection, Bit-31 IDE mask/pattern
 * enforcement, OBD-II 11-bit/29-bit auto-binding for up to 8 CLLs, and 16 direct slot-indexed
 * PDU_FLT_PASS entries (slots 0..15) with per-CLL ownership.
 */

#ifndef CAN_FILTER_H
#define CAN_FILTER_H

#include <stdint.h>
#include <stdbool.h>

#ifdef CAN_FILTER_HOST_TEST
#ifndef VCI_MAX_CLLS
#define VCI_MAX_CLLS                    8U
#endif
#ifndef VCI_CAN_MAX_PASS_FILTERS
#define VCI_CAN_MAX_PASS_FILTERS        16U
#endif
#else
#include "vci_config.h"
#endif

#define CAN_WIRE_IDE_FLAG               0x80000000UL
#define CAN_STD_ID_MASK                 0x000007FFUL
#define CAN_EXT_ID_MASK                 0x1FFFFFFFUL
#define CAN_OBD11_RESP_BASE             0x000007E8UL
#define CAN_OBD11_RESP_MASK             0x000007F8UL    /* Matches 0x7E8..0x7EF */
#define CAN_OBD29_RESP_BASE             0x18DAF100UL
#define CAN_OBD29_RESP_MASK             0x1FFFFF00UL    /* Matches 0x18DAF100..0x18DAF1FF */

typedef struct {
    bool     in_use;
    uint8_t  slot_num;          /* 0..15 */
    uint8_t  owner_cll_id;      /* 1..8 */
    bool     ide_enforced;      /* true if Mask_ID Bit 31 == 1 */
    bool     is_extd;           /* Pattern_ID Bit 31 (0=11-bit, 1=29-bit) */
    uint32_t pattern;           /* Raw 11-bit or 29-bit pattern */
    uint32_t mask;              /* Raw 11-bit or 29-bit mask */
} can_pass_filter_t;

typedef struct {
    uint32_t rx_accepted;
    uint32_t rx_dropped_rtr;
    uint32_t rx_dropped_filter;
    uint8_t  active_pass_count;
} can_filter_stats_t;

void    can_filter_reset_all(void);
void    can_filter_set_cll_binding(
    uint8_t cll_id,
    uint32_t req_id,
    bool req_is_extd,
    uint32_t resp_id,
    bool resp_is_extd,
    uint8_t addressing_mode
);
void    can_filter_clear_cll_binding(uint8_t cll_id);
void    can_filter_clear_cll(uint8_t cll_id);

/* Direct ICD v1.1 SET_FILTER (0x21) slot operation (slots 0..15).
 * Returns false if owner_cll_id not in 1..8, slot_num >= 16, invalid CAN ID bits,
 * or slot is active and owned by a different CLL.
 */
bool    can_filter_set_slot(
    uint8_t owner_cll_id,
    uint8_t slot_num,
    bool enable,
    uint32_t mask_wire,
    uint32_t pattern_wire
);
void    can_filter_clear_pass(uint8_t owner_cll_id);

bool    can_filter_accept(uint32_t id, bool is_extd, bool is_rtr);
void    can_filter_get_stats(can_filter_stats_t *out_stats);
void    can_filter_reset_stats(void);

#endif /* CAN_FILTER_H */
