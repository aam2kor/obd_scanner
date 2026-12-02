/**
 * @file can_filter.h
 * @brief Layer 4: Pure-C Deterministic CAN RX Acceptance Filter Engine (SYS-008 / FR-005 / FR-006).
 *
 * Zero dynamic allocation (.bss static storage), O(1) RTR rejection, strict IDE enforcement,
 * OBD-II 11-bit/29-bit auto-binding for up to 8 CLLs, and 16 concurrent dynamic PDU_FLT_PASS slots.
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

#define CAN_STD_ID_MASK                 0x000007FFUL
#define CAN_EXT_ID_MASK                 0x1FFFFFFFUL
#define CAN_OBD11_RESP_BASE             0x000007E8UL
#define CAN_OBD11_RESP_MASK             0x000007F8UL    /* Matches 0x7E8..0x7EF */
#define CAN_OBD29_RESP_BASE             0x18DAF100UL
#define CAN_OBD29_RESP_MASK             0x1FFFFF00UL    /* Matches 0x18DAF100..0x18DAF1FF */

typedef struct {
    bool     in_use;
    uint8_t  handle;            /* 1..16 (slot_index + 1) */
    uint8_t  owner_cll_id;      /* 1..8, or 0 for module-owned */
    bool     is_extd;           /* false = 11-bit (IDE=0), true = 29-bit (IDE=1) */
    uint32_t pattern;           /* CAN ID pattern */
    uint32_t mask;              /* CAN ID mask */
} can_pass_filter_t;

typedef struct {
    uint32_t rx_accepted;
    uint32_t rx_dropped_rtr;
    uint32_t rx_dropped_filter;
    uint8_t  active_pass_count;
} can_filter_stats_t;

void    can_filter_reset_all(void);
void    can_filter_set_cll_binding(uint8_t cll_id, uint32_t req_id, uint32_t resp_id, uint8_t addressing_type);
void    can_filter_clear_cll(uint8_t cll_id);

bool    can_filter_add_pass(uint8_t owner_cll_id, uint32_t pattern, uint32_t mask, bool is_extd, uint8_t *out_handle);
bool    can_filter_remove_pass(uint8_t owner_cll_id, uint8_t handle);
void    can_filter_clear_pass(uint8_t owner_cll_id);
uint8_t can_filter_list_pass(uint8_t owner_cll_id, can_pass_filter_t *out_list, uint8_t max_entries);

bool    can_filter_accept(uint32_t id, bool is_extd, bool is_rtr);
void    can_filter_get_stats(can_filter_stats_t *out_stats);
void    can_filter_reset_stats(void);

#endif /* CAN_FILTER_H */
