/**
 * @file can_filter.c
 * @brief Layer 4: Pure-C Deterministic CAN RX Acceptance Filter Engine.
 */

#include "can_filter.h"
#include <stddef.h>
#include <string.h>

#define CAN_OBD11_FUNC_REQ_ID           0x000007DFUL
#define CAN_OBD11_PHYS_REQ_MIN          0x000007E0UL
#define CAN_OBD11_PHYS_REQ_MAX          0x000007E7UL
#define CAN_OBD11_RESP_MIN              0x000007E8UL
#define CAN_OBD11_RESP_MAX              0x000007EFUL
#define CAN_OBD29_FUNC_REQ_ID           0x18DB33F1UL
#define CAN_OBD29_PHYS_REQ_BASE         0x18DA00F1UL
#define CAN_OBD29_PHYS_REQ_MASK         0xFFFF00FFUL
#define CAN_ADDR_TYPE_FUNCTIONAL        0U

typedef struct {
    bool     active;
    bool     resp_is_extd;
    bool     obd11_range;
    bool     obd29_range;
    uint32_t resp_id;
} can_cll_auto_binding_t;

static can_cll_auto_binding_t s_cll_auto[VCI_MAX_CLLS];
static can_pass_filter_t      s_pass_slots[VCI_CAN_MAX_PASS_FILTERS];
static can_filter_stats_t     s_stats;

static bool is_valid_can_id(uint32_t id, bool is_extd)
{
    uint32_t limit = is_extd ? CAN_EXT_ID_MASK : CAN_STD_ID_MASK;
    return (id <= limit);
}

static bool matches_cll_auto_bindings(uint32_t id, bool is_extd)
{
    for (uint8_t i = 0U; i < VCI_MAX_CLLS; i++) {
        const can_cll_auto_binding_t *bind = &s_cll_auto[i];
        if (!bind->active) {
            continue;
        }
        if (!is_extd) {
            if (bind->obd11_range && ((id & CAN_OBD11_RESP_MASK) == CAN_OBD11_RESP_BASE)) {
                return true;
            }
            if (!bind->resp_is_extd && (id == bind->resp_id)) {
                return true;
            }
        } else {
            if (bind->obd29_range && ((id & CAN_OBD29_RESP_MASK) == CAN_OBD29_RESP_BASE)) {
                return true;
            }
            if (bind->resp_is_extd && (id == bind->resp_id)) {
                return true;
            }
        }
    }
    return false;
}

static bool matches_pass_filters(uint32_t id, bool is_extd)
{
    for (uint8_t i = 0U; i < VCI_CAN_MAX_PASS_FILTERS; i++) {
        const can_pass_filter_t *slot = &s_pass_slots[i];
        if (!slot->in_use || (slot->is_extd != is_extd)) {
            continue;
        }
        if ((id & slot->mask) == (slot->pattern & slot->mask)) {
            return true;
        }
    }
    return false;
}

void can_filter_reset_all(void)
{
    memset(s_cll_auto, 0, sizeof(s_cll_auto));
    memset(s_pass_slots, 0, sizeof(s_pass_slots));
    memset(&s_stats, 0, sizeof(s_stats));
}

void can_filter_set_cll_binding(uint8_t cll_id, uint32_t req_id, uint32_t resp_id, uint8_t addressing_type)
{
    if (cll_id < 1U || cll_id > VCI_MAX_CLLS) {
        return;
    }

    can_cll_auto_binding_t *bind = &s_cll_auto[cll_id - 1U];
    bool resp_is_extd = (resp_id > CAN_STD_ID_MASK);
    bool obd11_req_or_resp = (addressing_type == CAN_ADDR_TYPE_FUNCTIONAL) ||
                             (req_id == CAN_OBD11_FUNC_REQ_ID) ||
                             (req_id >= CAN_OBD11_PHYS_REQ_MIN && req_id <= CAN_OBD11_PHYS_REQ_MAX) ||
                             (resp_id >= CAN_OBD11_RESP_MIN && resp_id <= CAN_OBD11_RESP_MAX);

    bind->active       = true;
    bind->resp_is_extd = resp_is_extd;
    bind->resp_id      = resp_id & (resp_is_extd ? CAN_EXT_ID_MASK : CAN_STD_ID_MASK);
    bind->obd11_range  = (!resp_is_extd && req_id <= CAN_STD_ID_MASK && obd11_req_or_resp);
    bind->obd29_range  = (req_id == CAN_OBD29_FUNC_REQ_ID) ||
                         ((req_id & CAN_OBD29_PHYS_REQ_MASK) == CAN_OBD29_PHYS_REQ_BASE) ||
                         ((resp_id & CAN_OBD29_RESP_MASK) == CAN_OBD29_RESP_BASE);
}

void can_filter_clear_cll(uint8_t cll_id)
{
    if (cll_id < 1U || cll_id > VCI_MAX_CLLS) {
        return;
    }
    memset(&s_cll_auto[cll_id - 1U], 0, sizeof(s_cll_auto[cll_id - 1U]));
    can_filter_clear_pass(cll_id);
}

bool can_filter_add_pass(uint8_t owner_cll_id, uint32_t pattern, uint32_t mask, bool is_extd, uint8_t *out_handle)
{
    if (owner_cll_id > VCI_MAX_CLLS) {
        return false;
    }
    if (!is_valid_can_id(pattern, is_extd) || !is_valid_can_id(mask, is_extd)) {
        return false;
    }

    for (uint8_t i = 0U; i < VCI_CAN_MAX_PASS_FILTERS; i++) {
        if (!s_pass_slots[i].in_use) {
            can_pass_filter_t *slot = &s_pass_slots[i];
            slot->in_use       = true;
            slot->handle       = (uint8_t)(i + 1U);
            slot->owner_cll_id = owner_cll_id;
            slot->is_extd      = is_extd;
            slot->pattern      = pattern;
            slot->mask         = mask;
            s_stats.active_pass_count++;
            if (out_handle != NULL) {
                *out_handle = slot->handle;
            }
            return true;
        }
    }
    return false;
}

bool can_filter_remove_pass(uint8_t owner_cll_id, uint8_t handle)
{
    if (handle < 1U || handle > VCI_CAN_MAX_PASS_FILTERS) {
        return false;
    }

    can_pass_filter_t *slot = &s_pass_slots[handle - 1U];
    if (!slot->in_use) {
        return false;
    }
    if (owner_cll_id != 0U && slot->owner_cll_id != owner_cll_id) {
        return false;
    }

    memset(slot, 0, sizeof(*slot));
    if (s_stats.active_pass_count > 0U) {
        s_stats.active_pass_count--;
    }
    return true;
}

void can_filter_clear_pass(uint8_t owner_cll_id)
{
    for (uint8_t i = 0U; i < VCI_CAN_MAX_PASS_FILTERS; i++) {
        if (!s_pass_slots[i].in_use) {
            continue;
        }
        if (owner_cll_id == 0U || s_pass_slots[i].owner_cll_id == owner_cll_id) {
            memset(&s_pass_slots[i], 0, sizeof(s_pass_slots[i]));
            if (s_stats.active_pass_count > 0U) {
                s_stats.active_pass_count--;
            }
        }
    }
}

uint8_t can_filter_list_pass(uint8_t owner_cll_id, can_pass_filter_t *out_list, uint8_t max_entries)
{
    uint8_t count = 0U;
    for (uint8_t i = 0U; i < VCI_CAN_MAX_PASS_FILTERS; i++) {
        if (!s_pass_slots[i].in_use) {
            continue;
        }
        if (owner_cll_id != 0U && s_pass_slots[i].owner_cll_id != owner_cll_id) {
            continue;
        }
        if (out_list != NULL && count < max_entries) {
            out_list[count] = s_pass_slots[i];
        }
        if (count < max_entries) {
            count++;
        }
    }
    return count;
}

bool can_filter_accept(uint32_t id, bool is_extd, bool is_rtr)
{
    if (is_rtr) {
        s_stats.rx_dropped_rtr++;
        return false;
    }

    if (!is_valid_can_id(id, is_extd)) {
        s_stats.rx_dropped_filter++;
        return false;
    }

    if (matches_cll_auto_bindings(id, is_extd) || matches_pass_filters(id, is_extd)) {
        s_stats.rx_accepted++;
        return true;
    }

    s_stats.rx_dropped_filter++;
    return false;
}

void can_filter_get_stats(can_filter_stats_t *out_stats)
{
    if (out_stats != NULL) {
        *out_stats = s_stats;
    }
}

void can_filter_reset_stats(void)
{
    uint8_t active = s_stats.active_pass_count;
    memset(&s_stats, 0, sizeof(s_stats));
    s_stats.active_pass_count = active;
}
