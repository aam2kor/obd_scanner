/**
 * @file can_hal.h
 * @brief Layer 4: CAN Hardware Abstraction Layer (ESP-IDF TWAI + Virtual ECU Loopback).
 *
 * Implements Safe Boot / Offline Standby + optional Standby GPIO, ISO 11898-1 / 15765-4
 * compile-time verified bit-timing, non-blocking Core 1 Bus-Off recovery FSM,
 * spinlock-guarded CAN RX acceptance filtering, and loopback verification hooks.
 */

#ifndef CAN_HAL_H
#define CAN_HAL_H

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"
#include "can_filter.h"

typedef struct {
    uint32_t id;
    bool     is_extd;
    bool     is_rtr;            /* True for Remote Transmission Request (rejected on RX) */
    uint8_t  dlc;
    uint8_t  data[8];
} vci_can_frame_t;

typedef enum {
    CAN_BUS_STATE_OFFLINE_STANDBY = 0,
    CAN_BUS_STATE_ONLINE_NORMAL   = 1,
    CAN_BUS_STATE_BUS_OFF_BACKOFF = 2,
    CAN_BUS_STATE_RECOVERING      = 3,
} can_bus_state_t;

typedef struct {
    can_bus_state_t state;
    uint8_t         bus_mode;
    uint16_t        baud_khz;
    uint32_t        bus_off_count;
    uint32_t        recovery_count;
} can_bus_stats_t;

/**
 * @brief Initialize CAN HAL queues, filter engine, and optional Standby GPIO (OFFLINE_STANDBY).
 */
void can_hal_init(void);

/**
 * @brief Start the CAN bus interface in either Virtual ECU Simulator mode (0)
 *        or Physical ESP32 TWAI controller mode (1) at the given baudrate (125/250/500/1000 kbps).
 */
esp_err_t can_hal_start(uint8_t bus_mode, uint16_t baud_khz);

/**
 * @brief Stop the active CAN interface, cancel any Bus-Off recovery timer, and enter OFFLINE_STANDBY.
 */
void can_hal_stop(void);

/**
 * @brief Transmit a Classic CAN frame from the Tester/VCI side (rejected unless ONLINE_NORMAL).
 */
esp_err_t can_hal_send(const vci_can_frame_t *frame, uint32_t timeout_ms);

/**
 * @brief Receive the next filter-accepted Classic CAN frame on the Tester/VCI side.
 */
esp_err_t can_hal_recv(vci_can_frame_t *frame, uint32_t timeout_ms);

/* Core 1 Non-Blocking Poll & Bus-Off Event Consumption */
void            can_hal_poll(void);
bool            can_hal_consume_bus_off_event(void);
can_bus_state_t can_hal_get_state(void);
void            can_hal_get_bus_stats(can_bus_stats_t *out_stats);

/**
 * @brief Set the CAN HAL bus mode while in OFFLINE_STANDBY (MOD_IOCTL 0xF005).
 */
esp_err_t       can_hal_set_bus_mode(uint8_t bus_mode);

/* Thread-Safe Spinlock-Guarded Filter Management Wrappers */
void            can_hal_filter_reset_all(void);
void            can_hal_filter_set_cll_binding(
    uint8_t cll_id,
    uint32_t req_id,
    bool req_is_extd,
    uint32_t resp_id,
    bool resp_is_extd,
    uint8_t addressing_mode
);
void            can_hal_filter_clear_cll_binding(uint8_t cll_id);
void            can_hal_filter_clear_cll(uint8_t cll_id);
bool            can_hal_filter_set_slot(
    uint8_t owner_cll_id,
    uint8_t slot_num,
    bool enable,
    uint32_t mask_wire,
    uint32_t pattern_wire
);
void            can_hal_filter_clear_pass(uint8_t owner_cll_id);
void            can_hal_filter_get_stats(can_filter_stats_t *out_stats);

/* Loopback-Only Verification Hooks (return ESP_ERR_INVALID_ARG in PHYSICAL_CAN) */
esp_err_t       can_hal_sim_inject_bus_off(void);
esp_err_t       can_hal_sim_inject_rx_frame(const vci_can_frame_t *frame, bool eval_now, bool *out_accepted);

/* Virtual ECU Simulator Bus Hooks (used by ecu_sim.c when bus_mode == 0) */
esp_err_t       can_hal_sim_ecu_recv(vci_can_frame_t *frame, uint32_t timeout_ms);
esp_err_t       can_hal_sim_ecu_send(const vci_can_frame_t *frame, uint32_t timeout_ms);

#endif /* CAN_HAL_H */
