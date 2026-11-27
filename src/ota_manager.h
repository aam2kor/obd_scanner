/**
 * @file ota_manager.h
 * @brief Wireless Bluetooth OTA Firmware Update Manager (Core 0, Dual-Slot A/B).
 *
 * Manages zero-brick OTA updates over encrypted Bluetooth Classic SPP and BLE NUS
 * via vendor opcodes 0x10..0x13 on the existing ISO 22900-2 0xAA55 wire protocol.
 */

#ifndef OTA_MANAGER_H
#define OTA_MANAGER_H

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"
#include "dpdu_protocol.h"

typedef enum {
    VCI_OTA_STATE_IDLE = 0,
    VCI_OTA_STATE_RECEIVING,
    VCI_OTA_STATE_REBOOTING,
} vci_ota_state_t;

/**
 * @brief Initialize OTA manager resources (15 s inactivity & 500 ms reboot esp_timers).
 */
esp_err_t ota_manager_init(void);

/**
 * @brief Autonomous boot self-check (FR-008): if the running partition is in
 *        ESP_OTA_IMG_PENDING_VERIFY, confirm it via esp_ota_mark_app_valid_cancel_rollback().
 *        Must be called in app_main() only after core, CAN/D-PDU, BT Classic SPP,
 *        and BLE NUS initialization succeed.
 */
void ota_manager_confirm_boot_if_pending(void);

/**
 * @brief Returns true while an OTA update session is active or pending reboot.
 */
bool ota_manager_is_active(void);

/**
 * @brief Handle an incoming vendor OTA command (0x10..0x13) on Core 0 (host_io_task).
 *
 * @param state         VCI D-PDU engine state (used to enforce online_cll_count == 0).
 * @param cmd           Parsed 0xAA55 command frame.
 * @param send_fn       Synchronous 0x80 ACK/NACK packet sender.
 * @param from_wireless True if frame arrived over BT Classic SPP or BLE NUS; false if UART0.
 */
void ota_manager_handle_cmd(
    const dpdu_vci_state_t *state,
    const dpdu_frame_t *cmd,
    dpdu_send_pkt_fn_t send_fn,
    bool from_wireless
);

/**
 * @brief Non-blocking abort request safe to call from Bluedroid disconnect callbacks
 *        or esp_timer callbacks. Actual esp_ota_abort() cleanup executes in ota_manager_poll().
 */
void ota_manager_request_abort(void);

/**
 * @brief Periodic poll called in host_io_task loop to execute deferred abort cleanup
 *        (disconnect or 15 s inactivity timeout) safely outside BT/timer callbacks.
 */
void ota_manager_poll(void);

#endif /* OTA_MANAGER_H */
