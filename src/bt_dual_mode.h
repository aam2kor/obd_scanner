/**
 * @file bt_dual_mode.h
 * @brief Shared Dual-Mode Bluetooth (BR/EDR + BLE) Arbitrator, NVM Serial, 120s Pairing Window & 4-Bond LRU.
 *
 * Implements:
 *  - SYS-019: Shared 8-char NVM serial & Local Name ("ESP32-OBD-VCI-[XXXXXXXX]")
 *  - SYS-020: Single-host wireless exclusivity (disables BR/EDR Inquiry/Page Scan & BLE Advertising when connected)
 *  - SYS-022: 120-second post-boot pairing window & 4-bond Least Recently Used (LRU) eviction in NVS
 */

#ifndef BT_DUAL_MODE_H
#define BT_DUAL_MODE_H

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>
#include "esp_err.h"
#include "esp_bt_defs.h"

typedef enum {
    VCI_WIRELESS_NONE       = 0,
    VCI_WIRELESS_BT_CLASSIC = 1,
    VCI_WIRELESS_BLE        = 2,
} vci_wireless_transport_t;

typedef void (*bt_dual_mode_radio_ctrl_cb_t)(bool enable_discoverable);

/**
 * @brief Initialize ESP32 BT Controller (ESP_BT_MODE_BTDM), Bluedroid stack, NVM serial,
 *        120s post-boot pairing window timer, and 4-bond LRU table.
 */
esp_err_t bt_dual_mode_init(void);

/**
 * @brief Register radio discoverability/advertising callbacks for BR/EDR and BLE subsystems.
 */
void bt_dual_mode_register_bredr_ctrl(bt_dual_mode_radio_ctrl_cb_t ctrl_cb);
void bt_dual_mode_register_ble_ctrl(bt_dual_mode_radio_ctrl_cb_t ctrl_cb);

/**
 * @brief Retrieve the provisioned 8-char NVM serial string (e.g., "0F7787CC").
 */
const char *bt_dual_mode_get_serial(void);

/**
 * @brief Retrieve the full GAP local name ("ESP32-OBD-VCI-[XXXXXXXX]").
 */
const char *bt_dual_mode_get_device_name(void);

/**
 * @brief Return the currently active wireless transport (NONE, BT_CLASSIC, or BLE).
 */
vci_wireless_transport_t bt_dual_mode_get_active_transport(void);

/**
 * @brief Claim single-host wireless exclusivity when a transport connects (SYS-020).
 *        Immediately disables BR/EDR Inquiry/Page Scan and BLE Advertising.
 * @return true if claim succeeded, false if another wireless host is already active.
 */
bool bt_dual_mode_claim_connection(vci_wireless_transport_t transport);

/**
 * @brief Release single-host wireless exclusivity on disconnect (SYS-020).
 *        Re-enables BR/EDR Discoverable/Connectable and BLE Advertising within < 2.0 s.
 */
void bt_dual_mode_release_connection(vci_wireless_transport_t transport);

/**
 * @brief Check whether the 120-second post-boot pairing window is still open (SYS-022).
 */
bool bt_dual_mode_is_pairing_window_open(void);

/**
 * @brief Check whether a BR/EDR BD_ADDR is already present in the 4-entry LRU bond table.
 */
bool bt_dual_mode_is_bredr_bonded(const esp_bd_addr_t bda);

/**
 * @brief Record a newly bonded BR/EDR BD_ADDR in the 4-entry LRU table, evicting the
 *        Least Recently Used device from Bluedroid & NVS if full (SYS-022).
 */
void bt_dual_mode_record_bredr_bond(const esp_bd_addr_t bda);

/**
 * @brief Update the LRU recency timestamp for an existing bonded BR/EDR host.
 */
void bt_dual_mode_touch_bredr_bond(const esp_bd_addr_t bda);

/**
 * @brief Get current count of bonded BR/EDR devices stored in the LRU table.
 */
uint8_t bt_dual_mode_get_bredr_bond_count(void);

#endif /* BT_DUAL_MODE_H */
