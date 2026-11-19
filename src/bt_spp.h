/**
 * @file bt_spp.h
 * @brief Layer 1: Bluetooth Classic (BR/EDR v5.0 + SPP v1.2 DevB Acceptor) Transport (Core 0).
 *
 * Implements SYS-017 through SYS-026:
 *  - RFCOMM Server Channel 1, SDP UUID 0x1101, Service Name "OBD-II Serial Port"
 *  - Power Class 2 (+3 dBm <= +4 dBm), CoD 0x001F00, Local Name "ESP32-OBD-VCI-[XXXXXXXX]"
 *  - Security Mode 4 Level 2 (SSP Just Works, Legacy PIN 1234 fallback, Mandatory Encryption)
 *  - RFCOMM MTU >= 512 bytes, >= 500 kbps bidirectional throughput via Callback Mode
 *  - 5.0 s Link Supervision Timeout (LSTO) & 10.0 s Inactivity Sniff Mode
 */

#ifndef BT_SPP_H
#define BT_SPP_H

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>
#include "esp_err.h"

/* Bluetooth Classic Configuration Constants (SYS-017 .. SYS-026) */
#define VCI_BTC_SPP_SERVER_CHANNEL      1U
#define VCI_BTC_SPP_SERVICE_NAME        "OBD-II Serial Port"
#define VCI_BTC_COD_MAJOR_UNCATEGORIZED 0x1FU
#define VCI_BTC_COD_MINOR_DEFAULT       0x00U
#define VCI_BTC_COD_SERVICE_DEFAULT     0x000U
#define VCI_BTC_LEGACY_PIN              "1234"
#define VCI_BTC_RFCOMM_MIN_MTU_BYTES    512U
#define VCI_BTC_RFCOMM_DEFAULT_MTU      990U
#define VCI_BTC_LSTO_MS                 5000U
#define VCI_BTC_SNIFF_INACTIVITY_US     10000000ULL /* 10 seconds */
#define VCI_BTC_SNIFF_MIN_ITVL_MS       400U
#define VCI_BTC_SNIFF_MAX_ITVL_MS       500U
#define VCI_BTC_SNIFF_ATTEMPT           4U
#define VCI_BTC_SNIFF_TIMEOUT           1U

typedef struct {
    bool     connected;
    bool     encrypted;
    bool     in_sniff_mode;
    bool     pairing_window_open;
    uint16_t rfcomm_mtu;
    uint16_t lsto_ms;
    uint32_t sniff_entry_count;
    uint32_t sniff_wake_count;
    uint8_t  bond_count;
    uint8_t  max_bonds;
    uint32_t tx_data_drops;
    bool     tx_overrun_flag;
} bt_classic_link_status_t;

typedef void (*bt_spp_rx_cb_t)(const uint8_t *data, size_t len);
typedef void (*bt_spp_disconnect_cb_t)(void);

/**
 * @brief Initialize Bluetooth Classic GAP & SPP v1.2 Server (requires bt_dual_mode_init first).
 */
esp_err_t bt_spp_init(bt_spp_rx_cb_t rx_cb);

/**
 * @brief Register disconnect callback invoked on RFCOMM close / LSTO expiry (< 100 ms PDUDestruct).
 */
void bt_spp_set_disconnect_cb(bt_spp_disconnect_cb_t disconnect_cb);

/**
 * @brief Check whether a Bluetooth Classic SPP host is currently connected.
 */
bool bt_spp_is_connected(void);

/**
 * @brief Check whether the active SPP connection is encrypted.
 */
bool bt_spp_is_encrypted(void);

/**
 * @brief Trigger draining of tx_priority_queue over the active RFCOMM SPP link.
 */
void bt_spp_kick_tx(void);

/**
 * @brief Notify BT Classic link manager of CAN RX or RFCOMM activity (exits Sniff, resets 10s timer).
 */
void bt_spp_notify_activity(void);

/**
 * @brief Query current Bluetooth Classic link status and SYS-025 queue telemetry.
 */
esp_err_t bt_spp_get_link_status(bt_classic_link_status_t *out_status);

#endif /* BT_SPP_H */
