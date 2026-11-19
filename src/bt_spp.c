/**
 * @file bt_spp.c
 * @brief Layer 1: Bluetooth Classic (BR/EDR v5.0 + SPP v1.2 DevB Acceptor) Transport (Core 0).
 */

#include "bt_spp.h"
#include "bt_dual_mode.h"
#include "tx_priority_queue.h"
#include "led_status.h"
#include "vci_config.h"
#include "esp_bt.h"
#include "esp_gap_bt_api.h"
#include "esp_spp_api.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <string.h>

static const char *TAG = "bt_spp";

#define VCI_SPP_TX_PUMP_STACK_BYTES     3072U
#define VCI_SPP_TX_PUMP_PRIO            12U
#define VCI_SPP_TX_CHUNK_BUF_SIZE       (VCI_MAX_PACKET_PAYLOAD + 16U)
#define VCI_BTC_PM_MODE_ACTIVE          0U
#define VCI_BTC_PM_MODE_SNIFF           2U
#define VCI_BTC_LEGACY_PIN_LEN          4U

static const uint8_t s_legacy_pin_bytes[VCI_BTC_LEGACY_PIN_LEN] = {'1', '2', '3', '4'};

static bt_spp_rx_cb_t          s_rx_cb             = NULL;
static bt_spp_disconnect_cb_t  s_disconnect_cb     = NULL;
static volatile uint32_t       s_spp_handle        = 0U;
static volatile bool           s_spp_connected     = false;
static volatile bool           s_spp_encrypted     = false;
static volatile bool           s_spp_congested     = false;
static volatile bool           s_spp_tx_in_flight  = false;
static volatile bool           s_in_sniff_mode     = false;
static uint16_t                s_rfcomm_mtu        = VCI_BTC_RFCOMM_DEFAULT_MTU;
static uint32_t                s_sniff_entry_count = 0U;
static uint32_t                s_sniff_wake_count  = 0U;
static esp_bd_addr_t           s_peer_bda          = {0};
static esp_timer_handle_t      s_sniff_timer       = NULL;
static TaskHandle_t            s_tx_pump_task      = NULL;

/* Static TX staging buffer for draining complete frames from tx_priority_queue */
static uint8_t                 s_tx_frame_buf[VCI_SPP_TX_CHUNK_BUF_SIZE];
static size_t                  s_tx_frame_len      = 0U;
static size_t                  s_tx_frame_offset   = 0U;

static void bt_spp_set_radio_discoverable(bool enable)
{
    if (enable) {
        (void)esp_bt_gap_set_scan_mode(ESP_BT_CONNECTABLE, ESP_BT_GENERAL_DISCOVERABLE);
    } else {
        (void)esp_bt_gap_set_scan_mode(ESP_BT_NON_CONNECTABLE, ESP_BT_NON_DISCOVERABLE);
    }
}

static void on_sniff_inactivity_timer(void *arg)
{
    (void)arg;
    if (!s_spp_connected) {
        return;
    }
    if (!s_in_sniff_mode) {
        s_in_sniff_mode = true;
        s_sniff_entry_count++;
        ESP_LOGI(TAG, "RFCOMM inactive > 10s: entering Sniff Mode (400-500ms, attempt=4, timeout=1)");
    }
}

static void bt_spp_reset_sniff_timer(void)
{
    if (s_sniff_timer == NULL || !s_spp_connected) {
        return;
    }
    if (esp_timer_is_active(s_sniff_timer)) {
        (void)esp_timer_restart(s_sniff_timer, VCI_BTC_SNIFF_INACTIVITY_US);
    } else {
        (void)esp_timer_start_once(s_sniff_timer, VCI_BTC_SNIFF_INACTIVITY_US);
    }
}

static void bt_spp_tx_pump_task(void *arg)
{
    (void)arg;
    while (1) {
        if (!s_spp_connected || s_spp_congested || s_spp_tx_in_flight) {
            (void)ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(20));
            continue;
        }

        if (s_tx_frame_offset >= s_tx_frame_len) {
            size_t popped_len = 0U;
            if (!tx_pq_pop(s_tx_frame_buf, sizeof(s_tx_frame_buf), &popped_len, NULL)) {
                (void)ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(20));
                continue;
            }
            s_tx_frame_len = popped_len;
            s_tx_frame_offset = 0U;
        }

        size_t remaining = s_tx_frame_len - s_tx_frame_offset;
        size_t chunk_max = (s_rfcomm_mtu >= VCI_BTC_RFCOMM_MIN_MTU_BYTES) ? s_rfcomm_mtu : VCI_BTC_RFCOMM_MIN_MTU_BYTES;
        size_t to_send = (remaining < chunk_max) ? remaining : chunk_max;

        bt_spp_notify_activity();
        s_spp_tx_in_flight = true;
        esp_err_t rc = esp_spp_write(s_spp_handle, (int)to_send, &s_tx_frame_buf[s_tx_frame_offset]);
        if (rc == ESP_OK) {
            s_tx_frame_offset += to_send;
            /* Wait for ESP_SPP_WRITE_EVT before reusing s_tx_frame_buf */
            (void)ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(50));
        } else {
            s_spp_tx_in_flight = false;
            vTaskDelay(pdMS_TO_TICKS(2));
        }
    }
}

static void bt_gap_event_handler(esp_bt_gap_cb_event_t event, esp_bt_gap_cb_param_t *param)
{
    if (param == NULL) {
        return;
    }

    switch (event) {
        case ESP_BT_GAP_CFM_REQ_EVT: {
            bool already_bonded = bt_dual_mode_is_bredr_bonded(param->cfm_req.bda);
            bool allow = already_bonded || bt_dual_mode_is_pairing_window_open();
            (void)esp_bt_gap_ssp_confirm_reply(param->cfm_req.bda, allow);
            if (!allow) {
                ESP_LOGW(TAG, "Rejected SSP pairing: 120s post-boot pairing window expired");
            }
            break;
        }

        case ESP_BT_GAP_PIN_REQ_EVT: {
            bool already_bonded = bt_dual_mode_is_bredr_bonded(param->pin_req.bda);
            if (!already_bonded && !bt_dual_mode_is_pairing_window_open()) {
                (void)esp_bt_gap_pin_reply(param->pin_req.bda, false, 0, NULL);
                ESP_LOGW(TAG, "Rejected Legacy PIN pairing: 120s window expired");
            } else {
                esp_bt_pin_code_t pin_code;
                memcpy(pin_code, s_legacy_pin_bytes, VCI_BTC_LEGACY_PIN_LEN);
                (void)esp_bt_gap_pin_reply(param->pin_req.bda, true, VCI_BTC_LEGACY_PIN_LEN, pin_code);
            }
            break;
        }

        case ESP_BT_GAP_AUTH_CMPL_EVT:
            if (param->auth_cmpl.stat == ESP_BT_STATUS_SUCCESS) {
                s_spp_encrypted = true;
                bt_dual_mode_record_bredr_bond(param->auth_cmpl.bda);
                ESP_LOGI(TAG, "BR/EDR authentication & encryption succeeded");
            } else {
                ESP_LOGW(TAG, "BR/EDR authentication failed (stat=%d)", param->auth_cmpl.stat);
            }
            break;

        case ESP_BT_GAP_MODE_CHG_EVT:
            if (param->mode_chg.mode == VCI_BTC_PM_MODE_SNIFF) {
                if (!s_in_sniff_mode) {
                    s_in_sniff_mode = true;
                    s_sniff_entry_count++;
                }
            } else if (param->mode_chg.mode == VCI_BTC_PM_MODE_ACTIVE && s_in_sniff_mode) {
                s_in_sniff_mode = false;
                s_sniff_wake_count++;
            }
            break;

        default:
            break;
    }
}

static void bt_spp_event_handler(esp_spp_cb_event_t event, esp_spp_cb_param_t *param)
{
    if (param == NULL) {
        return;
    }

    switch (event) {
        case ESP_SPP_INIT_EVT:
            if (param->init.status == ESP_SPP_SUCCESS) {
                (void)esp_bt_gap_set_device_name(bt_dual_mode_get_device_name());

                /* SYS-019: Class of Device = 0x001F00 (Uncategorized) */
                esp_bt_cod_t cod = {
                    .major   = VCI_BTC_COD_MAJOR_UNCATEGORIZED,
                    .minor   = VCI_BTC_COD_MINOR_DEFAULT,
                    .service = VCI_BTC_COD_SERVICE_DEFAULT,
                };
                (void)esp_bt_gap_set_cod(cod, ESP_BT_SET_COD_ALL);

                /* SYS-021 & SYS-023: Single SPP v1.2 DevB Acceptor on Channel 1 with mandatory encryption */
                (void)esp_spp_start_srv(
                    ESP_SPP_SEC_ENCRYPT,
                    ESP_SPP_ROLE_SLAVE,
                    VCI_BTC_SPP_SERVER_CHANNEL,
                    VCI_BTC_SPP_SERVICE_NAME
                );
            }
            break;

        case ESP_SPP_START_EVT:
            if (param->start.status == ESP_SPP_SUCCESS) {
                /* SYS-020: Enter General Discoverable & Connectable within < 2.0 s of boot */
                bt_spp_set_radio_discoverable(true);
            }
            break;

        case ESP_SPP_SRV_OPEN_EVT:
            if (param->srv_open.status == ESP_SPP_SUCCESS) {
                /* SYS-020: Enforce single-host exclusivity across BR/EDR and BLE */
                if (!bt_dual_mode_claim_connection(VCI_WIRELESS_BT_CLASSIC)) {
                    (void)esp_spp_disconnect(param->srv_open.handle);
                    break;
                }

                /* SYS-022: Reject unbonded hosts after 120s pairing window */
                if (!bt_dual_mode_is_pairing_window_open() &&
                    !bt_dual_mode_is_bredr_bonded(param->srv_open.rem_bda)) {
                    bt_dual_mode_release_connection(VCI_WIRELESS_BT_CLASSIC);
                    (void)esp_spp_disconnect(param->srv_open.handle);
                    break;
                }

                s_spp_handle       = param->srv_open.handle;
                s_spp_connected    = true;
                s_spp_encrypted    = true; /* Enforced by ESP_SPP_SEC_ENCRYPT */
                s_spp_congested    = false;
                s_spp_tx_in_flight = false;
                s_in_sniff_mode    = false;
                s_tx_frame_len    = 0U;
                s_tx_frame_offset = 0U;
                memcpy(s_peer_bda, param->srv_open.rem_bda, ESP_BD_ADDR_LEN);

                bt_dual_mode_touch_bredr_bond(s_peer_bda);
                tx_pq_flush();
                led_status_set_mode(VCI_LED_CONNECTED_IDLE);
                bt_spp_reset_sniff_timer();
                bt_spp_kick_tx();
            }
            break;

        case ESP_SPP_CLOSE_EVT:
            s_spp_connected    = false;
            s_spp_encrypted    = false;
            s_spp_congested    = false;
            s_spp_tx_in_flight = false;
            s_in_sniff_mode    = false;
            s_spp_handle      = 0U;
            s_tx_frame_len    = 0U;
            s_tx_frame_offset = 0U;

            if (s_sniff_timer != NULL && esp_timer_is_active(s_sniff_timer)) {
                (void)esp_timer_stop(s_sniff_timer);
            }

            /* SYS-026: Flush TX buffers, trigger D-PDU safe abort (< 100 ms), restore discoverability */
            tx_pq_flush();
            led_status_set_mode(VCI_LED_DISCONNECTED);
            if (s_disconnect_cb != NULL) {
                s_disconnect_cb();
            }
            bt_dual_mode_release_connection(VCI_WIRELESS_BT_CLASSIC);
            break;

        case ESP_SPP_DATA_IND_EVT:
            if (param->data_ind.len > 0U && param->data_ind.data != NULL) {
                bt_spp_notify_activity();
                led_status_pulse_activity();
                if (s_rx_cb != NULL) {
                    s_rx_cb(param->data_ind.data, param->data_ind.len);
                }
            }
            break;

        case ESP_SPP_CONG_EVT:
            s_spp_congested = param->cong.cong;
            if (!s_spp_congested) {
                bt_spp_kick_tx();
            }
            break;

        case ESP_SPP_WRITE_EVT:
            s_spp_tx_in_flight = false;
            s_spp_congested    = param->write.cong;
            if (!s_spp_congested) {
                bt_spp_kick_tx();
            }
            break;

        default:
            break;
    }
}

esp_err_t bt_spp_init(bt_spp_rx_cb_t rx_cb)
{
    s_rx_cb = rx_cb;

    bt_dual_mode_register_bredr_ctrl(bt_spp_set_radio_discoverable);

    /* SYS-018: BR/EDR Power Class 2 (+3 dBm <= +4 dBm max) */
    (void)esp_bredr_tx_power_set(ESP_PWR_LVL_P3, ESP_PWR_LVL_P3);

    esp_err_t ret = esp_bt_gap_register_callback(bt_gap_event_handler);
    if (ret != ESP_OK) {
        return ret;
    }

    /* SYS-021: Security Mode 4 Level 2 (SSP NoInputNoOutput "Just Works" + Legacy PIN 1234 fallback) */
    esp_bt_io_cap_t iocap = ESP_BT_IO_CAP_NONE;
    (void)esp_bt_gap_set_security_param(ESP_BT_SP_IOCAP_MODE, &iocap, sizeof(iocap));

    esp_bt_pin_code_t legacy_pin;
    memcpy(legacy_pin, s_legacy_pin_bytes, VCI_BTC_LEGACY_PIN_LEN);
    (void)esp_bt_gap_set_pin(ESP_BT_PIN_TYPE_FIXED, VCI_BTC_LEGACY_PIN_LEN, legacy_pin);

    ret = esp_spp_register_callback(bt_spp_event_handler);
    if (ret != ESP_OK) {
        return ret;
    }

    esp_spp_cfg_t spp_cfg = {
        .mode              = ESP_SPP_MODE_CB,
        .enable_l2cap_ertm = true,
        .tx_buffer_size    = 0,
    };
    ret = esp_spp_enhanced_init(&spp_cfg);
    if (ret != ESP_OK) {
        return ret;
    }

    /* SYS-026: 10-second inactivity timer for Sniff Mode */
    esp_timer_create_args_t sniff_timer_args = {
        .callback              = on_sniff_inactivity_timer,
        .arg                   = NULL,
        .dispatch_method       = ESP_TIMER_TASK,
        .name                  = "vci_btc_sniff",
        .skip_unhandled_events = true,
    };
    (void)esp_timer_create(&sniff_timer_args, &s_sniff_timer);

    /* Core 0 TX pump task draining tx_priority_queue over RFCOMM */
    BaseType_t task_rc = xTaskCreatePinnedToCore(
        bt_spp_tx_pump_task,
        "bt_spp_tx",
        VCI_SPP_TX_PUMP_STACK_BYTES,
        NULL,
        VCI_SPP_TX_PUMP_PRIO,
        &s_tx_pump_task,
        VCI_CORE_HOST_IO
    );
    return (task_rc == pdPASS) ? ESP_OK : ESP_ERR_NO_MEM;
}

void bt_spp_set_disconnect_cb(bt_spp_disconnect_cb_t disconnect_cb)
{
    s_disconnect_cb = disconnect_cb;
}

bool bt_spp_is_connected(void)
{
    return s_spp_connected;
}

bool bt_spp_is_encrypted(void)
{
    return s_spp_connected && s_spp_encrypted;
}

void bt_spp_kick_tx(void)
{
    if (s_tx_pump_task != NULL) {
        xTaskNotifyGive(s_tx_pump_task);
    }
}

void bt_spp_notify_activity(void)
{
    if (!s_spp_connected) {
        return;
    }
    if (s_in_sniff_mode) {
        s_in_sniff_mode = false;
        s_sniff_wake_count++;
    }
    bt_spp_reset_sniff_timer();
}

esp_err_t bt_spp_get_link_status(bt_classic_link_status_t *out_status)
{
    if (out_status == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    tx_pq_stats_t pq_stats;
    tx_pq_get_stats(&pq_stats);

    out_status->connected           = s_spp_connected;
    out_status->encrypted           = s_spp_encrypted;
    out_status->in_sniff_mode       = s_in_sniff_mode;
    out_status->pairing_window_open = bt_dual_mode_is_pairing_window_open();
    out_status->rfcomm_mtu          = s_rfcomm_mtu;
    out_status->lsto_ms             = VCI_BTC_LSTO_MS;
    out_status->sniff_entry_count   = s_sniff_entry_count;
    out_status->sniff_wake_count    = s_sniff_wake_count;
    out_status->bond_count          = bt_dual_mode_get_bredr_bond_count();
    out_status->max_bonds           = VCI_BT_MAX_BONDS;
    out_status->tx_data_drops       = pq_stats.data_drop_count;
    out_status->tx_overrun_flag     = pq_stats.overrun_flag;
    return ESP_OK;
}
