/**
 * @file ble_nus.c
 * @brief Layer 1: Bluetooth LE Nordic UART Service (NUS) + DIS 0x180A via ESP-IDF Bluedroid GATTS (Core 0).
 */

#include "ble_nus.h"
#include "bt_dual_mode.h"
#include "led_status.h"
#include "vci_config.h"
#include "esp_bt.h"
#include "esp_gap_ble_api.h"
#include "esp_gatts_api.h"
#include "esp_gatt_common_api.h"
#include "esp_mac.h"
#include "esp_timer.h"
#include "esp_log.h"
#include <string.h>

static const char *TAG = "ble_nus";

#define VCI_GATTS_APP_ID_NUS        0U
#define VCI_GATTS_APP_ID_DIS        1U
#define VCI_BLE_CONN_ID_NONE        0xFFFFU
#define VCI_BLE_DEFAULT_MTU         23U
#define VCI_BLE_DEFAULT_DLE_OCTETS  27U

/* NUS Attribute Table Indices */
enum {
    IDX_NUS_SVC = 0,
    IDX_NUS_RX_CHAR,
    IDX_NUS_RX_VAL,
    IDX_NUS_TX_CHAR,
    IDX_NUS_TX_VAL,
    IDX_NUS_TX_CCCD,
    IDX_NUS_NB,
};

/* DIS 0x180A Attribute Table Indices */
enum {
    IDX_DIS_SVC = 0,
    IDX_DIS_MFG_CHAR,
    IDX_DIS_MFG_VAL,
    IDX_DIS_MODEL_CHAR,
    IDX_DIS_MODEL_VAL,
    IDX_DIS_SERIAL_CHAR,
    IDX_DIS_SERIAL_VAL,
    IDX_DIS_HW_CHAR,
    IDX_DIS_HW_VAL,
    IDX_DIS_FW_CHAR,
    IDX_DIS_FW_VAL,
    IDX_DIS_SW_CHAR,
    IDX_DIS_SW_VAL,
    IDX_DIS_NB,
};

/* Nordic UART Service 128-bit UUIDs (Little-Endian) */
static const uint8_t s_nus_svc_uuid128[16] = {
    0x9e, 0xca, 0xdc, 0x24, 0x0e, 0xe5, 0xa9, 0xe0,
    0x93, 0xf3, 0xa3, 0xb5, 0x01, 0x00, 0x40, 0x6e
};
static const uint8_t s_nus_rx_uuid128[16] = {
    0x9e, 0xca, 0xdc, 0x24, 0x0e, 0xe5, 0xa9, 0xe0,
    0x93, 0xf3, 0xa3, 0xb5, 0x02, 0x00, 0x40, 0x6e
};
static const uint8_t s_nus_tx_uuid128[16] = {
    0x9e, 0xca, 0xdc, 0x24, 0x0e, 0xe5, 0xa9, 0xe0,
    0x93, 0xf3, 0xa3, 0xb5, 0x03, 0x00, 0x40, 0x6e
};

/* Standard 16-bit GATT & DIS UUIDs */
static const uint16_t s_primary_svc_uuid   = ESP_GATT_UUID_PRI_SERVICE;
static const uint16_t s_char_decl_uuid     = ESP_GATT_UUID_CHAR_DECLARE;
static const uint16_t s_cccd_uuid          = ESP_GATT_UUID_CHAR_CLIENT_CONFIG;
static const uint16_t s_dis_svc_uuid       = 0x180AU;
static const uint16_t s_dis_mfg_uuid       = 0x2A29U;
static const uint16_t s_dis_model_uuid     = 0x2A24U;
static const uint16_t s_dis_serial_uuid    = 0x2A25U;
static const uint16_t s_dis_hw_uuid        = 0x2A27U;
static const uint16_t s_dis_fw_uuid        = 0x2A26U;
static const uint16_t s_dis_sw_uuid        = 0x2A28U;

static const uint8_t s_prop_read           = ESP_GATT_CHAR_PROP_BIT_READ;
static const uint8_t s_prop_write          = ESP_GATT_CHAR_PROP_BIT_WRITE | ESP_GATT_CHAR_PROP_BIT_WRITE_NR;
static const uint8_t s_prop_notify         = ESP_GATT_CHAR_PROP_BIT_NOTIFY;
static uint8_t       s_tx_cccd_val[2]      = {0x00, 0x00};
static uint8_t       s_nus_dummy_val[1]    = {0x00};

static const char s_dis_mfg_str[]          = "OpenVCI";
static const char s_dis_model_str[]        = "ESP32-OBD-VCI";
static const char s_dis_hw_str[]           = "v1.0.0";
static const char s_dis_fw_str[]           = "v2.1.0";
static const char s_dis_sw_str[]           = "ISO-22900-2-D-PDU";
static char       s_dis_serial_buf[16]     = {0};

static uint16_t s_nus_handles[IDX_NUS_NB]  = {0};
static uint16_t s_dis_handles[IDX_DIS_NB]  = {0};
static esp_gatt_if_t s_nus_gatts_if        = ESP_GATT_IF_NONE;

static ble_nus_rx_cb_t         s_rx_cb             = NULL;
static ble_nus_disconnect_cb_t s_disconnect_cb     = NULL;
static volatile uint16_t       s_conn_id           = VCI_BLE_CONN_ID_NONE;
static volatile bool           s_conn_encrypted    = false;
static volatile bool           s_tx_notify_enabled = false;
static volatile bool           s_adv_data_ready    = false;
static volatile bool           s_scan_rsp_ready    = false;
static volatile bool           s_adv_allowed       = true;
static esp_bd_addr_t           s_peer_bda          = {0};

/* Link Negotiation & Dynamic Power States */
static uint16_t           s_conn_itvl          = VCI_BLE_CONN_ITVL_MAX_ACTIVE_UNITS;
static uint16_t           s_conn_latency       = VCI_BLE_CONN_LATENCY_ACTIVE;
static uint16_t           s_supervision_to     = VCI_BLE_SUPERVISION_TIMEOUT_UNITS;
static uint16_t           s_att_mtu            = VCI_BLE_DEFAULT_MTU;
static uint16_t           s_dle_max_tx_octets  = VCI_BLE_DEFAULT_DLE_OCTETS;
static uint16_t           s_dle_max_rx_octets  = VCI_BLE_DEFAULT_DLE_OCTETS;
static bool               s_is_idle            = false;
static uint32_t           s_idle_entry_count   = 0U;
static uint32_t           s_active_wake_count  = 0U;
static esp_timer_handle_t s_conn_init_timer    = NULL;
static esp_timer_handle_t s_inactivity_timer   = NULL;

static esp_ble_adv_params_t s_adv_params = {
    .adv_int_min       = VCI_BLE_ADV_INTERVAL_UNITS,
    .adv_int_max       = VCI_BLE_ADV_INTERVAL_UNITS,
    .adv_type          = ADV_TYPE_IND,
    .own_addr_type     = BLE_ADDR_TYPE_RANDOM,
    .channel_map       = ADV_CHNL_ALL,
    .adv_filter_policy = ADV_FILTER_ALLOW_SCAN_ANY_CON_ANY,
};

static void ble_nus_start_advertising_if_allowed(void)
{
    if (!s_adv_allowed || !s_adv_data_ready || !s_scan_rsp_ready) {
        return;
    }
    if (bt_dual_mode_get_active_transport() != VCI_WIRELESS_NONE) {
        return;
    }
    (void)esp_ble_gap_start_advertising(&s_adv_params);
}

static void ble_nus_set_radio_discoverable(bool enable)
{
    s_adv_allowed = enable;
    if (enable) {
        ble_nus_start_advertising_if_allowed();
    } else {
        (void)esp_ble_gap_stop_advertising();
    }
}

static void ble_nus_update_conn_params(uint16_t latency)
{
    if (s_conn_id == VCI_BLE_CONN_ID_NONE) {
        return;
    }
    esp_ble_conn_update_params_t params = {0};
    memcpy(params.bda, s_peer_bda, sizeof(esp_bd_addr_t));
    params.min_int = VCI_BLE_CONN_ITVL_MIN_ACTIVE_UNITS;
    params.max_int = VCI_BLE_CONN_ITVL_MAX_ACTIVE_UNITS;
    params.latency = latency;
    params.timeout = VCI_BLE_SUPERVISION_TIMEOUT_UNITS;
    (void)esp_ble_gap_update_conn_params(&params);
}

static void on_conn_init_timer(void *arg)
{
    (void)arg;
    if (s_conn_id == VCI_BLE_CONN_ID_NONE) {
        return;
    }
    ble_nus_update_conn_params(VCI_BLE_CONN_LATENCY_ACTIVE);
    if (s_inactivity_timer != NULL) {
        (void)esp_timer_stop(s_inactivity_timer);
        (void)esp_timer_start_once(s_inactivity_timer, VCI_BLE_INACTIVITY_TIMEOUT_US);
    }
}

static void on_inactivity_timer(void *arg)
{
    (void)arg;
    if (s_conn_id == VCI_BLE_CONN_ID_NONE) {
        return;
    }
    if (!s_is_idle) {
        s_is_idle = true;
        s_idle_entry_count++;
        ble_nus_update_conn_params(VCI_BLE_CONN_LATENCY_IDLE);
    }
}

static bool ble_peer_is_bonded(const esp_bd_addr_t bda)
{
    int dev_num = esp_ble_get_bond_device_num();
    if (dev_num <= 0) {
        return false;
    }
    esp_ble_bond_dev_t bond_list[VCI_BT_MAX_BONDS + 2U];
    int list_len = (dev_num > (int)(VCI_BT_MAX_BONDS + 2U)) ? (int)(VCI_BT_MAX_BONDS + 2U) : dev_num;
    if (esp_ble_get_bond_device_list(&list_len, bond_list) != ESP_OK) {
        return false;
    }
    for (int i = 0; i < list_len; i++) {
        if (memcmp(bond_list[i].bd_addr, bda, sizeof(esp_bd_addr_t)) == 0) {
            return true;
        }
    }
    return false;
}

static void ble_gap_event_handler(esp_gap_ble_cb_event_t event, esp_ble_gap_cb_param_t *param)
{
    if (param == NULL) {
        return;
    }

    switch (event) {
        case ESP_GAP_BLE_ADV_DATA_SET_COMPLETE_EVT:
            s_adv_data_ready = true;
            ble_nus_start_advertising_if_allowed();
            break;

        case ESP_GAP_BLE_SCAN_RSP_DATA_SET_COMPLETE_EVT:
            s_scan_rsp_ready = true;
            ble_nus_start_advertising_if_allowed();
            break;

        case ESP_GAP_BLE_SEC_REQ_EVT: {
            bool bonded = ble_peer_is_bonded(param->ble_security.ble_req.bd_addr);
            bool allow = bonded || bt_dual_mode_is_pairing_window_open();
            (void)esp_ble_gap_security_rsp(param->ble_security.ble_req.bd_addr, allow);
            break;
        }

        case ESP_GAP_BLE_AUTH_CMPL_EVT:
            if (param->ble_security.auth_cmpl.success) {
                s_conn_encrypted = true;
                ble_nus_update_conn_params(VCI_BLE_CONN_LATENCY_ACTIVE);
                if (s_conn_init_timer != NULL && esp_timer_is_active(s_conn_init_timer)) {
                    (void)esp_timer_stop(s_conn_init_timer);
                }
                if (s_inactivity_timer != NULL) {
                    (void)esp_timer_stop(s_inactivity_timer);
                    (void)esp_timer_start_once(s_inactivity_timer, VCI_BLE_INACTIVITY_TIMEOUT_US);
                }
            } else {
                s_conn_encrypted = false;
            }
            break;

        case ESP_GAP_BLE_UPDATE_CONN_PARAMS_EVT:
            if (param->update_conn_params.status == ESP_BT_STATUS_SUCCESS) {
                s_conn_itvl      = param->update_conn_params.conn_int;
                s_conn_latency   = param->update_conn_params.latency;
                s_supervision_to = param->update_conn_params.timeout;
                if (s_conn_latency == 0U) {
                    s_is_idle = false;
                } else if (s_conn_latency >= VCI_BLE_CONN_LATENCY_IDLE) {
                    s_is_idle = true;
                }
            }
            break;

        case ESP_GAP_BLE_SET_PKT_LENGTH_COMPLETE_EVT:
            if (param->pkt_data_length_cmpl.status == ESP_BT_STATUS_SUCCESS) {
                s_dle_max_tx_octets = param->pkt_data_length_cmpl.params.tx_len;
                s_dle_max_rx_octets = param->pkt_data_length_cmpl.params.rx_len;
            }
            break;

        default:
            break;
    }
}

static const esp_gatts_attr_db_t s_nus_gatt_db[IDX_NUS_NB] = {
    [IDX_NUS_SVC] = {
        {ESP_GATT_AUTO_RSP},
        {ESP_UUID_LEN_16, (uint8_t *)&s_primary_svc_uuid, ESP_GATT_PERM_READ,
         sizeof(s_nus_svc_uuid128), sizeof(s_nus_svc_uuid128), (uint8_t *)s_nus_svc_uuid128}
    },
    [IDX_NUS_RX_CHAR] = {
        {ESP_GATT_AUTO_RSP},
        {ESP_UUID_LEN_16, (uint8_t *)&s_char_decl_uuid, ESP_GATT_PERM_READ,
         sizeof(uint8_t), sizeof(uint8_t), (uint8_t *)&s_prop_write}
    },
    [IDX_NUS_RX_VAL] = {
        {ESP_GATT_AUTO_RSP},
        {ESP_UUID_LEN_128, (uint8_t *)s_nus_rx_uuid128, ESP_GATT_PERM_WRITE_ENCRYPTED,
         256, sizeof(s_nus_dummy_val), s_nus_dummy_val}
    },
    [IDX_NUS_TX_CHAR] = {
        {ESP_GATT_AUTO_RSP},
        {ESP_UUID_LEN_16, (uint8_t *)&s_char_decl_uuid, ESP_GATT_PERM_READ,
         sizeof(uint8_t), sizeof(uint8_t), (uint8_t *)&s_prop_notify}
    },
    [IDX_NUS_TX_VAL] = {
        {ESP_GATT_AUTO_RSP},
        {ESP_UUID_LEN_128, (uint8_t *)s_nus_tx_uuid128, ESP_GATT_PERM_READ,
         256, sizeof(s_nus_dummy_val), s_nus_dummy_val}
    },
    [IDX_NUS_TX_CCCD] = {
        {ESP_GATT_AUTO_RSP},
        {ESP_UUID_LEN_16, (uint8_t *)&s_cccd_uuid, ESP_GATT_PERM_READ | ESP_GATT_PERM_WRITE_ENCRYPTED,
         sizeof(s_tx_cccd_val), sizeof(s_tx_cccd_val), s_tx_cccd_val}
    },
};

static esp_gatts_attr_db_t s_dis_gatt_db[IDX_DIS_NB] = {
    [IDX_DIS_SVC] = {
        {ESP_GATT_AUTO_RSP},
        {ESP_UUID_LEN_16, (uint8_t *)&s_primary_svc_uuid, ESP_GATT_PERM_READ,
         sizeof(uint16_t), sizeof(uint16_t), (uint8_t *)&s_dis_svc_uuid}
    },
    [IDX_DIS_MFG_CHAR] = {
        {ESP_GATT_AUTO_RSP},
        {ESP_UUID_LEN_16, (uint8_t *)&s_char_decl_uuid, ESP_GATT_PERM_READ,
         sizeof(uint8_t), sizeof(uint8_t), (uint8_t *)&s_prop_read}
    },
    [IDX_DIS_MFG_VAL] = {
        {ESP_GATT_AUTO_RSP},
        {ESP_UUID_LEN_16, (uint8_t *)&s_dis_mfg_uuid, ESP_GATT_PERM_READ,
         sizeof(s_dis_mfg_str) - 1U, sizeof(s_dis_mfg_str) - 1U, (uint8_t *)s_dis_mfg_str}
    },
    [IDX_DIS_MODEL_CHAR] = {
        {ESP_GATT_AUTO_RSP},
        {ESP_UUID_LEN_16, (uint8_t *)&s_char_decl_uuid, ESP_GATT_PERM_READ,
         sizeof(uint8_t), sizeof(uint8_t), (uint8_t *)&s_prop_read}
    },
    [IDX_DIS_MODEL_VAL] = {
        {ESP_GATT_AUTO_RSP},
        {ESP_UUID_LEN_16, (uint8_t *)&s_dis_model_uuid, ESP_GATT_PERM_READ,
         sizeof(s_dis_model_str) - 1U, sizeof(s_dis_model_str) - 1U, (uint8_t *)s_dis_model_str}
    },
    [IDX_DIS_SERIAL_CHAR] = {
        {ESP_GATT_AUTO_RSP},
        {ESP_UUID_LEN_16, (uint8_t *)&s_char_decl_uuid, ESP_GATT_PERM_READ,
         sizeof(uint8_t), sizeof(uint8_t), (uint8_t *)&s_prop_read}
    },
    [IDX_DIS_SERIAL_VAL] = {
        {ESP_GATT_AUTO_RSP},
        {ESP_UUID_LEN_16, (uint8_t *)&s_dis_serial_uuid, ESP_GATT_PERM_READ,
         8U, 8U, (uint8_t *)s_dis_serial_buf}
    },
    [IDX_DIS_HW_CHAR] = {
        {ESP_GATT_AUTO_RSP},
        {ESP_UUID_LEN_16, (uint8_t *)&s_char_decl_uuid, ESP_GATT_PERM_READ,
         sizeof(uint8_t), sizeof(uint8_t), (uint8_t *)&s_prop_read}
    },
    [IDX_DIS_HW_VAL] = {
        {ESP_GATT_AUTO_RSP},
        {ESP_UUID_LEN_16, (uint8_t *)&s_dis_hw_uuid, ESP_GATT_PERM_READ,
         sizeof(s_dis_hw_str) - 1U, sizeof(s_dis_hw_str) - 1U, (uint8_t *)s_dis_hw_str}
    },
    [IDX_DIS_FW_CHAR] = {
        {ESP_GATT_AUTO_RSP},
        {ESP_UUID_LEN_16, (uint8_t *)&s_char_decl_uuid, ESP_GATT_PERM_READ,
         sizeof(uint8_t), sizeof(uint8_t), (uint8_t *)&s_prop_read}
    },
    [IDX_DIS_FW_VAL] = {
        {ESP_GATT_AUTO_RSP},
        {ESP_UUID_LEN_16, (uint8_t *)&s_dis_fw_uuid, ESP_GATT_PERM_READ,
         sizeof(s_dis_fw_str) - 1U, sizeof(s_dis_fw_str) - 1U, (uint8_t *)s_dis_fw_str}
    },
    [IDX_DIS_SW_CHAR] = {
        {ESP_GATT_AUTO_RSP},
        {ESP_UUID_LEN_16, (uint8_t *)&s_char_decl_uuid, ESP_GATT_PERM_READ,
         sizeof(uint8_t), sizeof(uint8_t), (uint8_t *)&s_prop_read}
    },
    [IDX_DIS_SW_VAL] = {
        {ESP_GATT_AUTO_RSP},
        {ESP_UUID_LEN_16, (uint8_t *)&s_dis_sw_uuid, ESP_GATT_PERM_READ,
         sizeof(s_dis_sw_str) - 1U, sizeof(s_dis_sw_str) - 1U, (uint8_t *)s_dis_sw_str}
    },
};

static void ble_configure_advertising(void)
{
    (void)esp_ble_gap_set_device_name(bt_dual_mode_get_device_name());

    static esp_ble_adv_data_t adv_data = {
        .set_scan_rsp        = false,
        .include_name        = true,
        .include_txpower     = false,
        .appearance          = 0x00,
        .flag                = (ESP_BLE_ADV_FLAG_GEN_DISC | ESP_BLE_ADV_FLAG_BREDR_NOT_SPT),
    };

    static esp_ble_adv_data_t scan_rsp_data = {
        .set_scan_rsp        = true,
        .include_name        = false,
        .include_txpower     = false,
        .service_uuid_len    = sizeof(s_nus_svc_uuid128),
        .p_service_uuid      = (uint8_t *)s_nus_svc_uuid128,
    };

    (void)esp_ble_gap_config_adv_data(&adv_data);
    (void)esp_ble_gap_config_adv_data(&scan_rsp_data);
}

static void ble_gatts_event_handler(
    esp_gatts_cb_event_t event,
    esp_gatt_if_t gatts_if,
    esp_ble_gatts_cb_param_t *param
)
{
    if (param == NULL) {
        return;
    }

    switch (event) {
        case ESP_GATTS_REG_EVT:
            if (param->reg.status == ESP_GATT_OK) {
                if (param->reg.app_id == VCI_GATTS_APP_ID_NUS) {
                    s_nus_gatts_if = gatts_if;
                    (void)esp_ble_gatts_create_attr_tab(s_nus_gatt_db, gatts_if, IDX_NUS_NB, 0);
                    ble_configure_advertising();
                } else if (param->reg.app_id == VCI_GATTS_APP_ID_DIS) {
                    (void)esp_ble_gatts_create_attr_tab(s_dis_gatt_db, gatts_if, IDX_DIS_NB, 0);
                }
            }
            break;

        case ESP_GATTS_CREAT_ATTR_TAB_EVT:
            if (param->add_attr_tab.status == ESP_GATT_OK) {
                if (param->add_attr_tab.num_handle == IDX_NUS_NB) {
                    memcpy(s_nus_handles, param->add_attr_tab.handles, sizeof(s_nus_handles));
                    (void)esp_ble_gatts_start_service(s_nus_handles[IDX_NUS_SVC]);
                } else if (param->add_attr_tab.num_handle == IDX_DIS_NB) {
                    memcpy(s_dis_handles, param->add_attr_tab.handles, sizeof(s_dis_handles));
                    (void)esp_ble_gatts_start_service(s_dis_handles[IDX_DIS_SVC]);
                }
            }
            break;

        case ESP_GATTS_CONNECT_EVT:
            if (gatts_if != s_nus_gatts_if) {
                break;
            }
            if (!bt_dual_mode_claim_connection(VCI_WIRELESS_BLE)) {
                (void)esp_ble_gatts_close(gatts_if, param->connect.conn_id);
                break;
            }
            s_conn_id           = param->connect.conn_id;
            s_conn_encrypted    = false;
            s_tx_notify_enabled = false;
            s_is_idle           = false;
            s_att_mtu           = VCI_BLE_DEFAULT_MTU;
            s_dle_max_tx_octets = VCI_BLE_DEFAULT_DLE_OCTETS;
            s_dle_max_rx_octets = VCI_BLE_DEFAULT_DLE_OCTETS;
            memcpy(s_peer_bda, param->connect.remote_bda, sizeof(esp_bd_addr_t));

            (void)esp_ble_gap_set_pkt_data_len(s_peer_bda, VCI_BLE_DLE_MAX_TX_OCTETS);
            led_status_set_mode(VCI_LED_CONNECTED_IDLE);

            if (s_conn_init_timer != NULL) {
                (void)esp_timer_stop(s_conn_init_timer);
                (void)esp_timer_start_once(s_conn_init_timer, VCI_BLE_CONN_INIT_DELAY_US);
            }
            break;

        case ESP_GATTS_DISCONNECT_EVT:
            if (gatts_if != s_nus_gatts_if) {
                break;
            }
            s_conn_id           = VCI_BLE_CONN_ID_NONE;
            s_conn_encrypted    = false;
            s_tx_notify_enabled = false;
            s_is_idle           = false;

            if (s_conn_init_timer != NULL && esp_timer_is_active(s_conn_init_timer)) {
                (void)esp_timer_stop(s_conn_init_timer);
            }
            if (s_inactivity_timer != NULL && esp_timer_is_active(s_inactivity_timer)) {
                (void)esp_timer_stop(s_inactivity_timer);
            }
            led_status_set_mode(VCI_LED_DISCONNECTED);
            if (s_disconnect_cb != NULL) {
                s_disconnect_cb();
            }
            bt_dual_mode_release_connection(VCI_WIRELESS_BLE);
            break;

        case ESP_GATTS_MTU_EVT:
            if (gatts_if == s_nus_gatts_if) {
                s_att_mtu = param->mtu.mtu;
            }
            break;

        case ESP_GATTS_WRITE_EVT:
            if (gatts_if != s_nus_gatts_if) {
                break;
            }
            if (param->write.handle == s_nus_handles[IDX_NUS_TX_CCCD] && param->write.len == 2U) {
                uint16_t cccd = (uint16_t)param->write.value[0] | ((uint16_t)param->write.value[1] << 8);
                s_tx_notify_enabled = ((cccd & 0x0001U) != 0U);
            } else if (param->write.handle == s_nus_handles[IDX_NUS_RX_VAL] && param->write.len > 0U) {
                s_conn_encrypted = true;
                ble_nus_notify_activity();
                led_status_pulse_activity();
                if (s_rx_cb != NULL) {
                    s_rx_cb(param->write.value, param->write.len);
                }
            }
            break;

        default:
            break;
    }
}

esp_err_t ble_nus_init(ble_nus_rx_cb_t rx_cb)
{
    s_rx_cb = rx_cb;

    bt_dual_mode_register_ble_ctrl(ble_nus_set_radio_discoverable);

    /* Populate DIS Serial from shared NVM serial */
    strncpy(s_dis_serial_buf, bt_dual_mode_get_serial(), sizeof(s_dis_serial_buf) - 1U);
    s_dis_gatt_db[IDX_DIS_SERIAL_VAL].att_desc.length = (uint16_t)strlen(s_dis_serial_buf);

    /* Configure deterministic BLE Static Random Address (top 2 bits = 11) so Dual-Mode hosts
     * (e.g. Linux BlueZ) keep BR/EDR SPP and BLE GATT device objects cleanly separated. */
    esp_bd_addr_t ble_rand_addr = {0};
    (void)esp_efuse_mac_get_default(ble_rand_addr);
    ble_rand_addr[0] |= 0xC0U;
    ble_rand_addr[5] ^= 0x01U;
    (void)esp_ble_gap_set_rand_addr(ble_rand_addr);

    /* Power Class 2: +3 dBm <= +4 dBm max */
    (void)esp_ble_tx_power_set(ESP_BLE_PWR_TYPE_DEFAULT, ESP_PWR_LVL_P3);
    (void)esp_ble_tx_power_set(ESP_BLE_PWR_TYPE_ADV, ESP_PWR_LVL_P3);

    esp_err_t ret = esp_ble_gap_register_callback(ble_gap_event_handler);
    if (ret != ESP_OK) {
        return ret;
    }

    ret = esp_ble_gatts_register_callback(ble_gatts_event_handler);
    if (ret != ESP_OK) {
        return ret;
    }

    /* LE Security Mode 1, Level 2: Just Works + Secure Connections + Bonding */
    esp_ble_auth_req_t auth_req = ESP_LE_AUTH_REQ_SC_BOND;
    esp_ble_io_cap_t iocap      = ESP_IO_CAP_NONE;
    uint8_t key_size            = 16U;
    uint8_t init_key            = ESP_BLE_ENC_KEY_MASK | ESP_BLE_ID_KEY_MASK;
    uint8_t rsp_key             = ESP_BLE_ENC_KEY_MASK | ESP_BLE_ID_KEY_MASK;
    (void)esp_ble_gap_set_security_param(ESP_BLE_SM_AUTHEN_REQ_MODE, &auth_req, sizeof(auth_req));
    (void)esp_ble_gap_set_security_param(ESP_BLE_SM_IOCAP_MODE, &iocap, sizeof(iocap));
    (void)esp_ble_gap_set_security_param(ESP_BLE_SM_MAX_KEY_SIZE, &key_size, sizeof(key_size));
    (void)esp_ble_gap_set_security_param(ESP_BLE_SM_SET_INIT_KEY, &init_key, sizeof(init_key));
    (void)esp_ble_gap_set_security_param(ESP_BLE_SM_SET_RSP_KEY, &rsp_key, sizeof(rsp_key));

    (void)esp_ble_gatt_set_local_mtu(VCI_BLE_ATT_PREFERRED_MTU);

    esp_timer_create_args_t init_timer_args = {
        .callback              = on_conn_init_timer,
        .arg                   = NULL,
        .dispatch_method       = ESP_TIMER_TASK,
        .name                  = "vci_ble_init",
        .skip_unhandled_events = true,
    };
    (void)esp_timer_create(&init_timer_args, &s_conn_init_timer);

    esp_timer_create_args_t idle_timer_args = {
        .callback              = on_inactivity_timer,
        .arg                   = NULL,
        .dispatch_method       = ESP_TIMER_TASK,
        .name                  = "vci_ble_idle",
        .skip_unhandled_events = true,
    };
    (void)esp_timer_create(&idle_timer_args, &s_inactivity_timer);

    ret = esp_ble_gatts_app_register(VCI_GATTS_APP_ID_NUS);
    if (ret != ESP_OK) {
        return ret;
    }
    return esp_ble_gatts_app_register(VCI_GATTS_APP_ID_DIS);
}

void ble_nus_set_disconnect_cb(ble_nus_disconnect_cb_t disconnect_cb)
{
    s_disconnect_cb = disconnect_cb;
}

bool ble_nus_is_connected(void)
{
    return (s_conn_id != VCI_BLE_CONN_ID_NONE);
}

bool ble_nus_is_encrypted(void)
{
    return (s_conn_id != VCI_BLE_CONN_ID_NONE) && s_conn_encrypted;
}

esp_err_t ble_nus_send(const uint8_t *data, size_t len)
{
    if (data == NULL || len == 0U) {
        return ESP_ERR_INVALID_ARG;
    }
    if (s_conn_id == VCI_BLE_CONN_ID_NONE || !s_tx_notify_enabled || s_nus_gatts_if == ESP_GATT_IF_NONE) {
        return ESP_ERR_INVALID_STATE;
    }

    size_t max_chunk = (s_att_mtu > 3U) ? (size_t)(s_att_mtu - 3U) : 20U;
    size_t offset = 0U;
    while (offset < len) {
        size_t chunk = len - offset;
        if (chunk > max_chunk) {
            chunk = max_chunk;
        }
        esp_err_t rc = esp_ble_gatts_send_indicate(
            s_nus_gatts_if,
            s_conn_id,
            s_nus_handles[IDX_NUS_TX_VAL],
            (uint16_t)chunk,
            (uint8_t *)(data + offset),
            false
        );
        if (rc != ESP_OK) {
            ESP_LOGW(TAG, "esp_ble_gatts_send_indicate failed: %d", rc);
            return rc;
        }
        offset += chunk;
    }
    return ESP_OK;
}

void ble_nus_notify_activity(void)
{
    if (s_conn_id == VCI_BLE_CONN_ID_NONE) {
        return;
    }
    if (s_is_idle) {
        s_is_idle = false;
        s_active_wake_count++;
        ble_nus_update_conn_params(VCI_BLE_CONN_LATENCY_ACTIVE);
    }
    if (s_inactivity_timer != NULL) {
        if (esp_timer_is_active(s_inactivity_timer)) {
            (void)esp_timer_restart(s_inactivity_timer, VCI_BLE_INACTIVITY_TIMEOUT_US);
        } else {
            (void)esp_timer_start_once(s_inactivity_timer, VCI_BLE_INACTIVITY_TIMEOUT_US);
        }
    }
}

esp_err_t ble_nus_get_link_status(ble_link_status_t *out_status)
{
    if (out_status == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (s_conn_id == VCI_BLE_CONN_ID_NONE) {
        return ESP_ERR_INVALID_STATE;
    }

    int bond_cnt = esp_ble_get_bond_device_num();
    out_status->conn_itvl           = s_conn_itvl;
    out_status->conn_latency        = s_conn_latency;
    out_status->supervision_timeout = s_supervision_to;
    out_status->mtu                 = s_att_mtu;
    out_status->max_tx_octets       = s_dle_max_tx_octets;
    out_status->max_rx_octets       = s_dle_max_rx_octets;
    out_status->tx_phy              = 1U;
    out_status->rx_phy              = 1U;
    out_status->is_idle             = s_is_idle;
    out_status->idle_entry_count    = s_idle_entry_count;
    out_status->active_wake_count   = s_active_wake_count;
    out_status->max_bonds           = VCI_BT_MAX_BONDS;
    out_status->bond_count          = (bond_cnt > 0) ? (uint16_t)bond_cnt : 0U;
    out_status->pairing_window_open = bt_dual_mode_is_pairing_window_open();
    return ESP_OK;
}
