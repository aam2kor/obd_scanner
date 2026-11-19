/**
 * @file bt_dual_mode.c
 * @brief Shared Dual-Mode Bluetooth (BR/EDR + BLE) Arbitrator, NVM Serial, 120s Pairing Window & 4-Bond LRU.
 */

#include "bt_dual_mode.h"
#include "vci_config.h"
#include "esp_bt.h"
#include "esp_bt_main.h"
#include "esp_gap_bt_api.h"
#include "esp_mac.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "nvs_flash.h"
#include "nvs.h"
#include <stdio.h>
#include <string.h>

static const char *TAG = "bt_dual_mode";

#define NVS_NS_VCI_CFG          "vci_cfg"
#define NVS_KEY_SERIAL          "serial_num"
#define NVS_NS_BT_LRU           "vci_bt_lru"
#define NVS_KEY_LRU_TABLE       "bredr_lru"

typedef struct {
    bool     valid;
    uint8_t  bda[ESP_BD_ADDR_LEN];
    uint32_t last_used_seq;
} bredr_lru_entry_t;

typedef struct {
    uint32_t          next_seq;
    bredr_lru_entry_t entries[VCI_BT_MAX_BONDS];
} bredr_lru_store_t;

static bool                         s_initialized          = false;
static char                         s_serial_str[16]       = {0};
static char                         s_device_name[32]      = {0};
static volatile vci_wireless_transport_t s_active_transport = VCI_WIRELESS_NONE;
static bt_dual_mode_radio_ctrl_cb_t s_bredr_ctrl_cb        = NULL;
static bt_dual_mode_radio_ctrl_cb_t s_ble_ctrl_cb          = NULL;
static esp_timer_handle_t           s_pairing_window_timer = NULL;
static volatile bool                s_pairing_window_open  = true;
static int64_t                      s_boot_time_us         = 0;
static bredr_lru_store_t            s_lru_store;

static void on_pairing_window_expired(void *arg)
{
    (void)arg;
    s_pairing_window_open = false;
    ESP_LOGW(TAG, "120-second post-boot pairing window EXPIRED. Unbonded pairing will be rejected.");
}

static esp_err_t load_or_create_serial(void)
{
    nvs_handle_t hdl;
    esp_err_t err = nvs_open(NVS_NS_VCI_CFG, NVS_READWRITE, &hdl);
    if (err != ESP_OK) {
        return err;
    }

    size_t len = sizeof(s_serial_str);
    err = nvs_get_str(hdl, NVS_KEY_SERIAL, s_serial_str, &len);
    if (err == ESP_OK && strlen(s_serial_str) == 8U) {
        nvs_close(hdl);
        return ESP_OK;
    }

    uint8_t mac[6] = {0};
    (void)esp_efuse_mac_get_default(mac);
    snprintf(s_serial_str, sizeof(s_serial_str), "%02X%02X%02X%02X", mac[2], mac[3], mac[4], mac[5]);

    if (nvs_set_str(hdl, NVS_KEY_SERIAL, s_serial_str) == ESP_OK) {
        (void)nvs_commit(hdl);
    }
    nvs_close(hdl);
    return ESP_OK;
}

static void lru_load_from_nvs(void)
{
    memset(&s_lru_store, 0, sizeof(s_lru_store));
    s_lru_store.next_seq = 1U;

    nvs_handle_t hdl;
    if (nvs_open(NVS_NS_BT_LRU, NVS_READONLY, &hdl) != ESP_OK) {
        return;
    }
    size_t blob_len = sizeof(s_lru_store);
    (void)nvs_get_blob(hdl, NVS_KEY_LRU_TABLE, &s_lru_store, &blob_len);
    nvs_close(hdl);
}

static void lru_save_to_nvs(void)
{
    nvs_handle_t hdl;
    if (nvs_open(NVS_NS_BT_LRU, NVS_READWRITE, &hdl) != ESP_OK) {
        return;
    }
    if (nvs_set_blob(hdl, NVS_KEY_LRU_TABLE, &s_lru_store, sizeof(s_lru_store)) == ESP_OK) {
        (void)nvs_commit(hdl);
    }
    nvs_close(hdl);
}

static int lru_find_bda(const esp_bd_addr_t bda)
{
    for (uint8_t i = 0U; i < VCI_BT_MAX_BONDS; i++) {
        if (s_lru_store.entries[i].valid &&
            memcmp(s_lru_store.entries[i].bda, bda, ESP_BD_ADDR_LEN) == 0) {
            return (int)i;
        }
    }
    return -1;
}

esp_err_t bt_dual_mode_init(void)
{
    if (s_initialized) {
        return ESP_OK;
    }

    (void)load_or_create_serial();
    snprintf(s_device_name, sizeof(s_device_name), "%s-%s", VCI_BT_DEVICE_NAME_PREFIX, s_serial_str);
    lru_load_from_nvs();

    esp_bt_controller_config_t bt_cfg = BT_CONTROLLER_INIT_CONFIG_DEFAULT();
    esp_err_t ret = esp_bt_controller_init(&bt_cfg);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "esp_bt_controller_init failed: %d", ret);
        return ret;
    }

    ret = esp_bt_controller_enable(ESP_BT_MODE_BTDM);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "esp_bt_controller_enable(BTDM) failed: %d", ret);
        return ret;
    }

    esp_bluedroid_config_t bluedroid_cfg = BT_BLUEDROID_INIT_CONFIG_DEFAULT();
    ret = esp_bluedroid_init_with_cfg(&bluedroid_cfg);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "esp_bluedroid_init_with_cfg failed: %d", ret);
        return ret;
    }

    ret = esp_bluedroid_enable();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "esp_bluedroid_enable failed: %d", ret);
        return ret;
    }

    s_boot_time_us = esp_timer_get_time();
    s_pairing_window_open = true;

    esp_timer_create_args_t pair_timer_args = {
        .callback = on_pairing_window_expired,
        .arg = NULL,
        .dispatch_method = ESP_TIMER_TASK,
        .name = "vci_bt_pair_win",
        .skip_unhandled_events = true,
    };
    (void)esp_timer_create(&pair_timer_args, &s_pairing_window_timer);
    if (s_pairing_window_timer != NULL) {
        (void)esp_timer_start_once(s_pairing_window_timer, VCI_BT_PAIRING_WINDOW_US);
    }

    s_initialized = true;
    return ESP_OK;
}

void bt_dual_mode_register_bredr_ctrl(bt_dual_mode_radio_ctrl_cb_t ctrl_cb)
{
    s_bredr_ctrl_cb = ctrl_cb;
}

void bt_dual_mode_register_ble_ctrl(bt_dual_mode_radio_ctrl_cb_t ctrl_cb)
{
    s_ble_ctrl_cb = ctrl_cb;
}

const char *bt_dual_mode_get_serial(void)
{
    return s_serial_str;
}

const char *bt_dual_mode_get_device_name(void)
{
    return s_device_name;
}

vci_wireless_transport_t bt_dual_mode_get_active_transport(void)
{
    return s_active_transport;
}

bool bt_dual_mode_claim_connection(vci_wireless_transport_t transport)
{
    if (transport == VCI_WIRELESS_NONE) {
        return false;
    }
    if (s_active_transport != VCI_WIRELESS_NONE && s_active_transport != transport) {
        return false;
    }

    s_active_transport = transport;

    /* SYS-020: Immediately disable Inquiry Scan, Page Scan, and BLE Advertising */
    if (s_bredr_ctrl_cb != NULL) {
        s_bredr_ctrl_cb(false);
    }
    if (s_ble_ctrl_cb != NULL) {
        s_ble_ctrl_cb(false);
    }
    return true;
}

void bt_dual_mode_release_connection(vci_wireless_transport_t transport)
{
    if (s_active_transport != transport) {
        return;
    }
    s_active_transport = VCI_WIRELESS_NONE;

    /* SYS-020: Immediately return both radios to Discoverable/Connectable (< 2.0 s) */
    if (s_bredr_ctrl_cb != NULL) {
        s_bredr_ctrl_cb(true);
    }
    if (s_ble_ctrl_cb != NULL) {
        s_ble_ctrl_cb(true);
    }
}

bool bt_dual_mode_is_pairing_window_open(void)
{
    if (!s_pairing_window_open) {
        return false;
    }
    if ((esp_timer_get_time() - s_boot_time_us) > (int64_t)VCI_BT_PAIRING_WINDOW_US) {
        s_pairing_window_open = false;
        return false;
    }
    return true;
}

bool bt_dual_mode_is_bredr_bonded(const esp_bd_addr_t bda)
{
    if (bda == NULL) {
        return false;
    }
    return (lru_find_bda(bda) >= 0);
}

void bt_dual_mode_record_bredr_bond(const esp_bd_addr_t bda)
{
    if (bda == NULL) {
        return;
    }

    int idx = lru_find_bda(bda);
    if (idx >= 0) {
        s_lru_store.entries[idx].last_used_seq = s_lru_store.next_seq++;
        lru_save_to_nvs();
        return;
    }

    /* Find free slot or evict Least Recently Used (lowest last_used_seq) */
    int target_idx = -1;
    uint32_t oldest_seq = UINT32_MAX;
    int oldest_idx = 0;

    for (uint8_t i = 0U; i < VCI_BT_MAX_BONDS; i++) {
        if (!s_lru_store.entries[i].valid) {
            target_idx = (int)i;
            break;
        }
        if (s_lru_store.entries[i].last_used_seq < oldest_seq) {
            oldest_seq = s_lru_store.entries[i].last_used_seq;
            oldest_idx = (int)i;
        }
    }

    if (target_idx < 0) {
        target_idx = oldest_idx;
        esp_bd_addr_t evict_bda;
        memcpy(evict_bda, s_lru_store.entries[target_idx].bda, ESP_BD_ADDR_LEN);
        (void)esp_bt_gap_remove_bond_device(evict_bda);
        ESP_LOGI(TAG, "Evicted LRU BR/EDR bond slot %d", target_idx);
    }

    s_lru_store.entries[target_idx].valid = true;
    memcpy(s_lru_store.entries[target_idx].bda, bda, ESP_BD_ADDR_LEN);
    s_lru_store.entries[target_idx].last_used_seq = s_lru_store.next_seq++;
    lru_save_to_nvs();
}

void bt_dual_mode_touch_bredr_bond(const esp_bd_addr_t bda)
{
    if (bda == NULL) {
        return;
    }
    int idx = lru_find_bda(bda);
    if (idx >= 0) {
        s_lru_store.entries[idx].last_used_seq = s_lru_store.next_seq++;
        lru_save_to_nvs();
    }
}

uint8_t bt_dual_mode_get_bredr_bond_count(void)
{
    uint8_t count = 0U;
    for (uint8_t i = 0U; i < VCI_BT_MAX_BONDS; i++) {
        if (s_lru_store.entries[i].valid) {
            count++;
        }
    }
    return count;
}
