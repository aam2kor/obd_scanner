/**
 * @file ota_manager.c
 * @brief Wireless Bluetooth OTA Firmware Update Manager (Core 0, Dual-Slot A/B).
 *
 * Implements FR-002..FR-010 and NFR-001..NFR-005 using ESP-IDF app_update
 * (OTA_WITH_SEQUENTIAL_WRITES), hardware-accelerated PSA Crypto SHA-256 (psa/crypto.h),
 * static memory only (zero dynamic heap in OTA hot paths), and autonomous
 * boot rollback confirmation.
 */

#include "ota_manager.h"
#include "vci_config.h"
#include "led_status.h"
#include "bt_spp.h"
#include "ble_nus.h"
#include "esp_ota_ops.h"
#include "esp_partition.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "psa/crypto.h"
#include <string.h>

/* Wire payload sizes for OTA commands and ACKs */
#define OTA_BEGIN_REQ_SIZE_FIELD_LEN    4U
#define OTA_BEGIN_REQ_LEN               (OTA_BEGIN_REQ_SIZE_FIELD_LEN + VCI_OTA_SHA256_LEN) /* 36 B */
#define OTA_BEGIN_ACK_LEN               6U  /* [max_chunk_size(2B LE) | slot_size(4B LE)] */
#define OTA_DATA_HDR_LEN                4U  /* [offset(4B LE)] */
#define OTA_DATA_ACK_LEN                4U  /* [next_offset(4B LE)] */

/* Static OTA Session Context (Core 0 host_io_task owned; zero heap allocation) */
static volatile vci_ota_state_t s_ota_state      = VCI_OTA_STATE_IDLE;
static volatile bool            s_abort_pending  = false;
static esp_ota_handle_t         s_ota_handle     = 0U;
static const esp_partition_t   *s_update_part    = NULL;
static uint32_t                 s_total_size     = 0UL;
static uint32_t                 s_bytes_written  = 0UL;
static uint16_t                 s_max_chunk_size = 0U;
static uint8_t                  s_expected_sha256[VCI_OTA_SHA256_LEN];
static psa_hash_operation_t     s_sha_op         = PSA_HASH_OPERATION_INIT;
static bool                     s_sha_active     = false;

static esp_timer_handle_t       s_inactivity_timer = NULL;
static esp_timer_handle_t       s_reboot_timer     = NULL;

static void ota_write_u16_le(uint8_t *dst, uint16_t val)
{
    dst[0] = (uint8_t)(val & 0xFFU);
    dst[1] = (uint8_t)((val >> 8) & 0xFFU);
}

static void ota_write_u32_le(uint8_t *dst, uint32_t val)
{
    dst[0] = (uint8_t)(val & 0xFFU);
    dst[1] = (uint8_t)((val >> 8) & 0xFFU);
    dst[2] = (uint8_t)((val >> 16) & 0xFFU);
    dst[3] = (uint8_t)((val >> 24) & 0xFFU);
}

static uint32_t ota_read_u32_le(const uint8_t *src)
{
    return (uint32_t)src[0]
         | ((uint32_t)src[1] << 8)
         | ((uint32_t)src[2] << 16)
         | ((uint32_t)src[3] << 24);
}

static bool ota_constant_time_equal(const uint8_t *a, const uint8_t *b, size_t len)
{
    uint8_t diff = 0U;
    for (size_t i = 0U; i < len; i++) {
        diff |= (uint8_t)(a[i] ^ b[i]);
    }
    return (diff == 0U);
}

static bool ota_is_encrypted_wireless(bool from_wireless)
{
    if (!from_wireless) {
        return false;
    }
    return (bt_spp_is_encrypted() || ble_nus_is_encrypted());
}

static void ota_notify_wireless_activity(void)
{
    if (bt_spp_is_connected()) {
        bt_spp_notify_activity();
    }
    if (ble_nus_is_connected()) {
        ble_nus_notify_activity();
    }
}

static void ota_restore_led_mode(void)
{
    if (bt_spp_is_connected() || ble_nus_is_connected()) {
        led_status_set_mode(VCI_LED_CONNECTED_IDLE);
    } else {
        led_status_set_mode(VCI_LED_DISCONNECTED);
    }
}

static void ota_disarm_inactivity_timer(void)
{
    if (s_inactivity_timer != NULL) {
        (void)esp_timer_stop(s_inactivity_timer);
    }
}

static void ota_arm_inactivity_timer(void)
{
    if (s_inactivity_timer != NULL) {
        (void)esp_timer_stop(s_inactivity_timer);
        (void)esp_timer_start_once(s_inactivity_timer, VCI_OTA_INACTIVITY_TIMEOUT_US);
    }
}

static void ota_emit_ack(
    dpdu_send_pkt_fn_t send_fn,
    uint8_t cll_id,
    uint8_t cop_id,
    uint8_t status,
    const uint8_t *payload,
    uint16_t payload_len
)
{
    if (send_fn != NULL) {
        send_fn(PDU_EVT_CMD_ACK, cll_id, cop_id, status, payload, payload_len);
    }
}

static void ota_cleanup_session(void)
{
    ota_disarm_inactivity_timer();

    if (s_ota_handle != 0U) {
        (void)esp_ota_abort(s_ota_handle);
        s_ota_handle = 0U;
    }

    if (s_sha_active) {
        (void)psa_hash_abort(&s_sha_op);
        s_sha_active = false;
    }

    s_update_part    = NULL;
    s_total_size     = 0UL;
    s_bytes_written  = 0UL;
    s_max_chunk_size = 0U;
    memset(s_expected_sha256, 0, sizeof(s_expected_sha256));
    s_abort_pending  = false;
    s_ota_state      = VCI_OTA_STATE_IDLE;

    ota_restore_led_mode();
}

static void ota_inactivity_timer_cb(void *arg)
{
    (void)arg;
    ota_manager_request_abort();
}

static void ota_reboot_timer_cb(void *arg)
{
    (void)arg;
    esp_restart();
}

static const uint8_t *ota_get_cmd_payload(const dpdu_frame_t *cmd)
{
    if (cmd->length > DPDU_CMD_INLINE_MAX) {
        return cmd->ext_payload; /* NULL if caller failed to provide external buffer */
    }
    return cmd->payload;
}

static void ota_handle_begin(
    const dpdu_vci_state_t *state,
    const dpdu_frame_t *cmd,
    dpdu_send_pkt_fn_t send_fn
)
{
    if (cmd->length != OTA_BEGIN_REQ_LEN) {
        ota_emit_ack(send_fn, cmd->cll_id, cmd->cop_id, PDU_STATUS_INVALID_ARG, NULL, 0U);
        return;
    }

    if (s_ota_state != VCI_OTA_STATE_IDLE) {
        ota_emit_ack(send_fn, cmd->cll_id, cmd->cop_id, PDU_ERR_OTA_IN_PROGRESS, NULL, 0U);
        return;
    }

    if (state->online_cll_count > 0U) {
        ota_emit_ack(send_fn, cmd->cll_id, cmd->cop_id, PDU_ERR_OTA_ACTIVE_CLL, NULL, 0U);
        return;
    }

    const esp_partition_t *update_part = esp_ota_get_next_update_partition(NULL);
    if (update_part == NULL) {
        ota_emit_ack(send_fn, cmd->cll_id, cmd->cop_id, PDU_ERR_OTA_FLASH_ERR, NULL, 0U);
        return;
    }

    const uint8_t *pld = ota_get_cmd_payload(cmd);
    if (pld == NULL) {
        ota_emit_ack(send_fn, cmd->cll_id, cmd->cop_id, PDU_STATUS_INVALID_ARG, NULL, 0U);
        return;
    }
    uint32_t image_size = ota_read_u32_le(&pld[0]);
    if (image_size == 0UL || image_size > update_part->size) {
        ota_emit_ack(send_fn, cmd->cll_id, cmd->cop_id, PDU_ERR_OTA_SIZE_INVALID, NULL, 0U);
        return;
    }

    esp_ota_handle_t handle = 0U;
    esp_err_t rc = esp_ota_begin(update_part, OTA_WITH_SEQUENTIAL_WRITES, &handle);
    if (rc != ESP_OK) {
        ota_emit_ack(send_fn, cmd->cll_id, cmd->cop_id, PDU_ERR_OTA_FLASH_ERR, NULL, 0U);
        return;
    }

    s_sha_op = psa_hash_operation_init();
    if (psa_hash_setup(&s_sha_op, PSA_ALG_SHA_256) != PSA_SUCCESS) {
        (void)psa_hash_abort(&s_sha_op);
        (void)esp_ota_abort(handle);
        ota_emit_ack(send_fn, cmd->cll_id, cmd->cop_id, PDU_ERR_OTA_FLASH_ERR, NULL, 0U);
        return;
    }

    uint16_t max_chunk = bt_spp_is_connected()
                       ? (uint16_t)VCI_OTA_MAX_CHUNK_BTC
                       : (uint16_t)VCI_OTA_MAX_CHUNK_BLE;

    s_ota_handle     = handle;
    s_update_part    = update_part;
    s_total_size     = image_size;
    s_bytes_written  = 0UL;
    s_max_chunk_size = max_chunk;
    memcpy(s_expected_sha256, &pld[OTA_BEGIN_REQ_SIZE_FIELD_LEN], VCI_OTA_SHA256_LEN);
    s_sha_active     = true;
    s_abort_pending  = false;
    s_ota_state      = VCI_OTA_STATE_RECEIVING;

    led_status_set_mode(VCI_LED_OTA_UPDATE);
    ota_notify_wireless_activity();
    ota_arm_inactivity_timer();

    uint8_t rsp[OTA_BEGIN_ACK_LEN];
    ota_write_u16_le(&rsp[0], s_max_chunk_size);
    ota_write_u32_le(&rsp[2], update_part->size);
    ota_emit_ack(send_fn, 0U, cmd->cop_id, PDU_STATUS_NOERROR, rsp, sizeof(rsp));
}

static void ota_handle_data(
    const dpdu_frame_t *cmd,
    dpdu_send_pkt_fn_t send_fn
)
{
    if (s_ota_state != VCI_OTA_STATE_RECEIVING) {
        ota_emit_ack(send_fn, cmd->cll_id, cmd->cop_id, PDU_ERR_OTA_SEQ_MISMATCH, NULL, 0U);
        return;
    }

    if (cmd->length <= OTA_DATA_HDR_LEN) {
        ota_emit_ack(send_fn, cmd->cll_id, cmd->cop_id, PDU_STATUS_INVALID_ARG, NULL, 0U);
        return;
    }

    const uint8_t *pld = ota_get_cmd_payload(cmd);
    if (pld == NULL) {
        ota_emit_ack(send_fn, cmd->cll_id, cmd->cop_id, PDU_STATUS_INVALID_ARG, NULL, 0U);
        return;
    }
    uint32_t offset    = ota_read_u32_le(&pld[0]);
    uint16_t chunk_len = (uint16_t)(cmd->length - OTA_DATA_HDR_LEN);

    if (chunk_len > s_max_chunk_size) {
        ota_emit_ack(send_fn, cmd->cll_id, cmd->cop_id, PDU_ERR_OTA_SIZE_INVALID, NULL, 0U);
        return;
    }

    if (offset != s_bytes_written) {
        ota_emit_ack(send_fn, cmd->cll_id, cmd->cop_id, PDU_ERR_OTA_SEQ_MISMATCH, NULL, 0U);
        return;
    }

    if (((uint64_t)offset + (uint64_t)chunk_len) > (uint64_t)s_total_size) {
        ota_emit_ack(send_fn, cmd->cll_id, cmd->cop_id, PDU_ERR_OTA_SIZE_INVALID, NULL, 0U);
        return;
    }

    ota_notify_wireless_activity();
    ota_arm_inactivity_timer();

    const uint8_t *chunk_data = &pld[OTA_DATA_HDR_LEN];
    esp_err_t rc = esp_ota_write(s_ota_handle, chunk_data, chunk_len);
    if (rc != ESP_OK) {
        ota_cleanup_session();
        ota_emit_ack(send_fn, cmd->cll_id, cmd->cop_id, PDU_ERR_OTA_FLASH_ERR, NULL, 0U);
        return;
    }

    if (psa_hash_update(&s_sha_op, chunk_data, chunk_len) != PSA_SUCCESS) {
        ota_cleanup_session();
        ota_emit_ack(send_fn, cmd->cll_id, cmd->cop_id, PDU_ERR_OTA_FLASH_ERR, NULL, 0U);
        return;
    }

    s_bytes_written += chunk_len;

    uint8_t rsp[OTA_DATA_ACK_LEN];
    ota_write_u32_le(&rsp[0], s_bytes_written);
    ota_emit_ack(send_fn, 0U, cmd->cop_id, PDU_STATUS_NOERROR, rsp, sizeof(rsp));
}

static void ota_handle_commit(
    const dpdu_frame_t *cmd,
    dpdu_send_pkt_fn_t send_fn
)
{
    if (s_ota_state != VCI_OTA_STATE_RECEIVING) {
        ota_emit_ack(send_fn, cmd->cll_id, cmd->cop_id, PDU_ERR_OTA_SEQ_MISMATCH, NULL, 0U);
        return;
    }

    ota_disarm_inactivity_timer();

    if (s_bytes_written != s_total_size) {
        ota_cleanup_session();
        ota_emit_ack(send_fn, cmd->cll_id, cmd->cop_id, PDU_ERR_OTA_VERIFY_FAILED, NULL, 0U);
        return;
    }

    uint8_t computed_sha[VCI_OTA_SHA256_LEN];
    size_t hash_len = 0U;
    psa_status_t sha_rc = psa_hash_finish(&s_sha_op, computed_sha, sizeof(computed_sha), &hash_len);
    s_sha_active = false;

    if (sha_rc != PSA_SUCCESS
        || hash_len != VCI_OTA_SHA256_LEN
        || !ota_constant_time_equal(computed_sha, s_expected_sha256, VCI_OTA_SHA256_LEN)) {
        ota_cleanup_session();
        ota_emit_ack(send_fn, cmd->cll_id, cmd->cop_id, PDU_ERR_OTA_VERIFY_FAILED, NULL, 0U);
        return;
    }

    /* esp_ota_end() validates ESP32 image header, segments, chip ID, checksum, and frees handle */
    esp_ota_handle_t handle = s_ota_handle;
    s_ota_handle = 0U;
    esp_err_t end_rc = esp_ota_end(handle);
    if (end_rc != ESP_OK) {
        uint8_t err_status = (end_rc == ESP_ERR_OTA_VALIDATE_FAILED)
                           ? (uint8_t)PDU_ERR_OTA_VERIFY_FAILED
                           : (uint8_t)PDU_ERR_OTA_FLASH_ERR;
        ota_cleanup_session();
        ota_emit_ack(send_fn, cmd->cll_id, cmd->cop_id, err_status, NULL, 0U);
        return;
    }

    esp_err_t boot_rc = esp_ota_set_boot_partition(s_update_part);
    if (boot_rc != ESP_OK) {
        ota_cleanup_session();
        ota_emit_ack(send_fn, cmd->cll_id, cmd->cop_id, PDU_ERR_OTA_FLASH_ERR, NULL, 0U);
        return;
    }

    s_ota_state = VCI_OTA_STATE_REBOOTING;
    ota_emit_ack(send_fn, 0U, cmd->cop_id, PDU_STATUS_NOERROR, NULL, 0U);

    /* Defer reboot by 500 ms so the final 0x80 ACK flushes cleanly over RFCOMM / GATT */
    if (s_reboot_timer != NULL) {
        if (esp_timer_start_once(s_reboot_timer, VCI_OTA_REBOOT_DELAY_US) != ESP_OK) {
            esp_restart();
        }
    } else {
        esp_restart();
    }
}

static void ota_handle_abort(
    const dpdu_frame_t *cmd,
    dpdu_send_pkt_fn_t send_fn
)
{
    if (s_ota_state == VCI_OTA_STATE_REBOOTING) {
        ota_emit_ack(send_fn, cmd->cll_id, cmd->cop_id, PDU_ERR_OTA_IN_PROGRESS, NULL, 0U);
        return;
    }

    if (s_ota_state == VCI_OTA_STATE_RECEIVING) {
        ota_cleanup_session();
    }

    ota_emit_ack(send_fn, 0U, cmd->cop_id, PDU_STATUS_NOERROR, NULL, 0U);
}

esp_err_t ota_manager_init(void)
{
    const esp_timer_create_args_t inactivity_args = {
        .callback        = ota_inactivity_timer_cb,
        .arg             = NULL,
        .dispatch_method = ESP_TIMER_TASK,
        .name            = "ota_inact",
    };

    esp_err_t rc = esp_timer_create(&inactivity_args, &s_inactivity_timer);
    if (rc != ESP_OK) {
        return rc;
    }

    const esp_timer_create_args_t reboot_args = {
        .callback        = ota_reboot_timer_cb,
        .arg             = NULL,
        .dispatch_method = ESP_TIMER_TASK,
        .name            = "ota_reboot",
    };

    rc = esp_timer_create(&reboot_args, &s_reboot_timer);
    if (rc != ESP_OK) {
        (void)esp_timer_delete(s_inactivity_timer);
        s_inactivity_timer = NULL;
        return rc;
    }

    return ESP_OK;
}

void ota_manager_confirm_boot_if_pending(void)
{
    const esp_partition_t *running = esp_ota_get_running_partition();
    if (running == NULL) {
        return;
    }

    esp_ota_img_states_t ota_state = ESP_OTA_IMG_UNDEFINED;
    if (esp_ota_get_state_partition(running, &ota_state) == ESP_OK) {
        if (ota_state == ESP_OTA_IMG_PENDING_VERIFY) {
            (void)esp_ota_mark_app_valid_cancel_rollback();
        }
    }
}

bool ota_manager_is_active(void)
{
    return (s_ota_state != VCI_OTA_STATE_IDLE);
}

void ota_manager_handle_cmd(
    const dpdu_vci_state_t *state,
    const dpdu_frame_t *cmd,
    dpdu_send_pkt_fn_t send_fn,
    bool from_wireless
)
{
    if (state == NULL || cmd == NULL) {
        return;
    }

    /* Execute any pending deferred abort before processing a new command */
    ota_manager_poll();

    if (cmd->cll_id != 0U) {
        ota_emit_ack(send_fn, cmd->cll_id, cmd->cop_id, PDU_STATUS_INVALID_ARG, NULL, 0U);
        return;
    }

    if (!ota_is_encrypted_wireless(from_wireless)) {
        ota_emit_ack(send_fn, cmd->cll_id, cmd->cop_id, PDU_ERR_OTA_NOT_ENCRYPTED, NULL, 0U);
        return;
    }

    switch (cmd->msg_type) {
        case PDU_CMD_OTA_BEGIN:
            ota_handle_begin(state, cmd, send_fn);
            break;

        case PDU_CMD_OTA_DATA:
            ota_handle_data(cmd, send_fn);
            break;

        case PDU_CMD_OTA_COMMIT:
            ota_handle_commit(cmd, send_fn);
            break;

        case PDU_CMD_OTA_ABORT:
            ota_handle_abort(cmd, send_fn);
            break;

        default:
            ota_emit_ack(send_fn, cmd->cll_id, cmd->cop_id, PDU_ERR_FCT_NOT_SUPPORTED, NULL, 0U);
            break;
    }
}

void ota_manager_request_abort(void)
{
    if (s_ota_state == VCI_OTA_STATE_RECEIVING) {
        s_abort_pending = true;
    }
}

void ota_manager_poll(void)
{
    if (s_abort_pending && s_ota_state == VCI_OTA_STATE_RECEIVING) {
        ota_cleanup_session();
    }
}
