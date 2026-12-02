/**
 * @file ota_manager.c
 * @brief Wireless Bluetooth FOTA Firmware Update Manager (Core 0, Dual-Slot A/B, ICD v1.1 0x70..0x73).
 *
 * Uses ESP-IDF app_update (OTA_WITH_SEQUENTIAL_WRITES), hardware-accelerated PSA Crypto SHA-256,
 * static memory only (zero dynamic heap in OTA hot paths), centralized dpdu_emit_cmd_ack(),
 * unified 1024B chunk cap, and an isolated Feature 6 ECDSA verification seam.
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

/* ICD v1.1 FOTA Wire Payload Sizes */
#define OTA_BEGIN_REQ_LEN               6U  /* [Image_Size(4B LE) | SVN(2B LE)] */
#define OTA_BEGIN_ACK_LEN               6U  /* [Max_Chunk_Size(2B LE) | Max_Slot_Size(4B LE)] */
#define OTA_DATA_HDR_LEN                4U  /* [Offset(4B LE)] */
#define OTA_DATA_ACK_LEN                4U  /* [Next_Expected_Offset(4B LE)] */
#define OTA_VERIFY_REQ_LEN              (VCI_OTA_ECDSA_SIG_LEN + VCI_OTA_SHA256_LEN) /* 96 B */

/* Static OTA Session Context (Core 0 host_io_task owned; zero heap allocation) */
static volatile vci_ota_state_t s_ota_state      = VCI_OTA_STATE_IDLE;
static volatile bool            s_abort_pending  = false;
static esp_ota_handle_t         s_ota_handle     = 0U;
static const esp_partition_t   *s_update_part    = NULL;
static uint32_t                 s_total_size     = 0UL;
static uint32_t                 s_bytes_written  = 0UL;
static uint16_t                 s_max_chunk_size = 0U;
static uint16_t                 s_pending_svn    = 0U; /* Stored for Feature 6 anti-rollback seam */
static psa_hash_operation_t     s_sha_op         = PSA_HASH_OPERATION_INIT;
static bool                     s_sha_active     = false;

static esp_timer_handle_t       s_inactivity_timer = NULL;
static esp_timer_handle_t       s_reboot_timer     = NULL;

static void ota_write_u16_le(uint8_t *dst, uint16_t val)
{
    dst[0] = (uint8_t)(val & 0xFFU);
    dst[1] = (uint8_t)((val >> 8) & 0xFFU);
}

static uint16_t ota_read_u16_le(const uint8_t *src)
{
    return (uint16_t)src[0] | ((uint16_t)src[1] << 8);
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

/**
 * @brief Isolated FOTA Verification Seam (ADR-005 / Feature 6 plug-in point).
 *        Validates constant-time SHA-256 today; ECDSA P-256 signature & SVN enforcement
 *        plug directly into this function in Feature 6 (fota-ecdsa-signing).
 */
static bool ota_verify_signature_and_hash(
    const uint8_t *sig_64b,
    const uint8_t *expected_sha_32b,
    const uint8_t *computed_sha_32b)
{
    (void)sig_64b;
    (void)s_pending_svn;
    if (expected_sha_32b == NULL || computed_sha_32b == NULL) {
        return false;
    }
    return ota_constant_time_equal(computed_sha_32b, expected_sha_32b, VCI_OTA_SHA256_LEN);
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
    s_pending_svn    = 0U;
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
        return cmd->ext_payload;
    }
    return cmd->payload;
}

static void ota_handle_begin(
    const dpdu_vci_state_t *state,
    const dpdu_frame_t *cmd,
    dpdu_send_pkt_fn_t send_fn)
{
    if (cmd->length != OTA_BEGIN_REQ_LEN) {
        dpdu_emit_cmd_ack(send_fn, PDU_CMD_FOTA_BEGIN, cmd->cll_id, cmd->cop_id,
                          PDU_ERR_INVALID_PARAMETERS, NULL, 0U);
        return;
    }

    if (s_ota_state != VCI_OTA_STATE_IDLE || state->online_cll_count > 0U) {
        dpdu_emit_cmd_ack(send_fn, PDU_CMD_FOTA_BEGIN, cmd->cll_id, cmd->cop_id,
                          PDU_ERR_CLL_CONNECTED, NULL, 0U);
        return;
    }

    const esp_partition_t *update_part = esp_ota_get_next_update_partition(NULL);
    if (update_part == NULL) {
        dpdu_emit_cmd_ack(send_fn, PDU_CMD_FOTA_BEGIN, cmd->cll_id, cmd->cop_id,
                          PDU_ERR_FOTA_FLASH, NULL, 0U);
        return;
    }

    const uint8_t *pld = ota_get_cmd_payload(cmd);
    if (pld == NULL) {
        dpdu_emit_cmd_ack(send_fn, PDU_CMD_FOTA_BEGIN, cmd->cll_id, cmd->cop_id,
                          PDU_ERR_INVALID_PARAMETERS, NULL, 0U);
        return;
    }

    uint32_t image_size = ota_read_u32_le(&pld[0]);
    uint16_t image_svn  = ota_read_u16_le(&pld[4]);
    if (image_size == 0UL || image_size > update_part->size) {
        dpdu_emit_cmd_ack(send_fn, PDU_CMD_FOTA_BEGIN, cmd->cll_id, cmd->cop_id,
                          PDU_ERR_FOTA_FLASH, NULL, 0U);
        return;
    }

    esp_ota_handle_t handle = 0U;
    esp_err_t rc = esp_ota_begin(update_part, OTA_WITH_SEQUENTIAL_WRITES, &handle);
    if (rc != ESP_OK) {
        dpdu_emit_cmd_ack(send_fn, PDU_CMD_FOTA_BEGIN, cmd->cll_id, cmd->cop_id,
                          PDU_ERR_FOTA_FLASH, NULL, 0U);
        return;
    }

    s_sha_op = psa_hash_operation_init();
    if (psa_hash_setup(&s_sha_op, PSA_ALG_SHA_256) != PSA_SUCCESS) {
        (void)psa_hash_abort(&s_sha_op);
        (void)esp_ota_abort(handle);
        dpdu_emit_cmd_ack(send_fn, PDU_CMD_FOTA_BEGIN, cmd->cll_id, cmd->cop_id,
                          PDU_ERR_FOTA_FLASH, NULL, 0U);
        return;
    }

    s_ota_handle     = handle;
    s_update_part    = update_part;
    s_total_size     = image_size;
    s_bytes_written  = 0UL;
    s_max_chunk_size = (uint16_t)VCI_OTA_MAX_CHUNK_SIZE;
    s_pending_svn    = image_svn;
    s_sha_active     = true;
    s_abort_pending  = false;
    s_ota_state      = VCI_OTA_STATE_RECEIVING;

    led_status_set_mode(VCI_LED_OTA_UPDATE);
    ota_notify_wireless_activity();
    ota_arm_inactivity_timer();

    uint8_t rsp[OTA_BEGIN_ACK_LEN];
    ota_write_u16_le(&rsp[0], s_max_chunk_size);
    ota_write_u32_le(&rsp[2], update_part->size);
    dpdu_emit_cmd_ack(send_fn, PDU_CMD_FOTA_BEGIN, 0U, cmd->cop_id,
                      PDU_STATUS_NOERROR, rsp, sizeof(rsp));
}

static void ota_handle_data(
    const dpdu_frame_t *cmd,
    dpdu_send_pkt_fn_t send_fn)
{
    if (s_ota_state != VCI_OTA_STATE_RECEIVING) {
        dpdu_emit_cmd_ack(send_fn, PDU_CMD_FOTA_DATA, cmd->cll_id, cmd->cop_id,
                          PDU_ERR_FOTA_OFFSET, NULL, 0U);
        return;
    }

    if (cmd->length <= OTA_DATA_HDR_LEN) {
        dpdu_emit_cmd_ack(send_fn, PDU_CMD_FOTA_DATA, cmd->cll_id, cmd->cop_id,
                          PDU_ERR_INVALID_PARAMETERS, NULL, 0U);
        return;
    }

    const uint8_t *pld = ota_get_cmd_payload(cmd);
    if (pld == NULL) {
        dpdu_emit_cmd_ack(send_fn, PDU_CMD_FOTA_DATA, cmd->cll_id, cmd->cop_id,
                          PDU_ERR_INVALID_PARAMETERS, NULL, 0U);
        return;
    }

    uint32_t offset    = ota_read_u32_le(&pld[0]);
    uint16_t chunk_len = (uint16_t)(cmd->length - OTA_DATA_HDR_LEN);

    if (chunk_len > s_max_chunk_size) {
        dpdu_emit_cmd_ack(send_fn, PDU_CMD_FOTA_DATA, cmd->cll_id, cmd->cop_id,
                          PDU_ERR_FOTA_FLASH, NULL, 0U);
        return;
    }

    if (offset != s_bytes_written) {
        dpdu_emit_cmd_ack(send_fn, PDU_CMD_FOTA_DATA, cmd->cll_id, cmd->cop_id,
                          PDU_ERR_FOTA_OFFSET, NULL, 0U);
        return;
    }

    if (((uint64_t)offset + (uint64_t)chunk_len) > (uint64_t)s_total_size) {
        dpdu_emit_cmd_ack(send_fn, PDU_CMD_FOTA_DATA, cmd->cll_id, cmd->cop_id,
                          PDU_ERR_FOTA_FLASH, NULL, 0U);
        return;
    }

    ota_notify_wireless_activity();
    ota_arm_inactivity_timer();

    const uint8_t *chunk_data = &pld[OTA_DATA_HDR_LEN];
    if (esp_ota_write(s_ota_handle, chunk_data, chunk_len) != ESP_OK) {
        ota_cleanup_session();
        dpdu_emit_cmd_ack(send_fn, PDU_CMD_FOTA_DATA, cmd->cll_id, cmd->cop_id,
                          PDU_ERR_FOTA_FLASH, NULL, 0U);
        return;
    }

    if (psa_hash_update(&s_sha_op, chunk_data, chunk_len) != PSA_SUCCESS) {
        ota_cleanup_session();
        dpdu_emit_cmd_ack(send_fn, PDU_CMD_FOTA_DATA, cmd->cll_id, cmd->cop_id,
                          PDU_ERR_FOTA_FLASH, NULL, 0U);
        return;
    }

    s_bytes_written += chunk_len;

    uint8_t rsp[OTA_DATA_ACK_LEN];
    ota_write_u32_le(&rsp[0], s_bytes_written);
    dpdu_emit_cmd_ack(send_fn, PDU_CMD_FOTA_DATA, 0U, cmd->cop_id,
                      PDU_STATUS_NOERROR, rsp, sizeof(rsp));
}

static void ota_handle_verify(
    const dpdu_frame_t *cmd,
    dpdu_send_pkt_fn_t send_fn)
{
    if (s_ota_state != VCI_OTA_STATE_RECEIVING) {
        dpdu_emit_cmd_ack(send_fn, PDU_CMD_FOTA_VERIFY, cmd->cll_id, cmd->cop_id,
                          PDU_ERR_FOTA_OFFSET, NULL, 0U);
        return;
    }

    if (cmd->length != OTA_VERIFY_REQ_LEN) {
        dpdu_emit_cmd_ack(send_fn, PDU_CMD_FOTA_VERIFY, cmd->cll_id, cmd->cop_id,
                          PDU_ERR_INVALID_PARAMETERS, NULL, 0U);
        return;
    }

    const uint8_t *pld = ota_get_cmd_payload(cmd);
    if (pld == NULL) {
        dpdu_emit_cmd_ack(send_fn, PDU_CMD_FOTA_VERIFY, cmd->cll_id, cmd->cop_id,
                          PDU_ERR_INVALID_PARAMETERS, NULL, 0U);
        return;
    }

    ota_disarm_inactivity_timer();

    if (s_bytes_written != s_total_size) {
        ota_cleanup_session();
        dpdu_emit_cmd_ack(send_fn, PDU_CMD_FOTA_VERIFY, cmd->cll_id, cmd->cop_id,
                          PDU_ERR_AUTH_REQUIRED, NULL, 0U);
        return;
    }

    uint8_t computed_sha[VCI_OTA_SHA256_LEN];
    size_t hash_len = 0U;
    psa_status_t sha_rc = psa_hash_finish(&s_sha_op, computed_sha, sizeof(computed_sha), &hash_len);
    s_sha_active = false;

    const uint8_t *sig_64b      = &pld[0];
    const uint8_t *expected_sha = &pld[VCI_OTA_ECDSA_SIG_LEN];

    if (sha_rc != PSA_SUCCESS ||
        hash_len != VCI_OTA_SHA256_LEN ||
        !ota_verify_signature_and_hash(sig_64b, expected_sha, computed_sha)) {
        ota_cleanup_session();
        dpdu_emit_cmd_ack(send_fn, PDU_CMD_FOTA_VERIFY, cmd->cll_id, cmd->cop_id,
                          PDU_ERR_AUTH_REQUIRED, NULL, 0U);
        return;
    }

    esp_ota_handle_t handle = s_ota_handle;
    s_ota_handle = 0U;
    esp_err_t end_rc = esp_ota_end(handle);
    if (end_rc != ESP_OK) {
        uint8_t err_status = (end_rc == ESP_ERR_OTA_VALIDATE_FAILED)
                           ? (uint8_t)PDU_ERR_AUTH_REQUIRED
                           : (uint8_t)PDU_ERR_FOTA_FLASH;
        ota_cleanup_session();
        dpdu_emit_cmd_ack(send_fn, PDU_CMD_FOTA_VERIFY, cmd->cll_id, cmd->cop_id,
                          err_status, NULL, 0U);
        return;
    }

    if (esp_ota_set_boot_partition(s_update_part) != ESP_OK) {
        ota_cleanup_session();
        dpdu_emit_cmd_ack(send_fn, PDU_CMD_FOTA_VERIFY, cmd->cll_id, cmd->cop_id,
                          PDU_ERR_FOTA_FLASH, NULL, 0U);
        return;
    }

    s_ota_state = VCI_OTA_STATE_REBOOTING;
    dpdu_emit_cmd_ack(send_fn, PDU_CMD_FOTA_VERIFY, 0U, cmd->cop_id,
                      PDU_STATUS_NOERROR, NULL, 0U);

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
    dpdu_send_pkt_fn_t send_fn)
{
    if (cmd->length != 0U) {
        dpdu_emit_cmd_ack(send_fn, PDU_CMD_FOTA_ABORT, cmd->cll_id, cmd->cop_id,
                          PDU_ERR_INVALID_PARAMETERS, NULL, 0U);
        return;
    }

    if (s_ota_state == VCI_OTA_STATE_REBOOTING) {
        dpdu_emit_cmd_ack(send_fn, PDU_CMD_FOTA_ABORT, cmd->cll_id, cmd->cop_id,
                          PDU_ERR_CLL_CONNECTED, NULL, 0U);
        return;
    }

    if (s_ota_state == VCI_OTA_STATE_RECEIVING) {
        ota_cleanup_session();
    }

    dpdu_emit_cmd_ack(send_fn, PDU_CMD_FOTA_ABORT, 0U, cmd->cop_id,
                      PDU_STATUS_NOERROR, NULL, 0U);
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
    bool from_wireless)
{
    if (state == NULL || cmd == NULL) {
        return;
    }

    ota_manager_poll();

    if (cmd->cll_id != 0U) {
        dpdu_emit_cmd_ack(send_fn, cmd->msg_type, cmd->cll_id, cmd->cop_id,
                          PDU_ERR_INVALID_PARAMETERS, NULL, 0U);
        return;
    }

    if (!ota_is_encrypted_wireless(from_wireless)) {
        dpdu_emit_cmd_ack(send_fn, cmd->msg_type, cmd->cll_id, cmd->cop_id,
                          PDU_ERR_AUTH_REQUIRED, NULL, 0U);
        return;
    }

    switch (cmd->msg_type) {
        case PDU_CMD_FOTA_BEGIN:
            ota_handle_begin(state, cmd, send_fn);
            break;

        case PDU_CMD_FOTA_DATA:
            ota_handle_data(cmd, send_fn);
            break;

        case PDU_CMD_FOTA_VERIFY:
            ota_handle_verify(cmd, send_fn);
            break;

        case PDU_CMD_FOTA_ABORT:
            ota_handle_abort(cmd, send_fn);
            break;

        default:
            dpdu_emit_cmd_ack(send_fn, cmd->msg_type, cmd->cll_id, cmd->cop_id,
                              PDU_ERR_FCT_NOT_SUPPORTED, NULL, 0U);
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
