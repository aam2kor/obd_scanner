/**
 * @file dpdu_protocol.c
 * @brief Host-VCI ICD v1.1 Binary Wire Protocol, 8-CLL 3-State Lifecycle FSM, 4-Slot Queues,
 *        Round-Robin Arbitration, IOCTLs, Universal Bit-31 IDE Codec, and Hardware Timestamps.
 */

#include "dpdu_protocol.h"
#include "can_hal.h"
#include "ecu_sim.h"
#include "isotp.h"
#include "led_status.h"
#include "ble_nus.h"
#include "bt_spp.h"
#include "bt_dual_mode.h"
#include "ota_manager.h"
#include "esp_timer.h"
#include "esp_mac.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <stdio.h>
#include <string.h>

/* Protocol Wire Constants */
#define DPDU_CRC_INIT                       0xFFFFU
#define DPDU_CRC_POLY                       0x1021U
#define DPDU_MOD_VER_DATA_LEN               39U     /* 8B Vendor + 12B SN + 3B HW + 3B FW + 6B BD + 1B UID_Len + 6B UID */
#define DPDU_START_COP_HDR_LEN              9U      /* Prim(1)+NumSend(1)+NumRecv(1)+Cycle(2)+CAN_ID(4) */
#define DPDU_SET_FILTER_REQ_LEN             10U     /* Slot(1)+Type(1)+Mask(4)+Pat(4) */
#define DPDU_SET_COMPARAM_REQ_LEN           6U      /* Param_ID(2)+Param_Val(4) */
#define DPDU_GET_COMPARAM_REQ_LEN           2U      /* Param_ID(2) */
#define DPDU_CANCEL_ALL_COP_ID              0xFFU
#define DPDU_RECV_MULTI_ECU_WINDOW          0xFFU
#define DPDU_COMPARAM_OVERRIDE_OFF          0xFFFFUL

/* ICD v1.1 Default ComParam Values */
#define CP_DEF_BAUDRATE                     500000UL
#define CP_DEF_ADDR_MODE                    DPDU_ADDR_MODE_11B_NORMAL
#define CP_DEF_CAN_PHYS_REQ_ID              0x000007E0UL
#define CP_DEF_CAN_FUNC_REQ_ID              0x000007DFUL
#define CP_DEF_CAN_RESP_USDT_ID             0x000007E8UL
#define CP_DEF_FILLER_HANDLING              1UL
#define CP_DEF_FILLER_BYTE                  0xCCUL
#define CP_DEF_AS_MS                        25UL
#define CP_DEF_BS_MS                        75UL
#define CP_DEF_CR_MS                        150UL
#define CP_DEF_BLOCK_SIZE                   0UL
#define CP_DEF_ST_MIN                       0x00UL
#define CP_DEF_WFT_MAX                      16UL
#define CP_DEF_AR_MS                        25UL
#define CP_DEF_P2_MAX_MS                    50UL
#define CP_DEF_P2_STAR_MS                   5000UL
#define CP_DEF_P3_PHYS_MS                   50UL
#define CP_DEF_RC78_HANDLING                2UL
#define CP_DEF_RC78_TIMEOUT_MS              25000UL
#define CP_DEF_P3_FUNC_MS                   50UL
#define CP_DEF_TP_HANDLING                  0UL
#define CP_DEF_TP_ADDR_MODE                 0UL
#define CP_DEF_TP_CYCLE_MS                  2000UL
#define CP_DEF_TP_REQ_RSP                   0UL
#define CP_DEF_TP_MESSAGE                   0x00803E02UL

/* Spinlock protecting CLL queue admission/cancellation between Core 0 and Core 1 */
static portMUX_TYPE s_vci_spinlock = portMUX_INITIALIZER_UNLOCKED;

uint32_t dpdu_timestamp_us(void)
{
    return (uint32_t)((uint64_t)esp_timer_get_time() & 0xFFFFFFFFULL);
}

uint16_t dpdu_crc16_ccitt(const uint8_t *data, size_t len)
{
    return dpdu_crc16_update(DPDU_CRC_INIT, data, len);
}

uint16_t dpdu_crc16_update(uint16_t crc, const uint8_t *data, size_t len)
{
    if (data == NULL) {
        return crc;
    }
    for (size_t i = 0; i < len; i++) {
        crc ^= (uint16_t)data[i] << 8;
        for (int b = 0; b < 8; b++) {
            if (crc & 0x8000U) {
                crc = (uint16_t)((crc << 1) ^ DPDU_CRC_POLY);
            } else {
                crc = (uint16_t)(crc << 1);
            }
        }
    }
    return crc;
}

static void write_u16_le(uint8_t *dst, uint16_t val)
{
    dst[0] = (uint8_t)(val & 0xFFU);
    dst[1] = (uint8_t)((val >> 8) & 0xFFU);
}

static uint16_t read_u16_le(const uint8_t *src)
{
    return (uint16_t)src[0] | ((uint16_t)src[1] << 8);
}

static void write_u32_le(uint8_t *dst, uint32_t val)
{
    dst[0] = (uint8_t)(val & 0xFFU);
    dst[1] = (uint8_t)((val >> 8) & 0xFFU);
    dst[2] = (uint8_t)((val >> 16) & 0xFFU);
    dst[3] = (uint8_t)((val >> 24) & 0xFFU);
}

static uint32_t read_u32_le(const uint8_t *src)
{
    return (uint32_t)src[0]
         | ((uint32_t)src[1] << 8)
         | ((uint32_t)src[2] << 16)
         | ((uint32_t)src[3] << 24);
}

void dpdu_emit_cmd_ack(
    dpdu_send_pkt_fn_t send_fn,
    uint8_t echo_msg_type,
    uint8_t cll_id,
    uint8_t cop_id,
    uint8_t status,
    const uint8_t *data,
    uint16_t data_len)
{
    if (send_fn == NULL) {
        return;
    }

    uint8_t buf[1U + DPDU_ACK_MAX_DATA_LEN];
    buf[0] = echo_msg_type;

    uint16_t copy_len = 0U;
    if (data != NULL && data_len > 0U) {
        copy_len = (data_len > DPDU_ACK_MAX_DATA_LEN) ? DPDU_ACK_MAX_DATA_LEN : data_len;
        memcpy(&buf[1], data, copy_len);
    }

    send_fn(PDU_EVT_CMD_ACK, cll_id, cop_id, status, buf, (uint16_t)(1U + copy_len));
}

bool dpdu_decode_wire_can_id(uint32_t wire_id, uint32_t *out_raw_id, bool *out_is_extd)
{
    bool     is_extd = (wire_id & DPDU_CAN_IDE_FLAG) != 0UL;
    uint32_t raw_id  = wire_id & ~DPDU_CAN_IDE_FLAG;
    uint32_t limit   = is_extd ? DPDU_CAN_EXT_ID_MASK : DPDU_CAN_STD_ID_MASK;

    if (raw_id > limit) {
        return false;
    }
    if (out_raw_id != NULL) {
        *out_raw_id = raw_id;
    }
    if (out_is_extd != NULL) {
        *out_is_extd = is_extd;
    }
    return true;
}

uint32_t dpdu_encode_wire_can_id(uint32_t raw_id, bool is_extd)
{
    if (is_extd) {
        return DPDU_CAN_IDE_FLAG | (raw_id & DPDU_CAN_EXT_ID_MASK);
    }
    return raw_id & DPDU_CAN_STD_ID_MASK;
}

void dpdu_parser_init(dpdu_rx_parser_t *parser)
{
    if (parser == NULL) {
        return;
    }
    memset(parser, 0, sizeof(*parser));
    parser->state = DPDU_PARSE_STATE_SOF0;
}

dpdu_parse_result_t dpdu_parser_feed_byte(dpdu_rx_parser_t *parser, uint8_t byte)
{
    if (parser == NULL) {
        return DPDU_PARSE_ERR_HDR;
    }

    switch (parser->state) {
        case DPDU_PARSE_STATE_SOF0:
            if (byte == DPDU_SOF_BYTE_0) {
                parser->hdr_buf[0] = byte;
                parser->state      = DPDU_PARSE_STATE_SOF1;
            }
            return DPDU_PARSE_INCOMPLETE;

        case DPDU_PARSE_STATE_SOF1:
            if (byte == DPDU_SOF_BYTE_1) {
                parser->hdr_buf[1] = byte;
                parser->hdr_idx    = 2U;
                parser->state      = DPDU_PARSE_STATE_HDR;
            } else if (byte == DPDU_SOF_BYTE_0) {
                parser->hdr_buf[0] = byte;
            } else {
                parser->state = DPDU_PARSE_STATE_SOF0;
            }
            return DPDU_PARSE_INCOMPLETE;

        case DPDU_PARSE_STATE_HDR:
            parser->hdr_buf[parser->hdr_idx++] = byte;
            if (parser->hdr_idx < DPDU_HEADER_SIZE) {
                return DPDU_PARSE_INCOMPLETE;
            }

            parser->frame.msg_type = parser->hdr_buf[2];
            parser->frame.cll_id   = parser->hdr_buf[3];
            parser->frame.cop_id   = parser->hdr_buf[4];
            parser->frame.status   = parser->hdr_buf[5];
            parser->frame.length   = read_u16_le(&parser->hdr_buf[6]);

            if (parser->frame.length > DPDU_MAX_PAYLOAD) {
                parser->state = DPDU_PARSE_STATE_SOF0;
                return DPDU_PARSE_ERR_HDR;
            }

            parser->frame.ext_payload = (parser->frame.length > DPDU_CMD_INLINE_MAX)
                                      ? isotp_mf_pool_get_large_tx_buf()
                                      : parser->frame.payload;

            parser->payload_idx = 0U;
            parser->crc_idx     = 0U;
            parser->state       = (parser->frame.length == 0U)
                                ? DPDU_PARSE_STATE_CRC
                                : DPDU_PARSE_STATE_PAYLOAD;
            return DPDU_PARSE_INCOMPLETE;

        case DPDU_PARSE_STATE_PAYLOAD: {
            uint8_t *dst = (parser->frame.ext_payload != NULL)
                         ? parser->frame.ext_payload
                         : parser->frame.payload;
            dst[parser->payload_idx++] = byte;
            if (parser->payload_idx >= parser->frame.length) {
                parser->crc_idx = 0U;
                parser->state   = DPDU_PARSE_STATE_CRC;
            }
            return DPDU_PARSE_INCOMPLETE;
        }

        case DPDU_PARSE_STATE_CRC: {
            parser->crc_buf[parser->crc_idx++] = byte;
            if (parser->crc_idx < DPDU_CRC_SIZE) {
                return DPDU_PARSE_INCOMPLETE;
            }

            uint16_t rx_crc   = read_u16_le(parser->crc_buf);
            uint16_t calc_crc = dpdu_crc16_update(DPDU_CRC_INIT, &parser->hdr_buf[2], DPDU_HEADER_SIZE - 2U);
            if (parser->frame.length > 0U) {
                const uint8_t *pld = (parser->frame.ext_payload != NULL)
                                   ? parser->frame.ext_payload
                                   : parser->frame.payload;
                calc_crc = dpdu_crc16_update(calc_crc, pld, parser->frame.length);
            }

            parser->state = DPDU_PARSE_STATE_SOF0;
            return (rx_crc == calc_crc) ? DPDU_PARSE_OK : DPDU_PARSE_ERR_CRC;
        }

        default:
            parser->state = DPDU_PARSE_STATE_SOF0;
            return DPDU_PARSE_ERR_HDR;
    }
}

size_t dpdu_encode_packet(
    uint8_t msg_type,
    uint8_t cll_id,
    uint8_t cop_id,
    uint8_t status,
    const uint8_t *payload,
    uint16_t payload_len,
    uint8_t *out_buf,
    size_t out_max)
{
    if (out_buf == NULL || payload_len > DPDU_MAX_PAYLOAD) {
        return 0U;
    }
    size_t total_len = DPDU_HEADER_SIZE + (size_t)payload_len + DPDU_CRC_SIZE;
    if (out_max < total_len) {
        return 0U;
    }

    out_buf[0] = DPDU_SOF_BYTE_0;
    out_buf[1] = DPDU_SOF_BYTE_1;
    out_buf[2] = msg_type;
    out_buf[3] = cll_id;
    out_buf[4] = cop_id;
    out_buf[5] = status;
    write_u16_le(&out_buf[6], payload_len);

    if (payload_len > 0U && payload != NULL) {
        memcpy(&out_buf[DPDU_HEADER_SIZE], payload, payload_len);
    }

    uint16_t crc = dpdu_crc16_ccitt(&out_buf[2], (DPDU_HEADER_SIZE - 2U) + (size_t)payload_len);
    write_u16_le(&out_buf[DPDU_HEADER_SIZE + payload_len], crc);
    return total_len;
}

static void emit_it_status(
    dpdu_send_pkt_fn_t send_fn,
    uint8_t cll_id,
    uint8_t cop_id,
    uint16_t status_code)
{
    if (send_fn == NULL) {
        return;
    }
    uint8_t payload[6];
    write_u32_le(&payload[0], dpdu_timestamp_us());
    write_u16_le(&payload[4], status_code);
    send_fn(PDU_IT_STATUS, cll_id, cop_id, 0U, payload, sizeof(payload));
}

static void emit_it_error(
    dpdu_send_pkt_fn_t send_fn,
    uint8_t cll_id,
    uint8_t cop_id,
    uint16_t err_code,
    uint16_t vendor_subcode)
{
    if (send_fn == NULL) {
        return;
    }
    uint8_t payload[8];
    write_u32_le(&payload[0], dpdu_timestamp_us());
    write_u16_le(&payload[4], err_code);
    write_u16_le(&payload[6], vendor_subcode);
    send_fn(PDU_IT_ERROR, cll_id, cop_id, 0U, payload, sizeof(payload));
}

static void emit_it_result(
    dpdu_send_pkt_fn_t send_fn,
    uint8_t cll_id,
    uint8_t cop_id,
    uint32_t rx_timestamp_us,
    uint32_t rx_wire_can_id,
    uint8_t extra_addr_info,
    const uint8_t *npdu,
    uint16_t npdu_len)
{
    if (send_fn == NULL || npdu == NULL || npdu_len == 0U || npdu_len > VCI_ISOTP_MAX_PDU_LEN) {
        return;
    }

    if (npdu_len <= 256U) {
        static uint8_t s_small_res[9U + 256U];
        write_u32_le(&s_small_res[0], rx_timestamp_us);
        write_u32_le(&s_small_res[4], rx_wire_can_id);
        s_small_res[8] = extra_addr_info;
        memcpy(&s_small_res[9], npdu, npdu_len);
        send_fn(PDU_IT_RESULT, cll_id, cop_id, 0U, s_small_res, (uint16_t)(9U + npdu_len));
    } else {
        uint8_t *in_place = ((uint8_t *)(uintptr_t)npdu) - 9U;
        write_u32_le(&in_place[0], rx_timestamp_us);
        write_u32_le(&in_place[4], rx_wire_can_id);
        in_place[8] = extra_addr_info;
        send_fn(PDU_IT_RESULT, cll_id, cop_id, 0U, in_place, (uint16_t)(9U + npdu_len));
    }
}

static void reset_cll_defaults(dpdu_cll_t *cll, uint8_t cll_id)
{
    memset(cll, 0, sizeof(*cll));
    cll->cll_id                     = cll_id;
    cll->state                      = DPDU_CLL_STATE_UNCREATED;
    cll->protocol_id                = 0U;

    cll->baudrate_bps               = CP_DEF_BAUDRATE;
    cll->addressing_mode            = CP_DEF_ADDR_MODE;
    cll->can_phys_req_id            = CP_DEF_CAN_PHYS_REQ_ID;
    cll->can_func_req_id            = CP_DEF_CAN_FUNC_REQ_ID;
    cll->can_resp_id                = CP_DEF_CAN_RESP_USDT_ID;
    cll->can_filler_handling        = CP_DEF_FILLER_HANDLING;
    cll->can_filler_byte            = CP_DEF_FILLER_BYTE;
    cll->can_phys_req_ext_addr      = 0UL;
    cll->can_resp_ext_addr          = 0UL;
    cll->can_func_req_ext_addr      = 0UL;

    cll->isotp_n_as_ms              = CP_DEF_AS_MS;
    cll->isotp_n_bs_ms              = CP_DEF_BS_MS;
    cll->isotp_n_cr_ms              = CP_DEF_CR_MS;
    cll->isotp_bs                   = CP_DEF_BLOCK_SIZE;
    cll->isotp_stmin                = CP_DEF_ST_MIN;
    cll->isotp_wft_max              = CP_DEF_WFT_MAX;
    cll->isotp_bs_override          = DPDU_COMPARAM_OVERRIDE_OFF;
    cll->isotp_stmin_override       = DPDU_COMPARAM_OVERRIDE_OFF;
    cll->isotp_n_ar_ms              = CP_DEF_AR_MS;

    cll->p2_max_ms                  = CP_DEF_P2_MAX_MS;
    cll->p2_star_ms                 = CP_DEF_P2_STAR_MS;
    cll->p3_phys_ms                 = CP_DEF_P3_PHYS_MS;
    cll->rc78_handling              = CP_DEF_RC78_HANDLING;
    cll->rc78_completion_timeout_ms = CP_DEF_RC78_TIMEOUT_MS;
    cll->p3_func_ms                 = CP_DEF_P3_FUNC_MS;

    cll->tp_handling                = CP_DEF_TP_HANDLING;
    cll->tp_addr_mode               = CP_DEF_TP_ADDR_MODE;
    cll->tp_cycle_time_ms           = CP_DEF_TP_CYCLE_MS;
    cll->tp_req_rsp                 = CP_DEF_TP_REQ_RSP;
    cll->tp_message                 = CP_DEF_TP_MESSAGE;
    cll->next_allowed_tx_us         = 0LL;
}

static void apply_cll_filter_binding(const dpdu_cll_t *cll)
{
    uint32_t req_raw  = 0UL;
    bool     req_extd = false;
    uint32_t rsp_raw  = 0UL;
    bool     rsp_extd = false;

    (void)dpdu_decode_wire_can_id(cll->can_phys_req_id, &req_raw, &req_extd);
    (void)dpdu_decode_wire_can_id(cll->can_resp_id, &rsp_raw, &rsp_extd);
    can_hal_filter_set_cll_binding(
        cll->cll_id,
        req_raw,
        req_extd,
        rsp_raw,
        rsp_extd,
        (uint8_t)cll->addressing_mode
    );
}

void dpdu_engine_init(dpdu_vci_state_t *state)
{
    if (state == NULL) {
        return;
    }
    memset(state, 0, sizeof(*state));
    state->bus_mode = VCI_BUS_MODE_PHYSICAL_CAN;
    for (uint8_t i = 0U; i < VCI_MAX_CLLS; i++) {
        reset_cll_defaults(&state->clls[i], (uint8_t)(i + 1U));
    }
    isotp_mf_pool_reset_all();
    can_hal_filter_reset_all();
    led_status_set_mode(VCI_LED_DISCONNECTED);
}

void dpdu_engine_destruct_all(dpdu_vci_state_t *state, dpdu_send_pkt_fn_t send_fn, bool emit_events)
{
    if (state == NULL) {
        return;
    }

    uint8_t offline_clls[VCI_MAX_CLLS];
    uint8_t offline_cnt = 0U;

    portENTER_CRITICAL(&s_vci_spinlock);
    for (uint8_t i = 0U; i < VCI_MAX_CLLS; i++) {
        dpdu_cll_t *cll = &state->clls[i];
        if (cll->state == DPDU_CLL_STATE_ONLINE) {
            offline_clls[offline_cnt++] = cll->cll_id;
        }
        reset_cll_defaults(cll, (uint8_t)(i + 1U));
    }
    state->online_cll_count    = 0U;
    state->locked_baudrate_bps = 0UL;
    state->large_tx_in_use     = false;
    portEXIT_CRITICAL(&s_vci_spinlock);

    isotp_mf_pool_reset_all();
    can_hal_filter_reset_all();
    can_hal_stop();
    if (!ota_manager_is_active()) {
        led_status_set_mode(VCI_LED_DISCONNECTED);
    }

    if (emit_events && send_fn != NULL) {
        for (uint8_t i = 0U; i < offline_cnt; i++) {
            emit_it_status(send_fn, offline_clls[i], 0U, PDU_CLLST_OFFLINE);
        }
    }
}

static dpdu_cll_t *get_cll(dpdu_vci_state_t *state, uint8_t cll_id)
{
    if (state == NULL || cll_id < 1U || cll_id > VCI_MAX_CLLS) {
        return NULL;
    }
    return &state->clls[cll_id - 1U];
}

static bool is_supported_can_baudrate(uint32_t bps)
{
    return (bps == 250000UL || bps == 500000UL);
}

static bool is_valid_stmin(uint32_t val)
{
    return (val <= 0x7FUL) || (val >= 0xF1UL && val <= 0xF9UL);
}

static bool is_kline_comparam(uint16_t param_id)
{
    return (param_id >= CP_KLINE_FIRST && param_id <= CP_KLINE_LAST);
}

static bool is_vendor_telemetry_comparam(uint16_t param_id)
{
    return (param_id >= CP_BLE_CONN_INTERVAL && param_id <= CP_BLE_BOND_COUNT) ||
           (param_id >= CP_BTC_RFCOMM_MTU && param_id <= CP_BTC_ACTIVE_TRANSPORT);
}

static uint16_t clamp_u32_to_u16(uint32_t val)
{
    return (val > 0xFFFFUL) ? 0xFFFFU : (uint16_t)val;
}

static void handle_mod_get_version(const dpdu_frame_t *cmd, dpdu_send_pkt_fn_t send_fn)
{
    if (cmd->cll_id != 0U || cmd->cop_id != 0U || cmd->length != 0U) {
        dpdu_emit_cmd_ack(send_fn, PDU_CMD_MOD_GET_VERSION, cmd->cll_id, cmd->cop_id,
                          PDU_ERR_INVALID_PARAMETERS, NULL, 0U);
        return;
    }

    uint8_t uid[VCI_CONTROLLER_UID_LEN] = {0};
    uint8_t bd_addr[VCI_BD_ADDR_LEN]    = {0};
    (void)esp_efuse_mac_get_default(uid);
    (void)esp_read_mac(bd_addr, ESP_MAC_BT);

    uint8_t rsp[DPDU_MOD_VER_DATA_LEN];
    memset(rsp, 0, sizeof(rsp));

    /* [0..7] Vendor (8B ASCII NUL-padded) */
    memcpy(&rsp[0], VCI_VENDOR_NAME, strlen(VCI_VENDOR_NAME));

    /* [8..19] Serial Number (12-char uppercase hex of 6B base MAC) */
    char serial_buf[VCI_SERIAL_STR_LEN + 1U];
    (void)snprintf(serial_buf, sizeof(serial_buf), "%02X%02X%02X%02X%02X%02X",
                   uid[0], uid[1], uid[2], uid[3], uid[4], uid[5]);
    memcpy(&rsp[8], serial_buf, VCI_SERIAL_STR_LEN);

    /* [20..22] HW_Ver (Maj/Min/Pat) */
    rsp[20] = VCI_HW_VER_MAJOR;
    rsp[21] = VCI_HW_VER_MINOR;
    rsp[22] = VCI_HW_VER_PATCH;

    /* [23..25] FW_Ver (Maj/Min/Pat) */
    rsp[23] = VCI_FW_VER_MAJOR;
    rsp[24] = VCI_FW_VER_MINOR;
    rsp[25] = VCI_FW_VER_PATCH;

    /* [26..31] BD_ADDR (6B Big-Endian) */
    memcpy(&rsp[26], bd_addr, VCI_BD_ADDR_LEN);

    /* [32] UID_Len + [33..38] Controller_UID (MSB-first) */
    rsp[32] = VCI_CONTROLLER_UID_LEN;
    memcpy(&rsp[33], uid, VCI_CONTROLLER_UID_LEN);

    dpdu_emit_cmd_ack(send_fn, PDU_CMD_MOD_GET_VERSION, 0U, 0U, PDU_STATUS_NOERROR, rsp, sizeof(rsp));
}

static void handle_ioctl_get_can_state(const dpdu_frame_t *cmd, dpdu_send_pkt_fn_t send_fn)
{
    can_bus_stats_t    bus_stats;
    can_filter_stats_t flt_stats;
    can_hal_get_bus_stats(&bus_stats);
    can_hal_filter_get_stats(&flt_stats);

    uint8_t rsp[24];
    memset(rsp, 0, sizeof(rsp));
    rsp[0] = (uint8_t)bus_stats.state;
    rsp[1] = bus_stats.bus_mode;
    write_u16_le(&rsp[2], bus_stats.baud_khz);
    rsp[4] = flt_stats.active_pass_count;
    write_u32_le(&rsp[8], bus_stats.bus_off_count);
    write_u32_le(&rsp[12], bus_stats.recovery_count);
    write_u32_le(&rsp[16], flt_stats.rx_accepted);
    write_u16_le(&rsp[20], clamp_u32_to_u16(flt_stats.rx_dropped_rtr));
    write_u16_le(&rsp[22], clamp_u32_to_u16(flt_stats.rx_dropped_filter));
    dpdu_emit_cmd_ack(send_fn, PDU_CMD_MOD_IOCTL, cmd->cll_id, cmd->cop_id,
                      PDU_STATUS_NOERROR, rsp, sizeof(rsp));
}

static void handle_ioctl_sim_get_last_rx(const dpdu_frame_t *cmd, dpdu_send_pkt_fn_t send_fn)
{
    can_bus_stats_t bus_stats;
    can_hal_get_bus_stats(&bus_stats);
    if (bus_stats.bus_mode != VCI_BUS_MODE_SIM_LOOPBACK) {
        dpdu_emit_cmd_ack(send_fn, PDU_CMD_MOD_IOCTL, cmd->cll_id, cmd->cop_id,
                          PDU_ERR_INVALID_PARAMETERS, NULL, 0U);
        return;
    }

    ecu_sim_last_rx_t info;
    ecu_sim_get_last_rx(&info);

    uint8_t rsp[12];
    memset(rsp, 0, sizeof(rsp));
    write_u32_le(&rsp[0], info.rx_count);
    write_u32_le(&rsp[4], info.last_id);
    rsp[8]  = info.last_dlc;
    rsp[9]  = info.last_is_extd ? 1U : 0U;
    rsp[10] = info.last_filler_byte;
    dpdu_emit_cmd_ack(send_fn, PDU_CMD_MOD_IOCTL, cmd->cll_id, cmd->cop_id,
                      PDU_STATUS_NOERROR, rsp, sizeof(rsp));
}

static void handle_ioctl_sim_inject_rx_frame(const dpdu_frame_t *cmd, dpdu_send_pkt_fn_t send_fn)
{
    if (cmd->length < 10U) {
        dpdu_emit_cmd_ack(send_fn, PDU_CMD_MOD_IOCTL, cmd->cll_id, cmd->cop_id,
                          PDU_ERR_INVALID_PARAMETERS, NULL, 0U);
        return;
    }

    uint32_t id       = read_u32_le(&cmd->payload[2]);
    uint8_t  is_extd  = cmd->payload[6];
    uint8_t  is_rtr   = cmd->payload[7];
    uint8_t  eval_now = cmd->payload[8];
    uint8_t  dlc      = cmd->payload[9];

    if (is_extd > 1U || is_rtr > 1U || eval_now > 1U ||
        dlc > VCI_CAN_MAX_DLC || cmd->length < (uint16_t)(10U + dlc)) {
        dpdu_emit_cmd_ack(send_fn, PDU_CMD_MOD_IOCTL, cmd->cll_id, cmd->cop_id,
                          PDU_ERR_INVALID_PARAMETERS, NULL, 0U);
        return;
    }

    vci_can_frame_t frame;
    memset(&frame, 0, sizeof(frame));
    frame.id      = id;
    frame.is_extd = (is_extd != 0U);
    frame.is_rtr  = (is_rtr != 0U);
    frame.dlc     = dlc;
    if (dlc > 0U) {
        memcpy(frame.data, &cmd->payload[10], dlc);
    }

    bool accepted = false;
    esp_err_t err = can_hal_sim_inject_rx_frame(&frame, (eval_now != 0U), &accepted);
    if (err != ESP_OK) {
        dpdu_emit_cmd_ack(send_fn, PDU_CMD_MOD_IOCTL, cmd->cll_id, cmd->cop_id,
                          PDU_ERR_INVALID_PARAMETERS, NULL, 0U);
        return;
    }

    if (eval_now != 0U) {
        uint8_t rsp[1] = { accepted ? 1U : 0U };
        dpdu_emit_cmd_ack(send_fn, PDU_CMD_MOD_IOCTL, cmd->cll_id, cmd->cop_id,
                          PDU_STATUS_NOERROR, rsp, sizeof(rsp));
    } else {
        dpdu_emit_cmd_ack(send_fn, PDU_CMD_MOD_IOCTL, cmd->cll_id, cmd->cop_id,
                          PDU_STATUS_NOERROR, NULL, 0U);
    }
}

static void handle_ioctl_set_bus_mode(
    dpdu_vci_state_t *state,
    const dpdu_frame_t *cmd,
    dpdu_send_pkt_fn_t send_fn)
{
    if (cmd->length != 3U) {
        dpdu_emit_cmd_ack(send_fn, PDU_CMD_MOD_IOCTL, cmd->cll_id, cmd->cop_id,
                          PDU_ERR_INVALID_PARAMETERS, NULL, 0U);
        return;
    }

    uint8_t mode = cmd->payload[2];
    if (mode != VCI_BUS_MODE_SIM_LOOPBACK && mode != VCI_BUS_MODE_PHYSICAL_CAN) {
        dpdu_emit_cmd_ack(send_fn, PDU_CMD_MOD_IOCTL, cmd->cll_id, cmd->cop_id,
                          PDU_ERR_INVALID_PARAMETERS, NULL, 0U);
        return;
    }

    if (state->online_cll_count > 0U) {
        dpdu_emit_cmd_ack(send_fn, PDU_CMD_MOD_IOCTL, cmd->cll_id, cmd->cop_id,
                          PDU_ERR_CLL_CONNECTED, NULL, 0U);
        return;
    }

    if (can_hal_set_bus_mode(mode) != ESP_OK) {
        dpdu_emit_cmd_ack(send_fn, PDU_CMD_MOD_IOCTL, cmd->cll_id, cmd->cop_id,
                          PDU_ERR_CLL_CONNECTED, NULL, 0U);
        return;
    }

    state->bus_mode = mode;
    dpdu_emit_cmd_ack(send_fn, PDU_CMD_MOD_IOCTL, cmd->cll_id, cmd->cop_id,
                      PDU_STATUS_NOERROR, NULL, 0U);
}

static void handle_mod_ioctl(
    dpdu_vci_state_t *state,
    const dpdu_frame_t *cmd,
    dpdu_send_pkt_fn_t send_fn)
{
    if (cmd->cll_id > VCI_MAX_CLLS || cmd->length < 2U) {
        dpdu_emit_cmd_ack(send_fn, PDU_CMD_MOD_IOCTL, cmd->cll_id, cmd->cop_id,
                          PDU_ERR_INVALID_PARAMETERS, NULL, 0U);
        return;
    }

    uint16_t ioctl_id = read_u16_le(&cmd->payload[0]);
    switch (ioctl_id) {
        case PDU_IOCTL_READ_VBATT: {
            uint8_t rsp[4];
            write_u32_le(rsp, VCI_DEFAULT_VBATT_MV);
            dpdu_emit_cmd_ack(send_fn, PDU_CMD_MOD_IOCTL, cmd->cll_id, cmd->cop_id,
                              PDU_STATUS_NOERROR, rsp, sizeof(rsp));
            break;
        }
        case PDU_IOCTL_GET_CABLE_ID: {
            uint8_t rsp[4];
            write_u32_le(rsp, VCI_SAE_J1962_CABLE_ID);
            dpdu_emit_cmd_ack(send_fn, PDU_CMD_MOD_IOCTL, cmd->cll_id, cmd->cop_id,
                              PDU_STATUS_NOERROR, rsp, sizeof(rsp));
            break;
        }
        case PDU_IOCTL_FAST_INIT:
        case PDU_IOCTL_FIVE_BAUD_INIT:
            dpdu_emit_cmd_ack(send_fn, PDU_CMD_MOD_IOCTL, cmd->cll_id, cmd->cop_id,
                              PDU_ERR_FCT_NOT_SUPPORTED, NULL, 0U);
            break;
        case PDU_IOCTL_GET_CAN_STATE:
            handle_ioctl_get_can_state(cmd, send_fn);
            break;
        case PDU_IOCTL_SIM_INJECT_BUS_OFF: {
            esp_err_t err = can_hal_sim_inject_bus_off();
            uint8_t st = (err == ESP_OK) ? PDU_STATUS_NOERROR : PDU_ERR_INVALID_PARAMETERS;
            dpdu_emit_cmd_ack(send_fn, PDU_CMD_MOD_IOCTL, cmd->cll_id, cmd->cop_id, st, NULL, 0U);
            break;
        }
        case PDU_IOCTL_SIM_GET_LAST_RX:
            handle_ioctl_sim_get_last_rx(cmd, send_fn);
            break;
        case PDU_IOCTL_SIM_INJECT_RX_FRAME:
            handle_ioctl_sim_inject_rx_frame(cmd, send_fn);
            break;
        case PDU_IOCTL_SET_BUS_MODE:
            handle_ioctl_set_bus_mode(state, cmd, send_fn);
            break;
        default:
            dpdu_emit_cmd_ack(send_fn, PDU_CMD_MOD_IOCTL, cmd->cll_id, cmd->cop_id,
                              PDU_ERR_FCT_NOT_SUPPORTED, NULL, 0U);
            break;
    }
}

static void handle_get_status(
    dpdu_vci_state_t *state,
    const dpdu_frame_t *cmd,
    dpdu_send_pkt_fn_t send_fn)
{
    if (cmd->cll_id > VCI_MAX_CLLS || cmd->length != 0U) {
        dpdu_emit_cmd_ack(send_fn, PDU_CMD_GET_STATUS, cmd->cll_id, cmd->cop_id,
                          PDU_ERR_INVALID_PARAMETERS, NULL, 0U);
        return;
    }

    uint16_t status_code = PDU_CLLST_OFFLINE;

    portENTER_CRITICAL(&s_vci_spinlock);
    if (cmd->cll_id == 0U) {
        status_code = (state->online_cll_count > 0U) ? PDU_CLLST_ONLINE : PDU_CLLST_OFFLINE;
    } else {
        const dpdu_cll_t *cll = &state->clls[cmd->cll_id - 1U];
        if (cmd->cop_id == 0U) {
            if (cll->state != DPDU_CLL_STATE_ONLINE) {
                status_code = PDU_CLLST_OFFLINE;
            } else {
                status_code = (cll->cop_count > 0U) ? PDU_CLLST_COMM_STARTED : PDU_CLLST_ONLINE;
            }
        } else {
            status_code = PDU_COPST_IDLE;
            for (uint8_t i = 0U; i < VCI_CLL_COP_QUEUE_DEPTH; i++) {
                if (cll->cop_queue[i].in_use && cll->cop_queue[i].cop_id == cmd->cop_id) {
                    status_code = PDU_COPST_EXECUTING;
                    break;
                }
            }
        }
    }
    portEXIT_CRITICAL(&s_vci_spinlock);

    uint8_t rsp[6];
    write_u16_le(&rsp[0], status_code);
    write_u32_le(&rsp[2], dpdu_timestamp_us());
    dpdu_emit_cmd_ack(send_fn, PDU_CMD_GET_STATUS, cmd->cll_id, cmd->cop_id,
                      PDU_STATUS_NOERROR, rsp, sizeof(rsp));
}

static void handle_cll_create(
    dpdu_vci_state_t *state,
    const dpdu_frame_t *cmd,
    dpdu_send_pkt_fn_t send_fn)
{
    dpdu_cll_t *cll = get_cll(state, cmd->cll_id);
    if (cll == NULL || cmd->length != 1U) {
        dpdu_emit_cmd_ack(send_fn, PDU_CMD_CLL_CREATE, cmd->cll_id, cmd->cop_id,
                          PDU_ERR_INVALID_PARAMETERS, NULL, 0U);
        return;
    }

    uint8_t proto = cmd->payload[0];
    if (proto == PDU_PROT_KWP_KLINE || proto == PDU_PROT_ISO9141_KLINE) {
        dpdu_emit_cmd_ack(send_fn, PDU_CMD_CLL_CREATE, cmd->cll_id, cmd->cop_id,
                          PDU_ERR_FCT_NOT_SUPPORTED, NULL, 0U);
        return;
    }
    if (proto != PDU_PROT_OBD_CAN && proto != PDU_PROT_UDS_CAN && proto != PDU_PROT_KWP_CAN) {
        dpdu_emit_cmd_ack(send_fn, PDU_CMD_CLL_CREATE, cmd->cll_id, cmd->cop_id,
                          PDU_ERR_INVALID_PARAMETERS, NULL, 0U);
        return;
    }
    if (cll->state != DPDU_CLL_STATE_UNCREATED) {
        dpdu_emit_cmd_ack(send_fn, PDU_CMD_CLL_CREATE, cmd->cll_id, cmd->cop_id,
                          PDU_ERR_CLL_CONNECTED, NULL, 0U);
        return;
    }

    portENTER_CRITICAL(&s_vci_spinlock);
    reset_cll_defaults(cll, cmd->cll_id);
    cll->protocol_id = proto;
    cll->state       = DPDU_CLL_STATE_OFFLINE;
    portEXIT_CRITICAL(&s_vci_spinlock);

    dpdu_emit_cmd_ack(send_fn, PDU_CMD_CLL_CREATE, cmd->cll_id, cmd->cop_id,
                      PDU_STATUS_NOERROR, NULL, 0U);
}

static void handle_cll_connect(
    dpdu_vci_state_t *state,
    const dpdu_frame_t *cmd,
    dpdu_send_pkt_fn_t send_fn)
{
    dpdu_cll_t *cll = get_cll(state, cmd->cll_id);
    if (cll == NULL || cmd->length != 0U || cll->state == DPDU_CLL_STATE_UNCREATED) {
        dpdu_emit_cmd_ack(send_fn, PDU_CMD_CLL_CONNECT, cmd->cll_id, cmd->cop_id,
                          PDU_ERR_INVALID_PARAMETERS, NULL, 0U);
        return;
    }
    if (ota_manager_is_active()) {
        dpdu_emit_cmd_ack(send_fn, PDU_CMD_CLL_CONNECT, cmd->cll_id, cmd->cop_id,
                          PDU_ERR_CLL_CONNECTED, NULL, 0U);
        return;
    }
    if (state->online_cll_count > 0U && cll->baudrate_bps != state->locked_baudrate_bps) {
        dpdu_emit_cmd_ack(send_fn, PDU_CMD_CLL_CONNECT, cmd->cll_id, cmd->cop_id,
                          PDU_ERR_CLL_CONNECTED, NULL, 0U);
        return;
    }

    if (state->online_cll_count == 0U) {
        uint16_t baud_khz = (uint16_t)(cll->baudrate_bps / 1000UL);
        if (can_hal_start(state->bus_mode, baud_khz) != ESP_OK) {
            dpdu_emit_cmd_ack(send_fn, PDU_CMD_CLL_CONNECT, cmd->cll_id, cmd->cop_id,
                              PDU_ERR_INVALID_PARAMETERS, NULL, 0U);
            return;
        }
        state->locked_baudrate_bps = cll->baudrate_bps;
    }

    portENTER_CRITICAL(&s_vci_spinlock);
    if (cll->state != DPDU_CLL_STATE_ONLINE) {
        cll->state = DPDU_CLL_STATE_ONLINE;
        state->online_cll_count++;
    }
    cll->next_allowed_tx_us = 0LL;
    portEXIT_CRITICAL(&s_vci_spinlock);

    apply_cll_filter_binding(cll);
    led_status_set_mode(VCI_LED_CONNECTED_IDLE);

    dpdu_emit_cmd_ack(send_fn, PDU_CMD_CLL_CONNECT, cmd->cll_id, cmd->cop_id,
                      PDU_STATUS_NOERROR, NULL, 0U);
    emit_it_status(send_fn, cmd->cll_id, 0U, PDU_CLLST_ONLINE);
}

static bool disconnect_cll_internal(dpdu_vci_state_t *state, dpdu_cll_t *cll, bool destroy)
{
    bool stop_can   = false;
    bool was_online = false;

    portENTER_CRITICAL(&s_vci_spinlock);
    was_online = (cll->state == DPDU_CLL_STATE_ONLINE);
    if (was_online) {
        if (state->online_cll_count > 0U) {
            state->online_cll_count--;
        }
    }
    for (uint8_t i = 0U; i < VCI_CLL_COP_QUEUE_DEPTH; i++) {
        if (cll->cop_queue[i].in_use && cll->cop_queue[i].uses_large_tx_buf) {
            state->large_tx_in_use = false;
        }
    }
    if (destroy) {
        reset_cll_defaults(cll, cll->cll_id);
    } else {
        cll->state     = DPDU_CLL_STATE_OFFLINE;
        cll->cop_head  = 0U;
        cll->cop_tail  = 0U;
        cll->cop_count = 0U;
        memset(cll->cop_queue, 0, sizeof(cll->cop_queue));
    }
    if (was_online && state->online_cll_count == 0U) {
        state->locked_baudrate_bps = 0UL;
        stop_can = true;
    }
    portEXIT_CRITICAL(&s_vci_spinlock);

    isotp_mf_pool_release_cll(cll->cll_id);
    if (destroy) {
        can_hal_filter_clear_cll(cll->cll_id);
    } else {
        can_hal_filter_clear_cll_binding(cll->cll_id);
    }

    if (stop_can) {
        can_hal_stop();
        if (!ota_manager_is_active()) {
            led_status_set_mode(VCI_LED_DISCONNECTED);
        }
    }
    return was_online;
}

static void handle_cll_disconnect(
    dpdu_vci_state_t *state,
    const dpdu_frame_t *cmd,
    dpdu_send_pkt_fn_t send_fn)
{
    dpdu_cll_t *cll = get_cll(state, cmd->cll_id);
    if (cll == NULL || cmd->length != 0U || cll->state == DPDU_CLL_STATE_UNCREATED) {
        dpdu_emit_cmd_ack(send_fn, PDU_CMD_CLL_DISCONNECT, cmd->cll_id, cmd->cop_id,
                          PDU_ERR_INVALID_PARAMETERS, NULL, 0U);
        return;
    }

    (void)disconnect_cll_internal(state, cll, false);
    dpdu_emit_cmd_ack(send_fn, PDU_CMD_CLL_DISCONNECT, cmd->cll_id, cmd->cop_id,
                      PDU_STATUS_NOERROR, NULL, 0U);
    emit_it_status(send_fn, cmd->cll_id, 0U, PDU_CLLST_OFFLINE);
}

static void handle_cll_destroy(
    dpdu_vci_state_t *state,
    const dpdu_frame_t *cmd,
    dpdu_send_pkt_fn_t send_fn)
{
    dpdu_cll_t *cll = get_cll(state, cmd->cll_id);
    if (cll == NULL || cmd->length != 0U || cll->state == DPDU_CLL_STATE_UNCREATED) {
        dpdu_emit_cmd_ack(send_fn, PDU_CMD_CLL_DESTROY, cmd->cll_id, cmd->cop_id,
                          PDU_ERR_INVALID_PARAMETERS, NULL, 0U);
        return;
    }

    bool was_online = disconnect_cll_internal(state, cll, true);
    if (was_online) {
        emit_it_status(send_fn, cmd->cll_id, 0U, PDU_CLLST_OFFLINE);
    }
    dpdu_emit_cmd_ack(send_fn, PDU_CMD_CLL_DESTROY, cmd->cll_id, cmd->cop_id,
                      PDU_STATUS_NOERROR, NULL, 0U);
}

static bool validate_wire_can_id_nonzero(uint32_t wire_id)
{
    uint32_t raw_id  = 0UL;
    bool     is_extd = false;
    return dpdu_decode_wire_can_id(wire_id, &raw_id, &is_extd) && (raw_id != 0UL);
}

static uint8_t set_u32_range(uint32_t val, uint32_t min_val, uint32_t max_val, uint32_t *dst)
{
    if (val < min_val || val > max_val) {
        return PDU_ERR_INVALID_PARAMETERS;
    }
    *dst = val;
    return PDU_STATUS_NOERROR;
}

static void handle_set_com_param(
    dpdu_vci_state_t *state,
    const dpdu_frame_t *cmd,
    dpdu_send_pkt_fn_t send_fn)
{
    dpdu_cll_t *cll = get_cll(state, cmd->cll_id);
    if (cll == NULL || cll->state == DPDU_CLL_STATE_UNCREATED || cmd->length != DPDU_SET_COMPARAM_REQ_LEN) {
        dpdu_emit_cmd_ack(send_fn, PDU_CMD_SET_COM_PARAM, cmd->cll_id, cmd->cop_id,
                          PDU_ERR_INVALID_PARAMETERS, NULL, 0U);
        return;
    }

    uint16_t param_id  = read_u16_le(&cmd->payload[0]);
    uint32_t param_val = read_u32_le(&cmd->payload[2]);

    if (is_kline_comparam(param_id)) {
        dpdu_emit_cmd_ack(send_fn, PDU_CMD_SET_COM_PARAM, cmd->cll_id, cmd->cop_id,
                          PDU_ERR_FCT_NOT_SUPPORTED, NULL, 0U);
        return;
    }

    if (is_vendor_telemetry_comparam(param_id)) {
        dpdu_emit_cmd_ack(send_fn, PDU_CMD_SET_COM_PARAM, cmd->cll_id, cmd->cop_id,
                          PDU_ERR_INVALID_PARAMETERS, NULL, 0U);
        return;
    }

    uint8_t status = PDU_STATUS_NOERROR;

    switch (param_id) {
        case CP_BAUDRATE:
            if (!is_supported_can_baudrate(param_val)) {
                status = PDU_ERR_INVALID_PARAMETERS;
            } else if (cll->state == DPDU_CLL_STATE_ONLINE && param_val != cll->baudrate_bps) {
                status = PDU_ERR_CLL_CONNECTED;
            } else {
                cll->baudrate_bps = param_val;
            }
            break;

        case CP_ADDRESSING_MODE:
            status = set_u32_range(param_val, 0UL, DPDU_ADDR_MODE_29B_MIXED, &cll->addressing_mode);
            if (status == PDU_STATUS_NOERROR && cll->state == DPDU_CLL_STATE_ONLINE) {
                apply_cll_filter_binding(cll);
            }
            break;

        case CP_CAN_PHYS_REQ_ID:
            if (!validate_wire_can_id_nonzero(param_val)) {
                status = PDU_ERR_INVALID_PARAMETERS;
            } else {
                cll->can_phys_req_id = param_val;
                if (cll->state == DPDU_CLL_STATE_ONLINE) {
                    apply_cll_filter_binding(cll);
                }
            }
            break;

        case CP_CAN_FUNC_REQ_ID:
            if (!validate_wire_can_id_nonzero(param_val)) {
                status = PDU_ERR_INVALID_PARAMETERS;
            } else {
                cll->can_func_req_id = param_val;
            }
            break;

        case CP_CAN_RESP_USDT_ID:
            if (!validate_wire_can_id_nonzero(param_val)) {
                status = PDU_ERR_INVALID_PARAMETERS;
            } else {
                cll->can_resp_id = param_val;
                if (cll->state == DPDU_CLL_STATE_ONLINE) {
                    apply_cll_filter_binding(cll);
                }
            }
            break;

        case CP_CAN_FILLER_BYTE_HANDLING:
            status = set_u32_range(param_val, 0UL, 1UL, &cll->can_filler_handling);
            break;
        case CP_CAN_FILLER_BYTE:
            status = set_u32_range(param_val, 0UL, 0xFFUL, &cll->can_filler_byte);
            break;
        case CP_CAN_PHYS_REQ_EXT_ADDR:
            status = set_u32_range(param_val, 0UL, 0xFFUL, &cll->can_phys_req_ext_addr);
            break;
        case CP_CAN_RESP_USDT_EXT_ADDR:
            status = set_u32_range(param_val, 0UL, 0xFFUL, &cll->can_resp_ext_addr);
            break;
        case CP_CAN_FUNC_REQ_EXT_ADDR:
            status = set_u32_range(param_val, 0UL, 0xFFUL, &cll->can_func_req_ext_addr);
            break;
        case CP_AS:
            status = set_u32_range(param_val, 5UL, 1000UL, &cll->isotp_n_as_ms);
            break;
        case CP_BS:
            status = set_u32_range(param_val, 10UL, 5000UL, &cll->isotp_n_bs_ms);
            break;
        case CP_CR:
            status = set_u32_range(param_val, 10UL, 5000UL, &cll->isotp_n_cr_ms);
            break;
        case CP_BLOCK_SIZE:
            status = set_u32_range(param_val, 0UL, 0xFFUL, &cll->isotp_bs);
            break;
        case CP_ST_MIN:
            if (!is_valid_stmin(param_val)) {
                status = PDU_ERR_INVALID_PARAMETERS;
            } else {
                cll->isotp_stmin = param_val;
            }
            break;
        case CP_WFT_MAX:
            status = set_u32_range(param_val, 0UL, 0xFFUL, &cll->isotp_wft_max);
            break;
        case CP_BLOCK_SIZE_OVERRIDE:
            if (param_val > 0xFFUL && param_val != DPDU_COMPARAM_OVERRIDE_OFF) {
                status = PDU_ERR_INVALID_PARAMETERS;
            } else {
                cll->isotp_bs_override = param_val;
            }
            break;
        case CP_ST_MIN_OVERRIDE:
            if (param_val > 0xF9UL && param_val != DPDU_COMPARAM_OVERRIDE_OFF) {
                status = PDU_ERR_INVALID_PARAMETERS;
            } else {
                cll->isotp_stmin_override = param_val;
            }
            break;
        case CP_AR:
            status = set_u32_range(param_val, 5UL, 1000UL, &cll->isotp_n_ar_ms);
            break;
        case CP_P2_MAX:
            status = set_u32_range(param_val, 10UL, 5000UL, &cll->p2_max_ms);
            break;
        case CP_P2_STAR:
            status = set_u32_range(param_val, 100UL, 60000UL, &cll->p2_star_ms);
            break;
        case CP_P3_PHYS:
            status = set_u32_range(param_val, 0UL, 5000UL, &cll->p3_phys_ms);
            break;
        case CP_RC78_HANDLING:
            status = set_u32_range(param_val, 0UL, 2UL, &cll->rc78_handling);
            break;
        case CP_RC78_COMPLETION_TIMEOUT:
            status = set_u32_range(param_val, 1000UL, 120000UL, &cll->rc78_completion_timeout_ms);
            break;
        case CP_P3_FUNC:
            status = set_u32_range(param_val, 0UL, 5000UL, &cll->p3_func_ms);
            break;
        case CP_TESTER_PRESENT_HANDLING:
            status = set_u32_range(param_val, 0UL, 1UL, &cll->tp_handling);
            break;
        case CP_TESTER_PRESENT_ADDR_MODE:
            status = set_u32_range(param_val, 0UL, 1UL, &cll->tp_addr_mode);
            break;
        case CP_TESTER_PRESENT_CYCLE_TIME:
            status = set_u32_range(param_val, 100UL, 30000UL, &cll->tp_cycle_time_ms);
            break;
        case CP_TESTER_PRESENT_REQ_RSP:
            status = set_u32_range(param_val, 0UL, 1UL, &cll->tp_req_rsp);
            break;
        case CP_TESTER_PRESENT_MESSAGE:
            if ((param_val & 0xFFUL) > 3UL) {
                status = PDU_ERR_INVALID_PARAMETERS;
            } else {
                cll->tp_message = param_val;
            }
            break;

        default:
            status = PDU_ERR_INVALID_PARAMETERS;
            break;
    }

    dpdu_emit_cmd_ack(send_fn, PDU_CMD_SET_COM_PARAM, cmd->cll_id, cmd->cop_id, status, NULL, 0U);
}

static uint32_t read_vendor_telemetry_comparam(uint16_t param_id)
{
    if (param_id >= CP_BLE_CONN_INTERVAL && param_id <= CP_BLE_BOND_COUNT) {
        ble_link_status_t ls;
        if (ble_nus_get_link_status(&ls) != ESP_OK) {
            return 0UL;
        }
        switch (param_id) {
            case CP_BLE_CONN_INTERVAL:   return (uint32_t)ls.conn_itvl * 1250UL;
            case CP_BLE_CONN_LATENCY:    return (uint32_t)ls.conn_latency;
            case CP_BLE_CONN_TIMEOUT_MS: return (uint32_t)ls.supervision_timeout * 10UL;
            case CP_BLE_ATT_MTU:         return (uint32_t)ls.mtu;
            case CP_BLE_DLE_TX_OCTETS:   return (uint32_t)ls.max_tx_octets;
            case CP_BLE_PHY_TYPE:        return (uint32_t)ls.tx_phy;
            case CP_BLE_IDLE_COUNT:      return ls.idle_entry_count;
            case CP_BLE_WAKE_COUNT:      return ls.active_wake_count;
            case CP_BLE_MAX_BONDS:       return (uint32_t)ls.max_bonds;
            case CP_BLE_BOND_COUNT:      return (uint32_t)ls.bond_count;
            default:                     return 0UL;
        }
    }

    bt_classic_link_status_t bs;
    if (bt_spp_get_link_status(&bs) != ESP_OK) {
        return 0UL;
    }
    switch (param_id) {
        case CP_BTC_RFCOMM_MTU:        return (uint32_t)bs.rfcomm_mtu;
        case CP_BTC_LSTO_MS:           return (uint32_t)bs.lsto_ms;
        case CP_BTC_IN_SNIFF:          return bs.in_sniff_mode ? 1UL : 0UL;
        case CP_BTC_SNIFF_ENTRY_COUNT: return bs.sniff_entry_count;
        case CP_BTC_SNIFF_WAKE_COUNT:  return bs.sniff_wake_count;
        case CP_BTC_BOND_COUNT:        return (uint32_t)bs.bond_count;
        case CP_BTC_MAX_BONDS:         return (uint32_t)bs.max_bonds;
        case CP_BTC_TX_DATA_DROPS:     return bs.tx_data_drops;
        case CP_BTC_TX_OVERRUN_FLAG:   return bs.tx_overrun_flag ? 1UL : 0UL;
        case CP_BTC_ACTIVE_TRANSPORT:  return (uint32_t)bt_dual_mode_get_active_transport();
        default:                       return 0UL;
    }
}

static void handle_get_com_param(
    dpdu_vci_state_t *state,
    const dpdu_frame_t *cmd,
    dpdu_send_pkt_fn_t send_fn)
{
    if (cmd->cll_id > VCI_MAX_CLLS || cmd->length != DPDU_GET_COMPARAM_REQ_LEN) {
        dpdu_emit_cmd_ack(send_fn, PDU_CMD_GET_COM_PARAM, cmd->cll_id, cmd->cop_id,
                          PDU_ERR_INVALID_PARAMETERS, NULL, 0U);
        return;
    }

    uint16_t param_id = read_u16_le(&cmd->payload[0]);

    if (is_vendor_telemetry_comparam(param_id)) {
        uint8_t rsp[6];
        write_u16_le(&rsp[0], param_id);
        write_u32_le(&rsp[2], read_vendor_telemetry_comparam(param_id));
        dpdu_emit_cmd_ack(send_fn, PDU_CMD_GET_COM_PARAM, cmd->cll_id, cmd->cop_id,
                          PDU_STATUS_NOERROR, rsp, sizeof(rsp));
        return;
    }

    if (is_kline_comparam(param_id)) {
        dpdu_emit_cmd_ack(send_fn, PDU_CMD_GET_COM_PARAM, cmd->cll_id, cmd->cop_id,
                          PDU_ERR_FCT_NOT_SUPPORTED, NULL, 0U);
        return;
    }

    dpdu_cll_t *cll = get_cll(state, cmd->cll_id);
    if (cll == NULL || cll->state == DPDU_CLL_STATE_UNCREATED) {
        dpdu_emit_cmd_ack(send_fn, PDU_CMD_GET_COM_PARAM, cmd->cll_id, cmd->cop_id,
                          PDU_ERR_INVALID_PARAMETERS, NULL, 0U);
        return;
    }

    uint32_t val = 0UL;
    switch (param_id) {
        case CP_BAUDRATE:                  val = cll->baudrate_bps;               break;
        case CP_ADDRESSING_MODE:           val = cll->addressing_mode;            break;
        case CP_CAN_PHYS_REQ_ID:           val = cll->can_phys_req_id;            break;
        case CP_CAN_FUNC_REQ_ID:           val = cll->can_func_req_id;            break;
        case CP_CAN_RESP_USDT_ID:          val = cll->can_resp_id;                break;
        case CP_CAN_FILLER_BYTE_HANDLING:  val = cll->can_filler_handling;        break;
        case CP_CAN_FILLER_BYTE:           val = cll->can_filler_byte;            break;
        case CP_CAN_PHYS_REQ_EXT_ADDR:     val = cll->can_phys_req_ext_addr;      break;
        case CP_CAN_RESP_USDT_EXT_ADDR:    val = cll->can_resp_ext_addr;          break;
        case CP_CAN_FUNC_REQ_EXT_ADDR:     val = cll->can_func_req_ext_addr;      break;
        case CP_AS:                        val = cll->isotp_n_as_ms;              break;
        case CP_BS:                        val = cll->isotp_n_bs_ms;              break;
        case CP_CR:                        val = cll->isotp_n_cr_ms;              break;
        case CP_BLOCK_SIZE:                val = cll->isotp_bs;                   break;
        case CP_ST_MIN:                    val = cll->isotp_stmin;                break;
        case CP_WFT_MAX:                   val = cll->isotp_wft_max;              break;
        case CP_BLOCK_SIZE_OVERRIDE:       val = cll->isotp_bs_override;          break;
        case CP_ST_MIN_OVERRIDE:           val = cll->isotp_stmin_override;       break;
        case CP_AR:                        val = cll->isotp_n_ar_ms;              break;
        case CP_P2_MAX:                    val = cll->p2_max_ms;                  break;
        case CP_P2_STAR:                   val = cll->p2_star_ms;                 break;
        case CP_P3_PHYS:                   val = cll->p3_phys_ms;                 break;
        case CP_RC78_HANDLING:             val = cll->rc78_handling;              break;
        case CP_RC78_COMPLETION_TIMEOUT:   val = cll->rc78_completion_timeout_ms; break;
        case CP_P3_FUNC:                   val = cll->p3_func_ms;                 break;
        case CP_TESTER_PRESENT_HANDLING:   val = cll->tp_handling;                break;
        case CP_TESTER_PRESENT_ADDR_MODE:  val = cll->tp_addr_mode;               break;
        case CP_TESTER_PRESENT_CYCLE_TIME: val = cll->tp_cycle_time_ms;           break;
        case CP_TESTER_PRESENT_REQ_RSP:    val = cll->tp_req_rsp;                 break;
        case CP_TESTER_PRESENT_MESSAGE:    val = cll->tp_message;                 break;
        default:
            dpdu_emit_cmd_ack(send_fn, PDU_CMD_GET_COM_PARAM, cmd->cll_id, cmd->cop_id,
                              PDU_ERR_INVALID_PARAMETERS, NULL, 0U);
            return;
    }

    uint8_t rsp[6];
    write_u16_le(&rsp[0], param_id);
    write_u32_le(&rsp[2], val);
    dpdu_emit_cmd_ack(send_fn, PDU_CMD_GET_COM_PARAM, cmd->cll_id, cmd->cop_id,
                      PDU_STATUS_NOERROR, rsp, sizeof(rsp));
}

static void handle_set_filter(
    dpdu_vci_state_t *state,
    const dpdu_frame_t *cmd,
    dpdu_send_pkt_fn_t send_fn)
{
    dpdu_cll_t *cll = get_cll(state, cmd->cll_id);
    if (cll == NULL || cll->state == DPDU_CLL_STATE_UNCREATED || cmd->length != DPDU_SET_FILTER_REQ_LEN) {
        dpdu_emit_cmd_ack(send_fn, PDU_CMD_SET_FILTER, cmd->cll_id, cmd->cop_id,
                          PDU_ERR_INVALID_PARAMETERS, NULL, 0U);
        return;
    }

    uint8_t  slot_num     = cmd->payload[0];
    uint8_t  filter_type  = cmd->payload[1];
    uint32_t mask_wire    = read_u32_le(&cmd->payload[2]);
    uint32_t pattern_wire = read_u32_le(&cmd->payload[6]);

    if (filter_type > PDU_FILTER_TYPE_PASS) {
        dpdu_emit_cmd_ack(send_fn, PDU_CMD_SET_FILTER, cmd->cll_id, cmd->cop_id,
                          PDU_ERR_INVALID_PARAMETERS, NULL, 0U);
        return;
    }

    bool ok = can_hal_filter_set_slot(
        cmd->cll_id,
        slot_num,
        (filter_type == PDU_FILTER_TYPE_PASS),
        mask_wire,
        pattern_wire
    );
    uint8_t status = ok ? PDU_STATUS_NOERROR : PDU_ERR_INVALID_PARAMETERS;
    dpdu_emit_cmd_ack(send_fn, PDU_CMD_SET_FILTER, cmd->cll_id, cmd->cop_id, status, NULL, 0U);
}

static void handle_start_com_primitive(
    dpdu_vci_state_t *state,
    const dpdu_frame_t *cmd,
    dpdu_send_pkt_fn_t send_fn)
{
    if (ota_manager_is_active()) {
        dpdu_emit_cmd_ack(send_fn, PDU_CMD_START_COM_PRIMITIVE, cmd->cll_id, cmd->cop_id,
                          PDU_ERR_CLL_CONNECTED, NULL, 0U);
        return;
    }

    dpdu_cll_t *cll = get_cll(state, cmd->cll_id);
    if (cll == NULL || cll->state != DPDU_CLL_STATE_ONLINE ||
        cmd->cop_id == 0U || cmd->length < (DPDU_START_COP_HDR_LEN + 1U)) {
        dpdu_emit_cmd_ack(send_fn, PDU_CMD_START_COM_PRIMITIVE, cmd->cll_id, cmd->cop_id,
                          PDU_ERR_INVALID_PARAMETERS, NULL, 0U);
        return;
    }

    const uint8_t *cmd_pld       = (cmd->length > DPDU_CMD_INLINE_MAX && cmd->ext_payload != NULL)
                                 ? cmd->ext_payload
                                 : cmd->payload;
    uint8_t        prim_type     = cmd_pld[0];
    uint8_t        num_send      = cmd_pld[1]; /* 0 = Infinite cyclic TX, 1..255 = finite */
    uint8_t        num_recv      = (prim_type == PDU_PRIM_SEND) ? 0U : cmd_pld[2];
    uint16_t       cycle_time_ms = read_u16_le(&cmd_pld[3]);
    uint32_t       wire_can_id   = read_u32_le(&cmd_pld[5]);
    const uint8_t *npdu          = &cmd_pld[DPDU_START_COP_HDR_LEN];
    uint16_t       npdu_len      = (uint16_t)(cmd->length - DPDU_START_COP_HDR_LEN);

    if ((prim_type != PDU_PRIM_SEND && prim_type != PDU_PRIM_SENDRECV) ||
        npdu_len == 0U || npdu_len > VCI_ISOTP_MAX_PDU_LEN) {
        dpdu_emit_cmd_ack(send_fn, PDU_CMD_START_COM_PRIMITIVE, cmd->cll_id, cmd->cop_id,
                          PDU_ERR_INVALID_PARAMETERS, NULL, 0U);
        return;
    }

    uint32_t req_raw_id  = 0UL;
    bool     req_is_extd = false;
    if (wire_can_id != 0UL) {
        if (!dpdu_decode_wire_can_id(wire_can_id, &req_raw_id, &req_is_extd) || req_raw_id == 0UL) {
            dpdu_emit_cmd_ack(send_fn, PDU_CMD_START_COM_PRIMITIVE, cmd->cll_id, cmd->cop_id,
                              PDU_ERR_INVALID_PARAMETERS, NULL, 0U);
            return;
        }
    } else {
        uint32_t def_wire = (num_recv == DPDU_RECV_MULTI_ECU_WINDOW)
                          ? cll->can_func_req_id
                          : cll->can_phys_req_id;
        (void)dpdu_decode_wire_can_id(def_wire, &req_raw_id, &req_is_extd);
    }

    uint8_t          status_code   = PDU_STATUS_NOERROR;
    dpdu_cop_slot_t *admitted_slot = NULL;

    portENTER_CRITICAL(&s_vci_spinlock);
    if (cll->cop_count >= VCI_CLL_COP_QUEUE_DEPTH) {
        status_code = PDU_ERR_COMM_PC_TO_VCI_OVERRUN;
    } else if (npdu_len > DPDU_COP_INLINE_PDU_MAX && state->large_tx_in_use) {
        status_code = PDU_ERR_COMM_PC_TO_VCI_OVERRUN;
    } else {
        dpdu_cop_slot_t *slot  = &cll->cop_queue[cll->cop_tail];
        slot->in_use           = false; /* Enabled after synchronous 0x80 ACK */
        slot->started          = false;
        slot->cancel_requested = false;
        slot->cll_id           = cmd->cll_id;
        slot->cop_id           = cmd->cop_id;
        slot->prim_type        = prim_type;
        slot->num_send_cycles  = num_send;
        slot->num_recv_cycles  = num_recv;
        slot->send_cycles_done = 0U;
        slot->cycle_time_ms    = cycle_time_ms;
        slot->next_cycle_tx_us = 0LL;
        slot->req_can_id       = req_raw_id;
        slot->req_is_extd      = req_is_extd;
        slot->pdu_len          = npdu_len;

        if (npdu_len <= DPDU_COP_INLINE_PDU_MAX) {
            slot->uses_large_tx_buf = false;
            memcpy(slot->pdu, npdu, npdu_len);
        } else {
            slot->uses_large_tx_buf = true;
            state->large_tx_in_use  = true;
            memmove(isotp_mf_pool_get_large_tx_buf(), npdu, npdu_len);
        }

        cll->cop_tail = (uint8_t)((cll->cop_tail + 1U) % VCI_CLL_COP_QUEUE_DEPTH);
        admitted_slot = slot;
    }
    portEXIT_CRITICAL(&s_vci_spinlock);

    dpdu_emit_cmd_ack(send_fn, PDU_CMD_START_COM_PRIMITIVE, cmd->cll_id, cmd->cop_id,
                      status_code, NULL, 0U);

    if (admitted_slot != NULL) {
        portENTER_CRITICAL(&s_vci_spinlock);
        if (cll->state == DPDU_CLL_STATE_ONLINE) {
            admitted_slot->in_use = true;
            cll->cop_count++;
        } else if (admitted_slot->uses_large_tx_buf) {
            state->large_tx_in_use = false;
        }
        portEXIT_CRITICAL(&s_vci_spinlock);
    }
}

static void handle_cancel_com_primitive(
    dpdu_vci_state_t *state,
    const dpdu_frame_t *cmd,
    dpdu_send_pkt_fn_t send_fn)
{
    dpdu_cll_t *cll = get_cll(state, cmd->cll_id);
    if (cll == NULL || cll->state == DPDU_CLL_STATE_UNCREATED ||
        cmd->cop_id == 0U || cmd->length != 0U) {
        dpdu_emit_cmd_ack(send_fn, PDU_CMD_CANCEL_COM_PRIMITIVE, cmd->cll_id, cmd->cop_id,
                          PDU_ERR_INVALID_PARAMETERS, NULL, 0U);
        return;
    }

    portENTER_CRITICAL(&s_vci_spinlock);
    for (uint8_t s = 0U; s < VCI_CLL_COP_QUEUE_DEPTH; s++) {
        dpdu_cop_slot_t *slot = &cll->cop_queue[s];
        if (slot->in_use && (cmd->cop_id == DPDU_CANCEL_ALL_COP_ID || slot->cop_id == cmd->cop_id)) {
            slot->cancel_requested = true;
        }
    }
    portEXIT_CRITICAL(&s_vci_spinlock);

    dpdu_emit_cmd_ack(send_fn, PDU_CMD_CANCEL_COM_PRIMITIVE, cmd->cll_id, cmd->cop_id,
                      PDU_STATUS_NOERROR, NULL, 0U);
}

void dpdu_engine_handle_host_cmd(
    dpdu_vci_state_t *state,
    const dpdu_frame_t *cmd,
    dpdu_send_pkt_fn_t send_fn,
    bool from_wireless)
{
    if (state == NULL || cmd == NULL) {
        return;
    }

    state->rx_cmd_count++;

    switch (cmd->msg_type) {
        case PDU_CMD_MOD_GET_VERSION:
            handle_mod_get_version(cmd, send_fn);
            return;

        case PDU_CMD_MOD_IOCTL:
            handle_mod_ioctl(state, cmd, send_fn);
            return;

        case PDU_CMD_AUTH_START:
        case PDU_CMD_AUTH_CHECK:
            dpdu_emit_cmd_ack(send_fn, cmd->msg_type, cmd->cll_id, cmd->cop_id,
                              PDU_ERR_FCT_NOT_SUPPORTED, NULL, 0U);
            return;

        case PDU_CMD_GET_STATUS:
            handle_get_status(state, cmd, send_fn);
            return;

        case PDU_CMD_CLL_CREATE:
            handle_cll_create(state, cmd, send_fn);
            return;

        case PDU_CMD_CLL_CONNECT:
            handle_cll_connect(state, cmd, send_fn);
            return;

        case PDU_CMD_CLL_DISCONNECT:
            handle_cll_disconnect(state, cmd, send_fn);
            return;

        case PDU_CMD_CLL_DESTROY:
            handle_cll_destroy(state, cmd, send_fn);
            return;

        case PDU_CMD_SET_COM_PARAM:
            handle_set_com_param(state, cmd, send_fn);
            return;

        case PDU_CMD_SET_FILTER:
            handle_set_filter(state, cmd, send_fn);
            return;

        case PDU_CMD_GET_COM_PARAM:
            handle_get_com_param(state, cmd, send_fn);
            return;

        case PDU_CMD_START_COM_PRIMITIVE:
            handle_start_com_primitive(state, cmd, send_fn);
            return;

        case PDU_CMD_CANCEL_COM_PRIMITIVE:
            handle_cancel_com_primitive(state, cmd, send_fn);
            return;

        case PDU_CMD_FOTA_BEGIN:
        case PDU_CMD_FOTA_DATA:
        case PDU_CMD_FOTA_VERIFY:
        case PDU_CMD_FOTA_ABORT:
            ota_manager_handle_cmd(state, cmd, send_fn, from_wireless);
            return;

        default:
            dpdu_emit_cmd_ack(send_fn, cmd->msg_type, cmd->cll_id, cmd->cop_id,
                              PDU_ERR_FCT_NOT_SUPPORTED, NULL, 0U);
            return;
    }
}

static void pop_cll_head_cop(dpdu_vci_state_t *state, dpdu_cll_t *cll)
{
    portENTER_CRITICAL(&s_vci_spinlock);
    if (cll->cop_count > 0U) {
        dpdu_cop_slot_t *slot = &cll->cop_queue[cll->cop_head];
        if (slot->uses_large_tx_buf) {
            state->large_tx_in_use = false;
        }
        memset(slot, 0, sizeof(*slot));
        cll->cop_head = (uint8_t)((cll->cop_head + 1U) % VCI_CLL_COP_QUEUE_DEPTH);
        cll->cop_count--;
    }
    portEXIT_CRITICAL(&s_vci_spinlock);
}

static bool is_cop_cancelled(const dpdu_cll_t *cll, const dpdu_cop_slot_t *slot)
{
    return (cll->state != DPDU_CLL_STATE_ONLINE || !slot->in_use || slot->cancel_requested);
}

static bool is_matching_service_response(uint8_t req_sid, const uint8_t *rx_pdu, uint16_t rx_len)
{
    if (rx_pdu == NULL || rx_len == 0U) {
        return false;
    }
    if (rx_pdu[0] == (uint8_t)(req_sid + 0x40U)) {
        return true;
    }
    if (rx_len >= 3U && rx_pdu[0] == 0x7FU && rx_pdu[1] == req_sid) {
        return true;
    }
    return false;
}

static bool is_functional_request(const dpdu_cll_t *cll, uint32_t req_raw, bool req_extd)
{
    uint32_t func_raw  = 0UL;
    bool     func_extd = false;
    (void)dpdu_decode_wire_can_id(cll->can_func_req_id, &func_raw, &func_extd);

    if (req_extd == func_extd && req_raw == func_raw) {
        return true;
    }
    if (!req_extd && req_raw == 0x000007DFUL) {
        return true;
    }
    if (req_extd && req_raw == 0x18DB33F1UL) {
        return true;
    }
    return false;
}

static void update_cll_p3_deadline(dpdu_cll_t *cll, bool is_func, int64_t ref_time_us)
{
    uint32_t p3_ms = is_func ? cll->p3_func_ms : cll->p3_phys_ms;
    cll->next_allowed_tx_us = ref_time_us + ((int64_t)p3_ms * 1000LL);
}

static void complete_or_reschedule_cop(
    dpdu_vci_state_t *state,
    dpdu_cll_t *cll,
    dpdu_cop_slot_t *slot,
    dpdu_send_pkt_fn_t send_fn)
{
    uint8_t cll_id = cll->cll_id;
    uint8_t cop_id = slot->cop_id;
    bool is_infinite = (slot->num_send_cycles == 0U);

    if (!is_infinite) {
        slot->send_cycles_done++;
        if (slot->send_cycles_done >= slot->num_send_cycles) {
            pop_cll_head_cop(state, cll);
            emit_it_status(send_fn, cll_id, cop_id, PDU_COPST_FINISHED);
            return;
        }
    }
    slot->next_cycle_tx_us = esp_timer_get_time() + ((int64_t)slot->cycle_time_ms * 1000LL);
}

static void execute_one_cop_cycle(
    dpdu_vci_state_t *state,
    dpdu_cll_t *cll,
    dpdu_cop_slot_t *slot,
    dpdu_send_pkt_fn_t send_fn)
{
    uint8_t        cll_id      = cll->cll_id;
    uint8_t        cop_id      = slot->cop_id;
    uint32_t       req_raw     = slot->req_can_id;
    bool           req_extd    = slot->req_is_extd;
    const uint8_t *tx_pdu      = slot->uses_large_tx_buf ? isotp_mf_pool_get_large_tx_buf() : slot->pdu;
    uint16_t       pdu_len     = slot->pdu_len;
    uint8_t        req_sid     = tx_pdu[0];

    uint32_t resp_raw  = 0UL;
    bool     resp_extd = false;
    (void)dpdu_decode_wire_can_id(cll->can_resp_id, &resp_raw, &resp_extd);

    bool is_func = is_functional_request(cll, req_raw, req_extd) ||
                   (slot->num_recv_cycles == DPDU_RECV_MULTI_ECU_WINDOW);

    isotp_config_t isotp_cfg = {
        .cll_id               = cll_id,
        .can_req_id           = req_raw,
        .req_is_extd          = req_extd,
        .can_resp_id          = resp_raw,
        .resp_is_extd         = resp_extd,
        .is_functional_req    = is_func,
        .can_filler_byte      = (uint8_t)(cll->can_filler_byte & 0xFFU),
        .filler_byte_handling = (uint8_t)(cll->can_filler_handling & 0x01U),
        .fc_bs                = (uint8_t)(cll->isotp_bs & 0xFFU),
        .fc_stmin             = (uint8_t)(cll->isotp_stmin & 0xFFU),
        .n_bs_ms              = cll->isotp_n_bs_ms,
        .n_cr_ms              = cll->isotp_n_cr_ms,
    };

    uint32_t phys_raw  = 0UL;
    bool     phys_extd = false;
    (void)dpdu_decode_wire_can_id(cll->can_phys_req_id, &phys_raw, &phys_extd);
    if (req_raw != phys_raw || req_extd != phys_extd) {
        can_hal_filter_set_cll_binding(cll_id, req_raw, req_extd, resp_raw, resp_extd,
                                       (uint8_t)cll->addressing_mode);
    }

    if (!slot->started) {
        slot->started = true;
        emit_it_status(send_fn, cll_id, cop_id, PDU_COPST_EXECUTING);
    }

    vci_can_frame_t stale;
    while (can_hal_recv(&stale, 0) == ESP_OK) {
    }
    led_status_pulse_activity();

    int64_t tx_start_us = esp_timer_get_time();
    esp_err_t tx_err = isotp_send_pdu(&isotp_cfg, tx_pdu, pdu_len);
    if (tx_err != ESP_OK) {
        uint16_t err_code;
        uint16_t sub_code;
        if (can_hal_get_state() != CAN_BUS_STATE_ONLINE_NORMAL) {
            err_code = PDU_ERR_EVT_PROT_ERR;
            sub_code = PDU_SUB_CAN_BUS_OFF;
        } else if (tx_err == ESP_ERR_TIMEOUT) {
            err_code = PDU_ERR_EVT_RX_TIMEOUT;
            sub_code = PDU_SUB_CAN_N_BS;
        } else {
            err_code = PDU_ERR_EVT_PROT_ERR;
            sub_code = PDU_SUB_CAN_N_AS;
        }
        emit_it_error(send_fn, cll_id, cop_id, err_code, sub_code);
        pop_cll_head_cop(state, cll);
        emit_it_status(send_fn, cll_id, cop_id, PDU_COPST_FINISHED);
        return;
    }

    if (slot->num_recv_cycles == 0U) {
        update_cll_p3_deadline(cll, is_func, is_func ? tx_start_us : esp_timer_get_time());
        complete_or_reschedule_cop(state, cll, slot, send_fn);
        return;
    }

    isotp_rx_ctx_t rx_ctx;
    isotp_rx_init(&rx_ctx, cll->sf_rx_buf);

    uint32_t p2_ms      = (cll->p2_max_ms > 0UL)     ? cll->p2_max_ms     : CP_DEF_P2_MAX_MS;
    uint32_t p2_star_ms = (cll->p2_star_ms > 0UL)    ? cll->p2_star_ms    : CP_DEF_P2_STAR_MS;
    uint32_t n_cr_ms    = (cll->isotp_n_cr_ms > 0UL) ? cll->isotp_n_cr_ms : CP_DEF_CR_MS;

    int64_t deadline_us = tx_start_us + ((int64_t)p2_ms * 1000LL);
    uint8_t recv_count  = 0U;

    while (esp_timer_get_time() < deadline_us) {
        dpdu_engine_poll_bus(state, send_fn);

        if (is_cop_cancelled(cll, slot)) {
            isotp_rx_release(&rx_ctx);
            pop_cll_head_cop(state, cll);
            emit_it_status(send_fn, cll_id, cop_id, PDU_COPST_CANCELLED);
            return;
        }

        int64_t rem_us = deadline_us - esp_timer_get_time();
        uint32_t wait_ms = (uint32_t)((rem_us + 999LL) / 1000LL);
        if (wait_ms > 5U) {
            wait_ms = 5U;
        } else if (wait_ms == 0U) {
            wait_ms = 1U;
        }

        vci_can_frame_t rx_frame;
        if (can_hal_recv(&rx_frame, wait_ms) != ESP_OK) {
            continue;
        }

        isotp_rx_status_t rx_st = isotp_rx_feed_frame(&rx_ctx, &rx_frame, &isotp_cfg);

        if (rx_st == ISOTP_RX_IN_PROGRESS) {
            deadline_us = esp_timer_get_time() + ((int64_t)n_cr_ms * 1000LL);
            continue;
        }

        if (rx_st == ISOTP_RX_ERR_SEQ ||
            rx_st == ISOTP_RX_ERR_OVERFLOW_DL ||
            rx_st == ISOTP_RX_ERR_OVERFLOW_CH ||
            rx_st == ISOTP_RX_ERR_FC_TX) {
            uint16_t sub_code = PDU_SUB_NONE;
            if (rx_st == ISOTP_RX_ERR_SEQ) {
                sub_code = PDU_SUB_CAN_WRONG_SN;
            } else if (rx_st == ISOTP_RX_ERR_OVERFLOW_DL) {
                sub_code = PDU_SUB_CAN_RX_OVFLW_DL;
            } else if (rx_st == ISOTP_RX_ERR_OVERFLOW_CH) {
                sub_code = PDU_SUB_CAN_RX_OVFLW_CH;
            } else {
                sub_code = (can_hal_get_state() != CAN_BUS_STATE_ONLINE_NORMAL)
                         ? PDU_SUB_CAN_BUS_OFF
                         : PDU_SUB_CAN_N_AS;
            }
            isotp_rx_release(&rx_ctx);
            update_cll_p3_deadline(cll, is_func, esp_timer_get_time());
            emit_it_error(send_fn, cll_id, cop_id, PDU_ERR_EVT_PROT_ERR, sub_code);
            pop_cll_head_cop(state, cll);
            emit_it_status(send_fn, cll_id, cop_id, PDU_COPST_FINISHED);
            return;
        }

        if (rx_st == ISOTP_RX_COMPLETE) {
            const uint8_t *pdu_ptr = rx_ctx.completed_pdu;
            uint16_t       rx_len  = rx_ctx.total_len;

            if (!is_matching_service_response(req_sid, pdu_ptr, rx_len)) {
                isotp_rx_release(&rx_ctx);
                continue;
            }

            if (rx_len >= 3U && pdu_ptr[0] == 0x7FU && pdu_ptr[1] == req_sid && pdu_ptr[2] == 0x78U) {
                isotp_rx_release(&rx_ctx);
                deadline_us = esp_timer_get_time() + ((int64_t)p2_star_ms * 1000LL);
                continue;
            }

            uint32_t rx_ts_us      = dpdu_timestamp_us();
            uint32_t rx_wire_id    = dpdu_encode_wire_can_id(rx_ctx.rx_can_id, rx_ctx.rx_is_extd);
            emit_it_result(send_fn, cll_id, cop_id, rx_ts_us, rx_wire_id, 0U, pdu_ptr, rx_len);
            isotp_rx_release(&rx_ctx);
            recv_count++;

            if (recv_count >= slot->num_recv_cycles) {
                update_cll_p3_deadline(cll, is_func, is_func ? tx_start_us : esp_timer_get_time());
                complete_or_reschedule_cop(state, cll, slot, send_fn);
                return;
            }
        }
    }

    if (recv_count > 0U && !rx_ctx.in_progress) {
        isotp_rx_release(&rx_ctx);
        update_cll_p3_deadline(cll, is_func, is_func ? tx_start_us : esp_timer_get_time());
        complete_or_reschedule_cop(state, cll, slot, send_fn);
        return;
    }

    bool was_mf_in_progress = rx_ctx.in_progress;
    isotp_rx_release(&rx_ctx);
    update_cll_p3_deadline(cll, is_func, is_func ? tx_start_us : esp_timer_get_time());
    emit_it_error(
        send_fn,
        cll_id,
        cop_id,
        PDU_ERR_EVT_RX_TIMEOUT,
        was_mf_in_progress ? PDU_SUB_CAN_N_CR : PDU_SUB_NONE
    );
    pop_cll_head_cop(state, cll);
    emit_it_status(send_fn, cll_id, cop_id, PDU_COPST_FINISHED);
}

void dpdu_engine_poll_bus(
    dpdu_vci_state_t *state,
    dpdu_send_pkt_fn_t send_fn)
{
    (void)state;
    can_hal_poll();
    if (can_hal_consume_bus_off_event()) {
        emit_it_error(send_fn, 0U, 0U, PDU_ERR_EVT_PROT_ERR, PDU_SUB_CAN_BUS_OFF);
    }
}

bool dpdu_engine_step_round_robin(
    dpdu_vci_state_t *state,
    dpdu_send_pkt_fn_t send_fn)
{
    if (state == NULL) {
        return false;
    }

    /* 1. Immediately drain any cancelled ComPrimitives across all 8 CLLs */
    for (uint8_t c = 0U; c < VCI_MAX_CLLS; c++) {
        dpdu_cll_t *cll = &state->clls[c];
        while (cll->cop_count > 0U) {
            dpdu_cop_slot_t *head = &cll->cop_queue[cll->cop_head];
            if (!head->cancel_requested) {
                break;
            }
            uint8_t cll_id = cll->cll_id;
            uint8_t cop_id = head->cop_id;
            pop_cll_head_cop(state, cll);
            emit_it_status(send_fn, cll_id, cop_id, PDU_COPST_CANCELLED);
        }

        if (cll->cop_count > 1U) {
            portENTER_CRITICAL(&s_vci_spinlock);
            dpdu_cop_slot_t compacted[VCI_CLL_COP_QUEUE_DEPTH];
            uint8_t         compacted_cnt = 0U;
            uint8_t         cancelled_ids[VCI_CLL_COP_QUEUE_DEPTH];
            uint8_t         cancelled_cnt = 0U;

            for (uint8_t i = 0U; i < cll->cop_count; i++) {
                uint8_t idx = (uint8_t)((cll->cop_head + i) % VCI_CLL_COP_QUEUE_DEPTH);
                dpdu_cop_slot_t *slot = &cll->cop_queue[idx];
                if (slot->cancel_requested) {
                    if (slot->uses_large_tx_buf) {
                        state->large_tx_in_use = false;
                    }
                    cancelled_ids[cancelled_cnt++] = slot->cop_id;
                } else {
                    compacted[compacted_cnt++] = *slot;
                }
            }
            if (cancelled_cnt > 0U) {
                memset(cll->cop_queue, 0, sizeof(cll->cop_queue));
                for (uint8_t i = 0U; i < compacted_cnt; i++) {
                    cll->cop_queue[i] = compacted[i];
                }
                cll->cop_head  = 0U;
                cll->cop_tail  = (uint8_t)(compacted_cnt % VCI_CLL_COP_QUEUE_DEPTH);
                cll->cop_count = compacted_cnt;
            }
            portEXIT_CRITICAL(&s_vci_spinlock);

            for (uint8_t i = 0U; i < cancelled_cnt; i++) {
                emit_it_status(send_fn, cll->cll_id, cancelled_ids[i], PDU_COPST_CANCELLED);
            }
        }
    }

    /* 2. Step Round-Robin across the 8 CLLs to execute the next ready ComPrimitive */
    int64_t now_us = esp_timer_get_time();
    for (uint8_t attempt = 0U; attempt < VCI_MAX_CLLS; attempt++) {
        uint8_t idx = state->rr_cll_idx;
        state->rr_cll_idx = (uint8_t)((state->rr_cll_idx + 1U) % VCI_MAX_CLLS);

        dpdu_cll_t *cll = &state->clls[idx];
        if (cll->state != DPDU_CLL_STATE_ONLINE || cll->cop_count == 0U) {
            continue;
        }

        dpdu_cop_slot_t *head = &cll->cop_queue[cll->cop_head];
        if (!head->in_use) {
            continue;
        }

        if (now_us < head->next_cycle_tx_us || now_us < cll->next_allowed_tx_us) {
            continue;
        }

        uint32_t cop_req_raw  = head->req_can_id;
        bool     cop_req_extd = head->req_is_extd;
        execute_one_cop_cycle(state, cll, head, send_fn);

        if (cll->state == DPDU_CLL_STATE_ONLINE) {
            uint32_t phys_raw  = 0UL;
            bool     phys_extd = false;
            (void)dpdu_decode_wire_can_id(cll->can_phys_req_id, &phys_raw, &phys_extd);
            if (cop_req_raw != phys_raw || cop_req_extd != phys_extd) {
                apply_cll_filter_binding(cll);
            }
        }
        return true;
    }

    return false;
}
