/**
 * @file isotp.h
 * @brief Layer 3: ISO 15765-2 (ISO-TP) Transport Layer with 3x 4,095B Multi-Frame RX Pool,
 *        per-CLL 8B Single-Frame Buffer, explicit IDE propagation, and 100 us STmin resolution.
 */

#ifndef ISOTP_H
#define ISOTP_H

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>
#include "esp_err.h"
#include "can_hal.h"
#include "vci_config.h"

#define ISOTP_MAX_PDU_LEN       VCI_ISOTP_MAX_PDU_LEN   /* 4095 bytes */

typedef enum {
    ISOTP_RX_IGNORED = 0,       /* CAN ID or DLC not matching */
    ISOTP_RX_IN_PROGRESS,       /* FF or intermediate CF processed; wait for next CF within CP_Cr */
    ISOTP_RX_COMPLETE,          /* Complete SF (in CLL 8B buf) or Multi-Frame (in 4095B pool) ready */
    ISOTP_RX_ERR_SEQ,           /* CF sequence number mismatch */
    ISOTP_RX_ERR_OVERFLOW_DL,   /* FF length > 4095B (ICD subcode 0x0005 CAN_RX_OVFLW_DL) */
    ISOTP_RX_ERR_OVERFLOW_CH,   /* All 3 MF buffers busy (ICD subcode 0x0006 CAN_RX_OVFLW_CH) */
    ISOTP_RX_ERR_FC_TX,         /* Failed to transmit Flow Control frame */
} isotp_rx_status_t;

/**
 * @brief Shared 4,095-byte Multi-Frame RX assembly buffer from the 3-buffer pool.
 */
typedef struct {
    bool     in_use;
    uint8_t  owner_cll_id;
    uint32_t rx_can_id;
    bool     rx_is_extd;
    uint32_t fc_tx_id;
    bool     fc_tx_is_extd;
    uint16_t total_len;
    uint16_t offset;
    uint8_t  next_sn;
    uint8_t  bs_counter;
    uint8_t  result_hdr_pad[9]; /* 9B headroom for in-place 0x81 PDU_IT_RESULT header */
    uint8_t  data[ISOTP_MAX_PDU_LEN];
} isotp_mf_buf_t;

/**
 * @brief ISO-TP configuration populated from the active CLL ComParam table.
 */
typedef struct {
    uint8_t  cll_id;                /* Target CLL_ID (1..8) */
    uint32_t can_req_id;            /* Raw 11-bit/29-bit outgoing Tester CAN ID */
    bool     req_is_extd;           /* Explicit IDE flag for outgoing TX frames */
    uint32_t can_resp_id;           /* Raw 11-bit/29-bit expected ECU Response CAN ID */
    bool     resp_is_extd;          /* Explicit IDE flag for expected RX frames */
    bool     is_functional_req;     /* True when using functional addressing */
    uint8_t  can_filler_byte;       /* CP_CanFillerByte */
    uint8_t  filler_byte_handling;  /* CP_CanFillerByteHandling (0=variable DLC, 1=padded DLC=8) */
    uint8_t  fc_bs;                 /* CP_BlockSize */
    uint8_t  fc_stmin;              /* CP_StMin (0..127 ms or 0xF1..0xF9 = 100..900 us) */
    uint32_t n_bs_ms;               /* CP_Bs */
    uint32_t n_cr_ms;               /* CP_Cr */
} isotp_config_t;

/**
 * @brief Per-transaction ISO-TP RX state binding a CLL's 8B SF buffer and the 3x 4,095B MF pool.
 */
typedef struct {
    uint8_t        *cll_sf_buf;     /* Pointer to the CLL's dedicated 8-byte Single-Frame buffer */
    isotp_mf_buf_t *active_mf;      /* Active 4,095B pool slot if a Multi-Frame transfer is in progress */
    bool            in_progress;    /* True while waiting for Consecutive Frames */
    uint32_t        rx_can_id;      /* Raw CAN ID of the completed or in-progress response */
    bool            rx_is_extd;     /* Explicit IDE flag of the completed or in-progress response */
    uint16_t        total_len;      /* Completed N-PDU length (1..7 for SF, 8..4095 for MF) */
    const uint8_t  *completed_pdu;  /* Points to cll_sf_buf (for SF) or active_mf->data (for MF) */
} isotp_rx_ctx_t;

void isotp_mf_pool_reset_all(void);
uint8_t *isotp_mf_pool_get_large_tx_buf(void);
void isotp_mf_pool_release_cll(uint8_t cll_id);
void isotp_rx_init(isotp_rx_ctx_t *ctx, uint8_t *cll_sf_buf);
void isotp_rx_release(isotp_rx_ctx_t *ctx);
uint32_t isotp_stmin_to_us(uint8_t stmin);

esp_err_t isotp_send_pdu(
    const isotp_config_t *cfg,
    const uint8_t *pdu,
    uint16_t pdu_len
);

isotp_rx_status_t isotp_rx_feed_frame(
    isotp_rx_ctx_t *ctx,
    const vci_can_frame_t *frame,
    const isotp_config_t *cfg
);

#endif /* ISOTP_H */
