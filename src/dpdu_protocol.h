/**
 * @file dpdu_protocol.h
 * @brief Host-VCI ICD v1.1 Binary Wire Protocol, 8-CLL 3-State Lifecycle FSM, 4-Slot Queues,
 *        Round-Robin Arbitration, IOCTLs, Universal Bit-31 IDE Codec, and 1 us Hardware Timestamps.
 */

#ifndef DPDU_PROTOCOL_H
#define DPDU_PROTOCOL_H

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>
#include "vci_config.h"

/* Wire Framing Constants (ICD v1.1 Section 1):
 * [ SOF (2B: 0xAA55) | Msg_Type (1B) | CLL_ID (1B) | COP_ID (1B) | Status (1B) | Payload_Len (2B) | Payload (0..4104B) | CRC16-CCITT (2B) ]
 */
#define DPDU_SOF_WORD                       0xAA55U
#define DPDU_SOF_BYTE_0                     0x55U   /* Little-endian LSB of 0xAA55 */
#define DPDU_SOF_BYTE_1                     0xAAU   /* Little-endian MSB of 0xAA55 */
#define DPDU_HEADER_SIZE                    8U
#define DPDU_CRC_SIZE                       2U
#define DPDU_MAX_PAYLOAD                    VCI_MAX_PACKET_PAYLOAD /* 4104 bytes */
#define DPDU_COP_INLINE_PDU_MAX             64U     /* Inline TX PDU storage per queued COP slot */
#define DPDU_CMD_INLINE_MAX                 (9U + DPDU_COP_INLINE_PDU_MAX) /* 73B inline parser buffer */
#define DPDU_ACK_MAX_DATA_LEN               64U     /* ICD v1.1: 0..64B Opt_Return_Data after Echo_Msg_Type */

/* Universal Bit-31 CAN IDE Encoding Constants (ICD v1.1 Section 1) */
#define DPDU_CAN_IDE_FLAG                   0x80000000UL
#define DPDU_CAN_STD_ID_MASK                0x000007FFUL
#define DPDU_CAN_EXT_ID_MASK                0x1FFFFFFFUL

/* Host -> VCI Command Msg_Types (ICD v1.1 Section 2) */
typedef enum {
    PDU_CMD_MOD_GET_VERSION                 = 0x01, /* CLL=0x00, COP=0x00, 0B -> 40B ACK */
    PDU_CMD_MOD_IOCTL                       = 0x02, /* CLL=0x00|01..08, COP=0x00, [IoCtl_ID(2B)|Opt] */
    PDU_CMD_AUTH_START                      = 0x03, /* Deferred Feature 5 -> 0x01 NACK */
    PDU_CMD_AUTH_CHECK                      = 0x04, /* Deferred Feature 5 -> 0x01 NACK */
    PDU_CMD_GET_STATUS                      = 0x05, /* CLL=0x00..0x08, COP=0x00..0xFF, 0B -> 7B ACK */
    PDU_CMD_CLL_CREATE                      = 0x10, /* CLL=0x01..0x08, [Protocol_ID(1B)] */
    PDU_CMD_CLL_CONNECT                     = 0x11, /* CLL=0x01..0x08, 0B */
    PDU_CMD_CLL_DISCONNECT                  = 0x12, /* CLL=0x01..0x08, 0B */
    PDU_CMD_CLL_DESTROY                     = 0x13, /* CLL=0x01..0x08, 0B */
    PDU_CMD_SET_COM_PARAM                   = 0x20, /* CLL=0x01..0x08, [Param_ID(2B)|Param_Val(4B)] */
    PDU_CMD_SET_FILTER                      = 0x21, /* CLL=0x01..0x08, [Num(1B)|Type(1B)|Mask(4B)|Pat(4B)] */
    PDU_CMD_GET_COM_PARAM                   = 0x22, /* CLL=0x01..0x08, [Param_ID(2B)] */
    PDU_CMD_START_COM_PRIMITIVE             = 0x30, /* CLL=0x01..0x08, COP=0x01..0xFF, 9B hdr + N-PDU */
    PDU_CMD_CANCEL_COM_PRIMITIVE            = 0x31, /* CLL=0x01..0x08, COP=0x01..0xFF (0xFF=All), 0B */
    PDU_CMD_FOTA_BEGIN                      = 0x70, /* CLL=0x00, [Image_Size(4B)|SVN(2B)] */
    PDU_CMD_FOTA_DATA                       = 0x71, /* CLL=0x00, [Offset(4B)|Chunk(1..1024B)] */
    PDU_CMD_FOTA_VERIFY                     = 0x72, /* CLL=0x00, [ECDSA_Sig(64B)|SHA256(32B)] */
    PDU_CMD_FOTA_ABORT                      = 0x73, /* CLL=0x00, 0B */
} dpdu_cmd_opcode_t;

/* VCI -> Host Packet Msg_Types (0x80..0xFF) */
typedef enum {
    PDU_EVT_CMD_ACK                         = 0x80, /* Synchronous Command ACK/NACK: [Echo(1B)|Data(0..64B)] */
    PDU_IT_RESULT                           = 0x81, /* [RX_Timestamp_us(4B)|RX_CAN_ID|IDE(4B)|Extra_Addr(1B)|N-PDU(1..4095B)] */
    PDU_IT_STATUS                           = 0x82, /* [Event_Timestamp_us(4B)|D-PDU_Status_Code(2B)] */
    PDU_IT_ERROR                            = 0x83, /* [Error_Timestamp_us(4B)|D-PDU_Error_Code(2B)|Vendor_SubCode(2B)] */
} dpdu_evt_opcode_t;

/* Synchronous 0x80 Header Status Codes (ICD v1.1 Section 4) */
typedef enum {
    PDU_STATUS_NOERROR                      = 0x00,
    PDU_ERR_FCT_NOT_SUPPORTED               = 0x01,
    PDU_ERR_INVALID_PARAMETERS              = 0x02,
    PDU_ERR_CLL_CONNECTED                   = 0x03,
    PDU_ERR_COMM_PC_TO_VCI_OVERRUN          = 0x04,
    PDU_ERR_AUTH_REQUIRED                   = 0x05, /* Also FOTA SIG_FAIL */
    PDU_ERR_FOTA_OFFSET                     = 0x06,
    PDU_ERR_FOTA_FLASH                      = 0x07,
    PDU_ERR_AUTH_LOCKED_OUT                 = 0x08,
} dpdu_status_t;

/* CLL Protocol IDs (CLL_CREATE 0x10) */
typedef enum {
    PDU_PROT_OBD_CAN                        = 0x01,
    PDU_PROT_UDS_CAN                        = 0x02,
    PDU_PROT_KWP_KLINE                      = 0x03, /* Deferred Feature 7 -> 0x01 */
    PDU_PROT_ISO9141_KLINE                  = 0x04, /* Deferred Feature 7 -> 0x01 */
    PDU_PROT_KWP_CAN                        = 0x05,
} dpdu_protocol_id_t;

/* ComPrimitive Types (START_COM_PRIMITIVE 0x30, Payload Byte 0) */
typedef enum {
    PDU_PRIM_SEND                           = 0x01,
    PDU_PRIM_SENDRECV                       = 0x02,
} dpdu_prim_type_t;

/* Filter Types (SET_FILTER 0x21, Payload Byte 1) */
typedef enum {
    PDU_FILTER_TYPE_DISABLE                 = 0x00,
    PDU_FILTER_TYPE_PASS                    = 0x01,
} dpdu_filter_type_t;

/* Module IOCTL IDs (MOD_IOCTL 0x02) */
typedef enum {
    PDU_IOCTL_READ_VBATT                    = 0x0001, /* Returns [VBatt_mV: 4B LE] */
    PDU_IOCTL_GET_CABLE_ID                  = 0x0002, /* Returns [Cable_ID: 4B LE] */
    PDU_IOCTL_FAST_INIT                     = 0x0003, /* Deferred Feature 7 -> 0x01 */
    PDU_IOCTL_FIVE_BAUD_INIT                = 0x0004, /* Deferred Feature 7 -> 0x01 */

    /* Vendor CAN Diagnostics & Loopback-Only Verification IOCTLs */
    PDU_IOCTL_GET_CAN_STATE                 = 0xF001, /* Returns 24B CAN bus state, Bus-Off & filter counters */
    PDU_IOCTL_SIM_INJECT_BUS_OFF            = 0xF002, /* Loopback-only: inject simulated Bus-Off fault */
    PDU_IOCTL_SIM_GET_LAST_RX               = 0xF003, /* Loopback-only: returns 12B Virtual ECU last-RX metadata */
    PDU_IOCTL_SIM_INJECT_RX_FRAME           = 0xF004, /* Loopback-only: evaluate or enqueue synthetic CAN RX frame */
    PDU_IOCTL_SET_BUS_MODE                  = 0xF005, /* [mode(1B): 0=SimLoopback, 1=PhysicalCAN] */
} dpdu_ioctl_id_t;

/* 0x82 PDU_IT_STATUS & 0x05 GET_STATUS 16-bit Codes (ICD v1.1 Section 4) */
typedef enum {
    PDU_CLLST_OFFLINE                       = 0x8000,
    PDU_CLLST_ONLINE                        = 0x8001,
    PDU_CLLST_COMM_STARTED                  = 0x8002,
    PDU_COPST_IDLE                          = 0x8010,
    PDU_COPST_EXECUTING                     = 0x8011,
    PDU_COPST_FINISHED                      = 0x8012,
    PDU_COPST_CANCELLED                     = 0x8013,
} dpdu_it_status_code_t;

/* 0x83 PDU_IT_ERROR 16-bit Error Codes (ICD v1.1 Section 4) */
typedef enum {
    PDU_ERR_EVT_RX_TIMEOUT                  = 0x9001,
    PDU_ERR_EVT_RX_ERROR                    = 0x9002,
    PDU_ERR_EVT_PROT_ERR                    = 0x9003,
} dpdu_it_error_code_t;

/* 0x83 PDU_IT_ERROR 16-bit Vendor_SubCode (ICD v1.1 Section 4) */
typedef enum {
    PDU_SUB_NONE                            = 0x0000,
    PDU_SUB_CAN_BUS_OFF                     = 0x0001,
    PDU_SUB_CAN_N_AS                        = 0x0002,
    PDU_SUB_CAN_N_BS                        = 0x0003,
    PDU_SUB_CAN_N_CR                        = 0x0004,
    PDU_SUB_CAN_RX_OVFLW_DL                 = 0x0005,
    PDU_SUB_CAN_RX_OVFLW_CH                 = 0x0006,
    PDU_SUB_CAN_WRONG_SN                    = 0x0007,
    PDU_SUB_KLINE_CS_MISMATCH               = 0x0008,
    PDU_SUB_KLINE_ECHO_COLLISION            = 0x0009,
    PDU_SUB_KLINE_INIT_FAIL                 = 0x000A,
    PDU_SUB_WIRELESS_TX_OVERRUN             = 0x000B,
    PDU_SUB_RC78_COMPLETION_TIMEOUT         = 0x000C,
} dpdu_vendor_err_subcode_t;

/* ISO 22900-2 ComParam IDs (ICD v1.1 Section 3: SET_COM_PARAM 0x20 / GET_COM_PARAM 0x22) */
typedef enum {
    /* Bus / CAN Addressing & Padding */
    CP_BAUDRATE                             = 0x0001, /* Default: 500000 (250000, 500000) */
    CP_ADDRESSING_MODE                      = 0x0002, /* Default: 0 (0..4) */
    CP_CAN_PHYS_REQ_ID                      = 0x0003, /* Default: 0x000007E0 */
    CP_CAN_FUNC_REQ_ID                      = 0x0004, /* Default: 0x000007DF */
    CP_CAN_RESP_USDT_ID                     = 0x0005, /* Default: 0x000007E8 */
    CP_CAN_FILLER_BYTE_HANDLING             = 0x0006, /* Default: 1 (0=Variable DLC, 1=Fixed DLC=8) */
    CP_CAN_FILLER_BYTE                      = 0x0007, /* Default: 0xCC (0x00..0xFF) */
    CP_CAN_PHYS_REQ_EXT_ADDR                = 0x0008, /* Default: 0x00 (Feature 3) */
    CP_CAN_RESP_USDT_EXT_ADDR               = 0x0009, /* Default: 0x00 (Feature 3) */
    CP_CAN_FUNC_REQ_EXT_ADDR                = 0x000A, /* Default: 0x00 (Feature 3) */

    /* ISO 15765-2 Transport Timing & Flow Control */
    CP_AS                                   = 0x0010, /* Default: 25 ms (5..1000) */
    CP_BS                                   = 0x0011, /* Default: 75 ms (10..5000) */
    CP_CR                                   = 0x0012, /* Default: 150 ms (10..5000) */
    CP_BLOCK_SIZE                           = 0x0013, /* Default: 0 (0..255) */
    CP_ST_MIN                               = 0x0014, /* Default: 0x00 (0x00..0x7F, 0xF1..0xF9) */
    CP_WFT_MAX                              = 0x0015, /* Default: 16 (0..255) */
    CP_BLOCK_SIZE_OVERRIDE                  = 0x0016, /* Default: 0xFFFF (0..255 or 0xFFFF) */
    CP_ST_MIN_OVERRIDE                      = 0x0017, /* Default: 0xFFFF (0x00..0xF9 or 0xFFFF) */
    CP_AR                                   = 0x0018, /* Default: 25 ms (5..1000) */

    /* Application Layer P2 / P3 / NRC 0x78 Timing */
    CP_P2_MAX                               = 0x0020, /* Default: 50 ms (10..5000) */
    CP_P2_STAR                              = 0x0021, /* Default: 5000 ms (100..60000) */
    CP_P3_PHYS                              = 0x0022, /* Default: 50 ms (0..5000) */
    CP_RC78_HANDLING                        = 0x0023, /* Default: 2 (0..2) */
    CP_RC78_COMPLETION_TIMEOUT              = 0x0024, /* Default: 25000 ms (1000..120000) */
    CP_P3_FUNC                              = 0x0025, /* Default: 50 ms (0..5000) */

    /* TesterPresent (Feature 4 validate-and-store) */
    CP_TESTER_PRESENT_HANDLING            = 0x0030, /* Default: 0 (0..1) */
    CP_TESTER_PRESENT_ADDR_MODE             = 0x0031, /* Default: 0 (0..1) */
    CP_TESTER_PRESENT_CYCLE_TIME            = 0x0032, /* Default: 2000 ms (100..30000) */
    CP_TESTER_PRESENT_REQ_RSP               = 0x0033, /* Default: 0 (0..1) */
    CP_TESTER_PRESENT_MESSAGE               = 0x0034, /* Default: 0x00803E02 */

    /* K-Line ComParams (Deferred Feature 7 -> 0x01 on CAN CLL) */
    CP_KLINE_FIRST                          = 0x0040,
    CP_KLINE_LAST                           = 0x004B,

    /* Vendor BLE Transport Telemetry (Read-Only) */
    CP_BLE_CONN_INTERVAL                    = 0xF001, /* Connection Interval in us (itvl * 1250) */
    CP_BLE_CONN_LATENCY                     = 0xF002, /* Slave Latency (0 = active, 4 = idle) */
    CP_BLE_CONN_TIMEOUT_MS                  = 0xF003, /* Supervision Timeout in ms (timeout * 10) */
    CP_BLE_ATT_MTU                          = 0xF004, /* Negotiated ATT MTU */
    CP_BLE_DLE_TX_OCTETS                    = 0xF005, /* Negotiated DLE Max TX Octets */
    CP_BLE_PHY_TYPE                         = 0xF006, /* Negotiated PHY (1 = 1M, 2 = 2M) */
    CP_BLE_IDLE_COUNT                       = 0xF007, /* Total transitions into Idle state */
    CP_BLE_WAKE_COUNT                       = 0xF008, /* Total wakeups back to Active state */
    CP_BLE_MAX_BONDS                        = 0xF009, /* Max stored BLE bonds in NVM */
    CP_BLE_BOND_COUNT                       = 0xF00A, /* Active bonded peer count in NVM */

    /* Bluetooth Classic Link Telemetry & SYS-025/026 Diagnostics (Read-Only) */
    CP_BTC_RFCOMM_MTU                       = 0xF011, /* Negotiated RFCOMM MTU in bytes (>= 512) */
    CP_BTC_LSTO_MS                          = 0xF012, /* Configured Link Supervision Timeout in ms */
    CP_BTC_IN_SNIFF                         = 0xF013, /* 1 if in Sniff Mode, 0 if Active */
    CP_BTC_SNIFF_ENTRY_COUNT                = 0xF014, /* Total transitions into Sniff Mode */
    CP_BTC_SNIFF_WAKE_COUNT                 = 0xF015, /* Total wakeups from Sniff Mode to Active */
    CP_BTC_BOND_COUNT                       = 0xF016, /* Active BR/EDR bonded device count (0..4) */
    CP_BTC_MAX_BONDS                        = 0xF017, /* Max BR/EDR LRU bond table size (4) */
    CP_BTC_TX_DATA_DROPS                    = 0xF018, /* SYS-025 FIFO-dropped 0x81 Data packet count */
    CP_BTC_TX_OVERRUN_FLAG                  = 0xF019, /* SYS-025 latched Data TX overrun flag (0/1) */
    CP_BTC_ACTIVE_TRANSPORT                 = 0xF01A, /* 0=None, 1=BT Classic SPP, 2=BLE NUS */
} dpdu_comparam_id_t;

/* CAN Addressing Modes (for CP_ADDRESSING_MODE 0x0002) */
typedef enum {
    DPDU_ADDR_MODE_11B_NORMAL               = 0x00,
    DPDU_ADDR_MODE_29B_NORMAL_FIXED         = 0x01,
    DPDU_ADDR_MODE_11B_EXTENDED             = 0x02,
    DPDU_ADDR_MODE_11B_MIXED                = 0x03,
    DPDU_ADDR_MODE_29B_MIXED                = 0x04,
} dpdu_addr_mode_t;

/* Bus Modes (for MOD_IOCTL 0xF005 SET_BUS_MODE) */
typedef enum {
    VCI_BUS_MODE_SIM_LOOPBACK               = 0x00,
    VCI_BUS_MODE_PHYSICAL_CAN               = 0x01,
} vci_bus_mode_t;

/* Explicit 3-State CLL Lifecycle FSM (ADR-003) */
typedef enum {
    DPDU_CLL_STATE_UNCREATED                = 0,
    DPDU_CLL_STATE_OFFLINE                  = 1,
    DPDU_CLL_STATE_ONLINE                   = 2,
} dpdu_cll_state_t;

/**
 * @brief Parsed App-Device IF Wire Packet Structure:
 *        [ SOF (2B: 0xAA55) | Msg_Type (1B) | CLL_ID (1B) | COP_ID (1B) | Status (1B) | Payload_Len (2B) ]
 */
typedef struct {
    uint8_t  msg_type;
    uint8_t  cll_id;
    uint8_t  cop_id;
    uint8_t  status;
    uint16_t length;
    uint8_t  payload[DPDU_CMD_INLINE_MAX];
    uint8_t *ext_payload; /* Points to shared 4,104B pool buffer when length > DPDU_CMD_INLINE_MAX */
} dpdu_frame_t;

/* Stream Parser State Machine */
typedef enum {
    DPDU_PARSE_STATE_SOF0 = 0,  /* Waiting for 0x55 (LSB of 0xAA55) */
    DPDU_PARSE_STATE_SOF1,      /* Waiting for 0xAA (MSB of 0xAA55) */
    DPDU_PARSE_STATE_HDR,       /* Bytes 2..7 of 8-byte header */
    DPDU_PARSE_STATE_PAYLOAD,   /* 0..4104 payload bytes */
    DPDU_PARSE_STATE_CRC,       /* 2-byte CRC16-CCITT */
} dpdu_parse_state_t;

typedef enum {
    DPDU_PARSE_INCOMPLETE = 0,
    DPDU_PARSE_OK,
    DPDU_PARSE_ERR_CRC,
    DPDU_PARSE_ERR_HDR,
} dpdu_parse_result_t;

typedef struct {
    dpdu_parse_state_t state;
    uint8_t            hdr_buf[DPDU_HEADER_SIZE];
    uint16_t           hdr_idx;
    uint16_t           payload_idx;
    uint8_t            crc_buf[DPDU_CRC_SIZE];
    uint16_t           crc_idx;
    dpdu_frame_t       frame;
} dpdu_rx_parser_t;

/**
 * @brief Queued ComPrimitive Slot (4 slots per CLL in FIFO order).
 */
typedef struct {
    bool     in_use;
    bool     started;               /* True once PDU_COPST_EXECUTING has been emitted */
    bool     cancel_requested;      /* Set out-of-band by CANCEL_COM_PRIMITIVE (0x31) */
    bool     uses_large_tx_buf;     /* True if pdu_len > 64B (uses shared large TX buffer) */
    uint8_t  cll_id;                /* 1..8 */
    uint8_t  cop_id;                /* 1..255 */
    uint8_t  prim_type;             /* PDU_PRIM_SEND (1) or PDU_PRIM_SENDRECV (2) */
    uint8_t  num_send_cycles;       /* 0 = Infinite cyclic TX, 1..255 = finite send cycles */
    uint8_t  num_recv_cycles;       /* 0 = Send-only, 1..254 = expected responses, 0xFF = functional window */
    uint8_t  send_cycles_done;
    uint16_t cycle_time_ms;         /* Delay between periodic send cycles */
    int64_t  next_cycle_tx_us;      /* Next scheduled microsecond timestamp for cyclic TX */
    uint32_t req_can_id;            /* Decoded raw 11-bit/29-bit CAN ID (0 = use CLL ComParam default) */
    bool     req_is_extd;           /* Explicit IDE flag when req_can_id != 0 */
    uint16_t pdu_len;
    uint8_t  pdu[DPDU_COP_INLINE_PDU_MAX];
} dpdu_cop_slot_t;

/**
 * @brief ComLogicalLink (CLL) Context (8 concurrent CLLs supported in RAM).
 */
typedef struct {
    uint8_t          cll_id;                    /* 1..8 */
    dpdu_cll_state_t state;                     /* UNCREATED, OFFLINE, or ONLINE */
    uint8_t          protocol_id;               /* PDU_PROT_OBD_CAN / UDS_CAN / KWP_CAN */

    /* ICD v1.1 CAN & General ComParams (0x0001..0x0034) */
    uint32_t         baudrate_bps;              /* CP_BAUDRATE (0x0001) */
    uint32_t         addressing_mode;           /* CP_ADDRESSING_MODE (0x0002) */
    uint32_t         can_phys_req_id;           /* CP_CAN_PHYS_REQ_ID (0x0003, Bit-31 wire encoded) */
    uint32_t         can_func_req_id;           /* CP_CAN_FUNC_REQ_ID (0x0004, Bit-31 wire encoded) */
    uint32_t         can_resp_id;               /* CP_CAN_RESP_USDT_ID (0x0005, Bit-31 wire encoded) */
    uint32_t         can_filler_handling;       /* CP_CAN_FILLER_BYTE_HANDLING (0x0006) */
    uint32_t         can_filler_byte;           /* CP_CAN_FILLER_BYTE (0x0007) */
    uint32_t         can_phys_req_ext_addr;     /* CP_CAN_PHYS_REQ_EXT_ADDR (0x0008) */
    uint32_t         can_resp_ext_addr;         /* CP_CAN_RESP_USDT_EXT_ADDR (0x0009) */
    uint32_t         can_func_req_ext_addr;     /* CP_CAN_FUNC_REQ_EXT_ADDR (0x000A) */

    uint32_t         isotp_n_as_ms;             /* CP_AS (0x0010) */
    uint32_t         isotp_n_bs_ms;             /* CP_BS (0x0011) */
    uint32_t         isotp_n_cr_ms;             /* CP_CR (0x0012) */
    uint32_t         isotp_bs;                  /* CP_BLOCK_SIZE (0x0013) */
    uint32_t         isotp_stmin;               /* CP_ST_MIN (0x0014) */
    uint32_t         isotp_wft_max;             /* CP_WFT_MAX (0x0015) */
    uint32_t         isotp_bs_override;         /* CP_BLOCK_SIZE_OVERRIDE (0x0016) */
    uint32_t         isotp_stmin_override;      /* CP_ST_MIN_OVERRIDE (0x0017) */
    uint32_t         isotp_n_ar_ms;             /* CP_AR (0x0018) */

    uint32_t         p2_max_ms;                 /* CP_P2_MAX (0x0020) */
    uint32_t         p2_star_ms;                /* CP_P2_STAR (0x0021) */
    uint32_t         p3_phys_ms;                /* CP_P3_PHYS (0x0022) */
    uint32_t         rc78_handling;             /* CP_RC78_HANDLING (0x0023) */
    uint32_t         rc78_completion_timeout_ms;/* CP_RC78_COMPLETION_TIMEOUT (0x0024) */
    uint32_t         p3_func_ms;                /* CP_P3_FUNC (0x0025) */

    uint32_t         tp_handling;               /* CP_TESTER_PRESENT_HANDLING (0x0030) */
    uint32_t         tp_addr_mode;              /* CP_TESTER_PRESENT_ADDR_MODE (0x0031) */
    uint32_t         tp_cycle_time_ms;          /* CP_TESTER_PRESENT_CYCLE_TIME (0x0032) */
    uint32_t         tp_req_rsp;                /* CP_TESTER_PRESENT_REQ_RSP (0x0033) */
    uint32_t         tp_message;                /* CP_TESTER_PRESENT_MESSAGE (0x0034) */

    /* Per-CLL P3 Inter-Request Timing State */
    int64_t          next_allowed_tx_us;

    /* Dedicated 8-Byte Single-Frame (SF) RX Buffer for this CLL */
    uint8_t          sf_rx_buf[VCI_CLL_SF_BUF_SIZE];

    /* 4-Slot ComPrimitive FIFO Ring Queue */
    dpdu_cop_slot_t  cop_queue[VCI_CLL_COP_QUEUE_DEPTH];
    uint8_t          cop_head;
    uint8_t          cop_tail;
    uint8_t          cop_count;
} dpdu_cll_t;

/**
 * @brief Complete VCI Engine State across all 8 CLLs.
 */
typedef struct {
    dpdu_cll_t      clls[VCI_MAX_CLLS];     /* CLL_ID 1..8 -> index 0..7 */
    uint8_t         online_cll_count;       /* Number of CLLs currently ONLINE */
    uint32_t        locked_baudrate_bps;    /* Locked by the first CLL to enter ONLINE */
    uint8_t         bus_mode;               /* VCI_BUS_MODE_PHYSICAL_CAN (default) or SIM_LOOPBACK */
    uint8_t         rr_cll_idx;             /* Round-Robin scheduler index (0..7) */

    /* Shared Large TX Flag for rare Multi-Frame TX requests > 64B (uses s_mf_pool[2]) */
    bool            large_tx_in_use;

    /* Diagnostics Counters */
    uint32_t        rx_cmd_count;
    uint32_t        crc_err_count;
} dpdu_vci_state_t;

/**
 * @brief Callback type for transmitting a framed VCI -> Host packet (0x80, 0x81, 0x82, 0x83).
 */
typedef void (*dpdu_send_pkt_fn_t)(
    uint8_t msg_type,
    uint8_t cll_id,
    uint8_t cop_id,
    uint8_t status,
    const uint8_t *payload,
    uint16_t payload_len
);

/**
 * @brief Return the current hardware timestamp in microseconds (uint32_t).
 */
uint32_t dpdu_timestamp_us(void);

/**
 * @brief Compute CRC-16/CCITT-FALSE (poly=0x1021, init=0xFFFF) over a byte buffer.
 */
uint16_t dpdu_crc16_ccitt(const uint8_t *data, size_t len);

/**
 * @brief Update a running CRC-16/CCITT-FALSE value over an incoming byte chunk.
 */
uint16_t dpdu_crc16_update(uint16_t crc, const uint8_t *data, size_t len);

/**
 * @brief Centralized 0x80 CMD_ACK_NACK Emitter (ADR-001).
 *        Always prepends Echo_Msg_Type (1B) followed by 0..64B of optional return data.
 */
void dpdu_emit_cmd_ack(
    dpdu_send_pkt_fn_t send_fn,
    uint8_t echo_msg_type,
    uint8_t cll_id,
    uint8_t cop_id,
    uint8_t status,
    const uint8_t *data,
    uint16_t data_len
);

/**
 * @brief Decode a wire 32-bit CAN ID with Bit-31 IDE flag (ADR-002).
 *        Rejects non-zero unused upper bits (bits 11..30 for 11-bit; bits 29..30 for 29-bit).
 */
bool dpdu_decode_wire_can_id(uint32_t wire_id, uint32_t *out_raw_id, bool *out_is_extd);

/**
 * @brief Encode a raw 11-bit or 29-bit CAN ID with Bit-31 IDE flag (ADR-002).
 */
uint32_t dpdu_encode_wire_can_id(uint32_t raw_id, bool is_extd);

/**
 * @brief Initialize or reset a stream parser instance.
 */
void dpdu_parser_init(dpdu_rx_parser_t *parser);

/**
 * @brief Feed one byte into the 0xAA55 stream parser.
 */
dpdu_parse_result_t dpdu_parser_feed_byte(dpdu_rx_parser_t *parser, uint8_t byte);

/**
 * @brief Serialize a header + payload into wire bytes (8B header + payload + 2B CRC16 over Msg_Type..Payload).
 */
size_t dpdu_encode_packet(
    uint8_t msg_type,
    uint8_t cll_id,
    uint8_t cop_id,
    uint8_t status,
    const uint8_t *payload,
    uint16_t payload_len,
    uint8_t *out_buf,
    size_t out_max
);

/**
 * @brief Initialize all 8 CLLs (UNCREATED), default ComParams, and Multi-Frame RX buffer pool.
 */
void dpdu_engine_init(dpdu_vci_state_t *state);

/**
 * @brief Autonomously execute internal PDUDestruct (e.g. on wireless disconnect):
 *        halts all cyclic primitives, aborts in-flight ISO-TP, destroys all 8 CLLs, and stops CAN.
 */
void dpdu_engine_destruct_all(dpdu_vci_state_t *state, dpdu_send_pkt_fn_t send_fn, bool emit_events);

/**
 * @brief Handle an incoming Host -> VCI command on Core 0 (synchronous 0x80 ACK/NACK within <= 20 ms).
 */
void dpdu_engine_handle_host_cmd(
    dpdu_vci_state_t *state,
    const dpdu_frame_t *cmd,
    dpdu_send_pkt_fn_t send_fn,
    bool from_wireless
);

/**
 * @brief Poll CAN HAL Bus-Off recovery FSM on Core 1 and emit 0x83 PDU_IT_ERROR on Bus-Off entry.
 */
void dpdu_engine_poll_bus(
    dpdu_vci_state_t *state,
    dpdu_send_pkt_fn_t send_fn
);

/**
 * @brief Execute one Round-Robin arbitration step across the 8 CLLs on Core 1.
 */
bool dpdu_engine_step_round_robin(
    dpdu_vci_state_t *state,
    dpdu_send_pkt_fn_t send_fn
);

#endif /* DPDU_PROTOCOL_H */
