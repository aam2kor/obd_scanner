/**
 * @file vci_config.h
 * @brief Hardware pin definitions, FreeRTOS task parameters, and ISO 22900-2 App-Device IF constants.
 */

#ifndef VCI_CONFIG_H
#define VCI_CONFIG_H

#include "driver/gpio.h"
#include "driver/uart.h"

/* Hardware Pin Mapping */
#define VCI_LED_GPIO                    GPIO_NUM_2
#define VCI_CAN_TX_GPIO                 GPIO_NUM_21
#define VCI_CAN_RX_GPIO                 GPIO_NUM_22

/* Optional CAN Transceiver Standby GPIO (SYS-002 / FR-001)
 * Set to GPIO_NUM_NC on bare dev boards without a physical CAN transceiver.
 * Standard automotive transceivers (TJA1051T/3, MCP2562, SN65HVD230): HIGH = Standby, LOW = Normal.
 */
#define VCI_CAN_STBY_GPIO               GPIO_NUM_NC
#define VCI_CAN_STBY_ACTIVE_HIGH        1U

/* CAN Data-Link Layer Hardening Limits (SYS-008 / SYS-009) */
#define VCI_CAN_MAX_PASS_FILTERS        16U     /* Up to 16 concurrent dynamic PDU_FLT_PASS slots */
#define VCI_CAN_BUS_OFF_BACKOFF_MS      1000UL  /* Mandatory >= 1,000 ms Bus-Off recovery back-off */
#define VCI_CAN_TWAI_RX_QUEUE_LEN       64U     /* Expanded TWAI RX FIFO for 500 kbps burst traffic */
#define VCI_CAN_TWAI_TX_QUEUE_LEN       16U

/* Host UART Configuration */
#define VCI_HOST_UART_NUM           UART_NUM_0
#define VCI_HOST_UART_BAUD          115200
#define VCI_HOST_UART_RX_BUF        2048
#define VCI_HOST_UART_TX_BUF        2048

/* FreeRTOS Core Assignment */
#define VCI_CORE_HOST_IO            0   /* PRO_CPU: BLE / UART Host Comms & Synchronous ACK/NACK */
#define VCI_CORE_REALTIME           1   /* APP_CPU: 8-CLL Round-Robin D-PDU, ISO-TP, CAN TWAI */

/* FreeRTOS Task Priorities */
#define VCI_PRIO_LED_TASK           3
#define VCI_PRIO_HOST_IO_TASK       10
#define VCI_PRIO_VCI_RT_TASK        18
#define VCI_PRIO_ECU_SIM_TASK       19

/* App-Device IF Resource Limits */
#define VCI_MAX_CLLS                8U      /* Up to 8 concurrent ComLogicalLinks (CLL_ID 1..8) */
#define VCI_CLL_COP_QUEUE_DEPTH     4U      /* Up to 4 queued ComPrimitives per CLL */
#define VCI_CLL_SF_BUF_SIZE         8U      /* 1 static 8-byte Single-Frame buffer per CLL */
#define VCI_MF_POOL_COUNT           3U      /* 3x 4,095-byte Multi-Frame RX assembly buffers */
#define VCI_ISOTP_MAX_PDU_LEN       4095U   /* Max standard ISO 15765-2 12-bit FF payload */
#define VCI_MAX_PACKET_PAYLOAD      4104U   /* 9B header (0x30 / 0x81) + 4095B N-PDU */
#define VCI_BLE_RX_RING_SIZE        4096U   /* SPSC lock-free ringbuffer size for wireless RX (BT Classic / BLE / OTA) */
#define VCI_CAN_MAX_DLC             8U      /* Classic CAN maximum data length code in bytes */

/* Wireless Bluetooth FOTA Update Constants (ICD v1.1 0x70..0x73) */
#define VCI_OTA_MAX_CHUNK_SIZE        1024U        /* ICD v1.1 unified chunk cap for BT Classic & BLE */
#define VCI_OTA_ECDSA_SIG_LEN         64U          /* P-256 r||s placeholder (Feature 6) */
#define VCI_OTA_INACTIVITY_TIMEOUT_US 15000000ULL  /* 15-second OTA inactivity abort watchdog */
#define VCI_OTA_REBOOT_DELAY_US       500000ULL    /* 500 ms post-commit ACK flush delay before reboot */
#define VCI_OTA_SHA256_LEN            32U          /* SHA-256 digest length in bytes */

/* Dual-Mode Wireless TX Priority Queues (SYS-025) */
#define VCI_TX_CTRL_QUEUE_BYTES     512U    /* High-priority Control TX queue (>= 256B: 0x80/0x82/0x83) */
#define VCI_TX_DATA_QUEUE_BYTES     8192U   /* Data TX queue (>= 4KB: 0x81 PDU_IT_RESULT, FIFO-drop on stall) */
#define VCI_BT_MAX_BONDS            4U      /* Maximum bonded devices with LRU eviction (SYS-022) */
#define VCI_BT_PAIRING_WINDOW_US    120000000ULL /* 120-second post-boot pairing window (SYS-022) */
#define VCI_BT_DEVICE_NAME_PREFIX   "ESP32-OBD-VCI"

/* MOD_GET_VERSION (0x01) Identity & IOCTL Constants (FR-002 / FR-003) */
#define VCI_VENDOR_NAME             "OpenVCI"
#define VCI_VENDOR_NAME_LEN         8U           /* ASCII NUL-padded */
#define VCI_SERIAL_STR_LEN          12U          /* 12-char uppercase hex of 6B base MAC */
#define VCI_HW_VER_MAJOR            1U
#define VCI_HW_VER_MINOR            0U
#define VCI_HW_VER_PATCH            0U
#define VCI_FW_VER_MAJOR            2U
#define VCI_FW_VER_MINOR            1U
#define VCI_FW_VER_PATCH            0U
#define VCI_BD_ADDR_LEN             6U
#define VCI_CONTROLLER_UID_LEN      6U
#define VCI_FW_VERSION_U32          0x00020100UL /* v2.1.0 */
#define VCI_HW_VERSION_U32          0x00010000UL /* ESP32 Rev 1.0 */
#define VCI_SAE_J1962_CABLE_ID      0x000007AAUL /* 1962 (SAE J1962 16-pin DLC) */
#define VCI_DEFAULT_VBATT_MV        12600UL      /* Nominal Pin 16 VBATT in mV (12.60 V) */

#endif /* VCI_CONFIG_H */
