/**
 * @file main.c
 * @brief ESP32 OBD-II VCI Entry Point — Dual-Core Architecture for ISO 22900-2:2022 App-Device IF:
 *        - Core 0 (PRO_CPU): BLE GATT NUS & UART0 Host I/O, 0xAA55 Stream Parser, Synchronous 0x80 ACK/NACK
 *        - Core 1 (APP_CPU): 8-CLL Round-Robin D-PDU Scheduler, 3x 4,095B ISO-TP Engine, CAN TWAI & Virtual ECU
 */

#include <stdlib.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "nvs_flash.h"
#include "driver/uart.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "vci_config.h"
#include "led_status.h"
#include "dpdu_protocol.h"
#include "can_hal.h"
#include "ecu_sim.h"
#include "tx_priority_queue.h"
#include "bt_dual_mode.h"
#include "bt_spp.h"
#include "ble_nus.h"
#include "ota_manager.h"

/* Shared VCI Engine State (8 CLLs, 4-slot queues, ComParams) */
static dpdu_vci_state_t  s_vci_state;

/* Mutex serializing outgoing VCI -> Host wire packets from Core 0 (0x80 ACK) and Core 1 (0x81/0x82/0x83) */
static SemaphoreHandle_t s_host_tx_mutex       = NULL;
static TaskHandle_t      s_vci_rt_task_hdl     = NULL;
static TaskHandle_t      s_host_io_task_hdl    = NULL;

/* Separate 0xAA55 stream parsers for BLE NUS and USB-UART0 (~96 bytes each in .bss) */
static dpdu_rx_parser_t  s_ble_parser;
static dpdu_rx_parser_t  s_uart_parser;

/* Single-producer (NimBLE task) / single-consumer (host_io_task) BLE RX ringbuffer (512B) */
static uint8_t           s_ble_rx_ring[VCI_BLE_RX_RING_SIZE];
static volatile uint16_t s_ble_rx_head = 0U;
static volatile uint16_t s_ble_rx_tail = 0U;

/* Flag set on BLE GATT disconnect to trigger autonomous PDUDestruct within < 100 ms */
static volatile bool     s_ble_destruct_pending = false;

static void host_uart_init(void)
{
    const uart_config_t uart_cfg = {
        .baud_rate  = VCI_HOST_UART_BAUD,
        .data_bits  = UART_DATA_8_BITS,
        .parity     = UART_PARITY_DISABLE,
        .stop_bits  = UART_STOP_BITS_1,
        .flow_ctrl  = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };

    ESP_ERROR_CHECK(uart_driver_install(
        VCI_HOST_UART_NUM,
        VCI_HOST_UART_RX_BUF,
        VCI_HOST_UART_TX_BUF,
        0,
        NULL,
        0
    ));
    ESP_ERROR_CHECK(uart_param_config(VCI_HOST_UART_NUM, &uart_cfg));
}

/**
 * @brief Thread-safe VCI -> Host packet transmitter (0x80 ACK/NACK, 0x81 RESULT, 0x82 STATUS, 0x83 ERROR).
 */
static void host_send_packet(
    uint8_t msg_type,
    uint8_t cll_id,
    uint8_t cop_id,
    uint8_t status,
    const uint8_t *payload,
    uint16_t payload_len
)
{
    static uint8_t small_wire[DPDU_HEADER_SIZE + 256U + DPDU_CRC_SIZE];

    if (payload_len > DPDU_MAX_PAYLOAD) {
        return;
    }

    if (s_host_tx_mutex != NULL) {
        xSemaphoreTake(s_host_tx_mutex, portMAX_DELAY);
    }

    bool is_control = (msg_type != PDU_IT_RESULT);

    if (payload_len <= 256U) {
        size_t wire_len = dpdu_encode_packet(
            msg_type,
            cll_id,
            cop_id,
            status,
            payload,
            payload_len,
            small_wire,
            sizeof(small_wire)
        );
        if (wire_len > 0U) {
            uart_write_bytes(VCI_HOST_UART_NUM, (const char *)small_wire, wire_len);
            if (bt_spp_is_connected()) {
                (void)tx_pq_enqueue(is_control, small_wire, wire_len);
                bt_spp_kick_tx();
            } else if (ble_nus_is_connected()) {
                (void)ble_nus_send(small_wire, wire_len);
            }
        }
    } else if (payload != NULL) {
        /* Stream large packet (> 256B payload) without a 4.1 KB contiguous wire buffer */
        uint8_t hdr[DPDU_HEADER_SIZE];
        hdr[0] = DPDU_SOF_BYTE_0;
        hdr[1] = DPDU_SOF_BYTE_1;
        hdr[2] = msg_type;
        hdr[3] = cll_id;
        hdr[4] = cop_id;
        hdr[5] = status;
        hdr[6] = (uint8_t)(payload_len & 0xFFU);
        hdr[7] = (uint8_t)((payload_len >> 8) & 0xFFU);

        /* Compute CRC16-CCITT over Msg_Type..Payload using modular helper */
        uint16_t crc = dpdu_crc16_update(0xFFFFU, &hdr[2], DPDU_HEADER_SIZE - 2U);
        crc = dpdu_crc16_update(crc, payload, payload_len);
        uint8_t crc_bytes[DPDU_CRC_SIZE] = {
            (uint8_t)(crc & 0xFFU),
            (uint8_t)((crc >> 8) & 0xFFU)
        };

        uart_write_bytes(VCI_HOST_UART_NUM, (const char *)hdr, sizeof(hdr));
        uart_write_bytes(VCI_HOST_UART_NUM, (const char *)payload, payload_len);
        uart_write_bytes(VCI_HOST_UART_NUM, (const char *)crc_bytes, sizeof(crc_bytes));

        if (bt_spp_is_connected()) {
            (void)tx_pq_enqueue_parts(is_control, hdr, sizeof(hdr), payload, payload_len, crc_bytes, sizeof(crc_bytes));
            bt_spp_kick_tx();
        } else if (ble_nus_is_connected()) {
            (void)ble_nus_send(hdr, sizeof(hdr));
            (void)ble_nus_send(payload, payload_len);
            (void)ble_nus_send(crc_bytes, sizeof(crc_bytes));
        }
    }

    if (s_host_tx_mutex != NULL) {
        xSemaphoreGive(s_host_tx_mutex);
    }
}

static void emit_rx_framing_error(uint8_t cll_id, uint8_t cop_id, uint16_t vendor_subcode)
{
    uint8_t payload[8];
    uint32_t ts = dpdu_timestamp_us();
    payload[0] = (uint8_t)(ts & 0xFFU);
    payload[1] = (uint8_t)((ts >> 8) & 0xFFU);
    payload[2] = (uint8_t)((ts >> 16) & 0xFFU);
    payload[3] = (uint8_t)((ts >> 24) & 0xFFU);
    payload[4] = (uint8_t)(PDU_ERR_EVT_RX_ERROR & 0xFFU);
    payload[5] = (uint8_t)((PDU_ERR_EVT_RX_ERROR >> 8) & 0xFFU);
    payload[6] = (uint8_t)(vendor_subcode & 0xFFU);
    payload[7] = (uint8_t)((vendor_subcode >> 8) & 0xFFU);
    host_send_packet(PDU_IT_ERROR, cll_id, cop_id, 0U, payload, sizeof(payload));
}

/**
 * @brief Callback invoked on Core 0 when BLE GATT connection drops (Requirement 5: PDUDestruct < 100 ms).
 */
static void on_ble_nus_disconnect(void)
{
    s_ble_destruct_pending = true;
    ota_manager_request_abort();
    /* Mark all active ComPrimitives as cancelled immediately so Core 1 aborts within <= 5 ms */
    for (uint8_t c = 0U; c < VCI_MAX_CLLS; c++) {
        for (uint8_t s = 0U; s < VCI_CLL_COP_QUEUE_DEPTH; s++) {
            s_vci_state.clls[c].cop_queue[s].cancel_requested = true;
        }
    }
    if (s_vci_rt_task_hdl != NULL) {
        xTaskNotifyGive(s_vci_rt_task_hdl);
    }
    if (s_host_io_task_hdl != NULL) {
        xTaskNotifyGive(s_host_io_task_hdl);
    }
}

/**
 * @brief Callback invoked on Core 0 when bytes arrive over BLE NUS RX Characteristic.
 *        Enqueues bytes into the lock-free SPSC ringbuffer so NimBLE's GATT callback
 *        returns immediately and frees the ATT RX mbuf without re-entrant notifications.
 */
static void on_ble_nus_rx(const uint8_t *data, size_t len)
{
    uint16_t head = s_ble_rx_head;
    for (size_t i = 0U; i < len; i++) {
        uint16_t next = (uint16_t)((head + 1U) % VCI_BLE_RX_RING_SIZE);
        if (next != s_ble_rx_tail) {
            s_ble_rx_ring[head] = data[i];
            head = next;
        }
    }
    s_ble_rx_head = head;
    if (s_host_io_task_hdl != NULL) {
        xTaskNotifyGive(s_host_io_task_hdl);
    }
}

/**
 * @brief Core 0 Task: Reads raw bytes from Host (BLE NUS & UART0), runs the 0xAA55 + CRC-16
 *        stream parser, and dispatches synchronous ACK/NACK & queue admission.
 */
static void host_io_task(void *arg)
{
    (void)arg;
    static uint8_t rx_chunk[256];

    dpdu_parser_init(&s_uart_parser);

    while (1) {
        bool had_activity = false;

        ota_manager_poll();

        /* 1. Drain any pending BLE NUS / BT Classic SPP RX bytes first */
        uint16_t tail = s_ble_rx_tail;
        while (tail != s_ble_rx_head) {
            had_activity = true;
            uint8_t byte = s_ble_rx_ring[tail];
            tail = (uint16_t)((tail + 1U) % VCI_BLE_RX_RING_SIZE);
            s_ble_rx_tail = tail;

            dpdu_parse_result_t res = dpdu_parser_feed_byte(&s_ble_parser, byte);
            if (res == DPDU_PARSE_OK) {
                dpdu_engine_handle_host_cmd(&s_vci_state, &s_ble_parser.frame, host_send_packet, true);
                if (s_vci_rt_task_hdl != NULL) {
                    xTaskNotifyGive(s_vci_rt_task_hdl);
                }
            } else if (res == DPDU_PARSE_ERR_CRC) {
                s_vci_state.crc_err_count++;
                emit_rx_framing_error(s_ble_parser.frame.cll_id, s_ble_parser.frame.cop_id, PDU_ERR_CRC_MISMATCH);
            } else if (res == DPDU_PARSE_ERR_HDR) {
                emit_rx_framing_error(0U, 0U, PDU_ERR_MALFORMED_FRAME);
            }
        }

        /* 2. Read USB-UART0 without blocking for a full 256B buffer timeout */
        bool wireless_connected = bt_spp_is_connected() || ble_nus_is_connected();
        size_t buffered = 0U;
        (void)uart_get_buffered_data_len(VCI_HOST_UART_NUM, &buffered);
        int rx_len = 0;
        if (buffered > 0U) {
            size_t to_read = (buffered < sizeof(rx_chunk)) ? buffered : sizeof(rx_chunk);
            rx_len = uart_read_bytes(VCI_HOST_UART_NUM, rx_chunk, to_read, 0);
        } else if (!wireless_connected) {
            rx_len = uart_read_bytes(VCI_HOST_UART_NUM, rx_chunk, 1U, 1);
        }

        if (rx_len > 0) {
            had_activity = true;
            for (int i = 0; i < rx_len; i++) {
                dpdu_parse_result_t res = dpdu_parser_feed_byte(&s_uart_parser, rx_chunk[i]);
                if (res == DPDU_PARSE_OK) {
                    dpdu_engine_handle_host_cmd(&s_vci_state, &s_uart_parser.frame, host_send_packet, false);
                    if (s_vci_rt_task_hdl != NULL) {
                        xTaskNotifyGive(s_vci_rt_task_hdl);
                    }
                } else if (res == DPDU_PARSE_ERR_CRC) {
                    s_vci_state.crc_err_count++;
                    emit_rx_framing_error(s_uart_parser.frame.cll_id, s_uart_parser.frame.cop_id, PDU_ERR_CRC_MISMATCH);
                } else if (res == DPDU_PARSE_ERR_HDR) {
                    emit_rx_framing_error(0U, 0U, PDU_ERR_MALFORMED_FRAME);
                }
            }
        }

        ota_manager_poll();

        if (!had_activity && wireless_connected) {
            (void)ulTaskNotifyTake(pdTRUE, 1);
        }
    }
}

/**
 * @brief Core 1 Task: Real-time VCI engine executing 8-CLL Round-Robin arbitration,
 *        ISO 15765-2 segmentation/reassembly, cyclic primitives, and P2/P2_Star/P3 timers.
 */
static void vci_rt_task(void *arg)
{
    (void)arg;

    while (1) {
        if (s_ble_destruct_pending) {
            s_ble_destruct_pending = false;
            dpdu_engine_destruct_all(&s_vci_state, host_send_packet, false);
        }

        dpdu_engine_poll_bus(&s_vci_state, host_send_packet);

        bool did_work = dpdu_engine_step_round_robin(&s_vci_state, host_send_packet);
        if (!did_work) {
            /* Sleep up to 1 tick (10 ms) or until woken immediately by xTaskNotifyGive on Core 0 */
            (void)ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(10));
        }
    }
}

void app_main(void)
{
    /* Initialize NVS for persistent Bluetooth LE bonding and encryption keys */
    esp_err_t nvs_rc = nvs_flash_init();
    if (nvs_rc == ESP_ERR_NVS_NO_FREE_PAGES || nvs_rc == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        nvs_rc = nvs_flash_init();
    }
    ESP_ERROR_CHECK(nvs_rc);

    /* Silence asynchronous ESP_LOG output on UART0 so binary 0xAA55 frames are never corrupted */
    esp_log_level_set("*", ESP_LOG_NONE);

    /* 1. Initialize Status LED (Core 0) */
    led_status_init();

    /* 2. Initialize TX Mutex, CAN HAL, Virtual ECU (Core 1), and 8-CLL D-PDU Engine */
    s_host_tx_mutex = xSemaphoreCreateMutex();
    can_hal_init();
    ecu_sim_init();
    dpdu_engine_init(&s_vci_state);
    dpdu_parser_init(&s_ble_parser);

    /* 3. Launch Real-Time VCI Engine Task on Core 1 (APP_CPU) */
    BaseType_t rt_rc = xTaskCreatePinnedToCore(
        vci_rt_task,
        "vci_rt",
        4096,
        NULL,
        VCI_PRIO_VCI_RT_TASK,
        &s_vci_rt_task_hdl,
        VCI_CORE_REALTIME
    );
    ESP_ERROR_CHECK(rt_rc == pdPASS ? ESP_OK : ESP_ERR_NO_MEM);

    /* 4. Initialize Host Transports: UART0 (Wired) & Dual-Mode Bluetooth (BT Classic SPP + BLE NUS, Core 0) */
    host_uart_init();
    ESP_ERROR_CHECK(tx_pq_init());
    ESP_ERROR_CHECK(bt_dual_mode_init());
    bt_spp_set_disconnect_cb(on_ble_nus_disconnect);
    ESP_ERROR_CHECK(bt_spp_init(on_ble_nus_rx));
    ble_nus_set_disconnect_cb(on_ble_nus_disconnect);
    ESP_ERROR_CHECK(ble_nus_init(on_ble_nus_rx));

    /* 5. Initialize OTA Manager & Launch Host I/O Task on Core 0 (PRO_CPU) */
    ESP_ERROR_CHECK(ota_manager_init());
    BaseType_t io_rc = xTaskCreatePinnedToCore(
        host_io_task,
        "host_io",
        4096,
        NULL,
        VCI_PRIO_HOST_IO_TASK,
        &s_host_io_task_hdl,
        VCI_CORE_HOST_IO
    );
    ESP_ERROR_CHECK(io_rc == pdPASS ? ESP_OK : ESP_ERR_NO_MEM);

    /* 6. Autonomous Boot Self-Check (FR-008): confirm pending OTA slot only after core & BT init succeed */
    ota_manager_confirm_boot_if_pending();
}
