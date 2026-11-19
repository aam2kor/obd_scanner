/**
 * @file tx_priority_queue.h
 * @brief SYS-025 Dual-Priority Static Wireless TX Buffer (Control Queue + FIFO-Drop Data Queue).
 *
 * - High-Priority Control Queue (>= 256 B, configured 512 B):
 *   Holds synchronous 0x80 (PDU_EVT_CMD_ACK) and 0x82/0x83 (Status/Error) frames.
 *   Always drained strictly before the Data Queue so D-PDU state synchronization is never lost.
 *
 * - Data TX Queue (>= 4 KB, configured 8 KB):
 *   Holds 0x81 (PDU_IT_RESULT) frames. When the host stalls RFCOMM credit flow control and
 *   capacity is reached, the oldest complete 0x81 packet(s) are discarded first (FIFO drop)
 *   and an overrun flag is latched.
 */

#ifndef TX_PRIORITY_QUEUE_H
#define TX_PRIORITY_QUEUE_H

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>
#include "esp_err.h"

typedef struct {
    uint32_t data_drop_count;       /* Total 0x81 packets discarded via FIFO drop */
    bool     overrun_flag;          /* Latched true when FIFO drop occurs; cleared on read/reset */
    uint16_t ctrl_bytes_used;       /* Current bytes queued in high-priority Control queue */
    uint16_t data_bytes_used;       /* Current bytes queued in Data TX queue */
} tx_pq_stats_t;

/**
 * @brief Initialize static Dual-Priority TX queues and synchronization mutex.
 */
esp_err_t tx_pq_init(void);

/**
 * @brief Flush both Control and Data TX queues and clear overrun flag (e.g., on disconnect/LSTO).
 */
void tx_pq_flush(void);

/**
 * @brief Enqueue a complete D-PDU wire frame into either the Control or Data TX queue.
 *
 * @param is_control true for 0x80/0x82/0x83 (high-priority Control queue), false for 0x81 (Data queue).
 * @param frame      Pointer to complete framed bytes [SOF..CRC16].
 * @param frame_len  Length of frame in bytes.
 * @return ESP_OK on success, ESP_ERR_NO_MEM if control queue is full or frame exceeds buffer capacity.
 */
esp_err_t tx_pq_enqueue(bool is_control, const uint8_t *frame, size_t frame_len);

/**
 * @brief Enqueue a segmented large D-PDU wire frame (header + payload + CRC) atomically.
 */
esp_err_t tx_pq_enqueue_parts(
    bool is_control,
    const uint8_t *hdr, size_t hdr_len,
    const uint8_t *payload, size_t payload_len,
    const uint8_t *crc, size_t crc_len
);

/**
 * @brief Pop the highest-priority complete wire frame (Control queue first, then Data queue).
 *
 * @param out_buf     Destination buffer.
 * @param max_len     Capacity of out_buf in bytes.
 * @param out_len     Actual popped frame length in bytes.
 * @param out_is_ctrl Optional pointer receiving true if popped from Control queue.
 * @return true if a frame was popped, false if both queues are empty.
 */
bool tx_pq_pop(uint8_t *out_buf, size_t max_len, size_t *out_len, bool *out_is_ctrl);

/**
 * @brief Check whether either queue has pending frames.
 */
bool tx_pq_has_pending(void);

/**
 * @brief Read current queue telemetry (drops, overrun flag, occupancy).
 */
void tx_pq_get_stats(tx_pq_stats_t *out_stats);

/**
 * @brief Clear the latched overrun flag after reporting it to the host.
 */
void tx_pq_clear_overrun(void);

#endif /* TX_PRIORITY_QUEUE_H */
