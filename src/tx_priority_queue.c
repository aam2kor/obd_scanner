/**
 * @file tx_priority_queue.c
 * @brief SYS-025 Dual-Priority Static Wireless TX Buffer (Control Queue + FIFO-Drop Data Queue).
 */

#include "tx_priority_queue.h"
#include "vci_config.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include <string.h>

#define TX_PQ_META_HDR_SIZE         6U /* 2B frame_len + 4B monotonic seq */
#define TX_PQ_DATA_HIGH_WATERMARK   (VCI_TX_DATA_QUEUE_BYTES / 2U)

typedef struct {
    uint8_t *buf;
    size_t   capacity;
    size_t   head;
    size_t   tail;
    size_t   used;
} tx_ring_t;

static uint8_t           s_ctrl_storage[VCI_TX_CTRL_QUEUE_BYTES];
static uint8_t           s_data_storage[VCI_TX_DATA_QUEUE_BYTES];
static tx_ring_t         s_ctrl_ring;
static tx_ring_t         s_data_ring;
static SemaphoreHandle_t s_pq_mutex       = NULL;
static uint32_t          s_next_seq       = 1U;
static uint32_t          s_data_drops     = 0U;
static bool              s_overrun_flag   = false;

static void ring_reset(tx_ring_t *r, uint8_t *storage, size_t capacity)
{
    r->buf      = storage;
    r->capacity = capacity;
    r->head     = 0U;
    r->tail     = 0U;
    r->used     = 0U;
}

static void ring_write_bytes(tx_ring_t *r, const uint8_t *src, size_t len)
{
    size_t first = r->capacity - r->head;
    if (first > len) {
        first = len;
    }
    memcpy(&r->buf[r->head], src, first);
    if (len > first) {
        memcpy(&r->buf[0], src + first, len - first);
    }
    r->head = (r->head + len) % r->capacity;
    r->used += len;
}

static void ring_read_bytes(tx_ring_t *r, uint8_t *dst, size_t len)
{
    size_t first = r->capacity - r->tail;
    if (first > len) {
        first = len;
    }
    if (dst != NULL) {
        memcpy(dst, &r->buf[r->tail], first);
        if (len > first) {
            memcpy(dst + first, &r->buf[0], len - first);
        }
    }
    r->tail = (r->tail + len) % r->capacity;
    r->used -= len;
}

static bool ring_peek_meta(const tx_ring_t *r, uint16_t *out_len, uint32_t *out_seq)
{
    if (r->used < TX_PQ_META_HDR_SIZE) {
        return false;
    }
    uint8_t hdr[TX_PQ_META_HDR_SIZE];
    for (size_t i = 0U; i < TX_PQ_META_HDR_SIZE; i++) {
        hdr[i] = r->buf[(r->tail + i) % r->capacity];
    }
    *out_len = (uint16_t)((uint16_t)hdr[0] | ((uint16_t)hdr[1] << 8));
    *out_seq = (uint32_t)hdr[2] |
               ((uint32_t)hdr[3] << 8) |
               ((uint32_t)hdr[4] << 16) |
               ((uint32_t)hdr[5] << 24);
    return true;
}

static bool ring_discard_oldest_frame(tx_ring_t *r)
{
    uint16_t frame_len = 0U;
    uint32_t seq = 0U;
    if (!ring_peek_meta(r, &frame_len, &seq)) {
        r->head = 0U;
        r->tail = 0U;
        r->used = 0U;
        return false;
    }
    size_t total = TX_PQ_META_HDR_SIZE + (size_t)frame_len;
    if (total > r->used) {
        r->head = 0U;
        r->tail = 0U;
        r->used = 0U;
        return false;
    }
    ring_read_bytes(r, NULL, total);
    return true;
}

static bool ring_pop_frame(tx_ring_t *r, uint8_t *out_buf, size_t max_len, size_t *out_len)
{
    uint16_t frame_len = 0U;
    uint32_t seq = 0U;
    if (!ring_peek_meta(r, &frame_len, &seq)) {
        return false;
    }
    size_t total = TX_PQ_META_HDR_SIZE + (size_t)frame_len;
    if (total > r->used) {
        r->head = 0U;
        r->tail = 0U;
        r->used = 0U;
        return false;
    }
    if ((size_t)frame_len > max_len) {
        ring_read_bytes(r, NULL, total);
        return false;
    }
    uint8_t meta_hdr[TX_PQ_META_HDR_SIZE];
    ring_read_bytes(r, meta_hdr, TX_PQ_META_HDR_SIZE);
    ring_read_bytes(r, out_buf, (size_t)frame_len);
    *out_len = (size_t)frame_len;
    return true;
}

esp_err_t tx_pq_init(void)
{
    if (s_pq_mutex == NULL) {
        s_pq_mutex = xSemaphoreCreateMutex();
        if (s_pq_mutex == NULL) {
            return ESP_ERR_NO_MEM;
        }
    }
    ring_reset(&s_ctrl_ring, s_ctrl_storage, sizeof(s_ctrl_storage));
    ring_reset(&s_data_ring, s_data_storage, sizeof(s_data_storage));
    s_next_seq     = 1U;
    s_data_drops   = 0U;
    s_overrun_flag = false;
    return ESP_OK;
}

void tx_pq_flush(void)
{
    if (s_pq_mutex != NULL) {
        xSemaphoreTake(s_pq_mutex, portMAX_DELAY);
    }
    ring_reset(&s_ctrl_ring, s_ctrl_storage, sizeof(s_ctrl_storage));
    ring_reset(&s_data_ring, s_data_storage, sizeof(s_data_storage));
    s_overrun_flag = false;
    if (s_pq_mutex != NULL) {
        xSemaphoreGive(s_pq_mutex);
    }
}

esp_err_t tx_pq_enqueue_parts(
    bool is_control,
    const uint8_t *hdr, size_t hdr_len,
    const uint8_t *payload, size_t payload_len,
    const uint8_t *crc, size_t crc_len
)
{
    size_t frame_len = hdr_len + payload_len + crc_len;
    if (frame_len == 0U || frame_len > 0xFFFFU) {
        return ESP_ERR_INVALID_ARG;
    }
    size_t needed = TX_PQ_META_HDR_SIZE + frame_len;
    tx_ring_t *target = is_control ? &s_ctrl_ring : &s_data_ring;

    if (needed > target->capacity) {
        return ESP_ERR_NO_MEM;
    }

    if (s_pq_mutex != NULL) {
        xSemaphoreTake(s_pq_mutex, portMAX_DELAY);
    }

    if (is_control) {
        if ((target->capacity - target->used) < needed) {
            if (s_pq_mutex != NULL) {
                xSemaphoreGive(s_pq_mutex);
            }
            return ESP_ERR_NO_MEM;
        }
    } else {
        /* SYS-025: FIFO-drop oldest 0x81 Data packet(s) and set overrun flag */
        while ((target->capacity - target->used) < needed) {
            if (!ring_discard_oldest_frame(target)) {
                break;
            }
            s_data_drops++;
            s_overrun_flag = true;
        }
    }

    uint32_t seq = s_next_seq++;
    uint8_t meta_hdr[TX_PQ_META_HDR_SIZE] = {
        (uint8_t)(frame_len & 0xFFU),
        (uint8_t)((frame_len >> 8) & 0xFFU),
        (uint8_t)(seq & 0xFFU),
        (uint8_t)((seq >> 8) & 0xFFU),
        (uint8_t)((seq >> 16) & 0xFFU),
        (uint8_t)((seq >> 24) & 0xFFU),
    };
    ring_write_bytes(target, meta_hdr, sizeof(meta_hdr));
    if (hdr != NULL && hdr_len > 0U) {
        ring_write_bytes(target, hdr, hdr_len);
    }
    if (payload != NULL && payload_len > 0U) {
        ring_write_bytes(target, payload, payload_len);
    }
    if (crc != NULL && crc_len > 0U) {
        ring_write_bytes(target, crc, crc_len);
    }

    if (s_pq_mutex != NULL) {
        xSemaphoreGive(s_pq_mutex);
    }
    return ESP_OK;
}

esp_err_t tx_pq_enqueue(bool is_control, const uint8_t *frame, size_t frame_len)
{
    if (frame == NULL || frame_len == 0U) {
        return ESP_ERR_INVALID_ARG;
    }
    return tx_pq_enqueue_parts(is_control, frame, frame_len, NULL, 0U, NULL, 0U);
}

bool tx_pq_pop(uint8_t *out_buf, size_t max_len, size_t *out_len, bool *out_is_ctrl)
{
    if (out_buf == NULL || out_len == NULL || max_len == 0U) {
        return false;
    }

    if (s_pq_mutex != NULL) {
        xSemaphoreTake(s_pq_mutex, portMAX_DELAY);
    }

    uint16_t ctrl_len = 0U, data_len = 0U;
    uint32_t ctrl_seq = 0U, data_seq = 0U;
    bool has_ctrl = ring_peek_meta(&s_ctrl_ring, &ctrl_len, &ctrl_seq);
    bool has_data = ring_peek_meta(&s_data_ring, &data_len, &data_seq);

    bool pick_ctrl = false;
    if (has_ctrl && has_data) {
        /* Under backpressure/congestion, strictly preempt Data with Control (SYS-025).
         * Under normal uncongested flow, preserve causal D-PDU seq ordering (RESULT before FINISHED). */
        if (s_overrun_flag || s_data_ring.used >= TX_PQ_DATA_HIGH_WATERMARK) {
            pick_ctrl = true;
        } else {
            pick_ctrl = ((int32_t)(ctrl_seq - data_seq) < 0);
        }
    } else if (has_ctrl) {
        pick_ctrl = true;
    }

    bool popped = false;
    if (pick_ctrl) {
        popped = ring_pop_frame(&s_ctrl_ring, out_buf, max_len, out_len);
        if (popped && out_is_ctrl != NULL) {
            *out_is_ctrl = true;
        }
    } else if (has_data) {
        popped = ring_pop_frame(&s_data_ring, out_buf, max_len, out_len);
        if (popped && out_is_ctrl != NULL) {
            *out_is_ctrl = false;
        }
    }

    if (s_pq_mutex != NULL) {
        xSemaphoreGive(s_pq_mutex);
    }
    return popped;
}

bool tx_pq_has_pending(void)
{
    if (s_pq_mutex != NULL) {
        xSemaphoreTake(s_pq_mutex, portMAX_DELAY);
    }
    bool pending = (s_ctrl_ring.used >= TX_PQ_META_HDR_SIZE) ||
                   (s_data_ring.used >= TX_PQ_META_HDR_SIZE);
    if (s_pq_mutex != NULL) {
        xSemaphoreGive(s_pq_mutex);
    }
    return pending;
}

void tx_pq_get_stats(tx_pq_stats_t *out_stats)
{
    if (out_stats == NULL) {
        return;
    }
    if (s_pq_mutex != NULL) {
        xSemaphoreTake(s_pq_mutex, portMAX_DELAY);
    }
    out_stats->data_drop_count = s_data_drops;
    out_stats->overrun_flag    = s_overrun_flag;
    out_stats->ctrl_bytes_used = (uint16_t)s_ctrl_ring.used;
    out_stats->data_bytes_used = (uint16_t)s_data_ring.used;
    if (s_pq_mutex != NULL) {
        xSemaphoreGive(s_pq_mutex);
    }
}

void tx_pq_clear_overrun(void)
{
    if (s_pq_mutex != NULL) {
        xSemaphoreTake(s_pq_mutex, portMAX_DELAY);
    }
    s_overrun_flag = false;
    if (s_pq_mutex != NULL) {
        xSemaphoreGive(s_pq_mutex);
    }
}
