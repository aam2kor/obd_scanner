/**
 * @file can_hal.c
 * @brief Layer 4: CAN Hardware Abstraction Layer (ESP-IDF TWAI + Virtual ECU Loopback).
 */

#include "can_hal.h"
#include "vci_config.h"
#include "dpdu_protocol.h"
#include "ble_nus.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wcpp"
#include "driver/twai.h"
#pragma GCC diagnostic pop
#include <string.h>

#define VCI_CAN_HAL_QUEUE_DEPTH         32U
#define CAN_APB_CLK_HZ                  80000000UL
#define CAN_TWAI_TQ_SYNC                1U
#define CAN_TIMING_500K_BRP             8U
#define CAN_TIMING_250K_BRP             16U
#define CAN_TIMING_ISO_TSEG1            15U
#define CAN_TIMING_ISO_TSEG2            4U
#define CAN_TIMING_ISO_SJW              3U
#define CAN_TIMING_ISO_TQ_TOTAL         (CAN_TWAI_TQ_SYNC + CAN_TIMING_ISO_TSEG1 + CAN_TIMING_ISO_TSEG2)
#define CAN_TIMING_ISO_SAMPLE_PERMILLE  (((CAN_TWAI_TQ_SYNC + CAN_TIMING_ISO_TSEG1) * 1000U) / CAN_TIMING_ISO_TQ_TOTAL)
#define CAN_BUS_OFF_BACKOFF_US          ((int64_t)VCI_CAN_BUS_OFF_BACKOFF_MS * 1000LL)
#define CAN_TWAI_ACTIVE_ALERTS          (TWAI_ALERT_BUS_OFF | TWAI_ALERT_BUS_RECOVERED | TWAI_ALERT_TX_FAILED)

/* Compile-Time ISO 11898-1 / ISO 15765-4 Bit-Timing Verification (FR-002 / ADR-004) */
_Static_assert(CAN_TIMING_ISO_TQ_TOTAL >= 16U && CAN_TIMING_ISO_TQ_TOTAL <= 20U,
               "ISO CAN bit-timing must have 16..20 time quanta per bit");
_Static_assert(CAN_TIMING_ISO_SAMPLE_PERMILLE >= 750U && CAN_TIMING_ISO_SAMPLE_PERMILLE <= 835U,
               "ISO CAN sample point must be between 75.0% and 83.5%");
_Static_assert(CAN_TIMING_ISO_SJW >= 3U && CAN_TIMING_ISO_SJW <= 4U && CAN_TIMING_ISO_SJW <= CAN_TIMING_ISO_TSEG2,
               "ISO CAN SJW must be 3..4 tq and <= Phase_Seg2");
_Static_assert((CAN_APB_CLK_HZ / (CAN_TIMING_500K_BRP * CAN_TIMING_ISO_TQ_TOTAL)) == 500000UL,
               "500 kbps TWAI BRP/TQ must yield exact 500,000 bps");
_Static_assert((CAN_APB_CLK_HZ / (CAN_TIMING_250K_BRP * CAN_TIMING_ISO_TQ_TOTAL)) == 250000UL,
               "250 kbps TWAI BRP/TQ must yield exact 250,000 bps");

static QueueHandle_t     s_q_tester_to_ecu       = NULL;
static QueueHandle_t     s_q_ecu_to_tester       = NULL;
static SemaphoreHandle_t s_twai_mutex            = NULL;
static portMUX_TYPE      s_hal_spinlock          = portMUX_INITIALIZER_UNLOCKED;
static portMUX_TYPE      s_filter_spinlock       = portMUX_INITIALIZER_UNLOCKED;

static can_bus_state_t  s_bus_state             = CAN_BUS_STATE_OFFLINE_STANDBY;
static uint8_t          s_bus_mode              = VCI_BUS_MODE_PHYSICAL_CAN;
static uint16_t         s_baud_khz              = 500U;
static bool             s_twai_installed        = false;
static int64_t          s_bus_off_entered_us    = 0LL;
static bool             s_bus_off_event_pending = false;
static uint32_t         s_bus_off_count         = 0UL;
static uint32_t         s_recovery_count        = 0UL;

static void set_transceiver_standby(bool standby)
{
#if (VCI_CAN_STBY_GPIO != GPIO_NUM_NC)
    int level = standby ? (VCI_CAN_STBY_ACTIVE_HIGH ? 1 : 0)
                        : (VCI_CAN_STBY_ACTIVE_HIGH ? 0 : 1);
    (void)gpio_set_level(VCI_CAN_STBY_GPIO, level);
#else
    (void)standby;
#endif
}

static void init_transceiver_standby_gpio(void)
{
#if (VCI_CAN_STBY_GPIO != GPIO_NUM_NC)
    const gpio_config_t io_conf = {
        .pin_bit_mask = (1ULL << VCI_CAN_STBY_GPIO),
        .mode         = GPIO_MODE_OUTPUT,
        .pull_up_en   = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };
    (void)gpio_config(&io_conf);
#endif
    set_transceiver_standby(true);
}

static bool build_twai_timing_config(uint16_t baud_khz, twai_timing_config_t *out_cfg)
{
    if (out_cfg == NULL) {
        return false;
    }

    memset(out_cfg, 0, sizeof(*out_cfg));
    if (baud_khz == 500U) {
        out_cfg->clk_src         = TWAI_CLK_SRC_DEFAULT;
        out_cfg->brp             = CAN_TIMING_500K_BRP;
        out_cfg->tseg_1          = CAN_TIMING_ISO_TSEG1;
        out_cfg->tseg_2          = CAN_TIMING_ISO_TSEG2;
        out_cfg->sjw             = CAN_TIMING_ISO_SJW;
        out_cfg->triple_sampling = false;
        return true;
    }
    if (baud_khz == 250U) {
        out_cfg->clk_src         = TWAI_CLK_SRC_DEFAULT;
        out_cfg->brp             = CAN_TIMING_250K_BRP;
        out_cfg->tseg_1          = CAN_TIMING_ISO_TSEG1;
        out_cfg->tseg_2          = CAN_TIMING_ISO_TSEG2;
        out_cfg->sjw             = CAN_TIMING_ISO_SJW;
        out_cfg->triple_sampling = false;
        return true;
    }
    if (baud_khz == 125U) {
        *out_cfg = (twai_timing_config_t)TWAI_TIMING_CONFIG_125KBITS();
        return true;
    }
    if (baud_khz == 1000U) {
        *out_cfg = (twai_timing_config_t)TWAI_TIMING_CONFIG_1MBITS();
        return true;
    }
    return false;
}

static TickType_t ms_to_ticks(uint32_t timeout_ms)
{
    if (timeout_ms == 0U) {
        return 0;
    }
    TickType_t ticks = pdMS_TO_TICKS(timeout_ms);
    return (ticks > 0) ? ticks : 1;
}

static void enter_bus_off_locked(int64_t now_us)
{
    if (s_bus_state == CAN_BUS_STATE_BUS_OFF_BACKOFF) {
        return;
    }
    s_bus_state             = CAN_BUS_STATE_BUS_OFF_BACKOFF;
    s_bus_off_entered_us    = now_us;
    s_bus_off_event_pending = true;
    s_bus_off_count++;
}

void can_hal_init(void)
{
    if (s_q_tester_to_ecu == NULL) {
        s_q_tester_to_ecu = xQueueCreate(VCI_CAN_HAL_QUEUE_DEPTH, sizeof(vci_can_frame_t));
    }
    if (s_q_ecu_to_tester == NULL) {
        s_q_ecu_to_tester = xQueueCreate(VCI_CAN_HAL_QUEUE_DEPTH, sizeof(vci_can_frame_t));
    }
    if (s_twai_mutex == NULL) {
        s_twai_mutex = xSemaphoreCreateMutex();
    }

    init_transceiver_standby_gpio();

    portENTER_CRITICAL(&s_hal_spinlock);
    s_bus_state             = CAN_BUS_STATE_OFFLINE_STANDBY;
    s_bus_mode              = VCI_BUS_MODE_PHYSICAL_CAN;
    s_baud_khz              = 500U;
    s_twai_installed        = false;
    s_bus_off_entered_us    = 0LL;
    s_bus_off_event_pending = false;
    s_bus_off_count         = 0UL;
    s_recovery_count        = 0UL;
    portEXIT_CRITICAL(&s_hal_spinlock);

    can_hal_filter_reset_all();
}

esp_err_t can_hal_start(uint8_t bus_mode, uint16_t baud_khz)
{
    can_hal_stop();

    if (bus_mode == VCI_BUS_MODE_SIM_LOOPBACK) {
        if (s_q_tester_to_ecu != NULL) {
            xQueueReset(s_q_tester_to_ecu);
        }
        if (s_q_ecu_to_tester != NULL) {
            xQueueReset(s_q_ecu_to_tester);
        }
        portENTER_CRITICAL(&s_hal_spinlock);
        s_bus_mode              = VCI_BUS_MODE_SIM_LOOPBACK;
        s_baud_khz              = baud_khz;
        s_bus_state             = CAN_BUS_STATE_ONLINE_NORMAL;
        s_bus_off_entered_us    = 0LL;
        s_bus_off_event_pending = false;
        portEXIT_CRITICAL(&s_hal_spinlock);
        return ESP_OK;
    }

    if (bus_mode == VCI_BUS_MODE_PHYSICAL_CAN) {
        twai_timing_config_t t_config;
        if (!build_twai_timing_config(baud_khz, &t_config)) {
            return ESP_ERR_INVALID_ARG;
        }

        twai_general_config_t g_config = TWAI_GENERAL_CONFIG_DEFAULT(
            VCI_CAN_TX_GPIO,
            VCI_CAN_RX_GPIO,
            TWAI_MODE_NORMAL
        );
        g_config.rx_queue_len   = VCI_CAN_TWAI_RX_QUEUE_LEN;
        g_config.tx_queue_len   = VCI_CAN_TWAI_TX_QUEUE_LEN;
        g_config.alerts_enabled = CAN_TWAI_ACTIVE_ALERTS;

        twai_filter_config_t f_config = TWAI_FILTER_CONFIG_ACCEPT_ALL();

        if (s_twai_mutex != NULL) {
            xSemaphoreTake(s_twai_mutex, portMAX_DELAY);
        }

        esp_err_t err = twai_driver_install(&g_config, &t_config, &f_config);
        if (err != ESP_OK) {
            if (s_twai_mutex != NULL) {
                xSemaphoreGive(s_twai_mutex);
            }
            return err;
        }
        s_twai_installed = true;

        err = twai_start();
        if (err != ESP_OK) {
            if (twai_driver_uninstall() == ESP_OK) {
                s_twai_installed = false;
            }
            if (s_twai_mutex != NULL) {
                xSemaphoreGive(s_twai_mutex);
            }
            return err;
        }

        if (s_twai_mutex != NULL) {
            xSemaphoreGive(s_twai_mutex);
        }

        portENTER_CRITICAL(&s_hal_spinlock);
        s_bus_mode              = VCI_BUS_MODE_PHYSICAL_CAN;
        s_baud_khz              = baud_khz;
        s_bus_state             = CAN_BUS_STATE_ONLINE_NORMAL;
        s_bus_off_entered_us    = 0LL;
        s_bus_off_event_pending = false;
        portEXIT_CRITICAL(&s_hal_spinlock);
        set_transceiver_standby(false);
        return ESP_OK;
    }

    return ESP_ERR_INVALID_ARG;
}

void can_hal_stop(void)
{
    portENTER_CRITICAL(&s_hal_spinlock);
    s_bus_state             = CAN_BUS_STATE_OFFLINE_STANDBY;
    s_bus_off_entered_us    = 0LL;
    s_bus_off_event_pending = false;
    portEXIT_CRITICAL(&s_hal_spinlock);

    set_transceiver_standby(true);

    if (s_twai_mutex != NULL) {
        xSemaphoreTake(s_twai_mutex, portMAX_DELAY);
    }
    if (s_twai_installed) {
        (void)twai_stop();
        esp_err_t uninst_err = twai_driver_uninstall();
        if (uninst_err == ESP_OK) {
            s_twai_installed = false;
        } else {
            twai_status_info_t info;
            if (twai_get_status_info(&info) == ESP_ERR_INVALID_STATE) {
                s_twai_installed = false;
            }
        }
    }
    if (s_twai_mutex != NULL) {
        xSemaphoreGive(s_twai_mutex);
    }

    if (s_q_tester_to_ecu != NULL) {
        xQueueReset(s_q_tester_to_ecu);
    }
    if (s_q_ecu_to_tester != NULL) {
        xQueueReset(s_q_ecu_to_tester);
    }
}

esp_err_t can_hal_send(const vci_can_frame_t *frame, uint32_t timeout_ms)
{
    if (frame == NULL || frame->dlc > VCI_CAN_MAX_DLC) {
        return ESP_ERR_INVALID_ARG;
    }

    portENTER_CRITICAL(&s_hal_spinlock);
    can_bus_state_t state    = s_bus_state;
    uint8_t         bus_mode = s_bus_mode;
    portEXIT_CRITICAL(&s_hal_spinlock);

    if (state != CAN_BUS_STATE_ONLINE_NORMAL) {
        return ESP_ERR_INVALID_STATE;
    }

    ble_nus_notify_activity();
    TickType_t ticks = ms_to_ticks(timeout_ms);

    if (bus_mode == VCI_BUS_MODE_SIM_LOOPBACK) {
        if (s_q_tester_to_ecu != NULL && xQueueSend(s_q_tester_to_ecu, frame, ticks) == pdTRUE) {
            return ESP_OK;
        }
        return ESP_ERR_TIMEOUT;
    }

    twai_message_t msg = {0};
    msg.identifier       = frame->id;
    msg.extd             = frame->is_extd ? 1U : 0U;
    msg.rtr              = 0U;
    msg.data_length_code = frame->dlc;
    memcpy(msg.data, frame->data, frame->dlc);

    return twai_transmit(&msg, ticks);
}

static bool accept_frame_thread_safe(const vci_can_frame_t *frame)
{
    portENTER_CRITICAL(&s_filter_spinlock);
    bool accepted = can_filter_accept(frame->id, frame->is_extd, frame->is_rtr);
    portEXIT_CRITICAL(&s_filter_spinlock);
    return accepted;
}

static esp_err_t recv_raw_frame(uint8_t bus_mode, vci_can_frame_t *out_frame, TickType_t ticks)
{
    if (bus_mode == VCI_BUS_MODE_SIM_LOOPBACK) {
        if (s_q_ecu_to_tester != NULL && xQueueReceive(s_q_ecu_to_tester, out_frame, ticks) == pdTRUE) {
            return ESP_OK;
        }
        return ESP_ERR_TIMEOUT;
    }

    twai_message_t msg;
    esp_err_t err = twai_receive(&msg, ticks);
    if (err != ESP_OK) {
        return err;
    }

    out_frame->id      = msg.identifier;
    out_frame->is_extd = msg.extd ? true : false;
    out_frame->is_rtr  = msg.rtr ? true : false;
    out_frame->dlc     = (msg.data_length_code <= VCI_CAN_MAX_DLC) ? msg.data_length_code : VCI_CAN_MAX_DLC;
    memset(out_frame->data, 0, sizeof(out_frame->data));
    if (!out_frame->is_rtr && out_frame->dlc > 0U) {
        memcpy(out_frame->data, msg.data, out_frame->dlc);
    }
    return ESP_OK;
}

esp_err_t can_hal_recv(vci_can_frame_t *frame, uint32_t timeout_ms)
{
    if (frame == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    portENTER_CRITICAL(&s_hal_spinlock);
    can_bus_state_t state    = s_bus_state;
    uint8_t         bus_mode = s_bus_mode;
    portEXIT_CRITICAL(&s_hal_spinlock);

    if (state == CAN_BUS_STATE_OFFLINE_STANDBY) {
        return ESP_ERR_INVALID_STATE;
    }

    int64_t deadline_us = (timeout_ms > 0U)
                        ? (esp_timer_get_time() + ((int64_t)timeout_ms * 1000LL))
                        : 0LL;

    while (true) {
        TickType_t wait_ticks = 0;
        if (timeout_ms > 0U) {
            int64_t rem_us = deadline_us - esp_timer_get_time();
            if (rem_us <= 0LL) {
                return ESP_ERR_TIMEOUT;
            }
            uint32_t rem_ms = (uint32_t)((rem_us + 999LL) / 1000LL);
            wait_ticks = ms_to_ticks(rem_ms);
        }

        vci_can_frame_t raw;
        esp_err_t err = recv_raw_frame(bus_mode, &raw, wait_ticks);
        if (err != ESP_OK) {
            return err;
        }

        if (accept_frame_thread_safe(&raw)) {
            *frame = raw;
            ble_nus_notify_activity();
            return ESP_OK;
        }

        /* Rejected frame drained; if non-blocking (timeout_ms == 0), continue draining until empty */
    }
}

static void poll_physical_twai_locked(can_bus_state_t state, int64_t entered_us, int64_t now_us)
{
    if (!s_twai_installed) {
        return;
    }

    uint32_t alerts = 0UL;
    if (twai_read_alerts(&alerts, 0) == ESP_OK && alerts != 0UL) {
        if ((alerts & TWAI_ALERT_BUS_OFF) != 0UL) {
            portENTER_CRITICAL(&s_hal_spinlock);
            enter_bus_off_locked(now_us);
            state      = s_bus_state;
            entered_us = s_bus_off_entered_us;
            portEXIT_CRITICAL(&s_hal_spinlock);
        }
        if ((alerts & TWAI_ALERT_BUS_RECOVERED) != 0UL && state == CAN_BUS_STATE_RECOVERING) {
            if (twai_start() == ESP_OK) {
                portENTER_CRITICAL(&s_hal_spinlock);
                if (s_bus_state == CAN_BUS_STATE_RECOVERING) {
                    s_bus_state = CAN_BUS_STATE_ONLINE_NORMAL;
                    s_recovery_count++;
                }
                portEXIT_CRITICAL(&s_hal_spinlock);
            } else {
                portENTER_CRITICAL(&s_hal_spinlock);
                if (s_bus_state == CAN_BUS_STATE_RECOVERING) {
                    enter_bus_off_locked(now_us);
                }
                portEXIT_CRITICAL(&s_hal_spinlock);
            }
            return;
        }
    }

    if (state == CAN_BUS_STATE_BUS_OFF_BACKOFF &&
        (now_us - entered_us) >= CAN_BUS_OFF_BACKOFF_US) {
        if (twai_initiate_recovery() == ESP_OK) {
            portENTER_CRITICAL(&s_hal_spinlock);
            if (s_bus_state == CAN_BUS_STATE_BUS_OFF_BACKOFF) {
                s_bus_state = CAN_BUS_STATE_RECOVERING;
            }
            portEXIT_CRITICAL(&s_hal_spinlock);
        }
    }
}

void can_hal_poll(void)
{
    portENTER_CRITICAL(&s_hal_spinlock);
    can_bus_state_t state      = s_bus_state;
    uint8_t         bus_mode   = s_bus_mode;
    int64_t         entered_us = s_bus_off_entered_us;
    portEXIT_CRITICAL(&s_hal_spinlock);

    if (state == CAN_BUS_STATE_OFFLINE_STANDBY) {
        return;
    }

    int64_t now_us = esp_timer_get_time();

    if (bus_mode == VCI_BUS_MODE_SIM_LOOPBACK) {
        if (state == CAN_BUS_STATE_BUS_OFF_BACKOFF &&
            (now_us - entered_us) >= CAN_BUS_OFF_BACKOFF_US) {
            portENTER_CRITICAL(&s_hal_spinlock);
            if (s_bus_state == CAN_BUS_STATE_BUS_OFF_BACKOFF) {
                s_bus_state = CAN_BUS_STATE_ONLINE_NORMAL;
                s_recovery_count++;
            }
            portEXIT_CRITICAL(&s_hal_spinlock);
        }
        return;
    }

    if (s_twai_mutex == NULL || xSemaphoreTake(s_twai_mutex, 0) != pdTRUE) {
        return;
    }
    poll_physical_twai_locked(state, entered_us, now_us);
    xSemaphoreGive(s_twai_mutex);
}

bool can_hal_consume_bus_off_event(void)
{
    portENTER_CRITICAL(&s_hal_spinlock);
    bool pending = s_bus_off_event_pending;
    s_bus_off_event_pending = false;
    portEXIT_CRITICAL(&s_hal_spinlock);
    return pending;
}

can_bus_state_t can_hal_get_state(void)
{
    portENTER_CRITICAL(&s_hal_spinlock);
    can_bus_state_t state = s_bus_state;
    portEXIT_CRITICAL(&s_hal_spinlock);
    return state;
}

void can_hal_get_bus_stats(can_bus_stats_t *out_stats)
{
    if (out_stats == NULL) {
        return;
    }
    portENTER_CRITICAL(&s_hal_spinlock);
    out_stats->state          = s_bus_state;
    out_stats->bus_mode       = s_bus_mode;
    out_stats->baud_khz       = s_baud_khz;
    out_stats->bus_off_count  = s_bus_off_count;
    out_stats->recovery_count = s_recovery_count;
    portEXIT_CRITICAL(&s_hal_spinlock);
}

esp_err_t can_hal_set_bus_mode(uint8_t bus_mode)
{
    if (bus_mode != VCI_BUS_MODE_SIM_LOOPBACK && bus_mode != VCI_BUS_MODE_PHYSICAL_CAN) {
        return ESP_ERR_INVALID_ARG;
    }

    portENTER_CRITICAL(&s_hal_spinlock);
    if (s_bus_state != CAN_BUS_STATE_OFFLINE_STANDBY) {
        portEXIT_CRITICAL(&s_hal_spinlock);
        return ESP_ERR_INVALID_STATE;
    }
    s_bus_mode = bus_mode;
    portEXIT_CRITICAL(&s_hal_spinlock);
    return ESP_OK;
}

void can_hal_filter_reset_all(void)
{
    portENTER_CRITICAL(&s_filter_spinlock);
    can_filter_reset_all();
    portEXIT_CRITICAL(&s_filter_spinlock);
}

void can_hal_filter_set_cll_binding(
    uint8_t cll_id,
    uint32_t req_id,
    bool req_is_extd,
    uint32_t resp_id,
    bool resp_is_extd,
    uint8_t addressing_mode)
{
    portENTER_CRITICAL(&s_filter_spinlock);
    can_filter_set_cll_binding(cll_id, req_id, req_is_extd, resp_id, resp_is_extd, addressing_mode);
    portEXIT_CRITICAL(&s_filter_spinlock);
}

void can_hal_filter_clear_cll_binding(uint8_t cll_id)
{
    portENTER_CRITICAL(&s_filter_spinlock);
    can_filter_clear_cll_binding(cll_id);
    portEXIT_CRITICAL(&s_filter_spinlock);
}

void can_hal_filter_clear_cll(uint8_t cll_id)
{
    portENTER_CRITICAL(&s_filter_spinlock);
    can_filter_clear_cll(cll_id);
    portEXIT_CRITICAL(&s_filter_spinlock);
}

bool can_hal_filter_set_slot(
    uint8_t owner_cll_id,
    uint8_t slot_num,
    bool enable,
    uint32_t mask_wire,
    uint32_t pattern_wire)
{
    portENTER_CRITICAL(&s_filter_spinlock);
    bool ok = can_filter_set_slot(owner_cll_id, slot_num, enable, mask_wire, pattern_wire);
    portEXIT_CRITICAL(&s_filter_spinlock);
    return ok;
}

void can_hal_filter_clear_pass(uint8_t owner_cll_id)
{
    portENTER_CRITICAL(&s_filter_spinlock);
    can_filter_clear_pass(owner_cll_id);
    portEXIT_CRITICAL(&s_filter_spinlock);
}

void can_hal_filter_get_stats(can_filter_stats_t *out_stats)
{
    if (out_stats == NULL) {
        return;
    }
    portENTER_CRITICAL(&s_filter_spinlock);
    can_filter_get_stats(out_stats);
    portEXIT_CRITICAL(&s_filter_spinlock);
}

esp_err_t can_hal_sim_inject_bus_off(void)
{
    int64_t now_us = esp_timer_get_time();

    portENTER_CRITICAL(&s_hal_spinlock);
    if (s_bus_mode != VCI_BUS_MODE_SIM_LOOPBACK || s_bus_state != CAN_BUS_STATE_ONLINE_NORMAL) {
        portEXIT_CRITICAL(&s_hal_spinlock);
        return ESP_ERR_INVALID_ARG;
    }
    enter_bus_off_locked(now_us);
    portEXIT_CRITICAL(&s_hal_spinlock);
    return ESP_OK;
}

esp_err_t can_hal_sim_inject_rx_frame(const vci_can_frame_t *frame, bool eval_now, bool *out_accepted)
{
    if (frame == NULL || frame->dlc > VCI_CAN_MAX_DLC) {
        return ESP_ERR_INVALID_ARG;
    }

    portENTER_CRITICAL(&s_hal_spinlock);
    bool allowed = (s_bus_mode == VCI_BUS_MODE_SIM_LOOPBACK && s_bus_state != CAN_BUS_STATE_OFFLINE_STANDBY);
    portEXIT_CRITICAL(&s_hal_spinlock);

    if (!allowed) {
        return ESP_ERR_INVALID_ARG;
    }

    if (eval_now) {
        bool accepted = accept_frame_thread_safe(frame);
        if (out_accepted != NULL) {
            *out_accepted = accepted;
        }
        return ESP_OK;
    }

    if (s_q_ecu_to_tester != NULL && xQueueSend(s_q_ecu_to_tester, frame, ms_to_ticks(10U)) == pdTRUE) {
        return ESP_OK;
    }
    return ESP_ERR_TIMEOUT;
}

esp_err_t can_hal_sim_ecu_recv(vci_can_frame_t *frame, uint32_t timeout_ms)
{
    if (s_q_tester_to_ecu == NULL || frame == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    if (xQueueReceive(s_q_tester_to_ecu, frame, ms_to_ticks(timeout_ms)) == pdTRUE) {
        return ESP_OK;
    }
    return ESP_ERR_TIMEOUT;
}

esp_err_t can_hal_sim_ecu_send(const vci_can_frame_t *frame, uint32_t timeout_ms)
{
    if (s_q_ecu_to_tester == NULL || frame == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    ble_nus_notify_activity();
    if (xQueueSend(s_q_ecu_to_tester, frame, ms_to_ticks(timeout_ms)) == pdTRUE) {
        return ESP_OK;
    }
    return ESP_ERR_TIMEOUT;
}
