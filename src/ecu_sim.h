/**
 * @file ecu_sim.h
 * @brief Virtual OBD-II / UDS ECU Task on Core 1 for loopback simulation testing.
 */

#ifndef ECU_SIM_H
#define ECU_SIM_H

#include <stdint.h>
#include <stdbool.h>

typedef struct {
    uint32_t rx_count;
    uint32_t last_id;
    uint8_t  last_dlc;
    bool     last_is_extd;
    uint8_t  last_filler_byte;
} ecu_sim_last_rx_t;

/**
 * @brief Start the Virtual OBD-II ECU responder task on Core 1.
 */
void ecu_sim_init(void);

/**
 * @brief Thread-safe snapshot of the last valid CAN frame received by the Virtual ECU.
 */
void ecu_sim_get_last_rx(ecu_sim_last_rx_t *out_info);

#endif /* ECU_SIM_H */
