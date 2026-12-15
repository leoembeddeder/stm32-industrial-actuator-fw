#ifndef ACTUATOR_APP_H
#define ACTUATOR_APP_H

#include <stdbool.h>
#include <stdint.h>

#include "actuator_fsm.h"
#include "actuator_modbus_map.h"
#include "modbus_rtu.h"
#include "nvm_store.h"
#include "ring_buffer.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Current sense scaling: 333.3 mV/A -> 3 mA per mV (0..3300 mV = 0..9900 mA).
 */
#define ACTUATOR_CURR_MA_PER_MV 3U

#define ACTUATOR_APP_RX_RB_CAP  512U

/**
 * @brief Top-level statically allocated firmware application context.
 */
typedef struct {
    actuator_fsm_t        fsm;
    modbus_rtu_ctx_t      mb_ctx;
    modbus_rtu_rx_t       mb_rx;
    actuator_modbus_map_t mb_map;
    nvm_store_t           nvm;
    nvm_payload_t         nvm_payload;
    nvm_load_status_t     boot_nvm_status;
    ring_buffer_t         rx_rb;
    uint8_t               rx_rb_storage[ACTUATOR_APP_RX_RB_CAP];
    actuator_output_t     last_out;
    actuator_state_t      prev_state;
    uint32_t              last_comm_rx_ms;
    bool                  comm_seen;
    uint32_t              uptime_ms_accum;
    uint32_t              uptime_s;
    uint16_t              wcet_us;
    uint8_t               active_baud_code;
} actuator_app_t;

/**
 * @brief Initialize full actuator firmware stack from NVM (or factory defaults).
 */
bool actuator_app_init(actuator_app_t *app);

/**
 * @brief Drain HAL UART RX buffer, run RTU T1.5/T3.5 framer, and reply async.
 */
void actuator_app_poll_comm(actuator_app_t *app, uint32_t now_ms, uint32_t now_us);

/**
 * @brief Execute one deterministic 10 ms control, protection, and NVM/telemetry step.
 */
void actuator_app_step_10ms(actuator_app_t *app, uint32_t now_ms);

#ifdef __cplusplus
}
#endif

#endif /* ACTUATOR_APP_H */
