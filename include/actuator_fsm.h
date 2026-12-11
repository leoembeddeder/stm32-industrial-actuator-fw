#ifndef ACTUATOR_FSM_H
#define ACTUATOR_FSM_H

#include "actuator_types.h"
#include "pid_controller.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Configuration thresholds and timeouts for the actuator FSM.
 */
typedef struct {
    uint16_t max_current_ma;      /**< Overcurrent fault threshold in mA. */
    uint16_t sensor_min_mv;       /**< Minimum valid analog feedback in mV. */
    uint16_t sensor_max_mv;       /**< Maximum valid analog feedback in mV. */
    uint32_t comm_timeout_ms;     /**< Modbus watchdog timeout (0 = disabled). */
    uint32_t travel_timeout_ms;   /**< Maximum allowed move duration in ms. */
    uint32_t calibration_time_ms; /**< Calibration sequence duration in ms. */
    int32_t  position_tolerance;  /**< Arrival tolerance in permille. */
    uint32_t init_settle_ms;      /**< Startup settle duration before IDLE. */
} actuator_fsm_config_t;

/**
 * @brief Complete actuator FSM context (statically allocatable).
 */
typedef struct {
    actuator_fsm_config_t cfg;
    pid_controller_t      pid;
    actuator_state_t      state;
    uint32_t              active_faults;
    uint32_t              latched_faults;
    uint32_t              state_elapsed_ms;
    int32_t               last_target_permille;
    bool                  calibrated;
} actuator_fsm_t;

/**
 * @brief Initialize the actuator finite-state machine and embedded PID.
 *
 * @param fsm     Pointer to FSM context.
 * @param fsm_cfg Pointer to FSM configuration.
 * @param pid_cfg Pointer to PID configuration.
 * @return true if parameters are valid, false otherwise.
 */
bool actuator_fsm_init(actuator_fsm_t *fsm,
                       const actuator_fsm_config_t *fsm_cfg,
                       const pid_config_t *pid_cfg);

/**
 * @brief Execute one deterministic 10 ms control & safety step.
 *
 * @param fsm     Pointer to FSM context.
 * @param cmd     Current operator/fieldbus command.
 * @param sensors Current sampled sensor measurements.
 * @param out     Output structure populated with state, drive, and faults.
 */
void actuator_fsm_step(actuator_fsm_t *fsm,
                       const actuator_command_t *cmd,
                       const actuator_sensor_data_t *sensors,
                       actuator_output_t *out);

#ifdef __cplusplus
}
#endif

#endif /* ACTUATOR_FSM_H */
