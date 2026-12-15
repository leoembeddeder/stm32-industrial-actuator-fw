#ifndef ACTUATOR_FSM_H
#define ACTUATOR_FSM_H

#include "actuator_types.h"
#include "pid_controller.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Configuration thresholds, thermal limits, and calibration parameters.
 */
typedef struct {
    /* Electrical & thermal protection */
    uint16_t rated_current_ma;   /**< Continuous motor current rating in mA. */
    uint16_t hard_current_ma;    /**< Instantaneous short-circuit trip in mA. */
    uint32_t i2t_trip_a2_ms;     /**< Thermal I2t trip limit in A^2*ms (0 = off). */
    uint32_t inrush_blank_ms;    /**< Startup/reversal I2t blanking window in ms. */

    /* Sensor & communication supervision */
    uint16_t sensor_min_mv;      /**< Minimum valid analog feedback in mV. */
    uint16_t sensor_max_mv;      /**< Maximum valid analog feedback in mV. */
    uint32_t comm_timeout_ms;    /**< Modbus watchdog timeout in ms (0 = off). */
    bool     require_comm_on_boot; /**< Arm comm watchdog before 1st frame. */

    /* Motion & stall supervision */
    uint32_t travel_timeout_ms;  /**< Max stall window without progress in ms. */
    int32_t  stall_min_progress_permille; /**< Min progress to reset stall timer. */
    int32_t  stall_min_drive;    /**< Drive threshold above which stall runs. */
    int32_t  arrival_tolerance;  /**< Band to transition MOVING -> HOLDING. */
    int32_t  reengage_tolerance; /**< Band to leave HOLDING -> MOVING. */
    uint32_t settle_confirm_ms;  /**< Dwell inside arrival_tolerance before brake. */
    uint32_t init_settle_ms;     /**< Startup settle duration before IDLE. */

    /* Mechanical end-stop auto-calibration */
    int32_t  cal_drive;            /**< Calibration PWM drive magnitude [100..1000]. */
    uint16_t cal_stall_current_ma; /**< Current threshold indicating end-stop. */
    uint16_t cal_still_mv;         /**< Max ADC delta considered stationary. */
    uint32_t cal_stall_confirm_ms; /**< Dwell time at end-stop to confirm. */
    uint32_t cal_timeout_ms;       /**< Max time per calibration seek phase. */
    uint16_t cal_min_span_mv;      /**< Minimum valid electrical stroke span. */
    uint16_t default_min_mv;       /**< Uncalibrated 0 permille mV mapping. */
    uint16_t default_max_mv;       /**< Uncalibrated 1000 permille mV mapping. */
} actuator_fsm_config_t;

/**
 * @brief Complete actuator FSM context (statically allocatable).
 */
typedef struct {
    actuator_fsm_config_t cfg;
    pid_controller_t      pid;
    actuator_cal_data_t   cal;
    actuator_state_t      state;
    actuator_cal_phase_t  cal_phase;
    uint32_t              active_faults;
    uint32_t              latched_faults;
    uint32_t              state_elapsed_ms;
    uint32_t              stall_elapsed_ms;
    uint32_t              settle_elapsed_ms;
    uint32_t              inrush_timer_ms;
    uint64_t              i2t_accum_ma2_ms;
    int32_t               last_target_permille;
    int32_t               progress_anchor_pos;
    int8_t                prev_drive_sign;
    uint32_t              cal_phase_elapsed_ms;
    uint32_t              cal_stall_ms;
    uint16_t              cal_anchor_mv;
    uint16_t              cal_min_candidate_mv;
    uint32_t              cycle_count;
    bool                  calibrated;
} actuator_fsm_t;

/**
 * @brief Validate FSM config parameters.
 */
bool actuator_fsm_config_is_valid(const actuator_fsm_config_t *fsm_cfg);

/**
 * @brief Initialize the actuator finite-state machine and embedded PID.
 */
bool actuator_fsm_init(actuator_fsm_t *fsm,
                       const actuator_fsm_config_t *fsm_cfg,
                       const pid_config_t *pid_cfg);

/**
 * @brief Apply previously persisted calibration record (e.g., from NVM).
 */
bool actuator_fsm_set_calibration(actuator_fsm_t *fsm,
                                  const actuator_cal_data_t *cal);

/**
 * @brief Scale raw feedback mV into [0..1000] permille using active calibration.
 */
int32_t actuator_fsm_scale_position(const actuator_fsm_t *fsm, uint16_t feedback_mv);

/**
 * @brief Execute one deterministic 10 ms control & safety step.
 */
void actuator_fsm_step(actuator_fsm_t *fsm,
                       const actuator_command_t *cmd,
                       const actuator_sensor_data_t *sensors,
                       actuator_output_t *out);

#ifdef __cplusplus
}
#endif

#endif /* ACTUATOR_FSM_H */
