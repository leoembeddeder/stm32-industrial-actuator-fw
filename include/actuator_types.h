#ifndef ACTUATOR_TYPES_H
#define ACTUATOR_TYPES_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Fixed control loop period in milliseconds (100 Hz deterministic tick).
 */
#define ACTUATOR_TICK_MS 10U

/**
 * @brief Normalized actuator position bounds in permille (0.0% to 100.0%).
 */
#define ACTUATOR_POS_MIN_PERMILLE 0
#define ACTUATOR_POS_MAX_PERMILLE 1000

/**
 * @brief Normalized motor PWM drive bounds (-100.0% to +100.0%).
 */
#define ACTUATOR_DRIVE_MIN (-1000)
#define ACTUATOR_DRIVE_MAX 1000

/**
 * @brief Fault bitmask flags for industrial valve actuator diagnostics.
 */
typedef enum {
    FAULT_NONE           = 0x00U,
    FAULT_OVERCURRENT    = (1U << 0),
    FAULT_SENSOR_RANGE   = (1U << 1),
    FAULT_COMM_TIMEOUT   = (1U << 2),
    FAULT_TRAVEL_TIMEOUT = (1U << 3),
    FAULT_ESTOP          = (1U << 4),
    FAULT_CAL_FAILED     = (1U << 5),
    FAULT_HW_BREAK       = (1U << 6)
} actuator_fault_t;

/**
 * @brief Deterministic finite-state machine states.
 */
typedef enum {
    STATE_INIT = 0,
    STATE_IDLE,
    STATE_MOVING,
    STATE_HOLDING,
    STATE_CALIBRATING,
    STATE_FAULT,
    STATE_SAFE_STOP
} actuator_state_t;

/**
 * @brief Sub-states for mechanical end-stop auto-calibration.
 */
typedef enum {
    CAL_PHASE_IDLE = 0,
    CAL_PHASE_SEEK_MIN,
    CAL_PHASE_SETTLE_MIN,
    CAL_PHASE_SEEK_MAX,
    CAL_PHASE_SETTLE_MAX
} actuator_cal_phase_t;

/**
 * @brief Potentiometer/analog end-stop calibration record.
 */
typedef struct {
    uint16_t min_mv;   /**< Raw mV corresponding to 0 permille (closed). */
    uint16_t max_mv;   /**< Raw mV corresponding to 1000 permille (open). */
    bool     valid;    /**< True when calibration bounds are verified. */
    bool     inverted; /**< True if physical wiring decreases mV as valve opens. */
} actuator_cal_data_t;

/**
 * @brief Sampled sensor and fieldbus timing inputs for one control tick.
 */
typedef struct {
    uint16_t feedback_mv;      /**< Raw analog position feedback in millivolts. */
    uint16_t motor_current_ma; /**< Measured H-bridge motor current in mA. */
    bool     estop_active;     /**< Hardware emergency-stop input active. */
    bool     hw_break_tripped; /**< TIM1 BKIN hardware break latch active. */
    uint32_t timestamp_ms;     /**< Monotonic system tick in milliseconds. */
    uint32_t last_comm_rx_ms;  /**< Timestamp of last valid Modbus RTU frame. */
    bool     comm_seen;        /**< True after first valid Modbus RTU frame. */
} actuator_sensor_data_t;

/**
 * @brief Command inputs from local operator interface or Modbus RTU.
 */
typedef struct {
    int32_t target_permille; /**< Desired valve position [0..1000]. */
    bool    move_enable;     /**< Closed-loop positioning enable. */
    bool    calibrate_req;   /**< Request stroke calibration cycle. */
    bool    fault_reset;     /**< Explicit operator fault-latch clear pulse. */
    bool    safe_stop_req;   /**< Commanded transition to safe-stop state. */
} actuator_command_t;

/**
 * @brief Actuator outputs and diagnostic status for one control tick.
 */
typedef struct {
    actuator_state_t     state;             /**< Current FSM state. */
    actuator_cal_phase_t cal_phase;         /**< Active calibration sub-phase. */
    int32_t              position_permille; /**< Calibrated valve position [0..1000]. */
    int32_t              motor_drive;       /**< Signed drive output [-1000..1000]. */
    uint32_t             active_faults;     /**< Currently present fault bitmask. */
    uint32_t             latched_faults;    /**< Latched faults awaiting reset. */
    uint16_t             i2t_load_permille; /**< Thermal I2t budget utilization [0..1000]. */
    bool                 brake_engaged;     /**< Fail-safe mechanical/electronic hold. */
    bool                 calibrated;        /**< True after calibration completes. */
} actuator_output_t;

#ifdef __cplusplus
}
#endif

#endif /* ACTUATOR_TYPES_H */
