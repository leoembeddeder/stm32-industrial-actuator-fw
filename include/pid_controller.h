#ifndef PID_CONTROLLER_H
#define PID_CONTROLLER_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Discrete PID configuration parameters for geared actuator control.
 */
typedef struct {
    float kp;                  /**< Proportional gain. */
    float ki;                  /**< Integral gain (1/s scaled). */
    float kd;                  /**< Derivative gain (s scaled). */
    float dt_s;                /**< Fixed sample period in seconds (> 0). */
    float out_min;             /**< Minimum output clamp (e.g., -1000.0f). */
    float out_max;             /**< Maximum output clamp (e.g., 1000.0f). */
    float integral_min;        /**< Anti-windup integral state lower clamp. */
    float integral_max;        /**< Anti-windup integral state upper clamp. */
    float deadband;            /**< Error deadband around setpoint (>= 0). */
    float d_filter_alpha;      /**< Derivative LPF alpha in (0.0f, 1.0f]. */
    float min_effective_drive; /**< Stiction deadzone compensation >= 0 (0 = off). */
    float max_slew_per_step;   /**< Max drive delta per step >= 0 (0 = unlimited). */
} pid_config_t;

/**
 * @brief Discrete PID runtime state (zero dynamic allocation).
 */
typedef struct {
    pid_config_t cfg;
    float        integral;
    float        prev_measurement;
    float        prev_derivative;
    float        prev_output;
    bool         initialized;
} pid_controller_t;

/**
 * @brief Validate a PID configuration struct.
 */
bool pid_config_is_valid(const pid_config_t *cfg);

/**
 * @brief Initialize PID controller with validated configuration.
 */
bool pid_init(pid_controller_t *pid, const pid_config_t *cfg);

/**
 * @brief Update PID gains/limits online without wiping integrator state.
 */
bool pid_update_config(pid_controller_t *pid, const pid_config_t *cfg);

/**
 * @brief Reset PID integrator, derivative history, and slew memory.
 */
void pid_reset(pid_controller_t *pid);

/**
 * @brief Execute one discrete PID step with derivative-on-measurement,
 *        deadzone compensation, slew-rate limiting, and conditional-integration
 *        anti-windup.
 */
int32_t pid_compute(pid_controller_t *pid, float setpoint, float measurement);

#ifdef __cplusplus
}
#endif

#endif /* PID_CONTROLLER_H */
