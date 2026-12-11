#ifndef PID_CONTROLLER_H
#define PID_CONTROLLER_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Discrete PID configuration parameters.
 */
typedef struct {
    float kp;             /**< Proportional gain. */
    float ki;             /**< Integral gain (1/s scaled). */
    float kd;             /**< Derivative gain (s scaled). */
    float dt_s;           /**< Fixed sample period in seconds (> 0). */
    float out_min;        /**< Minimum output clamp (e.g., -1000.0f). */
    float out_max;        /**< Maximum output clamp (e.g., 1000.0f). */
    float integral_min;   /**< Anti-windup integral state lower clamp. */
    float integral_max;   /**< Anti-windup integral state upper clamp. */
    float deadband;       /**< Error deadband around setpoint (>= 0). */
    float d_filter_alpha; /**< Derivative LPF alpha in (0.0f, 1.0f]. */
} pid_config_t;

/**
 * @brief Discrete PID runtime state (zero dynamic allocation).
 */
typedef struct {
    pid_config_t cfg;
    float        integral;
    float        prev_measurement;
    float        prev_derivative;
    bool         initialized;
} pid_controller_t;

/**
 * @brief Initialize PID controller with validated configuration.
 *
 * @param pid Pointer to PID instance.
 * @param cfg Pointer to configuration struct.
 * @return true on valid configuration, false otherwise.
 */
bool pid_init(pid_controller_t *pid, const pid_config_t *cfg);

/**
 * @brief Reset PID integrator and derivative history.
 *
 * @param pid Pointer to PID instance.
 */
void pid_reset(pid_controller_t *pid);

/**
 * @brief Execute one discrete PID step with derivative-on-measurement,
 *        deadband suppression, and conditional-integration anti-windup.
 *
 * @param pid         Pointer to PID instance.
 * @param setpoint    Target value.
 * @param measurement Current process variable.
 * @return Clamped signed integer drive command in [out_min, out_max].
 */
int32_t pid_compute(pid_controller_t *pid, float setpoint, float measurement);

#ifdef __cplusplus
}
#endif

#endif /* PID_CONTROLLER_H */
