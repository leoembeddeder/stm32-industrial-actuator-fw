#include "pid_controller.h"

#include <stddef.h>

static float clamp_f(float val, float lo, float hi)
{
    if (val < lo) {
        return lo;
    }
    if (val > hi) {
        return hi;
    }
    return val;
}

static float abs_f(float val)
{
    return (val < 0.0f) ? -val : val;
}

bool pid_init(pid_controller_t *pid, const pid_config_t *cfg)
{
    if ((pid == NULL) || (cfg == NULL)) {
        return false;
    }
    if ((cfg->dt_s <= 0.0f) ||
        (cfg->out_min >= cfg->out_max) ||
        (cfg->integral_min > cfg->integral_max) ||
        (cfg->deadband < 0.0f) ||
        (cfg->d_filter_alpha <= 0.0f) ||
        (cfg->d_filter_alpha > 1.0f)) {
        return false;
    }

    pid->cfg = *cfg;
    pid_reset(pid);
    return true;
}

void pid_reset(pid_controller_t *pid)
{
    if (pid == NULL) {
        return;
    }
    pid->integral = 0.0f;
    pid->prev_measurement = 0.0f;
    pid->prev_derivative = 0.0f;
    pid->initialized = false;
}

int32_t pid_compute(pid_controller_t *pid, float setpoint, float measurement)
{
    if ((pid == NULL) || (pid->cfg.dt_s <= 0.0f)) {
        return 0;
    }

    float error = setpoint - measurement;

    /* Deadband suppresses hunting/chattering around the target position. */
    if (abs_f(error) <= pid->cfg.deadband) {
        pid->prev_measurement = measurement;
        pid->prev_derivative = 0.0f;
        pid->initialized = true;
        return 0;
    }

    float p_term = pid->cfg.kp * error;

    /* Derivative-on-measurement avoids setpoint step kick. */
    float raw_d = 0.0f;
    if (!pid->initialized) {
        pid->initialized = true;
    } else {
        raw_d = -(measurement - pid->prev_measurement) / pid->cfg.dt_s;
    }
    pid->prev_measurement = measurement;

    float filtered_d = pid->prev_derivative +
                       pid->cfg.d_filter_alpha * (raw_d - pid->prev_derivative);
    pid->prev_derivative = filtered_d;
    float d_term = pid->cfg.kd * filtered_d;

    /* Conditional integration + clamping anti-windup. */
    float next_integral = pid->integral + (error * pid->cfg.dt_s);
    next_integral = clamp_f(next_integral,
                            pid->cfg.integral_min,
                            pid->cfg.integral_max);

    float tentative_out = p_term + (pid->cfg.ki * next_integral) + d_term;
    bool saturating_high = (tentative_out > pid->cfg.out_max) && (error > 0.0f);
    bool saturating_low  = (tentative_out < pid->cfg.out_min) && (error < 0.0f);

    if (!saturating_high && !saturating_low) {
        pid->integral = next_integral;
    } else {
        pid->integral = clamp_f(pid->integral,
                                pid->cfg.integral_min,
                                pid->cfg.integral_max);
    }

    float output = p_term + (pid->cfg.ki * pid->integral) + d_term;
    output = clamp_f(output, pid->cfg.out_min, pid->cfg.out_max);

    return (output >= 0.0f) ? (int32_t)(output + 0.5f)
                            : (int32_t)(output - 0.5f);
}
