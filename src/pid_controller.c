#include "pid_controller.h"

#include <math.h>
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

bool pid_config_is_valid(const pid_config_t *cfg)
{
    if (cfg == NULL) {
        return false;
    }
    if (!isfinite(cfg->kp) || !isfinite(cfg->ki) || !isfinite(cfg->kd) ||
        !isfinite(cfg->dt_s) || !isfinite(cfg->out_min) || !isfinite(cfg->out_max) ||
        !isfinite(cfg->integral_min) || !isfinite(cfg->integral_max) ||
        !isfinite(cfg->deadband) || !isfinite(cfg->d_filter_alpha) ||
        !isfinite(cfg->min_effective_drive) || !isfinite(cfg->max_slew_per_step)) {
        return false;
    }
    if ((cfg->kp < 0.0f) || (cfg->ki < 0.0f) || (cfg->kd < 0.0f) ||
        (cfg->dt_s <= 0.0f) ||
        (cfg->out_min >= cfg->out_max) ||
        (cfg->integral_min > cfg->integral_max) ||
        (cfg->deadband < 0.0f) ||
        (cfg->d_filter_alpha <= 0.0f) ||
        (cfg->d_filter_alpha > 1.0f) ||
        (cfg->min_effective_drive < 0.0f) ||
        (cfg->min_effective_drive > cfg->out_max) ||
        (cfg->max_slew_per_step < 0.0f)) {
        return false;
    }
    return true;
}

bool pid_init(pid_controller_t *pid, const pid_config_t *cfg)
{
    if ((pid == NULL) || !pid_config_is_valid(cfg)) {
        return false;
    }

    pid->cfg = *cfg;
    pid_reset(pid);
    return true;
}

bool pid_update_config(pid_controller_t *pid, const pid_config_t *cfg)
{
    if ((pid == NULL) || !pid_config_is_valid(cfg)) {
        return false;
    }
    pid->cfg = *cfg;
    pid->integral = clamp_f(pid->integral, cfg->integral_min, cfg->integral_max);
    pid->prev_output = clamp_f(pid->prev_output, cfg->out_min, cfg->out_max);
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
    pid->prev_output = 0.0f;
    pid->initialized = false;
}

int32_t pid_compute(pid_controller_t *pid, float setpoint, float measurement)
{
    if ((pid == NULL) || (pid->cfg.dt_s <= 0.0f) ||
        !isfinite(setpoint) || !isfinite(measurement)) {
        return 0;
    }

    float error = setpoint - measurement;

    /* Deadband suppresses hunting/chattering around the target position. */
    if (abs_f(error) <= pid->cfg.deadband) {
        pid->prev_measurement = measurement;
        pid->prev_derivative = 0.0f;
        pid->prev_output = 0.0f;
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

    /* Conditional integration + clamping anti-windup (including slew clamping). */
    float next_integral = pid->integral + (error * pid->cfg.dt_s);
    next_integral = clamp_f(next_integral,
                            pid->cfg.integral_min,
                            pid->cfg.integral_max);

    float tentative_out = p_term + (pid->cfg.ki * next_integral) + d_term;

    /* Apply stiction deadzone feed-forward only when drive intent is non-zero. */
    if (pid->cfg.min_effective_drive > 0.0f) {
        if ((tentative_out > 0.0f) && (tentative_out < pid->cfg.min_effective_drive)) {
            tentative_out = pid->cfg.min_effective_drive;
        } else if ((tentative_out < 0.0f) && (tentative_out > -pid->cfg.min_effective_drive)) {
            tentative_out = -pid->cfg.min_effective_drive;
        }
    }

    bool saturating_high = (tentative_out > pid->cfg.out_max) && (error > 0.0f);
    bool saturating_low  = (tentative_out < pid->cfg.out_min) && (error < 0.0f);

    bool slew_limited_high = false;
    bool slew_limited_low  = false;
    if (pid->cfg.max_slew_per_step > 0.0f) {
        slew_limited_high = ((tentative_out - pid->prev_output) > pid->cfg.max_slew_per_step) &&
                            (error > 0.0f);
        slew_limited_low  = ((pid->prev_output - tentative_out) > pid->cfg.max_slew_per_step) &&
                            (error < 0.0f);
    }

    if (!saturating_high && !saturating_low && !slew_limited_high && !slew_limited_low) {
        pid->integral = next_integral;
    } else {
        pid->integral = clamp_f(pid->integral,
                                pid->cfg.integral_min,
                                pid->cfg.integral_max);
    }

    float output = p_term + (pid->cfg.ki * pid->integral) + d_term;
    if (pid->cfg.min_effective_drive > 0.0f) {
        if ((output > 0.0f) && (output < pid->cfg.min_effective_drive)) {
            output = pid->cfg.min_effective_drive;
        } else if ((output < 0.0f) && (output > -pid->cfg.min_effective_drive)) {
            output = -pid->cfg.min_effective_drive;
        }
    }

    if (pid->cfg.max_slew_per_step > 0.0f) {
        float lo_slew = pid->prev_output - pid->cfg.max_slew_per_step;
        float hi_slew = pid->prev_output + pid->cfg.max_slew_per_step;
        output = clamp_f(output, lo_slew, hi_slew);
    }

    output = clamp_f(output, pid->cfg.out_min, pid->cfg.out_max);
    pid->prev_output = output;

    return (output >= 0.0f) ? (int32_t)(output + 0.5f)
                            : (int32_t)(output - 0.5f);
}
