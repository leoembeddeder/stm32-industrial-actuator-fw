#include "actuator_fsm.h"

#include <stddef.h>

static int32_t clamp_i32(int32_t val, int32_t lo, int32_t hi)
{
    if (val < lo) {
        return lo;
    }
    if (val > hi) {
        return hi;
    }
    return val;
}

static int32_t abs_i32(int32_t val)
{
    return (val < 0) ? -val : val;
}

static uint32_t evaluate_active_faults(const actuator_fsm_t *fsm,
                                        const actuator_sensor_data_t *sensors)
{
    uint32_t faults = FAULT_NONE;

    if (sensors->estop_active) {
        faults |= (uint32_t)FAULT_ESTOP;
    }

    if (sensors->motor_current_ma > fsm->cfg.max_current_ma) {
        faults |= (uint32_t)FAULT_OVERCURRENT;
    }

    if ((sensors->feedback_mv < fsm->cfg.sensor_min_mv) ||
        (sensors->feedback_mv > fsm->cfg.sensor_max_mv)) {
        faults |= (uint32_t)FAULT_SENSOR_RANGE;
    }

    if (fsm->cfg.comm_timeout_ms > 0U) {
        uint32_t comm_age_ms = sensors->timestamp_ms - sensors->last_comm_rx_ms;
        if (comm_age_ms > fsm->cfg.comm_timeout_ms) {
            faults |= (uint32_t)FAULT_COMM_TIMEOUT;
        }
    }

    if ((fsm->state == STATE_MOVING) && (fsm->cfg.travel_timeout_ms > 0U)) {
        if (fsm->state_elapsed_ms >= fsm->cfg.travel_timeout_ms) {
            faults |= (uint32_t)FAULT_TRAVEL_TIMEOUT;
        }
    }

    return faults;
}

bool actuator_fsm_init(actuator_fsm_t *fsm,
                       const actuator_fsm_config_t *fsm_cfg,
                       const pid_config_t *pid_cfg)
{
    if ((fsm == NULL) || (fsm_cfg == NULL) || (pid_cfg == NULL)) {
        return false;
    }
    if ((fsm_cfg->sensor_min_mv > fsm_cfg->sensor_max_mv) ||
        (fsm_cfg->position_tolerance < 0)) {
        return false;
    }
    if (!pid_init(&fsm->pid, pid_cfg)) {
        return false;
    }

    fsm->cfg = *fsm_cfg;
    fsm->state = STATE_INIT;
    fsm->active_faults = FAULT_NONE;
    fsm->latched_faults = FAULT_NONE;
    fsm->state_elapsed_ms = 0U;
    fsm->last_target_permille = 0;
    fsm->calibrated = false;
    return true;
}

void actuator_fsm_step(actuator_fsm_t *fsm,
                       const actuator_command_t *cmd,
                       const actuator_sensor_data_t *sensors,
                       actuator_output_t *out)
{
    if ((fsm == NULL) || (cmd == NULL) || (sensors == NULL) || (out == NULL)) {
        if (out != NULL) {
            out->state = STATE_SAFE_STOP;
            out->motor_drive = 0;
            out->brake_engaged = true;
        }
        return;
    }

    int32_t target = clamp_i32(cmd->target_permille,
                               ACTUATOR_POS_MIN_PERMILLE,
                               ACTUATOR_POS_MAX_PERMILLE);

    uint32_t active = evaluate_active_faults(fsm, sensors);
    fsm->active_faults = active;
    fsm->latched_faults |= active;

    int32_t drive = 0;
    bool brake = true;

    /* Priority 1: Emergency stop or commanded safe-stop overrides all states. */
    if (((active & (uint32_t)FAULT_ESTOP) != 0U) || cmd->safe_stop_req) {
        if (fsm->state != STATE_SAFE_STOP) {
            fsm->state = STATE_SAFE_STOP;
            fsm->state_elapsed_ms = 0U;
            pid_reset(&fsm->pid);
        }
        drive = 0;
        brake = true;
    } else if (fsm->state == STATE_SAFE_STOP) {
        /* Explicit fault_reset required once all fault conditions clear. */
        if ((active == (uint32_t)FAULT_NONE) && cmd->fault_reset) {
            fsm->latched_faults = FAULT_NONE;
            fsm->state = STATE_IDLE;
            fsm->state_elapsed_ms = 0U;
            pid_reset(&fsm->pid);
        }
        drive = 0;
        brake = true;
    } else if ((fsm->latched_faults != (uint32_t)FAULT_NONE) ||
               (active != (uint32_t)FAULT_NONE)) {
        /* Priority 2: Any active or latched fault forces STATE_FAULT & drive=0. */
        if (fsm->state != STATE_FAULT) {
            fsm->state = STATE_FAULT;
            fsm->state_elapsed_ms = 0U;
            pid_reset(&fsm->pid);
        } else if ((active == (uint32_t)FAULT_NONE) && cmd->fault_reset) {
            fsm->latched_faults = FAULT_NONE;
            fsm->state = STATE_IDLE;
            fsm->state_elapsed_ms = 0U;
            pid_reset(&fsm->pid);
        }
        drive = 0;
        brake = true;
    } else {
        /* Normal deterministic state execution (no active/latched faults). */
        switch (fsm->state) {
        case STATE_INIT:
            fsm->state_elapsed_ms += ACTUATOR_TICK_MS;
            if (fsm->state_elapsed_ms >= fsm->cfg.init_settle_ms) {
                fsm->state = STATE_IDLE;
                fsm->state_elapsed_ms = 0U;
            }
            drive = 0;
            brake = true;
            break;

        case STATE_IDLE:
            drive = 0;
            brake = true;
            if (cmd->calibrate_req) {
                fsm->state = STATE_CALIBRATING;
                fsm->state_elapsed_ms = 0U;
                fsm->calibrated = false;
                pid_reset(&fsm->pid);
            } else if (cmd->move_enable) {
                fsm->last_target_permille = target;
                if (abs_i32(target - sensors->position_permille) <=
                    fsm->cfg.position_tolerance) {
                    fsm->state = STATE_HOLDING;
                    fsm->state_elapsed_ms = 0U;
                } else {
                    fsm->state = STATE_MOVING;
                    fsm->state_elapsed_ms = 0U;
                    pid_reset(&fsm->pid);
                    drive = pid_compute(&fsm->pid,
                                        (float)target,
                                        (float)sensors->position_permille);
                    drive = clamp_i32(drive,
                                      ACTUATOR_DRIVE_MIN,
                                      ACTUATOR_DRIVE_MAX);
                    brake = false;
                    fsm->state_elapsed_ms += ACTUATOR_TICK_MS;
                }
            }
            break;

        case STATE_CALIBRATING:
            fsm->state_elapsed_ms += ACTUATOR_TICK_MS;
            if (fsm->state_elapsed_ms >= fsm->cfg.calibration_time_ms) {
                fsm->calibrated = true;
                fsm->state = STATE_IDLE;
                fsm->state_elapsed_ms = 0U;
                drive = 0;
                brake = true;
            } else {
                uint32_t half_time = fsm->cfg.calibration_time_ms / 2U;
                drive = (fsm->state_elapsed_ms <= half_time) ? -250 : 250;
                brake = false;
            }
            break;

        case STATE_MOVING:
            if (!cmd->move_enable) {
                fsm->state = STATE_IDLE;
                fsm->state_elapsed_ms = 0U;
                pid_reset(&fsm->pid);
                drive = 0;
                brake = true;
            } else {
                if (target != fsm->last_target_permille) {
                    fsm->last_target_permille = target;
                    fsm->state_elapsed_ms = 0U;
                }

                if (abs_i32(target - sensors->position_permille) <=
                    fsm->cfg.position_tolerance) {
                    fsm->state = STATE_HOLDING;
                    fsm->state_elapsed_ms = 0U;
                    pid_reset(&fsm->pid);
                    drive = 0;
                    brake = true;
                } else {
                    drive = pid_compute(&fsm->pid,
                                        (float)target,
                                        (float)sensors->position_permille);
                    drive = clamp_i32(drive,
                                      ACTUATOR_DRIVE_MIN,
                                      ACTUATOR_DRIVE_MAX);
                    brake = false;
                    fsm->state_elapsed_ms += ACTUATOR_TICK_MS;
                }
            }
            break;

        case STATE_HOLDING:
            drive = 0;
            brake = true;
            if (!cmd->move_enable) {
                fsm->state = STATE_IDLE;
                fsm->state_elapsed_ms = 0U;
            } else if (cmd->calibrate_req) {
                fsm->state = STATE_CALIBRATING;
                fsm->state_elapsed_ms = 0U;
                fsm->calibrated = false;
            } else if (abs_i32(target - sensors->position_permille) >
                       fsm->cfg.position_tolerance) {
                fsm->last_target_permille = target;
                fsm->state = STATE_MOVING;
                fsm->state_elapsed_ms = 0U;
                pid_reset(&fsm->pid);
                drive = pid_compute(&fsm->pid,
                                    (float)target,
                                    (float)sensors->position_permille);
                drive = clamp_i32(drive,
                                  ACTUATOR_DRIVE_MIN,
                                  ACTUATOR_DRIVE_MAX);
                brake = false;
                fsm->state_elapsed_ms += ACTUATOR_TICK_MS;
            }
            break;

        case STATE_FAULT:
        case STATE_SAFE_STOP:
        default:
            fsm->state = STATE_SAFE_STOP;
            drive = 0;
            brake = true;
            break;
        }
    }

    out->state = fsm->state;
    out->motor_drive = drive;
    out->active_faults = fsm->active_faults;
    out->latched_faults = fsm->latched_faults;
    out->brake_engaged = brake;
    out->calibrated = fsm->calibrated;
}
