#include "actuator_fsm.h"

#include <stddef.h>

#define CAL_SETTLE_MS 100U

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

static int8_t sign_i32(int32_t val)
{
    if (val > 0) {
        return 1;
    }
    if (val < 0) {
        return -1;
    }
    return 0;
}

static uint64_t i2t_limit_ma2_ms(const actuator_fsm_config_t *cfg)
{
    return (uint64_t)cfg->i2t_trip_a2_ms * 1000000ULL;
}

static void update_thermal_i2t(actuator_fsm_t *fsm,
                               const actuator_sensor_data_t *sensors,
                               int32_t applied_drive)
{
    int8_t drive_sign = sign_i32(applied_drive);
    if ((drive_sign != 0) && (drive_sign != fsm->prev_drive_sign)) {
        fsm->inrush_timer_ms = 0U;
    } else if (drive_sign != 0) {
        if (fsm->inrush_timer_ms < UINT32_MAX - ACTUATOR_TICK_MS) {
            fsm->inrush_timer_ms += ACTUATOR_TICK_MS;
        }
    } else {
        fsm->inrush_timer_ms = 0U;
    }
    fsm->prev_drive_sign = drive_sign;

    uint64_t limit = i2t_limit_ma2_ms(&fsm->cfg);
    if (limit == 0ULL) {
        fsm->i2t_accum_ma2_ms = 0ULL;
        return;
    }

    uint64_t i_sq  = (uint64_t)sensors->motor_current_ma * (uint64_t)sensors->motor_current_ma;
    uint64_t ir_sq = (uint64_t)fsm->cfg.rated_current_ma * (uint64_t)fsm->cfg.rated_current_ma;

    if (i_sq > ir_sq) {
        bool inrush_blanked = (drive_sign != 0) &&
                              (fsm->inrush_timer_ms <= fsm->cfg.inrush_blank_ms);
        if (!inrush_blanked) {
            uint64_t add = (i_sq - ir_sq) * (uint64_t)ACTUATOR_TICK_MS;
            if (fsm->i2t_accum_ma2_ms <= limit) {
                fsm->i2t_accum_ma2_ms += add;
                if (fsm->i2t_accum_ma2_ms > limit) {
                    fsm->i2t_accum_ma2_ms = limit;
                }
            }
        }
    } else {
        uint64_t cool = (((ir_sq - i_sq) / 4ULL) + (ir_sq / 16ULL)) * (uint64_t)ACTUATOR_TICK_MS;
        if (fsm->i2t_accum_ma2_ms > cool) {
            fsm->i2t_accum_ma2_ms -= cool;
        } else {
            fsm->i2t_accum_ma2_ms = 0ULL;
        }
    }
}

static uint32_t evaluate_active_faults(const actuator_fsm_t *fsm,
                                       const actuator_sensor_data_t *sensors)
{
    uint32_t faults = FAULT_NONE;

    if (sensors->estop_active) {
        faults |= (uint32_t)FAULT_ESTOP;
    }

    if (sensors->hw_break_tripped) {
        faults |= (uint32_t)FAULT_HW_BREAK;
    }

    if (sensors->motor_current_ma > fsm->cfg.hard_current_ma) {
        faults |= (uint32_t)FAULT_OVERCURRENT;
    } else {
        uint64_t limit = i2t_limit_ma2_ms(&fsm->cfg);
        if (limit > 0ULL) {
            bool already_overcurrent = ((fsm->active_faults & (uint32_t)FAULT_OVERCURRENT) != 0U);
            uint64_t clear_threshold = (limit * 3ULL) / 4ULL;
            if (fsm->i2t_accum_ma2_ms >= limit) {
                faults |= (uint32_t)FAULT_OVERCURRENT;
            } else if (already_overcurrent && (fsm->i2t_accum_ma2_ms > clear_threshold)) {
                faults |= (uint32_t)FAULT_OVERCURRENT;
            }
        }
    }

    if ((sensors->feedback_mv < fsm->cfg.sensor_min_mv) ||
        (sensors->feedback_mv > fsm->cfg.sensor_max_mv)) {
        faults |= (uint32_t)FAULT_SENSOR_RANGE;
    }

    if ((fsm->cfg.comm_timeout_ms > 0U) &&
        (sensors->comm_seen || fsm->cfg.require_comm_on_boot)) {
        if (sensors->timestamp_ms >= sensors->last_comm_rx_ms) {
            uint32_t comm_age_ms = sensors->timestamp_ms - sensors->last_comm_rx_ms;
            if (comm_age_ms > fsm->cfg.comm_timeout_ms) {
                faults |= (uint32_t)FAULT_COMM_TIMEOUT;
            }
        }
    }

    if ((fsm->state == STATE_MOVING) && (fsm->cfg.travel_timeout_ms > 0U)) {
        if (fsm->stall_elapsed_ms >= fsm->cfg.travel_timeout_ms) {
            faults |= (uint32_t)FAULT_TRAVEL_TIMEOUT;
        }
    }

    return faults;
}

static void enter_fault_or_safe(actuator_fsm_t *fsm, actuator_state_t target_state)
{
    if (fsm->state != target_state) {
        fsm->state = target_state;
        fsm->state_elapsed_ms = 0U;
        fsm->stall_elapsed_ms = 0U;
        fsm->settle_elapsed_ms = 0U;
        fsm->cal_phase = CAL_PHASE_IDLE;
        pid_reset(&fsm->pid);
    }
}

bool actuator_fsm_config_is_valid(const actuator_fsm_config_t *fsm_cfg)
{
    if (fsm_cfg == NULL) {
        return false;
    }
    if ((fsm_cfg->sensor_min_mv > fsm_cfg->sensor_max_mv) ||
        (fsm_cfg->rated_current_ma == 0U) ||
        (fsm_cfg->hard_current_ma < fsm_cfg->rated_current_ma) ||
        (fsm_cfg->arrival_tolerance < 0) ||
        (fsm_cfg->reengage_tolerance < fsm_cfg->arrival_tolerance) ||
        (fsm_cfg->stall_min_progress_permille < 0) ||
        (fsm_cfg->stall_min_drive < 0) ||
        (fsm_cfg->cal_drive <= 0) ||
        (fsm_cfg->cal_drive > ACTUATOR_DRIVE_MAX) ||
        (fsm_cfg->cal_min_span_mv == 0U) ||
        (fsm_cfg->default_min_mv == fsm_cfg->default_max_mv)) {
        return false;
    }
    return true;
}

bool actuator_fsm_init(actuator_fsm_t *fsm,
                       const actuator_fsm_config_t *fsm_cfg,
                       const pid_config_t *pid_cfg)
{
    if ((fsm == NULL) || !actuator_fsm_config_is_valid(fsm_cfg)) {
        return false;
    }
    if (!pid_init(&fsm->pid, pid_cfg)) {
        return false;
    }

    fsm->cfg = *fsm_cfg;
    fsm->cal.min_mv = fsm_cfg->default_min_mv;
    fsm->cal.max_mv = fsm_cfg->default_max_mv;
    fsm->cal.inverted = (fsm_cfg->default_max_mv < fsm_cfg->default_min_mv);
    fsm->cal.valid = false;

    fsm->state = STATE_INIT;
    fsm->cal_phase = CAL_PHASE_IDLE;
    fsm->active_faults = FAULT_NONE;
    fsm->latched_faults = FAULT_NONE;
    fsm->state_elapsed_ms = 0U;
    fsm->stall_elapsed_ms = 0U;
    fsm->settle_elapsed_ms = 0U;
    fsm->inrush_timer_ms = 0U;
    fsm->i2t_accum_ma2_ms = 0ULL;
    fsm->last_target_permille = 0;
    fsm->progress_anchor_pos = 0;
    fsm->prev_drive_sign = 0;
    fsm->cal_phase_elapsed_ms = 0U;
    fsm->cal_stall_ms = 0U;
    fsm->cal_anchor_mv = 0U;
    fsm->cal_min_candidate_mv = 0U;
    fsm->cycle_count = 0U;
    fsm->calibrated = false;
    return true;
}

bool actuator_fsm_set_calibration(actuator_fsm_t *fsm,
                                  const actuator_cal_data_t *cal)
{
    if ((fsm == NULL) || (cal == NULL) || !cal->valid) {
        return false;
    }
    int32_t span = abs_i32((int32_t)cal->max_mv - (int32_t)cal->min_mv);
    if (span < (int32_t)fsm->cfg.cal_min_span_mv) {
        return false;
    }
    fsm->cal = *cal;
    fsm->cal.inverted = (cal->max_mv < cal->min_mv);
    fsm->calibrated = true;
    return true;
}

int32_t actuator_fsm_scale_position(const actuator_fsm_t *fsm, uint16_t feedback_mv)
{
    if (fsm == NULL) {
        return 0;
    }
    int32_t min_mv = (int32_t)fsm->cal.min_mv;
    int32_t max_mv = (int32_t)fsm->cal.max_mv;
    int32_t span = max_mv - min_mv;
    if (span == 0) {
        return 0;
    }

    int32_t delta = (int32_t)feedback_mv - min_mv;
    int32_t abs_span = abs_i32(span);
    int32_t signed_num = (span > 0) ? (delta * ACTUATOR_POS_MAX_PERMILLE)
                                    : (-delta * ACTUATOR_POS_MAX_PERMILLE);
    int32_t pos = (signed_num >= 0) ? ((signed_num + (abs_span / 2)) / abs_span)
                                    : ((signed_num - (abs_span / 2)) / abs_span);
    return clamp_i32(pos, ACTUATOR_POS_MIN_PERMILLE, ACTUATOR_POS_MAX_PERMILLE);
}

static void start_calibration(actuator_fsm_t *fsm, uint16_t feedback_mv)
{
    fsm->state = STATE_CALIBRATING;
    fsm->cal_phase = CAL_PHASE_SEEK_MIN;
    fsm->state_elapsed_ms = 0U;
    fsm->cal_phase_elapsed_ms = 0U;
    fsm->cal_stall_ms = 0U;
    fsm->cal_anchor_mv = feedback_mv;
    fsm->cal_min_candidate_mv = feedback_mv;
    fsm->calibrated = false;
    fsm->cal.valid = false;
    fsm->inrush_timer_ms = 0U;
    pid_reset(&fsm->pid);
}

static void start_moving(actuator_fsm_t *fsm, int32_t target, int32_t pos)
{
    fsm->last_target_permille = target;
    fsm->progress_anchor_pos = pos;
    fsm->stall_elapsed_ms = 0U;
    fsm->settle_elapsed_ms = 0U;
    fsm->state = STATE_MOVING;
    fsm->state_elapsed_ms = 0U;
    fsm->cycle_count++;
    pid_reset(&fsm->pid);
}

static void step_calibrating(actuator_fsm_t *fsm,
                             const actuator_sensor_data_t *sensors,
                             int32_t *drive,
                             bool *brake)
{
    fsm->cal_phase_elapsed_ms += ACTUATOR_TICK_MS;
    fsm->state_elapsed_ms += ACTUATOR_TICK_MS;

    switch (fsm->cal_phase) {
    case CAL_PHASE_SEEK_MIN:
    case CAL_PHASE_SEEK_MAX: {
        bool seeking_min = (fsm->cal_phase == CAL_PHASE_SEEK_MIN);
        *drive = seeking_min ? -fsm->cfg.cal_drive : fsm->cfg.cal_drive;
        *brake = false;

        if (fsm->cal_phase_elapsed_ms > fsm->cfg.inrush_blank_ms) {
            int32_t delta_mv = abs_i32((int32_t)sensors->feedback_mv -
                                       (int32_t)fsm->cal_anchor_mv);
            if ((delta_mv <= (int32_t)fsm->cfg.cal_still_mv) &&
                (sensors->motor_current_ma >= fsm->cfg.cal_stall_current_ma)) {
                fsm->cal_stall_ms += ACTUATOR_TICK_MS;
            } else {
                fsm->cal_anchor_mv = sensors->feedback_mv;
                fsm->cal_stall_ms = 0U;
            }

            if (fsm->cal_stall_ms >= fsm->cfg.cal_stall_confirm_ms) {
                fsm->cal_phase = seeking_min ? CAL_PHASE_SETTLE_MIN
                                             : CAL_PHASE_SETTLE_MAX;
                fsm->cal_phase_elapsed_ms = 0U;
                fsm->cal_stall_ms = 0U;
                *drive = 0;
                *brake = true;
                return;
            }
        }

        if ((fsm->cfg.cal_timeout_ms > 0U) &&
            (fsm->cal_phase_elapsed_ms >= fsm->cfg.cal_timeout_ms)) {
            fsm->latched_faults |= (uint32_t)FAULT_CAL_FAILED;
            enter_fault_or_safe(fsm, STATE_FAULT);
            *drive = 0;
            *brake = true;
        }
        break;
    }

    case CAL_PHASE_SETTLE_MIN:
        *drive = 0;
        *brake = true;
        if (fsm->cal_phase_elapsed_ms >= CAL_SETTLE_MS) {
            fsm->cal_min_candidate_mv = sensors->feedback_mv;
            fsm->cal_phase = CAL_PHASE_SEEK_MAX;
            fsm->cal_phase_elapsed_ms = 0U;
            fsm->cal_stall_ms = 0U;
            fsm->cal_anchor_mv = sensors->feedback_mv;
            fsm->inrush_timer_ms = 0U;
        }
        break;

    case CAL_PHASE_SETTLE_MAX:
        *drive = 0;
        *brake = true;
        if (fsm->cal_phase_elapsed_ms >= CAL_SETTLE_MS) {
            uint16_t max_cand = sensors->feedback_mv;
            int32_t span = abs_i32((int32_t)max_cand -
                                   (int32_t)fsm->cal_min_candidate_mv);
            if (span >= (int32_t)fsm->cfg.cal_min_span_mv) {
                fsm->cal.min_mv = fsm->cal_min_candidate_mv;
                fsm->cal.max_mv = max_cand;
                fsm->cal.inverted = (max_cand < fsm->cal_min_candidate_mv);
                fsm->cal.valid = true;
                fsm->calibrated = true;
                fsm->cal_phase = CAL_PHASE_IDLE;
                fsm->state = STATE_IDLE;
                fsm->state_elapsed_ms = 0U;
            } else {
                fsm->latched_faults |= (uint32_t)FAULT_CAL_FAILED;
                enter_fault_or_safe(fsm, STATE_FAULT);
            }
        }
        break;

    case CAL_PHASE_IDLE:
    default:
        fsm->latched_faults |= (uint32_t)FAULT_CAL_FAILED;
        enter_fault_or_safe(fsm, STATE_FAULT);
        *drive = 0;
        *brake = true;
        break;
    }
}

void actuator_fsm_step(actuator_fsm_t *fsm,
                       const actuator_command_t *cmd,
                       const actuator_sensor_data_t *sensors,
                       actuator_output_t *out)
{
    if ((fsm == NULL) || (cmd == NULL) || (sensors == NULL) || (out == NULL)) {
        if (out != NULL) {
            out->state = STATE_SAFE_STOP;
            out->cal_phase = CAL_PHASE_IDLE;
            out->position_permille = 0;
            out->motor_drive = 0;
            out->active_faults = 0U;
            out->latched_faults = 0U;
            out->i2t_load_permille = 0U;
            out->brake_engaged = true;
            out->calibrated = false;
        }
        return;
    }

    int32_t target = clamp_i32(cmd->target_permille,
                               ACTUATOR_POS_MIN_PERMILLE,
                               ACTUATOR_POS_MAX_PERMILLE);
    int32_t pos = actuator_fsm_scale_position(fsm, sensors->feedback_mv);

    uint32_t active = evaluate_active_faults(fsm, sensors);
    fsm->active_faults = active;
    fsm->latched_faults |= active;

    int32_t drive = 0;
    bool brake = true;

    /* Priority 1: Emergency stop, TIM1 BKIN trip, or commanded safe-stop. */
    if (((active & ((uint32_t)FAULT_ESTOP | (uint32_t)FAULT_HW_BREAK)) != 0U) ||
        cmd->safe_stop_req) {
        enter_fault_or_safe(fsm, STATE_SAFE_STOP);
        drive = 0;
        brake = true;
    } else if (fsm->state == STATE_SAFE_STOP) {
        if ((active == (uint32_t)FAULT_NONE) && cmd->fault_reset) {
            fsm->latched_faults = FAULT_NONE;
            fsm->state = STATE_IDLE;
            fsm->state_elapsed_ms = 0U;
            fsm->cal_phase = CAL_PHASE_IDLE;
            pid_reset(&fsm->pid);
        }
        drive = 0;
        brake = true;
    } else if ((fsm->latched_faults != (uint32_t)FAULT_NONE) ||
               (active != (uint32_t)FAULT_NONE)) {
        /* Priority 2: Any active or latched fault forces STATE_FAULT & drive=0. */
        if (fsm->state != STATE_FAULT) {
            enter_fault_or_safe(fsm, STATE_FAULT);
        } else if ((active == (uint32_t)FAULT_NONE) && cmd->fault_reset) {
            fsm->latched_faults = FAULT_NONE;
            fsm->state = STATE_IDLE;
            fsm->state_elapsed_ms = 0U;
            fsm->cal_phase = CAL_PHASE_IDLE;
            pid_reset(&fsm->pid);
        }
        drive = 0;
        brake = true;
    } else {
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
                start_calibration(fsm, sensors->feedback_mv);
            } else if (cmd->move_enable) {
                if (abs_i32(target - pos) <= fsm->cfg.arrival_tolerance) {
                    fsm->last_target_permille = target;
                    fsm->state = STATE_HOLDING;
                    fsm->state_elapsed_ms = 0U;
                } else {
                    start_moving(fsm, target, pos);
                    drive = pid_compute(&fsm->pid, (float)target, (float)pos);
                    drive = clamp_i32(drive, ACTUATOR_DRIVE_MIN, ACTUATOR_DRIVE_MAX);
                    brake = false;
                    fsm->state_elapsed_ms += ACTUATOR_TICK_MS;
                }
            }
            break;

        case STATE_CALIBRATING:
            step_calibrating(fsm, sensors, &drive, &brake);
            break;

        case STATE_MOVING:
            if (!cmd->move_enable) {
                fsm->state = STATE_IDLE;
                fsm->state_elapsed_ms = 0U;
                fsm->stall_elapsed_ms = 0U;
                fsm->settle_elapsed_ms = 0U;
                pid_reset(&fsm->pid);
                drive = 0;
                brake = true;
            } else {
                int8_t prev_dir = sign_i32(fsm->last_target_permille - pos);
                int8_t new_dir  = sign_i32(target - pos);
                if ((prev_dir != 0) && (new_dir != 0) && (prev_dir != new_dir)) {
                    /* Reversing travel direction resets progress anchor once. */
                    fsm->progress_anchor_pos = pos;
                    fsm->stall_elapsed_ms = 0U;
                }
                fsm->last_target_permille = target;

                int32_t err = abs_i32(target - pos);
                if (err <= fsm->cfg.arrival_tolerance) {
                    fsm->settle_elapsed_ms += ACTUATOR_TICK_MS;
                    fsm->stall_elapsed_ms = 0U;
                    if (fsm->settle_elapsed_ms >= fsm->cfg.settle_confirm_ms) {
                        fsm->state = STATE_HOLDING;
                        fsm->state_elapsed_ms = 0U;
                        fsm->settle_elapsed_ms = 0U;
                        pid_reset(&fsm->pid);
                        drive = 0;
                        brake = true;
                    } else {
                        drive = 0;
                        brake = false;
                        fsm->state_elapsed_ms += ACTUATOR_TICK_MS;
                    }
                } else {
                    fsm->settle_elapsed_ms = 0U;
                    drive = pid_compute(&fsm->pid, (float)target, (float)pos);
                    drive = clamp_i32(drive, ACTUATOR_DRIVE_MIN, ACTUATOR_DRIVE_MAX);
                    brake = false;
                    fsm->state_elapsed_ms += ACTUATOR_TICK_MS;

                    if (abs_i32(pos - fsm->progress_anchor_pos) >=
                        fsm->cfg.stall_min_progress_permille) {
                        fsm->progress_anchor_pos = pos;
                        fsm->stall_elapsed_ms = 0U;
                    } else if (abs_i32(drive) >= fsm->cfg.stall_min_drive) {
                        fsm->stall_elapsed_ms += ACTUATOR_TICK_MS;
                    }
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
                start_calibration(fsm, sensors->feedback_mv);
            } else if (abs_i32(target - pos) > fsm->cfg.reengage_tolerance) {
                start_moving(fsm, target, pos);
                drive = pid_compute(&fsm->pid, (float)target, (float)pos);
                drive = clamp_i32(drive, ACTUATOR_DRIVE_MIN, ACTUATOR_DRIVE_MAX);
                brake = false;
                fsm->state_elapsed_ms += ACTUATOR_TICK_MS;
            }
            break;

        case STATE_FAULT:
        case STATE_SAFE_STOP:
        default:
            enter_fault_or_safe(fsm, STATE_SAFE_STOP);
            drive = 0;
            brake = true;
            break;
        }
    }

    update_thermal_i2t(fsm, sensors, drive);

    uint64_t limit = i2t_limit_ma2_ms(&fsm->cfg);
    uint16_t i2t_permille = 0U;
    if (limit > 0ULL) {
        uint64_t scaled = (fsm->i2t_accum_ma2_ms * 1000ULL) / limit;
        i2t_permille = (scaled > 1000ULL) ? 1000U : (uint16_t)scaled;
    }

    out->state = fsm->state;
    out->cal_phase = fsm->cal_phase;
    out->position_permille = pos;
    out->motor_drive = drive;
    out->active_faults = fsm->active_faults;
    out->latched_faults = fsm->latched_faults;
    out->i2t_load_permille = i2t_permille;
    out->brake_engaged = brake;
    out->calibrated = fsm->calibrated;
}
