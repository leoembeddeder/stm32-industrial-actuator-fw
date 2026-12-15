#include "actuator_modbus_map.h"
#include "hal_stm32_port.h"

#include <stddef.h>
#include <string.h>

static uint16_t float_to_milli_u16(float val)
{
    if (val <= 0.0f) {
        return 0U;
    }
    float scaled = (val * 1000.0f) + 0.5f;
    if (scaled >= 60000.0f) {
        return 60000U;
    }
    return (uint16_t)scaled;
}

static uint16_t float_to_u16_clamped(float val, uint16_t max_val)
{
    if (val <= 0.0f) {
        return 0U;
    }
    float rounded = val + 0.5f;
    if (rounded >= (float)max_val) {
        return max_val;
    }
    return (uint16_t)rounded;
}

static uint32_t map_lock(void *user_ctx)
{
    (void)user_ctx;
    return hal_irq_save();
}

static void map_unlock(uint32_t state, void *user_ctx)
{
    (void)user_ctx;
    hal_irq_restore(state);
}

static modbus_exception_t map_write_check(uint16_t reg_addr,
                                          uint16_t value,
                                          void *user_ctx)
{
    const actuator_modbus_map_t *map = (const actuator_modbus_map_t *)user_ctx;
    if ((map == NULL) || (map->fsm == NULL)) {
        return MODBUS_EX_SLAVE_DEVICE_FAIL;
    }

    /* Configuration registers (HR >= 2) cannot be modified during motion or calibration. */
    if (reg_addr >= (uint16_t)MB_HR_PID_KP_MILLI) {
        actuator_state_t st = map->fsm->state;
        if ((st == STATE_MOVING) || (st == STATE_CALIBRATING)) {
            return MODBUS_EX_SLAVE_DEVICE_BUSY;
        }
    }

    switch (reg_addr) {
    case MB_HR_CTRL_WORD:
        if ((value & ~0x003FU) != 0U) {
            return MODBUS_EX_ILLEGAL_DATA_VALUE;
        }
        return MODBUS_EX_NONE;

    case MB_HR_TARGET_PERMILLE:
        return (value <= (uint16_t)ACTUATOR_POS_MAX_PERMILLE)
                   ? MODBUS_EX_NONE
                   : MODBUS_EX_ILLEGAL_DATA_VALUE;

    case MB_HR_PID_KP_MILLI:
    case MB_HR_PID_KI_MILLI:
    case MB_HR_PID_KD_MILLI:
        return (value <= 60000U) ? MODBUS_EX_NONE : MODBUS_EX_ILLEGAL_DATA_VALUE;

    case MB_HR_PID_DEADBAND:
        return (value <= 100U) ? MODBUS_EX_NONE : MODBUS_EX_ILLEGAL_DATA_VALUE;

    case MB_HR_PID_MIN_DRIVE:
        return (value <= 600U) ? MODBUS_EX_NONE : MODBUS_EX_ILLEGAL_DATA_VALUE;

    case MB_HR_PID_MAX_SLEW:
        return (value <= 1000U) ? MODBUS_EX_NONE : MODBUS_EX_ILLEGAL_DATA_VALUE;

    case MB_HR_ARRIVAL_TOL:
        return ((value >= 1U) && (value <= 100U))
                   ? MODBUS_EX_NONE
                   : MODBUS_EX_ILLEGAL_DATA_VALUE;

    case MB_HR_REENGAGE_TOL:
        return ((value >= 1U) && (value <= 200U))
                   ? MODBUS_EX_NONE
                   : MODBUS_EX_ILLEGAL_DATA_VALUE;

    case MB_HR_SLAVE_ADDR:
        return ((value >= 1U) && (value <= 247U))
                   ? MODBUS_EX_NONE
                   : MODBUS_EX_ILLEGAL_DATA_VALUE;

    case MB_HR_BAUD_CODE:
        return (value <= 4U) ? MODBUS_EX_NONE : MODBUS_EX_ILLEGAL_DATA_VALUE;

    case MB_HR_COMM_TIMEOUT_MS:
        return (value <= 60000U) ? MODBUS_EX_NONE : MODBUS_EX_ILLEGAL_DATA_VALUE;

    case MB_HR_TRAVEL_TO_MS:
        return ((value >= 100U) && (value <= 60000U))
                   ? MODBUS_EX_NONE
                   : MODBUS_EX_ILLEGAL_DATA_VALUE;

    case MB_HR_RATED_CURR_MA:
        return ((value >= 100U) && (value <= 10000U))
                   ? MODBUS_EX_NONE
                   : MODBUS_EX_ILLEGAL_DATA_VALUE;

    case MB_HR_HARD_CURR_MA:
        return ((value >= 200U) && (value <= 20000U))
                   ? MODBUS_EX_NONE
                   : MODBUS_EX_ILLEGAL_DATA_VALUE;

    default:
        return MODBUS_EX_ILLEGAL_DATA_ADDRESS;
    }
}

bool actuator_mb_map_init(actuator_modbus_map_t *map,
                          actuator_fsm_t *fsm,
                          modbus_rtu_ctx_t *mb_ctx,
                          modbus_rtu_rx_t *mb_rx,
                          nvm_store_t *nvm,
                          nvm_payload_t *nvm_payload)
{
    if ((map == NULL) || (fsm == NULL) || (mb_ctx == NULL)) {
        return false;
    }

    (void)memset(map, 0, sizeof(*map));
    map->fsm = fsm;
    map->mb_ctx = mb_ctx;
    map->mb_rx = mb_rx;
    map->nvm = nvm;
    map->nvm_payload = nvm_payload;

    map->holding_regs[MB_HR_CTRL_WORD]       = 0U;
    map->holding_regs[MB_HR_TARGET_PERMILLE] = 0U;
    map->holding_regs[MB_HR_PID_KP_MILLI]    = float_to_milli_u16(fsm->pid.cfg.kp);
    map->holding_regs[MB_HR_PID_KI_MILLI]    = float_to_milli_u16(fsm->pid.cfg.ki);
    map->holding_regs[MB_HR_PID_KD_MILLI]    = float_to_milli_u16(fsm->pid.cfg.kd);
    map->holding_regs[MB_HR_PID_DEADBAND]    = float_to_u16_clamped(fsm->pid.cfg.deadband, 100U);
    map->holding_regs[MB_HR_PID_MIN_DRIVE]   = float_to_u16_clamped(fsm->pid.cfg.min_effective_drive, 600U);
    map->holding_regs[MB_HR_PID_MAX_SLEW]    = float_to_u16_clamped(fsm->pid.cfg.max_slew_per_step, 1000U);
    map->holding_regs[MB_HR_ARRIVAL_TOL]     = (uint16_t)fsm->cfg.arrival_tolerance;
    map->holding_regs[MB_HR_REENGAGE_TOL]    = (uint16_t)fsm->cfg.reengage_tolerance;
    map->holding_regs[MB_HR_SLAVE_ADDR]      = mb_ctx->slave_addr;
    map->holding_regs[MB_HR_BAUD_CODE]       = (nvm_payload != NULL) ? nvm_payload->baud_code : 1U;
    map->holding_regs[MB_HR_COMM_TIMEOUT_MS] = (uint16_t)((fsm->cfg.comm_timeout_ms > 60000U)
                                                            ? 60000U : fsm->cfg.comm_timeout_ms);
    map->holding_regs[MB_HR_TRAVEL_TO_MS]    = (uint16_t)((fsm->cfg.travel_timeout_ms > 60000U)
                                                            ? 60000U : fsm->cfg.travel_timeout_ms);
    map->holding_regs[MB_HR_RATED_CURR_MA]   = fsm->cfg.rated_current_ma;
    map->holding_regs[MB_HR_HARD_CURR_MA]    = fsm->cfg.hard_current_ma;

    if (!modbus_rtu_init(mb_ctx, mb_ctx->slave_addr,
                         map->holding_regs, MB_HR_COUNT,
                         map->input_regs, MB_IR_COUNT)) {
        return false;
    }

    mb_ctx->write_check_ex = map_write_check;
    mb_ctx->lock_cb = map_lock;
    mb_ctx->unlock_cb = map_unlock;
    mb_ctx->user_ctx = map;
    return true;
}

void actuator_mb_extract_command(actuator_modbus_map_t *map,
                                 actuator_command_t *cmd,
                                 bool *nvm_save_requested,
                                 bool *blackbox_clear_requested)
{
    if ((map == NULL) || (cmd == NULL) || (map->fsm == NULL)) {
        return;
    }

    uint16_t snapshot[MB_HR_COUNT];
    uint32_t irq_state = hal_irq_save();
    (void)memcpy(snapshot, map->holding_regs, sizeof(snapshot));
    /* Clear edge-triggered control bits atomically inside critical section. */
    map->holding_regs[MB_HR_CTRL_WORD] &= (uint16_t)~(MB_CTRL_CALIBRATE_REQ |
                                                      MB_CTRL_FAULT_RESET |
                                                      MB_CTRL_NVM_SAVE |
                                                      MB_CTRL_BLACKBOX_CLR);
    hal_irq_restore(irq_state);

    uint16_t ctrl = snapshot[MB_HR_CTRL_WORD];
    cmd->target_permille = (int32_t)snapshot[MB_HR_TARGET_PERMILLE];
    cmd->move_enable     = ((ctrl & MB_CTRL_MOVE_ENABLE) != 0U);
    cmd->calibrate_req   = ((ctrl & MB_CTRL_CALIBRATE_REQ) != 0U);
    cmd->fault_reset     = ((ctrl & MB_CTRL_FAULT_RESET) != 0U);
    cmd->safe_stop_req   = ((ctrl & MB_CTRL_SAFE_STOP) != 0U);

    if (nvm_save_requested != NULL) {
        *nvm_save_requested = ((ctrl & MB_CTRL_NVM_SAVE) != 0U);
    }
    if (blackbox_clear_requested != NULL) {
        *blackbox_clear_requested = ((ctrl & MB_CTRL_BLACKBOX_CLR) != 0U);
    }

    /* Apply parameter changes only when actuator is not actively moving/calibrating. */
    actuator_state_t st = map->fsm->state;
    if ((st != STATE_MOVING) && (st != STATE_CALIBRATING)) {
        pid_config_t new_pid = map->fsm->pid.cfg;
        new_pid.kp = (float)snapshot[MB_HR_PID_KP_MILLI] * 0.001f;
        new_pid.ki = (float)snapshot[MB_HR_PID_KI_MILLI] * 0.001f;
        new_pid.kd = (float)snapshot[MB_HR_PID_KD_MILLI] * 0.001f;
        new_pid.deadband = (float)snapshot[MB_HR_PID_DEADBAND];
        new_pid.min_effective_drive = (float)snapshot[MB_HR_PID_MIN_DRIVE];
        new_pid.max_slew_per_step = (float)snapshot[MB_HR_PID_MAX_SLEW];
        (void)pid_update_config(&map->fsm->pid, &new_pid);

        int32_t arr_tol = (int32_t)snapshot[MB_HR_ARRIVAL_TOL];
        int32_t reeng_tol = (int32_t)snapshot[MB_HR_REENGAGE_TOL];
        if (reeng_tol >= arr_tol) {
            map->fsm->cfg.arrival_tolerance = arr_tol;
            map->fsm->cfg.reengage_tolerance = reeng_tol;
        }

        map->fsm->cfg.comm_timeout_ms = (uint32_t)snapshot[MB_HR_COMM_TIMEOUT_MS];
        map->fsm->cfg.travel_timeout_ms = (uint32_t)snapshot[MB_HR_TRAVEL_TO_MS];

        if (snapshot[MB_HR_HARD_CURR_MA] >= snapshot[MB_HR_RATED_CURR_MA]) {
            map->fsm->cfg.rated_current_ma = snapshot[MB_HR_RATED_CURR_MA];
            map->fsm->cfg.hard_current_ma = snapshot[MB_HR_HARD_CURR_MA];
        }

        if ((snapshot[MB_HR_SLAVE_ADDR] >= 1U) && (snapshot[MB_HR_SLAVE_ADDR] <= 247U)) {
            map->mb_ctx->slave_addr = (uint8_t)snapshot[MB_HR_SLAVE_ADDR];
        }
    }
}

void actuator_mb_publish_telemetry(actuator_modbus_map_t *map,
                                   const actuator_output_t *out,
                                   const actuator_sensor_data_t *sensors,
                                   uint32_t uptime_s,
                                   uint16_t wcet_us,
                                   uint32_t uart_hw_errors)
{
    if ((map == NULL) || (out == NULL) || (sensors == NULL) || (map->fsm == NULL)) {
        return;
    }

    uint16_t status_flags = 0U;
    if (out->brake_engaged) {
        status_flags |= MB_STAT_BRAKE_ENGAGED;
    }
    if (out->calibrated) {
        status_flags |= MB_STAT_CALIBRATED;
    }
    if (map->fsm->cal.inverted) {
        status_flags |= MB_STAT_CAL_INVERTED;
    }
    if ((map->nvm != NULL) && map->nvm->has_valid_bank) {
        status_flags |= MB_STAT_NVM_VALID;
    }

    uint32_t cycles = map->fsm->cycle_count;
    uint32_t framing_errs = uart_hw_errors;
    uint16_t frames_ok = 0U;
    uint16_t crc_errs = 0U;
    if (map->mb_rx != NULL) {
        framing_errs += map->mb_rx->diag.t15_errors + map->mb_rx->diag.overflow_errors;
        frames_ok = (uint16_t)(map->mb_rx->diag.frames_ok & 0xFFFFU);
        crc_errs  = (uint16_t)(map->mb_rx->diag.crc_errors & 0xFFFFU);
    }

    uint16_t staging[MB_IR_COUNT];
    staging[MB_IR_FW_VERSION]       = ACTUATOR_FW_VERSION_U16;
    staging[MB_IR_FSM_STATE]        = (uint16_t)out->state;
    staging[MB_IR_CAL_PHASE]        = (uint16_t)out->cal_phase;
    staging[MB_IR_POS_PERMILLE]     = (uint16_t)out->position_permille;
    staging[MB_IR_ACTIVE_TARGET]    = (uint16_t)map->fsm->last_target_permille;
    staging[MB_IR_MOTOR_DRIVE_S16]  = (uint16_t)(int16_t)out->motor_drive;
    staging[MB_IR_FEEDBACK_MV]      = sensors->feedback_mv;
    staging[MB_IR_CURRENT_MA]       = sensors->motor_current_ma;
    staging[MB_IR_I2T_LOAD]         = out->i2t_load_permille;
    staging[MB_IR_ACTIVE_FAULTS_LO] = (uint16_t)(out->active_faults & 0xFFFFU);
    staging[MB_IR_ACTIVE_FAULTS_HI] = (uint16_t)((out->active_faults >> 16) & 0xFFFFU);
    staging[MB_IR_LATCH_FAULTS_LO]  = (uint16_t)(out->latched_faults & 0xFFFFU);
    staging[MB_IR_LATCH_FAULTS_HI]  = (uint16_t)((out->latched_faults >> 16) & 0xFFFFU);
    staging[MB_IR_STATUS_FLAGS]     = status_flags;
    staging[MB_IR_CYCLE_COUNT_LO]   = (uint16_t)(cycles & 0xFFFFU);
    staging[MB_IR_CYCLE_COUNT_HI]   = (uint16_t)((cycles >> 16) & 0xFFFFU);
    staging[MB_IR_UPTIME_S_LO]      = (uint16_t)(uptime_s & 0xFFFFU);
    staging[MB_IR_UPTIME_S_HI]      = (uint16_t)((uptime_s >> 16) & 0xFFFFU);
    staging[MB_IR_LOOP_WCET_US]     = wcet_us;
    staging[MB_IR_MB_FRAMES_OK]     = frames_ok;
    staging[MB_IR_MB_CRC_ERRORS]    = crc_errs;
    staging[MB_IR_MB_FRAMING_ERRS]  = (uint16_t)(framing_errs & 0xFFFFU);
    staging[MB_IR_NVM_SEQ_LO]       = (map->nvm != NULL)
                                          ? (uint16_t)(map->nvm->seq_num & 0xFFFFU)
                                          : 0U;
    staging[MB_IR_BLACKBOX_COUNT]   = (map->nvm_payload != NULL)
                                          ? (uint16_t)map->nvm_payload->blackbox_count
                                          : 0U;

    /* Atomic copy prevents 32-bit split-word tearing across Modbus reads. */
    uint32_t irq_state = hal_irq_save();
    (void)memcpy(map->input_regs, staging, sizeof(staging));
    hal_irq_restore(irq_state);
}

void actuator_mb_export_nvm_payload(const actuator_modbus_map_t *map,
                                    nvm_payload_t *payload)
{
    if ((map == NULL) || (payload == NULL) || (map->fsm == NULL) || (map->mb_ctx == NULL)) {
        return;
    }

    payload->slave_addr        = map->mb_ctx->slave_addr;
    payload->baud_code         = (uint8_t)(map->holding_regs[MB_HR_BAUD_CODE] & 0xFFU);
    payload->pid               = map->fsm->pid.cfg;
    payload->cal               = map->fsm->cal;
    payload->rated_current_ma  = map->fsm->cfg.rated_current_ma;
    payload->hard_current_ma   = map->fsm->cfg.hard_current_ma;
    payload->comm_timeout_ms   = map->fsm->cfg.comm_timeout_ms;
    payload->travel_timeout_ms = map->fsm->cfg.travel_timeout_ms;
    payload->cycle_count       = map->fsm->cycle_count;
}
