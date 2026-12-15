#include "actuator_app.h"
#include "hal_stm32_port.h"

#include <string.h>

static actuator_fsm_config_t build_fsm_cfg_from_nvm(const nvm_payload_t *p)
{
    actuator_fsm_config_t cfg;
    cfg.rated_current_ma            = p->rated_current_ma;
    cfg.hard_current_ma             = p->hard_current_ma;
    cfg.i2t_trip_a2_ms              = 2500U;
    cfg.inrush_blank_ms             = 120U;
    cfg.sensor_min_mv               = 150U;
    cfg.sensor_max_mv               = 3150U;
    cfg.comm_timeout_ms             = p->comm_timeout_ms;
    cfg.require_comm_on_boot        = false;
    cfg.travel_timeout_ms           = p->travel_timeout_ms;
    cfg.stall_min_progress_permille = 15;
    cfg.stall_min_drive             = 150;
    cfg.arrival_tolerance           = 6;
    cfg.reengage_tolerance          = 16;
    cfg.settle_confirm_ms           = 40U;
    cfg.init_settle_ms              = 50U;
    cfg.cal_drive                   = 320;
    cfg.cal_stall_current_ma        = (uint16_t)(p->rated_current_ma + 300U);
    cfg.cal_still_mv                = 10U;
    cfg.cal_stall_confirm_ms        = 150U;
    cfg.cal_timeout_ms              = 15000U;
    cfg.cal_min_span_mv             = 700U;
    cfg.default_min_mv              = 300U;
    cfg.default_max_mv              = 3000U;
    return cfg;
}

bool actuator_app_init(actuator_app_t *app)
{
    if (app == NULL) {
        return false;
    }
    (void)memset(app, 0, sizeof(*app));

    app->boot_nvm_status = nvm_load(&app->nvm, &app->nvm_payload);

    actuator_fsm_config_t fcfg = build_fsm_cfg_from_nvm(&app->nvm_payload);
    if (!actuator_fsm_init(&app->fsm, &fcfg, &app->nvm_payload.pid)) {
        nvm_payload_set_defaults(&app->nvm_payload);
        fcfg = build_fsm_cfg_from_nvm(&app->nvm_payload);
        if (!actuator_fsm_init(&app->fsm, &fcfg, &app->nvm_payload.pid)) {
            return false;
        }
    }

    if (app->nvm_payload.cal.valid) {
        (void)actuator_fsm_set_calibration(&app->fsm, &app->nvm_payload.cal);
    }
    app->fsm.cycle_count = app->nvm_payload.cycle_count;

    if (!rb_init(&app->rx_rb, app->rx_rb_storage, sizeof(app->rx_rb_storage))) {
        return false;
    }

    uint32_t baud = nvm_baud_from_code(app->nvm_payload.baud_code);
    app->active_baud_code = app->nvm_payload.baud_code;

    app->mb_ctx.slave_addr = app->nvm_payload.slave_addr;
    modbus_rtu_rx_init(&app->mb_rx, baud);

    if (!actuator_mb_map_init(&app->mb_map,
                              &app->fsm,
                              &app->mb_ctx,
                              &app->mb_rx,
                              &app->nvm,
                              &app->nvm_payload)) {
        return false;
    }

    app->mb_ctx.use_async_hal_tx = true;
    app->prev_state = app->fsm.state;

    hal_brake_set(true);
    hal_pwm_set_duty(0);
    return true;
}

void actuator_app_poll_comm(actuator_app_t *app, uint32_t now_ms, uint32_t now_us)
{
    if (app == NULL) {
        return;
    }

    uint8_t byte = 0U;
    while ((rb_free_space(&app->rx_rb) > 0U) && hal_uart_rx_pop(&byte)) {
        (void)rb_push(&app->rx_rb, byte);
    }

    modbus_status_t st = MODBUS_STATUS_ERR_ARG;
    if (modbus_rtu_poll_ring(&app->mb_ctx, &app->mb_rx, &app->rx_rb, now_us, &st)) {
        app->last_comm_rx_ms = now_ms;
        app->comm_seen = true;
    }

    /* Apply baudrate updates safely once UART TX has shifted out the reply. */
    uint8_t req_baud_code = (uint8_t)(app->mb_map.holding_regs[MB_HR_BAUD_CODE] & 0xFFU);
    if ((req_baud_code != app->active_baud_code) &&
        (req_baud_code <= 4U) &&
        !hal_uart_is_tx_busy() &&
        (app->fsm.state != STATE_MOVING) &&
        (app->fsm.state != STATE_CALIBRATING)) {
        uint32_t new_baud = nvm_baud_from_code(req_baud_code);
        app->active_baud_code = req_baud_code;
        hal_uart_set_baud(new_baud);
        modbus_rtu_calc_timings_us(new_baud, &app->mb_rx.t15_us, &app->mb_rx.t35_us);
    }
}

void actuator_app_step_10ms(actuator_app_t *app, uint32_t now_ms)
{
    if (app == NULL) {
        return;
    }

    uint32_t cyc_start = hal_dwt_get_cycles();

    actuator_sensor_data_t sensors;
    sensors.feedback_mv      = hal_adc_read_mv((uint8_t)HAL_ADC_CH_POSITION_FB);
    sensors.motor_current_ma = (uint16_t)(hal_adc_read_mv((uint8_t)HAL_ADC_CH_MOTOR_CURR) *
                                          ACTUATOR_CURR_MA_PER_MV);
    sensors.estop_active     = hal_estop_active();
    sensors.hw_break_tripped = hal_hw_break_active();
    sensors.timestamp_ms     = now_ms;
    sensors.last_comm_rx_ms  = app->last_comm_rx_ms;
    sensors.comm_seen        = app->comm_seen;

    actuator_command_t cmd;
    bool nvm_save_req = false;
    bool bb_clear_req = false;
    actuator_mb_extract_command(&app->mb_map, &cmd, &nvm_save_req, &bb_clear_req);

    if (cmd.fault_reset && !sensors.estop_active) {
        hal_hw_break_clear();
        sensors.hw_break_tripped = hal_hw_break_active();
    }

    actuator_output_t out;
    actuator_fsm_step(&app->fsm, &cmd, &sensors, &out);

    /* Apply physical safety and drive outputs immediately. */
    hal_brake_set(out.brake_engaged);
    hal_pwm_set_duty(out.motor_drive);

    /* Blackbox capture on fault/safe-stop entry edge. */
    if (((out.state == STATE_FAULT) || (out.state == STATE_SAFE_STOP)) &&
        (app->prev_state != out.state) &&
        ((out.active_faults != FAULT_NONE) || (out.latched_faults != FAULT_NONE))) {
        nvm_blackbox_entry_t ev;
        ev.timestamp_ms      = now_ms;
        ev.fault_mask        = out.latched_faults;
        ev.state_before      = (uint16_t)app->prev_state;
        ev.position_permille = (uint16_t)out.position_permille;
        ev.target_permille   = (uint16_t)app->fsm.last_target_permille;
        ev.current_ma        = sensors.motor_current_ma;
        nvm_blackbox_push(&app->nvm_payload, &ev);
    }

    if (bb_clear_req) {
        nvm_blackbox_clear(&app->nvm_payload);
    }

    bool cal_just_finished = (app->prev_state == STATE_CALIBRATING) &&
                             (out.state == STATE_IDLE) &&
                             out.calibrated;

    if ((nvm_save_req || cal_just_finished) &&
        (out.state != STATE_MOVING) &&
        (out.state != STATE_CALIBRATING)) {
        actuator_mb_export_nvm_payload(&app->mb_map, &app->nvm_payload);
        (void)nvm_save(&app->nvm, &app->nvm_payload);
    }

    app->prev_state = out.state;
    app->last_out = out;

    app->uptime_ms_accum += ACTUATOR_TICK_MS;
    if (app->uptime_ms_accum >= 1000U) {
        app->uptime_ms_accum -= 1000U;
        app->uptime_s++;
    }

    uint32_t elapsed_us = hal_dwt_cycles_to_us(hal_dwt_get_cycles() - cyc_start);
    if (elapsed_us > (uint32_t)app->wcet_us) {
        app->wcet_us = (elapsed_us > 65535U) ? 65535U : (uint16_t)elapsed_us;
    }

    actuator_mb_publish_telemetry(&app->mb_map,
                                  &out,
                                  &sensors,
                                  app->uptime_s,
                                  app->wcet_us,
                                  hal_uart_get_hw_errors());
}
