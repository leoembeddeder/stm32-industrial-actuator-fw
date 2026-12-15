#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "actuator_app.h"
#include "hal_stm32_port.h"
#include "modbus_rtu.h"
#include "valve_plant.h"

typedef struct {
    int32_t  settling_time_ms;
    int32_t  overshoot_permille;
    int32_t  steady_state_err;
    uint16_t peak_current_ma;
    uint16_t max_i2t_permille;
    bool     passed;
} step_kpis_t;

typedef struct {
    int32_t reversal_lag_ms;
    int32_t reversal_settling_ms;
    int32_t reversal_overshoot_permille;
    int32_t steady_state_err;
    bool    passed;
} backlash_kpis_t;

typedef struct {
    uint16_t measured_min_mv;
    uint16_t measured_max_mv;
    int32_t  post_cal_err_permille;
    bool     inverted_detected;
    bool     passed;
} cal_kpis_t;

typedef struct {
    int32_t jam_trip_ms;
    bool    wire_break_tripped;
    bool    hw_break_safe_stopped;
    bool    passed;
} safety_kpis_t;

static void append_crc(uint8_t *buf, size_t payload_len)
{
    uint16_t crc = modbus_crc16(buf, payload_len);
    buf[payload_len]      = (uint8_t)(crc & 0xFFU);
    buf[payload_len + 1U] = (uint8_t)((crc >> 8) & 0xFFU);
}

static bool send_mb_fc06(actuator_app_t *app, uint16_t reg, uint16_t val)
{
    uint8_t req[8];
    req[0] = app->mb_ctx.slave_addr;
    req[1] = (uint8_t)MODBUS_FC_WRITE_SINGLE_REG;
    req[2] = (uint8_t)((reg >> 8) & 0xFFU);
    req[3] = (uint8_t)(reg & 0xFFU);
    req[4] = (uint8_t)((val >> 8) & 0xFFU);
    req[5] = (uint8_t)(val & 0xFFU);
    append_crc(req, 6U);

    hal_stub_rx_inject_frame(req, sizeof(req));
    actuator_app_poll_comm(app, hal_get_tick_ms(), hal_get_tick_us());
    hal_stub_advance_tick_us(3000U);
    actuator_app_poll_comm(app, hal_get_tick_ms(), hal_get_tick_us());

    uint8_t resp[32];
    size_t n = hal_stub_tx_drain_step(resp, sizeof(resp));
    return (n == 8U) && modbus_validate_crc(resp, n) && (resp[1] == 0x06U);
}

static bool send_mb_fc16_ctrl_target(actuator_app_t *app, uint16_t ctrl, uint16_t target)
{
    uint8_t req[13];
    req[0]  = app->mb_ctx.slave_addr;
    req[1]  = (uint8_t)MODBUS_FC_WRITE_MULTI_REGS;
    req[2]  = 0x00U;
    req[3]  = 0x00U;
    req[4]  = 0x00U;
    req[5]  = 0x02U;
    req[6]  = 0x04U;
    req[7]  = (uint8_t)((ctrl >> 8) & 0xFFU);
    req[8]  = (uint8_t)(ctrl & 0xFFU);
    req[9]  = (uint8_t)((target >> 8) & 0xFFU);
    req[10] = (uint8_t)(target & 0xFFU);
    append_crc(req, 11U);

    hal_stub_rx_inject_frame(req, sizeof(req));
    actuator_app_poll_comm(app, hal_get_tick_ms(), hal_get_tick_us());
    hal_stub_advance_tick_us(3000U);
    actuator_app_poll_comm(app, hal_get_tick_ms(), hal_get_tick_us());

    uint8_t resp[32];
    size_t n = hal_stub_tx_drain_step(resp, sizeof(resp));
    return (n == 8U) && modbus_validate_crc(resp, n) && (resp[1] == 0x10U);
}

static bool send_mb_fc04_poll(actuator_app_t *app)
{
    uint8_t req[8];
    req[0] = app->mb_ctx.slave_addr;
    req[1] = (uint8_t)MODBUS_FC_READ_INPUT_REGS;
    req[2] = 0x00U;
    req[3] = 0x00U;
    req[4] = 0x00U;
    req[5] = 0x08U;
    append_crc(req, 6U);

    hal_stub_rx_inject_frame(req, sizeof(req));
    actuator_app_poll_comm(app, hal_get_tick_ms(), hal_get_tick_us());
    hal_stub_advance_tick_us(3000U);
    actuator_app_poll_comm(app, hal_get_tick_ms(), hal_get_tick_us());

    uint8_t resp[64];
    size_t n = hal_stub_tx_drain_step(resp, sizeof(resp));
    return (n == 21U) && modbus_validate_crc(resp, n) && (resp[1] == 0x04U);
}

static void tick_closed_loop(actuator_app_t *app,
                             valve_plant_t *plant,
                             FILE *csv)
{
    if ((hal_get_tick_ms() % 200U) == 0U) {
        (void)send_mb_fc04_poll(app);
    }

    hal_stub_set_adc_mv((uint8_t)HAL_ADC_CH_POSITION_FB,
                        valve_plant_read_feedback_mv(plant));
    hal_stub_set_adc_mv((uint8_t)HAL_ADC_CH_MOTOR_CURR,
                        valve_plant_read_current_adc_mv(plant));

    hal_stub_advance_tick_ms(ACTUATOR_TICK_MS);
    actuator_app_poll_comm(app, hal_get_tick_ms(), hal_get_tick_us());
    actuator_app_step_10ms(app, hal_get_tick_ms());

    valve_plant_step_10ms(plant,
                          hal_stub_get_last_pwm(),
                          hal_stub_get_brake_engaged());

    if (csv != NULL) {
        fprintf(csv, "%u,%d,%.2f,%d,%.1f,%u,%d,%d\n",
                (unsigned)hal_get_tick_ms(),
                app->fsm.last_target_permille,
                (double)plant->theta_valve,
                hal_stub_get_last_pwm(),
                (double)plant->current_ma,
                (unsigned)app->last_out.i2t_load_permille,
                (int)app->last_out.state,
                hal_stub_get_brake_engaged() ? 1 : 0);
    }
}

static void boot_with_calibrated_plant(actuator_app_t *app,
                                       valve_plant_t *plant,
                                       const valve_plant_params_t *params,
                                       float init_pos,
                                       float kp_override)
{
    hal_stub_reset();
    hal_stub_flash_reset_all();
    valve_plant_init(plant, params, init_pos);

    (void)actuator_app_init(app);
    actuator_cal_data_t cal;
    cal.min_mv = params->pot_closed_mv;
    cal.max_mv = params->pot_open_mv;
    cal.valid = true;
    cal.inverted = (params->pot_open_mv < params->pot_closed_mv);
    (void)actuator_fsm_set_calibration(&app->fsm, &cal);

    if (kp_override > 0.0f) {
        uint16_t kp_milli = (uint16_t)(kp_override * 1000.0f + 0.5f);
        (void)send_mb_fc06(app, MB_HR_PID_KP_MILLI, kp_milli);
    }

    for (int i = 0; i < 8; i++) {
        tick_closed_loop(app, plant, NULL);
    }
}

static step_kpis_t run_step_response(float kp_override, const char *csv_dir)
{
    step_kpis_t kpi;
    memset(&kpi, 0, sizeof(kpi));

    valve_plant_params_t params = valve_plant_default_params();
    actuator_app_t app;
    valve_plant_t plant;
    boot_with_calibrated_plant(&app, &plant, &params, 100.0f, kp_override);

    FILE *csv = NULL;
    if (csv_dir != NULL) {
        char path[256];
        snprintf(path, sizeof(path), "%s/step_response.csv", csv_dir);
        csv = fopen(path, "w");
        if (csv != NULL) {
            fprintf(csv, "t_ms,target,pos_permille,pwm,current_ma,i2t,state,brake\n");
        }
    }

    uint32_t t0 = hal_get_tick_ms();
    (void)send_mb_fc16_ctrl_target(&app, MB_CTRL_MOVE_ENABLE, 800U);

    int32_t max_pos = 100;
    int32_t settled_ms = -1;
    for (int i = 0; i < 500; i++) {
        tick_closed_loop(&app, &plant, csv);
        int32_t pos = (int32_t)(plant.theta_valve + 0.5f);
        if (pos > max_pos) {
            max_pos = pos;
        }
        if ((uint16_t)(plant.current_ma + 0.5f) > kpi.peak_current_ma) {
            kpi.peak_current_ma = (uint16_t)(plant.current_ma + 0.5f);
        }
        if (app.last_out.i2t_load_permille > kpi.max_i2t_permille) {
            kpi.max_i2t_permille = app.last_out.i2t_load_permille;
        }
        if ((settled_ms < 0) && (app.last_out.state == STATE_HOLDING)) {
            settled_ms = (int32_t)(hal_get_tick_ms() - t0);
        }
    }

    if (csv != NULL) {
        fclose(csv);
    }

    kpi.settling_time_ms = (settled_ms >= 0) ? settled_ms : 99999;
    kpi.overshoot_permille = (max_pos > 800) ? (max_pos - 800) : 0;
    kpi.steady_state_err = abs((int32_t)(plant.theta_valve + 0.5f) - 800);
    kpi.passed = (app.last_out.state == STATE_HOLDING) &&
                 (app.last_out.latched_faults == FAULT_NONE) &&
                 (kpi.settling_time_ms <= 3000) &&
                 (kpi.overshoot_permille <= 40) &&
                 (kpi.steady_state_err <= 10);
    return kpi;
}

static backlash_kpis_t run_backlash_reversal(float kp_override, float backlash_override, const char *csv_dir)
{
    backlash_kpis_t kpi;
    memset(&kpi, 0, sizeof(kpi));

    valve_plant_params_t params = valve_plant_default_params();
    if (backlash_override >= 0.0f) {
        params.backlash_permille = backlash_override;
    }

    actuator_app_t app;
    valve_plant_t plant;
    boot_with_calibrated_plant(&app, &plant, &params, 200.0f, kp_override);

    FILE *csv = NULL;
    if (csv_dir != NULL) {
        char path[256];
        snprintf(path, sizeof(path), "%s/backlash_reversal.csv", csv_dir);
        csv = fopen(path, "w");
        if (csv != NULL) {
            fprintf(csv, "t_ms,target,pos_permille,pwm,current_ma,i2t,state,brake\n");
        }
    }

    /* Phase 1: move forward 200 -> 750 so gearbox sits tightly on positive flank. */
    (void)send_mb_fc16_ctrl_target(&app, MB_CTRL_MOVE_ENABLE, 750U);
    for (int i = 0; i < 300; i++) {
        tick_closed_loop(&app, &plant, csv);
        if (app.last_out.state == STATE_HOLDING) {
            break;
        }
    }
    float anchor_pos = plant.theta_valve;

    /* Phase 2: reverse 750 -> 350 across gearbox backlash deadzone. */
    uint32_t t_rev = hal_get_tick_ms();
    (void)send_mb_fc16_ctrl_target(&app, MB_CTRL_MOVE_ENABLE, 350U);

    int32_t lag_ms = -1;
    int32_t settle_ms = -1;
    int32_t min_pos = 1000;
    for (int i = 0; i < 400; i++) {
        tick_closed_loop(&app, &plant, csv);
        if ((lag_ms < 0) && (plant.theta_valve <= anchor_pos - 3.0f)) {
            lag_ms = (int32_t)(hal_get_tick_ms() - t_rev);
        }
        int32_t pos = (int32_t)(plant.theta_valve + 0.5f);
        if (pos < min_pos) {
            min_pos = pos;
        }
        if ((settle_ms < 0) && (app.last_out.state == STATE_HOLDING)) {
            settle_ms = (int32_t)(hal_get_tick_ms() - t_rev);
        }
    }

    if (csv != NULL) {
        fclose(csv);
    }

    kpi.reversal_lag_ms = (lag_ms >= 0) ? lag_ms : 99999;
    kpi.reversal_settling_ms = (settle_ms >= 0) ? settle_ms : 99999;
    kpi.reversal_overshoot_permille = (min_pos < 350) ? (350 - min_pos) : 0;
    kpi.steady_state_err = abs((int32_t)(plant.theta_valve + 0.5f) - 350);
    kpi.passed = (app.last_out.state == STATE_HOLDING) &&
                 (app.last_out.latched_faults == FAULT_NONE) &&
                 (kpi.reversal_settling_ms <= 2800) &&
                 (kpi.reversal_overshoot_permille <= 45) &&
                 (kpi.steady_state_err <= 12);
    return kpi;
}

static cal_kpis_t run_autocal_inverted(void)
{
    cal_kpis_t kpi;
    memset(&kpi, 0, sizeof(kpi));

    valve_plant_params_t params = valve_plant_default_params();
    params.pot_closed_mv = 2880U; /* Reverse-wired pot */
    params.pot_open_mv   = 420U;

    hal_stub_reset();
    hal_stub_flash_reset_all();
    actuator_app_t app;
    valve_plant_t plant;
    valve_plant_init(&plant, &params, 500.0f);
    (void)actuator_app_init(&app);

    for (int i = 0; i < 8; i++) {
        tick_closed_loop(&app, &plant, NULL);
    }

    (void)send_mb_fc06(&app, MB_HR_CTRL_WORD, MB_CTRL_CALIBRATE_REQ);
    for (int i = 0; i < 1500; i++) {
        tick_closed_loop(&app, &plant, NULL);
        if (app.last_out.calibrated && (app.last_out.state == STATE_IDLE)) {
            break;
        }
    }

    kpi.measured_min_mv = app.fsm.cal.min_mv;
    kpi.measured_max_mv = app.fsm.cal.max_mv;
    kpi.inverted_detected = app.fsm.cal.inverted;

    /* After calibration, command 500 permille and verify closed-loop accuracy. */
    (void)send_mb_fc16_ctrl_target(&app, MB_CTRL_MOVE_ENABLE, 500U);
    for (int i = 0; i < 400; i++) {
        tick_closed_loop(&app, &plant, NULL);
        if (app.last_out.state == STATE_HOLDING) {
            break;
        }
    }

    kpi.post_cal_err_permille = abs((int32_t)(plant.theta_valve + 0.5f) - 500);
    kpi.passed = app.last_out.calibrated &&
                 kpi.inverted_detected &&
                 (abs((int32_t)kpi.measured_min_mv - 2880) <= 15) &&
                 (abs((int32_t)kpi.measured_max_mv - 420) <= 15) &&
                 (kpi.post_cal_err_permille <= 15) &&
                 (app.nvm.has_valid_bank);
    return kpi;
}

static safety_kpis_t run_safety_faults(void)
{
    safety_kpis_t kpi;
    memset(&kpi, 0, sizeof(kpi));

    /* 1. Mechanical jam mid-stroke while setpoint jitters (below rated current -> TRAVEL_TIMEOUT). */
    valve_plant_params_t params = valve_plant_default_params();
    actuator_app_t app;
    valve_plant_t plant;
    boot_with_calibrated_plant(&app, &plant, &params, 150.0f, -1.0f);

    (void)send_mb_fc16_ctrl_target(&app, MB_CTRL_MOVE_ENABLE, 850U);
    for (int i = 0; i < 30; i++) {
        tick_closed_loop(&app, &plant, NULL);
    }

    uint32_t t_jam = hal_get_tick_ms();
    plant.params.jammed = true;
    plant.params.v_bus = 6.0f; /* Current limited (~1.3 A < rated 1.5 A) -> catches silent jam */
    int32_t trip_ms = -1;
    for (int i = 0; i < 500; i++) {
        if ((i % 20) == 0) {
            (void)send_mb_fc06(&app, MB_HR_TARGET_PERMILLE, (uint16_t)(845 + (i % 10)));
        }
        tick_closed_loop(&app, &plant, NULL);
        if ((app.last_out.state == STATE_FAULT) &&
            ((app.last_out.latched_faults & FAULT_TRAVEL_TIMEOUT) != 0U)) {
            trip_ms = (int32_t)(hal_get_tick_ms() - t_jam);
            break;
        }
    }
    kpi.jam_trip_ms = trip_ms;

    /* 2. Wire break -> FAULT_SENSOR_RANGE */
    boot_with_calibrated_plant(&app, &plant, &params, 500.0f, -1.0f);
    plant.params.wire_broken = true;
    tick_closed_loop(&app, &plant, NULL);
    kpi.wire_break_tripped = (app.last_out.state == STATE_FAULT) &&
                             ((app.last_out.active_faults & FAULT_SENSOR_RANGE) != 0U);

    /* 3. Hardware TIM1_BKIN trip -> STATE_SAFE_STOP */
    boot_with_calibrated_plant(&app, &plant, &params, 500.0f, -1.0f);
    (void)send_mb_fc16_ctrl_target(&app, MB_CTRL_MOVE_ENABLE, 800U);
    tick_closed_loop(&app, &plant, NULL);
    hal_stub_set_hw_break(true);
    tick_closed_loop(&app, &plant, NULL);
    kpi.hw_break_safe_stopped = (app.last_out.state == STATE_SAFE_STOP) &&
                                (hal_stub_get_last_pwm() == 0) &&
                                hal_stub_get_brake_engaged();

    kpi.passed = (kpi.jam_trip_ms > 0) &&
                 kpi.wire_break_tripped &&
                 kpi.hw_break_safe_stopped;
    return kpi;
}

int main(int argc, char **argv)
{
    const char *csv_dir = NULL;
    float kp_override = -1.0f;
    float backlash_override = -1.0f;

    for (int i = 1; i < argc; i++) {
        if ((strcmp(argv[i], "--csv-dir") == 0) && ((i + 1) < argc)) {
            csv_dir = argv[++i];
        } else if ((strcmp(argv[i], "--kp") == 0) && ((i + 1) < argc)) {
            kp_override = (float)atof(argv[++i]);
        } else if ((strcmp(argv[i], "--backlash") == 0) && ((i + 1) < argc)) {
            backlash_override = (float)atof(argv[++i]);
        }
    }

    step_kpis_t step_kpi = run_step_response(kp_override, csv_dir);
    backlash_kpis_t bl_kpi = run_backlash_reversal(kp_override, backlash_override, csv_dir);
    cal_kpis_t cal_kpi = run_autocal_inverted();
    safety_kpis_t saf_kpi = run_safety_faults();

    bool all_ok = step_kpi.passed && bl_kpi.passed && cal_kpi.passed && saf_kpi.passed;

    printf("{\n");
    printf("  \"all_passed\": %s,\n", all_ok ? "true" : "false");
    printf("  \"step_response\": {\"passed\": %s, \"settling_time_ms\": %d, \"overshoot_permille\": %d, \"steady_state_err\": %d, \"peak_current_ma\": %u, \"max_i2t_permille\": %u},\n",
           step_kpi.passed ? "true" : "false",
           step_kpi.settling_time_ms,
           step_kpi.overshoot_permille,
           step_kpi.steady_state_err,
           (unsigned)step_kpi.peak_current_ma,
           (unsigned)step_kpi.max_i2t_permille);
    printf("  \"backlash_reversal\": {\"passed\": %s, \"reversal_lag_ms\": %d, \"reversal_settling_ms\": %d, \"reversal_overshoot_permille\": %d, \"steady_state_err\": %d},\n",
           bl_kpi.passed ? "true" : "false",
           bl_kpi.reversal_lag_ms,
           bl_kpi.reversal_settling_ms,
           bl_kpi.reversal_overshoot_permille,
           bl_kpi.steady_state_err);
    printf("  \"autocal_inverted\": {\"passed\": %s, \"measured_min_mv\": %u, \"measured_max_mv\": %u, \"post_cal_err_permille\": %d, \"inverted_detected\": %s},\n",
           cal_kpi.passed ? "true" : "false",
           (unsigned)cal_kpi.measured_min_mv,
           (unsigned)cal_kpi.measured_max_mv,
           cal_kpi.post_cal_err_permille,
           cal_kpi.inverted_detected ? "true" : "false");
    printf("  \"safety_faults\": {\"passed\": %s, \"jam_trip_ms\": %d, \"wire_break_tripped\": %s, \"hw_break_safe_stopped\": %s}\n",
           saf_kpi.passed ? "true" : "false",
           saf_kpi.jam_trip_ms,
           saf_kpi.wire_break_tripped ? "true" : "false",
           saf_kpi.hw_break_safe_stopped ? "true" : "false");
    printf("}\n");

    return all_ok ? 0 : 1;
}
