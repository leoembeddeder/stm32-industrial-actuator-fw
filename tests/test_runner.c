#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

static float test_abs_f(float x)
{
    return (x < 0.0f) ? -x : x;
}

#include "actuator_app.h"
#include "actuator_fsm.h"
#include "actuator_modbus_map.h"
#include "actuator_types.h"
#include "hal_stm32_port.h"
#include "modbus_rtu.h"
#include "nvm_store.h"
#include "pid_controller.h"
#include "ring_buffer.h"

static int s_tests_run = 0;
static int s_tests_failed = 0;
static bool s_current_test_failed = false;

#define TEST_ASSERT_TRUE(cond)                                                 \
    do {                                                                       \
        if (!(cond)) {                                                         \
            printf("  FAIL [%s:%d]: expected true: %s\n",                      \
                   __FILE__, __LINE__, #cond);                                 \
            s_current_test_failed = true;                                      \
            return;                                                            \
        }                                                                      \
    } while (0)

#define TEST_ASSERT_FALSE(cond)                                                \
    do {                                                                       \
        if (cond) {                                                            \
            printf("  FAIL [%s:%d]: expected false: %s\n",                     \
                   __FILE__, __LINE__, #cond);                                 \
            s_current_test_failed = true;                                      \
            return;                                                            \
        }                                                                      \
    } while (0)

#define TEST_ASSERT_EQ_INT(expected, actual)                                   \
    do {                                                                       \
        long long exp_val_ = (long long)(expected);                            \
        long long act_val_ = (long long)(actual);                              \
        if (exp_val_ != act_val_) {                                            \
            printf("  FAIL [%s:%d]: expected %lld, got %lld (%s)\n",           \
                   __FILE__, __LINE__, exp_val_, act_val_, #actual);           \
            s_current_test_failed = true;                                      \
            return;                                                            \
        }                                                                      \
    } while (0)

#define TEST_ASSERT_EQ_U32(expected, actual)                                   \
    do {                                                                       \
        unsigned long exp_val_ = (unsigned long)(expected);                    \
        unsigned long act_val_ = (unsigned long)(actual);                      \
        if (exp_val_ != act_val_) {                                            \
            printf("  FAIL [%s:%d]: expected 0x%lx, got 0x%lx (%s)\n",         \
                   __FILE__, __LINE__, exp_val_, act_val_, #actual);           \
            s_current_test_failed = true;                                      \
            return;                                                            \
        }                                                                      \
    } while (0)

#define TEST_ASSERT_EQ_BYTES(expected, actual, len)                            \
    do {                                                                       \
        if (memcmp((expected), (actual), (len)) != 0) {                        \
            printf("  FAIL [%s:%d]: byte mismatch (%s)\n",                     \
                   __FILE__, __LINE__, #actual);                               \
            s_current_test_failed = true;                                      \
            return;                                                            \
        }                                                                      \
    } while (0)

#define RUN_TEST(fn)                                                           \
    do {                                                                       \
        s_tests_run++;                                                         \
        s_current_test_failed = false;                                         \
        fn();                                                                  \
        if (s_current_test_failed) {                                           \
            s_tests_failed++;                                                  \
            printf("[FAIL] %s\n", #fn);                                        \
        } else {                                                               \
            printf("[PASS] %s\n", #fn);                                        \
        }                                                                      \
    } while (0)

/* -------------------------------------------------------------------------- */
/* Helpers                                                                    */
/* -------------------------------------------------------------------------- */

static pid_config_t make_default_pid_cfg(void)
{
    pid_config_t cfg;
    cfg.kp = 2.0f;
    cfg.ki = 0.5f;
    cfg.kd = 0.1f;
    cfg.dt_s = 0.01f;
    cfg.out_min = -1000.0f;
    cfg.out_max = 1000.0f;
    cfg.integral_min = -500.0f;
    cfg.integral_max = 500.0f;
    cfg.deadband = 5.0f;
    cfg.d_filter_alpha = 1.0f;
    cfg.min_effective_drive = 0.0f;
    cfg.max_slew_per_step = 0.0f;
    return cfg;
}

static actuator_fsm_config_t make_default_fsm_cfg(void)
{
    actuator_fsm_config_t cfg;
    cfg.rated_current_ma = 1500U;
    cfg.hard_current_ma = 4500U;
    cfg.i2t_trip_a2_ms = 2000U;
    cfg.inrush_blank_ms = 50U;
    cfg.sensor_min_mv = 200U;
    cfg.sensor_max_mv = 3100U;
    cfg.comm_timeout_ms = 1000U;
    cfg.require_comm_on_boot = false;
    cfg.travel_timeout_ms = 500U;
    cfg.stall_min_progress_permille = 15;
    cfg.stall_min_drive = 100;
    cfg.arrival_tolerance = 8;
    cfg.reengage_tolerance = 20;
    cfg.settle_confirm_ms = 20U;
    cfg.init_settle_ms = 30U;
    cfg.cal_drive = 300;
    cfg.cal_stall_current_ma = 1800U;
    cfg.cal_still_mv = 8U;
    cfg.cal_stall_confirm_ms = 40U;
    cfg.cal_timeout_ms = 2000U;
    cfg.cal_min_span_mv = 800U;
    cfg.default_min_mv = 300U;
    cfg.default_max_mv = 3000U;
    return cfg;
}

static uint16_t permille_to_mv(int32_t permille, uint16_t min_mv, uint16_t max_mv)
{
    int32_t span = (int32_t)max_mv - (int32_t)min_mv;
    return (uint16_t)((int32_t)min_mv + ((permille * span) / 1000));
}

static actuator_sensor_data_t make_nominal_sensors(void)
{
    actuator_sensor_data_t s;
    s.feedback_mv = permille_to_mv(500, 300U, 3000U); /* 1650 mV -> 500‰ */
    s.motor_current_ma = 400U;
    s.estop_active = false;
    s.hw_break_tripped = false;
    s.timestamp_ms = 100U;
    s.last_comm_rx_ms = 100U;
    s.comm_seen = true;
    return s;
}

static actuator_command_t make_idle_cmd(void)
{
    actuator_command_t c;
    c.target_permille = 500;
    c.move_enable = false;
    c.calibrate_req = false;
    c.fault_reset = false;
    c.safe_stop_req = false;
    return c;
}

static void advance_fsm_to_idle(actuator_fsm_t *fsm,
                                actuator_sensor_data_t *sensors,
                                actuator_output_t *out)
{
    actuator_command_t cmd = make_idle_cmd();
    for (int i = 0; i < 5; i++) {
        sensors->timestamp_ms += ACTUATOR_TICK_MS;
        sensors->last_comm_rx_ms = sensors->timestamp_ms;
        actuator_fsm_step(fsm, &cmd, sensors, out);
        if (out->state == STATE_IDLE) {
            break;
        }
    }
}

/* -------------------------------------------------------------------------- */
/* PID Controller Tests                                                       */
/* -------------------------------------------------------------------------- */

static void test_pid_init_validation(void)
{
    pid_controller_t pid;
    pid_config_t cfg = make_default_pid_cfg();

    TEST_ASSERT_TRUE(pid_init(&pid, &cfg));
    TEST_ASSERT_FALSE(pid_init(NULL, &cfg));
    TEST_ASSERT_FALSE(pid_init(&pid, NULL));

    cfg.dt_s = 0.0f;
    TEST_ASSERT_FALSE(pid_init(&pid, &cfg));
}

static void test_pid_proportional_response_and_sign(void)
{
    pid_controller_t pid;
    pid_config_t cfg = make_default_pid_cfg();
    cfg.ki = 0.0f;
    cfg.kd = 0.0f;
    cfg.deadband = 0.0f;
    TEST_ASSERT_TRUE(pid_init(&pid, &cfg));

    int32_t out_pos = pid_compute(&pid, 600.0f, 500.0f);
    TEST_ASSERT_EQ_INT(200, out_pos);

    int32_t out_neg = pid_compute(&pid, 400.0f, 500.0f);
    TEST_ASSERT_EQ_INT(-200, out_neg);
}

static void test_pid_output_clamping(void)
{
    pid_controller_t pid;
    pid_config_t cfg = make_default_pid_cfg();
    cfg.kp = 10.0f;
    cfg.ki = 0.0f;
    cfg.kd = 0.0f;
    TEST_ASSERT_TRUE(pid_init(&pid, &cfg));

    TEST_ASSERT_EQ_INT(1000, pid_compute(&pid, 1000.0f, 0.0f));
    TEST_ASSERT_EQ_INT(-1000, pid_compute(&pid, 0.0f, 1000.0f));
}

static void test_pid_integral_anti_windup(void)
{
    pid_controller_t pid;
    pid_config_t cfg = make_default_pid_cfg();
    cfg.kp = 2.0f;
    cfg.ki = 50.0f;
    cfg.kd = 0.0f;
    cfg.integral_min = -10.0f;
    cfg.integral_max = 10.0f;
    TEST_ASSERT_TRUE(pid_init(&pid, &cfg));

    /* Drive hard into positive saturation for 200 steps. */
    for (int i = 0; i < 200; i++) {
        (void)pid_compute(&pid, 1000.0f, 0.0f);
    }

    /* Conditional integration prevents windup beyond integral_max. */
    TEST_ASSERT_TRUE(pid.integral <= cfg.integral_max);
    TEST_ASSERT_TRUE(pid.integral >= 0.0f);

    /* When error drops slightly negative, output should respond rapidly. */
    int32_t recovery = pid_compute(&pid, 490.0f, 500.0f);
    TEST_ASSERT_TRUE(recovery < 500);
}

static void test_pid_deadband_zero_output(void)
{
    pid_controller_t pid;
    pid_config_t cfg = make_default_pid_cfg();
    cfg.deadband = 10.0f;
    TEST_ASSERT_TRUE(pid_init(&pid, &cfg));

    TEST_ASSERT_EQ_INT(0, pid_compute(&pid, 500.0f, 495.0f));
    TEST_ASSERT_EQ_INT(0, pid_compute(&pid, 500.0f, 510.0f));
}

static void test_pid_derivative_on_measurement_no_setpoint_kick(void)
{
    pid_controller_t pid;
    pid_config_t cfg = make_default_pid_cfg();
    cfg.kp = 1.0f;
    cfg.ki = 0.0f;
    cfg.kd = 5.0f;
    cfg.deadband = 0.0f;
    TEST_ASSERT_TRUE(pid_init(&pid, &cfg));

    /* Establish steady measurement at 500. */
    (void)pid_compute(&pid, 500.0f, 500.0f);

    /* Step setpoint from 500 -> 600 while measurement remains steady at 500. */
    /* With derivative-on-measurement, D term is 0 (only P = 1.0 * 100 = 100). */
    int32_t out = pid_compute(&pid, 600.0f, 500.0f);
    TEST_ASSERT_EQ_INT(100, out);
}

static void test_pid_reset_clears_state(void)
{
    pid_controller_t pid;
    pid_config_t cfg = make_default_pid_cfg();
    cfg.kp = 0.0f;
    cfg.ki = 10.0f;
    cfg.kd = 0.0f;
    TEST_ASSERT_TRUE(pid_init(&pid, &cfg));

    (void)pid_compute(&pid, 800.0f, 500.0f);
    TEST_ASSERT_TRUE(test_abs_f(pid.integral) > 0.0f);

    pid_reset(&pid);
    TEST_ASSERT_FALSE(pid.initialized);
    TEST_ASSERT_TRUE(test_abs_f(pid.integral) == 0.0f);
    TEST_ASSERT_TRUE(test_abs_f(pid.prev_output) == 0.0f);
}

static void test_pid_slew_limit_and_stiction_deadzone(void)
{
    pid_controller_t pid;
    pid_config_t cfg = make_default_pid_cfg();
    cfg.kp = 1.0f;
    cfg.ki = 20.0f;
    cfg.kd = 0.0f;
    cfg.deadband = 2.0f;
    cfg.min_effective_drive = 150.0f;
    cfg.max_slew_per_step = 100.0f;
    TEST_ASSERT_TRUE(pid_init(&pid, &cfg));

    /* Small error outside deadband gets boosted to min_effective_drive,
       then clamped by max_slew_per_step from prev_output=0 -> 100. */
    int32_t out1 = pid_compute(&pid, 510.0f, 500.0f);
    TEST_ASSERT_EQ_INT(100, out1);

    /* Next step slews smoothly up to min_effective_drive (150) without winding up
       integrator while slew-limited on step 1. */
    float integral_after_slew = pid.integral;
    int32_t out2 = pid_compute(&pid, 510.0f, 500.0f);
    TEST_ASSERT_EQ_INT(150, out2);
    TEST_ASSERT_TRUE(pid.integral >= integral_after_slew);

    /* Non-finite inputs are rejected cleanly. */
    TEST_ASSERT_FALSE(pid_compute(&pid, 0.0f / 0.0f, 500.0f) != 0);
}

/* -------------------------------------------------------------------------- */
/* Actuator FSM Tests                                                         */
/* -------------------------------------------------------------------------- */

static void test_fsm_init_to_idle_transition(void)
{
    actuator_fsm_t fsm;
    actuator_fsm_config_t fcfg = make_default_fsm_cfg();
    pid_config_t pcfg = make_default_pid_cfg();
    TEST_ASSERT_TRUE(actuator_fsm_init(&fsm, &fcfg, &pcfg));

    actuator_sensor_data_t sensors = make_nominal_sensors();
    actuator_command_t cmd = make_idle_cmd();
    actuator_output_t out;

    actuator_fsm_step(&fsm, &cmd, &sensors, &out);
    TEST_ASSERT_EQ_INT(STATE_INIT, out.state);
    TEST_ASSERT_EQ_INT(0, out.motor_drive);

    advance_fsm_to_idle(&fsm, &sensors, &out);
    TEST_ASSERT_EQ_INT(STATE_IDLE, out.state);
    TEST_ASSERT_EQ_INT(0, out.motor_drive);
    TEST_ASSERT_TRUE(out.brake_engaged);
}

static void test_fsm_move_to_holding_with_hysteresis(void)
{
    actuator_fsm_t fsm;
    actuator_fsm_config_t fcfg = make_default_fsm_cfg();
    pid_config_t pcfg = make_default_pid_cfg();
    TEST_ASSERT_TRUE(actuator_fsm_init(&fsm, &fcfg, &pcfg));

    actuator_sensor_data_t sensors = make_nominal_sensors();
    actuator_output_t out;
    advance_fsm_to_idle(&fsm, &sensors, &out);

    actuator_command_t cmd = make_idle_cmd();
    cmd.move_enable = true;
    cmd.target_permille = 800;

    sensors.timestamp_ms += ACTUATOR_TICK_MS;
    sensors.last_comm_rx_ms = sensors.timestamp_ms;
    actuator_fsm_step(&fsm, &cmd, &sensors, &out);
    TEST_ASSERT_EQ_INT(STATE_MOVING, out.state);
    TEST_ASSERT_TRUE(out.motor_drive > 0);
    TEST_ASSERT_FALSE(out.brake_engaged);

    /* Simulate arrival within arrival_tolerance (8): must dwell settle_confirm_ms (20ms). */
    sensors.feedback_mv = permille_to_mv(795, 300U, 3000U);
    sensors.timestamp_ms += ACTUATOR_TICK_MS;
    sensors.last_comm_rx_ms = sensors.timestamp_ms;
    actuator_fsm_step(&fsm, &cmd, &sensors, &out);
    TEST_ASSERT_EQ_INT(STATE_MOVING, out.state);

    sensors.timestamp_ms += ACTUATOR_TICK_MS;
    sensors.last_comm_rx_ms = sensors.timestamp_ms;
    actuator_fsm_step(&fsm, &cmd, &sensors, &out);
    TEST_ASSERT_EQ_INT(STATE_HOLDING, out.state);
    TEST_ASSERT_EQ_INT(0, out.motor_drive);
    TEST_ASSERT_TRUE(out.brake_engaged);

    /* Drift of 12 permille (> arrival_tolerance 8, <= reengage_tolerance 20)
       must NOT re-engage motor (prevents chattering). */
    sensors.feedback_mv = permille_to_mv(788, 300U, 3000U);
    sensors.timestamp_ms += ACTUATOR_TICK_MS;
    sensors.last_comm_rx_ms = sensors.timestamp_ms;
    actuator_fsm_step(&fsm, &cmd, &sensors, &out);
    TEST_ASSERT_EQ_INT(STATE_HOLDING, out.state);
    TEST_ASSERT_TRUE(out.brake_engaged);

    /* Drift beyond reengage_tolerance (25 permille) re-engages MOVING. */
    sensors.feedback_mv = permille_to_mv(775, 300U, 3000U);
    sensors.timestamp_ms += ACTUATOR_TICK_MS;
    sensors.last_comm_rx_ms = sensors.timestamp_ms;
    actuator_fsm_step(&fsm, &cmd, &sensors, &out);
    TEST_ASSERT_EQ_INT(STATE_MOVING, out.state);
    TEST_ASSERT_FALSE(out.brake_engaged);
}

static void test_fsm_endstop_calibration_inverted_wiring(void)
{
    actuator_fsm_t fsm;
    actuator_fsm_config_t fcfg = make_default_fsm_cfg();
    fcfg.inrush_blank_ms = 20U;
    fcfg.cal_stall_confirm_ms = 30U;
    pid_config_t pcfg = make_default_pid_cfg();
    TEST_ASSERT_TRUE(actuator_fsm_init(&fsm, &fcfg, &pcfg));

    actuator_sensor_data_t sensors = make_nominal_sensors();
    actuator_output_t out;
    advance_fsm_to_idle(&fsm, &sensors, &out);

    actuator_command_t cmd = make_idle_cmd();
    cmd.calibrate_req = true;
    sensors.timestamp_ms += ACTUATOR_TICK_MS;
    sensors.last_comm_rx_ms = sensors.timestamp_ms;
    actuator_fsm_step(&fsm, &cmd, &sensors, &out);
    TEST_ASSERT_EQ_INT(STATE_CALIBRATING, out.state);
    TEST_ASSERT_EQ_INT(CAL_PHASE_SEEK_MIN, out.cal_phase);

    cmd.calibrate_req = false;
    /* Simulate inverted potentiometer: closed stop is at 2850 mV, open stop at 450 mV. */
    sensors.feedback_mv = 2850U;
    sensors.motor_current_ma = 2100U;
    for (int i = 0; i < 6; i++) {
        sensors.timestamp_ms += ACTUATOR_TICK_MS;
        sensors.last_comm_rx_ms = sensors.timestamp_ms;
        actuator_fsm_step(&fsm, &cmd, &sensors, &out);
    }
    TEST_ASSERT_EQ_INT(CAL_PHASE_SETTLE_MIN, out.cal_phase);
    TEST_ASSERT_EQ_INT(0, out.motor_drive);

    /* Wait 100 ms settle + seek max at 450 mV. */
    sensors.motor_current_ma = 300U;
    for (int i = 0; i < 10; i++) {
        sensors.timestamp_ms += ACTUATOR_TICK_MS;
        sensors.last_comm_rx_ms = sensors.timestamp_ms;
        actuator_fsm_step(&fsm, &cmd, &sensors, &out);
    }
    TEST_ASSERT_EQ_INT(CAL_PHASE_SEEK_MAX, out.cal_phase);

    sensors.feedback_mv = 450U;
    sensors.motor_current_ma = 2100U;
    for (int i = 0; i < 6; i++) {
        sensors.timestamp_ms += ACTUATOR_TICK_MS;
        sensors.last_comm_rx_ms = sensors.timestamp_ms;
        actuator_fsm_step(&fsm, &cmd, &sensors, &out);
    }
    TEST_ASSERT_EQ_INT(CAL_PHASE_SETTLE_MAX, out.cal_phase);

    sensors.motor_current_ma = 300U;
    for (int i = 0; i < 10; i++) {
        sensors.timestamp_ms += ACTUATOR_TICK_MS;
        sensors.last_comm_rx_ms = sensors.timestamp_ms;
        actuator_fsm_step(&fsm, &cmd, &sensors, &out);
    }

    TEST_ASSERT_EQ_INT(STATE_IDLE, out.state);
    TEST_ASSERT_TRUE(out.calibrated);
    TEST_ASSERT_TRUE(fsm.cal.inverted);
    TEST_ASSERT_EQ_U32(2850U, fsm.cal.min_mv);
    TEST_ASSERT_EQ_U32(450U, fsm.cal.max_mv);
    TEST_ASSERT_EQ_INT(1000, actuator_fsm_scale_position(&fsm, 450U));
    TEST_ASSERT_EQ_INT(0, actuator_fsm_scale_position(&fsm, 2850U));
}

static void test_fsm_inrush_blanking_vs_i2t_and_hard_short(void)
{
    actuator_fsm_t fsm;
    actuator_fsm_config_t fcfg = make_default_fsm_cfg();
    fcfg.rated_current_ma = 1500U;
    fcfg.hard_current_ma = 4500U;
    fcfg.i2t_trip_a2_ms = 500U; /* 0.5 A^2*s */
    fcfg.inrush_blank_ms = 60U;
    pid_config_t pcfg = make_default_pid_cfg();
    TEST_ASSERT_TRUE(actuator_fsm_init(&fsm, &fcfg, &pcfg));

    actuator_sensor_data_t sensors = make_nominal_sensors();
    actuator_output_t out;
    advance_fsm_to_idle(&fsm, &sensors, &out);

    actuator_command_t cmd = make_idle_cmd();
    cmd.move_enable = true;
    cmd.target_permille = 900;

    /* 50 ms startup inrush at 3500 mA (< hard_current_ma) must NOT trip I2t. */
    sensors.motor_current_ma = 3500U;
    for (int i = 0; i < 5; i++) {
        sensors.feedback_mv += 15U;
        sensors.timestamp_ms += ACTUATOR_TICK_MS;
        sensors.last_comm_rx_ms = sensors.timestamp_ms;
        actuator_fsm_step(&fsm, &cmd, &sensors, &out);
        TEST_ASSERT_EQ_INT(STATE_MOVING, out.state);
    }
    TEST_ASSERT_EQ_U32(0U, out.i2t_load_permille);

    /* Sustained 3500 mA past blanking accumulates I2t and trips FAULT_OVERCURRENT. */
    for (int i = 0; i < 12; i++) {
        sensors.feedback_mv += 10U;
        sensors.timestamp_ms += ACTUATOR_TICK_MS;
        sensors.last_comm_rx_ms = sensors.timestamp_ms;
        actuator_fsm_step(&fsm, &cmd, &sensors, &out);
        if (out.state == STATE_FAULT) {
            break;
        }
    }
    TEST_ASSERT_EQ_INT(STATE_FAULT, out.state);
    TEST_ASSERT_EQ_INT(0, out.motor_drive);
    TEST_ASSERT_TRUE(out.brake_engaged);
    TEST_ASSERT_EQ_U32(FAULT_OVERCURRENT, out.latched_faults);

    /* Hard short (> 4500 mA) trips in 1 tick even during idle/blanking. */
    TEST_ASSERT_TRUE(actuator_fsm_init(&fsm, &fcfg, &pcfg));
    sensors = make_nominal_sensors();
    advance_fsm_to_idle(&fsm, &sensors, &out);
    sensors.motor_current_ma = 4800U;
    sensors.timestamp_ms += ACTUATOR_TICK_MS;
    sensors.last_comm_rx_ms = sensors.timestamp_ms;
    actuator_fsm_step(&fsm, &cmd, &sensors, &out);
    TEST_ASSERT_EQ_INT(STATE_FAULT, out.state);
    TEST_ASSERT_EQ_U32(FAULT_OVERCURRENT, out.active_faults);
}

static void test_fsm_sensor_range_fault(void)
{
    actuator_fsm_t fsm;
    actuator_fsm_config_t fcfg = make_default_fsm_cfg();
    pid_config_t pcfg = make_default_pid_cfg();
    TEST_ASSERT_TRUE(actuator_fsm_init(&fsm, &fcfg, &pcfg));

    actuator_sensor_data_t sensors = make_nominal_sensors();
    actuator_output_t out;
    advance_fsm_to_idle(&fsm, &sensors, &out);

    actuator_command_t cmd = make_idle_cmd();
    sensors.feedback_mv = 100U; /* Under sensor_min_mv (200 mV). */
    sensors.timestamp_ms += ACTUATOR_TICK_MS;
    sensors.last_comm_rx_ms = sensors.timestamp_ms;
    actuator_fsm_step(&fsm, &cmd, &sensors, &out);

    TEST_ASSERT_EQ_INT(STATE_FAULT, out.state);
    TEST_ASSERT_EQ_INT(0, out.motor_drive);
    TEST_ASSERT_EQ_U32(FAULT_SENSOR_RANGE, out.active_faults);
}

static void test_fsm_comm_timeout_fault(void)
{
    actuator_fsm_t fsm;
    actuator_fsm_config_t fcfg = make_default_fsm_cfg();
    fcfg.comm_timeout_ms = 500U;
    pid_config_t pcfg = make_default_pid_cfg();
    TEST_ASSERT_TRUE(actuator_fsm_init(&fsm, &fcfg, &pcfg));

    actuator_sensor_data_t sensors = make_nominal_sensors();
    actuator_output_t out;
    advance_fsm_to_idle(&fsm, &sensors, &out);

    actuator_command_t cmd = make_idle_cmd();
    sensors.timestamp_ms = sensors.last_comm_rx_ms + 600U;
    actuator_fsm_step(&fsm, &cmd, &sensors, &out);

    TEST_ASSERT_EQ_INT(STATE_FAULT, out.state);
    TEST_ASSERT_EQ_INT(0, out.motor_drive);
    TEST_ASSERT_EQ_U32(FAULT_COMM_TIMEOUT, out.active_faults);
}

static void test_fsm_stall_watchdog_immune_to_setpoint_jitter(void)
{
    actuator_fsm_t fsm;
    actuator_fsm_config_t fcfg = make_default_fsm_cfg();
    fcfg.travel_timeout_ms = 50U;
    fcfg.stall_min_progress_permille = 15;
    pid_config_t pcfg = make_default_pid_cfg();
    TEST_ASSERT_TRUE(actuator_fsm_init(&fsm, &fcfg, &pcfg));

    actuator_sensor_data_t sensors = make_nominal_sensors();
    actuator_output_t out;
    advance_fsm_to_idle(&fsm, &sensors, &out);

    actuator_command_t cmd = make_idle_cmd();
    cmd.move_enable = true;
    cmd.target_permille = 950;

    /* Valve is mechanically jammed while master jitters setpoint every tick. */
    for (int i = 0; i < 8; i++) {
        cmd.target_permille = 940 + (i * 2);
        sensors.timestamp_ms += ACTUATOR_TICK_MS;
        sensors.last_comm_rx_ms = sensors.timestamp_ms;
        actuator_fsm_step(&fsm, &cmd, &sensors, &out);
        if (out.state == STATE_FAULT) {
            break;
        }
    }

    TEST_ASSERT_EQ_INT(STATE_FAULT, out.state);
    TEST_ASSERT_EQ_INT(0, out.motor_drive);
    TEST_ASSERT_EQ_U32(FAULT_TRAVEL_TIMEOUT, out.latched_faults);
}

static void test_fsm_fault_latch_blocks_reset_and_recovers(void)
{
    actuator_fsm_t fsm;
    actuator_fsm_config_t fcfg = make_default_fsm_cfg();
    pid_config_t pcfg = make_default_pid_cfg();
    TEST_ASSERT_TRUE(actuator_fsm_init(&fsm, &fcfg, &pcfg));

    actuator_sensor_data_t sensors = make_nominal_sensors();
    actuator_output_t out;
    advance_fsm_to_idle(&fsm, &sensors, &out);

    /* Trigger hard overcurrent fault. */
    actuator_command_t cmd = make_idle_cmd();
    sensors.motor_current_ma = 4900U;
    sensors.timestamp_ms += ACTUATOR_TICK_MS;
    sensors.last_comm_rx_ms = sensors.timestamp_ms;
    actuator_fsm_step(&fsm, &cmd, &sensors, &out);
    TEST_ASSERT_EQ_INT(STATE_FAULT, out.state);

    /* Attempt fault_reset while fault persists -> must remain in FAULT. */
    cmd.fault_reset = true;
    sensors.timestamp_ms += ACTUATOR_TICK_MS;
    sensors.last_comm_rx_ms = sensors.timestamp_ms;
    actuator_fsm_step(&fsm, &cmd, &sensors, &out);
    TEST_ASSERT_EQ_INT(STATE_FAULT, out.state);
    TEST_ASSERT_EQ_INT(0, out.motor_drive);

    /* Clear physical fault without fault_reset -> latch keeps STATE_FAULT. */
    cmd.fault_reset = false;
    sensors.motor_current_ma = 300U;
    sensors.timestamp_ms += ACTUATOR_TICK_MS;
    sensors.last_comm_rx_ms = sensors.timestamp_ms;
    actuator_fsm_step(&fsm, &cmd, &sensors, &out);
    TEST_ASSERT_EQ_INT(STATE_FAULT, out.state);
    TEST_ASSERT_EQ_U32(FAULT_NONE, out.active_faults);
    TEST_ASSERT_EQ_U32(FAULT_OVERCURRENT, out.latched_faults);

    /* Now assert fault_reset with fault cleared -> clean recovery to IDLE. */
    cmd.fault_reset = true;
    sensors.timestamp_ms += ACTUATOR_TICK_MS;
    sensors.last_comm_rx_ms = sensors.timestamp_ms;
    actuator_fsm_step(&fsm, &cmd, &sensors, &out);
    TEST_ASSERT_EQ_INT(STATE_IDLE, out.state);
    TEST_ASSERT_EQ_U32(FAULT_NONE, out.latched_faults);
}

static void test_fsm_safe_stop_priority(void)
{
    actuator_fsm_t fsm;
    actuator_fsm_config_t fcfg = make_default_fsm_cfg();
    pid_config_t pcfg = make_default_pid_cfg();
    TEST_ASSERT_TRUE(actuator_fsm_init(&fsm, &fcfg, &pcfg));

    actuator_sensor_data_t sensors = make_nominal_sensors();
    actuator_output_t out;
    advance_fsm_to_idle(&fsm, &sensors, &out);

    /* Enter MOVING, then assert E-STOP + TIM1 BKIN + overcurrent simultaneously. */
    actuator_command_t cmd = make_idle_cmd();
    cmd.move_enable = true;
    cmd.target_permille = 900;
    sensors.timestamp_ms += ACTUATOR_TICK_MS;
    sensors.last_comm_rx_ms = sensors.timestamp_ms;
    actuator_fsm_step(&fsm, &cmd, &sensors, &out);
    TEST_ASSERT_EQ_INT(STATE_MOVING, out.state);

    sensors.estop_active = true;
    sensors.hw_break_tripped = true;
    sensors.motor_current_ma = 4800U;
    sensors.timestamp_ms += ACTUATOR_TICK_MS;
    sensors.last_comm_rx_ms = sensors.timestamp_ms;
    actuator_fsm_step(&fsm, &cmd, &sensors, &out);

    TEST_ASSERT_EQ_INT(STATE_SAFE_STOP, out.state);
    TEST_ASSERT_EQ_INT(0, out.motor_drive);
    TEST_ASSERT_TRUE(out.brake_engaged);
    TEST_ASSERT_TRUE((out.latched_faults & FAULT_HW_BREAK) != 0U);
}

/* -------------------------------------------------------------------------- */
/* Ring Buffer Tests                                                          */
/* -------------------------------------------------------------------------- */

static void test_rb_push_pop_fifo_order(void)
{
    uint8_t storage[8];
    ring_buffer_t rb;
    TEST_ASSERT_TRUE(rb_init(&rb, storage, sizeof(storage)));

    for (uint8_t i = 0U; i < 5U; i++) {
        TEST_ASSERT_TRUE(rb_push(&rb, (uint8_t)(0x10U + i)));
    }
    TEST_ASSERT_EQ_U32(5U, rb_available(&rb));
    TEST_ASSERT_EQ_U32(3U, rb_free_space(&rb));

    for (uint8_t i = 0U; i < 5U; i++) {
        uint8_t val = 0U;
        TEST_ASSERT_TRUE(rb_pop(&rb, &val));
        TEST_ASSERT_EQ_U32((uint32_t)(0x10U + i), val);
    }
    TEST_ASSERT_EQ_U32(0U, rb_available(&rb));
}

static void test_rb_wrap_around(void)
{
    uint8_t storage[6];
    ring_buffer_t rb;
    TEST_ASSERT_TRUE(rb_init(&rb, storage, sizeof(storage)));

    for (uint8_t i = 0U; i < 4U; i++) {
        TEST_ASSERT_TRUE(rb_push(&rb, i));
    }
    for (uint8_t i = 0U; i < 3U; i++) {
        uint8_t val = 0U;
        TEST_ASSERT_TRUE(rb_pop(&rb, &val));
        TEST_ASSERT_EQ_U32(i, val);
    }

    /* Push 5 more bytes to force multiple wrap-arounds. */
    for (uint8_t i = 10U; i < 15U; i++) {
        TEST_ASSERT_TRUE(rb_push(&rb, i));
    }
    TEST_ASSERT_EQ_U32(6U, rb_available(&rb));

    uint8_t expected[6] = {3U, 10U, 11U, 12U, 13U, 14U};
    for (size_t i = 0U; i < 6U; i++) {
        uint8_t val = 0U;
        TEST_ASSERT_TRUE(rb_pop(&rb, &val));
        TEST_ASSERT_EQ_U32(expected[i], val);
    }
}

static void test_rb_full_buffer_rejection(void)
{
    uint8_t storage[4];
    ring_buffer_t rb;
    TEST_ASSERT_TRUE(rb_init(&rb, storage, sizeof(storage)));

    for (uint8_t i = 0U; i < 4U; i++) {
        TEST_ASSERT_TRUE(rb_push(&rb, (uint8_t)(i + 1U)));
    }
    TEST_ASSERT_EQ_U32(0U, rb_free_space(&rb));
    TEST_ASSERT_FALSE(rb_push(&rb, 0x99U));

    uint8_t val = 0U;
    TEST_ASSERT_TRUE(rb_pop(&rb, &val));
    TEST_ASSERT_EQ_U32(1U, val);
}

static void test_rb_empty_buffer_handling(void)
{
    uint8_t storage[4];
    ring_buffer_t rb;
    TEST_ASSERT_TRUE(rb_init(&rb, storage, sizeof(storage)));

    uint8_t val = 0xAAU;
    TEST_ASSERT_FALSE(rb_pop(&rb, &val));
    TEST_ASSERT_EQ_U32(0xAAU, val);
    TEST_ASSERT_EQ_U32(0U, rb_available(&rb));
}

static void test_rb_clear_resets_buffer(void)
{
    uint8_t storage[4];
    ring_buffer_t rb;
    TEST_ASSERT_TRUE(rb_init(&rb, storage, sizeof(storage)));

    TEST_ASSERT_TRUE(rb_push(&rb, 1U));
    TEST_ASSERT_TRUE(rb_push(&rb, 2U));
    rb_clear(&rb);

    TEST_ASSERT_EQ_U32(0U, rb_available(&rb));
    TEST_ASSERT_EQ_U32(4U, rb_free_space(&rb));
}

/* -------------------------------------------------------------------------- */
/* Modbus RTU Tests                                                           */
/* -------------------------------------------------------------------------- */

static bool test_holding_validator(uint16_t reg_addr,
                                   uint16_t value,
                                   void *user_ctx)
{
    (void)user_ctx;
    if (reg_addr == 0U) {
        return value <= 1000U;
    }
    return true;
}

typedef struct {
    bool   dir_log[4];
    size_t dir_count;
    uint8_t tx_buf[MODBUS_RTU_MAX_FRAME_LEN];
    size_t tx_len;
} rs485_spy_t;

static void spy_rs485_dir(bool tx_enable, void *user_ctx)
{
    rs485_spy_t *spy = (rs485_spy_t *)user_ctx;
    if (spy->dir_count < 4U) {
        spy->dir_log[spy->dir_count++] = tx_enable;
    }
}

static bool spy_uart_tx(const uint8_t *data, size_t len, void *user_ctx)
{
    rs485_spy_t *spy = (rs485_spy_t *)user_ctx;
    memcpy(spy->tx_buf, data, len);
    spy->tx_len = len;
    return true;
}

static void build_req_with_crc(uint8_t *buf, size_t payload_len)
{
    uint16_t crc = modbus_crc16(buf, payload_len);
    buf[payload_len]      = (uint8_t)(crc & 0xFFU);
    buf[payload_len + 1U] = (uint8_t)((crc >> 8) & 0xFFU);
}

static void test_modbus_crc16_known_vector(void)
{
    const uint8_t msg[6] = {0x01U, 0x03U, 0x00U, 0x00U, 0x00U, 0x02U};
    uint16_t crc = modbus_crc16(msg, sizeof(msg));

    /* Wire order: low byte 0xC4, high byte 0x0B -> uint16_t = 0x0BC4. */
    TEST_ASSERT_EQ_U32(0x0BC4U, crc);

    const uint8_t full[8] = {0x01U, 0x03U, 0x00U, 0x00U, 0x00U, 0x02U, 0xC4U, 0x0BU};
    TEST_ASSERT_TRUE(modbus_validate_crc(full, sizeof(full)));
}

static void test_modbus_fc03_read_holding_registers(void)
{
    uint16_t holding[4] = {0x0123U, 0x0456U, 0x0789U, 0x0001U};
    uint16_t input[2]   = {0U, 0U};
    modbus_rtu_ctx_t ctx;
    TEST_ASSERT_TRUE(modbus_rtu_init(&ctx, 1U, holding, 4U, input, 2U));

    const uint8_t req[8] = {0x01U, 0x03U, 0x00U, 0x00U, 0x00U, 0x02U, 0xC4U, 0x0BU};
    uint8_t resp[MODBUS_RTU_MAX_FRAME_LEN];
    size_t resp_len = 0U;

    modbus_status_t st = modbus_rtu_process_frame(&ctx, req, sizeof(req),
                                                  resp, sizeof(resp), &resp_len);
    TEST_ASSERT_EQ_INT(MODBUS_STATUS_OK, st);
    TEST_ASSERT_EQ_U32(9U, resp_len);
    TEST_ASSERT_TRUE(modbus_validate_crc(resp, resp_len));

    const uint8_t expected_hdr[7] = {0x01U, 0x03U, 0x04U, 0x01U, 0x23U, 0x04U, 0x56U};
    TEST_ASSERT_EQ_BYTES(expected_hdr, resp, sizeof(expected_hdr));
}

static void test_modbus_fc04_read_input_registers(void)
{
    uint16_t holding[2] = {0U, 0U};
    uint16_t input[3]   = {500U, 1250U, (uint16_t)STATE_HOLDING};
    modbus_rtu_ctx_t ctx;
    TEST_ASSERT_TRUE(modbus_rtu_init(&ctx, 1U, holding, 2U, input, 3U));

    uint8_t req[8] = {0x01U, 0x04U, 0x00U, 0x01U, 0x00U, 0x02U, 0x00U, 0x00U};
    build_req_with_crc(req, 6U);

    uint8_t resp[MODBUS_RTU_MAX_FRAME_LEN];
    size_t resp_len = 0U;

    modbus_status_t st = modbus_rtu_process_frame(&ctx, req, sizeof(req),
                                                  resp, sizeof(resp), &resp_len);
    TEST_ASSERT_EQ_INT(MODBUS_STATUS_OK, st);
    TEST_ASSERT_EQ_U32(9U, resp_len);
    TEST_ASSERT_TRUE(modbus_validate_crc(resp, resp_len));
    TEST_ASSERT_EQ_U32(0x04U, resp[1]);
    TEST_ASSERT_EQ_U32(0x04U, resp[2]);
    TEST_ASSERT_EQ_U32(0x04U, resp[3]);
    TEST_ASSERT_EQ_U32(0xE2U, resp[4]); /* 1250 = 0x04E2 */
}

static void test_modbus_fc06_write_and_rs485_dir_hook(void)
{
    uint16_t holding[4] = {100U, 0U, 0U, 0U};
    uint16_t input[2]   = {0U, 0U};
    rs485_spy_t spy;
    memset(&spy, 0, sizeof(spy));

    modbus_rtu_ctx_t ctx;
    TEST_ASSERT_TRUE(modbus_rtu_init(&ctx, 1U, holding, 4U, input, 2U));
    ctx.write_validate = test_holding_validator;
    ctx.rs485_dir_cb = spy_rs485_dir;
    ctx.uart_tx_cb = spy_uart_tx;
    ctx.user_ctx = &spy;

    uint8_t req[8] = {0x01U, 0x06U, 0x00U, 0x00U, 0x02U, 0xEEU, 0x00U, 0x00U};
    build_req_with_crc(req, 6U); /* 0x02EE = 750 permille */

    modbus_status_t st = modbus_rtu_handle_and_reply(&ctx, req, sizeof(req));
    TEST_ASSERT_EQ_INT(MODBUS_STATUS_OK, st);
    TEST_ASSERT_EQ_U32(750U, holding[0]);
    TEST_ASSERT_EQ_U32(8U, spy.tx_len);
    TEST_ASSERT_EQ_BYTES(req, spy.tx_buf, 8U);
    TEST_ASSERT_EQ_U32(2U, spy.dir_count);
    TEST_ASSERT_TRUE(spy.dir_log[0]);   /* TX enabled before transmit */
    TEST_ASSERT_FALSE(spy.dir_log[1]);  /* RX restored after transmit */
}

static void test_modbus_fc06_out_of_range_exception_03(void)
{
    uint16_t holding[4] = {250U, 0U, 0U, 0U};
    uint16_t input[2]   = {0U, 0U};
    modbus_rtu_ctx_t ctx;
    TEST_ASSERT_TRUE(modbus_rtu_init(&ctx, 1U, holding, 4U, input, 2U));
    ctx.write_validate = test_holding_validator;

    /* Attempt to write 1500 (> 1000 limit) to reg 0. */
    uint8_t req[8] = {0x01U, 0x06U, 0x00U, 0x00U, 0x05U, 0xDCU, 0x00U, 0x00U};
    build_req_with_crc(req, 6U);

    uint8_t resp[MODBUS_RTU_MAX_FRAME_LEN];
    size_t resp_len = 0U;
    modbus_status_t st = modbus_rtu_process_frame(&ctx, req, sizeof(req),
                                                  resp, sizeof(resp), &resp_len);

    TEST_ASSERT_EQ_INT(MODBUS_STATUS_EXCEPTION, st);
    TEST_ASSERT_EQ_U32(5U, resp_len);
    TEST_ASSERT_EQ_U32(0x86U, resp[1]);
    TEST_ASSERT_EQ_U32(MODBUS_EX_ILLEGAL_DATA_VALUE, resp[2]);
    TEST_ASSERT_TRUE(modbus_validate_crc(resp, resp_len));
    TEST_ASSERT_EQ_U32(250U, holding[0]); /* Unchanged */
}

static void test_modbus_unsupported_fc_exception_01(void)
{
    uint16_t holding[2] = {0U, 0U};
    uint16_t input[2]   = {0U, 0U};
    modbus_rtu_ctx_t ctx;
    TEST_ASSERT_TRUE(modbus_rtu_init(&ctx, 1U, holding, 2U, input, 2U));

    /* FC 0x17 (Read/Write Multiple Registers) is unsupported -> Exception 0x01. */
    uint8_t req[8] = {0x01U, 0x17U, 0x00U, 0x00U, 0x00U, 0x01U, 0x00U, 0x00U};
    build_req_with_crc(req, 6U);

    uint8_t resp[MODBUS_RTU_MAX_FRAME_LEN];
    size_t resp_len = 0U;
    modbus_status_t st = modbus_rtu_process_frame(&ctx, req, sizeof(req),
                                                  resp, sizeof(resp), &resp_len);

    TEST_ASSERT_EQ_INT(MODBUS_STATUS_EXCEPTION, st);
    TEST_ASSERT_EQ_U32(5U, resp_len);
    TEST_ASSERT_EQ_U32(0x97U, resp[1]);
    TEST_ASSERT_EQ_U32(MODBUS_EX_ILLEGAL_FUNCTION, resp[2]);
    TEST_ASSERT_TRUE(modbus_validate_crc(resp, resp_len));
}

static void test_modbus_bad_address_exception_02(void)
{
    uint16_t holding[2] = {0U, 0U};
    uint16_t input[2]   = {0U, 0U};
    modbus_rtu_ctx_t ctx;
    TEST_ASSERT_TRUE(modbus_rtu_init(&ctx, 1U, holding, 2U, input, 2U));

    /* Read 2 registers starting at address 1 (exceeds holding[2]). */
    uint8_t req[8] = {0x01U, 0x03U, 0x00U, 0x01U, 0x00U, 0x02U, 0x00U, 0x00U};
    build_req_with_crc(req, 6U);

    uint8_t resp[MODBUS_RTU_MAX_FRAME_LEN];
    size_t resp_len = 0U;
    modbus_status_t st = modbus_rtu_process_frame(&ctx, req, sizeof(req),
                                                  resp, sizeof(resp), &resp_len);

    TEST_ASSERT_EQ_INT(MODBUS_STATUS_EXCEPTION, st);
    TEST_ASSERT_EQ_U32(5U, resp_len);
    TEST_ASSERT_EQ_U32(0x83U, resp[1]);
    TEST_ASSERT_EQ_U32(MODBUS_EX_ILLEGAL_DATA_ADDRESS, resp[2]);
    TEST_ASSERT_TRUE(modbus_validate_crc(resp, resp_len));
}

static void test_modbus_short_and_corrupted_crc_rejection(void)
{
    uint16_t holding[2] = {0U, 0U};
    uint16_t input[2]   = {0U, 0U};
    modbus_rtu_ctx_t ctx;
    TEST_ASSERT_TRUE(modbus_rtu_init(&ctx, 1U, holding, 2U, input, 2U));

    uint8_t resp[MODBUS_RTU_MAX_FRAME_LEN];
    size_t resp_len = 99U;

    const uint8_t short_req[3] = {0x01U, 0x03U, 0x00U};
    modbus_status_t st_short = modbus_rtu_process_frame(&ctx, short_req,
                                                        sizeof(short_req),
                                                        resp, sizeof(resp),
                                                        &resp_len);
    TEST_ASSERT_EQ_INT(MODBUS_STATUS_ERR_LENGTH, st_short);
    TEST_ASSERT_EQ_U32(0U, resp_len);

    const uint8_t bad_crc[8] = {0x01U, 0x03U, 0x00U, 0x00U, 0x00U, 0x02U, 0xFFU, 0xFFU};
    modbus_status_t st_crc = modbus_rtu_process_frame(&ctx, bad_crc,
                                                      sizeof(bad_crc),
                                                      resp, sizeof(resp),
                                                      &resp_len);
    TEST_ASSERT_EQ_INT(MODBUS_STATUS_ERR_CRC, st_crc);
    TEST_ASSERT_EQ_U32(0U, resp_len);
}

static void test_hal_stubs_behavior(void)
{
    hal_stub_reset();
    hal_stub_set_tick_ms(100U);
    hal_stub_advance_tick_ms(25U);
    TEST_ASSERT_EQ_U32(125U, hal_get_tick_ms());

    hal_stub_set_adc_mv((uint8_t)HAL_ADC_CH_POSITION_FB, 2450U);
    TEST_ASSERT_EQ_U32(2450U, hal_adc_read_mv((uint8_t)HAL_ADC_CH_POSITION_FB));

    hal_pwm_set_duty(1500);
    TEST_ASSERT_EQ_INT(1000, hal_stub_get_last_pwm());

    hal_rs485_set_dir(true);
    TEST_ASSERT_TRUE(hal_stub_get_rs485_dir());
}

/* -------------------------------------------------------------------------- */
/* Fieldbus, Concurrency, Tearing & NVM Invariant Tests                       */
/* -------------------------------------------------------------------------- */

static bool reject_gt_1000_on_reg0(uint16_t reg_addr, uint16_t value, void *ctx)
{
    (void)ctx;
    if (reg_addr == 0U) {
        return value <= 1000U;
    }
    if (reg_addr == 1U) {
        return value <= 500U;
    }
    return true;
}

static void test_modbus_fc16_atomic_rollback_and_broadcast(void)
{
    uint16_t holding[4] = {10U, 20U, 30U, 40U};
    uint16_t input[2]   = {0U, 0U};
    modbus_rtu_ctx_t ctx;
    TEST_ASSERT_TRUE(modbus_rtu_init(&ctx, 1U, holding, 4U, input, 2U));
    ctx.write_validate = reject_gt_1000_on_reg0;

    /* FC16 writing 2 regs: reg0=500 (valid), reg1=999 (invalid > 500).
       Atomic two-pass validator must leave reg0 untouched at 10! */
    uint8_t bad_req[13] = {
        0x01U, 0x10U, 0x00U, 0x00U, 0x00U, 0x02U, 0x04U,
        0x01U, 0xF4U, 0x03U, 0xE7U, 0x00U, 0x00U
    };
    build_req_with_crc(bad_req, 11U);

    uint8_t resp[MODBUS_RTU_MAX_FRAME_LEN];
    size_t resp_len = 0U;
    modbus_status_t st = modbus_rtu_process_frame(&ctx, bad_req, sizeof(bad_req),
                                                  resp, sizeof(resp), &resp_len);
    TEST_ASSERT_EQ_INT(MODBUS_STATUS_EXCEPTION, st);
    TEST_ASSERT_EQ_U32(MODBUS_EX_ILLEGAL_DATA_VALUE, resp[2]);
    TEST_ASSERT_EQ_U32(10U, holding[0]);
    TEST_ASSERT_EQ_U32(20U, holding[1]);

    /* Valid broadcast FC16 (addr=0) commits both registers and emits 0 reply bytes. */
    uint8_t bcast_req[13] = {
        0x00U, 0x10U, 0x00U, 0x00U, 0x00U, 0x02U, 0x04U,
        0x02U, 0x58U, 0x01U, 0x90U, 0x00U, 0x00U
    };
    build_req_with_crc(bcast_req, 11U);
    resp_len = 99U;
    st = modbus_rtu_process_frame(&ctx, bcast_req, sizeof(bcast_req),
                                  resp, sizeof(resp), &resp_len);
    TEST_ASSERT_EQ_INT(MODBUS_STATUS_OK, st);
    TEST_ASSERT_EQ_U32(0U, resp_len);
    TEST_ASSERT_EQ_U32(600U, holding[0]);
    TEST_ASSERT_EQ_U32(400U, holding[1]);
}

static void test_modbus_rtu_t15_t35_framing_and_fuzz(void)
{
    uint16_t holding[4] = {0U, 0U, 0U, 0U};
    uint16_t input[2]   = {0U, 0U};
    modbus_rtu_ctx_t ctx;
    TEST_ASSERT_TRUE(modbus_rtu_init(&ctx, 1U, holding, 4U, input, 2U));

    modbus_rtu_rx_t rx;
    modbus_rtu_rx_init(&rx, 19200U); /* T1.5 = 859 us, T3.5 = 2005 us */

    uint8_t req[8] = {0x01U, 0x06U, 0x00U, 0x00U, 0x01U, 0x2CU, 0x00U, 0x00U};
    build_req_with_crc(req, 6U);

    /* Inject first 4 bytes normally, then pause 1200 us (> T1.5, < T3.5) -> frame must drop! */
    uint32_t t = 10000U;
    for (size_t i = 0U; i < 4U; i++) {
        modbus_rtu_rx_feed_byte(&rx, req[i], t);
        t += 500U;
    }
    t += 700U; /* total gap from byte 3 = 1200 us > 859 us */
    for (size_t i = 4U; i < 8U; i++) {
        modbus_rtu_rx_feed_byte(&rx, req[i], t);
        t += 500U;
    }
    TEST_ASSERT_EQ_U32(1U, rx.diag.t15_errors);
    TEST_ASSERT_FALSE(modbus_rtu_rx_poll_timeout(&rx, t + 3000U));
    TEST_ASSERT_EQ_U32(0U, holding[0]);

    /* Now feed a clean frame within T1.5 and wait T3.5 -> commits 300. */
    uint8_t rb_mem[64];
    ring_buffer_t rb;
    TEST_ASSERT_TRUE(rb_init(&rb, rb_mem, sizeof(rb_mem)));
    for (size_t i = 0U; i < 8U; i++) {
        TEST_ASSERT_TRUE(rb_push(&rb, req[i]));
    }
    t += 10000U;
    modbus_status_t st = MODBUS_STATUS_ERR_ARG;
    TEST_ASSERT_FALSE(modbus_rtu_poll_ring(&ctx, &rx, &rb, t, &st));
    TEST_ASSERT_TRUE(modbus_rtu_poll_ring(&ctx, &rx, &rb, t + rx.t35_us + 10U, &st));
    TEST_ASSERT_EQ_INT(MODBUS_STATUS_OK, st);
    TEST_ASSERT_EQ_U32(300U, holding[0]);

    /* Deterministic fuzzing: 20,000 arbitrary byte streams must never crash or hang. */
    uint32_t prng = 0x12345678U;
    for (uint32_t iter = 0U; iter < 20000U; iter++) {
        prng = (prng * 1664525U) + 1013904223U;
        uint8_t b = (uint8_t)(prng >> 24);
        t += (prng & 0xFFFU);
        modbus_rtu_rx_feed_byte(&rx, b, t);
        if (modbus_rtu_rx_poll_timeout(&rx, t + ((prng >> 12) & 0x1FFFU))) {
            uint8_t resp[MODBUS_RTU_MAX_FRAME_LEN];
            size_t rlen = 0U;
            (void)modbus_rtu_process_frame(&ctx, rx.buf, rx.len, resp, sizeof(resp), &rlen);
            modbus_rtu_rx_reset(&rx);
        }
    }
}

static void test_nonblocking_async_tx_and_de_re_concurrency(void)
{
    hal_stub_reset();

    uint16_t holding[4] = {0x1111U, 0x2222U, 0U, 0U};
    uint16_t input[2]   = {0U, 0U};
    modbus_rtu_ctx_t ctx;
    TEST_ASSERT_TRUE(modbus_rtu_init(&ctx, 1U, holding, 4U, input, 2U));
    ctx.use_async_hal_tx = true;

    modbus_rtu_rx_t rx;
    modbus_rtu_rx_init(&rx, 115200U);

    uint8_t req[8] = {0x01U, 0x03U, 0x00U, 0x00U, 0x00U, 0x02U, 0x00U, 0x00U};
    build_req_with_crc(req, 6U);

    uint8_t rx_mem[64];
    ring_buffer_t rx_rb;
    TEST_ASSERT_TRUE(rb_init(&rx_rb, rx_mem, sizeof(rx_mem)));
    for (size_t i = 0U; i < sizeof(req); i++) {
        TEST_ASSERT_TRUE(rb_push(&rx_rb, req[i]));
    }

    modbus_status_t st = MODBUS_STATUS_ERR_ARG;
    TEST_ASSERT_FALSE(modbus_rtu_poll_ring(&ctx, &rx, &rx_rb, 1000U, &st));
    TEST_ASSERT_TRUE(modbus_rtu_poll_ring(&ctx, &rx, &rx_rb, 3000U, &st));
    TEST_ASSERT_EQ_INT(MODBUS_STATUS_OK, st);

    /* Immediately after queuing TX reply, DE/RE MUST be HIGH and TX busy. */
    TEST_ASSERT_TRUE(hal_uart_is_tx_busy());
    TEST_ASSERT_TRUE(hal_stub_get_rs485_dir());

    /* Drain 8 of 9 response bytes: DE/RE must STAY HIGH until final byte finishes! */
    uint8_t wire_resp[16];
    size_t n1 = hal_stub_tx_drain_step(wire_resp, 8U);
    TEST_ASSERT_EQ_U32(8U, n1);
    TEST_ASSERT_TRUE(hal_uart_is_tx_busy());
    TEST_ASSERT_TRUE(hal_stub_get_rs485_dir());

    /* Drain final byte (TC ISR): DE/RE must now drop to RX (false). */
    size_t n2 = hal_stub_tx_drain_step(&wire_resp[8], 4U);
    TEST_ASSERT_EQ_U32(1U, n2);
    TEST_ASSERT_FALSE(hal_uart_is_tx_busy());
    TEST_ASSERT_FALSE(hal_stub_get_rs485_dir());
    TEST_ASSERT_TRUE(modbus_validate_crc(wire_resp, 9U));
}

static int s_lock_balance = 0;
static int s_lock_calls = 0;

static uint32_t tearing_spy_lock(void *user_ctx)
{
    (void)user_ctx;
    s_lock_balance++;
    s_lock_calls++;
    return 0xA5U;
}

static void tearing_spy_unlock(uint32_t state, void *user_ctx)
{
    (void)user_ctx;
    if (state == 0xA5U) {
        s_lock_balance--;
    }
}

static void test_register_tearing_and_state_gated_writes(void)
{
    hal_stub_reset();
    actuator_fsm_t fsm;
    actuator_fsm_config_t fcfg = make_default_fsm_cfg();
    pid_config_t pcfg = make_default_pid_cfg();
    TEST_ASSERT_TRUE(actuator_fsm_init(&fsm, &fcfg, &pcfg));

    modbus_rtu_ctx_t mb_ctx;
    mb_ctx.slave_addr = 1U;
    modbus_rtu_rx_t mb_rx;
    modbus_rtu_rx_init(&mb_rx, 19200U);

    nvm_store_t nvm;
    nvm_payload_t nvm_payload;
    nvm_payload_set_defaults(&nvm_payload);
    memset(&nvm, 0, sizeof(nvm));

    actuator_modbus_map_t map;
    TEST_ASSERT_TRUE(actuator_mb_map_init(&map, &fsm, &mb_ctx, &mb_rx, &nvm, &nvm_payload));

    s_lock_balance = 0;
    s_lock_calls = 0;
    mb_ctx.lock_cb = tearing_spy_lock;
    mb_ctx.unlock_cb = tearing_spy_unlock;

    /* Verify split 32-bit telemetry coherence (active_faults, cycle_count, uptime_s). */
    actuator_output_t out;
    memset(&out, 0, sizeof(out));
    out.state = STATE_FAULT;
    out.position_permille = 432;
    out.motor_drive = -750;
    out.active_faults = 0x00010015U;
    out.latched_faults = 0x00020015U;
    out.brake_engaged = true;
    fsm.cycle_count = 0x00030007U;

    actuator_sensor_data_t sensors = make_nominal_sensors();
    actuator_mb_publish_telemetry(&map, &out, &sensors, 0x00040009U, 42U, 3U);

    uint8_t req[8] = {0x01U, 0x04U, 0x00U, 0x00U, 0x00U, 0x14U, 0x00U, 0x00U};
    build_req_with_crc(req, 6U);
    uint8_t resp[MODBUS_RTU_MAX_FRAME_LEN];
    size_t resp_len = 0U;
    TEST_ASSERT_EQ_INT(MODBUS_STATUS_OK,
                       modbus_rtu_process_frame(&mb_ctx, req, sizeof(req),
                                                resp, sizeof(resp), &resp_len));
    TEST_ASSERT_EQ_INT(1, s_lock_calls);
    TEST_ASSERT_EQ_INT(0, s_lock_balance);

    /* Reconstruct split 32-bit active_faults (IR 9=LO, IR 10=HI) & uptime (IR 16=LO, IR 17=HI). */
    uint16_t af_lo = (uint16_t)(((uint16_t)resp[3 + (9 * 2)] << 8) | resp[4 + (9 * 2)]);
    uint16_t af_hi = (uint16_t)(((uint16_t)resp[3 + (10 * 2)] << 8) | resp[4 + (10 * 2)]);
    uint32_t af = ((uint32_t)af_hi << 16) | af_lo;
    TEST_ASSERT_EQ_U32(0x00010015U, af);

    uint16_t up_lo = (uint16_t)(((uint16_t)resp[3 + (16 * 2)] << 8) | resp[4 + (16 * 2)]);
    uint16_t up_hi = (uint16_t)(((uint16_t)resp[3 + (17 * 2)] << 8) | resp[4 + (17 * 2)]);
    uint32_t up = ((uint32_t)up_hi << 16) | up_lo;
    TEST_ASSERT_EQ_U32(0x00040009U, up);

    /* State-gated config write: writing Kp (HR 2) while STATE_MOVING must return BUSY (0x06). */
    fsm.state = STATE_MOVING;
    uint8_t wr_kp[8] = {0x01U, 0x06U, 0x00U, 0x02U, 0x13U, 0x88U, 0x00U, 0x00U};
    build_req_with_crc(wr_kp, 6U);
    TEST_ASSERT_EQ_INT(MODBUS_STATUS_EXCEPTION,
                       modbus_rtu_process_frame(&mb_ctx, wr_kp, sizeof(wr_kp),
                                                resp, sizeof(resp), &resp_len));
    TEST_ASSERT_EQ_U32(MODBUS_EX_SLAVE_DEVICE_BUSY, resp[2]);

    /* Writing Kp while STATE_IDLE succeeds, and edge bits clear atomically on extract. */
    fsm.state = STATE_IDLE;
    TEST_ASSERT_EQ_INT(MODBUS_STATUS_OK,
                       modbus_rtu_process_frame(&mb_ctx, wr_kp, sizeof(wr_kp),
                                                resp, sizeof(resp), &resp_len));
    TEST_ASSERT_EQ_INT(2, s_lock_calls);
    TEST_ASSERT_EQ_INT(0, s_lock_balance);

    map.holding_regs[MB_HR_CTRL_WORD] = MB_CTRL_MOVE_ENABLE | MB_CTRL_CALIBRATE_REQ | MB_CTRL_NVM_SAVE;
    actuator_command_t cmd;
    bool nvm_req = false;
    bool bb_clr = false;
    actuator_mb_extract_command(&map, &cmd, &nvm_req, &bb_clr);
    TEST_ASSERT_TRUE(cmd.move_enable);
    TEST_ASSERT_TRUE(cmd.calibrate_req);
    TEST_ASSERT_TRUE(nvm_req);
    TEST_ASSERT_EQ_U32(MB_CTRL_MOVE_ENABLE, map.holding_regs[MB_HR_CTRL_WORD]);
    TEST_ASSERT_TRUE(test_abs_f(fsm.pid.cfg.kp - 5.0f) < 0.01f);
}

static void test_nvm_dual_bank_torn_write_recovery_and_blackbox(void)
{
    hal_stub_reset();
    hal_stub_flash_reset_all();
    hal_stub_flash_set_bank_count(2U);

    nvm_store_t store;
    nvm_payload_t p;

    /* Cold boot on blank Flash loads defaults. */
    TEST_ASSERT_EQ_INT(NVM_LOAD_DEFAULTS, nvm_load(&store, &p));
    TEST_ASSERT_FALSE(store.has_valid_bank);
    TEST_ASSERT_EQ_U32(2U, store.bank_count);

    /* Save gen 1 (Bank 0) and gen 2 (Bank 1). */
    p.slave_addr = 7U;
    p.cal.min_mv = 410U;
    p.cal.max_mv = 2910U;
    p.cal.valid = true;
    nvm_blackbox_entry_t ev = {1234U, FAULT_TRAVEL_TIMEOUT, STATE_MOVING, 512U, 900U, 2200U};
    nvm_blackbox_push(&p, &ev);
    TEST_ASSERT_TRUE(nvm_save(&store, &p));
    TEST_ASSERT_EQ_U32(0U, store.active_bank);

    p.slave_addr = 12U;
    p.pid.kp = 4.25f;
    TEST_ASSERT_TRUE(nvm_save(&store, &p));
    TEST_ASSERT_EQ_U32(1U, store.active_bank);
    TEST_ASSERT_EQ_U32(2U, store.seq_num);

    /* Simulate sudden power loss mid-write of gen 3 (Bank 0) right before commit_marker! */
    p.slave_addr = 99U;
    hal_stub_flash_fail_after_bytes(64);
    TEST_ASSERT_FALSE(nvm_save(&store, &p));
    hal_stub_flash_fail_after_bytes(-1);

    /* Reboot: must detect torn Bank 0 and recover intact Bank 1 (gen 2, slave_addr=12). */
    nvm_store_t reboot_store;
    nvm_payload_t reboot_p;
    nvm_load_status_t lst = nvm_load(&reboot_store, &reboot_p);
    TEST_ASSERT_EQ_INT(NVM_LOAD_RECOVERED_ONE_BANK, lst);
    TEST_ASSERT_TRUE(reboot_store.has_valid_bank);
    TEST_ASSERT_EQ_U32(1U, reboot_store.active_bank);
    TEST_ASSERT_EQ_U32(2U, reboot_store.seq_num);
    TEST_ASSERT_EQ_U32(12U, reboot_p.slave_addr);
    TEST_ASSERT_TRUE(test_abs_f(reboot_p.pid.kp - 4.25f) < 0.001f);
    TEST_ASSERT_EQ_U32(1U, reboot_p.blackbox_count);
    TEST_ASSERT_EQ_U32(FAULT_TRAVEL_TIMEOUT, reboot_p.blackbox[0].fault_mask);

    /* Circular blackbox overwrite test (> 8 entries). */
    for (uint32_t i = 0U; i < 12U; i++) {
        nvm_blackbox_entry_t e2 = {2000U + i, FAULT_OVERCURRENT, STATE_MOVING, 100U, 800U, 3000U};
        nvm_blackbox_push(&reboot_p, &e2);
    }
    TEST_ASSERT_EQ_U32(NVM_BLACKBOX_CAP, reboot_p.blackbox_count);
}

static void test_nvm_multi_bank_wear_leveling_3_and_10_pages(void)
{
    const uint8_t configs[3] = {3U, 10U, 16U};

    for (size_t c = 0U; c < sizeof(configs); c++) {
        uint8_t n_banks = configs[c];
        hal_stub_reset();
        hal_stub_flash_reset_all();
        hal_stub_flash_set_bank_count(n_banks);

        nvm_store_t store;
        nvm_payload_t p;
        TEST_ASSERT_EQ_INT(NVM_LOAD_DEFAULTS, nvm_load(&store, &p));
        TEST_ASSERT_EQ_U32(n_banks, store.bank_count);
        TEST_ASSERT_FALSE(store.has_valid_bank);

        /* Partial fill (< N saves): remaining banks are still erased -> NVM_LOAD_OK. */
        p.slave_addr = 3U;
        TEST_ASSERT_TRUE(nvm_save(&store, &p));
        p.slave_addr = 4U;
        TEST_ASSERT_TRUE(nvm_save(&store, &p));
        TEST_ASSERT_EQ_U32(1U, store.active_bank);

        nvm_store_t partial_boot;
        nvm_payload_t partial_p;
        TEST_ASSERT_EQ_INT(NVM_LOAD_OK, nvm_load(&partial_boot, &partial_p));
        TEST_ASSERT_EQ_U32(1U, partial_boot.active_bank);
        TEST_ASSERT_EQ_U32(2U, partial_boot.seq_num);
        TEST_ASSERT_EQ_U32(4U, partial_p.slave_addr);

        /* Complete 10 full rotations across all N banks and verify uniform wear. */
        uint32_t total_saves = (uint32_t)n_banks * 10U;
        for (uint32_t s = 3U; s <= total_saves; s++) {
            p.slave_addr = (uint8_t)(1U + (s % 240U));
            p.cycle_count = s * 5U;
            p.pid.kp = 1.5f + (float)(s % 10U) * 0.25f;
            TEST_ASSERT_TRUE(nvm_save(&store, &p));
            TEST_ASSERT_EQ_U32((s - 1U) % n_banks, store.active_bank);
            TEST_ASSERT_EQ_U32(s, store.seq_num);
        }

        for (uint8_t b = 0U; b < n_banks; b++) {
            TEST_ASSERT_EQ_U32(10U, hal_stub_flash_get_erase_count(b));
        }

        nvm_store_t full_boot;
        nvm_payload_t full_p;
        TEST_ASSERT_EQ_INT(NVM_LOAD_OK, nvm_load(&full_boot, &full_p));
        TEST_ASSERT_TRUE(full_boot.has_valid_bank);
        TEST_ASSERT_EQ_U32((total_saves - 1U) % n_banks, full_boot.active_bank);
        TEST_ASSERT_EQ_U32(total_saves, full_boot.seq_num);
        TEST_ASSERT_EQ_U32(total_saves * 5U, full_p.cycle_count);
    }
}

static void test_nvm_multi_bank_torn_write_and_ecc_quadword(void)
{
    /* Emulate 10 x 4 KB pages with 16-byte quad-word ECC write-once Flash (e.g. STM32U385). */
    hal_stub_reset();
    hal_stub_flash_reset_all();
    hal_stub_flash_set_bank_count(10U);
    hal_stub_flash_set_prog_align(16U);

    nvm_store_t store;
    nvm_payload_t p;
    TEST_ASSERT_EQ_INT(NVM_LOAD_DEFAULTS, nvm_load(&store, &p));

    /* Write 15 generations: wraps around 10-page ring and stops at Bank 4 (seq=15). */
    for (uint32_t s = 1U; s <= 15U; s++) {
        p.slave_addr = (uint8_t)(10U + s);
        p.cycle_count = 1000U + s;
        TEST_ASSERT_TRUE(nvm_save(&store, &p));
    }
    TEST_ASSERT_EQ_U32(4U, store.active_bank);
    TEST_ASSERT_EQ_U32(15U, store.seq_num);

    /* Fault-inject torn writes across body, commit_pad, and commit_marker bytes targeting Bank 5. */
    const int32_t cut_points[6] = {1, 64, 224, 228, 238, 239};
    for (size_t k = 0U; k < 6U; k++) {
        p.slave_addr = 200U;
        p.cycle_count = 9999U;
        hal_stub_flash_fail_after_bytes(cut_points[k]);
        TEST_ASSERT_FALSE(nvm_save(&store, &p));
        hal_stub_flash_fail_after_bytes(-1);

        nvm_store_t reboot_store;
        nvm_payload_t reboot_p;
        TEST_ASSERT_EQ_INT(NVM_LOAD_RECOVERED_ONE_BANK, nvm_load(&reboot_store, &reboot_p));
        TEST_ASSERT_TRUE(reboot_store.has_valid_bank);
        TEST_ASSERT_EQ_U32(4U, reboot_store.active_bank);
        TEST_ASSERT_EQ_U32(15U, reboot_store.seq_num);
        TEST_ASSERT_EQ_U32(25U, reboot_p.slave_addr);
        TEST_ASSERT_EQ_U32(1015U, reboot_p.cycle_count);
        store = reboot_store;
    }

    /* Next clean save erases torn Bank 5, programs seq=16, and self-heals the ring. */
    p.slave_addr = 42U;
    p.cycle_count = 1016U;
    TEST_ASSERT_TRUE(nvm_save(&store, &p));
    TEST_ASSERT_EQ_U32(5U, store.active_bank);
    TEST_ASSERT_EQ_U32(16U, store.seq_num);

    nvm_store_t healed_boot;
    nvm_payload_t healed_p;
    TEST_ASSERT_EQ_INT(NVM_LOAD_OK, nvm_load(&healed_boot, &healed_p));
    TEST_ASSERT_EQ_U32(5U, healed_boot.active_bank);
    TEST_ASSERT_EQ_U32(16U, healed_boot.seq_num);
    TEST_ASSERT_EQ_U32(42U, healed_p.slave_addr);

    /* Verify ECC line write-once enforcement (even for 0xFF data) & unaligned rejection. */
    uint8_t ff_line[16];
    memset(ff_line, 0xFF, sizeof(ff_line));
    TEST_ASSERT_TRUE(hal_flash_erase_bank(9U));
    TEST_ASSERT_FALSE(hal_flash_program(9U, 4U, ff_line, 16U));  /* unaligned offset */
    TEST_ASSERT_FALSE(hal_flash_program(9U, 0U, ff_line, 8U));   /* unaligned length for 16B ECC */
    TEST_ASSERT_TRUE(hal_flash_program(9U, 0U, ff_line, 16U));   /* first program succeeds */
    TEST_ASSERT_FALSE(hal_flash_program(9U, 0U, ff_line, 16U));  /* second write to same ECC line fails */

    /* Verify 64-bit (8-byte) double-word ECC Flash compatibility as well. */
    hal_stub_flash_set_prog_align(8U);
    TEST_ASSERT_TRUE(hal_flash_erase_bank(9U));
    p.slave_addr = 43U;
    TEST_ASSERT_TRUE(nvm_save(&healed_boot, &p));
    TEST_ASSERT_EQ_U32(6U, healed_boot.active_bank);
    TEST_ASSERT_EQ_U32(17U, healed_boot.seq_num);
}

static void test_nvm_multi_bank_seq_wrap_bad_sector_and_guards(void)
{
    /* 1. Sequence number wrap-around across UINT32_MAX -> 1 (skipping 0) in 10-bank ring. */
    hal_stub_reset();
    hal_stub_flash_reset_all();
    hal_stub_flash_set_bank_count(10U);

    nvm_store_t store;
    nvm_payload_t p;
    TEST_ASSERT_EQ_INT(NVM_LOAD_DEFAULTS, nvm_load(&store, &p));

    store.seq_num = 0xFFFFFFF8U;
    for (uint32_t i = 0U; i < 12U; i++) {
        p.slave_addr = (uint8_t)(20U + i);
        p.cycle_count = 500U + i;
        TEST_ASSERT_TRUE(nvm_save(&store, &p));
    }
    /* Last seq was 5 (after 0xFFFFFFFF -> 1 -> 2 -> 3 -> 4 -> 5) on Bank 1. */
    TEST_ASSERT_EQ_U32(1U, store.active_bank);
    TEST_ASSERT_EQ_U32(5U, store.seq_num);

    nvm_store_t wrap_boot;
    nvm_payload_t wrap_p;
    TEST_ASSERT_EQ_INT(NVM_LOAD_OK, nvm_load(&wrap_boot, &wrap_p));
    TEST_ASSERT_EQ_U32(1U, wrap_boot.active_bank);
    TEST_ASSERT_EQ_U32(5U, wrap_boot.seq_num);
    TEST_ASSERT_EQ_U32(31U, wrap_p.slave_addr);

    /* 2. Dead/locked sector skip in N >= 3 ring without touching active_bank. */
    hal_stub_flash_fail_erase_on_bank(2); /* Next target after Bank 1 is Bank 2 -> fails erase */
    p.slave_addr = 77U;
    TEST_ASSERT_TRUE(nvm_save(&wrap_boot, &p));
    TEST_ASSERT_EQ_U32(3U, wrap_boot.active_bank); /* Skipped Bank 2, landed on Bank 3 */
    TEST_ASSERT_EQ_U32(6U, wrap_boot.seq_num);
    hal_stub_flash_fail_erase_on_bank(-1);

    /* 3. Invalid payload & incompatible Flash alignment rejection BEFORE erasing any Flash bank. */
    uint32_t erases_before = hal_stub_flash_get_erase_count(4U);
    nvm_payload_t bad_p = p;
    bad_p.slave_addr = 0U;
    TEST_ASSERT_FALSE(nvm_save(&wrap_boot, &bad_p));
    bad_p = p;
    bad_p.pid.kp = 0.0f / 0.0f;
    TEST_ASSERT_FALSE(nvm_save(&wrap_boot, &bad_p));
    bad_p = p;
    bad_p.cal.valid = true;
    bad_p.cal.min_mv = 1500U;
    bad_p.cal.max_mv = 1500U;
    TEST_ASSERT_FALSE(nvm_save(&wrap_boot, &bad_p));
    hal_stub_flash_set_prog_align(32U);
    TEST_ASSERT_FALSE(nvm_save(&wrap_boot, &p));
    hal_stub_flash_set_prog_align(1U);
    TEST_ASSERT_EQ_U32(erases_before, hal_stub_flash_get_erase_count(4U));

    /* 4. Cold-boot dead Bank 0 skip when has_valid_bank == false. */
    hal_stub_flash_reset_all();
    hal_stub_flash_set_bank_count(3U);
    nvm_store_t cold_store;
    nvm_payload_t cold_p;
    TEST_ASSERT_EQ_INT(NVM_LOAD_DEFAULTS, nvm_load(&cold_store, &cold_p));
    hal_stub_flash_fail_erase_on_bank(0);
    TEST_ASSERT_TRUE(nvm_save(&cold_store, &cold_p));
    TEST_ASSERT_EQ_U32(1U, cold_store.active_bank);
    hal_stub_flash_fail_erase_on_bank(-1);

    /* 5. Refuse unsafe bank_count < 2 (cannot preserve backup across erase). */
    hal_stub_flash_set_bank_count(1U);
    TEST_ASSERT_FALSE(nvm_save(&wrap_boot, &p));

    hal_stub_flash_set_bank_count(0U);
    TEST_ASSERT_EQ_INT(NVM_LOAD_DEFAULTS, nvm_load(&wrap_boot, &wrap_p));
    TEST_ASSERT_FALSE(nvm_save(&wrap_boot, &p));
}

static void test_actuator_app_e2e_hw_break_blackbox_and_reboot(void)
{
    hal_stub_reset();
    hal_stub_flash_reset_all();
    hal_stub_set_adc_mv((uint8_t)HAL_ADC_CH_POSITION_FB, 1650U); /* 500 permille */
    hal_stub_set_adc_mv((uint8_t)HAL_ADC_CH_MOTOR_CURR, 150U);   /* 300 mA */

    static actuator_app_t app;
    TEST_ASSERT_TRUE(actuator_app_init(&app));
    TEST_ASSERT_EQ_INT(NVM_LOAD_DEFAULTS, app.boot_nvm_status);
    TEST_ASSERT_TRUE(hal_stub_get_brake_engaged());

    /* Advance past init settle (50 ms). */
    for (int i = 0; i < 6; i++) {
        hal_stub_advance_tick_ms(ACTUATOR_TICK_MS);
        actuator_app_step_10ms(&app, hal_get_tick_ms());
    }
    TEST_ASSERT_EQ_INT(STATE_IDLE, app.last_out.state);

    /* Send FC16 via RX ring buffer: CTRL=MOVE_ENABLE (1), TARGET=800 (0x0320). */
    uint8_t req[13] = {
        0x01U, 0x10U, 0x00U, 0x00U, 0x00U, 0x02U, 0x04U,
        0x00U, 0x01U, 0x03U, 0x20U, 0x00U, 0x00U
    };
    build_req_with_crc(req, 11U);
    hal_stub_rx_inject_frame(req, sizeof(req));
    actuator_app_poll_comm(&app, hal_get_tick_ms(), hal_get_tick_us());
    hal_stub_advance_tick_us(2500U); /* > T3.5 */
    actuator_app_poll_comm(&app, hal_get_tick_ms(), hal_get_tick_us());

    /* Drain async TX reply so DE/RE releases cleanly. */
    uint8_t reply[16];
    TEST_ASSERT_EQ_U32(8U, hal_stub_tx_drain_step(reply, sizeof(reply)));
    TEST_ASSERT_TRUE(modbus_validate_crc(reply, 8U));
    TEST_ASSERT_FALSE(hal_stub_get_rs485_dir());

    /* Next control step engages motor toward 800 permille. */
    hal_stub_advance_tick_ms(ACTUATOR_TICK_MS);
    actuator_app_step_10ms(&app, hal_get_tick_ms());
    TEST_ASSERT_EQ_INT(STATE_MOVING, app.last_out.state);
    TEST_ASSERT_FALSE(hal_stub_get_brake_engaged());
    TEST_ASSERT_TRUE(hal_stub_get_last_pwm() > 0);

    /* Trigger TIM1_BKIN hardware break -> immediate SAFE_STOP + blackbox entry! */
    hal_stub_set_hw_break(true);
    hal_stub_advance_tick_ms(ACTUATOR_TICK_MS);
    actuator_app_step_10ms(&app, hal_get_tick_ms());
    TEST_ASSERT_EQ_INT(STATE_SAFE_STOP, app.last_out.state);
    TEST_ASSERT_EQ_INT(0, hal_stub_get_last_pwm());
    TEST_ASSERT_TRUE(hal_stub_get_brake_engaged());
    TEST_ASSERT_EQ_U32(1U, app.nvm_payload.blackbox_count);
    TEST_ASSERT_TRUE((app.nvm_payload.blackbox[0].fault_mask & FAULT_HW_BREAK) != 0U);

    /* Clear HW break and issue FAULT_RESET + NVM_SAVE via FC06, then reboot! */
    hal_stub_set_hw_break(false);
    uint8_t rst_req[8] = {0x01U, 0x06U, 0x00U, 0x00U, 0x00U,
                        (uint8_t)(MB_CTRL_FAULT_RESET | MB_CTRL_NVM_SAVE), 0x00U, 0x00U};
    build_req_with_crc(rst_req, 6U);
    hal_stub_rx_inject_frame(rst_req, sizeof(rst_req));
    actuator_app_poll_comm(&app, hal_get_tick_ms(), hal_get_tick_us());
    hal_stub_advance_tick_us(2500U);
    actuator_app_poll_comm(&app, hal_get_tick_ms(), hal_get_tick_us());
    (void)hal_stub_tx_drain_step(reply, sizeof(reply));

    hal_stub_advance_tick_ms(ACTUATOR_TICK_MS);
    actuator_app_step_10ms(&app, hal_get_tick_ms());
    TEST_ASSERT_EQ_INT(STATE_IDLE, app.last_out.state);

    /* Reboot app context from Flash (without resetting flash!): blackbox & cycle_count survive. */
    hal_stub_reset();
    static actuator_app_t rebooted;
    TEST_ASSERT_TRUE(actuator_app_init(&rebooted));
    TEST_ASSERT_EQ_INT(NVM_LOAD_OK, rebooted.boot_nvm_status);
    TEST_ASSERT_EQ_U32(1U, rebooted.nvm_payload.blackbox_count);
    TEST_ASSERT_TRUE(rebooted.fsm.cycle_count >= 1U);
}

/* -------------------------------------------------------------------------- */
/* Test Runner Entry Point                                                    */
/* -------------------------------------------------------------------------- */

int main(void)
{
    printf("=== STM32 Industrial Actuator Firmware Unit Tests ===\n");

    /* PID tests (8) */
    RUN_TEST(test_pid_init_validation);
    RUN_TEST(test_pid_proportional_response_and_sign);
    RUN_TEST(test_pid_output_clamping);
    RUN_TEST(test_pid_integral_anti_windup);
    RUN_TEST(test_pid_deadband_zero_output);
    RUN_TEST(test_pid_derivative_on_measurement_no_setpoint_kick);
    RUN_TEST(test_pid_reset_clears_state);
    RUN_TEST(test_pid_slew_limit_and_stiction_deadzone);

    /* FSM tests (9) */
    RUN_TEST(test_fsm_init_to_idle_transition);
    RUN_TEST(test_fsm_move_to_holding_with_hysteresis);
    RUN_TEST(test_fsm_endstop_calibration_inverted_wiring);
    RUN_TEST(test_fsm_inrush_blanking_vs_i2t_and_hard_short);
    RUN_TEST(test_fsm_sensor_range_fault);
    RUN_TEST(test_fsm_comm_timeout_fault);
    RUN_TEST(test_fsm_stall_watchdog_immune_to_setpoint_jitter);
    RUN_TEST(test_fsm_fault_latch_blocks_reset_and_recovers);
    RUN_TEST(test_fsm_safe_stop_priority);

    /* Ring Buffer tests (5) */
    RUN_TEST(test_rb_push_pop_fifo_order);
    RUN_TEST(test_rb_wrap_around);
    RUN_TEST(test_rb_full_buffer_rejection);
    RUN_TEST(test_rb_empty_buffer_handling);
    RUN_TEST(test_rb_clear_resets_buffer);

    /* Modbus RTU tests (8) */
    RUN_TEST(test_modbus_crc16_known_vector);
    RUN_TEST(test_modbus_fc03_read_holding_registers);
    RUN_TEST(test_modbus_fc04_read_input_registers);
    RUN_TEST(test_modbus_fc06_write_and_rs485_dir_hook);
    RUN_TEST(test_modbus_fc06_out_of_range_exception_03);
    RUN_TEST(test_modbus_unsupported_fc_exception_01);
    RUN_TEST(test_modbus_bad_address_exception_02);
    RUN_TEST(test_modbus_short_and_corrupted_crc_rejection);

    /* HAL stub test (1) */
    RUN_TEST(test_hal_stubs_behavior);

    /* Fieldbus, Concurrency, Tearing & NVM Invariants (9) */
    RUN_TEST(test_modbus_fc16_atomic_rollback_and_broadcast);
    RUN_TEST(test_modbus_rtu_t15_t35_framing_and_fuzz);
    RUN_TEST(test_nonblocking_async_tx_and_de_re_concurrency);
    RUN_TEST(test_register_tearing_and_state_gated_writes);
    RUN_TEST(test_nvm_dual_bank_torn_write_recovery_and_blackbox);
    RUN_TEST(test_nvm_multi_bank_wear_leveling_3_and_10_pages);
    RUN_TEST(test_nvm_multi_bank_torn_write_and_ecc_quadword);
    RUN_TEST(test_nvm_multi_bank_seq_wrap_bad_sector_and_guards);
    RUN_TEST(test_actuator_app_e2e_hw_break_blackbox_and_reboot);

    printf("\nSummary: %d/%d tests passed (%d failed)\n",
           s_tests_run - s_tests_failed, s_tests_run, s_tests_failed);

    return (s_tests_failed == 0) ? 0 : 1;
}
