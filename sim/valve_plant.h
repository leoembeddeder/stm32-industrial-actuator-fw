#ifndef VALVE_PLANT_H
#define VALVE_PLANT_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Physical parameters for a 24V DC geared industrial valve actuator.
 */
typedef struct {
    float v_bus;               /**< Motor bus voltage (V), e.g. 24.0. */
    float r_arm_ohm;           /**< Armature winding resistance (ohm), e.g. 3.8. */
    float ke_v_per_permille_s; /**< Back-EMF constant (V / (permille/s)). */
    float kt_acc_per_amp;      /**< Motor acceleration constant ((permille/s^2) / A). */
    float rotor_damping;       /**< Viscous damping on motor side (1/s). */
    float backlash_permille;   /**< Total gearbox backlash deadzone (permille). */
    float mesh_stiffness;      /**< Gear tooth coupling stiffness (1/s^2). */
    float mesh_damping;        /**< Gear tooth coupling damping (1/s). */
    float coulomb_friction;    /**< Stem static/kinetic friction deceleration (permille/s^2). */
    float valve_damping;       /**< Stem fluid/packing viscous damping (1/s). */
    float seat_load;           /**< Extra seating torque near 0 permille. */
    uint16_t pot_closed_mv;    /**< True potentiometer mV at 0 permille. */
    uint16_t pot_open_mv;      /**< True potentiometer mV at 1000 permille. */
    float noise_mv_amp;        /**< Peak ADC measurement noise in mV. */
    bool  jammed;              /**< Mechanical valve jam fault injection. */
    bool  wire_broken;         /**< Open-circuit feedback sensor injection. */
} valve_plant_params_t;

/**
 * @brief Dynamic continuous-time state of motor, gearbox backlash, and valve stem.
 */
typedef struct {
    valve_plant_params_t params;
    float    theta_motor;   /**< Motor shaft angle reflected to [permille]. */
    float    omega_motor;   /**< Motor shaft angular speed [permille/s]. */
    float    theta_valve;   /**< Valve stem position [0..1000] permille. */
    float    omega_valve;   /**< Valve stem speed [permille/s]. */
    float    current_ma;    /**< Instantaneous armature current [mA]. */
    uint32_t prng_state;
} valve_plant_t;

/**
 * @brief Initialize physical plant with realistic 24V geared valve defaults.
 */
void valve_plant_init(valve_plant_t *plant,
                      const valve_plant_params_t *params,
                      float initial_pos_permille);

/**
 * @brief Return calibrated nominal plant parameter preset.
 */
valve_plant_params_t valve_plant_default_params(void);

/**
 * @brief Advance physics simulation by 10 ms (10 x 1 ms sub-steps).
 */
void valve_plant_step_10ms(valve_plant_t *plant,
                           int32_t pwm_permille,
                           bool brake_engaged);

/**
 * @brief Sample 12-bit quantized position feedback voltage (mV).
 */
uint16_t valve_plant_read_feedback_mv(valve_plant_t *plant);

/**
 * @brief Sample current-sense ADC voltage (mV) at 500 mV/A (2 mA/mV).
 */
uint16_t valve_plant_read_current_adc_mv(const valve_plant_t *plant);

#ifdef __cplusplus
}
#endif

#endif /* VALVE_PLANT_H */
