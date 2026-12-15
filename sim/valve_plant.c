#include "valve_plant.h"
#include "actuator_app.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

static float clampf(float v, float lo, float hi)
{
    if (v < lo) {
        return lo;
    }
    if (v > hi) {
        return hi;
    }
    return v;
}

static float absf(float v)
{
    return (v < 0.0f) ? -v : v;
}

static float next_noise_unit(uint32_t *rng)
{
    *rng = (*rng * 1664525U) + 1013904223U;
    uint32_t bits = (*rng >> 16) & 0xFFFFU;
    return ((float)bits / 32767.5f) - 1.0f;
}

valve_plant_params_t valve_plant_default_params(void)
{
    valve_plant_params_t p;
    p.v_bus               = 24.0f;
    p.r_arm_ohm           = 4.6f;
    p.ke_v_per_permille_s = 0.042f; /* No-load ~571 permille/s @ 24 V */
    p.kt_acc_per_amp      = 2400.0f;
    p.rotor_damping       = 1.0f;
    p.backlash_permille   = 14.0f;  /* 1.4% gearbox play */
    p.mesh_stiffness      = 320.0f;
    p.mesh_damping        = 24.0f;
    p.coulomb_friction    = 220.0f;
    p.valve_damping       = 4.0f;
    p.seat_load           = 100.0f;
    p.pot_closed_mv       = 350U;
    p.pot_open_mv         = 2950U;
    p.noise_mv_amp        = 2.0f;
    p.jammed              = false;
    p.wire_broken         = false;
    return p;
}

void valve_plant_init(valve_plant_t *plant,
                      const valve_plant_params_t *params,
                      float initial_pos_permille)
{
    if ((plant == NULL) || (params == NULL)) {
        return;
    }
    (void)memset(plant, 0, sizeof(*plant));
    plant->params = *params;
    float pos = clampf(initial_pos_permille, 0.0f, 1000.0f);
    plant->theta_motor = pos;
    plant->theta_valve = pos;
    plant->omega_motor = 0.0f;
    plant->omega_valve = 0.0f;
    plant->current_ma = 0.0f;
    plant->prng_state = 0xCAFE1234U;
}

void valve_plant_step_10ms(valve_plant_t *plant,
                           int32_t pwm_permille,
                           bool brake_engaged)
{
    if (plant == NULL) {
        return;
    }

    const float dt = 0.001f; /* 1 ms sub-step */
    const valve_plant_params_t *p = &plant->params;
    float duty = clampf((float)pwm_permille / 1000.0f, -1.0f, 1.0f);
    float v_app = duty * p->v_bus;
    float half_bl = 0.5f * p->backlash_permille;

    float i_sum_ma = 0.0f;

    for (int step = 0; step < 10; step++) {
        float emf = p->ke_v_per_permille_s * plant->omega_motor;
        float i_arm = (v_app - emf) / p->r_arm_ohm;
        if (pwm_permille == 0) {
            /* Freewheel / short-brake coasting decay when H-bridge disabled. */
            i_arm = 0.0f;
        }
        i_sum_ma += absf(i_arm) * 1000.0f;

        /* Gearbox backlash coupling torque (zero inside deadzone). */
        float delta = plant->theta_motor - plant->theta_valve;
        float tau_mesh = 0.0f;
        if (delta > half_bl) {
            tau_mesh = p->mesh_stiffness * (delta - half_bl) +
                       p->mesh_damping * (plant->omega_motor - plant->omega_valve);
        } else if (delta < -half_bl) {
            tau_mesh = p->mesh_stiffness * (delta + half_bl) +
                       p->mesh_damping * (plant->omega_motor - plant->omega_valve);
        }

        /* Motor shaft dynamics. */
        float acc_m = (p->kt_acc_per_amp * i_arm) -
                      (p->rotor_damping * plant->omega_motor) -
                      tau_mesh;
        plant->omega_motor += acc_m * dt;
        plant->theta_motor += plant->omega_motor * dt;

        /* Prevent motor shaft from winding infinitely past jammed/end-stop gear teeth. */
        if (plant->theta_motor < -half_bl - 8.0f) {
            plant->theta_motor = -half_bl - 8.0f;
            if (plant->omega_motor < 0.0f) {
                plant->omega_motor = 0.0f;
            }
        } else if (plant->theta_motor > 1000.0f + half_bl + 8.0f) {
            plant->theta_motor = 1000.0f + half_bl + 8.0f;
            if (plant->omega_motor > 0.0f) {
                plant->omega_motor = 0.0f;
            }
        }

        /* Valve stem dynamics: end-stops, mechanical jam, brake, friction, seat load. */
        if (p->jammed || brake_engaged) {
            plant->omega_valve *= 0.6f;
            if (absf(plant->omega_valve) < 0.5f) {
                plant->omega_valve = 0.0f;
            }
        } else {
            float friction = 0.0f;
            if (absf(plant->omega_valve) > 2.0f) {
                friction = (plant->omega_valve > 0.0f) ? p->coulomb_friction
                                                       : -p->coulomb_friction;
            } else {
                /* Static stiction holds until mesh torque exceeds breakaway. */
                if (absf(tau_mesh) <= p->coulomb_friction * 1.15f) {
                    tau_mesh = 0.0f;
                    plant->omega_valve = 0.0f;
                }
            }

            float seat = 0.0f;
            if (plant->theta_valve < 50.0f) {
                seat = p->seat_load * (1.0f - (plant->theta_valve / 50.0f));
                if (plant->omega_valve < 0.0f) {
                    seat = -seat * 0.4f;
                }
            }

            float acc_v = tau_mesh - friction - (p->valve_damping * plant->omega_valve) - seat;
            plant->omega_valve += acc_v * dt;
            plant->theta_valve += plant->omega_valve * dt;
        }

        /* Physical mechanical hard end-stops at 0 and 1000 permille. */
        if (plant->theta_valve <= 0.0f) {
            plant->theta_valve = 0.0f;
            if (plant->omega_valve < 0.0f) {
                plant->omega_valve = 0.0f;
            }
        } else if (plant->theta_valve >= 1000.0f) {
            plant->theta_valve = 1000.0f;
            if (plant->omega_valve > 0.0f) {
                plant->omega_valve = 0.0f;
            }
        }
    }

    plant->current_ma = i_sum_ma / 10.0f;
}

uint16_t valve_plant_read_feedback_mv(valve_plant_t *plant)
{
    if (plant == NULL) {
        return 0U;
    }
    if (plant->params.wire_broken) {
        return 40U; /* Open-circuit pull-down below sensor_min_mv */
    }

    float t = clampf(plant->theta_valve / 1000.0f, 0.0f, 1.0f);
    float ideal_mv = (float)plant->params.pot_closed_mv +
                     t * ((float)plant->params.pot_open_mv - (float)plant->params.pot_closed_mv);
    float noisy_mv = ideal_mv + (next_noise_unit(&plant->prng_state) * plant->params.noise_mv_amp);
    noisy_mv = clampf(noisy_mv, 0.0f, 3300.0f);

    /* 12-bit STM32 ADC quantization (3300 mV / 4095 steps). */
    uint32_t adc_counts = (uint32_t)((noisy_mv * 4095.0f) / 3300.0f + 0.5f);
    if (adc_counts > 4095U) {
        adc_counts = 4095U;
    }
    return (uint16_t)((adc_counts * 3300U) / 4095U);
}

uint16_t valve_plant_read_current_adc_mv(const valve_plant_t *plant)
{
    if (plant == NULL) {
        return 0U;
    }
    float mv = clampf(plant->current_ma / (float)ACTUATOR_CURR_MA_PER_MV, 0.0f, 3300.0f);
    uint32_t adc_counts = (uint32_t)((mv * 4095.0f) / 3300.0f + 0.5f);
    if (adc_counts > 4095U) {
        adc_counts = 4095U;
    }
    return (uint16_t)((adc_counts * 3300U) / 4095U);
}
