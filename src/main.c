#include "actuator_app.h"
#include "hal_stm32_port.h"

static actuator_app_t g_actuator_app;

int main(void)
{
    /* Initialize hardware at safe default baudrate, then restore NVM config. */
    hal_board_init(19200U);
    if (!actuator_app_init(&g_actuator_app)) {
        hal_brake_set(true);
        hal_pwm_set_duty(0);
        while (1) {
        }
    }

    uint32_t nvm_baud = nvm_baud_from_code(g_actuator_app.nvm_payload.baud_code);
    hal_uart_set_baud(nvm_baud);

    uint32_t next_tick_ms = hal_get_tick_ms() + ACTUATOR_TICK_MS;

    while (1) {
        uint32_t now_ms = hal_get_tick_ms();
        uint32_t now_us = hal_get_tick_us();

        actuator_app_poll_comm(&g_actuator_app, now_ms, now_us);

        if ((uint32_t)(now_ms - next_tick_ms) < 0x80000000U) {
            next_tick_ms += ACTUATOR_TICK_MS;
            actuator_app_step_10ms(&g_actuator_app, now_ms);
            hal_iwdg_kick();
        }
    }
}
