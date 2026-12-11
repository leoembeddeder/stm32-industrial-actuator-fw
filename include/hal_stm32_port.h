#ifndef HAL_STM32_PORT_H
#define HAL_STM32_PORT_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief ADC channel assignments for STM32F4 actuator board.
 */
typedef enum {
    HAL_ADC_CH_POSITION_FB = 0U,
    HAL_ADC_CH_MOTOR_CURR  = 1U
} hal_adc_channel_t;

/**
 * @brief Transmit bytes over the RS-485 UART peripheral.
 *
 * @param data Pointer to transmit buffer.
 * @param len  Number of bytes to transmit.
 * @return true on success, false on invalid argument or hardware timeout.
 */
bool hal_uart_tx(const uint8_t *data, size_t len);

/**
 * @brief Control RS-485 transceiver DE/RE direction pin.
 *
 * @param tx_enable true = driver enabled (TX), false = receiver enabled (RX).
 */
void hal_rs485_set_dir(bool tx_enable);

/**
 * @brief Apply signed H-bridge PWM duty cycle command.
 *
 * @param duty_permille Signed duty in [-1000, 1000] (0 = coast/brake stop).
 */
void hal_pwm_set_duty(int32_t duty_permille);

/**
 * @brief Read scaled analog channel voltage in millivolts.
 *
 * @param channel ADC channel identifier.
 * @return Measured voltage in mV.
 */
uint16_t hal_adc_read_mv(uint8_t channel);

/**
 * @brief Return monotonic millisecond tick counter (SysTick).
 */
uint32_t hal_get_tick_ms(void);

#ifndef STM32F4
/* Host/unit-test deterministic stub inspection & injection helpers. */
void     hal_stub_reset(void);
void     hal_stub_set_tick_ms(uint32_t tick_ms);
void     hal_stub_advance_tick_ms(uint32_t delta_ms);
void     hal_stub_set_adc_mv(uint8_t channel, uint16_t mv);
int32_t  hal_stub_get_last_pwm(void);
bool     hal_stub_get_rs485_dir(void);
size_t   hal_stub_get_last_tx(uint8_t *out, size_t max_len);
#endif

#ifdef __cplusplus
}
#endif

#endif /* HAL_STM32_PORT_H */
