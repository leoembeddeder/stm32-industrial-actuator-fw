#ifndef HAL_STM32_PORT_H
#define HAL_STM32_PORT_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief ADC channel assignments for STM32F407 actuator board.
 */
typedef enum {
    HAL_ADC_CH_POSITION_FB = 0U, /**< PA0 / ADC1_IN0 */
    HAL_ADC_CH_MOTOR_CURR  = 1U  /**< PA1 / ADC1_IN1 */
} hal_adc_channel_t;

/**
 * @brief NVM Flash bank geometry.
 *
 * Safety invariant: every logical bank MUST map to its own independent
 * physical erase sector/page reserved in the linker script (never share one
 * physical erase sector across multiple logical banks, and never overlap
 * firmware code sectors).
 *
 * - STM32F407VG: fixed 2 banks mapped to reserved Sectors 10 & 11 (128 KB each,
 *   4 KB logical slot).
 * - Multi-page targets (e.g. STM32U385 4 KB pages) / Host SIL: configurable
 *   N >= 2 banks via HAL_NVM_BANK_COUNT (or hal_stub_flash_set_bank_count()
 *   on host).
 */
#ifndef HAL_NVM_BANK_SIZE
#define HAL_NVM_BANK_SIZE  4096U
#endif

#ifndef HAL_NVM_BANK_COUNT
#if defined(STM32F4)
#define HAL_NVM_BANK_COUNT 2U
#else
#define HAL_NVM_BANK_COUNT 10U
#endif
#endif

#ifndef HAL_NVM_MAX_BANKS
#if defined(STM32F4)
#define HAL_NVM_MAX_BANKS HAL_NVM_BANK_COUNT
#else
#define HAL_NVM_MAX_BANKS ((HAL_NVM_BANK_COUNT > 32U) ? HAL_NVM_BANK_COUNT : 32U)
#endif
#endif

/**
 * @brief Initialize MCU clocks, GPIOs, TIM1 PWM+BKIN, ADC1, USART1, TIM3, DWT, IWDG.
 */
void hal_board_init(uint32_t baudrate);

/**
 * @brief Reconfigure USART1 baudrate safely at runtime.
 */
void hal_uart_set_baud(uint32_t baudrate);

/**
 * @brief Blocking UART transmit helper (legacy/sync path).
 */
bool hal_uart_tx(const uint8_t *data, size_t len);

/**
 * @brief Non-blocking RS-485 UART transmit via TX ring buffer + TXE/TC ISRs.
 *
 * Asserts DE/RE immediately and releases it inside USART1 TC ISR once the last
 * byte has physically shifted out on the wire.
 */
bool hal_uart_tx_async(const uint8_t *data, size_t len);

/**
 * @brief Return true while async RS-485 transmission is still shifting out.
 */
bool hal_uart_is_tx_busy(void);

/**
 * @brief Pop one received byte from the UART RX ISR ring buffer.
 */
bool hal_uart_rx_pop(uint8_t *byte);

/**
 * @brief Return accumulated UART hardware error count (ORE + FE + NE).
 */
uint32_t hal_uart_get_hw_errors(void);

/**
 * @brief Control RS-485 transceiver DE/RE direction pin (PB12).
 */
void hal_rs485_set_dir(bool tx_enable);

/**
 * @brief Apply signed H-bridge PWM duty cycle command on TIM1 CH1/CH2 (PE9/PE11).
 */
void hal_pwm_set_duty(int32_t duty_permille);

/**
 * @brief Control fail-safe mechanical holding brake output (PB13, active-low hold).
 *
 * @param engaged true = de-energize solenoid / engage brake, false = release brake.
 */
void hal_brake_set(bool engaged);

/**
 * @brief Sample hardware E-Stop digital input (PC13).
 */
bool hal_estop_active(void);

/**
 * @brief Return true if TIM1 BKIN hardware break (PE15) is latched active.
 */
bool hal_hw_break_active(void);

/**
 * @brief Clear TIM1 BKIN software fault flag after external trip clears.
 */
void hal_hw_break_clear(void);

/**
 * @brief Read scaled analog channel voltage in millivolts.
 */
uint16_t hal_adc_read_mv(uint8_t channel);

/**
 * @brief Return monotonic millisecond tick counter (SysTick).
 */
uint32_t hal_get_tick_ms(void);

/**
 * @brief Return monotonic microsecond timestamp (TIM3/DWT derived).
 */
uint32_t hal_get_tick_us(void);

/**
 * @brief Return raw Cortex-M4 DWT cycle counter (or monotonic stub cycles on host).
 */
uint32_t hal_dwt_get_cycles(void);

/**
 * @brief Convert DWT cycle delta to microseconds.
 */
uint32_t hal_dwt_cycles_to_us(uint32_t cycles);

/**
 * @brief Refresh Independent Watchdog (IWDG).
 */
void hal_iwdg_kick(void);

/**
 * @brief Enter/exit critical section (PRIMASK save/restore on ARM).
 */
uint32_t hal_irq_save(void);
void     hal_irq_restore(uint32_t state);

/**
 * @brief Flash NVM abstraction for multi-bank wear-leveled persistent storage.
 */
uint8_t hal_flash_bank_count(void);
size_t  hal_flash_prog_align(void);
bool    hal_flash_read(uint8_t bank, uint32_t offset, void *dst, size_t len);
bool    hal_flash_erase_bank(uint8_t bank);
bool    hal_flash_program(uint8_t bank, uint32_t offset, const void *src, size_t len);

#ifndef STM32F4
/* Host/unit-test deterministic stub inspection & fault-injection helpers. */
void     hal_stub_reset(void);
void     hal_stub_set_tick_ms(uint32_t tick_ms);
void     hal_stub_advance_tick_ms(uint32_t delta_ms);
void     hal_stub_set_tick_us(uint32_t tick_us);
void     hal_stub_advance_tick_us(uint32_t delta_us);
void     hal_stub_set_adc_mv(uint8_t channel, uint16_t mv);
void     hal_stub_set_estop(bool active);
void     hal_stub_set_hw_break(bool active);
int32_t  hal_stub_get_last_pwm(void);
bool     hal_stub_get_brake_engaged(void);
bool     hal_stub_get_rs485_dir(void);
size_t   hal_stub_get_last_tx(uint8_t *out, size_t max_len);
void     hal_stub_rx_inject_byte(uint8_t byte);
void     hal_stub_rx_inject_frame(const uint8_t *data, size_t len);
size_t   hal_stub_tx_drain_step(uint8_t *out, size_t max_bytes);
void     hal_stub_flash_reset_all(void);
void     hal_stub_flash_fail_after_bytes(int32_t byte_limit);
void     hal_stub_flash_set_bank_count(uint8_t count);
void     hal_stub_flash_set_prog_align(size_t align);
void     hal_stub_flash_fail_erase_on_bank(int32_t bank);
uint32_t hal_stub_flash_get_erase_count(uint8_t bank);
uint32_t hal_stub_get_baudrate(void);
uint32_t hal_stub_get_iwdg_kicks(void);
#endif

#ifdef __cplusplus
}
#endif

#endif /* HAL_STM32_PORT_H */
