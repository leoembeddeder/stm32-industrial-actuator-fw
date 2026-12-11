#include "hal_stm32_port.h"

#ifdef STM32F4
/*
 * Bare-metal STM32F4xx peripheral register map subset (USART1, GPIOA, TIM1, ADC1).
 * Avoids external CubeMX/CMSIS SDK coupling while keeping deterministic MMIO.
 */
#define REG32(addr) (*(volatile uint32_t *)(uintptr_t)(addr))

#define GPIOA_BSRR   REG32(0x40020018U)
#define USART1_SR    REG32(0x40011000U)
#define USART1_DR    REG32(0x40011004U)
#define TIM1_CCR1    REG32(0x40010034U)
#define TIM1_CCR2    REG32(0x40010038U)
#define ADC1_CR2     REG32(0x40012008U)
#define ADC1_SQR3    REG32(0x40012034U)
#define ADC1_SR      REG32(0x40012000U)
#define ADC1_DR      REG32(0x4001204CU)

#define USART_SR_TXE (1U << 7)
#define USART_SR_TC  (1U << 6)
#define ADC_SR_EOC   (1U << 1)
#define ADC_CR2_SWSTART (1U << 30)

static volatile uint32_t s_systick_ms = 0U;

void SysTick_Handler(void);
void SysTick_Handler(void)
{
    s_systick_ms++;
}

bool hal_uart_tx(const uint8_t *data, size_t len)
{
    if ((data == NULL) || (len == 0U)) {
        return false;
    }

    for (size_t i = 0U; i < len; i++) {
        uint32_t guard = 100000U;
        while (((USART1_SR & USART_SR_TXE) == 0U) && (guard > 0U)) {
            guard--;
        }
        if (guard == 0U) {
            return false;
        }
        USART1_DR = (uint32_t)data[i];
    }

    uint32_t tc_guard = 100000U;
    while (((USART1_SR & USART_SR_TC) == 0U) && (tc_guard > 0U)) {
        tc_guard--;
    }
    return (tc_guard > 0U);
}

void hal_rs485_set_dir(bool tx_enable)
{
    /* PA8 drives RS-485 DE/RE transceiver direction pin. */
    if (tx_enable) {
        GPIOA_BSRR = (1U << 8);
    } else {
        GPIOA_BSRR = (1U << (8U + 16U));
    }
}

void hal_pwm_set_duty(int32_t duty_permille)
{
    if (duty_permille > 1000) {
        duty_permille = 1000;
    } else if (duty_permille < -1000) {
        duty_permille = -1000;
    }

    if (duty_permille >= 0) {
        TIM1_CCR1 = (uint32_t)duty_permille;
        TIM1_CCR2 = 0U;
    } else {
        TIM1_CCR1 = 0U;
        TIM1_CCR2 = (uint32_t)(-duty_permille);
    }
}

uint16_t hal_adc_read_mv(uint8_t channel)
{
    ADC1_SQR3 = (uint32_t)(channel & 0x0FU);
    ADC1_CR2 |= ADC_CR2_SWSTART;

    uint32_t guard = 100000U;
    while (((ADC1_SR & ADC_SR_EOC) == 0U) && (guard > 0U)) {
        guard--;
    }
    if (guard == 0U) {
        return 0U;
    }

    uint32_t raw_12bit = ADC1_DR & 0x0FFFU;
    return (uint16_t)((raw_12bit * 3300U) / 4095U);
}

uint32_t hal_get_tick_ms(void)
{
    return s_systick_ms;
}

#else

#include <string.h>

#define HAL_STUB_MAX_ADC_CHANNELS 8U
#define HAL_STUB_MAX_TX_BYTES     256U

static uint32_t s_stub_tick_ms = 0U;
static uint16_t s_stub_adc_mv[HAL_STUB_MAX_ADC_CHANNELS];
static int32_t  s_stub_last_pwm = 0;
static bool     s_stub_rs485_tx = false;
static uint8_t  s_stub_last_tx[HAL_STUB_MAX_TX_BYTES];
static size_t   s_stub_last_tx_len = 0U;

bool hal_uart_tx(const uint8_t *data, size_t len)
{
    if ((data == NULL) || (len == 0U) || (len > HAL_STUB_MAX_TX_BYTES)) {
        return false;
    }
    (void)memcpy(s_stub_last_tx, data, len);
    s_stub_last_tx_len = len;
    return true;
}

void hal_rs485_set_dir(bool tx_enable)
{
    s_stub_rs485_tx = tx_enable;
}

void hal_pwm_set_duty(int32_t duty_permille)
{
    if (duty_permille > 1000) {
        duty_permille = 1000;
    } else if (duty_permille < -1000) {
        duty_permille = -1000;
    }
    s_stub_last_pwm = duty_permille;
}

uint16_t hal_adc_read_mv(uint8_t channel)
{
    if (channel >= HAL_STUB_MAX_ADC_CHANNELS) {
        return 0U;
    }
    return s_stub_adc_mv[channel];
}

uint32_t hal_get_tick_ms(void)
{
    return s_stub_tick_ms;
}

void hal_stub_reset(void)
{
    s_stub_tick_ms = 0U;
    (void)memset(s_stub_adc_mv, 0, sizeof(s_stub_adc_mv));
    s_stub_last_pwm = 0;
    s_stub_rs485_tx = false;
    (void)memset(s_stub_last_tx, 0, sizeof(s_stub_last_tx));
    s_stub_last_tx_len = 0U;
}

void hal_stub_set_tick_ms(uint32_t tick_ms)
{
    s_stub_tick_ms = tick_ms;
}

void hal_stub_advance_tick_ms(uint32_t delta_ms)
{
    s_stub_tick_ms += delta_ms;
}

void hal_stub_set_adc_mv(uint8_t channel, uint16_t mv)
{
    if (channel < HAL_STUB_MAX_ADC_CHANNELS) {
        s_stub_adc_mv[channel] = mv;
    }
}

int32_t hal_stub_get_last_pwm(void)
{
    return s_stub_last_pwm;
}

bool hal_stub_get_rs485_dir(void)
{
    return s_stub_rs485_tx;
}

size_t hal_stub_get_last_tx(uint8_t *out, size_t max_len)
{
    if ((out == NULL) || (max_len == 0U)) {
        return s_stub_last_tx_len;
    }
    size_t copy_len = (s_stub_last_tx_len < max_len) ? s_stub_last_tx_len : max_len;
    (void)memcpy(out, s_stub_last_tx, copy_len);
    return copy_len;
}

#endif /* STM32F4 */
