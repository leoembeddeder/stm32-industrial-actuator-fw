#include "hal_stm32_port.h"
#include "ring_buffer.h"

#include <string.h>

#ifdef STM32F4
/*
 * Bare-metal STM32F407VG peripheral register map (RM0090).
 *
 * Conflict-free pinout:
 *   PA0  - ADC1_IN0    (Position feedback analog)
 *   PA1  - ADC1_IN1    (H-bridge current sense analog)
 *   PA9  - USART1_TX   (RS-485 DI, AF7)
 *   PA10 - USART1_RX   (RS-485 RO, AF7)
 *   PB12 - GPIO_Out    (RS-485 DE/RE direction, 1=TX / 0=RX)
 *   PB13 - GPIO_Out    (Fail-safe holding brake release, 0=engaged / 1=released)
 *   PC13 - GPIO_In     (Hardware E-Stop, active-low with pull-up)
 *   PE9  - TIM1_CH1    (H-bridge Forward PWM, 21 kHz center-aligned, AF1)
 *   PE11 - TIM1_CH2    (H-bridge Reverse PWM, 21 kHz center-aligned, AF1)
 *   PE15 - TIM1_BKIN   (Hardware break input, active-low fail-safe, AF1)
 *
 * Flash NVM allocation (reserved in stm32f407vg.ld):
 *   Bank 0 -> Sector 10 (0x080C0000, 128 KB sector, 4 KB logical bank)
 *   Bank 1 -> Sector 11 (0x080E0000, 128 KB sector, 4 KB logical bank)
 */

#define REG32(addr) (*(volatile uint32_t *)(uintptr_t)(addr))
#define REG8(addr)  (*(volatile uint8_t *)(uintptr_t)(addr))

#define SYSCLK_HZ 84000000U
#define APB2_HZ   84000000U

/* Core peripherals */
#define SCB_VTOR       REG32(0xE000ED08U)
#define SYST_CSR       REG32(0xE000E010U)
#define SYST_RVR       REG32(0xE000E014U)
#define SYST_CVR       REG32(0xE000E018U)
#define NVIC_ISER0     REG32(0xE000E100U)
#define NVIC_ISER1     REG32(0xE000E104U)
#define COREDEBUG_DEMCR REG32(0xE000EDFCU)
#define DWT_CTRL       REG32(0xE0001000U)
#define DWT_CYCCNT     REG32(0xE0001004U)

/* RCC */
#define RCC_CR         REG32(0x40023800U)
#define RCC_PLLCFGR    REG32(0x40023804U)
#define RCC_CFGR       REG32(0x40023808U)
#define RCC_AHB1ENR    REG32(0x40023830U)
#define RCC_APB1ENR    REG32(0x40023840U)
#define RCC_APB2ENR    REG32(0x40023844U)

/* FLASH */
#define FLASH_ACR      REG32(0x40023C00U)
#define FLASH_KEYR     REG32(0x40023C04U)
#define FLASH_SR       REG32(0x40023C0CU)
#define FLASH_CR       REG32(0x40023C10U)

#define FLASH_KEY1     0x45670123U
#define FLASH_KEY2     0xCDEF89ABU
#define FLASH_SR_BSY   (1U << 16)
#define FLASH_CR_PG    (1U << 0)
#define FLASH_CR_SER   (1U << 1)
#define FLASH_CR_STRT  (1U << 16)
#define FLASH_CR_LOCK  (1U << 31)

/* GPIO */
#define GPIOA_MODER    REG32(0x40020000U)
#define GPIOA_PUPDR    REG32(0x4002000CU)
#define GPIOA_AFRH     REG32(0x40020024U)

#define GPIOB_MODER    REG32(0x40020400U)
#define GPIOB_BSRR     REG32(0x40020418U)

#define GPIOC_MODER    REG32(0x40020800U)
#define GPIOC_PUPDR    REG32(0x4002080CU)
#define GPIOC_IDR      REG32(0x40020810U)

#define GPIOE_MODER    REG32(0x40021000U)
#define GPIOE_PUPDR    REG32(0x4002100CU)
#define GPIOE_AFRH     REG32(0x40021024U)

/* TIM1 (APB2) */
#define TIM1_CR1       REG32(0x40010000U)
#define TIM1_DIER      REG32(0x4001000CU)
#define TIM1_SR        REG32(0x40010010U)
#define TIM1_EGR       REG32(0x40010014U)
#define TIM1_CCMR1     REG32(0x40010018U)
#define TIM1_CCER      REG32(0x40010020U)
#define TIM1_PSC       REG32(0x40010028U)
#define TIM1_ARR       REG32(0x4001002CU)
#define TIM1_CCR1      REG32(0x40010034U)
#define TIM1_CCR2      REG32(0x40010038U)
#define TIM1_BDTR      REG32(0x40010044U)

/* TIM3 (APB1, 1 MHz microsecond counter) */
#define TIM3_CR1       REG32(0x40000400U)
#define TIM3_DIER      REG32(0x4000040CU)
#define TIM3_SR        REG32(0x40000410U)
#define TIM3_EGR       REG32(0x40000414U)
#define TIM3_CNT       REG32(0x40000424U)
#define TIM3_PSC       REG32(0x40000428U)
#define TIM3_ARR       REG32(0x4000042CU)

/* USART1 (APB2) */
#define USART1_SR      REG32(0x40011000U)
#define USART1_DR      REG32(0x40011004U)
#define USART1_BRR     REG32(0x40011008U)
#define USART1_CR1     REG32(0x4001100CU)

#define USART_SR_PE    (1U << 0)
#define USART_SR_FE    (1U << 1)
#define USART_SR_NE    (1U << 2)
#define USART_SR_ORE   (1U << 3)
#define USART_SR_RXNE  (1U << 5)
#define USART_SR_TC    (1U << 6)
#define USART_SR_TXE   (1U << 7)

#define USART_CR1_RE     (1U << 2)
#define USART_CR1_TE     (1U << 3)
#define USART_CR1_RXNEIE (1U << 5)
#define USART_CR1_TCIE   (1U << 6)
#define USART_CR1_TXEIE  (1U << 7)
#define USART_CR1_UE     (1U << 13)

/* ADC1 (APB2) */
#define ADC1_SR        REG32(0x40012000U)
#define ADC1_CR2       REG32(0x40012008U)
#define ADC1_SMPR2     REG32(0x40012010U)
#define ADC1_SQR3      REG32(0x40012034U)
#define ADC1_DR        REG32(0x4001204CU)

#define ADC_SR_EOC      (1U << 1)
#define ADC_CR2_ADON    (1U << 0)
#define ADC_CR2_SWSTART (1U << 30)

/* IWDG */
#define IWDG_KR        REG32(0x40003000U)
#define IWDG_PR        REG32(0x40003004U)
#define IWDG_RLR       REG32(0x40003008U)

#define UART_RB_CAP    512U

static volatile uint32_t s_systick_ms = 0U;
static volatile uint16_t s_tim3_hi = 0U;
static volatile bool     s_tx_busy = false;
static volatile bool     s_hw_break_latched = false;
static volatile uint32_t s_uart_hw_errors = 0U;

static uint8_t       s_rx_storage[UART_RB_CAP];
static uint8_t       s_tx_storage[UART_RB_CAP];
static ring_buffer_t s_rx_rb;
static ring_buffer_t s_tx_rb;

static const uint32_t s_flash_bank_addr[HAL_NVM_BANK_COUNT] = {
    0x080C0000U, /* Sector 10 */
    0x080E0000U  /* Sector 11 */
};
static const uint32_t s_flash_bank_sector[HAL_NVM_BANK_COUNT] = {
    10U,
    11U
};

void SysTick_Handler(void);
void TIM3_IRQHandler(void);
void TIM1_BRK_TIM9_IRQHandler(void);
void USART1_IRQHandler(void);

void SysTick_Handler(void)
{
    s_systick_ms++;
}

void TIM3_IRQHandler(void)
{
    if ((TIM3_SR & 1U) != 0U) {
        TIM3_SR = ~1U;
        s_tim3_hi++;
    }
}

void TIM1_BRK_TIM9_IRQHandler(void)
{
    if ((TIM1_SR & (1U << 7)) != 0U) {
        TIM1_SR = ~(1U << 7);
        s_hw_break_latched = true;
        TIM1_CCR1 = 0U;
        TIM1_CCR2 = 0U;
        hal_brake_set(true);
    }
}

void USART1_IRQHandler(void)
{
    uint32_t sr = USART1_SR;

    if ((sr & (USART_SR_ORE | USART_SR_FE | USART_SR_NE | USART_SR_PE)) != 0U) {
        s_uart_hw_errors++;
        (void)USART1_DR; /* Clear ORE/FE/NE flags on STM32F4 by reading SR then DR. */
    } else if ((sr & USART_SR_RXNE) != 0U) {
        uint8_t b = (uint8_t)(USART1_DR & 0xFFU);
        (void)rb_push(&s_rx_rb, b);
    }

    if (((USART1_CR1 & USART_CR1_TXEIE) != 0U) && ((sr & USART_SR_TXE) != 0U)) {
        uint8_t b = 0U;
        if (rb_pop(&s_tx_rb, &b)) {
            USART1_DR = (uint32_t)b;
        } else {
            USART1_CR1 &= ~USART_CR1_TXEIE;
            USART1_CR1 |= USART_CR1_TCIE;
        }
    }

    if (((USART1_CR1 & USART_CR1_TCIE) != 0U) && ((sr & USART_SR_TC) != 0U)) {
        USART1_CR1 &= ~USART_CR1_TCIE;
        hal_rs485_set_dir(false);
        s_tx_busy = false;
    }
}

static void init_sysclk_84mhz_hsi(void)
{
    /* Enable HSI (16 MHz) and wait until ready. */
    RCC_CR |= (1U << 0);
    while ((RCC_CR & (1U << 1)) == 0U) {
    }

    /* Configure Flash 2 wait states + prefetch + I/D caches for 84 MHz @ 3.3V. */
    FLASH_ACR = (1U << 10) | (1U << 9) | (1U << 8) | 2U;

    /* PLL: HSI/16 = 1 MHz * 168 / 2 = 84 MHz (PLLQ = 4). */
    RCC_PLLCFGR = (16U << 0) | (168U << 6) | (0U << 16) | (0U << 22) | (4U << 24);
    RCC_CR |= (1U << 24); /* PLLON */
    while ((RCC_CR & (1U << 25)) == 0U) {
    }

    /* AHB=/1 (84 MHz), APB1=/2 (42 MHz), APB2=/1 (84 MHz). */
    RCC_CFGR = (4U << 10);
    RCC_CFGR |= 2U; /* SW = PLL */
    while (((RCC_CFGR >> 2) & 0x3U) != 2U) {
    }
}

void hal_board_init(uint32_t baudrate)
{
    (void)rb_init(&s_rx_rb, s_rx_storage, sizeof(s_rx_storage));
    (void)rb_init(&s_tx_rb, s_tx_storage, sizeof(s_tx_storage));
    s_tx_busy = false;
    s_hw_break_latched = false;
    s_uart_hw_errors = 0U;

    init_sysclk_84mhz_hsi();

    /* Enable GPIOA, GPIOB, GPIOC, GPIOE clocks. */
    RCC_AHB1ENR |= (1U << 0) | (1U << 1) | (1U << 2) | (1U << 4);
    /* Enable TIM3 clock. */
    RCC_APB1ENR |= (1U << 1);
    /* Enable TIM1, USART1, ADC1 clocks. */
    RCC_APB2ENR |= (1U << 0) | (1U << 4) | (1U << 8);

    /* PA0, PA1 analog mode (ADC1_IN0, ADC1_IN1). */
    GPIOA_MODER |= (3U << 0) | (3U << 2);

    /* PA9 (USART1_TX), PA10 (USART1_RX) AF7. */
    GPIOA_MODER = (GPIOA_MODER & ~((3U << 18) | (3U << 20))) | (2U << 18) | (2U << 20);
    GPIOA_PUPDR = (GPIOA_PUPDR & ~(3U << 20)) | (1U << 20);
    GPIOA_AFRH  = (GPIOA_AFRH & ~((0xFU << 4) | (0xFU << 8))) | (7U << 4) | (7U << 8);

    /* PB12 (RS485_DE_RE = 0 RX), PB13 (BRAKE_RELEASE = 0 engaged). */
    GPIOB_MODER = (GPIOB_MODER & ~((3U << 24) | (3U << 26))) | (1U << 24) | (1U << 26);
    hal_rs485_set_dir(false);
    hal_brake_set(true);

    /* PC13 (ESTOP_IN) input with pull-up. */
    GPIOC_MODER &= ~(3U << 26);
    GPIOC_PUPDR = (GPIOC_PUPDR & ~(3U << 26)) | (1U << 26);

    /* PE9 (TIM1_CH1), PE11 (TIM1_CH2), PE15 (TIM1_BKIN) AF1. */
    GPIOE_MODER = (GPIOE_MODER & ~((3U << 18) | (3U << 22) | (3U << 30))) |
                  (2U << 18) | (2U << 22) | (2U << 30);
    GPIOE_PUPDR = (GPIOE_PUPDR & ~(3U << 30)) | (1U << 30);
    GPIOE_AFRH  = (GPIOE_AFRH & ~((0xFU << 4) | (0xFU << 12) | (0xFU << 28))) |
                  (1U << 4) | (1U << 12) | (1U << 28);

    /* TIM1: 21 kHz center-aligned PWM (84 MHz / 2 / 2 / 1000), CH1 & CH2 + BKIN. */
    TIM1_CR1 = 0U;
    TIM1_PSC = 1U;
    TIM1_ARR = 1000U;
    TIM1_CCR1 = 0U;
    TIM1_CCR2 = 0U;
    TIM1_CCMR1 = (6U << 4) | (1U << 3) | (6U << 12) | (1U << 11);
    TIM1_CCER  = (1U << 0) | (1U << 4);
    TIM1_BDTR  = (1U << 15) | (1U << 12) | (1U << 11) | (1U << 10); /* MOE | BKE | OSSR | OSSI */
    TIM1_EGR   = (1U << 0); /* UG */
    TIM1_SR    = 0U;
    TIM1_DIER  = (1U << 7); /* BIE */
    TIM1_CR1   = (1U << 5) | (1U << 7) | (1U << 0); /* CMS=1 | ARPE | CEN */
    NVIC_ISER0 = (1U << 24); /* TIM1_BRK_TIM9_IRQn */

    /* TIM3: 1 MHz free-running microsecond counter (TIM3CLK = 84 MHz / 84). */
    TIM3_PSC = 83U;
    TIM3_ARR = 0xFFFFU;
    TIM3_EGR = 1U;
    TIM3_SR  = 0U;
    TIM3_DIER = 1U;
    TIM3_CR1 = 1U;
    NVIC_ISER0 = (1U << 29); /* TIM3_IRQn */

    /* ADC1: enable, 84-cycle sample time on CH0/CH1 for potentiometer stability. */
    ADC1_SMPR2 = (4U << 0) | (4U << 3);
    ADC1_CR2 = ADC_CR2_ADON;

    /* USART1: 8N1 with RXNE interrupt. */
    hal_uart_set_baud(baudrate);
    NVIC_ISER1 = (1U << (37U - 32U)); /* USART1_IRQn = 37 */

    /* SysTick: 1 ms deterministic tick. */
    SYST_RVR = (SYSCLK_HZ / 1000U) - 1U;
    SYST_CVR = 0U;
    SYST_CSR = 0x07U;

    /* Enable Cortex-M4 DWT cycle counter for WCET measurement. */
    COREDEBUG_DEMCR |= (1U << 24);
    DWT_CYCCNT = 0U;
    DWT_CTRL |= 1U;

    /* Independent Watchdog: ~500 ms timeout (LSI 32 kHz / 64 = 500 Hz, reload 250). */
    IWDG_KR = 0x5555U;
    IWDG_PR = 4U;
    IWDG_RLR = 250U;
    IWDG_KR = 0xCCCCU;
}

void hal_uart_set_baud(uint32_t baudrate)
{
    uint32_t b = (baudrate == 0U) ? 19200U : baudrate;
    USART1_CR1 = 0U;
    USART1_BRR = (APB2_HZ + (b / 2U)) / b;
    USART1_CR1 = USART_CR1_UE | USART_CR1_RE | USART_CR1_TE | USART_CR1_RXNEIE;
}

bool hal_uart_tx(const uint8_t *data, size_t len)
{
    if ((data == NULL) || (len == 0U)) {
        return false;
    }

    for (size_t i = 0U; i < len; i++) {
        uint32_t guard = 200000U;
        while (((USART1_SR & USART_SR_TXE) == 0U) && (guard > 0U)) {
            guard--;
        }
        if (guard == 0U) {
            return false;
        }
        USART1_DR = (uint32_t)data[i];
    }

    uint32_t tc_guard = 200000U;
    while (((USART1_SR & USART_SR_TC) == 0U) && (tc_guard > 0U)) {
        tc_guard--;
    }
    return (tc_guard > 0U);
}

bool hal_uart_tx_async(const uint8_t *data, size_t len)
{
    if ((data == NULL) || (len == 0U)) {
        return false;
    }

    uint32_t state = hal_irq_save();
    if (s_tx_busy || (rb_free_space(&s_tx_rb) < len)) {
        hal_irq_restore(state);
        return false;
    }

    for (size_t i = 0U; i < len; i++) {
        (void)rb_push(&s_tx_rb, data[i]);
    }
    s_tx_busy = true;
    hal_rs485_set_dir(true);
    USART1_CR1 &= ~USART_CR1_TCIE;
    USART1_CR1 |= USART_CR1_TXEIE;
    hal_irq_restore(state);
    return true;
}

bool hal_uart_is_tx_busy(void)
{
    return s_tx_busy;
}

bool hal_uart_rx_pop(uint8_t *byte)
{
    return rb_pop(&s_rx_rb, byte);
}

uint32_t hal_uart_get_hw_errors(void)
{
    return s_uart_hw_errors;
}

void hal_rs485_set_dir(bool tx_enable)
{
    if (tx_enable) {
        GPIOB_BSRR = (1U << 12);
    } else {
        GPIOB_BSRR = (1U << (12U + 16U));
    }
}

void hal_pwm_set_duty(int32_t duty_permille)
{
    if (duty_permille > 1000) {
        duty_permille = 1000;
    } else if (duty_permille < -1000) {
        duty_permille = -1000;
    }

    if (s_hw_break_latched) {
        TIM1_CCR1 = 0U;
        TIM1_CCR2 = 0U;
        return;
    }

    if (duty_permille >= 0) {
        TIM1_CCR1 = (uint32_t)duty_permille;
        TIM1_CCR2 = 0U;
    } else {
        TIM1_CCR1 = 0U;
        TIM1_CCR2 = (uint32_t)(-duty_permille);
    }
}

void hal_brake_set(bool engaged)
{
    /* PB13: active-high releases spring brake; LOW engages fail-safe brake. */
    if (engaged) {
        GPIOB_BSRR = (1U << (13U + 16U));
    } else {
        GPIOB_BSRR = (1U << 13);
    }
}

bool hal_estop_active(void)
{
    /* PC13 active-low E-Stop input. */
    return ((GPIOC_IDR & (1U << 13)) == 0U);
}

bool hal_hw_break_active(void)
{
    return s_hw_break_latched;
}

void hal_hw_break_clear(void)
{
    s_hw_break_latched = false;
    TIM1_BDTR |= (1U << 15); /* Re-assert MOE only when caller clears fault. */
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

uint32_t hal_get_tick_us(void)
{
    uint16_t hi1;
    uint16_t lo;
    uint16_t hi2;
    do {
        hi1 = s_tim3_hi;
        lo  = (uint16_t)(TIM3_CNT & 0xFFFFU);
        hi2 = s_tim3_hi;
    } while (hi1 != hi2);
    return ((uint32_t)hi1 << 16) | (uint32_t)lo;
}

uint32_t hal_dwt_get_cycles(void)
{
    return DWT_CYCCNT;
}

uint32_t hal_dwt_cycles_to_us(uint32_t cycles)
{
    return cycles / (SYSCLK_HZ / 1000000U);
}

void hal_iwdg_kick(void)
{
    IWDG_KR = 0xAAAAU;
}

uint32_t hal_irq_save(void)
{
    uint32_t primask;
    __asm volatile("mrs %0, primask\n"
                   "cpsid i\n"
                   : "=r"(primask)
                   :
                   : "memory");
    return primask;
}

void hal_irq_restore(uint32_t state)
{
    __asm volatile("msr primask, %0\n"
                   :
                   : "r"(state)
                   : "memory");
}

_Static_assert(HAL_NVM_BANK_COUNT == 2U,
               "STM32F407VG linker script only reserves Sectors 10 & 11 (2 NVM banks)");

#define FLASH_SR_CLEAR_MASK 0xF3U /* EOP | OPERR | WRPERR | PGAERR | PGPERR | PGSERR */
#define FLASH_SR_ERR_MASK   0xF2U /* OPERR | WRPERR | PGAERR | PGPERR | PGSERR */
#define FLASH_ACR_DCEN      (1U << 10)
#define FLASH_ACR_DCRST     (1U << 12)

static void flash_wait_busy(void)
{
    while ((FLASH_SR & FLASH_SR_BSY) != 0U) {
    }
}

static void flash_flush_dcache(void)
{
    /* Reset STM32F4 ART Data Cache after erase/program so subsequent Flash
       reads (e.g. nvm_save readback verification) never observe stale lines. */
    uint32_t acr = FLASH_ACR;
    bool dcen = ((acr & FLASH_ACR_DCEN) != 0U);
    if (dcen) {
        FLASH_ACR = acr & ~FLASH_ACR_DCEN;
    }
    FLASH_ACR |= FLASH_ACR_DCRST;
    FLASH_ACR &= ~FLASH_ACR_DCRST;
    if (dcen) {
        FLASH_ACR |= FLASH_ACR_DCEN;
    }
    __asm volatile("dsb\n"
                   "isb\n"
                   ::: "memory");
}

static void flash_unlock(void)
{
    if ((FLASH_CR & FLASH_CR_LOCK) != 0U) {
        FLASH_KEYR = FLASH_KEY1;
        FLASH_KEYR = FLASH_KEY2;
    }
}

static void flash_lock(void)
{
    FLASH_CR |= FLASH_CR_LOCK;
}

uint8_t hal_flash_bank_count(void)
{
    return (uint8_t)HAL_NVM_BANK_COUNT;
}

size_t hal_flash_prog_align(void)
{
    return 1U;
}

bool hal_flash_read(uint8_t bank, uint32_t offset, void *dst, size_t len)
{
    if ((bank >= HAL_NVM_BANK_COUNT) || (dst == NULL) ||
        (offset > HAL_NVM_BANK_SIZE) || (len > (HAL_NVM_BANK_SIZE - offset))) {
        return false;
    }
    const void *src = (const void *)(uintptr_t)(s_flash_bank_addr[bank] + offset);
    (void)memcpy(dst, src, len);
    return true;
}

bool hal_flash_erase_bank(uint8_t bank)
{
    if (bank >= HAL_NVM_BANK_COUNT) {
        return false;
    }
    hal_iwdg_kick();
    uint32_t irq = hal_irq_save();
    flash_wait_busy();
    flash_unlock();
    FLASH_SR = FLASH_SR_CLEAR_MASK;
    FLASH_CR &= ~(FLASH_CR_PG | FLASH_CR_SER | (0xFU << 3));
    FLASH_CR |= FLASH_CR_SER | (s_flash_bank_sector[bank] << 3);
    FLASH_CR |= FLASH_CR_STRT;
    __asm volatile("dsb" ::: "memory");
    flash_wait_busy();
    bool ok = ((FLASH_SR & FLASH_SR_ERR_MASK) == 0U);
    FLASH_CR &= ~(FLASH_CR_SER | (0xFU << 3));
    flash_lock();
    flash_flush_dcache();
    hal_irq_restore(irq);
    return ok;
}

bool hal_flash_program(uint8_t bank, uint32_t offset, const void *src, size_t len)
{
    if ((bank >= HAL_NVM_BANK_COUNT) || (src == NULL) ||
        (offset > HAL_NVM_BANK_SIZE) || (len > (HAL_NVM_BANK_SIZE - offset))) {
        return false;
    }
    if (len == 0U) {
        return true;
    }
    const uint8_t *in = (const uint8_t *)src;
    uint32_t base = s_flash_bank_addr[bank] + offset;

    uint32_t irq = hal_irq_save();
    flash_wait_busy();
    flash_unlock();
    FLASH_SR = FLASH_SR_CLEAR_MASK;
    FLASH_CR &= ~(FLASH_CR_SER | (3U << 8)); /* PSIZE = x8 byte programming */
    FLASH_CR |= FLASH_CR_PG;

    for (size_t i = 0U; i < len; i++) {
        REG8(base + (uint32_t)i) = in[i];
        __asm volatile("dsb" ::: "memory");
        flash_wait_busy();
        if ((FLASH_SR & FLASH_SR_ERR_MASK) != 0U) {
            break;
        }
    }

    bool ok = ((FLASH_SR & FLASH_SR_ERR_MASK) == 0U);
    FLASH_CR &= ~FLASH_CR_PG;
    flash_lock();
    flash_flush_dcache();
    hal_irq_restore(irq);
    return ok;
}

#else

#define HAL_STUB_MAX_ADC_CHANNELS 8U
#define HAL_STUB_MAX_TX_BYTES     256U
#define HAL_STUB_RB_CAP           512U

static uint32_t s_stub_tick_ms = 0U;
static uint32_t s_stub_tick_us = 0U;
static uint16_t s_stub_adc_mv[HAL_STUB_MAX_ADC_CHANNELS];
static int32_t  s_stub_last_pwm = 0;
static bool     s_stub_brake_engaged = true;
static bool     s_stub_estop = false;
static bool     s_stub_hw_break = false;
static bool     s_stub_rs485_tx = false;
static uint32_t s_stub_baudrate = 19200U;
static uint32_t s_stub_iwdg_kicks = 0U;
static uint32_t s_stub_dwt_cycles = 0U;
static uint32_t s_stub_uart_hw_errs = 0U;
static uint8_t  s_stub_last_tx[HAL_STUB_MAX_TX_BYTES];
static size_t   s_stub_last_tx_len = 0U;

static uint8_t       s_stub_rx_mem[HAL_STUB_RB_CAP];
static uint8_t       s_stub_tx_mem[HAL_STUB_RB_CAP];
static ring_buffer_t s_stub_rx_rb;
static ring_buffer_t s_stub_tx_rb;
static bool          s_stub_rbs_init = false;
static bool          s_stub_tx_busy = false;

_Static_assert(HAL_NVM_BANK_COUNT <= 255U,
               "HAL_NVM_BANK_COUNT must fit in uint8_t");
_Static_assert(HAL_NVM_MAX_BANKS <= 255U,
               "HAL_NVM_MAX_BANKS must fit in uint8_t");

static uint8_t  s_stub_flash[HAL_NVM_MAX_BANKS][HAL_NVM_BANK_SIZE];
static bool     s_stub_flash_byte_written[HAL_NVM_MAX_BANKS][HAL_NVM_BANK_SIZE];
static uint32_t s_stub_flash_erase_counts[HAL_NVM_MAX_BANKS];
static uint8_t  s_stub_flash_bank_count = (uint8_t)HAL_NVM_BANK_COUNT;
static size_t   s_stub_flash_prog_align = 1U;
static int32_t  s_stub_flash_fail_erase_bank = -1;
static bool     s_stub_flash_init = false;
static int32_t  s_stub_flash_fail_limit = -1;
static int32_t  s_stub_flash_written_since_arm = 0;

static void ensure_stub_init(void)
{
    if (!s_stub_rbs_init) {
        (void)rb_init(&s_stub_rx_rb, s_stub_rx_mem, sizeof(s_stub_rx_mem));
        (void)rb_init(&s_stub_tx_rb, s_stub_tx_mem, sizeof(s_stub_tx_mem));
        s_stub_rbs_init = true;
    }
    if (!s_stub_flash_init) {
        (void)memset(s_stub_flash, 0xFF, sizeof(s_stub_flash));
        (void)memset(s_stub_flash_byte_written, 0, sizeof(s_stub_flash_byte_written));
        (void)memset(s_stub_flash_erase_counts, 0, sizeof(s_stub_flash_erase_counts));
        s_stub_flash_init = true;
    }
}

void hal_board_init(uint32_t baudrate)
{
    hal_stub_reset();
    s_stub_baudrate = (baudrate == 0U) ? 19200U : baudrate;
}

void hal_uart_set_baud(uint32_t baudrate)
{
    s_stub_baudrate = (baudrate == 0U) ? 19200U : baudrate;
}

bool hal_uart_tx(const uint8_t *data, size_t len)
{
    if ((data == NULL) || (len == 0U) || (len > HAL_STUB_MAX_TX_BYTES)) {
        return false;
    }
    (void)memcpy(s_stub_last_tx, data, len);
    s_stub_last_tx_len = len;
    return true;
}

bool hal_uart_tx_async(const uint8_t *data, size_t len)
{
    ensure_stub_init();
    if ((data == NULL) || (len == 0U) || s_stub_tx_busy ||
        (rb_free_space(&s_stub_tx_rb) < len)) {
        return false;
    }
    for (size_t i = 0U; i < len; i++) {
        (void)rb_push(&s_stub_tx_rb, data[i]);
    }
    if (len <= HAL_STUB_MAX_TX_BYTES) {
        (void)memcpy(s_stub_last_tx, data, len);
        s_stub_last_tx_len = len;
    }
    s_stub_rs485_tx = true;
    s_stub_tx_busy = true;
    return true;
}

bool hal_uart_is_tx_busy(void)
{
    return s_stub_tx_busy;
}

bool hal_uart_rx_pop(uint8_t *byte)
{
    ensure_stub_init();
    return rb_pop(&s_stub_rx_rb, byte);
}

uint32_t hal_uart_get_hw_errors(void)
{
    return s_stub_uart_hw_errs;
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
    s_stub_last_pwm = s_stub_hw_break ? 0 : duty_permille;
}

void hal_brake_set(bool engaged)
{
    s_stub_brake_engaged = engaged;
}

bool hal_estop_active(void)
{
    return s_stub_estop;
}

bool hal_hw_break_active(void)
{
    return s_stub_hw_break;
}

void hal_hw_break_clear(void)
{
    s_stub_hw_break = false;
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

uint32_t hal_get_tick_us(void)
{
    return s_stub_tick_us;
}

uint32_t hal_dwt_get_cycles(void)
{
    s_stub_dwt_cycles += 840U; /* ~10 us simulated control loop work */
    return s_stub_dwt_cycles;
}

uint32_t hal_dwt_cycles_to_us(uint32_t cycles)
{
    return cycles / 84U;
}

void hal_iwdg_kick(void)
{
    s_stub_iwdg_kicks++;
}

uint32_t hal_irq_save(void)
{
    return 0U;
}

void hal_irq_restore(uint32_t state)
{
    (void)state;
}

uint8_t hal_flash_bank_count(void)
{
    return s_stub_flash_bank_count;
}

size_t hal_flash_prog_align(void)
{
    return s_stub_flash_prog_align;
}

bool hal_flash_read(uint8_t bank, uint32_t offset, void *dst, size_t len)
{
    ensure_stub_init();
    if ((bank >= s_stub_flash_bank_count) || (dst == NULL) ||
        (offset > HAL_NVM_BANK_SIZE) || (len > (HAL_NVM_BANK_SIZE - offset))) {
        return false;
    }
    (void)memcpy(dst, &s_stub_flash[bank][offset], len);
    return true;
}

bool hal_flash_erase_bank(uint8_t bank)
{
    ensure_stub_init();
    if (bank >= s_stub_flash_bank_count) {
        return false;
    }
    if ((s_stub_flash_fail_erase_bank >= 0) &&
        ((int32_t)bank == s_stub_flash_fail_erase_bank)) {
        return false;
    }
    s_stub_flash_erase_counts[bank]++;
    (void)memset(s_stub_flash[bank], 0xFF, HAL_NVM_BANK_SIZE);
    (void)memset(s_stub_flash_byte_written[bank], 0, HAL_NVM_BANK_SIZE);
    return true;
}

bool hal_flash_program(uint8_t bank, uint32_t offset, const void *src, size_t len)
{
    ensure_stub_init();
    if ((bank >= s_stub_flash_bank_count) || (src == NULL) ||
        (offset > HAL_NVM_BANK_SIZE) || (len > (HAL_NVM_BANK_SIZE - offset))) {
        return false;
    }
    if (len == 0U) {
        return true;
    }
    if (s_stub_flash_prog_align > 1U) {
        if (((offset % s_stub_flash_prog_align) != 0U) ||
            ((len % s_stub_flash_prog_align) != 0U)) {
            return false;
        }
        /* Emulate 64/128-bit ECC Flash restriction: each aligned line can be
           programmed only once between sector/page erases (even if 0xFF). */
        for (size_t i = 0U; i < len; i++) {
            if ((s_stub_flash[bank][offset + i] != 0xFFU) ||
                s_stub_flash_byte_written[bank][offset + i]) {
                return false;
            }
        }
    }
    const uint8_t *in = (const uint8_t *)src;
    for (size_t i = 0U; i < len; i++) {
        if ((s_stub_flash_fail_limit >= 0) &&
            (s_stub_flash_written_since_arm >= s_stub_flash_fail_limit)) {
            return false; /* Simulated sudden power loss mid-write! */
        }
        /* NOR Flash physical behavior: programming can only clear 1 bits to 0. */
        s_stub_flash[bank][offset + i] &= in[i];
        s_stub_flash_byte_written[bank][offset + i] = true;
        s_stub_flash_written_since_arm++;
    }
    return true;
}

void hal_stub_reset(void)
{
    s_stub_tick_ms = 0U;
    s_stub_tick_us = 0U;
    (void)memset(s_stub_adc_mv, 0, sizeof(s_stub_adc_mv));
    s_stub_last_pwm = 0;
    s_stub_brake_engaged = true;
    s_stub_estop = false;
    s_stub_hw_break = false;
    s_stub_rs485_tx = false;
    s_stub_baudrate = 19200U;
    s_stub_iwdg_kicks = 0U;
    s_stub_dwt_cycles = 0U;
    s_stub_uart_hw_errs = 0U;
    (void)memset(s_stub_last_tx, 0, sizeof(s_stub_last_tx));
    s_stub_last_tx_len = 0U;
    s_stub_tx_busy = false;
    s_stub_rbs_init = false;
    ensure_stub_init();
    rb_clear(&s_stub_rx_rb);
    rb_clear(&s_stub_tx_rb);
}

void hal_stub_set_tick_ms(uint32_t tick_ms)
{
    s_stub_tick_ms = tick_ms;
    s_stub_tick_us = tick_ms * 1000U;
}

void hal_stub_advance_tick_ms(uint32_t delta_ms)
{
    s_stub_tick_ms += delta_ms;
    s_stub_tick_us += delta_ms * 1000U;
}

void hal_stub_set_tick_us(uint32_t tick_us)
{
    s_stub_tick_us = tick_us;
}

void hal_stub_advance_tick_us(uint32_t delta_us)
{
    s_stub_tick_us += delta_us;
}

void hal_stub_set_adc_mv(uint8_t channel, uint16_t mv)
{
    if (channel < HAL_STUB_MAX_ADC_CHANNELS) {
        s_stub_adc_mv[channel] = mv;
    }
}

void hal_stub_set_estop(bool active)
{
    s_stub_estop = active;
}

void hal_stub_set_hw_break(bool active)
{
    s_stub_hw_break = active;
}

int32_t hal_stub_get_last_pwm(void)
{
    return s_stub_last_pwm;
}

bool hal_stub_get_brake_engaged(void)
{
    return s_stub_brake_engaged;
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

void hal_stub_rx_inject_byte(uint8_t byte)
{
    ensure_stub_init();
    (void)rb_push(&s_stub_rx_rb, byte);
}

void hal_stub_rx_inject_frame(const uint8_t *data, size_t len)
{
    ensure_stub_init();
    if (data == NULL) {
        return;
    }
    for (size_t i = 0U; i < len; i++) {
        (void)rb_push(&s_stub_rx_rb, data[i]);
    }
}

size_t hal_stub_tx_drain_step(uint8_t *out, size_t max_bytes)
{
    ensure_stub_init();
    size_t drained = 0U;
    uint8_t b = 0U;
    while ((drained < max_bytes) && rb_pop(&s_stub_tx_rb, &b)) {
        if (out != NULL) {
            out[drained] = b;
        }
        drained++;
    }
    if (rb_available(&s_stub_tx_rb) == 0U) {
        /* Simulates USART1 TC ISR deasserting DE/RE only after last stop bit. */
        s_stub_tx_busy = false;
        s_stub_rs485_tx = false;
    }
    return drained;
}

void hal_stub_flash_reset_all(void)
{
    s_stub_flash_init = false;
    s_stub_flash_fail_limit = -1;
    s_stub_flash_written_since_arm = 0;
    s_stub_flash_bank_count = (uint8_t)HAL_NVM_BANK_COUNT;
    s_stub_flash_prog_align = 1U;
    s_stub_flash_fail_erase_bank = -1;
    ensure_stub_init();
}

void hal_stub_flash_fail_after_bytes(int32_t byte_limit)
{
    s_stub_flash_fail_limit = byte_limit;
    s_stub_flash_written_since_arm = 0;
}

void hal_stub_flash_set_bank_count(uint8_t count)
{
    s_stub_flash_bank_count = (count > (uint8_t)HAL_NVM_MAX_BANKS)
                                  ? (uint8_t)HAL_NVM_MAX_BANKS
                                  : count;
}

void hal_stub_flash_set_prog_align(size_t align)
{
    s_stub_flash_prog_align = (align == 0U) ? 1U : align;
}

void hal_stub_flash_fail_erase_on_bank(int32_t bank)
{
    s_stub_flash_fail_erase_bank = bank;
}

uint32_t hal_stub_flash_get_erase_count(uint8_t bank)
{
    if (bank >= (uint8_t)HAL_NVM_MAX_BANKS) {
        return 0U;
    }
    return s_stub_flash_erase_counts[bank];
}

uint32_t hal_stub_get_baudrate(void)
{
    return s_stub_baudrate;
}

uint32_t hal_stub_get_iwdg_kicks(void)
{
    return s_stub_iwdg_kicks;
}

#endif /* STM32F4 */
