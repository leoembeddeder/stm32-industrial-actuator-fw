#include <stdint.h>

extern uint32_t _estack;
extern uint32_t _sidata;
extern uint32_t _sdata;
extern uint32_t _edata;
extern uint32_t _sbss;
extern uint32_t _ebss;

extern int main(void);

void Reset_Handler(void);
void Default_Handler(void);
void Fault_Safe_Handler(void);

#define WEAK_DEFAULT __attribute__((weak, alias("Default_Handler")))
#define WEAK_FAULT   __attribute__((weak, alias("Fault_Safe_Handler")))

void NMI_Handler(void)                  WEAK_FAULT;
void HardFault_Handler(void)            WEAK_FAULT;
void MemManage_Handler(void)            WEAK_FAULT;
void BusFault_Handler(void)             WEAK_FAULT;
void UsageFault_Handler(void)           WEAK_FAULT;
void SVC_Handler(void)                  WEAK_DEFAULT;
void DebugMon_Handler(void)             WEAK_DEFAULT;
void PendSV_Handler(void)               WEAK_DEFAULT;
void SysTick_Handler(void)              WEAK_DEFAULT;

void TIM1_BRK_TIM9_IRQHandler(void)     WEAK_FAULT;
void TIM3_IRQHandler(void)              WEAK_DEFAULT;
void USART1_IRQHandler(void)            WEAK_DEFAULT;

void Fault_Safe_Handler(void)
{
    /* Hardware fail-safe trap: disable TIM1 MOE, zero PWM CCR1/CCR2, engage PB13 brake. */
    *(volatile uint32_t *)0x40010044U &= ~(1U << 15);
    *(volatile uint32_t *)0x40010034U = 0U;
    *(volatile uint32_t *)0x40010038U = 0U;
    *(volatile uint32_t *)0x40020418U = (1U << (13U + 16U));
    while (1) {
        __asm volatile("nop");
    }
}

void Default_Handler(void)
{
    Fault_Safe_Handler();
}

void Reset_Handler(void)
{
    /* Enable Cortex-M4F CP10/CP11 full access before any VFP instructions execute. */
    *(volatile uint32_t *)0xE000ED88U |= (0xFU << 20);
    __asm volatile("dsb\n isb\n");

    uint32_t *src = &_sidata;
    uint32_t *dst = &_sdata;
    while (dst < &_edata) {
        *dst++ = *src++;
    }

    dst = &_sbss;
    while (dst < &_ebss) {
        *dst++ = 0U;
    }

    (void)main();

    Fault_Safe_Handler();
}

/* Zero-heap enforcement: trap any accidental newlib _sbrk call at link/runtime. */
void *_sbrk(int incr);
void *_sbrk(int incr)
{
    (void)incr;
    Fault_Safe_Handler();
    return (void *)-1;
}

__attribute__((section(".isr_vector"), used))
const uint32_t g_pfnVectors[98] = {
    [0]  = (uint32_t)(uintptr_t)&_estack,
    [1]  = (uint32_t)(uintptr_t)Reset_Handler,
    [2]  = (uint32_t)(uintptr_t)NMI_Handler,
    [3]  = (uint32_t)(uintptr_t)HardFault_Handler,
    [4]  = (uint32_t)(uintptr_t)MemManage_Handler,
    [5]  = (uint32_t)(uintptr_t)BusFault_Handler,
    [6]  = (uint32_t)(uintptr_t)UsageFault_Handler,
    [11] = (uint32_t)(uintptr_t)SVC_Handler,
    [12] = (uint32_t)(uintptr_t)DebugMon_Handler,
    [14] = (uint32_t)(uintptr_t)PendSV_Handler,
    [15] = (uint32_t)(uintptr_t)SysTick_Handler,
    /* External Interrupts (STM32F407 RM0090 Table 61) */
    [16 + 24] = (uint32_t)(uintptr_t)TIM1_BRK_TIM9_IRQHandler,
    [16 + 29] = (uint32_t)(uintptr_t)TIM3_IRQHandler,
    [16 + 37] = (uint32_t)(uintptr_t)USART1_IRQHandler
};
