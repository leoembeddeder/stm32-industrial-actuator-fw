# ADR-0001: Deterministic 100 Hz Superloop & Protection Coordination

## Context

The actuator runs a single closed-loop position PID (10 ms period), an RS-485 half-duplex Modbus RTU slave, ADC sampling, and fault supervision on an STM32F407VG (Cortex-M4F @ 84 MHz).

## Decision

1. **Bare-metal superloop + hardware ISRs instead of an RTOS**:
   - `USART1_IRQHandler` handles `RXNE` -> lock-free `ring_buffer_t`, `TXE` -> `tx_rb`, and `TC` -> `PB12` DE/RE deassertion with sub-microsecond ISR latency.
   - `TIM1_BRK_TIM9_IRQHandler` (plus hardware `TIM1->BDTR` `BKE`) disables PWM outputs in hardware independent of CPU state.
   - `main()` executes `actuator_app_poll_comm()` continuously and `actuator_app_step_10ms()` on a wrap-safe 10 ms SysTick cadence, kicking `IWDG` only after a completed control step.
   - Eliminates context-switch overhead, per-task stack multiplication, and heap/pool configuration while keeping worst-case stack frames statically bounded via `-fstack-usage`.

2. **Three-tier current & stall protection**:
   - **Short-circuit (`hard_current_ma = 6500 mA`)**: above worst-case 24 V / 4.6 ohm locked-rotor stall (`5217 mA`); trips in 1 tick (10 ms) with zero blanking.
   - **Thermal `I²t` (`rated_current_ma = 1500 mA`, `i2t_trip = 2500 A²·ms`, `inrush_blank = 120 ms`)**: allows normal startup/reversal armature inrush (~2.7 A for < 100 ms) while tripping locked-rotor overloads before motor/FET thermal damage.
   - **Progress-based `FAULT_TRAVEL_TIMEOUT`**: tracks displacement from an anchor position rather than elapsed state time, preventing a jittering setpoint from resetting the stall timer.

## Trade-offs

- Any blocking peripheral wait inside the main loop would delay `actuator_app_poll_comm()`; therefore UART TX uses `TXE`/`TC` interrupts and NVM Flash saves are explicitly gated to `STATE_IDLE` / `STATE_HOLDING` / `STATE_FAULT` (since STM32F4 single-bank Flash stalls instruction fetch during sector erase).
