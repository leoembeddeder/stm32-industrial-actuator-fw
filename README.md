# stm32-industrial-actuator-fw

[![CI](https://github.com/Hark0616/stm32-industrial-actuator-fw/actions/workflows/ci.yml/badge.svg)](https://github.com/Hark0616/stm32-industrial-actuator-fw/actions/workflows/ci.yml)

Bare-metal C11 firmware for a 24 V DC modulating valve actuator targeting **STM32F407VGT6** (ARM Cortex-M4F @ 84 MHz), paired with a lumped-parameter electromechanical plant simulator for closed-loop Software-in-the-Loop (SIL) verification.

---

## Hardware Target & Pinout (STM32F407VG)

| Signal | MCU Pin | Peripheral / Mode | Electrical Notes |
|---|---|---|---|
| `POS_FB` | `PA0` | `ADC1_IN0` (Analog) | 0–3.3 V potentiometer / shunt (`150..3150 mV` valid window) |
| `CURR_SENSE` | `PA1` | `ADC1_IN1` (Analog) | `333.3 mV/A` (`3 mA/mV`, `0..9900 mA` range) |
| `RS485_TX` | `PA9` | `USART1_TX` (`AF7`) | Non-blocking `TXE`/`TC` ISR driven from `tx_rb` |
| `RS485_RX` | `PA10` | `USART1_RX` (`AF7`, PU) | `RXNE` ISR pushes into lock-free SPSC `rx_rb` |
| `RS485_DE_RE` | `PB12` | `GPIO_Out` | Asserted on TX start; cleared in `USART1` `TC` ISR |
| `BRAKE_REL` | `PB13` | `GPIO_Out` | Active-high release; `0` engages fail-safe spring brake |
| `ESTOP_IN` | `PC13` | `GPIO_In` (PU) | Active-low hardware E-Stop sampled every 10 ms |
| `PWM_FWD` | `PE9` | `TIM1_CH1` (`AF1`) | 21 kHz center-aligned PWM (`ARR = 1000`) |
| `PWM_REV` | `PE11` | `TIM1_CH2` (`AF1`) | 21 kHz center-aligned PWM (`ARR = 1000`) |
| `HW_BKIN` | `PE15` | `TIM1_BKIN` (`AF1`, PU) | Active-low hardware break input (`MOE` cut + IRQ) |

Flash layout ([stm32f407vg.ld](target/stm32f407vg/stm32f407vg.ld)):
- `0x08000000 .. 0x080BFFFF` (768 KB, Sectors 0–9): Firmware `.isr_vector`, `.text`, `.rodata`, `.data`
- `0x080C0000 .. 0x080DFFFF` (128 KB, Sector 10): `NVM_BANK0`
- `0x080E0000 .. 0x080FFFFF` (128 KB, Sector 11): `NVM_BANK1`

---

## Architecture & Control/Safety Design

- **100 Hz Deterministic Control (`src/actuator_fsm.c`, `src/pid_controller.c`)**:
  - Derivative-on-measurement with first-order LPF (`d_filter_alpha`), stiction breakaway floor (`min_effective_drive`), output slew-rate limiter (`max_slew_per_step`), and conditional-integration anti-windup across both output saturation and slew clamping.
  - Separate `arrival_tolerance` (with `settle_confirm_ms` dwell) and `reengage_tolerance` hysteresis to eliminate hunting and brake chattering.
  - Three-tier electrical/mechanical protection: instant `hard_current_ma` (`6500 mA`) short-circuit trip, `inrush_blank_ms` (`120 ms`) + thermal `I²t` (`2500 A²·ms` over `1500 mA` rated), and a displacement-anchored `FAULT_TRAVEL_TIMEOUT` stall watchdog immune to setpoint jitter.
  - End-stop auto-calibration (`CAL_SEEK_MIN -> SETTLE_MIN -> SEEK_MAX -> SETTLE_MAX`) detects mechanical stops via elevated current + stationary ADC voltage and supports inverted potentiometer wiring.

- **Non-Blocking RS-485 Modbus RTU (`src/modbus_rtu.c`, `src/actuator_modbus_map.c`)**:
  - `T1.5` inter-character error rejection and `T3.5` frame assembly consuming `ring_buffer_t`.
  - `FC03`, `FC04`, `FC06`, `FC16` (two-pass atomic validation), broadcast address `0`, and state-gated configuration writes (`0x06 SLAVE_DEVICE_BUSY` during motion/calibration).
  - See [docs/register_map.md](docs/register_map.md) for the complete register table.

- **N-Bank Wear-Leveled NVM & Fault Blackbox (`src/nvm_store.c`)**:
  - Configurable `N >= 2` round-robin Flash storage (`N = 2` on STM32F407VG Sectors 10–11; `N = 3..32` supported in HAL/host tests) with monotonic sequence counter, IEEE 802.3 CRC-32, 16-byte ECC-aligned tail `commit_marker` (`0xCAFEBABE`), `O(1)` stack scanning, and an 8-entry circular Fault Blackbox persisted across reboots.

- **Architecture Decision Records**:
  - [ADR-0001: Deterministic 100 Hz Superloop & Protection Coordination](docs/adr/0001-superloop-and-protection.md)
  - [ADR-0002: Multi-Bank Wear-Leveled NVM with Commit Marker](docs/adr/0002-dual-bank-nvm.md)

---

## Resource & Verification Metrics

Measured with `arm-none-eabi-gcc 13.3.1` (`-mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard -O2`):

```text
   text    data     bss     dec     hex filename
  14152       0    6648   20800    5140 build/arm/actuator_fw.elf
```

- Heap allocation: `0 B` (`_Min_Heap_Size = 0`, `malloc`/`free`/`calloc` poisoned at link time, `_sbrk` trapped).
- Largest static stack frames (`-fstack-usage`): `nvm_load` (`368 B`), `nvm_save` (`360 B`), `modbus_rtu_handle_and_reply` (`288 B`), `actuator_app_init` (`136 B`), `actuator_app_step_10ms` (`112 B`) against a `4096 B` minimum stack reservation.

Closed-loop SIL physics results (`sim/valve_plant.c`, `R_arm = 4.6 ohm`, `V_bus = 24 V`, `14 permille` gearbox backlash, 12-bit ADC quantization + noise):

| Scenario | Measured KPIs |
|---|---|
| `step_response` (`100 -> 800‰`) | Settling `2400 ms`, overshoot `0‰`, steady-state error `4‰`, peak inrush `2744 mA`, max I²t `55‰` |
| `backlash_reversal` (`750 -> 350‰`) | Reversal dead-time lag `120 ms`, settling `1730 ms`, overshoot `0‰`, steady-state error `5‰` |
| `autocal_inverted` (`2880..420 mV`) | Discovered `2877..419 mV`, inverted flag `true`, post-cal closed-loop error `4‰` |
| `safety_faults` | Jittered mechanical jam tripped at `2500 ms`; wire break & `TIM1_BKIN` tripped immediately |

---

## Build & Test

```bash
# 1. Host unit & invariant tests under ASan + UBSan
make sanitize

# 2. GCC static analyzer (-fanalyzer)
make analyze

# 3. Physics SIL closed-loop scenarios + SQLite baseline/regression gate
make sil

# 4. Link STM32F407VG ELF/BIN/HEX and print Flash/RAM + stack frame report
make stack-report
```

---

## Known Limitations & Errata

- **Bench Hardware Verification**: Firmware compiles, links, and passes host SIL + static analysis; peripheral registers (`RCC`, `TIM1`, `USART1`, `ADC1`, `FLASH`) have not yet been stepped on physical STM32F407 silicon with an oscilloscope/logic analyzer.
- **No IAP Bootloader**: Firmware updates require SWD (`ST-Link`); Modbus file-transfer / dual-image bootloader is out of scope.
- **Flash Wear-Leveling**: NVM writes one `nvm_record_t` at offset `0` of each 128 KB sector per save rather than appending log entries across the sector.
- **Plant Model Scope**: `valve_plant.c` models lumped DC armature dynamics, gearbox backlash, Coulomb/viscous friction, and seat load; hydraulic fluid hammer / differential pressure transients are not modeled.
