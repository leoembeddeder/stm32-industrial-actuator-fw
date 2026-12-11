# STM32 Industrial Valve Actuator Firmware

[![CI](https://github.com/Hark0616/stm32-industrial-actuator-fw/actions/workflows/ci.yml/badge.svg)](https://github.com/Hark0616/stm32-industrial-actuator-fw/actions/workflows/ci.yml)

Deterministic, zero-heap **C11** bare-metal/HAL firmware architecture for an **STM32F4 (ARM Cortex-M4)** industrial modulating valve actuator with closed-loop PID positioning, safety-prioritized finite-state machine, lock-free ISR UART ring buffering, and RS-485 Modbus RTU telemetry/control.

---

## Architecture Overview

The codebase enforces strict separation between hardware-independent control/protocol logic and STM32F4 peripheral register access, enabling full host unit testing alongside Cortex-M4 cross-compilation under `-std=c11 -Wall -Wextra -Werror`.

```mermaid
flowchart TB
    subgraph APP["Application & Control Layer (Hardware-Independent C11)"]
        FSM["Actuator Safety FSM<br/>(actuator_fsm.c)<br/>10 ms Deterministic Tick"]
        PID["Discrete PID Controller<br/>(pid_controller.c)<br/>Anti-Windup &amp; Deadband"]
        MB["Modbus RTU Slave<br/>(modbus_rtu.c)<br/>FC03 / FC04 / FC06 + CRC-16"]
    end

    subgraph INFRA["Lock-Free Buffering"]
        RB["SPSC Ring Buffer<br/>(ring_buffer.c)<br/>ISR &lt;-&gt; Main Loop"]
    end

    subgraph HAL["Hardware Abstraction Layer (hal_stm32_port.c)"]
        PORT_ARM["STM32F4 Bare-Metal MMIO<br/>USART1, GPIOA DE/RE, TIM1 PWM, ADC1"]
        PORT_HOST["Host Deterministic Stubs<br/>Unit-Test Simulation Hooks"]
    end

    MB <--> RB
    FSM --> PID
    FSM <--> MB
    RB <--> PORT_ARM
    RB <--> PORT_HOST
    FSM --> PORT_ARM
    FSM --> PORT_HOST
```

---

## Safety & Control State Machine

`actuator_fsm_step()` executes on a deterministic **10 ms (100 Hz)** period. Safety faults and emergency-stop conditions take immediate priority over motion states, force `motor_drive = 0`, engage the holding brake, and latch faults until physical fault conditions clear **and** an explicit `fault_reset` pulse is received.

```mermaid
stateDiagram-v2
    [*] --> STATE_INIT

    STATE_INIT --> STATE_IDLE : Settle timer elapsed

    STATE_IDLE --> STATE_MOVING : move_enable && outside tolerance
    STATE_IDLE --> STATE_HOLDING : move_enable && within tolerance
    STATE_IDLE --> STATE_CALIBRATING : calibrate_req

    STATE_CALIBRATING --> STATE_IDLE : Calibration duration complete

    STATE_MOVING --> STATE_HOLDING : Target reached within tolerance
    STATE_MOVING --> STATE_IDLE : !move_enable

    STATE_HOLDING --> STATE_MOVING : Target shifted beyond tolerance
    STATE_HOLDING --> STATE_CALIBRATING : calibrate_req
    STATE_HOLDING --> STATE_IDLE : !move_enable

    STATE_INIT --> STATE_FAULT : Overcurrent / Sensor / Comm timeout
    STATE_IDLE --> STATE_FAULT : Overcurrent / Sensor / Comm timeout
    STATE_MOVING --> STATE_FAULT : Fault or Travel timeout
    STATE_HOLDING --> STATE_FAULT : Overcurrent / Sensor / Comm timeout
    STATE_CALIBRATING --> STATE_FAULT : Overcurrent / Sensor / Comm timeout

    STATE_FAULT --> STATE_IDLE : active_faults == 0 && fault_reset

    STATE_INIT --> STATE_SAFE_STOP : FAULT_ESTOP or safe_stop_req
    STATE_IDLE --> STATE_SAFE_STOP : FAULT_ESTOP or safe_stop_req
    STATE_MOVING --> STATE_SAFE_STOP : FAULT_ESTOP or safe_stop_req
    STATE_HOLDING --> STATE_SAFE_STOP : FAULT_ESTOP or safe_stop_req
    STATE_CALIBRATING --> STATE_SAFE_STOP : FAULT_ESTOP or safe_stop_req
    STATE_FAULT --> STATE_SAFE_STOP : FAULT_ESTOP or safe_stop_req

    STATE_SAFE_STOP --> STATE_IDLE : E-Stop cleared && active_faults == 0 && fault_reset
```

---

## Design Rationale

1. **Zero Dynamic Allocation & Deterministic Fixed-Tick Control**
   - `malloc`, `calloc`, and `free` are strictly omitted across all modules; every control context (`actuator_fsm_t`, `pid_controller_t`, `ring_buffer_t`, `modbus_rtu_ctx_t`) is statically sized.
   - The discrete PID (`pid_compute`) combines **derivative-on-measurement** (eliminating setpoint step kick), a configurable **first-order derivative low-pass filter**, **position deadband** (preventing valve stem hunting), and **clamping + conditional-integration anti-windup** bounded to `[-1000, 1000]`.

2. **Lock-Free SPSC ISR Ring Buffer**
   - `ring_buffer_t` uses single-writer separation (`head` updated only by producer, `tail` updated only by consumer) with `2 * capacity` index wrapping.
   - Allows full utilization of all `capacity` bytes for any buffer size without disabling global interrupts or performing division/modulo operations on the hot path.

3. **Non-Blocking RS-485 DE/RE Modbus RTU Stack**
   - Implements IEEE/Modbus standard **CRC-16 (`0xA001`, seed `0xFFFF`)**, frame length/address validation, and function codes **FC03** (Read Holding Registers), **FC04** (Read Input Registers), and **FC06** (Write Single Register with optional per-register range validator).
   - Emits compliant exception frames (`0x01` Illegal Function, `0x02` Illegal Data Address, `0x03` Illegal Data Value) and wraps transmission with explicit **RS-485 DE/RE** direction hooks (`TX` enable -> frame transmit -> `RX` restore).

4. **Portable STM32F4 HAL Abstraction**
   - Defining `STM32F4` selects bare-metal memory-mapped I/O for USART1, GPIOA (`PA8` DE/RE), TIM1 complementary PWM channels, and ADC1.
   - Without `STM32F4`, deterministic host simulation stubs compile cleanly with standard C11 toolchains for automated CI testing.

---

## Repository Structure

```text
stm32-industrial-actuator-fw/
├── .github/workflows/ci.yml   # Host C11 test suite + Cortex-M4 cross-compile CI
├── include/
│   ├── actuator_types.h       # Fixed-width types, fault bitmasks, FSM states
│   ├── actuator_fsm.h         # Deterministic safety & motion state machine API
│   ├── pid_controller.h       # Discrete PID controller API
│   ├── ring_buffer.h          # Lock-free SPSC circular byte buffer API
│   ├── modbus_rtu.h           # Modbus RTU slave & CRC-16 API
│   └── hal_stm32_port.h       # STM32F4 HAL & host stub interface
├── src/
│   ├── actuator_fsm.c
│   ├── pid_controller.c
│   ├── ring_buffer.c
│   ├── modbus_rtu.c
│   └── hal_stm32_port.c
├── tests/
│   └── test_runner.c          # Self-contained C11 unit-test suite (30 tests)
├── CMakeLists.txt
├── Makefile
├── LICENSE
└── README.md
```

---

## Build & Verification

### Host Unit Tests (`gcc` / CMake)

```bash
# Via Makefile
make test

# Or directly with GCC
gcc -std=c11 -Wall -Wextra -Werror -Iinclude \
    src/pid_controller.c src/actuator_fsm.c src/ring_buffer.c \
    src/modbus_rtu.c src/hal_stm32_port.c tests/test_runner.c \
    -o test_runner
./test_runner

# Or via CMake + CTest
cmake -B build && cmake --build build && ctest --test-dir build --output-on-failure
```

### ARM Cortex-M4 Cross-Compilation (`arm-none-eabi-gcc`)

```bash
# Via Makefile (builds build/arm/*.o with -mcpu=cortex-m4 -mthumb -DSTM32F4)
make arm

# Direct per-file verification
arm-none-eabi-gcc -mcpu=cortex-m4 -mthumb -std=c11 -Wall -Wextra -Werror -DSTM32F4 -Iinclude -c src/*.c
```
