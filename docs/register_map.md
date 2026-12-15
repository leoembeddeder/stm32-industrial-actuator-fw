# Modbus RTU Register Map

Slave address default: `1` (configurable `1..247`).  
Serial framing: `8N1`, default `19200 bps` (T1.5 = `859 us`, T3.5 = `2005 us`; fixed `750 us / 1750 us` above `19200 bps`).  
Supported function codes: `0x03` (Read Holding), `0x04` (Read Input), `0x06` (Write Single), `0x10` (Write Multiple, atomic two-pass validation), plus broadcast (`addr = 0`, write-only, no bus reply).

## Holding Registers (`FC03` / `FC06` / `FC16`)

Configuration registers (`Addr >= 2`) return Modbus Exception `0x06` (`SLAVE_DEVICE_BUSY`) if written while `FSM_STATE` is `STATE_MOVING` or `STATE_CALIBRATING`.

| Addr | Symbol | Range / Units | Description |
|---:|---|---|---|
| `0` | `HR_CTRL_WORD` | bitmask (`0x0000..0x003F`) | `b0`: `MOVE_ENABLE`, `b1`: `CALIBRATE_REQ` (edge), `b2`: `FAULT_RESET` (edge), `b3`: `SAFE_STOP`, `b4`: `NVM_SAVE` (edge), `b5`: `BLACKBOX_CLR` (edge) |
| `1` | `HR_TARGET_PERMILLE` | `0..1000` (0.1%) | Desired valve stem position |
| `2` | `HR_PID_KP_MILLI` | `0..60000` (`Kp * 1000`) | Proportional gain |
| `3` | `HR_PID_KI_MILLI` | `0..60000` (`Ki * 1000`) | Integral gain |
| `4` | `HR_PID_KD_MILLI` | `0..60000` (`Kd * 1000`) | Derivative gain |
| `5` | `HR_PID_DEADBAND` | `0..100` (permille) | Zero-drive inner error deadband |
| `6` | `HR_PID_MIN_DRIVE` | `0..600` (permille) | Stiction breakaway feed-forward floor |
| `7` | `HR_PID_MAX_SLEW` | `0..1000` (permille/10ms) | Output PWM slew-rate limit (`0` = unlimited) |
| `8` | `HR_ARRIVAL_TOL` | `1..100` (permille) | Entry tolerance for `MOVING -> HOLDING` |
| `9` | `HR_REENGAGE_TOL` | `1..200` (permille, `>= arrival`) | Exit hysteresis for `HOLDING -> MOVING` |
| `10` | `HR_SLAVE_ADDR` | `1..247` | Modbus slave node ID |
| `11` | `HR_BAUD_CODE` | `0..4` | `0=9600`, `1=19200`, `2=38400`, `3=57600`, `4=115200` |
| `12` | `HR_COMM_TIMEOUT_MS` | `0..60000` ms | Modbus bus watchdog (`0` = disabled) |
| `13` | `HR_TRAVEL_TO_MS` | `100..60000` ms | Mechanical progress stall watchdog window |
| `14` | `HR_RATED_CURR_MA` | `100..10000` mA | Continuous thermal I2t current baseline |
| `15` | `HR_HARD_CURR_MA` | `200..20000` mA (`>= rated`) | Instantaneous single-tick short-circuit trip |

## Input Registers (`FC04`, Read-Only Atomic Snapshot)

32-bit counters/bitmasks are published inside a `PRIMASK` critical section and read atomically across `FC04` requests so split words cannot tear.

| Addr | Symbol | Units / Format | Description |
|---:|---|---|---|
| `0` | `IR_FW_VERSION` | `0xMMmm` | Firmware version (`0x0200` = v2.0.0) |
| `1` | `IR_FSM_STATE` | enum `0..6` | `0=INIT`, `1=IDLE`, `2=MOVING`, `3=HOLDING`, `4=CAL`, `5=FAULT`, `6=SAFE_STOP` |
| `2` | `IR_CAL_PHASE` | enum `0..4` | `0=IDLE`, `1=SEEK_MIN`, `2=SETTLE_MIN`, `3=SEEK_MAX`, `4=SETTLE_MAX` |
| `3` | `IR_POS_PERMILLE` | `0..1000` (0.1%) | Scaled calibrated valve stem position |
| `4` | `IR_ACTIVE_TARGET` | `0..1000` (0.1%) | Clamped target active in FSM |
| `5` | `IR_MOTOR_DRIVE_S16` | `int16` `-1000..1000` | Signed PWM command applied to `TIM1` |
| `6` | `IR_FEEDBACK_MV` | mV (`0..3300`) | Raw `ADC1_IN0` position voltage |
| `7` | `IR_CURRENT_MA` | mA | Scaled `ADC1_IN1` armature current (`3 mA/mV`) |
| `8` | `IR_I2T_LOAD` | `0..1000` (0.1%) | Thermal I2t accumulator utilization |
| `9..10` | `IR_ACTIVE_FAULTS` | `uint32` (LO, HI) | Active fault bitmask (`b0=OC, b1=SNR, b2=COMM, b3=STALL, b4=ESTOP, b5=CAL, b6=BKIN`) |
| `11..12` | `IR_LATCH_FAULTS` | `uint32` (LO, HI) | Latched faults awaiting `FAULT_RESET` |
| `13` | `IR_STATUS_FLAGS` | bitmask | `b0=BRAKE`, `b1=CALIBRATED`, `b2=CAL_INVERTED`, `b3=NVM_VALID` |
| `14..15` | `IR_CYCLE_COUNT` | `uint32` (LO, HI) | Total actuation cycles |
| `16..17` | `IR_UPTIME_S` | `uint32` (LO, HI) | Monotonic uptime in seconds |
| `18` | `IR_LOOP_WCET_US` | us | Worst-case 10 ms tick duration via `DWT->CYCCNT` |
| `19` | `IR_MB_FRAMES_OK` | `uint16` | Valid Modbus frames processed |
| `20` | `IR_MB_CRC_ERRORS` | `uint16` | Frames dropped on CRC-16 mismatch |
| `21` | `IR_MB_FRAMING_ERRS` | `uint16` | UART `ORE/FE/NE/PE` + RTU `T1.5` + overflow errors |
| `22` | `IR_NVM_SEQ_LO` | `uint16` | Active NVM sequence number (low 16 bits) |
| `23` | `IR_BLACKBOX_COUNT` | `0..8` | Stored entries in persistent Fault Blackbox |
