# ADR-0002: Dual-Bank Ping-Pong NVM with Commit Marker

## Context

Calibration end-stops (`min_mv`, `max_mv`, polarity), PID gains, Modbus node settings, and the 8-entry Fault Blackbox must survive power loss, including brownout or sudden power cut mid-erase or mid-program.

## Decision

Reserve STM32F407 Flash Sectors 10 (`0x080C0000`) and 11 (`0x080E0000`) exclusively for `NVM_BANK0` and `NVM_BANK1` in `target/stm32f407vg/stm32f407vg.ld`.

Each `nvm_save()` writes only to `active_bank ^ 1U`:
1. Erase the inactive bank.
2. Program header (`magic`, `version`, incrementing `seq_num`), payload, and IEEE 802.3 `crc32`.
3. Program `commit_marker` (`0xCAFEBABE`) as the final 32-bit word.
4. Read back and verify `crc32` and full byte equality before advancing `active_bank`.

On `nvm_load()`, both banks are validated. If the newer bank was torn mid-write (incomplete payload, CRC mismatch, or missing `commit_marker`), boot transparently falls back to the intact backup bank (`NVM_LOAD_RECOVERED_ONE_BANK`).

## Trade-offs

- Reserving two 128 KB physical sectors for a 4 KB logical slot trades 256 KB of Flash capacity for simplicity and zero risk of code/NVM sector overlap.
- Because STM32F407 Flash erases/programs stall CPU reads from Flash, `nvm_save()` is restricted to non-motion states (`IDLE`, `HOLDING`, `FAULT`, `SAFE_STOP`).
- Future work: append-only log-structured records inside each 128 KB sector before sector erase to increase Flash endurance by ~30x.
