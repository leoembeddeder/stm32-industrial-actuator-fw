# ADR-0002: Multi-Bank Wear-Leveled NVM with 16-Byte ECC Commit Line

## Context

Calibration end-stops (`min_mv`, `max_mv`, polarity), PID gains, Modbus node settings, and the 8-entry Fault Blackbox must survive power loss, including brownout or sudden power cut mid-erase or mid-program. While `STM32F407VG` only spares two 128 KB Flash sectors (Sectors 10 and 11), small-page STM32 families (such as 4 KB-page `STM32U3`/`L4`/`G4` devices) benefit from `N >= 3` rotation across independent pages and require 64-bit/128-bit ECC write-word alignment.

## Decision

Keep physical sector/page layout strictly behind `hal_stm32_port` and the target linker script (`HAL_NVM_BANK_COUNT = 2` on `STM32F407VG`, reserving Sectors 10 & 11; configurable `N >= 2` via `hal_flash_bank_count()` and `hal_flash_prog_align()`).

Each `nvm_save()` rotates across `(active_bank + 1) % bank_count` without erasing `active_bank` (skipping a failing erase sector when `N >= 3`):
1. Erase the next inactive bank (`FLASH_SR` errors checked; ART D-cache flushed on STM32F4).
2. Program header (`magic`, `version`, incrementing `seq_num`), payload, and IEEE 802.3 `crc32`.
3. Program a dedicated `_Alignas(16)` commit line (`commit_pad[3]` + tail `commit_marker = 0xCAFEBABE` as the final 4 bytes of `nvm_record_t`).
4. Verify full readback in 64-byte chunks before advancing `active_bank`.

On `nvm_load()`, a single scratch `nvm_record_t` on stack scans all `0 .. N-1` banks (`O(1)` stack usage), selects the valid record with highest modular `seq_num`, and flags `NVM_LOAD_RECOVERED_ONE_BANK` if any invalid bank is not cleanly erased.

## Trade-offs

- Scanning `N` banks with one stack-allocated record keeps `nvm_load` at `368 B` static stack regardless of `N`.
- Reserving a dedicated 16-byte commit line prevents `crc32` and `commit_marker` from sharing a 64-bit or 128-bit ECC write word on modern STM32 Flash controllers.
- Because STM32F407 Flash erases/programs stall CPU reads from Flash, `nvm_save()` remains gated to non-motion states (`IDLE`, `HOLDING`, `FAULT`, `SAFE_STOP`).
- Future work: append-only log-structured records inside each sector/page before sector erase to increase endurance without waiting for a full erase on every save.
