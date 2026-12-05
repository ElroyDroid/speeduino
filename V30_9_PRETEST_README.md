# Speeduino v30.9 Flex AFR/Target PRETEST (NOT FLASH-READY)

Based on custom v30.8 PRETEST. All original tune pages 1-15 and their EEPROM offsets retained.

## New TunerStudio Flex Fuel menu items
- Flex AFR Target Settings (enable secondary target; blend start/end inherited from Fuel Table 2)
- Flex AFR Target Table 2 (16x16, uses original AFR RPM and load axes)
- Flex Lambda Target Table 2 (same table, displayed with 2 decimal places)
- Warmup Lambda Target Correction (0/20/40/60/70/75/80 C, % fuel-equivalent; 110% means lambda/1.10)

Page 16 has 265 live bytes, packed to 201 EEPROM bytes (192 bytes of 6-bit absolute AFR + 9 bytes correction/options) after page15 and before sensor calibration CRCs. AFR2 is consequently restricted to 10.0–16.3 AFR at 0.1 resolution. Do NOT enter values outside that range; they cannot be stored. It is intentionally opt-in and its values are copied from existing AFR table on first boot in RAM. The user MUST first confirm the new table and burn it before enabling it. Page16 has a magic guard byte 0xA7; the first TunerStudio burn writes it. The two tables share axes and both use fixed 0.1 AFR storage resolution; only lambda display changes to 0.01.

## Important testing blockers
- No Arduino/AVR compiler or physical Mega2560 test was available in this environment. This source is NOT compiled or verified safe to flash.
- Confirm the TunerStudio INI page16 parsing, table editor references, and EEPROM available range with a compiler and TunerStudio offline before burning.
- Verify that engine control genuinely follows the blended AFR targets including EGO and Include AFR Target functions.
- Existing data-file signatures change; update TunerStudio INI and do not reuse with older firmware.
- Do not change priming, VE1, VE2, fuel pressure, or WOT targets during the first validation.
- Existing sensor heater fault may cause unreliable AFR; fit and validate replacement sensor before testing closed-loop warmup.

## Base and final target
1. Lookup AFR Target 1 using primary AFR axes.
2. Lookup AFR Target 2 (if enabled and flex enabled).
3. Blend 1=>2 according to exactly the Fuel Table 2 E15...E70 thresholds.
4. Apply coolant richer-target fuel equivalent (if enabled) with `AFR *= 100 / correction%`.
5. Use same target for EGO closed-loop and Include AFR Target calculations.

## Safety
Development source only; keep your known-good ECU binary and matching MSQ/INI for rollback.
