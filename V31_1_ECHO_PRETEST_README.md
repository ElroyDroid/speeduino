# Speeduino v31.1 Echo-specific — PRETEST SOURCE, NOT FLASH-READY

Derived from the exact supplied v31.0 Echo Optimised ZIP. Four-injector Mega 2560 profile. Intended for the Toyota Echo 2NZ-FE EFI Basic ECU; not a general purpose replacement for other Speeduino builds. Retain the working v30.9/v31.0 HEX, INI, MSQ and an EEPROM backup before attempting this build. No compiled HEX supplied.

## Removed from the active firmware
- Staged injection: 8x8 table, table/automatic split calculations, secondary injector allocation and staging bypass of PW limits. Old enable bits are forced off on read and masked on serial writes. Normal primary injection and existing semi-sequential/full-sync handover remain.
- Water/methanol injection: 8x8 table, PWM control, pump/tank outputs, tank indication and ignition correction. No secondary VVT/WMI pin is initialized by this controller.
- Secondary VVT: 8x8 table, second PID and PWM channel, VVT2-specific tertiary trigger handler. Primary Toyota crank/cam decoding, VVT1 closed-loop logic and injection timing compensation retained. The VVT1 PWM ISR is simplified to one channel, with latched high time and bounded complementary low time. VVT enable/pin/frequency changes require a power cycle. Verify PWM operation on a scope before engine operation.
- Removed obsolete TunerStudio menu entries, dialogs, tables, gauges and log display entries for these functions. Raw constants and zero/reserved output channel fields remain for MSQ/wire compatibility. Not a full general-purpose code removal of every unused setting or decoder.

## Memory / storage
Three 8x8 tables each contain 64 values, 16 axis bytes and a seven-byte AVR lookup cache. Estimated gross SRAM saving 261 bytes from these tables alone, plus the retired PID and control state, less a few bytes of new single-channel state. Exact net SRAM/flash/loop performance requires a compiled AVR map and hardware measurement.

Retired physical EEPROM regions: 1421–1500 (staging), 2387–2466 (WMI), 2469–2548 (VVT2), total 240 bytes. These are no longer read or written by normal page storage. Old bytes remain physically intact and are available for future allocation; NOT overwritten/reused in v31.1. Historical pre-v30.9 migration code is not supported for this build. All active EEPROM addresses and page16 CRC/marker/migration are unchanged from v31.0. No changes to sensor calibrations.

Wire page 7 remains 240 bytes (offsets 160–239 reserved/zero). Wire page 12 remains 192 bytes (offsets 0–159 reserved/zero; dwell at 160–183 unchanged). Page 16 remains 326 bytes; output channel block remains 146 bytes. Both modern and legacy page transmission preserve the reserved holes. Removed map writes ignored, not stored. Existing legacy config field offsets are retained. The retired enable bits in page 10 are masked independently of the other bits sharing those bytes.

## Retained
Flex VE/ignition/lambda blending, warm-up lambda correction, AFR2 direct lookup/full-width storage, optional charge bias and fuel film, legacy AE, rotational idle and stall saver, idle-up/A/C, VSS/launch/flat shift, knock, fuel pressure and injector differential correction, boost control and protection, programmable outputs and diagnostic channels. No LTFT or new adaptive learning. No new pin assignments. No change to existing charge bias or fuel-film tune values. Both features should be disabled for first baseline validation, even if enabled in an imported tune.

## Validation
- Host C++11 tests (with UBSan) of actual echo_profile helper functions: flag masking and bounded complementary PWM period. Inherited standalone fuel film host test re-run.
- Python source consistency checks of retired table/control references, EEPROM ranges, wire lengths, INI signature and CRC fixture. See validation/host_test_results_v31_1.txt.
- Adapted unit-test source for disabled features; old feature-specific tests archived under validation/retired_v31_0_tests. New single-VVT integration test supplied. Complete AVR/Unity suite has NOT been run. TunerStudio parser, EEPROM burn/readback, engine outputs and actual PWM timing have NOT been verified. No claims of successful AVR compilation or actual measured performance.

## First use / regression sequence
1. Keep working firmware/tune/INI backups. Build the `megaatmega2560` PlatformIO environment only; other targets are outside this profile. Save compiler flash/SRAM summary and map. Check for build errors before any flashing. Bench with injectors/coils disconnected; check the fuel pump, idle valve and VVT pin states are correct for your hardware.
2. Create separate TS project using reference/speeduino.ini. Confirm signature `speeduino 202504-echo-v31.1-pretest`. Read migrated tune first; compare all active maps, pin assignments and settings to the backup. Page16 migration is unchanged; verify CRC/readback and repeated key cycles. If migrating directly from v30.9, follow V31_0_ECHO_PRETEST_README.md; do not use this with an unrelated/older tune.
3. Bench VVT1 0/partial/100% duty, changing duty, stop/cranking/disabled state, coolant gating, target/actual angle and closed-loop safety. Verify no unexpected activity on former WMI/VVT2 outputs. Confirm sync, sequential fallback, PW limit and no secondary injector activity. Verify serial read/write page lengths and retired bytes.
4. Confirm engine behaviour versus known-good tune, with charge bias and fuel film off. Then test each separately at low load, compare freeRAM, minFreeRAM, loopsPerSecond, lambda, injector pulse and timing. Do not test high load or future boost until all baseline and protection checks pass. Actual calibration is unchanged for all retained functions except the simplification of VVT PWM scheduling.
5. If rolling back, restore the saved matched firmware, INI and MSQ (and EEPROM snapshot if required). Do not depend on residual EEPROM contents or switch firmware while engine is running.
