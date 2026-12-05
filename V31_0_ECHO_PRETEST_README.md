# Speeduino v31.0 Echo Optimised — DEVELOPMENT SOURCE, NOT FLASH-READY

Based on the supplied v30.9 FlexAFR/WarmTarget source. Target: Mega 2560, four injector channels, Toyota 2NZ-FE naturally aspirated at present. All previous pages 1–15 and input assignments retained. No LTFT, no automatic flash/EEPROM learning, no MAP prediction. New features are disabled by default on migration. This is not an AVR-compiled or vehicle-validated release.

## Changes
- AFR2 directly interpolates from its existing live bytes with the AFR1 axes and a separate lookup cache. No duplicate 256-byte table or per-call 288-byte copy. Cache invalidated on table/axis edits.
- Page 16 extended from 265 to 326 bytes; first 265 live offsets unchanged. Full-width 8-bit AFR2 (0.1 AFR increments; lambda displayed using configured stoich). Retains old v30.9 packed storage as a migration/rollback snapshot. CRC16 and two-byte commit marker for new format. Existing v30.9 flags and values migrated, new features off.
- Charge bias: 6x6 RPM/MAP map, 0% = IAT, 100% = CLT. Estimated temperature = IAT + (CLT-IAT)*bias/100. Uses EXISTING IAT density curve at estimated charge temperature; no second density multiplier. Updates on 50 Hz timer when enabled. All initial cells zero. Verify the IAT density curve is appropriate and temperature sensor inputs plausible before experimenting.
- Fuel film: simple one-state X-tau model of fuel deposition and evaporation, not Haltech proprietary implementation. 50 Hz nominal, elapsed-time update. Works on 4-cylinder, 4-stroke sequential operation, with valid full sync and no staging. Model is applied to effective nominal fuel pulse before pressure correction and injector opening time. Legacy TPS/MAP AE retained, bypassed when model selected and eligible. Bounded output; resets on cranking, sync loss, DFCO, cuts, pulse saturation or invalid operating conditions. The model estimates commanded rather than measured delivered fuel; no per-cylinder model, MAP prediction, transport-delay correction or adaptation. Existing EGO logic retained; disable or tightly limit it for controlled film identification tests so it does not mask the transient response. Do not use wideband readings during cuts/misfire to infer fuel delivery.
- TunerStudio menus grouped into Engine Setup, Fuel, Ignition, Starting, Idle, Flex Fuel, Protection, Vehicle, Diagnostics, Tools and Advanced. Retains less-used settings in Advanced; conventional AE options hidden when fuel film selected. Legacy VE/WUE Analyze definitions omitted because they do not use actual blended/warm target. Copies are in reference/LEGACY_ANALYZE_DEFINITIONS.txt for later correction. No LTFT.
- New log channels estimated charge temperature, bias, sampled minimum free RAM, fuel film correction, pooling and evaporation time. Sampled free RAM is NOT a stack high-water mark.
- No deletion of staged injection, water/methanol or secondary VVT from the compiled code yet: that requires an AVR compile and broader regression test. The storage profile is intentionally restricted to four injector channels.

## Page 16 wire offsets and storage
Offsets 0..264 unchanged; charge bias 265..313; fuel film 314..325. New EEPROM payload split:
- 2998..3198 (201 bytes), unused trim channels 5–8 region on four-channel AVR.
- 3686..3798 (113 bytes), charge and remaining AFR settings.
- 3658..3669 (12 bytes), fuel-film settings.
- 3799..3800 CRC16; 3801..3802 commit marker.
- 3457..3657 original v30.9 packed page is preserved read-only. Calibration CRCs 3674..3685 and calibration tables beginning 3807 unaffected.
A valid CRC and marker select v31 page data. Otherwise load the old packed snapshot and initialize new fields neutral. A power loss during a page burn can therefore revert page16 to the original v30.9 snapshot; always save MSQs. A downgrade and subsequent v31 upgrade can select stale v31 page16 data, so do not alternate versions without backups and explicit calibration recovery. Existing v30.9 data version retained; only intended as an upgrade from the supplied branch. Do not use on an older unrelated tune or eight-channel firmware.

## First build and validation
1. Save current known-good HEX, MSQ, INI, and EEPROM backup if available. Record baseline freeRAM, loopsPerSecond and build memory report. Use a new TunerStudio project. Never apply an INI to a mismatched firmware.
2. Open this root in VS Code/PlatformIO, build megaatmega2560. Capture the full memory summary and build errors. Verify firmware signature, page16=326 and output block=146. Bench test with injector/coil outputs disconnected before vehicle tests. Full AVR compilation and TS parser tests have NOT been performed here.
3. Read migrated ECU settings before writing. Confirm existing VE1/2, ignition1/2, AFR1/2, warm-up target and other settings. Verify page16 against the saved v30.9 tune, then burn/reboot/read back. Test repeated power cycling and interrupted burns on a spare ECU.
4. Keep charge bias and fuel film disabled initially; compare fuel/ignition, EGO, idle, sync, fuel pressure, VVT and loop rates against v30.9. Check sampled minimum RAM and timing under communications and high RPM. Do not enable new functions until baseline matches.
5. Fuel > Charge Temperature Bias: enable with all-zero table first; test small bias at low-load heat-soak conditions, check actual/target lambda and IAT density correction. No blanket bias recommendation is validated on this engine.
6. Fuel > Transient Fuel / Fuel Film: first select Fuel Film with all pooling entries zero (no model correction). Then use low-load controlled tests on a dyno or other safe test environment to identify model parameters. Initial stored example values below are hypotheses, NOT calibrated settings. Keep existing AE data as fallback. Verify warm and cold behavior on both fuels, returning to legacy AE if any abnormal behavior. Do not test under boost or high load until validated.

## Initial fuel-film parameter examples (disabled by default)
Cold reference 20 C / hot reference 80 C; linear interpolation and E0..E100 blend.
E0 cold: 25% pooling, 500ms tau; E0 hot: 10%, 150ms.
E100 cold: 35%, 700ms; E100 hot: 15%, 250ms.
Fuel multiplier bounds: 80–125%. For first experiments consider zero pooling, then small values and conservative bounds. These are not measured values. Changing a fuel-film parameter should be performed stopped or in safe steady conditions; do not edit mid-transient.

## Offline learning, no ECU persistent learning
Record TunerStudio logs to a laptop. Establish correct steady-state VE and target first. For film identification, use repeated controlled throttle steps at known temperatures and ethanol contents, recording time, TPS, MAP, RPM, CLT, IAT, ethanol, lambda/target, EGO correction, PW and film correction/pooling/tau. Align wideband response with the actual transport delay. Reject cuts, misfire, duty clipping, sensor faults and changing ethanol. Fit pooling (initial deviation) and tau (settling duration) offline, review predicted vs actual lambda and manually enter the four endpoint pairs. For future learning use a separate laptop-side fitting script; no automatic parameter fitting tool is included in this source. No ECU memory wear or persistent trim maps.

## Tests actually performed
Portable C++11 host test of the film-state update (steady state, throttle up/down, limits, reset, invalid parameters and extreme steps, UBSan). Source consistency script for EEPROM region boundaries and INI page/output lengths. See validation/host_test_results.txt. This is not a firmware integration test, EEPROM hardware test, TS parsing test, or actual flash/SRAM/loop benchmark. The AVR compiler and hardware were not available. Do NOT flash until compiled and bench-validated.
