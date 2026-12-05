# Custom Speeduino branch — consolidated change history

Source lineage: user's v30.7 AC Idle Handover; v30.8 pre-test combines manual pump command plus new startup and AE modes.

The summaries below describe archived history files rather than verifying each feature on hardware. The full original notes are retained under `docs/history-archive/`.

## Main changes over the original Speeduino master

- Flex fuel: ethanol blend of WUE, cranking, injector prime, ASE, ASE duration, TPS/MAP AE, cold-AE, plus configurable flex table blend start and flex sensor plausibility/hold.
- Fuel modeling: differential fuel-pressure flow/deadtime options, with sensors, reference flow and correction settings.
- Idle and AC: rotational idle, overheat protection, rolling cut, dashpot, AC catch and PID handover, VSS entry, stall saver, idle valve options.
- Trigger/ignition: crank/cam decoder filtering and fixes, VVT fuel timing, transient timing retard and startup/firmware build fixes.
- v30.8 pre-test: manual TunerStudio fuel-pump reprime; percentage-of-VE100-rest injector prime with optional crank sync trigger; extended 1020% E100 cold-AE multiplier range.

## Archived historical notes

### CUSTOM_FEATURES_README.md

Custom Speeduino features in this branch

This branch is based on the user's supplied current Speeduino master and adds two groups of features: 2. Rotational idle, including independent overheat rotational-idle protection

Full: [`CUSTOM_FEATURES_README.md`](docs/history-archive/CUSTOM_FEATURES_README.md)

### ROTATIONAL_IDLE_README.md

Rotational idle

This branch contains two separate rotational-idle uses. Normal rotational idle is configured under the Idle/Startup tuning area. It is optional and intended as a user-selected idle behavior.

Full: [`ROTATIONAL_IDLE_README.md`](docs/history-archive/ROTATIONAL_IDLE_README.md)

### V12_COMPILE_FIXES.md

v12 Mega 2560 compile fixes

This revision addresses the first real PlatformIO Mega 2560 compile errors found in v11: 1. `FlexTAETable` incorrectly referenced `configPage2.taeBins`.

Full: [`V12_COMPILE_FIXES.md`](docs/history-archive/V12_COMPILE_FIXES.md)

### V13_COMPILE_FIXES.md

v13 Mega 2560 compile fix

This revision fixes the next PlatformIO Mega 2560 compiler error from v12. The custom rotational-idle code referenced a non-existent

Full: [`V13_COMPILE_FIXES.md`](docs/history-archive/V13_COMPILE_FIXES.md)

### V14_COMPILE_FIXES.md

v14 Mega 2560 compile fix

This revision fixes the next AVR/PlatformIO compile error found in v13. `scheduler_fuel_controller.cpp` passed the volatile `current.ethanolPct` field

Full: [`V14_COMPILE_FIXES.md`](docs/history-archive/V14_COMPILE_FIXES.md)

### V15_COMPILE_FIXES.md

v15 Mega 2560 compile fixes

This revision fixes the next PlatformIO errors found in v14. The custom update/migration code still referenced an old/non-existent

Full: [`V15_COMPILE_FIXES.md`](docs/history-archive/V15_COMPILE_FIXES.md)

### V16_FLEX_INPUT_ISOLATION.md

v16 Flex input isolation revision

On the EverythingFuelInjection Basic ECU, the stock current-master firmware reads the flex sensor correctly on the documented Flex input (pin 2), while the custom

Full: [`V16_FLEX_INPUT_ISOLATION.md`](docs/history-archive/V16_FLEX_INPUT_ISOLATION.md)

### V17_2025017_STYLE_FLEX_INPUT.md

v17 - 202501.7-style AVR Flex sensor input

This revision keeps all custom features from v16, including: automatic Flex startup/transient table blending

Full: [`V17_2025017_STYLE_FLEX_INPUT.md`](docs/history-archive/V17_2025017_STYLE_FLEX_INPUT.md)

### V18_ROT_IDLE_IAC_TRANSIENT_IGN.md

v18 custom changes

Added `Rotational Idle IAC Duty` (0-100%) to normal rotational idle. When normal rotational idle is active and the configured idle type is PWM, the PWM idle valve is forced to this duty. Overheat rotational-idle protecti Added a single fuel-independent `Transient Ignition Retard` feature under the main Acceleration Enrichment window. It follows the selected primary AE mode (TPS or MAP), shares that mode's existing four rate bins, and pro

Full: [`V18_ROT_IDLE_IAC_TRANSIENT_IGN.md`](docs/history-archive/V18_ROT_IDLE_IAC_TRANSIENT_IGN.md)

### V19_TRANSIENT_IGN_TPSDOT_TABLE.md

v19 transient ignition retard

Transient ignition retard moved to the Spark menu. It now has a dedicated 8-point TPSdot (%/s) vs ignition-retard (deg) curve, independent of fuel AE mode and ethanol content.

Full: [`V19_TRANSIENT_IGN_TPSDOT_TABLE.md`](docs/history-archive/V19_TRANSIENT_IGN_TPSDOT_TABLE.md)

### V21_TRANSIENT_RETARD_UI_FIX.md

v21 - transient ignition retard UI fix

Fixes the missing TunerStudio curve by placing it in the [CurveEditor] section. Keeps the existing 8-byte EEPROM storage layout to avoid shifting page-15 offsets.

Full: [`V21_TRANSIENT_RETARD_UI_FIX.md`](docs/history-archive/V21_TRANSIENT_RETARD_UI_FIX.md)

### V22_TRANSIENT_RETARD_COMPILE_FIX.md

v22 - 4-point transient retard compile fix

The v21 compile error occurred because `table2D_u8_u8_4` requires pointers to actual 4-element arrays, while the EEPROM-compatible calibration storage remains

Full: [`V22_TRANSIENT_RETARD_COMPILE_FIX.md`](docs/history-archive/V22_TRANSIENT_RETARD_COMPILE_FIX.md)

### V23_FLEX_TABLE_BLEND.md

v23 - Flex VE / Spark table blending

Reference concept: Speeduino PR #1110 Flex Fuel Table Blending. This revision ports only the secondary VE/spark blending concept into the current v22 codebase.

Full: [`V23_FLEX_TABLE_BLEND.md`](docs/history-archive/V23_FLEX_TABLE_BLEND.md)

### V25.1_4-1_SECONDARY_FILTER_TEST.txt

Speeduino custom v25 - Toyota 2NZ 4-1 secondary-filter test

Speeduino custom v25 - Toyota 2NZ 4-1 secondary-filter test Based on v24.1. Existing Flex table blending and the v24.1 phase-valid

Full: [`V25.1_4-1_SECONDARY_FILTER_TEST.txt`](docs/history-archive/V25.1_4-1_SECONDARY_FILTER_TEST.txt)

### V26_IDLE_DASHPOT_FOLLOWER.txt

Speeduino custom v26 - PWM closed-loop idle dashpot/follower

Speeduino custom v26 - PWM closed-loop idle dashpot/follower Based on v25.1. All previous custom features and the 4-1 secondary-trigger

Full: [`V26_IDLE_DASHPOT_FOLLOWER.txt`](docs/history-archive/V26_IDLE_DASHPOT_FOLLOWER.txt)

### V27_IDLE_DASHPOT_PID_HANDOVER.txt

Speeduino custom v27 - dashpot/PID handover fix

Speeduino custom v27 - dashpot/PID handover fix Based directly on v26, which the user clean-built successfully.

Full: [`V27_IDLE_DASHPOT_PID_HANDOVER.txt`](docs/history-archive/V27_IDLE_DASHPOT_PID_HANDOVER.txt)

### V28_FLEX_CONTENT_PLAUSIBILITY.txt

Speeduino custom v28 - flex content plausibility / high-load hold

Speeduino custom v28 - flex content plausibility / high-load hold Based directly on v27. No new idle-control changes are included in v28.

Full: [`V28_FLEX_CONTENT_PLAUSIBILITY.txt`](docs/history-archive/V28_FLEX_CONTENT_PLAUSIBILITY.txt)

### V29.2_BUILD_FIX.txt

Speeduino custom v29.2 - avr-libstdcpp build fix

Speeduino custom v29.2 - avr-libstdcpp build fix Functional ECU behaviour is unchanged from v29.

Full: [`V29.2_BUILD_FIX.txt`](docs/history-archive/V29.2_BUILD_FIX.txt)

### V29.3_BUILD_FIX.txt

Speeduino custom v29.3 - Windows path quoting fix

Speeduino custom v29.3 - Windows path quoting fix Functional ECU behaviour is unchanged from v29/v29.2.

Full: [`V29.3_BUILD_FIX.txt`](docs/history-archive/V29.3_BUILD_FIX.txt)

### V29.4_BUILD_FIX.txt

Speeduino custom v29.4 - AVR STL guard patch

Functional ECU behaviour is unchanged from v29. the local avr-libstdcpp headers are now being found correctly;

Full: [`V29.4_BUILD_FIX.txt`](docs/history-archive/V29.4_BUILD_FIX.txt)

### V29.5_BUILD_FIX.txt

Speeduino custom v29.5 - modern AVR-GCC build environment

Speeduino custom v29.5 - modern AVR-GCC build environment Functional ECU behaviour is unchanged from v29.

Full: [`V29.5_BUILD_FIX.txt`](docs/history-archive/V29.5_BUILD_FIX.txt)

### V29.6_BRACE_FIX.txt

Speeduino custom v29.6

Functional ECU behaviour is unchanged from v29.5. A closing brace for the oneMSInterval() 1 Hz block was accidentally lost when

Full: [`V29.6_BRACE_FIX.txt`](docs/history-archive/V29.6_BRACE_FIX.txt)

### V29.7_NO_LTO_FIX.txt

Speeduino custom v29.7 - AVR-GCC 12 LTO workaround

Speeduino custom v29.7 - AVR-GCC 12 LTO workaround Functional ECU behaviour is unchanged from v29.6.

Full: [`V29.7_NO_LTO_FIX.txt`](docs/history-archive/V29.7_NO_LTO_FIX.txt)

### V29_IDLE_VSS_STALL_SAVER.txt

Speeduino custom v29 - VSS idle entry + idle stall saver

Speeduino custom v29 - VSS idle entry + idle stall saver Based directly on v28. All v28 flex-content plausibility / high-load hold and

Full: [`V29_IDLE_VSS_STALL_SAVER.txt`](docs/history-archive/V29_IDLE_VSS_STALL_SAVER.txt)

### V30.0_HALTECH_STYLE_ROTATIONAL_IDLE.md

v30.0 Haltech-style rotational idle governor

This test version changes only normal rotational-idle governing behaviour; all v29.7 features and the v29.7 no-LTO build workaround are retained. Haltech documents Rotational Idle as holding a configured Idle Valve Position, progressively cutting more cylinders as RPM approaches End RPM, and cutting all cylinders above End RPM. Activating Engine Demand/TPS is an e

Full: [`V30.0_HALTECH_STYLE_ROTATIONAL_IDLE.md`](docs/history-archive/V30.0_HALTECH_STYLE_ROTATIONAL_IDLE.md)

### V30.4_DIRECT_INJECTOR_FLOW_ENTRY.md

v30.4 direct injector-flow entry update

This revision keeps the injector differential-pressure feature within the same 50 bytes on page 15. Byte 206 bit 1: pressure/voltage dead-time enable

Full: [`V30.4_DIRECT_INJECTOR_FLOW_ENTRY.md`](docs/history-archive/V30.4_DIRECT_INJECTOR_FLOW_ENTRY.md)

### V30.4_INJECTOR_DIFFERENTIAL_PRESSURE.md

Speeduino custom v30.4 - injector differential-pressure compensation

Adds optional injector differential-pressure compensation to the existing v30.3 custom branch. Computes injector differential pressure from fuel rail gauge pressure + barometric pressure - MAP.

Full: [`V30.4_INJECTOR_DIFFERENTIAL_PRESSURE.md`](docs/history-archive/V30.4_INJECTOR_DIFFERENTIAL_PRESSURE.md)

### V30.4_RATED_INJECTOR_FLOW_OPTION.md

v30.4 rated injector flow option

This update adds an injector-flow-at-reference-pressure setting without increasing page 15 size. Storage: page 15 byte 206 bits 2-7 (previously unused), 25 cc/min per step.

Full: [`V30.4_RATED_INJECTOR_FLOW_OPTION.md`](docs/history-archive/V30.4_RATED_INJECTOR_FLOW_OPTION.md)

### V30.4_VVT_FUEL_TIMING_FIX.md

v30.4 VVT fuel timing fix

The existing **Adjust fuel timing** setting (`vvtCLAlterFuelTiming`) is now functional for closed-loop VVT1. Speeduino adjusts the injector **end-of-injection** angle using the measured cam advance:

Full: [`V30.4_VVT_FUEL_TIMING_FIX.md`](docs/history-archive/V30.4_VVT_FUEL_TIMING_FIX.md)

### V30.5_HALTECH_STYLE_DASHPOT_AC_CATCH.md

v30.5 Haltech-style dashpot / A/C catch

This revision changes the closed-loop PWM idle dashpot without adding EEPROM bytes. **Hold full dashpot until catch RPM** (page 15 byte 181 bit 1): when enabled, dashpot time decay does not start at throttle closure. Full dashpot is retained while RPM is above `Idle Target + Full Dashpot Above Target`. 

Full: [`V30.5_HALTECH_STYLE_DASHPOT_AC_CATCH.md`](docs/history-archive/V30.5_HALTECH_STYLE_DASHPOT_AC_CATCH.md)

### V30.6_SMOOTH_STALL_SAVER_HANDOVER.md

v30.6 smooth stall-saver handover

This revision targets repeated A/C-loaded idle hunting after stall saver catches a falling engine. Existing stall-saver rescue calculation is unchanged while RPM is below the configured rescue threshold.

Full: [`V30.6_SMOOTH_STALL_SAVER_HANDOVER.md`](docs/history-archive/V30.6_SMOOTH_STALL_SAVER_HANDOVER.md)

## v30.8 pre-test: configuration and key warnings

- All new mode bits reuse previously reserved bits in page 15 byte 80: AE extended bit 2, on-sync prime bit 3, percentage prime bit 4. They do not relocate existing EEPROM fields.
- Extended E100 cold-AE uses four-byte data at page 15 offsets 154–157, reinterpreted as 4%/count only when enabled. 800% is stored as 200. Legacy 100% raw value displays as 400% if the extended mode is enabled without recalibration. Always edit and burn the intended new curve before attempting to run.
- Prime percentage uses existing petrol page 2 offsets 83–86 and E100 page 15 offsets 124–127 at 4%/count, with flex blending. 800% is stored as 200; it is **not** an ms table. Do not enable percentage mode without converting every point on both curves.
- Prime 100% reference calculation in this *vehicle-specific pre-test* is `configPage2.reqFuel * 200 microseconds` at 100% VE and rest; this explicitly compensates for the user's deliberately half-sized ReqFuel configuration and multiplies once by flex fuel correction. This is an approximation based on Speeduino's fuel model, **not** a claim of exact Haltech internal air-mass algorithm or automatic pressure/temperature correction. Any change to ReqFuel requires review.
- On-crank prime is scheduled on first FULL sync, with normal scheduling held off until the one-shot pulse completes plus 5ms. There has been **no on-hardware timer scheduling test**. This is potentially hazardous without a bench test; never use on an engine before injector-output traces have been checked.
- The manual pump button reuses the existing time-limited pump controller and is allowed only at zero RPM. It never fires the injector prime.
- Do **not** copy example 800% values from a different engine into this vehicle without verifying injector pulse widths and fuel wetting. E85 below 15°C is a challenging starting condition, but richer is not always safer or better.

## Validation state

**Source-level pre-test only.** No PlatformIO/Arduino-CLI toolchain or matching Mega 2560 hardware was available in this runtime; not compiled, not flashed, not hardware verified. The new modes default to legacy OFF (dependent on unused bits actually being zero in the tune).

Recommended validation: backup current tune and firmware; build firmware with PlatformIO environment for the exact board; verify INI signature; confirm page sizes, factory-default bit settings, 0%/100% and 800% table scaling, flex interpolation and saturation; probe injector outputs on bench for one shot only without overlap; verify cold-crank RPM/full sync gating and flood-clear; verify pump prime command timeout and cancellation; only then test on engine with pressure/AFR logging.

## v31.0 Echo Optimised PRETEST
See V31_0_ECHO_PRETEST_README.md for charge bias, fuel film, memory/INI changes, migration and test limitations.

## v31.1 Echo-specific PRETEST
Removed staged injection, WMI and VVT2 runtime paths, table allocations and UI editors. Retains active tune addresses and page lengths with retired offsets zero-filled. Single-channel VVT PWM. See V31_1_ECHO_PRETEST_README.md for memory estimates, compatibility and validation limits.

## v31.2 PRETEST

- Optional bounded MAP prediction for fuel only, offline calibration script, appended live channels, separate CRC-protected EEPROM storage. Off by default. No onboard learning. See V31_2_MAP_PREDICTION_PRETEST.md.

## v31.3 PRETEST

- Correct ascending raw TPS row indexing; paired measured/candidate/effective MAP diagnostics, reason codes and stale-snapshot guard. Preserves v31.2 EEPROM format and all existing tune data. See V31_3_MAP_PREDICTION_FIX_PRETEST.md.
