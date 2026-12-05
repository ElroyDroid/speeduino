# Speeduino custom v30.8 PRETEST source

This is a SOURCE-ONLY **unverified** engineering test branch, not an engine-ready flash image.

Changes combined on v30.7 manual pump-prime source:
1. Manual pump reprime button (Accessories menu) using pump timer.
2. Optional injector prime after full crank synchronisation rather than key-on; one-shot schedule with holdoff for normal fuel scheduling (NEEDS BENCH TEST).
3. Optional E0/E100 coolant prime tables as percentage of 100% VE rest fuel; 4% increments, 0–1020%. These reuse the existing prime bytes and MUST be re-entered before enabling mode.
4. Optional expanded E100 coolant AE multiplier in 4% increments up to 1020%, backwards compatible only while the switch stays OFF.
5. Matching custom TunerStudio INI and archive of historical change notes.

SEE `CUSTOM_CHANGE_HISTORY.md` for technical cautions and the precise non-identical-to-Haltech base fuel assumption. The observed 800% prime/300% cranking in a DIFFERENT E85 engine at <15°C are NOT tune recommendations for this Echo.

No compiler, bench injector test, runtime tests or ECU flashing were performed. DO NOT deploy to a running engine without verification, especially the crank-time prime scheduling modifications. Legacy v30.7 and its tune remain the fallback.

## Editable 4%-resolution priming tables (main and E100 flex)

- Open Startup/Idle > Prime Pulse (% VE100 Rest) for the main petrol table.
- Open Flex Fuel > Flex Prime (% VE100) for the E100 endpoint.
- Both display the existing four coolant-temperature bins and accept direct numeric editing of percentages, exactly like the original priming curves.
- `primePulsePercent` (page 2 offset 83) and `flexPrimePulsePercent` (page 15 offset 124) are **U08 values with TunerStudio multiplier 4.0**. A typed percentage is quantized to the nearest 4%; e.g. 150 -> 152, 798 -> 800. Possible displayed values: 0,4,...,1020.
- Both percentage curves share EEPROM bytes with the legacy millisecond priming curves. **Set prime quantity mode to VE100 percentage, then explicitly re-enter and burn both tables BEFORE using crank-prime mode.** Switching the setting alone reinterprets old milliseconds as percentages and can cause incorrect fueling.
- 100% represents VE100-at-rest fuel calculated from the custom Echo required-fuel convention; it is not a percentage of cranking PW. The source currently assumes the tune uses half-scale Required Fuel, which needs review against the ECU's real injection model.
- These user-interface values do not increase storage size or change page offsets. No compiled ECU test has been performed.
