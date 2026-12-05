#pragma once
#include <stdint.h>
// One-state X-tau wall wetting model. No EEPROM learning. Input is nominal fuel
// flow in injector-us per 10 ms (not electrical pulse width). Pool release is a
// first-order state; advance with backward Euler to avoid unstable long steps.
struct FuelFilmModel {
  uint32_t releaseQ8=0;
  uint32_t previousRate=0;
  uint8_t previousPool=0;
  bool valid=false;
  void reset() { valid=false; }
  uint16_t step(uint16_t demand, uint8_t pool, uint16_t tauMs, uint16_t dtMs, uint8_t minPct, uint8_t maxPct) {
    if (demand==0 || pool==0 || pool>60 || tauMs<20 || dtMs>200 || minPct>100 || maxPct<100) { reset(); return 100; }
    if (!valid) { releaseQ8=(uint32_t)demand*pool*256U/100U; previousRate=demand; previousPool=pool; valid=true; return 100; }
    const uint32_t targetQ8=previousRate*previousPool*256U/100U;
    // Range bounded by 10,000 us per 10ms, pool <=60%; intermediates < 2^31.
    const int32_t delta=(int32_t)targetQ8-(int32_t)releaseQ8;
    releaseQ8=(uint32_t)((int32_t)releaseQ8 + delta*(int32_t)dtMs/(int32_t)(tauMs+dtMs));
    const uint32_t release=(releaseQ8+8U)/16U;
    const uint32_t demandQ4=(uint32_t)demand*16U;
    const uint32_t denominator=demandQ4*(100U-pool);
    const uint32_t wanted=release>=demandQ4 ? 0U : ((demandQ4-release)*10000UL+denominator/2U)/denominator;
    const uint16_t pct=wanted<minPct ? minPct : (wanted>maxPct ? maxPct : (uint16_t)wanted);
    previousRate=((uint32_t)demand*pct+50U)/100U;
    previousPool=pool;
    return pct;
  }
};
