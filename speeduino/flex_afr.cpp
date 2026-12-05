#include "flex_afr.h"
#include "globals.h"
#include <algorithm>

flexAfrPageData flexAfrPage;
static table3DGetValueCache flexAfrCache;
static table3DGetValueCache chargeCache;
struct ByteView { const uint8_t *ptr; const uint8_t *data() const { return ptr; } };
uint8_t chargeTemperatureRaw = 40U;
uint8_t chargeBiasLive = 0U;
uint16_t minObservedFreeRam = UINT16_MAX;

void invalidateFlexTargetCache() {
  invalidate_cache(&flexAfrCache);
  invalidate_cache(&chargeCache);
}

void initialiseChargeBias() {
  flexAfrPage.chargeBiasEnabled = 0U;
  flexAfrPage.chargeRpm = {{8,15,25,40,55,70}};
  flexAfrPage.chargeMap = {{10,20,30,40,50,90}};
  std::fill(flexAfrPage.chargeBias, flexAfrPage.chargeBias+36, 0U);
  flexAfrPage.filmEnabled=0U;
  const uint8_t pool[4]={25,10,35,15};
  const uint8_t tau[4]={50,15,70,25};
  std::copy(pool,pool+4,flexAfrPage.filmPool);
  std::copy(tau,tau+4,flexAfrPage.filmTau);
  flexAfrPage.filmMax=125U;
  flexAfrPage.filmMin=80U;
  flexAfrPage.filmReserved=0U;
  invalidateFlexTargetCache();
}

int16_t calculateChargeTemperature(const statuses &current) {
  chargeBiasLive = 0U;
  int16_t iat = (std::max)((int16_t)-40,(std::min)((int16_t)215,(int16_t)current.IAT));
  int16_t clt = (int16_t)current.coolant;
  if (flexAfrPage.magic == FLEX_AFR_MAGIC && flexAfrPage.chargeBiasEnabled == 1U &&
      current.IAT > -40 && current.IAT < 215 && clt > -40 && clt < 215) {
    // Reject unsorted/duplicate bins, including partial live edits.
    bool valid = true;
    for (uint8_t i=1; i<6; ++i) {
      if (flexAfrPage.chargeRpm[i] <= flexAfrPage.chargeRpm[i-1] ||
          flexAfrPage.chargeMap[i] <= flexAfrPage.chargeMap[i-1]) valid = false;
    }
    if (valid) {
      chargeBiasLive = (std::min)((uint8_t)100U, get3DTableValue<100U,2U>(
        &chargeCache, ByteView{flexAfrPage.chargeBias}, flexAfrPage.chargeRpm,
        flexAfrPage.chargeMap, {current.RPM,current.MAP}));
    }
  }
  // Use 32-bit intermediate: extreme temperature difference times 100 fits,
  // but using signed division gives correct behaviour with IAT > CLT too.
  int16_t result = iat + (int16_t)(((int32_t)(clt-iat)*chargeBiasLive)/100L);
  chargeTemperatureRaw = (uint8_t)(result+40);
  return result;
}

void initialiseFlexAfrPage() {
  if (flexAfrPage.magic != FLEX_AFR_MAGIC) {
    // New firmware on an old EEPROM: DON'T enable without explicit user action.
    std::copy(afrTable.values.begin(), afrTable.values.end(), flexAfrPage.afr);
    const uint8_t neutral[7] = {100,100,100,100,100,100,100};
    std::copy(neutral, neutral + 7, flexAfrPage.warmFuelPercent);
    flexAfrPage.flags = 0;
    flexAfrPage.magic = FLEX_AFR_MAGIC;
    initialiseChargeBias();
    // Kept in RAM until user explicitly burns page 16 in TunerStudio.
  }
}

static uint8_t flexContribution(uint8_t ethanol) {
  const uint8_t start = std::min((uint8_t)99U, configPage15.fuel2FlexBlendStart);
  const uint16_t endRaw = std::min((uint16_t)100U, configPage10.fuel2SwitchValue);
  const uint16_t end = std::max((uint16_t)(start + 1U), endRaw);
  if (ethanol <= start) return 0;
  if (ethanol >= end) return 100;
  return (uint8_t)(((uint16_t)(ethanol - start) * 100U + (end - start)/2U)/(end - start));
}

static uint8_t warmCorrection(uint8_t clt) {
  // Fixed bin temperatures in Celsius: 0,20,40,60,70,75,80.
  constexpr int16_t bins[7]={0,20,40,60,70,75,80};
  const int16_t t = (int16_t)clt;
  if (t<=bins[0]) return flexAfrPage.warmFuelPercent[0];
  if (t>=bins[6]) return flexAfrPage.warmFuelPercent[6];
  for (int n=1;n<7;++n) {
    if (t<=bins[n]) {
      int16_t a=flexAfrPage.warmFuelPercent[n-1];
      int16_t b=flexAfrPage.warmFuelPercent[n];
      int16_t c=a + (b-a)*(t-bins[n-1])/(bins[n]-bins[n-1]);
      return (uint8_t)std::max((int16_t)50,std::min((int16_t)200,c));
    }
  }
  return 100;
}

uint8_t calculateFlexAfrTarget(const statuses &current) {
  // Keep original target lookup unchanged unless page16 option is explicitly enabled.
  uint16_t target = get3DTableValue(&afrTable, current.fuelLoad, current.RPM);
  if (flexAfrPage.magic != FLEX_AFR_MAGIC) return (uint8_t)target;
  if ((flexAfrPage.flags & 1U) && configPage2.flexEnabled == 1U) {
    const uint8_t percent = flexContribution(current.ethanolPct);
    if (percent != 0U) {
      const uint8_t target2 = get3DTableValue<getConversionFactor(AxisDomain::Rpm),getConversionFactor(AxisDomain::Load)>(
        &flexAfrCache, ByteView{flexAfrPage.afr}, afrTable.axisX, afrTable.axisY,
        {current.RPM,current.fuelLoad});
      target = (target * (100U - percent) + (uint16_t)target2 * percent + 50U)/100U;
    }
  }
  if (flexAfrPage.flags & 2U) {
    // 110% fuel equivalent -> lambda target /1.10. Target is AFR x10.
    const uint8_t extra = warmCorrection((uint8_t)std::min((int16_t)255,(int16_t)std::max((int16_t)0,(int16_t)current.coolant)));
    if (extra>=50U) target = (target * 100U + extra/2U)/extra;
  }
  return (uint8_t)std::max((uint16_t)70U,std::min((uint16_t)255U,target));
}
