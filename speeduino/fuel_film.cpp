#include "globals.h"
#include "flex_afr.h"
#include "fuel_film.h"
#include "fuel_film_model.h"
#include "decoders.h"
static FuelFilmModel model;
static uint32_t lastUpdateUs=0;
uint8_t filmCorrectionLive=100, filmPoolLive=0, filmTauLive=0;
void resetFuelFilm() { model.reset(); filmCorrectionLive=100; filmPoolLive=0; filmTauLive=0; lastUpdateUs=0; }
bool fuelFilmSelected(const config2 &page2, const statuses &current) {
  if (flexAfrPage.magic!=FLEX_AFR_MAGIC || flexAfrPage.filmEnabled!=1U || page2.nCylinders!=4U || page2.strokes!=FOUR_STROKE || current.injLayout!=INJ_SEQUENTIAL || current.rotationStatus!=EngineRotationStatus::Running || current.decoder.getStatus().syncStatus!=SyncStatus::Full) return false;
  if (flexAfrPage.filmMin<50U || flexAfrPage.filmMin>100U || flexAfrPage.filmMax<100U || flexAfrPage.filmMax>150U) return false;
  for (uint8_t i=0;i<4;++i) if (flexAfrPage.filmPool[i]>60U || flexAfrPage.filmTau[i]<2U) return false;
  return true;
}
static uint8_t mix(uint8_t a, uint8_t b, uint8_t pct) {
  return (uint8_t)(((uint16_t)a*(100U-pct)+(uint16_t)b*pct+50U)/100U);
}
uint32_t applyFuelFilm(uint32_t fuelUs, const config2 &page2, const config10 &, const statuses &current) {
  if (!fuelFilmSelected(page2,current)) { if (model.valid || filmCorrectionLive!=100U) resetFuelFilm(); return fuelUs; }
  if (current.rotationStatus!=EngineRotationStatus::Running || current.decoder.getStatus().syncStatus!=SyncStatus::Full || current.isDFCOActive || current.schedulerCutState.status!=SchedulerCutStatus::None || current.RPM<400U || !fuelUs || fuelUs>65535UL || current.coolant<=-40 || current.coolant>=215) { resetFuelFilm(); return fuelUs; }
  const uint32_t now=micros();
  const uint32_t elapsed=now-lastUpdateUs;
  if (lastUpdateUs==0U || elapsed>=20000UL) {
    const uint8_t warm=current.coolant<=20 ? 0U : (current.coolant>=80 ? 100U : (uint8_t)((current.coolant-20)*100/60));
    const uint8_t ethanol=page2.flexEnabled ? (current.ethanolPct>100U ? 100U : current.ethanolPct) : 0U;
    const uint8_t *p=flexAfrPage.filmPool, *t=flexAfrPage.filmTau;
    filmPoolLive=mix(mix(p[0],p[1],warm),mix(p[2],p[3],warm),ethanol);
    filmTauLive=mix(mix(t[0],t[1],warm),mix(t[2],t[3],warm),ethanol);
    const uint8_t lo=flexAfrPage.filmMin, hi=flexAfrPage.filmMax;
    // Four stroke sequential: one injection per 120000 ms/RPM. Normalize to 10ms.
    const uint32_t demand=fuelUs*current.RPM/12000UL;
    if (demand>8000U || !demand || lo<50U || lo>100U || hi<100U || hi>150U || filmPoolLive>60U || filmTauLive<2U) { resetFuelFilm(); return fuelUs; }
    const uint16_t dt=elapsed>200000UL ? 201U : (uint16_t)(elapsed/1000UL);
    filmCorrectionLive=(uint8_t)model.step((uint16_t)demand,filmPoolLive,(uint16_t)filmTauLive*10U,model.valid?dt:20U,lo,hi);
    lastUpdateUs=now;
  }
  return filmCorrectionLive==100U ? fuelUs : fuelUs*filmCorrectionLive/100U;
}
