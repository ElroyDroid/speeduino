#pragma once
#include "config_pages.h"
#include "statuses.h"
#include "table3d.h"
#include <stdint.h>

// Page 16 retains the first 265 wire bytes from v30.9; Echo adds charge temperature.
// AFR2 shares RPM/load axes with AFR1. Charge bias has its own axes.
struct flexAfrPageData : public config_page_t {
  uint8_t afr[256];             // 16x16: same layout as primary AFR values
  uint8_t warmFuelPercent[7];  // 100 = no richer target; 110 = 10% more fuel
  uint8_t flags;               // bit0: flex AFR enabled; bit1: warm target enabled
  uint8_t magic;               // 0xA7 confirms initialised storage
  uint8_t chargeBiasEnabled;    // 0=legacy IAT correction, 1=modelled charge temperature
  uint8_t chargeBias[36];       // 6x6, rows low MAP to high MAP
  std::array<uint8_t,6> chargeRpm; // RPM / 100
  std::array<uint8_t,6> chargeMap; // kPa / 2
  uint8_t filmEnabled;
  uint8_t filmPool[4]; // E0 cold/hot, E100 cold/hot, percent
  uint8_t filmTau[4]; // same order, 10 ms units
  uint8_t filmMax; // maximum fuel multiplier percent
  uint8_t filmMin; // minimum fuel multiplier percent
  uint8_t filmReserved;
};
static_assert(sizeof(flexAfrPageData)==326, "Echo page must be 326 bytes");
extern flexAfrPageData flexAfrPage;
constexpr uint8_t FLEX_AFR_MAGIC = 0xA7;
void initialiseFlexAfrPage();
uint8_t calculateFlexAfrTarget(const statuses &current);

void initialiseChargeBias();
void invalidateFlexTargetCache();
int16_t calculateChargeTemperature(const statuses &current);
extern uint8_t chargeTemperatureRaw;
extern uint8_t chargeBiasLive;
extern uint16_t minObservedFreeRam;
