#pragma once
#include "config_pages.h"
#include "statuses.h"
struct MapPredictionPage : public config_page_t {
 uint8_t values[64], rpm[8], tps[8];
 uint8_t mode, threshold, duration, maxLead;
};
static_assert(sizeof(MapPredictionPage)==84,"MAP prediction wire size");
extern MapPredictionPage mapPrediction;
extern uint16_t predictedMapLive, effectiveMapLive, candidateMapLive, predictionMeasuredMap;
extern int16_t predictionTpsDot;
extern uint8_t predictionState, predictionLogEligible, predictionReason;
void initialiseMapPrediction();
void updateMapPrediction(const statuses &current);
uint16_t predictionFuelMap(const statuses &current);
