#include "globals.h"
#include "map_prediction.h"
#include "map_prediction_model.h"
#include "fuel_film.h"
#include "sensors.h"
#include "decoders.h"
#include "load_source.h"
#include <string.h>
MapPredictionPage mapPrediction;
uint16_t predictedMapLive=0,effectiveMapLive=0,candidateMapLive=0,predictionMeasuredMap=0;
int16_t predictionTpsDot=0;
uint8_t predictionState=0,predictionLogEligible=0,predictionReason=0;
static uint32_t lastSample=0, triggerTime=0;
static bool window=false;
static uint8_t ratio=0;
void initialiseMapPrediction() {
 memset(&mapPrediction,0,sizeof(mapPrediction));
 const uint8_t r[8]={8,12,18,25,35,45,55,70}, t[8]={0,4,10,20,40,70,120,200};
 memcpy(mapPrediction.rpm,r,8); memcpy(mapPrediction.tps,t,8);
 mapPrediction.threshold=10; mapPrediction.duration=10; mapPrediction.maxLead=5;
 lastSample=0; triggerTime=0; window=false; ratio=0; predictionTpsDot=0;
}
// Reason codes documented in v31.3 README. Keep all values in the same
// main-loop snapshot, without extra table copies or EEPROM allocations.
void updateMapPrediction(const statuses &c) {
 const bool sample=BIT_CHECK(c.LOOP_TIMER,TPS_READ_TIMER_BIT);
 const bool running=c.initialisationComplete && c.rotationStatus==EngineRotationStatus::Running && c.decoder.getStatus().syncStatus==SyncStatus::Full && c.RPM>600U;
 const bool sensorsValid=c.baro>=60U && c.baro<=110U && c.MAP>=10U && c.MAP<=c.baro+2U && c.TPS<=200U;
 const bool cut=c.isDFCOActive || c.schedulerCutState.status!=SchedulerCutStatus::None;
 const bool valid=running && sensorsValid && !cut;
 const bool settingsValid=mapPrediction.mode<=2U && mapPrediction.threshold>=5U && mapPrediction.threshold<=100U && mapPrediction.duration>=1U && mapPrediction.duration<=20U && mapPrediction.maxLead>=1U && mapPrediction.maxLead<=20U;
 predictionLogEligible=valid && c.coolant>=70 && c.coolant<110;
 predictionMeasuredMap=c.MAP;
 effectiveMapLive=predictionMeasuredMap; candidateMapLive=predictionMeasuredMap; predictedMapLive=0; predictionState=0;
 // Continue TPS-rate logging in Off mode. Calculate table only on TPS samples.
 if(sample) {
   const uint32_t now=micros(), dt=now-lastSample; lastSample=now;
   const int16_t diff=(int16_t)c.TPS-(int16_t)c.TPSlast;
   predictionTpsDot=dt>=10000UL&&dt<=100000UL ? (int16_t)((int32_t)diff*500000L/(int32_t)dt) : 0;
   ratio=mapPrediction.mode!=0U && valid && settingsValid ? predictMapRatio(mapPrediction.values,mapPrediction.rpm,mapPrediction.tps,c.RPM,c.TPS) : 0U;
   if(!ratio || predictionTpsDot< -20 || c.TPS<=4U) window=false;
   else if(predictionTpsDot>=(int16_t)mapPrediction.threshold*10) {window=true; triggerTime=now;}
 }
 if(mapPrediction.mode==0U || !valid || !settingsValid) {
   window=false; ratio=0;
   predictionReason=mapPrediction.mode==0U?0U:(!running?1U:(!sensorsValid?2U:(cut?3U:4U)));
   return;
 }
 if(!ratio) {window=false; predictionReason=5U; return;}
 predictedMapLive=(uint16_t)(((uint16_t)ratio*c.baro+50U)/100U);
 if(!window) {predictionReason=(predictionTpsDot< -20 || c.TPS<=4U)?12U:6U; return;}
 const uint32_t age=(micros()-triggerTime)/1000UL;
 const uint16_t duration=(uint16_t)mapPrediction.duration*10U;
 if(age>=duration) {window=false; predictionReason=7U; return;}
 candidateMapLive=predictionCandidate(predictionMeasuredMap,predictedMapLive,mapPrediction.maxLead,(uint16_t)age,duration);
 if(candidateMapLive<=predictionMeasuredMap) {predictionReason=8U; return;}
 predictionState=1U;
 predictionReason=9U;
 if(mapPrediction.mode==2U) {
   if(configPage2.fuelAlgorithm==LOAD_SOURCE_MAP && configPage2.multiplyMAP!=MULTIPLY_MAP_MODE_OFF && configPage10.fuel2Algorithm==LOAD_SOURCE_MAP && fuelFilmSelected(configPage2,c)) {
     effectiveMapLive=candidateMapLive; predictionState=2U; predictionReason=11U;
   } else {predictionReason=10U;}
 }
}
uint16_t predictionFuelMap(const statuses &c) {
 return predictionAppliedMap(c.MAP,predictionMeasuredMap,effectiveMapLive,&c==&currentStatus && predictionState==2U);
}
