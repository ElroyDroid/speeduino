"""Compile the actual prediction source with mocked ECU interfaces, not an AVR build."""
from pathlib import Path
import subprocess,tempfile
root=Path(__file__).resolve().parents[1]
source=(root/'speeduino/map_prediction.cpp').read_text()
source='\n'.join(x for x in source.splitlines() if not x.startswith('#include'))
stub=r'''
#include <stdint.h>
#include <string.h>
#include <cassert>
#include <cstdio>
#include "map_prediction_model.h"
#define BIT_CHECK(v,b) (((v)>>(b))&1)
#define TPS_READ_TIMER_BIT 0
#define LOAD_SOURCE_MAP 0
#define MULTIPLY_MAP_MODE_OFF 0
static uint32_t clockUs;
uint32_t micros(){return clockUs;}
enum class EngineRotationStatus {Stopped,Running};
enum class SyncStatus {None,Full};
enum class SchedulerCutStatus {None,Cut};
struct statuses {
 bool initialisationComplete=true; EngineRotationStatus rotationStatus=EngineRotationStatus::Running;
 struct { struct {SyncStatus syncStatus=SyncStatus::Full;} status; auto getStatus() const -> decltype(status) {return status;} } decoder;
 uint16_t RPM=2500, MAP=40; uint8_t baro=100,TPS=20,TPSlast=0, LOOP_TIMER=1;
 bool isDFCOActive=false; struct {SchedulerCutStatus status=SchedulerCutStatus::None;} schedulerCutState;
 int16_t coolant=85;
};
struct MapPredictionPage {uint8_t values[64],rpm[8],tps[8],mode,threshold,duration,maxLead;};
struct {uint8_t fuelAlgorithm=0,multiplyMAP=1;} configPage2;
struct {uint8_t fuel2Algorithm=0;} configPage10;
static bool film=true;
bool fuelFilmSelected(decltype(configPage2) const &,statuses const &){return film;}
statuses currentStatus;
'''
tests=r'''
int main(){
 initialiseMapPrediction();
 auto &c=currentStatus;
 for(int y=0;y<8;y++) for(int x=0;x<8;x++) mapPrediction.values[y*8+x]=20+y*10;
 clockUs=33333; updateMapPrediction(c); assert(predictionReason==0 && effectiveMapLive==40);
 mapPrediction.mode=1; clockUs+=33333; updateMapPrediction(c);
 assert(predictedMapLive==50 && candidateMapLive==45 && effectiveMapLive==40 && predictionReason==9 && predictionState==1);
 mapPrediction.mode=2; clockUs+=33333; updateMapPrediction(c);
 assert(predictionFuelMap(c)==45 && predictionReason==11 && predictionState==2 && predictionMeasuredMap==40);
 c.MAP=41; assert(predictionFuelMap(c)==41); c.MAP=40;
 c.LOOP_TIMER=0; clockUs+=50000; updateMapPrediction(c); assert(candidateMapLive==42 && predictionFuelMap(c)==42);
 clockUs+=50000; updateMapPrediction(c); assert(predictionFuelMap(c)==40 && predictionReason==7);
 c.LOOP_TIMER=1; clockUs+=33333; film=false; updateMapPrediction(c); clockUs+=33333; updateMapPrediction(c); assert(predictionReason==10 && predictionFuelMap(c)==40);
 film=true; c.isDFCOActive=true; updateMapPrediction(c); assert(predictionReason==3 && predictionFuelMap(c)==40);
 c.isDFCOActive=false; c.LOOP_TIMER=0; updateMapPrediction(c); assert(predictionReason==5 && predictionFuelMap(c)==40);
 c.LOOP_TIMER=1; clockUs+=33333; c.TPSlast=50; updateMapPrediction(c); assert(predictionReason==12 && predictionFuelMap(c)==40);
 c.TPSlast=0; clockUs+=33333; mapPrediction.values[3*8+3]=0; updateMapPrediction(c); assert(predictionReason==5 && predictionFuelMap(c)==40);
 puts("PASS: real update function with mocked ECU: off/monitor/active, bounded decay, expiry, changed MAP fallback, incompatible film, cut, closing, missing table.");
}
'''
with tempfile.TemporaryDirectory() as d:
 p=Path(d)/'test.cpp';p.write_text(stub+'\n'+source+'\n'+tests)
 exe=Path(d)/'test'
 subprocess.run(['g++','-std=c++11','-Wall','-Wextra','-Werror','-I',str(root/'speeduino'),str(p),'-o',str(exe)],check=True)
 subprocess.run([str(exe)],check=True)
