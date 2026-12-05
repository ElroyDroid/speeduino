#pragma once
#include <stdint.h>
// TunerStudio raw storage/MSQ order: ascending TPS, ascending RPM.
// The visible editor and paste TSV show highest TPS at the top.
// Values are percent of barometric pressure. Zero means uncalibrated.
inline bool predictionBin(const uint8_t *a, uint16_t x, uint16_t scale, uint8_t &i) {
  for (uint8_t j=1;j<8;++j) if(a[j]<=a[j-1]) return false;
  if(x<(uint16_t)a[0]*scale || x>(uint16_t)a[7]*scale) return false;
  for(i=0;i<6;++i) if(x<=(uint16_t)a[i+1]*scale) break;
  return true;
}
inline uint16_t predictionLerp(uint16_t a,uint16_t b,uint16_t pos,uint16_t span) {
  return (uint16_t)(((uint32_t)a*(span-pos)+(uint32_t)b*pos+span/2)/span);
}
inline uint8_t predictMapRatio(const uint8_t *v,const uint8_t *r,const uint8_t *t,uint16_t rpm,uint8_t tps) {
  uint8_t x,y; if(!predictionBin(r,rpm,100,x)||!predictionBin(t,tps,1,y)) return 0;
  const uint8_t a=v[y*8+x], b=v[y*8+x+1], c=v[(y+1)*8+x], d=v[(y+1)*8+x+1];
  if(a<10||b<10||c<10||d<10||a>100||b>100||c>100||d>100) return 0;
  const uint16_t rx=rpm-(uint16_t)r[x]*100, rs=(uint16_t)(r[x+1]-r[x])*100;
  return (uint8_t)predictionLerp(predictionLerp(a,b,rx,rs),predictionLerp(c,d,rx,rs),tps-t[y],t[y+1]-t[y]);
}
inline uint16_t predictionCandidate(uint16_t measured,uint16_t predicted,uint8_t maxLead,uint16_t age,uint16_t duration) {
  if(!duration||age>=duration||predicted<=measured) return measured;
  uint16_t lead=predicted-measured; if(lead>maxLead) lead=maxLead;
  return measured+(uint16_t)((uint32_t)lead*(duration-age)/duration);
}

// Never reuse a prediction if the measured pressure changed since calculation.
inline uint16_t predictionAppliedMap(uint16_t measured,uint16_t snapshot,uint16_t effective,bool active) {
  return active && measured==snapshot && effective>=measured ? effective : measured;
}
