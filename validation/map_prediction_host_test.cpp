#include "../speeduino/map_prediction_model.h"
#include <cassert>
#include <cstdio>
int main(){
 uint8_t r[8]={8,12,18,25,35,45,55,70}, t[8]={0,4,10,20,40,70,120,200}, v[64];
 for(int y=0;y<8;y++) for(int x=0;x<8;x++) v[y*8+x]=20+y*10+x;
 assert(predictMapRatio(v,r,t,800,0)==20);
 assert(predictMapRatio(v,r,t,7000,200)==97);
 assert(predictMapRatio(v,r,t,1000,2)==26);
 assert(predictMapRatio(v,r,t,799,2)==0);
 assert(predictMapRatio(v,r,t,7001,200)==0);
 v[0]=0; assert(predictMapRatio(v,r,t,800,0)==0);v[0]=20;
 t[1]=0;assert(predictMapRatio(v,r,t,800,0)==0);
 assert(predictionCandidate(40,85,15,0,100)==55);
 assert(predictionCandidate(40,85,15,50,100)==47);
 assert(predictionCandidate(80,60,15,0,100)==80);
 assert(predictionCandidate(40,85,15,100,100)==40);
 // Embedded MSQ calibration from both 2026-11-30 logs, raw ascending TPS.
 const uint8_t actual[64]={41,32,22,18,12,10,10,10,61,47,34,25,19,12,12,12,61,63,44,35,29,15,15,15,89,80,68,55,45,19,19,19,97,96,95,85,51,28,28,28,100,100,98,96,60,42,42,42,100,100,100,100,76,64,64,64,100,100,100,100,100,100,100,100};
 t[1]=4;
 assert(predictMapRatio(actual,r,t,800,0)==41);
 assert(predictMapRatio(actual,r,t,2500,0)==18);
 assert(predictMapRatio(actual,r,t,2500,20)==55);
 assert(predictMapRatio(actual,r,t,2500,200)==100);
 assert(predictMapRatio(actual,r,t,7000,200)==100);
 assert(predictionAppliedMap(40,40,45,true)==45);
 assert(predictionAppliedMap(30,40,45,true)==30);
 assert(predictionAppliedMap(40,40,45,false)==40);
 for(uint16_t m=10;m<=100;++m) for(uint16_t p=10;p<=100;++p) for(uint16_t a=0;a<=100;++a) {
   uint16_t c=predictionCandidate(m,p,5,a,100);
   assert(c>=m && c<=m+5);
   if(a==100 || p<=m) assert(c==m);
 }
 puts("PASS: axes/orientation, interpolation, missing cells, invalid axes, bounded lead and expiry");
}