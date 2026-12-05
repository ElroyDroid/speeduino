#include "../speeduino/fuel_film_model.h"
#include <cassert>
#include <cstdio>
int main(){
 FuelFilmModel m;
 assert(m.step(1000,20,200,20,80,125)==100);
 for(int i=0;i<200;i++) assert(m.step(1000,20,200,20,80,125)==100);
 auto up=m.step(2000,20,200,20,80,125); assert(up>100 && up<=125);
 unsigned end=0; for(int i=0;i<300;i++)end=m.step(2000,20,200,20,80,125); assert(end>=99 && end<=101);
 auto down=m.step(500,20,200,20,80,125); assert(down<100 && down>=80);
 for(int i=0;i<300;i++){end=m.step(500,20,200,20,80,125);} assert(end>=99 && end<=101);
 assert(m.step(0,20,200,20,80,125)==100 && !m.valid);
 assert(m.step(500,20,200,20,80,125)==100);
 assert(m.step(500,61,200,20,80,125)==100 && !m.valid);
 assert(m.step(500,20,200,201,80,125)==100 && !m.valid);
 assert(m.step(8000,60,20,20,50,150)==100);
 for(int i=0;i<1000;i++){unsigned v=m.step(i%2?8000:100,60,20,20,50,150); assert(v>=50&&v<=150);}
 std::printf("PASS: steady-state, step-up %u%%, step-down %u%%, settling, reset, limits, extreme steps.\n",up,down);
}
