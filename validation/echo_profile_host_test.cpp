#include "../speeduino/echo_profile.h"
#include <cassert>
#include <cstdio>
#include <initializer_list>
int main() {
  for (unsigned v=0; v<256; ++v) {
    assert(echoMaskPage10(8,v)==(v&0xFB));
    assert(echoMaskPage10(149,v)==(v&0x7E));
    assert(echoMaskPage10(173,v)==(v&0xBF));
    assert(echoMaskPage10(9,v)==v);
  }
  for (uint16_t period: {uint16_t(2),uint16_t(100),uint16_t(65535)}) {
    assert(echoVvtLowTicks(period,1,period-1)==period-1);
    assert(echoVvtLowTicks(period,period-1,1)==1);
    assert(echoVvtLowTicks(period,0,1)==period-1);
    assert(echoVvtLowTicks(period,period,period)==1);
  }
  puts("PASS: retired flag masks, latched single-VVT PWM low interval and bounds.");
}
