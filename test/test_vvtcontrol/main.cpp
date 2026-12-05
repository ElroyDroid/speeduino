#include "../test_harness_device.h"
#include "../test_harness_native.h"
void runAllTests(void) {
  extern void testEchoVvt(void);
  extern void testPwmOutputChannel(void);
  testEchoVvt();
  testPwmOutputChannel();
}
TEST_HARNESS(runAllTests)
