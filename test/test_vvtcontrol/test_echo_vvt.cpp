#include "../test_utils.h"
#include "src/controllers/vvt/vvtController.h"
#include "src/pwm/PwmOutputChannel.h"
#include "src/pins/boardOutputPin.h"
#include "globals.h"
#include "units.h"
extern PwmOutputChannel<boardOutputPin_t> vvtChannel1;
extern uint16_t lastVvtComparatorOffset;
static void test_single_vvt_pwm(void) {
  statuses current = {}; pinNumbers_t pins = {}; config4 p4 = {}; config6 p6 = {}; config10 p10 = {};
  pins.pinVVT_1 = 19; p6.vvtEnabled = true; p6.vvtFreq = 10; p6.vvtMode = VVT_MODE_OPEN_LOOP;
  p10.vvt2Enabled = p10.wmiEnabled = p10.wmiAdvEnabled = 1;
  initialiseVvtWmi(current, pins, p4, p6, p10);
  TEST_ASSERT_FALSE(p10.vvt2Enabled); TEST_ASSERT_FALSE(p10.wmiEnabled); TEST_ASSERT_FALSE(p10.wmiAdvEnabled);
  TEST_ASSERT_TRUE(vvtChannel1.pin.isPinLow());
  vvtChannel1.setTargetDuty(100);
  uint16_t high = vvtChannel1.targetDuty;
  vvtInterrupt(); TEST_ASSERT_TRUE(vvtChannel1.pin.isPinHigh()); TEST_ASSERT_EQUAL(high, lastVvtComparatorOffset);
  vvtChannel1.setTargetDuty(150);
  vvtInterrupt(); TEST_ASSERT_TRUE(vvtChannel1.pin.isPinLow()); TEST_ASSERT_EQUAL(vvtChannel1.maxDuty-high, lastVvtComparatorOffset);
  vvtChannel1.setTargetDuty(0); vvtInterrupt(); TEST_ASSERT_TRUE(vvtChannel1.pin.isPinLow());
  vvtChannel1.setTargetDuty(200); vvtInterrupt(); TEST_ASSERT_TRUE(vvtChannel1.pin.isPinHigh());
  p6.vvtEnabled = false; vvtControl(current, p4, p6, p10); TEST_ASSERT_TRUE(vvtChannel1.pin.isPinLow());
}
void testEchoVvt(void) { SET_UNITY_FILENAME() { RUN_TEST_P(test_single_vvt_pwm); } }
