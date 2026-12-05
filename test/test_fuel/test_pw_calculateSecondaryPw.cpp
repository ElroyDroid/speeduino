#include <unity.h>
#include "../test_utils.h"
#include "fuel_calcs.h"
#include "globals.h"
extern pulseWidths calculateSecondaryPw(uint16_t, uint16_t, uint16_t, const config2 &, const config10 &, const statuses &);
static void test_staging_never_active(void) {
  config2 page2 = {}; config10 page10 = {}; statuses current = {};
  page2.nCylinders = 4; page2.injType = INJ_TYPE_PORT;
  for (uint8_t mode=0; mode<2; ++mode) {
    page10.stagingEnabled=1; page10.stagingMode=mode;
    auto result=calculateSecondaryPw(5000, 6000, 1000, page2, page10, current);
    TEST_ASSERT_EQUAL(5000, result.primary); TEST_ASSERT_EQUAL(0, result.secondary);
  }
}
void testCalculateSecondaryPw(void) { SET_UNITY_FILENAME() { RUN_TEST_P(test_staging_never_active); } }
