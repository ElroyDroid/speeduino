/*
Speeduino - Simple engine management for the Arduino Mega 2560 platform
Copyright (C) Josh Stewart
A full copy of the license may be found in the projects root directory
*/
#include "vvtController.h"
#include "../../../echo_profile.h"
#include "../../../globals.h"
#include "../../../elapsed_time.h"
#include "../../../maths.h"
#include "../../PID/integerPID.h"
#include "../../PID/integerPID_ideal.h"
#include "../../../decoders.h"
#include "../../../timers.h"
#include "../../../preprocessor.h"
#include "../../../units.h"
#include "../../../atomic.h"
#include "../../pins/fastInputPin.h"
#include "../../pins/boardOutputPin.h"
#include "../../../scheduler_fuel_controller.h"
#include "../../pwm/PwmOutputChannel.h"
#include "src/pins/boardOutputPin.h"

using vvtPwmChannel = PwmOutputChannel<boardOutputPin_t>;

TESTABLE_STATIC vvtPwmChannel vvtChannel1;
TESTABLE_STATIC uint32_t vvtWarmStartTime;
static integerPID vvtPID;
static bool vvtPinConfigured = false;
static uint16_t activeHighTicks = 0U;
static void setVvtTimerCompare(uint16_t offset);

static void setVvtPidTunings(integerPID &pid, const config10 &page10, bool isReverse)
{
  // LCOV_EXCL_BR_START
  int8_t multiplier = isReverse ? 1 : -1;
  pid.setTunings(PidTuningParameters(page10.vvtCLKP, page10.vvtCLKI, page10.vvtCLKD) * multiplier, millis(), 33);
  // LCOV_EXCL_BR_STOP
}

static void initialiseVvtPid(integerPID &pid, const config10 &page10, bool isReverse, int16_t currentAngle)
{
  pid.setOutputLimits(page10.vvtCLminDuty, page10.vvtCLmaxDuty);
  setVvtPidTunings(pid, page10, isReverse);
  pid.activate(currentAngle); //Turn PID on
}

void __attribute__((optimize("Os"))) initialiseVvtWmi(statuses &current, const pinNumbers_t &pins, const config4 &, const config6 &page6, config10 &page10)
{
  // Only claim the primary VVT pin when enabled. No WMI/VVT2 pin setup.
  current.wmiTankEmpty = false;
  current.wmiPW = 0;
  current.vvt1 = vvtStatus_t();
  current.vvt2 = vvtStatus_t();
  page10.wmiEnabled = 0;
  page10.wmiAdvEnabled = 0;
  page10.vvt2Enabled = 0;
  vvtWarmStartTime = 0;
  DISABLE_VVT_TIMER();
  if (vvtPinConfigured) vvtChannel1.setTargetDuty(0);
  activeHighTicks = 0;
  vvtPinConfigured = page6.vvtEnabled;
  if (vvtPinConfigured) {
    vvtChannel1 = vvtPwmChannel(pins.pinVVT_1, FREQUENCY.toUser(page6.vvtFreq));
    vvtChannel1.setTargetDuty(0);
    if (page6.vvtMode == VVT_MODE_CLOSED_LOOP)
      initialiseVvtPid(vvtPID, page10, page6.vvtPWMdir, current.vvt1.angle);
  }
}

static uint16_t getVvtLoad(const statuses &current, const config6 &page6)
{
  if (page6.vvtLoadSource == VVT_LOAD_TPS)
  {
    return (current.TPS * 2U);
  }
   return current.MAP;
}

static void updateVvtDutyOl(vvtStatus_t &vvtStatus, const statuses &current, const config6 &page6, const table3d8RpmLoad &lookupTable)
{
  // Lookup VVT duty based on either MAP or TPS
  vvtStatus.duty = get3DTableValue(&lookupTable, getVvtLoad(current, page6), current.RPM);
}

static void updateVvtDutyOnOff(vvtStatus_t &vvtStatus, const statuses &current, const config6 &page6, const table3d8RpmLoad &lookupTable)
{
  // Lookup VVT duty based on either MAP or TPS
  vvtStatus.duty = get3DTableValue(&lookupTable, getVvtLoad(current, page6), current.RPM);

  //VVT table can be used for controlling on/off switching. If this is turned on, then disregard any interpolation or non-binary values
  if(vvtStatus.duty < 200U) { 
    vvtStatus.duty = 0; 
  }
}

static void updateVvtDutyCl(vvtStatus_t &vvtStatus, integerPID &pid, const statuses &current, const config6 &page6, const config10 &page10, const table3d8RpmLoad &lookupTable)
{
  // Lookup VVT *angle* based on either MAP or TPS
  vvtStatus.targetAngle = get3DTableValue(&lookupTable, getVvtLoad(current, page6), current.RPM);

  // LCOV_EXCL_START
  if(BIT_CHECK(current.LOOP_TIMER, BIT_TIMER_1HZ)) { //This only needs to be run very infrequently, once per second
    setVvtPidTunings(pid, page10, page6.vvtPWMdir);  
  }
  // LCOV_EXCL_STOP

  // Safety check that the cam angles are ok. 
  // The engine will be totally undriveable if the cam sensor is faulty and giving wrong cam 
  // angles, so if that happens default to 0 duty.
  if ( vvtStatus.angle <=  page10.vvtCLMinAng || vvtStatus.angle > page10.vvtCLMaxAng )
  {
    vvtStatus.duty = 0;
    vvtStatus.angleError = true;
  }
  // Check that we're not already at the angle we want to be
  else if((page6.vvtCLUseHold) && (vvtStatus.targetAngle == vvtStatus.angle) )
  {
    vvtStatus.duty = page10.vvtCLholdDuty;
    pid.reset(vvtStatus.angle);
    vvtStatus.angleError = false;
  }
  else // If not already at target angle, calculate new value from PID
  {
    int32_t pidOutput = 0;
    pid.setSetPoint(vvtStatus.targetAngle);
    if(pid.compute(millis(), vvtStatus.angle, &pidOutput)) 
    { 
      vvtStatus.duty = (uint8_t)pidOutput;
    }
    vvtStatus.angleError = false;
  }
}

static void updateVvtDuty(vvtStatus_t &vvtStatus, integerPID &pid, const statuses &current, const config6 &page6, const config10 &page10, const table3d8RpmLoad &lookupTable)
{
  if(page6.vvtMode == VVT_MODE_OPEN_LOOP)
  {
    updateVvtDutyOl(vvtStatus, current, page6, lookupTable);
  }
  else if(page6.vvtMode == VVT_MODE_CLOSED_LOOP)
  {
    updateVvtDutyCl(vvtStatus, pid, current, page6, page10, lookupTable);
  }
  else
  {
    updateVvtDutyOnOff(vvtStatus, current, page6, lookupTable);
  }
}

static void setTimerState(void) noexcept
{
#if !defined(UNIT_TEST)
  if( vvtChannel1.isPartialDuty() )
  {
    ENABLE_VVT_TIMER();
  }
  else
  {
    DISABLE_VVT_TIMER();
  }
#endif
}

static bool isVvtActive(const statuses &current, const config4 &page4, const config6 &page6)
{
  return (page6.vvtEnabled)
  && (current.coolant >= temperatureRemoveOffset(page4.vvtMinClt))
  && (current.rotationStatus==EngineRotationStatus::Running)
  ;
}

void vvtControl(statuses &current, const config4 &page4, const config6 &page6, config10 &page10)
{
  if (!vvtPinConfigured) { current.vvt1.duty = 0; return; }
  if( isVvtActive(current, page4, page6) )
  {
    if(vvtWarmStartTime == 0U) 
    {
      vvtWarmStartTime = runSecsX10;
    }

    //Calculate the current cam angle for miata trigger
    // LCOV_EXCL_BR_START
    if( page4.TrigPattern == 9 ) { current.vvt1.angle = getCamAngle_Miata9905(); }
    // LCOV_EXCL_BR_STOP

    if(hasIntervalElapsed(runSecsX10, vvtWarmStartTime, TIME_TWO_MILLIS.toUser(page4.vvtDelay)) )
    {
      updateVvtDuty(current.vvt1, vvtPID, current, page6, page10, vvtTable);

    }
  }
  else 
  { 

    current.vvt1.duty = 0;
    vvtWarmStartTime = 0;
  } 

  ATOMIC() {
    const bool wasPartial = vvtChannel1.isPartialDuty();
    vvtChannel1.setTargetDuty(current.vvt1.duty);
    if (!wasPartial && vvtChannel1.isPartialDuty()) {
      activeHighTicks = vvtChannel1.targetDuty;
      setVvtTimerCompare(4U); // allow time to arm compare on 16 us AVR ticks
    }
    setTimerState();
  }
}

#if defined(UNIT_TEST)
uint16_t lastVvtComparatorOffset = 0;
#endif
static void setVvtTimerCompare(uint16_t offset)
{
#if defined(UNIT_TEST)
  lastVvtComparatorOffset = offset;
#endif
  // IRL a zero offset is bad.
  if (offset==0U)
  {
    offset = 1000;
  }
  SET_COMPARE(VVT_TIMER_COMPARE, VVT_TIMER_COUNTER + offset);
}

// Single-channel PWM. Latch the high duration so duty edits during a pulse
// cannot create an unsigned underflow in the complementary low interval.
void vvtInterrupt(void)
{
  if (!vvtChannel1.isPartialDuty()) {
    DISABLE_VVT_TIMER();
    return;
  }
  if (vvtChannel1.pin.isPinLow()) {
    activeHighTicks = vvtChannel1.targetDuty;
    vvtChannel1.pin.setPinHigh();
    setVvtTimerCompare(activeHighTicks);
  } else {
    vvtChannel1.pin.setPinLow();
    setVvtTimerCompare(echoVvtLowTicks(vvtChannel1.maxDuty, activeHighTicks, vvtChannel1.targetDuty));
  }
}
