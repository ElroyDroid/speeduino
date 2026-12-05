/*
Speeduino - Simple engine management for the Arduino Mega 2560 platform
Copyright (C) Josh Stewart
A full copy of the license may be found in the projects root directory
*/
#include <Arduino.h>
#include "idle.h"
#include "elapsed_time.h"
#include "maths.h"
#include "timers.h"
#include "preprocessor.h"
#include "src/PID/integerPID.h"
#include "units.h"
#include "globals.h"
#include "src/pins/fastOutputPin.h"

#define STEPPER_FORWARD 0
#define STEPPER_BACKWARD 1
#define STEPPER_POWER_WHEN_ACTIVE 0

enum StepperStatus {SOFF, STEPPING, COOLING}; //The 2 statuses that a stepper can have. STEPPING means that a high pulse is currently being sent and will need to be turned off at some point.

struct StepperIdle
{
  int curIdleStep; //Tracks the current location of the stepper
  int targetIdleStep; //What the targeted step is
  volatile StepperStatus stepperStatus;
  volatile unsigned long stepStartTime;
};

#define STEPPER_LESS_AIR_DIRECTION() ((configPage9.iacStepperInv == 0) ? STEPPER_BACKWARD : STEPPER_FORWARD)
#define STEPPER_MORE_AIR_DIRECTION() ((configPage9.iacStepperInv == 0) ? STEPPER_FORWARD : STEPPER_BACKWARD)

static uint8_t idleUpOutputHIGH = HIGH; // Used to invert the idle Up Output 
static uint8_t idleUpOutputLOW = LOW;   // Used to invert the idle Up Output 

// v26 closed-loop PWM idle dashpot state.
// The throttle must first open above idleDashpotMaxTPS before a dashpot event
// can be triggered. This prevents the follower continuously re-triggering while
// the engine is simply sitting at idle.
static bool idleDashpotArmed = false;
static bool idleDashpotActive = false;
static uint8_t idleDashpotStartDuty = 0U;
static uint32_t idleDashpotStartTime = 0U;
static bool idleDashpotDecayStarted = false;

// v30.6 smooth stall-saver release state. The rescue airflow is latched as an
// absolute duty floor, then handed back to the normal idle controller through
// an optional hold + linear decay instead of disappearing in one loop.
static bool idleStallSaverRescuing = false;
static bool idleStallSaverReleaseActive = false;
static uint8_t idleStallSaverReleaseStartDuty = 0U;
static uint8_t idleStallSaverReleaseBaseDuty = 0U;
static uint32_t idleStallSaverReleaseStartTime = 0U;

static inline void resetIdleStallSaverRelease(void)
{
  idleStallSaverRescuing = false;
  idleStallSaverReleaseActive = false;
  idleStallSaverReleaseStartDuty = 0U;
  idleStallSaverReleaseBaseDuty = 0U;
  idleStallSaverReleaseStartTime = 0U;
}

static inline uint16_t getIdleStallSaverHoldMs(void)
{
  // 2-bit preset: 0, 250, 500, 750 ms.
  return (uint16_t)configPage15.idleStallSaverHoldPreset * 250U;
}

static inline uint16_t getIdleStallSaverDecayMs(void)
{
  // 3-bit preset: 250, 500, 750, 1000, 1250, 1500, 2000, 2500 ms.
  static const uint16_t decayMs[8] = {250U, 500U, 750U, 1000U, 1250U, 1500U, 2000U, 2500U};
  return decayMs[configPage15.idleStallSaverDecayPreset & 0x07U];
}

static inline void resetIdleDashpot(void)
{
  idleDashpotArmed = false;
  idleDashpotActive = false;
  idleDashpotStartDuty = 0U;
  idleDashpotStartTime = 0U;
  idleDashpotDecayStarted = false;
}

/**
 * Return the dashpot PWM-duty adder in percent.
 *
 * Activation:
 * - feature enabled
 * - engine running
 * - PWM closed-loop idle mode
 * - throttle was previously above the configured TPS threshold
 * - throttle has now returned below/equal to that threshold
 *
 * Taper:
 * - time taper: linear from the configured adder to zero over decay time
 * - RPM taper: full adder at target + Start RPM, zero at target + End RPM
 * The lower of the two tapers is used so the valve cannot hold RPM up once the
 * engine has reached the normal closed-loop idle region.
 */
static uint8_t getIdleDashpotAdderPercent(void)
{
  if (configPage15.idleDashpotEnabled == 0U ||
      currentStatus.rotationStatus != EngineRotationStatus::Running ||
      (configPage6.iacAlgorithm != IAC_ALGORITHM_PWM_CL &&
       configPage6.iacAlgorithm != IAC_ALGORITHM_PWM_OLCL))
  {
    resetIdleDashpot();
    return 0U;
  }

  const uint8_t maxTpsRaw = configPage15.idleDashpotMaxTPS;
  const uint8_t currentTpsRaw = currentStatus.TPS;

  // Opening the throttle cancels any current event and arms the next return.
  if (currentTpsRaw > maxTpsRaw)
  {
    idleDashpotArmed = true;
    idleDashpotActive = false;
    return 0U;
  }

  const uint16_t targetRpm = (uint16_t)currentStatus.CLIdleTarget * 10U;
  const uint16_t startAbove = (uint16_t)configPage15.idleDashpotStartRPMdiv10 * 10U;
  const uint16_t endAbove = (uint16_t)configPage15.idleDashpotEndRPMdiv10 * 10U;
  const uint16_t rpmAboveTarget = (currentStatus.RPM > targetRpm) ? (currentStatus.RPM - targetRpm) : 0U;

  // Start one dashpot event when the throttle returns closed.
  if (idleDashpotArmed)
  {
    idleDashpotArmed = false;
    if (rpmAboveTarget > endAbove && configPage15.idleDashpotAdder > 0U)
    {
      idleDashpotActive = true;
      idleDashpotStartDuty = (configPage15.idleDashpotAdder > 100U) ? 100U : configPage15.idleDashpotAdder;
      // Legacy behaviour starts the timer immediately at throttle closure.
      // Optional v30.5 behaviour holds full dashpot above the configured Start RPM
      // and begins time decay only when RPM enters the catch zone.
      idleDashpotDecayStarted = (configPage15.idleDashpotHoldAboveStart == 0U) || (rpmAboveTarget <= startAbove);
      idleDashpotStartTime = millis();
    }
  }

  if (!idleDashpotActive) { return 0U; }

  // Do not allow the follower to push below/at the configured end threshold.
  if (rpmAboveTarget <= endAbove)
  {
    idleDashpotActive = false;
    return 0U;
  }

  uint8_t rpmDuty = idleDashpotStartDuty;
  if (startAbove > endAbove && rpmAboveTarget < startAbove)
  {
    const uint32_t numerator = (uint32_t)idleDashpotStartDuty * (rpmAboveTarget - endAbove);
    rpmDuty = (uint8_t)(numerator / (startAbove - endAbove));
  }

  uint8_t timeDuty = idleDashpotStartDuty;
  const uint32_t decayMs = (uint32_t)configPage15.idleDashpotDecay10ms * 10UL;
  if (decayMs > 0U)
  {
    // Haltech-style catch behaviour: optionally hold the full dashpot while RPM
    // is above the configured Start RPM. Start the decay clock only once RPM
    // falls into the catch region. This stops the timer expiring during a long
    // coast-down before the engine actually reaches idle.
    if (!idleDashpotDecayStarted && rpmAboveTarget <= startAbove)
    {
      idleDashpotDecayStarted = true;
      idleDashpotStartTime = millis();
    }

    if (idleDashpotDecayStarted)
    {
      const uint32_t elapsed = millis() - idleDashpotStartTime;
      if (elapsed >= decayMs)
      {
        idleDashpotActive = false;
        return 0U;
      }
      timeDuty = (uint8_t)(((uint32_t)idleDashpotStartDuty * (decayMs - elapsed)) / decayMs);
    }
  }

  uint8_t result = (rpmDuty < timeDuty) ? rpmDuty : timeDuty;

  // If the existing Idle Up input is active (the user's A/C relay input), add
  // the configured Idle Up amount a second time only during the dashpot event.
  // The extra amount follows the same RPM/time taper, so it is strongest while
  // catching a fast RPM fall and disappears before normal steady idle.
  if (result > 0U && configPage15.idleDashpotAcCatch != 0U && currentStatus.idleUpActive && idleDashpotStartDuty > 0U)
  {
    const uint8_t acCatchMax = (configPage2.idleUpAdder > 100U) ? 100U : configPage2.idleUpAdder;
    const uint8_t acCatch = (uint8_t)(((uint16_t)acCatchMax * result) / idleDashpotStartDuty);
    const uint16_t combined = (uint16_t)result + acCatch;
    result = (combined > 100U) ? 100U : (uint8_t)combined;
  }

  if (result == 0U) { idleDashpotActive = false; }
  return result;
}

static uint8_t idleCounter; //Used for tracking the number of calls to the idle control function
static uint8_t idleTaper;

static struct StepperIdle idleStepper;
static bool idleOn; //Simply tracks whether idle was on last time around
static uint8_t idleInitComplete = 99; //Tracks which idle method was initialised. 99 is a method that will never exist
static unsigned int iacStepTime_uS;
static unsigned int iacCoolTime_uS;
static unsigned int completedHomeSteps;

static volatile bool idle_pwm_state;
static bool lastDFCOValue;
static uint16_t idle_pwm_max_count; //Used for variable PWM frequency
static volatile unsigned int idle_pwm_cur_value;
static int32_t idle_pid_target_value;
static int32_t FeedForwardTerm;
static uint32_t idle_pwm_target_value;
static int32_t idle_cl_target_rpm;

static fastOutputPin_t idle_pin;
static fastOutputPin_t idle2_pin;

constexpr table2D_u8_u8_10 iacPWMTable(&configPage6.iacBins, &configPage6.iacOLPWMVal);
constexpr table2D_u8_u8_10 iacStepTable(&configPage6.iacBins, &configPage6.iacOLStepVal);
//Open loop tables specifically for cranking
constexpr table2D_u8_u8_4 iacCrankStepsTable(&configPage6.iacCrankBins, &configPage6.iacCrankSteps);
constexpr table2D_u8_u8_4 iacCrankDutyTable(&configPage6.iacCrankBins, &configPage6.iacCrankDuty);

/*
These functions cover the PWM and stepper idle control
*/

/*
Idle Control
Currently limited to on/off control and open loop PWM and stepper drive
*/
integerPID idlePID; //This is the PID object if that algorithm is used. Needs to be global as it maintains state outside of each function call

//Any common functions associated with starting the Idle
//Typically this is enabling the PWM interrupt
static inline void enableIdle(void)
{
  if (isPwmIac(configPage6))
  {
    IDLE_TIMER_ENABLE();
  }
}

static inline void initialiseIdleUpOutput(void)
{
  if (configPage2.idleUpOutputInv) { idleUpOutputHIGH = LOW; idleUpOutputLOW = HIGH; }
  else { idleUpOutputHIGH = HIGH; idleUpOutputLOW = LOW; }

  if(configPage2.idleUpEnabled) { digitalWrite(pinNumbers.pinIdleUpOutput, idleUpOutputLOW); } //Initialise program with the idle up output in the off state if it is enabled. 
  currentStatus.idleUpOutputActive = false;
}

static void setIdlePidTunings(const config6 &page6)
{
  idlePID.setTunings(PidTuningParameters(page6.idleKP, page6.idleKI, page6.idleKD), millis(), 250); //4Hz means 250ms
  idlePID.setSetPoint(idle_cl_target_rpm);
}

static void configureIdlePID(const config6 &page6, uint32_t minOutput, uint32_t maxOutput, uint16_t initialTarget)
{
    idlePID.setOutputLimits(minOutput, maxOutput);
    setIdlePidTunings(page6);
    idle_pid_target_value = initialTarget;
    idlePID.activate(currentStatus.RPM); //Turn PID on
}

void initialiseIdle(bool forcehoming)
{
  //By default, turn off the PWM interrupt (It gets turned on below if needed)
  IDLE_TIMER_DISABLE();

  //Pin masks must always be initialised, regardless of whether PWM idle is used. This is required for STM32 to prevent issues if the IRQ function fires on restart/overflow
  idle_pin.setPin(pinNumbers.pinIdle1, OUTPUT);
  idle2_pin.setPin(pinNumbers.pinIdle2, OUTPUT);

  idle_pwm_max_count = pwmFreqToTicks(FREQUENCY.toUser(configPage6.idleFreq));
  
  //Initialising comprises of setting the 2D tables with the relevant values from the config pages
  switch(configPage6.iacAlgorithm)
  {
    case IAC_ALGORITHM_NONE:       
      //Case 0 is no idle control ('None')
      break;

    case IAC_ALGORITHM_ONOFF:
      //Case 1 is on/off idle control
      if ((temperatureAddOffset(currentStatus.coolant)) < configPage6.iacFastTemp)
      {
        idle_pin.setPinHigh();
        idleOn = true;
      }
      break;

    case IAC_ALGORITHM_PWM_OL:
      //Case 2 is PWM open loop
      enableIdle();
      break;

    case IAC_ALGORITHM_PWM_OLCL:
      //Case 6 is PWM closed loop with open loop table used as feed forward
      configureIdlePID(configPage6, 
                        percentage(configPage2.iacCLminValue, idle_pwm_max_count<<2), 
                        percentage(configPage2.iacCLmaxValue, idle_pwm_max_count<<2), 
                        0);
      idleCounter = 0;
      break;

    case IAC_ALGORITHM_PWM_CL:
      //Case 3 is PWM closed loop
      configureIdlePID( configPage6, 
                        percentage(configPage2.iacCLminValue, idle_pwm_max_count<<2), 
                        percentage(configPage2.iacCLmaxValue, idle_pwm_max_count<<2),
                        table2D_getValue(&iacCrankDutyTable, temperatureAddOffset(currentStatus.coolant)));
      idleCounter = 0;
      break;

    case IAC_ALGORITHM_STEP_OL:
      //Case 2 is Stepper open loop
      iacStepTime_uS = configPage6.iacStepTime * 1000;
      iacCoolTime_uS = configPage9.iacCoolTime * 1000;

      if (forcehoming)
      {
        //Change between modes running make engine stall
        completedHomeSteps = 0;
        idleStepper.curIdleStep = 0;
        idleStepper.stepperStatus = SOFF;
      }

      configPage6.iacPWMrun = false; // just in case. This needs to be false with stepper idle
      break;

    case IAC_ALGORITHM_STEP_CL:
      //Case 5 is Stepper closed loop
      iacStepTime_uS = configPage6.iacStepTime * 1000;
      iacCoolTime_uS = configPage9.iacCoolTime * 1000;

      if (forcehoming)
      {
        //Change between modes running make engine stall
        completedHomeSteps = 0;
        idleStepper.curIdleStep = 0;
        idleStepper.stepperStatus = SOFF;
      }

      configureIdlePID(configPage6, 
                       (configPage2.iacCLminValue * 3)<<2, 
                       (configPage2.iacCLmaxValue * 3)<<2,
                       currentStatus.CLIdleTarget * 3);
      configPage6.iacPWMrun = false; // just in case. This needs to be false with stepper idle
      break;

    case IAC_ALGORITHM_STEP_OLCL:
      //Case 7 is Stepper closed loop with open loop table used as feed forward
      iacStepTime_uS = configPage6.iacStepTime * 1000;
      iacCoolTime_uS = configPage9.iacCoolTime * 1000;

      if (forcehoming)
      {
        //Change between modes running make engine stall
        completedHomeSteps = 0;
        idleStepper.curIdleStep = 0;
        idleStepper.stepperStatus = SOFF;
      }

      configureIdlePID(configPage6, 
                       (configPage2.iacCLminValue * 3)<<2,
                       (configPage2.iacCLmaxValue * 3)<<2, //Maximum number of steps; always less than home steps count.
                       0);
      configPage6.iacPWMrun = false; // just in case. This needs to be false with stepper idle
      break;

    default:
      //Well this just shouldn't happen
      break;
  }

  initialiseIdleUpOutput();

  idleInitComplete = configPage6.iacAlgorithm; //Sets which idle method was initialised
  currentStatus.idleLoad = 0;
}

/*
Checks whether a step is currently underway or whether the motor is in 'cooling' state (ie whether it's ready to begin another step or not)
Returns:
True: If a step is underway or motor is 'cooling'
False: If the motor is ready for another step
*/
static inline uint8_t checkForStepping(void)
{
  bool isStepping = false;
  unsigned int timeCheck;
  
  if( (idleStepper.stepperStatus == STEPPING) || (idleStepper.stepperStatus == COOLING) )
  {
    if (idleStepper.stepperStatus == STEPPING)
    {
      timeCheck = iacStepTime_uS;
    }
    else 
    {
      timeCheck = iacCoolTime_uS;
    }

    if( hasIntervalElapsed(micros(), idleStepper.stepStartTime, timeCheck) )
    {         
      if(idleStepper.stepperStatus == STEPPING)
      {
        //Means we're currently in a step, but it needs to be turned off
        digitalWrite(pinNumbers.pinStepperStep, LOW); //Turn off the step
        idleStepper.stepStartTime = micros();

	//Set status to COOLING. In next cycle, status will be set to SOFF and set stepper power OFF based on given settings
        idleStepper.stepperStatus = COOLING; //'Cooling' is the time the stepper needs to sit in LOW state before the next step can be made
                  
        isStepping = true;
      }
      else
      {
        //Means we're in COOLING status but have been in this state long enough. Go into off state
        idleStepper.stepperStatus = SOFF;
        if(configPage9.iacStepperPower == STEPPER_POWER_WHEN_ACTIVE) 
        { 
          //Disable the DRV8825, but only if we're at the final step in this cycle or within the hysteresis range. 
          if ( (idleStepper.curIdleStep >= (idleStepper.targetIdleStep - configPage6.iacStepHyster)) && (idleStepper.curIdleStep <= (idleStepper.targetIdleStep + configPage6.iacStepHyster))) //Hysteresis check
          { 
            digitalWrite(pinNumbers.pinStepperEnable, HIGH); 
          } 
        }
      }
    }
    else
    {
      //Means we're in a step, but it doesn't need to turn off yet. No further action at this time
      isStepping = true;
    }
  }
  return isStepping;
}

/*
Performs a step
*/
static inline void doStep(void)
{
  int16_t error = idleStepper.targetIdleStep - idleStepper.curIdleStep;
  if ( (error < -((int8_t)configPage6.iacStepHyster)) || (error > configPage6.iacStepHyster) ) //Hysteresis check
  {
    // the home position for a stepper is pintle fully seated, i.e. no airflow.
    if (error < 0)
    {
      // we are moving toward the home position (reducing air)
      digitalWrite(pinNumbers.pinStepperDir, STEPPER_LESS_AIR_DIRECTION() );
      idleStepper.curIdleStep--;
    }
    else
    {
      // we are moving away from the home position (adding air).
      digitalWrite(pinNumbers.pinStepperDir, STEPPER_MORE_AIR_DIRECTION() );
      idleStepper.curIdleStep++;
    }

    digitalWrite(pinNumbers.pinStepperEnable, LOW); //Enable the DRV8825
    digitalWrite(pinNumbers.pinStepperStep, HIGH);
    idleStepper.stepStartTime = micros();
    idleStepper.stepperStatus = STEPPING;
    idleOn = true;

    currentStatus.idleOn = true;
  }
  else
  {
    currentStatus.idleOn = false;
  }
}

static inline uint8_t calculateIdleLoad(const config9 &page9, const StepperIdle &idleState)
{
  if (IAC_STEPS.toUser(page9.iacMaxSteps) > (uint16_t)UINT8_MAX ) 
  { 
    return idleState.curIdleStep / 2; 
  }
  return idleState.curIdleStep;
}

/*
Clamps the target step count to the configured max steps (including any idle-up
adder, to prevent over-opening), updates the reported idleLoad and performs a step.
*/
static inline void updateIdleStepAndLoad(statuses &current, const config9 &page9, StepperIdle &idleState)
{
  //limit to the configured max steps. This must include any idle up adder, to prevent over-opening.
  idleState.targetIdleStep = clamp((uint16_t)idleState.targetIdleStep, (uint16_t)0U, IAC_STEPS.toUser(page9.iacMaxSteps));
  current.idleLoad = calculateIdleLoad(page9, idleState);
  doStep();
}

/*
Checks whether the stepper has been homed yet. If it hasn't, will handle the next step
Returns:
True: If the system has been homed. No other action is taken
False: If the motor has not yet been homed. Will also perform another homing step.
*/
static inline uint8_t isStepperHomed(void)
{
  bool isHomed = true; //As it's the most common scenario, default value is true
  if( completedHomeSteps < (configPage6.iacStepHome * 3) ) //Home steps are divided by 3 from TS
  {
    digitalWrite(pinNumbers.pinStepperDir, STEPPER_LESS_AIR_DIRECTION() ); //homing the stepper closes off the air bleed
    digitalWrite(pinNumbers.pinStepperEnable, LOW); //Enable the DRV8825
    digitalWrite(pinNumbers.pinStepperStep, HIGH);
    idleStepper.stepStartTime = micros();
    idleStepper.stepperStatus = STEPPING;
    completedHomeSteps++;
    idleOn = true;
    isHomed = false;
  }
  return isHomed;
}

void idleControl(void)
{
  if( idleInitComplete != configPage6.iacAlgorithm) { initialiseIdle(false); }
  if( (currentStatus.RPM > 0) || (configPage6.iacPWMrun == true) ) { enableIdle(); }

  //Check whether the idleUp is active
  if (configPage2.idleUpEnabled == true)
  {
    if (configPage2.idleUpPolarity == 0) { currentStatus.idleUpActive = !digitalRead(pinNumbers.pinIdleUp); } //Normal mode (ground switched)
    else { currentStatus.idleUpActive = digitalRead(pinNumbers.pinIdleUp); } //Inverted mode (5v activates idleUp)

    if (configPage2.idleUpOutputEnabled  == true)
    {
      if (currentStatus.idleUpActive == true)
      {
        digitalWrite(pinNumbers.pinIdleUpOutput, idleUpOutputHIGH);
        currentStatus.idleUpOutputActive = true;
      }
      else
      {
        digitalWrite(pinNumbers.pinIdleUpOutput, idleUpOutputLOW);
        currentStatus.idleUpOutputActive = false;
      }      
    }
  }
  else { currentStatus.idleUpActive = false; }

  bool PID_computed = false;
  switch(configPage6.iacAlgorithm)
  {
    case IAC_ALGORITHM_NONE:       //Case 0 is no idle control ('None')
      break;

    case IAC_ALGORITHM_ONOFF:      //Case 1 is on/off idle control
      if ( (temperatureAddOffset(currentStatus.coolant)) < configPage6.iacFastTemp) //All temps are offset by 40 degrees
      {
        idle_pin.setPinHigh();
        idleOn = true;
        currentStatus.idleOn = true;
		    currentStatus.idleLoad = 100;
      }
      else if (idleOn)
      {
        idle_pin.setPinLow();
        idleOn = false; 
        currentStatus.idleOn = false;
		    currentStatus.idleLoad = 0;
      }
      break;

    case IAC_ALGORITHM_PWM_OL:      //Case 2 is PWM open loop
      //Check for cranking pulsewidth
      if( currentStatus.rotationStatus==EngineRotationStatus::Cranking )
      {
        //Currently cranking. Use the cranking table
        currentStatus.idleLoad = table2D_getValue(&iacCrankDutyTable, temperatureAddOffset(currentStatus.coolant)); //All temps are offset by 40 degrees
        idleTaper = 0;
      }
      else if ( currentStatus.rotationStatus!=EngineRotationStatus::Running)
      {
        if( configPage6.iacPWMrun == true)
        {
          //Engine is not running or cranking, but the run before crank flag is set. Use the cranking table
          currentStatus.idleLoad = table2D_getValue(&iacCrankDutyTable, temperatureAddOffset(currentStatus.coolant)); //All temps are offset by 40 degrees
          idleTaper = 0;
        }
      }
      else
      {
        if ( idleTaper < configPage2.idleTaperTime )
        {
          //Tapering between cranking IAC value and running
          currentStatus.idleLoad = map(idleTaper, 0, configPage2.idleTaperTime,\
          table2D_getValue(&iacCrankDutyTable, temperatureAddOffset(currentStatus.coolant)),\
          table2D_getValue(&iacPWMTable, temperatureAddOffset(currentStatus.coolant)));
          if( BIT_CHECK(currentStatus.LOOP_TIMER, BIT_TIMER_10HZ) ) { idleTaper++; }
        }
        else
        {
          //Standard running
          currentStatus.idleLoad = table2D_getValue(&iacPWMTable, temperatureAddOffset(currentStatus.coolant)); //All temps are offset by 40 degrees
        }
        // Add air conditioning idle-up - we only do this if the engine is running (A/C should never engage with engine off).
        if(configPage15.airConIdleSteps>0 && currentStatus.acStatus.turningOn == true) { currentStatus.idleLoad += configPage15.airConIdleSteps; }
      }

      if(currentStatus.idleUpActive == true) { currentStatus.idleLoad += configPage2.idleUpAdder; } //Add Idle Up amount if active
      
      if( currentStatus.idleLoad > 100 ) { currentStatus.idleLoad = 100; } //Safety Check
      idle_pwm_target_value = percentage(currentStatus.idleLoad, idle_pwm_max_count);
      
      break;

    case IAC_ALGORITHM_PWM_CL:    //Case 3 is PWM closed loop
        //No cranking specific value for closed loop (yet?)
      if( currentStatus.rotationStatus==EngineRotationStatus::Cranking )
      {
        //Currently cranking. Use the cranking table
        currentStatus.idleLoad = table2D_getValue(&iacCrankDutyTable, temperatureAddOffset(currentStatus.coolant)); //All temps are offset by 40 degrees
        idle_pwm_target_value = percentage(currentStatus.idleLoad, idle_pwm_max_count);
        idle_pid_target_value = idle_pwm_target_value << 2; //Resolution increased
        idlePID.reset(currentStatus.RPM); //Update output to smooth transition
      }
      else if ( currentStatus.rotationStatus!=EngineRotationStatus::Running)
      {
        if( configPage6.iacPWMrun == true)
        {
          //Engine is not running or cranking, but the run before crank flag is set. Use the cranking table
          currentStatus.idleLoad = table2D_getValue(&iacCrankDutyTable, temperatureAddOffset(currentStatus.coolant)); //All temps are offset by 40 degrees
          idle_pwm_target_value = percentage(currentStatus.idleLoad, idle_pwm_max_count);
        }
      }
      else
      {
        idle_cl_target_rpm = (uint16_t)currentStatus.CLIdleTarget * 10; //Multiply the byte target value back out by 10
        if( BIT_CHECK(currentStatus.LOOP_TIMER, BIT_TIMER_1HZ) ) { setIdlePidTunings(configPage6); } //Re-read the PID settings once per second
        
        const uint8_t dashpotAdder = getIdleDashpotAdderPercent();
        PID_computed = idlePID.compute(millis(), currentStatus.RPM, &idle_pid_target_value);
        long TEMP_idle_pwm_target_value;
        if(PID_computed == true)
        {
          TEMP_idle_pwm_target_value = idle_pid_target_value;
          
          // Add an offset to the duty cycle, outside of the closed loop. When tuned correctly, the extra load from
          // the air conditioning should exactly cancel this out and the PID loop will be relatively unaffected.
          if(configPage15.airConIdleSteps>0 && currentStatus.acStatus.turningOn == true)
          {
            // Add air conditioning idle-up
            // We are adding percentage steps, but the loop doesn't operate in percentage steps - it works in PWM count
            TEMP_idle_pwm_target_value += percentage(configPage15.airConIdleSteps, idle_pwm_max_count<<2);
            if(TEMP_idle_pwm_target_value > (idle_pwm_max_count<<2)) { TEMP_idle_pwm_target_value = (idle_pwm_max_count<<2); }
          }

          // Fixed this by putting it here, however I have not tested it. It used to be after the calculation of idle_pwm_target_value, meaning the percentage would update in currentStatus, but the idle would not actually increase.
          if(currentStatus.idleUpActive == true)
          { 
            // Add Idle Up amount if active
            // Again, we use configPage15.airConIdleSteps * idle_pwm_max_count / 100 because we are adding percentage steps, but the loop doesn't operate in percentage steps - it works in PWM count
            TEMP_idle_pwm_target_value += percentage(configPage2.idleUpAdder, idle_pwm_max_count<<2);
            if(TEMP_idle_pwm_target_value > (idle_pwm_max_count<<2)) { TEMP_idle_pwm_target_value = (idle_pwm_max_count<<2); }
          }

          // Add dashpot/follower duty after the closed-loop PID and other feed-forward
          // terms. It is intentionally outside the PID so it can catch RPM quickly
          // during throttle return without winding the integral term.
          if (dashpotAdder > 0U)
          {
            TEMP_idle_pwm_target_value += percentage(dashpotAdder, idle_pwm_max_count<<2);
            if(TEMP_idle_pwm_target_value > (idle_pwm_max_count<<2)) { TEMP_idle_pwm_target_value = (idle_pwm_max_count<<2); }
          }

          // Now assign the real PWM value
          idle_pwm_target_value = TEMP_idle_pwm_target_value>>2; //increased resolution
          currentStatus.idleLoad = fast_div32_16((uint32_t)(idle_pwm_target_value * 100UL), idle_pwm_max_count);
        }
        idleCounter++;
      }
      break;


    case IAC_ALGORITHM_PWM_OLCL: //case 6 is PWM Open Loop table as feedforward term plus closed loop. 
      //No cranking specific value for closed loop (yet?)
      if( currentStatus.rotationStatus==EngineRotationStatus::Cranking )
      {
        //Currently cranking. Use the cranking table
        currentStatus.idleLoad = table2D_getValue(&iacCrankDutyTable, temperatureAddOffset(currentStatus.coolant)); //All temps are offset by 40 degrees
        idle_pwm_target_value = percentage(currentStatus.idleLoad, idle_pwm_max_count);
        idle_pid_target_value = idle_pwm_target_value << 2; //Resolution increased
        idlePID.reset(currentStatus.RPM); //Update output to smooth transition
      }
      else if ( currentStatus.rotationStatus!=EngineRotationStatus::Running)
      {
        if( configPage6.iacPWMrun == true)
        {
          //Engine is not running or cranking, but the run before crank flag is set. Use the cranking table
          currentStatus.idleLoad = table2D_getValue(&iacCrankDutyTable, temperatureAddOffset(currentStatus.coolant)); //All temps are offset by 40 degrees
          idle_pwm_target_value = percentage(currentStatus.idleLoad, idle_pwm_max_count);
        }
      }
      else
      {
        //Read the OL table as feedforward term
        FeedForwardTerm = percentage(table2D_getValue(&iacPWMTable, temperatureAddOffset(currentStatus.coolant)), idle_pwm_max_count<<2); //All temps are offset by 40 degrees
        
        // Add an offset to the feed forward term. When tuned correctly, the extra load from the air conditioning
        // should exactly cancel this out and the PID loop will be relatively unaffected.
        if(configPage15.airConIdleSteps>0 && currentStatus.acStatus.turningOn == true)
        {
          // Add air conditioning idle-up
          // We are adding percentage steps, but the loop doesn't operate in percentage steps - it works in PWM count <<2 (PWM count * 4)
          FeedForwardTerm += percentage(configPage15.airConIdleSteps, (idle_pwm_max_count<<2));
          if(FeedForwardTerm > (idle_pwm_max_count<<2)) { FeedForwardTerm = (idle_pwm_max_count<<2); }
        }
        
        // v30.7: A/C relay idle-up is deliberately NOT included in the PID
        // feed-forward. The final PWM gets this offset *after* the PID and
        // VSS/dashpot handover, so negative PID trim cannot cancel it.

        idle_cl_target_rpm = (uint16_t)currentStatus.CLIdleTarget * 10U; //Multiply the byte target value back out by 10
        if( BIT_CHECK(currentStatus.LOOP_TIMER, BIT_TIMER_1HZ) ) { setIdlePidTunings(configPage6); } //Re-read the PID settings once per second
        // v27: Do not repeatedly reset the idle integral merely because RPM is
        // above the idle target while the throttle is closed. That prevented the
        // closed-loop controller from learning a negative correction while the
        // dashpot was catching the return to idle, which could leave the engine
        // hanging above target. Reset the integral only while the throttle is
        // actually open above the configured idle TPS threshold.
        if(currentStatus.TPS > configPage2.iacTPSlimit)
        {
          idlePID.resetIntegeral();
        }
        
        // Dashpot/follower is a temporary feed-forward airflow term. The PID still
        // trims around it, while the RPM taper prevents a hanging idle near target.
        const uint8_t dashpotAdder = getIdleDashpotAdderPercent();
        if (dashpotAdder > 0U)
        {
          FeedForwardTerm += percentage(dashpotAdder, (idle_pwm_max_count<<2));
          if(FeedForwardTerm > (idle_pwm_max_count<<2)) { FeedForwardTerm = (idle_pwm_max_count<<2); }
        }

        // v29 VSS idle entry:
        // Above the configured vehicle-speed threshold, use the normal open-loop
        // feed-forward + dashpot/A-C/idle-up airflow but do not let the idle PID
        // chase RPM. This prevents closed-loop idle corrections while the car is
        // still rolling. Once VSS falls to/below the threshold, closed-loop
        // control resumes normally.
        const bool idleVssEntryBlocked =
            (configPage15.idleVssEntryEnabled != 0U)
            && (configPage2.vssMode != VSS_MODE_OFF)
            && (currentStatus.vss > configPage15.idleVssEntryKph);

        if (idleVssEntryBlocked)
        {
          idlePID.resetIntegeral();
          idle_pid_target_value = FeedForwardTerm; // PID off while VSS blocked

        }
        else
        {
          idlePID.setFeedForwardTerm(FeedForwardTerm);
          PID_computed = idlePID.compute(millis(), currentStatus.RPM, &idle_pid_target_value);

          // Output is assembled below from the latest PID result.
        }
        // Assemble final PWM on every loop, even between PID sample intervals.
        // This also makes relay idle-up respond immediately when the input changes.
        int32_t finalPWMx4 = idle_pid_target_value;
        if (currentStatus.idleUpActive)
        {
          finalPWMx4 += percentage(configPage2.idleUpAdder, idle_pwm_max_count << 2);

          // Optional A/C idle catch floor. Near idle with a closed throttle, do
          // not command less than (warm OL base + active A/C duty). The legacy
          // PID is free to command more; this is only a lower bound.
          if (configPage15.idleAcDutyFloor != 0U
              && currentStatus.TPS <= configPage2.iacTPSlimit
              && currentStatus.RPM <= (uint16_t)(idle_cl_target_rpm + 250U))
          {
            const uint16_t basePercent = table2D_getValue(&iacPWMTable, temperatureAddOffset(currentStatus.coolant));
            const uint16_t floorPercent = (basePercent + configPage2.idleUpAdder > 100U)
                ? 100U : (basePercent + configPage2.idleUpAdder);
            const int32_t floorPWMx4 = percentage(floorPercent, idle_pwm_max_count << 2);
            if (finalPWMx4 < floorPWMx4) { finalPWMx4 = floorPWMx4; }
          }
        }
        if (finalPWMx4 < 0) { finalPWMx4 = 0; }
        if (finalPWMx4 > (int32_t)(idle_pwm_max_count << 2)) { finalPWMx4 = idle_pwm_max_count << 2; }
        idle_pwm_target_value = (uint16_t)(finalPWMx4 >> 2);
        currentStatus.idleLoad = ((unsigned long)(idle_pwm_target_value * 100UL) / idle_pwm_max_count);
        idleCounter++;
      }
        
    break;


    case IAC_ALGORITHM_STEP_OL:    //Case 4 is open loop stepper control
      //First thing to check is whether there is currently a step going on and if so, whether it needs to be turned off
      if( (checkForStepping() == false) && (isStepperHomed() == true) ) //Check that homing is complete and that there's not currently a step already taking place. MUST BE IN THIS ORDER!
      {
        //Check for cranking pulsewidth
        if( currentStatus.rotationStatus!=EngineRotationStatus::Running ) //If ain't running it means off or cranking
        {
          //Currently cranking. Use the cranking table
          idleStepper.targetIdleStep = table2D_getValue(&iacCrankStepsTable, temperatureAddOffset(currentStatus.coolant)) * 3; //All temps are offset by 40 degrees. Step counts are divided by 3 in TS. Multiply back out here
          if(currentStatus.idleUpActive == true) { idleStepper.targetIdleStep += configPage2.idleUpAdder; } //Add Idle Up amount if active
          idleTaper = 0;
        }
        else
        {
          //Standard running
          if (BIT_CHECK(currentStatus.LOOP_TIMER, BIT_TIMER_10HZ) && (currentStatus.RPM > 0))
          {
            if ( idleTaper < configPage2.idleTaperTime )
            {
              //Tapering between cranking IAC value and running
              idleStepper.targetIdleStep = map(idleTaper, 0, configPage2.idleTaperTime,\
              table2D_getValue(&iacCrankStepsTable, temperatureAddOffset(currentStatus.coolant)) * 3,\
              table2D_getValue(&iacStepTable, temperatureAddOffset(currentStatus.coolant)) * 3);
              if( BIT_CHECK(currentStatus.LOOP_TIMER, BIT_TIMER_10HZ) ) { idleTaper++; }
            }
            else
            {
              //Standard running
              idleStepper.targetIdleStep = table2D_getValue(&iacStepTable, temperatureAddOffset(currentStatus.coolant)) * 3; //All temps are offset by 40 degrees. Step counts are divided by 3 in TS. Multiply back out here
            }
            if(currentStatus.idleUpActive == true) { idleStepper.targetIdleStep += configPage2.idleUpAdder; } //Add Idle Up amount if active
            
            // Add air conditioning idle-up - we only do this if the engine is running (A/C should never engage with engine off).
            if(configPage15.airConIdleSteps>0 && currentStatus.acStatus.turningOn == true) { idleStepper.targetIdleStep += configPage15.airConIdleSteps; }
            
            iacStepTime_uS = configPage6.iacStepTime * 1000;
            iacCoolTime_uS = configPage9.iacCoolTime * 1000;
          }
        }
        updateIdleStepAndLoad(currentStatus, configPage9, idleStepper);
      }
      break;

    case IAC_ALGORITHM_STEP_OLCL:  //Case 7 is closed+open loop stepper control
    case IAC_ALGORITHM_STEP_CL:    //Case 5 is closed loop stepper control
      //First thing to check is whether there is currently a step going on and if so, whether it needs to be turned off
      if( (checkForStepping() == false) && (isStepperHomed() == true) ) //Check that homing is complete and that there's not currently a step already taking place. MUST BE IN THIS ORDER!
      {
        if( currentStatus.rotationStatus!=EngineRotationStatus::Running ) //If ain't running it means off or cranking
        {
          //Currently cranking. Use the cranking table
          idleStepper.targetIdleStep = table2D_getValue(&iacCrankStepsTable, temperatureAddOffset(currentStatus.coolant)) * 3; //All temps are offset by 40 degrees. Step counts are divided by 3 in TS. Multiply back out here
          //Note: Idle Up amount is added to targetIdleStep after this if/else block, common to all engine states. Adding it here as well would apply it twice.

          //limit to the configured max steps. This must include any idle up adder, to prevent over-opening.
          if (idleStepper.targetIdleStep > (configPage9.iacMaxSteps * 3) )
          {
            idleStepper.targetIdleStep = configPage9.iacMaxSteps * 3;
          }
          
          idleTaper = 0;
          idle_pid_target_value = idleStepper.targetIdleStep << 2; //Resolution increased
          idlePID.resetIntegeral();
          FeedForwardTerm = idle_pid_target_value;
        }
        else 
        {
          if( BIT_CHECK(currentStatus.LOOP_TIMER, BIT_TIMER_10HZ) )
          {
            idle_cl_target_rpm = (uint16_t)currentStatus.CLIdleTarget * 10; //Multiply the byte target value back out by 10
            if( idleTaper < configPage2.idleTaperTime )
            {
              uint16_t minValue = table2D_getValue(&iacCrankStepsTable, temperatureAddOffset(currentStatus.coolant)) * 3;
              if( idle_pid_target_value < minValue<<2 ) { idle_pid_target_value = minValue<<2; }
              uint16_t maxValue = idle_pid_target_value>>2;
              if( configPage6.iacAlgorithm == IAC_ALGORITHM_STEP_OLCL ) { maxValue = table2D_getValue(&iacStepTable, temperatureAddOffset(currentStatus.coolant)) * 3; }

              //Tapering between cranking IAC value and running
              FeedForwardTerm = map(idleTaper, 0, configPage2.idleTaperTime, minValue, maxValue)<<2;
              idleTaper++;
              idle_pid_target_value = FeedForwardTerm;
            }
            else if (configPage6.iacAlgorithm == IAC_ALGORITHM_STEP_OLCL)
            {
              //Standard running
              FeedForwardTerm = (table2D_getValue(&iacStepTable, temperatureAddOffset(currentStatus.coolant)) * 3)<<2; //All temps are offset by 40 degrees. Step counts are divided by 3 in TS. Multiply back out here
              //reset integral to zero when TPS is bigger than set value in TS (opening throttle so not idle anymore). OR when RPM higher than Idle Target + RPM Hysteresis (coming back from high rpm with throttle closed) 
              if (((currentStatus.RPM - idle_cl_target_rpm) > configPage2.iacRPMlimitHysteresis*10) || (currentStatus.TPS > configPage2.iacTPSlimit) || lastDFCOValue )
              {
                idlePID.resetIntegeral();
              }
            }
            else { FeedForwardTerm = idle_pid_target_value; }
          }

          idlePID.setFeedForwardTerm(FeedForwardTerm);
          PID_computed = idlePID.compute(millis(), currentStatus.RPM, &idle_pid_target_value);

          //If DFCO conditions are met keep output from changing
          if( (currentStatus.TPS > configPage2.iacTPSlimit) || lastDFCOValue
          || ((configPage6.iacAlgorithm == IAC_ALGORITHM_STEP_OLCL) && (idleTaper < configPage2.idleTaperTime)) )
          {
            idle_pid_target_value = FeedForwardTerm;
          }
          idleStepper.targetIdleStep = idle_pid_target_value>>2; //Increase resolution

          // Add air conditioning idle-up - we only do this if the engine is running (A/C should never engage with engine off).
          if(configPage15.airConIdleSteps>0 && currentStatus.acStatus.turningOn == true) { idleStepper.targetIdleStep += configPage15.airConIdleSteps; }
        }
        
        if(currentStatus.idleUpActive == true) { idleStepper.targetIdleStep += configPage2.idleUpAdder; } //Add Idle Up amount if active
        
        updateIdleStepAndLoad(currentStatus, configPage9, idleStepper);
      }
      if (BIT_CHECK(currentStatus.LOOP_TIMER, BIT_TIMER_1HZ)) //Use timer flag instead idle count
      {
        //This only needs to be run very infrequently, once per second
        setIdlePidTunings(configPage6);
        iacStepTime_uS = configPage6.iacStepTime * 1000;
        iacCoolTime_uS = configPage9.iacCoolTime * 1000;
      }
      break;

    default:
      //There really should be a valid idle type
      break;
  }
  lastDFCOValue = currentStatus.isDFCOActive;

  // v29 idle stall saver. This is an emergency airflow floor layered after the
  // normal PWM closed-loop calculation. v30.6 optionally smooths the handover
  // back to normal idle control: once rescue is no longer required, the last
  // rescue duty is held briefly and then decayed as an absolute duty floor.
  // This prevents a one-loop drop from (for example) 50% rescue duty back to
  // 34% normal duty, which can make a loaded engine fall straight through idle
  // and repeatedly retrigger the saver.
  const bool stallSaverEligible =
      (configPage15.idleStallSaverEnabled != 0U)
      && currentStatus.rotationStatus == EngineRotationStatus::Running
      && (configPage6.iacAlgorithm == IAC_ALGORITHM_PWM_CL
          || configPage6.iacAlgorithm == IAC_ALGORITHM_PWM_OLCL)
      && currentStatus.TPS <= configPage15.idleStallSaverMaxTPS;

  if (stallSaverEligible)
  {
    const uint16_t targetRpm = (uint16_t)currentStatus.CLIdleTarget * 10U;
    const uint16_t startDrop = (uint16_t)configPage15.idleStallSaverStartDiv10 * 10U;
    uint16_t fullDrop = (uint16_t)configPage15.idleStallSaverFullDiv10 * 10U;
    if (fullDrop <= startDrop) { fullDrop = startDrop + 10U; }

    const uint8_t normalDuty = currentStatus.idleLoad;
    bool rescueRequired = false;
    uint8_t commandedDuty = normalDuty;

    if (currentStatus.RPM < targetRpm)
    {
      const uint16_t rpmDeficit = targetRpm - currentStatus.RPM;
      if (rpmDeficit > startDrop)
      {
        const uint8_t rescueDuty = (configPage15.idleStallSaverDuty > 100U)
                                 ? 100U
                                 : configPage15.idleStallSaverDuty;

        if (rescueDuty > normalDuty)
        {
          rescueRequired = true;
          commandedDuty = rescueDuty;
          if (rpmDeficit < fullDrop)
          {
            const uint16_t range = fullDrop - startDrop;
            const uint16_t intoRange = rpmDeficit - startDrop;
            const uint16_t dutyRange = rescueDuty - normalDuty;
            commandedDuty = normalDuty
                          + (uint8_t)(((uint32_t)dutyRange * intoRange + (range / 2U)) / range);
          }
        }
      }
    }

    if (rescueRequired)
    {
      // A new rescue event cancels any previous release ramp. Remember both the
      // actual rescue duty and the underlying normal duty so the subsequent
      // release can taper only the extra airflow that stall saver supplied.
      idleStallSaverRescuing = true;
      idleStallSaverReleaseActive = false;
      idleStallSaverReleaseStartDuty = commandedDuty;
      idleStallSaverReleaseBaseDuty = normalDuty;

      if (commandedDuty > currentStatus.idleLoad)
      {
        currentStatus.idleLoad = commandedDuty;
        idle_pwm_target_value = percentage(currentStatus.idleLoad, idle_pwm_max_count);
      }
    }
    else if (configPage15.idleStallSaverSmoothRelease != 0U)
    {
      if (idleStallSaverRescuing)
      {
        // Rescue has just cleared. Start the configured handover timer from the
        // last rescue level. The floor is absolute, so PID/feed-forward can still
        // command more duty if the engine genuinely needs it.
        idleStallSaverRescuing = false;
        idleStallSaverReleaseActive = true;
        idleStallSaverReleaseStartTime = millis();
      }

      if (idleStallSaverReleaseActive)
      {
        const uint16_t holdMs = getIdleStallSaverHoldMs();
        const uint16_t decayMs = getIdleStallSaverDecayMs();
        const uint32_t elapsed = millis() - idleStallSaverReleaseStartTime;
        uint8_t releaseFloor = idleStallSaverReleaseBaseDuty;

        if (elapsed < holdMs)
        {
          releaseFloor = idleStallSaverReleaseStartDuty;
        }
        else
        {
          const uint32_t decayElapsed = elapsed - holdMs;
          if (decayElapsed >= decayMs)
          {
            idleStallSaverReleaseActive = false;
          }
          else
          {
            const uint8_t extraStart = (idleStallSaverReleaseStartDuty > idleStallSaverReleaseBaseDuty)
                                     ? (idleStallSaverReleaseStartDuty - idleStallSaverReleaseBaseDuty)
                                     : 0U;
            const uint8_t extraNow = (uint8_t)(((uint32_t)extraStart * (decayMs - decayElapsed)) / decayMs);
            releaseFloor = idleStallSaverReleaseBaseDuty + extraNow;
          }
        }

        if (idleStallSaverReleaseActive && releaseFloor > currentStatus.idleLoad)
        {
          currentStatus.idleLoad = releaseFloor;
          idle_pwm_target_value = percentage(currentStatus.idleLoad, idle_pwm_max_count);
        }
      }
    }
    else
    {
      // Preserve legacy behaviour exactly when smooth release is disabled.
      resetIdleStallSaverRelease();
    }
  }
  else
  {
    resetIdleStallSaverRelease();
  }

  // Normal rotational-idle PWM air override. While rotational idle is active the
  // configured valve duty is held fixed; RPM is governed by progressive cylinder
  // cuts in engineProtection.cpp. Overheat protection
  // below is evaluated afterwards and therefore retains priority if both are active.
  bool normalRotIdleEligible = false;
  if (configPage15.rotationalIdleMode != 0U &&
      currentStatus.rotationStatus == EngineRotationStatus::Running &&
      currentStatus.TPS <= configPage15.rotationalIdleMaxTPS)
  {
    const bool cltActive = currentStatus.coolant >= temperatureRemoveOffset(configPage15.rotationalIdleMinCLT);
    bool switchActive = false;
    if (configPage15.rotationalIdleMode >= 2U && rotationalIdleInputPin != NOT_A_PIN)
    {
      const bool high = digitalRead(rotationalIdleInputPin) != 0;
      switchActive = configPage15.rotationalIdlePolarity ? high : !high;
    }

    switch (configPage15.rotationalIdleMode)
    {
      case 1: normalRotIdleEligible = cltActive; break;
      case 2: normalRotIdleEligible = switchActive; break;
      case 3: normalRotIdleEligible = cltActive || switchActive; break;
      default: break;
    }
  }

  // RPM entry/exit hysteresis keeps the fixed RI valve duty out of normal
  // overrun. This is intentionally mirrored in engineProtection.cpp so the
  // airflow override and rotating cut enable/disable together.
  static bool normalRotIdleRpmLatched = false;
  const uint16_t normalRiEndRPM = RPM_COARSE.toUser(configPage15.rotationalIdleMaxRPMdiv100);
  const uint16_t normalRiEntryRPM = (configPage15.rotationalIdleEntryRPM != 0U)
    ? configPage15.rotationalIdleEntryRPM
    : (uint16_t)(normalRiEndRPM + 300U);
  uint16_t normalRiExitRPM = (configPage15.rotationalIdleExitRPM != 0U)
    ? configPage15.rotationalIdleExitRPM
    : (uint16_t)(normalRiEntryRPM + 200U);
  if (normalRiExitRPM <= normalRiEntryRPM) { normalRiExitRPM = normalRiEntryRPM + 100U; }

  if (!normalRotIdleEligible || currentStatus.rotationStatus != EngineRotationStatus::Running)
  {
    normalRotIdleRpmLatched = false;
  }
  else if (!normalRotIdleRpmLatched && currentStatus.RPM <= normalRiEntryRPM)
  {
    normalRotIdleRpmLatched = true;
  }
  else if (normalRotIdleRpmLatched && currentStatus.RPM >= normalRiExitRPM)
  {
    normalRotIdleRpmLatched = false;
  }

  const bool normalRotIdleActive = normalRotIdleEligible && normalRotIdleRpmLatched;

  if (normalRotIdleActive && isPwmIac(configPage6))
  {
    currentStatus.idleLoad = (configPage15.rotationalIdleIAC > 100U) ? 100U : configPage15.rotationalIdleIAC;
    idle_pwm_target_value = percentage(currentStatus.idleLoad, idle_pwm_max_count);
  }

  // Overheat air-pump mode: hold the configured IAC duty for the complete
  // latched low-TPS overheat condition. RPM only governs cylinder-cut severity in
  // engineProtection.cpp; it must not switch the airflow off above the protection
  // ceiling. Limited to PWM IAC; no throttle/stepper override is added.
  static bool overheatIacLatched = false;
  const int16_t overheatIacOnCLT = temperatureRemoveOffset(configPage15.overheatAirPumpCLT);
  const int16_t overheatIacOffCLT = overheatIacOnCLT - configPage15.overheatAirPumpHysteresis;
  if (!configPage15.overheatAirPumpEnabled) { overheatIacLatched = false; }
  else if (!overheatIacLatched && currentStatus.coolant >= overheatIacOnCLT) { overheatIacLatched = true; }
  else if (overheatIacLatched && currentStatus.coolant <= overheatIacOffCLT) { overheatIacLatched = false; }

  if (overheatIacLatched && isPwmIac(configPage6) &&
      currentStatus.rotationStatus == EngineRotationStatus::Running &&
      currentStatus.TPS <= configPage15.overheatAirPumpMaxTPS)
  {
    currentStatus.idleLoad = (configPage15.overheatAirPumpIAC > 100U) ? 100U : configPage15.overheatAirPumpIAC;
    idle_pwm_target_value = percentage(currentStatus.idleLoad, idle_pwm_max_count);
  }

  //Check for 100% and 0% DC on PWM idle
  if (isPwmIac(configPage6))
  {
    if(currentStatus.idleLoad >= 100)
    {
      currentStatus.idleOn = true;
      IDLE_TIMER_DISABLE();
      if (configPage6.iacPWMdir == 0)
      {
        //Normal direction
        idle_pin.setPinHigh();  // Switch pin high
        if(configPage6.iacChannels == 1) { idle2_pin.setPinLow(); } //If 2 idle channels are in use, flip idle2 to be the opposite of idle1
      }
      else
      {
        //Reversed direction
        idle_pin.setPinLow();  // Switch pin to low
        if(configPage6.iacChannels == 1) { idle2_pin.setPinHigh(); } //If 2 idle channels are in use, flip idle2 to be the opposite of idle1
      }
    }
    else if (currentStatus.idleLoad == 0)
    {
      disableIdle();
    }
    else
    {
      currentStatus.idleOn = true;
      IDLE_TIMER_ENABLE();
    }
  }
}


//This function simply turns off the idle PWM and sets the pin low
void disableIdle(void)
{
  if( (configPage6.iacAlgorithm == IAC_ALGORITHM_PWM_CL) || (configPage6.iacAlgorithm == IAC_ALGORITHM_PWM_OL) )
  {
    IDLE_TIMER_DISABLE();
    if (configPage6.iacPWMdir == 0)
    {
      //Normal direction
      idle_pin.setPinLow();  // Switch pin to low
      if(configPage6.iacChannels == 1) { idle2_pin.setPinHigh(); } //If 2 idle channels are in use, flip idle2 to be the opposite of idle1
    }
    else
    {
      //Reversed direction
      idle_pin.setPinHigh();  // Switch pin high
      if(configPage6.iacChannels == 1) { idle2_pin.setPinLow(); } //If 2 idle channels are in use, flip idle2 to be the opposite of idle1
    }
  }
  else if( isStepperIac(configPage6) )
  {
    //Only disable the stepper motor if homing is completed
    if( (checkForStepping() == false) && (isStepperHomed() == true) )
    {
        /* for open loop stepper we should just move to the cranking position when
           disabling idle, since the only time this function is called in this scenario
           is if the engine stops.
        */
        idleStepper.targetIdleStep = table2D_getValue(&iacCrankStepsTable, temperatureAddOffset(currentStatus.coolant)) * 3; //All temps are offset by 40 degrees. Step counts are divided by 3 in TS. Multiply back out here
        if(currentStatus.idleUpActive == true) { idleStepper.targetIdleStep += configPage2.idleUpAdder; } //Add Idle Up amount if active?

        //limit to the configured max steps. This must include any idle up adder, to prevent over-opening.
        if (idleStepper.targetIdleStep > (configPage9.iacMaxSteps * 3) )
        {
          idleStepper.targetIdleStep = configPage9.iacMaxSteps * 3;
        }
        idle_pid_target_value = idleStepper.targetIdleStep<<2;
    }
  }
  currentStatus.idleOn = false;
  currentStatus.idleLoad = 0;
}

void idleInterrupt(void)
{
  if (idle_pwm_state)
  {
    if (configPage6.iacPWMdir == 0)
    {
      //Normal direction
      #if defined (CORE_TEENSY41) //PIT TIMERS count down and have opposite effect on PWM
      idle_pin.setPinHigh();
      if(configPage6.iacChannels == 1) { idle2_pin.setPinLow(); }
      #else
      idle_pin.setPinLow();  // Switch pin to low (1 pin mode)
      if(configPage6.iacChannels == 1) { idle2_pin.setPinHigh(); } //If 2 idle channels are in use, flip idle2 to be the opposite of idle1
      #endif
    }
    else
    {
      //Reversed direction
      #if defined (CORE_TEENSY41) //PIT TIMERS count down and have opposite effect on PWM
      idle_pin.setPinLow();
      if(configPage6.iacChannels == 1) { idle2_pin.setPinHigh(); }
      #else
      idle_pin.setPinHigh();  // Switch pin high
      if(configPage6.iacChannels == 1) { idle2_pin.setPinLow(); } //If 2 idle channels are in use, flip idle2 to be the opposite of idle1
      #endif
    }
    SET_COMPARE(IDLE_COMPARE, IDLE_COUNTER + (idle_pwm_max_count - idle_pwm_cur_value) );
    idle_pwm_state = false;
  }
  else
  {
    if (configPage6.iacPWMdir == 0)
    {
      //Normal direction
      #if defined (CORE_TEENSY41) //PIT TIMERS count down and have opposite effect on PWM
      idle_pin.setPinLow();
      if(configPage6.iacChannels == 1) { idle2_pin.setPinHigh(); }
      #else
      idle_pin.setPinHigh();  // Switch pin high
      if(configPage6.iacChannels == 1) { idle2_pin.setPinLow(); } //If 2 idle channels are in use, flip idle2 to be the opposite of idle1
      #endif
    }
    else
    {
      //Reversed direction
      #if defined (CORE_TEENSY41) //PIT TIMERS count down and have opposite effect on PWM
      idle_pin.setPinHigh();
      if(configPage6.iacChannels == 1) { idle2_pin.setPinLow(); }
      #else
      idle_pin.setPinLow();  // Switch pin to low (1 pin mode)
      if(configPage6.iacChannels == 1) { idle2_pin.setPinHigh(); } //If 2 idle channels are in use, flip idle2 to be the opposite of idle1
      #endif
    }
    SET_COMPARE(IDLE_COMPARE, IDLE_COUNTER + idle_pwm_target_value);
    idle_pwm_cur_value = idle_pwm_target_value;
    idle_pwm_state = true;
  }
}
