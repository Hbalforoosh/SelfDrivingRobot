#include <Arduino.h>

#include "config.h"
#include "motors.h"
#include "missions.h"
#include "controllers.h"
#include "sensors.h"
//------ Mission State ------//
bool tunnelExitMode = false;
bool parkingMode = false;
bool tunnelMode = false;
bool parkingStopStarted = false;
unsigned long parkingStopTimer = 0;
//------Child Mission State------//
bool childMode = false;

bool childStopping = false;
bool childStarting = false;

unsigned long childStopTimer = 0;
unsigned long childStartTimer = 0;
unsigned long childBeepTimer = 0;

int childBeepCount = 0;

//------Start Mission Child Cross------//
void startChildCrossing()
{
  childStopping = true;
  childStarting = false;

  childStopTimer = millis();
  childBeepTimer = millis() - 800;

  childBeepCount = 0;

  childMode = false;
  
  setMotorSpeed(0, 0);

  //if (DEBUG_SERIAL)
  //{
    //Serial.println(">>> Child Mission Start <<<");
  //}
}

//------Finish Child Crossing------//
void finishChildCrossing()
{
  childMode = false;
  childStopping = false;
  childStarting = false;

  //------Turn Off Child Indicators------//
  digitalWrite(YELLOW_LED, LOW);
  noTone(BUZZER);

  //------Reset Child Controller------//
  childBeepCount = 0;

  //------Smooth Handoff To Normal Line Tracking------//
  startPostChildRamp();

  //if (DEBUG_SERIAL)
  //{
    //Serial.println(">>> CHILD CROSSING FINISHED <<<");
    //Serial.println(">>> HANDING CONTROL TO LINE TRACKING <<<");
  //}
}

//------Stop & Beep Control------//
void childStopControl()
{
  unsigned long now = millis();

  //------LED Blinking------//
  if ((now / 250) % 2 == 0)
  {
    digitalWrite(YELLOW_LED, HIGH);
  }
  else
  {
    digitalWrite(YELLOW_LED, LOW);
  }

  //------Three Beeps------//
  if (
    childBeepCount < 3 &&
    now - childBeepTimer >= CHILD_BEEP_INTERVAL
  )
  {
    tone(BUZZER, 2000, 150);
    childBeepCount++;
    childBeepTimer = now;

    //if (DEBUG_SERIAL)
    //{
      //Serial.print("Child Beep: ");
      //Serial.println(childBeepCount);
    //}
  }

  //------Keep Robot Stopped------//
  setMotorSpeed(0, 0);
  
  //------Stop Finished------//
  if (now - childStopTimer >= CHILD_STOP_TIME)
  {
    childStopping = false;
    childStarting = true;

    childStartTimer = now;

    childMode = true;
    
    //------Clean Start For Child Crossing------//
    resetLineController(0);
    //if (DEBUG_SERIAL)
    //{
      //Serial.println(">>> Child Crossing Start Moving <<<");
    //}
  }
}

//------Soft Start PWM In Child Crossing------//
void childStartControl()
{
  unsigned long now = millis();
  unsigned long elapsed = now - childStartTimer;

  //==================================================
  // SOFT START
  //==================================================

  if (elapsed < CHILD_START_RAMP_TIME)
  {
    int rampSpeed = map(
      elapsed,
      0,
      CHILD_START_RAMP_TIME,
      0,
      CHILD_SPEED
    );

    setLineControllerSpeed(rampSpeed);
    applyLineControllerOutput();

    return;
  }

  //==================================================
  // CHILD START ALIGNMENT
  //==================================================

  setLineControllerSpeed(CHILD_SPEED);

  bool a3Black =
  (
    lineLeft > LINE_THRESHOLD
  );

  unsigned long alignElapsed =
    elapsed - CHILD_START_RAMP_TIME;

  if (
    a3Black &&
    alignElapsed < CHILD_ALIGN_MAX_TIME
  )
  {
    //------Very Small Correction To Right------//
    setMotorSpeed(
      CHILD_SPEED + CHILD_ALIGN_CORRECTION + motorBias,
      CHILD_SPEED - CHILD_ALIGN_CORRECTION
    );

    return;
  }

  //==================================================
  // HAND CONTROL TO CHILD LINE TRACKING
  //==================================================

  resetLineController(CHILD_SPEED);

  childStarting = false;
}
//------Parking Control------//
void parkingControl()
{
  //------Keep Robot Fully Stopped------//
  setMotorSpeed(0, 0);

  if (!parkingStopStarted)
  {
    parkingStopStarted = true;
    parkingStopTimer = millis();

    return;
  }

  //------Red LED Only After Full Stop------//
  if (
    millis() - parkingStopTimer >=
    PARKING_LED_DELAY
  )
  {
    digitalWrite(RED_LED, HIGH);
  }
}
//------Tunnel Exit Control------//
void tunnelExitControl()
{

}


//------Mission Control-----//
void missionControl(bool childCrossDetected)
{
  //==================================================
  // CHILD CROSS DETECTION
  //==================================================

  if (childCrossDetected)
  {
    if (!childMode)
    {
      startChildCrossing();
    }
    else
    {
      finishChildCrossing();
    }
  }
  //==================================================
  // CHILD STOP
  //==================================================

  if (childStopping)
  {
    childStopControl();
    return;
  }

  //==================================================
  // CHILD START
  //==================================================

  if (childStarting)
  {
    childStartControl();
    return;
  }

  //==================================================
  // CHILD CROSSING
  //==================================================

  if (childMode)
  {
    lineTrackingChild();
    return;
  }

  //------ Tunnel Indicator ------//

  if (tunnelMode)
  {
    digitalWrite(YELLOW_LED, HIGH);
  }
  else
  {
    digitalWrite(YELLOW_LED, LOW);
  }

  //==================================================
  // OTHER MISSIONS
  //==================================================

  if (parkingMode)
  {
    parkingControl();
  }

  else if (tunnelExitMode)
  {
    tunnelExitControl();
  }

  else if (tunnelMode)
  {
    tunnelTracking();
  }

  else
  {
    drivingControl();
  }
}

