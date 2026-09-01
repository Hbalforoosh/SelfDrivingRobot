#include <Arduino.h>

#include "config.h"
#include "motors.h"
#include "controllers.h"

//------Sensor Satate------//
extern int lineLeft;
extern int lineRight;

//------Tunnel sensor state------//
extern float wallLeft;
extern float wallRight;

//------Recovery State------//
extern bool recoveryLeft;
extern bool recoveryRight;

//------ Line Controller State ------//

int targetSpeed = MAX_SPEED;
int currentSpeed = MAX_SPEED;

float filteredError = 0;
float targetCorrection = 0;
float currentCorrection = 0;
bool postChildRampActive = false;
unsigned long postChildRampTimer = 0;

//------ Tunnel Controller State ------//

float targetTunnelCorrection = 0;
float currentTunnelCorrection = 0;
float filteredTunnelError = 0;

unsigned long lastTunnelCorrectionUpdate = 0;

void startPostChildRamp()
{
  postChildRampActive = true;
  postChildRampTimer = millis();

  resetLineController(CHILD_SPEED);
}
//------Line Tracking------//
void lineTracking()
{

   //------Recovery Priority------//
  if (recoveryLeft)
  {
    setMotorSpeed(
      currentSpeed + RECOVERY_RIGHT_PWM + motorBias,
      currentSpeed - RECOVERY_RIGHT_PWM
    );
    return;
  }

  if (recoveryRight)
  {
    setMotorSpeed(
      currentSpeed - RECOVERY_LEFT_PWM + motorBias,
      currentSpeed + RECOVERY_LEFT_PWM
    );
    return;
  }

  //------Normal Line Tracking------//
  
  float rawError = lineRight - lineLeft;

  filteredError = 
  filteredError * (1.0 - ERROR_FILTER_ALPHA)
  +
  rawError * ERROR_FILTER_ALPHA;

  targetCorrection = filteredError * steeringGain;
  targetCorrection = constrain(
    targetCorrection,
    -40,
    40
  );

  //------Rate Limiter------//
  if (currentCorrection < targetCorrection)
  {
    currentCorrection += RATE_STEP;

    if (currentCorrection > targetCorrection)
    {
      currentCorrection = targetCorrection;
    }  
  }
  else if (currentCorrection > targetCorrection)
  {
    currentCorrection -= RATE_STEP;

    if (currentCorrection < targetCorrection)
    {
      currentCorrection = targetCorrection;
    }
  }

  //------Adaptive Speed------//
  int correctionAbs = abs(currentCorrection);

  targetSpeed = map(
    correctionAbs,
    0,
    40,
    MAX_SPEED,
    MIN_SPEED
  );

  targetSpeed = constrain(
    targetSpeed,
    MIN_SPEED,
    MAX_SPEED
  );
  //------Smooth Speed Recovery After Child Crossing------//
  if (postChildRampActive)
  {
    unsigned long elapsed =
      millis() - postChildRampTimer;

    if (elapsed < CHILD_EXIT_RAMP_TIME)
    {
      int rampMaxSpeed = map(
        elapsed,
        0,
        CHILD_EXIT_RAMP_TIME,
        CHILD_SPEED,
        MAX_SPEED
      );

      if (targetSpeed > rampMaxSpeed)
      {
        targetSpeed = rampMaxSpeed;
      }
    }
    else
    {
      postChildRampActive = false;
    }
  }

  //------Speed Rate Limter------//
  if (currentSpeed < targetSpeed)
  {
    currentSpeed += SPEED_STEP;

    if (currentSpeed > targetSpeed)
    {
      currentSpeed = targetSpeed;
    }
  }
  else if (currentSpeed > targetSpeed)
  {
    currentSpeed -= SPEED_STEP;

    if (currentSpeed < targetSpeed)
    {
      currentSpeed = targetSpeed;
    }
  }

  setMotorSpeed(
      currentSpeed + currentCorrection + motorBias,
      currentSpeed - currentCorrection
  );
}

//------Line Tracking Child------//
void lineTrackingChild()
{
  // فعلاً همان Line Tracking اصلی
  // با سرعت پایین‌تر

  float rawError = lineRight - lineLeft;

  filteredError =
    filteredError * (1.0 - ERROR_FILTER_ALPHA)
    +
    rawError * ERROR_FILTER_ALPHA;

  targetCorrection = filteredError * steeringGain;

  targetCorrection = constrain(
    targetCorrection,
    -40,
    40
  );
  //------ Rate Limiter ------//
  if (currentCorrection < targetCorrection)
  {
    currentCorrection += RATE_STEP;

    if (currentCorrection > targetCorrection)
    {
      currentCorrection = targetCorrection;
    }
  }
  else if (currentCorrection > targetCorrection)
  {
    currentCorrection -= RATE_STEP;

    if (currentCorrection < targetCorrection)
    {
      currentCorrection = targetCorrection;
    }
  }

  //------ Child Speed ------//
  targetSpeed = CHILD_SPEED;

  if (currentSpeed < targetSpeed)
  {
    currentSpeed += SPEED_STEP;

    if (currentSpeed > targetSpeed)
    {
      currentSpeed = targetSpeed;
    }
  }
  else if (currentSpeed > targetSpeed)
  {
    currentSpeed -= SPEED_STEP;

    if (currentSpeed < targetSpeed)
    {
      currentSpeed = targetSpeed;
    }
  }

  setMotorSpeed(
    currentSpeed + currentCorrection + motorBias,
    currentSpeed - currentCorrection
  );
}


void drivingControl()
{
    lineTracking();
}

void resetLineController(int speed)
{
  filteredError = 0;
  targetCorrection = 0;
  currentCorrection = 0;

  currentSpeed = speed;
}


void setLineControllerSpeed(int speed)
{
  currentSpeed = speed;
}


void applyLineControllerOutput()
{
  setMotorSpeed(
    currentSpeed + currentCorrection + motorBias,
    currentSpeed - currentCorrection
  );
}

void resetTunnelController()
{
  targetTunnelCorrection = 0;
  currentTunnelCorrection = 0;
  filteredTunnelError = 0;
  lastTunnelCorrectionUpdate = 0;
}

//------TunnelControl------//
void tunnelTracking()
{
  //------Center Error------//
  float tunnelError = wallRight - wallLeft;

  filteredTunnelError =
    filteredTunnelError * 0.8
    +
    tunnelError * 0.2;
  //------Target Correction------//
  if (abs(filteredTunnelError) < TUNNEL_DEAD_ZONE)
  {
    targetTunnelCorrection = 0;
  }
  else
  {
    targetTunnelCorrection =
      filteredTunnelError * TUNNEL_STEERING_GAIN;
  }

  //------Correction Limit------//
  targetTunnelCorrection = constrain(
    targetTunnelCorrection,
    -TUNNEL_MAX_CORRECTION,
    TUNNEL_MAX_CORRECTION
  );

  //------Tunnel Rate Limiter------//
  unsigned long now = millis();

  if (
    now - lastTunnelCorrectionUpdate >=
    TUNNEL_CORRECTION_INTERVAL
  )
  {
    lastTunnelCorrectionUpdate = now;

    if (currentTunnelCorrection < targetTunnelCorrection)
    {
      currentTunnelCorrection += TUNNEL_RATE_STEP;

      if (currentTunnelCorrection > targetTunnelCorrection)
      {
        currentTunnelCorrection = targetTunnelCorrection;
      }
    }
    else if (currentTunnelCorrection > targetTunnelCorrection)
    {
      currentTunnelCorrection -= TUNNEL_RATE_STEP;

      if (currentTunnelCorrection < targetTunnelCorrection)
      {
        currentTunnelCorrection = targetTunnelCorrection;
      }
    }
  }

  //------Motor Control------//
  setMotorSpeed(
    TUNNEL_SPEED - currentTunnelCorrection + motorBias,
    TUNNEL_SPEED + currentTunnelCorrection
  );
}