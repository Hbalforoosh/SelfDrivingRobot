#include <Arduino.h>

#include "config.h"
#include "sensors.h"
#include "perception.h"
#include "controllers.h"
//------Sensor State------//
extern int lineLeft;
extern int lineRight;

extern int edgeLeft;
extern int edgeRight;

extern float wallLeft;
extern float wallRight;

//------ Mission State Bridge ------//

extern bool tunnelMode;

//------Child Crossing Detection State------//
static bool childSequenceArmed = false;
static unsigned long childSequenceTimer = 0;

static bool childA3Seen = false;
static bool childA2Seen = false;
static bool childA5Seen = false;

static unsigned long childConfirmCooldownTimer = 0;

//------Recovery Detection State------//
bool recoveryLeft = false;
bool recoveryRight = false;


//------ Tunnel Curve Detection State ------//
float previousWallLeft = 999;
float previousWallRight = 999;
float wallLeftChange = 0;
float wallRightChange = 0;

bool tunnelCurveDetected = false;
bool wallLeftDanger = false;
bool wallRightDanger = false;

//------ Tunnel Detection State ------//

bool tunnelPending = false;
unsigned long tunnelTimer = 0;

bool tunnelExitPending = false;
unsigned long tunnelExitDetectTimer = 0;

float tunnelError = 0;

//------Detect Child Crossing------//
bool detectChildCross()
{
  bool a2Black = (lineRight > LINE_THRESHOLD);
  bool a3Black = (lineLeft > LINE_THRESHOLD);

  bool a4Black = (edgeLeft > FRONT_THRESHOLD);
  bool a5Black = (edgeRight > FRONT_THRESHOLD);

  unsigned long now = millis();

  //==================================================
  // Cooldown
  //==================================================

  if (now - childConfirmCooldownTimer < CHILD_CONFIRM_COOLDOWN)
  {
    return false;
  }

  //==================================================
  // A4 = Trigger
  //==================================================

  if (!childSequenceArmed)
  {
    if (a4Black)
    {
      childSequenceArmed = true;
      childSequenceTimer = now;

      //------ Reset Latched Sensors ------//
      childA3Seen = false;
      childA2Seen = false;
      childA5Seen = false;

      //if (DEBUG_SERIAL)
      //{
        //Serial.println("Child Sequence: A4 -> ARMED");
      //}
    }

    return false;
  }

  //==================================================
  // Sequence Timeout
  //==================================================

  if (now - childSequenceTimer > CHILD_SEQUENCE_MAX_TIME)
  {
    childSequenceArmed = false;

    childA3Seen = false;
    childA2Seen = false;
    childA5Seen = false;

    return false;
  }

    //==================================================
    // Latched Sensors
    //==================================================

    if (a3Black && !childA3Seen)
    {
      childA3Seen = true;

      //if (DEBUG_SERIAL)
      //{
        //Serial.println("Child Sequence: A3 -> SEEN");
      //}
    }

    if (a2Black && !childA2Seen)
    {
        childA2Seen = true;
    
        //if (DEBUG_SERIAL)
        //{
          //Serial.println("Child Sequence: A2 -> SEEN");
        //}
    }

    if (a5Black && !childA5Seen)
    {
        childA5Seen = true;

        //if (DEBUG_SERIAL)
        //{
          //Serial.println("Child Sequence: A5 -> SEEN");
        //}
    }

    //==================================================
    // Confirmation
    //==================================================

    if (
        childA3Seen &&
        childA2Seen &&
        childA5Seen
    )
    {
        //if (DEBUG_SERIAL)
        //{
          //Serial.println(">>> CHILD CROSS CONFIRMED <<<");
        //}

        childConfirmCooldownTimer = now;
        childSequenceArmed = false;

        childA3Seen = false;
        childA2Seen = false;
        childA5Seen = false;

        return true;
    }

    return false;

}

bool perception()
{
    detectTunnel();
    detectRecovery();
    detectCurve();

    bool childCrossDetected = detectChildCross();

    detectParking();

    static unsigned long debugTimer = 0;

    //if (DEBUG_SERIAL && millis() - debugTimer >= 200)
    //{
      //debugTimer = millis();

      //Serial.print("L=");
      //Serial.print(lineLeft);

      //Serial.print(" R=");
      //Serial.print(lineRight);

      //Serial.print(" A4=");
      //Serial.print(edgeLeft);

      //Serial.print(" A5=");
      //Serial.print(edgeRight);

      //Serial.print(" recL=");
      //Serial.print(recoveryLeft);

      //Serial.print(" recR=");
      //Serial.print(recoveryRight);

      //Serial.print(" WL=");
      //Serial.print(wallLeft);

      //Serial.print(" WR=");
      //Serial.print(wallRight);

      //Serial.print(" tunnel=");
      //Serial.println(tunnelMode);
    //}    

    return childCrossDetected;
}

//------Detect Recovery------//
void detectRecovery()
{
  recoveryLeft = false;
  recoveryRight = false;

  if (edgeLeft > FRONT_THRESHOLD)
  {
    recoveryLeft = true;
  }

  if (edgeRight > FRONT_THRESHOLD)
  {
    recoveryRight = true;
  }
}

//------Detect Curve------//
void detectCurve()
{
  //------Center Error------//
  tunnelError = wallRight - wallLeft;

  //------Valid Ultrasonic Data------//
  if (wallLeft >= 999 || wallRight >= 999)
  {
    tunnelCurveDetected = false;
    return;
  }


  //------Initialize Previous Values------//
  if (previousWallLeft == 999)
  {
    previousWallLeft = wallLeft;
  }

  if (previousWallRight == 999)
  {
    previousWallRight = wallRight;
  }

  //------Wall Distance Change------//

  wallLeftChange = wallLeft - previousWallLeft;
  wallRightChange = wallRight - previousWallRight;

  previousWallLeft = wallLeft;
  previousWallRight = wallRight;

  //------Danger Detection------//
  wallLeftDanger = (wallLeft < TUNNEL_DANGER_DISTANCE);
  wallRightDanger = (wallRight < TUNNEL_DANGER_DISTANCE);

  //------Curve Detection------//
  bool wallChanging = 
  (
    abs(wallLeftChange) > TUNNEL_CURVE_CHANGE ||
    abs(wallRightChange) > TUNNEL_CURVE_CHANGE
  );

 tunnelCurveDetected = 
 (
  wallChanging ||
  wallLeftDanger ||
  wallRightDanger
 );
}

//------Detect Tunnel------//
void detectTunnel()
{
    bool lineLost =
    (
        lineLeft  < LINE_THRESHOLD &&
        lineRight < LINE_THRESHOLD
    );

    bool wallDetected =
    (
        wallLeft  < TUNNEL_ENTER_DISTANCE &&
        wallRight < TUNNEL_ENTER_DISTANCE
    );

    if(!tunnelMode)
    {
        if(lineLost && wallDetected)
        {
            if(!tunnelPending)
            {
                tunnelPending = true;
                tunnelTimer = millis();
            }

            if(millis() - tunnelTimer > TUNNEL_CONFIRM_TIME)
            {
                tunnelMode = true;
                tunnelPending = false;

                //------Initializing Tunnel Control------//
                tunnelError = 0;
                resetTunnelController();
            }
        }
        else
        {
            tunnelPending = false;
        }
    }

    else 
    {
      //------Immediate Line Reacquisition------//
      bool lineFound =
      (
        lineLeft > LINE_THRESHOLD ||
        lineRight > LINE_THRESHOLD
      );

      if (lineFound)
      {
        tunnelMode = false;
        tunnelExitPending = false;
        tunnelPending = false;

        tunnelError = 0;
        resetTunnelController();

        return;
      }

      bool tunnelFinished =
          (wallLeft > TUNNEL_EXIT_DISTANCE &&
           wallRight > TUNNEL_EXIT_DISTANCE);
      if (tunnelFinished)
      {
        if (!tunnelExitPending)
        {
          tunnelExitPending = true;
          tunnelExitDetectTimer = millis();
        }

        if (millis() - tunnelExitDetectTimer > TUNNEL_CONFIRM_TIME)
        {
          //------Tunnel Exit------//
          tunnelMode = false;
          tunnelExitPending = false;

          //------Reset Tunnel Controller------//
          tunnelError = 0;
          resetTunnelController();

          //------Smooth Line Reacquisition------//
          startLineReacquisition();
        }
      }

      else
      {
        tunnelExitPending = false;
      }
    }
    //detect tunnel exit
}

//------Detect Parking------//
void detectParking()
{
 
}