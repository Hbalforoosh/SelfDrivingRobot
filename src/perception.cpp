#include <Arduino.h>

#include "config.h"
#include "sensors.h"
#include "perception.h"

//------Sensor State------//
extern int lineLeft;
extern int lineRight;

extern int edgeLeft;
extern int edgeRight;

//------Child Crossing Detection State------//
static bool childSequenceArmed = false;
static unsigned long childSequenceTimer = 0;

static bool childA3Seen = false;
static bool childA2Seen = false;
static bool childA5Seen = false;

static unsigned long childConfirmCooldownTimer = 0;

//------Detect Child Crossing------//
bool detectChildCross()
{
  bool a2Black = (lineRight < LINE_THRESHOLD);
  bool a3Black = (lineLeft < LINE_THRESHOLD);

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

      if (DEBUG_SERIAL)
      {
        Serial.println("Child Sequence: A4 -> ARMED");
      }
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

      if (DEBUG_SERIAL)
      {
        Serial.println("Child Sequence: A3 -> SEEN");
      }
    }

    if (a2Black && !childA2Seen)
    {
        childA2Seen = true;
    
        if (DEBUG_SERIAL)
        {
            Serial.println("Child Sequence: A2 -> SEEN");
        }
    }

    if (a5Black && !childA5Seen)
    {
        childA5Seen = true;

        if (DEBUG_SERIAL)
        {
            Serial.println("Child Sequence: A5 -> SEEN");
        }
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
        if (DEBUG_SERIAL)
        {
            Serial.println(">>> CHILD CROSS CONFIRMED <<<");
        }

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

    return childCrossDetected;
}