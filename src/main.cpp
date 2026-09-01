#include <Arduino.h>
#include "config.h"
#include "sensors.h"
#include "motors.h"
#include "perception.h"
#include "missions.h"

//------Startup------//
void robotStartup()
{
  for (int i = 0; i < 10; i++)
  {
    digitalWrite(YELLOW_LED, HIGH);
    delay(250);

    digitalWrite(YELLOW_LED, LOW);
    delay(750);
  }

}
/****************
------Setup------
****************/
void setup()
{
  
  if (DEBUG_SERIAL)
  {
    Serial.begin(9600);
  }
  initMotors();
  pinMode(LEFT_TRIG, OUTPUT);
  pinMode(LEFT_ECHO, INPUT);

  pinMode(RIGHT_TRIG, OUTPUT);
  pinMode(RIGHT_ECHO, INPUT);

  pinMode(YELLOW_LED, OUTPUT);
  pinMode(RED_LED, OUTPUT);

  pinMode(PARK_TRIG, OUTPUT);
  pinMode(PARK_ECHO, INPUT);

  digitalWrite(PARK_TRIG, LOW);

  digitalWrite(YELLOW_LED, LOW);
  digitalWrite(RED_LED, LOW);
  setMotorSpeed(0, 0);
  robotStartup();
}

/********************
--------Loop---------
********************/
void loop()
{
  readSensors();

  bool childCrossDetected = perception();

  missionControl(childCrossDetected);

  readParkingSensor();

 
}