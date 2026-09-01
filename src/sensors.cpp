#include <Arduino.h>

#include "config.h"
#include "sensors.h"

//------ Sensor State ------//

int lineLeft = 0;
int lineRight = 0;

int edgeLeft = 0;
int edgeRight = 0;

float wallLeftRaw = 999;
float wallRightRaw = 999;

float wallLeft = 999;
float wallRight = 999;

unsigned long lastTunnelRead = 0;

int wallLeftInvalidCount = 0;
int wallRightInvalidCount = 0;

const int ULTRASONIC_INVALID_LIMIT = 2;

bool readLeftUltrasonicNext = true;

float parkingDistance = 999;

unsigned long lastParkingRead = 0;
//------Read Line Sensors------//
void readLineSensors()
{
  lineLeft = analogRead(LEFT_SENSOR);
  lineRight = analogRead(RIGHT_SENSOR);
}

//------Read Front Sensors------//
void readFrontSensors()
{
  edgeLeft = analogRead(CROSS_LEFT);
  edgeRight = analogRead(CROSS_RIGHT);
}

//------Read Ultrasonic Sensor------//
float readUltrasonic(int trigPin, int echoPin)
{
  digitalWrite(trigPin, LOW);
  delayMicroseconds(2);

  digitalWrite(trigPin, HIGH);
  delayMicroseconds(10);
  digitalWrite(trigPin, LOW);

  long duration = pulseIn(echoPin, HIGH, 5000Ul);

  if (duration == 0)
  {
    return 999;
  }

  return duration * 0.034 / 2;
}

//------Read Tunnel Sensors------//
void readTunnelSensors()
{
  if (millis() - lastTunnelRead < (TUNNEL_READ_INTERVAL / 2))
  {
    return;
  }

  lastTunnelRead = millis();


  //------ LEFT Ultrasonic ------//
  if (readLeftUltrasonicNext)
  {
    wallLeftRaw = readUltrasonic(
      LEFT_TRIG,
      LEFT_ECHO
    );

    if (wallLeftRaw != 999)
    {
      wallLeftInvalidCount = 0;

      if (wallLeft == 999)
      {
        wallLeft = wallLeftRaw;
      }
      else
      {
        wallLeft =
        (
          wallLeft * 2 +
          wallLeftRaw
        ) / 3.0;
      }
    }
    else
    {
      wallLeftInvalidCount++;

      if (
        wallLeftInvalidCount >=
        ULTRASONIC_INVALID_LIMIT
      )
      {
        wallLeft = 999;
      }
    }
  }


  //------ RIGHT Ultrasonic ------//
  else
  {
    wallRightRaw = readUltrasonic(
      RIGHT_TRIG,
      RIGHT_ECHO
    );

    if (wallRightRaw != 999)
    {
      wallRightInvalidCount = 0;

      if (wallRight == 999)
      {
        wallRight = wallRightRaw;
      }
      else
      {
        wallRight =
        (
          wallRight * 2 +
          wallRightRaw
        ) / 3.0;
      }
    }
    else
    {
      wallRightInvalidCount++;

      if (
        wallRightInvalidCount >=
        ULTRASONIC_INVALID_LIMIT
      )
      {
        wallRight = 999;
      }
    }
  }


  readLeftUltrasonicNext =
    !readLeftUltrasonicNext;
}
//------General Read Sensors------//
void readSensors()
{
  readLineSensors();
  readFrontSensors();
  readTunnelSensors();
}

void readParkingSensor()
{
  if (millis() - lastParkingRead < PARKING_READ_INTERVAL)
  {
    return;
  }

  lastParkingRead = millis();

  digitalWrite(PARK_TRIG, LOW);
  delayMicroseconds(2);

  digitalWrite(PARK_TRIG, HIGH);
  delayMicroseconds(10);

  digitalWrite(PARK_TRIG, LOW);

  unsigned long duration =
    pulseIn(PARK_ECHO, HIGH, 5000UL);

  if (duration == 0)
  {
    parkingDistance = 999;
    return;
  }

  parkingDistance =
    duration * 0.034 / 2.0;
}