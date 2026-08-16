#include <Arduino.h>

#include "config.h"
#include "sensors.h"

extern int lineLeft;
extern int lineRight;

extern int edgeLeft;
extern int edgeRight;

extern float wallLeftRaw;
extern float wallRightRaw;

extern float wallLeft;
extern float wallRight;

extern unsigned long lastTunnelRead;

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

  long duration = pulseIn(echoPin, HIGH, 3000Ul);

  if (duration == 0)
  {
    return 999;
  }

  return duration * 0.034 / 2;
}

//------Read Tunnel Sensors------//
void readTunnelSensors()
{
  if (millis() - lastTunnelRead < TUNNEL_READ_INTERVAL)
  {
    return;
  }

  lastTunnelRead = millis();
  wallLeftRaw = readUltrasonic(LEFT_TRIG, LEFT_ECHO);
  wallRightRaw = readUltrasonic(RIGHT_TRIG, RIGHT_ECHO);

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

//------General Read Sensors------//
void readSensors()
{
  readLineSensors();
  readFrontSensors();
  readTunnelSensors();
}