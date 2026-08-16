#include <Arduino.h>

#include "config.h"
#include "motors.h"


void initMotors()
{
    pinMode(IN1, OUTPUT);
    pinMode(IN2, OUTPUT);

    pinMode(IN3, OUTPUT);
    pinMode(IN4, OUTPUT);

    pinMode(ENA, OUTPUT);
    pinMode(ENB, OUTPUT);

    digitalWrite(IN1, HIGH);
    digitalWrite(IN2, LOW);
    
    digitalWrite(IN3, HIGH);
    digitalWrite(IN4, LOW);
}

void setMotorSpeed(int leftPWM, int rightPWM)
{
  leftPWM = constrain(leftPWM, 0, 255);
  rightPWM = constrain(rightPWM, 0, 255);

  analogWrite(ENA, leftPWM);
  analogWrite(ENB, rightPWM);
}
