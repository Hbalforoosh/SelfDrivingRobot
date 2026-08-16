#pragma once

/**********************************
 *          Pin Definitions
 **********************************/

#define ENA 3
#define IN1 7
#define IN2 8

#define ENB 9
#define IN3 10
#define IN4 11

#define LEFT_SENSOR A3
#define RIGHT_SENSOR A2
#define CROSS_LEFT A4
#define CROSS_RIGHT A5

#define LEFT_TRIG 12
#define LEFT_ECHO 13
#define RIGHT_TRIG 5
#define RIGHT_ECHO 6

#define YELLOW_LED 4

#define BUZZER 2


/**********************************
 *       Motor Configuration
 **********************************/

const int baseSpeed = 70;

const float motorBias = 4.35;

const float steeringGain = 1.0;

const float tunnelGain = 3.0;

const int TUNNEL_SPEED = 70;

const int MAX_SPEED = 65;

const int MIN_SPEED = 60;

const int SPEED_STEP = 1;


/**********************************
 *        Line Follower
 **********************************/

const int LINE_THRESHOLD = 500;

const int LINE_DIVIDER = 48;

const int LEFT_CORRECTION = 16;

const int RIGHT_CORRECTION = 18;

const float ERROR_FILTER_ALPHA = 0.25;


/**********************************
 *         Front Sensor
 **********************************/

const int FRONT_THRESHOLD = 400;

const unsigned long CURVE_HOLD_TIME = 120;


/**********************************
 *            Tunnel
 **********************************/

const int TUNNEL_ENTER_DISTANCE = 14;

const int TUNNEL_EXIT_DISTANCE = 22;

const unsigned long TUNNEL_CONFIRM_TIME = 120;

const unsigned long TUNNEL_READ_INTERVAL = 40;

const float TUNNEL_DEAD_ZONE = 0.8;

const int TUNNEL_MAX_CORRECTION = 25;

const float TUNNEL_CURVE_CHANGE = 1.2;

const float TUNNEL_DANGER_DISTANCE = 6.0;


/**********************************
 *          Tunnel Exit
 **********************************/

const unsigned long TUNNEL_EXIT_TIME = 500;


/**********************************
 *         Preturn Assist
 **********************************/

const int PRETURN_LEFT_PWM = 8;

const int PRETURN_RIGHT_PWM = 30;


/**********************************
 *              Debug
 **********************************/

const bool DEBUG_SERIAL = true;


/**********************************
 *       Tunnel Curve Control
 **********************************/

const int TUNNEL_CURVE_MIN_SPEED = 42;

const int TUNNEL_CURVE_MAX_SPEED = 55;

const float TUNNEL_CURVE_GAIN = 2.0;

const int TUNNEL_CURVE_MAX_CORRECTION = 18;

const int TUNNEL_CURVE_DANGER_CORRECTION = 10;

const int TUNNEL_CURVE_SPEED_STEP = 1;

//------Child Cross Detection------//
const unsigned long CHILD_SEQUENCE_MAX_TIME = 20000;
const unsigned long CHILD_CONFIRM_COOLDOWN = 800;