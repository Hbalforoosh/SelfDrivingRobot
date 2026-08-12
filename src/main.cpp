#include <Arduino.h>

void startChildCrossing();
void finishChildCrossing();

/************
Refactoring
Project 
self-driving
*************/
//--Defining Pins--//

//--Motors--//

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

//--Ultrasonic--//
#define LEFT_TRIG 12
#define LEFT_ECHO 13
#define RIGHT_TRIG 5
#define RIGHT_ECHO 6

//--LED--//
#define YELLOW_LED 4

//--BUZZER--//
#define BUZZER 2


/**************************
------Configurations------
**************************/
//-------Motor Speed-------//
int baseSpeed = 70;
float motorBias = 3.0;
float steeringGain = 1.0;
float tunnelGain = 3.0;
const int TUNNEL_SPEED = 70;
const int MAX_SPEED = 77;
const int MIN_SPEED = 70;
int targetSpeed = MAX_SPEED;
int currentSpeed = MAX_SPEED;
const int SPEED_STEP = 1;
//------Line Follower------//
const int LINE_THRESHOLD = 500;
const int LINE_DIVIDER = 48;
const int LEFT_CORRECTION = 16;
const int RIGHT_CORRECTION = 18;
const float ERROR_FILTER_ALPHA = 0.25;

//------Front Sensor-------//
const int FRONT_THRESHOLD = 400;
const unsigned long CURVE_HOLD_TIME = 120;

//------Tunnel-----//
const int TUNNEL_ENTER_DISTANCE = 14;
const int TUNNEL_EXIT_DISTANCE = 22;
const unsigned long TUNNEL_CONFIRM_TIME = 120;
const unsigned long TUNNEL_READ_INTERVAL = 40;
const float TUNNEL_DEAD_ZONE = 0.8;
const int TUNNEL_MAX_CORRECTION = 25;
const float TUNNEL_CURVE_CHANGE = 1.2;
const float TUNNEL_DANGER_DISTANCE = 6.0;

//-----Tunnel Exit-----//
const unsigned long TUNNEL_EXIT_TIME = 500;

//-----Preturn Assist-----//
const int PRETURN_LEFT_PWM = 8;
const int PRETURN_RIGHT_PWM = 30;

//------Debug-----//
const bool DEBUG_SERIAL = true;

//------Tunnel Curve Control------//
const int TUNNEL_CURVE_MIN_SPEED = 42;
const int TUNNEL_CURVE_MAX_SPEED = 55;

const float TUNNEL_CURVE_GAIN = 2.0;

const int TUNNEL_CURVE_MAX_CORRECTION = 18;

const int TUNNEL_CURVE_DANGER_CORRECTION = 10;

const int TUNNEL_CURVE_SPEED_STEP = 1;

//------Child Cross------//
const unsigned long CHILD_CROSS_CONFIRM_TIME = 100;
const unsigned long CHILD_CROSS_ENTRY_WINDOW = 700;

//------Child Mission State------//
bool childMode = false;

bool childStopping = false;
bool childStarting = false;

unsigned long childStopTimer = 0;
unsigned long childStartTimer = 0;
unsigned long childBeepTimer = 0;

int childBeepCount = 0;

/**********************************
---------Global Variables----------
**********************************/

//------Mission------//
bool tunnelMode = false;
bool tunnelExitMode = false;
bool curveMode = false;
bool preTurnMode = false;
bool parkingMode = false;
bool childCrossMode = false;

//------Mission Flag------//
bool tunnelPending = false;
bool tunnelExitPending = false;

//------Direction------//
bool rightCurve = false;
bool leftCurve = false;

//------Ultrasonic Distance------//
float wallLeftRaw = 999;
float wallRightRaw = 999;

float wallLeft = 999;
float wallRight = 999;

//------Front Sensor------//
int edgeLeft = 0;
int edgeRight = 0;


//------Timers------//
unsigned long tunnelTimer = 0;
unsigned long tunnelExitTimer = 0;
unsigned long preTurnTimer = 0;
unsigned long lastTunnelRead = 0;
unsigned long lastCurveTime = 0;
unsigned long tunnelExitDetectTimer = 0;

//------Line Sensors------//
int lineLeft = 0;
int lineRight = 0;

//------Recovery------//
bool recoveryLeft = false;
bool recoveryRight = false;
const int RECOVERY_LEFT_PWM  = 35;
const int RECOVERY_RIGHT_PWM = 35;

//------Analog Error------//
float error = lineLeft - lineRight;
int correction = error * steeringGain;

//------Steering------//
//------Line------//
float targetCorrection = 0;
float currentCorrection = 0;
const int RATE_STEP = 2;
float filteredError = 0;
//------Tunnel------//

float targetTunnelCorrection = 0;
float currentTunnelCorrection = 0;

const float TUNNEL_STEERING_GAIN = 3.0;
const int TUNNEL_RATE_STEP = 1;

//------TunnelPerception-----//
float tunnelError = 0;
float previousWallLeft = 999;
float previousWallRight = 999;
float wallLeftChange = 0;
float wallRightChange = 0;

bool tunnelCurveDetected = false;
bool wallLeftDanger = false;
bool wallRightDanger = false;

//------Child Cross Detection------//
bool childCrossPending = false;
bool childCrossExitPending = false;
bool childCrossStarted = false;

unsigned long childCrossTimer = 0;
unsigned long childCrossExitTimer = 0;

unsigned long childConfirmCooldownTimer = 0;

const unsigned long CHILD_CONFIRM_COOLDOWN = 800;

//------Child Cross Control------//
const int CHILD_CROSS_SPEED = 65;
const unsigned long CHILD_CROSS_STOP_TIME = 3000;
const unsigned long CHILD_CROSS_BLINK_INTERVAL = 250;
const unsigned long CHILD_CROSS_BEEP_INTERVAL = 300;
const int CHILD_CROSS_BEEP_COUNT = 3;

bool childCrossRunning = false;

unsigned long childCrossControlTimer = 0;
unsigned long childCrossLedTimer = 0;
unsigned long childCrossBeepTimer = 0;

int childCrossBeepCount = 0;
bool childCrossLedState = false;

//------Child Cross Sequence------//
bool childSequenceArmed = false;

unsigned long childSequenceTimer = 0;

const unsigned long CHILD_CONFIRM_TIME = 150;
const unsigned long CHILD_SEQUENCE_MAX_TIME = 20000;

//------Child Crossing------//
const int CHILD_SPEED = 68;

const unsigned long CHILD_STOP_TIME = 3000;
const unsigned long CHILD_BEEP_INTERVAL = 1000;
const unsigned long CHILD_START_RAMP_TIME = 700;

bool childA3Seen = false;
bool childA2Seen = false;
bool childA5Seen = false;
/**********************************
------------Hardware Layer---------
**********************************/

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

//------Read Ultrasonic Sensors------//
float readUltrasonic(int trigPin, int echoPin)
{
  digitalWrite(trigPin, LOW);
  delayMicroseconds(2);

  digitalWrite(trigPin, HIGH);
  delayMicroseconds(10);
  digitalWrite(trigPin, LOW);

  long duration = pulseIn(echoPin, HIGH, 15000);
  
  if (duration == 0)
  {
    return 999;
  }
  return duration * 0.0343 / 2.0 ;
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

//------Set Motor Speed------//
void setMotorSpeed(int leftPWM , int rightPWM)
{
  leftPWM = constrain (leftPWM, 0, 255);
  rightPWM = constrain (rightPWM , 0, 255);

  analogWrite(ENA, leftPWM);
  analogWrite(ENB, rightPWM);
}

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

/**********************************
------------Perception-------------
**********************************/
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
                targetTunnelCorrection = 0;
                currentTunnelCorrection = 0;
            }
        }
        else
        {
            tunnelPending = false;
        }
    }

    else 
    {
      bool tunnelFinished = 
      (
        wallLeft > TUNNEL_EXIT_DISTANCE &&
        wallRight > TUNNEL_EXIT_DISTANCE
      );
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
          targetTunnelCorrection = 0;
          currentTunnelCorrection = 0;
        }
      }

      else
      {
        tunnelExitPending = false;
      }
    }
    //detect tunnel exit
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

//------Detect Child Cross------//
//------Detect Child Cross------//
void detectChildCross()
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
    return;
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

    return;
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

    if (DEBUG_SERIAL)
    {
      Serial.println("Child Sequence: TIMEOUT -> RESET");
    }

    return;
  }

  //==================================================
  // LATCH SENSOR EVENTS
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
  // CONFIRMATION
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

    //================================================
    // ENTRY
    //================================================

    if (!childMode)
    {
      startChildCrossing();
    }

    //================================================
    // EXIT
    //================================================

    else
    {
      finishChildCrossing();
    }
  }
}
//------Detect Parking------//
void detectParking()
{

}

//------General Perception------//
void perception()
{
  detectTunnel();
  detectRecovery();
  detectCurve();
  detectChildCross();
  detectParking();
}

/************************
---------Control---------
************************/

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
//------Edge Recovery------//
void edgeRecovery()
{

}

//------TunnelControl------//
void tunnelTracking()
{
  //------Center Error------//
  tunnelError = wallRight - wallLeft;

  //------Target Correction------//
  if (abs(tunnelError) < TUNNEL_DEAD_ZONE)
  {
    targetTunnelCorrection = 0;
  }
  else
  {
    targetTunnelCorrection =
      tunnelError * TUNNEL_STEERING_GAIN;
  }

  //------Correction Limit------//
  targetTunnelCorrection = constrain(
    targetTunnelCorrection,
    -TUNNEL_MAX_CORRECTION,
    TUNNEL_MAX_CORRECTION
  );

  //------Tunnel Rate Limiter------//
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

  //------Motor Control------//
  setMotorSpeed(
    TUNNEL_SPEED - currentTunnelCorrection + motorBias,
    TUNNEL_SPEED + currentTunnelCorrection
  );
}
//-----Driving Control------//
void drivingControl()
{
  lineTracking();
}

//------Parking Control------//
void parkingControl()
{

}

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

  if (DEBUG_SERIAL)
  {
    Serial.println(">>> Child Mission Start <<<");
  }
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

  //------Reset Line Tracking Controller------//
  filteredError = 0;
  targetCorrection = 0;
  currentCorrection = 0;

  //------Keep Current Speed Low------//
  // lineTracking() خودش از اینجا سرعت را
  // به شکل تدریجی بالا می‌برد.
  currentSpeed = CHILD_SPEED;

  if (DEBUG_SERIAL)
  {
    Serial.println(">>> CHILD CROSSING FINISHED <<<");
    Serial.println(">>> HANDING CONTROL TO LINE TRACKING <<<");
  }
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

    if (DEBUG_SERIAL)
    {
      Serial.print("Child Beep: ");
      Serial.println(childBeepCount);
    }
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

    if (DEBUG_SERIAL)
    {
      Serial.println(">>> Child Crossing Start Moving <<<");
    }
  }
}

//------Soft Start PWM In Child Crossing------//
void childStartControl()
{
  unsigned long now = millis();

  unsigned long elapsed = now - childStartTimer;

  if (elapsed >= CHILD_START_RAMP_TIME)
  {
    currentSpeed = CHILD_SPEED;

    childStarting = false;

    if (DEBUG_SERIAL)
    {
      Serial.println(">>> Child Speed Reached <<<");
    }

    return;
  }

  currentSpeed = map(
    elapsed,
    0,
    CHILD_START_RAMP_TIME,
    0,
    CHILD_SPEED
  );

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

//------Tunnel Exit Control------//
void tunnelExitControl()
{

}

//------Mission Control-----//
void missionControl()
{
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
/****************
------Setup------
****************/
void setup()
{
  
  if (DEBUG_SERIAL)
  {
    Serial.begin(9600);
  }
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

  pinMode(LEFT_TRIG, OUTPUT);
  pinMode(LEFT_ECHO, INPUT);

  pinMode(RIGHT_TRIG, OUTPUT);
  pinMode(RIGHT_ECHO, INPUT);

  pinMode(YELLOW_LED, OUTPUT);

  digitalWrite(YELLOW_LED, LOW);

  setMotorSpeed(0,0);
  robotStartup();
}

/********************
--------Loop---------
********************/
void loop()
{
  //-----Read Sensors------
  readSensors();

  //------Mission Detection------
  perception();

  //------Mission Execution ------
  missionControl();

}