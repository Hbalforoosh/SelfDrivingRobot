# SelfDrivingRobot

Autonomous competition robot based on **Arduino Uno**, **C++**, the **Arduino Framework**, and **PlatformIO**.

> Competition firmware release: `v1.0.0-competition`

---

## Overview

**SelfDrivingRobot** is an autonomous mobile robot developed for a robotics competition.

The robot is capable of navigating the complete competition track autonomously, including:

- Line following
- Curve handling
- Straight tunnel navigation
- Curved tunnel navigation
- Child crossing detection and mission execution
- Autonomous parking
- Mission-specific LED and buzzer signaling

The project started as a single Arduino program and was later migrated to **Visual Studio Code + PlatformIO** and refactored into a modular architecture.

---

## Competition Status

The final firmware has successfully completed the full competition route in physical track testing.

Completed missions:

- [x] Normal line following
- [x] Curve navigation
- [x] Tunnel 1
- [x] Child crossing
- [x] Tunnel 2 / curved tunnel
- [x] Autonomous parking
- [x] Final stop
- [x] Parking red LED indication
- [x] Full-route validation

The competition-ready firmware is tagged:

```text
v1.0.0-competition
```

---

## Hardware

### Microcontroller

- Arduino Uno R3
- ATmega328P
- 16 MHz
- 2 KB SRAM

### Motor System

- L298N motor driver
- Two DC gear motors
- PWM speed control

### Sensors

- Four analog line/crossing sensors
- Two side ultrasonic sensors for tunnel navigation
- One front ultrasonic sensor for autonomous parking

### Indicators

- Yellow LED
- Red parking LED
- Buzzer

---

## Pin Configuration

| Component | Arduino Pin |
|---|---:|
| Motor Driver ENA | D3 |
| Motor Driver IN1 | D7 |
| Motor Driver IN2 | D8 |
| Motor Driver ENB | D9 |
| Motor Driver IN3 | D10 |
| Motor Driver IN4 | D11 |
| Physical left line sensor | A2 |
| Physical right line sensor | A3 |
| Crossing sensor | A4 |
| Crossing sensor | A5 |
| Left tunnel ultrasonic TRIG | D12 |
| Left tunnel ultrasonic ECHO | D13 |
| Right tunnel ultrasonic TRIG | D5 |
| Right tunnel ultrasonic ECHO | D6 |
| Parking ultrasonic TRIG | A0 |
| Parking ultrasonic ECHO | A1 |
| Yellow LED | D4 |
| Red parking LED | D1 |
| Buzzer | D2 |

### Important Line Sensor Note

The physical wiring is:

```text
A2 = left-side line sensor
A3 = right-side line sensor
```

However, the current competition-tested firmware preserves legacy variable names:

```cpp
#define LEFT_SENSOR  A3
#define RIGHT_SENSOR A2
```

This naming is intentionally preserved because the complete control system has already been tuned and validated with the current wiring.

Do **not** swap these definitions without performing full-track testing again.

### D1 / Serial TX Note

The red parking LED is connected to:

```text
D1
```

On the Arduino Uno, D1 is also the hardware serial **TX** pin.

For this reason, serial debugging is disabled in the final competition configuration while the red LED is being used.

---

## Software Architecture

The firmware uses a modular control architecture:

```text
Sensors
   ↓
Perception
   ↓
Missions
   ↓
Controllers
   ↓
Motors
```

`main.cpp` is responsible mainly for initialization and orchestration.

### Modules

#### Sensors

```text
src/sensors.cpp
include/sensors.h
```

Responsibilities:

- Line sensor acquisition
- Crossing sensor acquisition
- Tunnel ultrasonic acquisition
- Parking ultrasonic acquisition
- Ultrasonic timeout handling
- Invalid measurement handling

#### Perception

```text
src/perception.cpp
include/perception.h
```

Responsibilities:

- Child crossing detection
- Tunnel detection
- Tunnel exit detection
- Line reacquisition
- Recovery detection
- Curve detection
- Tunnel counting
- Parking arming
- Parking distance detection

#### Missions

```text
src/missions.cpp
include/missions.h
```

Responsibilities:

- Child crossing mission state
- Stop sequence
- LED and buzzer sequence
- Soft child-crossing restart
- Child-start alignment
- Parking mission
- Final robot stop

#### Controllers

```text
src/controllers.cpp
include/controllers.h
```

Responsibilities:

- Normal line tracking
- Child-zone line tracking
- Adaptive speed
- Steering correction
- Speed ramping
- Recovery control
- Tunnel centering
- Tunnel steering filtering

#### Motors

```text
src/motors.cpp
include/motors.h
```

Responsibilities:

- Motor initialization
- PWM output
- Final motor command interface

---

## Project Structure

```text
SelfDrivingRobot/
├── include/
│   ├── config.h
│   ├── controllers.h
│   ├── missions.h
│   ├── motors.h
│   ├── perception.h
│   └── sensors.h
│
├── src/
│   ├── controllers.cpp
│   ├── main.cpp
│   ├── missions.cpp
│   ├── motors.cpp
│   ├── perception.cpp
│   └── sensors.cpp
│
├── lib/
├── test/
├── platformio.ini
└── README.md
```

---

# Mission Algorithms

## 1. Line Following

The normal line-following controller uses the two main line sensors to calculate an error:

```text
sensor difference
      ↓
error filtering
      ↓
steering target
      ↓
rate limiter
      ↓
motor PWM
```

The controller also changes speed according to steering demand.

On straighter sections the robot can run faster, while during stronger steering corrections its target speed decreases.

This improves stability in sharp curves.

---

## 2. Recovery System

The additional A4/A5 sensors are used as recovery sensors.

If the robot approaches the edge of the track, recovery temporarily receives higher control priority and helps return the robot toward the expected path.

---

## 3. Tunnel Navigation

Tunnel navigation uses two side ultrasonic sensors.

```text
Left ultrasonic  → distance to left wall
Right ultrasonic → distance to right wall
```

The robot calculates the difference between the two distances and attempts to stay centered.

### Tunnel Improvements

The final tunnel controller includes:

- Ultrasonic timeout protection
- Invalid-reading rejection
- Alternating left/right ultrasonic reads
- Filtered tunnel error
- Steering dead zone
- Steering rate limiting
- Smooth wall-centering behavior

The two ultrasonic sensors are read alternately to avoid excessive blocking of the main control loop.

---

## 4. Tunnel Exit and Line Reacquisition

An important part of the final tunnel algorithm is that the line sensors remain active while the robot is inside the tunnel.

The tunnel controller owns steering while the robot is between the walls.

However, as soon as either main line sensor sees the black line again:

```text
Black line detected
        ↓
Tunnel mode ends immediately
        ↓
Line controller receives control
```

This prevents the robot from passing over the exit line while waiting for the ultrasonic sensors to confirm that the tunnel has ended.

Ultrasonic-based tunnel exit detection remains available as a fallback.

---

## 5. Curved Tunnel

The same final tunnel controller successfully handles both:

- Straight tunnel
- Curved tunnel

No separate curved-tunnel driving controller is required in the competition firmware.

---

## 6. Child Crossing Detection

The child-crossing area is detected using the sequence of the four analog sensors.

The detection logic latches sensor events so the sensors do not need to cross the black line at exactly the same instant.

After confirmation, the child-crossing mission starts.

---

## 7. Child Crossing Mission

The mission sequence is:

```text
Crossing detected
      ↓
Full stop
      ↓
Three warning beeps
      ↓
Yellow LED blinking
      ↓
Soft motor start
      ↓
Startup alignment
      ↓
Child-zone line tracking
```

### Startup Alignment

After the initial stop, the physical right sensor A3 may already be positioned over the longitudinal black line.

If normal line tracking were enabled immediately, the controller could generate a large steering correction.

The final algorithm therefore performs:

```text
Soft start
   ↓
Check physical right sensor A3
   ↓
Small right-side alignment if required
   ↓
Clean handoff to child line tracking
```

This prevents the strong startup deviation observed during early testing.

---

## 8. Child Crossing Exit

At the end of the child-crossing zone, normal line steering is restored immediately.

Speed, however, is recovered gradually.

```text
Child speed
    ↓
Immediate normal steering
    ↓
Smooth speed ramp
    ↓
Normal track speed
```

This is important because a sharp curve appears immediately after the child-crossing area.

The robot therefore does not lose steering control while accelerating.

---

## 9. Tunnel Counting

The firmware counts successfully completed tunnel missions.

```text
Tunnel 1 completed
      ↓
count = 1

Tunnel 2 completed
      ↓
count = 2
      ↓
Parking armed
```

Parking detection is disabled before the second tunnel is completed.

This prevents false parking activation elsewhere on the track.

---

## 10. Autonomous Parking

The parking system uses a dedicated front ultrasonic sensor:

```text
TRIG = A0
ECHO = A1
```

After Tunnel 2:

```text
Parking armed
      ↓
Normal line tracking continues
      ↓
Front ultrasonic monitors wall
      ↓
Stop distance confirmed
      ↓
parkingMode = true
      ↓
Motors stop
      ↓
Short delay
      ↓
Red LED ON
```

The front ultrasonic sensor is used only to determine the final stopping point.

Line tracking continues to control steering while entering the parking area.

Once parking mode is activated, the motors remain stopped.

---

# Configuration

Competition parameters are centralized in:

```text
include/config.h
```

This includes:

- Pin assignments
- Motor speeds
- Motor bias
- Line threshold
- Steering gains
- Filtering constants
- Tunnel distances
- Tunnel steering parameters
- Child-crossing timing
- Parking distance
- Mission timing
- Debug configuration

The current values were obtained through repeated physical testing.

For future tuning:

> Change one parameter at a time and retest before modifying another.

---

# PlatformIO

The project uses:

```ini
[env:uno]
platform = atmelavr
board = uno
framework = arduino
```

---

## Build

From the project directory:

```bash
pio run
```

Expected result:

```text
[SUCCESS]
```

---

## Upload

Connect the Arduino Uno through USB and run:

```bash
pio run --target upload
```

---

## Serial Monitor

When serial debugging is enabled:

```bash
pio device monitor -p /dev/ttyACM0 -b 9600
```

Baud rate:

```text
9600
```

The final competition firmware disables serial debugging because D1/TX is used by the red parking LED.

---

# Git Development Workflow

Development was performed incrementally using feature branches.

```text
main
  ↓
linefollowing
  ↓
tunnelTracking
  ↓
childcrossing
  ↓
parking
```

After successful physical testing, the complete feature chain was merged into:

```text
main
```

Final merge:

```text
merge: complete autonomous robot missions
```

---

# Competition Release

The tested competition firmware is preserved with the Git tag:

```text
v1.0.0-competition
```

To inspect the tagged version:

```bash
git show v1.0.0-competition
```

To temporarily check out the exact competition firmware:

```bash
git checkout v1.0.0-competition
```

Return to normal development with:

```bash
git switch main
```

---

# Final Validation

The final firmware was validated through repeated physical runs of the complete track.

The robot successfully completed the complete autonomous sequence:

```text
START
  ↓
Line Following
  ↓
Tunnel 1
  ↓
Line Reacquisition
  ↓
Child Crossing
  ↓
Sharp Curve
  ↓
Tunnel 2 / Curved Tunnel
  ↓
Parking Armed
  ↓
Autonomous Parking
  ↓
Full Stop
  ↓
Red LED
  ↓
FINISH
```

---

## Development Environment

- Ubuntu Linux
- Visual Studio Code
- PlatformIO
- Arduino Framework
- Git
- GitHub

---

## License

No license has been selected yet.