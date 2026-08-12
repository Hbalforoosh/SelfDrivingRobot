# SelfDrivingRobot

Autonomous competition robot based on Arduino Uno and PlatformIO.

## Overview

This project is an autonomous mobile robot developed for a robotics competition.

The robot is designed to navigate a predefined track using line sensors, ultrasonic distance sensors, and a set of mission-specific control algorithms.

The software is developed in C++ using the Arduino framework and PlatformIO.

## Current Features

- Line following
- Analog line sensor processing
- Motor speed control using PWM
- Steering correction
- Curve detection
- Tunnel detection
- Tunnel wall-following
- Tunnel entrance and exit handling
- Pre-turn assistance
- Child crossing detection and mission sequence
- LED indication
- Buzzer notification
- Serial debugging

## Hardware

### Microcontroller

- Arduino Uno R3
- ATmega328P

### Motor Driver

- L298N

### Sensors

- TCRT5000 line sensors
- HY-SRF05 ultrasonic sensors

### Actuators

- DC gear motors
- Yellow LED
- Buzzer

## Software

- C++
- Arduino Framework
- PlatformIO
- Visual Studio Code


## Pin Configuration

| Component             | Arduino Pin |
| --------------------- | ----------: |
| Motor Driver ENA      |          D3 |
| Motor Driver IN1      |          D7 |
| Motor Driver IN2      |          D8 |
| Motor Driver ENB      |          D9 |
| Motor Driver IN3      |         D10 |
| Motor Driver IN4      |         D11 |
| Left Line Sensor      |          A3 |
| Right Line Sensor     |          A2 |
| Cross Left Sensor     |          A4 |
| Cross Right Sensor    |          A5 |
| Left Ultrasonic TRIG  |         D12 |
| Left Ultrasonic ECHO  |         D13 |
| Right Ultrasonic TRIG |          D5 |
| Right Ultrasonic ECHO |          D6 |
| Yellow LED            |          D4 |
| Buzzer                |          D2 |

## Project Structure

```text
SelfDrivingRobot/
├── .editorconfig
├── .gitignore
├── platformio.ini
├── README.md
├── include/
├── lib/
├── src/
│   └── main.cpp
└── test/
```
## Build
Build the project using:

```bash
pio run
```

The project currently targets:

- **Board:** Arduino Uno
- **Platform:** Atmel AVR
- **Framework:** Arduino

## Upload

Connect the Arduino Uno to the computer via USB.

Upload the firmware using PlatformIO:

```bash
pio run --target upload
```

## Serial Debugging
The project uses serial output for debugging.

Current baud rate: 

```text
9600
```

## Development Status
The current firmware successfully builds under PlatformIO for Arduino Uno.
The project has been migrated from Arduino IDE to Visual Studio Code + PlatformIO without changing the robot's control logic.

## Future Work
- Hardware validation after migration
- Sensor testing
- Motor testing
- Full mission testing
- Further tuning of line-following parameters
- Further tuning of tunnel navigation parameters
- Competition-track validation

## License
License information will be added when the project licensing decision is finalized.


