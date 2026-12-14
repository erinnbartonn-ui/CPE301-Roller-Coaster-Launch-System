# CPE301-Roller-Coaster-Launch-System
Six-coil electromagnetic roller coaster launch system using the ATmega2560 microcontroller. CPE 301 Final Project – Group 50.
# Roller Coaster Electromagnetic Launch System

## CPE 301 – Embedded Systems Design
University of Nevada, Reno

**Group 50**

### Team Members
- Erin Barton
- Greyson Will
- Retuz Ahmed

## Project Overview

This project implements an electromagnetic roller coaster launch system using an ATmega2560 microcontroller. Six Hall effect sensors detect the position of the roller coaster cart and trigger corresponding electromagnetic coils through MOSFET switching circuits.

## System Features

- Six electromagnetic coils
- Six digital Hall effect sensors
- Four operating states: OFF, IDLE, ACTIVE, and ERROR
- Register-level GPIO, ADC, and UART programming
- Interrupt-controlled START button
- OFF and RESET buttons
- Four state indicator LEDs
- Potentiometer-controlled coil activation duration
- 16x2 LCD display
- Periodic LCD updates at 60-second intervals in IDLE, ACTIVE, and ERROR
- DS3231 real-time clock
- Timestamped UART event logging
- Sensor fault detection and error recovery

## Hardware

| Component | Quantity |
|---|---:|
| Arduino Mega 2560 | 1 |
| Electromagnetic coils | 6 |
| A3144 Hall effect sensors | 6 |
| MOSFETs | 6 |
| Flyback diodes | 6 |
| Resistors (330 Ω ×6, 10 kΩ ×6, 220 Ω ×4) | 16 |
| Push buttons | 3 |
| LEDs | 4 |
| Potentiometers | 2 |
| 16x2 LCD | 1 |
| DS3231 RTC | 1 |
| External DC power supply | 1 |

## Software Requirements

- Arduino IDE
- Arduino AVR Boards package
- RTClib by Adafruit
- Adafruit BusIO
- Wire library

## Operating Instructions

1. Upload the Arduino sketch to the Arduino Mega 2560.
2. Open the Serial Monitor at 9600 baud.
3. Press START to transition from OFF to IDLE.
4. Adjust the potentiometer to control the coil activation duration.
5. Move the cart past the Hall effect sensors to trigger the corresponding coils.
6. Press OFF to disable the system.
7. Press RESET to recover from an error after correcting the fault.

## Project Documentation

CPE301_Group50_Final_Project_Report.pdf, which is in the submission, contains the system schematic, component list, state diagram, experimental results, environmental and energy impact analysis, and conclusion.

## Demonstration Video

Part 1: https://drive.google.com/file/d/1aqHe15NvNMcNvUJVTcdoWYr5m_udi4yD/view

Part 2: https://drive.google.com/file/d/1U_u0kBSePdDxRwr9bspmZQHobgfvH0iG/view 


