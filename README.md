# RoboSync-Embedded-Automation-System
STM32-based automated conveyor and pick-and-place system with stepper motor control, object detection and fault monitoring.

# RoboSync – Embedded Automation System

## Project Overview
RoboSync is an STM32-based automated conveyor and pick-and-place system developed using the Arduino framework and simulated in Wokwi.

## Hardware Components
- STM32 Nucleo C031C6
- 3 Stepper Motors
- 3 A4988 Motor Drivers
- Servo Motor
- Object Detection Push Button
- Axis Stall Detection Switch
- Conveyor Jam Detection Switch
- Fault Indicator LED

## Working Principle
1. Object detection generates an event.
2. Conveyor moves the object.
3. X and Y axes move towards the pick position.
4. Servo gripper picks the object.
5. The axes move towards the destination.
6. The gripper releases the object.
7. The system returns to its home position.

## Key Features
- Cooperative task scheduling
- Interrupt-based event handling
- Event queue management
- Automated motor control
- Fault detection and recovery
- Serial monitoring and performance analysis

## Software and Tools
- Embedded C/C++
- STM32
- Arduino Framework
- Wokwi Simulator

## Simulation Results
Add actual simulation screenshots and measured results here.

## Project Files
- sketch.ino – Firmware
- diagram.json – Circuit configuration
- libraries.txt – Library requirements
- docs/ – Presentation and technical report
- evidence/ – Simulation screenshots

## Limitations
This project is validated through simulation. Physical hardware performance and mechanical accuracy require further testing.

## Author
Hemachandran R
