# Quadrotor Drone – Embedded Flight Control System
<img width="677" height="413" alt="image" src="https://github.com/user-attachments/assets/486783e3-785c-43bc-a168-4d806ff73e9c" />

## Project Overview

Developed as part of my Robotics and Embedded Systems capstone at Toronto Metropolitan University, this project focuses on the mechanical design, hardware integration, embedded programming, and flight control of a custom-built quadrotor.

The flight controller was programmed from scratch in bare-metal C, using direct register manipulation rather than Arduino abstraction libraries.

## Hardware

- ATmega2560 (Arduino Mega)
- MPU-9250 9-axis IMU
- FlySky FS-iA6 radio receiver
- Four brushless DC motors
- 4-in-1 Electronic Speed Controller (ESC)
- 3D-printed quadrotor frame

## Key Features

- Real-time 100 Hz control loop
- Multi-axis PID control
- Complementary filter for attitude estimation
- Asynchronous I2C communication
- Interrupt-driven UART and i-BUS communication
- Hardware PWM motor control
- Quad-X motor mixing
- Safety arming logic and integral anti-windup
- Serial telemetry and diagnostics

## Firmware Development & Task Codes

The firmware was developed through five progressive stages, allowing individual subsystems to be tested before full system integration.

| Task | Description |
|---|---|
| Task 1 – IMU | Sensor initialization, gyroscope calibration, and attitude estimation using a complementary filter. |
| Task 2 – Radio Communication | Decoding FlySky i-BUS receiver signals using interrupt-driven UART communication. |
| Task 3 – Motor Mixing | Implementation and simulation of Quad-X motor mixing and proportional control. |
| Task 4A – ESC Calibration | Hardware PWM generation, ESC calibration, and direct motor control using the radio transmitter. |
| Task 4B – Serial Motor Control | Motor speed control through commands transmitted from a computer. |
| Task 4C – Closed-Loop Control | Integration of IMU feedback, radio commands, and physical motor control. |
| Task 5 – PID Flight Controller | Implementation of a non-blocking, real-time PID controller with safety arming and integral anti-windup. |
## Roll & Pitch PID Tests

### Roll Test
(https://www.dropbox.com/scl/fi/3nyrwsegqtu2dyerawglw/Roll-Test.mp4?rlkey=vd1uc6nikvqm62tu9pq4v0iho&st=rbhj1fla&dl=0)
### Pitch Test
(https://www.dropbox.com/scl/fi/6akky6vacggl4wnnjj9nr/Pitch-Test.mp4?rlkey=q9e4qlkgbtic9v93d5b8iy4ar&st=5hclua2n&dl=0)
## Project Status

Roll and pitch PID controllers have been successfully tuned and validated through single-axis bench testing, demonstrating stable attitude regulation and disturbance rejection.

Yaw calibration, battery voltage monitoring, and free-flight validation remain under development.

## Engineering Skills Demonstrated

- Embedded C and bare-metal AVR programming
- Microcontroller register manipulation
- Interrupt-driven programming
- Real-time embedded systems
- PID control and sensor fusion
- Serial communication protocols (UART, I2C, i-BUS)
- Electromechanical system integration
- Mechanical design and rapid prototyping
- Experimental testing and troubleshooting
