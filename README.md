# Quadrotor Drone – Embedded Flight Control System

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

## Project Status

Roll and pitch PID controllers have been successfully tuned and validated through single-axis bench testing, demonstrating stable attitude regulation and disturbance rejection.

Yaw calibration, battery voltage monitoring, and free-flight validation remain under development.

## Engineering Skills Demonstrated

Embedded C, AVR microcontroller programming, control theory, sensor fusion, mechanical design, rapid prototyping, hardware integration, and experimental testing.
