# Two-Motor Closed-Loop Speed Control Vehicle

## Project Overview
This course project focuses on the modelling, simulation, and hardware implementation of a two-motor vehicle with independent closed-loop speed control. Encoder feedback is used to measure each motor's speed, and the controller adjusts the motor inputs to track the reference speed.

## Repository Contents

### 1. Simulation Simulink Models
These Simulink models are intended for **simulation only**, not for direct hardware operation. They can be used to study the system response and evaluate the control strategy.

### 2. SolidWorks Model
The SolidWorks model used to design the vehicle chassis and components for **3D printing** is included in this repository.

### 3. Arduino Code
The Arduino code for the hardware implementation is provided. It is intended to work with **proper controller tuning and the required hardware connections**.

### 4. Open-Loop Simulink Model
The open-loop Simulink model can be used to characterize the motors by applying an input and observing the speed response. This data can help determine motor characteristics and estimate the motor transfer function.

### 5. MATLAB Transfer-Function Estimation Code
MATLAB code is included to estimate the motor transfer function using two approaches:
- The tangent method
- Iterative estimation using the MATLAB `tfest` function

### 6. Hardware Simulink Model
The hardware Simulink model is provided for running the control system on the physical vehicle. Its performance depends on using suitable controller tuning and the correct hardware configuration.

### 7. Project Report
The project report prepared for the course is included. It describes the project, modelling, controller design, implementation, and results.

## How to Use the Project

- Use the **simulation Simulink models** to study and test the control system in simulation.
- Use the **open-loop model** and MATLAB scripts to characterize the motors and estimate their transfer functions.
- Use either the **Arduino code** or the **hardware Simulink model** for the hardware implementation. They are alternative ways to run the controller; do not use both to control the Arduino at the same time.
- For hardware operation, check the wiring, board configuration, encoder settings, and controller tuning before running the vehicle.

## Hardware and Software

**Hardware**
- Arduino Mega 2560
- DC geared motors with encoders
- L298N motor driver
- 3D-printed vehicle chassis and components

**Software**
- MATLAB
- Simulink
- SolidWorks
- Arduino IDE

## Notes
- The simulation models are separate from the hardware implementation models.
- The hardware model and Arduino code require appropriate controller tuning and matching hardware configuration.
- The report is included for reference as part of the course project.

## Course Project
This repository contains the files and documentation prepared for the course project. Please refer to the report for further details about the system design, modelling, implementation, and experimental results.