# 5+1 DOF Robotic Arm Control System
A prototype robotic arm control system I made for my A Level Computer Science coursework. It features a GUI ran on a laptop with forwards and inverse kinematics, displaying a graphical representation of the arm. The calculated angles are then validated and, if valid, sent to an esp32 through serial connection, which then moves the arm.

## Features
- Forwards kinematics: input servo angles -> output end-effector coordinates
- Inverse kinematics: input target coordinates (x, y, z) -> output required servo angles
- 3D visualisation of the arms position for both forwards and inverse kinematics
- Validation of whether solutions are within servo range
- Password-hashed user login with an SQLite database
- Sends servo angles to the arm over serial connection using pyserial

## Hardware
- Keyestudio ESP32 Plus
- 6x MG996R servos
- Emergency stop button
- Breadboard
- 5V Power Supply

## Software Requirements
- Python 3.x with the following packages:
  - matplotlib
  - pyserial
  - tkinter
  - math
  - numpy
  - hashlib
  - sqlite3
  - serial
  - time
- Arduino IDE (+Platform IO if programming in CLion)


## Author
Zain Shamsee

Student at King's College London studying Natural Sciences BSc

www.linkedin.com/in/zain-shamsee-0a1b3b379
