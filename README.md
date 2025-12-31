# Line Follower Robot (LFR)
## PID Control with Integrated Transporter Controller

---

## Overview
This repository contains the implementation and documentation of a **Line Follower Robot (LFR)** system using a **PID control algorithm** combined with an **integrated transporter controller**.

The system utilizes **10 infrared (IR) sensors** to detect the line position and applies PID-based correction to maintain **stable and accurate line tracking**, while simultaneously managing the transporter mechanism.

In addition, the robot can be operated via a **remote control application developed using Kodular**, enabling external control and system testing.

---

## System Description

### Line Following Control
The line following mechanism is based on a **PID (Proportional–Integral–Derivative) controller** that uses input from a **10 IR sensor array** to determine the robot’s position relative to the line.

The robot is designed to detect a **white line on a black surface**, with the following sensor characteristics:

- **Black surface** → sensor value ≈ **0**
- **White line** → sensor value **> 100**

The sensor values are processed to calculate an **error value** representing the deviation of the robot from the center of the line.  
This error is then used by the PID controller to dynamically adjust motor speed.

By applying PID control, the system achieves:
- stable line tracking  
- smoother motor response  
- improved accuracy when handling curves and path deviations  

---

### Transporter Controller
The transporter controller is integrated into the **same firmware** and operates in coordination with the LFR movement.  
This integration allows the robot to perform **line following and transporter actions within a single control system**.

---

### Sensor Configuration
- **Number of sensors:** 10 IR sensors  
- Sensor data is processed to determine **line position and error value**  
- Sensor connections and pin mapping are documented using a **schematic diagram designed in EasyEDA**

---

## Remote Control System
The remote control system is developed using **Kodular** and consists of:
- Visual block-based programming logic  
- A simple user interface for robot control  

Screenshots of both the **Kodular code blocks** and the **remote control UI** are provided for documentation purposes.

---

## Repository Structure

```text
LFR-PID-Transporter/
│
├── code/
│   └── lfr_pid_transporter.ino
│
├── schematic/
│   └── lfr_10_ir_sensor_schematic.png
│
├── remote_control/
│   ├── code/
│   │   ├── kodular_blocks_1.png
│   │   └── kodular_blocks_2.png
│   └── ui/
│       └── rc_ui.png
│
└── README.md

```

## Directory Description 

### `code/`
Contains the main firmware source code, which includes:
- PID algorithm for line following  
- Transporter control logic  
- Sensor data processing and actuator control  

### `schematic/`
Contains the schematic diagram of the **10 IR sensor array**, used to document hardware connections and system architecture.

### `remote_control/`
Contains documentation of the remote control application:
- `code/` → Kodular block programming screenshots  
- `ui/` → Remote control user interface design  

---

## Notes
- This repository focuses on **control system implementation and system integration**.
- Hardware documentation is provided in the form of **schematic diagrams**, not PCB layouts.
- The firmware is intentionally kept in **a single file** to simplify understanding and evaluation.
