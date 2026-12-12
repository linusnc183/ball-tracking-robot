# Autonomous Ball Tracking Robot

A two-wheeled autonomous robot that detects and follows a red ball in real time using a Raspberry Pi, OpenCV, and proportional motor control.

I built this project to explore computer vision, robotics, and autonomous navigation. After developing the original Raspberry Pi-based robot, I designed a custom motor controller PCB in KiCad to further develop my skills in electronics and PCB design.

## Demo

The following video demonstrates the original Raspberry Pi-based robot tracking and following a red ball.

https://github.com/user-attachments/assets/ed4e9871-f768-4ec5-b8f6-aebbd3194bc8

## Features

- Real-time red ball detection and tracking
- Proportional steering using visual feedback
- Differential drive motor control
- Ultrasonic obstacle avoidance
- Custom two-layer motor controller PCB design

## Technologies

| Category | Technologies |
|---|---|
| Programming | Python |
| Computer Vision | OpenCV, Picamera2, NumPy |
| Hardware | Raspberry Pi, DC motors, ultrasonic sensors |
| PCB Design | KiCad 9 |
| Communication | GPIO, PWM, UART |
| Control Systems | Proportional control |

## Computer Vision

The Raspberry Pi processes camera frames in real time using Picamera2 and OpenCV to locate and track a red ball.

### Image Processing Pipeline

1. Capture camera frames at a resolution of 640 × 480.
2. Convert each frame to HSV color space.
3. Apply color thresholds to isolate red objects.
4. Identify contours and select the largest valid target.
5. Calculate the center position and apparent radius of the ball.
6. Generate movement commands based on the detected position.

HSV color space allows the detection algorithm to separate color information from brightness, making it easier to identify the target under varying lighting conditions.

Since red occupies both ends of the OpenCV hue spectrum, two separate HSV masks are combined to capture the full range of red hues.

## Motor Control

### Proportional Steering

The robot uses proportional control to continuously adjust its heading based on the horizontal position of the ball within the camera frame.

The horizontal tracking error is calculated using:

$$
e = x_{ball} - x_{center}
$$

The steering correction is calculated using:

$$
u = K_p e
$$

Where:

- $x_{ball}$ is the horizontal position of the detected ball
- $x_{center}$ is the horizontal center of the camera frame
- $K_p$ is the proportional gain
- $u$ is the steering correction

The steering correction adjusts the relative speeds of the left and right motors.

Larger tracking errors produce stronger steering corrections, while smaller errors allow the robot to make finer adjustments as it approaches the target.

### Differential Drive

The robot uses two independently controlled DC motors to achieve forward movement and steering.

By varying the relative speeds of the two motors, the robot can continuously adjust its direction while following the ball.

### Obstacle Avoidance

Three ultrasonic sensors provide distance measurements around the robot.

The robot uses these measurements to detect nearby obstacles and adjust its movement during navigation.

## Raspberry Pi Software

The computer vision and navigation software is written in Python.

[View Python Source Code](software/RaspberryPi/ball_tracking.py)

### Libraries

| Library | Purpose |
|---|---|
| OpenCV | Image processing, color masking, and contour detection |
| Picamera2 | Raspberry Pi camera interface |
| NumPy | Numerical operations and image array processing |
| PySerial | Serial communication for the proposed controller upgrade |
| gpiozero | GPIO motor control and ultrasonic sensor interfacing |

### Detection Parameters

The current Python implementation uses the following configurable parameters.

| Parameter | Value |
|---|---|
| Camera resolution | 640 × 480 |
| Minimum ball radius | 8 pixels |
| Steering dead zone | ±40 pixels |
| Forward movement threshold | Radius below 30 pixels |
| Reverse movement threshold | Radius above 70 pixels |
| Ball loss timeout | 1 second |

The current implementation uses direct Raspberry Pi GPIO and PWM motor control, with optional UART communication support for future integration with the custom motor controller PCB.

## Custom Motor Controller PCB

After developing the original robot, I designed a custom two-layer motor controller PCB in KiCad 9 to explore dedicated motor control hardware, embedded electronics, and PCB layout.

The design includes a microcontroller, dual-channel motor driver, voltage regulation, sensor interfaces, and communication circuitry on a single board.

**Project status:** The schematic, PCB layout, Gerber files, and bill of materials are complete. Fabrication, assembly, and hardware validation are pending.

### PCB 3D Render

![PCB 3D Render](docs/images/pcb-3d-render.png)

### PCB Layout

![PCB Layout](docs/images/pcb-layout.png)

### Hardware Architecture

![Block Diagram](docs/images/block-diagram.png)

### Hardware Specifications

| Component | Specification |
|---|---|
| Microcontroller | STM32G431CBTx |
| Motor Driver | TB6612FNG |
| Voltage Regulator | AP2112K-3.3 |
| Power Input | USB-C |
| Logic Voltage | 3.3 V |
| Motor Channels | 2 |
| Communication | UART |
| Encoder Inputs | 2 quadrature encoders |
| Programming Interface | SWD |
| PCB Layers | 2 |
| Design Software | KiCad 9 |

## Schematic Design

The schematic is organized into six hierarchical sheets, each corresponding to a hardware subsystem.

### Power Supply

![Power Section](docs/images/power-section.png)

The power subsystem provides voltage regulation, input protection, and power distribution.

- USB-C power input with 5.1 kΩ CC pull-down resistors
- Resettable 2 A polyfuse for overcurrent protection
- SMF5V0A TVS diodes for transient voltage protection
- AP2112K-3.3 LDO voltage regulator
- Bulk and decoupling capacitors for supply filtering
- Power indicator LEDs and voltage test points

### Motor Driver

![Motor Driver Section](docs/images/motor-driver-section.png)

The TB6612FNG dual H-bridge motor driver provides independent control of two DC motors.

The design includes:

- Independent PWM speed control
- GPIO-based motor direction control
- Motor driver standby control
- Bulk capacitance on the motor supply
- Motor output protection circuitry

### Sensors

![Sensors Section](docs/images/sensors-section.png)

The sensor subsystem includes interfaces for ultrasonic distance sensing and quadrature wheel encoders.

The encoder inputs provide the hardware foundation for future closed-loop wheel velocity control.

### Microcontroller

![STM32 Section](docs/images/stm32-section.png)

The STM32G431CBTx is an ARM Cortex-M4 microcontroller selected for its processing capabilities and integrated timer peripherals.

The microcontroller schematic includes:

- Power supply decoupling
- Reset and boot configuration circuitry
- PWM motor control connections
- Quadrature encoder inputs
- UART communication
- Ultrasonic sensor interfaces

### Raspberry Pi Interface

![Raspberry Pi Section](docs/images/raspberry-pi-section.png)

The Raspberry Pi interface provides a UART connection between the Raspberry Pi and the custom motor controller.

The design includes 3.3 V logic-level communication and series resistors on the UART signal lines.

### Debug Interface

![Debug Section](docs/images/debug-section.png)

An SWD programming header provides access to the microcontroller for future programming and debugging using an ST-Link.

## PCB Design Files

| File | Description |
|---|---|
| [KiCad Project](hardware/PCB/KiCad/) | Complete schematic and PCB layout |
| [Schematic PDF](hardware/PCB/schematic.pdf) | Electrical schematic |
| [Gerber Files](hardware/PCB/Gerbers/) | PCB manufacturing files |
| [Bill of Materials](hardware/PCB/BOM/Ball_Tracking_Robot_BOM.csv) | Component list and footprints |

## Repository Structure

    ball-tracking-robot/
    ├── README.md
    ├── hardware/
    │   └── PCB/
    │       ├── KiCad/
    │       ├── Gerbers/
    │       ├── BOM/
    │       └── schematic.pdf
    ├── software/
    │   └── RaspberryPi/
    │       └── ball_tracking.py
    └── docs/
        ├── images/
        └── videos/

## Future Improvements

- Fabricate and assemble the custom motor controller PCB
- Validate power regulation and motor driver circuitry
- Integrate quadrature encoders for closed-loop velocity control
- Improve ball detection under varying lighting conditions
- Implement automatic color calibration
- Improve obstacle avoidance and navigation
- Collect and analyze tracking performance data
