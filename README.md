# LeGlove

LeGlove is a wireless gesture-controlled robotic arm system designed to provide intuitive remote manipulation in hazardous environments and assistive technology applications.

The system uses a wearable glove equipped with motion and grip sensors to capture natural hand movements and replicate them on a robotic arm in real time. Sensor data is processed by an ESP32-S3 microcontroller and transmitted wirelessly using ESP-NOW to a receiver that controls a Hiwonder LeArm robotic platform.

---

## Features

- Real-time gesture-based robotic arm control
- Wireless communication using ESP-NOW
- 50 Hz control update rate
- IMU-based orientation tracking (roll, pitch, yaw)
- Flex sensor grip detection
- Adjustable arm reach control
- Low-latency ESP32 architecture
- FreeRTOS-based task scheduling

---

## Hardware

### Glove Controller

- ESP32-S3
- Adafruit BNO055 9-DOF IMU
- Flex sensor
- Reach control potentiometer
- Battery power supply

### Robotic Arm Receiver

- ESP32-WROOM-32D
- Hiwonder LeArm robotic arm
- UART interface to arm controller

---

## System Overview

1. Sensors capture hand orientation and grip intent.
2. The ESP32-S3 processes sensor data.
3. Data is packed into a fixed 16-byte payload.
4. Payload is transmitted wirelessly using ESP-NOW.
5. The receiver converts orientation and reach data into Cartesian coordinates.
6. Inverse kinematics determine the required joint angles.
7. Servo commands are sent to the robotic arm.

---

## Data Packet Format

| Field | Type | Bytes |
|---------|---------|---------|
| Roll | float | 4 |
| Pitch | float | 4 |
| Yaw | float | 4 |
| Reach (mm) | uint16_t | 2 |
| Grip (%) | uint8_t | 1 |
| Sequence Number | uint8_t | 1 |

Total packet size: **16 bytes**

---

## Repository Structure

```text
.
├── LeArm_Receiver/
│   ├── Config.h
│   ├── Hiwonder.hpp
│   └── ...
└── README.md
```

---

## Applications

- Hazardous materials handling
- Remote inspection
- Manufacturing automation
- Assistive technology
- Educational robotics
- Human-machine interface research

---

## Future Work

- Haptic feedback integration
- Computer vision assisted targeting
- ESP-NOW packet encryption
- Multi-platform robotic arm support
- Improved calibration and tracking

---

## Team

- Soren Keck
- Sukhraj Johal
- Ayush Maral
- Alan Lee

---

## License

Developed as part of EEC 136AB at UC Davis.
