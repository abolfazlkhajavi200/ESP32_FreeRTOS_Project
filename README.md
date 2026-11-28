# ESP32 FreeRTOS Safety Monitoring System

## Overview
This project is an ESP32-C3 based real-time safety monitoring and alert system developed using FreeRTOS. It monitors the distance from nearby obstacles and the device's tilt angle using two sensors, evaluates safety conditions, and provides visual alerts when abnormal conditions are detected.

The system uses independent FreeRTOS tasks to perform sensor readings, angle calculations, safety evaluation, and LED control concurrently.

## Hardware Components
- ESP32-C3 Super Mini
- MPU9250 – Accelerometer and gyroscope sensor
- VL53L1X – Time-of-Flight distance sensor
- LED
- 560Ω resistor
- Breadboard and jumper wires

## Software and Technologies
- Arduino Framework
- C++
- FreeRTOS
- I2C Communication
- Arduino IDE

## Main Features
- Real-time distance measurement
- Tilt angle monitoring
- Sensor calibration
- Concurrent task execution using FreeRTOS
- Safety condition evaluation
- Abnormal distance detection
- LED-based warning system
- Serial Monitor status reporting

## FreeRTOS Task Structure

| Task | Description |
|---|---|
| Task 1 | Reads distance data from the VL53L1X sensor |
| Task 2 | Reads MPU9250 data and calculates the tilt angle |
| Task 3 | Evaluates safety conditions and reports system status |
| Task 4 | Controls the LED warning indicator |

## Safety Logic

The system considers the operating condition normal when:

- Distance is greater than or equal to 50 cm.
- Tilt angle is less than 20 degrees.

If either condition is violated, the warning system is activated.

Sensor errors and invalid readings are also considered in the safety evaluation.

### LED Status
- LED OFF: Normal operating condition.
- LED ON: Warning or abnormal condition.

## Potential Applications
- Quadcopter and UAV safety monitoring
- Obstacle proximity detection
- Landing distance monitoring
- Tilt and orientation monitoring
- Mobile robotics
- Embedded real-time safety systems

## Project Limitations
This project currently provides monitoring and visual alerts. It does not directly control motors, flight stabilization, or automatic obstacle avoidance.

Further development and testing are required before practical deployment in UAVs or other safety-critical systems.

## Future Improvements
- Adding a buzzer for audio alerts
- Wireless monitoring through Wi-Fi or Bluetooth
- Sending sensor data to a dashboard
- Configurable safety thresholds
- Data logging and performance monitoring
- Integration with a flight controller

## Author
Developed as an embedded systems project using ESP32-C3 and FreeRTOS.
