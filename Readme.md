# Self-Balancing Robot 🤖

## Overview
A self-balancing robot that maintains upright position using sensor fusion and PID control. The project demonstrates the implementation of a two-wheeled balancing system with remote control capabilities.

![Self Balancing Robot](self_balancing_bot.png)

## 🛠️ Hardware Components
- Arduino Uno (ATmega 328P)
- MPU9050 (3-axis accelerometer + 3-axis gyroscope)
- RF Module for wireless communication
- Joystick controller
- DC Motors with encoders
- Motor drivers
- Battery system

## 🔄 Working Process
### Balance Control System
The robot uses a sophisticated balance control mechanism:
![Balance Process](Balancing_process.jpg)

### PID Control Implementation
The stability is maintained through PID (Proportional-Integral-Derivative) control:
![PID Process](PID_process.jpg)

## ⚙️ Key Features
- Real-time balance maintenance
- Wireless remote control
- User-friendly joystick interface
- Dynamic stability control
- Adjustable speed and direction

## 🎯 Implementation
The system continuously monitors the robot's inclination using the MPU9050 sensor and makes real-time adjustments through:
- Sensor data acquisition
- PID control algorithm
- Motor speed adjustment
- Wireless communication handling

## 🚀 Results
- Successfully maintains upright position
- Responds to remote control inputs
- Demonstrates stable movement in multiple directions
- Efficient wireless communication

## 👥 Project Team
- Khader Afeez - System Architecture & Integration
- Prakash - Hardware Design
- Jason Lobo - Control Systems
- Muhammad Arshad - Software Development
- Sagar RS - Testing & Documentation

## 📚 Technical Documentation
The robot employs a combination of sensors and controllers to maintain balance:
1. **Sensor Fusion**: MPU9050 provides accurate orientation data
2. **Control System**: PID controller implements balance algorithms
3. **Communication**: RF module enables remote operation
4. **User Interface**: Joystick provides intuitive control

## 🔧 Setup and Configuration
1. Install required Arduino libraries
2. Upload the firmware
3. Calibrate sensors
4. Test wireless communication
5. Adjust PID parameters as needed

## ⚠️ Important Notes
- Ensure proper battery voltage
- Calibrate sensors before operation
- Maintain clear RF communication range
- Regular maintenance recommended

---
*Project developed as part of robotics research and development initiative.*