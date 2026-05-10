# 🚁 Autonomous Drone System

> A fully functional autonomous drone built from scratch using Arduino — integrating hardware assembly, embedded firmware, and sensor calibration for stable autonomous flight.

![Arduino](https://img.shields.io/badge/Arduino-00979D?style=for-the-badge&logo=arduino&logoColor=white)
![C++](https://img.shields.io/badge/C++-00599C?style=for-the-badge&logo=cplusplus&logoColor=white)
![Embedded Systems](https://img.shields.io/badge/Embedded_Systems-FF6F00?style=for-the-badge)
![Certification](https://img.shields.io/badge/Certified-NIT_Kurukshetra-green?style=for-the-badge)

---

## 📌 Overview

This project involves designing, assembling, and programming a fully autonomous drone from the ground up. The drone integrates a custom flight controller, Electronic Speed Controllers (ESC), brushless motors, and a multi-axis IMU sensor to achieve stable, controlled flight.

The project was successfully demonstrated and received a **certification from NIT Kurukshetra**.

---

## ✨ Features

- ✅ Full hardware assembly from scratch (frame, motors, ESC, FC)
- ✅ IMU sensor calibration for roll, pitch, and yaw stability
- ✅ PID control loop implementation for smooth flight
- ✅ Real-time sensor data processing via Arduino
- ✅ Arming/disarming safety sequence
- ✅ Throttle, pitch, roll, yaw control via RC receiver input

---

## 🛠️ Tech Stack

| Component | Details |
|-----------|---------|
| Microcontroller | Arduino Uno / Nano |
| Language | C++ (Arduino Framework) |
| Flight Controller | Custom PID-based FC |
| Sensors | MPU-6050 (6-axis IMU) |
| Motors | Brushless DC (BLDC) × 4 |
| ESC | 30A ESC × 4 |
| Power | LiPo Battery (3S / 11.1V) |
| Frame | 450mm Quadcopter Frame |

---

## 📁 Project Structure

```
autonomous-drone-system/
│
├── src/
│   ├── main.ino              # Main Arduino sketch
│   ├── pid_controller.ino    # PID algorithm implementation
│   ├── sensor_calibration.ino# IMU calibration routines
│   └── esc_setup.ino         # ESC initialization & signal mapping
│
├── docs/
│   ├── wiring_diagram.md     # Full wiring guide
│   ├── component_list.md     # Bill of Materials (BOM)
│   └── calibration_steps.md  # Step-by-step calibration guide
│
├── images/
│   └── (add your drone photos here)
│
└── README.md
```

---

## ⚙️ How It Works

### 1. Sensor Input
The **MPU-6050** reads angular velocity and acceleration across 3 axes (X, Y, Z) and transmits data to the Arduino via I2C protocol.

### 2. PID Control Loop
A **Proportional-Integral-Derivative (PID)** controller processes sensor data to calculate the correction needed for each axis to maintain stable flight.

```cpp
// Simplified PID logic
error = setpoint - actual_angle;
P = Kp * error;
I += Ki * error * dt;
D = Kd * (error - prev_error) / dt;
output = P + I + D;
```

### 3. ESC Signal Output
Corrected values are mapped to **PWM signals** (1000–2000µs) sent to each of the 4 ESCs, which control motor speeds independently to stabilize the drone.

### 4. RC Input
RC receiver channels are decoded and mixed with PID output to translate pilot commands into controlled motor responses.

---

## 🔌 Wiring Overview

```
Arduino → MPU-6050   : SDA → A4, SCL → A5, VCC → 3.3V
Arduino → ESC 1-4   : Digital Pins 3, 5, 6, 9 (PWM capable)
RC Receiver → Arduino: CH1(Roll)→D2, CH2(Pitch)→D4, CH3(Throttle)→D7, CH4(Yaw)→D8
LiPo → BEC → Arduino : 5V regulated power supply via BEC
```

---

## 🚀 Getting Started

### Prerequisites
- Arduino IDE 1.8+ or Arduino IDE 2.x
- Libraries: `Wire.h` (built-in), `Servo.h` (built-in)

### Steps
1. Clone this repository
   ```bash
   git clone https://github.com/Harshkothari15/autonomous-drone-system.git
   ```
2. Open `src/main.ino` in Arduino IDE
3. Follow `docs/calibration_steps.md` to calibrate your ESCs
4. Upload to Arduino board (select correct board + COM port)
5. Complete sensor calibration before arming

> ⚠️ **Safety Warning**: Always remove propellers during initial testing. Never arm the drone indoors without proper safety measures.

---

## 🏆 Certification

This project was submitted and demonstrated at **NIT Kurukshetra**, receiving an official certification for successful completion of the Drone Building & Programming workshop.

---

## 📬 Contact

**Harsh Kothari** — [LinkedIn](https://www.linkedin.com/in/harsh-kothari-22b827323/) · [GitHub](https://github.com/Harshkothari15)
