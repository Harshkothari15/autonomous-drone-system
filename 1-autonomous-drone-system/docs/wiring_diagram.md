# 🔌 Wiring Diagram & Connection Guide

## Overview Diagram (Text-Based)

```
                    ┌─────────────────────────────┐
                    │        LiPo Battery          │
                    │       3S 11.1V 2200mAh       │
                    └────────────┬────────────────-┘
                                 │ XT60
                    ┌────────────▼────────────────-┐
                    │   Power Distribution Board    │
                    │           (PDB)               │
                    └──┬──────┬──────┬──────┬──────┘
                       │      │      │      │
                    ESC1    ESC2   ESC3   ESC4
                    (FL)    (FR)   (RL)   (RR)
                       │      │      │      │
                    Motor1  Motor2 Motor3 Motor4

                    PDB → BEC (5V) → Arduino VIN
```

## Arduino Pin Connections

### MPU-6050 (IMU Sensor)
```
MPU-6050 Pin   →   Arduino Pin
─────────────────────────────
VCC            →   3.3V
GND            →   GND
SDA            →   A4
SCL            →   A5
INT            →   (optional) D2
```

### ESC Signal Wires (to Arduino PWM pins)
```
ESC            →   Arduino Pin
─────────────────────────────
ESC Front-Left  →   D3  (PWM)
ESC Front-Right →   D5  (PWM)
ESC Rear-Left   →   D6  (PWM)
ESC Rear-Right  →   D9  (PWM)
```
> Each ESC signal wire: White/Yellow = Signal, Red = +5V (don't connect if using BEC), Black = GND

### RC Receiver
```
RC Channel     →   Arduino Pin
─────────────────────────────
CH1 (Roll)     →   D2
CH2 (Pitch)    →   D4
CH3 (Throttle) →   D7
CH4 (Yaw)      →   D8
GND            →   GND
```

### Power Rails
```
BEC 5V Output  →   Arduino VIN (or 5V pin)
BEC GND        →   Arduino GND
```

## ⚠️ Important Notes
1. **Never power the Arduino from USB while ESCs are connected to battery** — use BEC only.
2. **Remove propellers** during all bench testing and calibration.
3. **Verify motor rotation direction** before installing props — use Arduino Serial Monitor to spin each motor independently at low throttle (1100µs).
4. **CW/CCW propeller placement matters** — wrong props = drone flips immediately on takeoff.
5. **Keep wiring short and tidy** — excess wire length adds weight and vibration noise.
