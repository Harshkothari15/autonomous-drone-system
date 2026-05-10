# ⚙️ Calibration & Setup Guide

Follow these steps **in order** before your first flight.

---

## Step 1 — ESC Calibration

> Must be done once when using a new ESC or new Arduino.

1. Open `src/main.ino` — temporarily comment out `initESCs()` in `setup()`
2. Upload a simple sketch that sends **2000µs** to all ESC pins
3. Connect battery — you'll hear fast beeps (high throttle detected)
4. Quickly change signal to **1000µs**
5. Hear confirmation beeps — ESCs are now calibrated
6. Restore original sketch and re-upload

---

## Step 2 — Gyroscope Calibration

The firmware handles this **automatically on startup**:
- Place the drone on a flat, still surface
- Power on and wait for Serial Monitor message: `[IMU] Gyro calibration complete.`
- Do **not** move the drone for the first ~2 seconds after power-on

---

## Step 3 — Motor Direction Check

> Remove propellers before this step!

Upload the motor test sketch (or temporarily modify `loop()` to spin each motor at 1150µs one at a time):

```
Viewed from above:
      FRONT
  [M1 CCW] [M2 CW]
  [M3  CW] [M4 CCW]
      BACK

M1 = Front-Left  → Counter-Clockwise
M2 = Front-Right → Clockwise
M3 = Rear-Left   → Clockwise
M4 = Rear-Right  → Counter-Clockwise
```

To reverse a motor: swap **any two** of the three motor phase wires at the ESC.

---

## Step 4 — PID Tuning

Start with conservative values and increase gradually:

```cpp
// Recommended starting values (in main.ino)
float Kp_roll  = 1.5,  Ki_roll  = 0.05, Kd_roll  = 12.0;
float Kp_pitch = 1.5,  Ki_pitch = 0.05, Kd_pitch = 12.0;
float Kp_yaw   = 3.0,  Ki_yaw   = 0.02, Kd_yaw   = 0.0;
```

**Tuning symptoms:**
| Symptom | Fix |
|---------|-----|
| Oscillating rapidly | Reduce Kp |
| Slow to correct, drifts | Increase Kp |
| Overcorrects and bounces | Increase Kd |
| Constant offset (never reaches setpoint) | Increase Ki slightly |

---

## Step 5 — Pre-flight Checklist

- [ ] Props securely mounted (correct CW/CCW placement)
- [ ] All connections tight (no loose wires)
- [ ] Battery fully charged (11.1V for 3S)
- [ ] RC Tx turned ON before connecting battery
- [ ] Arming sequence: throttle down + yaw right (hold 3 sec)
- [ ] Fly in open area away from people
