/*
 * ============================================================
 * Autonomous Drone System — Main Firmware
 * Author : Harsh Kothari
 * Board  : Arduino Uno / Nano
 * Description: Quadcopter flight controller with PID stabilization
 * ============================================================
 */

#include <Wire.h>
#include <Servo.h>

// ── PIN DEFINITIONS ──────────────────────────────────────────
#define ESC_FRONT_LEFT   3
#define ESC_FRONT_RIGHT  5
#define ESC_REAR_LEFT    6
#define ESC_REAR_RIGHT   9

#define RC_THROTTLE_PIN  7
#define RC_ROLL_PIN      2
#define RC_PITCH_PIN     4
#define RC_YAW_PIN       8

// ── MPU-6050 REGISTERS ───────────────────────────────────────
#define MPU_ADDR        0x68
#define PWR_MGMT_1      0x6B
#define ACCEL_XOUT_H    0x3B
#define GYRO_XOUT_H     0x43

// ── PID CONSTANTS ─────────────────────────────────────────────
// Tune these values for your specific drone build
float Kp_roll  = 1.5,  Ki_roll  = 0.05, Kd_roll  = 12.0;
float Kp_pitch = 1.5,  Ki_pitch = 0.05, Kd_pitch = 12.0;
float Kp_yaw   = 3.0,  Ki_yaw   = 0.02, Kd_yaw   = 0.0;

// ── GLOBAL VARIABLES ─────────────────────────────────────────
Servo escFL, escFR, escRL, escRR;

// Sensor data
float accelX, accelY, accelZ;
float gyroX, gyroY, gyroZ;
float angleRoll, anglePitch;

// PID variables
float errorRoll,  prevErrorRoll,  integralRoll;
float errorPitch, prevErrorPitch, integralPitch;
float errorYaw,   prevErrorYaw,   integralYaw;

// RC input (microseconds)
int rcThrottle, rcRoll, rcPitch, rcYaw;

// Motor output
int motorFL, motorFR, motorRL, motorRR;

// Timing
unsigned long prevTime;
float dt;

// Calibration offsets
float gyroXoffset = 0, gyroYoffset = 0, gyroZoffset = 0;

// ─────────────────────────────────────────────────────────────
void setup() {
  Serial.begin(115200);
  Wire.begin();

  initMPU6050();
  calibrateGyro();
  initESCs();

  prevTime = micros();
  Serial.println("[DRONE] System initialized. Waiting for RC signal...");
}

// ─────────────────────────────────────────────────────────────
void loop() {
  // 1. Calculate time delta
  unsigned long currentTime = micros();
  dt = (currentTime - prevTime) / 1000000.0f;
  prevTime = currentTime;

  // 2. Read sensor data
  readMPU6050();

  // 3. Calculate angles from sensor fusion
  calculateAngles();

  // 4. Read RC input
  readRCInput();

  // 5. Compute PID corrections
  float rollCorrection  = computePID(rcRoll  - 1500, angleRoll,
                                     errorRoll,  prevErrorRoll,  integralRoll,
                                     Kp_roll,  Ki_roll,  Kd_roll);
  float pitchCorrection = computePID(rcPitch - 1500, anglePitch,
                                     errorPitch, prevErrorPitch, integralPitch,
                                     Kp_pitch, Ki_pitch, Kd_pitch);
  float yawCorrection   = computePID(rcYaw   - 1500, gyroZ,
                                     errorYaw,   prevErrorYaw,   integralYaw,
                                     Kp_yaw,   Ki_yaw,   Kd_yaw);

  // 6. Mix throttle + PID → motor outputs
  motorFL = rcThrottle - rollCorrection - pitchCorrection - yawCorrection;
  motorFR = rcThrottle + rollCorrection - pitchCorrection + yawCorrection;
  motorRL = rcThrottle - rollCorrection + pitchCorrection + yawCorrection;
  motorRR = rcThrottle + rollCorrection + pitchCorrection - yawCorrection;

  // 7. Clamp motor values to safe ESC range
  motorFL = constrain(motorFL, 1000, 2000);
  motorFR = constrain(motorFR, 1000, 2000);
  motorRL = constrain(motorRL, 1000, 2000);
  motorRR = constrain(motorRR, 1000, 2000);

  // 8. Safety: cut motors if throttle is too low
  if (rcThrottle < 1050) {
    motorFL = motorFR = motorRL = motorRR = 1000;
  }

  // 9. Write to ESCs
  escFL.writeMicroseconds(motorFL);
  escFR.writeMicroseconds(motorFR);
  escRL.writeMicroseconds(motorRL);
  escRR.writeMicroseconds(motorRR);

  // 10. Debug output (comment out in flight)
  debugPrint();

  // Target ~250Hz loop rate
  while (micros() - currentTime < 4000);
}

// ─────────────────────────────────────────────────────────────
// Initialize MPU-6050
void initMPU6050() {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(PWR_MGMT_1);
  Wire.write(0x00);  // Wake up MPU-6050
  Wire.endTransmission(true);
  delay(100);
  Serial.println("[IMU] MPU-6050 initialized.");
}

// ─────────────────────────────────────────────────────────────
// Calibrate gyroscope (keep drone still for 2 seconds)
void calibrateGyro() {
  Serial.println("[IMU] Calibrating gyro — keep drone still...");
  long sumX = 0, sumY = 0, sumZ = 0;
  int samples = 2000;
  for (int i = 0; i < samples; i++) {
    readMPU6050();
    sumX += gyroX;
    sumY += gyroY;
    sumZ += gyroZ;
    delay(1);
  }
  gyroXoffset = sumX / samples;
  gyroYoffset = sumY / samples;
  gyroZoffset = sumZ / samples;
  Serial.println("[IMU] Gyro calibration complete.");
}

// ─────────────────────────────────────────────────────────────
// Read raw sensor data from MPU-6050
void readMPU6050() {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(ACCEL_XOUT_H);
  Wire.endTransmission(false);
  Wire.requestFrom(MPU_ADDR, 14, true);

  int16_t rawAX = Wire.read() << 8 | Wire.read();
  int16_t rawAY = Wire.read() << 8 | Wire.read();
  int16_t rawAZ = Wire.read() << 8 | Wire.read();
  Wire.read(); Wire.read(); // Skip temperature
  int16_t rawGX = Wire.read() << 8 | Wire.read();
  int16_t rawGY = Wire.read() << 8 | Wire.read();
  int16_t rawGZ = Wire.read() << 8 | Wire.read();

  accelX = rawAX / 16384.0;
  accelY = rawAY / 16384.0;
  accelZ = rawAZ / 16384.0;
  gyroX  = (rawGX / 131.0) - gyroXoffset;
  gyroY  = (rawGY / 131.0) - gyroYoffset;
  gyroZ  = (rawGZ / 131.0) - gyroZoffset;
}

// ─────────────────────────────────────────────────────────────
// Complementary filter: fuse accelerometer + gyroscope
void calculateAngles() {
  float accelRoll  = atan2(accelY, accelZ) * 180.0 / PI;
  float accelPitch = atan2(-accelX, sqrt(accelY*accelY + accelZ*accelZ)) * 180.0 / PI;

  angleRoll  = 0.98 * (angleRoll  + gyroX * dt) + 0.02 * accelRoll;
  anglePitch = 0.98 * (anglePitch + gyroY * dt) + 0.02 * accelPitch;
}

// ─────────────────────────────────────────────────────────────
// Generic PID controller
float computePID(float setpoint, float actual,
                 float &error, float &prevError, float &integral,
                 float Kp, float Ki, float Kd) {
  error = setpoint - actual;
  integral += error * dt;
  integral = constrain(integral, -400, 400); // Anti-windup
  float derivative = (error - prevError) / dt;
  prevError = error;
  return (Kp * error) + (Ki * integral) + (Kd * derivative);
}

// ─────────────────────────────────────────────────────────────
// Read RC receiver PWM signals using pulseIn
void readRCInput() {
  rcThrottle = pulseIn(RC_THROTTLE_PIN, HIGH, 25000);
  rcRoll     = pulseIn(RC_ROLL_PIN,     HIGH, 25000);
  rcPitch    = pulseIn(RC_PITCH_PIN,    HIGH, 25000);
  rcYaw      = pulseIn(RC_YAW_PIN,      HIGH, 25000);

  // Default to safe values if no signal
  if (rcThrottle == 0) rcThrottle = 1000;
  if (rcRoll     == 0) rcRoll     = 1500;
  if (rcPitch    == 0) rcPitch    = 1500;
  if (rcYaw      == 0) rcYaw      = 1500;
}

// ─────────────────────────────────────────────────────────────
// Initialize and arm ESCs
void initESCs() {
  escFL.attach(ESC_FRONT_LEFT);
  escFR.attach(ESC_FRONT_RIGHT);
  escRL.attach(ESC_REAR_LEFT);
  escRR.attach(ESC_REAR_RIGHT);

  // Send minimum throttle signal to arm ESCs
  escFL.writeMicroseconds(1000);
  escFR.writeMicroseconds(1000);
  escRL.writeMicroseconds(1000);
  escRR.writeMicroseconds(1000);
  delay(3000); // Wait for ESC arming beeps
  Serial.println("[ESC] All ESCs armed.");
}

// ─────────────────────────────────────────────────────────────
// Serial debug output
void debugPrint() {
  static unsigned long lastPrint = 0;
  if (millis() - lastPrint > 100) {
    Serial.print("Roll:"); Serial.print(angleRoll, 2);
    Serial.print(" Pitch:"); Serial.print(anglePitch, 2);
    Serial.print(" | FL:"); Serial.print(motorFL);
    Serial.print(" FR:"); Serial.print(motorFR);
    Serial.print(" RL:"); Serial.print(motorRL);
    Serial.print(" RR:"); Serial.println(motorRR);
    lastPrint = millis();
  }
}
