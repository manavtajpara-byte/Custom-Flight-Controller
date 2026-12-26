/*
 * Bhramaputra 4.0 - Phase 1 Testing Flight Controller (Arduino Nano)
 * ------------------------------------------------------------------
 * Purpose: Bench proof-of-concept for 6-DOF PID + 8-thruster mixing.
 * Hardware:
 *   - Arduino Nano (ATmega328P)
 *   - MPU-6050 IMU (I2C addr 0x68 on A4/A5)
 *   - Blue Robotics Bar30 / MS5837 Pressure Sensor (I2C addr 0x76 via 5V<->3.3V shifter)
 *   - 8x Bidirectional ESCs on D2-D9 (using Servo.h, 1100-1900 us, neutral 1500 us)
 *
 * Library required: "BlueRobotics MS5837 Library" (install via Arduino Library Manager)
 * SAFETY: Remove propellers / test DRY first!
 */

#include <Wire.h>
#include <Servo.h>
#include "MS5837.h"

// -------- ESC Pins (D2 to D9) --------
const uint8_t ESC_PINS[8] = {2, 3, 4, 5, 6, 7, 8, 9};
// 0: FL-Horiz, 1: FR-Horiz, 2: RL-Horiz, 3: RR-Horiz
// 4: FL-Vert,  5: FR-Vert,  6: RL-Vert,  7: RR-Vert
Servo thrusters[8];

const int ESC_MIN = 1100;
const int ESC_MID = 1500;
const int ESC_MAX = 1900;

// -------- MPU-6050 Registers --------
const uint8_t MPU_ADDR = 0x68;
float roll = 0.0f, pitch = 0.0f;
unsigned long lastTime = 0;

// -------- Blue Robotics Bar30 (MS5837) --------
MS5837 depthSensor;
bool bar30Ok = false;
float currentDepthM = 0.0f;
float targetDepthM  = 0.0f;   // Setpoint in meters (0.0m for dry bench test)

// -------- Simple PID Gains (tune on bench) --------
float Kp_rp    = 1.5f;   // Proportional gain for Roll/Pitch demo
float Kp_depth = 150.0f; // Proportional gain for Depth Hold (us per meter)
float maxCmd   = 250.0f; // Max correction in microseconds for dry test

void initMPU6050() {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x6B); // PWR_MGMT_1
  Wire.write(0x00); // Wake up MPU-6050
  Wire.endTransmission(true);
}

void readMPU6050(float &ax, float &ay, float &az, float &gx, float &gy, float &gz) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B); // ACCEL_XOUT_H
  Wire.endTransmission(false);
  Wire.requestFrom(MPU_ADDR, (uint8_t)14, (uint8_t)true);

  int16_t rawAx = Wire.read() << 8 | Wire.read();
  int16_t rawAy = Wire.read() << 8 | Wire.read();
  int16_t rawAz = Wire.read() << 8 | Wire.read();
  Wire.read(); Wire.read(); // skip temperature
  int16_t rawGx = Wire.read() << 8 | Wire.read();
  int16_t rawGy = Wire.read() << 8 | Wire.read();
  int16_t rawGz = Wire.read() << 8 | Wire.read();

  // Default ranges: +/-2g (16384 LSB/g), +/-250 deg/s (131 LSB/(deg/s))
  ax = rawAx / 16384.0f;
  ay = rawAy / 16384.0f;
  az = rawAz / 16384.0f;
  gx = rawGx / 131.0f;
  gy = rawGy / 131.0f;
  gz = rawGz / 131.0f;
}

void writeThrusters(float surge, float sway, float heave, float rollCmd, float pitchCmd, float yawCmd) {
  // Vectored 6-DOF (Heavy) 6x8 mixing matrix (normalized)
  float m[8];
  // Horizontal 45 deg vectored thrusters
  m[0] =  surge + sway + yawCmd; // Front-Left
  m[1] =  surge - sway - yawCmd; // Front-Right
  m[2] =  surge - sway + yawCmd; // Rear-Left
  m[3] =  surge + sway - yawCmd; // Rear-Right
  // Vertical thrusters (heave, roll, pitch)
  m[4] =  heave + rollCmd + pitchCmd; // Vert-FL
  m[5] =  heave - rollCmd + pitchCmd; // Vert-FR
  m[6] =  heave + rollCmd - pitchCmd; // Vert-RL
  m[7] =  heave - rollCmd - pitchCmd; // Vert-RR

  for (int i = 0; i < 8; i++) {
    int pwm = constrain((int)(ESC_MID + m[i]), ESC_MIN, ESC_MAX);
    thrusters[i].writeMicroseconds(pwm);
    Serial.print(pwm);
    Serial.print(i < 7 ? ',' : '\n');
  }
}

void setup() {
  Serial.begin(115200);
  Wire.begin();
  initMPU6050();

  // Initialize Blue Robotics Bar30 (MS5837-30BA)
  bar30Ok = depthSensor.init();
  if (bar30Ok) {
    depthSensor.setModel(MS5837::MS5837_30BA);
    depthSensor.setFluidDensity(997); // Freshwater (use 1029 for seawater)
    Serial.println(F("Bar30 (MS5837) initialized."));
  } else {
    Serial.println(F("WARNING: Bar30 not found! Check 3.3V level shifter & wiring."));
  }

  for (int i = 0; i < 8; i++) {
    thrusters[i].attach(ESC_PINS[i]);
    thrusters[i].writeMicroseconds(ESC_MID); // Arm ESCs at neutral
  }

  delay(2000); // Allow ESCs to arm
  lastTime = micros();
  Serial.println(F("Roll,Pitch,DepthM,M1,M2,M3,M4,M5,M6,M7,M8"));
}

void loop() {
  unsigned long now = micros();
  float dt = (now - lastTime) * 1e-6f;
  if (dt < 0.01f) return; // Target ~100 Hz loop
  lastTime = now;

  float ax, ay, az, gx, gy, gz;
  readMPU6050(ax, ay, az, gx, gy, gz);

  float accRoll  = atan2(ay, az) * 57.2958f;
  float accPitch = atan2(-ax, sqrt(ay * ay + az * az)) * 57.2958f;

  // Complementary filter (98% gyro, 2% accel)
  roll  = 0.98f * (roll  + gx * dt) + 0.02f * accRoll;
  pitch = 0.98f * (pitch + gy * dt) + 0.02f * accPitch;

  // Read Blue Robotics Bar30 depth (if connected)
  float heaveCmd = 0.0f;
  if (bar30Ok) {
    depthSensor.read();
    currentDepthM = depthSensor.depth();
    float depthError = targetDepthM - currentDepthM;
    heaveCmd = constrain(Kp_depth * depthError, -maxCmd, maxCmd);
  }

  // Proportional stabilization corrections (setpoint = 0 deg)
  float rollCmd  = constrain(-Kp_rp * roll,  -maxCmd, maxCmd);
  float pitchCmd = constrain(-Kp_rp * pitch, -maxCmd, maxCmd);

  // Telemetry: Roll,Pitch,DepthM,M1..M8 (Serial Plotter friendly)
  Serial.print(roll, 1);
  Serial.print(',');
  Serial.print(pitch, 1);
  Serial.print(',');
  Serial.print(currentDepthM, 3);
  Serial.print(',');

  writeThrusters(0, 0, heaveCmd, rollCmd, pitchCmd, 0);
}
