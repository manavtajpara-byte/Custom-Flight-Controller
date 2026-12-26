/*
 * Bhramaputra 4.0 (SAUVC 2027) - Phase 2 Flight Controller (Teensy 4.1)
 * ---------------------------------------------------------------------
 * Hardware:
 *   - Teensy 4.1 (600 MHz ARM Cortex-M7, 3.3V logic)
 *   - Dual IMUs on SPI0: ICM-42688-P (CS 10) + BMI088 (CS_A 9, CS_G 8)
 *   - Blue Robotics Bar30 (MS5837) + IST8310 Mag on I2C0 (18 SDA, 19 SCL)
 *   - Companion PC (Intel RealSense) on Serial1 (0 RX1, 1 TX1)
 *   - 8x TD7 Pro ESCs on Hardware PWM Pins: 2, 3, 4, 5, 6, 7, 22, 23
 *   - Built-in microSD card logging
 *
 * Library required: "BlueRobotics MS5837 Library"
 * SAFETY: Remove propellers / test DRY first!
 */

#include <Wire.h>
#include <SPI.h>
#include <Servo.h>
#include <SD.h>
#include "MS5837.h"

// -------- Hardware PWM ESC Pins (Teensy 4.1) --------
const uint8_t ESC_PINS[8] = {2, 3, 4, 5, 6, 7, 22, 23};
Servo thrusters[8];

const int ESC_MIN = 1100;
const int ESC_MID = 1500;
const int ESC_MAX = 1900;

// -------- SPI0 Dual IMU Pins --------
const uint8_t ICM_CS   = 10;
const uint8_t BMI_CS_A = 9;
const uint8_t BMI_CS_G = 8;

// -------- Bar30 Depth Sensor --------
MS5837 depthSensor;
bool bar30Ok = false;
float currentDepthM = 0.0f;
float targetDepthM  = 0.0f;

// -------- Attitude & Control State --------
float roll = 0.0f, pitch = 0.0f, yaw = 0.0f;
float targetRoll = 0.0f, targetPitch = 0.0f, targetYaw = 0.0f;
float cmdSurge = 0.0f, cmdSway = 0.0f;

float Kp_rp    = 2.2f;
float Kp_yaw   = 1.8f;
float Kp_depth = 180.0f;
float maxCmd   = 300.0f;

// -------- Logging --------
File logFile;
bool sdOk = false;
elapsedMicros loopTimer;
const unsigned long LOOP_US = 2000; // 500 Hz control loop

void readICM42688(float &ax, float &ay, float &az, float &gx, float &gy, float &gz) {
  uint8_t buf[12];
  SPI.beginTransaction(SPISettings(8000000, MSBFIRST, SPI_MODE0));
  digitalWrite(ICM_CS, LOW);
  SPI.transfer(0x1F | 0x80); // ACCEL_DATA_X1
  for (int i = 0; i < 12; i++) buf[i] = SPI.transfer(0x00);
  digitalWrite(ICM_CS, HIGH);
  SPI.endTransaction();

  int16_t rawAx = (buf[0] << 8) | buf[1];
  int16_t rawAy = (buf[2] << 8) | buf[3];
  int16_t rawAz = (buf[4] << 8) | buf[5];
  int16_t rawGx = (buf[6] << 8) | buf[7];
  int16_t rawGy = (buf[8] << 8) | buf[9];
  int16_t rawGz = (buf[10] << 8) | buf[11];

  ax = rawAx / 2048.0f;   // +/-16g default
  ay = rawAy / 2048.0f;
  az = rawAz / 2048.0f;
  gx = rawGx / 16.4f;     // +/-2000 dps default
  gy = rawGy / 16.4f;
  gz = rawGz / 16.4f;
}

void writeThrusters(float surge, float sway, float heave, float rollCmd, float pitchCmd, float yawCmd) {
  float m[8];
  m[0] =  surge + sway + yawCmd;           // FL-Horiz (Pin 2)
  m[1] =  surge - sway - yawCmd;           // FR-Horiz (Pin 3)
  m[2] =  surge - sway + yawCmd;           // RL-Horiz (Pin 4)
  m[3] =  surge + sway - yawCmd;           // RR-Horiz (Pin 5)
  m[4] =  heave + rollCmd + pitchCmd;      // FL-Vert  (Pin 6)
  m[5] =  heave - rollCmd + pitchCmd;      // FR-Vert  (Pin 7)
  m[6] =  heave + rollCmd - pitchCmd;      // RL-Vert  (Pin 22)
  m[7] =  heave - rollCmd - pitchCmd;      // RR-Vert  (Pin 23)

  // Desaturation scaling so combined commands don't clip unevenly
  float maxMag = 0.0f;
  for (int i = 0; i < 8; i++) {
    float a = fabsf(m[i]);
    if (a > maxMag) maxMag = a;
  }
  float limit = 400.0f; // +/-400 us around 1500 us
  if (maxMag > limit) {
    float scale = limit / maxMag;
    for (int i = 0; i < 8; i++) m[i] *= scale;
  }

  for (int i = 0; i < 8; i++) {
    int pwm = constrain((int)(ESC_MID + m[i]), ESC_MIN, ESC_MAX);
    thrusters[i].writeMicroseconds(pwm);
  }
}

void parseCompanionUART() {
  // Expected format from Jetson/RPi: "S,surge,sway,depth,yaw\n"
  if (Serial1.available()) {
    String line = Serial1.readStringUntil('\n');
    if (line.startsWith("S,")) {
      sscanf(line.c_str(), "S,%f,%f,%f,%f", &cmdSurge, &cmdSway, &targetDepthM, &targetYaw);
    }
  }
}

void setup() {
  Serial.begin(115200);
  Serial1.begin(115200); // Companion PC (RealSense)

  pinMode(ICM_CS, OUTPUT);   digitalWrite(ICM_CS, HIGH);
  pinMode(BMI_CS_A, OUTPUT); digitalWrite(BMI_CS_A, HIGH);
  pinMode(BMI_CS_G, OUTPUT); digitalWrite(BMI_CS_G, HIGH);
  SPI.begin();

  // Wake ICM-42688-P (PWR_MGMT0 = 0x4E -> 0x0F: LN accel + gyro)
  SPI.beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE0));
  digitalWrite(ICM_CS, LOW);
  SPI.transfer(0x4E);
  SPI.transfer(0x0F);
  digitalWrite(ICM_CS, HIGH);
  SPI.endTransaction();

  Wire.begin();
  Wire.setClock(400000);
  bar30Ok = depthSensor.init();
  if (bar30Ok) {
    depthSensor.setModel(MS5837::MS5837_30BA);
    depthSensor.setFluidDensity(997);
  }

  sdOk = SD.begin(BUILTIN_SDCARD);
  if (sdOk) {
    logFile = SD.open("dive_log.csv", FILE_WRITE);
    if (logFile) logFile.println("ms,roll,pitch,yaw,depth_m");
  }

  for (int i = 0; i < 8; i++) {
    thrusters[i].attach(ESC_PINS[i]);
    thrusters[i].writeMicroseconds(ESC_MID);
  }

  delay(2000); // ESC arming
  loopTimer = 0;
}

void loop() {
  if (loopTimer < LOOP_US) return;
  float dt = loopTimer * 1e-6f;
  loopTimer = 0;

  parseCompanionUART();

  float ax, ay, az, gx, gy, gz;
  readICM42688(ax, ay, az, gx, gy, gz);

  float accRoll  = atan2f(ay, az) * 57.2958f;
  float accPitch = atan2f(-ax, sqrtf(ay * ay + az * az)) * 57.2958f;

  roll  = 0.99f * (roll  + gx * dt) + 0.01f * accRoll;
  pitch = 0.99f * (pitch + gy * dt) + 0.01f * accPitch;
  yaw  += gz * dt;

  // Read Bar30 at ~50 Hz (every 10th loop)
  static uint8_t div10 = 0;
  float heaveCmd = 0.0f;
  if (bar30Ok && (++div10 >= 10)) {
    div10 = 0;
    depthSensor.read();
    currentDepthM = depthSensor.depth();
  }
  if (bar30Ok) {
    heaveCmd = constrain(Kp_depth * (targetDepthM - currentDepthM), -maxCmd, maxCmd);
  }

  float rollCmd  = constrain(-Kp_rp * (roll - targetRoll),   -maxCmd, maxCmd);
  float pitchCmd = constrain(-Kp_rp * (pitch - targetPitch), -maxCmd, maxCmd);
  float yawCmd   = constrain(-Kp_yaw * (yaw - targetYaw),    -maxCmd, maxCmd);

  writeThrusters(cmdSurge, cmdSway, heaveCmd, rollCmd, pitchCmd, yawCmd);

  // Log & telemetry at ~25 Hz
  static uint8_t div20 = 0;
  if (++div20 >= 20) {
    div20 = 0;
    if (sdOk && logFile) {
      logFile.printf("%lu,%.2f,%.2f,%.2f,%.3f\n", millis(), roll, pitch, yaw, currentDepthM);
      logFile.flush();
    }
    Serial.printf("%.2f,%.2f,%.2f,%.3f\n", roll, pitch, yaw, currentDepthM);
  }
}
