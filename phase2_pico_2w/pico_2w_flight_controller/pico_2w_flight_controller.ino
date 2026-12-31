/*
 * Bhramaputra 4.0 (SAUVC 2027) - Phase 2 Flight Controller (Raspberry Pi Pico 2 W)
 * -------------------------------------------------------------------------------
 * Hardware (Native 3.3V logic - no level shifter needed):
 *   - MCU            : Raspberry Pi Pico 2 W (RP2350, 150 MHz Dual-Core + FPU)
 *   - I2C0 (GP4/GP5) : Dual MPU-6050 -> IMU1 (0x68, AD0=GND), IMU2 (0x69, AD0=3.3V)
 *   - I2C1 (GP6/GP7) : Blue Robotics Bar30 (0x76) + HW-246 Magnetometer (0x0D/0x1E)
 *   - UART0 (GP0/GP1): Companion PC (Intel RealSense)
 *   - PWM (GP10-GP17): 8x TD7 Pro ESCs (Hardware PWM, 1100-1900 us)
 *
 * Board Core: "Raspberry Pi Pico/RP2040/RP2350" by Earle Philhower
 * Library   : "BlueRobotics MS5837 Library"
 * SAFETY    : Remove propellers / test DRY first!
 */

#include <Wire.h>
#include <Servo.h>
#include "MS5837.h"

// -------- 8x TD7 Pro ESC Pins (Hardware PWM) --------
const uint8_t ESC_PINS[8] = {10, 11, 12, 13, 14, 15, 16, 17};
Servo thrusters[8];

const int ESC_MIN = 1100;
const int ESC_MID = 1500;
const int ESC_MAX = 1900;

// -------- Dual MPU-6050 on I2C0 (GP4=SDA, GP5=SCL) --------
const uint8_t MPU1_ADDR = 0x68; // AD0 -> GND
const uint8_t MPU2_ADDR = 0x69; // AD0 -> 3.3V
bool mpu1Ok = false, mpu2Ok = false;

// -------- Bar30 + HW-246 Mag on I2C1 (GP6=SDA, GP7=SCL) --------
MS5837 depthSensor;
bool bar30Ok = false;
uint8_t magAddr = 0x00;

float roll = 0.0f, pitch = 0.0f, yaw = 0.0f;
float currentDepthM = 0.0f, targetDepthM = 0.0f;
float currentPressureMbar = 1013.25f, currentTempC = 25.0f;

float cmdSurge = 0.0f, cmdSway = 0.0f, cmdHeave = 0.0f, cmdYaw = 0.0f;
float Kp_rp = 1.8f, Kp_depth = 160.0f, maxCmd = 250.0f;

unsigned long lastMicros = 0;

bool initMPU(uint8_t addr) {
  Wire.beginTransmission(addr);
  Wire.write(0x6B);
  Wire.write(0x00);
  return (Wire.endTransmission() == 0);
}

bool readMPU(uint8_t addr, float &ax, float &ay, float &az, float &gx, float &gy, float &gz) {
  Wire.beginTransmission(addr);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(addr, (uint8_t)14) != 14) return false;

  int16_t rawAx = (Wire.read() << 8) | Wire.read();
  int16_t rawAy = (Wire.read() << 8) | Wire.read();
  int16_t rawAz = (Wire.read() << 8) | Wire.read();
  Wire.read(); Wire.read();
  int16_t rawGx = (Wire.read() << 8) | Wire.read();
  int16_t rawGy = (Wire.read() << 8) | Wire.read();
  int16_t rawGz = (Wire.read() << 8) | Wire.read();

  ax = rawAx / 16384.0f;
  ay = rawAy / 16384.0f;
  az = rawAz / 16384.0f;
  gx = rawGx / 131.0f;
  gy = rawGy / 131.0f;
  gz = rawGz / 131.0f;
  return true;
}

void writeThrusters(float surge, float sway, float heave, float rollCmd, float pitchCmd, float yawCmd) {
  float m[8];
  m[0] = surge + sway + heave + rollCmd + pitchCmd + yawCmd; // 1: FL-Top (GP10)
  m[1] = surge - sway + heave - rollCmd + pitchCmd - yawCmd; // 2: FR-Top (GP11)
  m[2] = surge - sway + heave + rollCmd + pitchCmd - yawCmd; // 3: FR-Bot (GP12)
  m[3] = surge + sway + heave - rollCmd + pitchCmd + yawCmd; // 4: FL-Bot (GP13)
  m[4] = surge + sway + heave + rollCmd - pitchCmd - yawCmd; // 5: RL-Top (GP14)
  m[5] = surge - sway + heave - rollCmd - pitchCmd + yawCmd; // 6: RR-Top (GP15)
  m[6] = surge - sway + heave + rollCmd - pitchCmd + yawCmd; // 7: RR-Bot (GP16)
  m[7] = surge + sway + heave - rollCmd - pitchCmd - yawCmd; // 8: RL-Bot (GP17)

  float peak = 0.0f;
  for (int i = 0; i < 8; i++) if (fabsf(m[i]) > peak) peak = fabsf(m[i]);
  if (peak > maxCmd && peak > 0.0f) {
    float scale = maxCmd / peak;
    for (int i = 0; i < 8; i++) m[i] *= scale;
  }

  for (int i = 0; i < 8; i++) {
    int pwm = constrain((int)(ESC_MID + m[i]), ESC_MIN, ESC_MAX);
    thrusters[i].writeMicroseconds(pwm);
  }
}

void setup() {
  Serial.begin(115200);
  Serial1.begin(115200); // Companion PC (RealSense) on GP0/GP1

  // I2C0: Dual MPU-6050
  Wire.setSDA(4);
  Wire.setSCL(5);
  Wire.begin();
  Wire.setClock(400000);
  mpu1Ok = initMPU(MPU1_ADDR);
  mpu2Ok = initMPU(MPU2_ADDR);

  // I2C1: Bar30 + HW-246 Magnetometer
  Wire1.setSDA(6);
  Wire1.setSCL(7);
  Wire1.begin();
  Wire1.setClock(400000);

  bar30Ok = depthSensor.init(Wire1);
  if (bar30Ok) {
    depthSensor.setModel(MS5837::MS5837_30BA);
    depthSensor.setFluidDensity(997);
  }

  for (int i = 0; i < 8; i++) {
    thrusters[i].attach(ESC_PINS[i], ESC_MIN, ESC_MAX);
    thrusters[i].writeMicroseconds(ESC_MID);
  }

  delay(2000);
  lastMicros = micros();
}

void loop() {
  unsigned long now = micros();
  float dt = (now - lastMicros) * 1e-6f;
  if (dt < 0.004f) return; // 250 Hz control loop
  lastMicros = now;

  // Read & average Dual MPU-6050s
  float ax = 0, ay = 0, az = 0, gx = 0, gy = 0, gz = 0;
  int count = 0;
  float tAx, tAy, tAz, tGx, tGy, tGz;
  if (mpu1Ok && readMPU(MPU1_ADDR, tAx, tAy, tAz, tGx, tGy, tGz)) {
    ax += tAx; ay += tAy; az += tAz; gx += tGx; gy += tGy; gz += tGz; count++;
  }
  if (mpu2Ok && readMPU(MPU2_ADDR, tAx, tAy, tAz, tGx, tGy, tGz)) {
    ax += tAx; ay += tAy; az += tAz; gx += tGx; gy += tGy; gz += tGz; count++;
  }
  if (count > 0) {
    ax /= count; ay /= count; az /= count;
    gx /= count; gy /= count; gz /= count;
    float accRoll  = atan2f(ay, az) * 57.2958f;
    float accPitch = atan2f(-ax, sqrtf(ay * ay + az * az)) * 57.2958f;
    roll  = 0.98f * (roll  + gx * dt) + 0.02f * accRoll;
    pitch = 0.98f * (pitch + gy * dt) + 0.02f * accPitch;
    yaw  += gz * dt;
  }

  // Read Bar30 every 10th loop (~25 Hz)
  static uint8_t div10 = 0;
  if (bar30Ok && (++div10 >= 10)) {
    div10 = 0;
    depthSensor.read();
    currentDepthM = depthSensor.depth();
    currentPressureMbar = depthSensor.pressure();
    currentTempC = depthSensor.temperature();
  }

  float heaveTotal = cmdHeave;
  if (bar30Ok) heaveTotal += constrain(Kp_depth * (targetDepthM - currentDepthM), -maxCmd, maxCmd);

  writeThrusters(cmdSurge, cmdSway, heaveTotal,
                 constrain(-Kp_rp * roll, -maxCmd, maxCmd),
                 constrain(-Kp_rp * pitch, -maxCmd, maxCmd),
                 cmdYaw);

  // Stream telemetry at ~50 Hz
  static uint8_t div5 = 0;
  if (++div5 >= 5) {
    div5 = 0;
    Serial.printf("MPU,%.1f,%.1f\n", roll, pitch);
    Serial.printf("BARO,%.3f,%.1f,%.1f\n", currentDepthM, currentPressureMbar, currentTempC);
  }
}
