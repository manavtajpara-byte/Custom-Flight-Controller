/*
 * Bhramaputra 4.0 - Phase 1 Flight Controller (Arduino Nano)
 * ----------------------------------------------------------
 * Controls all 8 thrusters (D2-D9) with:
 *   1. MPU-6050 Roll/Pitch stabilization
 *   2. Blue Robotics Bar30 (MS5837) Depth Hold
 *   3. Serial Command Control (115200 baud):
 *        C,surge,sway,heave,yaw   -> 6-DOF movement (-400 to +400 us)
 *        P,power_limit            -> Set max thruster power limit (50..400 us)
 *        D,target_depth_m         -> Set target depth in meters (e.g. D,0.5)
 *        T,motor_num,pwm          -> Test single thruster 1-8 (e.g. T,1,1600)
 *        A                        -> Resume Auto-Stabilize mode
 *        S                        -> Emergency STOP (all thrusters 1500 us)
 *
 * Library required: "BlueRobotics MS5837 Library"
 * SAFETY: Remove propellers / test DRY first!
 */

#include <Wire.h>
#include <Servo.h>
#include "MS5837.h"

// -------- ESC Pins (D2 to D9) --------
const uint8_t ESC_PINS[8] = {2, 3, 4, 5, 6, 7, 8, 9};
// 0: FL-Horiz (D2), 1: FR-Horiz (D3), 2: RL-Horiz (D4), 3: RR-Horiz (D5)
// 4: FL-Vert  (D6), 5: FR-Vert  (D7), 6: RL-Vert  (D8), 7: RR-Vert  (D9)
Servo thrusters[8];

const int ESC_MIN = 1100;
const int ESC_MID = 1500;
const int ESC_MAX = 1900;

// -------- Sensors via TCA9548A Multiplexer (A4=SDA, A5=SCL) --------
uint8_t tcaAddr = 0x70;        // Auto-detected in setup() from 0x70..0x77
uint8_t mpuAddr = 0x68;        // Auto-detected in setup() (0x68 or 0x69)
uint8_t magAddr = 0x00;        // Auto-detects HW-246: 0x0D or 0x1E
MS5837 depthSensor;            // Channel 1 of TCA9548A
bool bar30Ok = false;

void tcaSelect(uint8_t ch) {
  if (ch > 7) return;
  Wire.beginTransmission(tcaAddr);
  Wire.write(1 << ch);
  Wire.endTransmission();
}

float roll = 0.0f, pitch = 0.0f;
float currentDepthM = 0.0f, targetDepthM = 0.0f;
float currentPressureMbar = 1013.25f, currentTempC = 25.0f;
unsigned long lastTime = 0;

// -------- Control & Mode --------
enum Mode { MODE_AUTO, MODE_TEST, MODE_STOP };
Mode currentMode = MODE_AUTO;

float cmdSurge = 0.0f, cmdSway = 0.0f, cmdHeave = 0.0f, cmdYaw = 0.0f;
int testMotorIdx = -1;
int testPwm = ESC_MID;

float Kp_rp    = 1.5f;
float Kp_depth = 150.0f;
float maxCmd   = 200.0f; // Power limit (us) for high-current TD7 Pro thrusters (50..400)

void initMPU6050() {
  Wire.beginTransmission(mpuAddr);
  Wire.write(0x6B);
  Wire.write(0x00);
  Wire.endTransmission(true);
}

void readMPU6050(float &ax, float &ay, float &az, float &gx, float &gy, float &gz) {
  Wire.beginTransmission(mpuAddr);
  Wire.write(0x3B);
  Wire.endTransmission(false);
  Wire.requestFrom(mpuAddr, (uint8_t)14, (uint8_t)true);

  int16_t rawAx = Wire.read() << 8 | Wire.read();
  int16_t rawAy = Wire.read() << 8 | Wire.read();
  int16_t rawAz = Wire.read() << 8 | Wire.read();
  Wire.read(); Wire.read();
  int16_t rawGx = Wire.read() << 8 | Wire.read();
  int16_t rawGy = Wire.read() << 8 | Wire.read();
  int16_t rawGz = Wire.read() << 8 | Wire.read();

  ax = rawAx / 16384.0f;
  ay = rawAy / 16384.0f;
  az = rawAz / 16384.0f;
  gx = rawGx / 131.0f;
  gy = rawGy / 131.0f;
  gz = rawGz / 131.0f;
}

void stopAllThrusters() {
  for (int i = 0; i < 8; i++) {
    thrusters[i].writeMicroseconds(ESC_MID);
  }
}

void writeThrusters(float surge, float sway, float heave, float rollCmd, float pitchCmd, float yawCmd) {
  // Bhramaputra 4.0 3D Vectored 8-Thruster Mixing (All 8 thrusters active on every axis)
  // Front (1-4 clockwise from Front-Left Top):  1:FL-Top(D2), 2:FR-Top(D3), 3:FR-Bot(D4), 4:FL-Bot(D5)
  // Rear  (5-8 clockwise from Rear-Left Top):   5:RL-Top(D6), 6:RR-Top(D7), 7:RR-Bot(D8), 8:RL-Bot(D9)
  float m[8];
  m[0] = surge + sway + heave + rollCmd + pitchCmd + yawCmd; // 1: FL-Top (D2)
  m[1] = surge - sway + heave - rollCmd + pitchCmd - yawCmd; // 2: FR-Top (D3)
  m[2] = surge - sway + heave + rollCmd + pitchCmd - yawCmd; // 3: FR-Bot (D4)
  m[3] = surge + sway + heave - rollCmd + pitchCmd + yawCmd; // 4: FL-Bot (D5)
  m[4] = surge + sway + heave + rollCmd - pitchCmd - yawCmd; // 5: RL-Top (D6)
  m[5] = surge - sway + heave - rollCmd - pitchCmd + yawCmd; // 6: RR-Top (D7)
  m[6] = surge - sway + heave + rollCmd - pitchCmd + yawCmd; // 7: RR-Bot (D8)
  m[7] = surge + sway + heave - rollCmd - pitchCmd - yawCmd; // 8: RL-Bot (D9)

  // Scale down proportionally if any thruster exceeds maxCmd (TD7 Pro power cap)
  float peak = 0.0f;
  for (int i = 0; i < 8; i++) {
    if (fabs(m[i]) > peak) peak = fabs(m[i]);
  }
  if (peak > maxCmd && peak > 0.0f) {
    float scale = maxCmd / peak;
    for (int i = 0; i < 8; i++) m[i] *= scale;
  }

  for (int i = 0; i < 8; i++) {
    int pwm = constrain((int)(ESC_MID + m[i]), ESC_MIN, ESC_MAX);
    thrusters[i].writeMicroseconds(pwm);
    Serial.print(pwm);
    Serial.print(i < 7 ? ',' : '\n');
  }
}

void handleSerialCommands() {
  if (!Serial.available()) return;
  String line = Serial.readStringUntil('\n');
  line.trim();
  if (line.length() == 0) return;

  char cmd = line.charAt(0);
  if (cmd == 'S' || cmd == 's') {
    currentMode = MODE_STOP;
    cmdSurge = cmdSway = cmdHeave = cmdYaw = 0.0f;
    stopAllThrusters();
    Serial.println(F("MODE: STOP (All 8 thrusters at 1500 us)"));
  } else if (cmd == 'A' || cmd == 'a') {
    currentMode = MODE_AUTO;
    Serial.println(F("MODE: AUTO-STABILIZE"));
  } else if (cmd == 'C' || cmd == 'c') {
    currentMode = MODE_AUTO;
    char buf[48];
    line.substring(2).toCharArray(buf, sizeof(buf));
    char *tok = strtok(buf, ",");
    if (tok) cmdSurge = atof(tok);
    tok = strtok(NULL, ",");
    if (tok) cmdSway = atof(tok);
    tok = strtok(NULL, ",");
    if (tok) cmdHeave = atof(tok);
    tok = strtok(NULL, ",");
    if (tok) cmdYaw = atof(tok);
  } else if (cmd == 'P' || cmd == 'p') {
    maxCmd = constrain(line.substring(2).toFloat(), 50.0f, 400.0f);
  } else if (cmd == 'D' || cmd == 'd') {
    targetDepthM = line.substring(2).toFloat();
  } else if (cmd == 'T' || cmd == 't') {
    int mNum = 0, pwm = ESC_MID;
    if (sscanf(line.c_str() + 2, "%d,%d", &mNum, &pwm) == 2 && mNum >= 1 && mNum <= 8) {
      currentMode = MODE_TEST;
      testMotorIdx = mNum - 1;
      testPwm = constrain(pwm, ESC_MIN, ESC_MAX);
      stopAllThrusters();
      thrusters[testMotorIdx].writeMicroseconds(testPwm);
      Serial.print(F("TEST Thruster "));
      Serial.print(mNum);
      Serial.print(F(" -> "));
      Serial.println(testPwm);
    }
  }
}

void setup() {
  Serial.begin(115200);
  Serial.setTimeout(10);
  Wire.begin();
  Wire.setClock(100000);
  Wire.setWireTimeout(3000, true); // Prevent I2C bus hang if Bar30/Mag is disconnected

  // Auto-detect TCA9548A address (0x70..0x77)
  for (uint8_t a = 0x70; a <= 0x77; a++) {
    Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0) {
      tcaAddr = a;
      Serial.print(F("TCA9548A found at 0x"));
      Serial.println(tcaAddr, HEX);
      break;
    }
  }

  tcaSelect(0); // Channel 0: Auto-detect MPU-6050 (0x68 or 0x69)
  Wire.beginTransmission(0x69);
  if (Wire.endTransmission() == 0) mpuAddr = 0x69;
  initMPU6050();

  // Auto-detect HW-246 Magnetometer (0x0D = QMC5883L, 0x1E = HMC5883L)
  Wire.beginTransmission(0x0D);
  if (Wire.endTransmission() == 0) {
    magAddr = 0x0D;
    Wire.beginTransmission(0x0D);
    Wire.write(0x09); Wire.write(0x1D);
    Wire.endTransmission();
    Serial.println(F("HW-246 Magnetometer (QMC5883L 0x0D) initialized."));
  } else {
    Wire.beginTransmission(0x1E);
    if (Wire.endTransmission() == 0) {
      magAddr = 0x1E;
      Wire.beginTransmission(0x1E);
      Wire.write(0x02); Wire.write(0x00);
      Wire.endTransmission();
      Serial.println(F("HW-246 Magnetometer (HMC5883L 0x1E) initialized."));
    } else {
      Serial.println(F("WARNING: HW-246 Magnetometer not found on A4/A5."));
    }
  }

  tcaSelect(1); // Channel 1: Blue Robotics Bar30
  bar30Ok = depthSensor.init();
  if (bar30Ok) {
    depthSensor.setModel(MS5837::MS5837_30BA);
    depthSensor.setFluidDensity(997);
    Serial.println(F("Bar30 initialized."));
  } else {
    Serial.println(F("WARNING: Bar30 not found (running IMU-only)."));
  }

  for (int i = 0; i < 8; i++) {
    thrusters[i].attach(ESC_PINS[i]);
    thrusters[i].writeMicroseconds(ESC_MID);
  }

  delay(2000);
  lastTime = micros();
  Serial.println(F("Ready. Commands: C,surge,sway,heave,yaw | D,depth | T,1..8,pwm | A | S"));
  Serial.println(F("Roll,Pitch,DepthM,PressureMbar,TempC,M1,M2,M3,M4,M5,M6,M7,M8"));
}

void loop() {
  handleSerialCommands();

  unsigned long now = micros();
  float dt = (now - lastTime) * 1e-6f;
  if (dt < 0.005f) return; // 5 ms tick (alternates MPU packet & BARO packet)
  lastTime = now;

  if (currentMode != MODE_AUTO) return;

  static bool readMpuNext = true;

  if (readMpuNext) {
    // --- Packet 1 (5 ms): Channel 0 -> MPU-6050 + 8 Thrusters ---
    tcaSelect(0);
    float ax, ay, az, gx, gy, gz;
    readMPU6050(ax, ay, az, gx, gy, gz);

    float accRoll  = atan2(ay, az) * 57.2958f;
    float accPitch = atan2(-ax, sqrt(ay * ay + az * az)) * 57.2958f;

    roll  = 0.98f * (roll  + gx * dt) + 0.02f * accRoll;
    pitch = 0.98f * (pitch + gy * dt) + 0.02f * accPitch;

    float heaveTotal = cmdHeave;
    if (bar30Ok) {
      heaveTotal += constrain(Kp_depth * (targetDepthM - currentDepthM), -maxCmd, maxCmd);
    }

    float rollCmd  = constrain(-Kp_rp * roll,  -maxCmd, maxCmd);
    float pitchCmd = constrain(-Kp_rp * pitch, -maxCmd, maxCmd);

    Serial.print(F("MPU,"));
    Serial.print(roll, 1);
    Serial.print(',');
    Serial.print(pitch, 1);
    Serial.print(',');
    writeThrusters(cmdSurge, cmdSway, heaveTotal, rollCmd, pitchCmd, cmdYaw);
  } else {
    // --- Packet 2 (5 ms): Channel 1 -> Bar30 Pressure Sensor ---
    if (bar30Ok) {
      tcaSelect(1);
      depthSensor.read();
      currentDepthM = depthSensor.depth();
      currentPressureMbar = depthSensor.pressure();
      currentTempC = depthSensor.temperature();
    }
    Serial.print(F("BARO,"));
    Serial.print(currentDepthM, 3);
    Serial.print(',');
    Serial.print(currentPressureMbar, 1);
    Serial.print(',');
    Serial.println(currentTempC, 1);
  }

  readMpuNext = !readMpuNext;
}
