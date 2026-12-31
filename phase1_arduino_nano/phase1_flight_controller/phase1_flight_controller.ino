/*
 * Bhramaputra 4.0 - Phase 1 Flight Controller (Arduino Nano)
 * ----------------------------------------------------------
 * Software I2C on A3 (SDA) and A4 (SCL) -> TCA9548A Multiplexer:
 *   - Channel 0: MPU-6050 IMU (0x68 / 0x69)
 *   - Channel 1: Blue Robotics Bar30 / MS5837-30BA (0x76)
 *
 * Thrusters 1..8 connected sequentially to D2..D9 (Servo.h, 1100-1900 us)
 * Alternates 5 ms packets: MPU,... and BARO,...
 *
 * SAFETY: Remove propellers / test DRY first!
 */

#include <Servo.h>
#include <math.h>

// -------- Software I2C Pins (Auto-detected in setup) --------
uint8_t SDA_PIN = A5;
uint8_t SCL_PIN = A4;

// -------- ESC Pins (D2 to D9) --------
const uint8_t ESC_PINS[8] = {2, 3, 4, 5, 6, 7, 8, 9};
Servo thrusters[8];

const int ESC_MIN = 1100;
const int ESC_MID = 1500;
const int ESC_MAX = 1900;

// -------- Sensors via TCA9548A --------
uint8_t tcaAddr = 0x70;
uint8_t mpuAddr = 0x68;
bool bar30Ok = false;
uint16_t C_prom[8]; // MS5837 calibration PROM

float roll = 0.0f, pitch = 0.0f;
float currentDepthM = 0.0f, targetDepthM = 0.0f;
float currentPressureMbar = 1013.25f, currentTempC = 25.0f;
unsigned long lastTime = 0;

// -------- Control & Mode --------
enum Mode { MODE_AUTO, MODE_TEST, MODE_STOP };
Mode currentMode = MODE_AUTO;

float cmdSurge = 0.0f, cmdSway = 0.0f, cmdHeave = 0.0f, cmdYaw = 0.0f;
float Kp_rp = 1.5f, Kp_depth = 150.0f, maxCmd = 200.0f;

// =======================================================
// Minimal Bit-Bang Software I2C (A3=SDA, A4=SCL)
// =======================================================
void sdaHigh() { pinMode(SDA_PIN, INPUT_PULLUP); }
void sdaLow()  { pinMode(SDA_PIN, OUTPUT); digitalWrite(SDA_PIN, LOW); }
void sclHigh() { pinMode(SCL_PIN, INPUT_PULLUP); }
void sclLow()  { pinMode(SCL_PIN, OUTPUT); digitalWrite(SCL_PIN, LOW); }
void i2cDelay() { delayMicroseconds(4); }

void i2cStart() {
  sdaHigh(); sclHigh(); i2cDelay();
  sdaLow();  i2cDelay();
  sclLow();  i2cDelay();
}

void i2cStop() {
  sdaLow();  i2cDelay();
  sclHigh(); i2cDelay();
  sdaHigh(); i2cDelay();
}

bool i2cWriteByte(uint8_t b) {
  for (uint8_t i = 0; i < 8; i++) {
    if (b & 0x80) sdaHigh(); else sdaLow();
    i2cDelay();
    sclHigh(); i2cDelay();
    sclLow();  i2cDelay();
    b <<= 1;
  }
  sdaHigh(); i2cDelay();
  sclHigh(); i2cDelay();
  bool ack = (digitalRead(SDA_PIN) == LOW);
  sclLow();  i2cDelay();
  return ack;
}

uint8_t i2cReadByte(bool ack) {
  uint8_t b = 0;
  sdaHigh();
  for (uint8_t i = 0; i < 8; i++) {
    b <<= 1;
    sclHigh(); i2cDelay();
    if (digitalRead(SDA_PIN)) b |= 1;
    sclLow();  i2cDelay();
  }
  if (ack) sdaLow(); else sdaHigh();
  i2cDelay();
  sclHigh(); i2cDelay();
  sclLow();  i2cDelay();
  sdaHigh();
  return b;
}

bool i2cPing(uint8_t addr) {
  i2cStart();
  bool ok = i2cWriteByte(addr << 1);
  i2cStop();
  return ok;
}

void tcaSelect(uint8_t ch) {
  if (ch > 7) return;
  i2cStart();
  i2cWriteByte(tcaAddr << 1);
  i2cWriteByte(1 << ch);
  i2cStop();
}

// =======================================================
// MPU-6050 (Channel 0)
// =======================================================
void initMPU6050() {
  i2cStart();
  i2cWriteByte(mpuAddr << 1);
  i2cWriteByte(0x6B);
  i2cWriteByte(0x00);
  i2cStop();
}

void readMPU6050(float &ax, float &ay, float &az, float &gx, float &gy, float &gz) {
  i2cStart();
  i2cWriteByte(mpuAddr << 1);
  i2cWriteByte(0x3B);
  i2cStart();
  i2cWriteByte((mpuAddr << 1) | 1);

  uint8_t buf[14];
  for (int i = 0; i < 14; i++) buf[i] = i2cReadByte(i < 13);
  i2cStop();

  int16_t rawAx = (buf[0] << 8) | buf[1];
  int16_t rawAy = (buf[2] << 8) | buf[3];
  int16_t rawAz = (buf[4] << 8) | buf[5];
  int16_t rawGx = (buf[8] << 8) | buf[9];
  int16_t rawGy = (buf[10] << 8) | buf[11];
  int16_t rawGz = (buf[12] << 8) | buf[13];

  ax = rawAx / 16384.0f;
  ay = rawAy / 16384.0f;
  az = rawAz / 16384.0f;
  gx = rawGx / 131.0f;
  gy = rawGy / 131.0f;
  gz = rawGz / 131.0f;
}

// =======================================================
// MS5837-30BA / Bar30 (Channel 1)
// =======================================================
bool initBar30() {
  if (!i2cPing(0x76)) return false;
  i2cStart(); i2cWriteByte(0x76 << 1); i2cWriteByte(0x1E); i2cStop(); // Reset
  delay(10);
  for (uint8_t i = 0; i < 7; i++) {
    i2cStart(); i2cWriteByte(0x76 << 1); i2cWriteByte(0xA0 + i * 2); i2cStop();
    i2cStart(); i2cWriteByte((0x76 << 1) | 1);
    uint8_t hi = i2cReadByte(true);
    uint8_t lo = i2cReadByte(false);
    i2cStop();
    C_prom[i] = (hi << 8) | lo;
  }
  return true;
}

uint32_t readMS5837Adc(uint8_t cmd) {
  i2cStart(); i2cWriteByte(0x76 << 1); i2cWriteByte(cmd); i2cStop();
  delay(10);
  i2cStart(); i2cWriteByte(0x76 << 1); i2cWriteByte(0x00); i2cStop();
  i2cStart(); i2cWriteByte((0x76 << 1) | 1);
  uint32_t val = ((uint32_t)i2cReadByte(true) << 16) | ((uint32_t)i2cReadByte(true) << 8) | i2cReadByte(false);
  i2cStop();
  return val;
}

void readBar30() {
  uint32_t D1 = readMS5837Adc(0x48); // Pressure OSR 4096
  uint32_t D2 = readMS5837Adc(0x58); // Temp OSR 4096

  int32_t dT = (int32_t)D2 - ((int32_t)C_prom[5] * 256L);
  int32_t TEMP = 2000L + ((int64_t)dT * C_prom[6]) / 8388608LL;
  int64_t OFF  = (int64_t)C_prom[2] * 65536LL + ((int64_t)C_prom[4] * dT) / 128LL;
  int64_t SENS = (int64_t)C_prom[1] * 32768LL + ((int64_t)C_prom[3] * dT) / 256LL;
  int32_t P    = (((D1 * SENS) / 2097152LL - OFF) / 8192LL);

  currentPressureMbar = P / 10.0f;
  currentTempC = TEMP / 100.0f;
  currentDepthM = (currentPressureMbar * 100.0f - 101300.0f) / (997.0f * 9.80665f);
}

// =======================================================
// Thruster Mixing & Serial Commands
// =======================================================
void stopAllThrusters() {
  for (int i = 0; i < 8; i++) thrusters[i].writeMicroseconds(ESC_MID);
}

void writeThrusters(float surge, float sway, float heave, float rollCmd, float pitchCmd, float yawCmd) {
  float m[8];
  m[0] = surge + sway + heave + rollCmd + pitchCmd + yawCmd;
  m[1] = surge - sway + heave - rollCmd + pitchCmd - yawCmd;
  m[2] = surge - sway + heave + rollCmd + pitchCmd - yawCmd;
  m[3] = surge + sway + heave - rollCmd + pitchCmd + yawCmd;
  m[4] = surge + sway + heave + rollCmd - pitchCmd - yawCmd;
  m[5] = surge - sway + heave - rollCmd - pitchCmd + yawCmd;
  m[6] = surge - sway + heave + rollCmd - pitchCmd + yawCmd;
  m[7] = surge + sway + heave - rollCmd - pitchCmd - yawCmd;

  float peak = 0.0f;
  for (int i = 0; i < 8; i++) if (fabs(m[i]) > peak) peak = fabs(m[i]);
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
  static char rxBuf[48];
  static uint8_t rxIdx = 0;

  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\r') continue;
    if (c != '\n') {
      if (rxIdx < sizeof(rxBuf) - 1) rxBuf[rxIdx++] = c;
      continue;
    }
    rxBuf[rxIdx] = '\0';
    rxIdx = 0;
    if (rxBuf[0] == '\0') return;

    char cmd = rxBuf[0];
    if (cmd == 'S' || cmd == 's') {
      currentMode = MODE_STOP;
      cmdSurge = cmdSway = cmdHeave = cmdYaw = 0.0f;
      stopAllThrusters();
    } else if (cmd == 'A' || cmd == 'a') {
      currentMode = MODE_AUTO;
    } else if (cmd == 'C' || cmd == 'c') {
      currentMode = MODE_AUTO;
      char *tok = strtok(rxBuf + 2, ","); if (tok) cmdSurge = atof(tok);
      tok = strtok(NULL, ",");             if (tok) cmdSway  = atof(tok);
      tok = strtok(NULL, ",");             if (tok) cmdHeave = atof(tok);
      tok = strtok(NULL, ",");             if (tok) cmdYaw   = atof(tok);
    } else if (cmd == 'P' || cmd == 'p') {
      maxCmd = constrain((float)atof(rxBuf + 2), 50.0f, 400.0f);
    } else if (cmd == 'D' || cmd == 'd') {
      targetDepthM = atof(rxBuf + 2);
    } else if (cmd == 'T' || cmd == 't') {
      int mNum = 0, pwm = ESC_MID;
      if (sscanf(rxBuf + 2, "%d,%d", &mNum, &pwm) == 2 && mNum >= 1 && mNum <= 8) {
        currentMode = MODE_TEST;
        stopAllThrusters();
        thrusters[mNum - 1].writeMicroseconds(constrain(pwm, ESC_MIN, ESC_MAX));
      }
    }
  }
}

void setup() {
  Serial.begin(115200);
  Serial.setTimeout(10);
  sdaHigh(); sclHigh();

  // Auto-detect which analog pins have SDA/SCL + TCA9548A (0x70..0x77)
  const uint8_t pairs[4][2] = {{A4, A5}, {A5, A4}, {A3, A4}, {A4, A3}};
  bool foundTca = false;
  for (int p = 0; p < 4 && !foundTca; p++) {
    SDA_PIN = pairs[p][0];
    SCL_PIN = pairs[p][1];
    sdaHigh(); sclHigh();
    delay(5);
    for (uint8_t a = 0x70; a <= 0x77; a++) {
      if (i2cPing(a)) { tcaAddr = a; foundTca = true; break; }
    }
  }

  tcaSelect(0);
  if (i2cPing(0x69)) mpuAddr = 0x69;
  initMPU6050();

  tcaSelect(1);
  bar30Ok = initBar30();

  for (int i = 0; i < 8; i++) {
    thrusters[i].attach(ESC_PINS[i]);
    thrusters[i].writeMicroseconds(ESC_MID);
  }

  delay(2000);
  lastTime = micros();
}

void loop() {
  handleSerialCommands();

  unsigned long now = micros();
  float dt = (now - lastTime) * 1e-6f;
  if (dt < 0.005f) return;
  lastTime = now;

  if (currentMode != MODE_AUTO) return;

  static bool readMpuNext = true;
  if (readMpuNext) {
    tcaSelect(0);
    float ax, ay, az, gx, gy, gz;
    readMPU6050(ax, ay, az, gx, gy, gz);

    float accRoll  = atan2(ay, az) * 57.2958f;
    float accPitch = atan2(-ax, sqrt(ay * ay + az * az)) * 57.2958f;

    roll  = 0.98f * (roll  + gx * dt) + 0.02f * accRoll;
    pitch = 0.98f * (pitch + gy * dt) + 0.02f * accPitch;

    float heaveTotal = cmdHeave;
    if (bar30Ok) heaveTotal += constrain(Kp_depth * (targetDepthM - currentDepthM), -maxCmd, maxCmd);

    Serial.print(F("MPU,"));
    Serial.print(roll, 1); Serial.print(',');
    Serial.print(pitch, 1); Serial.print(',');
    writeThrusters(cmdSurge, cmdSway, heaveTotal, constrain(-Kp_rp * roll, -maxCmd, maxCmd), constrain(-Kp_rp * pitch, -maxCmd, maxCmd), cmdYaw);
  } else {
    if (bar30Ok) {
      tcaSelect(1);
      readBar30();
    }
    Serial.print(F("BARO,"));
    Serial.print(currentDepthM, 3); Serial.print(',');
    Serial.print(currentPressureMbar, 1); Serial.print(',');
    Serial.println(currentTempC, 1);
  }
  readMpuNext = !readMpuNext;
}
