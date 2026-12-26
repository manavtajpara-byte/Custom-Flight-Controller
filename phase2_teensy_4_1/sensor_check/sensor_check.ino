/*
 * Bhramaputra 4.0 (SAUVC 2027) - Phase 2 Sensor & Bus Check (Teensy 4.1)
 * ----------------------------------------------------------------------
 * Verifies:
 *   - SPI0: ICM-42688-P (CS 10) & BMI088 (CS_A 9, CS_G 8)
 *   - I2C0 (Pins 18 SDA / 19 SCL): Bar30 (0x76) & IST8310 Mag (0x0E)
 *   - Built-in microSD card slot (BUILTIN_SDCARD)
 */

#include <Wire.h>
#include <SPI.h>
#include <SD.h>

const uint8_t ICM_CS   = 10;
const uint8_t BMI_CS_A = 9;
const uint8_t BMI_CS_G = 8;

uint8_t readSPIReg(uint8_t csPin, uint8_t reg) {
  digitalWrite(csPin, LOW);
  SPI.transfer(reg | 0x80);
  uint8_t val = SPI.transfer(0x00);
  digitalWrite(csPin, HIGH);
  return val;
}

void setup() {
  Serial.begin(115200);
  while (!Serial && millis() < 3000) {}

  Serial.println(F("=== Bhramaputra 4.0 - Phase 2 Teensy 4.1 Sensor Check ==="));

  // 1. SPI0 Dual IMU Check
  pinMode(ICM_CS, OUTPUT);   digitalWrite(ICM_CS, HIGH);
  pinMode(BMI_CS_A, OUTPUT); digitalWrite(BMI_CS_A, HIGH);
  pinMode(BMI_CS_G, OUTPUT); digitalWrite(BMI_CS_G, HIGH);
  SPI.begin();
  SPI.beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE0));

  uint8_t icmWho = readSPIReg(ICM_CS, 0x75);   // Expected: 0x47
  uint8_t bmiGWho = readSPIReg(BMI_CS_G, 0x00); // Expected: 0x0F

  Serial.print(F("ICM-42688-P WHO_AM_I (0x47 expected): 0x"));
  Serial.println(icmWho, HEX);
  Serial.print(F("BMI088 Gyro CHIP_ID (0x0F expected): 0x"));
  Serial.println(bmiGWho, HEX);

  // 2. I2C0 Check (Bar30 + Magnetometer)
  Wire.begin();
  Serial.println(F("Scanning I2C0 (Pins 18 SDA, 19 SCL)..."));
  for (byte addr = 1; addr < 127; addr++) {
    Wire.beginTransmission(addr);
    if (Wire.endTransmission() == 0) {
      Serial.print(F("  Found 0x"));
      if (addr < 16) Serial.print('0');
      Serial.print(addr, HEX);
      if (addr == 0x76) Serial.print(F(" (Blue Robotics Bar30)"));
      else if (addr == 0x0E) Serial.print(F(" (IST8310 Magnetometer)"));
      else if (addr == 0x0D) Serial.print(F(" (QMC5883L Magnetometer)"));
      Serial.println();
    }
  }

  // 3. Built-in microSD Check
  if (SD.begin(BUILTIN_SDCARD)) {
    Serial.println(F("microSD card: OK"));
  } else {
    Serial.println(F("microSD card: NOT FOUND (insert card for flight logging)"));
  }
}

void loop() {
  delay(2000);
}
