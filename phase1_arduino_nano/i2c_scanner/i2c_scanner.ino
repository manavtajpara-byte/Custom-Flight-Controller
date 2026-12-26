#include <Wire.h>

void setup() {
  Wire.begin();
  Serial.begin(115200);
  while (!Serial) {}
  Serial.println(F("Bhramaputra 4.0 - Phase 1 I2C Scanner"));
  Serial.println(F("Expected: 0x68 (MPU-6050), 0x0D/0x1E (Mag), 0x76 (Bar30)"));
}

void loop() {
  byte count = 0;
  Serial.println(F("\nScanning I2C bus..."));

  for (byte address = 1; address < 127; address++) {
    Wire.beginTransmission(address);
    byte error = Wire.endTransmission();

    if (error == 0) {
      Serial.print(F("Found device at 0x"));
      if (address < 16) Serial.print('0');
      Serial.print(address, HEX);
      if (address == 0x68) Serial.print(F("  (MPU-6050 IMU)"));
      else if (address == 0x0D) Serial.print(F("  (QMC5883L Magnetometer)"));
      else if (address == 0x1E) Serial.print(F("  (HMC5883L Magnetometer)"));
      else if (address == 0x76) Serial.print(F("  (Blue Robotics Bar30 / MS5837)"));
      Serial.println();
      count++;
    }
  }

  if (count == 0) {
    Serial.println(F("No I2C devices found! Check A4 (SDA), A5 (SCL), VCC, GND."));
  } else {
    Serial.print(F("Total devices found: "));
    Serial.println(count);
  }

  delay(2000);
}
