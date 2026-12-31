/*
 * Bhramaputra 4.0 - Pressure Sensor Test (Arduino Nano)
 * ---------------------------------------------------
 * Components in Setup:
 *   - Microcontroller : Arduino Nano (ATmega328P)
 *   - Multiplexer     : HW-617 (TCA9548A I2C Multiplexer, 0x70) -> A4 (SDA), A5 (SCL)
 *   - IMU             : MPU-6050 (connected to HW-617 Channel 0: SD0/SC0)
 *   - Magnetometer    : HW-246 (QMC5883L/HMC5883L on HW-617 Channel 0: SD0/SC0)
 *   - Pressure Sensor : Blue Robotics Bar30 / MS5837-30BA (HW-617 Channel 1: SD1/SC1)
 *
 * Library required: "BlueRobotics MS5837 Library"
 * Note: Bar30 is 3.3V logic (power Bar30 VCC from Nano 3V3).
 */

#include <Wire.h>
#include "MS5837.h"

const uint8_t HW617_ADDR = 0x70;
MS5837 bar30;
bool bar30Ok = false;

void hw617Select(uint8_t channel) {
  if (channel > 7) return;
  Wire.beginTransmission(HW617_ADDR);
  Wire.write(1 << channel);
  Wire.endTransmission();
}

void setup() {
  Serial.begin(115200);
  Wire.begin();
  Wire.setWireTimeout(3000, true);

  Serial.println(F("Bhramaputra 4.0 - Bar30 Pressure Sensor Test via HW-617 (Ch 1)"));

  hw617Select(1); // Select Channel 1 on HW-617 for Pressure Sensor
  bar30Ok = bar30.init();
  if (bar30Ok) {
    bar30.setModel(MS5837::MS5837_30BA);
    bar30.setFluidDensity(997); // Freshwater (kg/m^3)
    Serial.println(F("Bar30 initialized successfully."));
  } else {
    Serial.println(F("ERROR: Bar30 not found on HW-617 Channel 1!"));
    Serial.println(F("Check: A4->SDA, A5->SCL, HW-617 Ch1 (SD1/SC1), Bar30 3.3V & GND."));
  }
}

void loop() {
  if (!bar30Ok) {
    delay(1000);
    return;
  }

  hw617Select(1);
  bar30.read();

  Serial.print(F("Pressure: "));
  Serial.print(bar30.pressure(), 2);
  Serial.print(F(" mbar | Temp: "));
  Serial.print(bar30.temperature(), 2);
  Serial.print(F(" C | Depth: "));
  Serial.print(bar30.depth(), 3);
  Serial.println(F(" m"));

  delay(200);
}
