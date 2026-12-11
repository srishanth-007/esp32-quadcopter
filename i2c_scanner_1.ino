/*
  I2C SCANNER for the drone IMU problem.
  Upload this INSTEAD of the drone code. Open Serial Monitor at 115200.
  It lists every I2C device it finds, first with the wiring the drone uses
  (SDA=D23, SCL=D22) and then with the two wires swapped.

  Common addresses:  0x68 / 0x69 = MPU6050, MPU9250, ICM-20948
                     0x28 / 0x29 = BNO055      0x6A / 0x6B = LSM6DS3, LSM6DSO
                     0x53 = ADXL345            0x1E = HMC5883 compass
*/
#include <Arduino.h>
#include <Wire.h>

int scanBus(int sda, int scl) {
  Wire.end();
  Wire.begin(sda, scl);
  Wire.setClock(100000);                 // slow and forgiving for a first test
  Serial.printf("Scanning with SDA=%d  SCL=%d ... ", sda, scl);
  int found = 0;
  for (uint8_t addr = 1; addr < 127; addr++) {
    Wire.beginTransmission(addr);
    if (Wire.endTransmission() == 0) {
      Serial.printf("\n    FOUND device at 0x%02X", addr);
      found++;
    }
  }
  if (found == 0) Serial.print("nothing found");
  Serial.println();
  return found;
}

void setup() {
  Serial.begin(115200);
  delay(1500);
}

void loop() {
  Serial.println("---------------- I2C scan ----------------");
  int a = scanBus(23, 22);   // the way the drone is wired
  int b = scanBus(22, 23);   // the two wires swapped
  if (a > 0)      Serial.println("RESULT: device found with the CORRECT wiring (SDA=D23, SCL=D22).");
  else if (b > 0) Serial.println("RESULT: device found only with SDA and SCL SWAPPED. Swap the two wires.");
  else            Serial.println("RESULT: nothing on the bus. Check power, ground, loose or unsoldered pins.");
  Serial.println();
  delay(3000);
}
