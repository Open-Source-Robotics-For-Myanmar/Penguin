
#include <Arduino.h>
#include <Wire.h>

// ======================================
// ESP32-S3 I2C SCANNER
// MPU9250 / MPU6500
// ======================================

#define I2C_SDA 8
#define I2C_SCL 9

#define I2C_FREQUENCY 100000

void setup() {

  Serial.begin(115200);
  delay(1000);

  Serial.println();
  Serial.println("==============================");
  Serial.println(" ESP32-S3 I2C SCANNER");
  Serial.println("==============================");

  Wire.begin(I2C_SDA, I2C_SCL);
  Wire.setClock(I2C_FREQUENCY);

  Serial.printf("SDA: GPIO %d\n", I2C_SDA);
  Serial.printf("SCL: GPIO %d\n", I2C_SCL);
  Serial.println("Scanning I2C bus...");
}

void loop() {

  byte error;
  int devicesFound = 0;

  Serial.println();
  Serial.println("Scanning...");

  for (byte address = 1; address < 127; address++) {

    Wire.beginTransmission(address);
    error = Wire.endTransmission();

    if (error == 0) {

      Serial.print("I2C device found at address: 0x");

      if (address < 16) {
        Serial.print("0");
      }

      Serial.println(address, HEX);

      devicesFound++;
    }
  }

  if (devicesFound == 0) {

    Serial.println("No I2C devices found!");

  } else {

    Serial.printf(
      "Scan complete. Found %d device(s).\n",
      devicesFound
    );
  }

  delay(3000);
}
