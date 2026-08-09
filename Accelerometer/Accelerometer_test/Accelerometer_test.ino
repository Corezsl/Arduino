#include <Wire.h>

const int MPU_ADDR = 0x68;

void setup() {
  Wire.begin();
  Wire.setClock(100000); // 100kHz I2C Clock
  Serial.begin(115200);

  // Wake up MPU-6050
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x6B); // PWR_MGMT_1 register
  Wire.write(0x00); // Set to 0 to wake device
  Wire.endTransmission(true);

  delay(100);
}

void loop() {
  // Point to Accelerometer Registers (0x3B)
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  Wire.endTransmission(false);

  // Request 6 bytes (X, Y, Z high & low bytes)
  byte bytesReceived = Wire.requestFrom(MPU_ADDR, 6, true);

  if (bytesReceived == 6) {
    int16_t rawX = Wire.read() << 8 | Wire.read();
    int16_t rawY = Wire.read() << 8 | Wire.read();
    int16_t rawZ = Wire.read() << 8 | Wire.read();

    // Convert raw values to G-force (16384 LSB/g for default +/- 2g range)
    float accelX = rawX / 16384.0;
    float accelY = rawY / 16384.0;
    float accelZ = rawZ / 16384.0;

    // Format formatted strings for Arduino Serial Plotter
    Serial.print("X_Accel_g:");
    Serial.print(accelX, 3);
    Serial.print(",");
    Serial.print("Y_Accel_g:");
    Serial.print(accelY, 3);
    Serial.print(",");
    Serial.print("Z_Accel_g:");
    Serial.println(accelZ, 3);
  }

  delay(50); // ~20 updates per second for smooth graphs
}