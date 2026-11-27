#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include <Wire.h>

Adafruit_MPU6050 mpu;

void setup() {
  Serial.begin(115200);
  while (!Serial);

  Wire.begin();
  
  // Force a 3ms I2C timeout so Wire never freezes forever
  Wire.setWireTimeout(3000, true);

  Serial.println("\n--- Starting Hardware Test ---");

  // Attempt connection
  if (!mpu.begin()) {
    Serial.println(">>> TIMEOUT / FAIL: No response on A4/A5! <<<");
    Serial.println("1. Verify VCC is on 5V (not 3.3V).");
    Serial.println("2. Try swapping A4 and A5.");
    Serial.println("3. Ensure header pins are soldered to the sensor module.");
  } else {
    Serial.println(">>> SUCCESS! MPU-6050 Connected! <<<");
  }
}

void loop() {
  // Empty loop for diagnostic test
}