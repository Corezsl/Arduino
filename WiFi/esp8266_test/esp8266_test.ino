#include <SoftwareSerial.h>

// RX = Pin 2 (Connects to Adapter TX), TX = Pin 3 (Connects to Adapter RX)
SoftwareSerial espSerial(2, 3);

void setup() {
  Serial.begin(9600);
  
  // Most factory ESP8266 modules default to 115200 baud
  espSerial.begin(9600); // Change from 115200 to 9600  
  Serial.println("ESP8266 Ready. Make sure Serial Monitor is set to 'Both NL & CR' at 9600 baud.");
}

void loop() {
  // Pass response from ESP8266 to Serial Monitor
  if (espSerial.available()) {
    Serial.write(espSerial.read());
  }
  
  // Pass command from Serial Monitor to ESP8266
  if (Serial.available()) {
    espSerial.write(Serial.read());
  }
}