#include <SPI.h>
#include <MFRC522.h>
#define SS_PIN 10
#define RST_PIN 9 
#define LASER_PIN 8

MFRC522 rfid(SS_PIN, RST_PIN);

void setup(){
  Serial.begin(115200);

  while(!Serial);

  pinMode(LASER_PIN, OUTPUT);
  digitalWrite(LASER_PIN, LOW);
  
  SPI.begin();
  rfid.PCD_Init();

  Serial.println("\n--- Laser Primed ---");
}

void loop(){
  if (!rfid.PICC_IsNewCardPresent()){
    return;
  }
  if (!rfid.PICC_ReadCardSerial()){
    return;
  }

  Serial.print("Card scanned! \n UID: ");
  for (byte i = 0; i < rfid.uid.size; i++){
    Serial.print(rfid.uid.uidByte[i] < 0x10 ? " 0 " : " ");
    Serial.print(rfid.uid.uidByte[i], HEX);
  }
  Serial.println();

  Serial.println(">>> ACTIVATING LASER <<<");
  digitalWrite(LASER_PIN, HIGH);
  delay(20000);
  Serial.println(">>> LASER DEACTIVATED <<<");
  digitalWrite(LASER_PIN, LOW);

  rfid.PICC_HaltA();
  rfid.PCD_StopCrypto1();
  
}