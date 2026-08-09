#include <SPI.h>
#include <MFRC522.h>

#define SS_PIN 10  // SDA Pin
#define RST_PIN 9  // Reset Pin

// Create instance of MFRC522
MFRC522 rfid(SS_PIN, RST_PIN);

void setup() {
  Serial.begin(9600);
  while (!Serial); // Wait for Serial Monitor to open (needed for ATmega32U4 boards)

  SPI.begin();     // Init SPI bus
  rfid.PCD_Init(); // Init MFRC522 module

  Serial.println("\n------------------------------------");
  Serial.println("--- MFRC522 RFID Connection Test ---");
  Serial.println("------------------------------------");

  // 1. HARDWARE SPI COMMUNICATION TEST
  byte v = rfid.PCD_ReadRegister(rfid.VersionReg);
  Serial.print("Firmware Version: 0x");
  Serial.print(v, HEX);

  if (v == 0x91 || v == 0x92) {
    Serial.println(" (Official / Genuine RC522 Detected)");
  } else if (v == 0x88) {
    Serial.println(" (Clone / Variant RC522 Detected)");
  } else if (v == 0x00 || v == 0xFF) {
    Serial.println(" -> ERROR: MFRC522 NOT DETECTED!");
    Serial.println("Check 3.3V power, GND, and SPI connections (MISO, MOSI, SCK, SDA).");
    while (true); // Halt execution if board is not responding
  } else {
    Serial.println(" (Unknown / Custom Board)");
  }

  Serial.println("\nSUCCESS: Communication verified!");
  Serial.println("Scan an RFID tag/card near the module...\n");
}

void loop() {
  // Check if a new card is present
  if (!rfid.PICC_IsNewCardPresent()) {
    return;
  }

  // Select one of the cards
  if (!rfid.PICC_ReadCardSerial()) {
    return;
  }

  // 2. CARD READ TEST: Print Card UID
  Serial.print("Card Scanned! UID:");
  for (byte i = 0; i < rfid.uid.size; i++) {
    Serial.print(rfid.uid.uidByte[i] < 0x10 ? " 0" : " ");
    Serial.print(rfid.uid.uidByte[i], HEX);
  }
  Serial.println();

  // Halt PICC to stop reading the same card repeatedly
  rfid.PICC_HaltA();
  rfid.PCD_StopCrypto1();
}