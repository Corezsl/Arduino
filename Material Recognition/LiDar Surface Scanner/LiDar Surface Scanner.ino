#include <Arduino.h>

// TF-Luna on ESP32 Serial1. Module defaults: 115200 8N1, 100 Hz frames.
const uint8_t LIDAR_RX_PIN = 16;   // ESP32 RX <- TF-Luna TXD
const uint8_t LIDAR_TX_PIN = 17;   // ESP32 TX -> TF-Luna RXD
const uint8_t PAN_SERVO_PIN = 18;
const uint8_t TILT_SERVO_PIN = 19;

const uint32_t SERIAL_BAUD = 115200;
const uint32_t LIDAR_BAUD = 115200;

const uint32_t SERVO_PWM_HZ = 50;
const uint8_t SERVO_PWM_BITS = 16;
const float SERVO_PERIOD_US = 1000000.0f / SERVO_PWM_HZ;
const float SERVO_MIN_US = 500.0f;
const float SERVO_MAX_US = 2500.0f;

// Geometry in degrees: pan 0 points along +X and tilt 0 is horizontal.
// Servo angle = geometry angle + SERVO_CENTER_DEG, so the sensor faces +X at centre.
const float SERVO_CENTER_DEG = 90.0f;
const float PAN_MIN_DEG = -60.0f;
const float PAN_MAX_DEG = 60.0f;
const float PAN_STEP_DEG = 2.0f;
const float TILT_MIN_DEG = -20.0f;
const float TILT_MAX_DEG = 20.0f;
const float TILT_STEP_DEG = 2.0f;
const int PAN_COUNT = (int)((PAN_MAX_DEG - PAN_MIN_DEG) / PAN_STEP_DEG + 0.5f) + 1;
const int TILT_COUNT = (int)((TILT_MAX_DEG - TILT_MIN_DEG) / TILT_STEP_DEG + 0.5f) + 1;

// Pivot to TF-Luna optical centre, measured along the beam.
const float SENSOR_OFFSET_MM = 0.0f;

const uint32_t SETTLE_MS = 50;
const uint32_t SAMPLE_TIMEOUT_MS = 120;
const uint8_t SAMPLES_PER_POINT = 5;
const uint32_t LIDAR_TIMEOUT_MS = 500;
const uint16_t MIN_AMPLITUDE = 100;
// Amp above 32767 means ambient-light overexposure; 65535 is saturated.
const uint16_t MAX_AMPLITUDE = 32767;

char commandBuffer[32];
uint8_t commandLength = 0;
bool commandOverflow = false;

uint8_t frameBytes[9];
uint8_t frameLength = 0;

enum ScanPhase : uint8_t { SCAN_SETTLE, SCAN_SAMPLE };

bool scanning = false;
ScanPhase phase = SCAN_SETTLE;
int row = 0;
int col = 0;
uint32_t phaseStartMs = 0;
uint32_t lastFrameMs = 0;
uint16_t sampleDistanceCm[SAMPLES_PER_POINT];
uint8_t sampleCount = 0;
uint32_t sampleAmplitudeSum = 0;
uint32_t pointsWritten = 0;
uint32_t pointsMissed = 0;

void writeServo(uint8_t pin, float servoDeg) {
  const float clampedDeg = constrain(servoDeg, 0.0f, 180.0f);
  const float pulseUs = SERVO_MIN_US + (SERVO_MAX_US - SERVO_MIN_US) * clampedDeg / 180.0f;
  const float maxDuty = (float)((1UL << SERVO_PWM_BITS) - 1);
  ledcWrite(pin, (uint32_t)(pulseUs / SERVO_PERIOD_US * maxDuty));
}

void homeServos() {
  writeServo(PAN_SERVO_PIN, SERVO_CENTER_DEG);
  writeServo(TILT_SERVO_PIN, SERVO_CENTER_DEG);
}

// Reads one checksum-valid TF-Luna frame. Returns false when no complete frame is buffered.
bool readLidarFrame(uint16_t &distanceCm, uint16_t &amplitude) {
  while (Serial1.available() > 0) {
    const uint8_t incoming = Serial1.read();
    if (frameLength < 2) {
      // Frame header is 0x59 0x59; any other byte restarts the search.
      if (incoming == 0x59) {
        frameBytes[frameLength++] = incoming;
      } else {
        frameLength = 0;
      }
      continue;
    }

    frameBytes[frameLength++] = incoming;
    if (frameLength < 9) {
      continue;
    }
    frameLength = 0;

    uint8_t checksum = 0;
    for (uint8_t i = 0; i < 8; i++) {
      checksum += frameBytes[i];
    }
    if (checksum == frameBytes[8]) {
      distanceCm = frameBytes[2] | (frameBytes[3] << 8);
      amplitude = frameBytes[4] | (frameBytes[5] << 8);
      return true;
    }
  }
  return false;
}

bool isUsableReading(uint16_t distanceCm, uint16_t amplitude) {
  return distanceCm > 0 && amplitude >= MIN_AMPLITUDE && amplitude <= MAX_AMPLITUDE;
}

void currentAngles(float &panDeg, float &tiltDeg) {
  // Serpentine order: odd tilt rows sweep pan in reverse.
  const int panIndex = (row % 2 == 0) ? col : (PAN_COUNT - 1 - col);
  panDeg = PAN_MIN_DEG + panIndex * PAN_STEP_DEG;
  tiltDeg = TILT_MIN_DEG + row * TILT_STEP_DEG;
}

void moveToCurrentPoint() {
  float panDeg = 0.0f;
  float tiltDeg = 0.0f;
  currentAngles(panDeg, tiltDeg);
  writeServo(PAN_SERVO_PIN, panDeg + SERVO_CENTER_DEG);
  writeServo(TILT_SERVO_PIN, tiltDeg + SERVO_CENTER_DEG);
  phase = SCAN_SETTLE;
  phaseStartMs = millis();
  sampleCount = 0;
  sampleAmplitudeSum = 0;
}

void startScan() {
  row = 0;
  col = 0;
  pointsWritten = 0;
  pointsMissed = 0;
  scanning = true;
  lastFrameMs = millis();
  Serial.println(F("# SCAN_START"));
  Serial.println(F("pan_deg,tilt_deg,distance_mm,amplitude,x_mm,y_mm,z_mm"));
  moveToCurrentPoint();
}

void stopScan(const char *reason) {
  scanning = false;
  homeServos();
  Serial.printf("# SCAN_END %s points=%lu missed=%lu\n", reason,
                (unsigned long)pointsWritten, (unsigned long)pointsMissed);
}

uint16_t medianDistanceCm() {
  for (uint8_t i = 1; i < sampleCount; i++) {
    const uint16_t value = sampleDistanceCm[i];
    uint8_t j = i;
    while (j > 0 && sampleDistanceCm[j - 1] > value) {
      sampleDistanceCm[j] = sampleDistanceCm[j - 1];
      j--;
    }
    sampleDistanceCm[j] = value;
  }
  return sampleDistanceCm[sampleCount / 2];
}

void emitPoint(uint16_t distanceCm, float amplitude) {
  float panDeg = 0.0f;
  float tiltDeg = 0.0f;
  currentAngles(panDeg, tiltDeg);
  const float rangeMm = distanceCm * 10.0f;
  const float beamMm = rangeMm + SENSOR_OFFSET_MM;
  const float panRad = radians(panDeg);
  const float tiltRad = radians(tiltDeg);
  const float x = beamMm * cosf(tiltRad) * cosf(panRad);
  const float y = beamMm * cosf(tiltRad) * sinf(panRad);
  const float z = beamMm * sinf(tiltRad);
  Serial.printf("%.1f,%.1f,%.0f,%.0f,%.1f,%.1f,%.1f\n", panDeg, tiltDeg, rangeMm,
                amplitude, x, y, z);
  pointsWritten++;
}

bool advancePoint() {
  if (++col < PAN_COUNT) {
    return true;
  }
  col = 0;
  return ++row < TILT_COUNT;
}

void finishPoint() {
  if (sampleCount == 0) {
    pointsMissed++;
  } else {
    emitPoint(medianDistanceCm(), (float)sampleAmplitudeSum / sampleCount);
  }

  if (advancePoint()) {
    moveToCurrentPoint();
  } else {
    stopScan("DONE");
  }
}

void processCommand(const char *command) {
  if (strcmp(command, "START") == 0) {
    if (scanning) {
      Serial.println(F("# ERROR: scan already running"));
    } else {
      startScan();
    }
  } else if (strcmp(command, "STOP") == 0) {
    if (scanning) {
      stopScan("STOPPED");
    } else {
      homeServos();
      Serial.println(F("# HOMED"));
    }
  } else if (command[0] != '\0') {
    Serial.println(F("# ERROR: unknown command"));
  }
}

void serviceSerial() {
  while (Serial.available() > 0) {
    const char incoming = static_cast<char>(Serial.read());
    if (incoming == '\r' || incoming == '\n') {
      if (!commandOverflow) {
        commandBuffer[commandLength] = '\0';
        processCommand(commandBuffer);
      } else {
        Serial.println(F("# ERROR: command too long"));
      }
      commandLength = 0;
      commandOverflow = false;
    } else if (!commandOverflow) {
      if (commandLength < sizeof(commandBuffer) - 1) {
        commandBuffer[commandLength++] = incoming;
      } else {
        commandOverflow = true;
      }
    }
  }
}

void setup() {
  Serial.begin(SERIAL_BAUD);
  Serial1.begin(LIDAR_BAUD, SERIAL_8N1, LIDAR_RX_PIN, LIDAR_TX_PIN);

  if (!ledcAttach(PAN_SERVO_PIN, SERVO_PWM_HZ, SERVO_PWM_BITS) ||
      !ledcAttach(TILT_SERVO_PIN, SERVO_PWM_HZ, SERVO_PWM_BITS)) {
    Serial.println(F("# FAULT: servo PWM setup failed"));
    while (true) {
      delay(1000);
    }
  }

  homeServos();
  Serial.println(F("# LiDar surface scanner ready. Send START or STOP."));
}

void loop() {
  serviceSerial();

  uint16_t distanceCm = 0;
  uint16_t amplitude = 0;
  while (readLidarFrame(distanceCm, amplitude)) {
    lastFrameMs = millis();
    if (scanning && phase == SCAN_SAMPLE && sampleCount < SAMPLES_PER_POINT &&
        isUsableReading(distanceCm, amplitude)) {
      sampleDistanceCm[sampleCount++] = distanceCm;
      sampleAmplitudeSum += amplitude;
    }
  }

  if (!scanning) {
    return;
  }

  if (millis() - lastFrameMs > LIDAR_TIMEOUT_MS) {
    stopScan("LIDAR_TIMEOUT");
    return;
  }

  if (phase == SCAN_SETTLE) {
    if (millis() - phaseStartMs >= SETTLE_MS) {
      phase = SCAN_SAMPLE;
      phaseStartMs = millis();
    }
  } else if (sampleCount >= SAMPLES_PER_POINT ||
             millis() - phaseStartMs >= SAMPLE_TIMEOUT_MS) {
    finishPoint();
  }
}
