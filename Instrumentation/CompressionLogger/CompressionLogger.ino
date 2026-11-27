#include <Arduino.h>
#include <math.h>

// STEP/DIR driver (A4988, DRV8825, or equivalent); not a motor driver itself.
const uint8_t HX711_DOUT_PIN = 2;
const uint8_t HX711_SCK_PIN = 3;
const uint8_t STEPPER_STEP_PIN = 5;
const uint8_t STEPPER_DIR_PIN = 6;
const uint8_t STEPPER_ENABLE_PIN = 7;  // Most STEP/DIR drivers enable LOW.
const uint8_t ESTOP_NC_PIN = 8;
const uint8_t RETRACT_LIMIT_NC_PIN = 9;
const uint8_t COMPRESS_LIMIT_NC_PIN = 10;

// Set these for the actual mechanics, microstepping, and load-cell calibration.
const float STEPS_PER_MM = 400.0f;
const float MAX_TRAVEL_MM = 10.0f;
const float SPEED_MM_PER_S = 0.5f;
const float MAX_FORCE_N = 100.0f;
const float COUNTS_PER_NEWTON = 0.0f;  // Set from a known-load calibration before use.

const uint8_t TARE_SAMPLE_COUNT = 10;
const uint32_t STEP_PULSE_US = 3;

enum RunState : uint8_t {
  IDLE,
  COMPRESSING,
  RETRACTING
};

RunState runState = IDLE;
int32_t tareOffset = 0;
int32_t positionSteps = 0;
int32_t targetSteps = 0;
uint32_t runStartUs = 0;
uint32_t nextStepUs = 0;
uint32_t stepIntervalUs = 0;
uint32_t stepHighSinceUs = 0;
bool stepPinHigh = false;
bool tareValid = false;

char commandBuffer[24];
uint8_t commandLength = 0;

bool hx711Ready() {
  return digitalRead(HX711_DOUT_PIN) == LOW;
}

bool readHx711(int32_t &reading, uint32_t timeoutMs) {
  const uint32_t waitStart = millis();
  while (!hx711Ready()) {
    if (millis() - waitStart >= timeoutMs) {
      return false;
    }
  }

  uint32_t value = 0;
  for (uint8_t bit = 0; bit < 24; ++bit) {
    digitalWrite(HX711_SCK_PIN, HIGH);
    value <<= 1;
    if (digitalRead(HX711_DOUT_PIN) == HIGH) {
      value |= 1;
    }
    digitalWrite(HX711_SCK_PIN, LOW);
  }

  // The 25th clock selects channel A, gain 128 for the next conversion.
  digitalWrite(HX711_SCK_PIN, HIGH);
  digitalWrite(HX711_SCK_PIN, LOW);

  if (value & 0x800000UL) {
    value |= 0xFF000000UL;
  }
  reading = static_cast<int32_t>(value);
  return true;
}

void setIdle(const __FlashStringHelper *reason) {
  runState = IDLE;
  digitalWrite(STEPPER_STEP_PIN, LOW);
  stepPinHigh = false;
  digitalWrite(STEPPER_ENABLE_PIN, HIGH);
  Serial.print(F("# "));
  Serial.println(reason);
}

bool estopOpen() {
  return digitalRead(ESTOP_NC_PIN) == HIGH;
}

void startCompression() {
  if (runState != IDLE) {
    Serial.println(F("# ERROR: already running"));
    return;
  }
  if (estopOpen()) {
    Serial.println(F("# ERROR: emergency-stop circuit open"));
    return;
  }
  if (!tareValid) {
    Serial.println(F("# ERROR: run TARE before START"));
    return;
  }
  if (!isfinite(COUNTS_PER_NEWTON) || COUNTS_PER_NEWTON == 0.0f) {
    Serial.println(F("# ERROR: set COUNTS_PER_NEWTON from calibration"));
    return;
  }
  if (!isfinite(STEPS_PER_MM) || STEPS_PER_MM <= 0.0f ||
      !isfinite(MAX_TRAVEL_MM) || MAX_TRAVEL_MM <= 0.0f ||
      !isfinite(SPEED_MM_PER_S) || SPEED_MM_PER_S <= 0.0f ||
      !isfinite(MAX_FORCE_N) || MAX_FORCE_N <= 0.0f) {
    Serial.println(F("# ERROR: invalid motion or force configuration"));
    return;
  }
  if (digitalRead(COMPRESS_LIMIT_NC_PIN) == HIGH) {
    Serial.println(F("# ERROR: compression limit circuit open"));
    return;
  }

  const float interval = 1000000.0f / (STEPS_PER_MM * SPEED_MM_PER_S);
  if (interval < 1000.0f || interval > 4294960000.0f) {
    Serial.println(F("# ERROR: step rate outside supported range"));
    return;
  }

  stepIntervalUs = static_cast<uint32_t>(interval);
  targetSteps = static_cast<int32_t>(MAX_TRAVEL_MM * STEPS_PER_MM);
  if (targetSteps <= 0 || positionSteps < 0 || positionSteps >= targetSteps) {
    Serial.println(F("# ERROR: ZERO position or travel configuration is invalid"));
    return;
  }

  digitalWrite(STEPPER_ENABLE_PIN, LOW);
  digitalWrite(STEPPER_DIR_PIN, HIGH);  // HIGH is compression; change for your mechanics.
  runStartUs = micros();
  nextStepUs = runStartUs + stepIntervalUs;
  runState = COMPRESSING;
  Serial.println(F("# RUN_START"));
}

void zeroPosition() {
  if (runState != IDLE) {
    Serial.println(F("# ERROR: ZERO is only allowed while idle"));
    return;
  }
  positionSteps = 0;
  Serial.println(F("# POSITION_ZEROED"));
}

void tareLoadCell() {
  if (runState != IDLE) {
    Serial.println(F("# ERROR: TARE is only allowed while idle"));
    return;
  }

  int64_t total = 0;
  int32_t sample = 0;
  for (uint8_t i = 0; i < TARE_SAMPLE_COUNT; ++i) {
    if (!readHx711(sample, 1500)) {
      tareValid = false;
      Serial.println(F("# ERROR: HX711 timed out during tare"));
      return;
    }
    total += sample;
  }

  tareOffset = static_cast<int32_t>(total / TARE_SAMPLE_COUNT);
  tareValid = true;
  Serial.print(F("# TARE_RAW="));
  Serial.println(tareOffset);
}

void printRawSample() {
  if (runState != IDLE) {
    Serial.println(F("# ERROR: RAW is only allowed while idle"));
    return;
  }
  int32_t sample = 0;
  if (!readHx711(sample, 1500)) {
    Serial.println(F("# ERROR: HX711 timed out"));
    return;
  }
  Serial.print(F("# HX711_RAW="));
  Serial.println(sample);
}

void processCommand(char *command) {
  if (strcmp(command, "START") == 0) {
    startCompression();
  } else if (strcmp(command, "STOP") == 0) {
    setIdle(F("STOPPED_BY_COMMAND"));
  } else if (strcmp(command, "TARE") == 0) {
    tareLoadCell();
  } else if (strcmp(command, "ZERO") == 0) {
    zeroPosition();
  } else if (strcmp(command, "RAW") == 0) {
    printRawSample();
  } else if (command[0] != '\0') {
    Serial.println(F("# ERROR: unknown command"));
  }
}

void serviceSerial() {
  while (Serial.available() > 0) {
    const char incoming = static_cast<char>(Serial.read());
    if (incoming == '\r' || incoming == '\n') {
      commandBuffer[commandLength] = '\0';
      processCommand(commandBuffer);
      commandLength = 0;
    } else if (commandLength < sizeof(commandBuffer) - 1) {
      commandBuffer[commandLength++] = incoming;
    } else {
      commandLength = 0;
      Serial.println(F("# ERROR: command too long"));
    }
  }
}

void finishRetraction() {
  setIdle(F("RUN_COMPLETE"));
}

void serviceMotion(uint32_t now) {
  if (runState == IDLE) {
    return;
  }
  if (estopOpen()) {
    setIdle(F("ABORT_ESTOP_OPEN"));
    return;
  }

  if (runState == COMPRESSING &&
      digitalRead(COMPRESS_LIMIT_NC_PIN) == HIGH) {
    setIdle(F("ABORT_COMPRESSION_LIMIT"));
    return;
  }

  if (runState == RETRACTING &&
      digitalRead(RETRACT_LIMIT_NC_PIN) == HIGH) {
    finishRetraction();
    return;
  }

  if (stepPinHigh) {
    if (now - stepHighSinceUs >= STEP_PULSE_US) {
      digitalWrite(STEPPER_STEP_PIN, LOW);
      stepPinHigh = false;
    }
    return;
  }

  if (runState == COMPRESSING && positionSteps >= targetSteps) {
    runState = RETRACTING;
    digitalWrite(STEPPER_DIR_PIN, LOW);
    nextStepUs = now + stepIntervalUs;
    Serial.println(F("# RETRACT_START"));
    return;
  }
  if (runState == RETRACTING && positionSteps <= 0) {
    finishRetraction();
    return;
  }
  if (now - nextStepUs < 0x80000000UL) {
    digitalWrite(STEPPER_STEP_PIN, HIGH);
    stepPinHigh = true;
    stepHighSinceUs = now;
    positionSteps += (runState == COMPRESSING) ? 1 : -1;
    nextStepUs += stepIntervalUs;
  }
}

void logLoadCellSample() {
  if (runState == IDLE || !hx711Ready()) {
    return;
  }

  int32_t raw = 0;
  if (!readHx711(raw, 5)) {
    return;
  }

  const uint32_t timestampUs = micros() - runStartUs;
  const RunState sampledState = runState;
  const float forceN = static_cast<float>(raw - tareOffset) / COUNTS_PER_NEWTON;
  if (forceN >= MAX_FORCE_N) {
    setIdle(F("ABORT_MAX_FORCE"));
  }

  Serial.print(timestampUs);
  Serial.print(',');
  Serial.print(sampledState == COMPRESSING ? F("COMPRESS") : F("RETRACT"));
  Serial.print(',');
  Serial.print(static_cast<float>(positionSteps) / STEPS_PER_MM, 4);
  Serial.print(',');
  Serial.print(forceN, 3);
  Serial.print(',');
  Serial.println(raw);
}

void setup() {
  pinMode(HX711_DOUT_PIN, INPUT);
  pinMode(HX711_SCK_PIN, OUTPUT);
  digitalWrite(HX711_SCK_PIN, LOW);
  pinMode(STEPPER_STEP_PIN, OUTPUT);
  pinMode(STEPPER_DIR_PIN, OUTPUT);
  pinMode(STEPPER_ENABLE_PIN, OUTPUT);
  digitalWrite(STEPPER_STEP_PIN, LOW);
  digitalWrite(STEPPER_ENABLE_PIN, HIGH);
  pinMode(ESTOP_NC_PIN, INPUT_PULLUP);
  pinMode(RETRACT_LIMIT_NC_PIN, INPUT_PULLUP);
  pinMode(COMPRESS_LIMIT_NC_PIN, INPUT_PULLUP);

  Serial.begin(115200);
  Serial.println(F("# HX711 synchronized compression logger"));
  Serial.println(F("# t_us,phase,displacement_mm,force_N,hx711_raw"));
  Serial.println(F("# Configure calibration and mechanics; send TARE, ZERO, then START"));
}

void loop() {
  serviceSerial();
  serviceMotion(micros());
  logLoadCellSample();
}
