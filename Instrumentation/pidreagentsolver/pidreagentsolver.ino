#include <Arduino.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

const uint8_t FLOW_PULSE_PIN = 27;
const uint8_t PUMP_PWM_PIN = 25;
const uint8_t LEVEL_OK_PIN = 32;
const uint8_t ESTOP_NC_PIN = 33;

// Calibrate from a measured dispense before enabling dosing.
const float PULSES_PER_ML = 0.0f;
const float MAX_DOSE_ML = 100.0f;
const float MIN_FLOW_ML_PER_MIN = 1.0f;
const float MAX_FLOW_ML_PER_MIN = 100.0f;

// Initial tuning values; retune for the pump, tubing, and flow meter.
const float PID_KP = 2.0f;
const float PID_KI = 0.5f;
const float PID_KD = 0.05f;
const uint8_t MIN_PUMP_PWM = 50;
const uint8_t MAX_PUMP_PWM = 255;

const uint32_t CONTROL_PERIOD_MS = 250;
const uint32_t LEVEL_SAMPLE_PERIOD_MS = 20;
const uint8_t LEVEL_STABLE_SAMPLES = 5;
const uint32_t MIN_FLOW_STALL_TIMEOUT_MS = 10000;
const uint32_t MAX_DOSE_DURATION_MS = 30UL * 60UL * 1000UL;

portMUX_TYPE flowPulseMux = portMUX_INITIALIZER_UNLOCKED;
volatile uint32_t flowPulseCount = 0;

bool dosing = false;
bool levelPresent = false;
bool faultLatched = false;
const char *faultReason = "NONE";

float requestedDoseMl = 0.0f;
float targetFlowMlMin = 0.0f;
float measuredFlowMlMin = 0.0f;
float integralTerm = 0.0f;
float previousFlowMlMin = 0.0f;
uint8_t pumpPwm = 0;

uint32_t doseStartPulseCount = 0;
uint32_t lastSamplePulseCount = 0;
uint32_t lastFlowPulseMs = 0;
uint32_t doseStartMs = 0;
uint32_t lastControlMs = 0;
uint32_t lastLevelSampleMs = 0;
uint8_t levelCandidateSamples = 0;
bool levelCandidate = false;

char commandBuffer[48];
uint8_t commandLength = 0;
bool commandOverflow = false;

void IRAM_ATTR onFlowPulse() {
  portENTER_CRITICAL_ISR(&flowPulseMux);
  ++flowPulseCount;
  portEXIT_CRITICAL_ISR(&flowPulseMux);
}

uint32_t readFlowPulseCount() {
  portENTER_CRITICAL(&flowPulseMux);
  const uint32_t count = flowPulseCount;
  portEXIT_CRITICAL(&flowPulseMux);
  return count;
}

void writePump(uint8_t pwm) {
  pumpPwm = pwm;
  analogWrite(PUMP_PWM_PIN, pwm);
}

void stopDose(const char *reason, bool latchFault) {
  writePump(0);
  dosing = false;
  integralTerm = 0.0f;
  if (latchFault) {
    faultLatched = true;
    faultReason = reason;
  }
  Serial.print(F("# "));
  Serial.println(reason);
}

void serviceLevelSensor(uint32_t now) {
  if (now - lastLevelSampleMs < LEVEL_SAMPLE_PERIOD_MS) {
    return;
  }
  lastLevelSampleMs = now;

  const bool samplePresent = digitalRead(LEVEL_OK_PIN) == HIGH;
  if (samplePresent != levelCandidate) {
    levelCandidate = samplePresent;
    levelCandidateSamples = 1;
  } else if (levelCandidateSamples < LEVEL_STABLE_SAMPLES) {
    ++levelCandidateSamples;
  }

  if (levelCandidateSamples >= LEVEL_STABLE_SAMPLES) {
    levelPresent = levelCandidate;
  }
}

void serviceSafety() {
  if (digitalRead(ESTOP_NC_PIN) == HIGH) {
    if (!faultLatched) {
      stopDose("FAULT_ESTOP_OPEN", true);
    }
    return;
  }
  if (dosing && !levelPresent) {
    stopDose("FAULT_LOW_LEVEL_DRY_RUN", true);
  }
}

void printStatus() {
  Serial.print(F("# dosing="));
  Serial.print(dosing ? F("1") : F("0"));
  Serial.print(F(" level_ok="));
  Serial.print(levelPresent ? F("1") : F("0"));
  Serial.print(F(" fault="));
  Serial.println(faultReason);
}

void startDose(float doseMl, float flowMlMin) {
  if (dosing) {
    Serial.println(F("# ERROR: a dose is already active"));
    return;
  }
  if (faultLatched) {
    Serial.print(F("# ERROR: clear fault first: "));
    Serial.println(faultReason);
    return;
  }
  if (digitalRead(ESTOP_NC_PIN) == HIGH) {
    Serial.println(F("# ERROR: emergency-stop circuit is open"));
    return;
  }
  if (!levelPresent) {
    Serial.println(F("# ERROR: capacitive level sensor does not indicate liquid"));
    return;
  }
  if (!isfinite(PULSES_PER_ML) || PULSES_PER_ML <= 0.0f) {
    Serial.println(F("# ERROR: set PULSES_PER_ML from measured-volume calibration"));
    return;
  }
  if (!isfinite(doseMl) || doseMl <= 0.0f || doseMl > MAX_DOSE_ML ||
      !isfinite(flowMlMin) || flowMlMin < MIN_FLOW_ML_PER_MIN ||
      flowMlMin > MAX_FLOW_ML_PER_MIN) {
    Serial.println(F("# ERROR: dose or flow request is outside configured limits"));
    return;
  }

  const float estimatedDurationMs = doseMl * 60000.0f / flowMlMin;
  if (!isfinite(estimatedDurationMs) ||
      estimatedDurationMs > static_cast<float>(MAX_DOSE_DURATION_MS)) {
    Serial.println(F("# ERROR: requested dose exceeds maximum run duration"));
    return;
  }

  requestedDoseMl = doseMl;
  targetFlowMlMin = flowMlMin;
  measuredFlowMlMin = 0.0f;
  integralTerm = 0.0f;
  previousFlowMlMin = 0.0f;
  doseStartPulseCount = readFlowPulseCount();
  lastSamplePulseCount = doseStartPulseCount;
  doseStartMs = millis();
  lastControlMs = doseStartMs;
  lastFlowPulseMs = doseStartMs;
  dosing = true;
  writePump(MIN_PUMP_PWM);
  Serial.println(F("# DOSE_STARTED"));
}

void clearFault() {
  if (dosing) {
    Serial.println(F("# ERROR: stop the dose before clearing faults"));
    return;
  }
  if (digitalRead(ESTOP_NC_PIN) == HIGH || !levelPresent) {
    Serial.println(F("# ERROR: restore E-stop and liquid level before clearing"));
    return;
  }
  faultLatched = false;
  faultReason = "NONE";
  Serial.println(F("# FAULT_CLEARED"));
}

void processCommand(char *command) {
  if (strcmp(command, "STOP") == 0) {
    stopDose("DOSE_STOPPED", false);
  } else if (strcmp(command, "STATUS") == 0) {
    printStatus();
  } else if (strcmp(command, "CLEAR") == 0) {
    clearFault();
  } else if (strncmp(command, "DOSE", 4) == 0 &&
             (command[4] == ' ' || command[4] == '\t')) {
    float doseMl = 0.0f;
    float flowMlMin = 0.0f;
    char extra = '\0';
    const int parsed = sscanf(command + 4, "%f %f %c",
                              &doseMl, &flowMlMin, &extra);
    if (parsed != 2) {
      Serial.println(F("# ERROR: use DOSE <volume_ml> <flow_ml_min>"));
      return;
    }
    startDose(doseMl, flowMlMin);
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

uint32_t flowStallTimeoutMs() {
  const float expectedPulseIntervalMs =
      60000.0f / (targetFlowMlMin * PULSES_PER_ML);
  const float expectedTimeoutMs = expectedPulseIntervalMs * 4.0f + 1000.0f;
  if (!isfinite(expectedTimeoutMs) ||
      expectedTimeoutMs > static_cast<float>(MAX_DOSE_DURATION_MS)) {
    return MAX_DOSE_DURATION_MS;
  }
  const uint32_t calculated = static_cast<uint32_t>(expectedTimeoutMs);
  return calculated > MIN_FLOW_STALL_TIMEOUT_MS
             ? calculated
             : MIN_FLOW_STALL_TIMEOUT_MS;
}

void serviceFlowControl(uint32_t now) {
  if (!dosing || now - lastControlMs < CONTROL_PERIOD_MS) {
    return;
  }

  const float dt = static_cast<float>(now - lastControlMs) / 1000.0f;
  lastControlMs = now;
  const uint32_t pulseCount = readFlowPulseCount();
  const uint32_t newPulses = pulseCount - lastSamplePulseCount;
  lastSamplePulseCount = pulseCount;

  if (newPulses > 0) {
    lastFlowPulseMs = now;
  }
  measuredFlowMlMin =
      (static_cast<float>(newPulses) / PULSES_PER_ML) * (60.0f / dt);

  const uint32_t deliveredPulses = pulseCount - doseStartPulseCount;
  const float deliveredMl = static_cast<float>(deliveredPulses) / PULSES_PER_ML;
  if (deliveredMl >= requestedDoseMl) {
    stopDose("DOSE_COMPLETE", false);
  } else if (now - doseStartMs >= MAX_DOSE_DURATION_MS) {
    stopDose("FAULT_MAX_DOSE_DURATION", true);
  } else if (pumpPwm > 0 &&
             now - lastFlowPulseMs >= flowStallTimeoutMs()) {
    stopDose("FAULT_NO_FLOW_PULSES", true);
  }

  if (dosing) {
    const float error = targetFlowMlMin - measuredFlowMlMin;
    const float derivative = (measuredFlowMlMin - previousFlowMlMin) / dt;
    float unconstrained = PID_KP * error + integralTerm - PID_KD * derivative;

    const bool saturatedHigh = unconstrained >= MAX_PUMP_PWM;
    const bool saturatedLow = unconstrained <= 0.0f;
    if ((!saturatedHigh && !saturatedLow) ||
        (saturatedHigh && error < 0.0f) ||
        (saturatedLow && error > 0.0f)) {
      integralTerm += PID_KI * error * dt;
      if (integralTerm > MAX_PUMP_PWM) {
        integralTerm = MAX_PUMP_PWM;
      } else if (integralTerm < -MAX_PUMP_PWM) {
        integralTerm = -MAX_PUMP_PWM;
      }
    }

    unconstrained = PID_KP * error + integralTerm - PID_KD * derivative;
    uint8_t output = 0;
    if (unconstrained > 0.0f) {
      if (unconstrained < MIN_PUMP_PWM) {
        output = MIN_PUMP_PWM;
      } else if (unconstrained >= MAX_PUMP_PWM) {
        output = MAX_PUMP_PWM;
      } else {
        output = static_cast<uint8_t>(unconstrained + 0.5f);
      }
    }
    writePump(output);
    previousFlowMlMin = measuredFlowMlMin;
  }

  Serial.print(now - doseStartMs);
  Serial.print(',');
  Serial.print(targetFlowMlMin, 3);
  Serial.print(',');
  Serial.print(measuredFlowMlMin, 3);
  Serial.print(',');
  Serial.print(deliveredMl, 3);
  Serial.print(',');
  Serial.print(pumpPwm);
  Serial.print(',');
  Serial.println(levelPresent ? 1 : 0);
}

void setup() {
  pinMode(FLOW_PULSE_PIN, INPUT_PULLUP);
  pinMode(PUMP_PWM_PIN, OUTPUT);
  analogWrite(PUMP_PWM_PIN, 0);
  pinMode(LEVEL_OK_PIN, INPUT_PULLDOWN);
  pinMode(ESTOP_NC_PIN, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(FLOW_PULSE_PIN), onFlowPulse, RISING);

  Serial.begin(115200);
  Serial.println(F("# PID peristaltic reagent doser"));
  Serial.println(F("# t_ms,target_flow_ml_min,measured_flow_ml_min,dosed_ml,pwm,level_ok"));
  Serial.println(F("# Calibrate PULSES_PER_ML; send DOSE <volume_ml> <flow_ml_min>"));
}

void loop() {
  serviceSerial();
  const uint32_t now = millis();
  serviceLevelSensor(now);
  serviceSafety();
  serviceFlowControl(now);
}
