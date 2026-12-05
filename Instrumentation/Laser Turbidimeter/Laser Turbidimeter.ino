#include <Arduino.h>
#include <math.h>
#include <string.h>

const uint8_t LASER_ENABLE_PIN = 7;
const uint8_t PHOTODIODE_TIA_PIN = A0;

// Use a driver with a logic-level enable; never drive a laser diode from a GPIO.
const uint16_t CARRIER_HZ = 100;
const uint16_t CARRIER_HALF_PERIOD_US = 1000000UL / (2UL * CARRIER_HZ);
const uint16_t SAMPLE_OFFSET_US = CARRIER_HALF_PERIOD_US / 2;
const uint8_t CYCLES_PER_READING = 16;
const uint16_t ADC_MAX_COUNTS = 1023;  // Uno/Nano 10-bit ADC; adjust for other boards.
const uint16_t ADC_SATURATION_MARGIN = 8;
const float MIN_REFERENCE_SIGNAL_COUNTS = 2.0f;

enum AcquisitionMode : uint8_t {
  IDLE,
  DARK_CALIBRATION,
  REFERENCE_CALIBRATION,
  MEASUREMENT
};

AcquisitionMode acquisitionMode = IDLE;
bool carrierOnPhase = false;
bool sampleTakenThisPhase = false;
bool haveOnSample = false;
bool adcSaturated = false;
uint16_t onSample = 0;
uint16_t offSample = 0;
uint32_t phaseStartUs = 0;
int32_t signalAccumulator = 0;
uint8_t accumulatedCycles = 0;
float darkOffsetCounts = 0.0f;
float referenceSignalCounts = 0.0f;
bool darkCalibrated = false;
bool referenceCalibrated = false;
uint32_t measurementStartMs = 0;

char commandBuffer[20];
uint8_t commandLength = 0;
bool commandOverflow = false;

void setLaserEnable(bool enabled) {
  digitalWrite(LASER_ENABLE_PIN, enabled ? HIGH : LOW);
}

void stopAcquisition(const __FlashStringHelper *message) {
  acquisitionMode = IDLE;
  carrierOnPhase = false;
  sampleTakenThisPhase = false;
  haveOnSample = false;
  setLaserEnable(false);
  if (message != nullptr) {
    Serial.println(message);
  }
}

void beginAcquisition(AcquisitionMode mode) {
  acquisitionMode = mode;
  carrierOnPhase = false;
  sampleTakenThisPhase = false;
  haveOnSample = false;
  signalAccumulator = 0;
  accumulatedCycles = 0;
  adcSaturated = false;
  phaseStartUs = micros();
  setLaserEnable(false);
}

void startDarkCalibration() {
  darkCalibrated = false;
  referenceCalibrated = false;
  beginAcquisition(DARK_CALIBRATION);
  Serial.println(F("# DARK_CALIBRATION_STARTED"));
}

void startReferenceCalibration() {
  if (!darkCalibrated) {
    Serial.println(F("# ERROR: run DARK before REF"));
    return;
  }
  referenceCalibrated = false;
  beginAcquisition(REFERENCE_CALIBRATION);
  Serial.println(F("# REFERENCE_CALIBRATION_STARTED"));
}

void startMeasurement() {
  if (!darkCalibrated || !referenceCalibrated ||
      referenceSignalCounts < MIN_REFERENCE_SIGNAL_COUNTS) {
    Serial.println(F("# ERROR: run DARK and REF before RUN"));
    return;
  }
  measurementStartMs = millis();
  beginAcquisition(MEASUREMENT);
  Serial.println(F("# MEASUREMENT_STARTED"));
}

void finishReading() {
  const float measuredSignal =
      static_cast<float>(signalAccumulator) / CYCLES_PER_READING;
  signalAccumulator = 0;
  accumulatedCycles = 0;

  if (adcSaturated) {
    stopAcquisition(F("# ERROR: photodiode TIA ADC saturated"));
    return;
  }

  if (acquisitionMode == DARK_CALIBRATION) {
    darkOffsetCounts = measuredSignal;
    darkCalibrated = true;
    referenceCalibrated = false;
    stopAcquisition(F("# DARK_CALIBRATION_COMPLETE"));
    Serial.print(F("# DARK_DELTA_COUNTS="));
    Serial.println(darkOffsetCounts, 3);
    return;
  }

  const float netSignal = measuredSignal - darkOffsetCounts;
  if (acquisitionMode == REFERENCE_CALIBRATION) {
    if (!isfinite(netSignal) || netSignal < MIN_REFERENCE_SIGNAL_COUNTS) {
      stopAcquisition(F("# ERROR: reference signal too low; check alignment and TIA polarity"));
      return;
    }
    referenceSignalCounts = netSignal;
    referenceCalibrated = true;
    stopAcquisition(F("# REFERENCE_CALIBRATION_COMPLETE"));
    Serial.print(F("# REFERENCE_SIGNAL_COUNTS="));
    Serial.println(referenceSignalCounts, 3);
    return;
  }

  if (acquisitionMode == MEASUREMENT) {
    const uint32_t elapsedMs = millis() - measurementStartMs;
    Serial.print(elapsedMs);
    Serial.print(',');
    Serial.print(netSignal, 3);
    Serial.print(',');

    if (isfinite(netSignal) && netSignal > 0.0f) {
      const float transmittance = netSignal / referenceSignalCounts;
      const float absorbance = -log10(transmittance);
      Serial.print(transmittance, 6);
      Serial.print(',');
      Serial.println(absorbance, 6);
    } else {
      Serial.println(F("nan,nan"));
    }
  }
}

void serviceCarrier() {
  if (acquisitionMode == IDLE) {
    return;
  }

  const uint32_t now = micros();
  const uint32_t phaseElapsed = now - phaseStartUs;
  if (phaseElapsed >= CARRIER_HALF_PERIOD_US) {
    phaseStartUs = now;
    carrierOnPhase = !carrierOnPhase;
    sampleTakenThisPhase = false;
    setLaserEnable(carrierOnPhase &&
                   acquisitionMode != DARK_CALIBRATION);
  }

  if (!sampleTakenThisPhase &&
      now - phaseStartUs >= SAMPLE_OFFSET_US) {
    sampleTakenThisPhase = true;
    const uint16_t sample = analogRead(PHOTODIODE_TIA_PIN);
    if (sample >= ADC_MAX_COUNTS - ADC_SATURATION_MARGIN) {
      adcSaturated = true;
    }
    if (carrierOnPhase) {
      onSample = sample;
      haveOnSample = true;
    } else if (haveOnSample) {
      offSample = sample;
      haveOnSample = false;
      signalAccumulator += static_cast<int32_t>(onSample) - offSample;
      ++accumulatedCycles;
      if (accumulatedCycles >= CYCLES_PER_READING) {
        finishReading();
      }
    }
  }
}

void processCommand(char *command) {
  if (strcmp(command, "DARK") == 0) {
    if (acquisitionMode != IDLE) {
      Serial.println(F("# ERROR: send STOP before recalibrating"));
      return;
    }
    startDarkCalibration();
  } else if (strcmp(command, "REF") == 0) {
    if (acquisitionMode != IDLE) {
      Serial.println(F("# ERROR: send STOP before recalibrating"));
      return;
    }
    startReferenceCalibration();
  } else if (strcmp(command, "RUN") == 0) {
    if (acquisitionMode != IDLE) {
      Serial.println(F("# ERROR: already acquiring"));
      return;
    }
    startMeasurement();
  } else if (strcmp(command, "STOP") == 0) {
    stopAcquisition(F("# ACQUISITION_STOPPED"));
  } else if (command[0] != '\0') {
    Serial.println(F("# ERROR: use DARK, REF, RUN, or STOP"));
  }
}

void serviceSerial() {
  while (Serial.available() > 0) {
    const char incoming = static_cast<char>(Serial.read());
    if (incoming == '\r' || incoming == '\n') {
      if (commandOverflow) {
        Serial.println(F("# ERROR: command too long"));
      } else {
        commandBuffer[commandLength] = '\0';
        processCommand(commandBuffer);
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
  digitalWrite(LASER_ENABLE_PIN, LOW);
  pinMode(LASER_ENABLE_PIN, OUTPUT);
  pinMode(PHOTODIODE_TIA_PIN, INPUT);

  Serial.begin(115200);
  Serial.println(F("# 650 nm carrier-modulated optical attenuation meter"));
  Serial.println(F("# t_ms,net_signal_adc,transmittance,apparent_absorbance"));
  Serial.println(F("# DARK with laser path blocked; REF with blank cuvette; RUN with sample"));
}

void loop() {
  serviceSerial();
  serviceCarrier();
}
