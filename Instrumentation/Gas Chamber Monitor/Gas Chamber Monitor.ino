#include <Arduino.h>
#include <math.h>
#include <string.h>

const uint8_t MQ2_PIN = A0;
const uint8_t MQ135_PIN = A1;
const uint8_t FAN_RELAY_PIN = 7;
const bool RELAY_ACTIVE_LOW = true;

const float SENSOR_SUPPLY_V = 5.0f;
const float MQ2_LOAD_OHMS = 5000.0f;    // Match the load resistor on each module.
const float MQ135_LOAD_OHMS = 20000.0f;
const uint16_t ADC_MAX_COUNTS = 1023;
const uint16_t ADC_RAIL_MARGIN = 5;

const uint32_t SAMPLE_PERIOD_MS = 1000;
const uint32_t WARMUP_MS = 180000UL;  // Heaters need far longer for stable absolute readings.
const uint32_t BASELINE_CAPTURE_MS = 30000UL;
const float SIGNAL_ALPHA = 0.2f;
const float BASELINE_ALPHA = 0.001f;    // Slow clean-air tracking.
const float BASELINE_TRACK_MIN_RATIO = 0.92f;

// Rs/baseline falls as gas concentration rises.
const float FAN_ON_RATIO = 0.70f;
const float FAN_OFF_RATIO = 0.85f;
const uint32_t FAN_MIN_ON_MS = 30000UL;  // Turn-on is never delayed.

struct GasChannel {
  const char *name;
  uint8_t pin;
  float loadOhms;
  float filteredRs;
  float baselineRs;
  float ratio;
  bool valid;
  bool sensorFault;
  float baselineSum;
  uint16_t baselineSamples;
};

GasChannel channels[] = {
  {"MQ2", MQ2_PIN, MQ2_LOAD_OHMS, 0.0f, 0.0f, 1.0f, false, false, 0.0f, 0},
  {"MQ135", MQ135_PIN, MQ135_LOAD_OHMS, 0.0f, 0.0f, 1.0f, false, false, 0.0f, 0}
};
const uint8_t CHANNEL_COUNT = sizeof(channels) / sizeof(channels[0]);

enum FanMode : uint8_t { FAN_AUTO, FAN_FORCE_ON, FAN_FORCE_OFF };

FanMode fanMode = FAN_AUTO;
bool fanOn = true;
uint32_t fanChangedMs = 0;
uint32_t lastSampleMs = 0;
uint32_t baselineCaptureStartMs = 0;
bool baselineCapturing = false;
bool baselineReady = false;

char commandBuffer[16];
uint8_t commandLength = 0;
bool commandOverflow = false;

void writeFan(bool on) {
  fanOn = on;
  fanChangedMs = millis();
  digitalWrite(FAN_RELAY_PIN, (on != RELAY_ACTIVE_LOW) ? HIGH : LOW);
}

void beginBaselineCapture() {
  baselineReady = false;
  baselineCapturing = true;
  baselineCaptureStartMs = millis();
  for (uint8_t i = 0; i < CHANNEL_COUNT; ++i) {
    channels[i].baselineSum = 0.0f;
    channels[i].baselineSamples = 0;
    channels[i].valid = false;
    channels[i].ratio = 1.0f;
  }
  Serial.println(F("# BASELINE_CAPTURE_STARTED: chamber must contain clean air"));
}

// Returns false when the ADC is at a rail, indicating a disconnected or shorted sensor.
bool readResistance(const GasChannel &channel, float &resistance) {
  const uint16_t counts = analogRead(channel.pin);
  if (counts <= ADC_RAIL_MARGIN || counts >= ADC_MAX_COUNTS - ADC_RAIL_MARGIN) {
    return false;
  }
  const float volts = SENSOR_SUPPLY_V * counts / ADC_MAX_COUNTS;
  resistance = channel.loadOhms * (SENSOR_SUPPLY_V - volts) / volts;
  return isfinite(resistance) && resistance > 0.0f;
}

void updateChannel(GasChannel &channel) {
  float resistance = 0.0f;
  channel.sensorFault = !readResistance(channel, resistance);
  if (channel.sensorFault) {
    channel.valid = false;
    return;
  }

  if (channel.filteredRs <= 0.0f) {
    channel.filteredRs = resistance;
  } else {
    channel.filteredRs += SIGNAL_ALPHA * (resistance - channel.filteredRs);
  }

  if (baselineCapturing) {
    channel.baselineSum += channel.filteredRs;
    ++channel.baselineSamples;
    return;
  }
  if (!baselineReady) {
    return;
  }

  channel.ratio = channel.filteredRs / channel.baselineRs;
  channel.valid = true;
  // Only follow upward drift; falling resistance is treated as gas, not baseline.
  if (channel.ratio >= BASELINE_TRACK_MIN_RATIO) {
    channel.baselineRs += BASELINE_ALPHA * (channel.filteredRs - channel.baselineRs);
  }
}

void finishBaselineCaptureIfReady(uint32_t now) {
  if (!baselineCapturing || now - baselineCaptureStartMs < BASELINE_CAPTURE_MS) {
    return;
  }
  for (uint8_t i = 0; i < CHANNEL_COUNT; ++i) {
    if (channels[i].baselineSamples == 0) {
      Serial.print(F("# ERROR: no valid samples for "));
      Serial.println(channels[i].name);
      baselineCapturing = false;
      return;
    }
  }
  for (uint8_t i = 0; i < CHANNEL_COUNT; ++i) {
    channels[i].baselineRs = channels[i].baselineSum / channels[i].baselineSamples;
  }
  baselineCapturing = false;
  baselineReady = true;
  Serial.println(F("# BASELINE_CAPTURE_COMPLETE"));
}

void updateFan(uint32_t now) {
  bool anySensorFault = false;
  bool anyAboveOn = false;
  bool allBelowOff = true;
  for (uint8_t i = 0; i < CHANNEL_COUNT; ++i) {
    anySensorFault = anySensorFault || channels[i].sensorFault;
    if (channels[i].valid) {
      anyAboveOn = anyAboveOn || channels[i].ratio <= FAN_ON_RATIO;
      allBelowOff = allBelowOff && channels[i].ratio >= FAN_OFF_RATIO;
    }
  }

  bool desiredOn = fanOn;
  if (fanMode == FAN_FORCE_ON) {
    desiredOn = true;
  } else if (fanMode == FAN_FORCE_OFF) {
    desiredOn = false;
  } else if (anySensorFault || !baselineReady) {
    desiredOn = true;  // Fail safe when readings are unavailable.
  } else if (anyAboveOn) {
    desiredOn = true;
  } else if (allBelowOff) {
    desiredOn = false;
  }

  const uint32_t heldMs = now - fanChangedMs;
  const bool turnOnImmediately = desiredOn && !fanOn;
  if (desiredOn != fanOn &&
      (fanMode != FAN_AUTO || turnOnImmediately || heldMs >= FAN_MIN_ON_MS)) {
    writeFan(desiredOn);
  }
}

void printStatus(uint32_t now) {
  Serial.print(now);
  for (uint8_t i = 0; i < CHANNEL_COUNT; ++i) {
    Serial.print(',');
    Serial.print(channels[i].filteredRs, 1);
    Serial.print(',');
    Serial.print(channels[i].baselineRs, 1);
    Serial.print(',');
    Serial.print(channels[i].ratio, 3);
    Serial.print(',');
    Serial.print(channels[i].sensorFault ? 1 : 0);
  }
  Serial.print(',');
  Serial.println(fanOn ? 1 : 0);
}

void processCommand(const char *command) {
  if (strcmp(command, "BASELINE") == 0) {
    if (millis() < WARMUP_MS) {
      Serial.println(F("# ERROR: wait for sensor warm-up"));
    } else {
      beginBaselineCapture();
    }
  } else if (strcmp(command, "FAN AUTO") == 0) {
    fanMode = FAN_AUTO;
    Serial.println(F("# FAN_AUTO"));
  } else if (strcmp(command, "FAN ON") == 0) {
    fanMode = FAN_FORCE_ON;
    Serial.println(F("# FAN_FORCED_ON"));
  } else if (strcmp(command, "FAN OFF") == 0) {
    fanMode = FAN_FORCE_OFF;
    Serial.println(F("# FAN_FORCED_OFF"));
  } else if (command[0] != '\0') {
    Serial.println(F("# ERROR: use BASELINE, FAN AUTO, FAN ON, or FAN OFF"));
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
  digitalWrite(FAN_RELAY_PIN, RELAY_ACTIVE_LOW ? HIGH : LOW);
  pinMode(FAN_RELAY_PIN, OUTPUT);
  writeFan(true);

  Serial.begin(115200);
  Serial.println(F("# MQ-2 / MQ-135 gas chamber monitor"));
  Serial.println(F("# t_ms,mq2_rs,mq2_base,mq2_ratio,mq2_fault,mq135_rs,mq135_base,mq135_ratio,mq135_fault,fan"));
  Serial.println(F("# Fan stays on during warm-up; baseline is captured automatically in clean air"));
}

void loop() {
  serviceSerial();
  const uint32_t now = millis();
  if (now - lastSampleMs < SAMPLE_PERIOD_MS) {
    return;
  }
  lastSampleMs = now;

  if (!baselineReady && !baselineCapturing && now >= WARMUP_MS) {
    beginBaselineCapture();
  }
  for (uint8_t i = 0; i < CHANNEL_COUNT; ++i) {
    updateChannel(channels[i]);
  }
  finishBaselineCaptureIfReady(now);
  updateFan(now);
  printStatus(now);
}
