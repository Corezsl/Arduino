#include <ESP_I2S.h>
#include <Preferences.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>

constexpr int8_t PIN_I2S_BCLK = 4;
constexpr int8_t PIN_I2S_WS = 5;
constexpr int8_t PIN_I2S_SD = 6;

constexpr uint32_t SAMPLE_RATE_HZ = 32000;
constexpr int BLOCK_LEN = 256;
constexpr int CAPTURE_BLOCKS = 16;
constexpr int CAPTURE_LEN = BLOCK_LEN * CAPTURE_BLOCKS;
constexpr int FFT_LEN = 1024;
constexpr int ENV_HOP = 32;
constexpr int ENV_LEN = CAPTURE_LEN / ENV_HOP;

constexpr int CALIBRATION_BLOCKS = 64;
constexpr float TRIGGER_FACTOR = 8.0f;
constexpr float MIN_TRIGGER_RMS = 20.0f;
constexpr float NOISE_ALPHA = 0.005f;
constexpr uint32_t REFRACTORY_MS = 200;

constexpr float BAND_MIN_HZ = 200.0f;
constexpr float BAND_MAX_HZ = 15000.0f;
constexpr float LOW_BAND_MIN_HZ = 300.0f;
constexpr float SPLIT_HZ = 4000.0f;
constexpr float DECAY_CAP_MS = 128.0f;

constexpr int NUM_CLASSES = 3;
constexpr int NUM_FEATURES = 4;
constexpr uint32_t MIN_SAMPLES_PER_CLASS = 3;
constexpr float VAR_FLOOR = 0.002f;
constexpr float CONF_THRESHOLD = 0.6f;
constexpr int TRAIN_DEFAULT = 10;
constexpr int TRAIN_MAX = 50;
constexpr uint32_t MODEL_MAGIC = 0x54415031;

constexpr float RULE_METAL_DECAY_MS = 60.0f;
constexpr float RULE_METAL_CENTROID_HZ = 3000.0f;
constexpr float RULE_WOOD_DECAY_MS = 25.0f;
constexpr float RULE_WOOD_CENTROID_HZ = 2000.0f;

enum ClassId { CLS_PLASTIC, CLS_METAL, CLS_WOOD };
const char* const CLASS_NAMES[NUM_CLASSES] = {"PLASTIC", "METAL", "WOOD"};

struct Model {
  uint32_t magic;
  uint32_t count[NUM_CLASSES];
  float mean[NUM_CLASSES][NUM_FEATURES];
  float m2[NUM_CLASSES][NUM_FEATURES];
};

struct TapFeatures {
  float centroidHz;
  float peakHz;
  float decayMs;
  float logHL;
  float x[NUM_FEATURES];
};

I2SClass i2s;
Preferences prefs;
Model model;
int trainLabel = CLS_PLASTIC;
int trainRemaining = 0;

int16_t capture[CAPTURE_LEN];
int16_t blockBuf[BLOCK_LEN];
int16_t prevBlock[BLOCK_LEN];
int32_t rawBuf[BLOCK_LEN];
float fftRe[FFT_LEN];
float fftIm[FFT_LEN];
float fftWin[FFT_LEN];
float twRe[FFT_LEN / 2];
float twIm[FFT_LEN / 2];

bool calibrated = false;
int calBlocks = 0;
float calSum = 0.0f;
float noiseRms = 0.0f;
bool armed = true;
uint32_t lastTapMs = 0;

char cmdBuf[48];
uint8_t cmdLen = 0;
bool cmdOverflow = false;

float clamp01(float v) {
  return v < 0.0f ? 0.0f : (v > 1.0f ? 1.0f : v);
}

void resetModel() {
  memset(&model, 0, sizeof(model));
  model.magic = MODEL_MAGIC;
}

void loadModel() {
  Model stored;
  const size_t n = prefs.getBytes("model", &stored, sizeof(stored));
  if (n == sizeof(stored) && stored.magic == MODEL_MAGIC) {
    model = stored;
  } else {
    resetModel();
  }
}

void saveModel() {
  prefs.putBytes("model", &model, sizeof(model));
}

void initFft() {
  for (int n = 0; n < FFT_LEN; n++) {
    fftWin[n] = 0.5f * (1.0f - cosf(2.0f * PI * n / (FFT_LEN - 1)));
  }
  for (int k = 0; k < FFT_LEN / 2; k++) {
    twRe[k] = cosf(2.0f * PI * k / FFT_LEN);
    twIm[k] = -sinf(2.0f * PI * k / FFT_LEN);
  }
}

void fft() {
  for (int i = 1, j = 0; i < FFT_LEN; i++) {
    int bit = FFT_LEN >> 1;
    for (; j & bit; bit >>= 1) j ^= bit;
    j ^= bit;
    if (i < j) {
      float t = fftRe[i];
      fftRe[i] = fftRe[j];
      fftRe[j] = t;
      t = fftIm[i];
      fftIm[i] = fftIm[j];
      fftIm[j] = t;
    }
  }
  for (int len = 2; len <= FFT_LEN; len <<= 1) {
    const int half = len >> 1;
    const int step = FFT_LEN / len;
    for (int i = 0; i < FFT_LEN; i += len) {
      for (int k = 0; k < half; k++) {
        const float wr = twRe[k * step];
        const float wi = twIm[k * step];
        const int a = i + k;
        const int b = a + half;
        const float xr = fftRe[b] * wr - fftIm[b] * wi;
        const float xi = fftRe[b] * wi + fftIm[b] * wr;
        fftRe[b] = fftRe[a] - xr;
        fftIm[b] = fftIm[a] - xi;
        fftRe[a] += xr;
        fftIm[a] += xi;
      }
    }
  }
}

TapFeatures extractFeatures(const int16_t* cap) {
  TapFeatures f = {};
  float env[ENV_LEN];
  int peakSample = 0;
  int peakAbs = 0;
  for (int e = 0; e < ENV_LEN; e++) {
    float acc = 0.0f;
    for (int j = 0; j < ENV_HOP; j++) {
      const int idx = e * ENV_HOP + j;
      const float v = cap[idx];
      acc += v * v;
      const int a = abs((int)cap[idx]);
      if (a > peakAbs) {
        peakAbs = a;
        peakSample = idx;
      }
    }
    env[e] = sqrtf(acc / ENV_HOP);
  }

  int pk = 0;
  for (int e = 1; e < ENV_LEN; e++) {
    if (env[e] > env[pk]) pk = e;
  }
  const float endThr = fmaxf(0.1f * env[pk], 1.5f * noiseRms);
  int endIdx = ENV_LEN;
  for (int e = pk + 1; e < ENV_LEN; e++) {
    if (env[e] < endThr) {
      endIdx = e;
      break;
    }
  }
  f.decayMs = fminf((endIdx - pk) * 1000.0f * ENV_HOP / SAMPLE_RATE_HZ, DECAY_CAP_MS);

  int start = peakSample - 32;
  if (start < 0) start = 0;
  if (start > CAPTURE_LEN - FFT_LEN) start = CAPTURE_LEN - FFT_LEN;
  for (int n = 0; n < FFT_LEN; n++) {
    fftRe[n] = cap[start + n] * fftWin[n];
    fftIm[n] = 0.0f;
  }
  fft();

  const float binHz = (float)SAMPLE_RATE_HZ / FFT_LEN;
  float num = 0.0f;
  float den = 0.0f;
  float bestP = -1.0f;
  float peakHz = BAND_MIN_HZ;
  float pLow = 0.0f;
  float pHigh = 0.0f;
  for (int k = 1; k < FFT_LEN / 2; k++) {
    const float fHz = k * binHz;
    const float p = fftRe[k] * fftRe[k] + fftIm[k] * fftIm[k];
    if (fHz >= BAND_MIN_HZ && fHz <= BAND_MAX_HZ) {
      num += fHz * p;
      den += p;
      if (p > bestP) {
        bestP = p;
        peakHz = fHz;
      }
    }
    if (fHz >= LOW_BAND_MIN_HZ && fHz < SPLIT_HZ) {
      pLow += p;
    } else if (fHz >= SPLIT_HZ && fHz <= BAND_MAX_HZ) {
      pHigh += p;
    }
  }

  f.centroidHz = den > 0.0f ? num / den : BAND_MIN_HZ;
  f.peakHz = peakHz;
  f.logHL = log10f((pHigh + 1.0f) / (pLow + 1.0f));

  const float range = BAND_MAX_HZ - BAND_MIN_HZ;
  f.x[0] = clamp01((f.centroidHz - BAND_MIN_HZ) / range);
  f.x[1] = clamp01((f.peakHz - BAND_MIN_HZ) / range);
  f.x[2] = clamp01(f.decayMs / DECAY_CAP_MS);
  f.x[3] = clamp01((f.logHL + 2.0f) / 4.0f);
  return f;
}

bool usable(int c) {
  return model.count[c] >= MIN_SAMPLES_PER_CLASS;
}

bool nbReady() {
  int n = 0;
  for (int c = 0; c < NUM_CLASSES; c++) {
    if (usable(c)) n++;
  }
  return n >= 2;
}

void modelAdd(int c, const float* x) {
  model.count[c]++;
  const float n = (float)model.count[c];
  for (int i = 0; i < NUM_FEATURES; i++) {
    const float d = x[i] - model.mean[c][i];
    model.mean[c][i] += d / n;
    model.m2[c][i] += d * (x[i] - model.mean[c][i]);
  }
}

bool nbPredict(const float* x, float* prob) {
  if (!nbReady()) return false;
  uint32_t total = 0;
  for (int c = 0; c < NUM_CLASSES; c++) {
    if (usable(c)) total += model.count[c];
  }
  float logp[NUM_CLASSES];
  float top = -1e30f;
  for (int c = 0; c < NUM_CLASSES; c++) {
    prob[c] = 0.0f;
    if (!usable(c)) continue;
    float lp = logf((float)model.count[c] / total);
    for (int i = 0; i < NUM_FEATURES; i++) {
      float var = model.m2[c][i] / (model.count[c] - 1);
      if (var < VAR_FLOOR) var = VAR_FLOOR;
      const float d = x[i] - model.mean[c][i];
      lp -= 0.5f * (logf(2.0f * PI * var) + d * d / var);
    }
    logp[c] = lp;
    if (lp > top) top = lp;
  }
  float sum = 0.0f;
  for (int c = 0; c < NUM_CLASSES; c++) {
    if (!usable(c)) continue;
    prob[c] = expf(logp[c] - top);
    sum += prob[c];
  }
  for (int c = 0; c < NUM_CLASSES; c++) {
    prob[c] /= sum;
  }
  return true;
}

int ruleClassify(const TapFeatures& f) {
  if (f.decayMs >= RULE_METAL_DECAY_MS && f.centroidHz >= RULE_METAL_CENTROID_HZ) return CLS_METAL;
  if (f.decayMs <= RULE_WOOD_DECAY_MS && f.centroidHz < RULE_WOOD_CENTROID_HZ) return CLS_WOOD;
  return CLS_PLASTIC;
}

void printRow(uint32_t tMs, const char* mode, const char* label, const float* prob, const TapFeatures& f) {
  Serial.printf("%lu,%s,%s,", (unsigned long)tMs, mode, label);
  if (prob) {
    float top = prob[0];
    for (int c = 1; c < NUM_CLASSES; c++) top = fmaxf(top, prob[c]);
    Serial.printf("%.3f,", top);
  } else {
    Serial.print("na,");
  }
  Serial.printf("%.0f,%.0f,%.1f,%.3f,", f.centroidHz, f.peakHz, f.decayMs, f.logHL);
  for (int c = 0; c < NUM_CLASSES; c++) {
    if (prob) {
      Serial.printf("%.3f", prob[c]);
    } else {
      Serial.print("na");
    }
    Serial.print(c + 1 < NUM_CLASSES ? "," : "\n");
  }
}

void processTap(uint32_t tMs) {
  const TapFeatures f = extractFeatures(capture);
  if (trainRemaining > 0) {
    modelAdd(trainLabel, f.x);
    trainRemaining--;
    printRow(tMs, "TRAIN", CLASS_NAMES[trainLabel], nullptr, f);
    if (trainRemaining == 0) {
      saveModel();
      Serial.printf("# saved; %s now has %lu taps\n", CLASS_NAMES[trainLabel], (unsigned long)model.count[trainLabel]);
    }
    return;
  }
  float prob[NUM_CLASSES];
  if (nbPredict(f.x, prob)) {
    int best = 0;
    for (int c = 1; c < NUM_CLASSES; c++) {
      if (prob[c] > prob[best]) best = c;
    }
    const char* label = prob[best] >= CONF_THRESHOLD ? CLASS_NAMES[best] : "UNCERTAIN";
    printRow(tMs, "NB", label, prob, f);
  } else {
    printRow(tMs, "RULE", CLASS_NAMES[ruleClassify(f)], nullptr, f);
  }
}

bool readBlock(int16_t* dst) {
  const size_t want = BLOCK_LEN * sizeof(int32_t);
  if (i2s.readBytes((char*)rawBuf, want) != want) return false;
  for (int i = 0; i < BLOCK_LEN; i++) {
    dst[i] = (int16_t)(rawBuf[i] >> 16);
  }
  return true;
}

float blockRms(const int16_t* b) {
  float acc = 0.0f;
  for (int i = 0; i < BLOCK_LEN; i++) {
    const float v = b[i];
    acc += v * v;
  }
  return sqrtf(acc / BLOCK_LEN);
}

float triggerLevel() {
  return fmaxf(noiseRms * TRIGGER_FACTOR, MIN_TRIGGER_RMS);
}

float rearmLevel() {
  return fmaxf(noiseRms * 2.0f, 2.0f);
}

bool isTap(float rms) {
  if (!calibrated) {
    calSum += rms;
    if (++calBlocks >= CALIBRATION_BLOCKS) {
      noiseRms = calSum / calBlocks;
      calibrated = true;
      Serial.printf("# noise floor %.1f LSB rms, trigger %.1f LSB rms\n", noiseRms, triggerLevel());
    }
    return false;
  }
  if (!armed) {
    if (rms < rearmLevel()) armed = true;
    return false;
  }
  const uint32_t now = millis();
  if (rms > triggerLevel() && now - lastTapMs >= REFRACTORY_MS) {
    armed = false;
    lastTapMs = now;
    return true;
  }
  if (rms < triggerLevel()) {
    noiseRms += NOISE_ALPHA * (rms - noiseRms);
  }
  return false;
}

void captureTap() {
  const uint32_t tMs = millis();
  memcpy(capture, prevBlock, sizeof(prevBlock));
  memcpy(capture + BLOCK_LEN, blockBuf, sizeof(blockBuf));
  for (int b = 2; b < CAPTURE_BLOCKS; b++) {
    if (!readBlock(capture + b * BLOCK_LEN)) return;
  }
  memcpy(prevBlock, capture + (CAPTURE_BLOCKS - 1) * BLOCK_LEN, sizeof(prevBlock));
  processTap(tMs);
}

void printStatus() {
  Serial.printf("# classifier: %s\n", nbReady() ? "naive Bayes (learned on device)" : "rule fallback (needs 3+ taps in 2+ classes)");
  for (int c = 0; c < NUM_CLASSES; c++) {
    Serial.printf("# %s taps trained: %lu\n", CLASS_NAMES[c], (unsigned long)model.count[c]);
  }
  if (trainRemaining > 0) {
    Serial.printf("# training %s: %d taps remaining\n", CLASS_NAMES[trainLabel], trainRemaining);
  }
  if (calibrated) {
    Serial.printf("# noise floor %.1f LSB rms, trigger %.1f LSB rms\n", noiseRms, triggerLevel());
  } else {
    Serial.println("# calibrating noise floor");
  }
}

void cmdTrain(const char* arg1, const char* arg2) {
  if (!arg1) {
    Serial.println("# usage: TRAIN <PLASTIC|METAL|WOOD> [n]  |  TRAIN CANCEL");
    return;
  }
  if (strcasecmp(arg1, "CANCEL") == 0) {
    if (trainRemaining > 0) {
      saveModel();
      Serial.println("# training cancelled; collected taps saved");
    }
    trainRemaining = 0;
    return;
  }
  int label = -1;
  for (int c = 0; c < NUM_CLASSES; c++) {
    if (strcasecmp(arg1, CLASS_NAMES[c]) == 0) label = c;
  }
  if (label < 0) {
    Serial.println("# unknown label; use PLASTIC, METAL or WOOD");
    return;
  }
  const int n = constrain(arg2 ? atoi(arg2) : TRAIN_DEFAULT, 1, TRAIN_MAX);
  trainLabel = label;
  trainRemaining = n;
  Serial.printf("# training %s: tap the object %d times\n", CLASS_NAMES[label], n);
}

void runCommand(char* line) {
  char* cmd = strtok(line, " ");
  if (!cmd) return;
  char* arg1 = strtok(nullptr, " ");
  char* arg2 = strtok(nullptr, " ");
  if (strcasecmp(cmd, "TRAIN") == 0) {
    cmdTrain(arg1, arg2);
  } else if (strcasecmp(cmd, "STATUS") == 0) {
    printStatus();
  } else if (strcasecmp(cmd, "RESET") == 0) {
    trainRemaining = 0;
    resetModel();
    prefs.remove("model");
    Serial.println("# model cleared");
  } else {
    Serial.println("# commands: TRAIN <PLASTIC|METAL|WOOD> [n], TRAIN CANCEL, STATUS, RESET");
  }
}

void handleSerial() {
  while (Serial.available()) {
    const char c = Serial.read();
    if (c == '\r') continue;
    if (c != '\n') {
      if (cmdLen < sizeof(cmdBuf) - 1) {
        cmdBuf[cmdLen++] = c;
      } else {
        cmdOverflow = true;
      }
      continue;
    }
    cmdBuf[cmdLen] = '\0';
    if (cmdOverflow) {
      Serial.println("# command too long");
    } else if (cmdLen > 0) {
      runCommand(cmdBuf);
    }
    cmdLen = 0;
    cmdOverflow = false;
  }
}

void setup() {
  Serial.begin(115200);
  i2s.setPins(PIN_I2S_BCLK, PIN_I2S_WS, -1, PIN_I2S_SD, -1);
  if (!i2s.begin(I2S_MODE_STD, SAMPLE_RATE_HZ, I2S_DATA_BIT_WIDTH_32BIT, I2S_SLOT_MODE_MONO)) {
    Serial.println("# ERROR: I2S init failed");
    while (true) delay(1000);
  }
  prefs.begin("tapclf", false);
  loadModel();
  initFft();
  Serial.println("# Acoustic tap classifier. Stay quiet for about 0.5 s while the noise floor is measured.");
  Serial.println("t_ms,mode,label,confidence,centroid_hz,peak_hz,decay_ms,log_hl_ratio,p_plastic,p_metal,p_wood");
  printStatus();
}

void loop() {
  handleSerial();
  if (!readBlock(blockBuf)) return;
  if (isTap(blockRms(blockBuf))) {
    captureTap();
  } else {
    memcpy(prevBlock, blockBuf, sizeof(prevBlock));
  }
}
