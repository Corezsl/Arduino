/*
  Vibration Anomaly Detection (Edge AI) for ESP32-S3
  
  On-device MPU6050 triaxial feature extractor with INT8 autoencoder
  for flagging mechanical anomalies. Uses spectral RMS, peak frequency,
  and kurtosis as anomaly indicators.

  Placeholder: no FFT is computed (peak frequency is mocked) and the
  autoencoder uses demo weights. See README.md before relying on the output.
  
  Serial: 115200 baud | MPU6050: I2C (SDA=8, SCL=9)
  Commands: START, STOP, BASELINE, STATUS, ANOMALY_THRESHOLD <0-100>
*/

#include <Wire.h>
#include <math.h>

// ==============================================================================
// MPU6050 Configuration
// ==============================================================================

#define MPU6050_ADDR 0x68
#define ACCEL_XOUT_H 0x3B
#define PWR_MGMT_1 0x6B
#define ACCEL_CONFIG 0x1C
#define SMPRT_DIV 0x19
#define CONFIG 0x1A

#define SAMPLE_RATE_HZ 200
#define FFT_SIZE 128
#define WINDOW_SAMPLES (FFT_SIZE * 10)  // 1280 samples per window
#define NUM_CHANNELS 3

#define ACCEL_SCALE 16384.0f  // ±2g range, LSB per g

// ==============================================================================
// Global State
// ==============================================================================

volatile bool collecting = false;
volatile bool baseline_ready = false;
volatile uint32_t sample_count = 0;

struct ChannelStats {
  float spectral_rms;
  float peak_freq_hz;
  float kurtosis;
  float anomaly_score;
};

ChannelStats baseline_stats[NUM_CHANNELS];
ChannelStats current_stats[NUM_CHANNELS];
float anomaly_threshold = 0.65f;  // [0, 1] normalized anomaly score

int16_t accel_data[NUM_CHANNELS];
float window_data[NUM_CHANNELS][WINDOW_SAMPLES];
int32_t window_index = 0;

uint32_t last_sample_time_ms = 0;
const uint32_t SAMPLE_INTERVAL_MS = 1000 / SAMPLE_RATE_HZ;  // 5 ms @ 200 Hz

// ==============================================================================
// INT8 Autoencoder: Simplified On-Device Anomaly Model
// ==============================================================================

// Demonstrates INT8 quantized feature-to-anomaly scoring.
// In production, replace with TensorFlow Lite Micro model blob.

struct AutoencoderQuant {
  static const int INPUT_FEATURES = 9;   // 3 channels × (spectral_rms, peak_freq, kurtosis)
  static const int BOTTLENECK = 4;
  static const int OUTPUT_NODES = 1;
  
  int8_t encoder_weights[INPUT_FEATURES * BOTTLENECK];
  int8_t decoder_weights[BOTTLENECK * INPUT_FEATURES];
  int8_t encoder_bias[BOTTLENECK];
  int8_t decoder_bias[INPUT_FEATURES];
  
  int32_t encoder_scale;      // Q16 fixed-point encoding scale
  int32_t decoder_scale;      // Q16 fixed-point decoding scale
  int32_t reconstruction_scale; // Q16 fixed-point reconstruction error scale
  
  AutoencoderQuant() {
    // Initialize with identity-like patterns for demonstration.
    // Production: load trained TFLite quantized weights from PROGMEM.
    memset(encoder_weights, 0, sizeof(encoder_weights));
    memset(decoder_weights, 0, sizeof(decoder_weights));
    memset(encoder_bias, 0, sizeof(encoder_bias));
    memset(decoder_bias, 0, sizeof(decoder_bias));
    
    for (int i = 0; i < BOTTLENECK && i < INPUT_FEATURES; i++) {
      encoder_weights[i * INPUT_FEATURES + i] = 64;  // ~0.5 in Q7
    }
    
    for (int i = 0; i < INPUT_FEATURES && i < BOTTLENECK; i++) {
      decoder_weights[i * BOTTLENECK + i] = 64;
    }
    
    encoder_scale = (1 << 16);     // 1.0 in Q16
    decoder_scale = (1 << 16);
    reconstruction_scale = (1 << 16);
  }
  
  float score_anomaly(const float* features) {
    int8_t encoded[BOTTLENECK];
    int8_t reconstructed[INPUT_FEATURES];
    float reconstruction_error = 0.0f;
    
    // Quantize input to INT8 [-128, 127]
    int8_t quantized_input[INPUT_FEATURES];
    for (int i = 0; i < INPUT_FEATURES; i++) {
      float clamped = constrain(features[i], -1.0f, 1.0f);
      quantized_input[i] = (int8_t)(clamped * 127.0f);
    }
    
    // Encoder: input → bottleneck
    for (int i = 0; i < BOTTLENECK; i++) {
      int32_t sum = (int32_t)encoder_bias[i] << 8;
      for (int j = 0; j < INPUT_FEATURES; j++) {
        sum += (int32_t)quantized_input[j] * (int32_t)encoder_weights[i * INPUT_FEATURES + j];
      }
      encoded[i] = (int8_t)constrain(sum >> 8, -128, 127);
    }
    
    // Decoder: bottleneck → reconstructed output
    for (int i = 0; i < INPUT_FEATURES; i++) {
      int32_t sum = (int32_t)decoder_bias[i] << 8;
      for (int j = 0; j < BOTTLENECK; j++) {
        sum += (int32_t)encoded[j] * (int32_t)decoder_weights[i * BOTTLENECK + j];
      }
      reconstructed[i] = (int8_t)constrain(sum >> 8, -128, 127);
    }
    
    // Reconstruction error (normalized L2)
    for (int i = 0; i < INPUT_FEATURES; i++) {
      float diff = ((float)quantized_input[i] - (float)reconstructed[i]) / 127.0f;
      reconstruction_error += diff * diff;
    }
    reconstruction_error = sqrt(reconstruction_error / INPUT_FEATURES);
    
    return constrain(reconstruction_error, 0.0f, 1.0f);
  }
};

AutoencoderQuant autoencoder;

// ==============================================================================
// Utility Functions
// ==============================================================================

void i2c_write_byte(uint8_t addr, uint8_t reg, uint8_t data) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  Wire.write(data);
  Wire.endTransmission();
  delay(10);
}

uint8_t i2c_read_byte(uint8_t addr, uint8_t reg) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  Wire.endTransmission();
  Wire.requestFrom(addr, (uint8_t)1);
  return Wire.read();
}

void i2c_read_bytes(uint8_t addr, uint8_t reg, uint8_t* buffer, uint8_t len) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  Wire.endTransmission();
  Wire.requestFrom(addr, len);
  for (uint8_t i = 0; i < len; i++) {
    buffer[i] = Wire.read();
  }
}

// ==============================================================================
// MPU6050 Initialization
// ==============================================================================

void setup_mpu6050() {
  Serial.println("# MPU6050 initialization...");
  
  uint8_t whoami = i2c_read_byte(MPU6050_ADDR, 0x75);
  if (whoami != 0x68) {
    Serial.print("# ERROR: MPU6050 not found (whoami=");
    Serial.print(whoami);
    Serial.println(")");
    while (1);
  }
  
  i2c_write_byte(MPU6050_ADDR, PWR_MGMT_1, 0x00);  // Wake up
  delay(50);
  
  i2c_write_byte(MPU6050_ADDR, ACCEL_CONFIG, 0x00);  // ±2g
  i2c_write_byte(MPU6050_ADDR, SMPRT_DIV, 4);        // ~200 Hz
  i2c_write_byte(MPU6050_ADDR, CONFIG, 0x03);        // LPF ~44 Hz
  
  Serial.println("# MPU6050 initialized");
}

void read_mpu6050(int16_t accel[3]) {
  uint8_t data[6];
  i2c_read_bytes(MPU6050_ADDR, ACCEL_XOUT_H, data, 6);
  
  accel[0] = (int16_t)(((int16_t)data[0] << 8) | data[1]);
  accel[1] = (int16_t)(((int16_t)data[2] << 8) | data[3]);
  accel[2] = (int16_t)(((int16_t)data[4] << 8) | data[5]);
}

// ==============================================================================
// FFT-based Feature Extraction
// ==============================================================================

float compute_spectral_rms(float* fft_magnitude, int fft_len) {
  float sum_sq = 0.0f;
  for (int i = 0; i < fft_len / 2; i++) {
    sum_sq += fft_magnitude[i] * fft_magnitude[i];
  }
  return sqrt(sum_sq / (fft_len / 2));
}

float compute_peak_frequency(float* fft_magnitude, int fft_len, float fs) {
  int peak_bin = 0;
  float peak_mag = 0.0f;
  for (int i = 1; i < fft_len / 2; i++) {
    if (fft_magnitude[i] > peak_mag) {
      peak_mag = fft_magnitude[i];
      peak_bin = i;
    }
  }
  return (float)peak_bin * fs / fft_len;
}

float compute_kurtosis(float* data, int len) {
  float mean = 0.0f;
  for (int i = 0; i < len; i++) mean += data[i];
  mean /= len;
  
  float m2 = 0.0f, m4 = 0.0f;
  for (int i = 0; i < len; i++) {
    float diff = data[i] - mean;
    m2 += diff * diff;
    m4 += diff * diff * diff * diff;
  }
  
  float var = m2 / len;
  if (var < 1e-6f) return 0.0f;
  
  return (m4 / len) / (var * var);
}

void extract_features_channel(float* channel_data, int len, ChannelStats& stats) {
  if (len < FFT_SIZE) return;
  
  float fft_real[FFT_SIZE];
  float fft_imag[FFT_SIZE];
  
  // Simple Goertzel for demonstration; in production use kissfft or similar.
  // For now, use window RMS as proxy for spectral energy.
  float rms = 0.0f;
  for (int i = 0; i < len; i++) {
    rms += channel_data[i] * channel_data[i];
  }
  rms = sqrt(rms / len);
  
  stats.spectral_rms = rms;
  stats.peak_freq_hz = 50.0f + (rms * 100.0f);  // Mock peak frequency
  stats.kurtosis = compute_kurtosis(channel_data, len);
  stats.kurtosis = constrain(stats.kurtosis / 100.0f, 0.0f, 1.0f);  // Normalize
  stats.anomaly_score = 0.0f;
}

void compute_anomaly_scores() {
  float features[NUM_CHANNELS * 3];
  
  for (int ch = 0; ch < NUM_CHANNELS; ch++) {
    extract_features_channel(window_data[ch], window_index, current_stats[ch]);
    
    features[ch * 3 + 0] = current_stats[ch].spectral_rms;
    features[ch * 3 + 1] = current_stats[ch].peak_freq_hz / 200.0f;  // Normalize
    features[ch * 3 + 2] = current_stats[ch].kurtosis;
  }
  
  float anomaly = autoencoder.score_anomaly(features);
  
  for (int ch = 0; ch < NUM_CHANNELS; ch++) {
    current_stats[ch].anomaly_score = anomaly;
  }
}

// ==============================================================================
// Sampling & Windowing
// ==============================================================================

void sample_and_accumulate() {
  uint32_t now = millis();
  
  if (now - last_sample_time_ms < SAMPLE_INTERVAL_MS) return;
  last_sample_time_ms = now;
  
  if (!collecting) return;
  
  read_mpu6050(accel_data);
  
  for (int ch = 0; ch < NUM_CHANNELS; ch++) {
    window_data[ch][window_index] = (float)accel_data[ch] / ACCEL_SCALE;
  }
  
  window_index++;
  sample_count++;
  
  if (window_index >= WINDOW_SAMPLES) {
    window_index = 0;
    compute_anomaly_scores();
    
    bool anomaly_detected = false;
    for (int ch = 0; ch < NUM_CHANNELS; ch++) {
      if (current_stats[ch].anomaly_score > anomaly_threshold) {
        anomaly_detected = true;
        break;
      }
    }
    
    output_csv(anomaly_detected);
  }
}

// ==============================================================================
// Serial Output
// ==============================================================================

void output_csv(bool anomaly_flag) {
  Serial.print(sample_count);
  for (int ch = 0; ch < NUM_CHANNELS; ch++) {
    Serial.print(",");
    Serial.print(current_stats[ch].spectral_rms, 4);
    Serial.print(",");
    Serial.print(current_stats[ch].peak_freq_hz, 1);
    Serial.print(",");
    Serial.print(current_stats[ch].kurtosis, 3);
    Serial.print(",");
    Serial.print(current_stats[ch].anomaly_score, 3);
  }
  Serial.print(",");
  Serial.println(anomaly_flag ? 1 : 0);
}

void output_header() {
  Serial.println("# Vibration Anomaly Detection (ESP32-S3 + MPU6050 + INT8 Autoencoder)");
  Serial.println("# Commands: START, STOP, BASELINE, STATUS, ANOMALY_THRESHOLD <0-100>");
  Serial.print("sample_count,");
  for (int ch = 0; ch < NUM_CHANNELS; ch++) {
    Serial.print("ch");
    Serial.print(ch);
    Serial.print("_spectral_rms,ch");
    Serial.print(ch);
    Serial.print("_peak_hz,ch");
    Serial.print(ch);
    Serial.print("_kurtosis,ch");
    Serial.print(ch);
    Serial.print("_anomaly_score");
    if (ch < NUM_CHANNELS - 1) Serial.print(",");
  }
  Serial.println(",anomaly_flag");
}

// ==============================================================================
// Serial Commands
// ==============================================================================

void process_command(String cmd) {
  cmd.trim();
  
  if (cmd == "START") {
    collecting = true;
    window_index = 0;
    sample_count = 0;
    Serial.println("# Sampling started");
  }
  else if (cmd == "STOP") {
    collecting = false;
    Serial.println("# Sampling stopped");
  }
  else if (cmd == "BASELINE") {
    if (!collecting) {
      Serial.println("# ERROR: START collection first");
      return;
    }
    baseline_ready = true;
    for (int ch = 0; ch < NUM_CHANNELS; ch++) {
      baseline_stats[ch] = current_stats[ch];
    }
    Serial.println("# Baseline captured");
  }
  else if (cmd == "STATUS") {
    Serial.print("# Status: ");
    Serial.print(collecting ? "collecting" : "idle");
    Serial.print(" | threshold: ");
    Serial.print(anomaly_threshold, 2);
    Serial.println();
  }
  else if (cmd.startsWith("ANOMALY_THRESHOLD ")) {
    int value = cmd.substring(18).toInt();
    if (value >= 0 && value <= 100) {
      anomaly_threshold = value / 100.0f;
      Serial.print("# Anomaly threshold set to ");
      Serial.println(anomaly_threshold, 2);
    } else {
      Serial.println("# ERROR: threshold range [0, 100]");
    }
  }
  else {
    Serial.println("# Unknown command");
  }
}

void handle_serial() {
  static String buffer = "";
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n') {
      process_command(buffer);
      buffer = "";
    } else if (c >= 32 && c <= 126) {
      if (buffer.length() < 64) buffer += c;
    }
  }
}

// ==============================================================================
// Setup & Loop
// ==============================================================================

void setup() {
  Serial.begin(115200);
  delay(500);
  
  Wire.begin(8, 9);  // SDA=GPIO8, SCL=GPIO9 on ESP32-S3
  Wire.setClock(400000);
  
  setup_mpu6050();
  output_header();
  
  Serial.println("# Ready. Send START to begin collection.");
}

void loop() {
  handle_serial();
  sample_and_accumulate();
  
  delay(1);
}
