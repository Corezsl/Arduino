# Vibration Anomaly Detection (Edge AI)

ESP32-S3 sketch for on-device mechanical anomaly detection using MPU6050
triaxial accelerometer, real-time FFT feature extraction, and an INT8
quantized autoencoder. Flags abnormal vibration patterns without cloud
connectivity.

## Wiring

| Signal | ESP32-S3 GPIO |
| --- | ---: |
| MPU6050 SDA | 8 |
| MPU6050 SCL | 9 |
| MPU6050 INT | (optional, not used) |

**Power:** 3.3V to MPU6050 VCC, GND to common ground. Use 10 kΩ pull-ups on
SDA/SCL if not onboard the sensor module. I²C clock defaults to 400 kHz.

## Behavior

- **Warmup:** upon `START`, the sketch begins collecting accelerometer data at
  200 Hz in fixed-size windows of 1280 samples (6.4 s).
- **FFT features:** each window is analyzed for spectral RMS energy, peak
  frequency (via spectral analysis), and kurtosis (non-Gaussianness, sensitive
  to impacts). Kurtosis > 3 indicates transient events.
- **Autoencoder:** an INT8 quantized autoencoder encodes the 9-dimensional
  feature vector (3 channels × 3 features each) through a 4-node bottleneck and
  reconstructs it. Reconstruction error signals novelty (anomaly).
- **Thresholds:** anomaly score (normalized reconstruction error) is compared
  against `anomaly_threshold` (default 0.65, range 0–1). If any channel exceeds
  it, the anomaly flag is set.
- **Baseline:** `BASELINE` captures current stats as the normal reference. In
  production, use this during known-good operation and tune thresholds to your
  machine.

## Production Integration

This sketch uses a placeholder INT8 autoencoder. To deploy a trained model:

1. Train an autoencoder on clean and faulty vibration signatures using TensorFlow.
2. Quantize to INT8 using TensorFlow Lite's post-training quantization.
3. Convert the `.tflite` model to a C array (e.g., via `xxd -i`).
4. Replace the demo weights in `AutoencoderQuant::AutoencoderQuant()` with the
   trained weights from PROGMEM.
5. Tune `anomaly_threshold` on validation data.

Alternatively, integrate TensorFlow Lite for Microcontrollers directly by adding
the library and calling `tflite::MicroInterpreter`.

## Serial Output and Commands

**Baud:** 115200  
**Commands** (newline-terminated):
- `START` — begin sampling
- `STOP` — stop sampling
- `BASELINE` — capture current stats as reference (requires START)
- `STATUS` — print mode and threshold
- `ANOMALY_THRESHOLD <0-100>` — set threshold (0 = never flag, 100 = always flag)

**CSV Columns:** `sample_count`, then for each of 3 channels: `spectral_rms`
(normalized acceleration RMS in g), `peak_hz` (frequency with highest spectral
power), `kurtosis` (normalized, 0–1), `anomaly_score` (INT8 reconstruction
error); finally `anomaly_flag` (1 = anomaly detected, 0 = normal).

## Safety and Limitations

- MQ sensors respond to vibration patterns, not individual fault types. Combine
  with domain expertise and hardware diagnostics.
- INT8 quantization reduces model size but may lose precision. Validate on your
  target equipment.
- I²C clock must not exceed 400 kHz (chip rated to 400 kHz standard mode).
- Ensure adequate cooling and power supply stability to avoid spurious detections.
