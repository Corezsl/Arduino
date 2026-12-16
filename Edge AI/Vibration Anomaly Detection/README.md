# Vibration Anomaly Detection (Edge AI)

ESP32-S3 sketch for on-device mechanical anomaly detection using an MPU6050
triaxial accelerometer and an INT8 quantized autoencoder. Flags abnormal
vibration patterns without cloud connectivity.

> **Status: placeholder.** The sketch does not compute an FFT. Its `peak_hz`
> is a mock value, and the autoencoder uses demo weights. Read the notes below
> before relying on it.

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
- **Features:** each window yields three values per channel. `spectral_rms` is
  the time-domain RMS of the window; no FFT is computed. `peak_hz` is a mock
  value (`50 + 100 × RMS`), not a measured frequency. `kurtosis` is the raw
  kurtosis divided by 100 and clamped to 0–1, so the Gaussian reference of 3
  does not appear in the output.
- **Autoencoder:** an INT8 quantized autoencoder encodes the 9-dimensional
  feature vector (3 channels × 3 features each) through a 4-node bottleneck and
  reconstructs it. Reconstruction error signals novelty (anomaly). The weights
  are demo values, so the score does not come from a trained model yet.
- **Thresholds:** anomaly score (normalized reconstruction error) is compared
  against `anomaly_threshold` (default 0.65, range 0–1). If any channel exceeds
  it, the anomaly flag is set.
- **Baseline:** `BASELINE` captures current stats as the normal reference. In
  production, use this during known-good operation and tune thresholds to your
  machine.

## Production Integration

This sketch uses a placeholder INT8 autoencoder and no real FFT. To deploy:

1. Train an autoencoder on clean and faulty vibration signatures using TensorFlow.
2. Quantize to INT8 using TensorFlow Lite's post-training quantization.
3. Convert the `.tflite` model to a C array (e.g., via `xxd -i`).
4. Replace the demo weights in `AutoencoderQuant::AutoencoderQuant()` with the
   trained weights from PROGMEM.
5. Tune `anomaly_threshold` on validation data.

Alternatively, integrate TensorFlow Lite for Microcontrollers directly by adding
the library and calling `tflite::MicroInterpreter`.

The FFT is also missing. Replace `extract_features_channel()` with a real FFT
over each window (for example with the ESP-DSP library or kissfft) before
trusting `peak_hz`.

## Serial Output and Commands

**Baud:** 115200  
**Commands** (newline-terminated):
- `START` — begin sampling
- `STOP` — stop sampling
- `BASELINE` — capture current stats as reference (requires START)
- `STATUS` — print mode and threshold
- `ANOMALY_THRESHOLD <0-100>` — set threshold (0 = never flag, 100 = always flag)

**CSV Columns:** `sample_count`, then for each of 3 channels: `spectral_rms`
(time-domain RMS), `peak_hz` (placeholder, see above), `kurtosis` (scaled to
0–1), `anomaly_score` (INT8 reconstruction error); finally `anomaly_flag` (1 =
anomaly detected, 0 = normal).

## Safety and Limitations

- Treat anomaly flags as untested. Until the autoencoder is trained on your
  machine and `peak_hz` is a real measurement, the output is not reliable.
  Combine with domain expertise and hardware diagnostics.
- INT8 quantization reduces model size but may lose precision. Validate on your
  target equipment.
- I²C clock must not exceed 400 kHz (chip rated to 400 kHz standard mode).
- Ensure adequate cooling and power supply stability to avoid spurious detections.
