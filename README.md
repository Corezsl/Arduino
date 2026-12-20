# Arduino Project Collection

A collection of ESP32 and Arduino sketches for data acquisition, sensing, and process control. Each project is a self-contained instrumentation or component experiment.

## Instrumentation Sketches

Precision sensor and control systems for scientific measurement and automated processes.

### [Compression Logger](./Instrumentation/Compression%20Logger/)

**Platform:** Arduino Uno/Nano | **Sensors:** HX711 load cell (24-bit), NEMA 17 stepper  
Synchronized force–displacement logger with interrupt-driven step counting and tare/zero/raw/start/stop serial commands. Logs CSV data with configurable travel and force limits, fail-closed on E-stop (NC), and requires explicit calibration before operation.

### [PID Reagent Solver](./Instrumentation/pidreagentsolver/)

**Platform:** ESP32 | **Sensors:** Peristaltic pump motor, flow-pulse interrupt, capacitive level sensor  
Closed-loop PID dosing controller with anti-windup, interrupt-based flow counting, and capacitive dry-run detection. Maintains setpoint volume with tunable gains and low-level fail-safe shutdown.

### [Laser Turbidimeter](./Instrumentation/Laser%20Turbidimeter/)

**Platform:** Arduino Uno/Nano | **Sensors:** 650 nm laser diode, photodiode TIA  
Carrier-modulated laser and transimpedance amplifier for Beer–Lambert optical attenuation measurement. ADC tracking detects saturation; adjustable modulation frequency and integration time for different turbidity ranges.

### [Gas Chamber Monitor](./Instrumentation/Gas%20Chamber%20Monitor/)

**Platform:** Arduino Uno/Nano | **Sensors:** MQ-2, MQ-135 gas sensors  
Multi-gas VOC array with baseline resistance filtering and hysteresis exhaust-fan relay control. Tracks clean-air baseline, applies low-pass and baseline-drift filters, and drives the fan with 30 s minimum on-time and 0.70/0.85 hysteresis thresholds. Fail-safe with ADC fault detection.

## Edge AI Sketches

On-device sensing and inference for ESP32-S3 and ESP32-CAM boards. These run without cloud connectivity.

### [Tap Classifier](./Edge%20AI/Tap%20Classifier/)

**Platform:** ESP32-S3 | **Sensors:** INMP441 I²S MEMS microphone  
Listens to the short sound of a tap and guesses whether the object is plastic, metal, or wood. Uses a 1024-point FFT for centroid, peak, and band-ratio features, plus envelope decay. A naive Bayes model learns on the device from labeled taps, and fixed rules are used until enough training taps are recorded. Not yet tested on hardware; rule thresholds are unvalidated.

### [Vibration Anomaly Detection](./Edge%20AI/Vibration%20Anomaly%20Detection/)

**Platform:** ESP32-S3 | **Sensors:** MPU6050 triaxial accelerometer  
Anomaly detector scaffold that computes per-axis RMS and kurtosis and scores them with an INT8 autoencoder. The FFT and autoencoder are placeholders (mock peak frequency, demo weights), so it does not yet detect anomalies reliably. See the sketch README before use.

### [Defect Inspector](./Edge%20AI/Defect%20Inspector/)

**Platform:** ESP32-CAM | **Sensors:** OV2640 camera (AI Thinker ESP32-CAM)  
Fixed-camera parts counter that tracks items on a table in real time and flags scratches and spots on each item. Uses background subtraction and connected-region analysis on QVGA grayscale frames. Classical thresholding, not a trained model. Not yet tested on hardware; thresholds need tuning on real parts.

## Material Recognition Sketches

Sensing for measuring the shape and surface of physical objects.

### [LiDar Surface Scanner](./Material%20Recognition/LiDar%20Surface%20Scanner/)

**Platform:** ESP32 | **Sensors:** TF-Luna LiDAR, pan and tilt servos  
Pan-tilt scanner that sweeps a single-point LiDAR over a serpentine grid and outputs an XYZ point cloud as CSV. Takes the median of short reading bursts per point and rejects weak or overexposed returns. Not yet tested on hardware; uses servos rather than steppers and needs calibration.

## Project Structure

```
Edge AI/
├── Tap Classifier/                # Acoustic material classifier (ESP32-S3)
├── Vibration Anomaly Detection/   # Vibration anomaly scaffold (ESP32-S3)
└── Defect Inspector/              # Item counter and surface defect checker (ESP32-CAM)

Material Recognition/
└── LiDar Surface Scanner/         # Pan-tilt LiDAR point cloud scanner (ESP32)

Instrumentation/
├── Compression Logger/            # Force–displacement data logger
├── Gas Chamber Monitor/           # Exhaust fan with gas monitoring
├── Laser Turbidimeter/            # Optical turbidity meter
└── pidreagentsolver/              # PID reagent doser

Component Experimentation/         # Library and sensor tests
tetris/                            # Tetris sketch
```

## Common Features

- **Serial commands:** newline-terminated, overflow-safe buffers (115200 baud by default)
- **CSV logging:** timestamped sensor data with headers
- **Safety-critical:** fail-closed defaults, explicit calibration required, hardware interlocks recommended
- **Self-contained:** one `.ino` per project with minimal external dependencies

## Build and Flash

### Arduino CLI

Each sketch targets a specific board. Identify the FQBN and compile:

```bash
# Arduino Uno/Nano
arduino-cli compile --fqbn arduino:avr:uno path/to/sketch

# ESP32 (classic)
arduino-cli compile --fqbn esp32:esp32:esp32 path/to/sketch

# ESP32-S3 with native USB CDC enabled
arduino-cli compile --fqbn esp32:esp32:esp32s3:CDCOnBoot=cdc path/to/sketch

# ESP32-CAM (AI Thinker)
arduino-cli compile --fqbn esp32:esp32:esp32cam path/to/sketch
```

Then upload:

```bash
arduino-cli upload --fqbn <fqbn> --port COM<n> path/to/sketch
```

### Arduino IDE

Open the `.ino` file. Select **Tools > Board** and the target, then **Sketch > Upload**.

## See Also

- [.gitignore](./.gitignore) covers build artifacts, sdkconfig, and editor temp files
- Each sketch README includes wiring, calibration, commands, and safety notes
