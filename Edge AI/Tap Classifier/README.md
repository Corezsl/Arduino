# Acoustic Material Tap Classifier (Edge AI)

ESP32-S3 sketch that listens to the short "clink" made when you tap an object,
extracts acoustic features from the sound, and guesses whether the object is
PLASTIC, METAL, or WOOD. The classifier learns on the device from labeled taps
you record. No cloud connection is needed.

The "AI" is a Gaussian naive Bayes model trained on the device. It is a
statistical model, not a neural network, and it is only as good as the taps
used to train it.

## Wiring

The sketch assumes an INMP441 I²S MEMS microphone with its L/R pin tied to GND
(left slot). It has not been tested on hardware yet.

| INMP441 pin | ESP32-S3 | Notes |
| --- | ---: | --- |
| SCK (BCLK) | GPIO 4 | Bit clock |
| WS (LRCL) | GPIO 5 | Word select |
| SD (DOUT) | GPIO 6 | Data out |
| L/R | GND | Selects the left slot, which the sketch reads |
| VDD | 3V3 | The INMP441 is rated 1.8–3.3 V |
| GND | GND | Common ground |

Pins are the `PIN_I2S_*` constants at the top of the sketch. Mount the
microphone at a fixed spot near where you tap, and keep it there. The model
learns that setup, so moving the microphone means retraining.

## Behavior

- **Sampling:** 32 kHz, 32-bit I²S slots, top 16 bits kept.
- **Noise floor:** the first ~0.5 s after boot measures background noise. Stay
  quiet during this time. The floor then adapts slowly while the sketch is idle.
- **Trigger:** a 256-sample block (8 ms) starts a capture when its RMS exceeds
  the larger of 8× the noise floor and 20 LSB. After a trigger, the sketch
  re-arms once RMS falls below the larger of 2× the noise floor and 2 LSB, and
  it ignores triggers for 200 ms.
- **Capture:** 4096 samples (128 ms), including one block from before the
  trigger. Capture is synchronous, so taps during those 128 ms are missed.
- **Features:**
  - spectral centroid, 200–15,000 Hz (1024-point Hann-windowed FFT that starts
    just before the loudest sample)
  - peak frequency in the same band
  - decay time, from the envelope peak until it falls below the higher of 10%
    of the peak (−20 dB) and 1.5× the noise floor, capped at 128 ms
  - log₁₀ ratio of power at 4–15 kHz to power at 300–4000 Hz
- **Classifier:** Gaussian naive Bayes with a mean and variance per feature per
  class. It needs at least 3 training taps in each of at least 2 classes.
  Until then, a fixed rule is used. If the top class probability is below 0.6,
  the result is `UNCERTAIN`.
- **Rule fallback:** METAL if decay ≥ 60 ms and centroid ≥ 3 kHz; WOOD if decay
  ≤ 25 ms and centroid < 2 kHz; otherwise PLASTIC. These thresholds are
  untested guesses.
- **Persistence:** the trained model is stored in flash (`Preferences`
  namespace `tapclf`) and survives reboots.

## Training

1. Flash the sketch and open the serial monitor at 115200 baud. Wait for the
   noise floor line.
2. Send a training command, for example `TRAIN PLASTIC 10`. Tap the object 10
   times, pausing about half a second between taps so each sound decays. Vary
   the spot and force a little so the model does not learn a single tap
   position.
3. Repeat for `METAL` and `WOOD`. Aim for at least 10 taps per material, using
   the same objects you plan to classify.
4. Send `STATUS` to check the counts. Then tap unknown objects. Rows with mode
   `NB` are model predictions.

Taps are written to flash when a batch finishes or when you send
`TRAIN CANCEL`.

## Serial Commands

**Baud:** 115200. Commands are newline-terminated.

- `TRAIN <PLASTIC|METAL|WOOD> [n]`: label the next `n` taps (default 10, max 50)
- `TRAIN CANCEL`: stop training and save the taps collected so far
- `STATUS`: classifier mode, tap counts, noise floor, and trigger level
- `RESET`: clear the trained model from flash

On ESP32-S3 boards, `Serial` goes to the UART port by default. To use the
native USB port, set **Tools > USB CDC On Boot > Enabled** in the IDE, or add
`:CDCOnBoot=cdc` to the FQBN (shown below).

**CSV columns:** `t_ms,mode,label,confidence,centroid_hz,peak_hz,decay_ms,log_hl_ratio,p_plastic,p_metal,p_wood`

- `mode`: `TRAIN` (labeled training tap), `NB` (naive Bayes prediction), or
  `RULE` (fallback)
- `label`: the training label, the predicted material, or `UNCERTAIN`
- `confidence`: top class probability for `NB`; `na` otherwise
- `p_*`: class probabilities for `NB`; `na` otherwise
- Feature columns are raw values (Hz, ms, log₁₀ ratio), not the normalized
  values used internally

## Build and Flash

```bash
arduino-cli compile --fqbn esp32:esp32:esp32s3:CDCOnBoot=cdc "Edge AI/Tap Classifier"
arduino-cli upload --fqbn esp32:esp32:esp32s3:CDCOnBoot=cdc --port COM<n> "Edge AI/Tap Classifier"
```

Compiled with the `esp32:esp32` core 3.3.11. No extra libraries are needed;
`ESP_I2S` and `Preferences` ship with the core.

## Safety and Limitations

- The sketch only listens and prints. It drives no actuators or hazardous
  outputs.
- **Not yet tested on hardware.** It compiles, but confirm the wiring and check
  a few known objects before trusting the results.
- Other I²S microphones may need a different slot or bit alignment. Check the
  datasheet before wiring one.
- Results depend on object shape, size, mounting, surface, room acoustics, and
  tap force. A hollow plastic box can sound like metal. The model can only pick
  from the three labels it was trained on. `UNCERTAIN` covers low confidence,
  not unfamiliar materials.
- The noise floor is measured once at boot. If the room gets much louder or
  quieter, reboot and recalibrate.
- The 128 ms capture window is short. Objects that ring longer have their decay
  cut off at 128 ms.
- Ten taps per class is a small training set. Expect poor accuracy until you
  have more data.
