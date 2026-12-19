# Defect Inspector (Edge AI)

ESP32-CAM sketch that watches a table from a fixed camera, counts the items on
it, and flags surface scratches and spots on each item. It works on 320×240
grayscale frames using background subtraction and connected-region analysis.
It is classical image processing, not a trained neural network, so it needs a
steady camera, steady lighting, and a contrast between the item and the table.

**Not yet tested on hardware.** The sketch compiles for the ESP32-CAM. Its
region labeling and scene logic were also exercised on a PC with stubbed
Arduino and camera APIs.

## Hardware

Assumed board: **AI Thinker ESP32-CAM** with an **OV2640** camera and PSRAM.
The camera pins are built into the board, so no extra wiring is needed.

| Item | Notes |
| --- | --- |
| ESP32-CAM (AI Thinker) | Camera, PSRAM, and pin map built in |
| USB-serial adapter (3.3 V logic) | For flashing and the serial monitor. Connect RX↔U0T, TX↔U0R, GND↔GND |
| 5 V supply | Use one with current headroom. The camera and PSRAM can draw several hundred mA |
| Table, lamp, and background | Mount the camera facing straight down at a fixed height |

Pin map (from the core's `CameraWebServer` example, AI Thinker block): the
sketch sets it in `initCamera()`. GPIO0 is the camera clock, so it must be
floating during normal boot and only grounded when flashing.

## Setup and Lighting

1. Mount the camera on a fixed bracket looking straight down. Do not move it
   after you send `BG`.
2. Light the table evenly from the side or from above. Avoid glare on glossy
   items and avoid hard shadows, because shadows show up as foreground.
3. Frame the work area so the items fill part of the view. At QVGA, an item is
   counted only if it covers about 300 to 30,000 pixels. That is roughly 17×17
   to 173×173 px.
4. Empty the table and send `BG`. The sketch learns the background from 8
   frames. Do this after every boot and after any change in lighting or camera
   position.

On boot the sketch skips 30 warm-up frames and then locks exposure, gain, and
white balance, so the background stays valid. If the lighting changes, send
`BG` again.

## Behavior

- **Frames:** QVGA grayscale (320×240), two frame buffers in PSRAM, and the
  latest frame is always grabbed. The frame rate is not measured yet.
  `STATUS` reports the processing time of the last frame.
- **Foreground:** a pixel is foreground when it differs from the background by
  more than 18 gray levels. A 3×3 majority vote (at least 5 of 9) removes speckle.
- **Items:** 8-connected foreground regions of 300 to 30,000 px. Smaller regions
  (dust, noise) are ignored. Larger regions are counted as `oversize` (for
  example a hand, a shadow, or several items merged together) and are not
  inspected.
- **Count:** reported after the count and oversize values hold for 3
  consecutive frames. The first stable count after `BG` is always reported,
  even if it is 0.
- **Inspection:** runs once each time the item layout holds still for 3 frames
  (centers within 3 px), or once on the next frame after `INSPECT`.
- **Defect search:** inside each item, only pixels at least 4 px from the item's
  edge are checked. The expected brightness of a pixel is the mean of its 7×7
  neighbors that lie within 20 gray levels of the item's median, so defects do
  not pull the reference toward themselves. A pixel is a defect when it differs
  from that expected brightness by more than 20 levels.
- **Defect classes** (checked per 8-connected defect blob, in this order):
  - `SCRATCH`: longest side ≥ 15 px and area ≤ 2.5 × longest side.
  - `SPOT`: area 6 to 600 px.
  - Anything else, or a blob outside every item, is counted as `skipped`. This
    means a 10 px scratch is reported as a `SPOT`.

## Serial Commands

**Baud:** 115200. Commands are newline-terminated and case-insensitive.

- `BG`: learn the background from the next 8 frames. Keep the table empty.
- `INSPECT`: force an inspection on the next frame that has items. Needs `BG` first.
- `STATUS`: prints `bg_ready`, `items_now`, `oversize_now`, and `frame_ms`.

## Output (CSV)

Lines starting with `#` are status messages or warnings. Data lines:

- `COUNT,t_ms,count,oversize`: stable item count and oversize count.
- `DEFECT,t_ms,item,type,x,y,w,h,area`: one defect. `item` is the 1-based
  position of the item in this inspection's scan order (top-left first). It is
  not a persistent ID. `x,y,w,h` is the bounding box in 320×240 pixels, and
  `area` is the pixel count.
- `INSPECT,t_ms,items,flagged,skipped`: items inspected, items with at least
  one defect, and defect blobs that were skipped.

Example:

```
COUNT,1200,2,0
DEFECT,1200,1,SCRATCH,40,45,21,1,21
DEFECT,1200,2,SPOT,160,110,4,4,16
INSPECT,1200,2,2,0
```

## Tuning

All thresholds are `constexpr` values at the top of the sketch. None of them
has been validated on real items.

| Constant | Default | Effect |
| --- | ---: | --- |
| `FG_DELTA` | 18 | Gray-level change that counts as foreground. Raise it if noise or flicker creates items |
| `ITEM_MIN_PX` / `ITEM_MAX_PX` | 300 / 30000 | Item size range in pixels |
| `DEFECT_DELTA` | 20 | Gray-level change that counts as a defect |
| `DEFECT_MIN_PX` / `SPOT_MAX_PX` | 6 / 600 | Spot size range |
| `SCRATCH_MIN_LEN` / `SCRATCH_MAX_WIDTH_PX` | 15 / 2.5 | Scratch length and width limits |
| `INNER_RADIUS` | 4 | Border excluded from defect checks, to avoid edge artifacts |
| `COUNT_STABLE_FRAMES` / `LAYOUT_STABLE_FRAMES` | 3 / 3 | Frames a value must hold before it is reported |

## Build and Flash

```bash
arduino-cli compile --fqbn esp32:esp32:esp32cam "Edge AI/Defect Inspector"
```

Compiled with the `esp32:esp32` core 3.3.11: 376,005 bytes of program (11%)
and 43,420 bytes of RAM (13%). No extra libraries are needed.

To flash the AI Thinker board, connect the USB-serial adapter, hold GPIO0 to
GND, and press RESET. Upload, then remove the GPIO0 jumper and press RESET to
run. Open the serial monitor at 115200 baud.

```bash
arduino-cli upload --fqbn esp32:esp32:esp32cam --port COM<n> "Edge AI/Defect Inspector"
```

Working buffers take about 690 KB of PSRAM, so the board must have PSRAM. The
sketch prints `# ERROR: PSRAM not found` and stops if it does not.

## Safety and Limitations

- The sketch only observes and prints. It drives no actuators.
- **Not yet tested on hardware.** Verify wiring, lighting, and the counts on
  known items before relying on them.
- Classical thresholding needs contrast. Items that match the table color may
  not be detected, and their defects will be missed.
- Shadows and reflections can merge with an item or show up as false defects.
- Touching or overlapping items are counted as one item.
- Layer lines, texture, or stringing on 3D prints can produce false `SPOT`
  hits. Tune `DEFECT_DELTA` and the size limits on real parts.
- QVGA gives about 320 pixels across the field of view. Fine scratches may be
  too thin to detect.
- The background is kept only in RAM. Send `BG` again after each boot.
- Frame rate and latency are not measured. A count takes about 3 frames to
  settle.
