# LiDar Surface Scanner

Pan-tilt surface scanner for ESP32. A TF-Luna single-point LiDAR is mounted on two servos that sweep in a serpentine raster. At each grid point the sketch takes a short burst of distance readings, uses the median, and converts the result to XYZ. The output is a CSV point cloud of whatever object sits in front of the sensor.

## Wiring

| Signal | ESP32 pin | Module / supply |
|--------|-----------|-----------------|
| TF-Luna VIN (5 V) | 5 V supply | Use a supply that can handle the TF-Luna's current draw |
| TF-Luna RXD | GPIO 17 (ESP32 TX) | 3.3 V UART, no level shifter needed |
| TF-Luna TXD | GPIO 16 (ESP32 RX) | 3.3 V UART, no level shifter needed |
| TF-Luna GND | GND | Common ground with the ESP32 |
| Pan servo signal | GPIO 18 | Servo power from a separate 5 V supply |
| Tilt servo signal | GPIO 19 | Servo power from a separate 5 V supply |
| Servo GND | GND | Common ground with the ESP32 |

Check the labels on your TF-Luna before wiring, and leave its interface-select pin unconnected so it runs in UART mode (see the Benewake manual). Do not power the servos from the ESP32 3.3 V rail.

## Behavior

- **Geometry:** pan 0° points along +X, and tilt 0° is horizontal. The servo angle is the geometry angle plus 90°, so the sensor faces +X at centre.
- **Scan grid:** pan −60° to +60° in 2° steps (61 columns), tilt −20° to +20° in 2° steps (21 rows). That is 1281 points per scan.
- **Serpentine order:** odd tilt rows sweep pan in reverse, so the servos never jump across the full range.
- **Per point:** wait 50 ms for the servos to settle, then collect up to 5 valid frames within 120 ms. The sketch emits the median distance and mean amplitude.
- **Valid reading:** distance above 0 and amplitude from 100 to 32767. Amplitude below 100 means a weak return. Amplitude above 32767 means ambient light is overexposing the sensor, and 65535 is saturated. The TF-Luna manual marks distances outside this range as unreliable.
- **Missed points:** if no valid frame arrives in the sample window, the point is counted as missed and skipped.
- **Timeout:** if no sensor frame arrives for 500 ms during a scan, the scan stops with `LIDAR_TIMEOUT` and the servos are homed.
- **Calibration:** `SENSOR_OFFSET_MM` adds the distance from the servo pivot to the optical centre, measured along the beam. It is 0 by default.

## Serial output and commands

Connect at 115200 baud. Send one command per line:

| Command | Action |
|---------|--------|
| `START` | Begin a scan, or report an error if one is already running |
| `STOP` | End a running scan, or home the servos when idle |

Status lines start with `#`. Data is CSV with this header:

```
pan_deg,tilt_deg,distance_mm,amplitude,x_mm,y_mm,z_mm
0.0,0.0,500,1234,500.0,0.0,0.0
```

Example status lines: `# SCAN_START`, `# SCAN_END DONE points=1281 missed=0`, `# SCAN_END STOPPED ...`, `# SCAN_END LIDAR_TIMEOUT ...`, `# HOMED`, `# ERROR: unknown command`.

Save the CSV from the serial monitor and load it into a point cloud tool such as CloudCompare or a Python script.

## Build

```bash
arduino-cli compile --fqbn esp32:esp32:esp32 "Material Recognition/LiDar Surface Scanner"
arduino-cli upload --fqbn esp32:esp32:esp32 --port COM<n> "Material Recognition/LiDar Surface Scanner"
```

## Safety and limitations

Not yet tested on hardware. Before trusting coordinates, check the following on real hardware:

- **Servos:** these are hobby servos, not steppers. They have no position feedback and typically jitter about 1–2°, which adds error to the XYZ output. Adjust `SERVO_MIN_US` and `SERVO_MAX_US` to match your servos.
- **Calibration:** `SERVO_CENTER_DEG`, the pivot-to-optic offset (`SENSOR_OFFSET_MM`), and the sensor's alignment with the pan and tilt axes all shift the coordinates. Measure a flat target at a known distance to confirm them.
- **Ambient light:** bright sunlight or strong lamps push amplitude above 32767, which rejects those readings and leaves holes in the cloud. Shield the sensor or scan indoors.
- **Surfaces:** the TF-Luna's field of view is about 2°, so each point measures a small spot. Dark, glossy, or transparent surfaces return weak or no signal.
- **Output:** the sketch writes CSV points only, with no meshing or filtering.
- **Mechanics:** keep fingers and cables clear of the servo arms. Homing happens on `STOP` and on scan completion or timeout.
