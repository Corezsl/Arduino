# HX711 compression logger

Arduino sketch for a load-cell compression rig using an HX711 and a NEMA 17
stepper with a STEP/DIR driver (such as an A4988 or DRV8825). It streams
timestamped CSV rows over USB serial; it does not save to an SD card.

## Wiring

Default pins target an Uno-style board; edit the constants at the top of
`CompressionLogger.ino` for another board.

| Signal | Arduino pin |
| --- | ---: |
| HX711 DOUT / SCK | 2 / 3 |
| Driver STEP / DIR / ENABLE | 5 / 6 / 7 |
| Emergency stop, normally-closed contact | 8 |
| Retract/top limit, normally-closed contact | 9 |
| Compression/bottom limit, normally-closed contact | 10 |

Connect each normally-closed switch between its input pin and GND. The sketch
uses `INPUT_PULLUP`, so an open circuit reads HIGH. The motor driver needs its
own suitable supply and common ground with the controller. Never power a NEMA
17 directly from an Arduino pin.

The emergency-stop contact must also interrupt driver enable or motor power
through appropriately rated hardware; the software input is supplementary and
cannot stop the rig if the controller or its firmware hangs. Use guarding,
mechanical travel stops, and a load-rated force limit independent of this
sketch. Verify switch direction and motion at low speed with no specimen before
applying load.

## Configure and calibrate

Edit `STEPS_PER_MM`, `MAX_TRAVEL_MM`, `SPEED_MM_PER_S`, and `MAX_FORCE_N` for
the actual screw lead, motor steps, microstep setting, and safe test envelope.
The default `COUNTS_PER_NEWTON` is zero intentionally: `START` is rejected
until it is set to a nonzero signed calibration value. The sign should make
compression produce positive force.

With the load cell unloaded and mechanically safe, send `RAW` to read the raw
HX711 count. Apply a known calibration force, read `RAW` again, and calculate:

`COUNTS_PER_NEWTON = (loaded_raw - unloaded_raw) / known_force_N`

Set that value in the sketch, upload, and send `TARE` with the specimen unloaded.
Tare averages ten HX711 conversions. `ZERO` sets the current step-count position
to 0 mm; manually place the fixture at the intended starting position first.
The reported displacement is commanded motor travel derived from steps/mm, not
an independent measurement of crosshead motion. Backlash, missed steps, and
frame compliance are not measured.

## Operation and output

Open the serial monitor at 115200 baud and use newline-terminated commands:

- `TARE` — average the unloaded load-cell reading; required before a run.
- `ZERO` — set the current commanded position to 0 mm; idle only.
- `RAW` — read one raw HX711 count; idle only.
- `START` — compress to the configured travel or force limit, then retract
  toward zero/the retract limit.
- `STOP` — stop immediately and disable the driver.

The CSV header is `t_us,phase,displacement_mm,force_N,hx711_raw`. `t_us` is
relative to the start command; rows are emitted whenever an HX711 conversion is
ready. HX711 rate is selected by the module's RATE pin (typically 10 or 80
samples/s); the logger does not interpolate between those measurements.
`#`-prefixed lines are status or error messages, not CSV data.

An open emergency-stop input aborts motion. An open compression limit aborts
compression; an open retract limit ends retraction. Reaching `MAX_FORCE_N`
aborts and disables the motor; it does not automatically retract the specimen.
