# Gas chamber monitor

Arduino Uno/Nano sketch for an MQ-2 and MQ-135 gas-sensor array with an
exhaust-fan relay. It converts each analog output to sensor resistance (`Rs`),
low-pass filters it, tracks a clean-air baseline, and drives the fan with
hysteresis and a minimum on-time. It reports relative response, not calibrated
gas concentration.

## Wiring

| Signal | Arduino pin |
| --- | ---: |
| MQ-2 analog output | A0 |
| MQ-135 analog output | A1 |
| Fan relay input | 7 |

Power the MQ modules from 5 V with a common ground. Check each module's load
resistor and set `MQ2_LOAD_OHMS` and `MQ135_LOAD_OHMS` accordingly. Use a relay
module rated for the fan load, with proper isolation and enclosure practices.
`RELAY_ACTIVE_LOW` defaults to true; set it false for active-high modules.

The relay is a convenience control only. It must not be the sole protection for
a flammable or toxic atmosphere. MQ-2 and MQ-135 sensors are non-selective,
sensitive to humidity and temperature, and not certified gas detectors.

## Behavior

- The fan is ON during warm-up, baseline capture, a missing baseline, or an ADC
  rail fault (a shorted/disconnected analog input).
- After 3 minutes, the sketch averages clean-air `Rs` for 30 seconds. Use
  `BASELINE` after a proper preheat, in verified clean air. MQ heaters commonly
  need much longer than 3 minutes for stable results.
- `ratio = filtered Rs / baseline Rs`. Gas typically lowers `Rs`. The fan turns
  on immediately at `ratio <= 0.70` for either sensor, and turns off only when
  all valid sensors are at or above `0.85` and it has run for at least 30 s.
- The baseline follows slow upward drift only while ratio is at least 0.92, so a
  persistent gas event is not absorbed into clean air.

## Serial output and commands

Use 115200 baud. Newline-terminated commands are `BASELINE`, `FAN AUTO`,
`FAN ON`, and `FAN OFF`. Forced fan modes bypass automatic control, including
fault fail-safes. CSV columns are `t_ms`, then `rs,base,ratio,fault` for MQ-2
and MQ-135, followed by `fan`. Tune thresholds for your sensor, chamber, and
target gas.
