# PID reagent doser

ESP32 Arduino sketch for closed-loop peristaltic dosing. A flow-meter pulse
interrupt measures delivery, a discrete PID adjusts pump PWM, and a capacitive
level switch interlocks the pump against running the reservoir dry. It reports
CSV telemetry over USB serial; it does not persist data to storage.

## Wiring and assumptions

| Signal | ESP32 GPIO |
| --- | ---: |
| Flow-meter pulse output | 27 |
| Pump MOSFET/driver PWM input | 25 |
| Capacitive sensor output (HIGH = liquid present) | 32 |
| Normally-closed E-stop contact to GND | 33 |

Use a suitable MOSFET or motor driver and a separate, correctly rated pump
supply. Do not connect a pump directly to an ESP32 pin. The flow meter and
sensor must share ground with the ESP32. GPIO inputs are 3.3 V only: level-shift
any 5 V sensor output. The level input has a pulldown, so a disconnected sensor
defaults to “no liquid.” The E-stop uses a normally-closed contact to GND; an
open circuit is a fault.

The E-stop must also interrupt pump power in hardware. Software interlocks are
not a substitute for an independent, appropriately rated cutoff. Use compatible
tubing and wetted materials, secondary containment, and a maximum dose/flow
appropriate to the reagent and vessel. Validate with water and a collection
vessel before using reagent.

## Calibration and tuning

Set `PULSES_PER_ML` from a measured dispense before use. The sketch deliberately
rejects dose requests while this value is zero. For example, collect a known
volume and divide the flow-meter pulse count by that volume in mL. Check
repeatability at multiple pump speeds; a simple pulses-per-volume calibration
may not account for pulsation, bubbles, or meter limitations.

The PID constants and `MIN_PUMP_PWM` are starting values, not universal tuning.
Tune using a safe test fluid and the actual pump, tubing, reagent viscosity
range, and flow meter. Confirm that the minimum PWM reliably starts the pump,
and verify that `MAX_DOSE_ML`, the flow bounds, and the 30-minute run timeout
are suitable. Anti-windup uses conditional integration when the output
saturates.

## Serial commands

Use 115200 baud and newline-terminated commands:

- `DOSE <volume_ml> <flow_ml_min>` — start one bounded dose.
- `STOP` — immediately stop the pump.
- `STATUS` — print run, level, and latched-fault state.
- `CLEAR` — clear a latched fault only after the E-stop is closed and liquid
  level is present.

The CSV columns are `t_ms,target_flow_ml_min,measured_flow_ml_min,dosed_ml,pwm,level_ok`.
`measured_flow_ml_min` is calculated from pulses in each 250 ms control window,
so it is quantized at low flow rates. An absent flow pulse beyond the calibrated
flow-dependent timeout, a low-level indication during dosing, an open E-stop,
or an excessive run duration stops the pump and latches a fault.
