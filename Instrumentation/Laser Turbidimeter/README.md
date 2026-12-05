# 650 nm laser turbidimeter

Arduino sketch for a carrier-modulated laser/photodiode transimpedance
measurement. It synchronously subtracts the detector's laser-off reading from
the laser-on reading, averages 16 carrier cycles, and reports relative
transmittance and apparent Beer-Lambert absorbance over USB serial.

## Hardware and safety

| Signal | Arduino Uno pin |
| --- | ---: |
| Laser-driver logic enable | 7 |
| Photodiode TIA output | A0 |

Use a 650 nm laser module with a current-limited driver and a logic-level enable
input. Never connect a laser diode directly to a GPIO. Keep the beam fully
enclosed, use a beam stop, and avoid eye exposure and reflective surfaces.
Select a low-power, appropriately certified module and verify its safety
classification for the completed instrument. The sketch does not provide a
hardware safety interlock.

Connect the photodiode to a suitable transimpedance amplifier (TIA), not
directly to the ADC. The TIA output must stay within the board's analog-input
voltage range and should rise with increased illumination. The default ADC
maximum is 1023 for a 10-bit Uno/Nano; change `ADC_MAX_COUNTS` for other
boards. Some boards require explicit ADC resolution configuration.

The sample and blank cuvette should have the same material, orientation, and
optical path length. Shield the detector from room light as much as possible.
Set the optical geometry and detector gain so neither on nor off readings clip.

## Calibration and operation

Use a serial monitor at 115200 baud. Send newline-terminated commands:

1. `DARK` — block the optical path while leaving the detector/TIA powered.
   The laser remains disabled; this records the residual synchronous offset.
2. `REF` — install a blank/reference cuvette and run reference calibration.
3. `RUN` — stream measurements with the sample in place.
4. `STOP` — turn off the laser-driver enable and stop acquisition.

The `DARK` and `REF` calibrations each take about 1.6 seconds at the default
100 Hz carrier. Repeat both calibrations after changing alignment, gain,
detector geometry, cuvette type, or other conditions that affect the optical
path. On saturation, `REF` failure, or `STOP`, the laser enable is driven LOW.

CSV columns are
`t_ms,net_signal_adc,transmittance,apparent_absorbance`. The calculations are:

`T = (sample_on_off_delta - dark_on_off_delta) / reference_signal`

`A = -log10(T)`

Absorbance is apparent optical attenuation at 650 nm, not a concentration
measurement by itself. Converting it to concentration requires a suitable
standard curve and controlled sample chemistry. For strongly scattering
turbid samples, Beer-Lambert assumptions may not hold; results depend on
particle size, geometry, and detector acceptance angle. This instrument is not
a substitute for a calibrated nephelometric turbidity meter when reporting
standard turbidity units.

The modulation uses a 100 Hz logic enable carrier and averages 16 on/off pairs
per output row. Set `CARRIER_HZ` and sampling timing for the laser driver,
photodiode TIA settling time, and target board. The reference blank must produce
a positive, unsaturated signal with the assumed TIA polarity.
