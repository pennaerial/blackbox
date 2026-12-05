# Battery power calibration

Battery voltage is the voltage pin signal × 10.11. Current is the current pin signal × 19.65 A/V,
read as 0 A at or below 150 mV. The current scale was fitted on the ESP32; the voltage ratio was
measured on the ESP32-C6 and has not been re-checked on the ESP32.

## How

Both factors are applied in `ground_station/dashboard.py` ([Raw logging](raw-logging.md)). The
logger reads voltage on GPIO36 (VP) and current on GPIO39 (VN), both ADC1 because WiFi uses ADC2,
and logs the instantaneous signal every row so current spikes show. `powerReadAverage()` (a
50-sample, nominal 5 s rolling average) exists in `firmware/main/power.c` but the logger does
not call it.

**Current, 19.65 A/V.** Re-fitted on the ESP32 on 2026-11-14 against an inline power meter: a
2.443 V signal at the 48 A full-throttle plateau. The data was `log_018.csv`, removed from the
tree in `205bdda` and still in history at `4a056c0`, and a bench video whose location is not
recorded. It replaced 36.364 A/V from the ESP32-C6 bench work (`6482888`).

**Current floor, 150 mV.** At idle the signal sits at 142 mV, the ADC floor, and 95% of idle
samples in `log_018.csv` were at or below about 150 mV. Signals at or below 150 mV read 0 A, so
real currents under about 3 A also read 0 A.

**Voltage, 10.11.** Set for the ESP32-C6 in `6482888`, which took it, with the 36.364 A/V,
from a reference sketch it does not name; the measurement behind it is not recorded.

## Downstream dependencies

Both factors belong to this power module and divider on this board. A different power module,
divider or ESP32 board invalidates them.
