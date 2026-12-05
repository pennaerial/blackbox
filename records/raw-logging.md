# Raw logging

The logger writes raw sensor values, and `ground_station/dashboard.py` does all airspeed and
battery calibration, live and on replay — so a calibration change also applies to logs already
recorded.

## How

Commit `bde050b` moved the airspeed zero, filter, wind-tunnel table, deadband and air-density
calculation out of `airspeed.c`, and the battery scaling out of `power.c`, into the
`Calibration` class in `dashboard.py`. The ESP32 keeps only the conversions that need data the
ground never sees:

- MS4525DO counts to Pa, assuming a −1 to +1 psi sensor, averaging up to 8 fresh readings
  within 8 ms per loop.
- ADC counts to millivolts, using the chip's eFuse ADC calibration.

Each row is `t_ms`, `alt_m`, `press_hpa`, `bme_temp_c`, `hum_pct`, `dp_raw_pa` (Pa, not zeroed),
`pitot_temp_c`, `ax_g`/`ay_g`/`az_g`, `gx_dps`/`gy_dps`/`gz_dps`, `batt_v_sig_mv` and
`batt_a_sig_mv` (pin signal, mV), and `batt_v_adc` and `batt_a_adc` (raw 12-bit counts). A
missing or failed reading is written as `nan`.

The calibrations themselves are in [Airspeed calibration](airspeed-calibration.md) and
[Battery power calibration](battery-power-calibration.md).

## Downstream dependencies

The column order is stated in three places that must agree: the CSV header in
`firmware/main/sdcard.c`, the row format in `firmware/main/main.c`, and `LOG_COLS` in
`ground_station/dashboard.py`. Changing one means changing the other two.

The dashboard does not read logs from firmware older than this change, which wrote 14 or 16
columns with calibrated `dp_pa`, `airspeed_ms`, `batt_v` and `batt_a`.
