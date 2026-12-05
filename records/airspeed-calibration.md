# Airspeed calibration

Airspeed is the zeroed and filtered MS4525DO differential pressure, mapped through the PennAiR
wind-tunnel table, less a 1.5 Pa soft deadband, and converted with air density from the BME680
pressure and the pitot temperature. The probe and tubing under-read: about 19% at speed and
much more at low speed, which the table corrects.

## How

The pipeline was ported from the Arduino logger in commit `e90b2e3` and moved from the ESP32 to
the ground station in `bde050b` ([Raw logging](raw-logging.md)). The constants are set in the
calibration settings at the top of `ground_station/dashboard.py`.

1. **Zero.** The mean of 40 rows (about 2 s) within 300 Pa of zero: on replay, the first rows of
   the log; live, the rows after the dashboard connects, the logger reboots, or **A** is
   pressed. If 200 rows pass without 40 good ones, it zeroes with what it has (20 or more), or
   reports that it could not. The dashboard shows the zero offset and its noise, and warns when
   the noise is above 1.5 Pa rms.
2. **Filter.** A 0.25 low-pass on the zeroed value.
3. **Auto-zero.** After 10 s within 4 Pa of zero, the offset re-adjusts slowly (gain 0.002) to
   cancel warm-up and temperature drift on the ground.
4. **Wind-tunnel table.** `CAL_MEAS` → `CAL_TRUE`, linear between points, ratio 1.24 above the
   last point, and the first segment's ratio below zero so noise keeps its sign.
5. **Deadband.** 1.5 Pa subtracted before the square root, so there is no step at the edge.
6. **Density.** From the BME680 pressure (101325 Pa if missing) and the pitot temperature.

**The zero needs the pitot open but out of any draft** while it is taken. Covering it creates a
pressure transient, not a true zero.

When and with what setup the wind-tunnel sweep was run is not recorded in this repository.

## Downstream dependencies

The table belongs to one probe, tubing and mounting. Changing any of them means redoing the
wind-tunnel sweep and replacing both `CAL_MEAS` and `CAL_TRUE`.
