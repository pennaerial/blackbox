# IMU mounting calibration

The IMU may be mounted at any angle. Its rotation into aircraft axes is worked out on the ground
station from two still poses, level and nose-up, which the logger measures and saves as
`cal_NNN.txt`.

## How

Added in commit `4402587`, run from the dashboard's **Calibrate IMU...** wizard over the
[field WiFi link](field-wifi-link.md); the steps are in the
[firmware guide](../firmware/README.md#field-setup-over-wifi). For each pose the logger averages
60 valid rows of raw accelerometer and gyro, keeping the means and standard deviations, and
saves both poses with the IMU's position from the CG.

The dashboard takes *up* as the direction of the level-pose acceleration, *nose* as the part of
the nose-up acceleration perpendicular to *up*, and the third axis from their cross product. The
size of the nose-up angle does not enter the rotation, but the wizard will not save until the
nose-up pose is at least 15° from level. It warns, without blocking, when a pose was not still:
gyro spread above 1.0 °/s or accelerometer spread above 0.02 g.

A calibration file is used on replay with `--cal <name>.txt`. The dashboard does not yet use
the CG offset `r_imu_from_cg_cm`; it is only recorded.

## Downstream dependencies

A calibration file belongs to one mounting. Moving the logger, or putting it in another
aircraft, needs a new calibration.
