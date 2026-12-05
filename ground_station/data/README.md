# Flight data

Files copied off the logger's SD card, for the dashboard to replay:

- `logs/`: `log_NNN.csv` flight logs. Replay one with
  `uv run dashboard.py --replay <name>.csv` from `ground_station/`. `--replay` with no
  name plays the newest file in `logs/`.
- `cal_files/`: `cal_NNN.txt` IMU mounting calibrations. Pass one with
  `--cal <name>.txt` to draw the aircraft in its own axes.

`t_ms` counts milliseconds since the board booted, and the logger has no clock, so
the files carry no date. Rename each one when you copy it, for example
`2026-11-07_field_flight2.csv`, so the date and flight are not lost.
