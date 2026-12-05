# blackbox

Design of black box and live telemetry system for micro and regular class plane in testing and
competition use.

An ESP32 logger records barometric altitude, airspeed, IMU and battery data to an SD card at a
nominal 20 Hz, and streams the same rows to a laptop. A laptop dashboard shows them live,
replays logs from the SD card, and does all the calibration.

| | |
|---|---|
| [`firmware/`](firmware/README.md) | The ESP-IDF logger: modules, field setup, logging format, build. |
| [`ground_station/`](ground_station/) | `dashboard.py`, the live and replay dashboard, and `radio_settings.py`. |
| [`testing/flight/`](testing/flight/) | One folder per flight test day: `post-flight.md`, and the logs and IMU calibrations from the SD card in `data/`. |
| [`records/`](records/) | One file per thing this project has settled. |
| [`flight-data-plan.md`](flight-data-plan.md) | The plan for the next logger: the data it must record, how, and the order of work. |

## Status

The logger has flown and logged every sensor ([Native ESP-IDF
firmware](records/native-esp-idf.md)); in the [2026-11-21 flight
test](testing/flight/2026-11-21/post-flight.md) the SD card was dislodged in a crash. The telemetry radio is written but not in use
([Telemetry radio](records/telemetry-radio.md)). The battery voltage ratio has not been
re-checked on the ESP32 ([Battery power calibration](records/battery-power-calibration.md)).
The next logger — an ESP32-S3 with GPS, servo signal taps and fusion on the laptop — is planned
in [Flight data plan](flight-data-plan.md).

## Ground station

Run from `ground_station/`:

| | |
|---|---|
| `uv run dashboard.py --wifi` | At the field, after joining the logger's `blackbox` WiFi: start logs, calibrate the IMU mounting and turn the WiFi off before flight ([field setup](firmware/README.md#field-setup-over-wifi)). |
| `uv run dashboard.py` | Over USB serial, auto-detecting the port. Pass it to choose: `uv run dashboard.py COM5`. |
| `uv run dashboard.py COM7 --baud 57600` | Through the telemetry radio: the ground radio's port and its baud. |
| `uv run dashboard.py --replay log_team2_2.csv` | Play back an SD card log. A bare name is looked up in `testing/flight/<date>/data/`, newest day first; with no name it plays the newest log. Add `--cal plane2.txt` to draw the aircraft in its own axes. |
| `uv run radio_settings.py` | Read the radio's settings without Mission Planner. |

**After a test day, copy the SD card's files into `testing/flight/<date>/data/`** and write
`post-flight.md` beside them ([Testing](../standards/testing.md)). The files carry no date —
`t_ms` counts milliseconds since the logger booted — so the folder is the only record of the
day. Rename a log whose flight is worth naming, such as `log_team2_2.csv`, so it is not lost
among the `log_NNN.csv` files.

The logger records raw sensor values and the dashboard applies the airspeed and battery
calibration, so calibration changes go in `dashboard.py` and also apply to logs already recorded.
Changing the CSV columns means changing three files together
([Raw logging](records/raw-logging.md)).
