# Flight test 2026-11-21

Team 2's plane flew twice with the logger aboard and crashed both times, each time with the
pilot reporting a control failure. The logger recorded both flights; in the second crash the SD
card was dislodged and the end of the flight was lost.

Written on 2026-12-04, not on the day, from the team's account as relayed by a member who was
there. Conditions, weights, CG and crew were not recorded, and no pre-flight document is in this
repository. Numbers are from the logs in [`data/`](data/), computed with the dashboard's own
calibration; times are from the start of each log.

**The accelerometer clips at ±2 g per axis**, so every acceleration below that involves a
clipped axis is a lower bound.

## Flight 1 — `log_team2_1.csv`

Liftoff, then a crash immediately after. The pilot reported an apparent aileron failure.

The log runs 59 s. Altitude peaks at 3.7 m above the logger's startup altitude at 28 s. The
largest acceleration, at least 2.5 g, is at 29 s, with one axis clipped.

The logger was not power-cycled between `log_005.csv`, `log_006.csv` and this log: each starts
where the one before it ended.

## Flight 2 — `log_team2_2.csv`

The salvaged Team 2 plane, launched again. It flew a good distance for a while; the pilot again
reported bad servo control, and the plane looped and crashed. It was found in a tree with the SD
card dislodged.

The log runs 34 s. Altitude peaks at 45.9 m above startup at 28 s. The last five rows read
1.7–3.2 g, including the log's largest acceleration at 33.9 s with one axis clipped, and the
last row's altitude is 17.6 m. Recording stopped while the aircraft was still moving, not after
it came to rest. **Whether the tree or the ground dislodged the card, and so what that last
altitude corresponds to, is not known.**

Replay it with the calibration saved just before it (below), from `ground_station/`:
`uv run dashboard.py --replay log_team2_2.csv --cal plane2.txt`.

## Anomalies

- **Airspeed zero noisier than the dashboard's 1.5 Pa rms warning in every named log:**
  3.19 Pa (flight 1), 2.03 Pa (flight 2) and 2.68 Pa (`log_juntian.csv`). Airspeed from these
  logs is less certain than the [calibration](../../../records/airspeed-calibration.md) assumes.
- **Battery voltage spikes in both directions.** Flight 1 reads 15.7 V typically (median) but
  ranges from 6.31 V to 23.5 V in single rows. Flight 2 ranges from 7.80 V to 20.1 V, with a
  median of 16.7 V over its first 20 rows and 13.3 V over its last 20. Peak currents are 45.8 A
  and 62.6 A. Not explained; see
  [Battery power calibration](../../../records/battery-power-calibration.md).
- **`plane2.txt`'s nose-up pose was not held still:** gyro spread 4.17 °/s and accelerometer
  spread 0.034 g, against the wizard's 1.0 °/s and 0.02 g warnings, so its mount rotation is
  less certain.

## Other logs and calibrations on the card

The other logs were not described beyond being from this day.

| Log | Length |
|---|---|
| `log_001.csv` | 1870 s |
| `log_002.csv` | 187 s |
| `log_003.csv` | 279 s, continuing `log_002.csv` without a power-cycle |
| `log_004.csv` | 143 s |
| `log_005.csv` | 449 s |
| `log_006.csv` | 326 s |
| `log_juntian.csv` | 212 s |

A calibration file records the logger's uptime when it was saved, and a log's first row its
uptime when it started. A calibration saved seconds before a log starts is taken as the same
power-on, which is how these are paired. `cal_001.txt` was already in the repository on
2026-11-18, so it is not from this day.

| Calibration | Saved at uptime | Pairs with |
|---|---|---|
| `plane2.txt` | 745.7 s | `log_team2_2.csv`, starting 10 s later |
| `juntianplane.txt` | 2133.9 s | `log_juntian.csv`, starting 14 s later |
| `cal_002.txt` | 127.4 s | `log_002.csv`, starting 10 s later |
| `plane2housing.txt` | 318.5 s | `log_001.csv`, starting 8 s later |
| `cal_001.txt` | 1150.1 s | — |
