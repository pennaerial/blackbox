# Logger firmware

Native ESP-IDF firmware for the ESP32, using ESP-IDF 6.1. The application is C, with no Arduino
or Adafruit dependency. Bosch's BSD-licensed BME68x C driver is included under
`components/bme68x/` for sensor compensation. Why it is built this way is in
[Native ESP-IDF firmware](../records/native-esp-idf.md).

`main/main.c` owns the shared I2C bus and runs the logger from `app_main()`. The matching
`.c`/`.h` pairs in `main/` handle:

- `gyro`: LSM6DSO gyroscope and accelerometer, probing 0x6B then 0x6A.
- `airspeed`: MS4525DO at 0x28. Logs the raw differential pressure (averaged, not zeroed or
  calibrated) and the sensor temperature.
- `bme680`: temperature, humidity, pressure and altitude relative to startup, probing 0x77 then
  0x76. Altitude uses the same pressure sample as the CSV row.
- `sdcard`: FAT-formatted SD card over SPI. Starts a new `log_NNN.csv` on command, syncs it
  about once a second, and writes `cal_NNN.txt` calibration files.
- `wifilink`: the logger's own WiFi network and a TCP link to the laptop (see
  [Field setup over WiFi](#field-setup-over-wifi)).
- `imucal`: averages the raw IMU over the two still poses of the mounting calibration.
- `power`: battery voltage and current on ADC1. The logger calls `powerRead()` once per row and
  writes the instantaneous pin signal in millivolts (converted with the chip's eFuse ADC
  calibration) and the raw 12-bit ADC counts. `powerReadAverage()` (50-sample, nominal 5-second
  rolling average of the signal) is available but not used by the logger.
- `wireless`: sends each CSV row to the SiK telemetry radio on UART1 at 57600 baud. Not in use
  ([Telemetry radio](../records/telemetry-radio.md)). Log messages stay on the USB console.

## Wiring

All GPIO assignments are in [`main/pins.h`](main/pins.h), with the reason for each constraint;
change them there only. The constraints behind them are in
[Pin assignments](../records/pin-assignments.md).

## Field setup over WiFi

The logger does **not** log at power-on. On reset it starts its own WiFi network (`blackbox`,
password and channel in `main/wifilink.h`) and waits. On the laptop, join that network, then
from `ground_station/` run `uv run dashboard.py --wifi`. The window shows the live data with the
usual diagrams, plus a logger bar:

- **Start new log**: closes the open log, if any, and starts the next `log_NNN.csv`. Press it
  again after a false start; the earlier file is kept. A log keeps recording until power is
  cut, and at most about the last second is lost.
- **Calibrate IMU...**: a wizard. Hold the aircraft level and still, then nose up (about
  30–45°, wings level), then type the IMU's position from the CG in cm (x forward, y toward the
  left wing, z up). The logger averages the raw IMU over 60 rows (3 s) per pose and saves both
  poses and the offset to the next `cal_NNN.txt`. The dashboard works out the mount rotation
  ([IMU mounting calibration](../records/imu-mounting-calibration.md)).
- **Turn WiFi off...**: after a confirmation, turns the logger's WiFi off to save power, until
  it is power-cycled. A recording log carries on. Only this button turns WiFi off: if the
  laptop drops out of range or the dashboard closes, WiFi stays on and the dashboard
  reconnects.

**Keep the pitot open but out of any draft for 2 s after connecting and after pressing Start
new log.** Live, the dashboard zeroes the airspeed when it connects (or on **A**); on replay it
zeroes from a log's first 2 s. Do not cover the pitot: that creates a pressure transient, not a
true zero ([Airspeed calibration](../records/airspeed-calibration.md)).

The bar shows whether a log is recording, whether the SD card is mounted, and which sensors were
set up at boot, from a status line the logger sends every second. The sensor flags are not
re-checked after boot, and the airspeed flag is set even when the MS4525DO did not answer. If WiFi cannot start at boot, the logger starts a
log on its own, since nothing else could (`LOG_IF_WIFI_FAILS` in `main.c`).

The link is text lines over TCP port 3333 at 192.168.4.1. The logger sends every CSV row, plus
lines starting with `#` (status, replies and errors). The commands are listed in
`main/wifilink.h`.

## Sensors and logging

The logger records raw values and the ground station calibrates them
([Raw logging](../records/raw-logging.md), which also lists the columns).

The IMU keeps the original 104 Hz, ±2 g and 250 °/s settings. The BME680 uses 1x oversampling,
filter coefficient 3 and no gas heater. Its readings are non-blocking: each row reports the
measurement started on the previous loop.

The logger has a nominal 50 ms period. Actual throughput depends on sensor and SD I/O latency.
Missing or failed sensor readings are written as `nan`. Console output contains CSV rows plus
ESP-IDF diagnostic messages.

SD files are named `log_001.csv` through `log_999.csv` and are synced approximately once a
second. If all filenames are used, a new log cannot start; existing files are kept. Mount
failures never trigger formatting, and the mount is retried when a log is started. A write or
sync failure stops that log, the laptop is told, and console output continues.

`cal_NNN.txt` files are `key,values` lines: the time and the log that was recording, then for
each pose (`level`, `pitch`) the sample count and the means and standard deviations of the raw
accelerometer (g) and gyro (°/s) axes, and `r_imu_from_cg_cm`.

## Build

In VS Code, the ESP-IDF extension only builds a folder that is open in the window, so open
[`blackbox.code-workspace`](../blackbox.code-workspace) with **File > Open Workspace from
File**. It opens `penn-air` first, so agents still start at the workspace root, and adds
`firmware` beside it. Run **ESP-IDF: Pick a Workspace Folder** and choose `firmware` once, then
**ESP-IDF: Build Your Project** (Ctrl+E, then B on Windows).

Keep installation paths and serial ports in personal VS Code **User** settings, not this
repository's `.vscode/settings.json`. The ESP-IDF extension inherits `idf.currentSetup` and
`idf.port` from there. Choose the ESP32's port when flashing; the SiK radio has a separate port.
ESP-IDF's setup and port commands may write a new folder override, which takes precedence over
User settings.

Windows and macOS each build into their own local `build/` directory. It and the generated
`sdkconfig` / `sdkconfig.old` files are ignored by git. Share the source and
`sdkconfig.defaults`; keep SDK installation paths, serial ports and build output on each
computer. Use the same ESP-IDF version and target on both computers, and put configuration
changes intended for everyone in `sdkconfig.defaults`.

In an activated ESP-IDF 6.1 terminal, from `firmware/`, select the target once:

```text
idf.py set-target esp32
idf.py build
```

`sdkconfig.defaults` supplies the target and a 1 kHz FreeRTOS tick for the 50 ms logging
period. An existing `sdkconfig` takes precedence over defaults; check these settings when
reusing an older build. Building needs no sensor-library downloads because the Bosch source is
local.
