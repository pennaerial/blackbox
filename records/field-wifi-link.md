# Field WiFi link

At the field the logger is set up over its own WiFi network. It does not log at power-on: the
laptop starts each log, runs the IMU mounting calibration, and turns WiFi off before flight.

## How

Added in commit `4402587`. The logger runs an access point named `blackbox` on channel 6 and
serves one laptop at a time over TCP port 3333 at 192.168.4.1; the laptop runs
`uv run dashboard.py --wifi`. The commands and the password are in
[`firmware/main/wifilink.h`](../firmware/main/wifilink.h), and the field procedure is in the
[firmware guide](../firmware/README.md#field-setup-over-wifi).

Only the dashboard's **Turn WiFi off...** turns WiFi off, until the next power cycle; a laptop
dropping out of range leaves it on so the dashboard can reconnect. If WiFi cannot start at boot,
the logger starts a log on its own, since nothing else could.

## Downstream dependencies

The SSID and port are also set in `ground_station/dashboard.py` (`WIFI_SSID`, `WIFI_PORT`);
changing them in `wifilink.h` means changing them there too.
