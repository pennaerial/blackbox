# Telemetry radio

The SiK telemetry radio link is written but not in use: `ENABLE_RADIO` is 0 in
`firmware/main/main.c` and the radio's TX and RX pins are unassigned (`GPIO_NUM_NC`) in
`firmware/main/pins.h`, so no row goes over the radio. The field link is
[WiFi](field-wifi-link.md).

## How

`wireless.c` was written in commit `7bff148` and called from `main.c` in `114be8d`;
`55c5cf3` added `ENABLE_RADIO` and set it to 0, and `eeb5599` unassigned the pins, which had
been on flash pins. `firmware/main/wireless.c` sends each CSV
row on UART1 at 57600 baud, 8N1 with no flow control, in the radio's transparent serial mode. It
keeps one pending line, so a newer row replaces one not yet sent, and lines are limited to 219
bytes. It does not configure or pair the radios.

On the laptop, `uv run radio_settings.py` in `ground_station/` reads a radio's settings without
Mission Planner, and `uv run dashboard.py COM7 --baud 57600` reads rows through the ground radio.

To use it: assign the two pins in `pins.h` (never GPIO6–11, which drive the ESP32's flash) and
set `ENABLE_RADIO` to 1. The baud must match the radio's serial speed, not its air speed.
