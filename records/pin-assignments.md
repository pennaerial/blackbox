# Pin assignments

Every GPIO the logger uses is set in [`firmware/main/pins.h`](../firmware/main/pins.h), for the
perfboard build on the ESP32, and is changed there only.

## How

The pins were moved into `pins.h` in commit `02980b4` and set for the perfboard by
`71ef4ff` (SD), `55c5cf3` and `eeb5599` (I2C), `58aa9a1` and `4a056c0` (power), and `eeb5599`
(radio left unassigned). Two constraints fix the choices:

- **Power on ADC1 (GPIO32–39).** WiFi uses ADC2, so ADC2 pins cannot be read while the field
  link is up. Voltage is GPIO36 (VP) and current GPIO39 (VN), both input-only.
- **Never GPIO6–11**, which drive the ESP32's flash.

SD MISO is on GPIO34, which is input-only with no internal pull-up.

The I2C bus (BME680, MS4525DO, LSM6DSO) runs at 400 kHz and the SD card over SPI at up to
4 MHz, matching the updated Arduino logger. If a sensor is unreliable, drop the I2C devices back
to 100 kHz.

The committed flight logs have values in every sensor column ([Native ESP-IDF
firmware](native-esp-idf.md)), so the wiring they were recorded with worked for every sensor and
the SD card. The logs do not record which wiring that was.

## Downstream dependencies

A change to the perfboard's wiring means changing `pins.h` and re-checking the logger on the
bench before it flies.
