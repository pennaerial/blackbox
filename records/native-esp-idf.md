# Native ESP-IDF firmware

The logger runs native ESP-IDF 6.1 C on the original ESP32 (`CONFIG_IDF_TARGET="esp32"` in
[`firmware/sdkconfig.defaults`](../firmware/sdkconfig.defaults)), with no Arduino or Adafruit
dependency. Bosch's unmodified BME68x C driver, in `firmware/components/bme68x/`, supplies the
BME680 compensation.

## How

The Arduino logger's C++ modules were converted in commit `8d2580d` to ESP-IDF I2C,
SD-over-SPI/FATFS, FreeRTOS timing and an `app_main()` entry point. Pin numbers, sensor
settings, airspeed calculations and CSV columns were kept. Two behaviours changed on purpose:
altitude uses the same pressure sample as its CSV row, and SD logging stops on a write error or
when every filename is used, instead of overwriting an existing log.

The target moved between the ESP32-C6 and the ESP32 while the power module was being bench
tested, from `f688465` to `eeb5599`, and has been the ESP32 since `eeb5599`. The ADC channels and
the ADC calibration scheme moved with it
([Battery power calibration](battery-power-calibration.md)).

## Verified

The logs from the [2026-11-21 flight test](../testing/flight/2026-11-21/post-flight.md) carry
the raw-logging header written by `firmware/main/sdcard.c`, so firmware from `bde050b` or later
wrote them, and none of them has a `nan` in any sensor column: in flight, on the hardware that
recorded them, every sensor and the power module ADC returned readings and the SD card stored
them. That is not the same as every reading being right — the post-flight write-up lists the
anomalies. Which board and wiring that was is not recorded in the logs. Whether the current
source builds was not re-checked when this record was written.

## Downstream dependencies

Changing the target chip changes the ADC channel mapping and eFuse calibration scheme, so the
battery calibration has to be re-measured, and every GPIO in `firmware/main/pins.h` re-checked.
