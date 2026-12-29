# Pinout (ESP32-C6) — PidReg

This file lists the GPIO connections used by the project for display and temperature sensors (defaults from `Kconfig`). Use these as the reference when wiring your board. It matches the GPIO table in `README.md` and the defaults in `main/Kconfig.projbuild`.

## OLED Display (SH1106) — I2C
- SDA: GPIO 6
- SCL: GPIO 7
- VCC: 3.3V
- GND: GND

Notes:
- I2C address typically `0x3C` for 128x64 modules.
- Configure pins via Kconfig if you need different assignments (`OLED_I2C_SDA_GPIO`, `OLED_I2C_SCL_GPIO`).

## MAX6675 (SPI) — required
- SCK: GPIO 18
- MISO (SO): GPIO 19
- MOSI (not used by MAX6675): GPIO 20
- CS: GPIO 5

Notes:
- The MAX6675 is the **only** supported temperature sensor and is **required**: the driver is always compiled in (`CONFIG_TEMP_SENSOR_MAX6675` is a promptless Kconfig option forced to `y` — there is no menuconfig switch to disable it, and regulation refuses to run without a valid sensor snapshot).
- Configure pins via Kconfig (`MAX6675_PIN_SCK`, `MAX6675_PIN_MISO`, `MAX6675_PIN_CS`, `MAX6675_PIN_MOSI`).

## EC11 Rotary Encoder (depends on `OLED_ENABLE`)
- PSH (push button): GPIO 1
- TRA (quadrature A): GPIO 2
- TRB (quadrature B): GPIO 3

Notes:
- Configure pins via Kconfig (`EC11_PIN_PSH`, `EC11_PIN_TRA`, `EC11_PIN_TRB`; defaults above).

## Other GPIOs (related)
- WS2812 RGB LED data: GPIO 8
- PWM LED: GPIO 10
- Relay control: GPIO 11

## Hardware cautions
- Avoid USB data pins: GPIO 12 (USB D-), GPIO 13 (USB D+) — they are reserved.
- Avoid strapping pins that may affect boot: GPIO 0, GPIO 8, GPIO 9 if possible. (GPIO 8 is the on-board WS2812 LED on many ESP32-C6 devkits; keep its boot-level implications in mind.)

If you change pins, update the corresponding Kconfig options (see `main/Kconfig.projbuild`) or adjust the defines in the driver headers.
