# Product Requirements Document (PRD) — PidReg

**Target Platform**: ESP32-C6 (ESP-IDF `v6.1.1`, CMake `MINIMAL_BUILD`)  
**License**: MIT  
**Last Updated**: December 2026

## 1. Overview

**PidReg** is an ESP32-C6 temperature regulation controller designed for heating/curing ovens driven by a relay or zero-crossing SSR. It provides closed-loop PID control, multi-point temperature profiling, on-device relay-feedback autotuning, a built-in web UI and REST/WebSocket API, optional OLED/encoder local control, and a companion Python calibration tool.

Normative wire-format details live in [API_SCHEMA.md](API_SCHEMA.md); default wiring lives in [PINOUT.md](PINOUT.md).

## 2. Core Features

### 2.1 Temperature Sensing
- **Sensor**: MAX6675 K-type thermocouple over SPI (0–1023.75 °C, 0.25 °C resolution, open-circuit detection).
- **Filtering & validity**: background task (`temp_measurement`) applies EMA filtering and exposes a thread-safe `temp_snapshot_t`.
- **Fault hysteresis**: a reading becomes invalid after `3` consecutive failures (`TEMP_SENSOR_FAILURES_BEFORE_INVALID`) or when the last success exceeds `3000 ms` (`TEMP_SENSOR_VALID_MAX_AGE_MS`).

### 2.2 Control & Profiling
- **PID controller** (`main/domain/pid_controller.c`):
  - Floating-point P/I/D with derivative-on-measurement and configurable derivative low-pass time constant (`deriv_tau_s`).
  - Anti-windup via conditional integration and configurable `integral_zone_c` (default `15.0 °C`).
- **On-device autotune** (`main/domain/pid_autotune.c`):
  - Åström–Hägglund relay-feedback oscillation around `target_c ± hysteresis_c`.
  - Computes `Ku` and `Pu` over 3–8 steady cycles and derives PID gains using **Tyreus–Luyben** (default, low overshoot) or **No-Overshoot Ziegler–Nichols**.
  - Enforces safety cutoff (`max_temp_c`) and timeout (`max_duration_sec`).
- **Operating modes**:
  - **Point mode (`0`)**: single target temperature and duration.
  - **Curve mode (`1`)**: up to `10` linear segments (`MAX_POINTS`) with whole-degree endpoints (`-50..1000 °C`).
  - Optional `soak_wait` gating.
- **Time-proportional PWM**:
  - Configurable cycle period (`2..3600 s`, default `10 s`).
  - Fixed `1%` resolution driven by a `20 ms` timer (one full 50 Hz mains cycle at minimum `2 s` period).

### 2.3 Safety & Fault Handling
- **State machine**: `IDLE -> RUNNING -> FAULT` (`main/app/temp_reg.c`).
- Invalid sensor snapshot refuses `POST /on` and latches `SENSOR_FAULT` mid-run (relay OFF immediately, error persisted to NVS until cleared via `POST /off`).
- Configurable hard temperature cutoff (`max_temp_c`, default `150.0 °C`).
- Application watchdog (`main/app/app_wdg.c`) forces relay OFF and records a fault if a monitored task stalls.
- Mutating endpoints (`POST /on`, `POST /off`, etc.) are POST-only to prevent unintended activation by prefetches or crawlers.

### 2.4 Persistence
- `main/app/config_store.c` owns the RAM configuration cache and persists settings to NVS as a single versioned blob (`cfg_blob` v2, magic `PCRG`), with fallback to legacy per-key entries.
- Wi-Fi credentials and mode are stored separately in the `wifi_cfg` NVS namespace so they survive firmware updates.
- Optional build-time Wi-Fi defaults can be supplied via a local git-ignored `.env` file (see `.env.example`).

### 2.5 Connectivity & UI
- **Wi-Fi** (`main/platform/wifi.c`): AP mode by default or router STA mode with retry/backoff and AP fallback. Configured via `/wifi` web page.
- **Web UI**: `/` (status & control), `/config` (profile, PID, safety), `/wifi` (mode & credentials).
- **REST & WebSocket API**: see [API_SCHEMA.md](API_SCHEMA.md) for `/status`, `/profile`, `/on`, `/off`, `/set`, `/save`, `/point`, `/mode`, `/pid`, `/step_test`, `/autotune`, `/wifi`, and WebSocket `/log`.
- **Optional local hardware UI**: SH1106 128×64 I2C OLED display, EC11 quadrature rotary encoder menu (`app_menu`), WS2812 RGB status LED, and PWM indicator LED.
- **Security note**: the HTTP/WebSocket interface has no application-level authentication or TLS. Use STA mode only on a trusted network.

## 3. Companion Host Tool

`scripts/pid_ws_logger_gui.py` (documented in `scripts/pid_ws_logger.md`) provides:
- Live ECharts telemetry view over `/log` WebSocket with zoom/pan and PWM overlay.
- CSV capture (`temp_samples.csv` and `step_response.csv`).
- Built-in FOPDT system identification and closed-loop step/profile previews.
- On-device autotune controls and NVS gain saving.

## 4. Architecture

Layered layout under `main/`:
- `app/`: `temp_reg`, `config_store`, `app_wdg`, `pid_log`
- `domain/`: `pid_controller`, `pid_autotune`, `profile_engine`, `regulation_types` (pure C, host-testable)
- `hal/`: `hal_temp_sensor`, `hal_display`
- `drivers/`: `MAX6675_TempSensor`, `temp_measurement`, `SH1106_oledDriver`, `EC11_EncoderDriver`, `relay_control`, `led_control`
- `platform/`: `wifi`, `http_serv`, `log_ws`, `nvm_param`, `utils_stack`
- `presentation/`: `web_pages`, `api_handlers`, `app_menu`, `app_display`

## 5. Requirements

### Functional (`FR`)
- **FR-1**: Read MAX6675 K-type thermocouple over SPI with open-circuit detection and EMA filtering.
- **FR-2**: Support both **Point** (`mode=0`) and **Curve** (`mode=1`, up to 10 linear segments) temperature profiles.
- **FR-3**: Execute floating-point PID with derivative-on-measurement, optional `deriv_tau_s` filter, conditional integration, and `integral_zone_c`.
- **FR-4**: Drive heater output via time-proportional PWM (`2..3600 s` cycle, fixed `1%` resolution on a `20 ms` timer).
- **FR-5**: Provide on-device Åström–Hägglund relay-feedback autotuning (Tyreus–Luyben and No-Overshoot rules).
- **FR-6**: Persist regulation settings in NVS (`cfg_blob` v2) and Wi-Fi settings separately (`wifi_cfg`).
- **FR-7**: Operate in Wi-Fi AP mode by default or STA mode with retry/backoff and AP fallback.
- **FR-8**: Expose the web UI (`/`, `/config`, `/wifi`), REST API, and WebSocket `/log` stream per [API_SCHEMA.md](API_SCHEMA.md).
- **FR-9**: Support optional local UI (SH1106 OLED + EC11 encoder menu, WS2812 RGB + PWM indicator LEDs).

### Safety (`SR`)
- **SR-1**: Refuse `POST /on` when the sensor snapshot is invalid or the active profile is empty.
- **SR-2**: Latch `SENSOR_FAULT` if reading fails (`>= 3` consecutive failures or age `>= 3000 ms`) while running: relay OFF immediately, fault persisted to NVS until cleared by `POST /off`.
- **SR-3**: Never auto-resume heating after a fault or reboot.
- **SR-4**: Enforce hard temperature cutoff (`max_temp_c`, default `150.0 °C`) during regulation, step test, and autotune.
- **SR-5**: Force relay OFF and persist a fault if the application watchdog detects a stalled task.
- **SR-6**: All state-changing HTTP endpoints must use `POST` (never `GET`).
- **SR-7**: Never expose router Wi-Fi passwords on the OLED display or commit `.env` credentials.

### Non-Functional (`NFR`)
- **NFR-1**: Pure control logic in `main/domain/` must remain free of ESP-IDF/FreeRTOS dependencies and host-testable with Unity.
- **NFR-2**: `GET /status` must never emit `NaN`/`Infinity`; invalid temperatures serialize as `null` and pass `tests/host/validate_status_json.py`.
- **NFR-3**: Firmware must build cleanly for `esp32c6` on ESP-IDF `v6.1.1` with `-Werror=unused-variable -Werror=unused-but-set-variable`.
- **NFR-4**: Code style follows `.clang-format` and [AI_CODING_GUIDE.md](AI_CODING_GUIDE.md).

## 6. Verification & CI

- **Host tests** (`tests/host/`): Unity unit tests for `pid_controller`, `profile_engine`, and `config_store` (legacy/blob/invalid-blob), `/status` JSON schema validator (`validate_status_json.py`), and PID math smoke test (`test_pid_smoke.py`).
- **CI** (`.github/workflows/build.yml`): runs host tests with gcov/gcovr coverage, validates `/status` fixture, runs the Python smoke test, and builds `esp32c6` firmware on ESP-IDF `v6.1.1`.
- **Coding conventions**: `.clang-format` and [AI_CODING_GUIDE.md](AI_CODING_GUIDE.md).

## 7. Out of Scope / Known Limitations

- No HTTP/WebSocket authentication or TLS.
- No OTA firmware updates.
- MAX6675 is the only supported temperature sensor.
