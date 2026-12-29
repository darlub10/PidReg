# Copilot instructions for PidReg (ESP-IDF project)

Short, actionable guide to help coding agents be productive in this repository.

## Big picture
- ESP-IDF project (`PidReg`) targeting `esp32c6` on ESP-IDF `v6.1.1`.
- Sources live under layered directories in `main/` (all added to `INCLUDE_DIRS` in `main/CMakeLists.txt`, so `#include "x.h"` works without path prefixes):
  - `main/main.c` — composition root / startup order and FreeRTOS task creation.
  - `main/app/` — application services: `temp_reg` (state machine `IDLE -> RUNNING -> FAULT`, PWM glue), `config_store` (RAM cache + sole NVS writer for config), `app_wdg` (application watchdog), `pid_log` (float telemetry ring buffer).
  - `main/domain/` — pure, host-testable logic: `pid_controller`, `pid_autotune`, `profile_engine`, `regulation_types`.
  - `main/hal/` — hardware seams: `hal_temp_sensor`, `hal_display`.
  - `main/drivers/` — device drivers: `MAX6675_TempSensor`, `temp_measurement`, `SH1106_oledDriver`, `EC11_EncoderDriver`, `relay_control`, `led_control`.
  - `main/platform/` — ESP-IDF infrastructure: `nvm_param`, `wifi` (AP/STA modes + `wifi_cfg` NVS namespace), `http_serv` (server + URI registration), `log_ws` (WebSocket `/log` telemetry), `utils_stack`.
  - `main/presentation/` — UI layer: `web_pages`, `api_handlers`, `app_menu`, `app_display`.
- Companion host tool: `scripts/pid_ws_logger_gui.py` (NiceGUI WebSocket logger, FOPDT identification, tuning preview, autotune panel).
- Host tests live in `tests/host/` (Unity C tests for `domain/` and `config_store`, `/status` JSON validator, and PID math smoke test).

## Build, flash, and test
- Build system uses `MINIMAL_BUILD ON` in root `CMakeLists.txt`. Declare component deps via `PRIV_REQUIRES` in `main/CMakeLists.txt` (and external components in `main/idf_component.yml`).
- `main/CMakeLists.txt` enables `-Werror=unused-variable -Werror=unused-but-set-variable` on the `main` component.
- Typical local workflow:
  - Configure: `idf.py menuconfig` (`sdkconfig` is git-ignored; defaults live in `sdkconfig.defaults` and `main/Kconfig.projbuild`).
  - Build: `idf.py build`
  - Flash + monitor: `idf.py -p <PORT> flash monitor`
- Local Wi-Fi build defaults can be set in `.env` (git-ignored; copy from `.env.example`). Never commit real credentials.
- `managed_components/` is git-ignored and restored by ESP-IDF from `dependencies.lock`.

## Project conventions & safety rules
- **Configuration ownership**: read/write persisted regulation settings through `config_store` (never open NVS directly from HTTP/menu handlers).
- **Regulation safety**: sensor validity is checked via `temp_measurement_get_snapshot()`. A missing/stale/faulty sensor must refuse start and latch `FAULT` (relay OFF, fault persisted to NVS) until explicitly cleared via `POST /off`.
- **Networking**: use `wifi_netif()` from `main/platform/wifi.h` for the active interface instead of assuming `WIFI_AP_IF`.
- **HTTP server**: register URIs in `main/platform/http_serv.c` and implement handlers in `main/presentation/api_handlers.c` / HTML in `main/presentation/web_pages.c`. Stream large responses in chunks via `SEND_CHUNK(req, ...)`.
- **JSON**: uses `espressif/cjson` (`cJSON`). Follow the wire contract in `docs/API_SCHEMA.md` (and keep `tests/host/validate_status_json.py` passing).
- **Docs**: `README.md` stays at root; reference docs (`API_SCHEMA.md`, `PINOUT.md`, `PRD.md`, `AI_CODING_GUIDE.md`) live in `docs/`.
- **Code style**: follow `.clang-format` and `docs/AI_CODING_GUIDE.md` (4 spaces, Allman braces, 100-char line limit).
