# Tests

Host-side tests for PidReg. Everything here runs on a PC (gcc/clang +
Python) — no ESP-IDF, no hardware. Firmware builds (`idf.py build`) and
on-device checks are separate (see the hardware smoke checklist in the
root `README.md`).

## Layout

| Path | What |
|---|---|
| `tests/unity/` | Vendored Unity test framework core (`unity.c`, `unity.h`, `unity_internals.h`, `LICENSE.txt`) |
| `tests/host/test_pid_controller.c` | Unity unit tests for `main/domain/pid_controller.c` |
| `tests/host/test_profile_engine.c` | Unity unit tests for `main/domain/profile_engine.c` (profile interpolation/sanitise, PWM window) |
| `tests/host/test_config_store_legacy.c` | `config_store` defaults/validation/persist (fake NVS, empty store) |
| `tests/host/test_config_store_blob.c` | `config_store` blob load wins over legacy keys |
| `tests/host/test_config_store_blob_invalid.c` | `config_store` invalid blob falls back to legacy keys |
| `tests/host/stubs/`, `tests/host/fakes/` | Host stub headers (esp_err/esp_log/FreeRTOS) + in-memory fake NVM/FreeRTOS for `config_store` tests |
| `tests/host/validate_status_json.py` + `status_sample.json` | `/status` contract validator (also usable against a live device) |
| `tests/host/test_pid_smoke.py` | Optional smoke test for PID math in `scripts/pid_ws_logger_gui.py` (skips without numpy/pandas) |
| `tests/host/README.md` | Exact build/run commands + gcov coverage instructions |

## Framework

[Unity](https://github.com/ThrowTheSwitch/Unity) (the same framework
Espressif bundles in ESP-IDF's `components/unity`), vendored from
ESP-IDF v5.5.1 (`components/unity/unity/src/`) so the `host` CI job needs
no ESP-IDF checkout and no network download. Only the portable core files
are vendored — not Espressif's `unity_port_esp32.c` device port. License:
MIT, see `tests/unity/LICENSE.txt`. To upgrade: replace the three source
files with the same files from a newer ESP-IDF tree.

On PC, tests use `UNITY_BEGIN()` / `RUN_TEST(...)` / `UNITY_END()` with
per-test `setUp`/`tearDown` stubs; Espressif's `TEST_CASE` device runner
(`unity_test_runner.h`) is intentionally not used on the host.

## Quick start

```sh
# PID unit tests (Unity)
gcc -std=c99 -Wall -Wextra -Imain/domain -Itests/unity \
    tests/host/test_pid_controller.c main/domain/pid_controller.c tests/unity/unity.c \
    -o tests/host/test_pid_controller -lm
./tests/host/test_pid_controller

# Profile/PWM unit tests (Unity)
gcc -std=c99 -Wall -Wextra -Imain/domain -Itests/unity \
    tests/host/test_profile_engine.c main/domain/profile_engine.c tests/unity/unity.c \
    -o tests/host/test_profile_engine -lm
./tests/host/test_profile_engine

# /status contract validator
python3 tests/host/validate_status_json.py tests/host/status_sample.json
```

Windows PowerShell (MinGW-w64): same commands with backslashes and
`py` instead of `python3` — full variants in `tests/host/README.md`.

## Coverage

Line/branch coverage via gcc `--coverage` + `gcov` is described in
`tests/host/README.md`. The GitHub Actions `host` job builds both Unity
test binaries with coverage, prints gcov summaries into the job log,
uploads the annotated `.gcov` files (`coverage-gcov` artifact) and
renders an HTML report with gcovr (`coverage-html` artifact:
`coverage.html` — open in a browser via Actions → run → Artifacts).

## CI

`.github/workflows/build.yml` → `host` job (ubuntu): compiles+runs all
Unity test binaries (with coverage + HTML report), runs the `/status`
validator on the fixture, and runs the PID math smoke test after installing
numpy/pandas. The separate `firmware` job builds the ESP32-C6
firmware with ESP-IDF v6.1.1.
