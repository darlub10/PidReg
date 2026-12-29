# Host tests — `pid_controller`

Unity-framework unit tests for `main/domain/pid_controller.c` (Unity core is
vendored in `tests/unity/`, see `tests/README.md`). The controller is pure
C (only `<stdint.h>`/`<stdbool.h>`/`<math.h>`), so it compiles and runs
with any host C compiler — no ESP-IDF needed. Unity prints one
`file:line:test:PASS/FAIL` line per test plus a summary, and the binary
exits non-zero if any check fails.

Run all commands from the **repository root** (`PidReg/`).

## Linux / macOS

```sh
# gcc
gcc -std=c99 -Wall -Wextra -Imain/domain -Itests/unity \
    tests/host/test_pid_controller.c main/domain/pid_controller.c tests/unity/unity.c \
    -o tests/host/test_pid_controller -lm
./tests/host/test_pid_controller

# clang
clang -std=c99 -Wall -Wextra -Imain/domain -Itests/unity \
    tests/host/test_pid_controller.c main/domain/pid_controller.c tests/unity/unity.c \
    -o tests/host/test_pid_controller -lm
./tests/host/test_pid_controller
```

## Windows (PowerShell, MinGW-w64 gcc or clang on PATH)

```powershell
# gcc (MinGW-w64)
gcc -std=c99 -Wall -Wextra -Imain\domain -Itests\unity tests\host\test_pid_controller.c main\domain\pid_controller.c tests\unity\unity.c -o tests\host\test_pid_controller.exe -lm
.\tests\host\test_pid_controller.exe

# clang
clang -std=c99 -Wall -Wextra -Imain\domain -Itests\unity tests\host\test_pid_controller.c main\domain\pid_controller.c tests\unity\unity.c -o tests\host\test_pid_controller.exe -lm
.\tests\host\test_pid_controller.exe
```

Profile/PWM tests (`test_profile_engine.c`, module `main/domain/profile_engine.c`)
use the same pattern — Linux/macOS:

```sh
gcc -std=c99 -Wall -Wextra -Imain/domain -Itests/unity \
    tests/host/test_profile_engine.c main/domain/profile_engine.c tests/unity/unity.c \
    -o tests/host/test_profile_engine -lm
./tests/host/test_profile_engine
```

Windows PowerShell (MinGW-w64): same with backslashes and `.exe` suffix.
Expected: `13 Tests 0 Failures 0 Ignored` / `OK`, exit code `0`.

`config_store` tests (`test_config_store_legacy.c`, `test_config_store_blob.c`,
`test_config_store_blob_invalid.c`) compile the real `main/app/config_store.c`
against host stub headers (`tests/host/stubs/`: esp_err/esp_log/FreeRTOS) and
an in-memory fake NVS (`tests/host/fakes/fake_nvm_param.c`). Because
`config_store_init()` is one-shot per process, each load scenario (empty
store defaults, blob wins, invalid blob falls back to legacy per-key values)
is its own binary:

```sh
STUBS="-Itests/host/stubs -Imain/app -Imain/domain -Imain/platform -Itests/unity -Itests/host/fakes"
gcc -std=c99 -Wall -Wextra $STUBS -c main/app/config_store.c -o /tmp/config_store.o
gcc -std=c99 -Wall -Wextra $STUBS -c tests/host/fakes/fake_nvm_param.c -o /tmp/fake_nvm_param.o
gcc -std=c99 -Wall -Wextra $STUBS -c tests/host/fakes/fake_freertos.c -o /tmp/fake_freertos.o
for t in legacy blob blob_invalid; do
  gcc -std=c99 -Wall -Wextra $STUBS tests/host/test_config_store_$t.c \
      /tmp/config_store.o main/domain/profile_engine.c /tmp/fake_nvm_param.o \
      /tmp/fake_freertos.o tests/unity/unity.c -o /tmp/test_config_store_$t -lm
  /tmp/test_config_store_$t
done
```

Expected: `8 Tests` (legacy) / `1 Test` (blob) / `1 Test` (blob_invalid), all
`OK`, exit code `0`.

Notes:

- `-Imain/domain` and `-Itests/unity` let the test include
  `pid_controller.h` from `main/domain/` and `unity.h` from the vendored
  framework; keep `-lm` after the
  source files on Linux/macOS.
- Expected output ends with `9 Tests 0 Failures 0 Ignored` / `OK` and exit
  code `0`; any failed check prints `FAIL: ...` and the exit code is `1`.

## Code coverage (gcov)

Any gcc/clang build can measure line/branch coverage of the module under
test with `--coverage` (gcov ships with gcc; MinGW-w64 includes it too).
This machine's PATH has no host gcc, so coverage is normally produced by
the GitHub Actions `host` job, which uploads the annotated `.gcov` files
(`coverage-gcov` artifact), prints summary percentages into the job log,
and renders an HTML report with gcovr (`coverage-html` artifact —
download `coverage.html` from the run's Artifacts section and open it in
a browser). To produce coverage locally (Linux/macOS/MinGW):

```sh
mkdir -p build/host-cov
gcc -std=c99 -Wall -Wextra --coverage -Imain/domain -Itests/unity \
    -c main/domain/pid_controller.c -o build/host-cov/pid_controller.o
gcc -std=c99 -Wall -Wextra --coverage -Imain/domain -Itests/unity \
    -c main/domain/profile_engine.c -o build/host-cov/profile_engine.o
gcc -std=c99 -Wall -Wextra --coverage -Itests/unity \
    -c tests/unity/unity.c -o build/host-cov/unity.o
gcc -std=c99 -Wall -Wextra --coverage -Imain/domain -Itests/unity \
    -c tests/host/test_pid_controller.c -o build/host-cov/test_pid_controller.o
gcc -std=c99 -Wall -Wextra --coverage -Imain/domain -Itests/unity \
    -c tests/host/test_profile_engine.c -o build/host-cov/test_profile_engine.o
gcc --coverage build/host-cov/pid_controller.o build/host-cov/unity.o \
    build/host-cov/test_pid_controller.o -o build/host-cov/test_pid_controller -lm
gcc --coverage build/host-cov/profile_engine.o build/host-cov/unity.o \
    build/host-cov/test_profile_engine.o -o build/host-cov/test_profile_engine -lm
./build/host-cov/test_pid_controller
./build/host-cov/test_profile_engine
gcov -b build/host-cov/pid_controller.o   # summary + annotated .gcov
gcov -b build/host-cov/profile_engine.o

# Optional HTML report (pip install gcovr):
gcovr --object-directory build/host-cov --root . \
  --filter 'main/domain/pid_controller\.c' --filter 'main/domain/profile_engine\.c' \
  --html-details coverage.html --print-summary
xdg-open coverage.html   # or: start coverage.html  (Windows)
```

`gcov` prints lines/branches/functions executed (%) and writes annotated
`.gcov` files (`#####` = never executed) in the current directory.
Delete `build/host-cov/` afterwards (it is covered by the `build/` entry
in `.gitignore`).

## What is covered

`test_pid_controller.c` checks: defaults after `pid_controller_init()`;
first call is P-only and clamped; proportional action; integral
accumulation over ticks with `Ki > 0`; anti-windup by conditional
integration (with a huge persistent error the output saturates at
`outMax` and the I-term reported by `pid_controller_get_components()`
does not keep growing while saturated — and an integral legitimately
built up before saturation freezes instead of winding up further);
derivative-on-measurement (a setpoint step with a constant measured
value gives `D == 0`, while a rising measured value gives `D < 0` for
`Kd > 0`); invalid gains (negative, `> 1000`, `NaN`, infinite) are
ignored as a whole update while boundary values `0`/`1000` are accepted;
`pid_controller_reset()` clears integral/derivative state (the next call
is P-only again); and invalid `dt <= 0` returns `0.0f`.
`test_profile_engine.c` checks: sanitise normalisation/clamping and
zero-duration disabling; total time counting enabled points only;
interpolation at segment starts/midpoints/exact boundaries, disabled
segments consuming no time, beyond-end hold, no-enabled fallback;
PWM duty edge clamping (step fallback included) and the active window
incl. 32-bit ms wrap.

## `/status` JSON validation — `validate_status_json.py`

Stdlib-only Python validator for `GET /status` responses (schema in
`docs/API_SCHEMA.md` §1). It checks required fields, JSON types and ranges
(`measured`/`target` number-or-null, `sensor_error` boolean, `error_code`
integer, `pwm_duty` 0–100, `system_error` string-or-null, `regulating`
integer 0/1 as emitted by the firmware, …) and exits non-zero with one
message per problem. Whether the temperatures are `null` depends on sensor
validity/regulation state, so that is deliberately not enforced.

Run from the repository root:

```sh
# Validate the bundled fixture (valid, regulating example)
python3 tests/host/validate_status_json.py tests/host/status_sample.json

# Validate a saved response from a device
curl -s http://192.168.4.1/status > status.json
python3 tests/host/validate_status_json.py status.json

# Or pipe straight from the device (no argument / "-" reads stdin)
curl -s http://192.168.4.1/status | python3 tests/host/validate_status_json.py
```

On Windows PowerShell use `py tests\host\validate_status_json.py tests\host\status_sample.json`.
Expected output: `OK: ... is a valid /status response` and exit code `0`.

## PID math smoke test — `test_pid_smoke.py` (optional, local only)

`scripts/pid_ws_logger_gui.py` lazy-imports `nicegui` and `websockets`, so
importing it for unit tests only requires `numpy` and `pandas`. The
unittest smoke test exercises `ThermalProcess.step`, `PIDController`
clamping/integral-zone/derivative-filter behavior, 1% PWM quantization and
`calculate_pid_tuning` without writing files or launching the UI.
The CI `host` job installs `numpy`/`pandas` and runs it; locally, when
they are missing every test is skipped (exit code still `0`).

```sh
python -m pip install -r scripts/requirements.txt   # provides numpy/pandas
python3 -m unittest discover -s tests/host -p "test_pid_smoke.py" -v
```
