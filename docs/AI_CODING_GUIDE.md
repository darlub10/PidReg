# AI Coding Guide — PidReg

Concise rules for humans and AI coding agents editing firmware in this repo.

## Scope
- Target: `esp32c6` on ESP-IDF `v6.1.1` (firmware under `main/`).
- Only edit files needed for the task; keep pure logic in `main/domain/` host-testable (no ESP-IDF/FreeRTOS includes).
- Reference specs: [PRD.md](PRD.md) (requirements/safety invariants), [API_SCHEMA.md](API_SCHEMA.md) (wire format), [PINOUT.md](PINOUT.md) (wiring).

## Formatting
Formatting is owned by [.clang-format](../.clang-format) — do not hand-maintain duplicate style rules here. Run it on modified files under `main/`:

```powershell
Get-ChildItem -Recurse main -Include *.c,*.h | ForEach-Object { clang-format -i -style=file $_.FullName }
```

On Windows with `esp-clang` installed, `clang-format.exe` lives under `C:\Espressif\tools\esp-clang\*\esp-clang\bin\clang-format.exe`.

## Conventions (not enforced by `clang-format`)
- **Naming**: `snake_case` for functions/variables, `UPPER_CASE` for macros/config constants.
- **Includes**: C standard -> FreeRTOS -> ESP-IDF -> project headers.
- **Encapsulation**: expose only the public API in `.h`; keep module state and helpers `static` in `.c`.
- **Include guards**: standard `#ifndef FOO_H` / `#define FOO_H` / `#endif /* FOO_H */`.
- **MISRA-friendly habits**:
  - Explicit `NULL` comparisons (`ptr == NULL`, `ptr != NULL`) instead of implicit pointer truthiness.
  - Braces around every `if`/`else`/`for`/`while` body (also enforced by `InsertBraces: true`).
  - Use named constants instead of magic numbers, and `U` suffixes on unsigned literals.
  - Cast intentionally ignored return values with `(void)`.
  - Avoid unused variables/fields (`-Werror=unused-variable -Werror=unused-but-set-variable` is enabled on `main/`).
- **Documentation**:
  - Short `@file` / `@brief` Doxygen header on `.h` and `.c` files.
  - Brief `@brief` / `@return` comments on public APIs — keep them factual, no multi-paragraph essays.
- **Safety & runtime**:
  - Check `esp_err_t`, log with `ESP_LOG*`, and prefer safe defaults (relay OFF).
  - Read/write persisted regulation settings through `config_store` (never bypass to NVS).
  - Check sensor validity via `temp_measurement_get_snapshot()` before control decisions.
  - Keep blocking work out of high-priority tasks; use `vTaskDelay` / `vTaskDelayUntil`.

## Verification checklist
1. Format touched `main/**/*.{c,h}` with `clang-format -i -style=file`.
2. Build cleanly: `idf.py build` (0 warnings/errors).
3. Run host tests (`tests/host/`) when touching `main/domain/`, `config_store`, or `/status`.
4. Smoke-test on hardware when changing regulation, sensor, Wi-Fi, or driver code.
