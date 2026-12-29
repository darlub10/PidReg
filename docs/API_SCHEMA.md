# API Schemas and Examples for PidReg

This document contains formal JSON schemas and example requests/responses for the HTTP API exposed by PidReg. Use these schemas for client integration tests and API validation.

Field names below match the firmware exactly (`main/presentation/api_handlers.c`, `generate_status_json()` and the URI handlers). Older names (`measured_temp`, `requested_temp`, `elapsed_sec`, `/set_pid`, `/save_to_nvs`, `GET /start`/`/stop`) do not exist on the device.

## 1. /status (GET)

Description: Returns current regulation status (`application/json`, no-cache). Polled at 1 Hz by the bundled web UI.

The firmware always emits exactly these fields, in this order:

| Field | Type | Description |
|-------|------|-------------|
| `measured` | number (1 decimal) or `null` | Measured temperature °C from the sensor snapshot; `null` when there is no valid sample (NaN is never emitted as a JSON number) |
| `target` | number (1 decimal) or `null` | Requested (profile-interpolated) temperature °C; `null` when there is no active target |
| `elapsed` | integer ≥ 0 | Seconds since regulation start |
| `remaining` | integer ≥ 0 | Seconds remaining in the profile |
| `total` | integer ≥ 0 | Total profile duration in seconds |
| `pwm_duty` | integer 0–100 | Current time-proportional PWM duty (%) |
| `regulating` | integer 0 or 1 | `1` while regulation is active, else `0` (emitted as a number, **not** JSON `true`/`false`) |
| `session_id` | integer ≥ 0 | Regulation session counter; increments on each start |
| `mode` | integer 0 or 1 | Saved regulation mode: `0` = point, `1` = curve |
| `point_temp` | integer | Saved point-mode setpoint °C |
| `point_time` | integer ≥ 0 | Saved point-mode duration in minutes |
| `curve_temp` | integer | Start temperature °C of the first enabled curve point (`0` if none enabled) |
| `curve_time` | integer ≥ 0 | Sum of durations (minutes) of all enabled curve points |
| `sensor_error` | boolean | `true` when the sensor snapshot is invalid / a `SENSOR_FAULT` is latched |
| `system_error` | string or `null` | Latched fault string (currently `"SENSOR_FAULT"`) or `null` when healthy |
| `error_code` | integer | `0` = no error, `1` = `SENSOR_FAULT` |

**Legacy fields kept for compatibility:** `measured`, `target`, `elapsed`, `remaining`, `regulating`, `session_id`, `mode`, `point_temp`, `point_time`, `curve_temp`, `curve_time` are the fields the existing web UI consumes and are kept deliberately. `total`, `pwm_duty`, `sensor_error`, `system_error`, `error_code` are the additional PRD fields. Clients must treat `measured`/`target` as number-or-`null` and `system_error` as string-or-`null`.

Example Response (HTTP 200, regulating with a valid sensor):
```json
{
  "measured": 72.5,
  "target": 80.0,
  "elapsed": 120,
  "remaining": 480,
  "total": 600,
  "pwm_duty": 45,
  "regulating": 1,
  "session_id": 3,
  "mode": 1,
  "point_temp": 25,
  "point_time": 60,
  "curve_temp": 20,
  "curve_time": 90,
  "sensor_error": false,
  "system_error": null,
  "error_code": 0
}
```

Example fault response (sensor invalid, not regulating): `measured` and `target` are `null`, `regulating` is `0`, `pwm_duty` is `0`, `sensor_error` is `true`, `system_error` is `"SENSOR_FAULT"`, `error_code` is `1`.

JSON Schema (draft-07):
```json
{
  "$schema": "http://json-schema.org/draft-07/schema#",
  "type": "object",
  "properties": {
    "measured": {"type": ["number", "null"]},
    "target": {"type": ["number", "null"]},
    "elapsed": {"type": "integer", "minimum": 0},
    "remaining": {"type": "integer", "minimum": 0},
    "total": {"type": "integer", "minimum": 0},
    "pwm_duty": {"type": "integer", "minimum": 0, "maximum": 100},
    "regulating": {"type": "integer", "enum": [0, 1]},
    "session_id": {"type": "integer", "minimum": 0},
    "mode": {"type": "integer", "enum": [0, 1]},
    "point_temp": {"type": "integer"},
    "point_time": {"type": "integer", "minimum": 0},
    "curve_temp": {"type": "integer"},
    "curve_time": {"type": "integer", "minimum": 0},
    "sensor_error": {"type": "boolean"},
    "system_error": {"type": ["string", "null"]},
    "error_code": {"type": "integer"}
  },
  "required": ["measured","target","elapsed","remaining","total","pwm_duty","regulating","session_id","mode","point_temp","point_time","curve_temp","curve_time","sensor_error","system_error","error_code"]
}
```

Note: whether the temperatures are `null` depends on sensor validity and regulation state, so schema-level validation cannot (and should not) require "`null` iff `sensor_error`". `tests/host/validate_status_json.py` checks only the schema-level invariants above.

## 2. /set (POST)

Description: Submit a temperature profile (array of points). This updates the runtime curve profile only (RAM, mirrored in `config_store`). Use `POST /save` to persist configuration to NVS.

Example Request Body:
```json
{
  "points": [
    {"enabled": true, "time_min": 60, "start_temp": 20, "end_temp": 100},
    {"enabled": true, "time_min": 30, "start_temp": 100, "end_temp": 100}
  ]
}
```

- `enabled`: boolean; `time_min`: integer minutes ≥ 0 (negatives clamped to 0); `start_temp`/`end_temp`: integer °C, clamped to −50…1000.
- At most 10 points; shorter arrays are accepted (missing entries keep safe defaults). A present field with the wrong JSON type is rejected with HTTP 400 and no changes.

Example Response: HTTP 302 redirect to `/config` (empty body)

JSON Schema:
```json
{
  "$schema": "http://json-schema.org/draft-07/schema#",
  "type": "object",
  "properties": {
    "points": {
      "type": "array",
      "items": {
        "type": "object",
        "properties": {
          "enabled": {"type": "boolean"},
          "time_min": {"type": "integer", "minimum": 0},
          "start_temp": {"type": "integer"},
          "end_temp": {"type": "integer"}
        },
        "required": ["enabled","time_min","start_temp","end_temp"]
      },
      "maxItems": 10
    }
  },
  "required": ["points"]
}
```

## 3. /save (POST)

Description: Persist current configuration to NVS. The request body is optional; when present it may carry PID gains, PWM parameters and/or curve points (same point shape as `/set`), which are applied to RAM before saving.

Example Request Body:
```json
{
  "pid": {"kp": 12.5, "ki": 0.5, "kd": 0.1},
  "pwm": {"cycle_sec": 10, "step_percent": 5}
}
```

- `pid.kp`/`ki`/`kd`: finite numbers, 0.0–1000.0 inclusive; out-of-range or non-finite values are rejected with `{"ok":false,"error":"PID out of range"}`.
- `pwm.cycle_sec`: integer seconds, clamped to 1–3600; `pwm.step_percent`: integer, clamped to 1…`CFG_PWM_STEP_MAX`.

Response (HTTP 200, `application/json`):
```json
{"ok":true,"kp":12.5,"ki":0.5,"kd":0.1,"pwm_cycle":10,"pwm_step":5}
```

On NVS failure: `{"ok":false,"error":"save failed"}`.

## 4. /on and /off (POST only)

Description: Start or stop regulation. State changes are **POST only** (the home page uses POST forms; GET requests to `/on`/`/off` are not registered handlers). There are no `/start` or `/stop` endpoints.

- `POST /on` — start regulation in the saved mode (`/mode`): builds the point or curve profile in RAM and validates the sensor snapshot. On success: HTTP 302 redirect to `/`. If the sensor snapshot is invalid or the profile is empty, start is refused with JSON `{"ok":false,"error":"<esp_err name>"}` (no redirect).
- `POST /off` — stop regulation (relay OFF) and clear any latched fault. Response: HTTP 302 redirect to `/`.

## 5. /point and /mode (GET/POST), /profile (GET)

### GET /point · POST /point
Point-mode parameters.
- `GET /point` → `{"ok":true,"temp":25,"time":60}` (`temp` °C, `time` minutes).
- `POST /point` body `{"temp":25,"time":60}` (`temp` −50…1000, `time` 0…9999) → `{"ok":true,"temp":25,"time":60}` and persists immediately. Errors: `{"ok":false,"error":"missing_fields"|"out_of_range"|"save_failed"}`.

### GET /mode · POST /mode
Saved regulation mode (`0` = point, `1` = curve).
- `GET /mode` → `{"ok":true,"mode":1}`.
- `POST /mode` body `{"mode":0}` → `{"ok":true,"mode":0}` and persists immediately; values `> 1` are clamped to `1`. Errors: `{"ok":false,"error":"missing_mode"|"save_failed"}`.

### GET /profile
Saved curve profile as expanded interpolation knots:
```json
{"profile":[{"time":0,"temp":20},{"time":60,"temp":100},{"time":90,"temp":100}]}
```
(`time` cumulative minutes, `temp` integer °C; two knots per enabled point.)

## 6. Error Fields and Codes

`system_error` (string or `null`, in `/status`) and the matching `error_code` (integer):

- `null` / `0` — no fault
- `"SENSOR_FAULT"` / `1` — sensor snapshot invalid (no valid sample, open thermocouple, or stale read); regulation is stopped, the relay is OFF, and the fault is latched/persisted until `POST /off` (or a successful start)

These are currently the only values the firmware emits. `sensor_error` (boolean) mirrors the sensor-fault condition for clients that want an automated safety action without parsing strings.

---

## 7. /log (WebSocket)

Description: Real-time temperature telemetry stream. Streams float °C samples for logging/plotting. Only one client can connect at a time (a new connection replaces the previous client).

**Connection**: `ws://<device-ip>/log` (requires `CONFIG_HTTPD_WS_SUPPORT=y`)

### Server → Client Messages

On connect, the device immediately sends one `info` frame:

```json
{"type": "info", "code": "no_persistence", "dropped": 3}
```

(`dropped` = cumulative count of batches dropped for lack of a connected client.)

#### `temp_batch` (Sample Batch)
Sent roughly every second when samples are available. Temperatures are floats:

```json
{
  "type": "temp_batch",
  "seq": 42,
  "regulating": true,
  "setpoint_c": 80.00,
  "samples": [
    {
      "ts_ms": 1730000000,
      "temp_c": 72.50
    }
  ]
}
```

| Field | Type | Description |
|-------|------|-------------|
| `seq` | uint32 | Batch sequence number |
| `regulating` | boolean | `true` when regulation is active (value taken from the last sample in the batch) |
| `setpoint_c` | float | Current requested temperature in °C (last sample's setpoint) |
| `samples[].ts_ms` | uint32 | Sample timestamp in milliseconds |
| `samples[].temp_c` | float | Measured temperature in °C |

#### `error`
```json
{"type": "error", "code": "bad_json", "detail": "Unable to parse command"}
```

Error codes: `bad_json`, `missing_type`, `unsupported_interval`, `no_persistence`, `command_too_large`, `unknown_command`

### Client → Server Messages

#### `set_logging`
Configure logging interval (only 1000 ms supported).

```json
{"type": "set_logging", "interval_ms": 1000}
```

Response: `{"type": "set_logging", "status": "ok"}` (any other interval → `unsupported_interval` error)

#### `ack`
Acknowledge batch receipt (optional, device does not retain batches; no response is sent).

```json
{"type": "ack", "seq": 42}
```

#### `request_resend`
Request past batches (not supported - no persistence).

```json
{"type": "request_resend", "from_seq": 10}
```

Response: `{"type": "error", "code": "no_persistence", ...}`

# Quick validation notes
- Use the JSON schemas in CI to validate sample responses from the device under test. `tests/host/validate_status_json.py` (stdlib-only) validates a `/status` response against the section 1 invariants; `tests/host/status_sample.json` is a valid fixture.
- For integration tests, use a mock sensor or hardware-in-the-loop harness and run the schema validator against `/status` responses.
- WebSocket endpoints require `CONFIG_HTTPD_WS_SUPPORT=y` in sdkconfig.
- Use `scripts/pid_ws_logger_gui.py` to capture `/log` telemetry to CSV files.
