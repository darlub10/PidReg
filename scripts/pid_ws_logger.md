# PID WebSocket Logger & Calibration Tool

Single-file Python app (`scripts/pid_ws_logger_gui.py`) combining WebSocket telemetry logging, FOPDT system identification, PID tuning/simulation previews, and ESP32-C6 device controls (including On-Device Autotune).

## Workflow

- **First commissioning / quick setup:** run **On-Device Autotune** on the ESP32-C6 (from the device web UI `http://<device-ip>/` or inside this tool; Åström–Hägglund relay feedback with **Tyreus–Luyben** low-overshoot rule by default).
- **Operator fine-tuning (this tool):** run `step_test`, identify the FOPDT model, compare tuning methods (`lambda`, `conservative`, `cohen-coon`, `ziegler-nichols`), preview closed-loop responses on both a step and your loaded curing profile, and fine-tune `Kp`/`Ki`/`Kd`, `I-Zone`, `PWM Cycle`, `Max Temp`, and `Soak wait` before saving to NVS.

## Features

- **Interactive Live Telemetry Chart (ECharts)**: Temperature (°C), Setpoint/Cutoff (°C), and toggleable **Show PWM duty** (%) overlay with mousewheel zoom, drag pan, slider zoom bar, quick presets (`1m`, `5m`, `15m`, `1h`, `All`), and `Auto-follow` toggle.
- **Simplified CSV Output (2 files)**:
  - `temp_samples.csv`: Master appended telemetry log (`batch_seq`, `ts_ms`, `ts_iso`, `temp_c`, `setpoint_c`, `regulating`, `duty_percent`, `step_test`).
  - `step_response.csv`: Latest open-loop step test (`Time (min)`, `Temperature (C)`), cleanly overwritten per run.
- **PID Identification & Previews (built in, no separate `Pid.py`)**:
  - FOPDT fitting (`K`, `τ`, `θ`, `T0`, `R²`, `RMSE`); also accepts `temp_samples.csv` directly.
  - Closed-loop Step & Loaded Profile previews (real sample `dt`, derivative filter `τ_d = 1.0 s`, `integral_zone_c`, 1% PWM quantization).
  - Profile loaded directly from the ESP32 via **Load Profile from ESP32** (`GET /profile`, also fetched automatically during **Identify & Preview**). No local profile CSV needed; only the open-loop `step_response.csv` is used for identification.
  - Technical knobs (`Step From/To/Dur`, `PWM Cycle`, `I-Zone`, `Soak wait`, `CSV path`) are tucked under collapsible **Simulation & Advanced Settings** so the main view stays clean.
- **On-Device Autotune**: Expanded panel with auto-polling (`GET /autotune` every `2.5 s`), Stop (`/off`), and one-click preview of the autotuned gains before saving to NVS.
- **Oven Safety & SSR Settings**: `PWM Cycle` min `2 s` (`1%` fixed resolution, `20 ms` timer @ 50 Hz; no `step_percent`), `Max Temp` default `150 °C`, `I-Zone` default `15 °C`, and `Soak wait`.

## Dependencies

```bash
python -m pip install -r scripts/requirements.txt
```

Or with `uv`:

```bash
uv pip install --python scripts/venv/Scripts/python.exe -r scripts/requirements.txt
```

## Usage

```powershell
scripts\venv\Scripts\python.exe scripts\pid_ws_logger_gui.py
```

CLI flags: `--host 127.0.0.1`, `--port 8080`, `--no-browser`, `--native`.
