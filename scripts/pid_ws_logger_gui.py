#!/usr/bin/env python3
"""NiceGUI WebSocket Logger & PID Calibration Tool for PidReg ESP32-C6.

Single-file Python app with an interactive browser UI (no separate frontend/backend):
- Connects to the device HTTP API and /log WebSocket telemetry stream.
- Interactive live chart (ECharts) with mousewheel zoom, drag pan, slider zoom,
  quick range presets (1m / 5m / 15m / 1h / All), and auto-follow toggle.
- Simplified CSV output (only 2 files):
    * temp_samples.csv   (master telemetry log including setpoint & duty)
    * step_response.csv  (latest open-loop step test, cleanly overwritten per run)
- Starts and stops a bounded open-loop step test (POST /step_test, POST /off).
- Identifies FOPDT parameters (K, tau, theta, T0) and shows:
    * Step response fit diagram (Measured vs FOPDT model + R^2 / RMSE)
    * Closed-loop Step preview across tuning methods (plus custom/device PID)
    * Closed-loop Loaded Profile preview (fetched via GET /profile)
- Reads current device PID gains (GET /pid) and writes chosen gains (POST /save) to NVS.
"""

from __future__ import annotations

import argparse
import asyncio
import csv
import json
import logging
import math
import os
import sys
import tempfile
import threading
import time
import urllib.error
import urllib.request
from collections import deque
from dataclasses import dataclass
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Callable, Deque, Dict, List, Optional, TextIO, Tuple

SCRIPT_DIR = Path(__file__).resolve().parent
if str(SCRIPT_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPT_DIR))

import numpy as np  # noqa: E402
import pandas as pd  # noqa: E402

# ══════════════════════════════════════════════════════════════════════════
# Process identification, PID tuning & PWM simulation (merged from Pid.py)
# ══════════════════════════════════════════════════════════════════════════


class ThermalProcess:
    """First-order thermal process with dead time (delay)."""

    def __init__(self, K: float, tau: float, theta: float, T_initial: float):
        self.K_total = K
        self.K = K / 100.0  # °C per 1% output
        self.tau = tau
        self.theta = theta
        self.T_initial = T_initial
        self.reset()

    def reset(self):
        self.T = self.T_initial
        self.u_history: List[float] = []
        self.time_history: List[float] = []

    def step(self, u: float, dt: float) -> float:
        current_time = len(self.time_history) * dt
        self.u_history.append(u)
        self.time_history.append(current_time)

        delayed_u = self._get_delayed_input(current_time, dt)
        dT_dt = (self.K * delayed_u - (self.T - self.T_initial)) / self.tau
        self.T += dT_dt * dt
        return self.T

    def _get_delayed_input(self, current_time: float, dt: float) -> float:
        target_time = current_time - self.theta
        if target_time <= 0 or len(self.time_history) == 0 or dt <= 0:
            return 0.0
        idx = int(target_time / dt)
        if idx < 0:
            return 0.0
        if idx >= len(self.u_history):
            idx = len(self.u_history) - 1
        return self.u_history[idx]


class PIDController:
    """PID controller matching firmware (derivative on measurement, real dt, deriv_tau_s & integral_zone_c)."""

    def __init__(
        self,
        Kp: float,
        Ki: float,
        Kd: float,
        dt: float,
        out_min: float = 0.0,
        out_max: float = 100.0,
        deriv_tau_s: float = 0.0,
        integral_zone_c: float = 0.0,
    ):
        self.Kp = Kp
        self.Ki = Ki
        self.Kd = Kd
        self.dt = dt
        self.out_min = out_min
        self.out_max = out_max
        self.deriv_tau_s = deriv_tau_s
        self.integral_zone_c = integral_zone_c
        self.integral = 0.0
        self.prev_error = 0.0
        self.prev_measurement = 0.0
        self.prev_derivative = 0.0
        self.alpha = 0.1  # Legacy retention weight (used when deriv_tau_s <= 0)
        self.initialized = False

    def reset(self):
        self.integral = 0.0
        self.prev_error = 0.0
        self.prev_measurement = 0.0
        self.prev_derivative = 0.0
        self.initialized = False

    def compute_dt(self, setpoint: float, measured: float, dt: float) -> float:
        if dt <= 0.0:
            return 0.0

        error = setpoint - measured
        if not self.initialized:
            self.prev_error = error
            self.prev_measurement = measured
            self.prev_derivative = 0.0
            self.integral = 0.0
            self.initialized = True
            return float(np.clip(self.Kp * error, self.out_min, self.out_max))

        P = self.Kp * error

        D = 0.0
        if self.Kd > 0.0:
            alpha_eff = (
                self.deriv_tau_s / (self.deriv_tau_s + dt)
                if self.deriv_tau_s > 0.0
                else self.alpha
            )
            alpha_eff = float(np.clip(alpha_eff, 0.0, 1.0))
            derivative_raw = -(measured - self.prev_measurement) / dt
            derivative_filt = alpha_eff * self.prev_derivative + (1.0 - alpha_eff) * derivative_raw
            self.prev_derivative = derivative_filt
            D = self.Kd * derivative_filt

        candidate_integral = self.integral
        if self.Ki > 0.0:
            in_zone = (self.integral_zone_c <= 0.0) or (abs(error) <= self.integral_zone_c)
            if in_zone:
                candidate_integral = self.integral + error * dt
        else:
            self.integral = 0.0
            candidate_integral = 0.0

        output = P + self.Ki * candidate_integral + D
        if (output > self.out_max and error > 0.0) or (output < self.out_min and error < 0.0):
            candidate_integral = self.integral
            output = P + self.Ki * candidate_integral + D
        self.integral = candidate_integral

        self.prev_error = error
        self.prev_measurement = measured
        return float(np.clip(output, self.out_min, self.out_max))

    def compute(self, setpoint: float, measured: float) -> float:
        return self.compute_dt(setpoint, measured, self.dt)


def _fopdt_varproj_sse(
    t_sec: np.ndarray,
    y: np.ndarray,
    theta: float,
    tau: float,
    t0_fixed: Optional[float] = None,
) -> Tuple[float, float, float]:
    """Return (sse, T0, K_total) for FOPDT model y = T0 + K_total*(1 - exp(-max(0, t-theta)/tau))."""
    dt = np.maximum(0.0, t_sec - theta)
    phi = 1.0 - np.exp(-dt / tau)
    if t0_fixed is None:
        phi_mean = float(np.mean(phi))
        y_mean = float(np.mean(y))
        dphi = phi - phi_mean
        denom = float(np.dot(dphi, dphi))
        if denom <= 1e-12:
            return float("inf"), y_mean, 0.0
        K_hat = float(np.dot(dphi, y - y_mean) / denom)
        T0_hat = y_mean - K_hat * phi_mean
    else:
        denom = float(np.dot(phi, phi))
        if denom <= 1e-12:
            return float("inf"), t0_fixed, 0.0
        K_hat = float(np.dot(phi, y - t0_fixed) / denom)
        T0_hat = t0_fixed

    if K_hat <= 0.0:
        return float("inf"), T0_hat, K_hat
    resid = y - (T0_hat + K_hat * phi)
    return float(np.dot(resid, resid)), T0_hat, K_hat


def identify_system_from_step_response(
    csv_file: str,
    theta_threshold_deg: float = 1.0,
    step_duty_percent: float = 100.0,
) -> Tuple[float, float, float, float]:
    """Identify K (total °C for 100% step), tau (s), theta (s), T_initial (°C) from CSV."""
    if step_duty_percent <= 0.0 or step_duty_percent > 100.0:
        raise ValueError(f"step_duty_percent must be in (0, 100], got {step_duty_percent}")
    data = pd.read_csv(csv_file)
    cols = {c.lower(): c for c in data.columns}
    if "Time (min)" in data.columns and "Temperature (C)" in data.columns:
        data = data.rename(columns={"Time (min)": "Time", "Temperature (C)": "Temperature"})
    if "Time" not in data.columns or "Temperature" not in data.columns:
        if "time" in cols and "temperature" in cols:
            data = data.rename(columns={cols["time"]: "Time", cols["temperature"]: "Temperature"})
        else:
            raise ValueError("Step response CSV must contain Time and Temperature columns")
    if len(data) < 3:
        raise ValueError("Step response CSV must contain at least 3 samples")

    time_min = data["Time"].to_numpy(dtype=float)
    temp = data["Temperature"].to_numpy(dtype=float)
    t_sec = (time_min - time_min[0]) * 60.0
    duration_sec = float(t_sec[-1])
    if duration_sec <= 0.0:
        raise ValueError("Step response CSV time span must be positive")

    edge = max(1, min(5, len(temp) // 10))
    T_initial_est = float(np.median(temp[:edge]))
    T_final_est = float(np.median(temp[-edge:]))
    K_est = T_final_est - T_initial_est
    if K_est <= 0.0:
        raise ValueError(
            f"Step response temperature did not rise (T_initial={T_initial_est:.2f} C, "
            f"T_final={T_final_est:.2f} C); expected a heating open-loop step response"
        )

    idx_start = np.where(temp > T_initial_est + theta_threshold_deg)[0]
    theta_est = float(t_sec[idx_start[0]]) if len(idx_start) > 0 else min(3.0, duration_sec * 0.05)
    idx_632 = int(np.argmin(np.abs(temp - (T_initial_est + 0.632 * K_est))))
    tau_est = max(float(t_sec[idx_632]) - theta_est, 1.0)

    best = (_fopdt_varproj_sse(t_sec, temp, theta_est, tau_est)[0], theta_est, tau_est, T_initial_est, K_est)
    theta_max = max(theta_est, duration_sec * 0.6)
    tau_min = 1.0
    tau_max = max(duration_sec * 3.0, tau_est * 4.0)

    for th in np.linspace(0.0, theta_max, 41):
        for ta in np.geomspace(tau_min, tau_max, 41):
            sse, t0_hat, k_hat = _fopdt_varproj_sse(t_sec, temp, float(th), float(ta))
            if sse < best[0]:
                best = (sse, float(th), float(ta), t0_hat, k_hat)

    d_theta = theta_max / 40.0
    log_step = (np.log(tau_max) - np.log(tau_min)) / 40.0
    for _ in range(2):
        _, th_c, ta_c, _, _ = best
        th_lo = max(0.0, th_c - 2.0 * d_theta)
        th_hi = min(theta_max, th_c + 2.0 * d_theta)
        log_ta = np.log(ta_c)
        ta_lo = max(tau_min, float(np.exp(log_ta - 2.0 * log_step)))
        ta_hi = min(tau_max, float(np.exp(log_ta + 2.0 * log_step)))
        for th in np.linspace(th_lo, th_hi, 17):
            for ta in np.geomspace(ta_lo, ta_hi, 17):
                sse, t0_hat, k_hat = _fopdt_varproj_sse(t_sec, temp, float(th), float(ta))
                if sse < best[0]:
                    best = (sse, float(th), float(ta), t0_hat, k_hat)
        d_theta = max((th_hi - th_lo) / 16.0, 1e-3)
        log_step = max((np.log(ta_hi) - np.log(ta_lo)) / 16.0, 1e-4)

    _, theta_sec, tau_sec, T_initial, K_step = best
    scale_to_100 = 100.0 / float(step_duty_percent)
    if not (np.isfinite(K_step) and K_step > 0.0 and np.isfinite(tau_sec) and tau_sec > 0.0):
        return K_est * scale_to_100, tau_est, theta_est, T_initial_est
    return K_step * scale_to_100, tau_sec, theta_sec, T_initial


def calculate_pid_tuning(K_total: float, tau: float, theta: float, method: str = "cohen-coon") -> Tuple[float, float, float]:
    """Return Kp, Ki (1/s), Kd (%·s) for a given tuning method (proportionally clamped)."""
    if K_total <= 0.0 or tau <= 0.0 or theta < 0.0:
        raise ValueError(f"Invalid FOPDT parameters: K_total={K_total}, tau={tau}, theta={theta}")

    K = K_total / 100.0
    theta_eff = max(theta, 1e-3)
    R = theta_eff / tau

    if method == "ziegler-nichols":
        Kc = (1.2 * tau) / (K * theta_eff)
        Ti = 2.0 * theta_eff
        Td = 0.5 * theta_eff
    elif method == "cohen-coon":
        Kc = (1.0 / K) * (tau / theta_eff) * (4.0 / 3.0 + R / 4.0)
        Ti = theta_eff * (32.0 + 6.0 * R) / (13.0 + 8.0 * R)
        Td = theta_eff * 4.0 / (11.0 + 2.0 * R)
    elif method == "lambda":
        Kc = tau / (K * (1.5 * tau + theta_eff))
        Ti = tau
        Td = 0.0
    else:  # conservative
        Kc = (1.2 * tau) / (K * theta_eff) * 0.3
        Ti = 2.2 * (2.0 * theta_eff)
        Td = 0.0

    Kp_raw = float(Kc)
    Ki_raw = float(Kc / Ti) if Ti > 0 else 0.0
    Kd_raw = float(Kc * Td)

    Kp_max, Ki_max, Kd_max = 50.0, 1.0, 200.0
    scale = 1.0
    if Kp_raw > Kp_max:
        scale = min(scale, Kp_max / Kp_raw)
    if Ki_raw > Ki_max:
        scale = min(scale, Ki_max / Ki_raw)
    if Kd_raw > Kd_max:
        scale = min(scale, Kd_max / Kd_raw)

    Kp, Ki, Kd = Kp_raw * scale, Ki_raw * scale, Kd_raw * scale
    if scale < 1.0:
        logging.info("  [%s] Gains scaled (x%.3f): Kp %.1f->%.1f, Ki %.3f->%.3f, Kd %.1f->%.1f",
                     method, scale, Kp_raw, Kp, Ki_raw, Ki, Kd_raw, Kd)
    return Kp, Ki, Kd


def calculate_all_pid_methods(K_total: float, tau: float, theta: float) -> Dict[str, Dict[str, float]]:
    return {
        m: dict(zip(("Kp", "Ki", "Kd"), calculate_pid_tuning(K_total, tau, theta, method=m)))
        for m in ("cohen-coon", "ziegler-nichols", "lambda", "conservative")
    }


def simulate_with_pwm(
    controller: PIDController,
    process: ThermalProcess,
    setpoint_schedule: List[Tuple[float, float]],
    duration_min: float,
    pid_dt: float = 0.1,
    pwm_cycle: float = 10.0,
    temp_filter_alpha: float = 0.2,
    temp_sample_period: float = 0.25,
) -> Dict[str, Any]:
    """Simulate closed-loop PID control with 1% quantized PWM and real sample dt."""
    t_sec = np.arange(0, duration_min * 60.0, pid_dt)
    n = len(t_sec)
    t_min = t_sec / 60.0

    schedule = sorted(setpoint_schedule)
    times = [float(t) for t, _ in schedule]
    sps = [float(sp) for _, sp in schedule]
    setpoint_profile = np.full(n, sps[0])
    if len(schedule) > 1:
        for k in range(len(times) - 1):
            t0, t1 = times[k], times[k + 1]
            sp0, sp1 = sps[k], sps[k + 1]
            mask = (t_min >= t0) & (t_min < t1)
            if (t1 - t0) > 0:
                setpoint_profile[mask] = sp0 + (t_min[mask] - t0) / (t1 - t0) * (sp1 - sp0)
        setpoint_profile[t_min >= times[-1]] = sps[-1]

    temperature = np.zeros(n)
    temperature_filtered = np.zeros(n)
    duty_cycle = np.zeros(n)
    pid_output = np.zeros(n)
    temperature[0] = process.T_initial
    temperature_filtered[0] = process.T_initial

    current_duty_cycle = 0.0
    last_pid_val = 0.0
    last_pwm_update = -pwm_cycle
    last_temp_sample = 0.0
    last_pid_time = 0.0

    controller.reset()
    process.reset()

    for i in range(1, n):
        current_time = t_sec[i]
        new_sample = temp_sample_period <= 0.0 or (current_time - last_temp_sample) >= temp_sample_period - pid_dt / 2
        if new_sample:
            temperature_filtered[i] = (
                temp_filter_alpha * temperature[i - 1]
                + (1.0 - temp_filter_alpha) * temperature_filtered[i - 1]
            )
            dt_real = (current_time - last_pid_time) if last_pid_time > 0.0 else pid_dt
            last_pid_val = controller.compute_dt(setpoint_profile[i], temperature_filtered[i - 1], max(dt_real, pid_dt))
            last_pid_time = current_time
            last_temp_sample = current_time
        else:
            temperature_filtered[i] = temperature_filtered[i - 1]

        pid_output[i] = last_pid_val
        if current_time - last_pwm_update >= pwm_cycle - pid_dt / 2:
            current_duty_cycle = float(int(np.clip(np.floor(last_pid_val + 0.5), 0, 100)))
            last_pwm_update = current_time

        duty_cycle[i] = current_duty_cycle
        u = 100.0 if (current_time % pwm_cycle) < (current_duty_cycle / 100.0) * pwm_cycle else 0.0
        temperature[i] = process.step(u, pid_dt)

    error = setpoint_profile - temperature_filtered
    return {
        "time_min": t_min,
        "temperature": temperature,
        "temperature_filtered": temperature_filtered,
        "duty_cycle": duty_cycle,
        "pid_output": pid_output,
        "setpoint": setpoint_profile,
        "mae": float(np.mean(np.abs(error))),
        "rmse": float(np.sqrt(np.mean(error**2))),
        "iae": float(np.sum(np.abs(error)) * pid_dt),
        "ise": float(np.sum(error**2) * pid_dt),
    }

DEFAULT_WS_PATH = "/log"
DEFAULT_INTERVAL_MS = 1000
DEFAULT_OUTPUT_DIR = SCRIPT_DIR / "output" / "pid_ws_logger"
MAX_LIVE_SAMPLES = 50_000
MAX_CHART_POINTS = 1500
MAX_SIM_CHART_POINTS = 600
MAX_LOG_LINES = 250

TUNING_METHODS = ["lambda", "conservative", "cohen-coon", "ziegler-nichols"]
METHOD_LABELS = {
    "device": "Device (current)",
    "autotune": "Autotune (ESP32)",
    "lambda": "Lambda (smooth)",
    "conservative": "Conservative",
    "cohen-coon": "Cohen-Coon",
    "ziegler-nichols": "Ziegler-Nichols",
    "manual": "Manual",
}
METHOD_COLORS = {
    "device": "#059669",
    "autotune": "#db2777",
    "lambda": "#2563eb",
    "conservative": "#0d9488",
    "cohen-coon": "#ea580c",
    "ziegler-nichols": "#dc2626",
    "manual": "#7c3aed",
}


@dataclass
class SampleRecord:
    batch_seq: int
    ts_ms: int
    ts_iso: str
    temp_c: float
    regulating: bool
    setpoint_c: Optional[float] = None
    duty_percent: int = 0
    step_test: bool = False


@dataclass
class LoggerConfig:
    host: str = "192.168.4.1"
    port: int = 80
    path: str = DEFAULT_WS_PATH
    output_dir: Path = DEFAULT_OUTPUT_DIR
    flush_count: int = 10
    reconnect_delay: float = 2.0
    logging_interval_ms: int = DEFAULT_INTERVAL_MS

    def base_http(self) -> str:
        return f"http://{self.host.strip().rstrip('/')}:{int(self.port)}"

    def ws_url(self) -> str:
        path = self.path.strip() or DEFAULT_WS_PATH
        if not path.startswith("/"):
            path = f"/{path}"
        return f"ws://{self.host.strip().rstrip('/')}:{int(self.port)}{path}"


@dataclass
class FitResult:
    csv_name: str
    duty_percent: float
    K_total: float
    tau_sec: float
    theta_sec: float
    T0: float
    r2: float
    rmse_c: float
    time_min: List[float]
    measured_c: List[float]
    model_c: List[float]


@dataclass
class SimSeriesResult:
    method: str
    label: str
    Kp: float
    Ki: float
    Kd: float
    time_min: List[float]
    temp_c: List[float]
    duty_pct: List[float]
    setpoint_c: List[float]
    mae: float
    rmse: float
    rise_time_s: Optional[float] = None
    overshoot_pct: Optional[float] = None
    settling_time_s: Optional[float] = None


def http_json(
    method: str,
    url: str,
    payload: Optional[Dict[str, Any]] = None,
    timeout: float = 5.0,
) -> Dict[str, Any]:
    """Perform a simple JSON HTTP request against the ESP32."""
    data = None
    headers: Dict[str, str] = {}
    if payload is not None:
        data = json.dumps(payload).encode("utf-8")
        headers["Content-Type"] = "application/json"
    req = urllib.request.Request(url, data=data, headers=headers, method=method)
    try:
        with urllib.request.urlopen(req, timeout=timeout) as resp:
            raw = resp.read().decode("utf-8", errors="replace").strip()
            if not raw:
                return {"ok": True}
            try:
                return json.loads(raw)
            except json.JSONDecodeError:
                return {"ok": True, "text": raw}
    except urllib.error.HTTPError as exc:
        body = exc.read().decode("utf-8", errors="replace").strip()
        raise RuntimeError(f"HTTP {exc.code}: {body or exc.reason}") from exc


def downsample_indices(length: int, max_points: int) -> np.ndarray:
    """Return evenly spaced indices preserving start and end points."""
    if length <= max_points or max_points < 2:
        return np.arange(length, dtype=int)
    idx = np.linspace(0, length - 1, max_points).round().astype(int)
    idx[0] = 0
    idx[-1] = length - 1
    return np.unique(idx)


def compute_step_metrics(
    t_sec: np.ndarray,
    y: np.ndarray,
    sp_start: float,
    sp_target: float,
) -> Tuple[Optional[float], Optional[float], Optional[float]]:
    """Compute (rise_time_s 10->90%, overshoot_pct, settling_time_s +-2%)."""
    delta = sp_target - sp_start
    if abs(delta) < 1e-6 or len(t_sec) < 3:
        return None, None, None

    direction = 1.0 if delta > 0 else -1.0
    progress = (y - sp_start) * direction
    amp = abs(delta)

    # Rise time (10% to 90%)
    idx_10 = np.where(progress >= 0.10 * amp)[0]
    idx_90 = np.where(progress >= 0.90 * amp)[0]
    rise_time: Optional[float] = None
    if len(idx_10) > 0 and len(idx_90) > 0 and idx_90[0] >= idx_10[0]:
        rise_time = float(t_sec[idx_90[0]] - t_sec[idx_10[0]])

    # Overshoot %
    max_progress = float(np.max(progress))
    overshoot_pct = max(0.0, (max_progress - amp) / amp * 100.0)

    # Settling time (+-2% of step amplitude, stay within band until end)
    band = max(0.02 * amp, 0.25)
    outside = np.where(np.abs(y - sp_target) > band)[0]
    settling_time: Optional[float]
    if len(outside) == 0:
        settling_time = 0.0
    elif outside[-1] >= len(t_sec) - 1:
        settling_time = None  # Did not settle within simulation duration
    else:
        settling_time = float(t_sec[outside[-1] + 1] - t_sec[0])

    return rise_time, overshoot_pct, settling_time


def load_step_csv_dataframe(csv_path: Path) -> pd.DataFrame:
    """Load a step-response CSV into columns ['Time', 'Temperature'].

    Also accepts a master temp_samples.csv by extracting the most recent
    contiguous step_test == 1 segment.
    """
    df = pd.read_csv(csv_path)
    lower_map = {c.lower().strip(): c for c in df.columns}

    if "step_test" in lower_map and "ts_ms" in lower_map and "temp_c" in lower_map:
        step_col = lower_map["step_test"]
        ts_col = lower_map["ts_ms"]
        temp_col = lower_map["temp_c"]
        flags = df[step_col].astype(int).to_numpy()
        active_idx = np.where(flags == 1)[0]
        if len(active_idx) < 3:
            raise ValueError(f"{csv_path.name} contains no open-loop step_test=1 segment")
        # Keep the last contiguous segment of step_test == 1
        splits = np.where(np.diff(active_idx) > 1)[0]
        last_seg = active_idx[splits[-1] + 1:] if len(splits) > 0 else active_idx
        sub = df.iloc[last_seg]
        ts = sub[ts_col].to_numpy(dtype=float)
        # Unwrap millisecond rollover/reset if device rebooted between samples
        diffs = np.diff(ts)
        if np.any(diffs < 0):
            ts_unwrapped = np.empty_like(ts)
            ts_unwrapped[0] = ts[0]
            for i in range(1, len(ts)):
                step = ts[i] - ts[i - 1]
                ts_unwrapped[i] = ts_unwrapped[i - 1] + (step if step >= 0 else 0.0)
            ts = ts_unwrapped
        t_min = (ts - ts[0]) / 60000.0
        temp = sub[temp_col].to_numpy(dtype=float)
        return pd.DataFrame({"Time": t_min, "Temperature": temp})

    if "Time (min)" in df.columns and "Temperature (C)" in df.columns:
        df = df.rename(columns={"Time (min)": "Time", "Temperature (C)": "Temperature"})
    elif "time" in lower_map and "temperature" in lower_map:
        df = df.rename(columns={lower_map["time"]: "Time", lower_map["temperature"]: "Temperature"})
    else:
        raise ValueError(
            "CSV must contain 'Time (min)' & 'Temperature (C)', 'Time' & 'Temperature', "
            "or master telemetry columns with 'step_test=1'"
        )
    return df[["Time", "Temperature"]].dropna()


def identify_from_csv(csv_path: Path, duty_percent: float) -> FitResult:
    """Identify FOPDT model and compute fit metrics/series."""
    df = load_step_csv_dataframe(csv_path)
    if len(df) < 3:
        raise ValueError("Step response CSV must contain at least 3 valid samples")

    # Pass a normalized temporary CSV when input came from master temp_samples.csv
    tmp_path: Optional[Path] = None
    try:
        raw_df = pd.read_csv(csv_path, nrows=1)
        is_master = "step_test" in {c.lower().strip() for c in raw_df.columns}
        if is_master:
            fd, tmp_name = tempfile.mkstemp(suffix=".csv", prefix="pid_step_")
            os.close(fd)
            tmp_path = Path(tmp_name)
            df.rename(columns={"Time": "Time (min)", "Temperature": "Temperature (C)"}).to_csv(
                tmp_path, index=False
            )
            target_path = tmp_path
        else:
            target_path = csv_path

        K_total, tau_sec, theta_sec, T0 = identify_system_from_step_response(
            str(target_path), step_duty_percent=duty_percent
        )
    finally:
        if tmp_path is not None and tmp_path.exists():
            tmp_path.unlink(missing_ok=True)

    time_min = df["Time"].to_numpy(dtype=float)
    temp_meas = df["Temperature"].to_numpy(dtype=float)
    t_sec = (time_min - time_min[0]) * 60.0
    K_step = K_total * (duty_percent / 100.0)
    dt = np.maximum(0.0, t_sec - theta_sec)
    temp_model = T0 + K_step * (1.0 - np.exp(-dt / tau_sec))

    resid = temp_meas - temp_model
    sse = float(np.dot(resid, resid))
    sst = float(np.dot(temp_meas - np.mean(temp_meas), temp_meas - np.mean(temp_meas)))
    r2 = 1.0 - (sse / sst) if sst > 1e-12 else 0.0
    rmse = float(np.sqrt(np.mean(resid**2)))

    idx = downsample_indices(len(time_min), MAX_SIM_CHART_POINTS)
    t_rel_min = time_min - time_min[0]
    return FitResult(
        csv_name=csv_path.name,
        duty_percent=duty_percent,
        K_total=K_total,
        tau_sec=tau_sec,
        theta_sec=theta_sec,
        T0=T0,
        r2=r2,
        rmse_c=rmse,
        time_min=[round(float(t_rel_min[i]), 3) for i in idx],
        measured_c=[round(float(temp_meas[i]), 2) for i in idx],
        model_c=[round(float(temp_model[i]), 2) for i in idx],
    )


def simulate_method(
    fit: FitResult,
    method: str,
    gains: Tuple[float, float, float],
    schedule: List[Tuple[float, float]],
    duration_min: float,
    pid_dt: float = 0.1,
    pwm_cycle: float = 10.0,
    deriv_tau_s: float = 1.0,
    integral_zone_c: float = 15.0,
    is_step: bool = False,
    step_start_temp: float = 25.0,
    step_target_temp: float = 60.0,
    step_at_min: float = 0.5,
) -> SimSeriesResult:
    """Run closed-loop simulation and return downsampled series + metrics."""
    kp, ki, kd = gains
    controller = PIDController(
        kp, ki, kd, dt=pid_dt, deriv_tau_s=deriv_tau_s, integral_zone_c=integral_zone_c
    )
    # Start process at the initial setpoint temperature for step previews (or fit.T0 for profile)
    init_temp = step_start_temp if is_step else schedule[0][1]
    process = ThermalProcess(fit.K_total, fit.tau_sec, fit.theta_sec, init_temp)
    res = simulate_with_pwm(
        controller,
        process,
        schedule,
        duration_min=duration_min,
        pid_dt=pid_dt,
        pwm_cycle=pwm_cycle,
    )

    t_min = res["time_min"]
    temp = res["temperature_filtered"]
    duty = res["duty_cycle"]
    sp = res["setpoint"]

    rise_s: Optional[float] = None
    overshoot_pct: Optional[float] = None
    settling_s: Optional[float] = None
    if is_step:
        t_sec = t_min * 60.0
        post_mask = t_min >= step_at_min
        if np.any(post_mask):
            rise_s, overshoot_pct, settling_s = compute_step_metrics(
                t_sec[post_mask] - t_sec[post_mask][0],
                temp[post_mask],
                step_start_temp,
                step_target_temp,
            )

    idx = downsample_indices(len(t_min), MAX_SIM_CHART_POINTS)
    return SimSeriesResult(
        method=method,
        label=METHOD_LABELS.get(method, method),
        Kp=kp,
        Ki=ki,
        Kd=kd,
        time_min=[round(float(t_min[i]), 3) for i in idx],
        temp_c=[round(float(temp[i]), 2) for i in idx],
        duty_pct=[round(float(duty[i]), 1) for i in idx],
        setpoint_c=[round(float(sp[i]), 2) for i in idx],
        mae=float(res["mae"]),
        rmse=float(res["rmse"]),
        rise_time_s=rise_s,
        overshoot_pct=overshoot_pct,
        settling_time_s=settling_s,
    )


def build_step_schedule(start_temp: float, target_temp: float, duration_min: float, step_at_min: float = 0.5) -> List[Tuple[float, float]]:
    t_step = max(0.0, min(step_at_min, duration_min * 0.25))
    return [
        (0.0, float(start_temp)),
        (t_step, float(start_temp)),
        (t_step, float(target_temp)),
        (float(duration_min), float(target_temp)),
    ]


def fmt_seconds(val: Optional[float]) -> str:
    if val is None or not math.isfinite(val):
        return "—"
    if val >= 120:
        return f"{val / 60.0:.1f} min"
    return f"{val:.1f} s"


class UILogBuffer(logging.Handler):
    """Thread-safe ring buffer for displaying recent log lines in the web UI."""

    def __init__(self, max_lines: int = MAX_LOG_LINES) -> None:
        super().__init__()
        self._lock = threading.Lock()
        self._lines: Deque[str] = deque(maxlen=max_lines)
        self.version = 0

    def emit(self, record: logging.LogRecord) -> None:
        msg = self.format(record)
        with self._lock:
            self._lines.append(msg)
            self.version += 1

    def snapshot(self) -> Tuple[int, str]:
        with self._lock:
            return self.version, "\n".join(self._lines)

    def clear(self) -> None:
        with self._lock:
            self._lines.clear()
            self.version += 1


class PIDWebSocketLogger:
    """Connects to the ESP32 /log endpoint and writes simplified CSV outputs.

    Writes only two files in output_dir:
      - temp_samples.csv   (appended master log with setpoint & duty)
      - step_response.csv  (latest open-loop step test, cleanly overwritten per run)
    """

    def __init__(
        self,
        url: str,
        output_dir: Path,
        flush_threshold: int,
        reconnect_delay: float,
        logging_interval_ms: int,
        on_sample: Optional[Callable[[SampleRecord], None]] = None,
        on_status: Optional[Callable[[bool, str], None]] = None,
    ) -> None:
        self.url = url
        self.output_dir = output_dir
        self.output_dir.mkdir(parents=True, exist_ok=True)
        self.csv_path = self.output_dir / "temp_samples.csv"
        self.step_csv_path = self.output_dir / "step_response.csv"

        self.flush_threshold = max(1, flush_threshold)
        self.reconnect_delay = max(0.5, reconnect_delay)
        self.logging_interval_ms = logging_interval_ms

        self._lock = threading.Lock()
        self._pending_records: List[SampleRecord] = []
        self._pending_step_records: List[SampleRecord] = []
        self._pending_flush = 0
        self._stop_requested = False
        self._last_seq: Optional[int] = None
        self._was_step_test = False
        self._reset_step_csv_pending = False

        self._csv_fh: Optional[TextIO] = None
        self._csv_writer: Optional[csv.DictWriter[str]] = None
        self._step_fh: Optional[TextIO] = None
        self._step_writer: Optional[csv.DictWriter[str]] = None
        self._step_start_ms: Optional[int] = None
        self._step_prev_ts_ms: Optional[int] = None
        self._step_ts_offset_ms = 0

        self._on_sample = on_sample
        self._on_status = on_status

    def request_stop(self) -> None:
        self._stop_requested = True

    def arm_new_step_csv(self) -> None:
        """Overwrite step_response.csv when the next step_test=1 sample arrives."""
        with self._lock:
            self._reset_step_csv_pending = True

    def _emit_status(self, connected: bool, message: str) -> None:
        if self._on_status is not None:
            try:
                self._on_status(connected, message)
            except Exception:
                pass

    async def run(self) -> None:
        logging.info("Starting WebSocket logger targeting %s", self.url)
        try:
            while not self._stop_requested:
                try:
                    await self._run_once()
                except asyncio.CancelledError:
                    self.request_stop()
                    raise
                except Exception as exc:  # pylint: disable=broad-except
                    if self._stop_requested:
                        break
                    self._emit_status(False, f"Reconnecting ({exc})")
                    logging.warning("WebSocket session failed: %s", exc)
                    await asyncio.sleep(self.reconnect_delay)
        finally:
            self._emit_status(False, "Disconnected")
            logging.info("Logger stopped")

    async def _run_once(self) -> None:
        import websockets  # Lazy import so math functions work without GUI/WS deps

        self._emit_status(False, "Connecting...")
        async with websockets.connect(
            self.url,
            ping_interval=30,
            ping_timeout=15,
            close_timeout=5,
            max_size=1 << 16,
        ) as ws:
            self._emit_status(True, "Connected")
            logging.info("Connected to %s", self.url)
            await ws.send(json.dumps({"type": "set_logging", "interval_ms": self.logging_interval_ms}))
            async for message in ws:
                if self._stop_requested:
                    await ws.close(code=1000, reason="client_shutdown")
                    break
                await self._handle_ws_message(message)

    async def _handle_ws_message(self, message: str | bytes) -> None:
        if isinstance(message, (bytes, bytearray)):
            message = message.decode("utf-8", errors="replace")
        try:
            data = json.loads(message)
        except json.JSONDecodeError:
            logging.warning("Received malformed JSON frame")
            return

        msg_type = data.get("type")
        if msg_type == "temp_batch":
            self._handle_batch(data)
        elif msg_type == "info":
            logging.info("Device info: %s", data)
        elif msg_type == "error":
            logging.error("Device error: %s", data)

    def _handle_batch(self, frame: Dict[str, Any]) -> None:
        seq = int(frame.get("seq", 0))
        samples = frame.get("samples") or []
        regulating = bool(frame.get("regulating", False))
        step_test = bool(frame.get("step_test", False))
        duty_percent = int(frame.get("duty", 0))

        setpoint_c: Optional[float] = None
        if "setpoint_c" in frame and frame.get("setpoint_c") is not None:
            try:
                setpoint_c = float(frame.get("setpoint_c"))
            except (TypeError, ValueError):
                setpoint_c = None

        if self._last_seq is not None and seq != self._last_seq + 1:
            logging.warning("Batch sequence jump (expected %d got %d)", self._last_seq + 1, seq)
        self._last_seq = seq

        ts_iso = datetime.now(timezone.utc).isoformat()
        for sample in samples:
            try:
                ts_ms = int(sample.get("ts_ms"))
                temp_c = float(sample.get("temp_c"))
            except (TypeError, ValueError):
                continue
            record = SampleRecord(
                batch_seq=seq,
                ts_ms=ts_ms,
                ts_iso=ts_iso,
                temp_c=temp_c,
                regulating=regulating,
                setpoint_c=setpoint_c,
                duty_percent=duty_percent,
                step_test=step_test,
            )
            with self._lock:
                self._pending_records.append(record)
                self._pending_flush += 1
                if record.step_test:
                    if not self._was_step_test or self._reset_step_csv_pending:
                        self._pending_step_records.clear()
                        self._reset_step_csv_pending = True
                    self._pending_step_records.append(record)
                self._was_step_test = record.step_test

            if self._on_sample is not None:
                try:
                    self._on_sample(record)
                except Exception:
                    pass

        if self._pending_flush >= self.flush_threshold:
            self.flush()

    def _ensure_csv_open(self) -> None:
        if self._csv_fh is not None:
            return
        fieldnames = ["batch_seq", "ts_ms", "ts_iso", "temp_c", "setpoint_c", "regulating", "duty_percent", "step_test"]
        is_new = (not self.csv_path.exists()) or os.path.getsize(self.csv_path) == 0
        self._csv_fh = self.csv_path.open("a", newline="", encoding="utf-8")
        self._csv_writer = csv.DictWriter(self._csv_fh, fieldnames=fieldnames)
        if is_new:
            self._csv_writer.writeheader()

    def _open_step_csv_fresh(self) -> None:
        if self._step_fh is not None:
            try:
                self._step_fh.close()
            except Exception:
                pass
        self._step_fh = self.step_csv_path.open("w", newline="", encoding="utf-8")
        self._step_writer = csv.DictWriter(self._step_fh, fieldnames=["Time (min)", "Temperature (C)"])
        self._step_writer.writeheader()
        self._step_start_ms = None
        self._step_prev_ts_ms = None
        self._step_ts_offset_ms = 0

    def _ensure_step_csv_open(self) -> None:
        if self._step_fh is not None:
            return
        self._open_step_csv_fresh()

    def flush(self) -> None:
        with self._lock:
            new_samples = self._pending_records
            self._pending_records = []
            new_step = self._pending_step_records
            self._pending_step_records = []
            reset_step = self._reset_step_csv_pending
            self._reset_step_csv_pending = False
            self._pending_flush = 0

        if not new_samples and not new_step:
            return

        if new_samples:
            self._ensure_csv_open()
            assert self._csv_writer is not None and self._csv_fh is not None
            for rec in new_samples:
                self._csv_writer.writerow({
                    "batch_seq": rec.batch_seq,
                    "ts_ms": rec.ts_ms,
                    "ts_iso": rec.ts_iso,
                    "temp_c": f"{rec.temp_c:.2f}",
                    "setpoint_c": "" if rec.setpoint_c is None else f"{rec.setpoint_c:.2f}",
                    "regulating": 1 if rec.regulating else 0,
                    "duty_percent": rec.duty_percent,
                    "step_test": 1 if rec.step_test else 0,
                })
            self._csv_fh.flush()

        if new_step:
            if reset_step:
                self._open_step_csv_fresh()
            else:
                self._ensure_step_csv_open()
            assert self._step_writer is not None and self._step_fh is not None
            for rec in new_step:
                if self._step_prev_ts_ms is not None and rec.ts_ms < self._step_prev_ts_ms:
                    self._step_ts_offset_ms += self._step_prev_ts_ms
                self._step_prev_ts_ms = rec.ts_ms
                adjusted_ts_ms = rec.ts_ms + self._step_ts_offset_ms
                if self._step_start_ms is None:
                    self._step_start_ms = adjusted_ts_ms
                t_min = (adjusted_ts_ms - self._step_start_ms) / 60000.0
                self._step_writer.writerow({
                    "Time (min)": f"{t_min:.6f}",
                    "Temperature (C)": f"{rec.temp_c:.2f}",
                })
            self._step_fh.flush()

    def close(self) -> None:
        self.flush()
        for fh_attr, wr_attr in (("_csv_fh", "_csv_writer"), ("_step_fh", "_step_writer")):
            fh = getattr(self, fh_attr)
            if fh is not None:
                try:
                    fh.close()
                finally:
                    setattr(self, fh_attr, None)
                    setattr(self, wr_attr, None)


class LoggerManager:
    """Manages the background WebSocket logger thread and live history buffer."""

    def __init__(self) -> None:
        self.cfg = LoggerConfig()
        self._lock = threading.Lock()
        self._thread: Optional[threading.Thread] = None
        self._loop: Optional[asyncio.AbstractEventLoop] = None
        self._task: Optional[asyncio.Task[None]] = None
        self._logger: Optional[PIDWebSocketLogger] = None
        self._started = threading.Event()

        self.connected = False
        self.conn_text = "Idle"
        self.history: Deque[SampleRecord] = deque(maxlen=MAX_LIVE_SAMPLES)
        self.total_samples = 0
        self.data_version = 0
        self.base_ts_ms: Optional[int] = None
        self._last_raw_ts_ms: Optional[int] = None
        self._ts_offset_ms = 0
        self._rel_sec_history: Deque[float] = deque(maxlen=MAX_LIVE_SAMPLES)

        # Step test tracking
        self.calib_recording = False
        self.calib_sample_count = 0
        self.calib_status = "Idle"
        self.calib_duty = 50.0
        self.active_step_csv: Optional[Path] = None

    @property
    def running(self) -> bool:
        return self._thread is not None and self._thread.is_alive() and self._task is not None

    def clear_live_history(self) -> None:
        with self._lock:
            self.history.clear()
            self._rel_sec_history.clear()
            self.base_ts_ms = None
            self._last_raw_ts_ms = None
            self._ts_offset_ms = 0
            self.total_samples = 0
            self.data_version += 1

    def _on_sample(self, rec: SampleRecord) -> None:
        with self._lock:
            if self._last_raw_ts_ms is not None and rec.ts_ms < self._last_raw_ts_ms:
                self._ts_offset_ms += self._last_raw_ts_ms
            self._last_raw_ts_ms = rec.ts_ms
            adj_ms = rec.ts_ms + self._ts_offset_ms
            if self.base_ts_ms is None:
                self.base_ts_ms = adj_ms
            rel_sec = (adj_ms - self.base_ts_ms) / 1000.0
            self.history.append(rec)
            self._rel_sec_history.append(rel_sec)
            self.total_samples += 1
            self.data_version += 1

            if self.calib_recording:
                if rec.step_test:
                    self.calib_sample_count += 1
                    self.calib_status = (
                        f"Recording ({self.calib_sample_count} samples, "
                        f"T={rec.temp_c:.1f} °C, duty={rec.duty_percent}%)"
                    )
                elif self.calib_sample_count > 0 and not rec.regulating:
                    self.calib_recording = False
                    step_path = self.cfg.output_dir / "step_response.csv"
                    self.active_step_csv = step_path
                    self.calib_status = (
                        f"Finished ({self.calib_sample_count} samples → {step_path.name})"
                    )
                    logging.info("Step test finished: %d samples saved to %s", self.calib_sample_count, step_path)

    def _on_status(self, connected: bool, msg: str) -> None:
        with self._lock:
            self.connected = connected
            self.conn_text = msg

    def start(self, cfg: LoggerConfig, reset_history: bool = False) -> None:
        if self.running:
            self.stop()
        self.cfg = cfg
        if reset_history:
            self.clear_live_history()
        self._started.clear()
        self._on_status(False, "Starting...")

        def _thread_main() -> None:
            loop = asyncio.new_event_loop()
            asyncio.set_event_loop(loop)
            self._loop = loop
            self._logger = PIDWebSocketLogger(
                url=cfg.ws_url(),
                output_dir=cfg.output_dir,
                flush_threshold=cfg.flush_count,
                reconnect_delay=cfg.reconnect_delay,
                logging_interval_ms=cfg.logging_interval_ms,
                on_sample=self._on_sample,
                on_status=self._on_status,
            )

            async def _run_and_flush() -> None:
                try:
                    await self._logger.run()
                finally:
                    try:
                        self._logger.close()
                    except Exception as exc:
                        logging.error("Close failed: %s", exc)

            self._task = loop.create_task(_run_and_flush())
            self._started.set()
            try:
                loop.run_forever()
            finally:
                pending = asyncio.all_tasks(loop=loop)
                for task in pending:
                    task.cancel()
                try:
                    loop.run_until_complete(asyncio.gather(*pending, return_exceptions=True))
                finally:
                    loop.close()

        self._thread = threading.Thread(target=_thread_main, name="pid_ws_logger_loop", daemon=True)
        self._thread.start()
        self._started.wait(timeout=2.0)

    def stop(self) -> None:
        if not self.running or self._loop is None:
            self._on_status(False, "Stopped")
            return
        loop = self._loop

        async def _shutdown() -> None:
            if self._logger is not None:
                self._logger.request_stop()
            if self._task is not None:
                self._task.cancel()
                try:
                    await self._task
                except (asyncio.CancelledError, Exception):
                    pass
            loop.stop()

        fut = asyncio.run_coroutine_threadsafe(_shutdown(), loop)
        try:
            fut.result(timeout=3.0)
        except Exception:
            loop.call_soon_threadsafe(loop.stop)
        if self._thread is not None:
            self._thread.join(timeout=2.0)
        self._thread = None
        self._loop = None
        self._task = None
        self._logger = None
        self._on_status(False, "Stopped")

    def flush_now(self) -> None:
        if self._logger is not None:
            self._logger.flush()

    def arm_new_step_test(self, duty: float, max_temp: float, max_sec: int) -> None:
        with self._lock:
            self.calib_duty = duty
            self.calib_sample_count = 0
            self.calib_recording = True
            self.calib_status = f"Starting ({duty:.0f}%, cutoff {max_temp:.1f} °C / {max_sec}s)..."
        if self._logger is not None:
            self._logger.arm_new_step_csv()

    def cancel_step_recording(self) -> None:
        with self._lock:
            if self.calib_recording:
                self.calib_recording = False
                if self.calib_sample_count > 0:
                    step_path = self.cfg.output_dir / "step_response.csv"
                    self.active_step_csv = step_path
                    self.calib_status = f"Stopped ({self.calib_sample_count} samples → {step_path.name})"
                else:
                    self.calib_status = "Stopped"

    def snapshot_live_series(self) -> Tuple[int, Optional[SampleRecord], List[List[Optional[float]]], List[List[Optional[float]]], List[List[Optional[float]]], float]:
        """Return (version, last_sample, temp_pts, sp_pts, duty_pts, max_rel_sec)."""
        with self._lock:
            ver = self.data_version
            if not self.history:
                return ver, None, [], [], [], 0.0
            last = self.history[-1]
            n = len(self.history)
            idx = downsample_indices(n, MAX_CHART_POINTS)
            records = list(self.history)
            times = list(self._rel_sec_history)
            max_sec = times[-1]

        temp_pts: List[List[Optional[float]]] = []
        sp_pts: List[List[Optional[float]]] = []
        duty_pts: List[List[Optional[float]]] = []
        for i in idx:
            r = records[i]
            t = round(times[i], 2)
            temp_pts.append([t, round(r.temp_c, 2)])
            sp_pts.append([t, round(r.setpoint_c, 2) if r.setpoint_c is not None else None])
            duty_pts.append([t, float(r.duty_percent)])
        return ver, last, temp_pts, sp_pts, duty_pts, max_sec


# Shared singleton backend state (single-device local tool)
LOG_BUFFER = UILogBuffer()
MANAGER = LoggerManager()


def _configure_logging() -> None:
    root = logging.getLogger()
    root.setLevel(logging.INFO)
    for h in list(root.handlers):
        if isinstance(h, UILogBuffer):
            return
    LOG_BUFFER.setFormatter(logging.Formatter("[%(asctime)s] %(levelname)s: %(message)s", "%H:%M:%S"))
    root.addHandler(LOG_BUFFER)


def _live_chart_options() -> Dict[str, Any]:
    return {
        "animation": False,
        "tooltip": {"trigger": "axis", "axisPointer": {"type": "cross"}},
        "legend": {"top": 0, "data": ["Temperature (°C)", "Setpoint / Cutoff (°C)", "Duty (%)"]},
        "toolbox": {
            "right": 10,
            "feature": {
                "dataZoom": {"yAxisIndex": "none", "title": {"zoom": "Box zoom", "back": "Undo zoom"}},
                "restore": {"title": "Reset zoom"},
                "saveAsImage": {"title": "Save PNG"},
            },
        },
        "grid": {"left": 52, "right": 52, "top": 38, "bottom": 68},
        "xAxis": {
            "type": "value",
            "name": "Time (s)",
            "nameLocation": "middle",
            "nameGap": 24,
            "min": 0,
        },
        "yAxis": [
            {"type": "value", "name": "Temp (°C)", "scale": True},
            {"type": "value", "name": "Duty (%)", "min": 0, "max": 100, "splitLine": {"show": False}},
        ],
        "dataZoom": [
            {"type": "inside", "xAxisIndex": 0, "filterMode": "none"},
            {"type": "slider", "xAxisIndex": 0, "bottom": 8, "height": 22, "filterMode": "none"},
        ],
        "series": [
            {
                "name": "Temperature (°C)",
                "type": "line",
                "showSymbol": False,
                "lineStyle": {"width": 2, "color": "#ea580c"},
                "itemStyle": {"color": "#ea580c"},
                "data": [],
            },
            {
                "name": "Setpoint / Cutoff (°C)",
                "type": "line",
                "showSymbol": False,
                "lineStyle": {"width": 1.6, "type": "dashed", "color": "#2563eb"},
                "itemStyle": {"color": "#2563eb"},
                "data": [],
            },
            {
                "name": "Duty (%)",
                "type": "line",
                "step": "end",
                "yAxisIndex": 1,
                "showSymbol": False,
                "lineStyle": {"width": 1.2, "color": "#64748b"},
                "itemStyle": {"color": "#64748b"},
                "areaStyle": {"color": "rgba(100, 116, 139, 0.12)"},
                "data": [],
            },
        ],
    }


def _fit_chart_options() -> Dict[str, Any]:
    return {
        "animation": False,
        "tooltip": {"trigger": "axis"},
        "legend": {"top": 0, "data": ["Measured (°C)", "FOPDT Model (°C)"]},
        "grid": {"left": 52, "right": 20, "top": 36, "bottom": 42},
        "xAxis": {"type": "value", "name": "Time (min)", "nameLocation": "middle", "nameGap": 24},
        "yAxis": {"type": "value", "name": "Temp (°C)", "scale": True},
        "dataZoom": [{"type": "inside", "xAxisIndex": 0}],
        "series": [
            {
                "name": "Measured (°C)",
                "type": "line",
                "showSymbol": False,
                "lineStyle": {"width": 2, "color": "#2563eb"},
                "itemStyle": {"color": "#2563eb"},
                "data": [],
            },
            {
                "name": "FOPDT Model (°C)",
                "type": "line",
                "showSymbol": False,
                "lineStyle": {"width": 2, "type": "dashed", "color": "#dc2626"},
                "itemStyle": {"color": "#dc2626"},
                "data": [],
            },
        ],
    }


def _preview_chart_options(title: str) -> Dict[str, Any]:
    return {
        "animation": False,
        "title": {"text": title, "left": 4, "top": 0, "textStyle": {"fontSize": 13, "fontWeight": 600}},
        "tooltip": {"trigger": "axis", "axisPointer": {"type": "cross"}},
        "legend": {"top": 22, "type": "scroll", "data": []},
        "toolbox": {
            "right": 8,
            "feature": {
                "dataZoom": {"yAxisIndex": "none", "title": {"zoom": "Box zoom", "back": "Undo"}},
                "restore": {"title": "Reset"},
                "saveAsImage": {"title": "PNG"},
            },
        },
        "grid": {"left": 50, "right": 48, "top": 54, "bottom": 58},
        "xAxis": {"type": "value", "name": "Time (min)", "nameLocation": "middle", "nameGap": 22},
        "yAxis": [
            {"type": "value", "name": "Temp (°C)", "scale": True},
            {"type": "value", "name": "Duty (%)", "min": 0, "max": 100, "splitLine": {"show": False}},
        ],
        "dataZoom": [
            {"type": "inside", "xAxisIndex": 0, "filterMode": "none"},
            {"type": "slider", "xAxisIndex": 0, "bottom": 6, "height": 18, "filterMode": "none"},
        ],
        "series": [],
    }


def _build_preview_series(
    results: Dict[str, SimSeriesResult],
    selected_method: str,
    compare_all: bool,
    show_duty: bool,
) -> Tuple[List[str], List[Dict[str, Any]]]:
    """Build ECharts legend & series list for step or profile simulation preview."""
    if not results:
        return [], []
    legend: List[str] = []
    series: List[Dict[str, Any]] = []

    ref = results.get(selected_method) or next(iter(results.values()))
    legend.append("Setpoint (°C)")
    series.append({
        "name": "Setpoint (°C)",
        "type": "line",
        "showSymbol": False,
        "lineStyle": {"width": 1.8, "type": "dashed", "color": "#111827"},
        "itemStyle": {"color": "#111827"},
        "data": [[t, s] for t, s in zip(ref.time_min, ref.setpoint_c)],
    })

    keys = list(results.keys()) if compare_all else [k for k in (selected_method,) if k in results]
    for key in keys:
        sim = results[key]
        is_sel = key == selected_method
        color = METHOD_COLORS.get(key, "#475569")
        name = f"{sim.label}"
        legend.append(name)
        series.append({
            "name": name,
            "type": "line",
            "showSymbol": False,
            "z": 5 if is_sel else 2,
            "lineStyle": {
                "width": 2.8 if is_sel else 1.4,
                "color": color,
                "opacity": 1.0 if is_sel else 0.45,
            },
            "itemStyle": {"color": color},
            "data": [[t, y] for t, y in zip(sim.time_min, sim.temp_c)],
        })

    if show_duty and selected_method in results:
        sel = results[selected_method]
        duty_name = f"Duty % ({sel.label})"
        legend.append(duty_name)
        series.append({
            "name": duty_name,
            "type": "line",
            "step": "end",
            "yAxisIndex": 1,
            "showSymbol": False,
            "lineStyle": {"width": 1.2, "color": "#64748b"},
            "itemStyle": {"color": "#64748b"},
            "areaStyle": {"color": "rgba(100, 116, 139, 0.14)"},
            "data": [[t, d] for t, d in zip(sel.time_min, sel.duty_pct)],
        })

    return legend, series


def _build_nicegui_page(app: Any, ui: Any) -> None:
    @ui.page("/")
    def index_page() -> None:
        _configure_logging()
        ui.colors(primary="#ea580c", secondary="#475569", accent="#2563eb")
        ui.page_title("PidReg Logger & PID Calibrator")

        # Per-tab UI state
        last_live_ver = -1
        last_log_ver = -1
        current_range_sec: Optional[float] = 300.0  # None = All
        auto_follow = True
        programmatic_zoom_until = 0.0

        range_buttons: List[Tuple[Any, Optional[float]]] = []
        state: Dict[str, Any] = {
            "fit": None,
            "methods": {},  # method -> (Kp, Ki, Kd)
            "step_sims": {},  # method -> SimSeriesResult
            "profile_sims": {},  # method -> SimSeriesResult
            "selected_method": "lambda",
            "step_csv_path": (
                MANAGER.active_step_csv
                if MANAGER.active_step_csv and MANAGER.active_step_csv.exists()
                else (DEFAULT_OUTPUT_DIR / "step_response.csv")
            ),
            "profile_name": "not loaded yet",
            "profile_schedule": None,
        }

        def get_cfg() -> LoggerConfig:
            out = Path(in_out_dir.value or str(DEFAULT_OUTPUT_DIR)).expanduser().resolve()
            return LoggerConfig(
                host=str(in_host.value or "192.168.4.1").strip(),
                port=int(in_port.value or 80),
                path=str(in_path.value or DEFAULT_WS_PATH).strip(),
                output_dir=out,
                flush_count=max(1, int(in_flush.value or 10)),
                reconnect_delay=max(0.5, float(in_reconnect.value or 2.0)),
                logging_interval_ms=max(100, int(in_interval.value or DEFAULT_INTERVAL_MS)),
            )

        # ────────────────────────── Header ──────────────────────────
        with ui.header().classes("bg-slate-900 text-white px-5 py-2.5 items-center justify-between shadow"):
            with ui.row().classes("items-center gap-3"):
                ui.icon("thermostat", size="md").classes("text-orange-400")
                ui.label("PidReg Logger & PID Calibrator").classes("text-lg font-semibold tracking-tight")
            with ui.row().classes("items-center gap-2"):
                badge_ws = ui.badge("Idle", color="grey-7").classes("text-xs px-2 py-1")
                badge_mode = ui.badge("IDLE", color="grey-8").classes("text-xs px-2 py-1")
                badge_temp = ui.badge("T: —", color="orange-8").classes("text-xs px-2 py-1 font-mono")
                badge_sp = ui.badge("SP: —", color="blue-8").classes("text-xs px-2 py-1 font-mono")
                badge_duty = ui.badge("Duty: —", color="blue-grey-7").classes("text-xs px-2 py-1 font-mono")
                badge_cnt = ui.badge("0 samples", color="slate-7").classes("text-xs px-2 py-1 font-mono")

        # ────────────────────────── Main Body ──────────────────────────
        with ui.column().classes("w-full max-w-[1440px] mx-auto p-4 gap-4"):

            # Row 1: Connection + Step Test Controls
            with ui.row().classes("w-full gap-4 items-stretch flex-wrap lg:flex-nowrap"):

                # Connection & Logging Card
                with ui.card().classes("flex-1 min-w-[340px] p-4"):
                    ui.label("Connection & Logging").classes("text-sm font-semibold text-slate-700 mb-2")
                    with ui.row().classes("w-full gap-2 items-end flex-wrap"):
                        in_host = ui.input("Device IP / Host", value=MANAGER.cfg.host).classes("flex-1 min-w-[160px]")
                        in_port = ui.number("Port", value=MANAGER.cfg.port, format="%.0f", min=1, max=65535).classes("w-20")

                    with ui.row().classes("w-full gap-2 mt-3 flex-wrap"):
                        btn_start = ui.button("Start Logging", icon="play_arrow", color="primary")
                        btn_stop = ui.button("Stop Logging", icon="stop", color="negative")
                        btn_stop.disable()
                        btn_open_web = ui.button("Open Device UI", icon="open_in_new").props("outline color=secondary")
                        btn_open_dir = ui.button("Open Logs", icon="folder_open").props("outline color=secondary")

                    with ui.expansion("Advanced log settings", icon="settings", value=False).classes("w-full mt-3 border border-slate-200 rounded-lg"):
                        with ui.row().classes("w-full gap-2 items-end flex-wrap p-2"):
                            in_path = ui.input("WS Path", value=MANAGER.cfg.path).classes("w-24")
                            in_interval = ui.number("Interval (ms)", value=MANAGER.cfg.logging_interval_ms, format="%.0f", min=100).classes("w-28")
                            in_flush = ui.number("Flush #", value=MANAGER.cfg.flush_count, format="%.0f", min=1).classes("w-20")
                            in_reconnect = ui.number("Retry (s)", value=MANAGER.cfg.reconnect_delay, format="%.1f", min=0.5).classes("w-20")
                            in_out_dir = ui.input("Output folder (temp_samples.csv + step_response.csv)", value=str(MANAGER.cfg.output_dir)).classes("w-full")

                # Step Test Card
                with ui.card().classes("flex-1 min-w-[340px] p-4"):
                    ui.label("Open-Loop Step Test").classes("text-sm font-semibold text-slate-700 mb-2")
                    with ui.row().classes("w-full gap-2 items-end flex-wrap"):
                        in_step_duty = ui.number("Duty (%)", value=50.0, min=1, max=100, step=5, format="%.0f").classes("w-24")
                        in_max_temp = ui.number("Max Temp (°C)", value=150.0, min=30, max=400, step=5, format="%.1f").classes("w-28")
                        in_max_sec = ui.number("Max Time (s)", value=300, min=10, max=3600, step=30, format="%.0f").classes("w-28")
                    with ui.row().classes("w-full gap-2 mt-3 flex-wrap"):
                        btn_step_start = ui.button("Start Step Test", icon="bolt", color="warning")
                        btn_heater_off = ui.button("Stop Heater (/off)", icon="power_settings_new", color="negative")
                        btn_read_pid = ui.button("Read Device PID", icon="download").props("outline color=secondary")
                    lbl_step_status = ui.label("Step test: Idle").classes("text-xs text-slate-600 mt-2")
                    ui.label("Each new step test cleanly overwrites step_response.csv. PWM resolution is fixed at 1% (20 ms @ 50 Hz).").classes("text-[11px] text-slate-400")

                    # On-device Relay Feedback Autotune (ESP32-C6)
                    with ui.expansion("On-Device Autotune (ESP32-C6 Relay Feedback)", icon="tune", value=True).classes("w-full mt-2 border border-orange-200 rounded-lg bg-orange-50/40"):
                        with ui.row().classes("w-full gap-2 items-end flex-wrap p-2"):
                            in_at_target = ui.number("Target (°C)", value=60.0, min=30, max=300, step=5, format="%.0f").classes("w-24")
                            in_at_hyst = ui.number("Hyst (±°C)", value=1.0, min=0.2, max=10, step=0.2, format="%.1f").classes("w-24")
                            in_at_out = ui.number("Relay Duty (%)", value=50, min=5, max=100, step=5, format="%.0f").classes("w-24")
                            in_at_cycles = ui.number("Cycles", value=4, min=3, max=8, step=1, format="%.0f").classes("w-20")
                            in_at_rule = ui.select(["tyreus-luyben", "no-overshoot"], value="tyreus-luyben", label="Rule").classes("w-36")
                            in_at_save = ui.checkbox("Auto-save NVS", value=False).classes("text-xs")
                        with ui.row().classes("w-full gap-2 px-2 pb-2 flex-wrap"):
                            btn_at_start = ui.button("Start Autotune", icon="play_arrow", color="accent").props("dense")
                            btn_at_stop = ui.button("Stop", icon="stop", color="negative").props("dense outline")
                            btn_at_poll = ui.button("Check Status", icon="refresh").props("dense outline color=secondary")
                            btn_at_preview = ui.button("Preview Result", icon="preview").props("dense outline color=primary")
                        lbl_at_status = ui.label("Autotune: idle").classes("text-xs text-slate-700 px-2 pb-2 font-mono")

            # Row 2: Live Telemetry Chart with full Zoom / Pan
            with ui.card().classes("w-full p-4"):
                with ui.row().classes("w-full items-center justify-between flex-wrap gap-2 mb-1"):
                    with ui.row().classes("items-center gap-2"):
                        ui.label("Live Telemetry").classes("text-sm font-semibold text-slate-700")
                        ui.label("(scroll wheel to zoom, drag slider to zoom out/pan)").classes("text-xs text-slate-400")
                    with ui.row().classes("items-center gap-1 flex-wrap"):
                        for lbl, sec in [("1m", 60.0), ("5m", 300.0), ("15m", 900.0), ("1h", 3600.0), ("All", None)]:
                            btn_r = ui.button(lbl).props("dense outline size=sm color=secondary")
                            range_buttons.append((btn_r, sec))
                        sw_live_duty = ui.switch("Show PWM duty", value=True).classes("ml-2 text-xs")
                        sw_follow = ui.switch("Auto-follow", value=True).classes("ml-2 text-xs")
                        btn_clear_live = ui.button("Clear", icon="delete_sweep").props("dense flat size=sm color=grey-7")

                live_chart = ui.echart(_live_chart_options()).classes("w-full h-[360px]")

                def _on_live_datazoom(_: Any) -> None:
                    nonlocal auto_follow
                    if time.monotonic() < programmatic_zoom_until:
                        return
                    if sw_follow.value:
                        auto_follow = False
                        sw_follow.value = False

                live_chart.on("chart:datazoom", _on_live_datazoom)

            # Row 3: PID Tuning & Closed-Loop Simulation Preview
            with ui.card().classes("w-full p-4 gap-3"):
                with ui.row().classes("w-full items-center justify-between flex-wrap gap-2"):
                    ui.label("PID Identification, Comparison & Preview").classes("text-sm font-semibold text-slate-700")
                    lbl_model = ui.label("No model identified yet — click Identify & Simulate").classes("text-xs text-slate-500 font-mono")

                # Clean operator toolbar (no cluttered upload boxes)
                with ui.row().classes("w-full gap-3 items-center flex-wrap"):
                    btn_identify = ui.button("Identify & Preview", icon="analytics", color="primary")
                    btn_load_prof_dev = ui.button("Load Profile from ESP32", icon="cloud_download").props("outline color=secondary")
                    sw_compare = ui.switch("Compare all", value=True).classes("text-xs")
                    sw_show_duty = ui.switch("Show duty %", value=True).classes("text-xs")
                    lbl_profile_info = ui.label(f"Profile: {state['profile_name']}").classes("text-xs text-slate-500 ml-auto")

                # Collapsible advanced tuning / simulation options
                with ui.expansion("Simulation & Advanced Settings (PWM, I-Zone, Soak wait, CSV path)", icon="tune", value=False).classes("w-full border border-slate-200 rounded-lg"):
                    with ui.row().classes("w-full gap-3 items-end flex-wrap p-2"):
                        in_sim_from = ui.number("Step From (°C)", value=25.0, step=5, format="%.0f").classes("w-24")
                        in_sim_to = ui.number("Step To (°C)", value=60.0, step=5, format="%.0f").classes("w-24")
                        in_sim_dur = ui.number("Step Dur (min)", value=15.0, min=2, max=120, step=5, format="%.0f").classes("w-24")
                        in_pwm_cycle = ui.number("PWM Cycle (s)", value=10.0, min=2, max=120, step=1, format="%.0f").classes("w-24")
                        in_izone = ui.number("I-Zone (°C)", value=15.0, min=0, max=200, step=1, format="%.1f").classes("w-24")
                        sw_soak_wait = ui.switch("Soak wait", value=False).classes("text-xs")
                        btn_resim = ui.button("Re-simulate", icon="refresh").props("dense outline color=primary")
                    with ui.row().classes("w-full gap-2 px-2 pb-2 items-end"):
                        in_calib_csv = ui.input("Step-response CSV (auto-uses latest step_response.csv)", value=str(state["step_csv_path"])).classes("flex-1")

                # Comparison table (click any row to select!)
                columns = [
                    {"name": "method", "label": "Method", "field": "label", "align": "left"},
                    {"name": "kp", "label": "Kp", "field": "kp", "align": "right"},
                    {"name": "ki", "label": "Ki", "field": "ki", "align": "right"},
                    {"name": "kd", "label": "Kd", "field": "kd", "align": "right"},
                    {"name": "rise", "label": "Step Rise (10→90%)", "field": "rise", "align": "right"},
                    {"name": "over", "label": "Overshoot %", "field": "over", "align": "right"},
                    {"name": "settle", "label": "Settling (±2%)", "field": "settle", "align": "right"},
                    {"name": "step_rmse", "label": "Step RMSE", "field": "step_rmse", "align": "right"},
                    {"name": "prof_rmse", "label": "Profile RMSE", "field": "prof_rmse", "align": "right"},
                ]
                tbl_methods = ui.table(
                    columns=columns,
                    rows=[],
                    row_key="method",
                    selection="single",
                ).classes("w-full").props("dense flat bordered")

                # Editable PID gains + Apply to Device
                with ui.row().classes("w-full gap-3 items-end flex-wrap pt-1"):
                    in_kp = ui.number("Kp", value=0.0, format="%.4f", step=0.1, min=0).classes("w-32")
                    in_ki = ui.number("Ki", value=0.0, format="%.6f", step=0.001, min=0).classes("w-36")
                    in_kd = ui.number("Kd", value=0.0, format="%.4f", step=0.1, min=0).classes("w-32")
                    btn_preview_manual = ui.button("Preview Manual PID", icon="preview").props("outline color=accent")
                    btn_write_pid = ui.button("Write PID to Device", icon="save", color="positive")

                # Preview charts: Step Preview + Profile Preview side-by-side
                with ui.row().classes("w-full gap-4 flex-wrap lg:flex-nowrap mt-1"):
                    step_sim_chart = ui.echart(_preview_chart_options("Closed-Loop Step Response Preview")).classes("flex-1 min-w-[340px] h-[340px]")
                    profile_sim_chart = ui.echart(_preview_chart_options("Loaded Profile Response Preview")).classes("flex-1 min-w-[340px] h-[340px]")

                # Collapsible Step Response Identification Fit chart
                with ui.expansion("Open-Loop Step Response Fit (Measured vs FOPDT Model)", icon="show_chart", value=False).classes("w-full border border-slate-200 rounded-lg"):
                    fit_chart = ui.echart(_fit_chart_options()).classes("w-full h-[280px]")

            # Row 4: Event Logs (collapsible)
            with ui.expansion("Event Logs", icon="terminal", value=False).classes("w-full bg-white border border-slate-200 rounded-lg shadow-sm"):
                with ui.row().classes("w-full justify-end px-2 pt-1"):
                    ui.button("Clear Logs", on_click=lambda: LOG_BUFFER.clear()).props("flat dense size=sm color=grey-7")
                txt_logs = ui.textarea().props("readonly outlined autogrow=false").classes("w-full font-mono text-xs").style("height: 190px")

        # ────────────────────────── Helper Callbacks ──────────────────────────

        def _open_folder(path: Path) -> None:
            try:
                path.mkdir(parents=True, exist_ok=True)
                if sys.platform.startswith("win"):
                    os.startfile(str(path))  # type: ignore[attr-defined]
                else:
                    ui.notify(f"Output directory: {path}", type="info")
            except Exception as exc:
                logging.error("Could not open folder %s: %s", path, exc)
                ui.notify(f"Could not open folder: {exc}", type="negative")

        def _apply_live_zoom(max_sec: float) -> None:
            nonlocal programmatic_zoom_until
            if max_sec <= 0:
                return
            programmatic_zoom_until = time.monotonic() + 0.6
            if current_range_sec is None:
                live_chart.run_chart_method("dispatchAction", {"type": "dataZoom", "dataZoomIndex": 0, "start": 0, "end": 100})
                live_chart.run_chart_method("dispatchAction", {"type": "dataZoom", "dataZoomIndex": 1, "start": 0, "end": 100})
            else:
                start_v = max(0.0, max_sec - current_range_sec)
                live_chart.run_chart_method("dispatchAction", {"type": "dataZoom", "dataZoomIndex": 0, "startValue": start_v, "endValue": max_sec})
                live_chart.run_chart_method("dispatchAction", {"type": "dataZoom", "dataZoomIndex": 1, "startValue": start_v, "endValue": max_sec})

        def _set_live_range(sec: Optional[float]) -> None:
            nonlocal current_range_sec, auto_follow
            current_range_sec = sec
            auto_follow = sec is not None
            sw_follow.value = auto_follow
            _, _, _, _, _, max_sec = MANAGER.snapshot_live_series()
            _apply_live_zoom(max_sec)

        def _on_follow_toggle() -> None:
            nonlocal auto_follow
            auto_follow = bool(sw_follow.value)
            if auto_follow:
                _, _, _, _, _, max_sec = MANAGER.snapshot_live_series()
                _apply_live_zoom(max_sec)

        def _on_live_duty_toggle() -> None:
            show_duty = bool(sw_live_duty.value)
            live_chart.options["legend"].setdefault("selected", {})["Duty (%)"] = show_duty
            live_chart.options["yAxis"][1]["show"] = show_duty
            live_chart.update()

        sw_live_duty.on_value_change(lambda _: _on_live_duty_toggle())

        sw_follow.on_value_change(lambda _: _on_follow_toggle())

        def _clear_live() -> None:
            nonlocal last_live_ver
            MANAGER.clear_live_history()
            last_live_ver = -1
            for s in live_chart.options["series"]:
                s["data"] = []
            live_chart.update()

        def _start_logging() -> None:
            try:
                cfg = get_cfg()
                MANAGER.start(cfg, reset_history=False)
                btn_start.disable()
                btn_stop.enable()
                ui.notify(f"Logging started → {cfg.ws_url()}", type="positive")
            except Exception as exc:
                logging.error("Start logging failed: %s", exc)
                ui.notify(f"Error: {exc}", type="negative")

        def _stop_logging() -> None:
            MANAGER.stop()
            btn_stop.disable()
            btn_start.enable()
            ui.notify("Logging stopped & CSV flushed", type="info")

        btn_start.on_click(_start_logging)
        btn_stop.on_click(_stop_logging)

        async def _start_step_test() -> None:
            try:
                cfg = get_cfg()
                duty = float(in_step_duty.value or 50.0)
                max_temp = float(in_max_temp.value or 80.0)
                max_sec = int(in_max_sec.value or 300)
                if not MANAGER.running or MANAGER.cfg.ws_url() != cfg.ws_url() or MANAGER.cfg.output_dir != cfg.output_dir:
                    MANAGER.start(cfg, reset_history=False)
                    btn_start.disable()
                    btn_stop.enable()
                MANAGER.arm_new_step_test(duty, max_temp, max_sec)
                resp = await asyncio.to_thread(
                    http_json,
                    "POST",
                    cfg.base_http() + "/step_test",
                    {"duty": duty, "max_temp_c": max_temp, "max_duration_sec": max_sec},
                )
                logging.info("Step test started: %s", resp)
                ui.notify(f"Step test started ({duty:.0f}%, max {max_temp:.0f} °C)", type="warning")
            except Exception as exc:
                MANAGER.cancel_step_recording()
                logging.error("Failed to start step test: %s", exc)
                ui.notify(f"Step test failed: {exc}", type="negative")

        async def _stop_heater() -> None:
            try:
                cfg = get_cfg()
                MANAGER.cancel_step_recording()
                MANAGER.flush_now()
                await asyncio.to_thread(http_json, "POST", cfg.base_http() + "/off")
                logging.info("Heater stopped (POST /off)")
                ui.notify("Heater stopped", type="info")
            except Exception as exc:
                logging.error("Failed to stop heater: %s", exc)
                ui.notify(f"Stop heater failed: {exc}", type="negative")

        async def _read_device_pid() -> None:
            try:
                cfg = get_cfg()
                data = await asyncio.to_thread(http_json, "GET", cfg.base_http() + "/pid")
                kp, ki, kd = float(data["kp"]), float(data["ki"]), float(data["kd"])
                in_kp.value = round(kp, 4)
                in_ki.value = round(ki, 6)
                in_kd.value = round(kd, 4)
                if "pwm_cycle" in data and data["pwm_cycle"]:
                    in_pwm_cycle.value = max(2.0, float(data["pwm_cycle"]))
                if "max_temp_c" in data:
                    in_max_temp.value = float(data["max_temp_c"])
                if "integral_zone_c" in data:
                    in_izone.value = float(data["integral_zone_c"])
                if "soak_wait" in data:
                    sw_soak_wait.value = bool(data["soak_wait"])
                state["methods"]["device"] = (kp, ki, kd)
                state["selected_method"] = "device"
                logging.info("Read device PID/settings: Kp=%.4f Ki=%.6f Kd=%.4f pwm=%ss max=%.1fC izone=%.1fC",
                             kp, ki, kd, data.get("pwm_cycle"), float(data.get("max_temp_c", 150)), float(data.get("integral_zone_c", 15)))
                ui.notify(f"Device PID loaded into comparison (Kp={kp:.3f}, Ki={ki:.5f}, Kd={kd:.3f})", type="positive")
                if state["fit"] is not None:
                    await _run_simulations()
            except Exception as exc:
                logging.error("Failed to read device PID: %s", exc)
                ui.notify(f"Read PID failed: {exc}", type="negative")

        async def _write_device_pid() -> None:
            try:
                kp = float(in_kp.value or 0.0)
                ki = float(in_ki.value or 0.0)
                kd = float(in_kd.value or 0.0)
                pwm_cycle = max(2, int(round(float(in_pwm_cycle.value or 10.0))))
                max_temp_c = float(in_max_temp.value or 150.0)
                izone_c = float(in_izone.value if in_izone.value is not None else 15.0)
                soak_wait = bool(sw_soak_wait.value)
                cfg = get_cfg()
                payload = {
                    "pid": {"kp": kp, "ki": ki, "kd": kd},
                    "pwm": {"cycle_sec": pwm_cycle},
                    "max_temp_c": max_temp_c,
                    "integral_zone_c": izone_c,
                    "soak_wait": soak_wait,
                }
                resp = await asyncio.to_thread(http_json, "POST", cfg.base_http() + "/save", payload)
                logging.info("Saved PID & safety settings to device NVS: %s", resp)
                ui.notify(f"Saved to NVS: Kp={kp:.3f}, Ki={ki:.5f}, Kd={kd:.3f} (PWM {pwm_cycle}s/1%, max {max_temp_c:.0f}°C)", type="positive")
            except Exception as exc:
                logging.error("Failed to write PID to device: %s", exc)
                ui.notify(f"Write PID failed: {exc}", type="negative")

        async def _start_autotune() -> None:
            try:
                cfg = get_cfg()
                if not MANAGER.running or MANAGER.cfg.ws_url() != cfg.ws_url():
                    MANAGER.start(cfg, reset_history=False)
                    btn_start.disable()
                    btn_stop.enable()
                payload = {
                    "target_c": float(in_at_target.value or 60.0),
                    "hysteresis_c": float(in_at_hyst.value or 1.0),
                    "output_pct": int(in_at_out.value or 50),
                    "max_temp_c": float(in_max_temp.value or 150.0),
                    "max_duration_sec": 1800,
                    "target_cycles": int(in_at_cycles.value or 4),
                    "rule": str(in_at_rule.value or "tyreus-luyben"),
                    "auto_save": bool(in_at_save.value),
                }
                resp = await asyncio.to_thread(http_json, "POST", cfg.base_http() + "/autotune", payload)
                state["at_polling"] = True
                lbl_at_status.text = f"Autotune: running ({payload['target_c']:.0f}°C ±{payload['hysteresis_c']:.1f}°C, {payload['output_pct']}%)"
                logging.info("Autotune started: %s", resp)
                ui.notify("On-device autotune started", type="warning")
            except Exception as exc:
                logging.error("Failed to start autotune: %s", exc)
                ui.notify(f"Autotune failed: {exc}", type="negative")

        async def _poll_autotune(silent: bool = False) -> None:
            try:
                cfg = get_cfg()
                data = await asyncio.to_thread(http_json, "GET", cfg.base_http() + "/autotune")
                st = data.get("state", "idle")
                if st == "done":
                    was_polling = bool(state.get("at_polling"))
                    state["at_polling"] = False
                    kp, ki, kd = float(data["kp"]), float(data["ki"]), float(data["kd"])
                    in_kp.value = round(kp, 4)
                    in_ki.value = round(ki, 6)
                    in_kd.value = round(kd, 4)
                    state["methods"]["autotune"] = (kp, ki, kd)
                    state["selected_method"] = "autotune"
                    lbl_at_status.text = (
                        f"DONE: Ku={data['ku']:.2f} Pu={data['pu_sec']:.1f}s -> "
                        f"Kp={kp:.4f} Ki={ki:.6f} Kd={kd:.4f}"
                    )
                    if state["fit"] is not None and (was_polling or not silent):
                        await _run_simulations()
                    if was_polling:
                        ui.notify(f"Autotune finished! Added to comparison (Kp={kp:.3f}, Ki={ki:.5f}, Kd={kd:.3f})", type="positive")
                elif st == "running":
                    state["at_polling"] = True
                    lbl_at_status.text = f"RUNNING: cycle {data.get('cycles_done', 0)}/{data.get('target_cycles', 4)}"
                elif st == "aborted":
                    state["at_polling"] = False
                    lbl_at_status.text = f"ABORTED: {data.get('error', '')}"
                else:
                    state["at_polling"] = False
                    lbl_at_status.text = "Autotune: idle"
            except Exception as exc:
                if not silent:
                    lbl_at_status.text = f"Status error: {exc}"

        async def _auto_poll_autotune() -> None:
            if state.get("at_polling"):
                await _poll_autotune(silent=True)

        async def _stop_autotune() -> None:
            state["at_polling"] = False
            await _stop_heater()
            lbl_at_status.text = "Autotune: stopped"

        async def _preview_autotune_result() -> None:
            await _poll_autotune(silent=False)
            if state["fit"] is not None and "autotune" in state["methods"]:
                state["selected_method"] = "autotune"
                await _run_simulations()
            else:
                await _preview_manual_pid()

        btn_at_start.on_click(_start_autotune)
        btn_at_stop.on_click(_stop_autotune)
        btn_at_poll.on_click(lambda: _poll_autotune(silent=False))
        btn_at_preview.on_click(_preview_autotune_result)
        ui.timer(2.5, _auto_poll_autotune)

        btn_step_start.on_click(_start_step_test)
        btn_heater_off.on_click(_stop_heater)
        btn_read_pid.on_click(_read_device_pid)

        def _refresh_preview_charts() -> None:
            sel = state["selected_method"]
            compare = bool(sw_compare.value)
            show_duty = bool(sw_show_duty.value)

            step_leg, step_ser = _build_preview_series(state["step_sims"], sel, compare, show_duty)
            step_sim_chart.options["legend"]["data"] = step_leg
            step_sim_chart.options["series"] = step_ser
            step_sim_chart.update()

            prof_leg, prof_ser = _build_preview_series(state["profile_sims"], sel, compare, show_duty)
            profile_sim_chart.options["legend"]["data"] = prof_leg
            profile_sim_chart.options["series"] = prof_ser
            profile_sim_chart.update()

        def _refresh_method_table() -> None:
            rows = []
            for key, (kp, ki, kd) in state["methods"].items():
                s_res: Optional[SimSeriesResult] = state["step_sims"].get(key)
                p_res: Optional[SimSeriesResult] = state["profile_sims"].get(key)
                rows.append({
                    "method": key,
                    "label": METHOD_LABELS.get(key, key),
                    "kp": f"{kp:.4f}",
                    "ki": f"{ki:.6f}",
                    "kd": f"{kd:.4f}",
                    "rise": fmt_seconds(s_res.rise_time_s) if s_res else "—",
                    "over": f"{s_res.overshoot_pct:.1f}%" if (s_res and s_res.overshoot_pct is not None) else "—",
                    "settle": fmt_seconds(s_res.settling_time_s) if s_res else "—",
                    "step_rmse": f"{s_res.rmse:.2f} °C" if s_res else "—",
                    "prof_rmse": f"{p_res.rmse:.2f} °C" if p_res else "—",
                })
            tbl_methods.rows = rows
            sel_row = [r for r in rows if r["method"] == state["selected_method"]]
            tbl_methods.selected = sel_row
            tbl_methods.update()

        def _on_table_select(e: Any) -> None:
            if not e.selection:
                return
            key = e.selection[0]["method"]
            state["selected_method"] = key
            if key in state["methods"]:
                kp, ki, kd = state["methods"][key]
                in_kp.value = round(kp, 4)
                in_ki.value = round(ki, 6)
                in_kd.value = round(kd, 4)
            _refresh_preview_charts()

        sw_compare.on_value_change(lambda _: _refresh_preview_charts())
        sw_show_duty.on_value_change(lambda _: _refresh_preview_charts())

        async def _run_simulations(extra_manual: Optional[Tuple[float, float, float]] = None) -> None:
            fit: Optional[FitResult] = state["fit"]
            if fit is None:
                ui.notify("Identify a step response CSV first", type="warning")
                return
            step_from = float(in_sim_from.value or 25.0)
            step_to = float(in_sim_to.value or 60.0)
            step_dur = max(2.0, float(in_sim_dur.value or 15.0))
            pwm_cycle = max(2.0, float(in_pwm_cycle.value or 10.0))
            izone_c = float(in_izone.value if in_izone.value is not None else 15.0)
            step_sched = build_step_schedule(step_from, step_to, step_dur, step_at_min=0.5)

            prof_sched: Optional[List[Tuple[float, float]]] = state["profile_schedule"]
            prof_dur = max(1.0, float(prof_sched[-1][0])) if prof_sched else 0.0

            methods_dict: Dict[str, Tuple[float, float, float]] = dict(state["methods"])
            if extra_manual is not None:
                methods_dict["manual"] = extra_manual
                state["methods"]["manual"] = extra_manual

            def _compute_all() -> Tuple[Dict[str, SimSeriesResult], Dict[str, SimSeriesResult]]:
                s_out: Dict[str, SimSeriesResult] = {}
                p_out: Dict[str, SimSeriesResult] = {}
                for m, gains in methods_dict.items():
                    s_out[m] = simulate_method(
                        fit, m, gains, step_sched, step_dur,
                        pwm_cycle=pwm_cycle, integral_zone_c=izone_c, is_step=True,
                        step_start_temp=step_from, step_target_temp=step_to, step_at_min=0.5,
                    )
                    if prof_sched:
                        p_out[m] = simulate_method(
                            fit, m, gains, prof_sched, prof_dur,
                            pwm_cycle=pwm_cycle, integral_zone_c=izone_c, is_step=False,
                        )
                return s_out, p_out

            s_sims, p_sims = await asyncio.to_thread(_compute_all)
            state["step_sims"] = s_sims
            state["profile_sims"] = p_sims
            _refresh_method_table()
            _refresh_preview_charts()

        async def _run_identify_and_sim() -> None:
            raw_path = str(in_calib_csv.value or "").strip()
            csv_path = Path(raw_path).expanduser()
            if not csv_path.exists():
                fallback = get_cfg().output_dir / "step_response.csv"
                if fallback.exists():
                    csv_path = fallback
                    in_calib_csv.value = str(fallback)
                else:
                    ui.notify(f"CSV not found: {csv_path}", type="negative")
                    return
            duty = float(in_step_duty.value or 50.0)
            try:
                fit = await asyncio.to_thread(identify_from_csv, csv_path, duty)
                raw_methods = calculate_all_pid_methods(fit.K_total, fit.tau_sec, fit.theta_sec)
                methods: Dict[str, Tuple[float, float, float]] = {
                    m: (raw_methods[m]["Kp"], raw_methods[m]["Ki"], raw_methods[m]["Kd"])
                    for m in TUNING_METHODS
                    if m in raw_methods
                }
                for extra_key in ("device", "autotune", "manual"):
                    if extra_key in state["methods"]:
                        methods[extra_key] = state["methods"][extra_key]

                state["fit"] = fit
                state["methods"] = methods
                if state["selected_method"] not in methods:
                    state["selected_method"] = "lambda"
                sel_kp, sel_ki, sel_kd = methods[state["selected_method"]]
                in_kp.value = round(sel_kp, 4)
                in_ki.value = round(sel_ki, 6)
                in_kd.value = round(sel_kd, 4)

                lbl_model.text = (
                    f"{fit.csv_name} (duty={fit.duty_percent:.0f}%) | "
                    f"K={fit.K_total:.2f}°C, τ={fit.tau_sec:.1f}s, θ={fit.theta_sec:.2f}s, T0={fit.T0:.1f}°C | "
                    f"R²={fit.r2:.4f}, RMSE={fit.rmse_c:.2f}°C"
                )
                fit_chart.options["series"][0]["data"] = [[t, y] for t, y in zip(fit.time_min, fit.measured_c)]
                fit_chart.options["series"][1]["data"] = [[t, y] for t, y in zip(fit.time_min, fit.model_c)]
                fit_chart.update()

                logging.info(
                    "Identified %s: K=%.2f, tau=%.1fs, theta=%.2fs, R2=%.4f",
                    fit.csv_name, fit.K_total, fit.tau_sec, fit.theta_sec, fit.r2,
                )
                if state["profile_schedule"] is None:
                    try:
                        cfg = get_cfg()
                        pdata = await asyncio.to_thread(http_json, "GET", cfg.base_http() + "/profile", None, 2.0)
                        knots = pdata.get("profile") or []
                        if len(knots) >= 2:
                            sched = [(float(k["time"]), float(k["temp"])) for k in knots]
                            state["profile_name"] = f"ESP32 /profile ({sched[-1][0]:.1f} min)"
                            state["profile_schedule"] = sched
                            lbl_profile_info.text = f"Profile: {state['profile_name']}"
                    except Exception:
                        lbl_profile_info.text = "Profile: click Load Profile from ESP32"
                await _run_simulations()
                ui.notify("Identification & previews updated", type="positive")
            except Exception as exc:
                logging.error("Identification failed: %s", exc)
                lbl_model.text = f"Error: {exc}"
                ui.notify(f"Identification failed: {exc}", type="negative")

        async def _preview_manual_pid() -> None:
            gains = (float(in_kp.value or 0.0), float(in_ki.value or 0.0), float(in_kd.value or 0.0))
            state["selected_method"] = "manual"
            await _run_simulations(extra_manual=gains)
            ui.notify("Previewing manual PID gains", type="info")

        async def _load_profile_from_device() -> None:
            try:
                cfg = get_cfg()
                data = await asyncio.to_thread(http_json, "GET", cfg.base_http() + "/profile")
                knots = data.get("profile") or []
                if len(knots) < 2:
                    raise ValueError("Device returned fewer than 2 profile points")
                sched = [(float(k["time"]), float(k["temp"])) for k in knots]
                state["profile_name"] = f"ESP32 /profile ({sched[-1][0]:.1f} min)"
                state["profile_schedule"] = sched
                lbl_profile_info.text = f"Profile: {state['profile_name']}"
                ui.notify("Loaded profile from ESP32", type="positive")
                if state["fit"] is not None:
                    await _run_simulations()
            except Exception as exc:
                logging.error("Failed to load device profile: %s", exc)
                ui.notify(f"Device profile failed: {exc}", type="negative")

        btn_open_web.on_click(lambda: ui.navigate.to(get_cfg().base_http() + "/", new_tab=True))
        btn_open_dir.on_click(lambda: _open_folder(get_cfg().output_dir))
        for btn_r, sec in range_buttons:
            btn_r.on_click(lambda _e, s=sec: _set_live_range(s))
        btn_clear_live.on_click(_clear_live)
        btn_identify.on_click(_run_identify_and_sim)
        btn_resim.on_click(lambda: _run_simulations())
        btn_load_prof_dev.on_click(_load_profile_from_device)
        tbl_methods.on_select(_on_table_select)
        btn_preview_manual.on_click(_preview_manual_pid)
        btn_write_pid.on_click(_write_device_pid)

        # ────────────────────────── Periodic UI Sync Timer ──────────────────────────
        def _sync_ui() -> None:
            nonlocal last_live_ver, last_log_ver

            # Connection & buttons
            if MANAGER.running:
                btn_start.disable()
                btn_stop.enable()
            else:
                btn_start.enable()
                btn_stop.disable()

            badge_ws.text = MANAGER.conn_text
            badge_ws.props(f"color={'positive' if MANAGER.connected else ('orange-8' if MANAGER.running else 'grey-7')}")
            lbl_step_status.text = f"Step test: {MANAGER.calib_status}"

            # Live telemetry chart
            ver, last, temp_pts, sp_pts, duty_pts, max_sec = MANAGER.snapshot_live_series()
            if last is not None:
                mode_txt = "STEP" if last.step_test else ("RUN" if last.regulating else "IDLE")
                mode_col = "amber-9" if last.step_test else ("green-8" if last.regulating else "grey-8")
                badge_mode.text = mode_txt
                badge_mode.props(f"color={mode_col}")
                badge_temp.text = f"T: {last.temp_c:.2f} °C"
                badge_sp.text = f"SP: {last.setpoint_c:.1f} °C" if last.setpoint_c is not None else "SP: —"
                badge_duty.text = f"Duty: {last.duty_percent}%"
                badge_cnt.text = f"{MANAGER.total_samples} samples"

            if ver != last_live_ver:
                last_live_ver = ver
                live_chart.options["series"][0]["data"] = temp_pts
                live_chart.options["series"][1]["data"] = sp_pts
                live_chart.options["series"][2]["data"] = duty_pts
                live_chart.update()
                if auto_follow and max_sec > 0:
                    _apply_live_zoom(max_sec)

            # Event logs
            log_ver, log_text = LOG_BUFFER.snapshot()
            if log_ver != last_log_ver:
                last_log_ver = log_ver
                txt_logs.value = log_text

        ui.timer(0.3, _sync_ui)

        # Auto-load existing step_response.csv preview on page open if present
        default_step = Path(state["step_csv_path"])
        if default_step.exists():
            ui.timer(0.1, _run_identify_and_sim, once=True)


def _on_shutdown() -> None:
    try:
        MANAGER.stop()
    except Exception:
        pass


def main() -> None:
    parser = argparse.ArgumentParser(description="PidReg NiceGUI WebSocket Logger & PID Calibrator")
    parser.add_argument("--host", default="127.0.0.1", help="Local UI bind host (default: 127.0.0.1)")
    parser.add_argument("--port", type=int, default=8080, help="Local UI port (default: 8080)")
    parser.add_argument("--no-browser", action="store_true", help="Do not automatically open the browser")
    parser.add_argument("--native", action="store_true", help="Open in a native desktop window (requires pywebview)")
    args = parser.parse_args()

    try:
        from nicegui import app, ui
    except ImportError as exc:  # pragma: no cover
        raise SystemExit(
            "NiceGUI is required for the logger UI.\n"
            "Install dependencies with:\n"
            "  pip install -r scripts/requirements.txt\n"
            "or (with uv):\n"
            "  uv pip install -r scripts/requirements.txt"
        ) from exc

    _configure_logging()
    _build_nicegui_page(app, ui)
    app.on_shutdown(_on_shutdown)
    ui.run(
        host=args.host,
        port=args.port,
        title="PidReg Logger & PID Calibrator",
        show=not args.no_browser,
        native=args.native,
        reload=False,
    )


if __name__ == "__main__":
    main()
