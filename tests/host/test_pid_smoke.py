"""Smoke tests for PID math/simulation in scripts/pid_ws_logger_gui.py.

``scripts/pid_ws_logger_gui.py`` lazy-imports ``nicegui`` and ``websockets``
so importing it for unit tests only requires ``numpy`` and ``pandas``.
"""

import math
import os
import sys
import unittest

REPO_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
sys.path.insert(0, os.path.join(REPO_ROOT, "scripts"))

try:
    import pid_ws_logger_gui as Pid  # noqa: E402  (path set up above)
except ImportError as exc:  # numpy/pandas not installed
    Pid = None  # type: ignore[assignment]
    _IMPORT_ERROR = exc
else:
    _IMPORT_ERROR = None


@unittest.skipIf(Pid is None, f"pid_ws_logger_gui dependencies unavailable: {_IMPORT_ERROR}")
class TestPidSmoke(unittest.TestCase):
    def test_thermal_process_step_rises(self):
        process = Pid.ThermalProcess(K=100.0, tau=60.0, theta=1.0, T_initial=20.0)
        temp = process.T_initial
        for _ in range(120):
            temp = process.step(100.0, 1.0)
        self.assertTrue(math.isfinite(temp))
        self.assertGreater(temp, 20.0)

    def test_pid_controller_output_clamped(self):
        controller = Pid.PIDController(Kp=10.0, Ki=0.0, Kd=0.0, dt=0.1)
        self.assertEqual(controller.compute(100.0, 0.0), 100.0)
        controller.reset()
        self.assertEqual(controller.compute(20.0, 20.0), 0.0)

    def test_calculate_pid_tuning_finite(self):
        kp, ki, kd = Pid.calculate_pid_tuning(
            K_total=80.0, tau=120.0, theta=5.0, method="cohen-coon"
        )
        for gain in (kp, ki, kd):
            self.assertTrue(math.isfinite(gain))
            self.assertGreaterEqual(gain, 0.0)

    def test_integral_zone_and_deriv_tau(self):
        ctrl = Pid.PIDController(
            Kp=1.0, Ki=1.0, Kd=1.0, dt=0.5, deriv_tau_s=1.0, integral_zone_c=10.0
        )
        # First call initializes P-only
        ctrl.compute_dt(100.0, 50.0, 0.5)
        # Outside integral zone (error=50 > 10): integral must remain 0
        ctrl.compute_dt(100.0, 50.0, 0.5)
        self.assertEqual(ctrl.integral, 0.0)
        # Inside integral zone (error=5 <= 10): integrates error * dt
        ctrl.compute_dt(55.0, 50.0, 0.5)
        self.assertAlmostEqual(ctrl.integral, 2.5, places=6)

    def test_simulate_quantizes_1pct_pwm(self):
        ctrl = Pid.PIDController(Kp=1.0, Ki=0.0, Kd=0.0, dt=0.1, deriv_tau_s=1.0)
        proc = Pid.ThermalProcess(K=50.0, tau=100.0, theta=2.0, T_initial=25.0)
        res = Pid.simulate_with_pwm(ctrl, proc, [(0.0, 27.3), (1.0, 27.3)], duration_min=1.0, pwm_cycle=2.0)
        for d in res["duty_cycle"]:
            self.assertEqual(d, round(d))


if __name__ == "__main__":
    unittest.main()
