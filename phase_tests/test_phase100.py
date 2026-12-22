"""Phase 100 (t148/t149, report §136): plan-window action + narrower high-speed command band.
About 80 % of the 1-5 Hz content of the desired angle is replan noise. Above 70 -> 80 km/h the model action is blended to the
mean of the plan formula over action_t +/- 0.3 s (5 points, stateless), and the command band narrows 0.15 -> 0.10 deg.
Both are bypassed while steeringPressed. Below 70 km/h nothing changes.
Kill: drive_helpers.PLAN_WIN_HALF_S = 0.0 and CMD_HYSTERESIS_SPEEDS_MS / _V = [7, 12] / [0.50, 0.15]."""
import numpy as np
import pytest

import openpilot.selfdrive.controls.lib.drive_helpers as DH
from opendbc.car.hyundai.values import CarControllerParams as P

T = np.linspace(0.0, 10.0, 33) ** 2 / 10.0          # plan-like non-uniform time grid (0..10 s)


def plan(seed=0, k=0.002, v=27.0, noise=0.0):
  rng = np.random.default_rng(seed)
  yaws = k * v * T + noise * rng.standard_normal(T.size) * np.minimum(T, 1.0)
  rates = np.full(T.size, k * v)
  return yaws, rates


def test_shipped_values():
  assert DH.PLAN_WIN_HALF_S == 0.3 and DH.PLAN_WIN_SPEEDS_MS == (19.44, 22.22)
  assert list(P.CMD_HYSTERESIS_SPEEDS_MS) == [7.0, 12.0, 19.44, 22.22]
  assert list(P.CMD_HYSTERESIS_V) == [0.50, 0.15, 0.15, 0.10]
  assert P.CMD_HYSTERESIS_DEG == 0.15


@pytest.mark.parametrize("v", [5.0, 12.0, 19.0, 19.44])
def test_below_70_identical(v):
  y, r = plan(noise=2e-3, v=v)
  assert DH.get_curvature_from_plan_win(y, r, T, v, 0.385) == DH.get_curvature_from_plan(y, r, T, v, 0.385)


@pytest.mark.parametrize("v", [20.0, 25.0, 33.0])
def test_pressed_identical(v):
  y, r = plan(noise=2e-3, v=v)
  assert DH.get_curvature_from_plan_win(y, r, T, v, 0.385, pressed=True) == DH.get_curvature_from_plan(y, r, T, v, 0.385)


def test_kill_switch(monkeypatch):
  monkeypatch.setattr(DH, "PLAN_WIN_HALF_S", 0.0)
  y, r = plan(noise=2e-3)
  assert DH.get_curvature_from_plan_win(y, r, T, 27.0, 0.385) == DH.get_curvature_from_plan(y, r, T, 27.0, 0.385)


def test_steady_curve_unchanged():
  # a constant-curvature plan gives the same action at every horizon: the window must not bias steady curves
  y, r = plan(k=0.003, v=27.0)
  assert DH.get_curvature_from_plan_win(y, r, T, 27.0, 0.385) == pytest.approx(0.003, rel=1e-6)


def test_window_cuts_replan_noise():
  # frame-to-frame plan noise: the windowed action varies less than the single-point action
  a = [DH.get_curvature_from_plan(*plan(seed=s, noise=2e-3), T, 27.0, 0.385) for s in range(200)]
  b = [DH.get_curvature_from_plan_win(*plan(seed=s, noise=2e-3), T, 27.0, 0.385) for s in range(200)]
  assert np.std(b) < 0.8 * np.std(a)


def test_ramp_is_continuous():
  y, r = plan(noise=2e-3)
  ks = [DH.get_curvature_from_plan_win(y, r, T, v, 0.385) for v in np.linspace(19.0, 23.0, 81)]
  assert max(abs(np.diff(ks))) < 2e-4
  assert all(np.isfinite(ks))


def test_short_action_t_and_nonfinite():
  y, r = plan(noise=2e-3)
  assert np.isfinite(DH.get_curvature_from_plan_win(y, r, T, 27.0, 0.1))
  y2 = y.copy(); y2[5] = np.nan
  k = DH.get_curvature_from_plan_win(y2, r, T, 27.0, 0.385)
  assert k == DH.get_curvature_from_plan(y2, r, T, 27.0, 0.385) or np.isnan(k)


# car-controller level: band 0.10 at >= 80 km/h, 0.15 at <= 70 km/h, and back to 0.15 while pressed
@pytest.mark.parametrize("v,band", [(15.0, 0.15), (19.44, 0.15), (22.22, 0.10), (30.0, 0.10)])
def test_band_schedule(v, band):
  from phase_tests.harness import Sim
  s = Sim()
  for _ in range(300):
    s.step(v=v, cmd=0.0, wheel=0.0)
  for _ in range(300):
    s.step(v=v, cmd=band - 0.01, wheel=0.0)      # inside the band: absorbed
  assert s.cc.cmd_hyst == pytest.approx(0.0, abs=1e-6)
  for _ in range(5):
    s.step(v=v, cmd=band + 0.03, wheel=0.0)      # outside: the band edge moves
  assert s.cc.cmd_hyst == pytest.approx(0.03, abs=1e-6)


def test_pressed_keeps_old_band():
  from phase_tests.harness import Sim
  s = Sim()
  for _ in range(300):
    s.step(v=30.0, cmd=0.0, wheel=0.0, pressed=True)
  for _ in range(100):
    s.step(v=30.0, cmd=0.14, wheel=0.0, pressed=True)   # 0.14 is outside 0.10 but inside 0.15
  assert s.cc.cmd_hyst == pytest.approx(0.0, abs=1e-6)


def test_no_more_authority_while_pressed():
  # gain and output while pressed are identical to the pre-100 schedule
  from phase_tests.harness import Sim

  def run(new):
    old = (P.CMD_HYSTERESIS_SPEEDS_MS, P.CMD_HYSTERESIS_V)
    if not new:
      P.CMD_HYSTERESIS_SPEEDS_MS, P.CMD_HYSTERESIS_V = np.array([7.0, 12.0]), np.array([0.50, 0.15])
    try:
      s = Sim(); out = []
      rng = np.random.default_rng(3)
      for i in range(800):
        s.step(v=30.0, cmd=2.0 * np.sin(i / 60.0) + 0.05 * rng.standard_normal(), wheel=0.0, tq=200.0, pressed=True)
        out.append((s.cc.apply_angle_last, getattr(s.cc, "aci_gain", 0.0)))
      return out
    finally:
      P.CMD_HYSTERESIS_SPEEDS_MS, P.CMD_HYSTERESIS_V = old
  assert run(True) == run(False)
