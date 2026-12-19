"""Check the 20 Hz model / 100 Hz controls boundary and the original NumPy limits."""
from types import SimpleNamespace

import numpy as np
import pytest

from phase_tests.test_latcontrol import make_lac, step
from phase_tests.test_noncontrol_controlsd_state import mk_model
from phase_tests.test_phase107 import curve, plan
from openpilot.selfdrive.controls import controlsd as cd
from openpilot.selfdrive.controls.lib import drive_helpers as dh


def test_lane_preview_reuses_only_fixed_geometry(monkeypatch):
  frame = cd._ModelFrame(mk_model(), 1)
  assert frame._pos is None
  x, coeffs = frame.fit24
  assert coeffs is not None and np.shares_memory(x, frame.position[0])
  interp = np.interp
  calls = []

  def traced(dist, xs, ys):
    calls.append(dist)
    return interp(dist, xs, ys)

  monkeypatch.setattr(np, 'interp', traced)
  left, right = frame.ref.laneLines[1:3]
  for d in range(5, 10):
    l, r = interp(d, left.x, left.y), interp(d, right.x, right.y)
    assert frame.lane_preview(d) == (0., (l + r) / 2, interp(d, *frame.position), 3.6, r - l)
  assert calls.count(0.) == 2
  assert frame.lane_preview(1e3) is None
  assert cd._ModelFrame(mk_model(lane_nan_idx=3), 2).lane_preview(5.) is None
  short = mk_model()
  short.laneLines[1].y.pop()
  assert cd._ModelFrame(short, 3).lane_preview(5.) is None


def test_curve_entry_recomputed_on_new_plan_only(monkeypatch):
  s = SimpleNamespace()
  calls = []
  entry = cd._curve_entry

  def traced(profile):
    calls.append(profile)
    return entry(profile)

  monkeypatch.setattr(cd, '_curve_entry', traced)
  for i, sign in enumerate((1., -1., 0.), 1):
    frame, _ = plan(22., curve(K=sign * 0.002), 4.8)
    for v in (22., 22.1, 22.2, 22.3, 22.4):
      profile = cd.Controls._ant_profile(s, frame, v)
      assert profile is calls[-1] and len(calls) == i
      assert (s._ant_entry[0] if s._ant_entry else 0.) == sign
  cd.Controls._ant_profile(s, cd._ModelFrame(mk_model(), 8), 22.)
  assert s._ant_kp is None and s._ant_entry is None


@pytest.mark.parametrize("dtype", [float, np.float32, np.float64])
def test_curvature_limits_match_numpy(dtype):
  for speed in (0., 1., 9., 35., 52.):
    for prev, target in ((0., 0.04), (0.02, -0.01), (-0.23, 0.01), (0.25, 0.), (np.nan, 0.), (0., np.nan)):
      for bank in (-0.05, 0., 0.04, np.nan):
        v, p, k, roll = map(dtype, (speed, prev, target, bank))
        v2 = max(v, dh.MIN_SPEED) ** 2
        delta = dh.MAX_LATERAL_JERK / v2 * dh.DT_CTRL
        jerk = np.clip(k, p - delta, p + delta)
        g = roll * dh.ACCELERATION_DUE_TO_GRAVITY
        a = dh.MAX_LATERAL_ACCEL_NO_ROLL
        accel = float(np.clip(jerk, (-a + g) / v2, (a + g) / v2))
        limit = float(np.clip(accel, -dh.MAX_CURVATURE, dh.MAX_CURVATURE))
        actual, limited = dh.clip_curvature(v, p, k, roll)
        assert actual.hex() == limit.hex()
        assert limited == (accel != jerk or limit != accel)


@pytest.mark.parametrize("speed", [np.float32(4.1), 5., 8., 10., 15., 18.])
def test_roll_interpolation_precision(speed):
  lac, _ = make_lac()
  observed = []
  vm = SimpleNamespace(get_steer_from_curvature=lambda k, v, roll: observed.append(roll) or 0.)
  step(lac, vm, v=speed, roll=0.05)
  assert observed == [0.05 * float(np.interp(speed, [0., 5., 10., 15.], [0., 0.2, 0.5, 1.]))]
