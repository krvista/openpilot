"""controlsd helpers — _lookahead_curvature (the model's action with the non-finite
hold; its bounded-additive lookahead lead was removed in Phase 89), exercised as the
real unbound method on a minimal stub self (the curve-advisory ratio
_predicted_lat_accel_excess was removed in Phase 170)."""
import math
import types

import pytest

from phase_tests.harness_noncontrol import FakeParams  # noqa: F401 (stub install side effect)

import openpilot.selfdrive.controls.controlsd as cd


class StubSelf:
  _model_frame = cd.Controls._model_frame     # the per-model-frame cache is part of the real method's contract

  def __init__(self, desired_curvature=0.002):
    self.desired_curvature = desired_curvature
    self._model_nonfinite_frames = 0
    self._mf = None
    self.sm = types.SimpleNamespace(logMonoTime={})


def mk_model(xs, ys, fallback=0.002):
  return types.SimpleNamespace(
    action=types.SimpleNamespace(desiredCurvature=fallback),
    position=types.SimpleNamespace(x=list(xs), y=list(ys)),
  )


def parabola_model(k=0.01, n=15, dx=2.0, fallback=0.002):
  """y = k/2 x^2 -> curvature ~ k at x=0."""
  xs = [dx * i for i in range(n)]
  ys = [0.5 * k * x * x for x in xs]
  return mk_model(xs, ys, fallback=fallback)


def lookahead(s, m, v=None):
  return cd.Controls._lookahead_curvature(s, m)


class TestLookaheadCurvature:
  def test_nan_fallback_holds_last_command(self):
    # a non-finite model action must not propagate — it would poison the
    # recursive command state permanently (defect fixed in controlsd.py)
    s = StubSelf(desired_curvature=0.0042)
    m = parabola_model(fallback=float('nan'))
    out = lookahead(s, m, 15.0)
    assert out == pytest.approx(0.0042)
    assert math.isfinite(out)

  def test_inf_fallback_holds_last_command(self):
    s = StubSelf(desired_curvature=-0.001)
    m = parabola_model(fallback=float('inf'))
    assert lookahead(s, m, 15.0) == pytest.approx(-0.001)

  def test_sustained_nonfinite_model_ramps_to_straight(self):
    # a model that keeps emitting non-finite actions has no valid plan and
    # nothing downstream faults on it, so the held command must NOT latch
    # forever — it has to reach straight inside MODEL_NONFINITE_RAMP_END_S.
    s = StubSelf(desired_curvature=0.006)
    m = parabola_model(fallback=float('nan'))
    hold_frames = int(cd.MODEL_NONFINITE_HOLD_S / cd.DT_CTRL)
    for _ in range(hold_frames):
      out = lookahead(s, m, 20.0)
      assert out == pytest.approx(0.006)         # pure hold, no jerk
      s.desired_curvature = out                  # closes the loop as controlsd does
    for _ in range(int(cd.MODEL_NONFINITE_RAMP_END_S / cd.DT_CTRL)):
      out = lookahead(s, m, 20.0)
      assert math.isfinite(out) and abs(out) <= 0.006 + 1e-12
      s.desired_curvature = out
    assert out == pytest.approx(0.0, abs=1e-12)

  def test_nonfinite_counter_resets_on_clean_frame(self):
    s = StubSelf(desired_curvature=0.006)
    for _ in range(500):
      lookahead(s, parabola_model(fallback=float('nan')), 20.0)
    lookahead(s, parabola_model(fallback=0.002), 20.0)
    assert s._model_nonfinite_frames == 0
    assert lookahead(s, parabola_model(fallback=float('nan')), 20.0) == pytest.approx(0.006)

  def test_the_action_is_returned_whatever_the_plan_trajectory(self):
    for m in (mk_model([], [], fallback=0.003), mk_model([0, 1, 2, 3], [0, 0, 0, 0], fallback=0.003),
              parabola_model(k=0.05, fallback=0.003), parabola_model(k=-0.05, fallback=0.003),
              parabola_model(k=0.01, n=15, dx=0.05, fallback=0.003)):
      assert lookahead(StubSelf(), m) == 0.003
    m = parabola_model(fallback=0.003)
    m.position.y[7] = float('nan')
    assert lookahead(StubSelf(), m) == 0.003
    assert lookahead(StubSelf(), parabola_model(k=-0.05, fallback=-0.002)) == -0.002
