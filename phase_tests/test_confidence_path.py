"""A/B contract for a per-instance path planner. No live vehicle interface."""
from types import SimpleNamespace

import pytest

from phase_tests.test_phase73 import model
from openpilot.selfdrive.controls import controlsd as cd
from openpilot.selfdrive.controls.lib.confidence_path import ConfidencePath


def frame(sigma=0.05, **kw):
  m = model(**kw)
  m.laneLineStds = [sigma] * 4
  f = cd._ModelFrame(m, 1)
  assert f.lane_preview(40.0)
  return f


def state(planner=None, frozen=False):
  return SimpleNamespace(confidence_path=planner, _hand_quiet=100, _learn_frozen=frozen)


def step(c, f, *, torque=0, blind=False, ok=True):
  cs = SimpleNamespace(vEgo=20., steeringPressed=False, steeringTorque=torque, leftBlindspot=blind, rightBlindspot=False)
  return cd.Controls._lane_center(c, f, cs, 0., ok)


def test_model_only_and_camera_offset():
  p = ConfidencePath()
  f = frame(centre=-cd.LANE_CENTER_BIAS_M, k_plan=.002)
  assert p.plan(f, 40., 1., cd.LANE_CENTER_BIAS_M).curvature_delta() == pytest.approx(0.)
  f = frame(centre=.2)
  out = p.plan(f, 40., 0., 0.)
  assert out.model_y == out.target_y
  assert out.curvature_delta() == 0.


def test_geometry_shared_but_weight_recomputed():
  p = ConfidencePath()
  f = frame(centre=.10)
  low = p.plan(f, 40., .3, 0.)
  high = p.plan(f, 40., 1., 0.)
  assert high.x == low.x
  assert high.target_y == pytest.approx([.085] * 5)
  assert high.curvature_delta() > 0
  assert low.curvature_delta() == pytest.approx(.3 * high.curvature_delta())
  assert p.plan(frame(centre=-.10), 40., 1., 0.).curvature_delta() == pytest.approx(-high.curvature_delta())


@pytest.mark.parametrize("sigma", [-1., .2, float("nan"), float("inf")])
def test_reject_bad_std(sigma):
  assert ConfidencePath().plan(frame(sigma), 40., 1., 0.) is None


@pytest.mark.parametrize("limit", [-.01, 1.01, float("nan")])
def test_reject_invalid_lane_limit(limit):
  with pytest.raises(ValueError):
    ConfidencePath(limit)


def test_conflicting_or_invalid_input():
  p = ConfidencePath()
  assert p.plan(frame(centre=1.), 40., 1., 0.).lane_weight == 0.
  assert p.plan(frame(width_far=5.), 40., 1., 0.) is None
  assert p.plan(frame(), 400., 1., 0.) is None
  f = frame()
  f.ref.laneLineProbs[2] = float("nan")
  assert p.plan(f, 40., 1., 0.) is None
  f = frame()
  f._lanes[0][1] = f._lanes[0][0]
  assert p.plan(f, 40., 1., 0.) is None


def test_probability_and_uncertainty_reduce_authority():
  results = []
  for prob, sigma in ((.95, .05), (.65, .05), (.65, .15)):
    c = state(ConfidencePath())
    step(c, frame(sigma, centre=.16, probs=prob))
    results.append(c.confidence_path.last.lane_weight)
  assert results[0] > results[1] > results[2] > 0.


def test_replaces_old_raw_lane_terms(monkeypatch):
  assert cd.Controls.confidence_path is None
  def unexpected(*args):
    pytest.fail("old lane fit ran on top of the single target")
  monkeypatch.setattr(cd, "_lane_raw_parts", unexpected)
  c = state(ConfidencePath())
  out = step(c, frame(centre=.15))
  assert out > 0 and c._lc_f == 0 and c._lc_e == 0
  assert abs(c._lc_p) <= cd.LANE_CENTER_ACC / 20.**2
  assert c.confidence_path.last is not None


@pytest.mark.parametrize("reason", ["hand", "torque", "blind", "dropout", "std", "rain", "release"])
def test_guard_matches_unmodified_input(reason):
  f = frame(.3 if reason == "std" else .05, centre=.19)
  a, b = [state(p, frozen=reason == "hand") for p in (None, ConfidencePath())]
  if reason == "rain":
    a._rain_w_lane = b._rain_w_lane = .5
  if reason == "release":
    a._hand_quiet = b._hand_quiet = 2
  for _ in range(20):
    kw = dict(torque=80 if reason == "torque" else 0, blind=reason == "blind", ok=reason != "dropout")
    assert step(a, f, **kw) == step(b, f, **kw)
  assert b.confidence_path.last is None


def test_arc_preserves_far_end_and_adjusts_near_end():
  p = ConfidencePath(use_action=True)
  f = frame(centre=.1)
  a = p.plan(f, 40., 1., 0., local_fit=(.1, 0., 0.), local_weight=1., action=.001)
  assert a.model_y[0] == pytest.approx(.2)
  assert a.target_y[0] == pytest.approx(.115)
  assert a.model_y[-1] == pytest.approx(0.)
  assert a.target_y[-1] == pytest.approx(.085)
  assert p.plan(f, 40., 1., 0., local_fit=None) is None
  assert p.plan(f, 40., 1., 0., local_fit=(0., 0., float("nan"))) is None


def test_arc_reuses_avoidance_geometry_and_limiter():
  c = state(ConfidencePath(use_action=True))
  f = frame(centre=.12)
  c._lc_wa = .4
  for _ in range(10):
    assert step(c, f) > 0
    assert 0 < c.confidence_path.last.lane_weight < .85
    assert c._lc_wh_out > 0
    assert c._lc_f == 0


def test_plan_before_preview_and_reject_bad_preview():
  p = ConfidencePath()
  m = model(centre=.13)
  m.laneLineStds = [.05] * 4
  f = cd._ModelFrame(m, 1)
  path = p.plan(f, 40., 1., -.13)
  assert path.curvature_delta() == pytest.approx(0.)
  assert p.plan(f, 40., 1., 0.).curvature_delta() > 0.
  assert p.plan(f, 40., 1., float("nan")) is None
  assert p.plan(f, float("nan"), 1., 0.) is None
  m.laneLines = []
  assert p.plan(cd._ModelFrame(m, 2), 40., 1., 0.) is None


def test_takeover_after_warmup_reuses_existing_filters():
  from copy import deepcopy
  c = state(ConfidencePath())
  f = frame(centre=.18)
  for _ in range(80):
    step(c, f)
  assert c.confidence_path.last is not None and c._lc_p > 0.
  ref = deepcopy(c)
  ref.confidence_path = None
  for _ in range(50):
    # Equal preceding filter states are essential. A cold baseline can differ.
    assert step(c, f, torque=120, ok=False) == step(ref, f, torque=120, ok=False)
    assert c.confidence_path.last is None
    assert c._lc_wh_out == ref._lc_wh_out
