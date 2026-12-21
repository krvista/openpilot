"""Phase 159: compare the compact path with the independent solve and filter updates on the same inputs."""
from types import SimpleNamespace

import numpy as np
import pytest

from phase_tests.test_noncontrol_controlsd_state import mk_model
from phase_tests.test_phase73 import term
import openpilot.selfdrive.controls.controlsd as cd


def test_fit_reuses_only_the_standard_grid(monkeypatch):
  assert cd.LANE_CENTER_COMPACT
  cd._lane_fit_matrix.cache_clear()
  for i, k in enumerate((0.003, -0.001)):
    m = mk_model(k, k_lane=k)
    m.laneLines[2].x[3] += 0.05 * i     # fresh right-line interpolation on every frame
    mf = cd._ModelFrame(m, i)
    got = mf.lane_fit(26.9)
    assert got is not None and mf.lane_fit(27.1) is got
    with monkeypatch.context() as patch:
      patch.setattr(cd, "LANE_CENTER_COMPACT", False)
      reference = cd._ModelFrame(m, i).lane_fit(27.0)
    np.testing.assert_allclose(got, reference, atol=1e-14, rtol=0)
  info = cd._lane_fit_matrix.cache_info()
  assert (info.misses, info.hits) == (1, 1)
  m.laneLines[1].x[3] += 0.125          # same n and endpoint, different left grid
  got = cd._ModelFrame(m, 2).lane_fit(27.0)
  assert cd._lane_fit_matrix.cache_info() == info
  monkeypatch.setattr(cd, "LANE_CENTER_COMPACT", False)
  assert got == cd._ModelFrame(m, 2).lane_fit(27.0)


def test_short_or_nonfinite_lanes_reject_a_warm_fit():
  assert cd._ModelFrame(mk_model(), 0).lane_fit(27.0) is not None
  short = mk_model()
  short.laneLines[2].x = short.laneLines[2].x[:8]
  short.laneLines[2].y = short.laneLines[2].y[:8]
  assert cd._ModelFrame(short, 1).lane_fit(27.0) is None
  assert cd._ModelFrame(mk_model(lane_nan_idx=2), 2).lane_fit(27.0) is None


@pytest.mark.parametrize("compact", [False, True])
def test_hand_integral_shared_only_for_matching_states(monkeypatch, compact):
  monkeypatch.setattr(cd, "LANE_CENTER_COMPACT", compact)
  step, calls = cd._step_lane_integral, []

  def counted(*args, **kwargs):
    calls.append(1)
    return step(*args, **kwargs)

  monkeypatch.setattr(cd, "_step_lane_integral", counted)
  _, s = term(mk_model(0.), n=30)
  assert s._lc_i == s._lcb_ih != 0.0
  assert len(calls) == (30 if compact else 60)
  assert hasattr(s, "_lc_rs") is not compact
  s._lcb_ih = -0.0001
  s._lcb_hq = 0
  s._learn_frozen = True
  before = s._lc_i
  out, s = term(mk_model(0.), n=1, s=s)
  assert s._lcb_ih == -0.0001 and s._lc_i == before
  assert out == pytest.approx(s._lc_p + s._lc_f + s._lcb_ih, abs=1e-16)


def test_combined_filter_preserves_components_and_output(monkeypatch):
  states = [SimpleNamespace(), SimpleNamespace()]
  for i in range(120):
    m = mk_model(0., k_lane=0.003 if i < 50 else -0.005)
    for line in m.laneLines[1:3]:
      line.y = [y + (0.25 if i < 60 else -0.4) for y in line.y]
    if i == 85:
      m.laneLineProbs[1] = float("nan")
    results = []
    for compact, state in enumerate(states):
      monkeypatch.setattr(cd, "LANE_CENTER_COMPACT", bool(compact))
      state._learn_frozen = 25 <= i < 45
      out, _ = term(m, v=10.0 if i >= 105 else 22.0, n=5, usable=not 70 <= i < 80, s=state)
      results.append((out, state._lc_p, state._lc_f, state._lc_i, state._lcb_ih, state._lc_wa))
    np.testing.assert_allclose(*results, atol=1e-15, rtol=0)
    if i == 20:
      assert abs(states[1]._lc_f) > 2e-5 and states[1]._lc_p != 0.0


@pytest.mark.parametrize("compact", [False, True])
def test_nonfinite_hand_reference_while_frozen(monkeypatch, compact):
  monkeypatch.setattr(cd, "LANE_CENTER_COMPACT", compact)
  s = SimpleNamespace(_lc_i=0.0002, _lcb_ih=float("nan"), _lcb_hq=0, _learn_frozen=True)
  out, _ = term(mk_model(0.), s=s, usable=False)
  assert out == 0.0002 and np.isnan(s._lcb_ih)
  s._learn_frozen = False
  out, _ = term(mk_model(0.), s=s, usable=False)
  assert out == 0.0 and s._lcb_ih == 0.0


@pytest.mark.parametrize("compact", [False, True])
def test_hand_reference_uses_recovered_avoidance_weight(monkeypatch, compact):
  monkeypatch.setattr(cd, "LANE_CENTER_COMPACT", compact)
  monkeypatch.setattr(cd, "LANE_AVOID_RELEASE", True)   # the Phase 83 weight (Phase 181 measured switching it off)
  s = SimpleNamespace(_lc_i=0.0002, _lcb_ih=0.0002, _lcb_hq=0, _lc_usual=float("inf"), _lc_wa=0.1, _lc_usual_n=2000)
  out, _ = term(mk_model(0.), s=s)
  assert s._lc_usual is None and s._lc_wa == 1.0
  assert s._lc_i == 0.0002
  assert out == s._lcb_ih == 0.0002 * (1.0 - cd.DT_CTRL / cd.LANE_CENTER_I_BLEED_S)
