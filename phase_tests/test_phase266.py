"""Same output while avoiding unneeded work in the CCNC steering cycle."""
from types import SimpleNamespace as NS

import numpy as np
import pytest

from opendbc.car.hyundai import carcontroller as cc
from phase_tests.harness import Sim
from phase_tests.test_control_compute import cd, mk_model
from tools.i6nv3_bench.phase266_equivalence import differences, interval


def test_zero_preview_interpolates_each_line_once(monkeypatch):
  m = mk_model()
  m.laneLines[1].y[0] -= .4
  m.position.y[0] += .3
  mf = cd._ModelFrame(m, 1)
  calls = []
  interp = np.interp
  monkeypatch.setattr(np, 'interp', lambda x, *args: calls.append(x) or interp(x, *args))
  c, ahead, plan, width, end = mf.lane_preview(0.)
  assert c == ahead and end == width
  assert plan == interp(0., m.position.x, m.position.y)
  assert calls == [0., 0., 0.]
  assert mf.lane_preview(2.) != mf.lane_preview(0.)
  assert len(calls) == 6


def test_hand_gap_skips_only_idle_conversion():
  cs = NS(steeringTorque=0., vEgo=20.)
  s = NS(desired_curvature=.01, curvature=0.)
  assert cd.Controls._hand_lane_gap(s, cs, .1, 0, False) == 0.
  assert not s._hlg_on and s._hlg_low == 0
  s.VM = NS(calc_curvature=lambda *_: .001)
  cs.steeringTorque = 150.
  cd.Controls._hand_lane_gap(s, cs, .9, cd.HAND_ON, False)
  assert s._hlg_on and s._hlg_cap is not None and s._hlg_low == 1
  s._hlg_on, s._hlg_cap = False, .002
  assert cd.Controls._hand_lane_gap(s, cs, .9, 0, False) > 0.
  assert s._hlg_cap > .002


@pytest.mark.parametrize('rain', [True, False])
@pytest.mark.parametrize('hist', [[float('nan'), 2.], [8., float('nan')], [2.5], [2.501], [2.]])
def test_relay_minimum_semantics(monkeypatch, rain, hist):
  monkeypatch.setattr(cc.CarControllerParams, 'RAIN_POSTFILTER', rain)
  s = NS(gw_tx_hist=hist, wire_tx_hist=[-1.], rpf_tx_hist=[2.], mzc_bus_c=1, cc_q=-1,
         la_q=0, pto_c=0, p145_kind=None, af_c=4, hlg_c=1)
  cs = NS(gw_req_valid=True, gw_req_lvl2=2, gw_req_angle=2.5)
  full = hist + s.wire_tx_hist + (s.rpf_tx_hist if rain else [])
  expected = min(abs(2.-a) for a in full) <= cc.CarControllerParams.GW_RELAY_TOL_DEG
  assert cc.CarController._gw_relayed(s, cs) is expected
  cs.gw_req_angle = float('nan')
  assert not cc.CarController._gw_relayed(s, cs)


def test_gain_schedule_uses_one_pair_and_one_dry_start(monkeypatch):
  p = cc.CarControllerParams
  sim = Sim()
  seen = []
  original = cc._interp
  monkeypatch.setattr(cc, '_interp', lambda v, x, y: seen.append(y) or original(v, x, y))
  grips = set()
  for tq in [0.]*10 + [650.]*30 + [0.]*30:
    seen.clear()
    sim.step(v=18., tq=tq)
    real = sim.cc.driver_pressed
    grips.add(real)
    assert any(y is p.ACIGAIN_GRIP_FLOOR35_V for y in seen) == real
    assert any(y is p.ACIGAIN_HANDSOFF_FLOOR_V for y in seen) != real
    assert sum(y is p.ACIGAIN_GRIP_START_V for y in seen) == 1
  assert grips == {False, True}


def test_replay_comparison_is_bitwise_except_timings():
  a = {'bus': np.array([0., 1.]), 'dt': np.array([10, 20])}
  assert not differences(a, {**a, 'dt': np.array([11, 21])})
  assert differences(a, {**a, 'bus': np.array([-0., 1.])}) == {'bus': 1}
  with pytest.raises(ValueError):
    differences(a, {'bus': a['bus']})


def test_replay_does_not_broadcast_or_accept_unknown_sample_times():
  data = {'T': np.arange(10.), 'model_t20': np.array([1., 5.])}
  assert interval(data, [1., 5.]) == (1, 10)
  for bad in ([], [1.], [1., 1.], [1., np.nan], [1., 4.], [1., 2., 3.]):
    with pytest.raises(ValueError):
      interval(data, bad)
  data['T'][3] = np.nan
  with pytest.raises(ValueError):
    interval(data, [1., 5.])


def test_missing_can_or_model_coverage_excluded_after_first_model():
  from tools.i6nv3_bench.phase266_equivalence import validate_source
  t = np.arange(100)*.01
  good = t[20::5]
  d = {'T': t, 'model_t20': good, 'can_valid': np.ones_like(t, bool)}
  assert validate_source(d, good) == (20, 100)
  for can in (np.ones(100), np.ones(99, bool)):
    with pytest.raises(ValueError, match='CAN'):
      validate_source({**d, 'can_valid': can}, good)
  for bad in (good[:-6], good[::6]):
    with pytest.raises(ValueError, match='coverage'):
      validate_source({**d, 'model_t20': bad}, bad)
