"""Offline only. The released controller must stay unchanged when the experiment ends."""
from types import SimpleNamespace as NS

import numpy as np
import pytest

from tools.i6nv3_bench.phase240_timing import reduced_entry, rs, s_integral
from tools.i6nv3_bench.phase241_grip import release_only


@pytest.mark.parametrize('side', (-1, 1))
@pytest.mark.parametrize('ramp', (1.8, 2.8))
def test_preview_matches_s_road(side, ramp):
  peak = side * .002
  road = rs.synthetic('s_curve', pre_s=5., k=peak, ramp_s=ramp, hold_s=3.)
  t = np.arange(len(road['k_road'])) * rs.DT - 5.
  np.testing.assert_allclose(s_integral(t, 1, ramp, 3., peak), road['k_road'], atol=1e-12)
  np.testing.assert_allclose(np.gradient(s_integral(t, 3, ramp, 3., peak), rs.DT) / 3,
                             s_integral(t, 2, ramp, 3., peak), atol=1e-7)


def test_bounded_trim_and_reversal_veto():
  kp = np.linspace(0., .002, 51)
  for sign in (1, -1):
    assert reduced_entry(.5, 25., sign*kp, .002) == pytest.approx(.45)
    for profile in (sign*(kp-.0005), sign*np.minimum(kp*4, .002), kp*np.nan):
      assert reduced_entry(.5, 25., profile, .002) == .5
    assert reduced_entry(.5, 20., sign*kp, .002) == .5


def test_recovery_is_output_only():
  state = NS(pf_gain=.060, pf_on=True, pf_age=8, pf_hold=.064)
  baseline = (.064, 2., True)
  step = release_only(lambda *args: baseline, NS(PRESS_FLOOR_F_RELEASE=.32, PRESS_FLOOR_RISE=.012))
  args = {'CS': None, 'lat_on': True, 'gain_tx': 0., 'bus_tx': 0., 'base_act': True, 'gate': True, 'blink': False, 'grip': False, 'hb': False,
          'hand': False, 'tqa': 15., 'req': 3., 'wheel': 0., 's2': .1, 'gov_can': None, 'meas': 0., 'v_kph': 80., 'wire_active': True}
  assert step(state, **args) == pytest.approx((.072, 2., True))
  assert state.pf_gain == .060
  for change in ({'hand': True}, {'grip': True}, {'hb': True}, {'blink': True}, {'gate': False}, {'tqa': 60.},
                 {'s2': None}, {'s2': -3.}, {'wheel': -3.}, {'base_act': False}, {'lat_on': False}):
    assert step(state, **(args | change)) == baseline


def test_demand_gap():
  from tools.i6nv3_bench.phase241_assist import demand_gap
  t = np.arange(12)*.05
  k = np.full_like(t, .004)
  off = np.zeros_like(t, dtype=bool)

  def runs(**changes):
    args = {'t': t, 'speed': np.full_like(t, 20.), 'model_k': k, 'actual_k': -k, 'active': ~off,
            'gain': np.ones_like(t), 'pressed': off, 'blinker': off, 'raw_torque': np.zeros_like(t)}
    return list(demand_gap(**(args | changes)))

  assert runs() == [(0, 12)]
  assert not runs(actual_k=k)
  assert not runs(t=t+(t >= .3))
  assert not runs(model_k=np.where(t < .3, k, -k), actual_k=k*0.)
  for key in ('pressed', 'blinker', 'raw_torque', 'gain', 'active'):
    mark = np.arange(12) == 6
    value = mark*120 if key == 'raw_torque' else ~mark if key in ('gain', 'active') else mark
    assert not runs(**{key: value})


def test_gap_recovery_experiment():
  from tools.i6nv3_bench.phase241_grip import quiet_gap
  state = NS(_hlg_on=True, VM=NS(calc_curvature=lambda *a: .001))
  cs = NS(steeringTorque=-50., vEgo=20., canValid=True)
  step = quiet_gap(lambda *a: -.002)
  for _ in range(29):
    assert step(state, cs, .4, 0, False) == -.002
  assert step(state, cs, .4, 0, False) == pytest.approx(-.00198)
  for _ in range(40):
    step(state, cs, .4, 0, False)
  assert step(state, cs, .4, 0, False) == pytest.approx(-.0016)
  assert step(state, cs, .4, 1, False) == -.002
  assert not state._bench_torque
  cs.steeringTorque = 120.
  assert step(state, cs, .4, 0, False) == -.002
  assert not state._bench_torque


def test_scan_out_of_order_and_invalid():
  from tools.i6nv3_bench.phase241_assist import scan

  def message(key, time, **values):
    return NS(which=lambda: key, logMonoTime=round(time * 1e9), valid=True, **{key: NS(**values)})

  events = []
  for i in reversed(range(12)):
    t = 1. + .05*i
    events.extend([message('modelV2', t+.005, action=NS(desiredCurvature=.005)),
                   message('carState', t, vEgo=20., steeringTorque=5., steeringPressed=False, leftBlinker=False,
                           rightBlinker=False, canValid=True),
                   message('carStateSP', t, finalBusActive=True, finalBusValid=True, finalBusGain=.99),
                   message('controlsState', t, curvature=0.)])
  assert list(scan(events)) == [(.005, .555)]
  events[24].valid = False
  assert not list(scan(events))
