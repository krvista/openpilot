"""The entry trial must release immediately. Check residual effects in the paired downstream traces."""
from types import SimpleNamespace as NS

import numpy as np
import pytest

from tools.i6nv3_bench.phase253_stress import transition
from tools.i6nv3_bench.phase267_entry import reduction, trim


@pytest.mark.parametrize('sign', [-1, 1])
@pytest.mark.parametrize('mode', ['entry', 'upslope'])
def test_weight_bounds_and_exclusions(sign, mode):
  def weight(speed=25., peak=.002, lead=.0002, pole=.0004, action=0.):
    return reduction(mode, speed, (sign, peak, 1.), action*sign, sign*lead, sign*pole)
  assert 0. < weight() <= .16
  assert weight(speed=60/3.6) == weight(speed=110/3.6) == weight(speed=115/3.6) == 0.
  assert weight(peak=.0001) == weight(peak=float('nan')) == 0.
  assert weight(lead=-.0002) == weight(action=-.0004) == 0.
  if mode == 'upslope':
    assert weight(pole=.0001) == 0.


@pytest.mark.parametrize('interrupt', ['leftBlinker', 'rightBlinker', 'steeringPressed', 'hand', 'torque', 'can', 'rain'])
def test_filter_remains_nominal_and_cut_ends_at_interrupt(interrupt):
  def original(s, *_):
    s.n += 1
    s._ant_lp1, s._ant_lp2, s._ant_add_deg = .0004, .0002, -2.
    return s._ant_lp2
  cd = NS(Controls=NS(_anticipate=original), HAND_PRESS=2, HAND_ON=1)
  trial = trim(cd, 'entry')
  s = NS(n=0, sm={}, get_hand_flags=lambda sm: sm.get('flags', 0), _ant_entry=(1., .002, 1.), _ant_hold=0)
  cs = NS(steeringTorque=0., steeringPressed=False, vEgo=25., canValid=True)
  mf = NS(lane_min_p=.95, turn_desire=0.)

  def tick():
    return trial(s, mf, cs, 0., True)
  for _ in range(49):
    assert tick() == .0002
  assert tick() == pytest.approx(.00018)
  assert s._ant_add_deg == pytest.approx(-1.8) and (s._ant_lp1, s._ant_lp2) == (.0004, .0002)
  if interrupt == 'hand':
    s.sm['flags'] = 1
  elif interrupt == 'torque':
    cs.steeringTorque = -180.
  elif interrupt == 'can':
    cs.canValid = False
  elif interrupt == 'rain':
    s._rain_w_lane = 1.
  else:
    setattr(cs, interrupt, True)
  assert tick() == .0002 and s._ant_add_deg == -2. and s.n == 51


def test_actual_first_transition_separate_from_switch():
  a = {'idx': np.arange(4), 'gain': np.array([0., .1, .2, .2]), 'bus': np.array([2., 3., 3., 3.]),
       'bus_on': np.array([False, False, True, True])}
  b = {**a, 'bus': np.array([1., 4., 3., 3.]), 'bus_on': np.ones(4, bool), 'gain': np.array([.1, .25, .2, .2])}
  assert transition(a, b, 1) == {'gain_up': 1, 'active_up': 1, 'step_delta_deg': 2., 'gain_step_delta': .05}
  with pytest.raises(ValueError):
    transition(a, {**b, 'idx': a['idx'] + 1}, 1)


@pytest.mark.parametrize('mode', ['entry', 'upslope', 'rising'])
def test_replay_selects_the_correct_controller_and_restores_it(mode):
  from opendbc.car.hyundai.carcontroller import CarController
  from tools.i6nv3_bench.phase247_trials import experiment

  controls = NS(_anticipate=object())
  cd = NS(Controls=controls)
  env = NS(mk_controls=lambda: (None, cd, None))
  chain = NS(rc=NS(load_e184=lambda: env))
  lead, floor = controls._anticipate, CarController._press_floor
  with experiment(mode, chain):
    assert (controls._anticipate is lead) == (mode == 'rising')
    assert (CarController._press_floor is floor) == (mode != 'rising')
  assert controls._anticipate is lead and CarController._press_floor is floor


def test_history_window_never_precedes_model_or_drops_followup():
  from tools.i6nv3_bench.phase253_stress import replay_window
  wheel = np.ones((2, 1000))
  assert replay_window(6, wheel, 800, False) == (500, 850)
  assert replay_window(6, wheel, 800, True) == (6, 850)
  for i in (105, 951):
    with pytest.raises(ValueError):
      replay_window(6, wheel, i, True)

  wheel[1, :7] = np.nan
  assert replay_window(6, wheel, 800, True) == (7, 850)
  wheel[1, 45] = np.nan
  with pytest.raises(ValueError, match='missing wheel data'):
    replay_window(6, wheel, 800, True)
  wheel[:] = np.nan
  with pytest.raises(ValueError, match='missing wheel pair'):
    replay_window(6, wheel, 800, True)
