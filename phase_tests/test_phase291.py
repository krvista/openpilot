"""High-speed preview trials run only in the offline bench."""
from types import SimpleNamespace as NS

import numpy as np
import pytest

from phase_tests.test_phase286 import setup_trial, source
from tools.i6nv3_bench.phase240_timing import simulate
from tools.i6nv3_bench.phase286_delay import windows
from tools.i6nv3_bench.phase287_adapt import Calibration, adaptive, fit
from tools.i6nv3_bench.phase287_bends import run
from tools.i6nv3_bench.phase291_cruise import coverage
from tools.i6nv3_bench.phase292_cruise import TRIALS, CruisePreview, check_boundaries, scenarios
from tools.i6nv3_bench.phase293_sweep import run as transition
from tools.i6nv3_bench.phase293_sweep import sweep


def archive():
  d = source()
  d.update(v=np.full(201, 126.), gas=np.zeros(201, bool), brake=np.zeros(201, bool), cruise=np.ones(201, bool),
           a_ego=np.zeros(201), cc_corner_add=np.full(201, .05))
  return d


def test_actual_speed_selects_band_and_old_calibration_stays_independent():
  d = archive()
  rows, observed = coverage(d, 'a', np.full(201, 130.))
  assert len(rows) == len(observed) == 1
  assert (rows[0]['lower_kph'], rows[0]['set_kph'], rows[0]['steady_s'], rows[0]['lead_s']) == (125, 130, 2., 2.)
  assert not list(windows(d, 'a'))
  with pytest.raises(ValueError, match='unusable'):
    fit(observed)
  with pytest.raises(ValueError, match='observation range'):
    list(windows(d, 'a', speed_range=(120., 135.)))


@pytest.mark.parametrize('key,value', [('cruise', False), ('gas', True), ('brake', True), ('lat', False),
                                       ('can_valid', False), ('v', 124.9), ('v', 130.)])
def test_high_speed_measurement_does_not_cross_boundaries(key, value):
  d = archive()
  d[key][67] = value
  rows, observed = coverage(d, 'a', np.full(201, 130.))
  assert not observed
  row, = [r for r in rows if r['lower_kph'] == 125]
  assert row['steady_s'] == pytest.approx(1.99)


def test_gaps_and_invalid_rlog_pair():
  d = archive()
  d['T'][101:] += 2.
  rows, observed = coverage(d, 'a', np.full(201, 100.))
  assert not observed and rows[0]['seconds'] == pytest.approx(1.99)
  for bad in (np.full(200, 130.), np.full(201, np.nan)):
    with pytest.raises(ValueError, match='invalid timeline'):
      coverage(d, 'a', bad)


def test_distance_is_continuous_and_no_learned_extrapolation():
  c = CruisePreview(distance=True)
  assert Calibration(.195, .215).seconds(115.) is None
  assert c.seconds(105.) == pytest.approx(.2)
  for v in (115., 120., 125., 126., 129.9):
    assert c.seconds(v)*v/3.6 == pytest.approx(.2*110./3.6)
  for v in (105., 115., 125.):
    assert abs(c.seconds(v-.0001)-c.seconds(v+.0001)) < 1e-6
  for v in (75., 130., 131., np.nan, np.inf):
    assert c.seconds(v) is None and c.speed_weight(v) == 0.
  assert c.speed_weight(125.) == 1.
  assert c.speed_weight(127.5) == pytest.approx(.5)
  w = [c.speed_weight(v) for v in np.linspace(125., 130., 101)]
  assert np.all(np.diff(w) < 0.) and w[-2] < .0004


@pytest.mark.parametrize('v', [115., 120., 125., 126., 128., 129., 130., 131.])
def test_velocity_changes_trajectory_only_inside_envelope(v):
  rows = run(((v, 1, 'nominal', 1.2, 12, 1.7, 'clear'), .045, TRIALS, CruisePreview(distance=True)))
  check_boundaries(rows)
  assert all(bool(r['used']) == (v < 130.) for r in rows)


def test_boundary_failure_cannot_be_silently_scored():
  with pytest.raises(ValueError, match='outside'):
    check_boundaries([{'kph': 130., 'used': 1}])
  with pytest.raises(ValueError, match='trajectory changed'):
    check_boundaries([{'kph': 130., 'used': 0, 'base_a': 0., 'trial_a': .01}])
  for separate in (False, True):
    for bends in (True, False):
      grid = list(scenarios(bends, separate))
      assert len(set(grid)) == len(grid) == 160


@pytest.mark.parametrize('block', ['leftBlinker', 'rightBlinker', 'steeringTorque', 'steeringPressed', 'lane_change', 'speed'])
def test_rearm_after_speed_or_intervention_requires_clean_history(block):
  s, mf, cs, _ = setup_trial('retime')
  cd = NS(Controls=NS(_anticipate=lambda *_: .00015), LaneChangeState=NS(off=0), ANT_ENTRY_CAP_DEG=1.)
  cs.vEgo = 126./3.6
  trial = adaptive(cd, 'retime', CruisePreview(True, 50), [0])
  s._ant_add_deg = -.75

  def step():
    return trial(s, mf, cs, .0001, True)

  assert all(step() == .00015 for _ in range(100))
  assert step() < .00015
  if block == 'speed':
    cs.vEgo = 130./3.6
  elif block == 'lane_change':
    mf.lane_change_state = 1
  else:
    setattr(cs, block, -180. if block == 'steeringTorque' else True)
  assert step() == .00015 and (s._timing_lag, s._timing_clear) == (0., 0)
  _, mf, cs, _ = setup_trial('retime')
  cs.vEgo = 126./3.6
  assert all(step() == .00015 for _ in range(100))
  assert 0. < .00015-step() < 1e-7


def test_speed_trace_validation_and_upper_boundary_chatter():
  case = (130, -1, 'nominal', 1.2, 14, 1.4, 'clear')
  with pytest.raises(ValueError, match='invalid speed'):
    simulate(case, [(False, {})], speed_profile=lambda t: t[:-1])
  speeds = sweep(np.arange(1200)*.01, 130, 0, 0.)
  assert min(speeds) < 130 < max(speeds)
  assert all(not r['used'] for r in transition((130, 0, -1, 'nominal', 1.2, 0.)))


def test_no_lower_speed_exposure_or_pedal_filter_in_wire_count():
  from tools.i6nv3_bench.phase291_cruise import exposure
  d = archive()
  d['v'][0], d['gas'][2] = 110., True
  a = {'idx': np.arange(3), 'bus': np.ones(3), 'add': np.zeros(3), 'gain': np.ones(3), 'bus_on': np.ones(3, bool)}
  b = {k: v.copy() for k, v in a.items()}
  b['bus'][0], b['add'][0] = 2., .1
  b['gain'][2] = .92
  stats = exposure(d, 'a', a, b)
  assert (stats['ticks'], stats['preview_changed'], stats['wire_changed']) == (2, 0, 1)
  assert (stats['other_changes'], stats['other_min_kph'], stats['other_max_kph']) == (1, 110., 110.)
  b['bus'][1] = np.nan
  with pytest.raises(ValueError, match='missing cruise'):
    exposure(d, 'a', a, b)
  b['idx'] = np.array([0, 2, 3])
  with pytest.raises(ValueError, match='unpaired'):
    exposure(d, 'a', a, b)


def test_rearm_limits_first_step_during_deceleration():
  immediate, gradual = transition((130, -1, 1, 'lagged', 2.6, 4.4))
  assert immediate['used'] and gradual['used']
  assert immediate['first_deg'] > 0. and gradual['first_deg'] == 0.
