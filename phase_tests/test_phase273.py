"""Offline gain trim must end on the first protected frame and preserve nominal angle."""
from types import SimpleNamespace as NS

import numpy as np
import pytest

from tools.i6nv3_bench.phase273_relief import cut_counts, relief
from tools.i6nv3_bench.phase274_sensitivity import Response, run


@pytest.mark.parametrize('mode', ['preview', 'brake'])
@pytest.mark.parametrize('side', [-1, 1])
def test_two_sensor_direction(mode, side):
  add = side*(.2 if mode == 'preview' else -.2)
  def cut(second=0., firm=.5, speed=85.):
    return cut_counts(mode, speed, 0., second, side*.4, 1., 0., 0., 0., add, firm)
  assert cut() == 1
  assert cut(side*.5) == cut(np.nan) == cut(firm=0.) == cut(speed=65.) == 0


@pytest.mark.parametrize('block', ['tq', 'blink', 'grip', 'floor', 'invalid', 'rain', 'driver', 'rejected', 'missing', 'inactive'])
def test_first_protected_packet(block):
  s = NS(ant_add_peak=.2, driver_pressed=False, rain_active=False, rain_w=0., parking_mode_active=False, lgl_req=None, lgl_lead=0.,
         _cc_sp=NS(cornerAheadAddDeg=.2, cornerAhead=.5))
  cs = NS(out=NS(canValid=True, steeringPressed=False, vEgoRaw=25.))
  send = relief(lambda *_: (1., .4), 'preview')

  def tick(tq=0., blink=False, grip=False, floor=False, second=0., active=True):
    return send(s, cs, .5, .3, .4, 0., False, tq, 0., second, (2, 100, 4), grip, blink, floor, active)

  assert tick() == (.996, .4)
  if block == 'invalid':
    cs.out.canValid = False
  if block == 'driver':
    s.driver_pressed = True
  if block == 'rain':
    s.rain_active = True
  if block == 'rejected':
    cs.tx_rejected = True
  assert tick(180. if block == 'tq' else 0., block == 'blink', block == 'grip', block == 'floor',
              None if block == 'missing' else 0., block != 'inactive') == (1., .4)


def test_response_models_are_explicit():
  r = Response('preview', 85., .5)
  assert r(-.5, 0., (.25, .6, 0.)) == pytest.approx(-.499)
  assert r(-.5, 0., (.25, .6, 1.)) == -.5
  assert r.used == 1
  with pytest.raises(ValueError):
    Response('preview', 85., 1.2)


@pytest.mark.parametrize('scene', ['clear', 's_curve'])
def test_zero_simulated_response_reproduces_the_original_trajectory(scene):
  row, = run(((90, 1, 'nominal', 1.8, 4, 1.4, scene), .035, ['preview'], [0.]))
  assert row['used'] > 0
  assert all(row['trial_'+k[5:]] == v for k, v in row.items() if k.startswith('base_'))


def test_peak_hold_and_decay_match_current_constants():
  from opendbc.car.hyundai.values import CarControllerParams as P
  r = Response('crest', 85., 1.)
  assert r(-.5, 0., (.3, .7, 0.)) == pytest.approx(-.496)
  assert r.hold == P.ANT_ADD_HOLD_FRAMES
  for _ in range(P.ANT_ADD_HOLD_FRAMES):
    assert r(-.5, 0., (.2, .7, 0.)) == -.5
  assert r.hold == 0 and r.peak == .3
  assert r(-.5, 0., (.2, .7, 0.)) == -.5
  assert r.peak == pytest.approx(.3-P.ANT_ADD_DECAY_DPS*.01)
  assert r(-.5, 0., (.36, .5, 0.)) == pytest.approx(-.498)
  assert r.used == 2


@pytest.mark.parametrize('mode', ['build', 'crest'])
def test_saturation_and_falling_lead(mode):
  def count(gain=1., peak=.25, firm=.7):
    return cut_counts(mode, 83., 0., .01, .5, gain, 0., 0., 0., .25, firm, peak)
  assert count() == 2
  assert count(firm=.5) == (1 if mode == 'crest' else 2)
  assert count(gain=.996) == count(peak=.3) == 0


def test_guarded_cooldown_restarts_and_expires():
  s = NS(ant_add_peak=.2, driver_pressed=False, rain_active=False, rain_w=0., parking_mode_active=False, lgl_req=None,
         lgl_lead=0., _cc_sp=NS(cornerAheadAddDeg=.2, cornerAhead=.5))
  cs = NS(out=NS(canValid=True, steeringPressed=False, vEgoRaw=25.))
  send = relief(lambda *_: (1., .4), 'guarded')
  def tick(tq=0., blink=False):
    return send(s, cs, 1., .4, .4, 0., False, tq, 0., 0., (2, 100, 4), False, blink, False, True)[0]
  assert tick() == .996
  assert tick(-180.) == tick() == tick(blink=True) == 1.
  assert [tick() for _ in range(49)] == [1.]*49
  assert tick() == .996


def test_candidate_patching_is_reversible():
  from opendbc.car.hyundai.carcontroller import CarController
  from tools.i6nv3_bench.phase247_trials import experiment
  from tools.i6nv3_bench.phase273_relief import REPLAY
  saved = CarController._hand_lane_gap_wire
  for mode in REPLAY:
    with experiment(mode, None):
      assert CarController._hand_lane_gap_wire is not saved
    assert CarController._hand_lane_gap_wire is saved
  with experiment('coast', None):
    assert CarController._hand_lane_gap_wire is saved


def test_challenge_selection_uses_last_exposed_packet():
  from tools.i6nv3_bench.phase280_coverage import coverage
  a = {'idx': np.arange(300, 400), 'bus': np.zeros(100), 'bus_on': np.ones(100, dtype=bool), 'gain': np.ones(100)}
  b = {k: v.copy() for k, v in a.items()}
  wheel = np.zeros(400)
  assert not coverage('x', 'preview', wheel, a, b)['challenge']
  wheel[[320, 321, 324, 349]] = [4., 1., 2., 3.]
  b['gain'][[20, 21, 24, 49]] = .996
  result = coverage('x', 'preview', wheel, a, b)
  assert (result['changed'], result['eligible'], result['challenge']) == (4, 2, 'x:325')
  b['bus'][20] = .1
  with pytest.raises(ValueError, match='gain-only'):
    coverage('x', 'preview', wheel, a, b)
  b['idx'][0] = 0
  with pytest.raises(ValueError, match='reference'):
    coverage('x', 'preview', wheel, a, b)


def test_declining_gain_requires_consecutive_active_samples():
  s = NS(ant_add_peak=.2, driver_pressed=False, rain_active=False, rain_w=0., parking_mode_active=False, lgl_req=None,
         lgl_lead=0., _cc_sp=NS(cornerAheadAddDeg=.2, cornerAhead=.5))
  cs = NS(out=NS(canValid=True, steeringPressed=False, vEgoRaw=25.))
  send = relief(lambda _, cs, gain, bus, *_args: (gain, bus), 'decline')

  def tick(frame, gain, active=True, tq=0.):
    s.frame = frame
    return send(s, cs, gain, .4, .4, 0., False, tq, 0., 0., (2, 100, 4), False, False, False, active)[0]

  assert tick(1, 1.) == 1.
  assert tick(2, .996) == pytest.approx(.992)
  assert tick(3, .996) == .996
  assert tick(5, .92) == .92
  assert tick(6, .90, False) == .90
  assert tick(7, .88) == .88
  assert tick(8, .876, tq=-180.) == .876
  assert tick(9, .868) == pytest.approx(.864)
