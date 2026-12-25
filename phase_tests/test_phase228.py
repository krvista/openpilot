"""Phase 228/229: one-sided openings and confirmed rising corners."""
from types import SimpleNamespace as NS

import numpy as np
import pytest

from phase_tests.test_noncontrol_controlsd_state import mk_model
from phase_tests.test_phase107 import VM
from openpilot.selfdrive.controls import controlsd as cd


def frame(i, left=-1.8, right=1.8, p=.7):
  m = mk_model(0., k_lane=0.)
  m.timestampEof = 10**9 + i * 50_000_000
  m.laneLineProbs = [0., p, p, 0.]
  m.position.y = [0.] * len(m.position.x)
  for edge, y in zip(m.laneLines[1:3], (left, right), strict=True):
    edge.y = [y] * len(edge.x)
  return cd._ModelFrame(m, i)


def car(**kw):
  return NS(**dict(dict(vEgo=18., steeringPressed=False, steeringTorque=0., canValid=True), **kw))


@pytest.mark.parametrize('side', [-1, 1])
def test_opening_one_model_only(side):
  state = NS()
  assert not cd._opening_side(state, frame(0), True)
  edges = (-2.15, 1.8) if side < 0 else (-1.8, 2.15)
  m = frame(1, *edges)
  for _ in range(5):
    assert cd._opening_side(state, m, True) == side
  assert not cd._opening_side(state, frame(2, *edges), True)


@pytest.mark.parametrize('i,left,right,p', [(1, -2., 2., .65), (1, -1.6, 2., .65), (2, -1.8, 2.15, .65),
                                            (1, -1.8, 2.15, .9), (1, -1.8, 2.15, .49), (1, -1.8, 1.5, .6)])
def test_keep_symmetric_stale_confident_and_closing(i, left, right, p):
  s = NS()
  cd._opening_side(s, frame(0), True)
  assert not cd._opening_side(s, frame(i, left, right, p), True)


@pytest.mark.parametrize('kw', [dict(steeringPressed=True), dict(steeringTorque=-60.), dict(steeringTorque=float('nan')),
                                dict(canValid=False), dict(vEgo=9.), dict(vEgo=28.)])
def test_takeover_and_speed(kw):
  cs = car(**kw)
  assert not cd._quiet_preview(NS(_preview_quiet=200, _hand_quiet=200), cs, cs.vEgo)
  assert not cd._quiet_preview(NS(_preview_quiet=200, _hand_quiet=99), car(), 18.)
  assert not cd._quiet_preview(NS(_preview_quiet=200, _hand_quiet=200, _rain_w_lane=.1), car(), 18.)


@pytest.mark.parametrize('side', [-1, 1])
def test_only_toward_opening(monkeypatch, side):
  def run(enabled):
    monkeypatch.setattr(cd, 'LANE_OPENING_DAMP', enabled)
    s = NS(_preview_quiet=200, _hand_quiet=200)
    cd.Controls._lane_center(s, frame(0, p=.45), car(), 0., True)
    m = frame(1, -1.8, 2.15)
    m.ref.position.y = [.175 - side*.3] * len(m.ref.position.x)
    return cd.Controls._lane_center(s, m, car(), 0., True), s._lc_i
  old, integral = run(False)
  new, after = run(True)
  assert old * side > 0 and integral == after
  assert (0 < new < old) if side > 0 else new == old


@pytest.mark.parametrize('side', [-1, 1])
def test_confirmed_lead_only(monkeypatch, side):
  m = frame(0, p=.95)
  x = np.asarray(m.ref.position.x)
  bend = side * .003 * np.maximum(x-15., 0.)**2 / 2
  for edge in m.ref.laneLines[1:3]:
    edge.y = (edge.y + bend).tolist()
  m.ref.position.y = bend.tolist()
  kp = side * np.clip((cd._ANT_TAU-.85)*.002, 0., .002)
  def step(enabled, cs):
    monkeypatch.setattr(cd, 'CURVE_CONFIRMED_TIMING', enabled)
    s = NS(_ant_profile=lambda *_: kp, _ant_entry=cd._curve_entry(kp), VM=VM(), _preview_quiet=200, _hand_quiet=200)
    add = cd.Controls._anticipate(s, m, cs, 0., True)
    return add * side, s._ant_firm
  old, firm = step(False, car())
  new, current = step(True, car())
  assert 0 < new < old and current == firm
  assert step(True, car(steeringTorque=120.)) == (old, firm)
  assert cd._confirmed_shape(m, 18., -kp, -side, .002) is None
  assert cd._confirmed_shape(frame(1), 18., kp, side, .002) is None


def test_crossing_confirmation():
  kp = np.zeros_like(cd._ANT_TAU)
  kp[20:] = .0002
  kp[-1] = .001
  # t = .975 s crossing + .05 s sustained
  x = (1.4 - 1.025) / .8
  assert cd._curve_entry(kp, refine=True)[2] == pytest.approx(x*x*(3-2*x))
  kp[21] = 0.
  assert cd._curve_entry(kp, refine=True) is None


def test_preview_requires_continuous_quiet():
  cs = car()
  state = NS(_hand_quiet=200)
  for torque, hand in [(60., False), (-60., False), (float('nan'), False), (0., True)]:
    cd._update_preview_quiet(state, cs, torque, hand)
    assert state._preview_quiet == 0
    for _ in range(99):
      cd._update_preview_quiet(state, cs, 0., False)
    assert not cd._quiet_preview(state, cs, 18.)
    cd._update_preview_quiet(state, cs, 0., False)
    assert cd._quiet_preview(state, cs, 18.)
  cd._update_preview_quiet(state, car(canValid=False), 0., False)
  assert not cd._quiet_preview(state, cs, 18.)


@pytest.mark.parametrize('samples', [
  [(-1.699, 2.262, .902), (-1.576, 1.878, .803), (-1.430, 1.466, .791),
   (-1.297, 1.468, .923), (-1.138, 1.448, .956), (-1.148, 1.432, .962),
   (-1.184, 1.500, .961), (-1.378, 1.998, .923), (-1.431, 2.172, .898)],
  [(-2.573, 1.623, .603), (-2.555, 1.716, .452), (-1.053, 1.657, .518), (-1.265, 1.414, .911)],
])
def test_gradual_taper_and_intersection(samples):
  # Linear ramps between one-second medians from fe/77 and fe/94, not a camera replay.
  state = NS()
  for i in range(20 * (len(samples) - 1) + 1):
    left, right, prob = (np.interp(i / 20., np.arange(len(samples)), values) for values in zip(*samples, strict=True))
    assert cd._opening_side(state, frame(i, left, right, prob), True) == 0
