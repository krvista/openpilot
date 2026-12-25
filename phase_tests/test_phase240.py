"""Gradual turn entry after Phase 229 confirmation."""
from types import SimpleNamespace as NS

import numpy as np
import pytest

from openpilot.selfdrive.controls import controlsd as cd
from phase_tests.test_phase107 import VM
from phase_tests.test_phase228 import car, frame
from tools.i6nv3_bench.phase240_timing import crossing


@pytest.mark.parametrize('speed', [35, 50, 60, 65, 75, 85, 90, 95, 100, 120])
def test_monotone_and_bounded(speed):
  kp = np.linspace(0., .002, len(cd._ANT_TAU))
  x = np.linspace(0., 1., 101)
  y = np.array([cd._progressive_entry(s, speed / 3.6, kp, kp[-1]) for s in x])
  assert np.all(np.diff(y) > 0)
  assert y[0] == 0 and y[-1] == 1
  assert np.all(y <= x) and max(x - y) <= .1500001
  if 60 < speed < 90:
    assert y[50] < .5
  else:
    np.testing.assert_array_equal(y, x)


def test_slope_limit_and_sign():
  kp = np.linspace(0., .002, len(cd._ANT_TAU))
  for sign in (-1., 1.):
    assert cd._progressive_entry(.5, 75. / 3.6, sign*kp, .002) == pytest.approx(.35)
    assert cd._progressive_entry(.5, 75. / 3.6, sign*np.minimum(3*kp, .002), .002) == .5
  kp[15] = np.nan
  assert cd._progressive_entry(.5, 75. / 3.6, kp, .002) == .5


@pytest.mark.parametrize('sign', [-1., 1.])
def test_entry_is_quiet_only(monkeypatch, sign):
  model = frame(0, p=.95)
  x = np.array(model.ref.position.x)
  bend = sign * .003 * np.maximum(x-19., 0.)**2 / 2
  for edge in model.ref.laneLines[1:3]:
    edge.y = (edge.y + bend).tolist()
  model.ref.position.y = bend.tolist()
  kp = sign * np.maximum(cd._ANT_TAU - .75, 0.) * .001

  def step(enabled, torque=0., quiet=100, rain=0., usable=True):
    monkeypatch.setattr(cd, 'CURVE_PROGRESSIVE_ENTRY', enabled)
    s = NS(_ant_profile=lambda *_: kp, _ant_entry=cd._curve_entry(kp), VM=VM(),
           _preview_quiet=quiet, _hand_quiet=200, _rain_w_lane=rain)
    add = cd.Controls._anticipate(s, model, car(vEgo=22., steeringTorque=torque), 0., usable)
    return add * sign, s._ant_firm

  old, firm = step(False)
  new, current = step(True)
  assert 0 < new < old and current == firm
  for kw in ({'torque': 60.}, {'quiet': 99}, {'rain': .1}, {'usable': False}):
    assert step(True, **kw) == step(False, **kw)


def test_crossing_rejects_transient_and_missing():
  x = np.zeros(1000)
  x[400:409] = 1.
  with pytest.raises(ValueError):
    crossing(x, .5, 2.)
  x[600:610] = 1.
  assert crossing(x, .5, 2.) == 0.
