"""Phase 223: narrowing inside the preview and signed first threshold crossings."""
from types import SimpleNamespace as NS

import numpy as np
import pytest

from phase_tests.test_noncontrol_controlsd_state import mk_model
from openpilot.selfdrive.controls import controlsd as cd


def frame(width, separate=False):
  m = mk_model()
  for i, ln in enumerate(m.laneLines[1:3]):
    ln.x = [0., 10., 20., 30., 40., 50.]
    ln.y = [-1.6 if not i else 2.0] * 6
  if separate:
    m.laneLines[2].x[2] += 1.
  m.laneLines[2].y[2] = width - 1.6
  return cd._ModelFrame(m, 1)


@pytest.mark.parametrize('width', [2.1, 2.65, 4.55, 5.1])
@pytest.mark.parametrize('separate', [False, True])
def test_interior_only(width, separate, monkeypatch):
  mf = frame(width, separate)
  assert mf.lane_preview(40.)[3:] == pytest.approx((3.6, 3.6))
  assert mf.width_consistent(9.) and not mf.width_consistent(40.)
  cs = NS(vEgo=20.)
  for enabled in [False, True]:
    monkeypatch.setattr(cd, 'LANE_CHECK_INTERIOR', enabled)
    correction = cd.Controls._lane_center(NS(), mf, cs, 0., True)
    assert (correction == 0.) == enabled


def test_toll_like_pinch_fades_then_recovers(monkeypatch):
  monkeypatch.setattr(cd, 'LANE_CHECK_INTERIOR', True)
  cs, state = NS(vEgo=20.), NS()
  clean, pinch = frame(3.6), frame(2.1)
  values = [cd.Controls._lane_center(state, mf, cs, 0., True) for mf in [clean]*200 + [pinch]*100 + [clean]*200]
  assert 0 < abs(values[200]) < abs(values[199])
  assert abs(values[299]) < abs(values[200]) and abs(values[-1]) > abs(values[299])


@pytest.mark.parametrize("sg", [-1, 1])
def test_crossing(sg, monkeypatch):
  monkeypatch.setattr(cd, 'CURVE_ONSET_INTERP', True)
  assert cd._curve_entry(sg * np.linspace(0.00098, 0.001, len(cd._ANT_TAU))) is None
  # The first 10% crossing is at 0.975 s, between bins 19 and 20.
  kp = np.zeros_like(cd._ANT_TAU)
  kp[20:] = 0.0002
  kp[-1] = 0.001
  sign, peak, shape = cd._curve_entry(sg * kp)
  x = (1.4 - 0.975) / 0.8
  assert sign == sg and peak == 0.001
  assert shape == pytest.approx(x*x*(3-2*x))


def test_narrow_uniform_lane_and_severe_taper():
  mf = frame(2.4)
  for line in mf.ref.laneLines[1:3]:
    line.y = [v * 0.75 for v in line.y]
  mf.ref.laneLines[2].y[2] = 1.2
  assert mf.lane_preview(40.)[3] == pytest.approx(2.7)
  assert mf.width_consistent(40.)  # a 2.4 m intermediate estimate within a 2.7 m lane
  split = frame(5.0)
  assert split.lane_preview(40.) is not None
  assert not split.width_consistent(40.) and split.width_consistent(9.)


def test_bad_grid():
  mf = frame(3.6)
  mf.ref.laneLines[2].x[2] = 9.
  assert mf.lane_preview(40.) is not None and not mf.width_consistent(40.)


def test_phase221_still_leaves_the_request_unchanged(monkeypatch):
  from phase_tests import test_phase221 as prior
  monkeypatch.setattr(cd, "LANE_AVOID_FIRST", True)
  on = prior._digest()
  monkeypatch.setattr(cd, "LANE_AVOID_FIRST", False)
  assert prior._digest() == on
