"""Phase 331: the lane steps 228, 229 and 233 come back when the rain weight is as low as the car controller calls dry."""
import inspect
import os
from types import SimpleNamespace as NS

import numpy as np
import pytest

from opendbc.car.hyundai.values import CarControllerParams as P
from openpilot.selfdrive.controls import controlsd as cd

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
QUIET = dict(_preview_quiet=200, _hand_quiet=200, _hand_quiet_tq=200)


def car(**kw):
  return NS(**dict(dict(vEgo=18., steeringPressed=False, steeringTorque=0., canValid=True), **kw))


def quiet(w, **kw):
  return cd._quiet_preview(NS(**QUIET, _rain_w_lane=w), car(**kw), 18.)


def test_one_limit_for_both_sides():
  assert cd.RAIN_TAIL_DRY is True
  assert cd.RAIN_LANE_DRY_W == P.RAIN_CLIMB_MIN_W


@pytest.mark.parametrize('w,on,off', [(0., True, True), (1.4e-45, True, False), (1e-9, True, False), (9.99e-4, True, False),
                                      (1e-3, False, False), (.02, False, False), (1., False, False), (float('nan'), False, False)])
def test_weight(monkeypatch, w, on, off):
  assert quiet(w) is on
  monkeypatch.setattr(cd, 'RAIN_TAIL_DRY', False)
  assert quiet(w) is off


def test_no_weight_is_dry(monkeypatch):
  for x in (True, False):
    monkeypatch.setattr(cd, 'RAIN_TAIL_DRY', x)
    assert cd._quiet_preview(NS(**QUIET), car(), 18.)


@pytest.mark.parametrize('kw', [dict(steeringPressed=True), dict(steeringTorque=-60.), dict(steeringTorque=float('nan')), dict(canValid=False)])
def test_the_other_conditions_stay(kw):
  assert not quiet(5e-4, **kw)


def test_time_after_the_end_of_rain_mode(monkeypatch):
  """from full rain, through the car controller's decay and the message's float32"""
  a = cd.DT_CTRL / (P.RAIN_RAMP_DN_TAU_S + cd.DT_CTRL)
  n = 150_000
  w = np.float32((1. - a) ** np.arange(1., n + 1.))

  def back():
    return next(i for i in range(0, n, 100) if quiet(float(w[i]))) * cd.DT_CTRL
  assert back() == pytest.approx(69., abs=2.)
  monkeypatch.setattr(cd, 'RAIN_TAIL_DRY', False)
  assert 900. < back() < 1200.


def test_every_reader_goes_through_the_limit():
  src = inspect.getsource(cd._quiet_preview)
  assert '_rain_weight_up(getattr(state, "_rain_w_lane", 0.0))' in src
  body = inspect.getsource(cd)
  assert body.count('_rain_weight_up(') == 3                      # its definition and the readers: this one and Phase 332
  assert body.count('and not getattr(state, "_rain_w_lane"') == 0


def test_docs():
  rd = lambda p: open(os.path.join(ROOT, p), encoding="utf-8").read()  # noqa: E731
  rules = rd("tools/i6nv3_bench/STEERING_RULES.md")
  assert "`RAIN_TAIL_DRY = False`" in rules and "약 17 분), 와이퍼 모드가" not in rules
  assert "Phase 331" in rd("CHANGELOG.md")[:2500]
  assert "§267 Phase 331" in rd("tools/i6nv3_bench/ROUTE8_REPORT.md")
