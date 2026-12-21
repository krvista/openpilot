"""Phases 180 / 181 (report 211): the owner's two removals for the corner-entry inner cut, measured and NOT shipped (the
hand-frame ledger against this build exceeds the owner's rule-1 exception on three samples, see report 211).

  Phase 180  corner pre-turn removal (no 107a add and no Phase 78 entry lead in the request, the 107c firm-up kept):
             measured with a switch that this build does not carry; controlsd is the Phase 179 code. Pinned here: the
             pre-turn is on and no removal switch exists.
  Phase 181  LANE_AVOID_RELEASE off (the existing Phase 83 switch): shipped True. These tests keep its off position
             working (the weight stays 1, STEER_FLAG_LANE_AVOID is never set, the lane terms keep pulling toward the
             centre while the plan aims away from its usual spot) - the position the report measured."""
import pytest

from phase_tests.harness_noncontrol import FakeParams  # noqa: F401 (stub install side effect)
from phase_tests import test_noncontrol_controlsd_state as H
from phase_tests.test_phase73 import model, term
import openpilot.selfdrive.controls.controlsd as cd
from opendbc.car.hyundai.values import CarControllerParams as P

KPH = 1 / 3.6
NAMES = ("LANE_AVOID_RELEASE", "ANT_PRETURN", "ANT_UNWIND", "ANT_FIRM", "ANT_JERK", "LANE_CENTER_KI", "LANE_FIT_GAIN")
SHIPPED = {k: getattr(cd, k) for k in NAMES}


@pytest.fixture(autouse=True)
def keep():
  saved = {k: getattr(cd, k) for k in NAMES}
  yield
  for k, v in saved.items():
    setattr(cd, k, v)


def test_shipped_values():
  # both measured and not shipped (report 211): the build drives as Phase 179
  assert not hasattr(cd, "CORNER_PRETURN_REMOVED")                                     # Phase 180: no code in this build
  assert SHIPPED["LANE_AVOID_RELEASE"] is True                                         # Phase 181: the release stays
  assert SHIPPED["ANT_PRETURN"] and SHIPPED["ANT_FIRM"] and SHIPPED["ANT_JERK"] and not SHIPPED["ANT_UNWIND"]
  assert P.ANT_GAIN_SHADOW and P.ANT_WIRE_SHADOW                                       # the car's hand-frame caps stay
  assert P.ACIGAIN_PRESS_RAW_NM == 350.0 and P.FAST_RETURN_TOP_NM == 280.0           # press thresholds untouched
  assert cd.STEER_FLAG_ENTRY_LEAD == 1 << 13 and cd.STEER_FLAG_LANE_AVOID == 1 << 15   # no new telemetry bit


# ------------------------------------------------------------------ Phase 181: the avoidance release switched off
V = 70 * KPH


def test_release_off_keeps_the_weight_and_pulls_back():
  cd.LANE_CENTER_KI = 0.0
  for rel in (True, False):
    cd.LANE_AVOID_RELEASE = rel
    _, s = term(model(), v=V, n=600)
    out, s = term(model(plan_shift=-0.60), v=V, n=200, s=s)      # the plan aims 60 cm left for 2 s
    if rel:
      assert s._lc_wa < 0.05 and abs(out) < 2e-6                 # Phase 83: let go
    else:
      assert s._lc_wa == 1.0 and out > 20e-6                     # removed: the terms pull back to the right (centre)


def test_release_off_never_sets_the_flag():
  for rel in (True, False):
    cd.LANE_AVOID_RELEASE = rel
    s = H.mk_controls(); s.get_lat_active = lambda sm: True
    flags = 0
    for m, n in ((model(), 600), (model(plan_shift=-0.60), 50), (model(plan_shift=0.50), 50)):
      for _ in range(n):
        s.sm['modelV2'] = m
        cd.Controls.state_control(s)
        flags |= s.steer_flags
    assert bool(flags & cd.STEER_FLAG_LANE_AVOID) == rel
    assert bool(flags & cd.STEER_FLAG_LANE_CENTER)
    if not rel:
      assert s._lc_wa == 1.0 and s._lc_usual is None


def test_release_off_integral_is_fed_not_held():
  cd.LANE_FIT_GAIN = 0.0
  cd.LANE_AVOID_RELEASE = False
  _, s = term(model(centre=0.20), v=V, n=1500)
  i0 = s._lc_i
  _, s = term(model(centre=0.20, plan_shift=-0.70), v=V, n=500, s=s)
  assert s._lc_i != i0 and s._lc_wa == 1.0                      # (Phase 83 held it: test_phase83)
