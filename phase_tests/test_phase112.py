"""Phase 112 (report t161): hold the yield through a blinker lane change (values.py LC_HOLD_*).

A push (EPS flag or driver_pressed) while a blinker is on, or up to 2 s before it comes on, at >= 30 km/h arms the hold:
the gain on the message falls to LC_HOLD_GAIN and stays there while the blinker is on (at most 6 s), then rises at
0.0025 / frame (0.25 / s, stock). A let-go (raw |torque| < 60 Nm for 0.5 s) ends the hold and the gain comes back at the
37a rise cap. Min on the message gain only: never more gain than without it, the wire never changes."""
import numpy as np
import pytest

from phase_tests.harness import Sim
from phase_tests.test_phase111 import scenario_trace, HEAD_DIGEST
from opendbc.car.hyundai.values import CarControllerParams as P

KPH = 1 / 3.6


@pytest.fixture(autouse=True)
def _phase122_off(monkeypatch):
  # Phase 122 (later) keeps a 10 % floor in the hold, returns in 0.8 s and debounces blinker gaps: this file pins the
  # Phase 112 design (its HEAD digests and the ~0 hold), so the Phase 122 switches are off here (test_phase122.py covers them)
  for k, v in (("LC_HOLD_FLOOR_FRAC", 0.0), ("LC_HOLD_RETURN_S", 0.0), ("LC_HOLD_GAP_DEBOUNCE_FRAMES", 0)):
    monkeypatch.setattr(P, k, v)


def lc_drive(lc, v_kph=80.0, n=1500, push=(300, 340), push_nm=420.0, blink=(330, 610), guide_nm=150.0, guide_until=700,
             ey=False):
  """Open loop: hands off, a push (push_nm) over `push`, then the hand keeps guiding at guide_nm until guide_until
  (0 = lets go right after the push); the blinker over `blink` (None = no blinker)."""
  keep = {k: getattr(P, k) for k in ('EARLY_YIELD', 'LC_HOLD')}
  P.EARLY_YIELD, P.LC_HOLD = ey, lc
  try:
    s = Sim(); out = []; w = 0.0
    for i in range(n):
      if push[0] <= i < push[1]:
        tq = push_nm
      elif push[1] <= i < guide_until:
        tq = guide_nm
      else:
        tq = 0.0
      bl = blink is not None and blink[0] <= i < blink[1]
      if push[0] <= i < guide_until:
        w += 0.01
      s.step(v=v_kph * KPH, tq=tq, wheel=w, cmd=0.0, cruise_enabled=True, lfa_state=0, blinker=bl)
      m = s.lkas_alt()
      if not (push[0] <= i < guide_until):
        w += 0.2 * (m['ADAS_StrAnglReqVal'] - w)
      out.append(dict(tx=m['ADAS_StrAnglReqVal'], g=m['ADAS_ACIAnglTqRedcGainVal'], on=bool(s.cc.lc_on), cap=s.cc.lc_cap))
    return out
  finally:
    for k, v in keep.items():
      setattr(P, k, v)


def pair(**kw):
  return lc_drive(True, **kw), lc_drive(False, **kw)


def _never_more(on, off):
  assert [r['tx'] for r in on] == [r['tx'] for r in off]
  assert all(a['g'] <= b['g'] + 1e-9 for a, b in zip(on, off))


def test_shipped_values():
  assert P.LC_HOLD is True                                          # owner instruction: ship ON if it passes (t161)
  assert P.LC_HOLD_GAIN == 0.0 and P.LC_HOLD_RATE_DN == 0.05 and P.LC_HOLD_RATE_UP == 0.0025
  assert P.LC_HOLD_PRE_FRAMES == 200 and P.LC_HOLD_MAX_FRAMES == 600 and P.LC_HOLD_MIN_KPH == 30.0
  assert P.LC_HOLD_LETGO_NM == 60.0 and P.LC_HOLD_LETGO_FRAMES == 50
  assert P.LC_RELEASE_FRAMES == 30 and P.LC_RELEASE_NM == 260.0     # Phase 80c untouched
  assert P.ACIGAIN_PRESS_RAW_NM == 350.0 and P.FAST_RETURN_TOP_NM == 280.0


@pytest.mark.usefixtures("before_phase325")   # (Phase 325, later: digests of an earlier build over drives with let-gos)
@pytest.mark.usefixtures("before_phase217")   # (Phase 217, later: the press floor held off - a digest / exact compare with an earlier build)
def test_kill_switch_identical_to_head(monkeypatch):
  monkeypatch.setattr(P, "EARLY_YIELD", False)
  monkeypatch.setattr(P, "LC_HOLD", False)
  assert scenario_trace() == HEAD_DIGEST


@pytest.mark.parametrize("v_kph", [40.0, 80.0, 110.0])
def test_hold_through_the_lane_change_then_gentle_rise(v_kph):
  on, off = pair(v_kph=v_kph)
  _never_more(on, off)
  g = np.array([r['g'] for r in on]); g0 = np.array([r['g'] for r in off])
  assert np.array_equal(g[:300], g0[:300])                          # before the push: identical
  assert g[360:610].max() <= 0.02                                    # held ~0 for the whole blinker
  assert g0[360:610].max() >= 0.3                                    # (without it the gain came back)
  up = np.diff(g[610:700])
  assert up.max() <= P.LC_HOLD_RATE_UP + 0.004 + 1e-9                # gentle rise while the hand is still on
  assert np.array_equal(g[1100:], g0[1100:])                        # no stuck-low gain after the blinker


def test_push_before_the_blinker_arms():
  on, off = pair(push=(300, 340), blink=(440, 700))                  # push leads the blinker by 1.0-1.4 s
  _never_more(on, off)
  assert max(r['g'] for r in on[470:700]) <= 0.02                     # (from the gain at the blinker, 0.05 / frame)


def test_push_long_before_the_blinker_does_not_arm():
  on, off = pair(push=(300, 340), blink=(600, 880), guide_until=340)
  assert not any(r['on'] for r in on)
  assert [r['g'] for r in on] == [r['g'] for r in off]


def test_blinker_without_push_identical():
  on, off = pair(push=(0, 0), guide_until=0)
  assert not any(r['on'] for r in on)
  assert [(r['tx'], r['g']) for r in on] == [(r['tx'], r['g']) for r in off]


def test_low_speed_does_not_arm():
  on, off = pair(v_kph=25.0)
  assert not any(r['on'] for r in on)
  assert [r['g'] for r in on] == [r['g'] for r in off]


def test_let_go_ends_the_hold():
  # the driver lets go right after the push (op finishes the change, Phase 80c case): hold ends after 0.5 s, back at
  # the 37a rise cap, identical to HEAD within ~1 s
  on, off = pair(guide_until=340)
  _never_more(on, off)
  assert not any(r['on'] for r in on[395:])
  g = np.array([r['g'] for r in on])
  assert np.diff(g[340:]).max() <= max(P.ACIGAIN_RATE_UP_CAP_V) + 1e-9
  assert np.array_equal(g[520:], np.array([r['g'] for r in off[520:]]))


def test_hold_has_a_time_limit():
  on, off = pair(blink=(330, 1400), guide_until=1400, n=1800)
  _never_more(on, off)
  assert not on[1000]['on'] and on[1300]['cap'] > 0.8


def test_new_push_re_arms():
  # a second lane change: push again with the blinker
  keep = (P.EARLY_YIELD, P.LC_HOLD)
  P.EARLY_YIELD, P.LC_HOLD = False, True
  try:
    s = Sim(); arms = 0; prev = False
    for i in range(1600):
      tq = 420.0 if (300 <= i < 340 or 900 <= i < 940) else (150.0 if (340 <= i < 600 or 940 <= i < 1200) else 0.0)
      s.step(v=80 * KPH, tq=tq, wheel=0.0, cmd=0.0, cruise_enabled=True, lfa_state=0, blinker=(330 <= i < 610) or (930 <= i < 1210))
      arms += int(s.cc.lc_on and not prev); prev = s.cc.lc_on
    assert arms == 2
  finally:
    P.EARLY_YIELD, P.LC_HOLD = keep
