"""Phase 122 (report t169; owner request, c4-c9 lane changes): the Phase 112 lane-change hold keeps a 10 % floor and lets
go in 0.8 s (values.py LC_HOLD_FLOOR_FRAC / LC_HOLD_RETURN_S / LC_HOLD_GAP_DEBOUNCE_FRAMES; LC_HOLD_TIMEOUT_RAMP removed in
Phase 170 - with the three values 0 the timeout return is off too, so the Phase 114 digest below still holds).

(A) While the hold is on, the gain on the message is capped at 10 % of the gain before the push (owner-approved: the
only frames where a pressing hand may get more than HEAD, which held 0). (B) At blinker off the cap rises linearly to
1.0 in 0.8 s; strict frames (EPS flag / driver_pressed / raw |torque| >= 120 Nm not falling) keep HEAD's cap. (D1) A
same-side blinker gap < 0.5 s does not end the hold. (D2) A hold ended by its 6 s limit takes the same return.
Kill: the four switches off = Phase 114 as before (HEAD 16abd8dfa)."""
import hashlib

import numpy as np
import pytest

from phase_tests.harness import Sim
from opendbc.car.hyundai.values import CarControllerParams as P

KPH = 1 / 3.6
OFF = (("LC_HOLD_FLOOR_FRAC", 0.0), ("LC_HOLD_RETURN_S", 0.0), ("LC_HOLD_GAP_DEBOUNCE_FRAMES", 0))
# HEAD 16abd8dfa (Phase 114, before Phase 122; the switches absent there), every scenario below, every frame (tx, gain, lc_on)
HEAD_DIGEST = "f9f6e2b5842762dd44b8151c4eed07cd3b58ff2ca0ae94d2ba60cd0167a0b3fe"


def _tq(push, push_nm, hold_until, hold_nm, light_nm=0.0, light_until=0):
  def f(i):
    if push[0] <= i < push[1]:
      return push_nm
    if push[1] <= i < hold_until:
      return hold_nm
    if hold_until <= i < light_until:
      return light_nm
    return 0.0
  return f


def lc_light(i):
  """80 km/h: push 3.0-3.4 s, guide 150 Nm to 5.6 s, then a light hand (80 Nm: not strict, not a let-go) to 8 s; blinker
  3.3-6.1 s. The return at blinker off runs with no press."""
  return dict(v=80.0, tq=_tq((300, 340), 420.0, 560, 150.0, 80.0, 800)(i), bl=330 <= i < 610, side=1)


def lc_hand_on(i):
  """As lc_light, but the hand keeps guiding at 150 Nm (strict) to 7 s: the return must stay HEAD's under the hand."""
  return dict(v=80.0, tq=_tq((300, 340), 420.0, 700, 150.0)(i), bl=330 <= i < 610, side=1)


def lc_gap(i):
  """A double change: blinker L 3.3-5.0 s, a 0.2 s gap, L again 5.2-8.0 s; light hand (80 Nm) through the gap."""
  return dict(v=80.0, tq=_tq((300, 340), 420.0, 480, 150.0, 80.0, 820)(i), bl=(330 <= i < 500) or (520 <= i < 800),
              side=1)


def lc_gap_other_side(i):
  x = lc_gap(i)
  x['side'] = 2 if i >= 520 else 1
  return x


def lc_gap_long(i):
  """A 0.7 s gap ends the hold as before (a second change needs its own push)."""
  return dict(v=80.0, tq=_tq((300, 340), 420.0, 480, 150.0, 80.0, 820)(i), bl=(330 <= i < 500) or (570 <= i < 800),
              side=1)


def lc_timeout(i):
  """c8 02:18:35 shape: blinker on 3.3-14 s, the hold ends by its 6 s limit with the blinker still on and a light hand."""
  return dict(v=50.0, tq=_tq((300, 340), 420.0, 500, 150.0, 80.0, 1300)(i), bl=330 <= i < 1400, side=2)


def junction_turn(i):
  """Phase 114 shape: blinker at 24 km/h, wheel to 128 deg, pressing while passing 30 km/h: never armed."""
  v = 24.0 + 16.0 * min(max((i - 300) / 600, 0.0), 1.0)
  wheel = 128.0 * min(max((i - 320) / 180, 0.0), 1.0) if i < 650 else 128.0 * (1 - min((i - 650) / 150, 1.0))
  tq = 400.0 if 340 <= i < 760 else (90.0 if 760 <= i < 1200 else 0.0)
  return dict(v=v, tq=tq, bl=300 <= i < 900, side=2, wheel=wheel)


SCEN = (lc_light, lc_hand_on, lc_gap, lc_gap_other_side, lc_gap_long, lc_timeout, junction_turn)


def run(scen, on=True, n=1600, ey=False):
  """Open loop through the real CarController; the wheel follows the wire loosely when hands-off."""
  keep = {k: getattr(P, k, None) for k, _ in OFF}   # (absent on HEAD: the setattr is a no-op there)
  keep.update(EARLY_YIELD=P.EARLY_YIELD)
  P.EARLY_YIELD = ey
  if not on:
    for k, v in OFF:
      setattr(P, k, v)
  try:
    s = Sim(); out = []; w = 0.0
    for i in range(n):
      x = scen(i)
      if 'wheel' in x:
        w = x['wheel']
      bl, side = x['bl'], x['side']
      s.step(v=x['v'] * KPH, tq=x['tq'], wheel=w, cmd=0.0, cruise_enabled=True, lfa_state=0, pressed=x['tq'] >= 300.0,
             blinker=bl and side & 1, blinker_right=bl and side & 2)
      m = s.lkas_alt(); cc = s.cc
      if 'wheel' not in x:
        w += 0.2 * (m['ADAS_StrAnglReqVal'] - w)
      strict = x['tq'] >= 300.0 or bool(cc.driver_pressed) or (x['tq'] >= 120.0 and not bool(getattr(cc, 'fr_falling', False)))
      out.append(dict(tx=m['ADAS_StrAnglReqVal'], g=m['ADAS_ACIAnglTqRedcGainVal'], on=bool(cc.lc_on), strict=strict,
                      bl=bl, cap=cc.lc_cap, floor=getattr(cc, 'lc_xt', (0.0,))[0]))
    return out
  finally:
    for k, v in keep.items():
      if v is not None:
        setattr(P, k, v)
      elif hasattr(P, k):
        delattr(P, k)


def digest(on=False):
  h = hashlib.sha256()
  for sc in SCEN:
    for r in run(sc, on):
      h.update(f"{r['tx']:.6f} {r['g']:.6f} {int(r['on'])}|".encode())
  return h.hexdigest()


def _arms(out):
  return sum(1 for a, b in zip(out, out[1:], strict=False) if b['on'] and not a['on'])


def _t_to(out, k0, level):
  return next((i - k0 for i in range(k0, len(out)) if out[i]['g'] >= level), None)


def test_shipped_values():
  assert P.LC_HOLD_FLOOR_FRAC == 0.0 and P.LC_HOLD_RETURN_S == 0.8            # owner: hold at 0, quick return (t169)
  assert P.LC_HOLD_GAP_DEBOUNCE_FRAMES == 50
  assert not hasattr(P, "LC_HOLD_TIMEOUT_RAMP") and not hasattr(P, "LC_HOLD_TURN_GATE")      # removed in Phase 170
  assert P.LC_HOLD is True and P.LC_HOLD_GAIN == 0.0 and P.LC_HOLD_RATE_UP == 0.0025
  assert P.LC_HOLD_MIN_KPH == 30.0 and P.LC_HOLD_PRE_FRAMES == 200 and P.LC_HOLD_MAX_FRAMES == 600   # Phase 112 / 114 untouched
  assert P.LC_HOLD_TURN_EDGE_KPH == 30.0 and P.LC_HOLD_TURN_DEG == 30.0 and P.LC_HOLD_TURN_FRAMES == 300
  assert P.ACIGAIN_PRESS_RAW_NM == 350.0 and P.FAST_RETURN_TOP_NM == 280.0                          # press thresholds


@pytest.fixture
def _before_phase203():
  """the digests in the tests marked with it are of the build before Phase 203 (the last step on the message: within 2 s of a
  press and with a hand on the wheel the message gain goes to 0 while the chain's angle and the angle sent stand a degree or
  more beyond the wheel, away from the request or with the request anchored on the wheel; the drives of these digests press
  the wheel): held off on these tests, its own tests are in test_phase203.py"""
  saved = P.PULL_AWAY_CUT
  P.PULL_AWAY_CUT = False
  yield
  P.PULL_AWAY_CUT = saved


@pytest.mark.usefixtures("_before_phase203")
def test_kill_switch_identical_to_head():
  assert digest(on=False) == HEAD_DIGEST


def lc_gap_hand_after(i):
  """lc_gap with a hand in the early-yield band (rising to 250 Nm, not pressing) right after the second change."""
  x = lc_gap(i)
  if 800 <= i < 1000:
    x['tq'] = 100.0 + 0.75 * (i - 800)
  return x


@pytest.mark.usefixtures("before_phase215")   # (Phase 215, later: the raw-torque leg of the strict frame held at 120 Nm, the rule this test pins)
@pytest.mark.parametrize("ey", [False, True])
@pytest.mark.parametrize("scen", SCEN + (lc_gap_hand_after,))
def test_wire_unchanged_and_strict_frames(scen, ey):
  """Message gain only. A frame with more gain than HEAD is either inside the hold (the approved floor: gain <= floor) or
  a frame with no hand pressing (the quick return). With the Phase 111 early yield on too."""
  on, off = run(scen, ey=ey), run(scen, on=False, ey=ey)
  assert [r['tx'] for r in on] == [r['tx'] for r in off]
  strict = 0
  for a, b in zip(on, off, strict=False):
    if a['strict']:
      # (Phase 167: checked on every strict frame. The old form asserted only under 'more gain than HEAD on a strict
      # frame', which no scenario produces with the shipped floor of 0 - the assert was never reached.)
      strict += 1
      assert a['g'] <= b['g'] + 1e-9 or (a['on'] and a['bl'] and a['g'] <= a['floor'] + 0.004 + 1e-9)
  assert strict >= 180


@pytest.mark.usefixtures("before_phase215")   # (Phase 215, later: the raw-torque leg of the strict frame held at 120 Nm, the rule this test pins)
def test_strict_frames_with_the_floor_on(monkeypatch):
  """(Phase 167) The second half of the statement above decides nothing with the shipped floor of 0. With the floor on
  (LC_HOLD_FLOOR_FRAC = 0.10, not shipped) strict frames above HEAD exist, and every one of them is inside the hold with
  the blinker on, at or under the floor."""
  monkeypatch.setattr(P, "LC_HOLD_FLOOR_FRAC", 0.10)
  on, off = run(lc_hand_on, ey=True), run(lc_hand_on, on=False, ey=True)
  above = [a for a, b in zip(on, off, strict=True) if a['strict'] and a['g'] > b['g'] + 1e-9]
  assert len(above) > 100
  assert all(a['on'] and a['bl'] and a['floor'] > 0.0 and a['g'] <= a['floor'] + 0.004 + 1e-9 for a in above)


def test_hold_stays_at_zero_as_head():
  # shipped: the owner kept the hold at 0 - through the blinker the gain is HEAD's
  on, off = run(lc_light), run(lc_light, on=False)
  assert on[295]['g'] > 0.5
  assert max(r['g'] for r in on[420:610]) <= 0.004
  assert [r['g'] for r in on[300:610]] == [r['g'] for r in off[300:610]]


def test_optional_floor_keeps_ten_percent_of_the_gain_before_the_push(monkeypatch):
  # LC_HOLD_FLOOR_FRAC (not shipped) still works if it is ever switched on
  monkeypatch.setattr(P, "LC_HOLD_FLOOR_FRAC", 0.10)
  on, off = run(lc_light), run(lc_light, on=False)
  g_pre = on[295]['g']
  assert g_pre > 0.5
  assert abs(on[400]['floor'] - 0.1 * g_pre) <= 0.02
  g = np.array([r['g'] for r in on[420:610]])
  assert np.all(np.abs(g - 0.1 * g_pre) <= 0.012)
  assert max(r['g'] for r in off[420:610]) <= 0.004


def test_quick_return_with_no_press():
  on, off = run(lc_light), run(lc_light, on=False)
  k0 = 610 + P.LC_HOLD_GAP_DEBOUNCE_FRAMES * 0                                     # the return runs from blinker off
  t_on, t_off = _t_to(on, k0, 0.9 * on[295]['g']), _t_to(off, k0, 0.9 * off[295]['g'])
  assert t_on is not None and 55 <= t_on <= 95                                      # ~0.8 s
  assert t_off is None or t_off >= 200                                              # HEAD: 0.25 / s
  assert np.diff([r['g'] for r in on[610:800]]).max() <= max(P.ACIGAIN_RATE_UP_CAP_V) + 0.004 + 1e-9


@pytest.mark.usefixtures("before_phase215")   # (Phase 215, later: the raw-torque leg of the strict frame held at 120 Nm, the rule this test pins)
def test_hand_still_on_keeps_head():
  on, off = run(lc_hand_on), run(lc_hand_on, on=False)
  for a, b in zip(on[610:700], off[610:700], strict=False):
    assert a['strict'] and a['g'] <= b['g'] + 1e-9


def test_short_gap_does_not_end_the_hold():
  on, off = run(lc_gap), run(lc_gap, on=False)
  assert _arms(off) == 1 and not off[530]['on']                                     # HEAD: the gap ended it
  assert _arms(on) == 1 and all(r['on'] for r in on[340:800])                       # one hold through both changes
  floor = on[400]['floor']
  assert max(r['g'] for r in on[560:800]) <= floor + 0.004 + 1e-9                  # back at the floor after the gap
  assert max(r['g'] for r in on[500:520]) <= 0.35                                   # the return started, then held again


def test_gap_to_the_other_side_or_long_gap_ends_it():
  for sc in (lc_gap_other_side, lc_gap_long):
    on = run(sc)
    assert not on[600]['on'] and _arms(on) == 1


def test_timeout_takes_the_quick_return():
  on, off = run(lc_timeout), run(lc_timeout, on=False)
  k_end = next(i for i in range(400, 1600) if not on[i]['on'] and on[i - 1]['on'])
  assert on[k_end - 1]['bl'] and on[k_end]['bl']                                    # ended by the time limit
  # the light hand (80 Nm) keeps the normal gain yielding, so the hold cap is what is measured here
  t_on = next((i - k_end for i in range(k_end, 1600) if on[i]['cap'] >= 0.9), None)
  t_off = next((i - k_end for i in range(k_end, 1600) if off[i]['cap'] >= 0.9), None)
  assert t_on is not None and t_on <= 85 and (t_off is None or t_off >= 300)
  assert on[k_end + 90]['g'] >= off[k_end + 90]['g'] + 0.15                         # (HEAD: still bound by the slow rise)


def test_junction_turn_never_armed():
  on = run(junction_turn)
  assert _arms(on) == 0
  assert [r['g'] for r in on] == [r['g'] for r in run(junction_turn, on=False)]


@pytest.mark.parametrize("k,v", OFF)
def test_each_switch_alone_off(k, v, monkeypatch):
  monkeypatch.setattr(P, k, v)
  out = run(lc_light)
  assert len(out) == 1600
  if k == "LC_HOLD_FLOOR_FRAC":
    assert max(r['g'] for r in out[420:610]) <= 0.004
  if k == "LC_HOLD_RETURN_S":
    assert _t_to(out, 610, 0.9 * out[295]['g']) is None or _t_to(out, 610, 0.9 * out[295]['g']) >= 200
