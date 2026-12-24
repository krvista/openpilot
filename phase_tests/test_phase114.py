"""Phase 114 (report t165; t164 c3 19:14:39): the Phase 112 lane-change hold does not arm on a junction turn
(values.py LC_HOLD_TURN_*).

The hold arms only if the blinker came on at >= 30 km/h (A) and |wheel| stayed below 30 deg for the 3 s before the arm
(B). In strict frames (EPS flag / driver_pressed / raw |torque| >= 120 Nm not falling) the message gain is capped at the
ungated Phase 112 machine's cap, so under a hand it is never above HEAD; out of them that cap rises at the 37a rise cap.
Its own switch LC_HOLD_TURN_GATE was removed in Phase 170 (the family's kill is LC_HOLD = False). The tests compare the
shipped gate with the gate held open (test only: LC_HOLD_TURN_EDGE_KPH = LC_HOLD_TURN_FRAMES = -1, every blinker edge and
every wheel history passes), which is HEAD 0f1d254 (Phase 112 without the gate) bit for bit (HEAD_DIGEST)."""
import hashlib

import numpy as np
import pytest

from phase_tests.harness import Sim
from opendbc.car.hyundai.values import CarControllerParams as P

KPH = 1 / 3.6
# HEAD 0f1d254 (Phase 112 without the gate), the four scenarios below, every frame (tx, gain, lc_on)
HEAD_DIGEST = "19dc3fd69df977f3844ca7dfb89a24bca10dd06e94e1969c415990209913d4e0"


@pytest.fixture(autouse=True)
def _phase122_off(monkeypatch):
  # Phase 122 (later) keeps a 10 % floor in the hold, returns in 0.8 s and debounces blinker gaps: this file pins the
  # Phase 114 design (its HEAD digests and the ~0 hold), so the Phase 122 switches are off here (test_phase122.py covers them)
  for k, v in (("LC_HOLD_FLOOR_FRAC", 0.0), ("LC_HOLD_RETURN_S", 0.0), ("LC_HOLD_GAP_DEBOUNCE_FRAMES", 0)):
    monkeypatch.setattr(P, k, v)


def _ramp(i, a, b, va, vb):
  return va + (vb - va) * min(max((i - a) / max(b - a, 1), 0.0), 1.0)


def lane_change(i):
  """80 km/h: push 420 Nm 3.0-3.4 s, hand guides at 150 Nm to 7 s, blinker 3.3-6.1 s, wheel within 4 deg."""
  tq = 420.0 if 300 <= i < 340 else (150.0 if 340 <= i < 700 else 0.0)
  return {"v": 80.0, "tq": tq, "wheel": _ramp(i, 300, 700, 0.0, 4.0) if i < 700 else 0.0, "blinker": 330 <= i < 610}


def junction_turn(i):
  """c3 19:14:39 shape: blinker on at 24 km/h, wheel to 128 deg, still pressing (400 Nm) while passing 30 km/h; then a
  bend at 40 km/h with a light hand."""
  v = _ramp(i, 300, 900, 24.0, 40.0)
  wheel = _ramp(i, 320, 500, 0.0, 128.0) if i < 650 else _ramp(i, 650, 800, 128.0, 0.0)
  tq = 400.0 if 340 <= i < 760 else (90.0 if 760 <= i < 1200 else 0.0)
  return {"v": v, "tq": tq, "wheel": wheel, "blinker": 300 <= i < 900}


def wheel_before_arm(i):
  """40 km/h throughout (A passes): a 60 deg turn to 4.5 s, blinker on at 4.6 s and a push 4.7-5.1 s (B blocks)."""
  return {"v": 40.0, "tq": 420.0 if 470 <= i < 510 else (150.0 if 510 <= i < 700 else 0.0),
              "wheel": 60.0 if 100 <= i < 450 else 0.0, "blinker": 460 <= i < 680}


def blinker_below_30(i):
  """A blinker that comes on at 26 km/h and a push once the car is above 30 km/h (B passes: wheel small)."""
  v = _ramp(i, 300, 500, 26.0, 36.0)
  return {"v": v, "tq": 420.0 if 450 <= i < 490 else (150.0 if 490 <= i < 700 else 0.0), "wheel": 2.0, "blinker": 300 <= i < 680}


SCEN = (lane_change, junction_turn, wheel_before_arm, blinker_below_30)


def run(scen, gate=True, n=1500, lc=True):
  """Open loop through the real CarController. gate False holds the gate open (= HEAD 0f1d254, no gate)."""
  keep = {k: getattr(P, k) for k in ('EARLY_YIELD', 'LC_HOLD', 'LC_HOLD_TURN_EDGE_KPH', 'LC_HOLD_TURN_FRAMES')}
  P.EARLY_YIELD, P.LC_HOLD = False, lc
  if not gate:
    P.LC_HOLD_TURN_EDGE_KPH, P.LC_HOLD_TURN_FRAMES = -1.0, -1
  try:
    s = Sim()
    out = []
    for i in range(n):
      x = scen(i)
      s.step(v=x['v'] * KPH, tq=x['tq'], wheel=x['wheel'], cmd=0.0, cruise_enabled=True, lfa_state=0, blinker=x['blinker'],
             pressed=x['tq'] >= 300.0)
      m = s.lkas_alt()
      cc = s.cc
      strict = x['tq'] >= 300.0 or bool(cc.driver_pressed) or (x['tq'] >= 120.0 and not bool(getattr(cc, 'fr_falling', False)))
      out.append({"tx": m['ADAS_StrAnglReqVal'], "g": m['ADAS_ACIAnglTqRedcGainVal'], "on": bool(cc.lc_on), "strict": strict})
    return out
  finally:
    for k, v in keep.items():
      setattr(P, k, v)


def digest(gate=True):
  h = hashlib.sha256()
  for sc in SCEN:
    for r in run(sc, gate):
      h.update(f"{r['tx']:.6f} {r['g']:.6f} {int(r['on'])}|".encode())
  return h.hexdigest()


def _arms(out):
  return sum(1 for a, b in zip(out, out[1:], strict=False) if b['on'] and not a['on'])


def test_shipped_values():
  assert P.LC_HOLD is True and not hasattr(P, "LC_HOLD_TURN_GATE")   # shipped ON (t165); its switch removed (Phase 170)
  assert P.LC_HOLD_TURN_EDGE_KPH == 30.0 and P.LC_HOLD_TURN_DEG == 30.0 and P.LC_HOLD_TURN_FRAMES == 300
  assert P.LC_HOLD_TURN_STRICT_NM == 120.0
  assert P.LC_HOLD_MIN_KPH == 30.0 and P.LC_HOLD_PRE_FRAMES == 200 and P.LC_HOLD_LETGO_FRAMES == 50   # Phase 112 untouched
  assert P.ACIGAIN_PRESS_RAW_NM == 350.0 and P.FAST_RETURN_TOP_NM == 280.0                            # press thresholds


@pytest.fixture
def _before_phase203():
  """the digests in the tests marked with it are of the build before Phase 203 (the last step on the message: within 2 s of a
  press and with a hand on the wheel the message gain goes to 0 while the chain's angle and the angle sent stand a degree or
  more beyond the wheel, away from the request or with the request anchored on the wheel; the drives of these digests press
  the wheel), and so is the rise of at most the 37a cap a frame in test_turn_gives_back_the_gain_off_the_hand (after a
  frame at 0 that step brings the gain back by its own rule, up to PULL_AWAY_CUT_GAIN_STEP a frame): held off on these
  tests, its own tests are in test_phase203.py"""
  saved = P.PULL_AWAY_CUT
  P.PULL_AWAY_CUT = False
  yield
  P.PULL_AWAY_CUT = saved


@pytest.mark.usefixtures("_before_phase203")
def test_open_gate_is_head(monkeypatch):
  monkeypatch.setattr(P, "HOLD_CLIMB_FREEZE", False)  # Phase 148 (later): no gain rise while a hand holds against op
  assert digest(gate=False) == HEAD_DIGEST


def test_lc_hold_off_unaffected():
  for sc in SCEN:
    a, b = run(sc, gate=True, lc=False), run(sc, gate=False, lc=False)
    assert [(r['tx'], r['g']) for r in a] == [(r['tx'], r['g']) for r in b]


def test_turn_with_blinker_below_30_does_not_arm():
  on, off = run(junction_turn, gate=True), run(junction_turn, gate=False)
  assert _arms(off) == 1                                               # HEAD armed on this turn (c3 19:14:39)
  assert _arms(on) == 0
  on, off = run(blinker_below_30, gate=True), run(blinker_below_30, gate=False)
  assert _arms(off) == 1 and _arms(on) == 0


def test_big_wheel_before_arming_does_not_arm():
  on, off = run(wheel_before_arm, gate=True), run(wheel_before_arm, gate=False)
  assert _arms(off) == 1 and _arms(on) == 0


def test_lane_change_arms_as_before():
  on, off = run(lane_change, gate=True), run(lane_change, gate=False)
  assert _arms(on) == 1
  assert [(r['tx'], r['g'], r['on']) for r in on] == [(r['tx'], r['g'], r['on']) for r in off]
  assert max(r['g'] for r in on[360:610]) <= 0.02                     # held ~0 through the blinker


@pytest.mark.usefixtures("before_phase215")   # (Phase 215, later: the raw-torque leg of the strict frame held at 120 Nm, the rule this test pins)
@pytest.mark.parametrize("scen", SCEN)
def test_never_above_head_while_pressed(scen):
  on, off = run(scen, gate=True), run(scen, gate=False)
  assert [r['tx'] for r in on] == [r['tx'] for r in off]               # message gain only
  for a, b in zip(on, off, strict=False):
    if b['strict']:
      assert a['g'] <= b['g'] + 1e-9


@pytest.mark.usefixtures("_before_phase203")
def test_turn_gives_back_the_gain_off_the_hand():
  # c3 19:14:39: with HEAD the gain stayed low into the following bend; with the gate it comes back once the hand is light,
  # at no more than the 37a rise cap per frame
  on, off = run(junction_turn, gate=True), run(junction_turn, gate=False)
  g, g0 = np.array([r['g'] for r in on]), np.array([r['g'] for r in off])
  assert g[800:1100].mean() > g0[800:1100].mean() + 0.2
  assert np.diff(g[300:1200]).max() <= max(P.ACIGAIN_RATE_UP_CAP_V) + 0.004 + 1e-9


def test_turn_gives_back_the_gain_off_the_hand_with_the_pull_away_cut():
  # the same turn with Phase 203 as shipped (the test above holds it off). The frames this test is about, the gain coming
  # back off the hand, are the same: no more than the 37a rise cap per frame. The one frame that differs is in the press
  # before it: Phase 203 holds the gain at 0 on the strict frames 340 - 350 (the bus angle a degree or more behind a wheel
  # the hand turns, the request anchored on it) and brings it back at frame 351 with the bus angle 0.9 deg from the
  # wheel - by PULL_AWAY_CUT_GAIN_STEP, to a gain under the one without that step
  assert P.PULL_AWAY_CUT is True
  on, off = run(junction_turn, gate=True), run(junction_turn, gate=False)
  g, g0 = np.array([r['g'] for r in on]), np.array([r['g'] for r in off])
  assert g[800:1100].mean() > g0[800:1100].mean() + 0.2
  cap = max(P.ACIGAIN_RATE_UP_CAP_V) + 0.004 + 1e-9
  assert np.diff(g[760:1200]).max() <= cap and np.diff(g[352:1200]).max() <= cap and np.diff(g[300:350]).max() <= cap
  assert [i + 1 for i in range(299, 1199) if g[i + 1] - g[i] > cap] == [351]
  assert g[351] - g[350] <= P.PULL_AWAY_CUT_GAIN_STEP + 1e-9 and on[351]['strict'] and g[340:351].max() == 0.0
  saved = P.PULL_AWAY_CUT
  P.PULL_AWAY_CUT = False
  try:
    base = np.array([r['g'] for r in run(junction_turn, gate=True)])
  finally:
    P.PULL_AWAY_CUT = saved
  assert (g <= base + 1e-9).all() and [i for i in range(len(g)) if g[i] < base[i] - 1e-9] == list(range(340, 352))
