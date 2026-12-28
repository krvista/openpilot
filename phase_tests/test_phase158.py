"""Phase 158 (t226, report §198): the raw-torque part of the MDPS zero-offset shift's hand test (|tq| >=
MDPS_ZERO_COMP_HAND_NM) counts only after MDPS_ZERO_COMP_HAND_DEBOUNCE consecutive frames; a raw frame not yet counted
holds the shift (no step, no take-off, no gain cut). Strict (EPS flag, driver_pressed, >= FAST_RETURN_NM steady) stays
instant. Kill: MDPS_ZERO_COMP_HAND_DEBOUNCE = 0 (or 1) = Phase 156 (d6c6d4fea) exactly."""
import os

import numpy as np
import pytest

import phase_tests.test_phase155 as t
from phase_tests.harness import Sim
from phase_tests.test_phase148 import KPH, _trace, cfg
from phase_tests.test_phase153 import P153_DIGEST, P153_KILL
from phase_tests.test_phase155 import P153_MZ_DIGEST, P156_MZ_DIGEST, _trace_mz, sc_
from opendbc.car.hyundai.values import CarControllerParams as P

ROOT = os.path.normpath(os.path.join(os.path.dirname(__file__), ".."))
# sha256 of test_phase155._trace_mz() with the Phase 154 kills, shipped (debounce 5)
P158_MZ_DIGEST = "d09b3f9c70204a9bb53e506404142caca1e8419eb0dea9202ef8c62f9c8c7512"
N = P.MDPS_ZERO_COMP_HAND_DEBOUNCE


@pytest.fixture
def _before_phase203():
  """the digest and the frame by frame comparisons with another build in the tests marked with it are those of the build before
  Phase 203 (within 2 s of a press the message gain goes to 0 while the chain's angle and the angle sent stand a degree or
  more beyond the wheel; the angle is not the same in the two builds such a test compares, so the one can be at 0 where the
  other keeps its own gain - each is at most its own message without Phase 203): held off on these tests, its own tests are
  in test_phase203.py"""
  saved = P.PULL_AWAY_CUT
  P.PULL_AWAY_CUT = False
  yield
  P.PULL_AWAY_CUT = saved


def src(rel):
  with open(os.path.join(ROOT, rel), encoding="utf-8") as f:
    return f.read()


def run(sc, b, db=None, pressed=None, on=True):
  """per frame (active, bus, message gain, shift (CAN units)); STEERING_ANGLE_2 = wheel + b, learned c = b"""
  kw = {} if db is None else dict(MDPS_ZERO_COMP_HAND_DEBOUNCE=db)
  out = []
  with cfg(MDPS_ZERO_COMP=on, **kw):
    s = Sim()
    s.cc.__class__ = t._MzCC
    t._MZ[0] = (float(b), float(b), 30)
    try:
      for k in range(len(sc['tq'])):
        w = float(sc['wheel'][k])
        s.step(v=sc['v'] * KPH, tq=float(sc['tq'][k]), wheel=w, cmd=float(sc['cmd'][k]), mdps_angle_2=w + b,
               lat_active=True, cruise_enabled=True, lane_prob_min=1.0,
               pressed=None if pressed is None else bool(pressed[k]))
        m = s.lkas_alt()
        out.append((int(m['LKAS_ANGLE_ACTIVE']), float(m['ADAS_StrAnglReqVal']), float(m['ADAS_ACIAnglTqRedcGainVal']),
                    int(s.cc.mzc_bus_c)))
    finally:
      t._MZ[0] = None
  return out


def kill_run(sc, b, pressed=None):
  """the comp-off build (review: run() sets the switch itself, so it has to be passed in)"""
  return run(sc, b, pressed=pressed, on=False)


def test_constants():
  assert P.MDPS_ZERO_COMP is True and P.MDPS_ZERO_COMP_HAND_DEBOUNCE == 5
  assert P.MDPS_ZERO_COMP_HAND_NM == 60.0 == P.MDPS_ZERO_COMP_PREFADE_NM and P.FAST_RETURN_NM == 120.0
  assert P.ACIGAIN_PRESS_RAW_NM == 350.0 and P.FAST_RETURN_TOP_NM == 280.0   # press thresholds unchanged


@pytest.mark.usefixtures("before_phase319")   # (Phase 319, later: digests of an earlier build over drives with sudden grabs)
@pytest.mark.usefixtures("before_phase264")   # (Phase 264, later: digests of earlier builds over drives with a let-go below 60 km/h)
@pytest.mark.usefixtures("before_phase217")   # (Phase 217, later: the press floor held off - a digest / exact compare with an earlier build)
@pytest.mark.usefixtures("_before_phase213")   # (Phase 213, later: the digest is of a build whose 60 Nm hand frames carry the cut)
@pytest.mark.usefixtures("_before_phase203")
@pytest.mark.usefixtures("before_phase204")   # (Phase 204, later: the count-form freeze cap held off)
def test_kill_digest(monkeypatch):
  monkeypatch.setattr(P, "CMD_CATCHUP", False)   # Phase 162 (later): one 0.1-deg step on the bus angle on a confirmed trend
  with cfg(**P153_KILL):
    for db in (0, 1):
      with cfg(MDPS_ZERO_COMP_HAND_DEBOUNCE=db):
        assert _trace_mz() == P156_MZ_DIGEST         # the kill = Phase 156 (d6c6d4fea) exactly
    with cfg(MDPS_ZERO_COMP=False):
      assert _trace_mz() == P153_MZ_DIGEST
    assert _trace_mz() == P158_MZ_DIGEST             # shipped: the debounce acts
    assert _trace() == P153_DIGEST                   # no learned offset fed: inert


@pytest.mark.parametrize("length", [1, 2, 3, 4])
def test_short_raw_spike_keeps_the_shift_and_the_gain(length):
  """a raw 60-119 Nm spike shorter than the debounce: the shift stays (it would move AWAY from the wheel), the message
  gain is the gain without the shift, and the shift is still fully on afterwards (no quiet-frame restart)"""
  assert length < N
  sc = sc_(cmd=3.0, wheel=1.0, tq=-80.0, start=400, length=length)
  new = run(sc, b=0.8)
  ref = kill_run(sc, b=0.8)
  assert all(r[3] == 8 for r in new[399:900])
  assert all(abs(new[k][2] - ref[k][2]) < 1e-9 for k in range(399, 900))
  old = run(sc, b=0.8, db=0)                           # Phase 156: off at once, back only after quiet + ramp
  assert old[400][3] < 8 and old[400 + length + P.MDPS_ZERO_COMP_QUIET_FRAMES - 1][3] < 8


def test_debounce_counting():
  sc = sc_(cmd=3.0, wheel=1.0, tq=-80.0, start=400, length=200)
  new = run(sc, b=0.8)
  k = [r[3] for r in new]
  assert all(x == 8 for x in k[399:400 + N - 1])       # frames 1 .. N-1: held
  assert k[400 + N - 1] < 8                            # frame N: the hand rule (Phase 156) from here on
  for db in (3, 8):
    k = [r[3] for r in run(sc, b=0.8, db=db)]
    assert all(x == 8 for x in k[399:400 + db - 1]) and k[400 + db - 1] < 8
  # a dip below 60 restarts the count
  tq = np.zeros(900)
  tq[400:404] = -80.0
  tq[405:409] = -80.0
  sc2 = dict(sc_(cmd=3.0, wheel=1.0), tq=tq)
  assert all(r[3] == 8 for r in run(sc2, b=0.8)[399:900])


@pytest.mark.parametrize("b,cmd,wheel,tq", [(0.8, 3.0, 1.0, -300.0), (0.8, 1.0, 3.0, 300.0), (-0.6, 2.0, 0.0, -260.0),
                                            (1.2, -2.0, 0.5, 400.0), (0.8, 3.0, 2.95, -300.0), (1.0, 3.0, 1.0, -500.0)])
@pytest.mark.usefixtures("_before_phase203")
def test_strict_instant_identical_to_phase156(b, cmd, wheel, tq):
  """a strict hand (>= FAST_RETURN_NM steady; 350+: driver_pressed / EPS flag after its own debounce) from its first
  frame: the whole trace (bus, gain, shift) is Phase 156's - the 60-119 frames of the ramp down follow >= N raw frames"""
  sc = sc_(cmd=cmd, wheel=wheel, tq=tq, start=400, length=300, ramp=40)
  assert run(sc, b=b) == run(sc, b=b, db=0)
  ref = kill_run(sc, b=b)
  new = run(sc, b=b)
  for k in range(400, 740):
    for W in (wheel, wheel + b):
      assert new[k][2] <= ref[k][2] + 1e-9
      assert new[k][2] * abs(new[k][1] - W) <= ref[k][2] * abs(ref[k][1] - W) + 1e-6, (k, W)


@pytest.mark.parametrize("tqv", [0.0, -40.0, -80.0])
def test_eps_press_instant(tqv):
  """the EPS press flag takes the shift off on its first frame (any torque), as in Phase 156"""
  n = 900
  pr = np.zeros(n, bool)
  pr[400:420] = True
  sc = sc_(cmd=3.0, wheel=1.0, tq=tqv, start=400, length=20)
  new = run(sc, b=0.8, pressed=pr)
  old = run(sc, b=0.8, db=0, pressed=pr)
  ref = kill_run(sc, b=0.8, pressed=pr)
  assert new[399][3] == 8 and new[400][3] < 8
  assert [r[:4] for r in new[:421]] == [r[:4] for r in old[:421]]
  for k in range(400, 420):
    for W in (1.0, 1.8):
      assert new[k][2] <= ref[k][2] + 1e-9
      assert new[k][2] * abs(new[k][1] - W) <= ref[k][2] * abs(ref[k][1] - W) + 1e-6, (k, W)


@pytest.mark.usefixtures("before_phase217")   # (Phase 217, later: the press floor held off - the rule this test pins: under a press no more gain, force or bus motion than the build before)
@pytest.mark.usefixtures("_before_phase213")   # (Phase 213, later: pins the 60 Nm rule on frames that are not strict)
@pytest.mark.usefixtures("_before_phase203")
@pytest.mark.parametrize("seed", [1, 2, 3, 4])
def test_fuzz_strict_and_counted_hand_frames(seed):
  """fuzz: strict frames (>= 120 Nm) and raw frames at or after the N-th consecutive one keep Phase 156's guarantee
  (gain and gain x gap in both wheel frames never above comp off); pending frames' gap excess never above the shift"""
  b = [0.8, -0.6, 1.2, 0.3][seed - 1]
  sc = t.fuzz(seed, b=b)
  new = t.run(sc, b=b)
  ref = t.run(sc, b=b, on=False)
  tq = sc['tq']
  run_ = 0
  for k in range(1, len(tq)):
    run_ = run_ + 1 if abs(tq[k]) >= 60 else 0
    if new[k][0] != 2 or ref[k][0] != 2:
      continue
    wh = sc['wheel'][k]
    if abs(tq[k]) >= 120 or run_ >= N:
      assert t._gap_ok(new, ref, wh, wh + b, k), k
    elif abs(tq[k]) >= 60:
      for W in (wh, wh + b):
        assert abs(new[k][1] - W) <= abs(ref[k][1] - W) + abs(new[k][4]) / 10.0 + 1e-6, k
    assert abs(new[k][4]) - abs(new[k - 1][4]) <= 1, k


def test_docs():
  c = src("CHANGELOG.md")
  assert c.index("* Phase 158 (") < c.index("* Phase 156 (")
  rules = src("tools/i6nv3_bench/STEERING_RULES.md")
  assert "MDPS_ZERO_COMP_HAND_DEBOUNCE" in rules and "Phase 158" in rules


def test_kill_run_is_really_comp_off():
  """review: the reference used by the <= comp-off asserts carries no shift"""
  sc = t.sc_(cmd=3.0, wheel=1.0)
  ref = kill_run(sc, 0.8)
  assert all(r[3] == 0 for r in ref) and ref != run(sc, 0.8)
