"""Phase 108 (report t155): matched handover at a let-go in a corner (values.py MATCH_HANDOVER_*).

At a Phase 104 let-go (FAST_RETURN_FRAMES let-go frames after a press) with the wheel where op's request is (|request -
wheel| and |wire - wheel| within MATCH_HANDOVER_DEG_V) and a real corner (|request| >= MATCH_HANDOVER_MIN_DEG), the gain
on the message rises to the hands-off level at up to MATCH_HANDOVER_RATE per frame (easing in). Overlay on the message
gain only: every frame that is not a let-go carries the normal (HEAD) gain, the wire never changes."""
import hashlib
import math

import numpy as np
import pytest

from phase_tests.harness import Sim
from opendbc.car.hyundai.values import CarControllerParams as P

KPH = 1 / 3.6
DT = 0.01
T_REL = 2.0

# sha256 of scenario_trace() run on HEAD 082f97d94 (Phase 107, before Phase 108; MATCH_HANDOVER absent there)
HEAD_DIGEST = "053c8cb246d48674e62e1a38ee28af9460cad6c156d0e2100dc5d562f32882f7"


def corner_release(on, v_kph=50.0, req=12.0, held=12.5, t_re=None, re_tq=450.0, n=300, seed=0, sat=1.2, blinker=False):
  """A steady corner: op requests `req`; the driver holds the wheel at `held` pressing (430 Nm into the corner) for
  1.5 s, then lets go (torque to 0 in 60 ms). Hands off the wheel follows the received angle with the received gain
  (30 ms delay) and unwinds toward straight with the rest (self-aligning, `sat` 1/s). Optional re-grab t_re s after the
  let-go (torque ramps to re_tq in 50 ms, the wheel stays where it is)."""
  keep = getattr(P, 'MATCH_HANDOVER', False)
  P.MATCH_HANDOVER = on
  try:
    rng = np.random.default_rng(seed)
    s = Sim(); v = v_kph * KPH
    wheel = req; buf = [(req, 0.0)] * 3
    rows = []
    sg = math.copysign(1.0, held)
    for k in range(int(T_REL / DT) + n):
      t = k * DT
      if 0.5 <= t < T_REL:
        hand, tq = 1.0, 430.0 * sg
      elif T_REL <= t < T_REL + 0.06:
        hand = 1.0 - (t - T_REL) / 0.06; tq = 430.0 * sg * hand
      else:
        hand, tq = 0.0, 0.0
      regrab = t_re is not None and t >= T_REL + t_re
      if regrab:
        f = min((t - T_REL - t_re) / 0.05, 1.0); hand, tq = 1.0, re_tq * sg * f
      wd, gd = buf[0]
      tq += rng.normal(0.0, 8.0)
      if regrab:
        pass
      elif hand >= 0.999 and t >= 0.5:
        wheel += float(np.clip(held - wheel, -1.0, 1.0))
      else:
        wheel += (1.0 - hand) * (gd * (wd - wheel) / 0.06 - (1.0 - gd) * sat * wheel) * DT
      s.step(v=v * 1.0, tq=tq, wheel=wheel, cmd=req, blinker=blinker)
      m = s.lkas_alt(); act = m['LKAS_ANGLE_ACTIVE'] == 2
      tx = m['ADAS_StrAnglReqVal'] if act else wheel
      g = m['ADAS_ACIAnglTqRedcGainVal'] if act else 0.0
      buf = buf[1:] + [(tx, g)]
      rows.append(dict(t=t, tq=tq, wheel=wheel, tx=tx, g=g, act=act, mh=bool(getattr(s.cc, 'mh_on', False)),
                       eps=s._press_frames >= 5, drv=bool(s.cc.driver_pressed), falling=bool(s.cc.fr_falling),
                       sf=int(s.cc.steer_debug_flags)))
    return rows
  finally:
    P.MATCH_HANDOVER = keep


def open_loop(on, seed):
  """Scripted open-loop drive (same inputs on / off): corners and straights, presses, holds, let-gos, re-grabs, noise,
  15-110 km/h, the wheel often left where the request is."""
  keep = getattr(P, 'MATCH_HANDOVER', False)
  P.MATCH_HANDOVER = on
  try:
    rng = np.random.default_rng(seed)
    s = Sim(); out = []
    v = 50 * KPH; req = 0.0; wheel = 0.0; lvl = 0.0; blink = False
    for k in range(6000):
      if k % 250 == 0:
        v = float(rng.uniform(15, 110)) * KPH; req = float(rng.choice([-1, 1])) * float(rng.uniform(0, 25))
        blink = rng.random() < 0.08
      if k % 120 == 0:
        lvl = float(rng.choice([0.0, 0.0, 60.0, 150.0, 250.0, 450.0, 700.0])) * float(rng.choice([-1, 1]))
      tq = lvl + float(rng.normal(0, 25))
      if abs(lvl) >= 350:
        wheel += 0.08 * (req + float(rng.normal(0, 1.5)) - wheel)
      else:
        wheel += 0.05 * (req - wheel) + float(rng.normal(0, 0.05))
      s.step(v=v, tq=tq, wheel=wheel, cmd=req, blinker=blink)
      m = s.lkas_alt()
      out.append(dict(act=m['LKAS_ANGLE_ACTIVE'], tx=m['ADAS_StrAnglReqVal'], g=m['ADAS_ACIAnglTqRedcGainVal'], tq=tq,
                      eps=s._press_frames >= 5, drv=bool(s.cc.driver_pressed), falling=bool(s.cc.fr_falling),
                      wheel=wheel, blink=blink, mh=bool(getattr(s.cc, 'mh_on', False))))
    return out
  finally:
    P.MATCH_HANDOVER = keep


def scenario_trace():
  """Digest of the LKAS_ALT output (active, angle, gain) and the steer flags over corner releases and open-loop drives.
  Golden: HEAD 082f97d94 with this exact function (MATCH_HANDOVER absent: the setattr is a no-op there)."""
  h = hashlib.sha256()
  for kw in (dict(), dict(v_kph=90.0, req=4.0, held=4.3), dict(held=4.0), dict(t_re=0.2), dict(v_kph=30.0, req=-20.0, held=-19.0),
             dict(blinker=True)):
    for r in corner_release(False, **kw):
      h.update(b"%d,%.4f,%.4f,%d;" % (r['act'], r['tx'], r['g'], r['sf']))
  for seed in (0, 1):
    for r in open_loop(False, seed):
      h.update(b"%d,%.4f,%.4f;" % (r['act'], r['tx'], r['g']))
  return h.hexdigest()


def strict(r):
  return r['eps'] or r['drv'] or (abs(r['tq']) >= P.FAST_RETURN_NM and not r['falling'])


def t_gain(rows, level):
  k0 = int(T_REL / DT)
  return next(i for i, r in enumerate(rows[k0:]) if r['g'] >= level) * DT


def test_shipped_values():
  assert P.MATCH_HANDOVER is True                                    # owner pre-approved ON (report t155)
  assert P.MATCH_HANDOVER_DEG_V == [2.5, 1.5] and P.MATCH_HANDOVER_SPEEDS_KPH == [40.0, 100.0]
  assert P.MATCH_HANDOVER_MIN_DEG == 3.0 and P.MATCH_HANDOVER_MIN_KPH == 15.0 and P.MATCH_HANDOVER_RATE == 0.12
  # the press thresholds are not touched
  assert P.FAST_RETURN_NM == 120.0 and P.FAST_RETURN_TOP_NM == 280.0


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


@pytest.mark.usefixtures("before_phase319")   # (Phase 319, later: digests of an earlier build over drives with sudden grabs)
@pytest.mark.usefixtures("before_phase217")   # (Phase 217, later: the press floor held off - a digest / exact compare with an earlier build)
@pytest.mark.usefixtures("before_phase264")   # (Phase 264, later: digests of earlier builds over drives with a let-go under a blinker)
@pytest.mark.usefixtures("_before_phase203")
def test_kill_switch_identical_to_head(monkeypatch):
  monkeypatch.setattr(P, "CMD_CATCHUP", False)   # Phase 162 (later): one 0.1-deg step on the bus angle on a confirmed trend
  monkeypatch.setattr(P, "TX_ENVELOPE_PASSIVE", False)   # Phase 172 (later): a frame the panda must drop goes out passive
  monkeypatch.setattr(P, "EARLY_YIELD", False)   # Phase 111 (later) caps the message gain under a hand on straights
  monkeypatch.setattr(P, "LC_HOLD", False)       # Phase 112 (later) holds the gain low through a blinker lane change
  monkeypatch.setattr(P, "VM_REJECT_ANCHOR", False)  # Phase 140 (later)
  monkeypatch.setattr(P, "HOLD_CLIMB_FREEZE", False)  # Phase 148 (later): no gain rise while a hand holds against op
  assert scenario_trace() == HEAD_DIGEST


def test_kill_switch_never_hands_over():
  for kw in (dict(), dict(v_kph=90.0, req=4.0, held=4.3)):
    assert not any(r['mh'] for r in corner_release(False, **kw))


@pytest.mark.parametrize("v_kph,req,held", [(50.0, 12.0, 12.5), (30.0, -20.0, -19.0), (90.0, 4.0, 4.3), (100.0, -3.5, -3.0)])
def test_matched_release_fast_gain_rise(v_kph, req, held):
  on, off = corner_release(True, v_kph, req, held), corner_release(False, v_kph, req, held)
  assert any(r['mh'] for r in on)
  assert t_gain(on, 0.6) <= t_gain(off, 0.6) - 0.1
  assert t_gain(on, 0.6) <= 0.25
  g = np.array([r['g'] for r in on])
  assert np.diff(g).max() <= P.MATCH_HANDOVER_RATE + 1e-6                 # no gain step
  # the wheel unwinds less (closed loop of this toy model)
  k0 = int(T_REL / DT)
  unw = lambda rows: max(abs(req) - abs(r['wheel']) for r in rows[k0:k0 + 100])
  assert unw(on) <= unw(off) + 1e-6
  # before the let-go: HEAD's output
  assert [(r['tx'], r['g']) for r in on[:k0]] == [(r['tx'], r['g']) for r in off[:k0]]


@pytest.mark.parametrize("held", [6.0, 18.0, 9.0])
def test_unmatched_release_unchanged(held):
  # |request - wheel| beyond the band: Phase 104 as before (bit for bit)
  on, off = corner_release(True, held=held), corner_release(False, held=held)
  assert not any(r['mh'] for r in on)
  assert [(r['tx'], r['g'], r['sf']) for r in on] == [(r['tx'], r['g'], r['sf']) for r in off]


def test_near_straight_unchanged():
  on, off = corner_release(True, req=2.0, held=2.2), corner_release(False, req=2.0, held=2.2)
  assert not any(r['mh'] for r in on)
  assert [(r['tx'], r['g']) for r in on] == [(r['tx'], r['g']) for r in off]


def test_blinker_unchanged():
  on, off = corner_release(True, blinker=True), corner_release(False, blinker=True)
  assert not any(r['mh'] for r in on)
  assert [(r['tx'], r['g']) for r in on] == [(r['tx'], r['g']) for r in off]


@pytest.mark.usefixtures("before_phase217")   # (Phase 217, later: the press floor held off - the rule this test pins: under a press no more gain, force or bus motion than the build before)
@pytest.mark.usefixtures("before_phase325")   # (Phase 325, later: after a let-go its bus angle follows the gain of the message, which the handover changes; strict frames: test_phase325.py)
@pytest.mark.parametrize("seed", [0, 1, 2, 3])
def test_nothing_in_strict_frames(seed, monkeypatch):
  """Flag, driver_pressed, or |torque| >= FAST_RETURN_NM not falling: the message is HEAD's (gain and wire), so gain and
  gain x |wire - wheel| are never above HEAD. The wire is HEAD's in every frame."""
  # Phase 122 (later): the lane-change hold floor is 10 % of the gain before the push, which the handover changes
  monkeypatch.setattr(P, "LC_HOLD_FLOOR_FRAC", 0.0)
  on, off = open_loop(True, seed), open_loop(False, seed)
  assert any(r['mh'] for r in on), "the scripted drive must exercise the handover"
  n = 0
  for a, b in zip(on, off):
    assert a['tx'] == b['tx'] and a['act'] == b['act']
    if strict(a) or a['blink']:
      n += 1
      assert not a['mh']
      assert a['g'] == b['g']
    elif a['g'] != b['g']:
      assert a['mh'] and a['g'] > b['g']                                # only the handover, only upward
  assert n > 1000


@pytest.mark.parametrize("t_re", [0.1, 0.15, 0.4])
def test_regrab_cancels_in_the_same_frame(t_re):
  on, off = corner_release(True, t_re=t_re), corner_release(False, t_re=t_re)
  k_re = next(i for i, r in enumerate(on) if r['t'] >= T_REL + t_re and abs(r['tq']) >= P.FAST_RETURN_NM)
  assert any(r['mh'] for r in on[k_re - 10:k_re])                       # the handover was running
  # inputs are the same up to the re-grab (open loop from there: the wheel stays); from the re-grab frame on the gain is
  # never above the normal gain of the same run
  for a in on[k_re:]:
    if strict(a):
      assert not a['mh']
  assert not on[k_re]['mh']


def test_regrab_open_loop_same_frame():
  """Open loop with identical inputs: a re-grab 0.1 s into a handover carries HEAD's gain in its first strict frame."""
  keep = P.MATCH_HANDOVER
  rows = {}
  try:
    for on in (True, False):
      P.MATCH_HANDOVER = on
      s = Sim(); out = []
      for k in range(400):
        t = k * DT
        tq = 430.0 if 0.5 <= t < 2.0 else (430.0 * (1 - (t - 2.0) / 0.06) if t < 2.06 else (450.0 if t >= 2.16 else 0.0))
        s.step(v=50 * KPH, tq=tq, wheel=12.3, cmd=12.0)
        m = s.lkas_alt()
        out.append((m['ADAS_ACIAnglTqRedcGainVal'], m['ADAS_StrAnglReqVal'], bool(getattr(s.cc, 'mh_on', False)), tq))
      rows[on] = out
  finally:
    P.MATCH_HANDOVER = keep
  on, off = rows[True], rows[False]
  k_re = int(2.16 / DT)
  assert any(r[2] for r in on[k_re - 8:k_re])
  assert on[k_re][3] >= P.FAST_RETURN_NM
  assert on[k_re:] == off[k_re:] or all(a[0] == b[0] and a[1] == b[1] for a, b in zip(on[k_re:], off[k_re:]))


@pytest.mark.parametrize("v_kph,req,held,sat", [(110.0, 10.9, 12.9, 2.5), (50.0, 30.7, 30.2, 2.5), (70.0, 18.5, 20.5, 2.5)])
def test_no_gain_step_after_a_passive_frame(v_kph, req, held, sat):
  # a fast unwind can make the wire passive (wheel outrun) right before the let-go: the handover starts from the gain on
  # the message (0 while passive), never from the internal one
  on = corner_release(True, v_kph, req, held, sat=sat)
  g = np.array([r['g'] for r in on])
  assert np.diff(g).max() <= P.MATCH_HANDOVER_RATE + 1e-6
