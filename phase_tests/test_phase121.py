"""Phase 121 (report t169; c6 22:30:36 / 22:32:26, c8 01:45:54): end the angle-passive latch early on a clean corner
let-go (values.py ANGLE_PASSIVE_EARLY_*).

The Phase 6d / 14-1 latch kept op passive (gain 0) for >= 0.5 s after a clean let-go, so the wheel free-unwound in the
corner. At >= ANGLE_PASSIVE_EARLY_MIN_KPH, after the Phase 104 let-go frames, the passivity is lifted when the wheel
unwinds AWAY from op's request or the hand left it on op's request (Phase 108 band); Phase 104 / 108 then take over.
The latch runs on unchanged underneath: a frame that is not a let-go is passive again (the HEAD state). Low speed and a
wheel unwinding toward the request keep the 50-frame exit bit for bit."""
import hashlib
import math

import numpy as np
import pytest

from phase_tests.harness import Sim
from opendbc.car.hyundai.values import CarControllerParams as P

KPH = 1 / 3.6
DT = 0.01
T_REL = 2.0

# sha256 of scenario_trace() run on HEAD 16abd8dfa (Phase 117 / 118, before Phase 121; ANGLE_PASSIVE_EARLY absent there)
HEAD_DIGEST = "4ccb99a9202cb71d149ac090db95242eb02b7c0dd96e9b1747fa6ef24c0e0f0f"


def corner_release(on, v_kph=45.0, req=45.0, held=45.0, t_re=None, re_tq=450.0, n=300, seed=0, sat=1.5, blinker=False,
                   v_end=None):
  """A sharp corner: op requests `req`; the driver holds the wheel at `held` (|held| >= 40 deg) pressing 430 Nm for
  1.5 s (angle-passive latches), then lets go (torque to 0 in 60 ms). Hands off the wheel follows the received angle
  with the received gain (30 ms delay) and unwinds toward straight with the rest (self-aligning, `sat` 1/s). Optional
  re-grab t_re s after the let-go (torque ramps to re_tq in 50 ms, the wheel stays where it is). Optional braking from
  the let-go to v_end at 4 m/s^2."""
  keep = getattr(P, 'ANGLE_PASSIVE_EARLY', False)
  P.ANGLE_PASSIVE_EARLY = on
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
      if v_end is not None and t >= T_REL:
        v = max(v_end * KPH, v - 4.0 * DT)
      s.step(v=v, tq=tq, wheel=wheel, cmd=req, blinker=blinker)
      m = s.lkas_alt(); act = m['LKAS_ANGLE_ACTIVE'] == 2
      tx = m['ADAS_StrAnglReqVal'] if act else wheel
      g = m['ADAS_ACIAnglTqRedcGainVal'] if act else 0.0
      buf = buf[1:] + [(tx, g)]
      rows.append(dict(t=t, tq=tq, wheel=wheel, tx=tx, g=g, act=act, latch=bool(s.cc.angle_passive_active),
                       early=bool(getattr(s.cc, 'ap_early_out', False)), eps=s._press_frames >= 5, drv=bool(s.cc.driver_pressed),
                       falling=bool(s.cc.fr_falling), sf=int(s.cc.steer_debug_flags), v=v))
    return rows
  finally:
    P.ANGLE_PASSIVE_EARLY = keep


def strict(r):
  return r['eps'] or r['drv'] or (abs(r['tq']) >= P.FAST_RETURN_NM and not r['falling'])


def t_gain(rows, level):
  k0 = int(T_REL / DT)
  return next((i for i, r in enumerate(rows[k0:]) if r['g'] >= level), 10**6) * DT


def unwind(rows, s=1.0):
  k0 = int(T_REL / DT)
  return abs(rows[k0 + int(s / DT)]['wheel'] - rows[k0 - 1]['wheel'])


def same(a, b):
  return [(r['tx'], r['g'], r['act'], r['sf']) for r in a] == [(r['tx'], r['g'], r['act'], r['sf']) for r in b]


def test_shipped_values():
  assert P.ANGLE_PASSIVE_EARLY is True
  assert P.ANGLE_PASSIVE_EARLY_MIN_KPH == 30.0 and P.ANGLE_PASSIVE_EARLY_AWAY_DEG == 2.0
  assert P.ANGLE_PASSIVE_EARLY_AWAY_MAX_DEG == 20.0 and P.ANGLE_PASSIVE_EARLY_AFTER_FRAMES == 300
  # the latch and the press thresholds are not touched
  assert P.ANGLE_PASSIVE_EXIT_FRAMES == 50 and P.ANGLE_PASSIVE_EXIT_TORQUE_NM == 260.0
  assert P.ANGLE_PASSIVE_ENTER_WHEEL_DEG == 40.0 and P.FAST_RETURN_NM == 120.0 and P.FAST_RETURN_FRAMES == 3


def test_latch_engages_in_the_scenario():
  off = corner_release(False)
  k0 = int(T_REL / DT)
  assert off[k0 - 1]['latch'] and not off[k0 - 1]['act']
  assert not any(r['early'] for r in off)                       # kill switch: never an early end


@pytest.mark.usefixtures("before_phase264")   # (Phase 264, later: its lift also acts where this rule is off or not reached)
@pytest.mark.parametrize("v_kph,req,held", [(45.0, 45.0, 45.0), (35.0, -50.0, -49.0), (60.0, 42.0, 42.5)])
def test_matched_letgo_hands_over(v_kph, req, held):
  on, off = corner_release(True, v_kph, req, held), corner_release(False, v_kph, req, held)
  k0 = int(T_REL / DT)
  assert any(r['early'] for r in on)
  # before the let-go: HEAD's output
  assert same(on[:k0], off[:k0])
  # the early end comes within ~0.1 s of the let-go, well before the 50-frame exit
  ke = next(i for i, r in enumerate(on) if r['early'])
  assert (ke - k0) * DT <= 0.12
  # the latch underneath runs as before
  assert [r['latch'] for r in on] == [r['latch'] for r in off]
  assert t_gain(on, 0.6) <= t_gain(off, 0.6) - 0.3
  assert unwind(on) < unwind(off) - 3.0


@pytest.mark.usefixtures("before_phase325")   # (Phase 325, later: compares two chains; the hold holds the wheel in both)
@pytest.mark.parametrize("v_kph,req,held", [(45.0, 55.0, 45.0), (35.0, -60.0, -48.0)])
def test_unwinding_away_from_the_request_hands_over(v_kph, req, held):
  # the hand left the wheel short of op's request; it unwinds toward straight = away from the request
  on, off = corner_release(True, v_kph, req, held), corner_release(False, v_kph, req, held)
  k0 = int(T_REL / DT)
  ke = next(i for i, r in enumerate(on) if r['early'])
  assert ke > k0
  # it waited for the wheel to move away by ANGLE_PASSIVE_EARLY_AWAY_DEG
  assert abs(on[ke]['wheel'] - on[k0 - 1]['wheel']) >= P.ANGLE_PASSIVE_EARLY_AWAY_DEG - 1e-6
  assert same(on[:ke], off[:ke])
  assert t_gain(on, 0.6) < t_gain(off, 0.6)
  assert unwind(on) < unwind(off)


@pytest.mark.parametrize("req,held", [(0.0, 45.0), (5.0, 48.0), (-10.0, -60.0)])
def test_unwinding_toward_the_request_unchanged(req, held):
  # self-centring toward op's request (a turn the driver steered, op wants it straighter): the 50-frame exit, bit for bit
  on, off = corner_release(True, req=req, held=held), corner_release(False, req=req, held=held)
  assert not any(r['early'] for r in on)
  assert same(on, off)


@pytest.mark.parametrize("req,held", [(70.0, 45.0), (-68.0, -46.0)])
def test_far_from_the_request_unchanged(req, held, monkeypatch):
  # the hand held the wheel more than ANGLE_PASSIVE_EARLY_AWAY_MAX_DEG from op's request: the driver steered another
  # path, so op does not grab it at the let-go - the 50-frame exit, bit for bit
  on, off = corner_release(True, 32.0, req, held), corner_release(False, 32.0, req, held)
  assert not any(r['early'] for r in on)
  assert same(on, off)
  monkeypatch.setattr(P, "ANGLE_PASSIVE_EARLY_AWAY_MAX_DEG", 90.0)   # (the gate is what holds it: without it, an early end)
  assert any(r['early'] for r in corner_release(True, 32.0, req, held))


@pytest.mark.parametrize("v_kph", [14.0, 20.0, 29.0])
def test_low_speed_unchanged(v_kph):
  # junction / parking turns: the 50-frame exit, bit for bit
  for req, held in ((45.0, 45.0), (55.0, 45.0)):
    on, off = corner_release(True, v_kph, req, held), corner_release(False, v_kph, req, held)
    assert not any(r['early'] for r in on)
    assert same(on, off)


def test_blinker_unchanged():
  on, off = corner_release(True, blinker=True), corner_release(False, blinker=True)
  assert not any(r['early'] for r in on)
  assert same(on, off)


def test_fast_return_off_unchanged(monkeypatch):
  monkeypatch.setattr(P, "FAST_RETURN", False)    # the let-go detector is Phase 104's
  on, off = corner_release(True), corner_release(False)
  assert not any(r['early'] for r in on)
  assert same(on, off)


@pytest.mark.usefixtures("before_phase219")
@pytest.mark.parametrize("t_re", [0.15, 0.2, 0.35])
def test_regrab_is_passive_again_in_the_same_frame(t_re):
  # a re-grab while the latch is still held: passive (gain 0) in the first frame that is not a let-go
  on, off = corner_release(True, t_re=t_re), corner_release(False, t_re=t_re)
  k0 = int(T_REL / DT)
  assert any(r['early'] for r in on[k0:k0 + int(t_re / DT)])
  for a, b in zip(on, off):
    if strict(a):
      assert a['g'] <= b['g'] + 1e-9
      assert a['g'] * abs(a['tx'] - a['wheel']) <= b['g'] * abs(b['tx'] - b['wheel']) + 1e-6
  k_re = next(i for i, r in enumerate(on) if r['t'] >= T_REL + t_re and strict(r))
  assert not on[k_re]['early'] and on[k_re]['g'] == 0.0 and on[k_re]['latch']


@pytest.mark.usefixtures("before_phase217")   # (Phase 217, later: the press floor held off - the rule this test pins: under a press no more gain, force or bus motion than the build before)
@pytest.mark.usefixtures("before_phase215")   # (Phase 215, later: the raw-torque leg of the strict frame held at 120 Nm, the rule this test pins)
@pytest.mark.usefixtures("before_phase264")   # (Phase 264, later: its lift also acts where this rule is off, with a longer window)
@pytest.mark.parametrize("seed", [2, 3, 13, 21])
def test_strict_frames_open_loop(seed):
  """Open-loop drive (the same inputs on / off): sharp corners held and let go, re-grabs, junction speeds, torque noise.
  In strict frames (EPS flag, driver_pressed, raw |torque| >= FAST_RETURN_NM not falling) the gain and gain x |wire -
  wheel| are never above HEAD; below ANGLE_PASSIVE_EARLY_MIN_KPH the output is HEAD's."""
  def run(on):
    keep = P.ANGLE_PASSIVE_EARLY
    P.ANGLE_PASSIVE_EARLY = on
    try:
      rng = np.random.default_rng(seed)
      s = Sim(); out = []
      v = 40 * KPH; v_to = v; req = 0.0; req_to = 0.0; wheel = 0.0; lvl = 0.0; hold = 0.0
      for k in range(5000):
        if k % 300 == 0:
          v_to = float(rng.uniform(15, 70)) * KPH
          # op's request within ~2.5 m/s^2 at the speed it is drawn for (the vehicle-model limit), the hand up to 1.4x it
          r_max = min(70.0, math.degrees(math.atan(2.5 / max(v_to, 4.0) ** 2 * 3.0)) * 14.0)
          req_to = float(rng.choice([-1, 1])) * float(rng.uniform(0, r_max))
          hold = req_to * float(rng.uniform(0.7, 1.4)) + float(rng.normal(0, 3))
        v += float(np.clip(v_to - v, -2.0 * 0.01, 2.0 * 0.01))   # +-2 m/s^2
        req += float(np.clip(req_to - req, -0.2, 0.2))           # the request moves at <= 20 deg/s
        if k % 100 == 0:
          lvl = float(rng.choice([0.0, 0.0, 80.0, 200.0, 450.0, 450.0, 700.0])) * math.copysign(1.0, hold or 1.0)
        tq = lvl + float(rng.normal(0, 20))
        if abs(lvl) >= 350:
          wheel += 0.1 * (hold - wheel)
        else:
          wheel += -0.015 * wheel + float(rng.normal(0, 0.1))
        s.step(v=v, tq=tq, wheel=wheel, cmd=req)
        m = s.lkas_alt(); act = m['LKAS_ANGLE_ACTIVE'] == 2
        out.append(dict(act=act, tx=m['ADAS_StrAnglReqVal'], g=m['ADAS_ACIAnglTqRedcGainVal'] if act else 0.0, tq=tq,
                        eps=s._press_frames >= 5, drv=bool(s.cc.driver_pressed), falling=bool(s.cc.fr_falling),
                        wheel=wheel, v=v, early=bool(s.cc.ap_early_out)))
      return out
    finally:
      P.ANGLE_PASSIVE_EARLY = keep
  on, off = run(True), run(False)
  assert any(r['early'] for r in on), "the scripted drive must exercise the early end"
  n = 0
  for a, b in zip(on, off):
    if strict(a):
      n += 1
      assert not a['early']
      assert a['g'] <= b['g'] + 1e-9
      assert a['g'] * abs(a['tx'] - a['wheel']) <= b['g'] * abs(b['tx'] - b['wheel']) + 1e-6
    if a['v'] < P.ANGLE_PASSIVE_EARLY_MIN_KPH * KPH:
      assert not a['early']
  assert n > 500


@pytest.mark.usefixtures("before_phase264")   # (Phase 264, later: its lift also acts where this rule is off or not reached)
def test_speed_floor_holds_every_frame():
  # braking through the floor after the early end: passive again below ANGLE_PASSIVE_EARLY_MIN_KPH (HEAD's state there)
  on, off = corner_release(True, v_kph=34.0, v_end=10.0), corner_release(False, v_kph=34.0, v_end=10.0)
  assert any(r['early'] for r in on)
  for a, b in zip(on, off):
    if a['v'] < P.ANGLE_PASSIVE_EARLY_MIN_KPH * KPH:
      assert not a['early']
      if a['latch']:
        assert not a['act'] and a['g'] == 0.0


@pytest.mark.usefixtures("before_phase215")   # (Phase 215, later: the raw-torque leg of the strict frame held at 120 Nm, the rule this test pins)
@pytest.mark.parametrize("t_re", [0.7, 1.2, 2.5])
def test_aftermath_regrab_after_the_latch_ended(t_re):
  # a re-grab after the latch's own 50-frame exit, inside the aftermath window: gain 0 in the hand frames (never above
  # HEAD's, whatever HEAD's state), then back up at the 37a rise cap only
  on, off = corner_release(True, t_re=t_re, n=500), corner_release(False, t_re=t_re, n=500)
  k0 = int(T_REL / DT)
  assert any(r['early'] for r in on)
  k_end = next(i for i in range(k0, len(off)) if not off[i]['latch'])
  k_re = next(i for i, r in enumerate(on) if r['t'] >= T_REL + t_re and strict(r))
  assert k_re > k_end and (k_re - k_end) < P.ANGLE_PASSIVE_EARLY_AFTER_FRAMES
  for a, b in zip(on, off):
    if strict(a):
      assert a['g'] <= b['g'] + 1e-9
      assert a['g'] * abs(a['tx'] - a['wheel']) <= b['g'] * abs(b['tx'] - b['wheel']) + 1e-6
  assert all(r['g'] == 0.0 for r in on[k_re:] if strict(r))
  g = [r['g'] for r in on[k0:]]
  assert max(np.diff(g)) <= max(P.MATCH_HANDOVER_RATE, P.FAST_RETURN_GAIN_RATE, P.ACIGAIN_RATE_UP_CAP_V[0]) + 1e-6


def scenario_trace():
  """Digest of the LKAS_ALT output (active, angle, gain), the steer flags and the latch over the corner releases with the
  switch off. Golden: HEAD 16abd8dfa with this exact function (ANGLE_PASSIVE_EARLY absent: the setattr is a no-op)."""
  h = hashlib.sha256()
  for kw in (dict(), dict(req=55.0, held=45.0), dict(t_re=0.2), dict(t_re=1.2, n=500), dict(v_kph=34.0, v_end=10.0),
             dict(v_kph=20.0), dict(req=0.0, held=45.0), dict(blinker=True)):
    for r in corner_release(False, **kw):
      h.update(b"%d,%.4f,%.4f,%d,%d;" % (r['act'], r['tx'], r['g'], r['sf'], r['latch']))
  return h.hexdigest()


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


@pytest.mark.usefixtures("before_phase264")   # (Phase 264, later: its lift also acts where this rule is off or not reached)
@pytest.mark.usefixtures("before_phase217")   # (Phase 217, later: the press floor held off - a digest / exact compare with an earlier build)
@pytest.mark.usefixtures("_before_phase203")
def test_kill_switch_identical_to_head():
  # the switch off leaves the latch, the wire, the gain and the flags bit for bit
  assert scenario_trace() == HEAD_DIGEST
