"""Phase 111 (report t161): stock-like early yield in the hand band (values.py EARLY_YIELD_*).

On ACC straights at >= 30 km/h without a blinker, the gain on the message is capped at interp(raw |torque|, [80, 400],
[1.0, 0.2]): the cap falls at 0.014 / frame, rises at 0.004 / frame after a 0.2 s hold while the hand stays in the band,
and goes back up at the 37a rise cap once the hand is gone / out of the gate / after a press (the release stays Phase
104 / 108). It is a min on the message gain only: every frame carries at most the gain without it, the wire never
changes, and frames without a hand in the band carry exactly that gain."""
import hashlib

import numpy as np
import pytest

from phase_tests.harness import Sim, make_cp
from opendbc.car.hyundai.values import CarControllerParams as P

KPH = 1 / 3.6

# sha256 of scenario_trace() with EARLY_YIELD = LC_HOLD = False, run on HEAD 5d419f426 (before Phase 111 / 112; the
# switches absent there, the setattr a no-op)
HEAD_DIGEST = "28ace94513ea3674e3edcab4979730c94cfee1adb8e0c46071c0d641c9ccd547"


def drive(ey, lc=False, n=900, v_kph=80.0, tq=None, cmd=0.0, cruise=True, blinker=None, wheel=None, seed=0):
  """Open loop: tq(i) raw column torque, the wheel at `wheel(i)` (default: follows the sent angle loosely)."""
  keep = {k: getattr(P, k, None) for k in ('EARLY_YIELD', 'LC_HOLD')}
  P.EARLY_YIELD, P.LC_HOLD = ey, lc
  try:
    s = Sim(); out = []; w = 0.0; rng = np.random.default_rng(seed)
    for i in range(n):
      t = float(tq(i)) if tq is not None else float(rng.normal(0, 15))
      c = float(cmd(i)) if callable(cmd) else float(cmd)
      if wheel is not None:
        w = float(wheel(i))
      s.step(v=v_kph * KPH, tq=t, wheel=w, cmd=c, cruise_enabled=cruise, lfa_state=0,
             blinker=bool(blinker(i)) if blinker is not None else False)
      m = s.lkas_alt()
      if wheel is None:
        w += 0.2 * (m['ADAS_StrAnglReqVal'] - w)
      out.append(dict(act=m['LKAS_ANGLE_ACTIVE'], tx=m['ADAS_StrAnglReqVal'], g=m['ADAS_ACIAnglTqRedcGainVal'], tq=t,
                      pressed=s._press_frames >= 5 or bool(s.cc.driver_pressed), ey=getattr(s.cc, 'ey_cap', 1.0),
                      eym=getattr(s.cc, 'eym', (1.0,))[0]))   # Phase 129: the MADS-only machine's cap
    return out
  finally:
    for k, v in keep.items():
      if v is not None:
        setattr(P, k, v)


def ramp(a, b, t0, t1):
  return lambda i: a + (b - a) * min(max((i - t0) / max(t1 - t0, 1), 0.0), 1.0)


def scenario_trace():
  h = hashlib.sha256()
  rng = np.random.default_rng(11)
  for kw in (dict(tq=ramp(0, 300, 300, 600)), dict(tq=ramp(0, 450, 300, 400)), dict(tq=lambda i: 150 + 40 * np.sin(i / 7)),
             dict(tq=ramp(0, 200, 300, 400), cruise=False), dict(tq=ramp(0, 200, 300, 400), v_kph=40.0, cmd=8.0),
             dict(tq=ramp(0, 400, 300, 350), blinker=lambda i: 320 < i < 600)):
    for r in drive(False, False, **kw):
      h.update(b"%d,%.4f,%.4f;" % (r['act'], r['tx'], r['g']))
  lv = [float(x) for x in rng.choice([0, 0, 100, 160, 250, 420], 40) * rng.choice([-1, 1], 40)]
  for r in drive(False, False, n=6000, tq=lambda i: lv[i // 150] + 20 * np.sin(i / 3), v_kph=70.0):
    h.update(b"%d,%.4f,%.4f;" % (r['act'], r['tx'], r['g']))
  return h.hexdigest()


def test_shipped_values():
  assert P.EARLY_YIELD is True                                      # owner instruction: ship ON if it passes (t161)
  assert P.EARLY_YIELD_NM == [80.0, 400.0] and P.EARLY_YIELD_GAIN == [1.0, 0.2]
  assert P.EARLY_YIELD_RATE_DN == 0.014 and P.EARLY_YIELD_RATE_UP == 0.004 and P.EARLY_YIELD_RATE_FAST == 0.04
  assert P.EARLY_YIELD_HOLD_FRAMES == 70 and P.EARLY_YIELD_QUIET_FRAMES == 20
  assert P.EARLY_YIELD_MIN_KPH == 30.0 and P.EARLY_YIELD_STRAIGHT_K == 0.8e-3
  # the press thresholds are not touched
  assert P(make_cp()).STEER_THRESHOLD == 350 and P.ACIGAIN_PRESS_RAW_NM == 350.0 and P.FAST_RETURN_TOP_NM == 280.0


@pytest.mark.usefixtures("before_phase325")   # (Phase 325, later: digests of an earlier build over drives with let-gos)
@pytest.mark.usefixtures("before_phase217")   # (Phase 217, later: the press floor held off - a digest / exact compare with an earlier build)
def test_kill_switch_identical_to_head(monkeypatch):
  monkeypatch.setattr(P, "LC_HOLD", False)
  monkeypatch.setattr(P, "EARLY_YIELD", False)
  assert scenario_trace() == HEAD_DIGEST


def _never_more(on, off):
  assert [r['tx'] for r in on] == [r['tx'] for r in off]            # the wire never changes
  assert all(a['g'] <= b['g'] + 1e-9 for a, b in zip(on, off))     # never more gain than without it


@pytest.mark.parametrize("v_kph,nm", [(50.0, 220.0), (80.0, 220.0), (110.0, 160.0), (110.0, 200.0)])
def test_push_on_a_straight_yields_early(v_kph, nm):
  tq = lambda i: nm if 300 <= i < 600 else 0.0                       # a push under the EPS flag
  on, off = drive(True, v_kph=v_kph, tq=tq), drive(False, v_kph=v_kph, tq=tq)
  _never_more(on, off)
  g_on, g_off = np.array([r['g'] for r in on]), np.array([r['g'] for r in off])
  assert (g_off[300:360] - g_on[300:360]).max() >= 0.05              # it yields sooner than the normal ramp
  assert np.diff(g_on[300:360]).min() >= -max(P.EARLY_YIELD_RATE_DN + 0.004, -np.diff(g_off[300:360]).max()) - 1e-9
  assert np.array_equal(g_on[:300], g_off[:300])                    # hands off before the push: identical


def test_hands_off_identical():
  on, off = drive(True, n=2000), drive(False, n=2000)               # |tq| ~ N(0, 15)
  assert [(r['tx'], r['g']) for r in on] == [(r['tx'], r['g']) for r in off]


@pytest.mark.parametrize("kw", [dict(cruise=False), dict(v_kph=25.0), dict(cmd=6.0), dict(blinker=lambda i: True)])
def test_outside_the_gate_identical(kw, monkeypatch):
  monkeypatch.setattr(P, "EARLY_YIELD_MADS", False)   # Phase 129 (later) opens the gate in MADS-only (cruise off)
  tq = ramp(0, 300, 300, 600)
  on, off = drive(True, tq=tq, **kw), drive(False, tq=tq, **kw)
  assert [(r['tx'], r['g']) for r in on] == [(r['tx'], r['g']) for r in off]


def test_release_after_a_press_is_head():
  # press to 450 Nm (EPS flag), then let go: from 0.25 s after the let-go the gain is the normal one again
  tq = lambda i: 0.0 if i < 300 else (450.0 if i < 450 else max(0.0, 450.0 - (i - 450) * 30.0))
  on, off = drive(True, tq=tq, n=900), drive(False, tq=tq, n=900)
  _never_more(on, off)
  assert [r['g'] for r in on[490:]] == [r['g'] for r in off[490:]]


def test_resting_hand_no_pumping():
  # a resting hand 150 Nm with 2-3 Hz road torque: the cap sits on its low envelope (peak hold), it does not saw
  tq = lambda i: 150.0 + 50.0 * np.sin(2 * np.pi * 2.5 * i / 100) if i >= 300 else 0.0
  on, off = drive(True, tq=tq, n=1500), drive(False, tq=tq, n=1500)
  _never_more(on, off)
  ey = np.array([r['ey'] for r in on[600:]])
  assert ey.max() - ey.min() <= 0.04
  g = np.array([r['g'] for r in on[600:]]); d = np.sign(np.diff(g)); d = d[d != 0]
  g0 = np.array([r['g'] for r in off[600:]]); d0 = np.sign(np.diff(g0)); d0 = d0[d0 != 0]
  assert int((np.diff(d) != 0).sum()) <= int((np.diff(d0) != 0).sum()) + 2


def test_cap_returns_after_the_hand_leaves():
  tq = lambda i: 220.0 if 300 <= i < 600 else 0.0
  on, off = drive(True, tq=tq, n=1200), drive(False, tq=tq, n=1200)
  _never_more(on, off)
  assert (np.array([r['g'] for r in off[300:400]]) - np.array([r['g'] for r in on[300:400]])).max() >= 0.1
  assert [r['g'] for r in on[700:]] == [r['g'] for r in off[700:]]
