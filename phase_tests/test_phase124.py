"""Phase 124 (report t172; c5 21:18:15-35): the low-speed grip latch no longer releases under a resting / holding hand
(values.py LOW_SPEED_GRIP_HOLD / LOW_SPEED_GRIP_REGRAB_* / LOW_SPEED_GRIP_AFTER_FRAMES).

The 13a latch (PR_LOWSPEED_GRIP) released after 0.5 s below 260 Nm, so a hand holding 120-260 Nm steady released it and
op took the wheel back against the hand (gain 0.15-0.45, |wire - wheel| 12-16 deg) until the next 350 Nm press re-entered
it, about once a second. Now (a) a release frame must also be a Phase 104 let-go frame (raw |torque| < FAST_RETURN_NM
or falling); (b) for LOW_SPEED_GRIP_REGRAB_FRAMES after a let-go release, raw |torque| >= 260 not falling for
LOW_SPEED_GRIP_REGRAB_ON_FRAMES re-enters it; (c) once the latch differs from HEAD's, hand frames carry gain 0 until
LOW_SPEED_GRIP_AFTER_FRAMES after the latch ends. A clean let-go (torque to ~0) releases on the same frame as HEAD."""
import hashlib

import numpy as np
import pytest

from phase_tests.harness import Sim
from opendbc.car.hyundai.values import CarControllerParams as P

KPH = 1 / 3.6
DT = 0.01
KEYS = ('LOW_SPEED_GRIP_HOLD', 'LOW_SPEED_GRIP_REGRAB_FRAMES')


def drive(hold, regrab, prof, v_kph=10.0, req=0.0, n=None, seed=0, v_fn=None):
  """Low-speed queue crawl (lead 6 m: the scenario gate is open). `prof(t)` -> (driver torque Nm, hand on). Hand on:
  the wheel is held where the driver puts it (+8 deg, 1 deg / frame); hand off: it follows the received angle with the
  received gain (30 ms delay)."""
  keep = {k: getattr(P, k, None) for k in KEYS}
  P.LOW_SPEED_GRIP_HOLD = hold
  P.LOW_SPEED_GRIP_REGRAB_FRAMES = 200 if regrab else 0
  try:
    rng = np.random.default_rng(seed)
    s = Sim(); wheel = req; buf = [(req, 0.0)] * 3
    rows = []
    for k in range(n):
      t = k * DT
      tq, hand = prof(t)
      tq += rng.normal(0.0, 5.0)
      wd, gd = buf[0]
      if hand:
        wheel += float(np.clip(8.0 - wheel, -1.0, 1.0))
      else:
        wheel += gd * (wd - wheel) / 0.06 * DT
      v = (v_fn(t) if v_fn is not None else v_kph) * KPH
      s.step(v=v, tq=tq, wheel=wheel, cmd=req, lead_dist=6.0)
      m = s.lkas_alt(); act = m['LKAS_ANGLE_ACTIVE'] == 2
      tx = m['ADAS_StrAnglReqVal'] if act else wheel
      g = m['ADAS_ACIAnglTqRedcGainVal'] if act else 0.0
      buf = buf[1:] + [(tx, g)]
      rows.append(dict(t=t, tq=tq, wheel=wheel, tx=tx, g=g, act=act, latch=bool(s.cc.low_speed_cam_latched),
                       eps=s._press_frames >= 5, drv=bool(s.cc.driver_pressed), falling=bool(s.cc.fr_falling),
                       sf=int(s.cc.steer_debug_flags), pr=int(s.cc.lat_passive_reason)))
    return rows
  finally:
    for k, v in keep.items():
      if v is None:
        delattr(P, k)
      else:
        setattr(P, k, v)


def strict(r):
  return r['eps'] or r['drv'] or (abs(r['tq']) >= P.FAST_RETURN_NM and not r['falling'])


def never_more(on, off):
  for a, b in zip(on, off):
    if strict(a) or strict(b):
      assert a['g'] <= b['g'] + 1e-9, a
      assert a['g'] * abs(a['tx'] - a['wheel']) <= b['g'] * abs(b['tx'] - b['wheel']) + 1e-6, a


def same(a, b):
  return [(r['tx'], r['g'], r['act'], r['sf'], r['pr']) for r in a] == [(r['tx'], r['g'], r['act'], r['sf'], r['pr'])
                                                                         for r in b]


def press_then(level, t_hold, t_end=6.0):
  """1 s hands off, a 420 Nm press for 0.4 s (latch), then the hand rests at `level` for `t_hold` s, then lets go
  (to 20 Nm in 0.1 s)."""
  def prof(t):
    if t < 1.0:
      return 20.0, False
    if t < 1.4:
      return 420.0, True
    if t < 1.4 + t_hold:
      return level, True
    if t < 1.5 + t_hold:
      return level + (20.0 - level) * (t - 1.4 - t_hold) / 0.1, False
    return 20.0, False
  return prof, int(t_end / DT)


def first(rows, f, k0=0):
  return next((i for i in range(k0, len(rows)) if f(rows[i])), None)


def test_shipped_values():
  assert P.LOW_SPEED_GRIP_HOLD is True
  assert P.LOW_SPEED_GRIP_REGRAB_FRAMES == 200 and P.LOW_SPEED_GRIP_REGRAB_ON_FRAMES == 10
  assert P.LOW_SPEED_GRIP_AFTER_FRAMES == 300
  # the latch thresholds and the press thresholds are not touched
  assert P.LOW_SPEED_GRIP_RELEASE_NM == 260.0 and P.LOW_SPEED_GRIP_RELEASE_FRAMES == 50
  assert P.FAST_RETURN_NM == 120.0 and P.FAST_RETURN_TOP_NM == 280.0


@pytest.mark.usefixtures("before_phase350")   # (Phase 350, later: reads the message gain as the chain's last gain)
@pytest.mark.parametrize("level", [140.0, 170.0, 195.0])
def test_resting_hand_keeps_the_latch(level):
  prof, n = press_then(level, 3.0)
  on, off = drive(True, True, prof, n=n), drive(False, False, prof, n=n)
  k_rest = int(1.4 / DT) + 5
  # HEAD: released 0.5 s into the rest and op steered against the hand
  k_off = first(off, lambda r: not r['latch'], k_rest)
  assert k_off is not None and (k_off - k_rest) * DT < 0.6
  assert max(r['g'] for r in off[k_off:int(4.3 / DT)]) > 0.1
  # Phase 124: passive (PR_LOWSPEED_GRIP) for the whole rest
  assert all(r['latch'] and r['g'] == 0.0 and r['pr'] == 6 for r in on[k_rest:int(4.4 / DT)])
  never_more(on, off)
  # the let-go still releases 0.5 s after the torque is gone
  k_lg = int(4.4 / DT)
  k_on = first(on, lambda r: not r['latch'], k_lg)
  assert k_on is not None and (k_on - k_lg) * DT <= 0.6


@pytest.mark.parametrize("level", [0.0, 60.0, 100.0])
def test_light_or_no_hand_bit_identical(level):
  # below FAST_RETURN_NM every release frame is a let-go frame: HEAD's release, frame for frame, nothing armed
  prof, n = press_then(level, 2.0)
  on, off = drive(True, True, prof, n=n), drive(False, False, prof, n=n)
  assert same(on, off)


def test_clean_letgo_same_frame():
  # press, then straight off the wheel: released on HEAD's frame
  prof, n = press_then(20.0, 0.0)
  on, off = drive(True, True, prof, n=n), drive(False, False, prof, n=n)
  assert same(on, off)
  k = first(on, lambda r: r['latch'])
  assert k is not None and first(on, lambda r: not r['latch'], k) == first(off, lambda r: not r['latch'], k)


def test_falling_torque_counts_as_letgo():
  # a slow let-go 250 -> 20 Nm over 0.6 s: falling frames count, so the release is no later than 0.5 s after < 120
  def prof(t):
    if t < 1.0:
      return 20.0, False
    if t < 1.4:
      return 420.0, True
    if t < 1.5:
      return 250.0, True
    if t < 2.1:
      return 250.0 - 230.0 * (t - 1.5) / 0.6, False
    return 20.0, False
  n = 400
  on, off = drive(True, True, prof, n=n), drive(False, False, prof, n=n)
  k120 = next(i for i, r in enumerate(on) if r['t'] >= 1.5 and r['tq'] < P.FAST_RETURN_NM)
  k_on = first(on, lambda r: not r['latch'], int(1.5 / DT))
  assert k_on is not None and (k_on - k120) * DT <= 0.5
  never_more(on, off)


def test_regrab_reenters():
  # a clean let-go releases (as HEAD), then the hand pushes back at 300 Nm (below the 350 flag) 0.8 s later
  def prof(t):
    if t < 1.0:
      return 20.0, False
    if t < 1.4:
      return 420.0, True
    if t < 2.6:
      return 20.0, False
    if t < 4.0:
      return 300.0, True
    return 20.0, False
  n = 600
  on, off = drive(True, True, prof, n=n), drive(False, False, prof, n=n)
  k_rel = first(off, lambda r: not r['latch'], int(1.5 / DT))
  assert k_rel is not None and k_rel < int(2.6 / DT)
  assert [r['latch'] for r in on[:k_rel + 1]] == [r['latch'] for r in off[:k_rel + 1]]
  # HEAD: no re-entry below the flag, op keeps gain against the hand
  assert not any(r['latch'] for r in off[int(2.6 / DT):int(4.0 / DT)])
  assert max(r['g'] for r in off[int(2.8 / DT):int(4.0 / DT)]) > 0.1
  # Phase 124: re-entered within ~0.15 s of the push, gain 0 for the rest of it
  k_re = first(on, lambda r: r['latch'], int(2.6 / DT))
  assert k_re is not None and (k_re - int(2.6 / DT)) * DT <= 0.15
  assert all(r['g'] == 0.0 for r in on[k_re:int(4.0 / DT)])
  never_more(on, off)
  # the re-grab alone (no hold) does it too; the kill switch does not
  assert any(r['latch'] for r in drive(False, True, prof, n=n)[int(2.6 / DT):int(4.0 / DT)])


def test_regrab_window_expires():
  # 3 s after the release (past LOW_SPEED_GRIP_REGRAB_FRAMES) a 300 Nm push is HEAD's again (no re-entry)
  def prof(t):
    if t < 1.0:
      return 20.0, False
    if t < 1.4:
      return 420.0, True
    if t < 5.0:
      return 20.0, False
    if t < 6.0:
      return 300.0, True
    return 20.0, False
  n = 650
  on = drive(True, True, prof, n=n)
  assert not any(r['latch'] for r in on[int(5.0 / DT):int(6.0 / DT)])


def test_above_the_latch_speed_unchanged():
  # the latch only exists below 20 km/h: at 35 km/h the same hand profile is HEAD's, frame for frame
  prof, n = press_then(200.0, 2.0)
  on, off = drive(True, True, prof, v_kph=35.0, n=n), drive(False, False, prof, v_kph=35.0, n=n)
  assert same(on, off)


def test_speed_exit_still_releases():
  # held hand, the car speeds up past the 25 km/h exit: released there as HEAD
  prof, n = press_then(200.0, 5.0)
  vf = lambda t: 10.0 if t < 2.5 else min(30.0, 10.0 + (t - 2.5) * 10.0)
  on = drive(True, True, prof, n=n, v_fn=vf)
  k = first(on, lambda r: not r['latch'], int(2.5 / DT))
  assert k is not None and k * DT < 4.3


@pytest.mark.parametrize("seed", [1, 4, 9, 17])
def test_strict_frames_open_loop(seed):
  """Open loop (the same inputs on / off): random presses, rests at 0-330 Nm, let-goes and pushes at 5-19 km/h. In
  strict frames (EPS flag, driver_pressed, raw |torque| >= FAST_RETURN_NM not falling) the gain and gain x |wire -
  wheel| are never above HEAD's."""
  rng = np.random.default_rng(seed)
  n = 3000
  segs = []
  t = 0.5
  while t < n * DT:
    d = float(rng.uniform(0.3, 2.5))
    segs.append((t, t + d, float(rng.choice([0.0, 60.0, 140.0, 200.0, 250.0, 300.0, 330.0, 420.0])) *
                 float(rng.choice([-1.0, 1.0]))))
    t += d
  wheel = rng.normal(0.0, 6.0, n).cumsum() * 0.02
  vk = 5.0 + 14.0 * (0.5 + 0.5 * np.sin(np.arange(n) * DT / 3.0))

  def run(on):
    keep = {k: getattr(P, k, None) for k in KEYS}
    P.LOW_SPEED_GRIP_HOLD = on
    P.LOW_SPEED_GRIP_REGRAB_FRAMES = 200 if on else 0
    try:
      s = Sim(); rows = []
      for k in range(n):
        tt = k * DT
        tq = next((lv for a, b, lv in segs if a <= tt < b), 0.0) + float(np.sin(k * 0.37) * 6.0)
        s.step(v=vk[k] * KPH, tq=tq, wheel=float(wheel[k]), cmd=float(np.sin(k * DT) * 5.0), lead_dist=6.0)
        m = s.lkas_alt(); act = m['LKAS_ANGLE_ACTIVE'] == 2
        rows.append(dict(tq=tq, wheel=float(wheel[k]), tx=m['ADAS_StrAnglReqVal'] if act else float(wheel[k]),
                         g=m['ADAS_ACIAnglTqRedcGainVal'] if act else 0.0, eps=s._press_frames >= 5,
                         drv=bool(s.cc.driver_pressed), falling=bool(s.cc.fr_falling), latch=bool(s.cc.low_speed_cam_latched)))
      return rows
    finally:
      for k, v in keep.items():
        setattr(P, k, v)
  on, off = run(True), run(False)
  never_more(on, off)
  assert sum(r['latch'] for r in on) >= sum(r['latch'] for r in off)


def scenario_trace():
  out = []
  for lv in (140.0, 250.0):
    prof, n = press_then(lv, 2.0)
    for r in drive(False, False, prof, n=n):
      out.append((round(r['tx'], 3), round(r['g'], 4), r['act'], r['sf'], r['pr']))
  return out


# sha256 of scenario_trace() with the kill switches on HEAD b16fb6305 (Phase 120 - 122, before Phase 124)
HEAD_DIGEST = "aa1660bc99d71c5561f41886b1037df598f2bd09844f72c5a3b3ab201420f51b"


def test_kill_switch_is_head():
  if HEAD_DIGEST is None:
    pytest.skip("digest not recorded")
  assert hashlib.sha256(repr(scenario_trace()).encode()).hexdigest() == HEAD_DIGEST
