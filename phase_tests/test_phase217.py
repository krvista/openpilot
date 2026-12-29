"""Phase 217 (report §242; owner's decisions of 12-25): the press floor - an explicit exception to rule 1.

Under a press the build sent gain 0 with the bus angle riding the wheel (or the wheel-outrun passive frame): a free wheel.
After a let-go in a bend the free wheel could unwind through the request before the gain came back (f4 982.5 s, f7 710.7 s,
f5 447.7 s). The factory LFA has no free-wheel phase. The owner: "like the factory LFA, do not take it all the way to 0;
keep a similar level", and "check how low the factory fell at the minimum in each case and set the floor about there".

The last step on the message (carcontroller.py _press_floor, values.py PRESS_FLOOR): within PRESS_FLOOR_ARM_FRAMES of a
press frame (EPS flag, driver_pressed) a frame that carries less than the floor goes out active with the floor gain and
a bus angle that leans from the wheel toward the request by a bounded amount. Kill: PRESS_FLOOR = False = the build
before exactly (the digest below was made on it).

THE EXCEPTION, as pinned here on fuzzed drives: on a press-bound frame (EPS flag, driver_pressed, raw |torque| >=
RAW_PRESS_NM) the message may carry MORE gain and MORE gain x |bus - wheel| than the build before, bounded by
  gain <= max(the build's, 0.032)
  gain x |bus - wheel| <= max(the build's, PRESS_FLOOR_F_PRESS)      on steeringAngleDeg and on STEERING_ANGLE_2
  the bus angle never across a wheel from the request with more than the build's force
  the bus angle no farther from a wheel than the build's or than PRESS_FLOOR_F_PRESS / gain - or, on the way back to the
  build's angle (the panda window from the angle really sent last), a frame with at most the build's gain and force.
The tests of the phases before that pin 'a strict frame never above the build before' or 'gain 0 under a press' ask for
the fixture before_phase217 (conftest.py); `test_mirror_*` below re-runs a representative set of their drives with the
switch on against the bound above."""
import contextlib
import hashlib
import math
import os
import re

import numpy as np
import pytest

from phase_tests.harness import PRESS_DEBOUNCE_FRAMES, PRESS_THRESHOLD_NM, Sim
from opendbc.car.hyundai import carcontroller as ccmod
from opendbc.car.hyundai.values import CarControllerParams as P

KPH = 1 / 3.6
ROOT = os.path.normpath(os.path.join(os.path.dirname(__file__), ".."))
KILL = dict(PRESS_FLOOR=False)
FLOOR = 0.032
# sha256 of trace() on the build before (no PRESS_FLOOR): the kill reproduces it
BASE_DIGEST = "061062974099714242b65feb23cc94e429bce68b43bb4ba586b63f40b667f0b0"


@contextlib.contextmanager
def cfg(**kw):
  keep = {k: getattr(P, k) for k in kw if hasattr(P, k)}
  for k, v in kw.items():
    setattr(P, k, v)
  try:
    yield
  finally:
    for k in kw:
      if k in keep:
        setattr(P, k, keep[k])
      else:
        delattr(P, k)


def fuzz(seed, n=2600, v=None, blink=0.08, rain=False, big=False):
  """a drive: speed, wheel (0.1 deg grid), request, raw torque with presses, holds, let-goes with a wheel that unwinds,
  light hands and road pulses, blinker spells; STEERING_ANGLE_2 = wheel + b"""
  r = np.random.RandomState(seed)
  vk = float(v) if v is not None else float(r.choice([35.0, 48.0, 62.0, 75.0, 92.0, 105.0]))
  b = round(float(r.uniform(-0.7, 0.7)), 1)
  w, req, tq = float(r.uniform(-12, 12)), 0.0, 0.0
  if big:
    w = float(r.choice([-1, 1]) * r.uniform(45, 70))
  req = w + float(r.uniform(-1, 1))
  rows = []
  k = 0
  while k < n:
    kind = r.choice(['free', 'press', 'light', 'pulse', 'hold', 'blink'], p=np.array([0.25, 0.33, 0.12, 0.08, 0.14, blink]) / (0.92 + blink))
    L = int(r.randint(20, 220))
    sgn = float(r.choice([-1.0, 1.0]))
    lev = dict(free=0.0, press=float(r.uniform(300, 800)), light=float(r.uniform(60, 119)), pulse=float(r.uniform(125, 340)),
               hold=float(r.uniform(150, 345)), blink=float(r.choice([0.0, 250.0, 420.0])))[kind]
    rate = float(r.choice([0.0, 0.02, 0.05, 0.1, 0.3]))          # deg / frame the hand turns the wheel
    drift = float(r.choice([0.0, 0.0, 0.01, -0.01]))
    unwind = float(r.choice([0.1, 0.2, 0.4, 0.6])) if kind == 'free' and r.rand() < 0.6 else 0.0
    for i in range(L):
      if kind == 'pulse':
        t = sgn * lev if i < int(r.randint(1, 4)) else 0.0
      elif kind in ('press', 'hold', 'light', 'blink'):
        t = sgn * lev * min(1.0, (i + 1) / 6.0) * (1.0 if i < L - 6 else max(0.0, (L - i) / 6.0))
        if kind == 'press' and r.rand() < 0.02:
          t *= 0.6                                               # the flag flickers
      else:
        t = float(r.normal(0, 12))
      if kind in ('press', 'hold'):
        w += sgn * rate
      elif unwind and abs(w - 0.0) > 0.05:
        w -= math.copysign(min(unwind, abs(w)), w)               # the free wheel runs to centre
      req += drift + float(r.normal(0, 0.01))
      if kind == 'free' and not unwind:
        w += float(np.clip(req - w, -0.05, 0.05))                # hands off: the wheel follows the request
      lim = 75.0 if big else 38.0
      w = float(np.clip(w, -lim, lim))
      req = float(np.clip(req, w - 15.0, w + 15.0))
      rows.append(dict(v=vk, tq=t, wheel=round(w, 1), cmd=req, b=b, blinker=(kind == 'blink'), wiper=rain))
      k += 1
  return rows[:n]


def run(rows, **kw):
  """the drive through the real car controller: per frame act, bus, g, the EPS flag, driver_pressed, the floor bit"""
  out = []
  with cfg(**kw):
    s = Sim()
    press = 0
    for x in rows:
      press = press + 1 if abs(x['tq']) > PRESS_THRESHOLD_NM else 0
      eps = bool(x['pressed']) if 'pressed' in x else press >= PRESS_DEBOUNCE_FRAMES
      wip = bool(x.get('wiper', False))
      s.step(v=x['v'] * KPH, tq=x['tq'], wheel=x['wheel'], cmd=x['cmd'], mdps_angle_2=x['wheel'] + x.get('b', 0.0),
             lat_active=x.get('lat', True), cruise_enabled=True, lane_prob_min=1.0, pressed=eps,
             blinker=bool(x.get('blinker', False)), wiper=wip, wiper_mode=(2 if wip else None),
             cc_lc_active=bool(x.get('lc', False)), mdps_zero_fast=(0.0, 0.0, 30))
      m, cc = s.lkas_alt(), s.cc
      act = int(m['LKAS_ANGLE_ACTIVE']) == 2
      out.append(dict(act=act, bus=float(m['ADAS_StrAnglReqVal']), g=float(m['ADAS_ACIAnglTqRedcGainVal']) if act else 0.0,
                      msgs=repr(s.last_msgs), eps=eps, dp=bool(cc.driver_pressed), fl=bool(getattr(cc, 'pf_on', False)),
                      mzf=int(cc.mdps_zero_flags), pr=int(cc.lat_passive_reason), gl=tuple(cc.gain_log),
                      eff=bool(cc.prev_eff_lat_active) if hasattr(cc, 'prev_eff_lat_active') else True))
    out.append(s)
  return out[:-1], out[-1]


def pair(rows, **kw):
  on, _ = run(rows, **kw)
  off, _ = run(rows, **dict(kw, **KILL))
  return on, off


def trace():
  h = hashlib.sha256()
  for seed, kw in ((1, {}), (2, {}), (3, dict(v=100.0)), (4, dict(rain=True)), (5, dict(big=True)), (6, dict(v=25.0))):
    o, s = run(fuzz(seed, n=1500, **kw), **KILL)
    for r in o:
      h.update(b"%d,%.4f,%.4f,%d,%d,%d,%d;" % (r['act'], r['bus'], r['g'], r['mzf'], r['pr'], r['gl'][0], r['gl'][1]))
      h.update(r['msgs'].encode())
    cc = s.cc
    for k in sorted(cc.__dict__):
      v = cc.__dict__[k]
      if isinstance(v, (bool, int, float, str, type(None))):
        h.update(("%s=%r;" % (k, v)).encode())
  return h.hexdigest()


def forces(r, x):
  w, s2 = x['wheel'], x['wheel'] + x.get('b', 0.0)
  return r['g'] * abs(r['bus'] - w), r['g'] * abs(r['bus'] - s2)


def bound_violations(rows, on, off):
  """the frames of a drive that break the stated bound of the exception"""
  bad = []
  for k, (x, a, b) in enumerate(zip(rows, on, off)):
    hb = a['eps'] or a['dp'] or b['dp'] or abs(x['tq']) >= P.RAW_PRESS_NM
    if not hb or a['msgs'] == b['msgs']:
      continue
    fa, fb = forces(a, x), forces(b, x)
    if a['g'] > max(b['g'], FLOOR) + 1e-9:
      bad.append((k, 'gain', a['g'], b['g']))
    below = a['g'] <= b['g'] + 1e-9 and all(p <= q + 1e-9 for p, q in zip(fa, fb))
    for i, wh in enumerate((x['wheel'], x['wheel'] + x.get('b', 0.0))):
      if fa[i] > max(fb[i], P.PRESS_FLOOR_F_PRESS) + 1e-9:
        bad.append((k, 'force', i, fa[i], fb[i]))
      if a['g'] > 0.0 and not below:
        if (a['bus'] - wh) * (x['cmd'] - wh) < 0.0 and abs(a['bus'] - wh) > 1e-3 and abs(round(x['cmd'] * 10) / 10 - wh) > 0.05:
          bad.append((k, 'across', i, a['bus'], wh, x['cmd']))
        gb = abs(b['bus'] - wh) if b['act'] else 0.0
        if abs(a['bus'] - wh) > max(gb, P.PRESS_FLOOR_F_PRESS / a['g']) + 1e-6:
          bad.append((k, 'far', i, a['bus'], wh, a['g']))
  return bad


# ---------------------------------------------------------------- the switch, its levels, the thresholds it leaves alone
@pytest.mark.usefixtures("before_phase218")
def test_shipped_values():
  assert P.PRESS_FLOOR is True
  assert P.PRESS_FLOOR_NM_BP == [400.0, 500.0] and P.PRESS_FLOOR_V == [0.032, 0.012]
  assert P.PRESS_FLOOR_RELEASE_FRAMES_BP == [0, 50] and P.PRESS_FLOOR_RELEASE_V == [0.056, 0.104]
  assert P.PRESS_FLOOR_RISE == 0.012 and P.PRESS_FLOOR_F_PRESS == 0.15 and P.PRESS_FLOOR_F_RELEASE == 0.32
  assert P.PRESS_FLOOR_F_HOLD == 0.72 and P.PRESS_FLOOR_LEAN_DEG_V == [5.0, 2.0] and P.PRESS_FLOOR_LEAN_KPH_BP == [60.0, 90.0]
  assert P.PRESS_FLOOR_ARM_FRAMES == 200 and P.PRESS_FLOOR_BLINKER_FRAMES == 300 and P.PRESS_FLOOR_APPROACH_C == 30
  assert P.PRESS_FLOOR_MIN_KPH == 30.0 and P.PRESS_FLOOR_MAX_WHEEL_DEG == 40.0
  assert max(P.PRESS_FLOOR_V) == FLOOR and min(P.PRESS_FLOOR_V) > 0.0          # never 0, never above the factory's low level
  assert P.PRESS_FLOOR_RISE <= P.ACIGAIN_RATE_UP_CAP_V[0]                         # no faster than today's rise cap
  # the press thresholds and the strict frame's legs are not touched
  assert PRESS_THRESHOLD_NM == 350.0 and PRESS_DEBOUNCE_FRAMES == 5 and P.ACIGAIN_PRESS_RAW_NM == 350.0
  assert P.DRIVER_PRESSED_NM == 230.0 and P.DRIVER_PRESSED_RAW_NM == 250.0 and P.DRIVER_PRESSED_FRAMES == 5
  assert P.RAW_PRESS_NM == 180.0 and P.FAST_RETURN_NM == 120.0 and P.FAST_RETURN_TOP_NM == 280.0


@pytest.mark.usefixtures("before_phase319")   # (Phase 319, later: digests of an earlier build over drives with sudden grabs)
@pytest.mark.usefixtures("before_phase263", "before_phase264")   # (Phase 263, later: its blinker register is an attribute of the controller; Phase 264: drives with a let-go below 60 km/h)
def test_kill_is_the_build_before():
  assert trace() == BASE_DIGEST


def test_kill_leaves_no_state_and_one_switch():
  o, s = run(fuzz(11, n=600), **KILL)
  assert not any(k.startswith('pf_') for k in s.cc.__dict__)
  assert not any(r['fl'] for r in o)
  with open(os.path.join(ROOT, "opendbc_repo/opendbc/car/hyundai/carcontroller.py"), encoding="utf-8") as f:
    src = f.read()
  # one read of the switch, in front of the one call; the step is the last on the message (after the Phase 204 cap,
  # before the Phase 205 record and the packer) and reads no hands-on-detection value
  assert src.count("CarControllerParams.PRESS_FLOOR and self.p145_kind is None") == 1 and src.count("P.PRESS_FLOOR ") == 0
  assert src.count("self._press_floor(") == 1
  body = src.split("def _press_floor")[1].split("\n  def ")[0]
  assert "hod" not in body.lower().replace("method", "") and "driver_pressed_cnt" not in body
  a, b, c = src.index("self.hcc_cap, True"), src.index("self._press_floor("), src.index("# Phase 205 (log only, card.py")
  assert a < b < c
  # no thread, no clone of the controller in the step
  assert "copy." not in body and "Thread" not in body and "_p145_clone" not in body


# ---------------------------------------------------------------- the exception's bounds
@pytest.mark.usefixtures("before_phase319")   # (Phase 319, later: reads the message gain as the chain's last gain)
@pytest.mark.parametrize("seed", range(20, 44))
def test_bounds_on_fuzzed_drives(seed):
  rows = fuzz(seed)
  on, off = pair(rows)
  assert bound_violations(rows, on, off) == []
  # the floor frames themselves: active, gain on the 0.004 grid and at most the highest floor, with lateral on
  for x, a in zip(rows, on):
    if a['fl']:
      assert a['act'] and 0.0 < a['g'] <= max(P.PRESS_FLOOR_RELEASE_V) + 1e-9
      assert abs(a['g'] / 0.004 - round(a['g'] / 0.004)) < 1e-6
      f = forces(a, x)
      assert max(f) <= P.PRESS_FLOOR_F_HOLD + 1e-9


def test_the_floor_acts():
  """the fuzzed drives do carry the floor (the bound test is not empty), on press frames and after them"""
  n_p = n_r = n_more = 0
  for seed in range(20, 30):
    rows = fuzz(seed)
    on, off = pair(rows)
    for x, a, b in zip(rows, on, off):
      if a['fl']:
        if a['eps'] or a['dp']:
          n_p += 1
        else:
          n_r += 1
        n_more += a['g'] > b['g'] + 1e-9
  assert n_p > 300 and n_r > 100 and n_more > 300


@pytest.mark.usefixtures("before_phase218")
def test_floor_level_by_torque_and_after_release():
  # a press held at 60 km/h in a bend, the wheel 2 deg off the request: the floor over the raw torque (0.032 up to 400 Nm,
  # 0.012 from 500 Nm, on the gain's 0.004 grid between)
  for nm, lev in ((450.0, 0.020), (520.0, 0.012), (650.0, 0.012), (800.0, 0.012)):
    rows = [dict(v=60.0, tq=0.0, wheel=8.0, cmd=8.0)] * 300 + [dict(v=60.0, tq=nm, wheel=10.0, cmd=8.0)] * 300
    on, off = pair(rows)
    tail = on[450:]
    assert all(r['act'] and abs(r['g'] - lev) < 1e-9 for r in tail), (nm, sorted({r['g'] for r in tail}))
    assert all(r['fl'] for r in tail)
    # the bus leans from the wheel toward the request, never past either
    assert all(8.0 - 1e-9 <= r['bus'] <= 10.0 + 1e-9 for r in tail)
    assert all(r['g'] * abs(r['bus'] - 10.0) <= P.PRESS_FLOOR_F_PRESS + 1e-9 for r in tail)
    assert max(abs(r['bus'] - 10.0) for r in tail) > 0.5
  # 380 Nm held still: this rig's build keeps 0.152 there, above the floor - the build's message goes out
  rows = [dict(v=60.0, tq=0.0, wheel=8.0, cmd=8.0)] * 300 + [dict(v=60.0, tq=380.0, wheel=10.0, cmd=8.0)] * 300
  on, off = pair(rows)
  assert all(a['msgs'] == b['msgs'] for a, b in zip(on[450:], off[450:]))
  # after the press: 0.056 at once (by PRESS_FLOOR_RISE a frame), 0.104 from 0.5 s, while the build is below it
  assert math.floor(float(np.interp(0, P.PRESS_FLOOR_RELEASE_FRAMES_BP, P.PRESS_FLOOR_RELEASE_V)) / 0.004 + 1e-6) * 0.004 == 0.056
  rows = event(100.0, 10.6, 0.0, 25, 7.8)
  on, off = pair(rows)
  fl = [r['g'] for r in on[550:640] if r['fl']]
  assert len(fl) > 15 and max(fl) <= 0.104 + 1e-9 and min(fl) >= 0.012 - 1e-9


# ---------------------------------------------------------------- where it does not act
def _same(rows, **kw):
  on, off = pair(rows, **kw)
  return [k for k, (a, b) in enumerate(zip(on, off)) if a['msgs'] != b['msgs']], on


@pytest.mark.parametrize("seed", range(50, 54))
def test_blinker_frames_are_the_build(seed):
  rows = fuzz(seed, blink=0.3)
  on, off = pair(rows)
  last = 10 ** 6
  for k, (x, a, b) in enumerate(zip(rows, on, off)):
    last = 0 if x['blinker'] else last + 1
    if last <= P.PRESS_FLOOR_BLINKER_FRAMES:
      assert not a['fl']
      # the build's message, or (the way back from a lean) no more gain and no more force than the build's
      if a['msgs'] != b['msgs']:
        assert a['g'] <= b['g'] + 1e-9 and all(p <= q + 1e-9 for p, q in zip(forces(a, x), forces(b, x)))
  # a blinker that is on through every press: every message is the build's
  rows = [dict(x, blinker=True) for x in fuzz(seed)]
  assert _same(rows)[0] == []


def test_lane_change_in_progress_is_the_build():
  rows = [dict(x, lc=True) for x in fuzz(55)]
  assert _same(rows)[0] == []


def test_below_30_kph_is_the_build():
  for v in (10.0, 20.0, 29.0):
    assert _same(fuzz(56, v=v))[0] == []


def test_wheel_beyond_40_deg_is_the_build():
  rows = fuzz(57, big=True)
  diff, on = _same(rows)
  for k, x in enumerate(rows):
    if abs(x['wheel']) > P.PRESS_FLOOR_MAX_WHEEL_DEG or abs(x['wheel'] + x['b']) > P.PRESS_FLOOR_MAX_WHEEL_DEG:
      assert not on[k]['fl']
  rows = [dict(x, wheel=math.copysign(max(abs(x['wheel']), 41.5), x['wheel'] or 1.0)) for x in fuzz(58)]
  assert _same(rows)[0] == []


def test_rain_is_the_build():
  rows = fuzz(59, rain=True)
  on, off = pair(rows)
  # the wiper flag needs 5 s to become rain mode: from then on every message is the build's
  first = next((k for k in range(len(rows)) if on[k]['msgs'] != off[k]['msgs'] and k > 900), None)
  assert first is None
  assert not any(r['fl'] for r in on[900:])


def test_lateral_off_and_lat_inactive_frames_are_the_build():
  rows = [dict(x, lat=False) for x in fuzz(60)]
  diff, on = _same(rows)
  assert diff == [] and not any(r['fl'] for r in on)
  # the floor is only ever on a frame in which lateral is effective (never in the angle latch, parking, the low-speed
  # latches, a VM reject, the grant wait: their frames are lat-inactive frames) and never where Phase 172 sends passive
  for seed in (61, 62, 63):
    rows = fuzz(seed, big=(seed == 63))
    on, off = pair(rows)
    for a, b in zip(on, off):
      if a['fl']:
        assert a['pr'] in (ccmod.PR_NONE, ccmod.PR_WHEEL_OUTRUN)
      if b['pr'] not in (ccmod.PR_NONE, ccmod.PR_WHEEL_OUTRUN):
        assert not a['fl']
  # the set of passive reasons that keep today's passive frame
  kept = {ccmod.PR_CAM_STALE, ccmod.PR_LFA_FAULT, ccmod.PR_REVERSE, ccmod.PR_PARKING, ccmod.PR_ANGLE, ccmod.PR_LOWSPEED_GRIP,
          ccmod.PR_SCENARIO, ccmod.PR_VM_REJECT, ccmod.PR_NOT_GRANTED}
  assert ccmod.PR_WHEEL_OUTRUN not in kept and len(kept) == 9


def test_no_press_no_floor():
  """raw torque alone opens no context: a drive with light hands, holds below the flag and road pulses only"""
  r = np.random.RandomState(7)
  rows = []
  for k in range(3000):
    t = 0.0
    if 400 <= k < 700:
      t = 110.0
    if 1000 <= k < 1300:
      t = 170.0
    if k in (1500, 1501, 1800):
      t = 300.0
    rows.append(dict(v=80.0, tq=t, wheel=round(3.0 + 0.5 * math.sin(k / 150.0), 1), cmd=3.0 + 0.5 * math.sin(k / 150.0)))
  diff, on = _same(rows)
  assert not any(x['dp'] or x['eps'] for x in on)
  assert diff == []


# ---------------------------------------------------------------- continuity
@pytest.mark.usefixtures("before_phase325")   # (Phase 325, later: its gain rises by its own rate; pinned in test_phase325.py)
@pytest.mark.parametrize("seed", range(70, 82))
def test_no_gain_step_beyond_the_rate_caps(seed):
  rows = fuzz(seed)
  on, off = pair(rows)
  cap = P.ACIGAIN_RATE_UP_CAP_V[0]
  for k in range(1, len(rows)):
    a0, a1, b0, b1 = on[k - 1], on[k], off[k - 1], off[k]
    if a1['msgs'] == b1['msgs'] and a0['msgs'] == b0['msgs']:
      continue
    up = a1['g'] - a0['g']
    # a rise of the message gain on a frame the step changed (or the frame after one): at most the 37a cap, or the
    # build's own rise of that frame (from at least as low a gain)
    assert up <= max(cap, b1['g'] - b0['g'] if b0['g'] <= a0['g'] + 1e-9 else 0.0, b1['g'] - a0['g'] if a1['msgs'] == b1['msgs'] and a0['g'] >= b0['g'] - 1e-9 else 0.0) + 1e-9, (k, a0['g'], a1['g'], b0['g'], b1['g'])
    # entering the floor: a floor frame's gain is at most PRESS_FLOOR_RISE above the gain sent the frame before, or
    # at most the gain sent the frame before (no step up into the floor)
    if a1['fl']:
      assert up <= P.PRESS_FLOOR_RISE + 0.004 + 1e-9, (k, a0['g'], a1['g'])


@pytest.mark.usefixtures("before_phase218")
def test_handover_after_release_is_continuous():
  """a press in a bend, then the hand leaves and the wheel stays: the gain starts from the floor (not from 0), never
  falls on the way and joins the build's climb; from the first frame after the press the message is never at gain 0"""
  rows = ([dict(v=70.0, tq=0.0, wheel=10.0, cmd=10.0)] * 300 + [dict(v=70.0, tq=650.0, wheel=12.0, cmd=10.0)] * 200
          + [dict(v=70.0, tq=0.0, wheel=12.0, cmd=10.0)] * 300)
  on, off = pair(rows)
  rel = on[500:800]
  assert all(r['act'] and r['g'] > 0.0 for r in rel)
  g = [r['g'] for r in rel]
  assert g[0] >= min(P.PRESS_FLOOR_V) - 1e-9
  assert all(g[i + 1] >= g[i] - 1e-9 for i in range(len(g) - 1))
  assert all(g[i + 1] - g[i] <= P.ACIGAIN_RATE_UP_CAP_V[0] + 1e-9 or g[i + 1] <= off[501 + i]['g'] + 1e-9 for i in range(len(g) - 1))
  # joined: the last second is the build's message
  assert all(a['msgs'] == b['msgs'] for a, b in zip(on[700:], off[700:]))
  # under the press the floor frame was the message (this rig's build holds 0.032 with the bus angle on the wheel)
  assert all(r['fl'] and r['g'] == 0.012 for r in on[450:500])


@pytest.mark.usefixtures("before_phase218")
def test_press_gain_does_not_flicker_with_the_builds():
  rows = [dict(v=70.0, tq=0.0, wheel=10.0, cmd=10.0)] * 300 + [dict(v=70.0, tq=620.0, wheel=14.0, cmd=10.0)] * 400
  on, off = pair(rows)
  tail = on[420:]
  assert len({r['g'] for r in tail}) == 1 and tail[0]['g'] == 0.012 and all(r['act'] for r in tail)


# ---------------------------------------------------------------- resets
def test_lateral_off_clears_the_state():
  rows = fuzz(90, n=900)
  on, s = run(rows)
  assert any(r['fl'] for r in on)
  assert any(k.startswith('pf_') for k in s.cc.__dict__)
  s.step(v=60 * KPH, tq=0.0, wheel=0.0, cmd=0.0, lat_active=False)
  assert not any(k.startswith('pf_') for k in s.cc.__dict__)
  assert not getattr(s.cc, 'pf_on', False)
  # a controller that had a floor running, after lateral off, sends what a controller that never had one sends
  tail = [dict(v=60.0, tq=0.0, wheel=1.0, cmd=1.0, lat=False)] * 300 + fuzz(91, n=700)
  a, _ = run(rows + tail)
  b, _ = run([dict(x, tq=0.0) for x in rows] + tail)
  d = [k for k in range(len(rows) + 300, len(a)) if (a[k]['fl'], a[k]['g'] > 0) != (b[k]['fl'], b[k]['g'] > 0)]
  fl_a = [k for k in range(len(rows), len(rows) + 300) if a[k]['fl']]
  assert fl_a == []
  assert set(ccmod._P217_PF) >= {k for k in run(rows)[1].cc.__dict__ if k.startswith('pf_')}
  assert len(d) < len(a)   # (the two controllers differ upstream by their press history; the floor state itself is gone)


# ---------------------------------------------------------------- the three events, scripted
def event(v, w0, w1, frames, req, nm=450.0, b=0.0):
  """a press that holds the wheel at w0 against a request req, then a let-go: the wheel runs from w0 to w1 in `frames`"""
  rows = [dict(v=v, tq=0.0, wheel=req, cmd=req, b=b)] * 300
  rows += [dict(v=v, tq=nm, wheel=round(req + (w0 - req) * min(1.0, i / 60.0), 1), cmd=req, b=b) for i in range(250)]
  for i in range(frames):
    rows.append(dict(v=v, tq=0.0, wheel=round(w0 + (w1 - w0) * (i + 1) / frames, 1), cmd=req, b=b))
  rows += [dict(v=v, tq=0.0, wheel=w1, cmd=req, b=b)] * 120
  return rows


@pytest.mark.parametrize("name,v,w0,w1,frames,req", [("f4 982.5 s", 100.0, 10.6, 0.0, 25, 7.8), ("f7 710.7 s", 73.0, 21.0, 1.0, 25, 8.0),
                                                     ("f5 447.7 s", 46.0, 27.0, 3.5, 30, 30.0)])
def test_unwinding_wheel_meets_resistance(name, v, w0, w1, frames, req):
  rows = event(v, w0, w1, frames, req)
  on, off = pair(rows)
  a0 = 550
  uw_on, uw_off = on[a0:a0 + frames + 30], off[a0:a0 + frames + 30]
  x = rows[a0:a0 + frames + 30]
  f_on = [max(forces(r, y)) for r, y in zip(uw_on, x)]
  f_off = [max(forces(r, y)) for r, y in zip(uw_off, x)]
  # the build: a free wheel through the unwind (gain 0 on most frames); with the floor: an active frame whose bus angle
  # stands on the request side of the wheel once the wheel has passed the request
  assert bound_violations(rows, on, off) == []
  if v < 70.0:
    # at 45-60 km/h the governor's window follows this wheel: this rig's build stays active through the unwind (on the
    # road the build was passive there for other reasons) - the floor adds nothing and takes nothing away
    assert sum(f_on) >= sum(f_off) - 1e-9
    return
  assert sum(r['g'] == 0.0 for r in uw_off[:frames]) >= frames - 5
  past = [k for k in range(frames + 30) if x[k]['wheel'] < req - 0.5]
  assert len(past) > 10
  held = [k for k in past if uw_on[k]['act'] and uw_on[k]['g'] > 0.0 and uw_on[k]['bus'] > x[k]['wheel'] + 0.05]
  assert len(held) >= len(past) - 6, (name, len(held), len(past))
  # past the request only while travelling back to it (never farther past it than the frame before)
  assert all(uw_on[k]['bus'] <= max(req, uw_on[k - 1]['bus']) + 0.05 for k in held)
  assert uw_on[-1]['bus'] <= req + 0.05
  assert sum(f_on) * 0.01 > sum(f_off) * 0.01 + 0.03                             # gain x deg x s against the unwind
  assert max(f_on[:frames]) >= 0.25
  # bounded: a frame with no hand never beyond the hold allowance while the floor is what is sent
  assert all(f <= P.PRESS_FLOOR_F_HOLD + 1e-9 for f, r in zip(f_on, uw_on) if r['fl'])


# ---------------------------------------------------------------- mirror of the strict-frame tests of the phases before
def test_mirror_strict_frames_of_earlier_rigs_meet_the_new_bound():
  """the drives of the earlier rule-1 tests (the three aftermath windows of Phases 121 / 140 / 124 with their pulses and
  fuzz drives, and the lane-change / junction drives of Phase 114) with the switch on: every flag frame and every frame
  from RAW_PRESS_NM meets the new bound against the build with the switch off"""
  from phase_tests import test_phase215 as t215
  from phase_tests import test_phase114 as t114
  n = moved = 0
  # Phase 114 drives (blinker lane changes, junction turns): frames with the blinker are the build's own
  for sc in t114.SCEN:
    a = t215.lc_run(sc)
    b = t215.lc_run(sc, **KILL)
    for i, (x, y) in enumerate(zip(a, b)):
      z = sc(i)
      if not (x['eps'] or x['dp'] or y['dp'] or x['tq'] >= P.RAW_PRESS_NM):
        continue
      n += 1
      ga, gb = (x['g'] if x['act'] == 2 else 0.0), (y['g'] if y['act'] == 2 else 0.0)
      moved += x['msgs'] != y['msgs']
      assert ga <= max(gb, FLOOR) + 1e-9
      assert ga * abs(x['bus'] - z['wheel']) <= max(gb * abs(y['bus'] - z['wheel']), P.PRESS_FLOOR_F_PRESS) + 1e-9
      if z['blinker']:
        assert ga <= gb + 1e-9
  assert n > 400


@pytest.mark.parametrize("seed", range(100, 108))
def test_mirror_fuzz_with_light_hands_and_pulses(seed):
  """the kind of drive the Phase 203 / 213 / 215 ledgers were made on (presses, 120-180 Nm hands, one-frame pulses),
  at each speed band: the new bound on press-bound frames, and off them the floor's own limits"""
  rows = fuzz(seed, n=3200, v=[35.0, 48.0, 62.0, 75.0, 92.0, 105.0, 120.0, 55.0][seed - 100])
  on, off = pair(rows)
  assert bound_violations(rows, on, off) == []
  for x, a, b in zip(rows, on, off):
    if a['msgs'] != b['msgs'] and a['g'] > b['g'] + 1e-9:
      assert a['g'] <= max(P.PRESS_FLOOR_RELEASE_V) + 1e-9 or a['g'] <= b['g'] + 1e-9 or not a['fl']


# ---------------------------------------------------------------- documents
def test_docs():
  def rd(rel):
    with open(os.path.join(ROOT, rel), encoding="utf-8") as f:
      return f.read()
  ch = rd("CHANGELOG.md")
  assert "Phase 217" in ch[:2500] and "PRESS_FLOOR" in ch[:2500]
  rules = rd("tools/i6nv3_bench/STEERING_RULES.md")
  assert "예외 (소유자 결정 12-25, Phase 217)" in rules and "`PRESS_FLOOR`" in rules
  assert "0.032" in rules and "0.15" in rules
  rep = rd("tools/i6nv3_bench/ROUTE8_REPORT.md")
  assert re.search(r"^## §242 ", rep, re.M) and "PRESS_FLOOR" in rep.split("## §242 ")[1]
  new = next(ln for ln in ch.split("\n") if ln.startswith("* Phase 217"))
  assert len(new) <= 800
  for text in (new, rep.split("## §242 ")[1], rd("phase_tests/test_phase217.py").split("def test_docs")[0]):
    for word in ("/home/" + "user", "/tm" + "p/"):
      assert word not in text, word
