"""Phase 326 (values.py GRAB_GAIN_TURN_HANDOVER, report 259): the cap of Phase 319 is handed over when a blinker, the lane-change
hold or op's own lane change starts, not dropped in that frame. Pinned here: the kill is Phase 319 as shipped; no step of the
gain at the start; on fuzzed drives no frame above the build with either switch off, and another message only within
GRAB_GAIN_FALL_BLINKER_FRAMES of a start with a cap; the cap stays while the hand holds against op, but climbs at once under a push
toward the blinker (op's lane change starts by that push: closed loop with the shipped push rules); back within 0.2 s of a let-go; blinker off, flicker, both lamps, both sides, op's own lane change, lateral off, a lost wheel angle; the press floor."""
import hashlib
import math
import os

import numpy as np
import pytest

from phase_tests import test_phase128 as t128
from phase_tests import test_phase217 as t217
from phase_tests import test_phase319 as t319
from phase_tests.harness import Sim, ccmod

ROOT = t319.ROOT
P = ccmod.CarControllerParams
SPAN, UP = P.GRAB_GAIN_FALL_BLINKER_FRAMES, P.ACIGAIN_RATE_UP_CAP_V[0]
# sha256 of _digest() on the build before (no GRAB_GAIN_TURN_HANDOVER there)
HEAD_DIGEST = "7886a721e7a59bde1529af489a06a3ad930335110f8978fdb80a214297cf13a0"
STATE = (bool, int, float, str, tuple, list, type(None))


def _run(rows, on, grab=True):
  """per frame act, bus, gain, press flag, cap (nan = none), press floor on"""
  keep, P.GRAB_GAIN_TURN_HANDOVER = getattr(P, 'GRAB_GAIN_TURN_HANDOVER', False), on
  try:
    return t319._run(rows, grab)
  finally:
    P.GRAB_GAIN_TURN_HANDOVER = keep


def _sets(rows):
  """with the hand-over, with it off, with Phase 319 off: what holds on every drive is asserted here"""
  (a, sa), (h, sh), (b, _) = _run(rows, True), _run(rows, False), _run(rows, False, False)
  assert np.array_equal(a[:, [0, 1, 3, 5]], h[:, [0, 1, 3, 5]]) and np.array_equal(a[:, :2], b[:, :2])
  assert np.all(a[:, 2] <= h[:, 2] + 1e-9) and np.all(h[:, 2] <= b[:, 2] + 1e-9)
  assert np.array_equal(a[a[:, 5] > 0, 2], b[a[:, 5] > 0, 2])
  dif = np.any(a[:, :4] != h[:, :4], axis=1)
  last = -10 ** 6
  for k in np.flatnonzero(~np.isnan(a[:, 4]) & np.isnan(h[:, 4])):             # the frames of a hand-over: runs of at most SPAN - 1,
    if k != last + 1:
      start = k
      assert not np.isnan(h[k - 1, 4]) and h[k - 1, 4] == a[k - 1, 4]           # each begins on a cap that stood
    assert k - start < SPAN - 1
    dif[k], last = False, k
  assert not dif.any()                                                         # every other frame is the one without
  assert ({k: repr(v) for k, v in vars(sa.cc).items() if isinstance(v, STATE) and k not in t319.TELEMETRY and k not in ccmod._P319_GGF} ==
          {k: repr(v) for k, v in vars(sh.cc).items() if isinstance(v, STATE) and k not in t319.TELEMETRY and k not in ccmod._P319_GGF})
  return a, h, b


def _case(key='blinker_r', start=10, n=30, tq=300.0, stop=10 ** 6, **kw):
  """a hand against op from frame 150, the turn signal start frames later for n frames, let go after stop frames.
  the hand pushes to the left: away from blinker_r, toward blinker"""
  return t319._grab(t319._push(tq, stop=stop), n=280, **{key: lambda k: start <= k < start + n}, **kw)


def _digest():
  h = hashlib.sha256()
  for seed in range(4):
    a, s = _run(t217.fuzz(seed, n=1500, blink=0.4), False)
    h.update(np.round(a[:, :4], 4).tobytes())
    h.update(repr(sorted((k, repr(v)) for k, v in vars(s.cc).items() if isinstance(v, STATE))).encode())
  return h.hexdigest()


@pytest.mark.usefixtures("before_phase325")   # (Phase 325, later: the digest is of the message before its stage; as shipped in test_phase325.py)
def test_the_kill_is_the_build_before():
  assert P.GRAB_GAIN_TURN_HANDOVER is True and (SPAN, UP) == (25, 0.04)
  assert _digest() == HEAD_DIGEST


@pytest.mark.parametrize("v", [20.0, 30.0, 45.0, 59.0, 60.0, 70.0, 90.0, 116.0])
@pytest.mark.parametrize("key", ['blinker', 'blinker_r', 'cc_blinker', 'cc_blinker_r', 'lc'])
def test_no_step_at_the_start(v, key):
  for start in (6, 8, 10, 12, 15, 20, 30):
    a, h, b = _sets(_case(key, start, v=v))
    t = 150 + start
    up = np.diff(a[:, 2]) - np.maximum(np.diff(b[:, 2]), 0.0)
    assert a[t, 2] - a[t - 1, 2] <= UP + 0.0041 and up[t - 1:t + SPAN].max() <= 0.056
    assert np.array_equal(a[t + SPAN - 1:t + 55, :3], b[t + SPAN - 1:t + 55, :3])


def test_the_cases_above_did_step_before():
  n = 0
  for v in (20.0, 30.0, 45.0, 59.0, 60.0, 70.0, 90.0):
    for start in (6, 8, 10, 12, 15, 20, 30):
      h, _ = _run(_case(start=start, v=v), False)
      n += h[150 + start, 2] - h[149 + start, 2] > 0.05
  assert n >= 40


@pytest.mark.parametrize("seed,kw", [(s, dict(blink=0.4)) for s in range(12)] + [(20, dict(rain=True, blink=0.4)), (21, dict(big=True, blink=0.4)),
                                                                                 (22, dict(v=105.0, blink=0.4)), (23, dict(v=35.0, blink=0.4))])
def test_fuzzed_drives(seed, kw):
  a, h, b = _sets(_drive(seed, **kw))


def _drive(seed, **kw):
  rows = t217.fuzz(seed, **kw)
  g = np.random.RandomState(900 + seed)
  cap = np.flatnonzero(~np.isnan(_run(rows, False)[0][200:-80, 4])) + 200
  for k in g.choice(cap, 14) if len(cap) else ():                              # signals of every kind and length over a cap, ...
    q, m = g.choice(['blinker', 'cc_blinker', 'lc', 'lat', 'rej', 'over', 'blinker_r', 'cc_blinker_r']), int(g.choice([1, 2, 5, 20, 60]))
    if q in ('lat', 'over'):                                                   # ... some with lateral off or a hand that goes over in them
      for x in rows[k - 4:k + 30]:
        x['blinker'] = True
    for x in rows[k:k + m]:
      if q == 'over':
        x['tq'] = -x['tq']
      else:
        x[q] = q != 'lat'
  return rows


def test_the_fuzzed_drives_reach_the_hand_over():
  n = 0
  for seed in range(8):
    a, h, b = _sets(_drive(seed, blink=0.4))
    n += int((a[:, 2] < h[:, 2] - 1e-9).sum())
  assert n > 40


# ---- the hand -----------------------------------------------------------------------------------------------------------------------

@pytest.mark.parametrize("v", [70.0, 90.0, 116.0])
def test_the_cap_stays_under_a_hand_against_op_and_is_gone_in_time(v):
  a, h, b = _sets(_case(start=20, n=60, v=v, tq=300.0))
  t = 170
  late = b[t:t + SPAN, 2] - a[t - 1, 2] > UP * (SPAN - 1 - np.arange(SPAN)) - 0.004   # no more frames than it has to climb in
  stay = int(np.argmax(late)) if late.any() else SPAN - 1
  assert b[t, 2] - a[t - 1, 2] > 0.1 and stay >= 8
  assert np.allclose(a[t:t + stay, 2], np.minimum(b[t:t + stay, 2], a[t - 1, 2]), atol=1e-9)
  assert np.array_equal(a[t + SPAN - 1:, :3], h[t + SPAN - 1:, :3])
  e = np.abs(a[:, 1] + 4.0)
  assert (a[t:t + 25, 2] * e[t:t + 25]).sum() < (h[t:t + 25, 2] * e[t:t + 25]).sum()


@pytest.mark.parametrize("v", [35.0, 70.0, 105.0])
@pytest.mark.parametrize("held", [16, 20, 24, 30])
def test_a_let_go_gives_the_gain_back_within_0p2_s(v, held):
  """let go before, at and after the start (frame 20)"""
  a, h, b = _sets(_case(start=20, n=60, v=v, stop=held))
  end = 150 + held + P.HOLD_CLIMB_RETURN_FRAMES
  assert np.array_equal(a[end:, :3], b[end:, :3])


@pytest.mark.parametrize("rest", [100.0, 150.0, -200.0, -350.0])
def test_a_hand_that_eases_off_or_pushes_ops_way_gets_it_back_at_once(rest):
  """below 180 or toward op's side: the climb starts in that frame"""
  rows = _case(start=20, n=60)
  for x in rows[175:]:
    x['tq'] = rest
  a, h, b = _sets(rows)
  d = np.diff(a[173:195, 2])
  assert abs(d[0]) < 1e-9 and np.all((d[1:6] > UP - 0.0041) | (a[175:180, 2] == b[175:180, 2]))


@pytest.mark.parametrize("v", [35.0, 70.0, 116.0])
@pytest.mark.parametrize("key,also,waits", [('blinker', None, False), ('cc_blinker', None, False), ('lc', None, True), ('blinker_r', None, True),
                                            ('blinker', 'blinker_r', True), ('blinker', 'cc_blinker', False), ('lc', 'cc_blinker', False)])
def test_a_push_toward_the_blinker_gets_the_climb_at_once(v, key, also, waits):
  """not away from it, with both lamps or without a side; both lamp sources count"""
  rows = _case(key, start=20, n=60, v=v)
  for x in rows[170:230]:
    x[also or key] = True
  a, h, b = _sets(rows)
  assert b[170, 2] - a[169, 2] > 0.1
  if waits:
    assert np.all(a[170:173, 2] <= a[169, 2] + 1e-9)
  else:
    k = np.arange(1, SPAN + 1)
    assert np.all(a[170:170 + SPAN, 2] >= np.minimum(b[170:170 + SPAN, 2], a[169, 2] + UP * k) - 0.0041)


def test_the_lamp_that_comes_on_the_hands_side_later_starts_the_climb():
  rows = _case('lc', start=20, n=60, v=116.0)
  for x in rows[175:230]:
    x['blinker'] = True
  a, h, b = _sets(rows)
  assert np.all(np.abs(np.diff(a[169:175, 2])) < 1e-9) and np.all((np.diff(a[174:180, 2]) > UP - 0.0041) | (a[175:180, 2] == b[175:180, 2]))


def test_a_climb_that_has_begun_goes_on_under_a_new_push():
  rows = _case(start=20, n=60, v=116.0)
  for x in rows[173:176]:
    x['tq'] = 150.0
  a, h, b = _sets(rows)
  assert b[180, 2] > a[172, 2] + 0.2 and np.all((np.diff(a[172:183, 2]) > UP - 0.0041) | (a[173:183, 2] == b[173:183, 2]))


# ---- the signal ---------------------------------------------------------------------------------------------------------------------

@pytest.mark.parametrize("pat", [(1,), (3,), (12,), (3, 3, 3), (1, 1, 1, 1, 1, 1, 1), (10, 5, 10, 40, 10), (1, 26, 1), (1, 24, 1)])
def test_off_and_flicker(pat):
  """on / off / on ... of these lengths: one hand-over a cap, never a second one, never longer"""
  rows, k = _case(n=0), 160
  for i, m in enumerate(pat):
    for x in rows[k:k + m]:
      x['blinker'] = i % 2 == 0
    k += m
  a, h, b = _sets(rows)
  up = np.diff(a[:, 2]) - np.maximum(np.diff(b[:, 2]), 0.0)
  assert up[155:160 + SPAN].max() <= UP + 0.0041


@pytest.mark.parametrize("side", [1.0, -1.0])
@pytest.mark.parametrize("lamp", ['left', 'right', 'both'])
def test_both_sides_and_both_lamps(side, lamp):
  s, g = Sim(), []
  for k in range(230):
    on = k >= 170
    s.step(v=80 / 3.6, tq=side * t319._push(300.0)(k - 150) if k >= 150 else 0.0, wheel=-4.0 * side, cmd=-6.0 * side, mdps_angle_2=-3.9 * side,
           lat_active=True, cruise_enabled=True, lane_prob_min=0.3, blinker=on and lamp != 'right', blinker_right=on and lamp != 'left')
    g.append(float(s.lkas_alt()['ADAS_ACIAnglTqRedcGainVal']))
  assert g[169] < 0.3 and np.diff(g)[168:200].max() <= UP + 0.0041
  assert not [k for k in vars(s.cc) if k.startswith('ggf_') and k != 'ggf_blink']


def test_lateral_off_ends_it():
  rows = _case(start=20, n=60)
  for x in rows[175:180]:
    x['lat'] = False
  a, h, b = _sets(rows)
  assert np.array_equal(a[175:, :3], h[175:, :3])


@pytest.mark.parametrize("bad", [math.nan, math.inf, None])
def test_a_lost_wheel_angle_only_starts_the_climb(bad, monkeypatch):
  """STEERING_ANGLE_2 unusable from the sixth frame of the hand-over on: no side to tell, the gain goes back"""
  step, n = ccmod.CarController._grab_gain_fall, [0]

  def f(self, gain_tx, bus_tx, active, yld, tq, wheel, s2, *a):
    n[0] = n[0] + 1 if a[0] else 0
    return step(self, gain_tx, bus_tx, active, yld, tq, wheel, bad if n[0] > 5 else s2, *a)
  monkeypatch.setattr(ccmod.CarController, '_grab_gain_fall', f)
  a, h, b = _sets(_case(start=20, n=60))
  d = np.diff(a[169:200, 2])
  assert np.isfinite(a[:, 2]).all() and np.all(np.abs(d[:4]) < 1e-9) and d.max() <= UP + 0.0041
  assert np.array_equal(a[175 + P.HOLD_CLIMB_RETURN_FRAMES:, :3], h[175 + P.HOLD_CLIMB_RETURN_FRAMES:, :3])


def test_a_frame_of_the_press_floor_keeps_its_gain():
  s = Sim()
  s.cc.fr_falling, s.cc.ggf_cap, s.cc.ggf_hand, s.cc.pf_on = False, 0.12, 1.0, True
  f = lambda: s.cc._grab_gain_fall(0.032 + 0.4, -6.0, True, None, 300.0, -4.0, -3.9, True, False)  # noqa: E731
  assert f() == pytest.approx(0.432)
  s.cc.pf_on = False
  assert f() <= 0.164


# ---- a lane change in the closed loop -------------------------------------------------------------------------------------------------

def _lane_change(seed, on, cancel=False, push=False):
  """wheel (as phase319_grab.loop), car and op's request toward the next lane; the hand pulls against op, the blinker follows,
  op's change starts 0.25-0.8 s later (or the blinker goes off again after 0.6 s; or with push by the shipped push rules of
  desire_helper.py) and the hand lets go"""
  P.GRAB_GAIN_TURN_HANDOVER = on
  g = np.random.default_rng(seed)
  v, stiff, damp, c, tau = g.uniform(55, 120) / 3.6, g.uniform(40, 110), g.uniform(.3, 1.2), g.uniform(.15, .3), g.uniform(.03, .07)
  pull, tb, T, ease = -g.uniform(3, 7), 300 + int(g.integers(8, 50)), g.uniform(3.5, 5.0), int(g.integers(10, 60))
  tl = tb + int(g.integers(25, 80))
  sm = lambda x: x ** 3 * (10 - 15 * x + 6 * x * x) if 0 < x < 1 else float(x >= 1)  # noqa: E731
  K, dt = math.radians(1) / (14.0 * 2.97), .01 / T
  w = rate = y = psi = hold = 0.0
  past, sent, out, s = [(0.0, 0.0)] * 3, [(0.0, 0.0)] * 4, [], Sim()
  soft, press, tl = t128._dh_mod().SoftLaneChangePush(), 0, 10 ** 6 if push else tl
  for i in range(tb + 150 if push else 850):
    q = (i - tl) / 100 / T
    lc = not cancel and 0 <= q <= 1
    yr, dy, ddy = (0.0, 0.0, 0.0) if cancel else (-3.5 * sm(q), -3.5 * (sm(q + dt) - sm(q - dt)) / .02, -3.5 * (sm(q + dt) - 2 * sm(q) + sm(q - dt)) / 1e-4)
    lamp = tb <= i < tb + 60 if cancel else i >= tb
    req = float(np.clip((ddy - .55 * (y - yr) - 1.4 * (v * psi - dy)) / (v * v * K), -12, 12))
    hold += float(np.clip((300 <= i < (tb + 70 if cancel else tl + ease)) - hold, -.1, .1))
    hand = float(np.clip(stiff * (pull - past[0][0]) - damp * past[0][1], -450, 450)) * hold
    bus, gain = sent[0]
    press = press + 1 if abs(tq := round(hand - .02 * (rate - past[-2][1]) / .01)) > 350 else 0
    if (soft.update(False, lamp, tq) < 0 or (press >= 5 and tq < 0)) and lamp and i % 5 == 0 and tl == 10 ** 6:
      tl = i
    acc = (float(np.clip(-3.5 * w + 50 * gain * (bus - w) + c * hand, -250, 250)) - rate) / tau
    rate += acc * .01
    w += rate * .01
    psi += v * w * K * .01
    y += v * psi * .01
    s.step(v=v, tq=round(hand - .02 * acc), wheel=round(w, 1), cmd=req, mdps_angle_2=round(w, 1), cruise_enabled=True, lane_prob_min=.5,
           blinker_right=lamp, cc_lc_active=lc, cc_blinker_right=lamp and lc)
    m = s.lkas_alt()
    now = float(m['ADAS_ACIAnglTqRedcGainVal']) if m['LKAS_ANGLE_ACTIVE'] == 2 else 0.0
    sent, past = sent[1:] + [(float(m['ADAS_StrAnglReqVal']), now)], past[1:] + [(w, rate)]
    out.append((y, now))
  y, gain = np.array(out).T
  if push:
    return gain[tb] - gain[tb - 1], tl - tb, 0.0
  back = len(y) - int(np.argmax(np.abs(y[::-1]) > .3))
  return gain[tb] - gain[tb - 1], (back if cancel else int(np.argmax(y < -1.75))) - tb, np.abs(y).max()


@pytest.mark.parametrize("cancel", [False, True])
def test_closed_loop_the_lane_change_is_as_quick(cancel, monkeypatch):
  monkeypatch.setattr(P, 'GRAB_GAIN_TURN_HANDOVER', True)                      # (put back at the end)
  r = {on: np.array([_lane_change(q, on, cancel) for q in range(12)]) for on in (False, True)}
  assert r[False][:, 0].max() > 0.2 and r[True][:, 0].max() <= UP + 0.0041
  d = r[True] - r[False]
  assert abs(d[:, 1].mean()) <= (12.0 if cancel else 4.0) and abs(d[:, 2].mean()) <= 0.05


def test_closed_loop_the_push_starts_ops_lane_change_as_before(monkeypatch):
  """with the cap held under that push one of these starts was lost: the hand that gives way met less force and pushed less"""
  monkeypatch.setattr(P, 'GRAB_GAIN_TURN_HANDOVER', True)                      # (put back at the end)
  r = {on: np.array([_lane_change(q, on, push=True) for q in range(24)]) for on in (False, True)}
  was = r[False][:, 1] < 1000
  assert was.sum() >= 12 and r[False][:, 0].max() > 0.2 and r[True][:, 0].max() <= UP + 0.0041
  late = r[True][was, 1] - r[False][was, 1]
  assert late.max() <= 5 and late.mean() <= 1.5                                # one 20 Hz tick, seldom


def test_docs():
  rd = lambda p: open(os.path.join(ROOT, p), encoding="utf-8").read()  # noqa: E731
  assert "`GRAB_GAIN_TURN_HANDOVER = False`" in rd("tools/i6nv3_bench/STEERING_RULES.md")
  assert "Phase 326" in rd("CHANGELOG.md")[:2500]
  assert "§259 Phase 326" in rd("tools/i6nv3_bench/ROUTE8_REPORT.md")
