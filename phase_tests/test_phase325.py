"""Phase 325 (values.py LETGO_HOLD_*, LSR-RETURN / LSR-UNWIND): after a let-go in a bend the gain of the message comes first, with
the bus angle near the wheel. Pinned here: the kill; the chain above does not see the step; on fuzzed drives no hand frame carries
more gain or force than the build before; blinker, rain, parking and low speed; the closed loop of wheel and message; bend exits;
a renewed grab; the real panda code; the order of the steps."""
import hashlib
import inspect
import math
import re

import numpy as np
import pytest

from phase_tests import test_phase217 as t217
from phase_tests.harness import Sim, ccmod
from phase_tests.test_phase75 import panda  # noqa: F401  (the real safety code)
from phase_tests.test_phase264 import REL, drive, falling, loop, outside

P = ccmod.CarControllerParams
TELEMETRY = ("gain_log", "hand_log", "gw_relay", "gw_flags")
# sha256 of _digest() on the build before (no LETGO_HOLD_FIRST there)
HEAD_DIGEST = "5effca77465b1c868ef77f4eadd580e3cc1cf5e16894990cd37a7e5fadc9f2e5"


def _run(rows, on, probe=None):
  """per frame act, bus, gain, hand frame, step on, wheel, wheel of the MDPS"""
  keep, P.LETGO_HOLD_FIRST = getattr(P, 'LETGO_HOLD_FIRST', False), on
  try:
    s, out, press = Sim(), [], 0
    for x in rows:
      press = press + 1 if abs(x['tq']) > 350.0 else 0
      wip = bool(x.get('wiper', False))
      s.step(v=x['v'] / 3.6, tq=x['tq'], wheel=x['wheel'], cmd=x['cmd'], mdps_angle_2=x['wheel'] + x.get('b', 0.0),
             lat_active=x.get('lat', True), cruise_enabled=True, lane_prob_min=0.3, pressed=press >= 5, wiper=wip,
             wiper_mode=(2 if wip else None), tx_rejected=bool(x.get('rej', False)), blinker=bool(x.get('blinker', False)),
             cc_blinker_left=bool(x.get('cc_blinker', False)), cc_lc_active=bool(x.get('lc', False)))
      m = s.lkas_alt()
      act = int(m['LKAS_ANGLE_ACTIVE']) == 2
      out.append((act, float(m['ADAS_StrAnglReqVal']), float(m['ADAS_ACIAnglTqRedcGainVal']) if act else 0.0,
                  press >= 5 or bool(s.cc.driver_pressed) or abs(x['tq']) >= P.FAST_RETURN_NM, hasattr(s.cc, 'lgh_c'),
                  x['wheel'], x['wheel'] + x.get('b', 0.0)))
      if probe is not None:
        probe(s)
    return np.array(out, float), s
  finally:
    P.LETGO_HOLD_FIRST = keep


def _pair(rows):
  """with the step and without: what holds on every drive is asserted here"""
  seen = set()
  a, sa = _run(rows, True)
  b, sb = _run(rows, False, lambda s: seen.update(k for k in vars(s.cc) if k.startswith('lgh_')))
  assert not seen                                                              # the kill leaves no attribute at all
  assert np.array_equal(a[:, 0], b[:, 0])                                      # never active where the build is not
  hand = a[:, 3] > 0
  assert np.all(a[hand, 2] <= b[hand, 2] + 1e-9)
  for w in (5, 6):                                                             # both wheel frames
    assert np.all((a[:, 2] * abs(a[:, 1] - a[:, w]))[hand] <= (b[:, 2] * abs(b[:, 1] - b[:, w]))[hand] + 1e-6)
  on = a[:, 4] > 0
  # a hand that comes while the gain is cut: no jump back up to the build's gain (a blinker frame is the build's)
  quiet = np.array([not (x.get('blinker') or x.get('cc_blinker') or x.get('lc')) for x in rows])
  calm = np.convolve(~quiet, np.ones(30), 'full')[:len(rows)] < 0.5
  up = np.diff(a[:, 2])[(on[:-1] & hand[1:] & calm[1:] & (a[1:, 0] > 0) & (a[:-1, 0] > 0))]
  assert not len(up) or up.max() <= P.LETGO_HOLD_RATE + 0.0041
  near = on | np.r_[False, on[:-1]]
  assert np.array_equal(a[~near, :3], b[~near, :3])
  ka, kb = ({k: repr(v) for k, v in vars(s.cc).items() if k not in ccmod._P325_LGH and k not in ccmod._P319_GGF and k not in TELEMETRY
             and isinstance(v, (bool, int, float, str, tuple, list, type(None)))} for s in (sa, sb))
  assert ka == kb                                                              # nothing before the step reads it
  return a, b, on


def _digest():
  h = hashlib.sha256()
  for seed in range(4):
    a, s = _run(_low(seed), False)
    h.update(np.round(a[:, :4], 4).tobytes())
    h.update(repr(sorted((k, repr(v)) for k, v in vars(s.cc).items() if isinstance(v, (bool, int, float, str, tuple, list, type(None))))).encode())
  return h.hexdigest()


def _low(seed, n=1500, v=35.0, bend=25.0, **kw):
  """a fuzzed drive (Phase 217's) in a bend at city speed"""
  g = np.random.RandomState(4000 + seed)
  s = 1.0 if g.rand() < 0.5 else -1.0
  return [dict(x, wheel=x['wheel'] + s * bend * 0.8, cmd=x['cmd'] + s * bend) for x in t217.fuzz(seed, n=n, v=v, **kw)]


def _hold(on, **kw):
  keep, P.LETGO_HOLD_FIRST = P.LETGO_HOLD_FIRST, on
  try:
    return drive(True, **kw)
  finally:
    P.LETGO_HOLD_FIRST = keep


def _past(rows, req, k0=0, k1=100):
  """deg the wheel stands short of the request, at most"""
  s = math.copysign(1.0, req)
  return max(s * (r['cmd'] - r['wheel']) for r in rows if k0 <= r['k'] < k1)


def test_shipped_values():
  assert P.LETGO_HOLD_FIRST is True
  assert (P.LETGO_HOLD_GAIN, P.LETGO_HOLD_RATE, P.LETGO_HOLD_FORCE_STEP) == (0.5, 0.12, 0.6)
  assert (P.LETGO_HOLD_START_FRAMES, P.LETGO_HOLD_FRAMES, P.LETGO_HOLD_AHEAD_S, P.LETGO_HOLD_FALL_DPS) == (60, 100, 0.3, 10.0)
  assert (P.LETGO_HOLD_FALL_SHARE, P.LETGO_HOLD_CUT_DEG) == (0.4, 2.0)
  assert (P.LETGO_HOLD_BACK_DEG, P.LETGO_HOLD_BACK_RATE) == (0.5, 0.1)
  assert (P.LETGO_LIFT_FORCE_MAX, P.LETGO_LIFT_MIN_KPH, P.LETGO_LIFT_MAX_KPH) == (3.0, 15.0, 60.0)
  # what it does not touch
  assert P.RAW_PRESS_NM == 180.0 and P.ACIGAIN_PRESS_RAW_NM == 350.0 and P.FAST_RETURN_NM == 120.0


@pytest.mark.usefixtures("before_phase330")   # (Phase 330, later: the digest is of the message before it; as shipped in test_phase330.py)
def test_the_kill_is_the_build_before():
  assert _digest() == HEAD_DIGEST


def test_order_no_touch_sensor_and_not_in_a_clone():
  src = inspect.getsource(ccmod.CarController.create_canfd_msgs)
  at = [src.index(x) for x in ("self._press_floor(", "self._hand_lane_gap_wire(", "self._letgo_hold_first(", "self._grab_gain_fall(", "create_steering_messages(")]
  assert at == sorted(at) and src.count("self._letgo_hold_first(") == 1
  i = src.rindex("if self.p145_kind is None and ccnc_lka_alt:", 0, at[2])
  assert "p145_kind is not None" not in src[i:at[2]]
  assert not re.search(r"hod|touch", inspect.getsource(ccmod.CarController._letgo_hold_first).split('"""')[2], re.I)


@pytest.mark.parametrize("seed,kw", [(s, {}) for s in range(10)] + [(s, dict(v=22.0, bend=60.0)) for s in range(10, 14)]
                         + [(s, dict(v=52.0, bend=12.0)) for s in range(14, 17)] + [(18, dict(rain=True)), (19, dict(blink=0.4)), (20, dict(blink=0.4)), (21, dict(v=80.0))])
def test_no_hand_frame_is_above_the_build(seed, kw):
  rows = _low(seed, **kw)
  g = np.random.RandomState(900 + seed)
  for k in g.randint(200, len(rows) - 80, 5):
    q, m = g.choice(['far', 'rej', 'lat', 'lc', 'cc_blinker']), int(g.randint(1, 70))
    for x in rows[k:k + m]:
      if q == 'far':
        x['cmd'] = x['wheel'] - np.sign(x['tq'] or 1.0) * 4.0
      elif q == 'lat':
        x['lat'] = False
      else:
        x[q] = True
  a, b, on = _pair(rows)
  if kw.get('v', 0.0) >= P.LETGO_LIFT_MAX_KPH:
    assert not on.any()


def test_the_fuzzed_drives_reach_the_step():
  assert sum(int(_pair(_low(s))[2].sum()) for s in range(6)) > 200


# ---- the closed loop -----------------------------------------------------------------------------------------------------------------

# (a hand that leaves the wheel short of the request, or on it with the request ahead; both sides)
CASES = [dict(v=v, req=s * r, held=s * h) for s in (-1.0, 1.0) for v, r, h in ((22.0, 50.0, 46.0), (30.0, 40.0, 33.0), (40.0, 26.0, 20.0), (52.0, 18.0, 14.0))]


@pytest.mark.parametrize("kw", CASES)
def test_the_wheel_falls_less_past_the_need(kw):
  a, b = _hold(True, **kw), _hold(False, **kw)
  assert _past(a, kw['req']) < _past(b, kw['req']) - 0.3
  s = math.copysign(1.0, kw['req'])
  assert max(s * r['wheel'] - s * r['cmd'] for r in a if r['k'] >= 20) <= max(max(s * r['wheel'] - s * r['cmd'] for r in b if r['k'] >= 20), 0.0) + 0.6
  g = [r['gain'] for r in a if r['k'] >= 0]
  assert max(np.diff(g)) <= P.LETGO_HOLD_RATE + 0.0041
  f, f0 = ([r['gain'] * abs(r['bus'] - r['wheel']) for r in q if 0 <= r['k'] < 60] for q in (a, b))
  assert max(f) <= max(P.LETGO_LIFT_FORCE_MAX, max(f0)) + 0.05


@pytest.mark.parametrize("dps", [30.0, 60.0, 100.0])
@pytest.mark.parametrize("v", [22.0, 35.0, 50.0])
def test_a_bend_exit_is_not_held(v, dps):
  """the request goes back to straight at once: the wheel does not stay outside it longer than before"""
  r0 = 30.0
  kw = dict(v=v, req=r0, held=r0, req_after=lambda k: max(r0 - dps * k * 0.01, 0.0), n=200)
  a, b = _hold(True, **kw), _hold(False, **kw)
  out = lambda q: sum(max(r['wheel'] - r['cmd'], 0.0) for r in q if r['k'] >= 0) * 0.01
  assert out(a) <= out(b) + 0.05


@pytest.mark.parametrize("s", [-1.0, 1.0])
@pytest.mark.parametrize("v,r0,k0,dps", [(20.0, 27.0, 12, 150.0), (30.0, 40.0, 10, 100.0), (45.0, 20.0, 12, 70.0), (42.0, 30.0, 15, 45.0), (50.0, 30.0, 15, 30.0),
                                         (55.0, 15.0, 15, 45.0)])
def test_never_inside_the_path_op_asks_for(v, r0, k0, dps, s):
  """the wheel short of the request and held, then the request falls to straight at once (up to about 5 m/s^3): the place the
  car comes to (vehicle model, wheel - request summed twice) is not more than 2 cm further inside than both the request's and
  the build's"""
  kw = dict(v=v, req=s * r0, held=s * r0 * 0.9, req_after=lambda k: s * (r0 if k < k0 else max(r0 - dps * (k - k0) * 0.01, 0.0)), n=200)
  a, b = _hold(True, **kw), _hold(False, **kw)
  assert any(x['bus'] != y['bus'] or x['gain'] != y['gain'] for x, y in zip(a, b) if 0 <= x['k'] < k0)
  c = (v / 3.6) ** 2 * abs(Sim().cc.VM.calc_curvature(math.radians(1.0), v / 3.6, 0.0))      # m/s^2 per degree of the wheel
  y = lambda d: np.cumsum(np.cumsum(np.array(d) * c) * 0.01) * 0.01
  k = [i for i, x in enumerate(a) if x['k'] >= 0][:150]
  past_req = y([s * (a[i]['wheel'] - a[i]['cmd']) for i in k])
  past_build = y([s * (a[i]['wheel'] - b[i]['wheel']) for i in k])
  assert np.minimum(past_req, past_build).max() <= 0.02


def _loop(on, *a, **kw):
  """Phase 264's wheel with inertia"""
  keep, P.LETGO_HOLD_FIRST = P.LETGO_HOLD_FIRST, on
  try:
    return loop(True, *a, **kw)
  finally:
    P.LETGO_HOLD_FIRST = keep


@pytest.mark.parametrize("stops", [False, True])
@pytest.mark.parametrize("v", [16.0, 22.0, 32.0, 45.0, 59.0])
def test_bend_exits_with_the_two_wheels_of_phase_264(v, stops):
  """stands outside the request no more than before, or than the build before with a wheel that stood at the request when the
  same fall began (op's own way through it)"""
  more = []
  for req, held, (share, n, start) in ((-30.0, -41.0, (0.5, 60, 0)), (30.0, 33.0, (0.5, 60, 40)), (41.0, 42.0, (0.2, 60, 10)), (-50.0, -54.0, (0.5, 30, 20))):
    new, old = (_loop(on, v, req, held, stops, req_after=falling(req, share, n, start)) for on in (True, False))
    w, r = _loop(False, v, req, held, stops, n=480, req_after=falling(req, share, n, start + 220))[:2]
    assert outside(new) <= max(outside(old), outside((w[220:], r[220:])), 2.0) + (1.2 if req == 30.0 else 0.5), (req, held)
    more.append(outside(new) - outside(old))
  assert np.mean(more) <= 0.9


@pytest.mark.parametrize("name", ['blinker', 'blinker_right', 'cc_lc_active'])
@pytest.mark.parametrize("v,req,held", [(18.0, 20.0, 24.0), (27.0, -50.0, -54.0), (32.0, -30.0, -41.0), (45.0, 30.0, 43.0)])
def test_a_blinker_meets_no_more_force_than_before(v, req, held, name):
  for t in (5, 12, 30, 60):
    for stops in (False, True):
      new, old = (_loop(on, v, req, held, stops, n=200, **{name: lambda k, t=t: k >= t}) for on in (True, False))
      assert np.abs(new[2][t + 10:]).max() <= np.abs(old[2][t + 10:]).max() + 0.3 and np.abs(new[2][t:]).sum() <= np.abs(old[2][t:]).sum() + 10.0


@pytest.mark.parametrize("back", [6, 10, 20, 40, 80])
@pytest.mark.parametrize("side", [-1.0, 1.0])
def test_a_renewed_grab_meets_the_build(back, side):
  kw = dict(v=30.0, req=40.0, held=33.0, wheel=lambda k: 33.0 - min(k, 40) * 0.25)
  kw['tq_after'] = lambda k: side * 260.0 * min(1.0, (k - back + 1) / 3.0) if k >= back else 0.0
  a, b = _hold(True, **kw), _hold(False, **kw)
  for x, y in zip(a, b):
    if x['press'] or abs(x['tq']) >= 120.0:
      assert x['gain'] <= y['gain'] + 1e-9
      assert x['gain'] * abs(x['bus'] - x['wheel']) <= y['gain'] * abs(y['bus'] - y['wheel']) + 1e-6


@pytest.mark.parametrize("key", ['blinker', 'blinker_right'])
def test_a_blinker_gives_the_build_back(key):
  kw = dict(v=30.0, req=40.0, held=33.0, wheel=lambda k: 33.0 - min(k, 40) * 0.25, **{key: lambda k: k >= 25})
  a, b = _hold(True, **kw), _hold(False, **kw)
  assert any(x['bus'] != y['bus'] for x, y in zip(a, b) if 5 < x['k'] < 25)
  for x, y in zip(a, b):
    if x['k'] >= 25:
      assert x['gain'] <= y['gain'] + 1e-9 and x['gain'] * abs(x['bus'] - x['wheel']) <= y['gain'] * abs(y['bus'] - y['wheel']) + 1e-6
    if x['k'] >= 32:
      assert (x['bus'], x['gain']) == (y['bus'], y['gain'])


def test_not_below_15_kmh_and_not_while_parked():
  for kw in (dict(v=12.0, req=40.0, held=33.0), dict(v=30.0, req=2.0, held=1.5)):
    assert [(r['bus'], r['gain']) for r in _hold(True, **kw)] == [(r['bus'], r['gain']) for r in _hold(False, **kw)]
  def park(k, s):
    s.cc.parking_mode_active = True
  a, b = (_hold(q, v=25.0, req=40.0, held=33.0, cb=park) for q in (True, False))
  assert [(r['act'], r['bus'], r['gain']) for r in a] == [(r['act'], r['bus'], r['gain']) for r in b]


@pytest.mark.parametrize("kw", CASES[:4])
def test_the_panda_takes_every_frame(panda, kw):  # noqa: F811
  reset, rx, tx = panda
  a, b = _hold(True, pnd=(reset, rx, tx), **kw), _hold(False, pnd=(reset, rx, tx), **kw)
  assert sum(r['rej'] for r in a) <= sum(r['rej'] for r in b)


@pytest.mark.parametrize("seed", [47, 175, 0, 1, 2, 3])
def test_the_panda_takes_random_let_gos(panda, seed):  # noqa: F811
  """47, 175: a grab while the bus angle stands near the wheel, the press floor steering under the angle latch: no governor window
  on that frame, the bus angle still goes back inside the panda's"""
  q = np.random.RandomState(seed)
  s, v = q.choice([-1.0, 1.0]), q.uniform(16, 59)
  req = q.uniform(8, min(60, 2400 / v))
  held, k0, dps, back = req * q.uniform(0.6, 1.2), int(q.randint(5, 60)), q.uniform(-20, 90), int(q.randint(8, 90))
  amp, bl = q.uniform(100, 430) * q.choice([-1, 1]), int(q.randint(8, 200))
  kw = dict(v=v, req=s * req, held=s * held, req_after=lambda k: s * float(np.clip(req - dps * max(k - k0, 0) * 0.01, -10, 70)), n=130)
  if q.rand() < 0.6:
    kw['tq_after'] = lambda k: amp * min(1.0, (k - back + 1) / 4.0) if back <= k < back + 30 else 0.0
  key = q.choice(['blinker', 'blinker_right', 'cc_lc_active'])
  if q.rand() < 0.4:
    kw[key] = lambda k: k >= bl
  a = _hold(True, pnd=panda, **kw)
  assert not any(r['rej'] for r in a)
  if seed in (47, 175):
    b = _hold(False, **kw)
    assert any(x['bus'] != y['bus'] for x, y in zip(a, b) if 0 <= x['k'] < back)


# ---- the stage on its own: which way the bus angle pulls, the speed, a request that only dips ------------------------------------------

def _stage(req=24.1, calm=10):
  """a controller in the let-go window (Phase 264's state as a clean let-go leaves it) and the stage's call on it"""
  from collections import deque
  c = Sim().cc
  c.lgl_req, c.lgl_calm, c.lgl_yield, c.lgl_lead, c.fr_quiet, c.lgl_bl_age = deque([req] * 15, maxlen=15), calm, None, 0.0, 10, 10**6
  c.gw_band_prev, c.slip_hold = False, 0

  def call(gain_tx, bus_tx, wheel, kph=23.0, hand=False, off=False):
    c.lgl_calm += 1
    return c._letgo_hold_first(None, gain_tx, bus_tx, wheel, wheel, (30, 4000), hand, off, kph, True)
  return c, call


@pytest.mark.parametrize("s", [-1.0, 1.0])
@pytest.mark.parametrize("gain_tx", [0.0, 0.02, 0.2])
def test_a_bus_angle_that_pulls_away_from_the_request_gets_the_builds_force(s, gain_tx):
  """Phase 203 keeps the gain near 0 while the bus angle stands on the far side of the wheel: the stage does not give that
  pull more than the build has (the wheel short of the request, the bus angle on the other side of the wheel)"""
  c, call = _stage(req=s * 24.1)
  seen = 0
  for k in range(40):
    wheel, bus = s * (3.1 + 0.02 * k), s * (-2.2 + 0.1 * min(k, 20))
    g, b = call(gain_tx, bus, wheel)
    if hasattr(c, 'lgh_c') and s * (bus - wheel) < 0.0:
      seen += 1
      assert g * abs(b - wheel) <= gain_tx * abs(bus - wheel) + 1e-9
      assert s * (b - wheel) <= 1e-9 or g * abs(b - wheel) <= 1e-9          # and no pull of its own to the other side meanwhile
  assert seen >= 15
  # the same let-go with the bus angle on the request's side: the stage does hold (the test above is not empty)
  c, call = _stage(req=s * 24.1)
  out = [call(gain_tx, s * 12.0, s * 3.1) for _ in range(12)]
  assert max(g for g, _ in out) >= P.LETGO_HOLD_GAIN - 0.005 and max(g * abs(b - s * 3.1) for g, b in out) > 1.0


def test_the_stage_ends_below_the_lowest_speed():
  """as a lift of Phase 264: it does not start below LETGO_LIFT_MIN_KPH and a running one ends there (the car slows down to a
  barrier or to people: the build's message again); above LETGO_LIFT_MAX_KPH a running one goes on"""
  runs = {}
  for name, kph in (("slow", lambda k: 20.0 if k < 8 else 14.5), ("steady", lambda k: 20.0), ("fast", lambda k: 58.0 if k < 8 else 61.0)):
    c, call = _stage(req=30.0)
    rows = []
    for k in range(40):
      g, b = call(0.1, 29.0, 20.0, kph=kph(k))
      rows.append((g, b, hasattr(c, 'lgh_c'), bool(getattr(c, 'lgh_end', False))))
    runs[name] = rows
  assert all(r[2] for r in runs["slow"][1:8]) and runs["slow"][7][0] > 0.4 and not runs["slow"][7][3]
  assert runs["slow"][8][3]                                              # the first slow frame: on the way back for good
  assert max(np.diff([r[0] for r in runs["slow"][7:]])) <= 1e-9          # the gain only goes down from there
  assert not runs["slow"][20][2] and all((g, b) == (0.1, 29.0) for g, b, _, _ in runs["slow"][20:])
  for name in ("steady", "fast"):
    assert all(r[2] and not r[3] for r in runs[name][1:30]) and runs[name][29][0] > 0.4
  c, call = _stage(req=30.0)
  assert all(call(0.1, 29.0, 20.0, kph=14.5) == (0.1, 29.0) and not hasattr(c, 'lgh_c') for _ in range(10))


@pytest.mark.parametrize("s", [-1.0, 1.0])
def test_a_falling_request_counts_as_short_only_beyond_the_way_it_goes(s):
  """op's own path: while the request falls, the wheel is 'short' only by what is left after the way the request goes in
  LETGO_HOLD_AHEAD_S (0.3 s, the part of the fall above LETGO_HOLD_FALL_DPS): at 40 deg/s that is 9 deg. Nearer to the request
  the stage does not start, and a running one goes back to the build's message"""
  from collections import deque

  def keep(c, req, dps):                        # the requests kept in the last 15 frames of a fall that has come to req
    c.lgl_req = deque([s * (req + dps * 0.01 * (14 - i)) for i in range(15)], maxlen=15)

  for dps, short, held in ((0.0, 1.0, True), (9.0, 1.0, True), (40.0, 8.0, False), (40.0, 10.0, True), (25.0, 4.0, False), (25.0, 5.0, True)):
    c, call = _stage()
    keep(c, 30.0, dps)
    assert c._letgo_back(s * 20.0) == pytest.approx(dps) and dps < P.LETGO_HOLD_FALL_SHARE * 300.0     # not the rule for a fast fall
    call(0.1, s * 29.0, s * (30.0 - short))
    assert hasattr(c, 'lgh_c') == held, (dps, short)
  # a running stage: the request begins to fall at 40 deg/s, the wheel 8 deg short of it (back to the build) or 10 deg (goes on)
  for short, goes_on in ((8.0, False), (10.0, True)):
    c, call = _stage()
    keep(c, 30.0, 0.0)
    for _ in range(8):
      call(0.1, s * 29.0, s * (30.0 - short))
    assert c.lgh_gain >= P.LETGO_HOLD_GAIN - 0.005
    keep(c, 30.0, 40.0)
    g = [call(0.1, s * 29.0, s * (30.0 - short))[0] for _ in range(6)]
    assert (min(g) >= P.LETGO_HOLD_GAIN - 0.005) == goes_on and (g[-1] <= 0.11) != goes_on


def _dip(req, depth, k0, n=30, ramp=8):
  s = math.copysign(depth, req)
  return lambda k: req - s * max(0.0, min(1.0, (k - k0 + 1) / ramp, (k0 + n - k) / ramp))


@pytest.mark.parametrize("v,k0,stops", [(26.0, 15, True), (30.0, 15, True), (34.0, 15, True), (30.0, 50, False), (30.0, 70, False)])
def test_a_request_that_only_dips_does_not_let_the_wheel_fall(v, k0, stops):
  """a bend that goes on at about 30 km/h, the wheel let go at the request; the request dips by 8 deg for 0.3 s and comes back.
  The force a bus angle beyond the dipped request has is taken off with the bus angle, not with the gain that holds the wheel:
  the wheel stands short of the request no more than with the switch off (0.7 deg: while the request is inside the wheel the
  stage does not pull outward more than the build does), over the whole let-go and from the dip on"""
  new, old = (_loop(on, v, 30.0, 30.0, stops, n=200, req_after=_dip(30.0, 8.0, k0)) for on in (True, False))
  assert float((new[1] - new[0]).max()) <= float((old[1] - old[0]).max()) + 0.7
  assert float((new[1] - new[0])[k0:].max()) <= float((old[1] - old[0])[k0:].max()) + 0.7


def test_a_step_of_the_builds_own_gain_goes_through():
  """the stage adds no step of its own to the gain (LETGO_HOLD_RATE / LETGO_HOLD_BACK_RATE a frame); while its bus angle is the
  build's, a step the build's gain makes itself is not held back (the frame is the build's frame)"""
  c, call = _stage(req=30.0)
  for _ in range(8):
    call(0.1, 29.0, 20.0)                       # held: the gain first
  assert c.lgh_gain > 0.4
  for _ in range(12):
    g, b = call(0.0, 30.4, 30.5)                # the wheel has arrived, the build sends gain 0: back to its message by steps
  assert hasattr(c, 'lgh_c') and c.lgh_c == 0 and (g, b) == (0.0, 30.4)
  assert call(0.62, 30.4, 30.5) == (0.62, 30.4)                                 # the build's own step, in one frame
  assert call(0.62, 30.4, 30.5) == (0.62, 30.4)


@pytest.mark.parametrize("s", [-1.0, 1.0])
@pytest.mark.parametrize("w", [3.8, 5.1, 7.3, 12.6])
def test_a_wheel_beyond_a_request_that_fell_keeps_its_gain_with_the_bus_angle_at_the_wheel(s, w):
  """the bus angle of the build still stands beyond a request that fell by more than LETGO_HOLD_CUT_DEG: the stage's bus angle
  goes to the wheel, not beyond it, and the gain stays (the wheel angle is a float32 of the 0.1 grid: an angle at the wheel is
  not 'beyond' it by its rounding)"""
  from collections import deque
  wheel = s * float(np.float32(w))
  c, call = _stage(req=s * (w + 3.0))
  for _ in range(6):
    call(0.3, s * (w + 1.2), wheel)             # short of the request: the stage runs, the bus angle near the build's
  c.lgl_req = deque([s * (w - 2.5)] * 15, maxlen=15)                            # the request fell to 2.5 deg inside the wheel
  out = [call(0.77, s * (w + 1.2), wheel) for _ in range(6)]
  assert all(s * (b - wheel) <= 1e-6 for _, b in out[1:])                       # not beyond the wheel (one frame of the window at most)
  assert all(g >= 0.3 for g, _ in out)                                          # and the gain is not taken away


@pytest.mark.parametrize("s", [-1.0, 1.0])
@pytest.mark.parametrize("gain_tx", [0.0, 0.4])
def test_no_pull_of_its_own_beyond_a_wheel_that_is_past_the_request(s, gain_tx):
  """the other geometry of a pull away from the request: the wheel stands past the request (by less than LETGO_HOLD_CUT_DEG) and
  the build's bus angle stands beyond the wheel. The stage's force outward is the build's at most (0 where Phase 203 or the
  yield of Phase 264 keeps the build's gain at 0): its bus angle goes to the wheel, the gain follows the build's by steps"""
  from collections import deque
  wheel = s * 27.9
  c, call = _stage(req=s * 30.0)
  for _ in range(6):
    call(0.1, s * 29.0, s * 27.0)               # short of the request: the stage runs
  assert c.lgh_gain > 0.4
  c.lgl_req = deque([s * 27.0] * 15, maxlen=15)                                 # the request: 0.9 deg inside the wheel now
  out = [call(gain_tx, s * 29.3, wheel) for _ in range(8)]
  for g, b in out:
    assert g * max(s * (b - wheel), 0.0) <= gain_tx * 1.4 + 1e-6
  if gain_tx == 0.0:
    assert s * (out[0][1] - wheel) <= 1e-6 and out[0][0] >= 0.3                   # by the bus angle at once; the gain goes back by steps
