"""Phase 264 (values.py LETGO_LIFT_*): after a clean let-go below 60 km/h the fixed 0.5 s of the angle-passive latch and of
the low-speed grip latch no longer keeps op passive once the request lies beside the present wheel. Only the passivity is
lifted; the latches, their counters, the press thresholds and the parking latch are as before."""
import hashlib
import inspect
import math

import numpy as np
import pytest

from opendbc.car.hyundai import carcontroller as ccmod
from opendbc.car.hyundai.values import CarControllerParams as P
from opendbc.car.lateral import get_max_angle_vm
from phase_tests.harness import Sim
from phase_tests.test_phase75 import panda  # noqa: F401  (the real safety code)
from tools.i6nv3_bench import phase264_letgo as tool

KPH = 1 / 3.6
REL = 200              # the frame of the let-go
# sha256 of digest_trace() on the build before (no LETGO_LIFT there)
HEAD_DIGEST = "e447cf9e70a0a87bc0a209ef0a8ff36343ad0fb7aada6dc5cfeec3374c470793"


def drive(on, v=27., req=-50., held=-54., n=160, tq_after=None, hand=None, wheel=None, pnd=None, req_after=None, cb=None, **kw):
  """The driver holds the wheel at `held` with 430 Nm for 1.5 s and lets go at REL (torque gone in 50 ms). After that the
  wheel unwinds at 3.5 times its angle a second and follows gain x (bus - wheel) of 30 ms ago; tq_after(k) = raw torque k
  frames after the let-go, hand(k) = the wheel rate a hand forces (deg/s) or None, wheel(k) = the whole path given."""
  keep, P.LETGO_LIFT = getattr(P, 'LETGO_LIFT', False), on
  try:
    s = Sim(); w = held; buf = [(held, 0.)] * 3; rows = []; rej = False
    if pnd is not None:
      pnd[0]()
    for i in range(REL + n):
      k = i - REL
      tq = 0. if i < 50 else math.copysign(430., held)
      if k >= 0:
        tq *= max(0., 1. - k / 5.)
        tq = tq_after(k) if tq_after is not None and k >= 5 else tq
        rate = hand(k) if hand is not None else None
        if rate is None:
          a, g = buf[0]
          rate = float(np.clip(-3.5 * w + 50. * g * (a - w), -250., 250.)) * min(k / 5., 1.)
        w = wheel(k) if wheel is not None else w + rate * .01
      if pnd is not None:
        pnd[1](v * KPH, w)
      cmd = req if k < 0 or req_after is None else req_after(k)
      extra = {a: (b(k) if callable(b) else b) for a, b in kw.items()}
      s.step(v=v * KPH, tq=tq, wheel=w, cmd=cmd, mdps_angle_2=w, tx_rejected=rej, **extra)
      m = s.lkas_alt(); act = m['LKAS_ANGLE_ACTIVE'] == 2
      rej = pnd is not None and not pnd[2](m)
      gain = float(m['ADAS_ACIAnglTqRedcGainVal']) if act else 0.
      bus = float(m['ADAS_StrAnglReqVal'])
      buf = buf[1:] + [(bus if act else w, gain)]
      c = s.cc
      rows.append(dict(k=k, act=act, bus=bus, gain=gain, wheel=w, tq=tq, cmd=cmd, on=c.lgl_on if hasattr(c, 'lgl_on') else False, rej=rej,
                       press=s._press_frames >= 5 or bool(c.driver_pressed), latch=bool(c.angle_passive_active), grip=bool(c.low_speed_cam_latched)))
      if cb is not None:
        cb(k, s)
    return rows
  finally:
    P.LETGO_LIFT = keep


def msgs(rows):
  return [(r['act'], r['bus'], r['gain']) for r in rows]


def first(rows, key='on'):
  return next((r['k'] for r in rows if r['k'] >= 0 and r[key]), None)


def force(r):
  return r['gain'] * abs(r['bus'] - r['wheel'])


def digest_trace(on):
  h = hashlib.sha256()
  for kw in (dict(), dict(v=18., req=20., held=24., lead_dist=15.), dict(v=45., req=48., held=44.), dict(v=27., tq_after=lambda k: 400. if k > 20 else 0.)):
    h.update(repr([(a, round(b, 4), round(g, 4)) for a, b, g in msgs(drive(on, **kw))]).encode())
  return h.hexdigest()


def test_shipped_values():
  assert P.LETGO_LIFT is True
  assert (P.LETGO_LIFT_MIN_KPH, P.LETGO_LIFT_MAX_KPH, P.LETGO_LIFT_MIN_DEG, P.LETGO_LIFT_BEHIND_DEG) == (15., 60., 3., 2.5)
  assert P.LETGO_LIFT_SPEEDS_KPH == [15., 20., 30., 60.] and P.LETGO_LIFT_AHEAD_V == [10., 12., 20., 15.]
  assert P.LETGO_LIFT_FORCE_STEP == .3 and P.LETGO_LIFT_FORCE_MAX == 3. and P.LETGO_LIFT_BLINKER_FRAMES == 25
  assert P.LETGO_LIFT_NM == P.RAW_PRESS_NM == 180.
  assert P.LETGO_LIFT_FORCE_TURN == 1. and P.LETGO_LIFT_TURN_STEP == .1 and P.LETGO_LIFT_AFTER_FRAMES == 600
  assert (P.LETGO_LIFT_REQ_FRAMES, P.LETGO_LIFT_LEAD_S, P.LETGO_LIFT_LEAD_DPS, P.LETGO_LIFT_LEAD_FADE) == (14, .15, 8., .96)
  assert (P.LETGO_LIFT_LEAD_DEG, P.LETGO_LIFT_LEAD_STEP, P.LETGO_LIFT_PULL_STEP, P.LETGO_LIFT_PULL_MAX) == (8., .8, .6, 6.)
  assert P.LETGO_LIFT_YIELD_RUN_S == .14 and P.LETGO_LIFT_YIELD_DEG == [2., 5.] and P.LETGO_LIFT_YIELD_PULL == [.3, .45]
  assert (P.LETGO_LIFT_YIELD_DN, P.LETGO_LIFT_YIELD_UP, P.LETGO_LIFT_AIM_DEG) == (.4, [.1, .3], 1.)
  assert P.LETGO_LIFT_AIM_WHEEL_DEG == [35., 45.] and P.LETGO_LIFT_AIM_LEADS == [2., .3]
  assert (P.LETGO_LIFT_DUE_FRAMES, P.LETGO_LIFT_AWAY_GAIN, P.LETGO_LIFT_AWAY_STEP) == (10, .3, .01)
  # what it does not touch
  assert P.ANGLE_PASSIVE_EXIT_FRAMES == 50 and P.LOW_SPEED_GRIP_RELEASE_FRAMES == 50 and P.PRESS_FLOOR_MIN_KPH == 30.
  src = inspect.getsource(ccmod.CarController._letgo_lift)
  assert 'hod' not in src.lower()


def test_kill_switch_is_the_build_before():
  assert digest_trace(False) == HEAD_DIGEST


def test_off_never_sets_a_register():
  seen = set()
  drive(False, cb=lambda k, s: seen.update(a for a in vars(s.cc) if a.startswith('lgl_')))
  assert not seen


@pytest.mark.parametrize("v,req,held", [(27., -44., -54.), (27., 50., 45.), (22., 41., 42.), (32., -19., -41.), (45., 25., 43.)])
def test_the_wheel_stays_in_the_bend(v, req, held):
  wait = abs(held) - abs(req) > P.LETGO_LIFT_BEHIND_DEG      # the request lies behind the hand: the lift waits for the wheel
  on, off = drive(True, v, req, held), drive(False, v, req, held)
  a, b = on[REL + 50], off[REL + 50]
  assert first(on) is not None and first(on) <= (30 if wait else 10)
  assert [r['latch'] for r in on] == [r['latch'] for r in off]     # the latch runs on underneath
  assert abs(a['wheel'] / req) > .65 and abs(a['wheel'] - req) < abs(b['wheel'] - req)
  assert abs(a['wheel']) > 1.3 * abs(b['wheel'])
  over = max(math.copysign(1., req) * (r['wheel'] - req) for r in on[REL + 30:])
  assert over <= 2.


def test_low_speed_grip_latch():
  on, off = drive(True, 18., 20., 22., lead_dist=15.), drive(False, 18., 20., 22., lead_dist=15.)
  assert on[REL]['grip'] and not on[REL]['latch']
  assert first(on) is not None and [r['grip'] for r in on] == [r['grip'] for r in off]
  assert abs(on[REL + 50]['wheel'] - 20.) < 4. < abs(off[REL + 50]['wheel'] - 20.)


@pytest.mark.usefixtures("before_phase325")   # (Phase 325, later: a let-go without the lift gets its gain first, too)
@pytest.mark.parametrize("kw", [
  dict(v=14.), dict(v=61.), dict(req=-2., held=-41.), dict(req=20., held=-45.), dict(req=-80., held=-45.), dict(req=-20., held=-45., wheel=lambda k: -45.),
  dict(v=18., req=-60., held=-58.), dict(lat_granted=False), dict(tq_after=lambda k: 150.),
], ids=str)
def test_no_lift(kw):
  on, off = drive(True, **kw), drive(False, **kw)
  if kw.get('v') == 61. or (kw.get('req'), kw.get('held')) == (-2., -41.):
    assert first(on) is None or abs(on[REL + first(on)]['cmd']) >= 3.
  else:
    assert first(on) is None
    assert msgs(on) == msgs(off)


def test_parking_mode_and_reverse():
  assert first(drive(True, gear='reverse')) is None
  s = Sim()
  drive(True, cb=lambda k, x: k == 20 and s.__dict__.update(x.__dict__))
  c = s.cc
  c.angle_passive_active, c.ap_early_out, c.fr_quiet, c.lgl_done = True, False, 9, False
  def lift(w=-45., **kw):
    c.lgl_on, c.lgl_win = False, False
    c.lgl_wheel.clear()
    old = {a: getattr(c, a) for a in kw}
    c.__dict__.update(kw)
    r = c._letgo_lift(type('CC', (), dict(latActive=True, leftBlinker=False, rightBlinker=False)), True, False, 0., False, 27., w - 5., w, True)
    c.__dict__.update(old)
    return r
  assert lift()
  for kw in (dict(parking_mode_active=True), dict(was_in_reverse=True), dict(vm_reject_consecutive_frames=1), dict(lat_ungranted=True),
             dict(in_low_speed_zone=True, low_speed_scen_ok=False), dict(lc_on=True)):
    assert not lift(**kw), kw
  # a wheel beyond the vehicle-model limit: the latch would end into the reject passive
  top = min(get_max_angle_vm(27. * KPH, m, c.params) for m in (c.VM, c.BASELINE_VM))
  assert 100. < top < 300. and lift(1. - top) and not lift(-1. - top)


@pytest.mark.parametrize("t", [12, 20, 40])
def test_a_press_is_passive_in_the_same_frame(t):
  tq = lambda k: 0. if k < t else 400.   # noqa: E731
  P_FLOOR, P.PRESS_FLOOR = P.PRESS_FLOOR, False
  try:
    on, off = drive(True, tq_after=tq, hand=lambda k: 0. if k >= t else None), drive(False, tq_after=tq)
  finally:
    P.PRESS_FLOOR = P_FLOOR
  assert on[REL + t - 1]['on']
  assert all(not r['on'] and r['gain'] == 0. and not r['act'] for r in on[REL + t:REL + t + 40])
  assert off[REL + t]['gain'] == 0.


def test_the_latch_gets_its_state_back():
  # a short knock takes the lift back; the held latch then holds what it would have held
  want = ('fr_episode', 'fr_restarts', 'mh_armed', 'aci_gain_last', 'aci_gain_ref', 'apply_angle_last', 'fr_on', 'fr_hold', 'angle_passive_release_frames',
          'hold_comp_last', 'driver_pressed_cnt')
  st = {}
  path = lambda k: -54. * math.exp(-.02 * k)   # noqa: E731
  for on in (True, False):
    drive(on, n=30, wheel=path, tq_after=lambda k: 200. if k >= 15 else 0.,
          cb=lambda k, s, on=on: st.__setitem__((on, k), {a: getattr(s.cc, a) for a in want}))
  assert st[True, 10] != st[False, 10]
  assert all(st[True, k] == pytest.approx(st[False, k]) for k in range(15, 30))


def test_a_hand_turning_the_wheel_away_ends_it():
  free = drive(True)
  assert all(r['on'] for r in free[REL + 10:REL + 50])
  turn = drive(True, hand=lambda k: None if k < 20 else 330.)     # no torque on the bar, faster than a free wheel
  k = next(r['k'] for r in turn if r['k'] > 20 and not r['on'])
  assert k <= 32 and not any(r['on'] for r in turn[REL + k:])
  assert turn[REL + k]['gain'] == 0.


@pytest.mark.usefixtures("before_phase325")   # (Phase 325, later: its own force step)
def test_first_force_is_small():
  for v, req, held in ((27., -50., -54.), (22., 41., 42.), (32., -19., -41.), (18., 20., 22.)):
    f = [force(r) for r in drive(True, v, req, held, lead_dist=15.) if r['on']]
    assert f and max(f) <= P.LETGO_LIFT_FORCE_MAX + .1
    # (a step also holds the wheel's own motion of the frame at the gain sent)
    assert max(np.diff([0.] + f)) <= P.LETGO_LIFT_FORCE_STEP + .35


def test_a_receding_request_is_not_held_against():
  # the request falls back at 60 deg/s: the bus angle goes with it, the wheel does not stay behind by more than its own lag
  back = lambda k: -50. + min(max(k - 10, 0) * .6, 30.)   # noqa: E731
  r = drive(True, req_after=back)[REL + 15:REL + 50]
  assert all(abs(x['bus']) <= abs(x['cmd']) + 1.5 for x in r)


@pytest.mark.usefixtures("before_phase217")
@pytest.mark.parametrize("seed", [0, 1, 2, 4, 5, 6])
def test_rule_1_on_the_same_wheel(seed):
  """random hands and knocks after the let-go, the same wheel path with and without the lift: a frame with the EPS flag,
  driver_pressed or raw >= 180 Nm carries no more gain and no more gain x |bus - wheel|"""
  rng = np.random.default_rng(seed)
  n = 700
  tq = np.zeros(n)
  for _ in range(7):
    a = int(rng.integers(8, n - 60)); L = int(rng.integers(2, 60))
    tq[a:a + L] = rng.choice([-1, 1]) * rng.uniform(130., 460.) * np.minimum(np.arange(1, L + 1) / rng.integers(1, 12), 1.)
  path = -50. * np.exp(-np.arange(n) * rng.uniform(.002, .035)) + np.cumsum(rng.normal(0., .15, n))
  kw = dict(v=float(rng.uniform(17., 29.)), n=n, tq_after=lambda k: tq[k], wheel=lambda k: float(path[k]), lead_dist=15.)
  on, off = drive(True, **kw), drive(False, **kw)
  assert any(r['on'] for r in on)
  hand = [(a, b) for a, b in zip(on, off, strict=True) if a['press'] or b['press'] or abs(a['tq']) >= 180.]
  assert len(hand) > 100
  assert max(a['gain'] - b['gain'] for a, b in hand) <= .08
  assert max(force(a) - force(b) for a, b in hand) <= .2


def random_drive(seed, n=1500):
  """15 s with several presses and let-goes, resting hands, knocks, blinkers and short lateral drops at 14-64 km/h"""
  g = np.random.default_rng(seed)
  v = g.uniform(14, 64); dv = g.uniform(-4, 4) if g.random() < .5 else 0
  V = np.clip(v + dv * np.arange(n) / 100, 5, 90); side = g.choice([-1, 1])
  A = side * g.uniform(8, 90) if g.random() < .8 else side * g.uniform(40, 90)
  req = np.zeros(n); w = np.zeros(n); tq = np.zeros(n); bl = np.zeros(n, bool)
  r = A * g.uniform(.5, 1.2); t = 0
  while t < n:
    L = int(g.integers(20, 200)); to = A * g.uniform(.3, 1.3) if g.random() < .9 else -A * g.uniform(0, .5); m = min(L, n - t)
    req[t:t + m] = np.linspace(req[t - 1] if t else r, to, m); t += m
  t = 60; cur = A; w[:60] = A
  while t < n:
    m = min(int(g.integers(15, 160)), n - t); s = g.choice([-1, 1]); pk = g.uniform(200, 480); k = np.arange(m); up = g.integers(1, 15); dn = g.integers(1, 12)
    tq[t:t + m] = s * pk * np.minimum(np.minimum((k + 1) / up, 1), np.maximum((m - k) / dn, 0))
    to = A * g.uniform(.5, 1.2) if g.random() < .7 else A * g.uniform(-.5, .5)
    for j in range(m):
      cur += np.clip((to - cur) * .05, -2, 2); w[t + j] = cur
    t += m
    if t >= n:
      break
    m = min(int(g.integers(4, 200)), n - t); rate = g.uniform(0, 4.5); q = req[t] if g.random() < .6 else 0
    nm = g.uniform(0, 110) if g.random() < .7 else g.uniform(110, 200)
    for j in range(m):
      cur += (q - cur) * rate / 100; w[t + j] = cur
    tq[t:t + m] = g.normal(0, 1, m) * nm * .4 + g.choice([-1, 1]) * nm * .5
    if g.random() < .3 and m > 30:
      a = int(g.integers(3, m - 8)); tq[t + a:t + a + 5] = g.choice([-1, 1]) * g.uniform(180, 340)
    if g.random() < .25:
      a = t + int(g.integers(0, m)); bl[a:a + int(g.integers(20, 300))] = True
    t += m
  w = np.round(w + np.cumsum(g.normal(0, .05, n)), 1); off = g.uniform(-.6, .6); miss = g.random() < .15
  lat = np.ones(n, bool)
  if g.random() < .2:
    a = int(g.integers(300, n - 50)); lat[a:a + int(g.integers(1, 60))] = False
  return dict(v=V * KPH, cmd=req, wheel=w, tq=np.round(tq), blinker=bl, lat_active=lat, mdps_angle_2=None if miss else np.round(w + off, 1),
              lead_dist=15. if g.random() < .6 else None)


def replay(d, on):
  keep, P.LETGO_LIFT = P.LETGO_LIFT, on
  try:
    s = Sim(); rows = []; n = len(d['tq'])
    for i in range(-60, n):
      kw = {k: (x[max(i, 0)].item() if isinstance(x, np.ndarray) else x) for k, x in d.items()}
      if i < 0:
        kw['tq'] = 0.
      s.step(**kw)
      if i >= 0:
        m = s.lkas_alt(); act = m['LKAS_ANGLE_ACTIVE'] == 2; c = s.cc
        rows.append((m['ADAS_StrAnglReqVal'], m['ADAS_ACIAnglTqRedcGainVal'] if act else 0., s._press_frames >= 5 or c.driver_pressed, c.lgl_on,
                     c.angle_passive_active, c.low_speed_cam_latched, c.angle_passive_release_frames, c.lowv_release_frames, c.hold_comp_last,
                     c.driver_pressed_cnt))
    return np.array(rows, float)
  finally:
    P.LETGO_LIFT = keep


# 143: a lateral drop after a lifted let-go; 227: a latch that ended early under the lift; 386: the bus angle brought back
# long after the lift; 339, 1167: the aftermath window ended by a press; 671: a wheel beyond the vehicle-model limit;
# 1405, 1489: presses in a row keep the two builds apart for longer than 3 s; 12293: a lead that a blinker did not cut; both and 12120: the
# aftermath window ending inside or right before a press
@pytest.mark.parametrize("seed", [143, 227, 339, 386, 671, 1167, 1405, 1489, 12120, 12293, 12360, 3, 11])
def test_rule_1_with_the_press_floor_up_to_64_kph(seed):
  assert P.PRESS_FLOOR
  d = random_drive(seed); on, off = replay(d, True), replay(d, False); w = d['wheel']
  hand = (on[:, 2] > 0) | (off[:, 2] > 0) | (abs(d['tq']) >= 180.)
  assert hand.sum() > 100 and (seed not in (143, 227, 339, 386, 1167, 1405, 1489) or on[:, 3].any())
  assert (on[:, 1] - off[:, 1])[hand].max() <= .08
  for s in (w, w if d['mdps_angle_2'] is None else d['mdps_angle_2']):
    assert (on[:, 1] * abs(on[:, 0] - s) - off[:, 1] * abs(off[:, 0] - s))[hand].max() <= .2
  # both latches, their counters and the torque they count on are the build before's on every frame
  assert np.array_equal(on[:, 4:], off[:, 4:])


@pytest.mark.parametrize("v,req,held,t", [(27., -50., -54., 60), (22., 60., 63., 100), (27., 45., 47., 60), (30., 35., 43., 60), (55., 35., 43., 60)])
@pytest.mark.parametrize("stops", [False, True])
def test_a_blinker_after_the_let_go_does_not_lose_the_bend(v, req, held, t, stops):
  """the blinker leaves the lead standing out with a small force: that limit grows, so the wheel comes back while the blinker
  is on (not later than without the lift). stops = a wheel whose own return stops from gain 0.3, with inertia"""
  def run(on):
    st = dict(w=held, r=0., buf=[(held, 0.)] * 3)
    def path(k):
      if k > 0:
        a, g = st['buf'][0]; f = g * (a - st['w'])
        to = -3.5 * st['w'] * ((1. - min(g / .3, 1.)) if stops else 1.) + (20. if stops else 50.) * f
        st['r'] += (float(np.clip(to, -300., 300.)) - st['r']) * .125
        st['w'] += st['r'] * .01
      return st['w']
    def cb(k, s):
      m = s.lkas_alt()
      if k >= 0:
        st['buf'] = st['buf'][1:] + [(m['ADAS_StrAnglReqVal'], m['ADAS_ACIAnglTqRedcGainVal'] if m['LKAS_ANGLE_ACTIVE'] == 2 else 0.)]
    r = drive(on, v, req, held, n=t + 200, wheel=path, cb=cb, blinker=lambda k: k >= t, lead_dist=15.)
    return first(r), np.mean([abs(x['wheel'] - req) for x in r[-100:]])
  (lift, new), (_, old) = run(True), run(False)
  assert lift is not None and lift < t
  assert new <= old + 2.


def loop(on, v, req, held, stops, n=260, **kw):
  """drive() with a wheel that has inertia; stops = its own return stops from gain 0.3. -> wheel, request, gain x (bus - wheel), gain"""
  st = dict(w=held, r=0., buf=[(held, 0.)] * 3); f = []

  def path(k):
    if k > 0:
      a, g = st['buf'][0]
      to = -3.5 * st['w'] * ((1. - min(g / .3, 1.)) if stops else 1.) + (20. if stops else 50.) * g * (a - st['w'])
      st['r'] += (float(np.clip(to, -300., 300.)) - st['r']) * .125
      st['w'] += st['r'] * .01
    return st['w']

  def cb(k, s):
    m = s.lkas_alt()
    if k >= 0:
      g = m['ADAS_ACIAnglTqRedcGainVal'] if m['LKAS_ANGLE_ACTIVE'] == 2 else 0.
      st['buf'] = st['buf'][1:] + [(m['ADAS_StrAnglReqVal'], g)]
      f.append(g * (m['ADAS_StrAnglReqVal'] - st['w']))
  r = [x for x in drive(on, v, req, held, n=n, wheel=path, cb=cb, lead_dist=15., **kw) if x['k'] >= 0]
  return np.array([x['wheel'] for x in r]), np.array([x['cmd'] for x in r]), np.array(f), np.array([x['gain'] for x in r]), first(r)


def outside(x, a=25):
  return max(float(((x[0] - x[1]) * np.sign(x[1][0]))[a:].max()), 0.)


def falling(req, share, frames, start=0):
  return lambda k: req * (1. - (1. - share) * min(max(k - start, 0) / frames, 1.))


@pytest.mark.usefixtures("before_phase325")   # (Phase 325, later: a wheel held at the need starts its way back from there; as shipped in test_phase325.py)
@pytest.mark.parametrize("stops", [False, True])
@pytest.mark.parametrize("v", [16., 22., 27., 32., 38., 45., 52., 59.])
def test_the_wheel_unwinds_with_a_request_that_falls_back(v, stops):
  """a bend that ends: the wheel stands outside the request at most 2 deg, or 0.5 deg more than without the lift (below 20 km/h 1 deg:
  the request turns back while op still pulls the wheel out)"""
  for req, held, fall in ((-30., -41., (.5, 60)), (30., 33., (.5, 60, 40)), (41., 42., (.2, 60, 10)), (-50., -54., (.5, 30, 20))):
    run = lambda on: loop(on, v, req, held, stops, req_after=falling(req, *fall))   # noqa: E731, B023
    new, old = run(True), run(False)
    assert outside(new) <= max(outside(old) + (.5 if v >= 20. else 1.), 2.), (req, held, fall)


@pytest.mark.parametrize("stops", [False, True])
@pytest.mark.parametrize("v,req,held", [(22., -41., -42.), (32., -30., -41.), (45., 30., 41.)])
def test_a_settled_wheel_follows_a_slow_fall_and_stays_on_a_plateau(v, req, held, stops):
  w, r, _, _, lift = loop(True, v, req, held, stops, n=330, req_after=falling(req, .7, 60, 120))
  side = math.copysign(1., req); before = side * (r - w)[119]
  assert lift is not None and abs(before) < 4.
  assert (side * (r - w))[120:].max() <= 3. + max(before, 0.) and abs(w - r)[-50:].max() < 3.   # it neither falls inside nor lets the plateau go


@pytest.mark.parametrize("stops", [False, True])
@pytest.mark.parametrize("v,req,held", [(25., 50., 54.), (27., -41., -42.), (32., 30., 41.)])
def test_a_standing_request_is_held_without_a_swing(v, req, held, stops):
  w, r, _, _, lift = loop(True, v, req, held, stops)
  assert lift is not None and (np.sign(req) * (w - r))[25:].max() <= 1.5 and np.ptp(w[180:]) <= 3. and abs(w - r)[180:].max() < 6.


def test_a_blinker_does_not_carry_the_lead_across_straight():
  """the request turns to the other side under the blinker: that is another manoeuvre, the lead of this let-go ends"""
  seen = {}
  drive(True, 27., 40., 45., n=150, blinker=lambda k: k >= 20, req_after=lambda k: max(40. - max(k - 20, 0), -60.), lead_dist=15.,
        cb=lambda k, s: seen.__setitem__(k, (s.cc.lgl_keep, s.cc.lgl_req[-1] if s.cc.lgl_req else 0.)))
  assert seen[24][0] and not any(a for a, q in seen.values() if q < -P.LETGO_LIFT_CROSS_DEG - 2.)


def test_a_wheel_that_stays_outside_is_steered():
  """a camber or a resting hand holds the wheel outside: the gain gives way only as long as the lead of the falling request lasts"""
  r = drive(True, 32., -30., -41., n=260, wheel=lambda k: min(-41. + .5 * max(k, 0), -31.), req_after=falling(-30., .8, 40, 40), lead_dist=15.)
  g = [x['gain'] for x in r if x['k'] >= 0]
  assert first(r) is not None and min(g[45:80]) == 0. and min(g[130:]) > .3


@pytest.mark.usefixtures("before_phase325")   # (Phase 325, later: the let-go without a blinker has less force now; as shipped in test_phase325.py)
@pytest.mark.parametrize("stops", [False, True])
@pytest.mark.parametrize("v,req,held", [(18., 20., 24.), (27., -50., -54.), (32., -30., -41.), (38., 25., 30.), (45., 30., 43.)])
@pytest.mark.parametrize("falls", [False, True])
def test_a_blinker_never_adds_force(v, req, held, falls, stops):
  """the same let-go with and without a blinker that comes on after it: not more force with it, and the bend is kept"""
  kw = dict(n=220, req_after=falling(req, .5, 60)) if falls else dict(n=220)
  w0, r0, f0, _, _ = loop(True, v, req, held, stops, **kw)
  side = math.copysign(1., req)
  # (25 deg behind a hand at 30 deg: no latch, so no lift, only the lead; there the press floor, off under a blinker, holds the
  # other wheel out - as in the build before)
  for t in (12, 60) if held == 30. else (-60, 0, 5, 12, 60):
    for name in ('blinker', 'blinker_right', 'cc_lc_active'):
      w, r, f, _, _ = loop(True, v, req, held, stops, **{name: lambda k: k >= t}, **kw)   # noqa: B023
      a, b = np.abs(f0[max(t, 0) + 10:]), np.abs(f[max(t, 0) + 10:])
      assert b.max() <= a.max() + .2 and b.sum() <= a.sum() + 10., (t, name)
      away = name != 'cc_lc_active' and (name == 'blinker') == (req < 0.)
      assert (side * (r - w))[max(t, 0) + 50:].max() <= max((side * (r0 - w0))[max(t, 0) + 50:].max(), 0.) + (6. if away else 3.), (t, name)


def test_a_blinker_away_from_the_held_side_lowers_the_gain():
  same, away = (loop(True, 32., -30., -41., False, **{name: lambda k: k >= 50}) for name in ('blinker_right', 'blinker'))
  assert away[3][130:].max() <= P.LETGO_LIFT_AWAY_GAIN < same[3][130:].min()


@pytest.mark.parametrize("kw", [dict(blinker=True), dict(blinker_right=True), dict(cc_lc_active=True), dict(blinker=lambda k: k < -5)], ids=str)
def test_a_blinker_that_is_already_on_does_not_stop_the_lift(kw):
  """refused, the wheel fell out of the bend and met more force than the same let-go without a blinker"""
  seen = {}
  on = drive(True, cb=lambda k, s: seen.__setitem__(k, s.cc.lgl_away), **kw); plain, off = drive(True), drive(False, **kw)
  assert first(on) is not None and first(on) <= first(plain) + 1
  assert abs(on[REL + 50]['wheel']) > 1.3 * abs(off[REL + 50]['wheel'])
  if kw == dict(blinker=True):       # away from the held side: softer from the start
    assert seen[first(on)] == P.LETGO_LIFT_AWAY_GAIN


def test_a_blinker_over_a_running_lead_bounds_the_force():
  """the lead of a let-go without a lift may pull with 9 gain-deg when the blinker comes on: 6 from that frame on; without one the
  let-go of a lift goes on from 6 by the small step"""
  s = Sim()
  drive(True, n=60, cb=lambda k, x: k == 40 and s.__dict__.update(x.__dict__))
  c = s.cc
  for keep, most in ((True, 6.), (False, 6.1)):
    c.lgl_go, c.lgl_on, c.lgl_keep, c.lgl_force, c.lgl_yield, c.lgl_lead, c.lgl_aim, c.lgl_away = True, False, keep, None, None, 0., None, 1.
    assert most - .1 <= 9. * c._letgo_force(1., -9., True, 8., 0) <= most, keep


def swings(x, size):
  """how often x turns back by more than size"""
  n, up, hi, lo = 0, 0, x[0], x[0]
  for a in x:
    hi, lo = max(hi, a), min(lo, a)
    if up >= 0 and a < hi - size:
      n, up, lo = n + 1, -1, a
    elif up <= 0 and a > lo + size:
      n, up, hi = n + 1, 1, a
  return n


@pytest.mark.parametrize("stops", [False, True])
@pytest.mark.parametrize("v,req,held", [(26., -48., -50.), (22., 45., 47.)])
def test_a_request_that_comes_down_in_steps_does_not_make_the_wheel_hunt(v, req, held, stops):
  """a bend that goes on, the request falls 1.5 deg every 80 ms for 0.5 s, stands, falls and rises again (the planner's steps)"""
  path = np.r_[np.linspace(0., -9., 50), np.full(40, -9.), np.linspace(-9., -14., 40), np.linspace(-14., -6., 60), np.full(70, -6.)]
  side = math.copysign(1., req)
  step = lambda k: req if k < 0 else req + side * float(np.round(path[min(k // 8 * 8, 259)] / 1.5) * 1.5)   # noqa: E731
  w, r, f, g, lift = loop(True, v, req, held, stops, req_after=step)
  rate = np.diff(w[20:]) * 100.
  assert lift is not None and np.abs(w - r)[60:].max() < 10.
  assert swings(g[20:], .3) <= 8 and np.sqrt((np.diff(rate) ** 2).mean()) * 100. <= 450.


def test_the_force_does_not_come_back_as_the_wheel_crosses_straight():
  """a cut lead (a light touch, then a blinker) still points into the old bend while the request has passed straight: no pull"""
  for stops in (False, True):
    for bl in (60, 120):
      kw = dict(n=260, tq_after=lambda k: -140. if 20 <= k < 26 else 0., blinker=lambda k: 60 <= k < 60 + bl)   # noqa: B023
      for fall in (30, 50):
        w, r, f, _, _ = loop(True, 27., 40., 42., stops, req_after=falling(40., -.1, 60, fall), **kw)
        assert np.diff(np.abs(f))[35:].max() <= 1.2 and f[(r < 0.) & (w > r + 1.)].max(initial=0.) <= 1.5


def test_the_press_floor_keeps_the_led_angle():
  """within 1 s of the press the floor aimed at the request itself and held the bus angle there"""
  assert P.PRESS_FLOOR
  r = [x for x in drive(True, 34., -30., -41., req_after=falling(-30., .4, 70, 15), lead_dist=15.) if 45 <= x['k'] < 70]
  assert max(abs(x['bus']) - abs(x['cmd']) for x in r) < 0. and np.mean([abs(x['cmd']) - abs(x['bus']) for x in r]) > 1.


def test_the_aftermath_ends_half_a_second_after_the_last_hand_or_blinker():
  """not between two presses, nor under a resting hand or a blinker: the build before may still carry less gain then"""
  for kw in (dict(tq_after=lambda k: 130. if 20 < k < 640 else 0.), dict(blinker=lambda k: 20 < k < 640)):
    left = {}
    drive(True, n=720, cb=lambda k, s: left.__setitem__(k, (s.cc.lgl_win, s.cc.lgl_go, s.cc.lgl_away)), **kw)   # noqa: B023
    assert left[639][0] and left[680][0] and left[719] == (False, False, 1.)


def test_a_lateral_drop_keeps_the_aftermath():
  left = {}
  drive(True, n=60, lat_active=lambda k: not 20 <= k < 30, cb=lambda k, s: left.__setitem__(k, s.cc.ap_after_left))
  assert left[25] == left[29] == P.LETGO_LIFT_AFTER_FRAMES and left[40] == P.LETGO_LIFT_AFTER_FRAMES - 11
  drive(False, n=60, lat_active=lambda k: not 20 <= k < 30, cb=lambda k, s: left.__setitem__(k, s.cc.ap_after_left))
  assert not any(left.values())


@pytest.mark.parametrize("v,req,held", [(27., -50., -54.), (18., 20., 22.), (45., 25., 43.)])
def test_the_panda_accepts_every_frame(panda, v, req, held):   # noqa: F811
  for tq in (None, lambda k: 250. * (-1) ** (k // 2) if 15 <= k < 24 else 0., lambda k: 400. if k > 30 else 0.):
    rows = drive(True, v, req, held, pnd=panda, tq_after=tq, lead_dist=15.)
    assert first(rows) is not None and not any(r['rej'] for r in rows)


def test_clones_run_without_the_lift():
  got = []
  def cb(k, s):
    if k == 20:
      sh = s.cc._p145_clone('dry')
      got.append((s.cc.lgl_on, sh.lgl_on, sh.lgl_win))
  drive(True, cb=cb)
  assert got == [(True, False, False)]


def test_every_register_is_left_out_of_the_clone_comparison():
  got = set()
  drive(True, tq_after=lambda k: 200. if 15 <= k < 20 else 0., cb=lambda k, s: got.update(a for a in vars(s.cc) if a.startswith('lgl_')))
  assert got <= ccmod._P264_LGL and {a for a in vars(ccmod.CarController) if a.startswith('lgl_')} == ccmod._P264_LGL


def test_letgo_measure():
  n = 400
  d = {k: np.zeros(n) for k in tool.COLS}
  d['T'] = np.arange(n) / 100.; d['v'][:] = 27.; d['cc_used'][:] = -40.
  d['ang'] = np.where(np.arange(n) < 100, -50., np.maximum(-50. * np.exp(-.035 * (np.arange(n) - 100)), -50.))
  for k in ('lat', 'pressed', 'lb', 'rb'):
    d[k] = np.zeros(n, bool)
  d['lat'][:] = True; d['pressed'][50:100] = True
  d['lat_reason'][50:140] = 5
  q, = tool.let_goes(d)
  assert q['kept'] == pytest.approx(math.exp(-.035 * 50)) and q['dist'] == pytest.approx(40. - 50. * math.exp(-1.75))
  assert q['force_ms'] is None and q['latched_ms'] >= 300
  d['tx_step_active'][109:] = 2; d['tx_step_gain'][109:] = .5; d['tx_step_angle'] = d['ang'] - 4.
  assert tool.let_goes(d)[0]['force_ms'] == 90
  d['lb'][120] = True
  assert tool.let_goes(d) == [] and tool.summary([]) == dict(n=0)
