"""Phase 213 (report 238): the gain cut of the MDPS zero-offset shift reaches the message only through hard frames
(values.py MDPS_ZERO_CUT_HARD_ONLY / MDPS_ZERO_CUT_HARD_NM, carcontroller._zero_cut_hard_only).

The shift's hand test (Phase 155 / 158: raw |torque| >= 60 Nm for 5 frames, no press flag needed) is met by a road
ripple with nobody on the wheel. With a learned offset of several 0.1 deg the shift it does not allow cannot leave the
bus in one frame (the panda window is one 0.1 step a frame from 91 km/h), and the message gain went to 0 and climbed
back at 0.04 a frame: steering force lost at speed with nobody on the wheel (road f8, offset -0.67 deg: 1126.10 s at
101 km/h, a ripple of +65..+92 Nm, gain 1.000 -> 0.000). The step is one more lift after the Phase 184 lift: everything
before it runs as with the switch off (state and bus angle in every frame); a hard frame - EPS flag, driver_pressed, raw
|torque| >= MDPS_ZERO_CUT_HARD_NM, no STEERING_ANGLE_2 - sends that build's message, every other frame the gain the
message would have if only hard frames (and the catch-up step, the hold freeze, rain) had lowered it.

Shipped ON by the owner's decision of 12-24 ("switch 213 on and ship it"; the same evening: "with a light hand resting
on the wheel the car should hold more, not less"). That decision replaced the Phase 155 review rule 'every frame from
a raw torque of 60 Nm, strict or not, never meets more gain x |bus - wheel| than the wire without the shift' for
frames below MDPS_ZERO_CUT_HARD_NM with no press flag: while the shift leaves the bus (at most |shift| / 0.1 deg
frames) such a frame meets the controller's own gain (test_light_hand_... states what a hand meets). The older tests
that pin the replaced rule on frames that are not strict, or a digest of a build that kept it, ask for the fixture
_before_phase213 (conftest.py). Rule 1 on strict frames is not replaced: test_strict_frames_... and
test_rule_1_on_strict_frames_... hold it with the switch on. The kill MDPS_ZERO_CUT_HARD_ONLY = False is the build
before exactly (BASE_DIGEST below was made by running _trace() on d4dce69ec9, which does not have the constant)."""
import contextlib
import hashlib
import inspect
import itertools
import os

import numpy as np
import pytest

from phase_tests.harness import PRESS_DEBOUNCE_FRAMES, PRESS_THRESHOLD_NM, Sim
from phase_tests.test_phase205 import CUTS, SEEDS, _before_phase203, _inputs, _q, _stages, tap  # noqa: F401 (fixtures)
from opendbc.car.hyundai import carcontroller as ccmod
from opendbc.car.hyundai.values import CarControllerParams as P

KPH = 1 / 3.6
ROOT = os.path.normpath(os.path.join(os.path.dirname(__file__), ".."))
# sha256 of _trace() on the build before (d4dce69ec9: no MDPS_ZERO_CUT_HARD_ONLY): the kill reproduces it
BASE_DIGEST = "fa402c92c03502eb3ed00605e3df342cead0fabad9daf7db35b08db70d8e0e59"
KILL = dict(MDPS_ZERO_CUT_HARD_ONLY=False)
SETTLE = 500   # frames before the event: the shift has reached the learned offset
UP = 0.04      # the climb back of the build before (ACIGAIN_RATE_UP_CAP_V[0])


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


def run(tq, wheel=None, v=100.0, c=-0.7, cmd=None, lat=None, wiper=False, sim=None, **kw):
  """per frame dict: act, bus (angle), g (message gain, 0 passive), k (the shift on the bus, 0.1 deg steps), own (the
  gain entering the post-steps), strict (EPS flag, driver_pressed, raw |torque| >= 120), tq, wheel, s2, msgs, lift
  (the step lifted the gain); the last one also has state (the controller's attributes). c: the learned offset (deg);
  STEERING_ANGLE_2 = wheel + c, as on the road. The press flag is the car's: |torque| above the press threshold for
  the debounce."""
  out = []
  kw.setdefault('MDPS_ZERO_CUT_HARD_ONLY', True)   # the step on, unless the caller holds it off (KILL)
  with cfg(**kw):
    s = sim or Sim()
    pr = 0
    for i in range(len(tq)):
      t = float(tq[i])
      pr = pr + 1 if abs(t) > PRESS_THRESHOLD_NM else 0
      w = float(wheel[i]) if wheel is not None else 0.0
      s.step(v=v * KPH, tq=t, wheel=w, cmd=float(cmd[i]) if cmd is not None else 0.0, mdps_angle_2=w + c,
             lat_active=bool(lat[i]) if lat is not None else True, cruise_enabled=True, lane_prob_min=1.0,
             pressed=pr >= PRESS_DEBOUNCE_FRAMES, wiper=wiper, wiper_mode=(2 if wiper else None), mdps_zero_fast=(c, c, 30))
      m, cc = s.lkas_alt(), s.cc
      act = int(m['LKAS_ANGLE_ACTIVE']) == 2
      out.append(dict(act=act, bus=float(m['ADAS_StrAnglReqVal']), g=float(m['ADAS_ACIAnglTqRedcGainVal']) if act else 0.0,
                      k=int(cc.mzc_bus_c), own=(cc.gain_log[0] & 255) * 0.004, lift=bool(getattr(cc, 'mzc_hard_lift', False)),
                      strict=pr >= PRESS_DEBOUNCE_FRAMES or bool(cc.driver_pressed) or abs(t) >= P.FAST_RETURN_NM,
                      tq=t, wheel=w, s2=w + c, msgs=repr(s.last_msgs), bits=int(cc.gain_log[1])))
    out[-1]['state'] = {a: repr(b) for a, b in sorted(vars(s.cc).items())
                        if isinstance(b, (int, float, bool, str, type(None), tuple, list))}
  return out


def ripple(amps, at=SETTLE, n=SETTLE + 300):
  tq = np.zeros(n)
  tq[at:at + len(amps)] = amps
  return tq


F8 = (79.0, 84.0, 65.0, 66.0, 78.0, 92.0, 83.0, 50.0, 16.0, 7.0)   # the road ripple's shape (Nm a frame, no press flag)


def _force(r):
  return max(r['g'] * abs(r['bus'] - r['wheel']), r['g'] * abs(r['bus'] - r['s2']))


def _trace(**kw):
  """ripples and hands over a large offset, a small one and a release: every message of every frame and the
  controller's attributes at the end of each drive"""
  h = hashlib.sha256()
  rng = np.random.default_rng(213)
  for c, v in ((-0.7, 100.0), (0.7, 60.0), (-1.0, 110.0), (0.1, 80.0)):
    n = SETTLE + 700
    tq = np.zeros(n)
    k = SETTLE
    while k < n - 40:
      ln = int(rng.integers(3, 30))
      tq[k:k + ln] = rng.choice((-1, 1)) * rng.choice((62.0, 80.0, 100.0, 116.0, 125.0, 180.0, 300.0, 420.0))
      k += ln + int(rng.integers(5, 70))
    wheel = np.round(np.cumsum(tq) / 4000.0 % 1.5, 1)
    lat = np.ones(n, bool)
    lat[SETTLE + 400:SETTLE + 420] = False
    o = run(tq, wheel=wheel, v=v, c=c, lat=lat, **kw)
    for r in o:
      h.update(r['msgs'].encode())
    h.update(repr(o[-1]['state']).encode())
  return h.hexdigest()


def test_constants():
  assert P.MDPS_ZERO_CUT_HARD_ONLY is True         # shipped on: the owner's decision of 12-24 (report 238)
  assert P.MDPS_ZERO_CUT_HARD_NM == 115.0
  # every strict frame (raw >= FAST_RETURN_NM) is a hard frame, and so is every hard frame of the catch-up step
  assert P.MDPS_ZERO_COMP_HAND_NM <= P.MDPS_ZERO_CUT_HARD_NM <= P.CMD_CATCHUP_HARD_NM < P.FAST_RETURN_NM
  # the step it lifts and the lift before it are untouched
  assert (P.MDPS_ZERO_COMP, P.MDPS_ZERO_COMP_HAND_NM, P.MDPS_ZERO_COMP_PREFADE_NM, P.MDPS_ZERO_COMP_HAND_DEBOUNCE) == (True, 60.0, 60.0, 5)
  assert (P.POST_STEP_CUT_RISE, P.POST_STEP_CUT_QUIET_FRAMES) == (1.0, 3)


@pytest.mark.usefixtures("before_phase319")   # (Phase 319, later: digests of an earlier build over drives with sudden grabs)
@pytest.mark.usefixtures("before_phase264")   # (Phase 264, later: digests of earlier builds over drives with a let-go below 60 km/h)
@pytest.mark.usefixtures("before_phase217")   # (Phase 217, later: the press floor held off - a digest / exact compare with an earlier build)
@pytest.mark.usefixtures("before_phase214")   # (Phase 214, later: the digest covers every attribute of the controller; its log adds hand_log)
def test_kill_is_the_build_before():
  assert _trace(**KILL) == BASE_DIGEST
  assert _trace(MDPS_ZERO_CUT_HARD_ONLY=P.MDPS_ZERO_CUT_HARD_ONLY) != BASE_DIGEST   # as shipped: the step acts
  assert _trace() != BASE_DIGEST
  o = run(ripple(F8), **KILL)
  assert not any(a.startswith('mzc_hard') for a in o[-1]['state'])   # the kill makes no state
  assert not any(r['lift'] for r in o)


def test_hod_is_not_read():
  src = inspect.getsource(ccmod.CarController._zero_cut_hard_only)
  assert 'hod' not in src.lower()


def test_road_ripple_at_101_kph_keeps_the_gain():
  """the f8 1126.10 s geometry: offset -0.7 deg, the wire on STEERING_ANGLE_2, a ripple of 65-92 Nm for 7 frames. The
  build before counts the 5th frame as a hand, cannot take the shift off in one frame and sends gain 0; the bus angle
  is the same with the switch on, the gain is the controller's own."""
  tq = ripple(F8)
  a, b = run(tq, v=101.0, **KILL), run(tq, v=101.0)
  ev = range(SETTLE, SETTLE + 40)
  assert a[SETTLE - 1]['k'] == -7 and a[SETTLE - 1]['g'] == a[SETTLE - 1]['own'] > 0.85
  assert [a[i]['g'] for i in range(SETTLE, SETTLE + 4)] == [a[SETTLE]['own']] * 4          # Phase 158: not counted yet
  assert [a[i]['g'] for i in range(SETTLE + 4, SETTLE + 7)] == [0.0, 0.0, 0.0]              # the cut of the build before
  assert a[SETTLE + 7]['g'] == pytest.approx(UP) and a[SETTLE + 8]['g'] == pytest.approx(2 * UP)   # its climb back
  assert [a[i]['k'] for i in range(SETTLE + 3, SETTLE + 8)] == [-7, -6, -5, -4, -4]         # one step a frame, the window
  for i in ev:
    assert b[i]['bus'] == a[i]['bus'] and b[i]['k'] == a[i]['k'] and b[i]['act'] and b[i]['own'] == a[i]['own']
    assert b[i]['g'] == b[i]['own']                                                        # no cut reaches the message
    assert b[i]['g'] >= a[i]['g']
  assert sum(b[i]['lift'] for i in ev) == sum(b[i]['g'] > a[i]['g'] for i in ev) == 5
  # the Phase 205 record: the cause bit of the shift stays and the lift shows as a lift (GC_LIFT)
  assert all(b[i]['bits'] & ccmod.GC_ZERO and b[i]['bits'] & ccmod.GC_LIFT for i in ev if b[i]['lift'])
  assert not any(a[i]['bits'] & ccmod.GC_LIFT for i in range(SETTLE, SETTLE + 7))


@pytest.mark.parametrize("c", (-0.7, 0.7, -1.0))
@pytest.mark.parametrize("v", (60.0, 80.0, 100.0, 110.0))
def test_ripples_never_lower_the_gain(c, v):
  """road ripples of 60-110 Nm (no press flag) over a large offset: the message gain is the controller's own in every
  frame (it falls by 0); the build before falls to 0 from 80 km/h."""
  rng = np.random.default_rng(int(abs(c) * 10 + v))
  n = SETTLE + 500
  tq = np.zeros(n)
  k = SETTLE + 10
  while k < n - 20:
    ln = int(rng.integers(5, 13))
    tq[k:k + ln] = rng.choice((-1, 1)) * rng.uniform(60.0, 110.0, ln)
    k += ln + int(rng.integers(8, 60))
  a, b = run(tq, v=v, c=c, **KILL), run(tq, v=v, c=c)
  assert a[SETTLE]['k'] == int(round(c * 10))
  assert min(r['g'] - r['own'] for r in a[SETTLE:]) < -0.7                  # the defect is in this drive
  assert all(r['g'] == r['own'] and r['act'] for r in b[SETTLE:])
  assert all(x['bus'] == y['bus'] and x['k'] == y['k'] for x, y in zip(a, b))


def _hand(tqa, sg, move, v, c, n=300, at=30, hold=150):
  tq = np.zeros(SETTLE + n)
  tq[SETTLE + at:SETTLE + at + hold] = sg * tqa
  wheel = np.zeros(SETTLE + n)
  wheel[SETTLE + at:] = np.round(move * np.clip(np.arange(n - at) / 30.0, 0.0, 1.0), 1)
  return tq, wheel


@pytest.mark.parametrize("c,v", ((-0.7, 100.0), (0.7, 60.0), (-1.0, 110.0), (-0.7, 80.0)))
def test_hard_frames_send_the_message_of_the_build_before(c, v):
  """hands of 60-400 Nm to either side, the wheel moved or not: on every strict frame (and every frame from
  MDPS_ZERO_CUT_HARD_NM) the message is the kill's, byte for byte; the bus angle and the shift in every frame"""
  strict = hard = 0
  for tqa, sg, move in itertools.product((60.0, 85.0, 114.0, 115.0, 120.0, 200.0, 400.0), (-1, 1), (-1.5, 0.0, 0.5)):
    tq, wheel = _hand(tqa, sg, move, v, c)
    a, b = run(tq, wheel=wheel, v=v, c=c, **KILL), run(tq, wheel=wheel, v=v, c=c)
    for x, y in zip(a, b):
      assert x['bus'] == y['bus'] and x['k'] == y['k'] and x['act'] == y['act'] and x['own'] == y['own']
      assert y['g'] >= x['g'] - 1e-9
      if x['strict'] or abs(x['tq']) >= P.MDPS_ZERO_CUT_HARD_NM:
        assert x['msgs'] == y['msgs'], (tqa, sg, move)
        hard += 1
        strict += bool(x['strict'])
  assert strict > 2000 and hard > strict


def test_light_hand_meets_the_full_gain_while_the_shift_leaves():
  """the stated cost: a hand of 85 Nm (no press flag) the shift works against, offset -0.7 deg at 100 km/h. The build
  before sends gain 0 for the frames the window needs and climbs 0.04 a frame; with the switch on the gain stays and
  the bus stands beyond the wire by the shift still on it - at most 0.3 deg x gain more than the build without the
  shift (the shift is -7 steps when the hand is counted, -3 on its first frame... one step a frame), gone with the
  shift."""
  tq, wheel = _hand(85.0, 1, 0.0, 100.0, -0.7)
  a, b, z = run(tq, wheel=wheel, **KILL), run(tq, wheel=wheel), run(tq, wheel=wheel, MDPS_ZERO_COMP=False)
  i0 = SETTLE + 30
  more = [i for i in range(i0, len(a)) if _force(b[i]) > _force(a[i]) + 1e-9]
  assert more and more[0] == i0 + 4 and more[-1] < i0 + 40          # from the frame the hand is counted, under 0.4 s
  left = [i for i in more if b[i]['k'] != 0]
  assert 1 <= len(left) <= 7                                        # the frames the window needs for 0.7 deg
  for i in more:
    assert b[i]['g'] == b[i]['own'] == z[i]['g']                    # the gain of the build without the shift, no more
    assert _force(b[i]) <= _force(z[i]) + abs(b[i]['k']) * 0.1 * b[i]['g'] + 1e-9
  assert all(_force(b[i]) <= _force(z[i]) + 1e-9 for i in more if b[i]['k'] == 0)
  assert [a[i]['g'] for i in left] == [0.0] * len(left)             # what the build before sent on those frames


def test_strict_cut_and_its_climb_are_kept():
  """a strict hand over the shift (150 Nm for 3 frames, then 80 Nm with no flag): the cut on the strict frames is the
  build before's, and after them the gain does not jump back - it climbs 0.04 a frame from the gain of the last hard
  frame (the build before cuts once more, to 0, when it counts the 80 Nm as a hand while the shift is still leaving)"""
  n = SETTLE + 200
  tq = np.zeros(n)
  tq[SETTLE:SETTLE + 3] = 150.0
  tq[SETTLE + 3:SETTLE + 40] = 80.0
  a, b = run(tq, **KILL), run(tq)
  assert all(a[i]['strict'] and a[i]['g'] == 0.0 and a[i]['msgs'] == b[i]['msgs'] for i in range(SETTLE, SETTLE + 3))
  assert a[SETTLE + 4]['g'] == 0.0 and a[SETTLE + 4]['k'] != 0                 # the build before's second cut
  climb = [b[i]['g'] for i in range(SETTLE + 2, SETTLE + 12)]
  assert climb == pytest.approx([UP * i for i in range(10)])
  assert all(x['bus'] == y['bus'] and y['g'] >= x['g'] - 1e-9 and y['g'] <= y['own'] + 1e-9 for x, y in zip(a, b))


def _drive(seed, c, v, n=2600):
  """a fuzzed drive over a learned offset: torque blocks of 62-420 Nm to either side (press flags from the harness
  rule), a wheel that wanders and gives way to the hand, a request that swings, one stretch with lateral off"""
  rng = np.random.default_rng(seed)
  n += SETTLE
  tq = np.zeros(n)
  k = SETTLE
  while k < n - 80:
    ln = int(rng.integers(3, 70))
    tq[k:k + ln] = rng.choice((-1, 1)) * rng.choice((62.0, 75.0, 90.0, 105.0, 114.0, 116.0, 119.0, 125.0, 180.0, 300.0, 420.0))
    k += ln + int(rng.integers(4, 120))
  i = np.arange(n)
  wheel = np.round(1.2 * np.sin(i / rng.uniform(150, 400)) + np.cumsum(tq) / 9000.0 % 0.8, 1)
  cmd = 1.5 * np.sin(i / rng.uniform(120, 350)) + rng.uniform(-0.5, 0.5)
  lat = np.ones(n, bool)
  lat[SETTLE + 1200:SETTLE + 1240] = False
  return dict(tq=tq, wheel=wheel, cmd=cmd, lat=lat, v=v, c=c)


@pytest.mark.usefixtures("before_phase217")   # (Phase 217, later: the press floor held off - a digest / exact compare with an earlier build)
@pytest.mark.parametrize("c", (-0.7, 0.7, -1.0))
@pytest.mark.parametrize("seed,v", ((1, 60.0), (2, 100.0), (3, 110.0)))
def test_strict_frames_never_above_the_kill_light_frames_never_below(c, seed, v):
  """the rule as shipped, against the kill, on fuzzed drives with zero offsets of +-0.7 and -1.0 deg. Strict frames
  (EPS flag, driver_pressed, raw |torque| >= FAST_RETURN_NM): the message gain and gain x |bus - wheel| in both angle
  frames are never above the kill build's - rule 1 is the build before's. Light-hand frames (raw 60 to under
  MDPS_ZERO_CUT_HARD_NM, no flag, no driver_pressed): the message gain is never below the kill build's - the car holds
  more, not less. The bus angle and the shift are the kill's in every frame, the controller's state at the end too."""
  d = _drive(seed + int(abs(c) * 10) * (2 if c > 0 else 1), c, v)
  a, b = run(**d, **KILL), run(**d)
  strict = light = more = 0
  for i, (x, y) in enumerate(zip(a, b)):
    assert x['bus'] == y['bus'] and x['k'] == y['k'] and x['act'] == y['act'], i
    t = abs(x['tq'])
    if x['strict'] or y['strict']:
      strict += 1
      assert y['g'] <= x['g'] + 1e-9, i
      for w in ('wheel', 's2'):
        assert y['g'] * abs(y['bus'] - y[w]) <= x['g'] * abs(x['bus'] - x[w]) + 1e-9, (i, w)
    elif P.MDPS_ZERO_COMP_HAND_NM <= t < P.MDPS_ZERO_CUT_HARD_NM:
      light += 1
      more += y['g'] > x['g'] + 1e-9
      assert y['g'] >= x['g'] - 1e-9, i
  assert strict > 150 and light > 150 and more >= 5, (strict, light, more)   # the drive has both, and the step acts in it
  # every attribute of the controller at the end of the drive is the kill's, but for the step's own two
  assert {k: v for k, v in b[-1]['state'].items() if not k.startswith('mzc_hard')} == a[-1]['state']


@pytest.mark.usefixtures("before_phase217")   # (Phase 217, later: the press floor held off - the rule this test pins: under a press no more gain, force or bus motion than the build before)
@pytest.mark.parametrize("seed", [1, 2, 3, 4])
@pytest.mark.parametrize("db", [0, None])
def test_rule_1_on_strict_frames_is_the_wire_without_the_shift(seed, db):
  """the strict frames of the two fuzz tests that ask for _before_phase213 (test_phase155.test_fuzz_strict_frames with
  the Phase 158 kill, test_phase158.test_fuzz_strict_and_counted_hand_frames as shipped), here with the switch on: on
  a raw torque of FAST_RETURN_NM or more (every EPS flag frame of these drives is one) the gain, the gap and gain x
  gap in both angle frames are never above the wire without the shift. What the owner's decision replaced is the same
  statement for 60 Nm to under MDPS_ZERO_CUT_HARD_NM with no flag; those frames are not read here."""
  import phase_tests.test_phase155 as t
  b = [0.8, -0.6, 1.2, 0.3][seed - 1]
  sc = t.fuzz(seed, b=b)
  kw = dict(MDPS_ZERO_CUT_HARD_ONLY=True, PULL_AWAY_CUT=False)   # (Phase 203 held off as in the two tests: two builds, two angles)
  if db is not None:
    kw['MDPS_ZERO_COMP_HAND_DEBOUNCE'] = db
  with cfg(**kw):
    ref = t.run(sc, b=b, on=False)
    new = t.run(sc, b=b)
  n = 0
  for k in range(1, len(sc['tq'])):
    if new[k][0] != 2 or ref[k][0] != 2 or abs(sc['tq'][k]) < P.FAST_RETURN_NM:
      continue
    n += 1
    assert t._gap_ok(new, ref, sc['wheel'][k], sc['wheel'][k] + b, k), k
  assert n > 50


OWN_LIFTS = []


@pytest.mark.usefixtures("before_phase325")   # (Phase 325, later: reads the message gain as the chain's last gain)
@pytest.mark.usefixtures("before_phase217")   # (Phase 217, later: the press floor held off - the gain record's 'sent' read as the chain's last gain)
@pytest.mark.usefixtures("_before_phase203")
# (Phase 264, later: with its let-goes the last drive no longer reaches the zero-offset cut that n_cut asks for; the others run with it)
@pytest.mark.usefixtures("before_phase319")   # (Phase 319, later: reads the message gain as the chain's last gain)
@pytest.mark.parametrize("seed", SEEDS)
def test_the_gain_record_with_the_step_on(tap, seed, request):
  """test_phase205.test_the_stages_are_the_gains_of_the_chain_and_every_cut_has_its_bit, which asks for
  _before_phase213 because it pins GC_LIFT to the Phase 184 lift alone, here as shipped: the same drives, the same
  statements line for line (the four stages are the gains of the chain, every cut has its bit and no bit stands without
  its cut), and the lift bit is the Phase 184 lift's or this step's"""
  if seed == SEEDS[-1]:
    request.getfixturevalue("before_phase264")
  s = Sim()
  seen = 0
  n_cut = {"zero": 0, "last": 0, "lift": 0, "p107": 0, "counts": 0}
  for k in range(4000):
    tap.clear()
    s.step(**_inputs(k, seed))
    cc, m = s.cc, s.lkas_alt()
    own, shift, last, sent = _stages(cc)
    why = cc.gain_log[1]
    # the four places, from the calls themselves and from the message
    assert (own, shift, last) == (_q(tap["own"]), _q(tap["shift"]), _q(tap["last"])), k
    act = m["LKAS_ANGLE_ACTIVE"] == 2
    assert sent == (_q(m["ADAS_ACIAnglTqRedcGainVal"]) if act else 0), k
    # Phase 204: the count-form freeze's cap is the last min, after the last step - where it binds (bit 15) the gain sent
    # is that cap and stands under the last step's output, else the gain sent is the last step's output
    held = bool(why & ccmod.GC_HOLD_COUNTS)
    assert held == bool(cc.hcc_bound) and (not held or P.HOLD_CLIMB_COUNTS), k
    if held:
      assert tap["last_out"] > cc.hcc_cap + 1e-9 and sent == (_q(cc.hcc_cap) if act else 0), k
      n_cut["counts"] += 1
    else:
      assert sent == (_q(tap["last_out"]) if act else 0), k
      assert cc.hcc_cap is None or tap["last_out"] is None or tap["last_out"] <= cc.hcc_cap + 1e-9, k
    if act and sent < last:                                      # a fall to the gain sent: the last step's or the cap's
      assert why & (ccmod.GC_LAST_LOW | ccmod.GC_HOLD_COUNTS), k
    assert tap["last_in"] == tap["last"]                         # (the share step leaves the gain to the last step)
    # every change between two places has its bit, and no cut bit without one
    if shift < own:
      assert why & (ccmod.GC_ZERO | ccmod.GC_CATCHUP), k
      n_cut["zero"] += 1
    if not (cc.mzc_gain_cap is not None or cc.cc_lag):
      assert shift == own and not why & (ccmod.GC_ZERO | ccmod.GC_CATCHUP), k
    # ... each of the two steps by itself, and the lane share's bit both ways
    assert bool(why & ccmod.GC_ZERO) == (cc.mzc_gain_cap is not None) and bool(why & ccmod.GC_CATCHUP) == bool(cc.cc_lag), k
    assert bool(why & ccmod.GC_SHARE) == (cc.la_gain_cap is not None or bool(cc.la_lag and cc.pto_lag)), k
    if last > shift:
      assert why & (ccmod.GC_LIFT | ccmod.GC_KEEP), k
      n_cut["lift"] += 1
    assert last >= shift, k
    low = tap["last_out"] is not None and tap["last"] is not None and tap["last_out"] < tap["last"] - 1e-9
    assert bool(why & ccmod.GC_LAST_LOW) == low, k
    if low:
      n_cut["last"] += 1
      # the reason is what the force rule itself says of the angle sent against the message before both steps
      s2 = round((_inputs(k, seed)["wheel"] + 0.2) * 10.0) * 0.1
      g = ccmod.CarController._cc_force_gain(1.0, tap["bus_in"], tap["bus_out"], _inputs(k, seed)["wheel"], s2, True, True)
      assert bool(why & CUTS) == (g < 1.0), k
      assert g == 0.0 or not why & (ccmod.GC_LAST_ACROSS | ccmod.GC_LAST_COUNT), k
    else:
      assert not why & CUTS, k
    if why & ccmod.GC_SHARE:
      assert low or cc.la_gain_cap is not None, k
    assert bool(why & ccmod.GC_P107) == (cc.wire_gain_cap is not None), k
    n_cut["p107"] += bool(why & ccmod.GC_P107)
    assert bool(why & ccmod.GC_FR_AFTER) == bool(cc.fr_after) and bool(why & ccmod.HB_FREEZE_ON) == bool(cc.hcf_on), k
    assert bool(why & ccmod.GC_ENVELOPE) == bool(cc.txl_passive), k
    # the lift bit: the Phase 184 lift's or this step's (the one line that is not the Phase 205 test's)
    assert bool(why & ccmod.GC_LIFT) == bool(cc.pcr_lifted or cc.mzc_hard_lift), k
    n_cut["own"] = n_cut.get("own", 0) + bool(cc.mzc_hard_lift)
    assert 0 <= why < 1 << 16
    seen |= why
  # the drives reach the laws they are meant to show
  assert n_cut["zero"] > 0 and n_cut["p107"] > 0 and seen & ccmod.GC_FR_AFTER, (n_cut, bin(seen))
  OWN_LIFTS.append(n_cut.get("own", 0))


def test_the_gain_record_drives_have_lifts_of_the_step():
  if len(OWN_LIFTS) < len(SEEDS):
    pytest.skip("needs the four drives of test_the_gain_record_with_the_step_on in the same run")
  assert sum(OWN_LIFTS) > 0, OWN_LIFTS


class _U:
  """the step alone on a controller"""
  def __init__(self):
    self.cc = Sim().cc
    self.cc.cc_lag = False

  def __call__(self, g, free=1.0, active=True, grip=False, tq=80.0, s2=True):
    return self.cc._zero_cut_hard_only(g, free, active, grip, tq, s2)


def test_unit_rule():
  u = _U()
  assert u(0.0) == 1.0 and u.cc.mzc_hard_lift and u.cc.mzc_hard_lim is None       # a frame that is not hard: the free gain
  assert u(0.2, free=0.9, tq=0.0) == 0.9
  assert u(0.9, free=0.9) == 0.9 and not u.cc.mzc_hard_lift                      # nothing lowered: nothing lifted
  assert u(1.0, free=0.8) == 1.0 and not u.cc.mzc_hard_lift                      # never below the gain it received
  for kw in (dict(grip=True), dict(tq=115.0), dict(tq=400.0), dict(s2=False)):   # hard frames: unchanged, recorded
    u = _U()
    assert u(0.1, **kw) == 0.1 and not u.cc.mzc_hard_lift and u.cc.mzc_hard_lim == 0.1
    assert u(0.0, tq=114.9) == pytest.approx(0.14)                               # then the 0.04 climb from that gain
    assert u(0.0, tq=0.0) == pytest.approx(0.18) and u.cc.mzc_hard_lift
    assert u(0.5, tq=0.0) == 0.5 and not u.cc.mzc_hard_lift                      # the build's own climb is ahead: kept
    assert u(0.0, free=0.52) == 0.52 and u.cc.mzc_hard_lim is None               # never above the free gain


def test_unit_frames_that_keep_the_message():
  u = _U()
  u.cc.cc_lag = True                           # the catch-up step lowered the gain itself
  assert u(0.3) == 0.3 and u.cc.mzc_hard_lim == 0.3
  u.cc.cc_lag = False
  assert u(0.0) == pytest.approx(0.34)
  u = _U()
  u.cc.hcf_on = True                           # hold freeze
  assert u(0.3) == 0.3
  u.cc.hcf_on = False
  u.cc.rain_active = True                      # rain
  assert u(0.3) == 0.3
  u.cc.rain_active = False
  u.cc.rain_lim_rate = 0.01
  assert u(0.3) == 0.3
  u.cc.rain_lim_rate = None
  assert u(0.3) == pytest.approx(0.34)
  assert u(None) is None and u.cc.mzc_hard_lim is None          # no gain / passive: reset
  u(0.1, grip=True)
  assert u(0.1, active=False) == 0.1 and u.cc.mzc_hard_lim is None
  u(0.1, grip=True)
  u.cc.p145_kind = 'x'                         # a clone does not run it
  assert u(0.0) == 0.0 and u.cc.mzc_hard_lim == 0.1


def test_state_resets_on_a_passive_frame():
  n = SETTLE + 60
  tq = np.zeros(n)
  tq[SETTLE:SETTLE + 3] = 150.0                # a strict cut: the step records its gain
  lat = np.ones(n, bool)
  lat[SETTLE + 3:] = False
  s = Sim()
  o = run(tq[:SETTLE + 3], sim=s)
  assert o[-1]['g'] < o[-1]['own'] and s.cc.mzc_hard_lim == pytest.approx(o[-1]['g'])
  run(tq[SETTLE + 3:], lat=lat[SETTLE + 3:], sim=s)
  assert s.cc.mzc_hard_lim is None and s.cc.mzc_hard_lift is False


def test_rain_keeps_the_build_before():
  tq = ripple(F8)
  a, b = run(tq, wiper=True, **KILL), run(tq, wiper=True)
  assert [r['msgs'] for r in a] == [r['msgs'] for r in b]


def test_docs():
  def src(rel):
    with open(os.path.join(ROOT, rel), encoding='utf-8') as f:
      return f.read()
  rules = src("tools/i6nv3_bench/STEERING_RULES.md")
  assert "`MDPS_ZERO_CUT_HARD_ONLY = True` (출하 값)" in rules and "`MDPS_ZERO_CUT_HARD_ONLY = False`" in rules and "`MDPS_ZERO_CUT_HARD_NM`" in rules and "Phase 213" in rules
  log = src("CHANGELOG.md")
  assert "Phase 213" in log[:log.index("Phase 212")]
  assert "## §238 " in src("tools/i6nv3_bench/ROUTE8_REPORT.md")
