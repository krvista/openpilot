"""Phases 182 / 183 / 184 together (one build): the order of the steps on the message, the fast climb back (Phase 184)
after a gain cut of the avoidance add (Phase 183) or of the pre-turn removal (Phase 182), and the owner's rule 1 with
both angle steps on the bus at once - against the build with the three switches off (6629c4257b)."""
import inspect
import types

import numpy as np
import pytest

from opendbc.car.hyundai import carcontroller as ccmod
from opendbc.car.hyundai.values import CarControllerParams as P
from opendbc.car.lateral import get_max_angle_delta_vm
from phase_tests import test_invariants as inv
from phase_tests.harness import PRESS_DEBOUNCE_FRAMES, Sim
from phase_tests.test_phase75 import panda   # noqa: F401 - the temp-dir build of the panda safety code
from phase_tests.test_phase182 import cfg, entry

KPH = 1 / 3.6
OFF = dict(CORNER_PRETURN_OFF_WIRE=False, LANE_AVOID_RELEASE_OFF_WIRE=False, POST_STEP_CUT_RISE=0.0)
Q = P.POST_STEP_CUT_QUIET_FRAMES


@pytest.fixture
def _before_phase201():
  """the amounts pinned by the tests that ask for this fixture are those of the build before Phase 201 (the limit on how
  far the avoidance add leads the wheel, which keeps part of it off the bus while the wheel stands, as it does in these
  rigs; a gain cut such a test waits for no longer comes): held off for those tests only, every other test of the file
  runs as shipped; its own tests are in test_phase201.py"""
  saved = P.POST_STEP_BEYOND_LIMIT
  P.POST_STEP_BEYOND_LIMIT = False
  yield
  P.POST_STEP_BEYOND_LIMIT = saved


@pytest.fixture
def _before_phase201_add(request):
  """_before_phase201 for the cases with the avoidance add on the bus (the gain cut they wait for);
  the other cases of the test run as shipped"""
  if request.node.callspec.params["which"] != "pre-turn":
    request.getfixturevalue("_before_phase201")


@pytest.fixture
def _before_phase203():
  """test_rule_1_with_all_three compares the builds with and without the three switches frame by frame on strict frames. Phase
  203 (within 2 s of a press the message gain goes to 0 while the chain's angle and the angle sent stand a degree or more
  beyond the wheel) reads the angle sent, which is not the same angle in the two builds: the build without the switches can
  be at 0 on a frame where the other keeps its own gain. Each is at most its own message without Phase 203, which is what
  the test compares: held off on it, its own tests are in test_phase203.py"""
  saved = P.PULL_AWAY_CUT
  P.PULL_AWAY_CUT = False
  yield
  P.PULL_AWAY_CUT = saved


@pytest.fixture
def whole_share():
  """the wheel of these scenes does not follow the share: the share whole on the bus, without Phase 190's play and its limit
  against the wheel (with them there is nothing left to cut: test_a_light_hand_finds_no_cut_as_shipped, test_phase190.py)"""
  saved = P.LANE_AVOID_OFF_WIRE_PLAY, P.LANE_AVOID_OFF_WIRE_AHEAD
  P.LANE_AVOID_OFF_WIRE_PLAY, P.LANE_AVOID_OFF_WIRE_AHEAD = 0, 1000
  yield
  P.LANE_AVOID_OFF_WIRE_PLAY, P.LANE_AVOID_OFF_WIRE_AHEAD = saved


def run(sc, wh, **kw):
  """rows: active, bus (CAN units), gain, strict, wheel, STEERING_ANGLE_2, pre-turn shift, avoidance add, window (CAN)"""
  rows = []
  with cfg(**kw):
    s = Sim()
    for k in range(sc['n']):
      w, v, a = float(sc['wheel'][k]), float(sc['v'][k]) * KPH, float(sc['add'][k])
      wm = int(sc['wm'][k])
      s.step(v=v, tq=float(sc['tq'][k]), wheel=w, cmd=float(sc['cmd'][k]) + a, mdps_angle_2=w + sc['b'],
             lat_active=bool(sc['lat'][k]), corner_ahead_add_deg=a, lane_avoid_withheld_deg=float(wh[k]),
             tx_rejected=bool(sc['rej'][k]), wiper=wm > 0, wiper_mode=wm, lfa_state=0)
      cc, m = s.cc, s.lkas_alt()
      act = m['LKAS_ANGLE_ACTIVE'] == 2
      strict = (s._press_frames >= PRESS_DEBOUNCE_FRAMES or bool(cc.driver_pressed)
                or (abs(float(sc['tq'][k])) >= P.FAST_RETURN_NM and not cc.fr_falling))
      d = int(min(get_max_angle_delta_vm(max(v, 1.0), cc.BASELINE_VM, cc.params), cc.params.ANGLE_LIMITS.MAX_ANGLE_RATE) * 10.0) + 1
      rows.append((act, round(float(m['ADAS_StrAnglReqVal']) * 10), float(m['ADAS_ACIAnglTqRedcGainVal']) if act else 0.0, strict,
                   w, w + sc['b'], int(cc.pto_c), int(cc.la_q), d, round(cc.mdps_zero_bus_deg() * 10)))
  return rows


def spike_case(rain=False, tq=130.0, frames=1, at=195):
  sc = entry(60.0, rain=rain)
  sc['tq'] = np.zeros(sc['n'])
  sc['tq'][at:at + frames] = tq
  return sc


def test_order_of_the_steps():
  s = inspect.getsource(ccmod.CarController.create_canfd_msgs)
  at = [s.index(x) for x in ("self._mdps_zero_comp(", "self._cmd_catchup_bus(", "self._ay_lift(", "self._post_cut_rise(",
                             "self._lane_avoid_bus(", "self._tx_envelope_passive(", "self._preturn_off_wire(")]
  assert at == sorted(at)


@pytest.mark.usefixtures("_before_phase201_add")
@pytest.mark.parametrize("which", ["both", "pre-turn", "avoidance"])
def test_fast_climb_back_after_a_cut_of_the_new_steps(whole_share, which):
  """a one-frame 130 Nm road spike while the steps hold the bus away from the build's angle: that strict frame has its
  gain cut (rule 1); from the Q-th frame without a hand the message gain is the build's again, not 0.04 per frame"""
  sc = spike_case()
  wh = np.full(sc['n'], 2.0 if which != "pre-turn" else 0.0)
  on = {} if which == "both" else (dict(LANE_AVOID_RELEASE_OFF_WIRE=False) if which == "pre-turn" else dict(CORNER_PRETURN_OFF_WIRE=False))
  base, new, slow = run(sc, wh, **OFF), run(sc, wh, **on), run(sc, wh, **dict(on, POST_STEP_CUT_RISE=0.0))
  k = 195
  assert new[k][3] and new[k][2] < base[k][2] - 0.3, (new[k], base[k])                  # the cut
  assert all(new[j][2] == slow[j][2] for j in range(k + Q))                               # the first two quiet frames: the 37a rate
  assert all(new[j][2] == base[j][2] for j in range(k + Q, k + 60))                       # then the build's gain
  assert slow[k + Q][2] < base[k + Q][2] - 0.2 and slow[k + 8][2] < base[k + 8][2] - 0.1  # (the slow climb it replaces)
  assert [r[1] for r in new] == [r[1] for r in slow]                                      # the bus angle is not touched


def test_no_fast_climb_in_rain_or_with_a_hand():
  """rain mode (on after 5 s of wiper) keeps its own climb: a cut of the pre-turn removal there climbs back exactly as with
  POST_STEP_CUT_RISE = 0; so does a light hand (70 Nm) that stays after the spike"""
  sc = entry(60.0, rain=True, n=1400, t0=1200)
  sc['tq'] = np.zeros(sc['n'])
  sc['tq'][1195] = 130.0
  wh = np.full(sc['n'], 2.0)
  new, slow = run(sc, wh), run(sc, wh, POST_STEP_CUT_RISE=0.0)
  assert new[1190:1300] == slow[1190:1300] and new[1195][2] < new[1194][2] - 0.3 and new[1200][2] < new[1194][2] - 0.1
  assert all(r[7] == 0 for r in new[600:])                                                # (no avoidance add in rain mode)
  sc = spike_case()
  sc['tq'][196:240] = 70.0                                                                # a light hand stays on
  wh = np.full(sc['n'], 2.0)
  assert run(sc, wh)[190:240] == run(sc, wh, POST_STEP_CUT_RISE=0.0)[190:240]


@pytest.mark.usefixtures("_before_phase201")
def test_telemetry_is_the_total_shift(whole_share):
  sc = spike_case(tq=0.0)
  wh = np.full(sc['n'], 1.5)
  base, new = run(sc, wh, **OFF), run(sc, wh)
  assert all(n[1] - b[1] == n[6] + n[7] for n, b in zip(new, base, strict=True))
  assert all(n[9] - b[9] == n[6] + n[7] for n, b in zip(new, base, strict=True))
  assert max(n[7] for n in new) == 15 and min(n[6] for n in new) <= -9


def _fuzz(seed, n=2500):
  rng = np.random.default_rng(seed)
  sc = entry(float(rng.uniform(35, 105)), n=n, sign=float(rng.choice([-1, 1])), t0=int(rng.integers(300, 900)), b=float(rng.uniform(-0.8, 0.8)),
             rain=seed % 4 == 0)
  sc['add'] = np.clip(np.convolve(rng.normal(0, 5.0, n), np.ones(80) / 80, mode='same'), -1.0, 1.0)
  wh = np.clip(np.convolve(rng.normal(0, 14.0, n), np.ones(120) / 120, mode='same'), -3.0, 3.0)
  tq = rng.normal(0, 18, n)
  k = 60
  while k < n - 200:
    f = int(rng.integers(0, 4))
    L = int(rng.integers(1, 4)) if f < 2 else int(rng.integers(5, 120))                   # road spikes / hands
    tq[k:k + L] += float(rng.choice([-1, 1])) * rng.uniform(100, 420)
    k += L + int(rng.integers(3, 160))
  sc['tq'] = tq
  for i in range(1, n):
    t = sc['cmd'][i - 1] + sc['add'][i - 1] * 0.5
    sc['wheel'][i] = sc['wheel'][i - 1] + 0.06 * (t - sc['wheel'][i - 1]) + 0.0006 * np.clip(tq[i], -300, 300)
  sc['rej'] = rng.random(n) < 0.001
  sc['lat'][int(n * 0.6):int(n * 0.6) + 15] = False
  return sc, wh


@pytest.mark.usefixtures("before_phase325")   # (Phase 325, later: raises the gain on frames without a hand; with it: the next test)
@pytest.mark.usefixtures("before_phase319")   # (Phase 319, later: reads the message gain as the chain's last gain)
@pytest.mark.usefixtures("before_phase217")   # (Phase 217, later: the press floor held off - the rule this test pins: under a press no more gain, force or bus motion than the build before)
@pytest.mark.usefixtures("_before_phase203")
@pytest.mark.parametrize("seed", range(1, 13))
def test_rule_1_with_all_three(seed):
  """every strict frame: gain and gain x |bus - wheel| (both angle frames) not above the build with the three switches
  off; every frame: the same activity, the gain never above that build's or its Phase 184 lift, the bus angle inside the
  panda window from the angle sent last"""
  sc, wh = _fuzz(seed)
  base, lift, new = run(sc, wh, **OFF), run(sc, wh, CORNER_PRETURN_OFF_WIRE=False, LANE_AVOID_RELEASE_OFF_WIRE=False), run(sc, wh)
  strict = both = 0
  for k, (b, g, r) in enumerate(zip(base, lift, new, strict=True)):
    assert r[0] == b[0] and r[3] == b[3], k
    both += r[6] != 0 and r[7] != 0
    if not r[0]:
      continue
    assert r[2] <= g[2] + 1e-9, k
    if r[3]:
      strict += 1
      assert r[2] <= b[2] + 1e-9, k
      for w in (r[4], r[5]):
        assert r[2] * abs(r[1] / 10 - w) <= b[2] * abs(b[1] / 10 - w) + 1e-6, (k, r, b)
    if k and new[k - 1][0] and base[k - 1][0] and not sc['rej'][k] and abs(b[1] - base[k - 1][1]) <= b[8]:
      assert abs(r[1] - new[k - 1][1]) <= r[8], k
  assert strict > 150 and (both > 50 or seed % 4 == 0)


@pytest.mark.usefixtures("before_phase319")
@pytest.mark.usefixtures("before_phase217")
@pytest.mark.usefixtures("_before_phase203")
@pytest.mark.parametrize("seed", range(1, 13))
def test_rule_1_with_the_first_stage_of_a_let_go(seed):
  """the same tracks with Phase 325 as shipped against the build without it: the same activity, and on every strict frame
  neither the gain nor gain x |bus - wheel| (both angle frames) above that build's"""
  sc, wh = _fuzz(seed)
  base, new = run(sc, wh, LETGO_HOLD_FIRST=False), run(sc, wh)
  strict = 0
  for k, (b, r) in enumerate(zip(base, new, strict=True)):
    assert r[0] == b[0] and r[3] == b[3], k
    if r[0] and r[3]:
      strict += 1
      assert r[2] <= b[2] + 1e-9, k
      for w in (r[4], r[5]):
        assert r[2] * abs(r[1] / 10 - w) <= b[2] * abs(b[1] / 10 - w) + 1e-6, (k, r, b)
  assert strict > 150


# ---- closed loop with the real panda code (test_invariants.run) --------------------------------------------------------

def _square(v, amp, add, wh, rain, n=900, per=700):
  """a request that jumps +-amp deg (the governor saturates and resyncs) with both adds on"""
  sc = inv.quiet(n, v, 0.0)
  i = np.arange(n)
  sc['cmd'] = np.where((i // (per // 2)) % 2 == 0, amp, -amp).astype(float) + add
  sc['add'], sc['wh'] = np.full(n, add), np.full(n, wh)
  if rain:
    sc['wm'] = np.full(n, 2)
  return sc


@pytest.mark.parametrize("v,amp,add,wh,rain", [(35, 90, 1.0, 2.0, True), (45, 40, -1.0, 2.0, True), (55, 40, 1.0, 2.0, True),
                                               (45, 40, 1.0, -2.0, False), (55, 40, -1.0, 2.0, False)])
def test_a_resync_without_a_jump_keeps_the_panda_window(panda, v, amp, add, wh, rain):   # noqa: F811
  """a governor resync in which the build's own angle stays in the window (the Phase 151 rain slew; dry: the wheel right
  behind the wire) is no reason to drop the shift in one frame: the panda blocks no frame the build gets through"""
  sc = _square(v, amp, add, wh, rain)
  wheel = None
  if not rain:                             # the wheel one frame behind the build's own angle
    with inv.cfg(**OFF):
      d = inv.run(sc, panda)['des']
      for _ in range(3):
        d = inv.run(sc, panda, wheel=np.r_[d[:1], d[:-1]])['des']
    wheel = np.r_[d[:1], d[:-1]]
  new = inv.run(sc, panda, wheel=wheel)
  with inv.cfg(**OFF):
    base = inv.run(sc, panda, wheel=new['wheel'])
  assert not np.any(~new['ok'] & base['ok'])


@pytest.mark.parametrize("v", [50, 80, 120])
@pytest.mark.parametrize("add,wh", [(0.8, 1.5), (0.8, 3.0), (0.5, 0.5), (-0.8, 1.5)])
def test_two_shifts_are_cut_once_on_the_angle_really_sent(panda, v, add, wh):   # noqa: F811
  """hands off, both shifts on the bus (the first three partly or wholly cancel each other), then one 125 Nm frame: where
  the angle really sent is no farther from the wheel than the build's there is no cut at all, and never a force above it"""
  n = 560
  sc = inv.quiet(n, v, 0.0)
  sc['cmd'] = 4.0 + add + 0.6 * np.sin(np.arange(n) / 60.0)
  sc['add'], sc['wh'] = np.full(n, add), np.full(n, wh)
  sc['tq'][500] = 125.0
  new = inv.run(sc, panda)
  with inv.cfg(**OFF):
    base = inv.run(sc, panda, wheel=new['wheel'])
  assert new['strict'][500] and new['ok'].all()
  assert (new['gain'][500:540] >= base['gain'][500:540] - 0.02).all(), (new['gain'][498:506], base['gain'][498:506])
  for ref in ('wheel', 's2'):
    assert new['gain'][500] * abs(new['des'][500] - new[ref][500]) <= base['gain'][500] * abs(base['des'][500] - new[ref][500]) + 1e-6


@pytest.mark.parametrize("seed", [3, 8, 21, 34, 55, 89])
def test_rule_1_and_the_panda_closed_loop(panda, seed):   # noqa: F811
  """the closed-loop scenario generator with both adds (steps and ramps up to 1.2 / 3.5 deg) and short torque spikes: no
  frame blocked that the build gets through, no strict frame with more gain or force than the build"""
  n = 1800
  sc = inv.gen(seed, n)
  rng = np.random.default_rng(1000 + seed)
  for key, top in (('add', 1.2), ('wh', 3.5)):
    x, k = np.zeros(n), 0
    while k < n:
      L = int(rng.integers(40, 500))
      x[k:k + L] = rng.uniform(-top, top) if rng.random() < 0.8 else 0.0
      k += L
    m = int(rng.integers(1, 60))
    sc[key] = np.convolve(x, np.ones(m) / m, 'same')
  sc['cmd'] = sc['cmd'] + sc['add']
  k = 100
  while k < n - 50:
    L = int(rng.integers(1, 8))
    sc['tq'][k:k + L] = float(rng.choice([-1, 1])) * float(rng.choice([62, 95, 116, 121, 130, 180, 300, 400]))
    k += int(rng.integers(10, 250))
  new = inv.run(sc, panda)
  with inv.cfg(**OFF):
    base = inv.run(sc, panda, wheel=new['wheel'])
  assert not np.any(~new['ok'] & base['ok']) and np.array_equal(new['act'], base['act']) and np.array_equal(new['strict'], base['strict'])
  st = new['strict'] & new['act']
  assert st.sum() >= 15 and (new['gain'][st] <= base['gain'][st] + 1e-9).all()
  for ref in ('wheel', 's2'):
    f = [x['gain'] * np.abs(x['des'] - new[ref]) for x in (new, base)]
    assert (f[0][st] <= f[1][st] + 1e-6).all()


def _wheel_behind(sc, panda, j):   # noqa: F811
  """the wheel j CAN units behind the build's own angle of the frame before: its resync then jumps by about j units"""
  with inv.cfg(**OFF):
    d = inv.run(sc, panda)['des']
    for _ in range(4):
      sg = np.sign(np.r_[0.0, np.diff(d)])
      for i in range(1, len(sg)):
        sg[i] = sg[i] or sg[i - 1]
      w = np.r_[d[:1], d[:-1]] - np.r_[sg[:1], sg[:-1]] * j / 10.0
      d = inv.run(sc, panda, wheel=w)['des']
  return w


@pytest.mark.parametrize("v,amp,j,add,wh", [(40, 40, 7, 0.0, 2.0), (40, 40, 8, 1.0, 0.0), (40, 40, 10, 1.0, 2.0), (30, 120, 14, -1.0, 2.0)])
def test_a_resync_jump_the_panda_lets_through_keeps_the_shifts(panda, v, amp, j, add, wh):   # noqa: F811
  """below 50 km/h the panda allows more than the governor's window: a resync jump of the build inside that allowance is a
  frame the panda takes, so the shifts must not come off with it in one frame - with both steps and with each alone"""
  sc = _square(v, amp, add, wh, False)
  w = _wheel_behind(sc, panda, j)
  with inv.cfg(**OFF):
    base = inv.run(sc, panda, wheel=w)
  for on in ({}, dict(LANE_AVOID_RELEASE_OFF_WIRE=False), dict(CORNER_PRETURN_OFF_WIRE=False)):
    with inv.cfg(**on):
      new = inv.run(sc, panda, wheel=w)
    assert not np.any(~new['ok'] & base['ok']), (on, np.flatnonzero(~new['ok'] & base['ok']))


@pytest.mark.parametrize("tq,frames,v,add,wh", [(117.0, 1, 80, 1.0, 1.0), (95.0, 4, 80, 1.0, 1.0), (65.0, 40, 110, 1.0, 1.0),
                                                    (117.0, 1, 80, 0.8, 1.5), (65.0, 40, 110, 0.8, 1.5)])
def test_a_light_hand_is_no_harder_a_cut_than_the_strict_one(panda, whole_share, tq, frames, v, add, wh):   # noqa: F811
  """raw 60 - 119 Nm (a hand for the avoidance add only) with two shifts that cancel each other and the wheel trailing the
  build's own angle: the message keeps the build's gain, as the 125 Nm frame does, instead of dropping to 0. Where a net
  shift past the wheel remains (0.8 / 1.5), the gain is lowered to the build's force and no further"""
  n = 560
  sc = inv.quiet(n, v, 0.0)
  sc['cmd'] = 4.0 + add + 0.6 * np.sin(np.arange(n) / 60.0)
  sc['add'], sc['wh'] = np.full(n, add), np.full(n, wh)
  sc['tq'][500:500 + frames] = tq
  with inv.cfg(**OFF):
    w = inv.run(sc, panda)['des'] - 0.3
    base = inv.run(sc, panda, wheel=w)
  new = inv.run(sc, panda, wheel=w)
  if add == wh:
    assert (new['gain'][500:545] >= base['gain'][500:545] - 0.02).all(), (new['gain'][500:545].min(), base['gain'][500:545].min())
  else:
    k = 504 if tq < P.LANE_AVOID_OFF_WIRE_SOFT_NM else 500                                # (60 Nm and more: a hand from the 5th frame)
    e = [x['gain'][k] * abs(x['des'][k] - w[k]) for x in (new, base)]
    assert new['gain'][500:545].min() > 0.2 and e[0] <= e[1] + 1e-6 and e[0] > e[1] - 0.05, (new['gain'][500:545].min(), e)


@pytest.mark.parametrize("tq,frames,v", [(117.0, 1, 80), (65.0, 40, 110), (125.0, 1, 80), (125.0, 40, 80)])
def test_a_light_hand_finds_no_cut_as_shipped(panda, tq, frames, v):   # noqa: F811
  """the 0.8 / 1.5 scene above with Phase 190's limit against the wheel: the share stands at most 0.3 deg beyond the wheel, so a
  light hand finds no gain cut, no more force than with the pre-turn removal alone, and a strict one no more than the build's"""
  n = 560
  sc = inv.quiet(n, v, 0.0)
  sc['cmd'] = 4.8 + 0.6 * np.sin(np.arange(n) / 60.0)
  sc['add'], sc['wh'] = np.full(n, 0.8), np.full(n, 1.5)
  sc['tq'][500:500 + frames] = tq
  with inv.cfg(**OFF):
    w = inv.run(sc, panda)['des'] - 0.3
    base = inv.run(sc, panda, wheel=w)
  with inv.cfg(LANE_AVOID_RELEASE_OFF_WIRE=False):
    pre = inv.run(sc, panda, wheel=w)
  new = inv.run(sc, panda, wheel=w)
  force = lambda o: (o['gain'] * np.abs(o['des'] - w))[500:500 + frames]  # noqa: E731
  assert (new['gain'][500:545] >= base['gain'][500:545] - 0.02).all()
  assert (force(new) <= force(base if tq >= P.FAST_RETURN_NM else pre) + 1e-6).all(), (force(new).max(), force(base).max(), force(pre).max())
  assert max(abs(new['des'][400:500] - base['des'][400:500])) > 0.2      # (the two shifts were on the bus)


@pytest.mark.parametrize("v,wh,tq", [(110, 2.0, 150.0), (95, 1.9, 200.0), (120, 1.4, -200.0)])
def test_a_hold_ends_at_the_frozen_gain_of_the_build(panda, v, wh, tq):   # noqa: F811
  """a hand that arrives while the avoidance add is on the bus and stays for 2 s: the cut while the window takes the add
  off must not become the gain of the whole hold (the Phase 148 freeze starts in the middle of it) - the message climbs
  back to the build's frozen gain, never above it"""
  n = 700
  sc = inv.quiet(n, v, 0.0)
  sc['cmd'] = 4.8 + 1.2 * np.sin(np.arange(n) / 60.0)
  sc['wh'] = np.full(n, wh)
  sc['tq'][400:600] = tq
  new = inv.run(sc, panda)
  with inv.cfg(**OFF):
    base = inv.run(sc, panda, wheel=new['wheel'])
  K = slice(400, 600)
  assert (new['gain'][K] <= base['gain'][K] + 1e-9).all() and new['ok'].all()
  assert (new['gain'][450:600] >= base['gain'][450:600] - 0.02).all(), (new['gain'][440:600:20], base['gain'][440:600:20])


def test_the_first_frame_after_a_passive_one_is_the_builds(panda):   # noqa: F811
  """short lateral-off gaps with both adds on and a moving wheel: on the first active frame the panda's reference is a
  wheel sample the unit does not know exactly - the message is the build's, and no frame is blocked the build gets through"""
  n = 900
  sc = inv.quiet(n, 78.0, 0.0)
  sc['cmd'] = 12.0 * np.sin(np.arange(n) / 28.0)
  sc['add'], sc['wh'] = np.full(n, 0.9), np.full(n, 0.0)
  for k in range(100, n - 60, 60):
    sc['lat'][k:k + 6] = False
  new = inv.run(sc, panda)
  with inv.cfg(**OFF):
    base = inv.run(sc, panda, wheel=new['wheel'])
  first = np.flatnonzero(new['act'][1:] & ~new['act'][:-1]) + 1
  assert len(first) >= 10 and np.array_equal(new['des'][first], base['des'][first])
  assert not np.any(~new['ok'] & base['ok'])


def _ramped(x, tau=0.03):
  y = np.zeros(len(x))
  for i in range(1, len(x)):
    y[i] = y[i - 1] + tau * (x[i] - y[i - 1])
  return y


@pytest.mark.parametrize("v,wh", [(100, 1.0), (60, 1.0), (100, 0.0), (60, 0.5)])
def test_a_road_spike_does_not_bring_the_pre_turn_back(panda, v, wh):   # noqa: F811
  """hands off in front of a curve with the pre-turn add (1 deg) taken off, one 125 Nm frame: the build's wire hardly drops
  the add in one frame, so this step goes on taking it off - the bus angle does not go back to the add for half a second"""
  n = 800
  i = np.arange(n)
  sc = inv.quiet(n, v, 0.0)
  sc['add'], sc['wh'] = _ramped((i > 100) * 1.0), _ramped((i > 100) * wh)
  sc['cmd'] = 3.0 * np.clip(i / 100, 0, 1) + sc['add']
  sc['tq'][600] = 125.0
  new = inv.run(sc, panda)
  still = inv.run(dict(sc, tq=np.zeros(n)), panda)
  K = slice(603, 700)
  # against the same run without the spike: at most the one window step of the spike frame, and it goes away again
  d = np.abs(new['des'][K] - still['des'][K])
  assert d.max() <= max(new['des'][599] - new['des'][600], 0.4) + 0.05 and np.ptp(new['wheel'][598:700]) < 0.25, (d.max(), np.ptp(new['wheel'][598:700]))
  assert d[60:].max() <= 0.1 + 1e-9


def test_a_held_hand_then_the_removal_comes_in_over_the_release_time(panda):   # noqa: F811
  """after a hand of 0.6 s the build's message is on the bus and its wire has dropped the add: the removal follows Phase
  120's release (0.5 s) as before, no step"""
  n = 800
  i = np.arange(n)
  sc = inv.quiet(n, 60.0, 0.0)
  sc['add'] = _ramped((i > 100) * 1.0)
  sc['cmd'] = 3.0 * np.clip(i / 100, 0, 1) + sc['add']
  sc['tq'][600:660] = 200.0
  new = inv.run(sc, panda)
  with inv.cfg(**OFF):
    base = inv.run(sc, panda, wheel=new['wheel'])
  assert new['ok'].all() and np.abs(np.diff(new['des'][655:760])).max() <= max(np.abs(np.diff(base['des'][655:760])).max(), 0.4) + 1e-9
  assert abs((base['des'] - new['des'])[740:].mean() - sc['add'][740:].mean()) <= 0.1             # (all of it off again)


@pytest.mark.parametrize("off,wh,tq,frames", [(0.5, 0.6, 65.0, 5), (1.0, 1.0, 116.0, 1), (0.8, 1.0, 100.0, 3)])
def test_a_light_hand_with_a_zero_offset_keeps_the_gain(panda, off, wh, tq, frames):   # noqa: F811
  """the MDPS zero offset puts the wheel sensor on the build's angle (no gap there), but in the MDPS's own angle the new
  message is nearer than the build's: no cut on these frames, which are not strict"""
  n = 900
  i = np.arange(n)
  sc = inv.quiet(n, 100.0, 0.0)
  sc['b'][:], sc['c'][:], sc['c_on'][:] = off, off, True
  sc['wh'] = _ramped((i > 100) * wh)
  sc['cmd'] = 3.0 * np.clip(i / 100, 0, 1)
  sc['tq'][700:700 + frames] = tq
  w = np.round(inv.run(sc, panda)['wheel'], 1)
  new = inv.run(sc, panda, wheel=w)
  with inv.cfg(**OFF):
    base = inv.run(sc, panda, wheel=w)
  assert (new['gain'][698:720] >= base['gain'][698:720] - 1e-9).all(), new['gain'][698:712]


def test_a_resync_jump_keeps_a_running_climb_back():
  """a hand frame on which the build's angle jumps (its own frame is sent): the gain goes on climbing from the cut before
  it, it does not step up to the build's at once"""
  cc = Sim().cc
  cc.pto_c, cc.pto_bus_last_c, cc.pto_b_last_c, cc.pto_b0_last_c, cc.pto_gain_cap = 0, 50, 50, 50, 0.2
  cs = types.SimpleNamespace(tx_rejected=False)
  g, bus = cc._preturn_off_wire(cs, 0.9, 6.5, 6.0, 6.0, (2, 900, 65), True, True)
  assert bus == 6.5 and g == pytest.approx(0.2 + P.ACIGAIN_RATE_UP_CAP_V[0]) and cc.pto_gain_cap == pytest.approx(g)


def test_relay_telemetry_of_a_shift_does_not_keep_a_clone_alive():
  """the Phase 145 clone does not know the two shifts, so its relay telemetry can differ from the controller's for as long
  as one is on the bus: left out of the comparison then, compared as before without a shift"""
  s = inspect.getsource(ccmod.CarController._p145_same)
  assert "if k in ('gw_relay', 'gw_flags') and any(" in s and "for n, how in _SHIFTS_CLONE):" in s
  assert ccmod._SHIFTS_CLONE == (("la_q", "moves"), ("pto_c", "moves"), ("lgh_c", "runs"))


def test_flags_name_the_two_shifts():
  sc = spike_case(tq=0.0)
  seen = set()
  orig = ccmod.CarController._preturn_off_wire

  def spy(self, *a):
    out = orig(self, *a)
    f = self.mdps_zero_flags
    assert bool(f & ccmod.MZF_PRETURN) == (self.pto_c != 0) and bool(f & ccmod.MZF_AVOID) == (self.la_q != 0)
    seen.add((bool(self.pto_c), bool(self.la_q)))
    return out
  ccmod.CarController._preturn_off_wire = spy
  try:
    run(sc, np.r_[np.zeros(170), np.full(sc['n'] - 170, 1.5)])
  finally:
    ccmod.CarController._preturn_off_wire = orig
  assert {(True, False), (True, True), (False, True)} <= seen
