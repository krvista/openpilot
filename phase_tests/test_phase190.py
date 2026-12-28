"""Phase 190 (report 221): the lane share leaves the bus gently (values.py LANE_AVOID_OFF_WIRE_GENTLE).

In a hands-off curve the road alone brings raw column torque over the held-hand limits of Phase 183, and the wheel has
followed the share: all of it left the bus at the panda rate and turned the wheel 1 - 3 deg to the inside within 0.05 s.
Now the weight goes to 0 over LANE_AVOID_OFF_WIRE_FADE_OUT_FRAMES while a hand holds and the share moves at most
LANE_AVOID_OFF_WIRE_STEPS x 0.1 deg per frame, whatever takes it off; a hard hand frame still puts it into the hand range at
once and the panda window goes first. Pinned here: the shipped values; the kill (message and every state as before); a short
torque pulse in a curve with a wheel that follows; a hand that stays; blinker and controlsd's cut to 0; a hand that holds the
wheel (never pulled harder than the message without the share, and the pull builds up slowly); a rejected echo; and on seeded
streams with a following wheel the strict frames against the build without the share. And the play on the sum of the incoming
angle and the share (LANE_AVOID_OFF_WIRE_PLAY): two ramps against each other, never more than the share asked for and never
the other side, no rest, not on a hard frame, its kill. And the limit against the wheel (LANE_AVOID_OFF_WIRE_AHEAD): without
a hand the share stands at most that far beyond the wheel, all of it arrives with a wheel that follows, a torque pulse then
finds nothing to take back."""
import hashlib
import math
import random

import pytest

import opendbc.car.hyundai.carcontroller as ccmod
from opendbc.car.hyundai.values import CarControllerParams as P
from phase_tests import test_phase183 as p183
from phase_tests.harness import Sim
from phase_tests.test_phase75 import panda   # noqa: F401 - the temp-dir build of the panda safety code

SWITCHES = ("LANE_AVOID_OFF_WIRE_GENTLE", "LANE_AVOID_OFF_WIRE_FADE_OUT_FRAMES", "LANE_AVOID_OFF_WIRE_STEPS", "LANE_AVOID_RELEASE_OFF_WIRE",
            "LANE_AVOID_OFF_WIRE_PLAY", "LANE_AVOID_OFF_WIRE_AHEAD", "LANE_AVOID_OFF_WIRE_FALL_FRAMES", "LANE_AVOID_OFF_WIRE_KEEP_WITH_HAND")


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
def _before_phase201_env(request):
  """_before_phase201 for the envelope cases of the panda oracle (a share on a wheel that hangs behind: the amount on the bus is pinned);
  the other cases of the test run as shipped"""
  if request.node.callspec.params["case"].startswith("env"):
    request.getfixturevalue("_before_phase201")


@pytest.fixture
def _before_phase202():
  """the digest pinned by the test that asks for this fixture is that of the build before Phase 202 (an angle exactly on
  a sensor's value is no longer read as across the wheel, so a hand frame of these drives keeps its gain): held off for
  that test only, every other test of the file runs with it as shipped; its own tests are in test_phase202.py"""
  saved = P.POST_STEP_ON_WHEEL
  P.POST_STEP_ON_WHEEL = False
  yield
  P.POST_STEP_ON_WHEEL = saved


@pytest.fixture
def _before_phase203():
  """the two digests and the strict-frame comparison of the panda oracle are those of the build before Phase 203 (within 2 s of
  a press the message gain goes to 0 while the chain's angle and the angle sent stand a degree or more beyond the wheel; the
  oracle compares builds with different angles on the bus, see test_phase183.py): held off on these tests, its own tests
  are in test_phase203.py"""
  saved = P.PULL_AWAY_CUT
  P.PULL_AWAY_CUT = False
  yield
  P.PULL_AWAY_CUT = saved


@pytest.fixture
def sw():
  saved = {k: getattr(P, k) for k in SWITCHES}
  P.LANE_AVOID_OFF_WIRE_GENTLE = P.LANE_AVOID_RELEASE_OFF_WIRE = True
  P.LANE_AVOID_OFF_WIRE_PLAY = 0        # (the share alone; the play on the sum and the limit against the wheel have their
  P.LANE_AVOID_OFF_WIRE_AHEAD = 1000    # own tests at the end)
  P.LANE_AVOID_OFF_WIRE_FALL_FRAMES, P.LANE_AVOID_OFF_WIRE_KEEP_WITH_HAND = 1, False   # (Phase 191: test_phase191.py)
  yield
  for k, v in saved.items():
    setattr(P, k, v)


def test_shipped_values():
  assert P.LANE_AVOID_OFF_WIRE_GENTLE is True
  assert P.LANE_AVOID_OFF_WIRE_FADE_OUT_FRAMES == 50 and P.LANE_AVOID_OFF_WIRE_STEPS == 1
  # what makes a hand is Phase 183's, unchanged, and every strict frame is a hard frame
  assert (P.LANE_AVOID_OFF_WIRE_HARD_NM, P.LANE_AVOID_OFF_WIRE_SOFT_NM, P.LANE_AVOID_OFF_WIRE_LIGHT_NM) == (115.0, 90.0, 60.0)
  assert (P.LANE_AVOID_OFF_WIRE_SOFT_FRAMES, P.LANE_AVOID_OFF_WIRE_LIGHT_FRAMES) == (3, 5)
  assert P.LANE_AVOID_OFF_WIRE_HARD_NM < P.FAST_RETURN_NM and P.ACIGAIN_PRESS_RAW_NM == 350.0 and P.FAST_RETURN_TOP_NM == 280.0


def _run(n, inp, gentle=True, share=True, follow=0.05, hold=None):
  """one Sim; inp(k) -> step kwargs + 'add' (the published share) + 'road' (the wheel without a share). The wheel is the road's
  plus the share on the bus three frames ago through a first-order lag (follow s); hold(k): a hand keeps it where it is.
  Per frame (active, bus, gain, la_q, wheel, STEERING_ANGLE_2, strict, la_w)"""
  P.LANE_AVOID_OFF_WIRE_GENTLE, P.LANE_AVOID_RELEASE_OFF_WIRE = gentle, share
  s = Sim(); out, w, past = [], 0.0, [0.0] * 3
  for k in range(n):
    x = dict(inp(k)); add, road, b = x.pop("add", 0.0), x.pop("road"), x.pop("b", 0.0)
    past.append(s.cc.la_q * 0.1); d = past.pop(0)
    if follow and not (hold and hold(k)):
      w += 0.01 / (follow + 0.01) * (0.9 * d - w)
    wheel = round((road + w) * 10.0) / 10.0; s2 = round((road + w + b) * 100.0) / 100.0
    s.step(lane_avoid_withheld_deg=add, cruise_enabled=True, lane_prob_min=1.0, wheel=wheel, mdps_angle_2=s2, **x)
    m = s.lkas_alt(); tq = abs(x.get("tq", 0.0))
    strict = bool(s.cc.steer_debug_flags & ccmod.SF_EPS_PRESSED) or bool(s.cc.driver_pressed) or (
      tq >= P.FAST_RETURN_NM and not bool(getattr(s.cc, "fr_falling", False)))
    act = m["LKAS_ANGLE_ACTIVE"] == 2
    out.append((act, m["ADAS_StrAnglReqVal"], m["ADAS_ACIAnglTqRedcGainVal"] if act else 0.0, s.cc.la_q, wheel, s2, strict, s.cc.la_w))
  return out, s


def _curve(add=2.0, tq=None, v=16.0, deg=10.0, **kw):
  """a steady curve to the left (wheel + = left): request 10 deg, the wheel 0.4 deg short of it, the share to the outside"""
  return lambda k: dict(v=v, tq=tq(k) if tq else 0.0, cmd=deg, road=deg - 0.4, add=-add if not callable(add) else -add(k), **{a: (b(k) if callable(b) else b) for a, b in kw.items()})


def _step(rows, a=0, b=None):
  q = [r[3] for r in rows[a:b]]
  return max(abs(x - y) for x, y in zip(q[1:], q[:-1]))


@pytest.mark.parametrize("nm,frames", [(70.0, 8), (100.0, 6), (130.0, 6), (180.0, 4)])
def test_a_short_torque_pulse_in_a_curve_does_not_snap_the_share_off(sw, nm, frames):
  # (the road's torque: toward the outside, as in a curve taken without a hand)
  inp = _curve(tq=lambda k: -nm if 400 <= k < 400 + frames else 0.0)
  new, _ = _run(620, inp)
  old, _ = _run(620, inp, gentle=False)
  assert new[399][3] == old[399][3] == -20
  assert min(abs(r[3]) for r in old[400:440]) <= 8 and max(abs(old[k][1] - old[k - 5][1]) for k in range(404, 430)) > 0.8   # what it was
  assert min(abs(r[3]) for r in new[400:440]) >= 15 and max(abs(new[k][1] - new[k - 5][1]) for k in range(404, 430)) <= 0.5
  assert _step(new) <= 1 and new[619][3] == -20
  assert all(n[2] >= o[2] - 1e-9 for n, o in zip(new[400:440], old[400:440]))                       # and no extra gain cut


def test_a_hand_that_stays_takes_all_of_it_off_within_the_fade(sw):
  new, s = _run(700, _curve(tq=lambda k: -100.0 if 400 <= k < 560 else 0.0))
  q = [r[3] for r in new]; n = P.LANE_AVOID_OFF_WIRE_FADE_OUT_FRAMES
  assert q[399] == -20 and q[402 + n + 2] == 0 and all(x == 0 for x in q[402 + n + 2:560 + P.LANE_AVOID_OFF_WIRE_QUIET_FRAMES])
  assert all(b >= a for a, b in zip(q[400:460], q[401:461]))                                          # monotonic
  assert q[699] == -20 and s.cc.la_w == 1.0 and _step(new) <= 1
  inp = _curve(tq=lambda k: -100.0 if 400 <= k < 560 else 0.0)                                        # then the build without a share
  same = lambda k: dict(inp(k), road=new[k][4])  # noqa: E731  (the wheel of that run for both)
  a, b = _run(560, same, follow=0.0)[0], _run(560, same, share=False, follow=0.0)[0]
  assert [r[1:3] for r in a[470:]] == [r[1:3] for r in b[470:]]


@pytest.mark.usefixtures("_before_phase201")
def test_blinker_and_a_cut_to_zero_leave_at_the_step_limit(sw):
  for kw in (dict(blinker=lambda k: k >= 400), dict(blinker_right=lambda k: k >= 400), dict(add=lambda k: 2.0 if k < 400 else 0.0)):
    rows, _ = _run(460, _curve(**kw))
    q = [r[3] for r in rows]
    assert q[399] == -20 and q[400:421] == list(range(-19, 2))[:20] + [0], q[396:424]
    assert _step(rows) <= 1 and all(x == 0 for x in q[421:])
  # the side of a share that turns round goes through 0, never faster
  rows, _ = _run(700, _curve(add=lambda k: 2.0 if k < 400 else -2.0))
  assert rows[399][3] == -20 and rows[440][3] == 20 and _step(rows) <= 1


def test_lateral_off_still_drops_it_at_once_and_it_starts_from_zero(sw):
  rows, _ = _run(600, _curve(lat_active=lambda k: not 400 <= k < 420))
  assert rows[399][3] == -20 and rows[401][3] == 0 and not rows[405][0] and abs(rows[421][3]) <= 1 and rows[599][3] == -20


@pytest.mark.parametrize("sg", [1.0, -1.0])
@pytest.mark.parametrize("nm", [125.0, 200.0, 300.0])
def test_a_hand_that_holds_the_wheel_is_never_pulled_harder_than_before(sw, nm, sg):
  # the hand arrives while the wheel stands off the request by the share and keeps it there: the bus goes back to the request.
  # The pull (gain x |bus - wheel|) builds up over the fade; before, all of it was there within a few frames
  tq = lambda k: -sg * nm if k >= 400 else 0.0  # noqa: E731
  inp = lambda k: {**(x := _curve(add=2.5, tq=tq)(k)), "cmd": sg * x["cmd"], "road": sg * x["road"], "add": sg * x["add"]}  # noqa: E731
  hold = lambda k: k >= 400  # noqa: E731
  new, _ = _run(520, inp, hold=hold)
  old, _ = _run(520, inp, gentle=False, hold=hold)
  f = lambda r: r[2] * abs(r[1] - r[4])  # noqa: E731
  for a, b in ((400, 405), (405, 410), (410, 425)):
    assert max(f(r) for r in new[a:b]) <= max(f(r) for r in old[a:b]) + 1e-9
  assert sum(f(r) for r in new[400:425]) < 0.5 * sum(f(r) for r in old[400:425])
  assert all(n[2] <= max(o[2] for o in old[max(k - 5, 0):k + 6]) + 0.1 for k, n in enumerate(new[400:], 400))
  for r in new[400:]:
    if r[6]:   # a strict frame: the share only ever stands toward the wheel
      assert r[3] == 0 or (r[1] - r[4]) * (r[1] - r[3] * 0.1 - r[4]) >= -1e-9


@pytest.mark.parametrize("nm", [130.0, 200.0, 300.0])
def test_a_hand_that_takes_the_wheel_to_the_inside_ends_the_share_at_the_window_rate(sw, nm):
  # the wheel is pushed to the inside of the request: no part of the share points toward it any more, so nothing of it may
  # wait for the step limit (a strict frame outside of the hand range costs gain)
  x = _curve(add=2.5, tq=lambda k: nm if k >= 400 else 0.0)
  inp = lambda k: dict(x(k), road=9.6 if k < 400 else 12.5)  # noqa: E731
  new, _ = _run(440, inp, follow=0.05, hold=lambda k: k >= 400)
  old, _ = _run(440, inp, gentle=False, follow=0.05, hold=lambda k: k >= 400)
  assert new[399][3] == old[399][3] == -25
  n0 = next(k for k in range(400, 440) if new[k][3] == 0); o0 = next(k for k in range(400, 440) if old[k][3] == 0)
  assert n0 == o0 <= 400 + 25 // 2 + 1
  assert all(a[2] >= b[2] - 1e-9 for a, b in zip(new[400:440], old[400:440]))


def test_a_rejected_echo_is_not_slowed(sw):
  inp = _curve(tx_rejected=lambda k: k == 400)
  new, _ = _run(500, inp)
  old, _ = _run(500, inp, gentle=False)
  assert new[399][3] == -20 and new[400][1:4] == old[400][1:4] and new[499][3] == -20


def _stream(seed, n):
  rng = random.Random(seed); out = []; road = add = 0.0; tq = 0.0; tgt = 0.0; at = 0.0; ev = "none"; left = 0; b = rng.choice([0.0, 0.3, -0.4])
  for _ in range(n):
    if left <= 0:
      left = rng.randint(20, 220); tgt = rng.choice([0.0, 3.0, -3.0, 9.0, -9.0, 20.0]); at = rng.choice([0.0, 0.8, 1.6, 3.4]) * rng.choice([1, 1, -1])
      ev = rng.choice(["none", "none", "none", "road", "hand", "hand", "spike", "press", "blink", "off", "rej", "cut"])
    left -= 1; road += max(min(tgt - road, 0.25), -0.25); add += max(min(at - add, 0.1), -0.1)
    s = -1.0 if road > 0 else 1.0
    tq = {"road": s * rng.uniform(40, 110), "hand": s * rng.uniform(100, 260), "press": -s * rng.uniform(200, 460),
          "spike": rng.choice([0.0, 0.0, 0.0, 0.0, 170.0, -140.0])}.get(ev, rng.uniform(-30, 30))
    out.append(dict(v=16.0, tq=tq, cmd=road + 0.3 * math.sin(len(out) / 9.0), road=road, add=0.0 if ev == "cut" else (-add if road > 0 else add), b=b,
                    blinker=ev == "blink", lat_active=not (ev == "off" and left % 60 < 20), tx_rejected=ev == "rej" and left % 40 == 0))
  return out


@pytest.mark.usefixtures("before_phase350")   # (Phase 350, later: reads the message gain as the chain's last gain)
@pytest.mark.parametrize("seed,play_,ahead_", [(190, 0, 1000), (1900, 1, 3), (19000, 2, 3), (190, 1, 3)])
def test_strict_frames_never_above_the_message_without_the_share(sw, seed, play_, ahead_):
  # with the wheel of the run with the share fed to both runs: the same inputs, the rule of Phase 183
  P.LANE_AVOID_OFF_WIRE_PLAY, P.LANE_AVOID_OFF_WIRE_AHEAD = play_, ahead_
  X = _stream(seed, 6000)
  on, _ = _run(len(X), lambda k: X[k])
  Y = [dict(x, road=r[4]) for x, r in zip(X, on)]
  same = lambda k: Y[k]  # noqa: E731
  a, _ = _run(len(X), same, follow=0.0)
  z, _ = _run(len(X), same, share=False, follow=0.0)
  n = shared = 0
  for k, (o, b) in enumerate(zip(a, z)):
    if k and not (a[k - 1][3] == 0 and o[3] == 0):
      shared += 1
    if not (o[6] or b[6]):
      continue
    n += 1
    assert o[2] <= b[2] + 1e-9, k
    for w in (o[4], o[5]):
      assert o[2] * abs(o[1] - w) <= b[2] * abs(b[1] - w) + 1e-9, k
  assert n > 700 and shared > 1500


# message and controller state of three streams with the switch off, written by 692ba1d39c
BASE_DIGEST = "7aab9796d6aef1ade39609a5"


def _digest(seeds, gentle=False):
  h = hashlib.sha256()
  for s in seeds:
    X = _stream(s, 2500)
    rows, sim = _run(len(X), lambda k, X=X: X[k], gentle=gentle)
    h.update(repr([r[:7] for r in rows]).encode())
    h.update(repr(sorted((k, v) for k, v in vars(sim.cc).items() if isinstance(v, (bool, int, float, str, tuple, type(None)))
                         and k != "la_why"               # (la_why: Phase 198's reason bits, log only, not in that build)
                         and k not in getattr(ccmod, '_P204_HCC', ()))).encode())   # (Phase 204, later: its own four names)
  return h.hexdigest()[:24]


@pytest.mark.usefixtures("before_phase350")   # (Phase 350, later: digests of an earlier build over drives with sudden grabs)
@pytest.mark.usefixtures("before_phase264")   # (Phase 264, later: digests of earlier builds over drives with a let-go below 60 km/h)
@pytest.mark.usefixtures("before_phase217")   # (Phase 217, later: the press floor held off - a digest / exact compare with an earlier build)
@pytest.mark.usefixtures("before_phase215")   # (Phase 215, later: the raw-torque leg of the strict frame held at 120 Nm, the rule of the build this test pins)
@pytest.mark.usefixtures("_before_phase213")   # (Phase 213, later: the digest covers every attribute of the controller; the step adds two)
@pytest.mark.usefixtures("_before_phase203")
@pytest.mark.usefixtures("_before_phase201")
@pytest.mark.usefixtures("before_phase207")   # (Phase 207, later: its log bit in mdps_zero_flags and the attribute behind it held off)
def test_kill_is_the_build_before(sw):
  assert _digest((7, 77, 777)) == BASE_DIGEST


# ---- the play on the sum (LANE_AVOID_OFF_WIRE_PLAY)
PLAY = P.LANE_AVOID_OFF_WIRE_PLAY


@pytest.fixture
def play(sw):
  P.LANE_AVOID_OFF_WIRE_PLAY = PLAY
  yield


def _nrev(x, h):
  """turns of x with a hysteresis h"""
  n = 0; hi = lo = x[0]; d = 0
  for a in x:
    hi, lo = max(hi, a), min(lo, a)
    if d >= 0 and hi - a >= h - 1e-9:
      n += d > 0; d = -1; lo = hi = a
    elif d <= 0 and a - lo >= h - 1e-9:
      n += d < 0; d = 1; lo = hi = a
  return n


def _both(n, inp, plays=(PLAY, 0), **kw):
  """the same inputs (the wheel of the first run for all) with every play of the list"""
  out = []
  for p in plays:
    P.LANE_AVOID_OFF_WIRE_PLAY = p
    out.append(_run(n, inp if not out else (lambda k: dict(inp(k), road=out[0][k][4])), follow=0.05 if not out else 0.0, **kw)[0])
  return out


def test_play_shipped_value():
  assert P.LANE_AVOID_OFF_WIRE_PLAY == PLAY == 1


@pytest.mark.parametrize("sg", [1.0, -1.0])
def test_two_ramps_against_each_other_do_not_shake_the_bus(play, sg):
  # turning in at 2 deg/s while the share grows the other way at 1.3 deg/s: both smooth, the sum on the bus as well
  deg = lambda k: 0.02 * max(k - 200, 0)  # noqa: E731
  inp = lambda k: dict(v=16.0, tq=0.0, cmd=sg * deg(k), road=sg * max(deg(k) - 0.4, 0.0), add=-sg * min(0.013 * max(k - 200, 0), 2.5))  # noqa: E731
  on, off = _both(400, inp)
  alone = [r[1] for r in _run(400, lambda k: dict(inp(k), add=0.0))[0]]
  a, b = ([r[1] for r in x[200:]] for x in (on, off))
  assert _nrev(alone[200:], 0.1) == 0 and _nrev(b, 0.1) >= 20 and _nrev(a, 0.1) <= 1, (_nrev(a, 0.1), _nrev(b, 0.1))
  assert max(abs(x - y) for x, y in zip(a, b)) <= 0.1 * PLAY + 1e-9 and abs(on[-1][3]) >= 25 - PLAY


@pytest.mark.usefixtures("_before_phase201")
def test_play_never_more_than_asked_for_never_the_other_side_no_rest(play):
  rows, _ = _run(900, _curve(add=lambda k: 2.0 if k < 300 else (0.1 if k < 500 else (0.0 if k < 650 else -1.5))))
  q = [r[3] for r in rows]
  assert q[299] in range(-20, PLAY - 19) and q[499] in (0, -1) and all(x == 0 for x in q[330 + 200:650]) and q[899] in range(15 - PLAY, 16)
  assert all(-20 <= x <= 0 for x in q[:650]) and all(0 <= x <= 15 for x in q[650:])
  # seeded streams: at every frame between 0, the share asked for and the add of the frame before (what the step limit leaves);
  # on the other side only while that one goes to 0. Against the version without it: at most the step of play behind
  lag = n = 0
  for seed, play_ in ((3, PLAY), (33, PLAY), (3, 4)):                      # (a play larger than a small share as well)
    X = _stream(seed, 4000)
    on, off = _both(len(X), lambda k, X=X: X[k], plays=(play_, 0))
    for k in range(1, len(X)):
      r, z, prev = on[k], off[k], on[k - 1][3]
      full = int(round(r[7] * max(min(X[k]["add"], 3.0), -3.0) * 10.0)) if r[0] else 0
      assert min(0, full, prev) <= r[3] <= max(0, full, prev), k
      assert r[3] * full >= 0 or abs(r[3]) < abs(prev), k
      lag += r[3] != z[3]; n += z[3] != 0
  assert n > 2000 and lag > 200


@pytest.mark.usefixtures("_before_phase201")
def test_play_not_on_a_hard_frame(play):
  # a one-frame spike of 130 Nm: on that frame the hand range alone decides (as without the play), and nothing of it stays
  spike = lambda k: -130.0 if k == 400 else 0.0  # noqa: E731
  inp = lambda k: dict(_curve(tq=spike)(k), road=7.0)  # noqa: E731  (the wheel is far on the outer side: the range holds all of it)
  on = _run(460, inp, follow=0.0)[0]
  assert on[399][3] == PLAY - 20 and on[400][3] == PLAY - 21
  inp = lambda k: dict(_curve(tq=spike)(k), road=9.0)  # noqa: E731  (the range ends at the wheel: 1 deg of it, as far as the window lets it)
  on = _run(460, inp, follow=0.0)[0]
  P.LANE_AVOID_OFF_WIRE_PLAY = 0
  off = _run(460, inp, follow=0.0)[0]
  assert on[400][3] - on[399][3] == off[400][3] - off[399][3] >= 4 and on[400][2] == off[400][2] and on[459][3] in range(-20, PLAY - 19)


def test_play_needs_the_bus_of_last_frame(play):
  # after a passive frame and after a rejected echo the add starts from 0 as before
  rows, _ = _run(600, _curve(lat_active=lambda k: not 400 <= k < 420, tx_rejected=lambda k: k == 500))
  assert rows[401][3] == 0 and abs(rows[421][3]) <= 1 and rows[499][3] in range(-20, PLAY - 19) and abs(rows[500][3]) <= abs(rows[499][3]) and rows[599][3] in range(-20, PLAY - 19)


# message and controller state of three streams with GENTLE on, written by the version without the play
NOPLAY_DIGEST = "1c28b346150c0073cea3fcd7"


@pytest.mark.usefixtures("before_phase350")   # (Phase 350, later: digests of an earlier build over drives with sudden grabs)
@pytest.mark.usefixtures("before_phase264")   # (Phase 264, later: digests of earlier builds over drives with a let-go below 60 km/h)
@pytest.mark.usefixtures("before_phase217")   # (Phase 217, later: the press floor held off - a digest / exact compare with an earlier build)
@pytest.mark.usefixtures("before_phase215")   # (Phase 215, later: the raw-torque leg of the strict frame held at 120 Nm, the rule of the build this test pins)
@pytest.mark.usefixtures("_before_phase213")   # (Phase 213, later: the digest covers every attribute of the controller; the step adds two)
@pytest.mark.usefixtures("_before_phase203")
@pytest.mark.usefixtures("_before_phase201", "_before_phase202")
@pytest.mark.usefixtures("before_phase207")   # (Phase 207, later: its log bit in mdps_zero_flags and the attribute behind it held off)
def test_play_kill_is_the_version_without_it(sw):
  def dig(play, ahead, gentle=True):
    P.LANE_AVOID_OFF_WIRE_PLAY, P.LANE_AVOID_OFF_WIRE_AHEAD = play, ahead
    return _digest((7, 77, 777), gentle)
  assert dig(0, 1000) == NOPLAY_DIGEST and dig(1, 3, False) == BASE_DIGEST and NOPLAY_DIGEST not in (dig(1, 1000), dig(0, 3))


# ---- the limit against the wheel (LANE_AVOID_OFF_WIRE_AHEAD)
@pytest.fixture
def ahead(sw):
  P.LANE_AVOID_OFF_WIRE_PLAY, P.LANE_AVOID_OFF_WIRE_AHEAD = PLAY, 3
  yield


def _range(r):
  """the add that only moves the bus toward the wheel, in both angle frames (Phase 162's hand range), from a row of _run"""
  b = round(r[1] * 10.0) - r[3]; da, ds = r[4] * 10.0 - b, r[5] * 10.0 - b
  if da > 0 and ds > 0:
    return 0, math.floor(min(da, ds) + 1e-6)
  if da < 0 and ds < 0:
    return -math.floor(min(-da, -ds) + 1e-6), 0
  return 0, 0


def test_ahead_shipped_value():
  assert P.LANE_AVOID_OFF_WIRE_AHEAD == 3


@pytest.mark.usefixtures("_before_phase201")
def test_ahead_never_farther_beyond_the_wheel_without_a_hand(ahead):
  n = lim = 0
  for seed in (4, 44, 444):
    X = _stream(seed, 4000)
    rows, _ = _run(len(X), lambda k, X=X: dict(X[k], tx_rejected=False))
    P.LANE_AVOID_OFF_WIRE_AHEAD = 1000
    free, _ = _run(len(X), lambda k, X=X, rows=rows: dict(X[k], tx_rejected=False, road=rows[k][4]), follow=0.0)
    P.LANE_AVOID_OFF_WIRE_AHEAD = 3
    for k in range(1, len(X)):
      r = rows[k]
      if not r[0] or not rows[k - 1][0]:
        continue
      lo, hi = _range(r)
      # (the panda window goes first: where the incoming angle moves by more than its step the add follows as far as it lets it)
      if abs(round((r[1] - rows[k - 1][1]) * 10.0)) < 5:
        assert min(lo - 3, 0) <= r[3] <= max(hi + 3, 0), (seed, k, r, rows[k - 1])
      assert abs(r[3]) <= max(abs(free[k][3]), abs(rows[k - 1][3])) + 1
      n += r[3] != 0; lim += abs(free[k][3]) > abs(r[3]) + 2
  assert n > 2000 and lim > 200


@pytest.mark.usefixtures("_before_phase201")
def test_ahead_a_wheel_that_follows_gets_all_of_it_and_one_that_stands_does_not(ahead):
  rows, _ = _run(500, _curve())
  assert abs(rows[499][3]) >= 20 - PLAY
  rows, _ = _run(500, _curve(), follow=0.0)                         # the wheel stays where it is, a little on the outer side
  lo, hi = _range(rows[499])
  assert hi == 0 and lo - 3 <= rows[499][3] <= lo - 2 + PLAY


def test_ahead_the_play_takes_part_of_the_wheels_jitter(ahead):
  # the limit moves with the measured wheel (0.1 deg of sensor jitter: up to two steps, as the range is rounded toward the
  # request). It goes before the play as well as last, so the bus follows that jitter by PLAY steps less
  rows, _ = _run(600, lambda k: dict(_curve()(k), road=9.0 + 0.1 * (k // 4 % 2)), follow=0.0)
  q = [r[3] for r in rows[300:]]
  assert min(q) <= -10 and max(q) - min(q) <= 2 - PLAY


@pytest.mark.usefixtures("_before_phase201")
def test_ahead_a_pulse_while_the_share_comes_on_takes_no_gain(ahead):
  # the share comes on at up to 0.1 deg per frame, faster than the wheel follows: a pulse of 130 Nm found the bus 1 deg beyond
  # the wheel and took the gain down for the frames the window needs. With the limit there is nothing to take back
  inp = _curve(add=lambda k: min(0.08 * max(k - 500, 0), 3.0), tq=lambda k: -130.0 if k in (518, 519) else 0.0)
  low = {}
  for a in (1000, 3):
    P.LANE_AVOID_OFF_WIRE_AHEAD = a
    rows, _ = _run(620, inp)
    low[a] = rows[517][2] - min(r[2] for r in rows[518:540])
    assert rows[517][2] > 0.75 and abs(rows[619][3]) >= 30 - PLAY - 1
  assert low[1000] > 0.25 and low[3] <= 0.0, low


# ---- the panda oracle of Phase 183 with the shipped play and limit (its own file holds both off) ---------------------------

@pytest.mark.usefixtures("_before_phase203")
@pytest.mark.usefixtures("_before_phase201_env")
@pytest.mark.parametrize("case", ["gen45", "gen49", "env90step", "env120speed", "env140ramp"])
def test_panda_contract_and_strict_frames_as_shipped(panda, case):   # noqa: F811
  assert P.LANE_AVOID_OFF_WIRE_GENTLE and (P.LANE_AVOID_OFF_WIRE_PLAY, P.LANE_AVOID_OFF_WIRE_AHEAD) == (PLAY, 3)
  p183.test_panda_contract_and_strict_frames_with_the_add(panda, case, True)
