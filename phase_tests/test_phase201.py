"""Phase 201 (reports 224 / 226): the avoidance add leads the wheel by no more than a hand frame can take back
(values.py POST_STEP_BEYOND_LIMIT).

The avoidance add (Phase 183) and the pre-turn removal (Phase 182) move the bus angle away from the build's on frames
without a hand. A hand frame (every strict frame) has to bring the angle sent into the range between the build's angle
and the wheel at once, inside the panda window from the angle sent last; where the window is too small the gain goes to 0.
A single frame of raw torque from the road did that on the road with no hand, with the add alone on the bus. Now the add
stands at most clip(d - POST_STEP_BEYOND_MARGIN, POST_STEP_BEYOND_MIN, LANE_AVOID_OFF_WIRE_AHEAD) steps beyond that range
on frames without a hand (d = the governor's step of the frame): 3 / 2 / 1 / 1 steps for d >= 5 / 4 / 3 / <= 2; the lead
used falls at once and rises by one step after POST_STEP_BEYOND_RISE_FRAMES frames in a row above it. The pre-turn
removal is not limited: that step is the one of the build before in every state.

Pinned here: the shipped values and the table speed -> governor step -> lead; the three gain drops of drive f4 (12-22)
with their logged numbers - 1004.80 s is this case and is gone (not with the governor's step falling in the frame of the
pulse: the remainder), 666.65 s is not (the angle sent stood ON STEERING_ANGLE_2, inside the range: the limit changes
nothing) and 1017.10 s is not a cut of these steps at all (the gain arrives lowered); on drives through the whole
controller with a wheel that follows, two sensors up to 1.5 deg apart, road shocks of 1 - 3 frames and hands, at 30 - 120
km/h, also in rain mode, under the factory-LFA band and with a blinker: the limit on every frame without a hand with the
lead taken from literals, the removal step equal to the one with the switch off on the same state and inputs, what the
limit gives on the first hand frame where only the add stood on the bus and what is left; the add alone never farther
beyond the range than without the limit or than the lead (the angle sent can be: the step-level example); the held lead
at the speeds where it changes, with speed noise; the reason bit; the state (two attributes, written only with the switch
on); the kill."""
import hashlib
import inspect
import random
import types

import numpy as np
import pytest

import opendbc.car.hyundai.carcontroller as ccmod
from opendbc.car.hyundai.values import CarControllerParams as P
from phase_tests import test_phase183 as p183
from phase_tests.harness import Sim
from phase_tests.test_phase75 import panda   # noqa: F401 - the temp-dir build of the panda safety code

KPH = 1 / 3.6
C = ccmod.CarController
STEP_STATE = ("la_", "pto_")      # the state of the two steps (the held lead: la_ahead, la_ahead_run)
SWITCHES = ("POST_STEP_BEYOND_LIMIT", "POST_STEP_BEYOND_MARGIN", "POST_STEP_BEYOND_MIN", "POST_STEP_BEYOND_RISE_FRAMES",
            "POST_STEP_BEYOND_SUM")


def _lead(d):
  """the shipped lead for a governor step, from literals (margin 2, at least 1, at most 3)"""
  return 3 if d >= 5 else 2 if d == 4 else 1


@pytest.fixture
def _before_phase202():
  """the tests that ask for this fixture pin values of the build before Phase 202 (an angle exactly on a sensor's value
  is no longer read as across the wheel: the gain drop of 666.65 s is pinned below as driven, so are the first hand
  frames that lose the gain and the kill digest of 49635d9d2f): held off for those tests only, every other test of the
  file runs with it as shipped; its own tests are in test_phase202.py"""
  saved = P.POST_STEP_ON_WHEEL
  P.POST_STEP_ON_WHEEL = False
  yield
  P.POST_STEP_ON_WHEEL = saved


@pytest.fixture
def _before_phase203():
  """the digest of test_kill_is_the_build_before (message and controller state, written by 49635d9d2f) is that of the build
  before Phase 203 (within 2 s of a press the message gain goes to 0 while the bus angle stands a degree or more beyond the
  wheel, and the step keeps four values of its own on the controller): held off on that test. Also held off on
  test_the_state_after_a_passive_frame_a_rejected_echo_and_with_no_governor (it pins the attributes this phase adds to a
  controller: the step's own four are there too once it has run) and on
  test_panda_contract_and_strict_frames_with_the_limit (the builds with and without both angle steps frame by frame on
  strict frames: Phase 203 reads the angle sent, which is not the same angle in the two builds - the one can be at 0 on
  a frame where the other keeps its own gain, each at most its own message without Phase 203, which is what that test
  compares). Its own tests are in test_phase203.py"""
  saved = P.PULL_AWAY_CUT
  P.PULL_AWAY_CUT = False
  yield
  P.PULL_AWAY_CUT = saved


@pytest.fixture
def limit():
  saved = [getattr(P, k) for k in SWITCHES]
  P.POST_STEP_BEYOND_LIMIT, P.POST_STEP_BEYOND_MARGIN, P.POST_STEP_BEYOND_MIN, P.POST_STEP_BEYOND_RISE_FRAMES = True, 2, 1, 50
  P.POST_STEP_BEYOND_SUM = True
  yield
  for k, v in zip(SWITCHES, saved):
    setattr(P, k, v)


def test_shipped_values():
  assert P.POST_STEP_BEYOND_LIMIT is True and (P.POST_STEP_BEYOND_MARGIN, P.POST_STEP_BEYOND_MIN) == (2, 1)
  assert P.POST_STEP_BEYOND_RISE_FRAMES == 50 and P.POST_STEP_BEYOND_SUM is True
  assert P.POST_STEP_ON_WHEEL is True          # this file runs with Phase 202 as shipped (two tests hold it off by name)
  assert P.LANE_AVOID_OFF_WIRE_AHEAD == 3 and P.CORNER_PRETURN_OFF_WIRE and P.LANE_AVOID_RELEASE_OFF_WIRE
  # the hand tests and the press thresholds are not this phase's
  assert (P.LANE_AVOID_OFF_WIRE_HARD_NM, P.FAST_RETURN_NM, P.ACIGAIN_PRESS_RAW_NM, P.FAST_RETURN_TOP_NM) == (115.0, 120.0, 350.0, 280.0)


def test_the_lead_allowed_per_governor_step(limit):
  assert [C._post_beyond(d) for d in (1, 2, 3, 4, 5, 6, 49)] == [1, 1, 1, 2, 3, 3, 3] == [_lead(d) for d in (1, 2, 3, 4, 5, 6, 49)]
  P.POST_STEP_BEYOND_MIN = 0                                        # (selectable for measurement: no lead where d <= margin)
  assert [C._post_beyond(d) for d in (1, 2, 3, 4, 5, 6, 49)] == [0, 0, 1, 2, 3, 3, 3]
  P.POST_STEP_BEYOND_MARGIN = 1
  assert [C._post_beyond(d) for d in (1, 2, 3, 4, 5)] == [0, 1, 2, 3, 3]
  P.POST_STEP_BEYOND_MARGIN, P.POST_STEP_BEYOND_MIN = 9, 5          # never above Phase 190's limit
  assert C._post_beyond(4) == 3


def test_the_held_lead_falls_at_once_and_rises_one_step_after_the_frames(limit):
  cc = Sim().cc
  assert "la_ahead" not in vars(cc) and "la_ahead_run" not in vars(cc)          # not set in __init__: the kill writes nothing
  gov = lambda d: (d, 900, 0)
  assert cc._post_beyond_held(gov(3)) == 1 and (cc.la_ahead, cc.la_ahead_run) == (1, 0)     # nothing held: the frame's lead
  # the step rises to 5 (lead 3): one step after 50 frames in a row, the next after 50 more
  got = [cc._post_beyond_held(gov(5)) for _ in range(120)]
  assert got == [1] * 49 + [2] * 50 + [3] * 21 and (cc.la_ahead, cc.la_ahead_run) == (3, 0)
  # it falls at once, by as many steps as the frame's lead
  assert cc._post_beyond_held(gov(3)) == 1 and (cc.la_ahead, cc.la_ahead_run) == (1, 0)
  # a step that toggles (speed noise at a threshold) never completes the count: the smaller lead stays
  got = [cc._post_beyond_held(gov(4 if k % 7 else 3)) for k in range(400)]
  assert set(got) == {1} and cc.la_ahead_run < 7
  # one frame at the lower value restarts the count
  cc._post_beyond_held(gov(3))
  assert [cc._post_beyond_held(gov(4)) for _ in range(49)] == [1] * 49 and cc._post_beyond_held(gov(3)) == 1 and cc.la_ahead_run == 0
  assert [cc._post_beyond_held(gov(4)) for _ in range(50)] == [1] * 49 + [2]
  # no governor (TX_GOVERNOR killed): nothing held, Phase 190's lead as without the limit
  assert cc._post_beyond_held(None) == P.LANE_AVOID_OFF_WIRE_AHEAD and (cc.la_ahead, cc.la_ahead_run) == (None, 0)
  # RISE_FRAMES 0: the lead of the frame
  P.POST_STEP_BEYOND_RISE_FRAMES = 0
  assert [cc._post_beyond_held(gov(d)) for d in (3, 5, 4, 5, 2)] == [1, 3, 2, 3, 1] and cc.la_ahead_run == 0


# ====================================================================== the three gain drops of drive f4, logged numbers
def _steps(state, frames, on):
  """the two steps alone on a controller whose state is that of the frame before; frames: (build's bus angle deg, wheel,
  STEERING_ANGLE_2, governor step, envelope, raw torque Nm, build's gain, published share, published pre-turn add).
  Per frame (angle sent in 0.1 deg, gain, avoidance add, pre-turn shift)."""
  saved = P.POST_STEP_BEYOND_LIMIT
  P.POST_STEP_BEYOND_LIMIT = on
  try:
    cc = Sim().cc
    cc.la_w, cc.la_quiet = 1.0, P.LANE_AVOID_OFF_WIRE_QUIET_FRAMES
    for k, v in state.items():
      assert hasattr(cc, k), k
      setattr(cc, k, v)
    out = []
    for b0, wheel, s2, d_c, a_c, tq, gain, share, corner in frames:
      CS = types.SimpleNamespace(out=types.SimpleNamespace(leftBlinker=False, rightBlinker=False, steeringTorque=tq, vEgo=20.0),
                                 tx_rejected=False)
      cc._cc_sp.laneAvoidWithheldDeg, cc._cc_sp.cornerAheadAddDeg = share, corner
      gov = (d_c, a_c, int(round(b0 * 10.0)))
      g, b = cc._lane_avoid_bus(CS, gain, b0, wheel, s2, gov, False, abs(tq), True)
      g, b = cc._preturn_off_wire(CS, g, b, wheel, s2, gov, abs(tq) >= P.FAST_RETURN_NM, True)
      cc.frame += 1
      out.append((int(round(b * 10.0)), g, int(cc.la_q), int(cc.pto_c)))
    return out
  finally:
    P.POST_STEP_BEYOND_LIMIT = saved


def _inside(n, b0, wheel, s2):
  lo, hi = C._cc_hand_range(int(round(b0 * 10.0)), wheel, s2, True)
  return lo <= n - int(round(b0 * 10.0)) <= hi


# 1004.80 s, 70 km/h: frames 1004.78 / 1004.79 (no hand) and 1004.80 (one frame of 127 Nm, no hand on the wheel)
F4_1004 = (dict(la_q=7, la_bus_last_c=-148, pto_bus_last_c=-148, pto_b_last_c=-148, pto_b0_last_c=-155, pto_c=0),
           [(-15.2, -14.0, -14.5, 3, 282, 53.0, 1.0, 0.8342199921607971, 0.0),
            (-15.0, -14.0, -14.600000000000001, 3, 281, 80.0, 1.0, 0.8342331647872925, 0.0),
            (-14.9, -14.100000381469727, -14.8, 3, 285, 127.0, 1.0, 0.8343518972396851, 0.0)])


def test_f4_1004_80_the_pulse_finds_nothing_the_window_cannot_take_back():
  st, fr = F4_1004
  # as driven: the add stood 2 steps beyond STEERING_ANGLE_2, the wheel went 2 more in the frame of the pulse, window 3:
  # one step across the wheel, gain 0
  assert _steps(st, fr, False) == [(-145, 1.0, 7, 0), (-144, 1.0, 6, 0), (-147, 0.0, 2, 0)]
  assert not _inside(-147, *fr[2][:3])
  # with the limit (window 3, margin 2: one step of lead): the build's gain, the angle in the hand range
  on = _steps(st, fr, True)
  assert on == [(-145, 1.0, 7, 0), (-145, 1.0, 5, 0), (-148, 1.0, 1, 0)]
  assert _inside(-148, *fr[2][:3])


@pytest.mark.parametrize("margin,cut", [(0, True), (1, True), (2, False), (3, False)])
def test_f4_1004_80_needs_two_steps_of_margin(limit, margin, cut):
  P.POST_STEP_BEYOND_MARGIN = margin
  n, g, _, _ = _steps(*F4_1004, True)[2]
  assert (g == 0.0) is cut and _inside(n, *F4_1004[1][2][:3]) is not cut


def test_f4_1004_80_with_the_step_falling_in_the_frame_of_the_pulse_is_still_cut(limit):
  # the remainder: the same frames with the governor's step 4 on the two frames before the pulse and 3 on its frame (the
  # car crossing 61.3 km/h right there). The lead falls at once, but the add still stands at the old lead of 2 steps:
  # the frames as driven, one step across the wheel, gain 0
  st, fr = F4_1004
  fr = [f[:3] + (d,) + f[4:] for f, d in zip(fr, (4, 4, 3))]
  assert _steps(st, fr, True) == _steps(st, fr, False) == [(-145, 1.0, 7, 0), (-144, 1.0, 6, 0), (-147, 0.0, 2, 0)]
  P.POST_STEP_BEYOND_RISE_FRAMES = 0
  assert _steps(st, fr, True)[2] == (-147, 0.0, 2, 0)


# 666.65 s, 77 km/h: the second hand frame of a pulse (315 Nm, then 175 Nm). The angle sent last stood inside the range and
# the one sent stands inside it too, exactly on STEERING_ANGLE_2 (-24 x 0.1, a float just below -2.4): the gain test reads
# that as across the wheel. Not a lead: the limit does not act on hand frames and the message is the same with and without it.
F4_666 = (dict(la_q=3, la_bus_last_c=-27, pto_bus_last_c=-25, pto_b_last_c=-27, pto_b0_last_c=-30, pto_c=2, la_light_run=2,
               la_soft_run=2),
          [(-2.8, -1.2000000476837158, -1.9000000000000001, 2, 244, 315.0, 0.776, 0.3619568943977356, -0.19455412030220032),
           (-2.6, -1.2999999523162842, -2.4000000000000004, 2, 247, 175.0, 0.8160000000000001, 0.3527892529964447, -0.18542656302452087)])


@pytest.mark.usefixtures("_before_phase202")
def test_f4_666_65_is_not_a_lead_and_the_limit_leaves_it():
  st, fr = F4_666
  off, on = _steps(st, fr, False), _steps(st, fr, True)
  assert on == off
  assert [r[0] for r in off] == [-25, -24] and off[0][1] == 0.776 and off[1][2:] == (2, 0)     # the angles as logged
  assert _inside(-25, *fr[0][:3]) and _inside(-25, *fr[1][:3]) and _inside(-24, *fr[1][:3])   # nothing beyond the wheel
  assert -24 / 10.0 != fr[1][2] and abs(-24 / 10.0 - fr[1][2]) < 1e-12                          # on the sensor value
  assert off[1][1] < fr[1][6]                                                                  # and the gain was lowered


# 1017.10 s, 57 km/h: one frame of 125 Nm. The gain arrives at 0.204 (the controller's own and the zero-offset shift's);
# both steps hand it on, the angle stays on STEERING_ANGLE_2 inside the range.
F4_1017 = (dict(la_q=1, la_bus_last_c=-21, pto_bus_last_c=-11, pto_b_last_c=-21, pto_b0_last_c=-22, pto_c=10),
           [(-2.2, -1.0, -1.1, 4, 403, -4.0, 1.0, 0.06560060381889343, -0.9871359467506409),
            (-1.8, -1.0, -1.1, 4, 405, 125.0, 0.20400000000000001, 0.06926462054252625, -0.9874497652053833)])


def test_f4_1017_10_is_not_a_cut_of_these_steps():
  st, fr = F4_1017
  off, on = _steps(st, fr, False), _steps(st, fr, True)
  assert on == off == [(-11, 1.0, 1, 10), (-11, 0.20400000000000001, 1, 6)]
  assert _inside(-11, *fr[1][:3])


# ====================================================================== drives through the whole controller
def _state(cc):
  return {k: v for k, v in vars(cc).items() if k.startswith(STEP_STATE)}


def _put(cc, st):
  for k in [k for k in vars(cc) if k.startswith(STEP_STATE) and k not in st]:
    delattr(cc, k)
  vars(cc).update(st)


@pytest.fixture
def rec(monkeypatch, limit):
  """every controller records what the two steps got and gave this frame (t201), and - same state, same inputs - what they
  give with the limit off, and what the removal step alone gives with the switch off on the state and the message the add
  left it (the clones of Phase 145 do not run the steps)"""
  la, pt = C._lane_avoid_bus, C._preturn_off_wire

  def la_(self, CS, gain_tx, bus_tx, wheel, s2, gov_can, grip, tqa, active):
    if self.p145_kind is None:
      self.t201 = dict(b0=bus_tx, g0=gain_tx, gov=gov_can, wheel=wheel, s2=s2, b0_last=self.pto_b0_last_c, n_prev=self.pto_bus_last_c,
                       cap=self.pto_gain_cap, la=(CS, gain_tx, bus_tx, wheel, s2, gov_can, grip, tqa, active),
                       la_ref=self.la_bus_last_c, q0=int(self.la_q), k0=int(self.pto_c), st=_state(self))
    return la(self, CS, gain_tx, bus_tx, wheel, s2, gov_can, grip, tqa, active)

  def pt_(self, CS, gain_tx, bus_tx, wheel, s2, gov_can, hand, active):
    rec_ = self.p145_kind is None and P.POST_STEP_BEYOND_LIMIT
    mid = _state(self) if rec_ else None
    r = pt(self, CS, gain_tx, bus_tx, wheel, s2, gov_can, hand, active)
    if rec_:
      t = self.t201
      t.update(hand=bool(hand) or s2 is None, act=bool(active), rej=bool(CS.tx_rejected), g=r[0], n=r[1], q=int(self.la_q),
               why=int(self.la_why), pto=int(self.pto_c), A=getattr(self, 'la_ahead', None), run=getattr(self, 'la_ahead_run', None))
      after = _state(self)
      # the removal step does not read the switch: the state and the message the add left it, the switch off
      _put(self, mid)
      P.POST_STEP_BEYOND_LIMIT = False
      assert pt(self, CS, gain_tx, bus_tx, wheel, s2, gov_can, hand, active) == r and _state(self) == after, t
      for on in (False, True):       # the limit off, then on again: the second proves that the state was put back whole
        _put(self, t['st'])
        P.POST_STEP_BEYOND_LIMIT = on
        g1, b1 = la(self, *t['la'])
        o = pt(self, CS, g1, b1, wheel, s2, gov_can, hand, active)
        t['off' if not on else 'again'] = (o[0], o[1], int(self.la_q), int(self.pto_c))
      assert t['again'] == (r[0], r[1], t['q'], t['pto']) and _state(self) == after
    return r

  monkeypatch.setattr(C, "_lane_avoid_bus", la_)
  monkeypatch.setattr(C, "_preturn_off_wire", pt_)
  yield


def _drive(seed, n, v_kph, rough=False, on=True, extra=None):
  """a drive with a wheel that follows the bus angle (4 frames of delay, a first-order lag) and two sensors that differ by a
  constant and, while the wheel moves, by its speed (up to 1.5 deg); the request moves between curves, the pre-turn add and
  the share come and go. Events: a road shock (1 - 3 frames of 125 - 400 Nm; rough: the wheel jumps up to 0.5 deg with it),
  a hand that ramps up or grabs at once and holds or turns the wheel, a wheel that does not follow for a while.
  extra(k): more inputs of the frame (wiper, blinker, lfa_state).
  Per frame the record of the fixture (rec) or, without it, (active, bus, gain)."""
  P.POST_STEP_BEYOND_LIMIT = on
  rng = random.Random(seed)
  s = Sim(); rows = []
  base = corner = share = w = diff = 0.0
  base_t = corner_t = share_t = 0.0
  bias = rng.uniform(-0.3, 0.3)
  past = [0.0] * 4
  ev, left, t, amp, ln, sg = "none", 0, 0, 0.0, 1, 1.0
  for k in range(n):
    if left <= 0:
      left, t = rng.randint(60, 220), 0
      ev = rng.choice(["none", "none", "shock", "shock", "shock", "shock", "ramp", "step", "turn", "stand"])
      base_t = rng.choice([0.0, 2.0, -2.0, 6.0, -6.0])
      corner_t = rng.choice([0.0, 0.0, 1.0, -1.0, 0.5, -0.5])
      share_t = rng.choice([0.0, 0.8, -0.8, 1.6, -1.6, 3.0, -3.0])
      sg, amp, ln = rng.choice([1.0, -1.0]), rng.uniform(125.0, 400.0), rng.randint(1, 3)
    left -= 1; t += 1
    base += max(min(base_t - base, 0.03), -0.03)
    corner += max(min(corner_t - corner, 0.01), -0.01)
    share += max(min(share_t - share, 0.1), -0.1)
    tq, held, w0 = rng.uniform(-30.0, 30.0), False, w
    if ev == "shock" and 30 <= t < 30 + ln:
      tq = sg * amp
      if rough and t == 30:
        w += rng.choice([1.0, -1.0]) * 0.1 * rng.randint(0, 5)
    elif ev == "ramp" and t >= 30:
      tq, held = sg * min(15.0 * (t - 30), 300.0), True
    elif ev == "step" and t >= 30:
      tq, held = sg * 200.0, True
    elif ev == "turn" and t >= 30:
      tq, held = sg * 180.0, True
      w += sg * 0.03
    if not held and ev != "stand":
      w += max(min(0.01 / 0.07 * (past[0] - w), 0.08), -0.08)
    diff += 0.3 * (max(min(12.0 * (w - w0), 1.2), -1.2) - diff)
    wheel, s2 = round(w * 10.0) / 10.0, round((w + bias + diff) * 10.0) * 0.1      # (STEERING_ANGLE_2 as the CAN parser gives it)
    x = extra(k) if extra else {}
    s.step(v=v_kph * KPH, tq=tq, wheel=wheel, mdps_angle_2=s2, cmd=base + corner, corner_ahead_add_deg=corner,
           lane_avoid_withheld_deg=share, cruise_enabled=True, lane_prob_min=1.0, **dict(dict(lfa_state=0), **x))
    m = s.lkas_alt(); act = m["LKAS_ANGLE_ACTIVE"] == 2
    past.append(float(m["ADAS_StrAnglReqVal"]) if act else w); past.pop(0)
    if hasattr(s.cc, "t201"):
      rows.append(dict(s.cc.t201, k=k, tq=tq, ev=ev, rain=bool(s.cc.rain_active or s.cc.rain_w > 0.0), band=bool(s.cc.gw_band_prev),
                       blinker=bool(x.get("blinker"))))
    else:
      rows.append((act, float(m["ADAS_StrAnglReqVal"]), float(m["ADAS_ACIAnglTqRedcGainVal"]) if act else 0.0))
  return rows, s


def _hr(r):
  """the range between the build's angle and the wheel in both angle frames, absolute (0.1 deg)"""
  b = int(round(r['b0'] * 10.0)); lo, hi = C._cc_hand_range(b, r['wheel'], r['s2'], True)
  return b + lo, b + hi


def _dist(x, lo, hi):
  return max(lo - x, x - hi, 0)


def _win(r):
  """the panda window of the frame from the angle sent last, as the last step takes it"""
  d, a, _ = r['gov']; b = int(round(r['b0'] * 10.0))
  if r['b0_last'] is not None:
    d = max(d, abs(b - r['b0_last']))
  a = max(a, abs(b))
  return max(r['n_prev'] - d, -a), min(r['n_prev'] + d, a), d


def _ok(r):
  return bool(r.get('act')) and r['gov'] is not None and r['n_prev'] is not None and not r['rej'] and r['g0'] is not None


def _look(rows):
  """the counts of a drive, with the limit's rules asserted on every frame"""
  c = dict(free=0, lead=0, held_back=0, first=0, unreached=0, cut=0, on_sensor=0, less=0, jump=0, removal=0, add_only=0,
           add_only_un=0, gated_held=0, sum_farther=0, sum_out=0)
  N = P.POST_STEP_BEYOND_RISE_FRAMES
  for k in range(1, len(rows)):
    r, p = rows[k], rows[k - 1]
    if not _ok(r):
      continue
    n = int(round(r['n'] * 10.0)); lo, hi = _hr(r); wlo, whi, d = _win(r); b = int(round(r['b0'] * 10.0))
    # ---- the removal's state: the shift it keeps is the angle sent less the build's angle and the add
    assert r['pto'] == n - b - r['q'], (k, r)
    # ---- the lead held, from literals: the frame's when it is not above the one held (or nothing is held), else the one
    # held, one step more on the frame that completes RISE_FRAMES in a row above it
    L = _lead(r['gov'][0]); pA = p.get('A') if (p.get('act') and p.get('gov') is not None) else None
    if pA is None or L <= pA:
      assert (r['A'], r['run']) == (L, 0), (k, L, pA, r)
    else:
      assert (r['A'], r['run']) == ((pA + 1, 0) if p['run'] == N - 1 else (pA, p['run'] + 1)), (k, L, pA, p['run'], r)
    A = r['A']
    if wlo > whi:
      continue
    noff = int(round(r['off'][1] * 10.0)); qoff = r['off'][2]
    if not r['hand']:
      # ---- a frame without a hand: the add at most A steps beyond the range, or as near to that as its own window (from
      # the angle this step gave last) lets it; the angle sent inside the last step's window
      assert wlo <= n <= whi, (k, r)
      sa = b + r['q']; rlo, rhi = min(lo - A, b), max(hi + A, b)
      if P.POST_STEP_BEYOND_SUM and A < 3 and r['k0'] < 0:
        # the removal's shift of the frame before stands the other way: Phase 190's 3 steps, as far as both together
        # stay within the lead on the add's side
        rhi = min(max(hi + 3, b), max(rhi, hi + A - r['k0']))
      elif P.POST_STEP_BEYOND_SUM and A < 3 and r['k0'] > 0:
        rlo = max(min(lo - 3, b), min(rlo, lo - A - r['k0']))
      qlo, qhi = max(r['la_ref'] - r['gov'][0], -r['gov'][1]), min(r['la_ref'] + r['gov'][0], r['gov'][1])
      if qlo <= b + r['q0'] <= qhi:
        assert rlo <= sa <= rhi or (sa == qlo and rhi < qlo) or (sa == qhi and rlo > qhi), (k, sa, (rlo, rhi), (qlo, qhi), r)
      else:
        c['jump'] += 1                # (the build's own angle left the window with last frame's add on it: a resync)
      c['free'] += 1; c['lead'] += _dist(sa, lo, hi) > 0; c['held_back'] += r['q'] != qoff
      c['gated_held'] += r['q'] != qoff and (r['rain'] or r['band'] or r['blinker'])
      # ---- same state, same inputs: the add alone never farther beyond the range than without the limit or than the lead;
      # the gain is the one without it (the build's, or the climb back after a cut); the removal's shift on top of the add
      # is counted where the angle sent stands farther out than without the limit
      assert _dist(sa, lo, hi) <= max(_dist(b + qoff, lo, hi), A), (k, sa, qoff, (lo, hi), r)
      c['sum_out'] = max(c['sum_out'], _dist(n, lo, hi) - max(_dist(noff, lo, hi), A))
      assert r['g'] == r['off'][0], (k, r)
      c['less'] += _dist(sa, lo, hi) < _dist(b + qoff, lo, hi)
      c['sum_farther'] += _dist(n, lo, hi) > max(_dist(noff, lo, hi), A)
      continue
    if r['g'] != r['off'][0] or n != noff:
      raise AssertionError(("a hand frame differs from the one without the limit", k, r))
    if p.get('hand') or not _ok(p) or r['cap'] is not None:
      continue
    # ---- the first hand frame after a frame without one, no climb back in progress
    c['first'] += 1
    reach = max(lo, wlo) <= min(hi, whi)
    on_s2 = n / 10.0 != r['s2'] and abs(n - r['s2'] * 10.0) < 1e-6
    only = p['pto'] == 0              # the add alone stood on the bus (the removal's shift was 0): this phase's case
    c['add_only'] += only
    if reach:
      # where the window reaches the range: the angle in it, the gain the build's - but for an angle exactly on
      # STEERING_ANGLE_2, which the gain test can read as across it (the drop of 666.65 s on drive f4)
      assert lo <= n <= hi, (k, n, (lo, hi), r)
      assert r['g'] == r['g0'] or (on_s2 and r['g'] == 0.0), (k, r)
      c['on_sensor'] += r['g'] != r['g0']
    else:
      c['unreached'] += 1; c['cut'] += r['g'] < r['g0'] - 1e-9
      if not only:
        c['removal'] += 1             # the removal's own lead: not limited, as in the build before
        continue
      # what is left with the add alone: the end of the range moved in by more than the window less the lead held, in
      # this one frame
      c['add_only_un'] += 1
      plo, phi = _hr(p); pn = r['n_prev']; pb = int(round(p['b0'] * 10.0)); pA = p['A']
      move = max(phi - hi, lo - plo, 0)
      if min(plo - pA, pb) <= pn <= max(phi + pA, pb) and whi - wlo == 2 * d:
        assert pA + move > d, (k, pA, move, d, r, p)
  return c


def _look_off(rows):
  """the first hand frames of a drive on which the add alone stood on the bus the frame before: (all, the window does not
  reach the range, of those with the gain below the build's)"""
  first = un = cut = 0
  for k in range(1, len(rows)):
    r, p = rows[k], rows[k - 1]
    if not (_ok(r) and _ok(p) and r['hand'] and not p['hand'] and r['cap'] is None and p['pto'] == 0):
      continue
    lo, hi = _hr(r); wlo, whi, _ = _win(r); reach = max(lo, wlo) <= min(hi, whi); low = r['g'] < r['g0'] - 1e-9
    first += 1; un += not reach; cut += low and not reach
  return first, un, cut


def _sum(drives):
  tot = dict()
  for rows in drives:
    for a, b in _look(rows).items():
      tot[a] = max(tot.get(a, 0), b) if a == 'sum_out' else tot.get(a, 0) + b
  return tot

# measured on this version (bounds with room; the measured values are in the comments of the tests)
IN_STATE = dict(rain=4000, band=1500, blinker=1000)
NOISE_MORE = 5
ORACLE_DIFF = dict(gen45=500, gen49=400, env50step=1000, env60step=1000, env60ramp=800)   # (measured 956 / 672 / 1300 / 1300 / 1000)


@pytest.mark.parametrize("v", [30.0, 50.0, 70.0, 90.0, 120.0])
def test_the_limit_on_every_frame_and_the_first_hand_frame(rec, v):
  tot = _sum(_drive(1970 + seed, 6000, v)[0] for seed in (1, 2))
  assert tot['free'] > 6000 and tot['first'] >= 40 and tot['lead'] > 1000, tot
  if v <= 50.0:
    # a window of 5 steps or more: the lead is Phase 190's own 3 steps, nothing is held back
    assert tot['held_back'] == 0 and tot['less'] == 0, tot
  else:
    assert tot['held_back'] > 1000 and tot['less'] == tot['held_back'], tot      # (measured 2398 / 2349 / 1878 of 9400)
  # same state, same inputs: the angle sent (the removal on top of the add) never farther beyond the range than without
  # the limit or than the lead, on any frame without a hand
  assert tot['sum_farther'] == 0 and tot['sum_out'] <= 0, tot
  # a wheel that moves at up to 0.08 deg per frame and a road pulse that does not move it. Where the add alone stood on the
  # bus the frame before (11 - 13 first hand frames per speed), the window reaches the range up to 90 km/h (_look then
  # asserts the angle in the range and the build's gain); at 120 km/h one step of lead is the whole window and the
  # range's end moving in that one frame is too much on 1. The removal's own lead is not limited: the first hand frames
  # it leaves unreached are counted apart (0 / 1 / 5 / 9 / 16 at 30 / 50 / 70 / 90 / 120 km/h) and are the build's
  assert tot['add_only'] >= 10 and tot['add_only_un'] <= (0 if v <= 90.0 else 2), tot
  assert tot['cut'] <= tot['unreached'] == tot['add_only_un'] + tot['removal'], tot


def _record_only(monkeypatch):
  la, pt = C._lane_avoid_bus, C._preturn_off_wire

  def la_(self, CS, gain_tx, bus_tx, wheel, s2, gov_can, grip, tqa, active):
    if self.p145_kind is None:
      self.t201 = dict(b0=bus_tx, g0=gain_tx, gov=gov_can, wheel=wheel, s2=s2, b0_last=self.pto_b0_last_c, n_prev=self.pto_bus_last_c,
                       cap=self.pto_gain_cap)
    return la(self, CS, gain_tx, bus_tx, wheel, s2, gov_can, grip, tqa, active)

  def pt_(self, CS, gain_tx, bus_tx, wheel, s2, gov_can, hand, active):
    r = pt(self, CS, gain_tx, bus_tx, wheel, s2, gov_can, hand, active)
    if self.p145_kind is None:
      self.t201.update(hand=bool(hand) or s2 is None, act=bool(active), rej=bool(CS.tx_rejected), g=r[0], n=r[1], pto=int(self.pto_c),
                       rain=False, band=False)
    return r

  monkeypatch.setattr(C, "_lane_avoid_bus", la_)
  monkeypatch.setattr(C, "_preturn_off_wire", pt_)


def test_without_the_limit_the_same_drives_lose_the_gain(monkeypatch, limit):
  # (the record alone, no second pass: the limit off for the whole drive)
  _record_only(monkeypatch)
  un = {}
  for on in (False, True):
    tot = [0, 0, 0]
    for v in (70.0, 90.0, 120.0):
      for seed in (1, 2, 5, 6):
        tot = [a + b for a, b in zip(tot, _look_off(_drive(1970 + seed, 6000, v, on=on)[0]))]
    un[on] = tot
  # first hand frames with the add alone on the bus the frame before (about 70 in these drives). Without the limit the
  # window does not reach the range on 8 of them (1 at 70 km/h, 7 at 120); with it on 1 (120 km/h, a window of one step)
  assert un[False][0] >= 50 and un[False][1] >= 5 and 1 <= un[False][2] <= un[False][1], un
  assert un[True][0] >= 50 and un[True][1] <= 2 and un[True][2] <= un[True][1] and 3 * un[True][1] <= un[False][1], un


@pytest.mark.parametrize("v", [50.0, 70.0, 90.0, 120.0])
def test_what_is_left_a_wheel_that_jumps_in_the_frame_of_the_pulse(rec, v):
  # the wheel goes up to 0.5 deg with the pulse: no margin covers that. _look asserts the bound that holds - a first hand
  # frame the window does not reach, with the add alone on the bus, had the range's end move in by more than the window
  # less the lead held
  tot = _sum(_drive(1970 + seed, 6000, v, rough=True)[0] for seed in (3, 4))
  assert tot['first'] >= 40 and tot['free'] > 6000 and tot['sum_farther'] == 0, tot
  assert tot['cut'] <= tot['unreached'] == tot['add_only_un'] + tot['removal'], tot


EXTRA = dict(rain=lambda k: dict(wiper=True, wiper_mode=2) if k >= 300 else {},
             band=lambda k: dict(lfa_state=2) if 300 <= k % 800 < 600 else {},
             blinker=lambda k: dict(blinker=True) if 300 <= k % 800 < 500 else {})


@pytest.mark.parametrize("v", [50.0, 70.0, 90.0])
@pytest.mark.parametrize("state", ["rain", "band", "blinker"])
def test_the_limit_in_rain_mode_under_the_lfa_band_and_with_a_blinker(rec, state, v):
  # the wiper on LOW from frame 300 (rain mode 5 s later), the factory LFA active for 3 s of every 8 (the follow band),
  # a blinker for 2 s of every 8: every rule of _look holds on every frame (the lead from literals, the add inside it,
  # the angle sent not farther out than without the limit), the removal step is the one with the switch off (rec).
  # In these states the add is on its way off the bus and the limit did not bind on a frame of the state itself in these
  # drives (0 of 5201 / 2200 / 1500 frames); that it does bind there is pinned at step level below
  rows, _ = _drive(1977, 6000, v, extra=EXTRA[state])
  c = _look(rows)
  in_state = sum(1 for r in rows if _ok(r) and r[state])
  assert in_state > IN_STATE[state], (in_state, c)
  assert c['free'] > 3000 and c['sum_farther'] == 0, c
  assert (c['held_back'] == 0) if v <= 50.0 else (c['held_back'] > 100), c       # (rain 135 / 134, band 958, blinker 1031 / 1014)


@pytest.mark.parametrize("gate", [{}, dict(gw_band_prev=True), dict(rain_active=True), dict(rain_w=1.0)],
                         ids=["none", "band", "rain_active", "rain_w"])
def test_the_limit_binds_in_the_gate_states_too(limit, gate):
  # the build's angle 10.0 with both sensors on it, governor step 3 (lead 1), an add of -3 standing from a wider window:
  # with the limit it comes in to -1 at once in every state (under the band and in rain the add is then taken off at the
  # slow rate from there); without it the 3 steps stay
  st = dict(la_q=-3, la_bus_last_c=97, pto_bus_last_c=97, pto_b_last_c=97, pto_b0_last_c=100, pto_c=0, frame=1, **gate)
  fr = [(10.0, float(np.float32(10.0)), 10.0, 3, 300, 0.0, 1.0, -0.5, 0.0)] * 2
  assert _steps(st, fr, True) == [(99, 1.0, -1, 0)] * 2
  assert _steps(st, fr, False) == [(97, 1.0, -3, 0)] * 2


# ====================================================================== the pieces
def _stand(v_kph, share, n=400, corner=0.0, wheel=10.8, cmd=10.0, **kw):
  """a wheel that stands at `wheel` under a request of `cmd` plus the pre-turn add; rows (bus 0.1 deg, add, shift, reason
  bits, gain, active, steps the bus stands beyond the range between the build's angle and the wheel, the same for the add
  alone, the lead held and its count)"""
  s = Sim(); rows = []
  for k in range(n):
    x = {a: (b(k) if callable(b) else b) for a, b in kw.items()}
    c = corner(k) if callable(corner) else corner
    s.step(wheel=wheel, mdps_angle_2=wheel, cmd=cmd + c, corner_ahead_add_deg=c, lane_avoid_withheld_deg=share(k) if callable(share) else share,
           cruise_enabled=True, lane_prob_min=1.0, lfa_state=0, **dict(dict(v=v_kph * KPH), **x))
    m = s.lkas_alt(); bus = int(round(float(m["ADAS_StrAnglReqVal"]) * 10.0)); q, pto = int(s.cc.la_q), int(s.cc.pto_c)
    lo, hi = C._cc_hand_range(bus - q - pto, float(np.float32(wheel)), wheel, True)      # (the wheel as carState carries it)
    b = bus - q - pto
    rows.append((bus, q, pto, int(s.cc.la_why), float(m["ADAS_ACIAnglTqRedcGainVal"]), m["LKAS_ANGLE_ACTIVE"] == 2,
                 _dist(bus, b + lo, b + hi), _dist(b + q, b + lo, b + hi), getattr(s.cc, 'la_ahead', None), getattr(s.cc, 'la_ahead_run', None)))
  return rows, s


def _d(v_kph):
  """the governor's step at a speed (0.1 deg)"""
  s = Sim(); got = []; la = C._lane_avoid_bus
  try:
    C._lane_avoid_bus = lambda self, CS, g, b, w, s2, gov, *a: (got.append(gov), la(self, CS, g, b, w, s2, gov, *a))[1]
    for _ in range(50):
      s.step(v=v_kph * KPH, wheel=5.0, mdps_angle_2=5.0, cmd=5.0, cruise_enabled=True, lane_prob_min=1.0, lfa_state=0)
  finally:
    C._lane_avoid_bus = la
  return got[-1][0]


SPEEDS = (30.0, 40.0, 46.0, 48.0, 50.0, 57.0, 60.0, 62.0, 70.0, 72.0, 77.0, 90.0, 91.0, 100.0, 120.0)


def test_the_table_speed_governor_step_lead(limit):
  # the figures of the values.py comment: the governor's step by speed, the lead it gives (MIN 1 as shipped, MIN 0)
  assert [_d(v) for v in SPEEDS] == [12, 6, 5, 4, 5, 4, 4, 3, 3, 2, 2, 2, 1, 1, 1]
  assert [C._post_beyond(_d(v)) for v in SPEEDS] == [3, 3, 3, 2, 3, 2, 2, 1, 1, 1, 1, 1, 1, 1, 1] == [_lead(_d(v)) for v in SPEEDS]
  P.POST_STEP_BEYOND_MIN = 0
  assert [C._post_beyond(_d(v)) for v in SPEEDS] == [3, 3, 3, 2, 3, 2, 2, 1, 1, 0, 0, 0, 0, 0, 0]
  # the speeds where the step, and with it the lead, changes (the lower side, the upper side)
  assert [(_d(v - 0.02), _d(v + 0.02)) for v in (46.14, 50.00, 54.56, 61.29, 71.67)] == [(5, 4), (4, 5), (5, 4), (4, 3), (3, 2)]


@pytest.mark.parametrize("v,A", [(30.0, 3), (60.0, 2), (75.0, 1), (100.0, 1), (120.0, 1)])
def test_a_share_on_a_wheel_that_stands_leads_it_by_the_allowed_steps_and_says_so(limit, v, A):
  # the request 10 deg, the wheel 0.4 deg short of it, a share of 2 deg toward the wheel and beyond
  assert _lead(_d(v)) == A
  rows, _ = _stand(v, -2.0, wheel=9.6)
  r = rows[-1]
  assert r[5] and r[2] == 0 and r[1] < 0 and max(A - P.LANE_AVOID_OFF_WIRE_PLAY, 0) <= r[6] <= A, (A, r)
  assert all(x[6] <= A for x in rows[50:]) and r[8:] == (A, 0)
  assert r[3] & ccmod.LSB_WHEEL                                # the reason bit: held back against the wheel
  assert max(abs(a[1] - b[1]) for a, b in zip(rows[1:], rows[:-1])) <= 1
  P.POST_STEP_BEYOND_LIMIT = False
  off = _stand(v, -2.0, wheel=9.6)[0][-1]
  assert off[6] >= P.LANE_AVOID_OFF_WIRE_AHEAD - P.LANE_AVOID_OFF_WIRE_PLAY and off[6] >= r[6] and abs(off[1]) >= abs(r[1])
  assert off[8:] == (None, None)                               # the kill: the held lead is never written


@pytest.mark.parametrize("v", [100.0, 120.0])
def test_min_0_no_lead_where_the_window_is_the_margin_or_less(limit, v):
  P.POST_STEP_BEYOND_MIN = 0
  rows, _ = _stand(v, -2.0, wheel=9.6)
  assert rows[-1][5] and all(x[6] == 0 for x in rows[50:]) and rows[-1][8:] == (0, 0)


@pytest.mark.parametrize("sg", [1.0, -1.0])
def test_the_removal_is_not_limited(limit, sg):
  # 60 km/h. A pre-turn add of 1.5 deg, the wheel has followed half of it: taking all of it off puts the bus 0.8 deg beyond
  # the wheel - with the limit on as with it off, frame by frame. With a share the same way the add keeps its lead on
  # its own angle and the removal takes all of the pre-turn add off on top, as it does without the limit
  kw = dict(corner=sg * 1.5, wheel=sg * 10.8, cmd=sg * 10.0)
  alone = _stand(60.0, 0.0, **kw)[0]
  both = _stand(60.0, -sg * 2.0, **kw)[0]
  other = _stand(60.0, sg * 2.0, **kw)[0]
  assert alone[-1][1] == 0 and alone[-1][2] == -sg * 15 and alone[-1][6] >= 6, alone[-1]
  assert both[-1][2] == -sg * 15 and both[-1][1] * sg < 0 and both[-1][7] <= 2 == _lead(_d(60.0)), both[-1]
  P.POST_STEP_BEYOND_LIMIT = False
  assert [r[:7] for r in _stand(60.0, 0.0, **kw)[0]] == [r[:7] for r in alone]
  assert _stand(60.0, -sg * 2.0, **kw)[0][-1][2] == both[-1][2]
  assert _stand(60.0, sg * 2.0, **kw)[0][-1][2] == other[-1][2] == -sg * 15       # (a share the other way: the same)


def test_the_removal_step_has_no_part_of_the_limit():
  src = inspect.getsource(C._preturn_off_wire)
  assert "POST_STEP_BEYOND" not in src and "_post_beyond" not in src and "la_ahead" not in src
  assert "_post_beyond_held(gov_can) if P.POST_STEP_BEYOND_LIMIT else P.LANE_AVOID_OFF_WIRE_AHEAD" in inspect.getsource(C._lane_avoid_bus)


@pytest.mark.parametrize("gate", ["none", "band", "rain_active", "rain_w"])
def test_the_removal_in_the_gate_states_is_the_one_without_the_limit(gate):
  # the build's angle 4.3 deg, the wheel on the far side (4.5), the bus at 3.7 from a removal of 0.6 deg, window 3: under
  # the factory-LFA band the shift goes back at the build's step, else the removal goes on - the same with the switch
  # on and off (limited, both stopped at 4.0)
  out = {}
  for on in (True, False):
    saved = P.POST_STEP_BEYOND_LIMIT
    P.POST_STEP_BEYOND_LIMIT = on
    try:
      cc = Sim().cc
      cc._cc_sp.cornerAheadAddDeg = 1.0
      cc.pto_c, cc.pto_bus_last_c, cc.pto_b_last_c, cc.pto_b0_last_c = -6, 37, 43, 43
      if gate == "band":
        cc.gw_band_prev = True
      elif gate == "rain_active":
        cc.rain_active = True
      elif gate == "rain_w":
        cc.rain_w = 1.0
      g, b = cc._preturn_off_wire(types.SimpleNamespace(tx_rejected=False), 0.5, 4.3, 4.5, 4.5, (3, 900, 43), False, True)
      out[on] = (g, int(round(b * 10.0)), int(cc.pto_c))
    finally:
      P.POST_STEP_BEYOND_LIMIT = saved
  assert out[True] == out[False] == ((0.5, 38, -5) if gate == "band" else (0.5, 36, -7)), out


def test_a_removal_the_other_way_the_add_keeps_its_lead_and_the_angle_sent_is_not_farther_out(limit):
  # the build's angle 1.0, both sensors 0.9 (range 0.9 - 1.0), governor step 3 (lead 1), an add of -3 and a removal of +3
  # standing: without the limit they cancel. Limited on its own (POST_STEP_BEYOND_SUM off) the add is held to -2 and the
  # removal, which is not limited, keeps +3: the angle sent stands one step beyond the range on the build's side, where
  # it stood inside without the limit. As shipped the add keeps its 3 steps there (both together are inside the range):
  # the message without the limit
  st = dict(la_q=-3, la_bus_last_c=7, pto_bus_last_c=10, pto_b_last_c=7, pto_b0_last_c=10, pto_c=3)
  fr = [(1.0, float(np.float32(0.9)), 9 * 0.1, 3, 300, 0.0, 1.0, -0.3, -0.3)]
  lo, hi = C._cc_hand_range(10, fr[0][1], fr[0][2], True)
  assert (10 + lo, 10 + hi) == (9, 10)
  assert _steps(st, fr, False) == _steps(st, fr, True) == [(10, 1.0, -3, 3)]
  P.POST_STEP_BEYOND_SUM = False
  assert _steps(st, fr, True) == [(11, 1.0, -2, 3)]
  assert _dist(11, 9, 10) == 1 == _lead(3) and _dist(10, 9, 10) == 0          # the angle sent: 1 step out, against inside
  assert _dist(10 - 2, 9, 10) == 1 and _dist(10 - 3, 9, 10) == 2               # the add alone: 1 step out, against 2


def test_a_removal_the_other_way_and_a_pulse_the_add_held_back_alone_would_lose_the_gain(limit):
  # 80 km/h (governor step 2, lead 1). The build's angle 4.8, the wheel 0.3 deg below it, the removal of a pre-turn add of
  # 0.8 deg standing (-8: the bus 0.5 deg below the wheel's side of the range without an add) and a share of 1.5 deg the
  # other way. Without the limit the add stands 3 steps beyond the build's side and the bus at 4.3; a pulse of 125 Nm
  # brings it to 4.5, into the range, with the build's gain. Limited on its own the add is 1, the bus 4.1: the window of
  # 2 steps does not reach the range, gain 0 - a cut the build before does not have. As shipped: the build's frames
  b = 48
  st = dict(la_q=3, la_bus_last_c=b + 3, pto_bus_last_c=b - 5, pto_b_last_c=b + 3, pto_b0_last_c=b, pto_c=-8)
  w, s2 = float(np.float32((b - 3) / 10.0)), (b - 3) * 0.1
  fr = [(b / 10.0, w, s2, 2, 300, 0.0, 1.0, 1.5, 0.8)] * 8 + [(b / 10.0, w, s2, 2, 300, 125.0, 1.0, 1.5, 0.8)]
  off = _steps(st, fr, False)
  assert off == [(43, 1.0, 3, -8)] * 8 + [(45, 1.0, 1, -4)] and _inside(45, *fr[8][:3])
  assert _steps(st, fr, True) == off
  P.POST_STEP_BEYOND_SUM = False
  alone = _steps(st, fr, True)
  assert alone == [(41, 1.0, 1, -8)] * 8 + [(43, 0.0, 0, -5)] and not _inside(43, *fr[8][:3])


def test_a_removal_the_other_way_on_a_standing_wheel_through_the_whole_controller(limit):
  # the same state through the whole controller: 70 km/h (governor step 3, lead 1), a wheel that stands, a share of
  # -2.0 deg and the removal of a pre-turn add of -0.8 deg standing the other way (+8 steps). As shipped the add stands
  # 2 steps beyond the range - above the lead held: the bound on the add alone is Phase 190's there - and the angle sent
  # 2, both as without the limit. Limited on its own the add stands 1 step out and the angle sent 3: farther than
  # without the limit
  assert _lead(_d(70.0)) == 1

  def look():
    rows = _stand(70.0, -2.0, n=600, corner=-0.8, wheel=9.6)[0][300:]
    assert all(r[5] and r[2] == 8 for r in rows)
    return sorted(set((r[7], r[6], r[8]) for r in rows))      # (the add beyond the range, the angle sent, the lead held)

  assert look() == [(2, 2, 1)]
  P.POST_STEP_BEYOND_SUM = False
  assert look() == [(1, 3, 1)]
  P.POST_STEP_BEYOND_LIMIT = False
  assert look() == [(2, 2, None)]


def test_the_lead_shrinks_with_the_window_and_comes_back_one_step_after_the_frames(limit):
  # the car speeds up from 57 to 110 km/h and slows down again with a share standing against a wheel that does not
  # follow: the lead goes 2 -> 1 at 61.3 km/h and stays 1 (MIN 1); on the way back 2 again only RISE_FRAMES after the
  # governor's step is 4 again; the gain is that of the same drive without the limit
  def v(k):
    return (57.0 + min(max(k - 300, 0) * 0.05, 53.0) - min(max(k - 1700, 0) * 0.05, 53.0)) * KPH
  kw = dict(n=3200, wheel=9.6, v=v, a_ego=lambda k: 0.5 if 300 <= k < 1360 else (-0.5 if 1700 <= k < 2760 else 0.0))
  rows, _ = _stand(57.0, -2.0, **kw)
  assert all(r[5] for r in rows[100:])
  lead = [r[8] for r in rows[100:]]
  assert lead[199] == 2 and sorted(set(lead)) == [1, 2] and lead[1500] == 1 and lead[-1] == 2
  assert all(r[7] <= r[8] for r in rows[100:])                           # the add never beyond the lead held
  ch = [k for k in range(101, len(rows)) if rows[k][8] != rows[k - 1][8]]
  assert len(ch) == 2 and rows[ch[0]][8] == 1 and rows[ch[1]][8] == 2    # one fall, one rise: no toggling on the way
  # the rise: the frame that completes RISE_FRAMES in a row with the frame's lead above the one held
  assert [r[9] for r in rows[ch[1] - 50:ch[1] + 1]] == list(range(50)) + [0]
  P.POST_STEP_BEYOND_MIN = 0
  low, _ = _stand(57.0, -2.0, **kw)
  assert sorted(set(r[8] for r in low[100:])) == [0, 1, 2] and low[1500][8] == 0 and low[1500][6] == 0 and low[-1][8] == 2
  P.POST_STEP_BEYOND_LIMIT = False
  off, _ = _stand(57.0, -2.0, **kw)
  assert [r[4] for r in rows] == [r[4] for r in off] == [r[4] for r in low] and off[-1][6] >= 2


@pytest.mark.usefixtures("before_phase264")   # (Phase 264, later: its registers appear on the instance)
@pytest.mark.usefixtures("before_phase217")   # (Phase 217, later: the press floor held off - the controller's whole state against a build without the floor's registers)
@pytest.mark.usefixtures("_before_phase213")   # (Phase 213, later: the set of attributes is that build's; the step adds two)
@pytest.mark.usefixtures("_before_phase203")
@pytest.mark.usefixtures("before_phase214")   # (Phase 214, later: its log attribute hand_log held off)
@pytest.mark.usefixtures("before_phase207")   # (Phase 207, later: its log bit in mdps_zero_flags and the attribute behind it held off)
def test_the_state_after_a_passive_frame_a_rejected_echo_and_with_no_governor(limit):
  A = _lead(_d(60.0))
  assert A == 2
  rows, s = _stand(60.0, -2.0, n=700, wheel=9.6, lat_active=lambda k: not 300 <= k < 310, tx_rejected=lambda k: k == 500)
  stand = A - P.LANE_AVOID_OFF_WIRE_PLAY                       # (a wheel that stands: the lead less the play)
  assert rows[299][6] == stand and rows[299][8:] == (A, 0)
  # passive frames: no add, nothing held; the first active frame takes the lead of its own governor step
  assert not rows[305][5] and rows[305][1:3] == (0, 0) and all(r[8:] == (None, 0) for r in rows[300:310])
  assert rows[310][5] and rows[310][2] == 0 and rows[310][8:] == (A, 0)
  # a rejected echo: the add restarts from the measured angle, the held lead is an ordinary frame's (kept)
  assert abs(rows[500][1]) <= abs(rows[499][1]) and rows[500][8:] == rows[499][8:] == (A, 0)
  assert all(r[6] <= A for r in rows[100:300] + rows[311:500] + rows[501:]) and rows[-1][6] == stand
  # the state: two attributes, there only once the step has run with the switch on
  new = set(vars(s.cc)) - set(vars(Sim().cc))
  assert new == {"la_ahead", "la_ahead_run"} == set(ccmod._P201_LA), new
  P.POST_STEP_BEYOND_LIMIT = False
  off = _stand(60.0, -2.0, n=320, wheel=9.6, lat_active=lambda k: not 300 <= k < 310)[1]
  assert set(vars(off.cc)) == set(vars(Sim().cc))
  # no governor: nothing held, Phase 190's lead (3 steps, 2 standing with the play) at any speed
  P.POST_STEP_BEYOND_LIMIT = True
  saved = P.TX_GOVERNOR
  P.TX_GOVERNOR = False
  try:
    for v in (60.0, 100.0):
      r = _stand(v, -2.0, wheel=9.6)[0][-1]
      assert r[5] and r[8:] == (None, 0) and r[6] == P.LANE_AVOID_OFF_WIRE_AHEAD - P.LANE_AVOID_OFF_WIRE_PLAY, (v, r)
  finally:
    P.TX_GOVERNOR = saved


def _first(rows, state, k_from):
  """the first frame from k_from on with the held lead and its count as given"""
  return next(k for k in range(k_from, len(rows)) if rows[k][8:] == state)


def test_the_held_lead_counts_on_a_hand_frame_and_on_a_rejected_echo(limit):
  # 62 -> 53 km/h: the governor's step goes 3 -> 5, the frame's lead 1 -> 3, the held lead rises one step per 50 frames
  assert (_lead(_d(62.0)), _lead(_d(53.0))) == (1, 3) and P.POST_STEP_BEYOND_RISE_FRAMES == 50
  kw = dict(n=460, wheel=9.6, v=lambda k: (62.0 if k < 300 else 53.0) * KPH)
  base, _ = _stand(62.0, -2.0, **kw)
  k0 = _first(base, (1, 1), 290)                                  # the first frame with the frame's lead above the held one
  assert base[k0 - 1][8:] == (1, 0) and 300 <= k0 <= 302, k0
  assert [r[8:] for r in base[k0:k0 + 100]] == [(1, n) for n in range(1, 50)] + [(2, 0)] + [(2, n) for n in range(1, 50)] + [(3, 0)]
  # one frame of 130 Nm and one rejected echo inside the 50 frames: the lead is kept, the count goes on, the rise comes
  # on the same frame as without them
  rows, _ = _stand(62.0, -2.0, tq=lambda k: 130.0 if k == k0 + 20 else 0.0, tx_rejected=lambda k: k == k0 + 35, **kw)
  assert rows[k0 + 20][8:] == (1, 21) and rows[k0 + 35][8:] == (1, 36)
  assert [r[8:] for r in rows] == [r[8:] for r in base]


def test_the_held_lead_falls_on_a_hand_frame(limit):
  # 53 -> 62 km/h with 130 Nm on the frame the governor's step falls to 3: the lead is 1 on that frame, hand or not
  kw = dict(n=360, wheel=9.6, v=lambda k: (53.0 if k < 300 else 62.0) * KPH)
  base, _ = _stand(53.0, -2.0, **kw)
  k0 = _first(base, (1, 0), 290)
  assert base[k0 - 1][8:] == (3, 0) and 300 <= k0 <= 302, k0
  rows, _ = _stand(53.0, -2.0, tq=lambda k: 130.0 if k == k0 else 0.0, **kw)
  assert rows[k0 - 1][8:] == (3, 0) and rows[k0][8:] == (1, 0)


@pytest.mark.parametrize("side", [1, -1])
def test_the_slip_hold_on_the_removal_is_the_builds(side):
  # the build's angle 11.0 deg, the wheel 10.8, the bus 10.4 from a removal of 0.6 deg; Phase 151's hold keeps the shift
  # from growing toward the held side - the removal step of the build before, the same with the switch on and off
  st = dict(la_q=0, la_bus_last_c=110, pto_bus_last_c=104, pto_b_last_c=110, pto_b0_last_c=110, pto_c=-6, slip_hold=side)
  fr = [(11.0, float(np.float32(10.8)), 10.8, 4, 300, 0.0, 1.0, 0.0, 1.0)]
  assert _steps(st, fr, True) == _steps(st, fr, False) == [(103 if side > 0 else 104, 1.0, 0, -7 if side > 0 else -6)]


# ====================================================================== the held lead at the speeds where it changes
def _calm(v_kph, on, n=4000, noise=0.05, seed=5):
  """a calm drive at one speed with raw speed noise: the wheel follows the build's angle and 0.89 of the two steps' offset
  after 13 frames and a 60 ms lag (so an offset keeps a lead), a share that comes and goes, no hand. Returns (0.1 deg
  reversals of the bus, changes of the lead of the frame's governor step, changes of the lead held) after frame 300."""
  P.POST_STEP_BEYOND_LIMIT = on
  rng = random.Random(seed)
  s = Sim(); bus_c = []; held = []; frame = []
  w = share = share_t = 0.0
  past = [(0.0, 0.0)] * 13
  gov = []; la = C._lane_avoid_bus
  try:
    C._lane_avoid_bus = lambda self, CS, g, b, w_, s2, gv, *a: (gov.append(gv), la(self, CS, g, b, w_, s2, gv, *a))[1]
    for k in range(n):
      if k % 250 == 0:
        share_t = rng.choice([0.0, 0.8, -0.8, 1.6, -1.6])
      share += max(min(share_t - share, 0.1), -0.1)
      base = 3.0 * np.sin(2 * np.pi * k / 1700.0) + 1.0 * np.sin(2 * np.pi * k / 530.0)
      bd, od = past[0]
      w += 0.01 / 0.06 * (bd + 0.89 * od - w)
      vn = (v_kph + rng.uniform(-1.0, 1.0) * noise) * KPH
      del gov[:]
      s.step(v=vn, tq=rng.uniform(-20.0, 20.0), wheel=round(w * 10.0) / 10.0, mdps_angle_2=round((w + 0.15) * 10.0) * 0.1, cmd=float(base),
             lane_avoid_withheld_deg=share, cruise_enabled=True, lane_prob_min=1.0, lfa_state=0)
      m = s.lkas_alt(); act = m["LKAS_ANGLE_ACTIVE"] == 2
      bus = float(m["ADAS_StrAnglReqVal"]) if act else w
      b0 = bus - (int(s.cc.la_q) + int(s.cc.pto_c)) / 10.0 if act else w
      past.append((b0, bus - b0)); past.pop(0)
      if k >= 300:
        bus_c.append(int(round(bus * 10.0))); held.append(getattr(s.cc, 'la_ahead', None))
        frame.append(C._post_beyond(gov[-1][0]) if gov and gov[-1] is not None else None)
  finally:
    C._lane_avoid_bus = la
  ch = lambda x: sum(1 for a, b in zip(x[:-1], x[1:]) if a != b)   # noqa: E731
  return _rev(bus_c), ch(frame), ch(held)


def _rev(x):
  n = last = 0
  for a, b in zip(x[:-1], x[1:]):
    sg = (b > a) - (b < a)
    if sg and last and sg != last:
      n += 1
    if sg:
      last = sg
  return n


@pytest.mark.parametrize("v", [46.14, 50.00, 54.56, 61.29, 71.67])
def test_at_a_speed_where_the_lead_changes_speed_noise_does_not_toggle_it(limit, v):
  # raw speed noise of +-0.05 km/h at a speed where the governor's step changes (37 s): the lead of the frame changes
  # hundreds of times, the lead held does not (it falls once and never sees RISE_FRAMES in a row above it), and the bus
  # reverses no more than NOISE_MORE times more than in the same drive without the limit. 71.67 km/h is a threshold of
  # the lead only with MIN 0 (as shipped the lead is 1 on both sides)
  if v > 70.0:
    P.POST_STEP_BEYOND_MIN = 0
  off = _calm(v, False)
  on = _calm(v, True)
  assert on[1] > 200 and on[2] <= 1, (v, on)
  assert on[0] <= off[0] + NOISE_MORE, (v, on, off)
  # the lead of the frame (RISE_FRAMES 0): the lead used toggles with the step
  P.POST_STEP_BEYOND_RISE_FRAMES = 0
  frame = _calm(v, True)
  assert frame[2] == frame[1] == on[1], (v, frame, on)


# ====================================================================== the panda and rule 1, as shipped
@pytest.mark.usefixtures("_before_phase203")
@pytest.mark.parametrize("case", ["gen45", "gen49", "env50step", "env60step", "env60ramp", "env90step", "env120speed", "env140ramp"])
def test_panda_contract_and_strict_frames_with_the_limit(panda, limit, case):   # noqa: F811
  """Phase 183's oracle with everything as shipped: every frame goes to the real panda code in a closed loop, none is
  dropped that the build without both angle steps sends; on the same wheel no strict frame carries more gain or more
  gain x |bus - wheel| (both angle frames) than that build (the mixed drives gen45 / gen49: the envelope cases have no
  torque, so no strict frame - for them the panda contract and the count are what is checked). The wheel of the
  envelope cases follows the bus and hangs on the inner side of the request, the add points outward: at 50 and 60 km/h
  (lead 3 and 2) the add really is on the bus (frames whose angle differs from the kill of both steps, counted); from
  90 km/h the one step of lead is the play's, nothing goes on the bus of such a wheel and the message is the kill's
  (pinned: a change of the margin, the floor or the play shows here)."""
  ti = p183._invariants()
  kill = dict(CORNER_PRETURN_OFF_WIRE=False, LANE_AVOID_RELEASE_OFF_WIRE=False)
  if case.startswith("gen"):
    sc = ti.gen(int(case[3:]))
    sc["wh"] = p183._oracle_wh(int(case[3:]), sc["n"])
  else:
    v_kph = int("".join(ch for ch in case if ch.isdigit()))
    sc = p183._oracle_envelope(v_kph, 1.0 if case != "env120speed" else -1.0, case[3 + len(str(v_kph)):])
  assert P.POST_STEP_BEYOND_LIMIT and P.CORNER_PRETURN_OFF_WIRE and P.LANE_AVOID_RELEASE_OFF_WIRE
  assert (P.POST_STEP_BEYOND_MARGIN, P.POST_STEP_BEYOND_MIN, P.POST_STEP_BEYOND_RISE_FRAMES) == (2, 1, 50)
  o = ti.run(sc, panda)
  bad = [(int(k), o["cls"][k]) for k in np.flatnonzero(~o["ok"]) if o["cls"][k] not in ti.REJECT_ALLOWED]
  assert not bad, (case, bad[:5])
  with ti.cfg(**kill):
    ko = ti.run(sc, panda)
  assert int((~o["ok"]).sum()) <= int((~ko["ok"]).sum()), case
  s = ti.run(sc, wheel=o["wheel"])
  with ti.cfg(**kill):
    k = ti.run(sc, wheel=o["wheel"])
  st = s["strict"] | k["strict"]
  both = s["act"] & k["act"] & st
  assert int(both.sum()) > 0 or not case.startswith("gen")
  assert not (both & (s["gain"] > k["gain"] + 1e-9)).any(), case
  for ref in ("wheel", "s2"):
    f = s["gain"] * np.abs(s["des"] - s[ref]) - k["gain"] * np.abs(k["des"] - s[ref])
    assert not (both & (f > 1e-9)).any(), (case, ref, float(np.max(np.where(both, f, 0.0))))
  assert not (s["act"] & ~k["act"] & st).any(), case
  n_diff = int(((s["des"] != k["des"]) & s["act"]).sum())
  if case in ORACLE_DIFF:
    assert n_diff >= ORACLE_DIFF[case] > 0, (case, n_diff)
  else:
    assert case in ("env90step", "env120speed", "env140ramp") and n_diff == 0, (case, n_diff)


# ====================================================================== the kill
# message and controller state of four drives with the limit off, as written by the build before (49635d9d2f)
KILL_DIGEST = "da369f1369a0410c0c9ada39"


def _digest(on):
  h = hashlib.sha256()
  for seed, v, rough in ((11, 40.0, False), (12, 75.0, True), (13, 95.0, False), (14, 120.0, True)):
    rows, sim = _drive(seed, 2500, v, rough=rough, on=on)
    h.update(repr(rows).encode())
    # (Phase 204, later in the same build: the count-form freeze instance's own four names are not part of the digest)
    h.update(repr(sorted((k, v) for k, v in vars(sim.cc).items()
                         if isinstance(v, (bool, int, float, str, tuple, type(None))) and k not in getattr(ccmod, '_P204_HCC', ()))).encode())
  return h.hexdigest()[:24]


@pytest.mark.usefixtures("before_phase350")   # (Phase 350, later: digests of an earlier build over drives with sudden grabs)
@pytest.mark.usefixtures("before_phase264")   # (Phase 264, later: digests of earlier builds over drives with a let-go below 60 km/h)
@pytest.mark.usefixtures("before_phase217")   # (Phase 217, later: the press floor held off - a digest / exact compare with an earlier build)
@pytest.mark.usefixtures("before_phase215")   # (Phase 215, later: the raw-torque leg of the strict frame held at 120 Nm, the rule of the build this test pins)
@pytest.mark.usefixtures("_before_phase213")   # (Phase 213, later: the digest covers every attribute of the controller; the step adds two)
@pytest.mark.usefixtures("_before_phase203")
@pytest.mark.usefixtures("_before_phase202", "before_phase204")   # (Phase 204, later: the count-form freeze cap held off)
@pytest.mark.usefixtures("before_phase207")   # (Phase 207, later: its log bit in mdps_zero_flags and the attribute behind it held off)
def test_kill_is_the_build_before(limit):
  assert _digest(False) == KILL_DIGEST
  assert _digest(True) != KILL_DIGEST


def test_rise_frames_0_and_min_0_is_the_lead_of_the_frame(limit):
  # the two constants at 0: the lead is clip(d - 2, 0, 3) of the frame's governor step on every frame without a hand
  P.POST_STEP_BEYOND_MIN, P.POST_STEP_BEYOND_RISE_FRAMES = 0, 0
  seen = []
  real = C._post_beyond_held

  def held(self, gov):
    a = real(self, gov)
    seen.append((gov[0], a, self.la_ahead_run))
    return a

  C._post_beyond_held = held
  try:
    _drive(15, 1500, 75.0, rough=True)
    _drive(16, 1500, 50.0)
  finally:
    C._post_beyond_held = real
  assert len(seen) > 2500 and all(a == min(max(d - 2, 0), 3) and run == 0 for d, a, run in seen)
