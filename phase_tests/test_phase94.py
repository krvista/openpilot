"""Phase 94: in and just after a tight turn (the car's curvature >= TURN_EXIT_K within TURN_EXIT_S) the Phase 41
low-confidence rate cap unwinds at TURN_UNWIND_DPS once it has held an unwind back for LOWCONF_UNWIND_AFTER_S.
Toward straight on the same side only: a request across zero, a dip of the request shorter than that and every
turn-in are capped as before; nothing changes outside the window, with the driver's hand on the wheel, or from
TURN_UNWIND_MAX_MS up. Kill: TURN_UNWIND_DPS = 0.0 (the command is then the one of the build before)."""
import math

import pytest

from phase_tests.harness_noncontrol import FakeParams  # noqa: F401 (stub install side effect)

import openpilot.selfdrive.controls.controlsd as cd
from openpilot.selfdrive.controls.lib import lowconf_rate_cap as lrc
from openpilot.selfdrive.controls.lib.drive_helpers import MAX_LATERAL_ACCEL_NO_ROLL, MAX_LATERAL_JERK
from phase_tests.test_noncontrol_controlsd_state import mk_controls, mk_model, run
from phase_tests.test_phase49 import mk_lanes

V = 36.0 / 3.6            # a 36 km/h bend
K_TURN = 16e-3            # the bend (radius 62 m)
K_LESS = 9e-3             # the model takes some of it back: still above half the peak, so Phase 56b is not open yet
WEAK = (0.2, 0.2)         # both inner lines below LOWCONF_LANE_MIN, above the dropout latch's 0.15
KPD = lrc.NOMINAL_K_PER_DEG                       # the test VM has no curvature: the cap falls back to the nominal value
STEP_30 = 30.0 * KPD * cd.DT_CTRL                 # the cap's step per frame in a curve
AFTER = int(round(lrc.LOWCONF_UNWIND_AFTER_S / cd.DT_CTRL))


def step_unwind():
  return cd.TURN_UNWIND_DPS * KPD * cd.DT_CTRL


@pytest.fixture
def keep():
  saved = (cd.TURN_UNWIND_DPS, cd.TURN_UNWIND_MAX_MS, cd.MODEL_K_TRIM, lrc.LOWCONF_CAP_OWN_STATE, cd.LANE_CENTER_WEIGHT,
           cd.LANE_CENTER_KI, cd.ENTRY_LEAD_S)
  cd.MODEL_K_TRIM = 0.0             # the command is the action itself: the numbers below are the cap's alone
  cd.LANE_CENTER_WEIGHT, cd.LANE_CENTER_KI, cd.ENTRY_LEAD_S = 0.0, 0.0, 0.0
  lrc.LOWCONF_CAP_OWN_STATE = True
  yield
  (cd.TURN_UNWIND_DPS, cd.TURN_UNWIND_MAX_MS, cd.MODEL_K_TRIM, lrc.LOWCONF_CAP_OWN_STATE, cd.LANE_CENTER_WEIGHT,
   cd.LANE_CENTER_KI, cd.ENTRY_LEAD_S) = saved


def in_turn(turned=True, v=V, k=K_TURN):
  """op steering k through a bend with weak lines, hands off; turned: the car itself has been turning that much"""
  s = mk_controls()
  s.sm['carState'].vEgo = v
  run(s, 300, mk_model(fallback=k))
  if turned:
    for _ in range(100):
      s._turn_exit_update(k, k)
  run(s, 50, mk_lanes(k, *WEAK))
  assert s.desired_curvature == pytest.approx(k, rel=1e-6)
  return s


def series(s, prog, press=False, state=None):
  """prog: (action, frames) pairs -> the commands; state: list that receives the cap's own state per frame"""
  out = []
  flags = 0
  s.sm['carState'].steeringPressed = press
  for k, n in prog:
    for _ in range(n):
      run(s, 1, mk_lanes(k, *WEAK))
      out.append(s.desired_curvature)
      flags |= s.steer_flags
      if state is not None:
        state.append(s.lowconf_cap.last_out)
  return out, flags


def both(fn):
  """fn() with the feature on and with the kill switch"""
  on = fn()
  saved = cd.TURN_UNWIND_DPS
  cd.TURN_UNWIND_DPS = 0.0
  try:
    off = fn()
  finally:
    cd.TURN_UNWIND_DPS = saved
  return on, off


def test_shipped_constants():
  assert cd.TURN_UNWIND_DPS == 60.0
  assert cd.TURN_UNWIND_MAX_MS == pytest.approx(70.0 / 3.6)
  assert lrc.LOWCONF_UNWIND_AFTER_S == 0.25
  assert cd.TURN_UNWIND_DPS > lrc.LOWCONF_RELEASE_DPS          # faster than the cap in a curve, or it does nothing
  # a tight turn cannot be driven from the speed limit up: TURN_EXIT_K is beyond the lateral-acceleration clamp there
  assert MAX_LATERAL_ACCEL_NO_ROLL / cd.TURN_UNWIND_MAX_MS ** 2 < cd.TURN_EXIT_K


def test_a_held_unwind_speeds_up_after_the_wait(keep):
  (on, f_on), (off, f_off) = both(lambda: series(in_turn(), [(K_LESS, 80)]))
  # the first LOWCONF_UNWIND_AFTER_S: the cap's own 30 deg/s, bit for bit
  assert on[:AFTER] == off[:AFTER]
  assert off[AFTER - 1] == pytest.approx(K_TURN - AFTER * STEP_30, rel=1e-6)
  # from then on TURN_UNWIND_DPS, never faster
  for i in range(AFTER, AFTER + 10):
    assert on[i - 1] - on[i] == pytest.approx(step_unwind(), rel=1e-6)
  assert max(a - b for a, b in zip(on[:-1], on[1:], strict=True)) <= step_unwind() * (1 + 1e-9)
  # there sooner than before, never past the request, never more turn than before
  n_on = next(i for i, k in enumerate(on) if k == pytest.approx(K_LESS, rel=1e-9))
  n_off = next(i for i, k in enumerate(off) if k == pytest.approx(K_LESS, rel=1e-9))
  assert n_on < n_off - 10
  assert all(K_LESS - 1e-12 <= a <= b + 1e-12 for a, b in zip(on, off, strict=True))
  assert f_on & cd.STEER_FLAG_LOWCONF_CAPPED and f_on & cd.STEER_FLAG_LOWCONF_GATE   # telemetry: still the cap at work


def test_left_bend_mirrors_the_right_bend(keep):
  right, _ = series(in_turn(), [(K_LESS, 60), (K_TURN, 30)])
  left, _ = series(in_turn(k=-K_TURN), [(-K_LESS, 60), (-K_TURN, 30)])
  assert max(abs(a + b) for a, b in zip(right, left, strict=True)) < 0.05 * KPD


@pytest.mark.parametrize("other", [-15e-3, -12e-3, -9e-3, -1e-3, 0.0])
def test_request_across_zero_is_capped_as_before(keep, other):
  """the request jumps to the other side of straight: nothing of it is an unwind, the whole way is the cap's"""
  (on, _), (off, _) = both(lambda: series(in_turn(), [(other, 150)]))
  assert on == off


def test_unwind_that_then_crosses_zero_slows_to_the_cap(keep):
  """a held unwind on this side runs at TURN_UNWIND_DPS; once the request is on the other side the rate is the cap's
  again, before the command reaches zero and all the way across"""
  state = []
  on, _ = series(in_turn(), [(K_LESS, 40), (-12e-3, 120)], state=state)
  assert on[39] < K_TURN - 40 * STEP_30 - 1e-4       # the unwind ran faster for a while
  steps = [a - b for a, b in zip(on[39:-1], on[40:], strict=True)]
  assert max(steps) <= STEP_30 * (1 + 1e-9)
  assert min(on) < 0.0                                # and it did cross
  assert max(abs(a - b) for a, b in zip(on, state, strict=True)) < 1e-12


@pytest.mark.parametrize("dip_frames", [5, 10, 20])
@pytest.mark.parametrize("k_dip", [K_LESS, 12e-3, 2e-4])
def test_short_dip_of_the_request_does_not_pass(keep, dip_frames, k_dip):
  """50 / 100 / 200 ms dips (a model frame or a few): the command is the one of the build before, bit for bit.
  (2e-4 is below half the peak: that one Phase 56b frees, as before.)"""
  (on, _), (off, _) = both(lambda: series(in_turn(), [(k_dip, dip_frames), (K_TURN, 100)]))
  assert on == off
  if k_dip > K_TURN / cd.TURN_EXIT_RATIO:
    assert K_TURN - min(on) == pytest.approx(dip_frames * STEP_30, rel=1e-6)   # 1.5 deg of wheel for the 50 ms dip


def test_long_dip_way_back_is_capped_from_the_command_sent(keep):
  state = []
  (on, _), (off, _) = both(lambda: series(in_turn(), [(K_LESS, 60), (K_TURN, 120)], state=state))
  n = len(on)
  st = state[:n]
  assert on != off and min(on) == pytest.approx(K_LESS, rel=1e-9)
  # the cap's state is the command that was sent: nothing is left to run on after the request has come back
  assert max(abs(a - b) for a, b in zip(on, st, strict=True)) < 1e-12
  back = on[59:]
  assert all(b >= a for a, b in zip(back[:-1], back[1:], strict=True))            # no further unwinding
  assert max(b - a for a, b in zip(back[:-1], back[1:], strict=True)) <= STEP_30 * (1 + 1e-9)
  assert on[60] == pytest.approx(K_LESS + STEP_30, rel=1e-6)
  assert all(a <= b + 1e-12 for a, b in zip(on, off, strict=True))                # never more turn than before
  # the wait starts over: the next dip is held for LOWCONF_UNWIND_AFTER_S again


def test_wait_starts_over_after_the_request_came_back(keep):
  def fn():
    s = in_turn()
    series(s, [(K_LESS, 60), (K_TURN, 300)])
    return series(s, [(K_LESS, 20), (K_TURN, 100)])
  (on, _), (off, _) = both(fn)
  assert on == off


def test_turning_in_is_ramped_as_before(keep):
  def fn():
    s = in_turn(k=K_LESS)
    for _ in range(100):
      s._turn_exit_update(K_TURN, K_TURN)
    return series(s, [(K_TURN, 40)])
  (on, f_on), (off, _) = both(fn)
  assert on == off                                  # bit for bit
  assert f_on & cd.STEER_FLAG_LOWCONF_CAPPED
  assert on[9] == pytest.approx(K_LESS + 10 * STEP_30, rel=1e-6)


def test_nothing_changes_outside_the_turn_window(keep):
  # the car has not turned (a model spike op followed slowly): the cap holds as before
  (on, f_on), (off, _) = both(lambda: series(in_turn(turned=False), [(K_LESS, 80)]))
  assert on == off and f_on & cd.STEER_FLAG_LOWCONF_CAPPED

  # a gentle curve (below TURN_EXIT_K) that the car did drive
  def gentle():
    s = in_turn(turned=False, k=7.5e-3)
    for _ in range(100):
      s._turn_exit_update(7.5e-3, 7.5e-3)
    return series(s, [(3.9e-3, 80)])
  (on, _), (off, _) = both(gentle)
  assert on == off and off[AFTER + 3] > 3.9e-3 + 1e-4      # held well beyond the wait, and still the cap's own rate

  # the window closes TURN_EXIT_S after the turn
  def late():
    s = in_turn()
    series(s, [(K_TURN, int(cd.TURN_EXIT_S / cd.DT_CTRL) + 20)])     # the test car's own curvature is 0: the peak ages out
    assert not s._turn_recent
    return series(s, [(K_LESS, 80)])
  (on, _), (off, _) = both(late)
  assert on == off


def test_not_at_or_above_the_speed_limit(keep):
  """70 km/h and up: as before, even inside the window (a tight turn left under hard acceleration). The car's peak is
  kept just above TURN_EXIT_K and the action above half of it, so that Phase 56b is not what frees the command."""
  peak = 8.2e-3
  k_req = 4.2e-3

  def fn(v):
    k = 0.97 * MAX_LATERAL_ACCEL_NO_ROLL / v ** 2
    assert cd.TURN_EXIT_RATIO * k_req > peak and k_req < k     # not a Phase 56b turn exit
    s = in_turn(turned=False, v=v, k=k)
    for _ in range(100):
      s._turn_exit_update(peak, k)
    return series(s, [(k_req, 120)])

  for kph in (70.0, 75.0):
    (on, _), (off, f_off) = both(lambda v=kph / 3.6: fn(v))
    assert on == off and f_off & cd.STEER_FLAG_LOWCONF_CAPPED, kph
  (on, _), (off, _) = both(lambda: fn(69.0 / 3.6))  # just below: the same scenario is changed
  assert on != off and all(a <= b + 1e-12 for a, b in zip(on, off, strict=True))


def test_speed_limit_is_seen_by_the_cap(keep):
  """whatever the scenario: from TURN_UNWIND_MAX_MS up the cap is called with unwind_dps 0.0"""
  seen = []
  orig = lrc.LowConfRateCap.update

  def spy(self, *a, **kw):
    seen.append(kw.get("unwind_dps", 0.0))
    return orig(self, *a, **kw)

  lrc.LowConfRateCap.update = spy
  try:
    for kph, want in ((69.9, cd.TURN_UNWIND_DPS), (70.0, 0.0), (80.0, 0.0), (120.0, 0.0)):
      del seen[:]
      s = in_turn(v=kph / 3.6, k=2e-3)
      for _ in range(100):
        s._turn_exit_update(K_TURN, 2e-3)
      del seen[:]
      series(s, [(2e-3, 5)])
      assert seen == [want] * 5, kph
  finally:
    lrc.LowConfRateCap.update = orig


def test_driver_press_is_unchanged_and_starts_the_wait_over(keep):
  (on, f_on), (off, f_off) = both(lambda: series(in_turn(), [(K_LESS, 60), (K_TURN, 20), (K_LESS, 60)], press=True))
  assert on == off and f_on == f_off

  # hands off 0.2 s between two presses while the model unwinds: as before, bit for bit
  def gap():
    s = in_turn()
    a, _ = series(s, [(K_TURN, 30)], press=True)
    b, _ = series(s, [(K_LESS, 20)])
    c, _ = series(s, [(K_LESS, 30)], press=True)
    return a + b + c
  on, off = both(gap)
  assert on == off

  # a press in the middle of a held unwind: afterwards the cap waits LOWCONF_UNWIND_AFTER_S again
  def mid():
    s = in_turn()
    series(s, [(K_LESS, AFTER + 5)])
    assert s.lowconf_cap.unwind_n == AFTER + 5
    series(s, [(K_TURN, 1)], press=True)
    return [s.desired_curvature] + series(s, [(K_LESS, 20)])[0]
  on = mid()
  assert on[0] - on[-1] == pytest.approx(20 * STEP_30, rel=1e-6)
  assert max(a - b for a, b in zip(on[:-1], on[1:], strict=True)) <= STEP_30 * (1 + 1e-9)


def test_command_follows_the_iso_limiter_where_that_is_slower(keep):
  """61 km/h: clip_curvature passes less than TURN_UNWIND_DPS. The cap goes on from the command that was sent, so its
  state never runs ahead by more than one frame's difference and the way back starts where the command is."""
  v = 17.0
  k = 10e-3
  iso = MAX_LATERAL_JERK / v ** 2 * cd.DT_CTRL
  assert iso < step_unwind()
  state = []
  on, _ = series(in_turn(v=v, k=k), [(5.5e-3, 70), (k, 60)], state=state)
  assert max(a - b for a, b in zip(on[:-1], on[1:], strict=True)) <= iso * (1 + 1e-9)
  assert max(abs(a - b) for a, b in zip(on, state, strict=True)) <= (step_unwind() - iso) * (1 + 1e-6)
  back = on[69:]
  assert all(b >= a - 1e-12 for a, b in zip(back[:-1], back[1:], strict=True))


def test_cap_unit():
  saved = lrc.LOWCONF_CAP_OWN_STATE
  lrc.LOWCONF_CAP_OWN_STATE = True
  try:
    kpd = 1e-4
    s30, s60 = 30.0 * kpd * 0.01, 60.0 * kpd * 0.01
    n_after = int(round(lrc.LOWCONF_UNWIND_AFTER_S / 0.01))

    def held(cap, new, n):
      out = [0.016]
      for _ in range(n):
        out.append(cap.update(new, out[-1], 0.1, False, False, 12.0, kpd, cap_dps=30.0, unwind_dps=60.0))
      return out[1:]

    cap = lrc.LowConfRateCap(0.01)
    out = held(cap, 0.010, n_after + 3)
    assert out[n_after - 1] == pytest.approx(0.016 - n_after * s30) and cap.unwind_n == n_after + 3
    assert out[n_after] - out[n_after + 1] == pytest.approx(s60) and cap.capped and cap.engaged
    # a small step UP of the request that is still below the cap's state: the unwind goes on
    k = cap.last_out
    assert cap.update(0.0101, k, 0.1, False, False, 12.0, kpd, cap_dps=30.0, unwind_dps=60.0) == pytest.approx(k - s60)
    # caught up (request within reach): the unwind is over, the next step down is held at the cap's own rate again
    k = cap.update(cap.last_out - 1e-9, cap.last_out, 0.1, False, False, 12.0, kpd, cap_dps=30.0, unwind_dps=60.0)
    assert not cap.capped and cap.unwind_n == 0
    assert cap.update(k - 5 * s60, k, 0.1, False, False, 12.0, kpd, cap_dps=30.0, unwind_dps=60.0) == pytest.approx(k - s30)
    assert cap.unwind_n == 1
    # the request asks for more turn than the cap's state: over, the way up is the cap's
    k = cap.last_out
    assert cap.update(0.016, k, 0.1, False, False, 12.0, kpd, cap_dps=30.0, unwind_dps=60.0) == pytest.approx(k + s30)
    assert cap.unwind_n == 0
    # short of the wait, then within reach: the count starts over (it must be held WITHOUT a break)
    cap = lrc.LowConfRateCap(0.01)
    held(cap, 0.010, n_after - 1)
    cap.update(cap.last_out, cap.last_out, 0.1, False, False, 12.0, kpd, cap_dps=30.0, unwind_dps=60.0)
    assert cap.unwind_n == 0
    # press / blinker, cap off, unwind_dps 0.0, the other side, zero: each ends it
    for kw, new in (({'pressed': True}, 0.010), ({'blinker': True}, 0.010), ({'cap_dps': 0.0}, 0.010),
                    ({'unwind_dps': 0.0}, 0.010), ({}, -0.010), ({}, 0.0), ({}, float('nan'))):
      cap = lrc.LowConfRateCap(0.01)
      held(cap, 0.010, n_after + 3)
      cap.update(new, cap.last_out, 0.1, kw.get("pressed", False), kw.get("blinker", False), 12.0, kpd,
                 cap_dps=kw.get("cap_dps", 30.0), unwind_dps=kw.get("unwind_dps", 60.0))
      assert cap.unwind_n == 0, (kw, new)
    # the command sent lags the cap's state (limiter after the cap): go on from the command, toward straight only
    cap = lrc.LowConfRateCap(0.01)
    held(cap, 0.010, n_after + 3)
    k = cap.last_out
    assert cap.update(0.010, k + 2e-4, 0.1, False, False, 12.0, kpd, cap_dps=30.0, unwind_dps=60.0) == pytest.approx(k + 2e-4 - s60)
    k = cap.last_out
    assert cap.update(0.010, k - 2e-4, 0.1, False, False, 12.0, kpd, cap_dps=30.0, unwind_dps=60.0) == pytest.approx(k - s60)
    # default argument: the previous behaviour
    a, b = lrc.LowConfRateCap(0.01), lrc.LowConfRateCap(0.01)
    for new in [0.010] * 60 + [0.002, 0.004, -0.001, 0.0, 0.003]:
      assert a.update(new, 0.016, 0.1, False, False, 12.0, kpd, cap_dps=30.0) == \
             b.update(new, 0.016, 0.1, False, False, 12.0, kpd, cap_dps=30.0, unwind_dps=0.0)
    assert a.unwind_n == 0 and b.unwind_n == 0
    cap.reset()
    assert cap.unwind_n == 0
  finally:
    lrc.LOWCONF_CAP_OWN_STATE = saved


def test_kill_switch_matches_the_previous_statement(keep):
  """with the switch at 0.0 the cap is never given an unwind rate: it sees exactly the arguments of the build before"""
  seen = []
  orig = lrc.LowConfRateCap.update

  def spy(self, *a, **kw):
    seen.append(kw.get("unwind_dps", 0.0))
    return orig(self, *a, **kw)

  lrc.LowConfRateCap.update = spy
  try:
    series(in_turn(), [(K_LESS, 40), (2e-3, 20), (K_TURN, 20)])
    assert any(seen)
    del seen[:]
    cd.TURN_UNWIND_DPS = 0.0
    series(in_turn(), [(K_LESS, 40), (2e-3, 20), (K_TURN, 20)])
    assert seen and not any(seen)
  finally:
    lrc.LowConfRateCap.update = orig


def test_command_stays_finite_with_a_non_finite_action(keep):
  s = in_turn()
  series(s, [(K_LESS, 40)])
  run(s, 30, mk_lanes(float('nan'), *WEAK))
  assert math.isfinite(s.desired_curvature)
  run(s, 30, mk_lanes(K_LESS, *WEAK))
  assert math.isfinite(s.desired_curvature)


@pytest.mark.parametrize("mirror", [1.0, -1.0])
@pytest.mark.parametrize("dip_frames", [2, 5, 10])
@pytest.mark.parametrize("settle", [100, 300])
def test_short_dip_after_a_completed_unwind_is_the_kill_value(keep, mirror, dip_frames, settle):
  """16 -> 12e-3 (a held unwind that completes), the request then steady, then a 20-100 ms dip to 8.5e-3 and back:
  everything from the end of the completed unwind on is the kill value's command, bit for bit, in both bends"""
  prog = [(mirror * 12e-3, settle), (mirror * 8.5e-3, dip_frames), (mirror * 12e-3, 100)]
  state = []
  (on, _), (off, _) = both(lambda: series(in_turn(k=mirror * K_TURN), prog, state=state))
  assert on[:settle] != off[:settle]                          # the first unwind did run faster
  assert on[settle - 1] == off[settle - 1] == pytest.approx(mirror * 12e-3, rel=1e-9)
  assert on[settle:] == off[settle:]
  assert max(abs(k) for k in on[settle:]) <= 12e-3 * (1 + 1e-9)
  passed = (abs(on[settle - 1]) - min(abs(k) for k in on[settle:])) / KPD
  assert passed == pytest.approx(dip_frames * 0.30, rel=1e-3)   # the dip passes at the cap's 30 deg/s, as before


@pytest.mark.parametrize("span", [(0, 60), (10, 50), (30, 45)])
def test_departure_hold_during_a_held_unwind(keep, span):
  """a left-departure hold (after the cap) blocks unwinding a right turn. Kill value: the cap's own state runs on at
  30 deg/s behind the hold and the command jumps to it on release. With the rule the cap goes on from the command
  that was sent and leaves at TURN_UNWIND_DPS: for a short time it is MORE wound than the kill value (away from the
  flagged line), and the largest 0.1 s change is smaller."""
  def fn():
    s = in_turn()
    out = []
    for i in range(180):
      s.sm['driverAssistance'].leftLaneDeparture = span[0] <= i < span[1]
      out += series(s, [(K_LESS if i < 120 else K_TURN, 1)])[0]
    s.sm['driverAssistance'].leftLaneDeparture = False
    return out
  on, off = both(fn)
  same = span[1] if span[0] < AFTER else AFTER                # a hold from before the wait ran out: identical until its release
  assert on[:same] == off[:same]
  more = [(a - b) / KPD for a, b in zip(on, off, strict=True) if a > b + 1e-12]
  assert more and len(more) <= 30 and max(more) < 9.5         # more wound for at most 0.3 s, by at most 9.5 deg
  assert all(K_LESS - 1e-12 <= a <= K_TURN + 1e-12 for a in on)
  jump = lambda x: max(abs(b - a) for a, b in zip(x[:-10], x[10:], strict=True)) / KPD  # noqa: E731
  assert jump(on) <= 6.0 + 1e-6 and jump(on) < jump(off)
  assert on[-1] == off[-1]
