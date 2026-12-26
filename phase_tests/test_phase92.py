"""Phase 92: tail of the engage taper - with the request still behind when the 1.5 s taper ends, the rate cap no longer ends
in one frame (30 deg/s -> none): it keeps rising until the request has caught up once."""
import os

import numpy as np
import pytest

from opendbc.car.hyundai.values import CarControllerParams as P
from phase_tests.harness import Sim

KPH = 1 / 3.6
DT = 0.01
SLOPE = (P.ENGAGE_TAPER_TAIL_END_DPS - P.ENGAGE_TAPER_RATE_DPS[1]) / P.ENGAGE_TAPER_TAIL_FRAMES   # deg/s per frame


@pytest.fixture
def params():
  saved = {k: getattr(P, k) for k in ("ENGAGE_TAPER_FRAMES", "ENGAGE_TAPER_RATE_DPS", "ENGAGE_TAPER_TAIL_FRAMES", "ENGAGE_TAPER_TAIL_END_DPS")}
  yield P
  for k, v in saved.items():
    setattr(P, k, v)


def engage(v_kph, cmd, n=900, tq=None, follow=0.07, lead=None, cmd2=None, v2=None):
  """passive for 3 s (the request rides on the wheel), then active with the command `cmd` deg away from the wheel; the wheel
  follows the transmitted angle. lead: a car that far ahead (queue crawl - the one case with a large request below 20 km/h).
  cmd2 / v2 = (frame, value): the command / the speed (km/h per s from that frame) changes there.
  Returns per frame: request (unquantised), transmitted angle, gain, frames since the anchor, tail flag."""
  sim = Sim()
  w = 0.0
  rows = []
  for _ in range(300):
    sim.step(v=v_kph * KPH, cmd=cmd, wheel=0.0, lat_active=False, lfa_state=0, lead_dist=lead)
  for i in range(n):
    c = cmd if cmd2 is None or i < cmd2[0] else cmd2[1]
    v = v_kph if v2 is None else v_kph + v2[1] * max(0, i - v2[0]) * DT
    sim.step(v=v * KPH, cmd=c, wheel=w, lat_active=True, lfa_state=0, tq=0.0 if tq is None else tq(i), lead_dist=lead)
    act = sim.effective_lat_active()
    t = sim.tx_angle() if act else w
    rows.append((sim.cc.apply_angle_last, t, sim.tx_gain() if act else 0.0, sim.cc.frames_since_apply_anchor, float(sim.cc.engage_tail)))
    w += (t - w) * follow
  return np.array(rows)


def taper_end(r):
  return int(np.argmax(r[:, 3] >= P.ENGAGE_TAPER_FRAMES))                    # first frame past the taper


def test_constants():
  assert P.ENGAGE_TAPER_TAIL_FRAMES == 450 and P.ENGAGE_TAPER_TAIL_END_DPS == 500.0
  assert P.ENGAGE_TAPER_FRAMES == 150 and P.ENGAGE_TAPER_RATE_DPS == [4.0, 30.0]
  # the tail rises to the largest step any frame may make: nothing is left to release if it runs to its end
  assert P.ENGAGE_TAPER_TAIL_END_DPS * DT == pytest.approx(P(Sim().cc.CP).ANGLE_LIMITS.MAX_ANGLE_RATE)
  assert max(P.MAX_ANGLE_RATE_LOWSPEED_V) * 100.0 <= P.ENGAGE_TAPER_TAIL_END_DPS


@pytest.mark.parametrize("v_kph,lead", [(7.0, 5.0), (18.0, 5.0), (27.0, None), (30.0, None), (36.0, None)])
def test_rate_no_longer_steps_at_the_end_of_the_taper(v_kph, lead, params):
  r = engage(v_kph, -90.0, lead=lead)
  rate = np.abs(np.diff(r[:, 0])) / DT
  k = taper_end(r)
  assert rate[k - 2] == pytest.approx(30.0, abs=0.5)                         # the taper ends at 30 deg/s, the request still far away
  assert r[k, 4] == 1.0                                                      # the tail is on
  assert np.max(np.diff(rate[k - 2:k + 100])) <= SLOPE + 1e-6                # and the rate rises by the tail's slope, never faster
  assert rate[k + 30] == pytest.approx(30.0 + SLOPE * 30, abs=3.0)
  params.ENGAGE_TAPER_TAIL_FRAMES = 0
  r0 = engage(v_kph, -90.0, lead=lead)
  rate0 = np.abs(np.diff(r0[:, 0])) / DT
  assert np.max(np.diff(rate0[k - 2:k + 3])) >= 40.0                         # kill value: the cap ends in one frame as before
  assert not r0[k:, 4].any()


@pytest.mark.parametrize("v_kph,lead", [(7.0, 5.0), (18.0, 5.0), (27.0, None), (36.0, None), (45.0, None)])
def test_tail_only_slows_and_the_request_still_arrives(v_kph, lead, params):
  r = engage(v_kph, -60.0, lead=lead)
  params.ENGAGE_TAPER_TAIL_FRAMES = 0
  r0 = engage(v_kph, -60.0, lead=lead)
  assert np.array_equal(r[:149, :4], r0[:149, :4])                           # the taper itself is untouched
  assert np.all(np.abs(r[:, 0]) <= np.abs(r0[:, 0]) + 1e-9)                  # never ahead of today's request
  # the gain follows the request error as before, so its schedule comes at most as much later as the request does
  assert all(r[i, 2] <= np.max(r0[max(0, i - 60):i + 1, 2]) + 1e-9 for i in range(len(r)))
  assert r[-1, 0] == pytest.approx(r0[-1, 0], abs=1e-6)                      # same end value
  late = int(np.argmax(np.abs(r[:, 0]) >= 55.0)) - int(np.argmax(np.abs(r0[:, 0]) >= 55.0))
  assert 0 <= late <= 60                                                     # at most 0.6 s later for a 60 deg request


def test_tail_ends_when_the_request_has_caught_up_and_stays_off(params):
  r = engage(27.0, -40.0, cmd2=(450, -100.0))                                # a second, later move of the command
  k = taper_end(r)
  end = k + int(np.argmin(r[k:, 4]))                                         # first frame without the tail
  assert r[k, 4] == 1.0 and k + 20 < end < 400                               # 40 deg: caught up well inside the 4.5 s
  assert not r[end:, 4].any()                                                # once per anchor
  rate = np.abs(np.diff(r[:, 0])) / DT
  assert np.max(np.diff(rate[k - 2:end + 1])) <= SLOPE + 1e-6                # no step where it ends: the cap did not bind there
  params.ENGAGE_TAPER_TAIL_FRAMES = 0
  r0 = engage(27.0, -40.0, cmd2=(450, -100.0))
  assert np.array_equal(r[449:, :4], r0[449:, :4])                           # the later move is today's, frame for frame


@pytest.mark.parametrize("settle", [160, 200, 300, 500])
@pytest.mark.parametrize("v_kph,lead", [(18.0, 5.0), (30.0, None)])
def test_a_turn_in_that_starts_after_the_taper_is_not_slowed(settle, v_kph, lead, params):
  """engaged on a straight (the request caught up inside the taper), then a 60 deg request `settle` frames after engaging"""
  r = engage(v_kph, 0.0, cmd2=(settle, -60.0), lead=lead)
  params.ENGAGE_TAPER_TAIL_FRAMES = 0
  r0 = engage(v_kph, 0.0, cmd2=(settle, -60.0), lead=lead)
  assert np.array_equal(r[:, :4], r0[:, :4]) and not r[P.ENGAGE_TAPER_FRAMES + 1:, 4].any()
  assert abs(r[settle + 40, 0]) > 20.0                                       # and it did turn in


@pytest.mark.parametrize("v_kph", [66.0, 70.0, 80.0, 100.0, 130.0])
@pytest.mark.parametrize("cmd", [3.0, -8.0, 40.0, -90.0])
def test_nothing_changes_from_66_kph(v_kph, cmd, params):
  r = engage(v_kph, cmd, n=700)
  params.ENGAGE_TAPER_TAIL_FRAMES = 0
  r0 = engage(v_kph, cmd, n=700)
  assert np.array_equal(r[:, :4], r0[:, :4])                                 # the VM rate limit is below the taper's 30 deg/s there
  assert not r[P.ENGAGE_TAPER_FRAMES + 1:, 4].any()                          # so the tail never starts


@pytest.mark.parametrize("cmd", [40.0, -90.0])
def test_where_the_effect_ends(cmd, params):
  """the VM rate limit crosses the taper's 30 deg/s at 65 km/h (30.01 deg/s there): the wire is today's from 65 km/h,
  the unquantised request differs by less than 0.001 deg at 65.0 and by nothing from 66; at 60 km/h the tail still acts"""
  out = {}
  for v_kph in (60.0, 65.0):
    params.ENGAGE_TAPER_TAIL_FRAMES = 450
    r = engage(v_kph, cmd, n=700)
    params.ENGAGE_TAPER_TAIL_FRAMES = 0
    out[v_kph] = (r, engage(v_kph, cmd, n=700))
  r, r0 = out[65.0]
  assert np.array_equal(r[:, 1:4], r0[:, 1:4]) and np.max(np.abs(r[:, 0] - r0[:, 0])) < 1e-3
  r, r0 = out[60.0]
  assert not np.array_equal(r[:, 1], r0[:, 1]) and np.max(np.abs(r[:, 0] - r0[:, 0])) < 1.0


def test_speed_rising_through_the_tail_releases_nothing(params):
  """no speed gate: the car accelerating 8 km/h per s with the tail on - the request rate never rises faster than the slope"""
  r = engage(27.0, -150.0, v2=(150, 8.0))
  k = taper_end(r)
  end = k + int(np.argmin(r[k:, 4]))
  rate = np.abs(np.diff(r[:, 0])) / DT
  assert r[k, 4] == 1.0 and end > k + 30
  assert np.max(np.diff(rate[k - 2:end + 1])) <= SLOPE + 1e-6


def test_taper_kill_switch_also_removes_the_tail(params):
  params.ENGAGE_TAPER_FRAMES = 0
  r = engage(30.0, -60.0)
  assert not r[:, 4].any()
  params.ENGAGE_TAPER_TAIL_FRAMES = 0
  assert np.array_equal(r, engage(30.0, -60.0))


@pytest.mark.parametrize("v_kph,cmd,lead", [(5.0, 150.0, 5.0), (7.0, -80.0, 5.0), (18.0, 40.0, 5.0), (29.0, -60.0, None), (50.0, 70.0, None)])
def test_kill_switch_leaves_no_cap_after_the_taper(v_kph, cmd, lead, params):
  params.ENGAGE_TAPER_TAIL_FRAMES = 0
  r = engage(v_kph, cmd, lead=lead)
  k = taper_end(r)
  assert not r[k:, 4].any()                                                  # the flag drops on the first frame past the taper: nothing is clipped
  rate = np.abs(np.diff(r[:, 0])) / DT
  assert rate[k:k + 6].max() > 35.0, (v_kph, cmd)                            # the cap is gone with the taper, as before


@pytest.fixture
def _before_phase203():
  """the tests marked with it compare two builds frame by frame under a hand. Phase 203 (the last step on the message: within
  2 s of a press and with a hand on the wheel the message gain goes to 0 while the chain's angle and the angle sent stand a
  degree or more beyond the wheel, away from the request or with the request anchored on the wheel) reads the angle sent,
  which is not the same angle in the two builds: the one can be at 0 on a frame where the other keeps its own gain. Each is
  at most its own message without Phase 203, which is what these tests compare: held off on them, its own tests are in
  test_phase203.py"""
  saved = P.PULL_AWAY_CUT
  P.PULL_AWAY_CUT = False
  yield
  P.PULL_AWAY_CUT = saved


@pytest.mark.usefixtures("before_phase264")   # (Phase 264, later: the compared window runs 0.1 s past the let-go)
@pytest.mark.usefixtures("_before_phase203")
def test_driver_on_the_wheel_is_handled_as_before(params):
  """a hand pressing during the tail: the anchor to the wheel and the gain under the hand are those of the kill value"""
  tq = lambda i: 600.0 if 200 <= i < 320 else 0.0  # noqa: E731
  r = engage(30.0, -60.0, tq=tq)
  assert r[190, 4] == 1.0                                                    # the tail was on when the hand arrived
  params.ENGAGE_TAPER_TAIL_FRAMES = 0
  r0 = engage(30.0, -60.0, tq=tq)
  assert np.array_equal(r[205:330, 3], r0[205:330, 3]) and np.all(r[205:330, 3] == 0)   # the request rides on the hand's wheel in both
  assert np.array_equal(r[205:330, 2], r0[205:330, 2])                       # and the authority under the hand is the same, frame for frame
  assert np.max(np.abs(r[210:330, 0] - r[210:330, 1])) < 0.06                # request = wheel while it is held: the tail stores nothing


@pytest.mark.parametrize("v_kph,lead", [(7.0, 5.0), (27.0, None), (36.0, None), (50.0, None)])
def test_left_and_right_are_mirror_images(v_kph, lead, params):
  a, b = engage(v_kph, 73.3, lead=lead), engage(v_kph, -73.3, lead=lead)
  assert np.array_equal(a[:, 0], -b[:, 0]) and np.array_equal(a[:, 1], -b[:, 1]) and np.array_equal(a[:, 2:], b[:, 2:])
  # and the cap binds in the positive direction as well: 0.3 s into the tail the request rate is the tail's
  rate = np.diff(a[:, 0]) / DT
  k = taper_end(a)
  if v_kph < 40.0:                                                           # (above, the VM limit is the lower one)
    assert rate[k + 30] == pytest.approx(30.0 + SLOPE * 30, abs=3.0)
    assert np.max(np.diff(rate[k - 2:k + 100])) <= SLOPE + 1e-6


def follow_band(v_kph, wheel_rate, t_on=160, n_on=75):
  """engaged with the command 60 deg away (the tail is on); from `t_on` the factory LFA is active for `n_on` frames and the
  wheel moves at `wheel_rate` deg/s by itself. Returns per frame: |request - wheel|, tail flag."""
  sim = Sim()
  w = 0.0
  rows = []
  for _ in range(300):
    sim.step(v=v_kph * KPH, cmd=0.0, wheel=0.0, lat_active=False, lfa_state=0)
  for i in range(t_on + n_on):
    band = i >= t_on
    w += wheel_rate * DT if band else (sim.tx_angle() - w) * 0.07 if i else 0.0
    sim.step(v=v_kph * KPH, cmd=w if band else 60.0, wheel=w, lat_active=True, lfa_state=2 if band else 0, gw_req_angle=w if band else None)
    rows.append((abs(sim.cc.apply_angle_last - w), float(sim.cc.engage_tail)))
  return np.array(rows)


@pytest.mark.parametrize("wheel_rate", [60.0, 150.0, -150.0])
def test_request_keeps_up_with_the_wheel_inside_the_factory_follow_band(wheel_rate):
  """Phase 75g: while the factory LFA steers, the request stays with the wheel - the tail must not hold it back
  (0.1-0.75 s into the tail its cap is 40-108 deg/s, below the 150 deg/s the wheel moves at)"""
  r = follow_band(28.0, wheel_rate)
  assert r[159, 1] == 1.0 and not r[160:, 1].any()                           # the tail was on when the band came, and is off inside it
  assert np.max(r[160:, 0]) <= r[159, 0] + 1e-6                              # the request never falls behind the wheel
  assert r[-1, 0] <= P.GW_FOLLOW_BAND_DEG + 1e-6                             # and ends inside the follow band


def press_during_tail(v_kph, cmd, arrive, hold=150):
  """a hand of 600 arriving `arrive` frames after the taper end and staying `hold` frames: per frame of the press
  gain x |wire - request| (the request rides on the wheel while it is held), the gain, and frames since the anchor"""
  a = P.ENGAGE_TAPER_FRAMES + arrive
  r = engage(v_kph, cmd, tq=lambda i: 600.0 if a <= i < a + hold else 0.0)
  w = slice(a, a + hold)
  return r[w, 2] * np.abs(r[w, 1] - r[w, 0]), r[w, 2], r[w, 3], r[a - 1, 4]


@pytest.mark.usefixtures("_before_phase203")
@pytest.mark.parametrize("v_kph", [27.0, 30.0, 33.0, 36.0])
def test_pressing_hand_arriving_in_the_tail(v_kph, params):
  """a pressing hand 0.2-0.5 s after the taper end, the request 90 deg away: in both builds the request is pinned to
  the wheel for the whole press, and gain x gap under the hand is not above the kill value's - summed over the press
  for every arrival time, and at its largest over all arrival times.
  The gain NUMBER alone is higher than the kill value's for some arrival times (measured here: up to +0.73 for 1.4 s):
  the kill value's wheel has already been taken past 40 deg and the controller goes angle-passive (gain 0), while with
  the tail the wheel is nearer and the press is handled by the normal yield ramp. That difference is recorded below,
  not hidden: whether it is acceptable is the owner's decision (CHANGELOG Phase 92)."""
  worst, worst0, gain_up = 0.0, 0.0, 0
  for arrive in (20, 30, 40, 50):
    params.ENGAGE_TAPER_TAIL_FRAMES = 450
    gg, gain, fsa, tail = press_during_tail(v_kph, -90.0, arrive)
    params.ENGAGE_TAPER_TAIL_FRAMES = 0
    gg0, gain0, fsa0, _ = press_during_tail(v_kph, -90.0, arrive)
    assert tail == 1.0                                                       # the tail was on when the hand arrived
    assert np.all(fsa[6:] == 0) and np.all(fsa0[6:] == 0)                    # pinned to the wheel after the press debounce
    assert gg.sum() <= gg0.sum() + 1e-9, arrive
    worst, worst0 = max(worst, gg.max()), max(worst0, gg0.max())
    gain_up = max(gain_up, int((gain > gain0 + 1e-9).sum()))
    assert np.max(gain - gain0) <= 0.75
  assert worst <= worst0 + 1e-9
  assert gain_up > 0                                                         # the recorded difference is still there


def test_tail_exists_only_on_the_solo_path(params):
  """the tail flag is set in one place, the solo engage taper. On a car that is not on that path the taper block is
  never reached, so the flag never comes on and no rate is clipped by it. (The `solo` term in the tail's own end
  condition cannot be reached with the flag set on a non-solo car: there is no input that tells the two apart.)"""
  from opendbc.car.hyundai.values import HyundaiFlags
  sim = Sim()
  sim.cc.CP.flags &= ~HyundaiFlags.CANFD_LKA_STEER_MSG_ALT.value
  w = 0.0
  for i in range(700):
    sim.step(v=28.0 * KPH, cmd=-90.0, wheel=w, lat_active=i >= 300, lfa_state=0)
    assert not sim.cc.engage_tail
  sim = Sim()
  seen = False
  for i in range(700):
    sim.step(v=28.0 * KPH, cmd=-90.0, wheel=w, lat_active=i >= 300, lfa_state=0)
    seen = seen or sim.cc.engage_tail
  assert seen                                                                # the same inputs on the solo path do set it


@pytest.mark.parametrize("cmd", [-90.0, 60.0])
@pytest.mark.parametrize("v_kph,lead", [(18.0, 5.0), (36.0, None)])
def test_tail_ends_on_the_first_step_toward_straight(cmd, v_kph, lead, params):
  """11-30: the tail only slows a wind-in. When the request turns back toward straight on the same side the tail ends
  on that frame; from there the request never stays more wound than without the tail (b6 113:33 was up to 5.5 deg)."""
  f = P.ENGAGE_TAPER_FRAMES + 20
  r = engage(v_kph, cmd, n=600, lead=lead, cmd2=(f, 0.3 * cmd))
  params.ENGAGE_TAPER_TAIL_FRAMES = 0
  r0 = engage(v_kph, cmd, n=600, lead=lead, cmd2=(f, 0.3 * cmd))
  assert r[f - 1, 4] == 1.0                                                  # the tail was on when the request turned back
  assert np.all(r[f + 2:, 4] == 0.0)
  assert np.all(np.abs(r[f:, 0]) <= np.abs(r0[f:, 0]) + 1e-6)


@pytest.mark.parametrize("cmd", [-90.0, 60.0])
def test_a_press_in_the_tail_reanchors(cmd, params):
  """11-30: a pressing hand inside the tail re-anchors the request to the wheel, so from there the Phase 73b taper
  (as without the tail) governs the rate, not the tail. The steeringPressed term in the tail's end condition is a
  backstop for a press that does not re-anchor."""
  a = P.ENGAGE_TAPER_FRAMES + 20
  r = engage(27.0, cmd, tq=lambda i: (600.0 if cmd < 0 else -600.0) if a <= i < a + 60 else 0.0)
  assert r[a - 1, 4] == 1.0
  k = a + int(np.argmax(r[a:, 3] == 0))
  assert k < a + 30 and np.all(r[k:a + 60, 3] < P.ENGAGE_TAPER_FRAMES)       # the taper, not the tail, during the press
  src = open(os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                          "opendbc_repo/opendbc/car/hyundai/carcontroller.py")).read()
  assert "and not CS.out.steeringPressed and not _unwind" in src
