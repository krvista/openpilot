"""Phase 93: a latched lane-dropout hold follows the request toward straight once the request has stayed below the held
value for LANE_DROPOUT_UNWIND_S, limited to between straight and the held value and to LOWCONF_RELEASE_DPS. A shorter
dip, a hold that has reached LANE_DROPOUT_UNWIND_MAX_MS, a non-finite model and the kill switch are the plain freeze of
Phase 39-2. The vehicle model here is a real one (wheel deg per curvature), so rates are checked in deg/s.
The switch ships at its kill value (0.0); every test below except the first runs with the on value 60 km/h."""
import math

import pytest

from phase_tests.harness_noncontrol import FakeParams  # noqa: F401 (stub install side effect)

import openpilot.selfdrive.controls.controlsd as cd
from openpilot.selfdrive.controls.lib import lowconf_rate_cap as lrc
from phase_tests.test_noncontrol_controlsd_state import mk_controls, mk_model, K
from phase_tests.test_phase49 import mk_lanes

V = 43.0 / 3.6          # the b6 06:14 junction speed
DEG_PER_K = 2.9e3       # wheel deg per 1/m at 40-60 km/h (the drives' own ratio)
N = int(cd.LANE_DROPOUT_UNWIND_S / cd.DT_CTRL)
EPS = 1e-8              # the published command is a float32 round trip of the internal one
HOLD_LEFT = int(cd.LANE_DROPOUT_MAX_S / cd.DT_CTRL) - 30   # frames of hold left after latched()
STEP30 = lrc.LOWCONF_RELEASE_DPS / DEG_PER_K * cd.DT_CTRL


class VM:
  def update_params(self, x, sr):
    pass

  def calc_curvature(self, angle, v, roll):
    return math.degrees(angle) / DEG_PER_K

  def get_steer_from_curvature(self, curv, v, roll):
    return math.radians(curv * DEG_PER_K)


ON_MS = 60.0 / 3.6
SHIPPED_MS = cd.LANE_DROPOUT_UNWIND_MAX_MS


@pytest.fixture(autouse=True)
def keep():
  saved = (cd.LANE_DROPOUT_UNWIND_MAX_MS, cd.LANE_DROPOUT_UNWIND_S)
  cd.LANE_DROPOUT_UNWIND_MAX_MS = ON_MS
  yield
  cd.LANE_DROPOUT_UNWIND_MAX_MS, cd.LANE_DROPOUT_UNWIND_S = saved


def trace(s, n, model, track=True):
  out = []
  for _ in range(n):
    s.sm['modelV2'] = model
    CC, _ = cd.Controls.state_control(s)
    out.append(float(CC.actuators.curvature))
    if track:   # the car follows the command (wheel angle + = left, curvature + = right)
      s.sm['carState'].steeringAngleDeg = -out[-1] * DEG_PER_K
  return out


def latched(v=V, k=K, sign=1.0):
  s = mk_controls(); s.VM = VM(); s.sm['carState'].vEgo = v
  trace(s, 300, mk_model(fallback=sign * k))
  trace(s, 60, mk_lanes(sign * k, 0.05, 0.05))
  assert s.lane_dropout and s.lane_dropout_hold_k * sign > 0.0
  return s


def max_rate_dps(out, prev):
  seq = [prev] + list(out)
  return max(abs(b - a) for a, b in zip(seq[:-1], seq[1:], strict=True)) * DEG_PER_K / cd.DT_CTRL


def test_shipped_at_the_kill_value():
  assert SHIPPED_MS == 0.0 and cd.LANE_DROPOUT_UNWIND_S == 1.0
  cd.LANE_DROPOUT_UNWIND_MAX_MS = SHIPPED_MS
  s = latched(); hold = s.lane_dropout_hold_k
  out = trace(s, N + 100, mk_lanes(0.3 * K, 0.05, 0.05))
  assert s.lane_dropout and all(o == out[0] for o in out) and abs(out[0] - hold) <= EPS


@pytest.mark.parametrize("sign", [1.0, -1.0])
def test_a_request_that_stays_lower_is_followed_after_the_wait(sign):
  s = latched(sign=sign); hold = s.lane_dropout_hold_k
  out = trace(s, N, mk_lanes(sign * 0.3 * K, 0.05, 0.05))
  assert all(abs(o - hold) <= EPS for o in out)                  # frozen for the whole wait
  out = trace(s, 150, mk_lanes(sign * 0.3 * K, 0.05, 0.05))
  assert s.lane_dropout
  assert abs(out[-1]) < abs(out[0]) < abs(hold) + EPS and out[-1] * sign > 0.0
  assert all(abs(b) <= abs(a) + EPS for a, b in zip(out[:-1], out[1:], strict=True))   # monotonic toward straight
  assert s.lane_dropout_out == pytest.approx(sign * 0.3 * K, rel=0.12)                  # (the request carries the Phase 90 trim)


@pytest.mark.usefixtures("before_phase220")
@pytest.mark.parametrize("sign", [1.0, -1.0])
def test_a_dip_shorter_than_the_wait_stays_frozen(sign):
  """b5 35:29: the request dipped -7.2 -> -4.9e-3 and was back above the held value after 0.8 s"""
  s = latched(sign=sign); hold = s.lane_dropout_hold_k
  out = trace(s, 80, mk_lanes(sign * 0.6 * K, 0.05, 0.05)) + trace(s, 100, mk_lanes(sign * 1.6 * K, 0.05, 0.05))
  assert s.lane_dropout and all(o == out[0] for o in out) and abs(out[0] - hold) <= EPS


@pytest.mark.usefixtures("before_phase220")
def test_wind_in_is_still_held_and_the_other_side_stops_at_straight():
  s = latched(); hold = s.lane_dropout_hold_k
  assert all(abs(o - hold) <= EPS for o in trace(s, 200, mk_lanes(2.5 * K, 0.05, 0.05)))
  s = latched()
  out = trace(s, HOLD_LEFT - 10, mk_lanes(-K, 0.05, 0.05))       # the request is on the other side
  assert s.lane_dropout and min(out) >= -EPS and s.lane_dropout_out == 0.0


@pytest.mark.usefixtures("before_phase220")
def test_a_request_back_above_the_held_value_returns_to_it_and_never_beyond():
  s = latched(); hold = s.lane_dropout_hold_k
  low = trace(s, N + 40, mk_lanes(0.3 * K, 0.05, 0.05))
  assert low[-1] < 0.9 * hold
  out = trace(s, 100, mk_lanes(2.0 * K, 0.05, 0.05))
  assert s.lane_dropout and max(out) <= hold + EPS and s.lane_dropout_out == hold
  assert max_rate_dps(out, low[-1]) <= lrc.LOWCONF_RELEASE_DPS * 1.02


@pytest.mark.usefixtures("before_phase220")
@pytest.mark.parametrize("sign", [1.0, -1.0])
@pytest.mark.parametrize("request_k", [3e-3, -3e-3])
def test_turn_exit_inside_a_hold_is_rate_bounded(sign, request_k):
  """the car really turned 10e-3 and the request halves: Phase 56b lifts the low-confidence cap for a command moving
  toward straight, so the hold's own limit is the only one"""
  s = latched(v=45.0 / 3.6, k=10e-3, sign=sign); hold = s.lane_dropout_hold_k
  seen = []
  te = s._turn_exit_update
  s._turn_exit_update = lambda *a: seen.append(te(*a)) or seen[-1]
  out = trace(s, 180, mk_lanes(sign * request_k, 0.05, 0.05))
  assert any(seen) and s.lane_dropout
  assert abs(out[-1]) < 0.7 * abs(hold)                           # it did unwind
  assert max_rate_dps(out, hold) <= lrc.LOWCONF_RELEASE_DPS * 1.02
  assert all(o * sign >= -EPS for o in out)


def test_rate_bounded_when_the_low_confidence_cap_is_not_engaged():
  """both inner lines at the cap's gate value while the hold is still latched: the cap passes anything after its ramp"""
  s = latched(k=9e-3); hold = s.lane_dropout_hold_k
  model = mk_lanes(0.0, cd.CONF_FLOOR_LANE_HI, cd.CONF_FLOOR_LANE_HI)   # not below the gate, not "lines back"
  out = trace(s, HOLD_LEFT - 10, model)
  assert s.lane_dropout and not s.lowconf_cap.active and not s.lowconf_cap.engaged
  assert min(out) < 0.5 * hold
  assert max_rate_dps(out, hold) <= lrc.LOWCONF_RELEASE_DPS * 1.02
  assert STEP30 * 0.98 <= max(abs(b - a) for a, b in zip(out[:-1], out[1:], strict=True)) <= STEP30 * 1.02


@pytest.mark.usefixtures("before_phase220")
def test_the_wait_restarts_when_the_request_is_not_lower():
  s = latched(); hold = s.lane_dropout_hold_k
  for _ in range(3):
    trace(s, 45, mk_lanes(0.3 * K, 0.05, 0.05)); trace(s, 5, mk_lanes(1.5 * K, 0.05, 0.05))
  out = trace(s, 60, mk_lanes(0.3 * K, 0.05, 0.05))
  assert s.lane_dropout and all(abs(o - hold) <= EPS for o in out)


@pytest.mark.parametrize("sign", [1.0, -1.0])
def test_reaching_60_kph_ends_the_unwind_for_the_rest_of_the_hold(sign):
  s = latched(v=58.0 / 3.6, sign=sign); hold = s.lane_dropout_hold_k
  low = trace(s, N + 40, mk_lanes(0.0, 0.05, 0.05))
  assert abs(low[-1]) < abs(hold) - 20 * 0.05 / DEG_PER_K
  out = []; own = [s.lane_dropout_out]
  for i in range(110):                                           # 60.5, then hovering 59.5 / 60.5 every 0.1 s
    s.sm['carState'].vEgo = (59.5 if (i // 10) % 2 else 60.5) / 3.6
    out += trace(s, 1, mk_lanes(0.0, 0.05, 0.05)); own.append(s.lane_dropout_out)
  assert s.lane_dropout
  assert all(abs(b) >= abs(a) for a, b in zip(own[:-1], own[1:], strict=True))          # one way back, no second release
  d = [b - a for a, b in zip(out[:-1], out[1:], strict=True) if abs(b - a) > EPS]
  assert sum(1 for a, b in zip(d[:-1], d[1:], strict=True) if a * b < 0.0) <= 1           # published command: one turning point
  assert max_rate_dps(out, low[-1]) <= lrc.LOWCONF_RELEASE_DPS * 1.02
  assert s.lane_dropout_unwind_frames == 0 and abs(s.lane_dropout_out - hold) <= EPS


def test_hovering_at_60_kph_from_the_start_never_moves_the_command():
  s = latched(v=59.8 / 3.6); hold = s.lane_dropout_hold_k
  out = []
  for i in range(240):
    s.sm['carState'].vEgo = (59.8 if (i // 20) % 2 == 0 else 60.2) / 3.6
    out += trace(s, 1, mk_lanes(0.0, 0.05, 0.05))
  assert s.lane_dropout and all(o == out[0] for o in out) and abs(out[0] - hold) <= EPS


def test_back_below_60_kph_in_the_same_hold_stays_frozen():
  s = latched(v=58.0 / 3.6); hold = s.lane_dropout_hold_k
  trace(s, N + 20, mk_lanes(0.0, 0.05, 0.05))
  assert s.lane_dropout_out < hold
  s.sm['carState'].vEgo = 60.5 / 3.6
  trace(s, 5, mk_lanes(0.0, 0.05, 0.05))
  s.sm['carState'].vEgo = 58.0 / 3.6
  own = []
  for _ in range(N + 30):
    trace(s, 1, mk_lanes(0.0, 0.05, 0.05)); own.append(s.lane_dropout_out)
  assert s.lane_dropout and all(b >= a for a, b in zip(own[:-1], own[1:], strict=True)) and own[-1] == hold


def test_a_new_hold_starts_with_its_own_speed_wait_and_output():
  s = latched(v=58.0 / 3.6)
  trace(s, HOLD_LEFT + 5, mk_lanes(0.3 * K, 0.05, 0.05))         # first hold: unwound, ended by its time limit
  stale = s.lane_dropout_out
  assert not s.lane_dropout and stale < 0.9 * s.lane_dropout_hold_k and s.lane_dropout_unwind_frames > N
  trace(s, 400, mk_model())                                      # lines back: re-arm
  assert not s.lane_dropout and s.lane_dropout_armed
  own = []
  for _ in range(30 + N - 10):                                   # second hold, the request lower from its first frame
    trace(s, 1, mk_lanes(0.3 * K, 0.05, 0.05))
    if s.lane_dropout:
      own.append(s.lane_dropout_out)
  hold = s.lane_dropout_hold_k
  assert s.lane_dropout and len(own) >= N - 12 and abs(hold - stale) > 1e-4
  assert all(o == hold for o in own)                             # frozen at its own held value for its own wait
  trace(s, 60, mk_lanes(0.3 * K, 0.05, 0.05))
  assert s.lane_dropout and s.lane_dropout_out < 0.9 * hold

  s = latched(v=58.0 / 3.6)                                      # a hold that reached 60 km/h does not mark the next one
  s.sm['carState'].vEgo = 61.0 / 3.6
  trace(s, 5, mk_lanes(0.3 * K, 0.05, 0.05))
  assert s.lane_dropout and s.lane_dropout_v_max >= 60.9 / 3.6
  s.sm['carState'].vEgo = 50.0 / 3.6
  trace(s, 400, mk_model())
  trace(s, 30 + N + 60, mk_lanes(0.3 * K, 0.05, 0.05))
  assert s.lane_dropout and s.lane_dropout_v_max < 51.0 / 3.6 and s.lane_dropout_out < 0.9 * s.lane_dropout_hold_k


@pytest.mark.parametrize("kph", [60.0, 80.0, 110.0])
def test_plain_freeze_from_60_kph(kph):
  s = latched(v=kph / 3.6); hold = s.lane_dropout_hold_k
  for model in (mk_lanes(0.3 * K, 0.05, 0.05), mk_lanes(-K, 0.05, 0.05)):
    out = trace(s, 130, model)
    assert all(o == out[0] for o in out) and abs(out[0] - hold) <= EPS
  assert s.lane_dropout and s.lane_dropout_out is s.lane_dropout_hold_k


def test_kill_switch_is_the_plain_freeze():
  def episode():
    s = mk_controls(); s.VM = VM(); s.sm['carState'].vEgo = V
    out = trace(s, 300, mk_model())
    for k in (K, 0.3 * K, -0.2 * K, 1.5 * K, 0.1 * K):
      out += trace(s, 130, mk_lanes(k, 0.05, 0.05))
    out += trace(s, 200, mk_model(fallback=0.4 * K))             # lines back: release
    return out, s
  on, _ = episode()
  cd.LANE_DROPOUT_UNWIND_MAX_MS = 0.0
  off, s = episode()
  assert on != off and on[:300 + 130 + N] == off[:300 + 130 + N]  # identical until the wait has run out
  s = latched(); hold = s.lane_dropout_hold_k
  for model in (mk_lanes(0.3 * K, 0.05, 0.05), mk_lanes(-K, 0.05, 0.05)):
    out = trace(s, 130, model)
    assert all(o == out[0] for o in out) and abs(out[0] - hold) <= EPS
  assert s.lane_dropout_out is s.lane_dropout_hold_k and s.lane_dropout_unwind_frames == 0


def test_never_more_curvature_than_the_plain_hold():
  """frame by frame |unwind| <= |freeze| on the same inputs, same side"""
  def episode():
    s = latched()
    out = []
    for k in (0.5 * K, 1.5 * K, -0.5 * K, 0.8 * K):
      out += trace(s, 70, mk_lanes(k, 0.05, 0.05), track=False)
    return out
  on = episode()
  saved = cd.LANE_DROPOUT_UNWIND_MAX_MS
  try:
    cd.LANE_DROPOUT_UNWIND_MAX_MS = 0.0
    off = episode()
  finally:
    cd.LANE_DROPOUT_UNWIND_MAX_MS = saved
  assert on != off
  assert all(abs(a) <= abs(b) + 1e-12 and a * b >= 0.0 for a, b in zip(on, off, strict=True))


def test_driver_press_and_counter_torque_still_end_the_hold():
  for unwound in (False, True):
    s = latched()
    if unwound:
      trace(s, N + 50, mk_lanes(0.3 * K, 0.05, 0.05))
    s.sm['carState'].steeringPressed = True
    trace(s, 1, mk_lanes(0.3 * K, 0.05, 0.05))
    assert not s.lane_dropout and not s.lane_dropout_armed
    s = latched()
    if unwound:
      trace(s, N + 50, mk_lanes(0.3 * K, 0.05, 0.05))
    s.sm['carState'].steeringTorque = cd.LANE_DROPOUT_COUNTER_TQ + 50.0   # opposing torque has the held curvature's sign
    trace(s, 1, mk_lanes(0.3 * K, 0.05, 0.05))
    assert not s.lane_dropout


def test_nonfinite_model_is_the_plain_freeze():
  for bad in (float('nan'), float('inf'), -float('inf')):
    s = latched(); hold = s.lane_dropout_hold_k
    out = trace(s, 150, mk_lanes(bad, 0.05, 0.05))
    assert all(o == out[0] for o in out) and abs(out[0] - hold) <= EPS
    assert s.lane_dropout and s.lane_dropout_unwind_frames == 0
  out = trace(s, 60, mk_lanes(0.3 * K, 0.05, 0.05))              # a finite lower request starts the wait from zero
  assert all(abs(o - hold) <= EPS for o in out)


@pytest.mark.usefixtures("before_phase220")
def test_trim_is_not_applied_to_the_held_value():
  """Phase 90 interaction: the request reaches the limit already trimmed once; the held value is not trimmed again"""
  k = 14e-3
  s = latched(k=k); hold = s.lane_dropout_hold_k
  assert 0.85 * k < hold < (1.0 - 0.5 * cd.MODEL_K_TRIM) * k         # held = the trimmed command of before the blackout
  assert all(abs(o - hold) <= EPS for o in trace(s, 50, mk_lanes(1.3 * k, 0.05, 0.05)))
  trace(s, N + 100, mk_lanes(9e-3, 0.05, 0.05))
  assert 0.9 * 9e-3 < s.lane_dropout_out < 9e-3 and s.lane_dropout


@pytest.mark.parametrize("sign", [1.0, -1.0])
def test_one_frame_that_is_not_lower_ends_the_unwind_and_winds_back_in(sign):
  """the present behaviour, kept on record: a single frame with the request at or above the held value in the middle
  of an unwind takes the hold back to the held value at 30 deg/s and the 1 s wait starts over"""
  s = latched(k=9e-3, sign=sign); hold = s.lane_dropout_hold_k
  low = trace(s, N + 60, mk_lanes(sign * 4e-3, 0.05, 0.05))
  unwound = abs(hold) - abs(low[-1])
  assert unwound * DEG_PER_K > 10.0
  out = trace(s, 1, mk_lanes(sign * 9.5e-3, 0.05, 0.05))         # one frame
  assert s.lane_dropout and s.lane_dropout_unwind_frames == 0
  out += trace(s, N, mk_lanes(sign * 4e-3, 0.05, 0.05))          # lower again at once: still on the way back for 1 s
  assert s.lane_dropout
  assert all(abs(b) >= abs(a) - EPS for a, b in zip(out[:-1], out[1:], strict=True))    # winding in, never out
  assert abs(out[-1] - hold) <= EPS                                                    # all of it came back
  assert max_rate_dps(out, low[-1]) <= lrc.LOWCONF_RELEASE_DPS * 1.02
  out = trace(s, 40, mk_lanes(sign * 4e-3, 0.05, 0.05))          # and after the new wait it unwinds again
  assert abs(out[-1]) < abs(hold) - 5.0 / DEG_PER_K


@pytest.mark.parametrize("bad", [float('nan'), float('inf'), -float('inf')])
def test_nonfinite_model_in_the_middle_of_an_unwind(bad):
  """a non-finite action arriving while the hold is unwound: the command stays finite, never leaves the range
  straight..held, goes back toward the held value at no more than 30 deg/s, and the wait starts over afterwards"""
  s = latched(k=9e-3); hold = s.lane_dropout_hold_k
  low = trace(s, N + 60, mk_lanes(4e-3, 0.05, 0.05))
  assert low[-1] < hold - 10.0 / DEG_PER_K
  out = trace(s, 40, mk_lanes(bad, 0.05, 0.05))
  assert s.lane_dropout and s.lane_dropout_unwind_frames == 0
  assert all(math.isfinite(o) and -EPS <= o <= hold + EPS for o in out)
  assert all(b >= a - EPS for a, b in zip(out[:-1], out[1:], strict=True)) and out[-1] > low[-1]
  assert max_rate_dps(out, low[-1]) <= lrc.LOWCONF_RELEASE_DPS * 1.02
  out2 = trace(s, 60, mk_lanes(4e-3, 0.05, 0.05))                # finite and lower again: the wait runs from zero
  assert all(b >= a - EPS for a, b in zip([out[-1]] + out2[:-1], out2, strict=True))
