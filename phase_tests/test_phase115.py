"""Phase 115 (report 145, c0 07:53:57): a hand held against op while the lane lines fade - on the wire only.

controlsd: while lane_min < HAND_LANE_GAP_LM (now or within HAND_LANE_GAP_LM_HOLD_S) and a hand holds the wheel against
op's side of it (a press, or the car controller's HAND_ON flag with raw |steeringTorque| >= HAND_LANE_GAP_TQ, the torque
opposing the request's side of the wheel), the request may close on the wheel freely and move away from it no faster
than HAND_LANE_GAP_AWAY_DPS; the allowed gap narrows at HAND_LANE_GAP_DOWN_DPS to HAND_LANE_GAP_MIN_DEG and widens at
HAND_LANE_GAP_UP_DPS once the hand is gone. The part beyond the allowed gap goes out as CarControlSP.pressFadeDeg (the
Phase 106 wire-only path: toward the wheel, never past it); actuators and every controlsd state stay HEAD's. HOD alone
never counts."""
import math

import pytest

from phase_tests.harness_noncontrol import FakeParams  # noqa: F401 (stub install side effect)
from phase_tests import test_noncontrol_controlsd_state as H
from phase_tests.test_phase89 import ctl_model
from phase_tests.test_phase106 import _VM
import openpilot.selfdrive.controls.controlsd as cd

KPD = math.radians(1.0) / 45.0          # _VM: curvature per wheel degree


@pytest.fixture
def switches():
  keep = cd.HAND_LANE_GAP, cd.LEARN_FREEZE_HANDS, cd.PRESS_MODEL_ONLY
  cd.LEARN_FREEZE_HANDS = False
  cd.PRESS_MODEL_ONLY = False                                          # Phase 115 alone (106 is combined below)
  yield
  cd.HAND_LANE_GAP, cd.LEARN_FREEZE_HANDS, cd.PRESS_MODEL_ONLY = keep


def drive(on, n=900, k=0.004, prob=0.3, wheel_k=0.0, tq=lambda i: 0.0, flags=lambda i: 0, eps=lambda i: False, v=15.0):
  """a curve of curvature k with both inner lines at prob; the wheel held at wheel_k by a driver with torque tq(i) and
  hand flags flags(i). Per frame: (actuators curvature, angle, pressFadeDeg, wheel angle, steer flags, dropout, state)."""
  cd.HAND_LANE_GAP = on
  s = H.mk_controls(); s.VM = _VM()
  cs = s.sm['carState']; cs.vEgo = v
  out = []
  for i in range(n):
    if i % 5 == 0:
      s.sm['modelV2'] = ctl_model(k(i) if callable(k) else k, prob=prob(i) if callable(prob) else prob)
      s.sm.logMonoTime['modelV2'] = i + 1
    cs.steeringTorque = float(tq(i)); cs.steeringPressed = bool(eps(i))
    s.get_hand_flags = (lambda sm, f=int(flags(i)): f)
    cs.steeringAngleDeg = math.degrees(-wheel_k * 45.0)
    CC, _ = cd.Controls.state_control(s)
    out.append((float(CC.actuators.curvature), float(CC.actuators.steeringAngleDeg), s.press_fade_deg, cs.steeringAngleDeg,
                s.steer_flags, s.lane_dropout, s.desired_curvature))
  return out


HELD = dict(tq=lambda i: 200.0 if 200 <= i < 600 else 0.0, flags=lambda i: cd.HAND_ON if 200 <= i < 600 else 0)


def test_defaults_and_kill_switch(switches):
  assert cd.HAND_LANE_GAP is True                                      # shipped ON
  assert cd.HAND_LANE_GAP_TQ < 350.0 and cd.HAND_LANE_GAP_MIN_DEG > 0.0
  assert cd.HAND_LANE_GAP_UP_DPS > 0.0 and cd.HAND_LANE_GAP_DOWN_DPS > 0.0 and cd.HAND_LANE_GAP_AWAY_DPS == 0.0
  assert all(r[2] == 0.0 for r in drive(False, **HELD))                 # kill switch: no fade ever
  assert any(r[2] != 0.0 for r in drive(True, **HELD))


@pytest.mark.parametrize("kw", [HELD, dict(), dict(prob=0.9, **HELD),
                                dict(tq=lambda i: 400.0, flags=lambda i: cd.HAND_ON | cd.HAND_PRESS, eps=lambda i: i > 300)])
def test_the_request_and_every_state_are_heads(switches, kw):
  on, off = drive(True, **kw), drive(False, **kw)
  assert [r[:2] + r[4:] for r in on] == [r[:2] + r[4:] for r in off]


def test_the_gap_narrows_toward_the_wheel_and_never_past_it(switches):
  out = drive(True, **HELD)
  full = abs(out[199][1] - out[199][3])
  assert full > 5.0                                                    # op asks > 5 deg away from the held wheel
  for _c, ang, fade, wheel, *_ in out:
    gap = ang - wheel
    assert fade * gap >= 0.0 and abs(fade) <= abs(gap) + 1e-9          # toward the wheel, never past it
  t_min = int((full - cd.HAND_LANE_GAP_MIN_DEG) / cd.HAND_LANE_GAP_DOWN_DPS / cd.DT_CTRL) + 205
  for _c, ang, fade, wheel, *_ in out[t_min:600]:
    assert abs(ang - fade - wheel) == pytest.approx(cd.HAND_LANE_GAP_MIN_DEG, abs=0.05)
  # narrowing at HAND_LANE_GAP_DOWN_DPS, no step
  step = cd.HAND_LANE_GAP_DOWN_DPS * cd.DT_CTRL
  for a, b in zip(out[195:t_min], out[196:t_min + 1]):
    assert abs((b[1] - b[2]) - (a[1] - a[2])) <= step * 1.05 + 1e-6


def test_release_widens_slowly_then_lets_go(switches):
  out = drive(True, n=1400, **HELD)
  quiet = 600 + int(cd.HAND_LANE_GAP_QUIET_S / cd.DT_CTRL)
  assert out[quiet - 5][2] != 0.0                                      # still held just before the quiet time
  step = cd.HAND_LANE_GAP_UP_DPS * cd.DT_CTRL
  for a, b in zip(out[600:1399], out[601:1400]):
    assert abs((b[1] - b[2]) - (a[1] - a[2])) <= step * 1.05 + 1e-6    # the faded request moves out at UP_DPS at most
  assert out[-1][2] == 0.0                                             # back to the request in full


def test_away_only_slowly(switches):
  keep = cd.HAND_LANE_GAP_DOWN_DPS
  try:
    cd.HAND_LANE_GAP_DOWN_DPS = 0.0                                    # the gap the hand found, then no further out
    k = lambda i: 0.002 if i < 300 else 0.006  # noqa: E731
    out = drive(True, k=k, **HELD)
    g0 = abs(out[260][1] - out[260][2] - out[260][3])
    assert all(abs(r[1] - r[2] - r[3]) <= g0 + 1e-6 for r in out[260:600])
    assert abs(out[590][1] - out[590][3]) > g0 + 3.0                   # while the request itself went further out
  finally:
    cd.HAND_LANE_GAP_DOWN_DPS = keep


@pytest.mark.parametrize("case", ["lines_clear", "no_hand_flag", "assisting", "light", "hod_only", "slow"])
def test_no_fade(switches, case):
  kw = dict(HELD)
  if case == "lines_clear":
    kw['prob'] = 0.9
  elif case == "no_hand_flag":                                         # raw torque without the car controller's hand flag
    kw['flags'] = lambda i: 0
  elif case == "assisting":                                            # torque toward op's side of the wheel
    kw['tq'] = lambda i: -200.0 if 200 <= i < 600 else 0.0
  elif case == "light":
    kw['tq'] = lambda i: cd.HAND_LANE_GAP_TQ - 5.0 if 200 <= i < 600 else 0.0
  elif case == "hod_only":                                             # HOD never counts
    kw['tq'] = lambda i: 0.0
    kw['flags'] = lambda i: cd.HAND_HOD
  elif case == "slow":
    kw['v'] = cd.HAND_LANE_GAP_MIN_MS - 0.5
  assert all(r[2] == 0.0 for r in drive(True, **kw))


def test_lines_back_end_it(switches):
  prob = lambda i: 0.3 if i < 350 else 0.9  # noqa: E731
  out = drive(True, n=1200, prob=prob, **HELD)
  assert out[340][2] != 0.0
  assert out[-1][2] == 0.0
  hold = 350 + int(cd.HAND_LANE_GAP_LM_HOLD_S / cd.DT_CTRL)
  assert out[hold - 10][2] != 0.0                                      # the faded state holds HAND_LANE_GAP_LM_HOLD_S


def test_a_press_neither_starts_nor_keeps_it(switches):
  press = dict(tq=lambda i: 450.0 if 200 <= i < 600 else 0.0, flags=lambda i: (cd.HAND_ON | cd.HAND_PRESS) if 200 <= i < 600 else 0,
               eps=lambda i: 200 <= i < 600)
  assert all(r[2] == 0.0 for r in drive(True, **press))                # the press yield's, not this phase's
  band_then_press = dict(tq=lambda i: 200.0 if 200 <= i < 500 else (450.0 if i < 600 else 0.0),
                         flags=lambda i: cd.HAND_ON if 200 <= i < 500 else ((cd.HAND_ON | cd.HAND_PRESS) if i < 600 else 0),
                         eps=lambda i: 500 <= i < 600)
  out = drive(True, **band_then_press)
  assert out[499][2] != 0.0
  step = cd.HAND_LANE_GAP_UP_DPS * cd.DT_CTRL
  for a, b in zip(out[499:700], out[500:701]):                         # the press ends it: the gap widens at UP_DPS
    assert abs((b[1] - b[2]) - (a[1] - a[2])) <= step * 1.05 + 1e-6
  assert abs(out[599][1] - out[599][2] - out[599][3]) > cd.HAND_LANE_GAP_MIN_DEG + 0.8 * 100 * step


def test_with_phase_106_the_larger_overlay_wins(switches):
  kw = dict(tq=lambda i: 200.0 if 200 <= i < 500 else (450.0 if i < 600 else 0.0),
            flags=lambda i: cd.HAND_ON if 200 <= i < 500 else ((cd.HAND_ON | cd.HAND_PRESS) if i < 600 else 0),
            eps=lambda i: 500 <= i < 600)
  only = drive(True, **kw)
  cd.PRESS_MODEL_ONLY = True
  both = drive(True, **kw)
  p106 = drive(False, **kw)
  for a, b, c in zip(only, both, p106):
    assert abs(b[2]) >= max(abs(a[2]), abs(c[2])) - 1e-9
    assert b[:2] == a[:2] == c[:2]
