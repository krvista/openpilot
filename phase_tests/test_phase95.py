"""Phase 95 (routes b4 / b6): no "take control / turn exceeds limit" while the driver holds the wheel with column torque
under the steeringPressed threshold. Only the event is exempt."""
import os

import pytest

import openpilot.selfdrive.selfdrived.selfdrived as sd

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
IMPACT_TQ = (233.0, 428.0, 336.0, -25.0, -331.0, -351.0, -154.0, 50.0, 148.0, 78.0)   # route b6 4980.98 s on (hands off)


@pytest.fixture
def keep():
  saved = {k: getattr(sd, k) for k in ("HAND_HOLD_SAT_EXEMPT", "LC_PUSH_TORQUE", "LC_PUSH_FRAMES", "LC_PUSH_HOLD_S")}
  yield
  for k, v in saved.items():
    setattr(sd, k, v)


def feed(hh, n, tq):
  return [hh.update(tq) for _ in range(n)]


def test_shipped_values():
  assert sd.HAND_HOLD_SAT_EXEMPT is True
  assert sd.LC_PUSH_TORQUE == 150.0 and sd.LC_PUSH_FRAMES == 8 and sd.LC_PUSH_HOLD_S == 1.5


def test_event_is_gated_at_the_alert_only():
  src = open(os.path.join(ROOT, "openpilot/selfdrive/selfdrived/selfdrived.py")).read()
  assert "hand_hold = self.hand_hold.update(CS.steeringTorque)" in src
  assert "if lac.active and not recent_steer_pressed and not self.CP.notCar:" in src   # the 2 s press guard is unchanged
  assert "if undershooting and turning and lac.saturated and not lc_push and not hand_hold" in src   # (+ Phase 118)
  assert src.count("hand_hold") == 4 and src.count("self.hand_hold") == 2   # nothing else reads it
  lat = open(os.path.join(ROOT, "openpilot/selfdrive/controls/lib/latcontrol.py")).read()
  assert "and not steer_limited_by_safety and not CS.steeringPressed:" in lat and "HAND_HOLD" not in lat
  for f in ("openpilot/selfdrive/controls/controlsd.py", "opendbc_repo/opendbc/car/hyundai/carcontroller.py",
            "opendbc_repo/opendbc/car/hyundai/carstate.py"):
    assert "HAND_HOLD" not in open(os.path.join(ROOT, f)).read()      # no steering or pressed logic reads it


@pytest.mark.parametrize("sign", [1.0, -1.0])
def test_hold_on_either_side_exempts_after_eight_frames(sign):
  hh = sd.HandHold()
  assert feed(hh, 10, sign * 200.0) == [False] * 7 + [True] * 3


def test_hands_off_alert_fires_as_before():
  hh = sd.HandHold()
  assert not any(feed(hh, 500, 0.0))
  assert not any(feed(hh, 500, 149.0)) and not any(feed(hh, 500, -149.0))   # a resting hand below the threshold


def test_road_impact_does_not_exempt():
  hh = sd.HandHold()
  assert not any(hh.update(tq) for tq in IMPACT_TQ * 20)             # sign flips within 2-3 samples


def test_sign_flip_restarts_the_count():
  hh = sd.HandHold()
  assert not any(feed(hh, 7, 200.0) + feed(hh, 7, -200.0) + feed(hh, 7, 200.0))
  assert hh.update(200.0)


def test_hold_time_then_expires():
  hh = sd.HandHold()
  feed(hh, 8, -300.0)
  out = feed(hh, 200, 0.0)
  n = int(round(sd.LC_PUSH_HOLD_S / sd.DT_CTRL))
  assert all(out[:n - 1]) and not any(out[n:])


def test_logged_cases():
  hh = sd.HandHold()
  assert feed(hh, 8, 242.0)[-1]                                       # b6 3775.5 s: +189..+387 for the last second
  hh = sd.HandHold()
  assert feed(hh, 8, -182.0)[-1]                                      # b4 710.8 s: -121..-279


def test_kill_switch(keep):
  sd.HAND_HOLD_SAT_EXEMPT = False
  hh = sd.HandHold()
  assert not any(feed(hh, 300, 400.0))
  sd.HAND_HOLD_SAT_EXEMPT = True
  feed(hh, 8, 400.0)
  sd.HAND_HOLD_SAT_EXEMPT = False
  assert not hh.update(400.0) and hh.age == -1 and hh.count == 0
