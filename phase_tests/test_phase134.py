"""Phase 134 (report §159, t182; route cc 12-07 08:14:55 KST): the lane-dropout prompt carries no hands-on instruction
("Lane Lines Lost / Holding steering"; owner rule: no op-made hands-off warning), same status / size / priority / no sound,
and it is not shown while the driver is steering (|column torque| >= 120 now, or an EPS press within the last 1 s).
Display only: controlsd's latch and the steering are untouched; no HOD input.
Kill: events.LANE_DROPOUT_NO_HANDS_TEXT = False (old text), selfdrived.LANE_DROPOUT_HAND_SUPPRESS = False (always shown)."""
import pytest
import os

from openpilot.cereal import log
import openpilot.selfdrive.selfdrived.events as ev
import openpilot.selfdrive.selfdrived.selfdrived as sd
from openpilot.selfdrive.selfdrived.events import ET, EVENTS, Priority, AlertStatus, AlertSize, VisualAlert, AudibleAlert

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
EventName = log.OnroadEvent.EventName


def _alert():
  a = EVENTS[EventName.laneDropout][ET.PERMANENT]
  return a(None, None, None, True, 0, log.LongitudinalPersonality.standard) if callable(a) else a


def feed(h, seq):
  return [h.update(p, t) for p, t in seq]


def test_shipped_values():
  assert ev.LANE_DROPOUT_NO_HANDS_TEXT is True
  assert sd.LANE_DROPOUT_HAND_SUPPRESS is True and sd.LANE_DROPOUT_HAND_NM == 120.0 and sd.LANE_DROPOUT_HAND_HOLD_S == 2.0   # Phase 148: 1.0 -> 2.0


@pytest.mark.usefixtures("before_phase220")
def test_text_has_no_hands_wording():
  a = _alert()
  assert a.alert_text_1 == "Lane Lines Lost" and a.alert_text_2 == "Holding steering"
  for w in ("hand", "wheel", "keep", "take", "control"):
    assert w not in (a.alert_text_1 + " " + a.alert_text_2).lower()


@pytest.mark.usefixtures("before_phase220")
def test_same_priority_and_sound():
  a = _alert()
  assert a.alert_status == AlertStatus.userPrompt and a.alert_size == AlertSize.small
  assert a.priority == Priority.LOW and a.visual_alert == VisualAlert.none and a.audible_alert == AudibleAlert.none
  assert a.duration == int(0.2 / sd.DT_CTRL)


@pytest.mark.usefixtures("before_phase220")
def test_text_kill_switch(monkeypatch):
  monkeypatch.setattr(ev, "LANE_DROPOUT_NO_HANDS_TEXT", False)
  a = _alert()
  assert a.alert_text_2 == "Holding steering, keep hands on wheel" and a.priority == Priority.LOW


def test_hand_torque_and_press_window():
  h = sd.LaneDropoutHand()
  n = int(round(sd.LANE_DROPOUT_HAND_HOLD_S / sd.DT_CTRL))
  out = feed(h, [(False, 50.0)] * 10 + [(False, 119.9)] * 5 + [(False, 120.0)] + [(False, -130.0)] + [(False, 0.0)] * 5)
  assert not any(out[:15]) and out[15] and out[16] and not any(out[17:])   # torque counts only while it is there
  out = feed(h, [(True, 400.0)] * 3 + [(False, 0.0)] * (n + 20))
  assert all(out[:3 + n - 1]) and not any(out[3 + n + 1:])                  # a press keeps it LANE_DROPOUT_HAND_HOLD_S
  assert not any(feed(h, [(False, float('nan'))] * 5))                      # no torque reading: not a hand


def test_hand_kill_switch(monkeypatch):
  monkeypatch.setattr(sd, "LANE_DROPOUT_HAND_SUPPRESS", False)
  h = sd.LaneDropoutHand()
  assert not any(feed(h, [(True, 500.0)] * 20 + [(False, 300.0)] * 20))


def test_display_only_no_hod():
  src = open(os.path.join(ROOT, "openpilot/selfdrive/selfdrived/selfdrived.py")).read()
  assert "if self.sm['controlsState'].laneDropout and not _ld_hand:" in src
  assert src.count("_ld_hand") == 2
  i = src.index("class LaneDropoutHand")
  body = src[i:src.index("\ndef ", i)]
  assert "hod" not in body.lower() and "handsOn" not in body
  for f in ("openpilot/selfdrive/controls/controlsd.py", "opendbc_repo/opendbc/car/hyundai/carcontroller.py"):
    t = open(os.path.join(ROOT, f)).read()
    assert "LANE_DROPOUT_HAND_SUPPRESS" not in t and "LaneDropoutHand" not in t   # the latch and the steering untouched
