"""Phase 118 (routes c3 / c9; 28 of 32 logged 'take control / turn exceeds limit' alerts): no steerSaturated while the
car controller's Phase 58 hand-on gap cap (SF_HAND_GAP in carStateSP.steerFlags) bound the request within the last 0.5 s
and the model asks less than 2.9 m/s2 - the gap is op holding back for a resting hand, not a steering limit. A request
at op's 3 m/s2 cap still alerts. Only the event is exempt. Kill: HAND_GAP_SAT_EXEMPT = False."""
import os

import pytest

import openpilot.selfdrive.selfdrived.selfdrived as sd
from opendbc.car.hyundai import carcontroller as cc

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def feed(h, flags):
  return [h.update(f) for f in flags]


def test_shipped_values():
  assert sd.HAND_GAP_SAT_EXEMPT is True and sd.HAND_GAP_SAT_HOLD_S == 0.5 and sd.HAND_GAP_SAT_MAX_ACCEL == 2.9
  assert sd.SF_HAND_GAP == cc.SF_HAND_GAP == 1 << 29          # the bit matches the car controller


def test_event_only():
  src = open(os.path.join(ROOT, "openpilot/selfdrive/selfdrived/selfdrived.py")).read()
  assert "held_for_hand = hand_gap and abs(desired_lateral_accel) < HAND_GAP_SAT_MAX_ACCEL" in src
  assert "and not lc_push and not hand_hold and not held_for_hand:" in src
  assert src.count("held_for_hand") == 2
  for f in ("openpilot/selfdrive/controls/controlsd.py", "openpilot/selfdrive/controls/lib/latcontrol.py",
            "openpilot/selfdrive/controls/lib/latcontrol_angle.py", "opendbc_repo/opendbc/car/hyundai/carcontroller.py"):
    assert "HAND_GAP_SAT" not in open(os.path.join(ROOT, f)).read()   # steering and lac.saturated untouched


def test_flag_then_hold_window():
  h = sd.HandGapRecent()
  out = feed(h, [0] * 10 + [sd.SF_HAND_GAP] + [0] * 100)
  n = int(round(sd.HAND_GAP_SAT_HOLD_S / sd.DT_CTRL))
  assert not any(out[:10]) and all(out[10:10 + n]) and not any(out[10 + n + 1:])


def test_other_flags_do_not_count():
  h = sd.HandGapRecent()
  assert not any(feed(h, [0x40003, 0x140003, 1 << 28, 0xFFFFFFFF & ~sd.SF_HAND_GAP] * 50))


def test_kill_switch(monkeypatch):
  monkeypatch.setattr(sd, "HAND_GAP_SAT_EXEMPT", False)
  h = sd.HandGapRecent()
  assert not any(feed(h, [sd.SF_HAND_GAP] * 50))


@pytest.mark.parametrize("a_model,exempt", [(1.77, True), (-1.22, True), (2.89, True), (-3.19, False), (3.57, False)])
def test_logged_cases(a_model, exempt):
  # c9 155.5 s +1.77, c3 403.0 s -1.22 (hand gap bound): exempt; c5 1122.4 s -3.19 / c7 351.1 s -3.57: op's 3 m/s2 cap
  h = sd.HandGapRecent()
  hg = feed(h, [0x20040003] * 40 + [0x40003] * 10)[-1]
  assert (hg and abs(a_model) < sd.HAND_GAP_SAT_MAX_ACCEL) == exempt
