"""Phase 119 (report §149): status line text fixes, display only (lateral_info.py / events.py; no steering change).
119a  the 0.5 s tail after a pause ends keeps the text of the reason that held the line instead of the generic
      'Steering Paused: Steer Manually' (c4-c9: 29 flashes, lateralPausedReason 0 at all of them).
119b  PR8 (request outside the envelope) with a driver press (steeringPressed or SF_DRIVER_PRESSED / SF_EPS_PRESSED) in
      the last 2 s reads 'Driver Steering' and gets no chime prompt (c4-c9: 14 PR8 episodes while the driver pushed).
Kill: lateral_info.PAUSED_STATUS_REASON_LATCH = False / lateral_info.PAUSED_PR8_PRESS_TEXT = False."""
import types

import pytest

import openpilot.sunnypilot.selfdrive.selfdrived.lateral_info as LI
from openpilot.sunnypilot.selfdrive.selfdrived import events as E

ST = LI.EventNameSP.lateralPausedStatus
PROMPT = LI.EventNameSP.lateralPaused


@pytest.fixture(autouse=True)
def switches():
  saved = (LI.PAUSED_STATUS_REASON_LATCH, LI.PAUSED_PR8_PRESS_TEXT, LI.PAUSED_PR8_PRESS_S)
  yield
  LI.PAUSED_STATUS_REASON_LATCH, LI.PAUSED_PR8_PRESS_TEXT, LI.PAUSED_PR8_PRESS_S = saved
  LI.LateralInfo()                                                      # leave no text override behind


def frames(seq, cruise=False):
  """seq: (kwargs, n). Returns the status line text per frame ('' = not shown) and the prompt texts."""
  inf = LI.LateralInfo(); out = []; prompts = []
  for kw, n in seq:
    kw = dict(kw)
    reason = kw.pop('reason', 0); v = kw.pop('v', 80.0); pressed = kw.pop('pressed', False); sf = kw.pop('sf', 0)
    CS = types.SimpleNamespace(steeringPressed=pressed, vEgo=v / 3.6, cruiseState=types.SimpleNamespace(enabled=cruise))
    sp = types.SimpleNamespace(lateralControlPaused=reason != 0, lateralPausedReason=reason, gatewayFlags=16, steerFlags=sf)
    sm = {'carStateSP': sp}
    for _ in range(n):
      ev = inf.update(CS, sp, True, True)
      out.append(E.lateral_paused_status_alert(None, CS, sm, True, 0, None).alert_text_1 if ST in ev else '')
      if PROMPT in ev:
        prompts.append(E.lateral_paused_alert(None, CS, sm, True, 0, None).alert_text_2)
  return out, prompts


def test_shipped_values():
  assert LI.PAUSED_STATUS_REASON_LATCH is True and LI.PAUSED_PR8_PRESS_TEXT is True
  assert LI.PAUSED_PR8_PRESS_S == 2.0
  assert LI.PAUSED_STATUS_OFF_S == 0.5 and LI.PAUSED_STATUS_ON_S == 1.0 and LI.PAUSED_STATUS_SKIP_REASONS == (5, 6, 10)
  assert LI.SF_DRIVER_PRESSED == 1 << 8 and LI.SF_EPS_PRESSED == 1 << 9


# ------------------------------------------------------------------ 119a
@pytest.mark.parametrize("reason,text", [(4, "Parking Mode"), (7, "Low Speed"), (8, "Turn Too Sharp"), (1, "Camera Signal Lost")])
def test_tail_keeps_the_pause_text(reason, text):
  st, _ = frames([(dict(reason=reason, v=40.0), 300), (dict(), 100)])
  tail = st[300:349]
  assert all(t == f"Steering Paused: {text}" for t in tail)            # c4 07:39:10: was 'Steer Manually'
  assert not any(st[351:])                                              # the line still ends 0.5 s after the pause


def test_tail_through_a_driver_reason_keeps_the_pause_text():
  st, _ = frames([(dict(reason=4, v=20.0), 300), (dict(reason=5, v=20.0, pressed=True), 30), (dict(), 100)])
  assert set(st[300:349]) == {"Steering Paused: Parking Mode"}


def test_line_timing_unchanged():
  seq = [(dict(reason=4, v=40.0), 300), (dict(), 30), (dict(reason=4, v=40.0), 50), (dict(), 200)]
  new, _ = frames(seq)
  LI.PAUSED_STATUS_REASON_LATCH = False; LI.PAUSED_PR8_PRESS_TEXT = False
  old, _ = frames(seq)
  assert [bool(t) for t in new] == [bool(t) for t in old]
  assert "Steering Paused: Steer Manually" in old and "Steering Paused: Steer Manually" not in new


def test_kill_a_restores_the_generic_tail():
  LI.PAUSED_STATUS_REASON_LATCH = False
  st, _ = frames([(dict(reason=4, v=40.0), 300), (dict(), 100)])
  assert set(st[300:349]) == {"Steering Paused: Steer Manually"}


def test_raw_reason_used_without_lateral_info_override():
  LI.LateralInfo()
  sm = {'carStateSP': types.SimpleNamespace(lateralPausedReason=4)}
  assert E.lateral_paused_status_alert(None, None, sm, True, 0, None).alert_text_1 == "Steering Paused: Parking Mode"


# ------------------------------------------------------------------ 119b
@pytest.mark.parametrize("press", [dict(pressed=True), dict(sf=LI.SF_DRIVER_PRESSED), dict(sf=LI.SF_EPS_PRESSED)])
def test_pr8_under_a_press_reads_driver_steering(press):
  st, prompts = frames([(dict(reason=8, **press), 150), (dict(), 100)])
  shown = {t for t in st if t}
  assert shown == {"Steering Paused: Driver Steering"}                  # c5 21:24:58: was 'Turn Too Sharp'
  assert prompts == []


def test_pr8_right_after_a_press_reads_driver_steering_then_turn_too_sharp():
  # the driver pushed (lane change) and let go; the request stays outside the envelope
  st, _ = frames([(dict(reason=0, pressed=True), 100), (dict(reason=8), 400)])
  assert st[199] == "Steering Paused: Driver Steering"                  # shown after 1 s, press 1 s ago
  assert st[310] == "Steering Paused: Turn Too Sharp"                   # 2.1 s after the press: the turn itself
  assert st[-1] == "Steering Paused: Turn Too Sharp"


def test_pr8_hands_off_unchanged():
  st, prompts = frames([(dict(reason=8), 300)], cruise=True)
  assert set(st[100:]) == {"Steering Paused: Turn Too Sharp"}
  assert prompts == ["Turn Too Sharp"]


def test_pr8_press_skips_the_prompt_until_two_seconds_without_press():
  _, prompts = frames([(dict(reason=8, pressed=True), 100), (dict(reason=8), 150)], cruise=True)
  assert prompts == []                                                  # within 2 s of the press (c5 21:12:45 pattern)
  _, prompts = frames([(dict(reason=8, pressed=True), 100), (dict(reason=8), 250)], cruise=True)
  assert prompts == ["Turn Too Sharp"]                                  # PR8 outlasting the press still prompts


def test_pr8_tail_after_press_reads_driver_steering():
  st, _ = frames([(dict(reason=8, pressed=True), 150), (dict(pressed=True), 100)])
  assert set(st[150:199]) == {"Steering Paused: Driver Steering"}


def test_kill_b():
  LI.PAUSED_PR8_PRESS_TEXT = False
  st, _ = frames([(dict(reason=8, pressed=True), 150)])
  assert set(st[100:]) == {"Steering Paused: Turn Too Sharp"}
  _, prompts = frames([(dict(reason=8, pressed=True), 100), (dict(reason=8), 150)], cruise=True)
  assert prompts == ["Turn Too Sharp"]                                  # old: 1 s after steeringPressed
