"""Phase 101 (report §137): the parking latch after a cold start / departure from P.
101a  'no GPS fix yet' arms the latch only within PARKING_V2_GPS_SIG_MAX_M of the start; a latch it armed alone is
      released once that distance is passed (P / R / 300 deg latches are not).
101b  the driver's engagement (cruise or MADS on) while latched: the marked-road release needs 0.3 s instead of 3 s for
      10 s, even if the brake cancels cruise meanwhile. Unmarked ground still never releases.
101c  the same engagement prompts 'Steering Paused / Parking Mode' once after 1 s if the latch still holds, whatever the
      speed or cruise state.
Kill: PARKING_V2_GPS_SIG_MAX_M = 0, PARKING_V2_ENGAGE_WINDOW_FRAMES = 0, lateral_info.PAUSED_PROMPT_ON_ENGAGE = False."""
import types

import pytest

from opendbc.car.hyundai.values import CarControllerParams as P
from phase_tests.harness import Sim

KPH = 1 / 3.6


@pytest.fixture(autouse=True)
def params():
  saved = (P.PARKING_V2_GPS_SIG_MAX_M, P.PARKING_V2_ENGAGE_WINDOW_FRAMES, P.PARKING_V2_ENGAGE_ROAD_FRAMES,
           P.PARKING_V2_ENGAGED_FRAMES)
  yield
  (P.PARKING_V2_GPS_SIG_MAX_M, P.PARKING_V2_ENGAGE_WINDOW_FRAMES, P.PARKING_V2_ENGAGE_ROAD_FRAMES,
   P.PARKING_V2_ENGAGED_FRAMES) = saved


def drive(s, n, mads=None, **kw):
  kw.setdefault("wheel", 0.0); kw.setdefault("cmd", kw["wheel"])
  for _ in range(n):
    if mads is not None:
      s.cc._cc_sp.mads.enabled = mads
    s.step(**kw)
  return bool(s.cc.parking_mode_active)


def test_shipped_values():
  assert P.PARKING_V2_GPS_SIG_MAX_M == 300.0
  assert P.PARKING_V2_ENGAGE_WINDOW_FRAMES == 1000 and P.PARKING_V2_ENGAGE_ROAD_FRAMES == 30
  assert P.PARKING_V2_CRUISE_FRAMES == 0                                 # 81a unchanged: cruise alone never releases


# ------------------------------------------------------------------ 101a
def test_gps_only_latch_released_after_300_m():
  s = Sim()
  assert drive(s, 320, v=20 * KPH, gps_fix_seen=False)                  # cold start, no fix: latched (18 m)
  assert drive(s, 4800, v=20 * KPH, gps_fix_seen=False)                 # 285 m in all: still latched
  assert s.cc.dist_since_start < 300.0
  assert not drive(s, 400, v=20 * KPH, gps_fix_seen=False)              # past 300 m: released
  assert not drive(s, 600, v=10 * KPH, gps_fix_seen=False)               # and the GPS sign cannot re-arm it


def test_gps_sign_does_not_arm_after_300_m():
  s = Sim()
  drive(s, 300, v=29 * KPH, gps_fix_seen=False, wheel=0.0)               # under 30 km/h: arms at 3 s
  s = Sim()
  s.cc.dist_since_start = 301.0
  assert not drive(s, 600, v=12 * KPH, gps_fix_seen=False)


@pytest.mark.parametrize("sig", [dict(gear='park'), dict(wheel=305.0)])
def test_real_signature_latch_not_released_by_distance(sig):
  s = Sim()
  assert drive(s, 320, v=0.0 if 'gear' in sig else 12 * KPH, gps_fix_seen=False, **sig)
  assert drive(s, 12000, v=12 * KPH, gps_fix_seen=False)                # 400 m of car park, no lanes: still latched


def test_gps_kill_switch():
  P.PARKING_V2_GPS_SIG_MAX_M = 0.0
  s = Sim()
  assert drive(s, 320, v=20 * KPH, gps_fix_seen=False)
  assert drive(s, 6000, v=20 * KPH, gps_fix_seen=False)                 # Phase 76 behaviour: held


# ------------------------------------------------------------------ 101b
def latched_from_park():
  s = Sim()
  assert drive(s, 400, v=0.0, gear='park')
  assert drive(s, 200, v=18 * KPH)
  return s


def test_cruise_press_then_brake_releases_on_marked_road():
  P.PARKING_V2_ENGAGED_FRAMES = 0                                        # isolate 101b from Phase 103
  s = latched_from_park()
  assert drive(s, 150, v=19 * KPH, cruise_enabled=True, lane_prob_min=0.0)   # press: window opens, no lanes yet
  assert drive(s, 10, v=19 * KPH, cruise_enabled=False, lane_prob_min=0.0)   # brake cancels cruise
  assert not drive(s, 31, v=19 * KPH, lane_prob_min=0.7)                     # lanes for 0.3 s inside the window


def test_mads_engagement_also_opens_the_window():
  P.PARKING_V2_ENGAGED_FRAMES = 0                                        # isolate 101b from Phase 103
  s = latched_from_park()
  assert drive(s, 5, v=19 * KPH, mads=True, lane_prob_min=0.0)
  assert not drive(s, 31, v=19 * KPH, mads=True, lane_prob_min=0.7)


def test_unmarked_ground_never_releases():
  P.PARKING_V2_ENGAGED_FRAMES = 0                                        # isolate 101b from Phase 103
  s = latched_from_park()
  assert drive(s, 900, v=19 * KPH, cruise_enabled=True, lane_prob_min=0.3)


def test_window_expires():
  P.PARKING_V2_ENGAGED_FRAMES = 0                                        # isolate 101b from Phase 103
  s = latched_from_park()
  drive(s, 5, v=19 * KPH, cruise_enabled=True)
  assert drive(s, 1000, v=19 * KPH, cruise_enabled=True, lane_prob_min=0.0)
  assert drive(s, 100, v=19 * KPH, cruise_enabled=True, lane_prob_min=0.7)  # window over: 3 s rule again
  assert not drive(s, 210, v=19 * KPH, cruise_enabled=True, lane_prob_min=0.7)


@pytest.mark.parametrize("kw", [dict(wheel=40.0), dict(v=12 * KPH), dict(cmd=12.0)])
def test_window_keeps_the_road_conditions(kw):
  P.PARKING_V2_ENGAGED_FRAMES = 0                                        # isolate 101b from Phase 103
  s = latched_from_park()
  drive(s, 5, v=19 * KPH, cruise_enabled=True)
  args = dict(v=19 * KPH, cruise_enabled=True, lane_prob_min=0.7); args.update(kw)
  assert drive(s, 200, **args)


def test_no_window_without_latch_and_kill():
  P.PARKING_V2_ENGAGED_FRAMES = 0                                        # isolate 101b from Phase 103
  P.PARKING_V2_ENGAGE_WINDOW_FRAMES = 0
  s = latched_from_park()
  drive(s, 5, v=19 * KPH, cruise_enabled=True)
  assert drive(s, 100, v=19 * KPH, cruise_enabled=True, lane_prob_min=0.7)   # old 3 s rule
  assert not drive(s, 210, v=19 * KPH, cruise_enabled=True, lane_prob_min=0.7)


def test_engagement_before_the_latch_opens_nothing():
  P.PARKING_V2_ENGAGED_FRAMES = 0                                        # isolate 101b from Phase 103
  s = Sim()
  drive(s, 5, v=0.0, gear='park', cruise_enabled=True)                   # already enabled when the latch arms
  assert drive(s, 400, v=0.0, gear='park', cruise_enabled=True)
  assert drive(s, 200, v=19 * KPH, cruise_enabled=True, lane_prob_min=0.7) # no new edge: 3 s rule
  assert s.cc.parking_engage_window == 0


# ------------------------------------------------------------------ 101c
def info_frame(li, v_kph=19.0, cruise=False, mads=False, paused=True, reason=4, pressed=False):
  CS = types.SimpleNamespace(steeringPressed=pressed, vEgo=v_kph / 3.6, cruiseState=types.SimpleNamespace(enabled=cruise))
  cs_sp = types.SimpleNamespace(lateralControlPaused=paused, lateralPausedReason=reason, gatewayFlags=16)
  return li.update(CS, cs_sp, True, mads)


def run_info(seq):
  from openpilot.sunnypilot.selfdrive.selfdrived.lateral_info import LateralInfo, EventNameSP
  li = LateralInfo(); n = 0
  for kw, frames in seq:
    for _ in range(frames):
      n += info_frame(li, **kw).count(EventNameSP.lateralPaused)
  return n


def test_prompt_after_press_and_brake_cancel():
  assert run_info([(dict(cruise=False, mads=True), 50), (dict(cruise=True, mads=True), 50),
                   (dict(cruise=False, mads=True), 200)]) == 1


def test_prompt_at_standstill_on_mads_engagement():
  assert run_info([(dict(v_kph=0.0), 50), (dict(v_kph=0.0, mads=True), 150)]) == 1


def test_no_prompt_if_latch_releases_within_a_second():
  assert run_info([(dict(), 10), (dict(cruise=True), 50), (dict(cruise=True, paused=False, reason=0), 300)]) == 0


def test_engage_prompt_kill():
  import openpilot.sunnypilot.selfdrive.selfdrived.lateral_info as LI
  old = LI.PAUSED_PROMPT_ON_ENGAGE
  try:
    LI.PAUSED_PROMPT_ON_ENGAGE = False
    assert run_info([(dict(v_kph=0.0), 50), (dict(v_kph=0.0, mads=True), 300)]) == 0
  finally:
    LI.PAUSED_PROMPT_ON_ENGAGE = old


def test_no_prompt_for_other_reasons():
  assert run_info([(dict(reason=7, v_kph=10.0), 10), (dict(reason=7, v_kph=10.0, mads=True), 300)]) == 0


# ------------------------------------------------------------------ 102 persistent status line
def status_frames(seq):
  from openpilot.sunnypilot.selfdrive.selfdrived.lateral_info import LateralInfo, EventNameSP
  li = LateralInfo(); out = []
  for kw, frames in seq:
    for _ in range(frames):
      out.append(EventNameSP.lateralPausedStatus in info_frame(li, **kw))
  return out


@pytest.mark.parametrize("reason", [1, 2, 3, 4, 8, 9])
def test_status_shown_while_paused(reason):
  st = status_frames([(dict(reason=reason, v_kph=40.0), 600)])
  assert not any(st[:99]) and all(st[100:])                              # after 1 s, for as long as it lasts


@pytest.mark.parametrize("reason", [5, 6, 10])
def test_no_status_for_driver_made_reasons(reason):
  assert not any(status_frames([(dict(reason=reason, v_kph=40.0), 600)]))


def test_low_speed_status_only_when_moving_after_2_s():
  assert not any(status_frames([(dict(reason=7, v_kph=0.0), 1000)]))
  st = status_frames([(dict(reason=7, v_kph=10.0), 400)])
  assert not any(st[:199]) and all(st[200:])


def test_status_clears_half_a_second_after_resume_and_kill():
  st = status_frames([(dict(reason=4), 300), (dict(paused=False, reason=0), 100)])
  assert all(st[100:349]) and not any(st[351:])
  import openpilot.sunnypilot.selfdrive.selfdrived.lateral_info as LI
  old = LI.PAUSED_STATUS
  try:
    LI.PAUSED_STATUS = False
    assert not any(status_frames([(dict(reason=4), 300)]))
  finally:
    LI.PAUSED_STATUS = old


def test_status_alert_text_and_priority():
  from openpilot.sunnypilot.selfdrive.selfdrived import events as E
  from openpilot.selfdrive.selfdrived.events import Priority
  from openpilot.cereal import custom
  assert custom.OnroadEventSP.EventName.lateralPausedStatus == 29
  sm = {'carStateSP': types.SimpleNamespace(lateralPausedReason=4)}
  a = E.lateral_paused_status_alert(None, None, sm, True, 0, None)
  assert a.alert_text_1 == "Steering Paused: Parking Mode" and "30 km/h" in a.alert_text_2
  assert a.priority == Priority.LOWEST and a.audible_alert == 0


# ------------------------------------------------------------------ 103 engaged latch: faint-lane road release
def test_103_shipped():
  assert P.PARKING_V2_ENGAGED_LANE_PROB == 0.3 and P.PARKING_V2_ENGAGED_FRAMES == 100
  assert P.PARKING_V2_ENGAGE_PRE_FRAMES == 1000 and P.PARKING_V2_ENGAGED_MIN_MS == pytest.approx(10 / 3.6)


def test_103_engaged_faint_lane_road_releases_after_1_s():
  s = latched_from_park()
  drive(s, 20, v=4 * KPH, cruise_enabled=True)                           # engage at walking pace (bc 07:38:44)
  drive(s, 2000, v=4 * KPH, cruise_enabled=False)                         # brake, queue: window long gone
  assert drive(s, 99, v=18 * KPH, lane_prob_min=0.35)                     # faint lanes, < 1 s: still latched
  assert not drive(s, 2, v=18 * KPH, lane_prob_min=0.35)


def test_103_engaged_before_the_latch_counts():
  s = Sim()
  drive(s, 20, v=12 * KPH, cruise_enabled=True)                          # bf order: engage, then the ramp arms it
  assert drive(s, 320, v=12 * KPH, wheel=305.0)
  assert s.cc.parking_engaged
  assert not drive(s, 110, v=18 * KPH, lane_prob_min=0.35)


@pytest.mark.parametrize("kw", [dict(lane_prob_min=0.25), dict(v=8 * KPH), dict(wheel=35.0), dict(cmd=11.0)])
def test_103_conditions(kw):
  s = latched_from_park()
  drive(s, 20, v=12 * KPH, cruise_enabled=True)
  a = dict(v=18 * KPH, lane_prob_min=0.35); a.update(kw)
  assert drive(s, 500, **a)


def test_103_not_engaged_no_release():
  s = Sim()
  s.cc._cc_sp.mads.enabled = True
  drive(s, 2000, v=40 * KPH, mads=True)                                  # MADS on long before (arrival)
  assert drive(s, 320, v=12 * KPH, wheel=305.0, mads=True)
  assert not s.cc.parking_engaged
  assert drive(s, 500, v=18 * KPH, lane_prob_min=0.35, mads=True)


def test_103_kill():
  P.PARKING_V2_ENGAGED_FRAMES = 0
  s = latched_from_park()
  drive(s, 20, v=12 * KPH, cruise_enabled=True)
  drive(s, 1100, v=12 * KPH)
  assert drive(s, 500, v=18 * KPH, lane_prob_min=0.35)


def test_103_prompt_when_latch_arms_after_engagement():
  assert run_info([(dict(paused=False, reason=0, cruise=True), 300), (dict(cruise=False), 200)]) == 1
  assert run_info([(dict(paused=False, reason=0, cruise=True), 1200), (dict(cruise=False), 200)]) == 0   # > 10 s
