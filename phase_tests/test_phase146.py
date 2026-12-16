"""Phase 146 (12-16, t202, report §178): borrowed from upstream openpilot v1.0 / sunnypilot (report §177), all "borrow"
and "consider" items applied (owner decision). Every behavioural item has a kill switch that restores HEAD 39600d749.

  robust-1   panda safety-mode race: manager also drops the OBD multiplexing pair on the offroad transition (upstream makes
             ControlsReady / FirmwareQueryDone / ObdMultiplexing* CLEAR_ON_OFFROAD_TRANSITION; the first two were already
             dropped by Phase 70b) - session_gates.DROP_OBD_MUX_PARAMS; pandad does not arm on an empty CarParams /
             CarParamsSP (sunnypilot 5966b94) - panda_safety.cc SKIP_EMPTY_CAR_PARAMS
  robust-3   selfdrived: UsbGpuLoading / UsbGpuActive read by params_thread (10 Hz), not on the 100 Hz loop -
             SELFDRIVED_PARAMS_OFFLOOP
  robust-2   selfdrived: posenet / locationd / paramsd alerts only once the message was received - LOCALIZER_SEEN_GUARD
  ccnc-2     roadsim_cal: MDPS per-frame step limit (MDPS_STEP_DEG ~2.3) and relay frames (tools only)
  ccnc-1     panda: CCNC angle frames must keep the LKAS_ALT torque fields idle (opendbc test_hyundai_canfd_i6n.py) -
             HYUNDAI_CCNC_TORQUE_FIELDS_IDLE (C, needs a reflash)
  robust-21  desire_helper: a press held from before lateral engaged is not a lane-change nudge - LC_PRESS_FRESH
  robust-4   EventsBase.clear / contains / create_alerts (EVENTS_CLEAR_FAST) and the controlsd lead cache (LEAD_CACHE),
             both identical in output; card's carControlSP reader change NOT ported (not identical)
  robust-6   pandad: NO_OUTPUT before power save (NO_OUTPUT_BEFORE_POWER_SAVE)
  robust-17  comma four: no alert of the previous session (STALE_ALERT_CLEAR)"""
import os
import random
import re
import sys
import types

import numpy as np
import pytest

from phase_tests.harness_noncontrol import FakeParams  # noqa: F401 (stub install side effect)
from phase_tests.harness import Sim
from phase_tests import test_phase141 as t141
from phase_tests.test_phase75b import _FSM
from openpilot.cereal import custom, log
import openpilot.cereal.messaging as messaging
import openpilot.selfdrive.selfdrived.selfdrived as sdmod
import openpilot.sunnypilot.selfdrive.controls.controlsd_ext as cx
import openpilot.sunnypilot.selfdrive.selfdrived.events_base as eb
from openpilot.selfdrive.selfdrived.events import Events, ET
from openpilot.sunnypilot.selfdrive.selfdrived.events import EventsSP
from openpilot.common import session_gates as sg

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
LCS = log.LaneChangeState
KPH = 1 / 3.6


def src(rel):
  with open(os.path.join(ROOT, rel), encoding="utf-8") as f:
    return f.read()


# ------------------------------------------------------------------ robust-1: safety-mode race
class _Params:
  def __init__(self, d):
    self.d = dict(d); self.removed = []

  def remove(self, k):
    self.removed.append(k); self.d.pop(k, None)


@pytest.fixture
def sgk():
  keep = (sg.DROP_SESSION_GATES, sg.DROP_OBD_MUX_PARAMS)
  yield sg
  sg.DROP_SESSION_GATES, sg.DROP_OBD_MUX_PARAMS = keep


def test_r1_offroad_drop_includes_the_obd_pair(sgk):
  keys = {"ControlsReady": True, "FirmwareQueryDone": True, "ObdMultiplexingChanged": True, "ObdMultiplexingEnabled": True,
          "CarParams": b"x", "CarParamsSP": b"y"}
  p = _Params(keys)
  assert sg.drop(p) == ("ControlsReady", "FirmwareQueryDone", "ObdMultiplexingChanged", "ObdMultiplexingEnabled")
  assert set(p.d) == {"CarParams", "CarParamsSP"}             # CarParams stays: the gates decide, as in Phase 70b
  sg.DROP_OBD_MUX_PARAMS = False                               # kill: Phase 70b exactly
  p = _Params(keys)
  assert sg.drop(p) == ("ControlsReady", "FirmwareQueryDone") and p.removed == ["ControlsReady", "FirmwareQueryDone"]
  sg.DROP_SESSION_GATES = False
  p = _Params(keys)
  assert sg.drop(p) == () and p.removed == []
  # the same four keys upstream v1.0 makes CLEAR_ON_OFFROAD_TRANSITION; params_keys.h itself is unchanged (kill switch)
  keys_h = src("openpilot/common/params_keys.h")
  for k in sg.SESSION_GATES + sg.OBD_MUX_PARAMS:
    m = re.search(r'\{"%s", \{([^}]*)\}\}' % k, keys_h)
    assert m and "CLEAR_ON_OFFROAD_TRANSITION" not in m.group(1), k
  # manager calls drop() on the offroad edge
  assert "session_gates.drop(params)" in src("openpilot/system/manager/manager.py")


def test_r1_obd_pair_is_what_pandad_follows():
  body = src("openpilot/selfdrive/pandad/panda_safety.cc")
  upd = body[body.index("void PandaSafety::updateMultiplexingMode()"):body.index("std::vector<std::string> PandaSafety::fetchCarParams()")]
  assert 'params_.getBool("ObdMultiplexingEnabled")' in upd and 'params_.putBool("ObdMultiplexingChanged", true)' in upd


def _fetch_model(params, skip_empty):
  """panda_safety.cc fetchCarParams()"""
  if not params.get("FirmwareQueryDone") or not params.get("ControlsReady"):
    return []
  cp, cp_sp = params.get("CarParams", b""), params.get("CarParamsSP", b"")
  if skip_empty and (not cp or not cp_sp):
    return []
  return [cp, cp_sp]


def test_r1_no_arming_on_empty_car_params():
  body = src("openpilot/selfdrive/pandad/panda_safety.cc")
  assert "static constexpr bool SKIP_EMPTY_CAR_PARAMS = true;" in body
  fetch = body[body.index("std::vector<std::string> PandaSafety::fetchCarParams()"):body.index("void PandaSafety::setSafetyMode")]
  assert re.search(r'if \(!params_\.getBool\("FirmwareQueryDone"\)\) \{\s+return \{\};', fetch)
  assert re.search(r'if \(!params_\.getBool\("ControlsReady"\)\) \{\s+return \{\};', fetch)
  assert re.search(r"if \(SKIP_EMPTY_CAR_PARAMS && \(car_params\.empty\(\) \|\| car_params_sp\.empty\(\)\)\) \{\s+return \{\};", fetch)
  assert "return {car_params, car_params_sp};" in fetch
  # configureSafetyMode only arms on a non-empty result (otherwise it retries on the next 10 Hz tick)
  conf = body[body.index("void PandaSafety::configureSafetyMode"):body.index("void PandaSafety::updateMultiplexingMode")]
  assert re.search(r"if \(!car_params\.empty\(\)\) \{.*?setSafetyMode\(car_params\);\s+safety_configured_ = true;", conf, re.S)
  gates = {"FirmwareQueryDone": True, "ControlsReady": True}
  assert _fetch_model(dict(gates, CarParams=b"cp", CarParamsSP=b"sp"), True) == [b"cp", b"sp"]
  assert _fetch_model(dict(gates, CarParams=b"", CarParamsSP=b"sp"), True) == []
  assert _fetch_model(dict(gates, CarParams=b"cp"), True) == []
  assert _fetch_model(dict(gates, CarParams=b""), False) == [b"", b""]   # kill: HEAD parses the empty buffer


# ------------------------------------------------------------------ robust-3 / robust-2: selfdrived
class _CountingParams:
  def __init__(self, d):
    self.d = d; self.reads = []

  def get_bool(self, k):
    self.reads.append(k); return bool(self.d.get(k, False))

  def get(self, k, return_default=False):
    self.reads.append(k); return self.d.get(k)


@pytest.fixture
def sdk():
  keep = (sdmod.SELFDRIVED_PARAMS_OFFLOOP, sdmod.LOCALIZER_SEEN_GUARD)
  yield sdmod
  sdmod.SELFDRIVED_PARAMS_OFFLOOP, sdmod.LOCALIZER_SEEN_GUARD = keep


def test_r3_update_events_reads_no_params():
  s = src("openpilot/selfdrive/selfdrived/selfdrived.py")
  ue = s[s.index("  def update_events(self, CS):"):s.index("  def _replayed_car_state(self):")]
  assert "UsbGpu" not in ue and "loading, big_active = self.usbgpu_params()" in ue
  reads = re.findall(r"self\.params\.(get\w*)\(", ue)
  assert reads == [], reads                                     # only the DriverTooDistracted put / remove (edges) remain
  th = s[s.index("  def params_thread(self, evt):"):s.index("  def run(self):")]
  assert 'self.usbgpu_loading = self.params.get_bool("UsbGpuLoading")' in th
  assert 'self.usbgpu_active = self.params.get("UsbGpuActive")' in th
  assert "time.sleep(0.1)" in th
  init = s[s.index("  def __init__(self, CP=None, CP_SP=None):"):s.index("    # Setup sockets")]
  assert 'self.usbgpu_loading = self.params.get_bool("UsbGpuLoading")' in init   # valid before the thread's first pass


def test_r3_cache_and_kill(sdk):
  p = _CountingParams({"UsbGpuLoading": True, "UsbGpuActive": False})
  me = types.SimpleNamespace(params=p, usbgpu_loading=False, usbgpu_active=None)
  assert sdmod.SelfdriveD.usbgpu_params(me) == (False, None) and p.reads == []   # the 100 Hz call touches no file
  sdk.SELFDRIVED_PARAMS_OFFLOOP = False
  assert sdmod.SelfdriveD.usbgpu_params(me) == (True, False) and p.reads == ["UsbGpuLoading", "UsbGpuActive"]   # HEAD


def test_r3_params_thread_refreshes_the_cache(sdk):
  p = _CountingParams({"UsbGpuLoading": True, "UsbGpuActive": True, "LongitudinalPersonality": 1})
  evt = types.SimpleNamespace(n=0)
  def is_set():
    evt.n += 1
    return evt.n > 1
  evt.is_set = is_set
  me = types.SimpleNamespace(params=p, usbgpu_loading=False, usbgpu_active=None, CP=types.SimpleNamespace(openpilotLongitudinalControl=False),
                             mads=types.SimpleNamespace(read_params=lambda: None))
  sdmod.time, keep = types.SimpleNamespace(sleep=lambda s: None, monotonic=sdmod.time.monotonic), sdmod.time
  try:
    sdmod.SelfdriveD.params_thread(me, evt)
  finally:
    sdmod.time = keep
  assert me.usbgpu_loading is True and me.usbgpu_active is True


def test_r2_localizer_alerts_need_the_message(sdk):
  me = types.SimpleNamespace(sm=types.SimpleNamespace(seen={"deviceMotion": False, "vehicleParameters": True}))
  assert sdmod.SelfdriveD.localizer_seen(me, "deviceMotion") is False
  assert sdmod.SelfdriveD.localizer_seen(me, "vehicleParameters") is True
  sdk.LOCALIZER_SEEN_GUARD = False
  assert sdmod.SelfdriveD.localizer_seen(me, "deviceMotion") is True        # HEAD: defaults raise the alert
  s = src("openpilot/selfdrive/selfdrived/selfdrived.py")
  assert "if self.localizer_seen('deviceMotion') and not self.sm['deviceMotion'].posenetOK:" in s
  assert "if self.localizer_seen('deviceMotion') and not self.sm['deviceMotion'].inputsOK:" in s
  assert "if (self.localizer_seen('vehicleParameters') and not self.sm['vehicleParameters'].valid and cal_status" in s
  # the defaults really are 'failed': without the guard a never-received deviceMotion raises both alerts
  dm = messaging.new_message('deviceMotion').deviceMotion
  assert dm.posenetOK is False and dm.inputsOK is False
  assert messaging.new_message('vehicleParameters').vehicleParameters.valid is False


# ------------------------------------------------------------------ robust-6: pandad order
def test_r6_no_output_before_power_save():
  s = src("openpilot/selfdrive/pandad/pandad.cc")
  body = s[s.index("bool power_save_desired = !ignition_local;"):s.index("if (!panda->comms_healthy())")]
  assert "static constexpr bool NO_OUTPUT_BEFORE_POWER_SAVE = true;" in s
  i_first = body.index("if (NO_OUTPUT_BEFORE_POWER_SAVE && close_relay_now)")
  i_ps = body.index("panda->set_power_saving(power_save_desired);")
  i_last = body.index("if (!NO_OUTPUT_BEFORE_POWER_SAVE && close_relay_now)")
  assert i_first < i_ps < i_last
  assert "bool should_close_relay = !ignition_local || !is_onroad;" in body
  assert ("bool close_relay_now = should_close_relay && (health.safety_mode_pkt != "
          "(uint8_t)(cereal::CarParams::SafetyModel::NO_OUTPUT));") in body
  assert body.count("panda->set_safety_model(cereal::CarParams::SafetyModel::NO_OUTPUT);") == 2   # one per order
  # the health was read before both calls (one USB round per tick as before)
  assert s.index("bool ignition_local =") < s.index("bool power_save_desired = !ignition_local;")


# ------------------------------------------------------------------ robust-17: comma four stale alert
@pytest.fixture
def ar(monkeypatch):
  mod = t141._import_stubbed(monkeypatch, t141.AR, t141.AR_STUBS, t141._ar_prep)
  yield mod
  t141._cleanup(monkeypatch, t141.AR, t141.AR_STUBS)


class _Size(int):
  @property
  def raw(self):
    return int(self)


class _SSM(dict):
  """selfdriveState with an alert on screen, received at recv_frame"""
  def __init__(self, recv_frame):
    super().__init__(selfdriveState=types.SimpleNamespace(enabled=True, alertSize=_Size(2), alertText1="TAKE CONTROL", alertText2="x",
                                                          alertStatus=_Size(2), alertHudVisual=0, alertType="steerSaturated/warning"),
                     selfdriveStateSP=types.SimpleNamespace(mads=types.SimpleNamespace(enabled=False)))
    self.updated = {"selfdriveState": True}
    self.recv_frame = {"selfdriveState": recv_frame}
    self.recv_time = {"selfdriveState": 0.0}


def test_r17_stale_alert_not_shown(ar, monkeypatch):
  ar.ui_state.started_frame = 100
  ar.ui_state.started_time = 0.0
  me = types.SimpleNamespace(_prev_alert=None)
  assert ar.AlertRenderer.get_alert(me, _SSM(50)) is None and me._prev_alert is None   # received before this session
  got = ar.AlertRenderer.get_alert(me, _SSM(120))
  assert got is not None and got.text1 == "TAKE CONTROL" and me._prev_alert is got
  ar.AlertRenderer._offroad_transition(me)
  assert me._prev_alert is None                                  # the held alert is not faded into the next session
  monkeypatch.setattr(ar, "STALE_ALERT_CLEAR", False)
  assert ar.AlertRenderer.get_alert(me, _SSM(50)) is not None    # HEAD


def test_r17_callback_registered():
  s = src("openpilot/selfdrive/ui/mici/onroad/alert_renderer.py")
  assert "STALE_ALERT_CLEAR = True" in s
  assert "if STALE_ALERT_CLEAR:\n      ui_state.add_offroad_transition_callback(self._offroad_transition)" in s
  assert "if STALE_ALERT_CLEAR and sm.recv_frame['selfdriveState'] < ui_state.started_frame:\n      return None" in s
  ui = src("openpilot/selfdrive/ui/ui_state.py")
  assert "for callback in self._offroad_transition_callbacks:" in ui and "self.started_frame = self.sm.frame" in ui


# ------------------------------------------------------------------ ccnc-1: panda torque fields
def test_c1_panda_check_and_car_controller_frames():
  h = src("opendbc_repo/opendbc/safety/modes/hyundai_canfd.h")
  assert "#define HYUNDAI_CCNC_TORQUE_FIELDS_IDLE 1" in h
  blk = h[h.index("#if HYUNDAI_CCNC_TORQUE_FIELDS_IDLE"):h.index("#endif", h.index("#if HYUNDAI_CCNC_TORQUE_FIELDS_IDLE"))]
  assert "if (get_hyundai_ccnc()) {" in blk
  assert "((msg->data[6] & 0xFU) << 7U) | (msg->data[5] >> 1U)" in blk and "(torque_raw != 1024U) || GET_BIT(msg, 52U)" in blk
  # every LKAS_ALT the real car controller sends keeps the fields idle: active, passive, pressed, parking, lane change
  sim = Sim()
  seen = 0
  for i in range(1500):
    v = (5.0 if i < 300 else 25.0)
    sim.step(v=v, cmd=(10.0 if (i // 200) % 2 else -6.0), wheel=0.0, tq=(400.0 if 700 <= i < 760 else 0.0), lat_active=(i % 600) > 40,
             blinker=900 <= i < 1100, lfa_state=0, lead_dist=6.0)
    m = sim.lkas_alt()
    assert m["TORQUE_REQUEST"] == 0 and m["STEER_REQ"] == 0, i
    seen += 1
  assert seen == 1500


# ------------------------------------------------------------------ robust-21: lane-change press freshness
def _dh():
  FakeParams().put("LaneTurnValue", "20"); FakeParams().put_bool("LaneTurnDesire", False); FakeParams().put("AutoLaneChangeTimer", 0)
  from openpilot.selfdrive.controls.lib import desire_helper as dh
  return dh


@pytest.fixture
def dhk():
  dh = _dh()
  keep = (dh.LC_PRESS_FRESH, dh.LC_DESIRE_SOFT_NM)
  yield dh
  dh.LC_PRESS_FRESH, dh.LC_DESIRE_SOFT_NM = keep


def _cs(v=80.0, lb=False, rb=False, bsl=False, bsr=False, pressed=False, tq=0.0):
  return types.SimpleNamespace(vEgo=v * KPH, leftBlinker=lb, rightBlinker=rb, leftBlindspot=bsl, rightBlindspot=bsr,
                               steeringPressed=pressed, steeringTorque=tq, brakePressed=False)


def _engage_while_pressing(dh, n_after=5):
  """blinker right on, pressing right (EPS flag) with lateral OFF, then lateral comes on with the press still held"""
  DH = dh.DesireHelper()
  for _ in range(10):
    DH.update(_cs(rb=True, pressed=True, tq=-400.0), False, 0.0)
  states = []
  for _ in range(n_after):
    DH.update(_cs(rb=True, pressed=True, tq=-400.0), True, 0.0)
    states.append(DH.lane_change_state)
  return DH, states


def test_r21_press_held_through_engagement_does_not_start(dhk):
  DH, states = _engage_while_pressing(dhk)
  assert states[0] == LCS.preLaneChange and set(states) == {LCS.preLaneChange}   # the blinker edge, no start
  assert DH.desire == log.Desire.none
  DH.update(_cs(rb=True), True, 0.0)                                              # released
  DH.update(_cs(rb=True, pressed=True, tq=-400.0), True, 0.0)                     # pressed again: a nudge
  assert DH.lane_change_state == LCS.laneChangeStarting and DH.desire == log.Desire.laneChangeRight


def test_r21_kill_is_head(dhk):
  dhk.LC_PRESS_FRESH = False
  DH, states = _engage_while_pressing(dhk)
  assert states[:2] == [LCS.preLaneChange, LCS.laneChangeStarting]                # HEAD: the held press starts it


def test_r21_press_after_engagement_counts(dhk):
  DH = dhk.DesireHelper()
  DH.update(_cs(), True, 0.0)
  DH.update(_cs(rb=True), True, 0.0)
  assert DH.lane_change_state == LCS.preLaneChange
  DH.update(_cs(rb=True, pressed=True, tq=-400.0), True, 0.0)
  assert DH.lane_change_state == LCS.laneChangeStarting


def test_r21_press_wrong_side_and_bsm_unchanged(dhk):
  DH = dhk.DesireHelper()
  DH.update(_cs(), True, 0.0); DH.update(_cs(rb=True), True, 0.0)
  DH.update(_cs(rb=True, pressed=True, tq=400.0), True, 0.0)                      # toward the other side
  assert DH.lane_change_state == LCS.preLaneChange
  DH = dhk.DesireHelper()
  DH.update(_cs(), True, 0.0); DH.update(_cs(rb=True, bsr=True), True, 0.0)
  DH.update(_cs(rb=True, bsr=True, pressed=True, tq=-400.0), True, 0.0)            # 37b blind-spot block
  assert DH.lane_change_state == LCS.preLaneChange


def test_r21_press_held_through_end_of_change_as_head(dhk):
  """Phase 128 press restart: lateral on all along, the press began after engagement -> counts as before"""
  for fresh in (True, False):
    dhk.LC_PRESS_FRESH = fresh
    DH = dhk.DesireHelper()
    DH.update(_cs(), True, 0.0); DH.update(_cs(rb=True), True, 0.0)
    DH.update(_cs(rb=True, pressed=True, tq=-400.0), True, 0.5)
    assert DH.lane_change_state == LCS.laneChangeStarting
    for _ in range(12):
      DH.update(_cs(rb=True, pressed=True, tq=-400.0), True, 0.5)
    DH.update(_cs(rb=True, pressed=True, tq=-400.0), True, 0.0)                    # the model ends the change
    assert DH.lane_change_state == LCS.preLaneChange
    DH.update(_cs(rb=True, pressed=True, tq=-400.0), True, 0.0)
    assert DH.lane_change_state == LCS.laneChangeStarting, fresh


def test_r21_soft_push_path_untouched(dhk):
  """Phase 128: the press latch only gates the 350 press path; the soft flag keeps its own freshness (soft_armed)"""
  DH = dhk.DesireHelper()
  DH.update(_cs(), True, 0.0); DH.update(_cs(rb=True), True, 0.0)
  DH.update(_cs(rb=True, tq=-260.0), True, 0.0, soft_push=-1)
  assert DH.lane_change_state == LCS.laneChangeStarting
  s = src("openpilot/selfdrive/controls/lib/desire_helper.py")
  assert s.count("press = self.steering_pressed if LC_PRESS_FRESH else carstate.steeringPressed") == 1
  assert "torque_applied = press and" in s and "soft_push" in s


def _engage_while_pushing(dh, v=60.0, n_after=5):
  """blinker right on, 400 Nm held right (EPS flag AND the Phase 128 soft flag) with lateral OFF, then lateral comes on"""
  DH = dh.DesireHelper()
  for _ in range(10):
    DH.update(_cs(v=v, rb=True, pressed=True, tq=-400.0), False, 0.0, soft_push=-1)
  states = []
  for _ in range(n_after):
    DH.update(_cs(v=v, rb=True, pressed=True, tq=-400.0), True, 0.0, soft_push=-1)
    states.append(DH.lane_change_state)
  return DH, states


def test_r21_soft_push_held_through_engagement_does_not_start(dhk):
  """review r1: at >= 45 km/h the 350 press also raises the 220 soft flag; the soft path must not start the change either"""
  DH, states = _engage_while_pushing(dhk)
  assert set(states) == {LCS.preLaneChange} and DH.desire == log.Desire.none and not DH.soft_armed
  DH.update(_cs(v=60.0, rb=True), True, 0.0, soft_push=0)                                # released: re-armed
  assert DH.lane_change_state == LCS.preLaneChange and DH.soft_armed
  DH.update(_cs(v=60.0, rb=True, tq=-260.0), True, 0.0, soft_push=-1)                   # pushed again: starts
  assert DH.lane_change_state == LCS.laneChangeStarting and DH.desire == log.Desire.laneChangeRight


def test_r21_soft_push_held_through_engagement_kill_is_head(dhk):
  dhk.LC_PRESS_FRESH = False
  DH, states = _engage_while_pushing(dhk)
  assert states[:2] == [LCS.preLaneChange, LCS.laneChangeStarting]


def test_r21_soft_push_blinker_edge_unchanged(dhk):
  """lateral on all along: a blinker edge with a push already held stays armed as in HEAD (SoftLaneChangePush restarts its
  count at the blinker onset, so a held push only reaches the flag after the 8 fresh frames)"""
  for fresh in (True, False):
    dhk.LC_PRESS_FRESH = fresh
    DH = dhk.DesireHelper()
    DH.update(_cs(v=60.0), True, 0.0)
    DH.update(_cs(v=60.0, rb=True, tq=-260.0), True, 0.0, soft_push=-1)
    assert DH.soft_armed, fresh
    DH.update(_cs(v=60.0, rb=True, tq=-260.0), True, 0.0, soft_push=-1)
    assert DH.lane_change_state == LCS.laneChangeStarting, fresh


def test_r21_lateral_off_drops_the_latch(dhk):
  DH = dhk.DesireHelper()
  DH.update(_cs(rb=True, pressed=True, tq=-400.0), True, 0.0)
  assert DH.steering_pressed
  DH.update(_cs(rb=True, pressed=True, tq=-400.0), False, 0.0)
  assert not DH.steering_pressed
  DH.update(_cs(rb=True, pressed=True, tq=-400.0), True, 0.0)
  assert not DH.steering_pressed                                                    # needs a new press edge


# ------------------------------------------------------------------ ccnc-2: roadsim_cal MDPS step limit
def _rs():
  sys.path.insert(0, os.path.join(ROOT, "tools/i6nv3_bench/roadsim_cal"))
  import roadsim_cal as rs
  import cal
  return rs, cal


def test_c2_roadsim_step_option():
  rs, cal = _rs()
  assert rs.CHAIN["MDPS_STEP_DEG"] == 0.0 and rs.CHAIN["MDPS_RELAY_FRAMES"] == 0       # default = the Phase 144 chain
  for k in ("CAL_HI_G1", "CAL_SMALL_G1"):
    assert cal.PRESETS[k + "_STEP"] == dict(cal.PRESETS[k], MDPS_STEP_DEG=2.3)
    assert cal.PRESETS[k + "_STEP_R2"] == dict(cal.PRESETS[k], MDPS_STEP_DEG=2.3, MDPS_RELAY_FRAMES=2)
  sc = rs.synthetic("curve", v_kph=70, k=1.8e-3)
  a = rs.simulate(sc, P=rs.params(**cal.PRESETS["CAL_HI_G1"]), seed=1)
  b = rs.simulate(sc, P=rs.params(**cal.PRESETS["CAL_HI_G1_STEP"]), seed=1)
  assert b["mdps_step_frames"] == 0 and np.array_equal(a["e"], b["e"])               # the sim's TX rate never steps > 2.3

  def jumpy(P):
    def step(o):
      return 0.02 if o.t > 5.0 else 0.0          # a 0.02 1/m command step: tens of degrees at once
    return step
  sc = dict(name="j", v=np.full(1000, 20.0 / 3.6), k_road=np.zeros(1000), e0=0.0)
  P = rs.params(**cal.PRESETS["CAL_G1"])
  a = rs.simulate(sc, P=dict(P, CURV_JERK=1e9, TX_JERK=1e9), controller=jumpy, noise=False)
  b = rs.simulate(sc, P=dict(P, CURV_JERK=1e9, TX_JERK=1e9, MDPS_STEP_DEG=2.3), controller=jumpy, noise=False)
  assert a["mdps_step_frames"] == 0 and b["mdps_step_frames"] > 5
  assert np.abs(np.diff(b["wheel"])).max() <= 2.3 + 1e-9 < np.abs(np.diff(a["wheel"])).max()
  lin = rs.simulate(sc, P=dict(P, LINEAR=True, MDPS_STEP_DEG=2.3), controller=jumpy, noise=False)
  assert lin["mdps_step_frames"] == 0                                                   # margins (linear) are unaffected
  c = rs.simulate(sc, P=dict(P, CURV_JERK=1e9, TX_JERK=1e9, MDPS_RELAY_FRAMES=2), controller=jumpy, noise=False)
  i0 = int(np.argmax(np.abs(a["wheel"]) > 0.01)); i1 = int(np.argmax(np.abs(c["wheel"]) > 0.01))
  assert i1 - i0 == 2                                                                   # the relay frames add delay


# ------------------------------------------------------------------ robust-4: events / lead cache
def _event_stream(E, rng, n=3000):
  keys = list(E.event_counters)
  out = []
  for i in range(n):
    for _ in range(rng.choice((0, 0, 1, 2, 3))):
      E.add(rng.choice(keys), static=(rng.random() < 0.01))
    if rng.random() < 0.05 and E.events:
      E.remove(rng.choice(E.events), static=rng.random() < 0.5)
    if rng.random() < 0.02:
      E.add_from_msg([types.SimpleNamespace(name=types.SimpleNamespace(raw=rng.choice(keys)))])
    out.append((tuple(E.events), tuple(sorted(E.event_counters.items())),
                tuple(E.contains(t) for t in (ET.NO_ENTRY, ET.SOFT_DISABLE, ET.WARNING, ET.PERMANENT))))
    E.clear()
  return out


@pytest.mark.parametrize("cls", [Events, EventsSP])
def test_r4_events_clear_identical(cls):
  keep = eb.EVENTS_CLEAR_FAST
  try:
    for seed in range(4):
      eb.EVENTS_CLEAR_FAST = True
      fast = _event_stream(cls(), random.Random(seed))
      eb.EVENTS_CLEAR_FAST = False
      slow = _event_stream(cls(), random.Random(seed))
      assert fast == slow
  finally:
    eb.EVENTS_CLEAR_FAST = keep


def test_r4_create_alerts_identical():
  keep = eb.EVENTS_CLEAR_FAST
  try:
    res = []
    for fast in (True, False):
      eb.EVENTS_CLEAR_FAST = fast
      E = EventsSP(); rng = random.Random(7); out = []
      keys = [k for k, v in E.get_events_mapping().items() if all(not callable(a) for a in v.values())]
      for _ in range(2000):
        for _ in range(rng.choice((0, 1, 2))):
          E.add(rng.choice(keys))
        out.append([(a.alert_type, a.event_type) for a in E.create_alerts([ET.WARNING, ET.NO_ENTRY, ET.PERMANENT, ET.PRE_ENABLE])])
        E.clear()
      res.append(out)
    assert res[0] == res[1] and any(res[0])
  finally:
    eb.EVENTS_CLEAR_FAST = keep


def _radar(rng):
  m = messaging.new_message('radarState')
  for L in (m.radarState.leadOne, m.radarState.leadTwo):
    L.dRel = rng.uniform(0, 100); L.yRel = rng.uniform(-3, 3); L.vRel = rng.uniform(-5, 5); L.vLead = rng.uniform(0, 30)
    L.vLeadK = rng.uniform(0, 30); L.aLeadK = rng.uniform(-3, 3); L.aLeadTau = rng.uniform(0, 2); L.modelProb = rng.random()
    L.present = rng.random() < 0.7; L.radar = rng.random() < 0.5; L.radarTrackId = rng.randrange(0, 100)
    L.deprecated.aRel = rng.uniform(-2, 2); L.deprecated.dPath = rng.uniform(-1, 1); L.deprecated.vLat = rng.uniform(-1, 1)
    L.deprecated.fcw = rng.random() < 0.1
  return messaging.log_from_bytes(m.to_bytes()).radarState


def test_r4_lead_cache_same_bytes():
  keep = cx.LEAD_CACHE
  try:
    outs = []
    for cache in (True, False):
      cx.LEAD_CACHE = cache
      rng = random.Random(3)
      ext = types.SimpleNamespace(get_lead_data=cx.ControlsExt.get_lead_data, get_lat_granted=cx.ControlsExt.get_lat_granted)
      sm = _FSM({'radarState': _radar(rng), 'selfdriveStateSP': custom.SelfdriveStateSP.new_message(),
                 'modelV2': log.ModelDataV2.new_message(), 'pandaStates': [], 'carState': types.SimpleNamespace(canValid=True)})
      sm.recv_frame = {'radarState': 0}
      out = []
      for frame in range(600):
        if frame % 5 == 0:                                # radarState at 20 Hz
          sm['radarState'] = _radar(rng); sm.recv_frame['radarState'] = frame
        out.append(cx.ControlsExt.state_control_ext(ext, sm).to_bytes())
      outs.append(out)
    assert outs[0] == outs[1]
    assert len(set(outs[0])) >= 100                       # the leads really change
  finally:
    cx.LEAD_CACHE = keep


def test_r4_lead_cache_reads_once_per_radar_frame():
  rng = random.Random(1)
  calls = []
  class _Rs:
    def __init__(self, r):
      self.r = r
    def __getattr__(self, k):
      calls.append(k); return getattr(self.r, k)
  sm = _FSM({'radarState': _Rs(_radar(rng))}); sm.recv_frame = {'radarState': 3}
  ext = types.SimpleNamespace()
  a = cx.ControlsExt.lead_dicts(ext, sm); b = cx.ControlsExt.lead_dicts(ext, sm)
  assert a is b and calls == ['leadOne', 'leadTwo']
  sm.recv_frame['radarState'] = 4
  cx.ControlsExt.lead_dicts(ext, sm)
  assert calls == ['leadOne', 'leadTwo'] * 2
  bare = {'radarState': _radar(rng)}                      # a SubMaster stand-in without recv_frame: read every time
  ext = types.SimpleNamespace()
  assert cx.ControlsExt.lead_dicts(ext, bare)[0]['dRel'] == bare['radarState'].leadOne.dRel
  bare['radarState'] = _radar(rng)
  assert cx.ControlsExt.lead_dicts(ext, bare)[0]['dRel'] == bare['radarState'].leadOne.dRel


def test_r4_card_conversion_not_changed():
  """sunnypilot 5c747cc's card part (CI.apply with the capnp reader) is not ported: not identical (enum types, ICBM's
  BUTTONS lookup by StrEnum key, dataclass vs reader defaults). The conversion stays."""
  card = src("openpilot/selfdrive/car/card.py")
  assert "self.CI.apply(CC, convert_carControlSP(CC_SP), now_nanos)" in card
