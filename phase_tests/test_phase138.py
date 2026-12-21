"""Phase 138: robustness / correctness fixes from the full-tree audit (class A: no effect on normal driving quality).
One test per audit finding id (boot-1, boot-2, ...)."""
import hashlib
import math
import os
import re
import types

import pytest

from phase_tests.harness import Sim, make_cp
from phase_tests import test_noncontrol_controlsd_state as H
from phase_tests.test_phase75b import mk_mads, mk_cs, frame as mads_frame, EventName, State
from opendbc.can import CANPacker
from opendbc.car import structs, Bus
from opendbc.car.hyundai.carstate import CarState
from opendbc.car.hyundai.interface import CarInterface
from opendbc.car.hyundai.values import DBC, HyundaiFlags, CarControllerParams as P
from opendbc.car.structs import car
import openpilot.selfdrive.controls.controlsd as cd
import openpilot.selfdrive.selfdrived.selfdrived as sdmod
import openpilot.sunnypilot.mads.mads as mm

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
KPH = 1 / 3.6


def src(rel):
  with open(os.path.join(ROOT, rel), encoding="utf-8") as f:
    return f.read()


# ------------------------------------------------------------------ boot-1
class _Params:
  def __init__(self, d):
    self.d = dict(d)

  def get(self, k):
    return self.d.get(k)

  def remove(self, k):
    self.d.pop(k, None)


def test_boot_1_unreadable_cached_params_are_dropped():
  from openpilot.selfdrive.car.card import load_cached_params
  p = _Params({"CarParamsPersistent": b"\x00garbage"})
  assert load_cached_params(p) is None
  assert "CarParamsPersistent" not in p.d and "CarParamsCache" not in p.d
  # a good blob is used unchanged
  cp = car.CarParams.new_message()
  cp.brand = "hyundai"
  cp.carFw = [car.CarParams.CarFw.new_message(ecu="eps", fwVersion=b"x", address=0x7d4)]
  p = _Params({"CarParamsPersistent": cp.to_bytes()})
  got = load_cached_params(p)
  assert got is not None and got.brand == "hyundai" and len(got.carFw) == 1
  assert "CarParamsPersistent" in p.d
  assert load_cached_params(_Params({})) is None


# ------------------------------------------------------------------ boot-2
def test_boot_2_cache_reset_instruction_names_the_persistent_key():
  ch = src("opendbc_repo/opendbc/car/car_helpers.py")
  assert "clear CarParamsCache when the" not in ch and "remove CarParamsPersistent" in ch
  assert "remove CarParamsPersistent" in src("openpilot/selfdrive/car/card.py")
  rep = src("tools/i6nv3_bench/ROUTE8_REPORT.md")
  assert "CarParamsCache 를 지울 것" not in rep and "CarParamsPersistent 를 지울 것" in rep


# ------------------------------------------------------------------ boot-4
def test_boot_4_quickboot_off_persists_and_branch_switch_rebuilds():
  sw = src("tools/i6nv3_bench/switch_branch.sh")
  assert sw.index('git reset -q --hard "origin/$TARGET"') < sw.index("rm -f prebuilt") < sw.index('echo "▶ state"')
  # review r2: only an untracked marker is removed (a branch that tracks prebuilt keeps it)
  assert "git ls-files --error-unmatch prebuilt >/dev/null 2>&1 || rm -f prebuilt" in sw
  mici = src("openpilot/selfdrive/ui/mici/layouts/settings/developer.py")
  h = mici[mici.index("def _on_quickboot_toggled"):]
  h = h[:h.index("\n  def ", 10)]
  assert 'put_bool("QuickBootAuto", state' in h
  spd = src("openpilot/selfdrive/ui/sunnypilot/layouts/settings/developer.py")
  h = spd[spd.index("def _on_prebuilt_toggled"):]
  h = h[:h.index("\n  def ", 10)]
  assert 'put_bool("QuickBootAuto", state' in h and "elif os.path.exists(PREBUILT_PATH):" in h
  assert "BOTH QuickBootToggle=0 and QuickBootAuto=0" in src("openpilot/system/manager/manager.py")


# ------------------------------------------------------------------ can-1
def _lfa_run(drains):
  """drains: per carState step, the LFA_BUTTON values of the camera LKAS_ALT frames in that drain. Returns lkas presses."""
  CP = make_cp()
  cs = CarState(CP, structs.CarParamsSP())
  ps = cs.get_can_parsers(CP, structs.CarParamsSP())
  pk = CANPacker(DBC['HYUNDAI_IONIQ_6_N'][Bus.pt])
  cam_bus, pt_bus = ps[Bus.cam].bus, ps[Bus.pt].bus
  cnt, t, presses = 0, 0, []
  for vals in drains:
    msgs = []
    for v in vals:
      msgs.append(pk.make_can_msg("LKAS_ALT", cam_bus, {"LFA_BUTTON": v, "COUNTER": cnt % 256}))
      cnt += 1
    msgs.append(pk.make_can_msg("WHEEL_SPEEDS", pt_bus, {f"WHL_Spd{w}Val": 50 for w in ("FL", "FR", "RL", "RR")}))
    t += 10_000_000
    for p in ps.values():
      p.update([(t, msgs)])
    ret, _ = cs.update(ps)
    presses.append(sum(1 for be in ret.buttonEvents if be.type == structs.CarState.ButtonEvent.Type.lkas and be.pressed))
  return presses


def test_can_1_lfa_pulse_inside_one_drain_is_one_press():
  warm = [[0]] * 5
  assert sum(_lfa_run(warm + [[1, 1, 0]] + [[0]] * 3)) == 1
  assert sum(_lfa_run(warm + [[1], [1, 0]] + [[0]] * 3)) == 1
  assert sum(_lfa_run(warm + [[0], [0]])) == 0
  assert sum(_lfa_run(warm + [[], [1], [], [0]])) == 1   # empty drains keep the last value (no extra edge)


# ------------------------------------------------------------------ can-2
def test_can_2_accelerator_keeps_alive_check():
  CP = make_cp()
  ps = CarState(CP, structs.CarParamsSP()).get_can_parsers(CP, structs.CarParamsSP())
  st = ps[Bus.pt].message_states
  assert st[0x35].ignore_counter and not st[0x35].ignore_alive
  # 0x2E0 (5 Hz, nonAdaptive only, not panda-checked) stays alive-ignored: a quiet non-essential signal never disengages
  assert st[0x2E0].ignore_counter and st[0x2E0].ignore_alive
  for a in (0x162, 0x35c, 0x1E0, 0xCB):
    if a in st:
      assert st[a].ignore_counter and st[a].ignore_alive
  pk = CANPacker(DBC['HYUNDAI_IONIQ_6_N'][Bus.pt])
  bus = ps[Bus.pt].bus
  s35 = st[0x35]
  t = 0
  for i in range(100):   # 1 s at 50 Hz, counter steps by 2
    t = i * 20_000_000
    ps[Bus.pt].update([(t, [pk.make_can_msg("ACCELERATOR", bus, {"COUNTER": (2 * i) % 256})])])
  assert s35.counter_fail == 0 and s35.valid(t + 30_000_000, False)
  assert not s35.valid(t + 250_000_000, False)   # 250 ms silent -> not valid (frozen gas / gear no longer trusted)


# ------------------------------------------------------------------ can-6
def test_can_6_deinit_argument_order():
  from opendbc.car import uds
  CP = make_cp()
  CarInterface.deinit(CP, lambda *a: [], lambda *a: None)   # op long off: nothing sent, no exception
  CP.openpilotLongitudinalControl = True
  CP.flags &= ~HyundaiFlags.CANFD_CAMERA_SCC.value
  import opendbc.car.hyundai.interface as itf
  seen = []
  orig = itf.disable_ecu
  itf.disable_ecu = lambda *a, **k: seen.append(k.get("com_cont_req"))
  try:
    CarInterface.deinit(CP, lambda *a: [], lambda *a: None)
  finally:
    itf.disable_ecu = orig
  assert seen and seen[0][1] == 0x80 | uds.CONTROL_TYPE.ENABLE_RX_ENABLE_TX


# ------------------------------------------------------------------ cc1-1
def _engage_run(press, clear=False):
  s = Sim()
  v = 60 * KPH
  wheel = 0.0
  rows = []
  for k in range(2300):
    t = k * 0.01
    lat = t >= 20.0
    tq = 500.0 if (press and 5.0 <= t < 6.0) else 0.0
    s.step(v=v, tq=tq, wheel=wheel, cmd=8.0 if lat else 0.0, lat_active=lat, gps_fix_seen=True, lane_prob_min=1.0,
           cruise_enabled=True)
    m = s.lkas_alt()
    act = m['LKAS_ANGLE_ACTIVE'] == 2
    tx = m['ADAS_StrAnglReqVal'] if act else wheel
    g = m['ADAS_ACIAnglTqRedcGainVal'] if act else 0.0
    if lat:
      wheel += g * (tx - wheel) * 0.01 / 0.06
      rows.append((round(tx, 3), round(g, 3), bool(s.cc.fr_on), bool(s.cc.mh_on)))
  return rows


def test_cc1_1_press_while_lateral_off_arms_no_lead():
  stale, clean = _engage_run(True), _engage_run(False)
  assert not any(r[2] or r[3] for r in stale)
  assert [r[:2] for r in stale[:60]] == [r[:2] for r in clean[:60]]
  # a press while lateral is on still arms the lead (Phase 104 / 108 unchanged)
  s = Sim()
  for _ in range(200):
    s.step(v=60 * KPH, cmd=2.0)
  for _ in range(20):
    s.step(v=60 * KPH, tq=500.0, cmd=2.0)
  assert s.cc.fr_episode == bool(P.FAST_RETURN) and s.cc.mh_armed == bool(P.MATCH_HANDOVER)


def _press_lat_off():
  s = Sim()
  for _ in range(200):
    s.step(v=60 * KPH, lat_active=False, cruise_enabled=True)
  for _ in range(20):
    s.step(v=60 * KPH, tq=500.0, lat_active=False, cruise_enabled=True)
  for _ in range(20):
    s.step(v=60 * KPH, lat_active=False, cruise_enabled=True)
  return s


def test_cc1_1_clear_runs_after_regrab_restart():
  # review r2 nit: the lateral-off clear sits below the re-grab block, so its torque-only restart cannot set
  # fr_episode again on a lateral-off frame
  cc = src("opendbc_repo/opendbc/car/hyundai/carcontroller.py")
  i_regrab = cc.index("if not fr_clean and self.fr_on:")
  i_clear = cc.index("if _arm_lat_only and not CC.latActive:")   # (Phase 145: _arm_lat_only = the switch, off in the pre-138 clone)
  assert i_regrab < i_clear < cc.index("fr_target = None    # the request the lead chases")
  s = Sim()
  for _ in range(200):
    s.step(v=60 * KPH)
  s.cc.fr_on = True          # a lead running from the previous (lateral-on) frame
  s.step(v=60 * KPH, tq=150.0, lat_active=False, cruise_enabled=True)
  assert not s.cc.fr_episode and not s.cc.mh_armed and s.cc.fr_restarts == 0


def test_cc1_1_kill_switch_restores_head(monkeypatch):
  monkeypatch.setattr(P, "CMD_CATCHUP", False)   # Phase 162 (later): one 0.1-deg step on the bus angle on a confirmed trend
  s = _press_lat_off()
  assert not s.cc.fr_episode and not s.cc.mh_armed and s.cc.fr_restarts == 0
  monkeypatch.setattr(P, "FAST_RETURN_ARM_LAT_ONLY", False)
  # HEAD: a press while lateral is off arms the episode and nothing clears it until the next press
  s = _press_lat_off()
  assert s.cc.fr_episode == bool(P.FAST_RETURN) and s.cc.mh_armed == bool(P.MATCH_HANDOVER)
  # the stale-press engage run is bit-identical to HEAD 4196150ca (rows hashed from the main tree, which arms the lead)
  rows = _engage_run(True)
  assert any(r[2] or r[3] for r in rows)
  assert hashlib.sha256(repr(rows).encode()).hexdigest() == _HEAD_ENGAGE_SHA


_HEAD_ENGAGE_SHA = "51a26d9bc63621789442b0c1744a42f37f4962bbc2816db5434aa605ce5b2c6f"


# ------------------------------------------------------------------ cc1-3 / cc2-5
# Phase 165: written and never read - removed from the controller (the first three were only listed here before)
_DEAD = ("alert_vm_limit_frames", "alert_vm_limit_cooldown_frames", "alert_max_angle_frames", "mzc_target", "prev_fault_lfa",
         "prev_lfa_icon")


def _readers(name):
  hits = []
  for base in ("openpilot/selfdrive", "openpilot/sunnypilot", "opendbc_repo/opendbc/car"):
    for dp, _, fs in os.walk(os.path.join(ROOT, base)):
      for f in fs:
        if f.endswith(".py") and not f.startswith("test_") and f != "carcontroller.py":
          if name in open(os.path.join(dp, f), encoding="utf-8", errors="ignore").read():
            hits.append(f)
  return hits


def test_cc1_3_alert_comments_match_the_code():
  c = src("opendbc_repo/opendbc/car/hyundai/carcontroller.py")
  assert "card.py reads via CarOutput" not in c and "identically to card.py's" not in c and "(~250 ms)" not in c
  assert "~0.55 s after the last" in c
  for n in _DEAD:
    assert _readers(n) == []
    assert "self." + n not in c


def test_cc2_5_vm_reject_comment_names_the_real_notice():
  c = src("opendbc_repo/opendbc/car/hyundai/carcontroller.py")
  assert "trip the alert" not in c and "PR_VM_REJECT (lateralPausedReason 8" in c
  assert "alert_cam_stale_frames >= 30" in c   # the one counter that is read stays


# ------------------------------------------------------------------ cc2-2
def _fault_run(fault_frames=80):
  s = Sim()
  v = 60 / 3.6
  for _ in range(500):
    s.step(v=v, wheel=0.0, cmd=0.0)
  w = 0.0
  for _ in range(fault_frames):
    w -= 0.03
    s.step(v=v, wheel=w, cmd=3.0, fault_lfa=1)
  out = []
  for i in range(60):
    s.step(v=v, wheel=w, cmd=3.0)
    if i == 0:
      fsa0 = s.cc.frames_since_apply_anchor
    out.append((s.tx_angle(), s.tx_gain()))
  return out, fsa0


def test_cc2_2_fault_passive_resumes_through_the_taper(monkeypatch):
  out, fsa0 = _fault_run()
  assert out[0][1] <= P.ACIGAIN_RATE_UP_CAP_V[0] + 1e-6
  assert fsa0 <= 1
  monkeypatch.setattr(P, "FAULT_PASSIVE_ANCHOR", False)
  head, _ = _fault_run()
  assert head[0][1] > 0.3   # the HEAD step this fixes
  for (_, g), (_, gh) in zip(out, head, strict=True):
    assert g <= gh + 1e-6
  assert P.FAULT_PASSIVE_ANCHOR is False   # kill switch is the monkeypatched attribute


def _cam_stale_run(stale_frames=80):
  s = Sim()
  v = 60 / 3.6
  for _ in range(500):
    s.step(v=v, wheel=0.0, cmd=0.0)
  w = 0.0
  frozen = s.cam_counter
  for _ in range(stale_frames):   # LKAS_ALT COUNTER frozen (> 55 frames: cam_stale_tripped)
    w -= 0.03
    s.cam_counter = frozen
    s.step(v=v, wheel=w, cmd=3.0)
  tripped = s.cc.alert_cam_stale_frames >= 30
  out = []
  for i in range(60):
    s.step(v=v, wheel=w, cmd=3.0)
    if i == 0:
      fsa0 = s.cc.frames_since_apply_anchor
    out.append((s.tx_angle(), s.tx_gain()))
  return out, fsa0, tripped


def test_cc2_2_cam_stale_passive_resumes_through_the_taper(monkeypatch):
  out, fsa0, tripped = _cam_stale_run()
  assert tripped
  assert out[0][1] <= P.ACIGAIN_RATE_UP_CAP_V[0] + 1e-6
  assert fsa0 <= 1
  monkeypatch.setattr(P, "FAULT_PASSIVE_ANCHOR", False)
  head, _, _ = _cam_stale_run()
  for (_, g), (_, gh) in zip(out, head, strict=True):
    assert g <= gh + 1e-6


# ------------------------------------------------------------------ cc2-4
def test_cc2_4_wiper_stale_counts_as_off_input():
  rules = src("tools/i6nv3_bench/STEERING_RULES.md")
  assert "신호가 1 초 넘게 끊기면 바로 꺼짐" not in rules and "와이퍼 꺼짐으로 보고 같은 60 초 뒤 꺼짐" in rules
  assert "stale > 1 s counts as OFF input" in src("opendbc_repo/opendbc/car/hyundai/values.py")
  s = Sim()
  for _ in range(P.RAIN_WIPER_ON_FRAMES + 50):
    s.step(v=60 * KPH, wiper=True)
  assert s.cc.rain_active
  for _ in range(3000):   # 30 s stale: still on (same 60 s OFF debounce as a wiper switched off)
    s.step(v=60 * KPH, wiper=False, wiper_stale=True)
  assert s.cc.rain_active


# ------------------------------------------------------------------ ctl-1
def test_ctl_1_one_get_lat_active_per_frame():
  c = src("openpilot/selfdrive/controls/controlsd.py")
  assert c.count("self.get_lat_active(") == 1
  assert "self._lat_active_raw = _lat_active" in c and "getattr(self, '_lat_active_raw', False)" in c
  from openpilot.sunnypilot.selfdrive.controls.lib.blinker_pause_lateral import BlinkerPauseLateral
  assert hasattr(BlinkerPauseLateral, "update")


# ------------------------------------------------------------------ ctl-2
def test_ctl_2_nonfinite_model_drops_firm_and_ramps_add():
  s = H.mk_controls()
  H.run(s, 200, H.mk_model())
  s._ant_firm, s._ant_add_deg = 0.7, 1.5
  nan_model = H.mk_model(fallback=float('nan'))
  H.run(s, 1, nan_model)
  assert s._ant_firm == 0.0 and abs(s._ant_add_deg) <= 1.5
  prev = abs(s._ant_add_deg)
  for _ in range(int(cd.MODEL_NONFINITE_RAMP_END_S / cd.DT_CTRL) + 5):
    H.run(s, 1, nan_model)
    assert abs(s._ant_add_deg) <= prev + 1e-12
    prev = abs(s._ant_add_deg)
  assert s._ant_add_deg == 0.0
  # re-engage on a still non-finite model: the 0.2 s pure hold comes first
  s.get_lat_active = lambda sm: False
  H.run(s, 1, nan_model)
  assert s._model_nonfinite_frames == 0
  s.get_lat_active = lambda sm: True
  s.desired_curvature = H.K
  held = H.run(s, int(cd.MODEL_NONFINITE_HOLD_S / cd.DT_CTRL) - 1, nan_model)
  assert held[0] == pytest.approx(H.K, rel=1e-3)


def test_ctl_2_kill_switch_restores_head(monkeypatch):
  monkeypatch.setattr(cd, "MODEL_NONFINITE_STATE_RESET", False)
  s = H.mk_controls()
  H.run(s, 200, H.mk_model())
  s._ant_firm, s._ant_add_deg = 0.7, 1.5
  nan_model = H.mk_model(fallback=float('nan'))
  H.run(s, 3, nan_model)
  assert s._ant_add_deg == 1.5   # HEAD: states kept as they are (Phase 75j)
  n = s._model_nonfinite_frames
  s.get_lat_active = lambda sm: False
  H.run(s, 1, nan_model)
  assert n > 0 and s._model_nonfinite_frames >= n   # HEAD: lateral-off does not clear the count


# ------------------------------------------------------------------ selfdrived cycle (eng-1 / eng-2)
class _SM(dict):
  frame = 0


def _sd_frame(mads, sd, CS, events=()):
  sd.events.clear()
  sd.events_sp.clear()
  for e in events:
    sd.events.add(e)
  sd.state_machine.update(sd.events)
  mads.update(CS)
  sd.frame += 1
  sd.sm.frame = sd.frame
  sdmod.SelfdriveD.update_alerts(sd, CS)
  sd.CS_prev = CS
  return sd.AM.current_alert


def _mk_sd():
  mads, sd = mk_mads()
  sd.sm = _SM(sd.sm)
  sd.sm['extrinsicsCalibration'] = types.SimpleNamespace(calStatus=0, calPerc=40.0)
  sd.sm['carStateSP'] = types.SimpleNamespace(lateralPausedReason=0)
  sd.personality = 1
  sd.is_metric = True
  sd.mads = mads
  sd._mads_active_prev = False
  return mads, sd


# ------------------------------------------------------------------ eng-1
def test_eng_1_boot_retry_is_quiet_while_calibrating(monkeypatch):
  mads, sd = _mk_sd()
  readds = 0
  for i in range(400):
    a = _sd_frame(mads, sd, mk_cs(v=20.0), events=(EventName.calibrationIncomplete,))
    if i > 0 and "noEntry" in sd.state_machine.current_alert_types:
      readds += 1   # the frame-0 refuse is the real main-on edge (a user action); nothing after it
  assert readds == 0 and not mads.enabled and a.alert_text_1.startswith("Calibrating")
  _sd_frame(mads, sd, mk_cs(v=20.0))
  assert mads.enabled and mads.state_machine.state == State.enabled   # silent enable once calibrated
  # wrong gear at boot still enters paused (gear set excluded)
  mads, sd = _mk_sd()
  CS = mk_cs(v=0.0)
  CS.gearShifter = structs.CarState.GearShifter.park
  CS.standstill = True
  _sd_frame(mads, sd, CS, events=(EventName.wrongGear,))
  assert mads.state_machine.state == State.paused
  # an LFA press with a no-entry condition still shows the refuse
  mads, sd = _mk_sd()
  _sd_frame(mads, sd, mk_cs(v=20.0, lkas=True), events=(EventName.calibrationIncomplete,))
  assert "noEntry" in sd.state_machine.current_alert_types and sd.AM.current_alert.alert_text_1 == "openpilot Unavailable"
  # kill switch: today's behaviour (the retry re-adds the refuse every frame)
  monkeypatch.setattr(mm, "SILENT_BOOT_RETRY_NO_ENTRY_QUIET", False)
  mads, sd = _mk_sd()
  for _ in range(400):
    a = _sd_frame(mads, sd, mk_cs(v=20.0), events=(EventName.calibrationIncomplete,))
  assert a.alert_text_1 == "openpilot Unavailable" and "noEntry" in sd.state_machine.current_alert_types


@pytest.mark.parametrize("ev", ["wrongCruiseMode", "pedalPressed"])
@pytest.mark.parametrize("quiet", [True, False])
def test_eng_1_removed_no_entry_does_not_block_boot_enable(monkeypatch, quiet, ev):
  # review r2: events MADS removes at the end of update_events (pedalPressed, wrongCruiseMode, ...) never gated the
  # boot retry at HEAD; the quiet gate must ignore them too, or MADS never auto-enables while one holds
  monkeypatch.setattr(mm, "SILENT_BOOT_RETRY_NO_ENTRY_QUIET", quiet)
  mads, sd = _mk_sd()
  for _ in range(20):
    _sd_frame(mads, sd, mk_cs(v=20.0), events=(EventName.calibrationIncomplete, getattr(EventName, ev)))
  assert not mads.enabled
  for _ in range(50):
    _sd_frame(mads, sd, mk_cs(v=20.0), events=(getattr(EventName, ev),))
  assert mads.enabled, (ev, quiet)


def test_eng_1_removed_set_matches_update_events():
  assert set(mm.MADS_REMOVED_EVENTS) == {EventName.pcmDisable, EventName.buttonCancel, EventName.pedalPressed,
                                         EventName.wrongCruiseMode}
  assert "for e in MADS_REMOVED_EVENTS:\n      self.events.remove(e)" in src("openpilot/sunnypilot/mads/mads.py")


def test_eng_2_mads_engage_clears_stale_no_entry(monkeypatch):
  def run():
    mads, sd = _mk_sd()
    texts = []
    for i in range(300):
      CS = mk_cs(v=0.0)
      CS.standstill = True
      CS.gearShifter = structs.CarState.GearShifter.park if i < 100 else structs.CarState.GearShifter.drive
      a = _sd_frame(mads, sd, CS, events=((EventName.wrongGear,) if i < 100 else ()))
      texts.append((i, a.alert_text_2, bool(mads.active)))
    return texts
  t = run()
  assert any(x[1] == "Gear not D" for x in t[:100])          # wrong-gear boot still shows it while paused
  first_active = next(i for i, _, act in t if act)
  assert not any(x[1] == "Gear not D" for x in t[first_active:])
  monkeypatch.setattr(sdmod, "MADS_ENGAGE_CLEARS_NO_ENTRY", False)
  t = run()
  first_active = next(i for i, _, act in t if act)
  assert any(x[1] == "Gear not D" for x in t[first_active:])   # HEAD: comes back after the engagement alert


# ------------------------------------------------------------------ eng-3
def test_eng_3_replayed_car_state_has_no_button_edges():
  be = structs.CarState.ButtonEvent(type=structs.CarState.ButtonEvent.Type.lkas, pressed=True)
  builder = car.CarState.new_message(buttonEvents=[{"type": "lkas", "pressed": True}], vEgo=12.0)
  with car.CarState.from_bytes(builder.to_bytes()) as reader:
    for prev in (builder, reader):
      cs = sdmod.SelfdriveD._replayed_car_state(types.SimpleNamespace(CS_prev=prev))
      assert len(cs.buttonEvents) == 0 and cs.vEgo == pytest.approx(12.0) and len(prev.buttonEvents) == 1
  assert be.pressed
  # MADS: press on frame N enables; the replayed frame N+1 keeps it enabled (unstripped it would toggle back off)
  for strip in (True, False):
    mads, sd = mk_mads()
    mads_frame(mads, sd, mk_cs(v=20.0))
    mads_frame(mads, sd, mk_cs(v=20.0, lkas=True))
    mads_frame(mads, sd, mk_cs(v=20.0))
    assert not mads.enabled
    press = mk_cs(v=20.0, lkas=True)
    mads_frame(mads, sd, press)
    assert mads.enabled
    prev = car.CarState.new_message(cruiseState={"available": True}, vEgo=20.0, buttonEvents=[{"type": "lkas", "pressed": True}])
    replay = sdmod.SelfdriveD._replayed_car_state(types.SimpleNamespace(CS_prev=prev)) if strip else prev
    rcs = mk_cs(v=20.0)
    rcs.buttonEvents = [structs.CarState.ButtonEvent(type=structs.CarState.ButtonEvent.Type.lkas, pressed=True)
                        for _ in replay.buttonEvents]
    mads_frame(mads, sd, rcs)
    assert mads.enabled == strip


# ------------------------------------------------------------------ eng-7
def test_eng_7_esc_mode_comment_is_log_only():
  c = src("openpilot/selfdrive/car/card.py")
  assert "read by MADS" not in c and "log only since Phase 137" in c
  for base in ("openpilot/selfdrive", "openpilot/sunnypilot", "opendbc_repo/opendbc/car"):
    for dp, _, fs in os.walk(os.path.join(ROOT, base)):
      for f in fs:
        if f.endswith(".py") and not f.startswith("test_"):
          assert "EventNameSP.escModeOff" not in open(os.path.join(dp, f), encoding="utf-8", errors="ignore").read(), f


# ------------------------------------------------------------------ safety-1
def _fp(with_110):
  fp = {b: {} for b in range(8)}
  for a in (0x35, 0xEA, 0x1CF, 0x1AA, 0x2E0, 0xA0):
    fp[1][a] = 32
  fp[0][0x160] = 16
  fp[2][0x1E0] = 32
  if with_110:
    fp[2][0x110] = 32
  return fp


def test_safety_1_missing_lkas_alt_is_dashcam():
  from opendbc.car.hyundai.values import HyundaiSafetyFlags as F
  cp = CarInterface.get_params('HYUNDAI_IONIQ_6_N', _fp(False), [], False, False, False)
  CarInterface.get_params_sp(cp, 'HYUNDAI_IONIQ_6_N', _fp(False), [], False, False, False)
  assert cp.dashcamOnly
  cp = CarInterface.get_params('HYUNDAI_IONIQ_6_N', _fp(True), [], False, False, False)
  CarInterface.get_params_sp(cp, 'HYUNDAI_IONIQ_6_N', _fp(True), [], False, False, False)
  assert not cp.dashcamOnly
  assert cp.safetyConfigs[-1].safetyParam == int(F.EV_GAS | F.CANFD_LKA_STEER_MSG | F.CANFD_LKA_STEER_MSG_ALT |
                                                 F.CANFD_ALT_BUTTONS | F.CCNC)
  # docs / non-essential path (all-empty fingerprint) is not a drive
  assert not CarInterface.get_non_essential_params('HYUNDAI_IONIQ_6_N').dashcamOnly


# ------------------------------------------------------------------ safety-2
def test_safety_2_panda_firmware_untouched():
  # the ccnc std-buttons rx-check change was reverted (unused config here, forces a reflash): class-B proposal only
  h = src("opendbc_repo/opendbc/safety/modes/hyundai_canfd.h")
  assert "audit safety-2" not in h


# ------------------------------------------------------------------ safety-3
def test_safety_3_button_test_sends_the_real_0x1cf():
  t = src("opendbc_repo/opendbc/safety/tests/test_hyundai_canfd_i6n.py")
  body = t[t.index("def test_button_sends"):t.index("# --- i6n additions ---")]
  assert 'make_can_msg_safety("CRUISE_BUTTONS", self.BUTTONS_TX_BUS' in body and "assertTrue" in body
  from opendbc.safety.tests.test_hyundai_canfd_i6n import TestI6nCcncAngleSteering
  tc = TestI6nCcncAngleSteering("test_button_sends")
  tc.setUp()
  tc.test_button_sends()


# ------------------------------------------------------------------ safety-5
def test_safety_5_model_11_comments_match_phase_62():
  v = src("opendbc_repo/opendbc/sunnypilot/car/hyundai/values.py")
  assert "baseline-equal params" not in v and "the car's own CarSpecs" in v and "HYUNDAI_IONIQ_6_N = 11" in v
  assert "bit-identical" not in src("opendbc_repo/opendbc/safety/tests/test_hyundai_canfd_i6n.py")
  assert "bench-gated before any road use" not in src("opendbc_repo/opendbc/car/hyundai/values.py")


# ------------------------------------------------------------------ env-2
def test_env_2_not_granted_prompt_text():
  import openpilot.sunnypilot.selfdrive.selfdrived.events as ev
  sm = {'carStateSP': types.SimpleNamespace(lateralPausedReason=9)}
  CS = types.SimpleNamespace(cruiseState=types.SimpleNamespace(enabled=True))
  a = ev.lateral_paused_alert(None, CS, sm, True, 0, None)
  assert a.alert_text_2 != "Steer Manually" and a.alert_text_2 == "Waiting for Steering Permission"
  st = ev.lateral_paused_status_alert(None, CS, sm, True, 0, None)
  assert st.alert_text_1 == "Steering Paused: Not Granted"


# ------------------------------------------------------------------ env-3
def test_env_3_model_data_sp_carries_model_valid():
  for rel in ("openpilot/sunnypilot/modeld_v2/modeld.py", "openpilot/selfdrive/modeld/modeld.py"):
    c = src(rel)
    i_valid = c.index("mdv2sp_send.valid = modelv2_send.valid")
    assert c.index("mdv2sp_send = messaging.new_message('modelDataV2SP')") < i_valid < c.index("pm.send('modelDataV2SP', mdv2sp_send)")
    assert re.search(r"fill_model_msg\(|fill_driving_model_data\(", c)
    assert math.isfinite(1.0)
