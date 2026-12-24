"""Phase 140: the six owner-approved audit proposals of report §163 (t187): cc2-1, env-1, ctl-3, boot-5, can-5 (option a),
eng-4. One or more tests per item, named by its id; each item has a kill switch that restores HEAD."""
import json
import math
import os
import types

import pytest

from phase_tests.harness import Sim, make_cp, PRESS_DEBOUNCE_FRAMES
from phase_tests.test_phase75b import mk_mads, mk_cs, EventName, State
from opendbc.can import CANPacker
from opendbc.car import structs, Bus
from opendbc.car.hyundai import carstate as cs_mod
from opendbc.car.hyundai.carstate import CarState
from opendbc.car.hyundai.values import DBC, CarControllerParams as P
from openpilot.cereal import custom
import openpilot.selfdrive.controls.controlsd as cd
import openpilot.selfdrive.selfdrived.selfdrived as sdmod
import openpilot.selfdrive.selfdrived.alertmanager as am
from openpilot.selfdrive.selfdrived.alertmanager import AlertManager
from openpilot.selfdrive.selfdrived.events import Events, ET
from openpilot.sunnypilot.selfdrive.selfdrived.events import EventsSP
import openpilot.sunnypilot.selfdrive.selfdrived.lateral_info as LI
import openpilot.sunnypilot.models.tuned_alert as ta

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
EventNameSP = custom.OnroadEventSP.EventName


def src(rel):
  with open(os.path.join(ROOT, rel), encoding="utf-8") as f:
    return f.read()


# ------------------------------------------------------------------ cc2-1
def _vm_run(v_kph=100.0, wpk=25.0, tqf=lambda i: 0.0, n=1000, unwind=0.07):
  """A turn beyond the VM lateral-accel envelope with 600 Nm, then a slow unwind to 3 deg with torque tqf(i)
  (audit t187 cc2/sim_vm.py). Per unwind frame: (strict, gain, |wire - wheel|, active, reason, apply_angle_last)."""
  s = Sim()
  v = v_kph / 3.6
  for _ in range(300):
    s.step(v=v, wheel=3.0, cmd=3.0)
  w = 3.0
  for _ in range(200):
    w = min(wpk, w + 0.3)
    s.step(v=v, tq=600, wheel=w, cmd=3.0)
  out = []
  for i in range(n):
    if i > 20:
      w = max(3.0, w - unwind)
    tq = tqf(i)
    s.step(v=v, tq=tq, wheel=w, cmd=3.0)
    c = s.cc
    m = s.lkas_alt()
    # strict frame: EPS flag, driver_pressed, |tq| >= 120 rising / steady
    strict = (s._press_frames >= PRESS_DEBOUNCE_FRAMES or c.driver_pressed
              or (abs(tq) >= P.FAST_RETURN_NM and not c.fr_falling))
    out.append((bool(strict), m["ADAS_ACIAnglTqRedcGainVal"], abs(m["ADAS_StrAnglReqVal"] - w), s.effective_lat_active(),
                c.lat_passive_reason, c.apply_angle_last))
  return out, s


def test_cc2_1_vm_reject_passive_ends_after_slow_unwind(monkeypatch):
  out, s = _vm_run()
  assert out[0][4] == 8 and not out[0][3]                     # PR_VM_REJECT passive after the over-limit turn
  first = next(i for i, r in enumerate(out) if r[3])
  assert first < 400                                          # resumes once the wheel is inside the envelope
  assert out[first][1] <= P.ACIGAIN_RATE_UP_CAP_V[0] + 1e-6   # through the taper / 37a rate cap, no gain step
  assert all(r[3] and r[4] == 0 for r in out[first:])
  assert abs(out[-1][5] - 3.0) < 0.5
  # HEAD (kill switch): the stuck state this fixes - passive for the whole 10 s, apply_angle_last on the old angle
  monkeypatch.setattr(P, "VM_REJECT_ANCHOR", False)
  head, sh = _vm_run()
  assert all(not r[3] and r[4] == 8 for r in head)
  assert head[-1][5] == pytest.approx(25.0, abs=0.01)
  assert sh.cc.vmr_after_left == 0 and sh.cc.vmr_after_cap is None and not sh.cc.vmr_after_armed
  assert not sh.cc.vmr_head_stuck


@pytest.mark.parametrize("name,tqf", [
  ("letgo", lambda i: 0.0),
  ("rest150", lambda i: 150.0),                                # a hand resting on the wheel the whole time
  ("regrab", lambda i: 0.0 if i < 230 or i > 330 else 300.0),  # re-grab right after the resume
  ("shove", lambda i: 0.0 if i < 260 or i > 290 else 400.0),
  ("rest100then200", lambda i: 100.0 if i < 240 else 200.0),
  ("grab_in_window", lambda i: 0.0 if i < 400 or i > 460 else 200.0),
  # review r1: a hand returning long after the resume, while HEAD is still stuck (no time limit in HEAD)
  ("regrab_4s_130", lambda i: 130.0 if 543 <= i < 643 else 0.0),
  ("regrab_7s_130", lambda i: 130.0 if 843 <= i < 943 else 0.0),
  ("regrab_4s_300_1s", lambda i: 300.0 if 543 <= i < 643 else 0.0),
  ("regrab_7s_300_1s", lambda i: 300.0 if 843 <= i < 943 else 0.0),
])
@pytest.mark.usefixtures("before_phase217")   # (Phase 217, later: the press floor held off - the rule this test pins: under a press no more gain, force or bus motion than the build before)
@pytest.mark.usefixtures("before_phase215")   # (Phase 215, later: the raw-torque leg of the strict frame held at 120 Nm, the rule this test pins)
@pytest.mark.parametrize("v_kph,wpk", [(100.0, 25.0), (80.0, 28.0), (120.0, 15.0)])
def test_cc2_1_strict_frames_never_above_head(monkeypatch, name, tqf, v_kph, wpk):
  out, _ = _vm_run(v_kph, wpk, tqf)
  monkeypatch.setattr(P, "VM_REJECT_ANCHOR", False)
  head, _ = _vm_run(v_kph, wpk, tqf)
  # every strict frame, however long after the resume (HEAD stays stuck at gain 0 with no time limit)
  for i, (a, h) in enumerate(zip(out, head, strict=True)):
    if not a[0]:
      continue
    assert a[1] <= h[1] + 1e-6, (name, i, a, h)
    assert a[1] * a[2] <= h[1] * h[2] + 1e-6, (name, i, a, h)
  assert out[-1][3]   # and op steers again at the end in every case


@pytest.mark.usefixtures("before_phase217")   # (Phase 217, later: the press floor held off - the rule this test pins: under a press no more gain, force or bus motion than the build before)
@pytest.mark.usefixtures("before_phase215")   # (Phase 215, later: the raw-torque leg of the strict frame held at 120 Nm, the rule this test pins)
def test_cc2_1_hand_kept_on_keeps_gain_zero():
  out, s = _vm_run(tqf=lambda i: 150.0)
  first = next(i for i, r in enumerate(out) if r[3])
  assert all(r[1] == 0.0 for r in out[first:])               # HEAD's stuck gain, for as long as the hand stays
  assert s.cc.vmr_after_left == P.VM_REJECT_AFTER_FRAMES


@pytest.mark.usefixtures("before_phase215")   # (Phase 215, later: the raw-torque leg of the strict frame held at 120 Nm, the rule this test pins)
@pytest.mark.parametrize("v_kph,wpk,t_s", [(100.0, 25.0, 4.0), (100.0, 25.0, 7.0), (120.0, 15.0, 4.0), (120.0, 15.0, 7.0)])
def test_cc2_1_late_regrab_while_head_stuck(monkeypatch, v_kph, wpk, t_s):
  """Review r1: a 130 Nm hand t_s after the resume. HEAD is still stuck (gain 0), so op's hand frames carry gain 0 too."""
  out, s = _vm_run(v_kph, wpk, n=1500)
  first = next(i for i, r in enumerate(out) if r[3])
  assert s.cc.vmr_head_stuck                                  # no time limit: HEAD would still be stuck after 15 s
  t0 = first + int(t_s * 100)
  tqf = lambda i: 130.0 if t0 <= i < t0 + 100 else 0.0
  out, _ = _vm_run(v_kph, wpk, tqf, n=t0 + 400)
  monkeypatch.setattr(P, "VM_REJECT_ANCHOR", False)
  head, _ = _vm_run(v_kph, wpk, tqf, n=t0 + 400)
  assert all(h[4] == 8 and h[1] == 0.0 for h in head[t0:t0 + 100])   # HEAD stuck at gain 0 through the re-grab
  strict = [(a, h) for a, h in zip(out[t0:], head[t0:]) if a[0]]
  assert len(strict) >= 90
  for a, h in strict:
    assert a[1] <= h[1] + 1e-6 and a[1] * a[2] <= h[1] * h[2] + 1e-6
  assert out[-1][3] and out[-1][1] > 0.5                    # op steers again (gain back up) once the hand is gone


@pytest.mark.parametrize("v_kph,wpk", [(100.0, 25.0), (120.0, 15.0)])
def test_cc2_1_heavy_regrab_head_anchor_taper(monkeypatch, v_kph, wpk):
  """Review r1: a 300 Nm 1 s re-grab 4 s after the resume. HEAD anchors and restarts its taper from 0; op's hand frames
  stay at gain 0 and the window covers HEAD's taper afterwards."""
  tqf = lambda i: 300.0 if 543 <= i < 643 else 0.0
  out, s = _vm_run(v_kph, wpk, tqf, n=1100)
  monkeypatch.setattr(P, "VM_REJECT_ANCHOR", False)
  head, _ = _vm_run(v_kph, wpk, tqf, n=1100)
  for i, (a, h) in enumerate(zip(out, head)):
    if a[0]:
      assert a[1] <= h[1] + 1e-6 and a[1] * a[2] <= h[1] * h[2] + 1e-6, (i, a, h)


def test_cc2_1_aftermath_climbs_at_the_rise_cap():
  out, _ = _vm_run(tqf=lambda i: 0.0 if i < 230 or i > 330 else 300.0, n=900)
  g = [r[1] for r in out[331:]]
  assert max(b - a for a, b in zip(g, g[1:])) <= P.ACIGAIN_RATE_UP_CAP_V[0] + 1e-6


def test_cc2_1_constants_and_docs():
  assert P.VM_REJECT_ANCHOR is True and P.VM_REJECT_AFTER_FRAMES == 300
  assert "VM_REJECT_ANCHOR" in src("tools/i6nv3_bench/STEERING_RULES.md")


# ------------------------------------------------------------------ env-1
def _env1_run(override_events, frames=60, onset=30):
  AM = AlertManager()
  CS = structs.CarState()
  sm = {'carStateSP': types.SimpleNamespace(lateralPausedReason=4)}
  cur = []
  for f in range(frames):
    ev = Events()
    sp = EventsSP()
    sp.add(EventNameSP.lateralPausedStatus)
    types_ = [ET.WARNING]
    if f >= onset:
      for e, et in override_events:
        ev.add(e)
        types_.append(et)
    alerts = ev.create_alerts(types_, [None, CS, sm, True, 0, None]) + \
      sp.create_alerts(types_, [None, CS, sm, True, 0, None])
    AM.add_many(f, alerts)
    AM.process_alerts(f, set())
    cur.append(AM.current_alert)
  return cur


@pytest.mark.parametrize("ov", [[(EventName.steerOverride, ET.OVERRIDE_LATERAL)],
                                [(EventName.gasPressedOverride, ET.OVERRIDE_LONGITUDINAL)],
                                [(EventName.steerOverride, ET.OVERRIDE_LATERAL),
                                 (EventName.gasPressedOverride, ET.OVERRIDE_LONGITUDINAL)]])
def test_env_1_status_line_stays_over_empty_override(monkeypatch, ov):
  cur = _env1_run(ov)
  assert cur[29].alert_text_1.startswith("Steering Paused")
  assert all(a.alert_text_1.startswith("Steering Paused") for a in cur[30:])
  # kill switch: HEAD - the empty override alert displaces the line on its onset
  monkeypatch.setattr(am, "KEEP_PAUSED_STATUS", False)
  cur = _env1_run(ov)
  assert cur[30].alert_text_1 == "" and cur[30].alert_type.split("/")[0] in ("steerOverride", "gasPressedOverride")


def test_env_1_only_empty_overrides_are_filtered():
  # a visible alert of the same priority still wins by its newer start (only the two empty override alerts are skipped)
  from openpilot.sunnypilot.selfdrive.selfdrived.events_base import Alert, Priority
  from openpilot.cereal import log
  from opendbc.car.structs import car
  sm = {'carStateSP': types.SimpleNamespace(lateralPausedReason=4)}
  AM = AlertManager()
  other = Alert("Other", "", log.SelfdriveState.AlertStatus.normal, log.SelfdriveState.AlertSize.small, Priority.LOWEST,
                car.CarControl.HUDControl.VisualAlert.none, car.CarControl.HUDControl.AudibleAlert.none, .1)
  other.alert_type = "other/warning"
  for f in range(40):
    sp = EventsSP()
    sp.add(EventNameSP.lateralPausedStatus)
    AM.add_many(f, sp.create_alerts([ET.WARNING], [None, structs.CarState(), sm, True, 0, None]) + ([other] if f >= 30 else []))
    AM.process_alerts(f, set())
    if f >= 30:
      assert AM.current_alert.alert_text_1 == "Other"
  # review r1: a third visible LOWEST alert started after the status line but before the empty override still wins
  AM = AlertManager()
  for f in range(50):
    sp = EventsSP()
    sp.add(EventNameSP.lateralPausedStatus)
    ev = Events()
    if f >= 35:
      ev.add(EventName.steerOverride)
    AM.add_many(f, sp.create_alerts([ET.WARNING], [None, structs.CarState(), sm, True, 0, None]) + ([other] if f >= 30 else [])
                + ev.create_alerts([ET.OVERRIDE_LATERAL], [None, structs.CarState(), sm, True, 0, None]))
    AM.process_alerts(f, set())
    if f >= 30:
      assert AM.current_alert.alert_text_1 == "Other", f
  # without the status line the override alert is current as before
  AM = AlertManager()
  ev = Events()
  ev.add(EventName.steerOverride)
  AM.add_many(0, ev.create_alerts([ET.OVERRIDE_LATERAL], [None, structs.CarState(), {}, True, 0, None]))
  AM.process_alerts(0, set())
  assert AM.current_alert.alert_type == "steerOverride/overrideLateral"


# ------------------------------------------------------------------ ctl-3
class _ModelSM(dict):
  def __init__(self):
    super().__init__()
    self.seen = {'modelV2': True}
    self.k = 0.0

  def __getitem__(self, key):
    assert key == 'modelV2'
    return types.SimpleNamespace(action=types.SimpleNamespace(desiredCurvature=self.k))


def _ctl3_seq(ks):
  sd = types.SimpleNamespace(sm=_ModelSM(), events_sp=EventsSP(), model_nonfinite_frames=0)
  out = []
  for k in ks:
    sd.events_sp.clear()
    sd.sm.k = k
    sdmod.SelfdriveD.update_model_output_invalid(sd)
    out.append(sd.events_sp.has(EventNameSP.modelOutputInvalid))
  return out


def test_ctl_3_threshold_is_the_controlsd_hold():
  assert sdmod.MODEL_OUTPUT_INVALID_S == cd.MODEL_NONFINITE_HOLD_S == pytest.approx(0.20)
  n = round(sdmod.MODEL_OUTPUT_INVALID_S / cd.DT_CTRL)
  out = _ctl3_seq([float('nan')] * (n - 1) + [0.001] + [float('nan')] * (n + 5) + [0.0])
  assert not any(out[:2 * n - 1])          # 19 frames, a finite one, then 19 again: silent (the pure hold)
  assert out[2 * n - 1] and all(out[2 * n - 1:2 * n + 5]) and not out[-1]
  assert any(_ctl3_seq([float('inf')] * n))


def test_ctl_3_kill_switch(monkeypatch):
  monkeypatch.setattr(sdmod, "MODEL_OUTPUT_INVALID_EVENT", False)
  assert not any(_ctl3_seq([float('nan')] * 300))


def test_ctl_3_event_is_a_fault_soft_disable_and_no_entry():
  from openpilot.sunnypilot.selfdrive.selfdrived.events import EVENTS_SP
  e = EVENTS_SP[EventNameSP.modelOutputInvalid]
  assert set(e) == {ET.SOFT_DISABLE, ET.NO_ENTRY}
  a = e[ET.SOFT_DISABLE](None, None, None, True, 200, None)
  assert a.alert_text_2 == "Driving Model Output Invalid" and a.alert_text_1 == "TAKE CONTROL IMMEDIATELY"
  assert e[ET.NO_ENTRY].alert_text_2 == "Driving Model Output Invalid"
  assert "modelOutputInvalid @31;" in src("openpilot/cereal/custom.capnp")


def _mads_frame(mads, sd, CS, sp_events=()):
  sd.events.clear()
  sd.events_sp.clear()
  for e in sp_events:
    sd.events_sp.add(e)
  sd.state_machine.update(sd.events)
  mads.update(CS)
  sd.frame += 1
  t = sd.state_machine.current_alert_types
  sd.AM.add_many(sd.frame, sd.events.create_alerts(t, []) + sd.events_sp.create_alerts(t, [None, CS, {}, True,
                                                                                            sd.state_machine.soft_disable_timer, None]))
  sd.AM.process_alerts(sd.frame, set())
  sd.CS_prev = CS
  return sd.AM.current_alert


def test_ctl_3_mads_soft_disables_and_refuses_entry():
  mads, sd = mk_mads()
  for _ in range(5):
    _mads_frame(mads, sd, mk_cs(v=20.0))
  assert mads.enabled and mads.state_machine.state == State.enabled
  a = _mads_frame(mads, sd, mk_cs(v=20.0), (EventNameSP.modelOutputInvalid,))
  assert mads.state_machine.state == State.softDisabling
  assert a.alert_text_2 == "Driving Model Output Invalid"
  for _ in range(400):
    _mads_frame(mads, sd, mk_cs(v=20.0), (EventNameSP.modelOutputInvalid,))
  assert mads.state_machine.state == State.disabled
  # no entry while it persists: an LFA press does not engage
  _mads_frame(mads, sd, mk_cs(v=20.0, lkas=True), (EventNameSP.modelOutputInvalid,))
  assert mads.state_machine.state == State.disabled


# ------------------------------------------------------------------ boot-5
def _bundle(name, runner):
  return custom.ModelManagerSP.ModelBundle.new_message(internalName=name, displayName=name + " (display)", runner=runner)


def test_boot_5_text_names_the_active_model():
  R = custom.ModelManagerSP.Runner
  assert ta.EXPECTED_MODEL == "OPM10V3"
  assert ta.model_not_tuned_text(_bundle("OPM10V3", R.tinygrad)) is None
  t = ta.model_not_tuned_text(None)
  assert t == "Driving model is Default (CD210); steering was tuned on OPM10V3."
  assert "OPM10V3" in ta.model_not_tuned_text(_bundle("OPM10V3", R.stock))   # the stock runner never ran OPM10V3
  t = ta.model_not_tuned_text(_bundle("C210M", R.tinygrad))
  assert t == "Driving model is C210M; steering was tuned on OPM10V3."


def test_boot_5_offroad_alert_writes_on_change_only(monkeypatch):
  calls = []
  monkeypatch.setattr(am, "set_offroad_alert", lambda k, show, extra=None: calls.append((k, show, extra)))
  R = custom.ModelManagerSP.Runner
  a = ta.ModelTunedAlert()
  for b in (None, None, _bundle("OPM10V3", R.tinygrad), _bundle("OPM10V3", R.tinygrad), _bundle("X", R.tinygrad)):
    a.update(b)
  assert [c[:2] for c in calls] == [("Offroad_ModelNotTuned", True), ("Offroad_ModelNotTuned", False),
                                    ("Offroad_ModelNotTuned", True)]
  # kill switch: the key is never written (HEAD)
  calls.clear()
  monkeypatch.setattr(ta, "MODEL_TUNED_ALERT", False)
  b = ta.ModelTunedAlert()
  b.update(None)
  assert calls == []


def test_boot_5_alert_failure_never_blocks_the_manager(monkeypatch):
  """Review r1: a failing offroad-alert write (e.g. an unknown params key) is logged and the downloads / status report
  still run; the failing write is not retried every second."""
  import openpilot.sunnypilot.models.manager as mm

  class _Stop(BaseException):
    pass

  class _RK:
    n = 0

    def __init__(self, *a, **k):
      pass

    def keep_time(self):
      _RK.n += 1
      if _RK.n >= 3:
        raise _Stop

  writes, ran = [], []

  def boom(*a, **k):
    writes.append(a)
    raise KeyError("Offroad_ModelNotTuned")
  monkeypatch.setattr(am, "set_offroad_alert", boom)
  monkeypatch.setattr(mm, "Ratekeeper", _RK)
  monkeypatch.setattr(mm, "validate_active_bundles", lambda *a: None)
  monkeypatch.setattr(mm, "get_active_bundle", lambda *a, **k: None)
  m = object.__new__(mm.ModelManagerSP)
  class _SM(dict):
    def update(self, t):
      pass
  m.sm = _SM(deviceState=types.SimpleNamespace(chestnutPresent=False))
  m.model_fetcher = types.SimpleNamespace(get_bundles_for_source=lambda src: [])
  m.params = types.SimpleNamespace(get=lambda k: None)
  m.tuned_alert = ta.ModelTunedAlert()
  m._process_download_requests = lambda: ran.append("dl")
  m._report_status = lambda: ran.append("st")
  with pytest.raises(_Stop):
    m.main_thread()
  assert ran == ["dl", "st"] * 3
  assert len(writes) == 1


def test_boot_5_alert_is_declared():
  j = json.loads(src("openpilot/selfdrive/selfdrived/alerts_offroad.json"))
  assert "%1" in j["Offroad_ModelNotTuned"]["text"] and j["Offroad_ModelNotTuned"]["severity"] == 0
  assert '{"Offroad_ModelNotTuned", {CLEAR_ON_MANAGER_START, JSON}}' in src("openpilot/common/params_keys.h")
  assert "self.tuned_alert.update(self.active_bundle)" in src("openpilot/sunnypilot/models/manager.py")


# ------------------------------------------------------------------ can-5
def _can5_run(monkeypatch, gap_from=50, gap_frames=60, fault=1):
  logs = []
  monkeypatch.setattr(cs_mod.carlog, "warning", lambda m, *a, **k: logs.append(m))
  CP = make_cp()
  cs = CarState(CP, structs.CarParamsSP())
  ps = cs.get_can_parsers(CP, structs.CarParamsSP())
  pk = CANPacker(DBC['HYUNDAI_IONIQ_6_N'][Bus.pt])
  bus = ps[Bus.pt].bus
  out = []
  for i in range(gap_from + gap_frames + 30):
    t = (i + 1) * 10_000_000
    msgs = [pk.make_can_msg("MDPS", bus, {"STEERING_COL_TORQUE": 0}),
            pk.make_can_msg("WHEEL_SPEEDS", bus, {f"WHL_Spd{w}Val": 50 for w in ("FL", "FR", "RL", "RR")})]
    if (i < gap_from or i >= gap_from + gap_frames) and i % 5 == 0:   # 20 Hz
      msgs.append(pk.make_can_msg("CCNC_0x162", bus, {"FAULT_LFA": fault}))
    for p in ps.values():
      p.update([(t, msgs)])
    cs.update(ps)
    out.append((cs.ccnc_162_stale, cs.fault_lfa))
  return out, logs


def test_can_5_stale_0x162_is_flagged_and_logged_once(monkeypatch):
  out, logs = _can5_run(monkeypatch)
  assert not any(s for s, _ in out[1:50])
  stale = [i for i, (s, _) in enumerate(out) if s]
  assert stale and stale[0] - 45 >= 50 and all(out[i][0] for i in range(stale[0], 110))   # > 0.5 s after the last one
  assert all(f == 1 for _, f in out)                          # log only: FAULT_LFA unchanged (held)
  assert not out[-1][0]
  assert len([m for m in logs if "stale" in m]) == 1 and len([m for m in logs if "again" in m]) == 1
  # normal 20 Hz traffic with a 63 ms gap is not stale
  out, logs = _can5_run(monkeypatch, gap_frames=7)
  assert not any(s for s, _ in out[1:]) and logs == []


def test_can_5_kill_switch(monkeypatch):
  monkeypatch.setattr(P, "CCNC_162_STALE_LOG", False)
  out, logs = _can5_run(monkeypatch)
  assert not any(s for s, _ in out) and logs == []


# ------------------------------------------------------------------ eng-4
def _eng4_run(reason=9, paused=False, n=150, v=40.0):
  inf = LI.LateralInfo()
  ev = []
  for _ in range(n):
    CS = types.SimpleNamespace(steeringPressed=False, vEgo=v / 3.6, cruiseState=types.SimpleNamespace(enabled=True))
    sp = types.SimpleNamespace(lateralControlPaused=paused, lateralPausedReason=reason, gatewayFlags=16, steerFlags=0)
    ev.append(inf.update(CS, sp, True, True))
  return ev


def test_eng_4_not_granted_shows_the_status_line_after_1s():
  ev = _eng4_run()
  on = [EventNameSP.lateralPausedStatus in e for e in ev]
  assert not any(on[:99]) and all(on[99:])                    # PAUSED_STATUS_ON_S dwell
  assert not any(EventNameSP.lateralPaused in e for e in ev)  # never the chime prompt
  # the line's text is the reason-9 text
  sm = {'carStateSP': types.SimpleNamespace(lateralPausedReason=9)}
  sp = EventsSP()
  sp.add(EventNameSP.lateralPausedStatus)
  a = sp.create_alerts([ET.WARNING], [None, structs.CarState(), sm, True, 0, None])[0]
  assert a.alert_text_1 == "Steering Paused: Not Granted"
  # a short grant wait (logs: <= 0.24 s) stays silent
  assert not any(EventNameSP.lateralPausedStatus in e for e in _eng4_run(n=30))
  LI.LateralInfo()


def test_eng_4_kill_switch(monkeypatch):
  monkeypatch.setattr(LI, "PAUSED_STATUS_NOT_GRANTED", False)
  assert not any(EventNameSP.lateralPausedStatus in e for e in _eng4_run())
  LI.LateralInfo()
