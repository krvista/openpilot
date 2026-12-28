"""Phase 327: an exception in side work, or a value the message cannot carry, does not end steering.

No input the car can produce today raises anywhere in card or controlsd, but nothing contained one that did: the process
is not started again, so steering was gone until the next ignition, and log-only lines shared that step with the steering
message. Pinned here, one test per branch (the exception or the bad value is injected, the steering message is checked):

  card.py (FAULT_GUARD)        the carStateSP side values, the final bus record, its payload: sendcan is the same bytes
                               on every frame, the fault is counted, the first one logged, the kill raises it.
  controlsd (FAULT_GUARD of    the log-only step (Phase 205) and the 3 s param refresh in the loop: the request is the
  controlsd_ext)               same and the loop goes on, counted, first one logged, the kill raises it.
  controlsd                    VEHICLE_PARAMS_LAST_FINITE: a NaN / inf stiffnessFactor, steerRatio or angleOffsetDeg keeps
                               its last finite value (the request of the bend stays; the kill sends 0 deg);
                               LAT_OFF_INFINITE_SPEED: an infinite speed gives latActive False (the kill raises).
  carcontroller (OUTPUT_CHECK) an active frame with a non-finite or out-of-range angle or gain goes out passive at the
                               wheel angle with gain 0, counted, first one logged, reason PR_OUTPUT; the kill packs it
                               (the packer raises or wraps). The wire fade's window stays inside the angle limit.
With nothing injected every guard leaves the messages and the controller state as they are (also: the replay of recorded
drives). The acceptance script runs the phase tests with their conftest and in strict mode."""
import inspect
import math
import os
import re
import types

import numpy as np
import pytest

import phase_tests.harness_noncontrol  # noqa: F401  (paths + msgq / params stubs)
from phase_tests import test_invariants as ti
from phase_tests import test_phase163 as t163
from phase_tests import test_phase217 as t217
from phase_tests import test_phase319 as t319
from phase_tests.harness import ccmod
from phase_tests.test_phase75 import panda   # noqa: F401 - the temp-dir build of the panda safety code
from tools.i6nv3_bench import replay_cc as replay
from opendbc.car import structs
import openpilot.selfdrive.car.card as card
import openpilot.selfdrive.controls.controlsd as cd
import openpilot.sunnypilot.selfdrive.controls.controlsd_ext as cx
from openpilot.selfdrive.car.helpers import convert_to_capnp

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
P = ccmod.CarControllerParams
E = replay.load_e184()
NAN, INF = float("nan"), float("inf")
N, AT = 320, 150                      # frames of a card / car drive, the first frame with the fault
S2 = 2.0                              # the wheel of that drive (deg)


class _Log:
  """stands in for cloudlog / carlog: what was logged"""
  def __init__(self):
    self.lines = []

  def _add(self, msg, *a, **k):
    self.lines.append(str(msg))

  exception = error = warning = info = debug = _add


def test_shipped_values():
  assert card.FAULT_GUARD is True and cx.FAULT_GUARD is True
  assert cd.VEHICLE_PARAMS_LAST_FINITE is True and cd.LAT_OFF_INFINITE_SPEED is True
  assert P.OUTPUT_CHECK is True and ccmod.PR_OUTPUT == 11
  assert card.Car.log_faults == 0 and cd.Controls.log_faults == 0


# ---------------------------------------------------------------- card.py

class _Seen:
  """the car controller / car state as card reads it, with some attributes replaced (an exception instance is raised)"""
  def __init__(self, obj, bad):
    self.__dict__["_o"], self.__dict__["_bad"] = obj, bad

  def __getattr__(self, name):
    if name in self._bad:
      v = self._bad[name]
      if isinstance(v, BaseException):
        raise v
      return v
    return getattr(self._o, name)


class _Card:
  """card.Car's own state_update and controls_update around the real car controller with the real packer (the bench
  car); CAN in, the cruise helper and the sockets are stand-ins. bad_cc / bad_cs: what card reads from then on."""
  def __init__(self):
    self.car, self.sent, self.bad_cc, self.bad_cs, self.kw = E.Car(), [], {}, {}, {}
    c = self.c = card.Car.__new__(card.Car)
    c.CI = types.SimpleNamespace(CC=_Seen(self.car.cc, self.bad_cc), CS=_Seen(types.SimpleNamespace(), self.bad_cs),
                                 update=lambda can: (structs.CarState(), structs.CarStateSP()),
                                 apply=lambda CC, CC_SP, now: (None, self.car.step(**self.kw)))
    c.RI = types.SimpleNamespace(update=lambda can: None)
    sm = {"carControl": types.SimpleNamespace(enabled=True), "longitudinalPlanSP": None}
    c.sm = type("SM", (dict,), dict(update=lambda s, t: None, all_alive=lambda s, keys: True))(sm)
    c.pm = types.SimpleNamespace(send=lambda name, m: self.sent.append((name, m)))
    c.v_cruise_helper = types.SimpleNamespace(update_speed_limit_assist=lambda *a: None, update_v_cruise=lambda *a: None,
                                              v_cruise_kph=0.0, v_cruise_cluster_kph=0.0)
    c.lc_soft_push = card.SoftLaneChangePush()
    c.can_sock, c.CC_prev, c.CS_prev, c.is_metric, c.can_rcv_cum_timeout_counter = None, types.SimpleNamespace(enabled=True), None, True, 0
    c._lkas_payload, c.initialized_prev = None, True

  def frame(self, i):
    """one step: carStateSP of this frame, then the control step; (carStateSP, sendcan)"""
    self.kw = dict(v=20.0, wheel=S2, cmd=3.0, mdps_angle_2=S2, cruise_enabled=True, lat_active=True, lane_prob_min=1.0,
                   tq=420.0 if 200 <= i < 260 else 0.0)
    CS, SP, _ = self.c.state_update()
    self.c.controls_update(CS, types.SimpleNamespace(enabled=True), None)
    return SP, self.sent[-1]


@pytest.fixture
def cardrig(monkeypatch):
  log = _Log()
  monkeypatch.setattr(card.messaging, "drain_sock_raw", lambda sock, wait_for_one=False: [b"can"])
  monkeypatch.setattr(card, "can_capnp_to_list", lambda strs: [])
  monkeypatch.setattr(card, "can_list_to_can_capnp", lambda sends, msgtype, valid: [(int(a), bytes(d), int(b)) for a, d, b in sends])
  monkeypatch.setattr(card, "convert_carControlSP", lambda x: x)
  monkeypatch.setattr(card, "cloudlog", log)
  return log


def _card_drive(bad_cc=None, bad_cs=None):
  r, sp, out = _Card(), [], []
  for i in range(N):
    if i == AT:
      r.bad_cc.update(bad_cc or {})
      r.bad_cs.update(bad_cs or {})
    s, m = r.frame(i)
    sp.append(s.to_dict())
    out.append(m)
  return r, sp, out


FINAL = ("finalBusValid", "finalBusCounterValid", "finalBusCounter", "finalBusActive", "finalBusAngleDeg", "finalBusGain",
         "laneAvoidFirstAppliedDeg", "laneShareNetDeg", "pressFloorActive", "pressFloorCapped", "pressFloorDeltaDeciDeg",
         "pressFloorTarget", "pressFloorGain")
EMPTY = convert_to_capnp(structs.CarStateSP()).to_dict()
# what another process reads (controlsd, modeld, selfdrived, lagd, the driver monitoring): never blanked by the guard
INPUTS = ("lateralControlPaused", "steerFlags", "gatewayFlags", "lateralPausedReason", "handFlags", "laneChangeSoftPush",
          "rainWeight", "rainActive", "mdpsZeroFastDeg", "mdpsZeroCompDeg", "mdpsZeroCompBlocks", "mdpsZeroBusDeg", "wiperMode")


def test_card_without_a_fault(cardrig):
  r, sp, out = _card_drive()
  assert r.c.log_faults == 0 and not cardrig.lines
  assert all(name == "sendcan" and any(a == 0x110 for a, _, _ in m) for name, m in out)
  assert all(s["finalBusValid"] for s in sp[1:]) and not sp[0]["finalBusValid"]      # the record of the step before
  act, ang, gain = replay.lkas_alt(out[N - 2][1])
  assert act and (sp[N - 1]["finalBusActive"], sp[N - 1]["finalBusAngleDeg"]) == (True, pytest.approx(ang))
  assert any(s["steerFlags"] for s in sp) and any(s["gainStageSent"] for s in sp)     # the side values are alive
  assert any(s["handFlags"] for s in sp[200:262])                                     # the press of the drive


@pytest.mark.parametrize("where,bad_cc,bad_cs", [
  ("side", {}, {"esc_mode": "sport"}),                            # int('sport'): ValueError
  ("side", {}, {"mdps_zero": (0.3, NAN, True)}),                  # int(nan): ValueError
  ("side", {"hand_log": [0, 0, 0]}, {}),                          # [6]: IndexError
  ("side", {"gain_log": RuntimeError("log")}, {}),
  ("side", {"guard_flags": None}, {}),                            # int(None): TypeError
  ("record", {"la_q": None}, {}),                                 # None + int in publish_steering (the side values read 0)
  ("record", {"pf_last_c": 10 ** 6, "pf_base_c": 0}, {}),         # beyond the Int16 field
  ("payload", {"CAN": RuntimeError("bus")}, {}),
])
def test_card_fault_leaves_the_steering_message(cardrig, where, bad_cc, bad_cs):
  _, sp0, out0 = _card_drive()
  r, sp, out = _card_drive(bad_cc, bad_cs)
  assert out == out0                                               # sendcan: every frame, the same bytes
  assert sp[:AT] == sp0[:AT]
  assert len(cardrig.lines) == 1 and "steering goes on" in cardrig.lines[0]           # the first one, once
  if where == "side":
    hit = [i for i in range(AT, N) if sp[i] != sp0[i]]
    assert hit[0] == AT and r.c.log_faults == len(hit) == (1 if "mdps_zero" in bad_cs else N - AT)   # (written on a change only)
    for i in hit:                                                  # none of the log values, the final bus record as it is
      assert {k: v for k, v in sp[i].items() if k not in FINAL + INPUTS} == {k: v for k, v in EMPTY.items() if k not in FINAL + INPUTS}
      assert {k: sp[i][k] for k in FINAL} == {k: sp0[i][k] for k in FINAL} and sp[i]["finalBusValid"]
    for i in range(N):                                             # what another process reads: as without the fault
      assert {k: sp[i][k] for k in INPUTS} == {k: sp0[i][k] for k in INPUTS}
    assert any(s["handFlags"] for s in sp[200:262]) and any(s["steerFlags"] for s in sp[AT:])
  elif where == "record":
    hit = [i for i in range(AT, N) if not sp[i]["finalBusValid"]]
    assert hit and r.c.log_faults == len(hit)
    for i in range(AT, N):                                         # the side values as they are
      assert {k: v for k, v in sp[i].items() if k not in FINAL} == {k: v for k, v in sp0[i].items() if k not in FINAL}
      assert i in hit or sp[i] == sp0[i]
      assert not (i in hit and sp[i]["finalBusCounterValid"])
  else:
    assert r.c.log_faults == N - AT
    assert sp[AT] == sp0[AT]                                       # (the payload of the step before)
    for a, b in zip(sp[AT + 1:], sp0[AT + 1:], strict=True):
      assert not a["finalBusValid"] and {k: a[k] for k in FINAL} == {k: EMPTY[k] for k in FINAL}
      assert {k: v for k, v in a.items() if k not in FINAL} == {k: v for k, v in b.items() if k not in FINAL}


@pytest.mark.parametrize("bad_cc,bad_cs,exc", [
  ({}, {"hod_state": None}, TypeError),                           # 1 <= None (the hand flags)
  ({"rain_w": "wet"}, {}, ValueError),                            # float('wet')
  ({"lat_passive_reason": RuntimeError("cc")}, {}, RuntimeError),
  ({"mdps_zero_bus_deg": lambda: None}, {}, TypeError),           # float(None)
  ({}, {"wiper_mode": "low", "wiper_stale": False}, ValueError)])
def test_card_input_values_are_not_under_the_guard(cardrig, bad_cc, bad_cs, exc):
  """a value another process reads is never published blank (controlsd would steer as with no hand on the wheel while the
  car goes on steering): an exception in its line leaves the step with the guard on, as before"""
  assert card.FAULT_GUARD is True
  r = _Card()
  for i in range(AT):
    r.frame(i)
  n = len(r.sent)
  r.bad_cc.update(bad_cc)
  r.bad_cs.update(bad_cs)
  with pytest.raises(exc):
    r.frame(AT)
  assert r.c.log_faults == 0 and not cardrig.lines and len(r.sent) == n               # nothing published on that frame


def test_card_input_lines_are_the_ones_read_elsewhere():
  """every carStateSP field written under the guard has no reader outside card.py (the factory-camera lines, not written
  since Phase 148, feed a log-only flag of controlsd)"""
  logged = set(re.findall(r"CS_SP\.(\w+)", inspect.getsource(card.Car._state_log)))
  assert logged and not logged & set(INPUTS)
  assert set(re.findall(r"CS_SP\.(\w+)", inspect.getsource(card.Car._state_inputs))) == set(INPUTS)
  src = inspect.getsource(card.Car.state_update)
  assert src.index("self._state_log(") < src.index("convert_to_capnp(_sp)   #") < src.index("self._state_inputs(") < src.index("publish_steering(")
  assert "try" not in src[src.index("self._state_inputs(") - 12:src.index("self._state_inputs(")]
  name = re.compile(r"\b(" + "|".join(sorted(n for n in logged if not n.startswith("fcamLane"))) + r")\b")
  read = []
  for top in ("selfdrive", "sunnypilot", "system"):
    for d, _, files in os.walk(os.path.join(ROOT, "openpilot", top)):
      for f in files:
        if f.endswith(".py") and not f.startswith("test_") and f != "card.py":
          code = "\n".join(ln.split("#")[0] for ln in open(os.path.join(d, f), errors="replace").read().splitlines())
          read += [f for _ in name.findall(code)]
  assert read == []


@pytest.mark.parametrize("bad_cc,bad_cs,exc", [
  ({}, {"esc_mode": "sport"}, ValueError), ({"gain_log": RuntimeError("log")}, {}, RuntimeError),
  ({"la_q": None}, {}, TypeError), ({"CAN": RuntimeError("bus")}, {}, RuntimeError)])
def test_card_kill_raises_as_before(cardrig, monkeypatch, bad_cc, bad_cs, exc):
  monkeypatch.setattr(card, "FAULT_GUARD", False)
  r = _Card()
  for i in range(AT):
    r.frame(i)
  r.bad_cc.update(bad_cc)
  r.bad_cs.update(bad_cs)
  with pytest.raises(exc):
    r.frame(AT)
    r.frame(AT + 1)
  assert r.c.log_faults == 0 and not cardrig.lines


# ---------------------------------------------------------------- controlsd: side work

def _ctl(n=460, pre=None):
  """a steady bend of test_phase163; per frame (latActive, angle request, curvature). pre(s, i) before each frame"""
  s = t163.mk()
  s.CP.steerRatio = 13.0
  out = []
  for i in range(n):
    if pre is not None:
      pre(s, i)
    CC = t163.step(s, i)
    out.append((bool(CC.latActive), float(CC.actuators.steeringAngleDeg), float(CC.actuators.curvature)))
  return s, out


@pytest.fixture
def ctlrig(monkeypatch):
  log = _Log()
  monkeypatch.setattr(cx, "cloudlog", log)
  monkeypatch.setattr(cd, "cloudlog", log)
  return log


def test_log_step_fault_leaves_the_request(ctlrig, monkeypatch):
  _, ref = _ctl()
  assert all(a for a, _, _ in ref[400:]) and abs(ref[-1][1]) > 1.0
  real, seen = cd._log_step, []

  def boom(self, mf, lat_cap):
    if 420 <= len(seen) < 431:
      seen.append(None)
      raise ValueError("log")
    seen.append(None)
    return real(self, mf, lat_cap)
  monkeypatch.setattr(cd, "_log_step", boom)
  s, out = _ctl()
  assert out == ref
  assert s.log_faults == 11 and len(ctlrig.lines) == 1 and "log step" in ctlrig.lines[0]
  assert isinstance(s._lg, cd._LogState)                           # and the step runs again afterwards


def test_log_step_bad_state_of_its_own(ctlrig):
  """the real step on a state it cannot read: caught on every frame while it lasts"""
  _, ref = _ctl()

  def pre(s, i):
    if i == 420:
      s._lg = object()
  s, out = _ctl(pre=pre)
  assert out == ref and s.log_faults == 40 and len(ctlrig.lines) == 1


def test_log_step_kill_raises_as_before(ctlrig, monkeypatch):
  monkeypatch.setattr(cx, "FAULT_GUARD", False)

  def pre(s, i):
    if i == 420:
      s._lg = object()
  with pytest.raises(AttributeError):
    _ctl(pre=pre)
  assert not ctlrig.lines


class _Stop(Exception):
  pass


def _loop(monkeypatch, fail_at, n=6, hold=()):
  """Controls.run for n turns around stand-ins of the step; get_params_sp is the real one, its param read raises on the
  turns of fail_at; on the turns of hold the refresh time is left as the turn before set it. Returns the object, the
  reads made and the turns in which run_ext ran"""
  monkeypatch.setattr(cd, "Ratekeeper", lambda *a, **k: types.SimpleNamespace(monitor_time=lambda: None))
  monkeypatch.setattr(cx, "place_memory_save", lambda self, sm: None)
  s = cd.Controls.__new__(cd.Controls)
  turn, reads, ext = [0], [], []

  def update():
    turn[0] += 1
    if turn[0] > n:
      raise _Stop
    if turn[0] not in hold:
      s._param_update_time = 0.0                                   # (the period is over on this turn)

  def get_params():
    reads.append(turn[0])
    if turn[0] in fail_at:
      raise RuntimeError("params")
  s.update, s.state_control, s.publish = update, lambda: (None, None), lambda CC, lac_log: None
  s.run_ext = lambda sm, pm: ext.append(turn[0])
  s.sm = s.pm = None
  s.blinker_pause_lateral = types.SimpleNamespace(get_params=get_params)
  s.CP = types.SimpleNamespace(lateralTuning=types.SimpleNamespace(which=lambda: "angle"))
  with pytest.raises(_Stop):
    s.run()
  return s, reads, ext


def test_param_refresh_fault_keeps_the_loop(ctlrig, monkeypatch):
  s, reads, ext = _loop(monkeypatch, ())
  assert reads == ext == [1, 2, 3, 4, 5, 6] and s.log_faults == 0 and s._param_update_time > 0.0 and not ctlrig.lines
  s, reads, ext = _loop(monkeypatch, (2, 3, 5))
  assert reads == ext == [1, 2, 3, 4, 5, 6]                        # every turn ran to its end, the read is tried again
  assert s.log_faults == 3 and len(ctlrig.lines) == 1 and "param refresh" in ctlrig.lines[0]
  # after a fault the next try is a period later, as after a read: no read on the turn after a failing one (not at 100 Hz)
  s, reads, ext = _loop(monkeypatch, (2,), hold=(3,))
  assert reads == [1, 2, 4, 5, 6] and ext == [1, 2, 3, 4, 5, 6] and s.log_faults == 1
  e = cd.Controls.__new__(cd.Controls)
  e._param_update_time = 0.0
  try:
    raise RuntimeError("params")
  except RuntimeError:
    e._log_fault("param refresh", params=True)
  assert cx.time.monotonic() - e._param_update_time < cx.PARAMS_UPDATE_PERIOD


def test_param_refresh_kill_raises_as_before(ctlrig, monkeypatch):
  monkeypatch.setattr(cx, "FAULT_GUARD", False)
  s = cd.Controls.__new__(cd.Controls)

  def get_params():
    raise RuntimeError("params")
  monkeypatch.setattr(cd, "Ratekeeper", lambda *a, **k: types.SimpleNamespace(monitor_time=lambda: None))
  s.update, s.state_control, s.publish, s.run_ext = lambda: None, lambda: (None, None), lambda CC, lac_log: None, lambda sm, pm: None
  s.sm = s.pm = None
  s._param_update_time = 0.0
  s.blinker_pause_lateral = types.SimpleNamespace(get_params=get_params)
  with pytest.raises(RuntimeError):
    s.run()
  assert s.log_faults == 0 and not ctlrig.lines


# ---------------------------------------------------------------- controlsd: non-finite inputs

@pytest.mark.parametrize("field", ["stiffnessFactor", "steerRatio", "angleOffsetDeg"])
@pytest.mark.parametrize("value", [NAN, INF, -INF])
def test_vehicle_params_keep_the_last_finite_value(ctlrig, field, value):
  _, ref = _ctl()
  good = {}

  def pre(s, i):
    lp = s.sm["vehicleParameters"]
    if i == 400:
      good[field] = getattr(lp, field)
      setattr(lp, field, value)
    elif i == 440:
      setattr(lp, field, good[field])
  s, out = _ctl(pre=pre)
  assert out == ref                                                # the bend's request on every frame, lateral on
  assert s.lp_nonfinite_frames == 40
  assert len(ctlrig.lines) == 1 and "vehicleParameters not finite" in ctlrig.lines[0]


@pytest.mark.parametrize("field", ["stiffnessFactor", "steerRatio", "angleOffsetDeg"])
def test_vehicle_params_kill_is_the_build_before(ctlrig, monkeypatch, field):
  monkeypatch.setattr(cd, "VEHICLE_PARAMS_LAST_FINITE", False)
  _, ref = _ctl(n=420)
  s, out = _ctl(n=420, pre=lambda s, i: i == 400 and setattr(s.sm["vehicleParameters"], field, NAN))
  assert out[:400] == ref[:400]
  assert all(o == (True, 0.0, r[2]) for o, r in zip(out[400:], ref[400:], strict=True))   # 0 deg, lateral on
  assert not hasattr(s, "lp_nonfinite_frames") and not hasattr(s, "_lp_last")


def test_vehicle_params_finite_message_is_used_as_it_is():
  s = types.SimpleNamespace(CP=types.SimpleNamespace(steerRatio=13.0))
  lp = types.SimpleNamespace(stiffnessFactor=0.9, steerRatio=14.2, angleOffsetDeg=-0.4, roll=0.01)
  assert cd._vehicle_params_finite(s, lp) is lp and s._lp_last.v == (0.9, 14.2, -0.4)
  assert not hasattr(s, "lp_nonfinite_frames")
  # each of the three on its own; the rest of the message is the message's
  h = cd._vehicle_params_finite(s, types.SimpleNamespace(stiffnessFactor=1.1, steerRatio=NAN, angleOffsetDeg=-0.5, roll=0.02))
  assert (h.stiffnessFactor, h.steerRatio, h.angleOffsetDeg, h.roll) == (1.1, 14.2, -0.5, 0.02)
  assert s._lp_last.v == (0.9, 14.2, -0.4) and s.lp_nonfinite_frames == 1
  h = cd._vehicle_params_finite(s, types.SimpleNamespace(stiffnessFactor=INF, steerRatio=-INF, angleOffsetDeg=NAN, roll=NAN))
  assert (h.stiffnessFactor, h.steerRatio, h.angleOffsetDeg) == (0.9, 14.2, -0.4) and math.isnan(h.roll)   # (roll: Phase 163)
  # the LAST finite values, not the first: a second finite message replaces them
  lp2 = types.SimpleNamespace(stiffnessFactor=1.2, steerRatio=15.0, angleOffsetDeg=0.7, roll=0.0)
  assert cd._vehicle_params_finite(s, lp2) is lp2 and s._lp_last.v == (1.2, 15.0, 0.7)
  h = cd._vehicle_params_finite(s, types.SimpleNamespace(stiffnessFactor=NAN, steerRatio=INF, angleOffsetDeg=NAN, roll=0.0))
  assert (h.stiffnessFactor, h.steerRatio, h.angleOffsetDeg) == (1.2, 15.0, 0.7) and s.lp_nonfinite_frames == 3
  # before any finite message: 1.0, the car's ratio, 0 deg
  s2 = types.SimpleNamespace(CP=types.SimpleNamespace(steerRatio=13.0))
  h = cd._vehicle_params_finite(s2, types.SimpleNamespace(stiffnessFactor=NAN, steerRatio=NAN, angleOffsetDeg=NAN, roll=0.0))
  assert (h.stiffnessFactor, h.steerRatio, h.angleOffsetDeg) == (1.0, 13.0, 0.0)


@pytest.mark.parametrize("v", [INF, -INF])
def test_infinite_speed_turns_lateral_off_for_the_frame(ctlrig, v):
  s = t163.mk()
  k = t163.settle(s)
  a0 = float(t163.step(s, k).actuators.steeringAngleDeg)
  CC = t163.step(s, k + 1, v=v)
  assert not CC.latActive and math.isfinite(CC.actuators.steeringAngleDeg) and math.isfinite(CC.actuators.curvature)
  for i in range(k + 2, k + 300):
    CC = t163.step(s, i)
    assert CC.latActive and math.isfinite(CC.actuators.steeringAngleDeg)
  assert float(CC.actuators.steeringAngleDeg) == pytest.approx(a0, abs=0.3)          # tracks the bend again


def test_infinite_speed_kill_raises_as_before(monkeypatch):
  monkeypatch.setattr(cd, "LAT_OFF_INFINITE_SPEED", False)
  s = t163.mk()
  k = t163.settle(s)
  with pytest.raises(ZeroDivisionError):
    t163.step(s, k, v=INF)


def test_a_nan_speed_stays_with_phase_163(monkeypatch):
  def run():
    s = t163.mk()
    k = t163.settle(s)
    return [(bool(c.latActive), float(c.actuators.steeringAngleDeg), float(c.actuators.curvature))
            for c in (t163.step(s, k + i, v=NAN if i in (5, 6, 40) else t163.V) for i in range(120))]
  on = run()
  monkeypatch.setattr(cd, "LAT_OFF_INFINITE_SPEED", False)
  assert run() == on and all(a for a, _, _ in on)


# ---------------------------------------------------------------- carcontroller: the output check

def _car_drive(what=None, value=None, frames=(), n=N, press=False):
  """the bench car (real packer) on a steady drive; from the last gain step / the last angle step the value is replaced
  on `frames`. Per frame the messages' bytes, (active, angle, gain), (paused flag, reason); and the car"""
  car = E.Car()
  cc = car.cc
  hit = [False]
  if what == "gain":
    f = cc._grab_gain_fall
    cc._grab_gain_fall = lambda *a, **k: (f(*a, **k), value)[1 if hit[0] else 0]
  elif what == "angle":
    f = cc._hand_lane_gap_wire
    cc._hand_lane_gap_wire = lambda *a, **k: (lambda r: (r[0], value) if hit[0] else r)(f(*a, **k))
  out = []
  for i in range(n):
    hit[0] = i in frames
    msgs = car.step(v=20.0, wheel=S2, cmd=3.0, mdps_angle_2=S2, cruise_enabled=True, lat_active=True, lane_prob_min=1.0,
                    tq=420.0 if (press and i >= 200) else 0.0)
    out.append(([(int(a), bytes(d), int(b)) for a, d, b in msgs], replay.lkas_alt(msgs),
                (bool(cc.lat_passive_indicated), int(cc.lat_passive_reason))))
  return out, car


@pytest.fixture
def carlog(monkeypatch):
  log = _Log()
  monkeypatch.setattr(ccmod, "carlog", log)
  return log


def test_output_ok():
  ok = ccmod._output_ok
  assert ok(0.0, 0.0, 360.0) and ok(360.0, 1.0, 360.0) and ok(-360.0, 0.5, 360.0) and ok(-0.0, 0.004, 360.0)
  for a in (NAN, INF, -INF, 360.1, -360.1, 900.0, None, "1"):
    assert not ok(a, 0.5, 360.0)
  for g in (NAN, INF, -INF, 1.004, 1.5, -0.004, None, "1"):
    assert not ok(1.0, g, 360.0)


@pytest.mark.parametrize("what,value", [
  ("gain", NAN), ("gain", INF), ("gain", -INF), ("gain", 1.5), ("gain", 1.004), ("gain", -0.2),
  ("angle", NAN), ("angle", INF), ("angle", -INF), ("angle", 900.0), ("angle", -360.1)])
@pytest.mark.parametrize("press", [False, True])
def test_bad_value_goes_out_as_the_passive_frame(carlog, what, value, press):
  frames = (250, 251, 252, 300)
  ref, _ = _car_drive(press=press)
  out, car = _car_drive(what, value, frames, press=press)
  assert all(a for _, (a, _, _), _ in ref[100:])                   # the drive steers on every frame, so do the others
  for i in range(N):
    if i in frames:                                                # the wheel angle, gain 0, not active; shown as paused
      assert out[i][1] == (False, pytest.approx(S2), 0.0)
      assert out[i][2] == (True, ccmod.PR_OUTPUT)
      assert out[i][1][2] <= ref[i][1][2]                          # never more than the frame it replaces
    else:                                                          # the controller's state was not touched
      assert out[i] == ref[i]
  assert car.cc.oc_faults == len(frames)
  assert len(carlog.lines) == 1 and "output check" in carlog.lines[0]


@pytest.mark.parametrize("what,value,result", [
  ("gain", NAN, ValueError), ("gain", INF, OverflowError), ("angle", NAN, ValueError), ("angle", INF, OverflowError),
  ("gain", 1.5, (True, S2 + 1.0, 0.476)), ("angle", 900.0, (True, -738.4, None))])
def test_output_check_kill_is_the_build_before(carlog, monkeypatch, what, value, result):
  """without the check the packer raises (which ended the car process) or the signal wraps"""
  monkeypatch.setattr(P, "OUTPUT_CHECK", False)
  if isinstance(result, tuple):
    out, car = _car_drive(what, value, (250,), n=260)
    act, ang, gain = out[250][1]
    assert act and car.cc.oc_faults == 0 and not carlog.lines
    assert gain == pytest.approx(result[2], abs=1e-6) if what == "gain" else ang == pytest.approx(result[1], abs=1e-6)
  else:
    with pytest.raises(result):
      _car_drive(what, value, (250,), n=260)


@pytest.mark.parametrize("seed", [0, 1, 2])
def test_output_check_changes_nothing_on_a_drive(monkeypatch, seed):
  rows = t217.fuzz(seed, n=1500)
  a, sa = t319._run(rows, True)
  monkeypatch.setattr(P, "OUTPUT_CHECK", False)
  b, sb = t319._run(rows, True)
  assert np.array_equal(a, b, equal_nan=True) and sa.cc.oc_faults == 0
  ka, kb = ({k: repr(v) for k, v in vars(s.cc).items() if isinstance(v, (bool, int, float, str, tuple, list, type(None)))}
            for s in (sa, sb))
  assert ka == kb


@pytest.mark.parametrize("tq", [0.0, 250.0, 420.0, -600.0])
def test_held_back_frames_against_the_panda_closed_loop(panda, monkeypatch, carlog, tq):   # noqa: F811
  """the real panda safety code, the wheel following the message (test_invariants): a bad gain on single frames and on
  three in a row, hands off / a held hand / a press. Every held-back frame is accepted, and steering is back on the next
  frame (in these cases the panda takes every frame after; the test below shows the one it can drop). The wheel has
  moved without op meanwhile, so the frames after are the chain's answer to that wheel: in these cases under a press
  never above the run without the fault; under a hand below the press level up to a few gain steps above it for a
  fraction of a second (the gain law follows the larger gap; measured 0.068, 31 frames). This holds for these cases
  only. On recorded stretches with a wheel that does not follow, where the panda drops the frame after (the test
  below), the chain takes its usual path after a dropped frame and the gain can be above the fault-free run for up to
  about 2 s, under a press too (18 frames above a raw torque of 350, up to 0.288; below it up to 0.62)."""
  bad = (700, 1200, 1201, 1202, 1700)

  def scen():
    sc = ti.quiet(2000, 70.0, 3.0)
    sc["tq"][1000:1500] = tq
    sc["kick"][1000:1100] = 0.03 if tq else 0.0
    sc["cmd"][:] = 3.0 + 4.0 * np.sin(np.arange(2000) / 150.0)
    return sc
  ref = ti.run(scen(), panda)
  f = ccmod.CarController._grab_gain_fall
  monkeypatch.setattr(ccmod.CarController, "_grab_gain_fall",
                      lambda self, *a, **k: (f(self, *a, **k), NAN)[self.p145_kind is None and (self.frame - ti.WARM) in bad])
  o = ti.run(scen(), panda)
  assert ref["ok"].all() and o["ok"].all() and o["cc"].oc_faults == len(bad)
  for k in bad:
    assert not o["act"][k] and o["des"][k] == pytest.approx(o["s2"][k], abs=0.051) and ref["act"][k]
  assert all(o["act"][k + 1] for k in (700, 1202, 1700))
  over = (o["gain"] > ref["gain"] + 1e-9)
  if abs(tq) > P.ACIGAIN_PRESS_RAW_NM or tq == 0.0:
    assert not (over & o["strict"]).any()
  else:
    assert over.sum() <= 40 and (o["gain"] - ref["gain"]).max() <= 0.08 and not over[1300:].any()


def test_one_frame_after_a_held_back_frame_can_be_dropped_by_the_panda(panda, monkeypatch, carlog):   # noqa: F811
  """70 km/h, hands off, the bus angle 0.4 deg from the wheel when the frame is held back: the passive frame moves the
  panda's reference to the wheel, the controller's own reference is not touched (no state is written), so the next
  active frame is outside the panda's window and is dropped once; the rejected echo realigns the two and every frame
  after it is taken. A dropped frame carries no force."""
  def scen():
    sc = ti.quiet(2000, 70.0, 3.0)
    sc["cmd"][:] = 3.0 + 4.0 * np.sin(np.arange(2000) / 150.0)
    return sc
  ref = ti.run(scen(), panda)
  f = ccmod.CarController._grab_gain_fall
  monkeypatch.setattr(ccmod.CarController, "_grab_gain_fall",
                      lambda self, *a, **k: (f(self, *a, **k), NAN)[self.p145_kind is None and (self.frame - ti.WARM) == 1000])
  o = ti.run(scen(), panda)
  assert ref["ok"].all() and abs(ref["des"][1000] - ref["s2"][1000]) > 0.3
  assert o["cc"].oc_faults == 1 and not o["act"][1000] and o["ok"][1000]
  assert list(np.flatnonzero(~o["ok"])) == [1001] and o["act"][1001:].all()
  assert not o["strict"].any()                                     # (hands off: no frame of the hand rule)


def _beyond_the_limit(sign):
  """the wheel jumps beyond 360 deg and lateral comes on there, with a press fade from controlsd (bench car, real packer)"""
  car, out = E.Car(), []
  for i in range(200):
    w = sign * 470.0 if i >= 60 else 0.0
    msgs = car.step(v=3.0, wheel=w, cmd=w + sign * 10.0, mdps_angle_2=w, cruise_enabled=True, lat_active=i >= 62,
                    lane_prob_min=1.0, press_fade_deg=-sign * 15.0, mads=True)
    out.append(replay.lkas_alt(msgs))
  return out, car


@pytest.mark.parametrize("sign", [-1.0, 1.0])
def test_wire_fade_frames_beyond_the_angle_limit_are_held_back(monkeypatch, carlog, sign):
  """the wire fade's window is not clipped to the limit (that would keep these frames active at the limit, with more
  force than the build before): the check sends them passive"""
  lim = P.ANGLE_LIMITS.STEER_ANGLE_MAX
  on, car = _beyond_the_limit(sign)
  monkeypatch.setattr(P, "OUTPUT_CHECK", False)
  off, car0 = _beyond_the_limit(sign)
  past = [i for i, (a_, a, _) in enumerate(off) if a_ and abs(a) > lim + 1e-9]
  assert past and car0.cc.oc_faults == 0                           # the build before: active frames past the limit
  assert not any(a_ and abs(a) > lim + 1e-9 for a_, a, _ in on)
  assert car.cc.oc_faults >= len(past) > 0 and len(carlog.lines) == 1
  assert off[61] == (False, pytest.approx(sign * lim), 0.0)        # a passive frame with the wheel out there (the signal's end)
  for i in past:                                                   # the same passive frame
    assert on[i] == off[61]
  for (a1, x1, g1), (a0, x0, g0) in zip(on, off, strict=True):     # no frame with more than the build before
    assert not a1 or (a0 and g1 * abs(x1 - sign * 470.0) <= g0 * abs(x0 - sign * 470.0) + 1e-9)


# ---------------------------------------------------------------- the acceptance script

def test_acceptance_script_runs_the_phase_tests_with_their_conftest():
  src = open(os.path.join(ROOT, "tools", "i6nv3_bench", "acceptance.sh")).read()
  line = next(ln for ln in src.splitlines() if "pytest phase_tests" in ln)
  assert "--noconftest" not in src and line.startswith("PHASE_TESTS_STRICT=1 ")


# ---------------------------------------------------------------- the documents

def test_docs():
  rd = lambda p: open(os.path.join(ROOT, p), encoding="utf-8").read()  # noqa: E731
  rules = rd("tools/i6nv3_bench/STEERING_RULES.md")
  for switch in ("OUTPUT_CHECK", "VEHICLE_PARAMS_LAST_FINITE", "LAT_OFF_INFINITE_SPEED", "FAULT_GUARD"):
    assert "`%s = False`" % switch in rules, switch
  assert "Phase 327" in rd("CHANGELOG.md")[:2500]
  assert "§260 Phase 327" in rd("tools/i6nv3_bench/ROUTE8_REPORT.md")
