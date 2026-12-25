"""Phase 167: tests for code that only tests protect. No product code changes.

  A  Phase 120 wire rule (carcontroller: 'never less of a shift toward the wheel than the press fade alone'). It runs
     whenever CarControlSP.pressFadeDeg and the anticipation add are both non-zero (4-12 % of lateral-active frames on
     logged inputs) and was executed by no test and no replay. Here: the controller beside a twin that gets the same
     inputs and the same press fade but is told the add is 0 (the request still contains it), so the twin's wire is the
     press fade alone. Per frame: |wire - wheel| not above the twin's; on strict frames (EPS press flag, driver_pressed,
     raw |torque| >= 120 Nm rising or steady) the message gain and gain x |wire - wheel| not above the twin's either.
  B  Directed tests for guards no test and no replayed route executed: the non-finite press fade, the non-finite
     guards of the zero-offset shift, a failing Phase 145 clone (the dry clone's branch and the clone's own 'fails as
     packing would' check), the post-reverse release above 10 km/h, the Phase 145 wire bound (stub clone) and
     controlsd's _slip_yaw.
  C  One flip test per boolean switch that no test ever flipped. Only the on / off values are covered: the numeric kill
     values of the code base (tables, frame counts) were not audited by anyone.
  D  HOD allow-list: the capacitive HOD label (CarState.hod_state) changes the output at two documented sites only (the
     Phase 148 freeze onset at HOD 0; in rain the wire slew's hand flag at HOD 1-4) and nothing else in the controller:
     with the label on CarState the messages and the whole controller state equal, frame by frame, those of a HOD-blind
     CarState whose two sites alone are handed the label."""
import math
import types

import numpy as np
import pytest

from phase_tests.harness_noncontrol import FakeParams  # noqa: F401 (stub install side effect)
from phase_tests.harness import Sim, make_cp, PRESS_DEBOUNCE_FRAMES
from phase_tests.test_phase151 import scen, cfg
from phase_tests.test_noncontrol_controlsd_state import mk_controls, mk_model, run as cd_run, K
from phase_tests.test_phase49 import mk_lanes
from opendbc.can import CANPacker
from opendbc.car import structs
from opendbc.car.hyundai import carcontroller as ccmod
from opendbc.car.hyundai import carstate as csmod
from opendbc.car.hyundai.interface import CarInterface
from opendbc.car.hyundai.mdps_zero import MdpsZeroFast
from opendbc.car.hyundai.values import CarControllerParams as P
import openpilot.selfdrive.controls.controlsd as cd

KPH = 1 / 3.6

_X = [None]
_SITE = [None]


class _XCC(ccmod.CarController):
  """the real controller; CarState extras (hod_state, mdps_zero_fast) set from the scenario. With _SITE set, the HOD
  label is handed to the two documented sites only (section D): the freeze's own argument and the rain wire filter's
  hand flag, exactly as carcontroller builds them from CarState.hod_state."""
  def create_canfd_msgs(self, *a, **kw):
    if _X[0] is not None:
      for o in a:
        if hasattr(o, "lkas_alt_cam_msg"):
          for k, v in _X[0].items():
            setattr(o, k, v)
    return super().create_canfd_msgs(*a, **kw)

  def _hold_climb_freeze(self, *a):
    # (the label is the sixth argument; Phase 204 calls the same function a second time with the gap in counts after it)
    return super()._hold_climb_freeze(*(a if _SITE[0] is None else a[:5] + (_SITE[0],) + a[6:]))

  def _rain_wire_filter(self, *a):
    return super()._rain_wire_filter(*(a if _SITE[0] is None else a[:-1] + (bool(a[-1] or 1 <= _SITE[0] <= 4),)))


def _row(s):
  m = s.lkas_alt()
  return int(m["LKAS_ANGLE_ACTIVE"]), float(m["ADAS_StrAnglReqVal"]), float(m["ADAS_ACIAnglTqRedcGainVal"])


# ---- A: the Phase 120 wire rule ----------------------------------------------------------------------------------------

def _twin(cmd, wheel, tq, fade, add, v_kph=80.0, n=380, t0=140, t1=320):
  """the controller and its twin (cornerAheadAddDeg 0), frame by frame. The add is in the request from t0 - 60 (the
  corner is ahead before the hand comes), the hand and the press fade from t0 to t1. Returns per frame
  (active, wire, gain, twin active, twin wire, twin gain, strict, rule frame)."""
  a, b = Sim(), Sim()
  rows = []
  for k in range(n):
    hand = t0 <= k < t1
    for s, ad in ((a, add), (b, 0.0)):
      s.cc._cc_sp.pressFadeDeg = fade if hand else 0.0
      s.cc._cc_sp.cornerAheadAddDeg = ad if k >= t0 - 60 else 0.0
      s.step(v=v_kph * KPH, tq=tq if hand else 0.0, wheel=wheel, cmd=cmd, cruise_enabled=True, lane_prob_min=1.0)
    (aa, aw, ag), (ba, bw, bg) = _row(a), _row(b)
    strict = (a._press_frames >= PRESS_DEBOUNCE_FRAMES or bool(a.cc.driver_pressed)
              or (hand and abs(tq) >= 120.0 and not a.cc.fr_falling))
    rule = hand and a.cc.ant_wire_w > 0.0 and a.cc.ant_add_deg != 0.0
    rows.append((aa == 2, aw, ag, ba == 2, bw, bg, strict, rule))
  return rows


# (request side of the wheel, hand torque: a press / a raw hand under the press threshold, press fade, add): both signs
# of the fade and of the add, the add with the fade (off the wire: closer to the wheel) and against it (the rule)
P120_CASES = [(c, tq, f, ad * sg) for c, tq in ((3.0, 400.0), (3.0, -200.0), (-3.0, -400.0), (-3.0, 200.0))
              for f, sg in ((1.0, 1.0), (-1.0, -1.0)) for ad in (0.6, -2.0)]


def test_phase120_wire_never_further_from_the_wheel_than_the_press_fade_alone(monkeypatch):
  # (Phase 182, later: the add off the bus angle after the chain - the chain's own Phase 120 wire is pinned here)
  monkeypatch.setattr(P, "CORNER_PRETURN_OFF_WIRE", False)
  wheel = 0.5
  rule_frames = strict_frames = closer = equal_under_rule = 0
  for cmd, tq, fade, add in P120_CASES:
    rows = _twin(cmd + wheel, wheel, tq, fade, add)
    for k, (aa, aw, ag, ba, bw, bg, strict, rule) in enumerate(rows):
      assert aa == ba, (cmd, tq, fade, add, k)
      if not aa:
        continue
      ea, eb = abs(aw - wheel), abs(bw - wheel)
      assert ea <= eb + 1e-9, (cmd, tq, fade, add, k, aw, bw)
      if strict:
        strict_frames += 1
        assert ag <= bg + 1e-9, (cmd, tq, fade, add, k, ag, bg)
        assert ag * ea <= bg * eb + 1e-9, (cmd, tq, fade, add, k)
      if rule:
        rule_frames += 1
        closer += ea < eb - 1e-9
        # the add against the fade, the fade toward the wheel: the rule keeps the wire on the press-fade-alone wire
        equal_under_rule += (add * (cmd) < 0.0 and fade * cmd > 0.0 and ea == eb and eb < abs(cmd) - 1e-9)
  # the scenarios reach what they are for: the rule's frames, strict ones, the add coming off (closer) and the rule itself
  assert rule_frames > 1500 and strict_frames > 1500 and closer > 150 and equal_under_rule > 150, \
    (rule_frames, strict_frames, closer, equal_under_rule)


def test_phase120_twin_is_the_same_controller_without_the_add():
  # no add anywhere: the pair is one controller (the comparison above measures the add, nothing else)
  for cmd, tq, fade in ((3.0, 400.0, 1.0), (-3.0, 200.0, -1.0)):
    assert all(r[:3] == r[3:6] for r in _twin(cmd, 0.0, tq, fade, 0.0))


# ---- B: guards that nothing executed -----------------------------------------------------------------------------------

def _hand_run(fade, n=500, tq=200.0):
  s = Sim()
  out = []
  for k in range(n):
    s.cc._cc_sp.pressFadeDeg = fade if 250 <= k < 450 else 0.0
    s.step(v=80 * KPH, tq=tq if 250 <= k < 450 else 0.0, wheel=0.0, cmd=3.0, cruise_enabled=True, lane_prob_min=1.0)
    out.append(_row(s) + (s.cc.wire_sent_last, s.cc.wire_fade_on))
  return out


def test_nonfinite_press_fade_is_no_fade():
  ref = _hand_run(0.0)
  assert _hand_run(1.0) != ref                                  # the fade is live in this scenario
  for bad in (math.nan, math.inf, -math.inf):
    assert _hand_run(bad) == ref, bad


def _mzc(fast, s2=1.7, active=True, k0=0):
  cc = Sim().cc
  cc.mzc_bus_c = k0
  cc.mzc_bus_last_c = 20 + k0
  cc.mzc_quiet = cc.mzc_step_age = 10 ** 6                       # hands off long enough: the shift may step this frame
  ret = cc._mdps_zero_comp(types.SimpleNamespace(mdps_zero_fast=fast), 0.9, 2.0, 1.0, s2, (20, 900, 20), False, 0.0, active)
  return ret, cc.mzc_bus_c, cc.mzc_hand


def test_zero_offset_shift_guards():
  with cfg(MDPS_ZERO_COMP=True):
    ref = _mzc((0.0, 0.0, 0))
    assert _mzc((0.7, 0.7, 30)) != ref                           # a learned offset shifts the bus angle here
    # a value that is not the learner's tuple, or not finite: target 0, exactly as no offset
    for bad in ((), 5, ("x", 0.0, 0), (None, 0.0, 0), (math.nan, 0.7, 30), (math.inf, 0.7, 30), None):
      assert _mzc(bad) == ref, bad
    # no STEERING_ANGLE_2 on an active frame (never missing on this car): a strict hand - an existing shift is taken
    # off at once (the frame carries the hand flag), nothing is added and the gain is not raised
    for s2 in (None, math.nan, math.inf):
      (g, bus), k1, hand = _mzc((0.7, 0.7, 30), s2=s2, k0=5)
      assert hand and k1 == 0 and bus == 2.0 and g <= 0.9, s2
      assert _mzc((0.7, 0.7, 30), s2=s2, k0=0) == ((0.9, 2.0), 0, False), s2
    # ... and on a passive frame the shift is 0 and the message keeps the measured angle's frame
    (g, bus), k1, _ = _mzc((0.7, 0.7, 30), s2=None, active=False, k0=5)
    assert k1 == 0 and (g, bus) == (0.9, 2.0)


def _rain_clone():
  """Phase 153 configuration (RAIN_POSTFILTER off): rain mode on, the dry clone running"""
  s = Sim()
  for _ in range(P.RAIN_WIPER_ON_FRAMES + 60):
    s.step(v=80 * KPH, cmd=1.0, wheel=1.0, cruise_enabled=True, lane_prob_min=1.0, wiper=True, wiper_mode=2)
  assert s.cc.dry_shadow is not None
  return s


def test_failing_dry_clone_is_dropped_and_flagged():
  with cfg(RAIN_POSTFILTER=False):
    s = _rain_clone()
    ref = _rain_clone()
    # the clone's own step raises: the controller carries on (same frame as without the failure), drops the clone and
    # flags the frame
    def boom(*a, **k):
      raise RuntimeError("clone")
    s.cc.dry_shadow.create_canfd_msgs = boom
    n0 = s.cc.p145_failures
    for x in (s, ref):
      x.step(v=80 * KPH, cmd=1.0, wheel=1.0, cruise_enabled=True, lane_prob_min=1.0, wiper=True, wiper_mode=2)
    assert s.cc.dry_shadow is None and s.cc.p145_failed and s.cc.p145_failures == n0 + 1
    assert s.cc.guard_flags & ccmod.GF_FAILED and not ref.cc.guard_flags & ccmod.GF_FAILED
    assert _row(s) == _row(ref)
    # the flag is for that frame only; a new clone starts while rain mode can act
    s.step(v=80 * KPH, cmd=1.0, wheel=1.0, cruise_enabled=True, lane_prob_min=1.0, wiper=True, wiper_mode=2)
    assert not s.cc.p145_failed and s.cc.dry_shadow is not None


def test_clone_fails_as_packing_would_on_a_nonfinite_frame():
  # a clone does not pack LKAS_ALT (Phase 161); it still raises on what the packer would raise on
  def clone_step(**cs_kw):
    """(a clone of a running controller, the arguments of the frame after it was made)"""
    s = Sim()
    for _ in range(50):
      s.step(v=80 * KPH, cmd=1.0, wheel=1.0, cruise_enabled=True, lane_prob_min=1.0)
    sh = s.cc._p145_clone('dry')
    cap = {}
    s.cc.create_canfd_msgs = lambda *a, **k: cap.update(a=a) or []   # (only captures the next frame's arguments)
    s.step(v=80 * KPH, cmd=1.0, wheel=1.0, cruise_enabled=True, lane_prob_min=1.0)
    del s.cc.create_canfd_msgs
    cs = cap["a"][6]
    for k, v in cs_kw.items():
      setattr(cs, k, v)
    return sh, cap["a"]
  sh, args = clone_step()
  assert ccmod.CarController._p145_run(sh, args) is True and not any(m[0] == "LKAS_ALT" for m in sh.create_canfd_msgs(*args))
  # a non-finite gain at the very end of the frame (here: out of the last gain stage): the packer would raise on it
  sh, args = clone_step()
  sh._rain_climb_limit = lambda gain, active: math.nan
  with pytest.raises(ValueError, match="non-finite LKAS_ALT value"):
    sh.create_canfd_msgs(*args)
  assert ccmod.CarController._p145_run(sh, args) is False        # ... and the controller only sees a failed clone
  # the same for a non-finite bus angle (here: out of the last angle stage)
  sh, args = clone_step()
  sh._mdps_zero_comp = lambda CS, gain, *a, **k: (gain, math.nan)
  with pytest.raises(ValueError, match="non-finite LKAS_ALT value"):
    sh.create_canfd_msgs(*args)
  # no camera message this frame: the passive values (measured angle, gain 0) - finite, no failure
  sh, args = clone_step(lkas_alt_cam_msg=None)
  assert ccmod.CarController._p145_run(sh, args) is True


def test_reverse_latch_is_released_above_10_kph_without_a_forward_gear():
  s = Sim()
  kw = dict(cmd=0.0, wheel=0.0, cruise_enabled=True, lane_prob_min=1.0)
  s.step(v=1.0, gear='reverse', **kw)
  assert s.cc.was_in_reverse and s.cc.steer_debug_flags & ccmod.SF_REVERSE
  for v_kph in (0.0, 5.0, 9.9):                                 # neutral / park, slow: the latch holds
    for gear in ('neutral', 'park'):
      s.step(v=v_kph * KPH, gear=gear, **kw)
      assert s.cc.was_in_reverse, (v_kph, gear)
  s.step(v=10.5 * KPH, gear='neutral', **kw)                    # rolling above 10 km/h with no gear information
  assert not s.cc.was_in_reverse and not s.cc.steer_debug_flags & ccmod.SF_REVERSE
  s.step(v=1.0, gear='reverse', **kw); s.step(v=1.0, gear='drive', **kw)
  assert not s.cc.was_in_reverse                                # (a forward gear releases it at any speed, as before)


def _guard(wire, wheel, sh_wire, sh_gain=0.5, gov=(20, 900, 30), ws_prev=3.0, wf_prev=False, rej=False, gain=0.6, hand=True):
  cc = Sim().cc
  cc.p138_shadow = types.SimpleNamespace(steer_debug_flags=ccmod.SF_WIRE_ACTIVE, aci_gain_wire=sh_gain, wire_sent_last=sh_wire)
  cc.p138_stepped = True
  g, w = cc._p145_guard(gain, wire, hand, wheel, gov, ws_prev, wf_prev, rej, True)
  return g, w, cc.p138_bound


def test_phase145_wire_bound_with_a_stub_clone():
  """_p145_guard's wire branch: a clone whose wire is closer to the wheel pulls the sent wire to its distance (rounded
  toward the wheel), between the wire and the wheel and inside the panda window from the angle sent last. Reachability
  on the car: with RAIN_POSTFILTER on (shipped) the dry clone is never made and the P138 clone skips the output stages,
  so its wire_sent_last is the normal wire of its own (pre-138) path; no suite scenario, fuzz seed or replayed route has
  produced a frame where that wire is closer to the wheel than the controller's (test_invariants counts the clone's
  frames), so the branch is pinned here with a stub and not claimed reachable."""
  # the clone 1.0 deg from the wheel, the wire 3.0 deg from it: the wire goes to the clone's distance, the gain to the clone's
  assert _guard(3.0, 0.0, 1.0) == (0.5, 1.0, True)
  assert _guard(-3.0, 0.0, -1.0, gov=(20, 900, -30)) == (0.5, -1.0, True)
  # the clone on the other side of the wheel at the same distance: distance only, never across the wheel
  assert _guard(3.0, 0.0, -1.0) == (0.5, 1.0, True)
  # rounding toward the wheel: 1.04 deg -> 1.0, never 1.1
  g, w, b = _guard(3.0, 0.0, 1.04)
  assert w == 1.0 and b
  # the panda window from the angle sent last (30 units, +-5): the wire stops at its edge and the gain is lowered so
  # that gain x |wire - wheel| is not above the clone's
  g, w, b = _guard(3.0, 0.0, 1.0, gov=(5, 900, 30))
  assert w == 2.5 and b and g <= 0.5 * 1.0 / 2.5 + 1e-9 and g == math.floor(0.5 * 1.0 / 2.5 / 0.004 + 1e-6) * 0.004
  # a shifted frame before: the window is taken from the angle really sent (ws_prev), a rejected echo: from the reference
  assert _guard(3.0, 0.0, 1.0, gov=(5, 900, 30), ws_prev=2.0, wf_prev=True)[1] == 1.5
  assert _guard(3.0, 0.0, 1.0, gov=(5, 900, 30), ws_prev=2.0, wf_prev=True, rej=True)[1] == 2.5
  # the clone further from the wheel, or no hand: the wire is untouched (the gain cap alone applies in a hand frame)
  assert _guard(3.0, 0.0, 4.0) == (0.5, 3.0, True) and _guard(3.0, 0.0, 4.0, sh_gain=0.9) == (0.6, 3.0, False)
  assert _guard(3.0, 0.0, 1.0, hand=False) == (0.6, 3.0, False)
  # never more than the wire and gain it was given
  rng = np.random.default_rng(167)
  for _ in range(2000):
    wire, wheel, shw = rng.uniform(-8, 8), rng.uniform(-8, 8), rng.uniform(-8, 8)
    gain, shg = rng.uniform(0, 1), rng.uniform(0, 1)
    ref = int(round(wire * 10.0)) + int(rng.integers(-8, 9))
    g, w, _ = _guard(wire, wheel, shw, sh_gain=shg, gov=(int(rng.integers(1, 20)), 900, ref), gain=gain)
    assert g <= gain + 1e-9 and abs(w - wheel) <= abs(wire - wheel) + 1e-9 and (w - wheel) * (wire - wheel) >= 0.0
    assert g * abs(w - wheel) <= shg * abs(shw - wheel) + 0.004 * abs(w - wheel) + 1e-9 or g <= 1e-9 or abs(w - wheel) <= abs(shw - wheel) + 1e-9


class _YawSM(dict):
  def __init__(self, vals=(0.0, 0.0, 0.02), valid=True, alive=True, seen=True, age=0):
    super().__init__(liveLocationKalman=types.SimpleNamespace(
      angularVelocityCalibrated=types.SimpleNamespace(value=list(vals), valid=valid)))
    self.alive, self.seen = {'liveLocationKalman': alive}, {'liveLocationKalman': seen}
    self.frame, self.recv_frame = 1000, {'liveLocationKalman': 1000 - age}


def _yaw(sm):
  return cd.Controls._slip_yaw(types.SimpleNamespace(sm=sm))


def test_slip_yaw_reads_a_fresh_valid_yaw_rate_only():
  nan_off = lambda r: math.isnan(r[0]) and r[1] is False   # noqa: E731
  assert _yaw(_YawSM()) == (0.02, True)
  max_age = int(cd.RAIN_SLIP_YAW_MAX_AGE_S / cd.DT_CTRL + 1e-6)
  assert _yaw(_YawSM(age=max_age)) == (0.02, True)                 # at the age limit still used
  assert nan_off(_yaw(_YawSM(age=max_age + 1)))                    # stale
  assert nan_off(_yaw(_YawSM(alive=False))) and nan_off(_yaw(_YawSM(seen=False)))
  assert nan_off(_yaw(_YawSM(valid=False)))                        # locationd says the value is not valid
  assert nan_off(_yaw(_YawSM(vals=(0.0, 0.02))))                   # short vector
  r = _yaw(_YawSM(vals=(0.0, 0.0, math.nan)))
  assert math.isnan(r[0]) and r[1] is False                        # a non-finite rate is returned as not ok
  assert nan_off(_yaw(None)) and nan_off(_yaw(types.SimpleNamespace()))   # no SubMaster / a stand-in: off, no exception


# ---- C: switches no test flipped ---------------------------------------------------------------------------------------

def _learn(hod=0, act=False, n=3000, b=0.8):
  z = MdpsZeroFast()
  out = None
  for _ in range(n):
    out = z.update(b, 0.0, 0.0, 0.0, False, hod, 25.0, 0.0, 0.0, act, 13.0, 2.95)
  return out, z


def test_flip_mdps_zero_fast_hod_grip_gate():
  assert P.MDPS_ZERO_FAST_HOD_GRIP_GATE is True
  (c0, _, nb0), z0 = _learn(hod=0)
  assert z0.n == 3000 - P.MDPS_ZERO_FAST_QUIET_FRAMES + 1 and nb0 > 0 and c0 > 0.0
  for hod in (3, 4):                                             # a firm capacitive grip: not learned from
    out, z = _learn(hod=hod)
    assert z.n == 0 and out == (0.0, 0.0, 0)
  assert _learn(hod=2)[1].n == z0.n and _learn(hod=-1)[1].n == z0.n
  with cfg(MDPS_ZERO_FAST_HOD_GRIP_GATE=False):                  # kill: the HOD label is ignored
    for hod in (3, 4):
      out, z = _learn(hod=hod)
      assert z.n == z0.n and out == (c0, z0.b_hat, nb0)


def test_flip_mdps_zero_fast_act():
  assert P.MDPS_ZERO_FAST_ACT is True
  (c1, b1, _), z1 = _learn(act=True)
  assert z1.n_act == z1.n > P.MDPS_ZERO_FAST_ACT_W_N[1] and c1 == pytest.approx(0.8 + P.MDPS_ZERO_FAST_OFFSET_DEG, abs=P.MDPS_ZERO_FAST_BIN_DEG)
  (c0, b0, _), z0 = _learn(act=False)                           # no MDPS-active frame: the shrunk all-frame estimate
  assert z0.n_act == 0 and 0.0 < c0 < c1 and b0 == pytest.approx(b1)
  with cfg(MDPS_ZERO_FAST_ACT=False):                           # kill: all-frame only, whatever the MDPS state
    (ck, bk, _), zk = _learn(act=True)
    assert zk.n_act == 0 and (ck, bk) == (c0, b0)


def _carstate(msgs_per_frame):
  """the real hyundai CarState through the real parsers: per frame a list of (message, bus, values)"""
  ci = CarInterface(make_cp(), structs.CarParamsSP())
  pk = CANPacker('hyundai_canfd_generated')
  out = []
  for i, msgs in enumerate(msgs_per_frame):
    ret = ci.update([((i + 1) * 10_000_000, [pk.make_can_msg(name, bus, vals) for name, bus, vals in msgs])])
    out.append(ret[0] if isinstance(ret, tuple) else ret)
  return out, ci.CS


def test_flip_blinkers_alt_state():
  assert P.BLINKERS_ALT_STATE is True
  def blink(state):
    cs = _carstate([[("BLINKERS_ALT", 1, {"BLINKER_STATE": state})]] * 3)[0][-1]
    return bool(cs.leftBlinker), bool(cs.rightBlinker)
  # one state, not two lamp bits: 1-3 left, 4-6 right (Phase 80a)
  assert [blink(k) for k in range(7)] == [(False, False)] + [(True, False)] * 3 + [(False, True)] * 3
  with cfg(BLINKERS_ALT_STATE=False):
    # kill = the lamp-bit reading with its hold: state 5 (right, after 4 s) reads as left + right, state 2 as nothing
    assert blink(5) == (True, True) and blink(2) == (False, False) and blink(0) == (False, False)


def test_flip_cruise_avail_drop_log(monkeypatch):
  assert P.CRUISE_AVAIL_DROP_LOG is True
  lines = []
  monkeypatch.setattr(csmod.carlog, "warning", lambda s: lines.append(s))
  seq = [[("SCC_CONTROL", 2, {"MainMode_ACC": on})] for on in [1] * 5 + [0] * 5 + [1] * 5]   # (camera SCC: bus 2)
  on_out, cs = _carstate(seq)
  avail = [bool(o.cruiseState.available) for o in on_out]
  assert avail == [False] + [True] * 4 + [False] * 5 + [True] * 5   # the scenario has the falling edge and the return
  assert sum("cruise available fell" in x for x in lines) == 1 and sum("cruise available back after 5 frames" in x for x in lines) == 1
  assert cs.cruise_avail_prev is True
  n = len(lines)
  with cfg(CRUISE_AVAIL_DROP_LOG=False):                         # kill: nothing logged, nothing tracked, same CarState
    off_out, cs = _carstate(seq)
  assert len(lines) == n and cs.cruise_avail_prev is None
  assert [o.to_dict() if hasattr(o, "to_dict") else repr(o) for o in off_out] == [o.to_dict() if hasattr(o, "to_dict") else repr(o) for o in on_out]


def _hlg(pressed, n=50):
  """lines faded, a hand against op's side of the wheel: (bound on, allowed gap) on every frame"""
  s = types.SimpleNamespace(desired_curvature=2e-3, curvature=0.0, _hlg_cap=None, _hlg_on=False, _hlg_low=10 ** 6, _hlg_quiet=0,
                            VM=types.SimpleNamespace(calc_curvature=lambda a, v, r: 1e-4 * math.degrees(a)))
  s._hand_lane_gap_reset = lambda: cd.Controls._hand_lane_gap_reset(s)
  cs = types.SimpleNamespace(steeringTorque=cd.HAND_LANE_GAP_TQ + 50.0, vEgo=cd.HAND_LANE_GAP_MIN_MS + 5.0)
  out = []
  for _ in range(n):
    over = cd.Controls._hand_lane_gap(s, cs, cd.HAND_LANE_GAP_LM - 0.05, cd.HAND_ON, pressed)
    out.append((s._hlg_on, over))
  return out


def test_flip_hand_lane_gap_press():
  assert cd.HAND_LANE_GAP_PRESS is False
  band = _hlg(pressed=False)
  assert band[-1][0] and band[-1][1] > 0.0 and all(on for on, _ in band)   # the hand band: the gap is bounded
  # shipped: a press neither starts nor keeps it - on no frame (a start that the next frame undoes would show here)
  assert _hlg(pressed=True) == [(False, 0.0)] * len(band)
  keep = cd.HAND_LANE_GAP_PRESS
  try:
    cd.HAND_LANE_GAP_PRESS = True                                # flipped: a press is treated as the hand band
    assert _hlg(pressed=True) == band
    assert _hlg(pressed=False) == band
  finally:
    cd.HAND_LANE_GAP_PRESS = keep


def test_lane_center_hand_reference():
  # (its switch LANE_CENTER_I_HAND_HEAD, whose kill was inert, was removed in Phase 170; the reference ships as before)
  assert not hasattr(cd, "LANE_CENTER_I_HAND_HEAD")
  s = types.SimpleNamespace(_lc_wa=0.0, _lcb_ih=0.25e-4, _lcb_hq=0)
  upd = cd._update_lane_integrals(s, 1e-4, False, 1.0, 0.0, 0.3, True, 0.0)
  ih, out = s._lcb_ih, cd._lcb_bias(s, upd)
  # the hand reference integral runs beside the learned one and, with a hand just on (hq 0), IS the output
  assert upd > 1e-4 and 0.25e-4 < ih < upd and out == ih
  s._lcb_hq = 10 ** 6
  assert cd._lcb_bias(s, upd) == upd                             # no hand: the learned integral


def _turn_exit_run(flag):
  keep, lw, ki, el = cd.TURN_EXIT_SOFT_EXEMPT, cd.LANE_CENTER_WEIGHT, cd.LANE_CENTER_KI, cd.ENTRY_LEAD_S
  cd.TURN_EXIT_SOFT_EXEMPT, cd.LANE_CENTER_WEIGHT, cd.LANE_CENTER_KI, cd.ENTRY_LEAD_S = flag, 0.0, 0.0, 0.0
  try:
    s = mk_controls()
    cd_run(s, 200, mk_model())
    for _ in range(100):
      s._turn_exit_update(0.03, 0.03)                             # the car made a turn
    s.desired_curvature = 4.0 * K
    out, blend = [], 0
    for _ in range(40):                                           # unwinding; one line weak (no dropout latch)
      out.append(cd_run(s, 1, mk_lanes(0.2 * K, 0.2, 0.9))[0])
      blend += bool(s.steer_flags & cd.STEER_FLAG_CONF_BLEND)
    return out, s.lane_dropout, blend
  finally:
    cd.TURN_EXIT_SOFT_EXEMPT, cd.LANE_CENTER_WEIGHT, cd.LANE_CENTER_KI, cd.ENTRY_LEAD_S = keep, lw, ki, el


def test_flip_turn_exit_soft_exempt():
  assert cd.TURN_EXIT_SOFT_EXEMPT is True
  on, d_on, blend_on = _turn_exit_run(True)
  off, d_off, blend_off = _turn_exit_run(False)
  assert not d_on and not d_off
  # both read sites: the low-confidence blend acts on every frame with the exemption off and on none with it on ...
  assert blend_on == 0 and blend_off == len(off)
  # ... and shipped, unwinding out of a turn is neither frozen by that blend nor rate-capped by Phase 41, so the
  # command comes back toward straight sooner than with the exemption off - never the other way round
  assert all(a <= b + 1e-12 for a, b in zip(on, off, strict=True)) and on[10] < off[10] - 1e-5
  assert on[-1] < 4.0 * K and off[-1] < 4.0 * K


# ---- D: the HOD label changes the output at two documented sites only --------------------------------------------------

# controller state the HOD label may reach: the Phase 148 / 150 / 152 freeze (onset stretched at HOD 0), the rain wire
# filter (HOD 1-4 counts as a hand for the slew's unwind exemption) and what carries their message gain / bus angle on
# (the gain really sent, the zero-offset shift, which runs after both, the Phase 162 step's record of the angle and gain
# it sent: cc_wire_last_c / cc_bus_last_c / cc_gain_cap, and the Phase 172 last bus step: txl_). Everything else must be
# HOD-blind.
HOD_STATE_ALLOWED = ("hcf_", "rpf_", "mzc_", "aci_gain_wire", "rain_lim_", "cc_wire_last_c", "cc_bus_last_c", "cc_gain_cap",
                     "txl_", "ay_msg_last",   # (ay_msg_last: Phase 176's record of the message gain sent)
                     "la_bus_last_c",         # (Phase 183: the avoidance add's record of the bus angle sent)
                     "pcr_last",              # (Phase 184: the climb-back lift's record of the message gain sent)
                     "pto_",                  # (Phase 182: its record of the bus angle sent and its own climb back)
                     "hcc_")                  # (Phase 204: the count-form instance of the freeze - the same site, its own registers)


def _hod_run(sc, hod, wiper=True, state=False, sites=False):
  """the scenario with the HOD label per frame. sites: CarState stays HOD-blind (-1) and the label goes to the two
  documented sites only (_XCC) - the run the real one has to equal."""
  s = Sim()
  s.cc.__class__ = _XCC
  rows, st = [], []
  try:
    for k in range(len(sc['lat'])):
      _X[0] = {"hod_state": -1 if sites else int(hod[k])}
      _SITE[0] = int(hod[k]) if sites else None
      w = int(sc['wm'][k]) if wiper else 0
      s.step(v=sc['v'] * KPH, tq=float(sc['tq'][k]), wheel=float(sc['wheel'][k]), cmd=float(sc['cmd'][k]),
             lat_active=bool(sc['lat'][k]), cruise_enabled=True, lane_prob_min=1.0, wiper=w > 0, wiper_mode=w)
      rows.append(_row(s))
      if state:
        st.append({a: x for a, x in s.cc.__dict__.items() if x is None or isinstance(x, (bool, int, float, str, tuple))})
  finally:
    _X[0] = _SITE[0] = None
  return (rows, st) if state else rows


def _hod_track(seed, n, values):
  """the label per frame: every value of `values` again and again (shuffled rounds, 20-80 frames each)"""
  rng = np.random.default_rng(seed)
  hod = np.full(n, -1)
  k = 0
  while k < n:
    for v in rng.permutation(values):
      ln = int(rng.integers(20, 80))
      hod[k:k + ln] = int(v)
      k += ln
  return hod


def _ne(x, y):
  return x != y and not (x != x and y != y)                      # (two NaN are the same value)


def _hod_first_diff(a, b):
  """the first frame and names where two state runs differ: message row or any plain controller state (None: equal)"""
  for k, (ra, rb, sa, sb) in enumerate(zip(a[0], b[0], a[1], b[1], strict=True)):
    names = sorted(n for n in set(sa) | set(sb) if n not in sa or n not in sb or _ne(sa[n], sb[n]))
    if ra != rb or names:
      return k, ra, rb, names[:8]
  return None


@pytest.mark.usefixtures("before_phase220")
@pytest.mark.usefixtures("before_phase217")   # (Phase 217, later: the press floor held off - the controller's whole state against a build without the floor's registers)
def test_hod_label_reaches_only_the_two_documented_sites():
  sc = scen(25, n=1500)
  n = len(sc['lat'])
  none = np.full(n, -1)
  ref = _hod_run(sc, none, state=True)
  # the allow-list, exactly: with the label on CarState the message and the whole controller state are, on every frame,
  # those of a HOD-blind CarState whose two documented sites alone are handed the label. Any other read of the label
  # (more gain, another wire, a latch) breaks this on the first frame it acts. All six label values, changing.
  mixed = _hod_track(167, n, [-1, 0, 1, 2, 3, 4])
  on_rain = sc['lat'] & (sc['wm'] > 0)
  assert all(int(((mixed == v) & on_rain).sum()) >= 100 for v in range(-1, 5))
  real = _hod_run(sc, mixed, state=True)
  assert _hod_first_diff(real, _hod_run(sc, mixed, state=True, sites=True)) is None
  assert real[0] != ref[0]
  # ... and both sites are live in this scenario (shipped configuration, rain over most of it): the label changes
  # messages, through that site's state, and no state outside the freeze's, the rain filter's and their carriers
  for hod, site in ((0, "hcf_"), (3, "rpf_")):
    real = _hod_run(sc, np.full(n, hod), state=True)
    diff = sorted({a for x, y in zip(real[1], ref[1], strict=True) for a in x if _ne(x[a], y.get(a))})
    changed = sum(r != q for r, q in zip(real[0], ref[0], strict=True))
    assert all(a.startswith(HOD_STATE_ALLOWED) for a in diff), (hod, diff)
    assert any(a.startswith(site) for a in diff) and changed > 0, (hod, diff, changed)
  # site 1 (the freeze onset) reads HOD 0 only, site 2 (the rain slew's hand flag) HOD 1-4 only, in rain only
  assert _hod_run(sc, _hod_track(25, n, [-1, 1, 2, 3, 4]), wiper=False) == _hod_run(sc, none, wiper=False)
  with cfg(HOLD_CLIMB_FREEZE=False):
    assert _hod_run(sc, _hod_track(25, n, [-1, 0]), wiper=True) == _hod_run(sc, none, wiper=True)
