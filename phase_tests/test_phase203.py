"""Phase 203: no pull away from the request under a hand (values.py PULL_AWAY_CUT, carcontroller.py _pull_away_cut).

Drive f4 (12-22), 648.2 - 649.1 s of the archive: the driver swerved and unwound the wheel fast. The anchor hold ended at
the torque zero crossing of the reversal, the internal request was left stale, and after the wheel-outrun passive the
governor headed for it: the bus angle went +8.0 -> +14.2 deg while the wheel went +7.8 -> -1.1 and the upper request stood
at -13 .. -16, with the gain re-ramping to 0.156 - gain x (bus - wheel) 2.36 deg against the driver's motion and against
the car's own request. Under the press that followed, the request was anchored on the wheel while the bus angle needed 60
frames to come back to it.

The step is the last step on the message and touches the message gain only (after it stands only the count-form freeze
cap of Phase 204, one more min on the same gain). Pinned here: the shipped values; where the
step stands in the chain, what it reads and what it writes; the 648 s event and the let-go in a curve of 977 s of that
drive with their logged numbers (the gains the whole controller sent on the replayed drive); the two tests by brute force
over counts and float forms (the request a degree or more across the wheel); arming (a press flag or a wheel-outrun
passive frame, never the geometry alone); the hand (a hand frame of the chain's own test now or within the bridge: past
the bridge nothing is cut) and what the step does without a press on the frame, where a hand frame by the raw torque may
be a freed wheel ringing: test (B) in the anchor's hold only where the upper request is not on the bus angle's side of
the wheel; the way back after a cut - one rule, with no test of a hand, a flag or a side: the gain rises so that gain x
(the 0.1 deg counts the angle sent stands from the farther angle frame) grows by PULL_AWAY_CUT_FORCE_STEP_C a frame at
most through the gain's rise, and the gain itself by PULL_AWAY_CUT_GAIN_STEP, never above the chain's gain, and never
slower than the chain's own rise cap where the angle sent pulls toward the request (the request on its side of the wheel
in both angle frames and the angle not a degree or more beyond it) - on every other frame, the pull-away geometry still there after the arming or the bridge ran out
among them, the force step alone (0.2 gain x deg a frame with the angle 15 - 20 deg from the wheel); rain: the step
starts no cut (the chain's message on every frame of a press and a reversal), a way back that is on when rain begins
ends at the rain rise cap - under a press flag that flickers, on a
slow reversal with a hand frame only now and then (through the whole controller), past the bridge; the let-goes of a
wheel held tighter and looser than the request through the whole controller, with ringing and with quiet torque; the
geometry of 248.40 s of that
drive (the request 0.4 deg across the wheel) left as is; the frames of 434 s (a reversal with the torque under 120 Nm
for longer than the bridge: not covered) and of 1188 s of that drive; the two angle steps standing beyond the
wheel on their own; the floor of the way back toward the request, the 37a rise cap of the
speed (dry, rain beginning); the kill and the Phase 145 clones; and drives through the whole controller, two controllers frame by
frame on the same wheel with the switch on and off - presses, swerves with a fast reversal, let-goes in curves, road
shocks with and without a press before them, a request that jumps across a standing wheel, the avoidance share and the
pre-turn removal on the bus, rain, blinkers, rejected echoes, passive frames, frames without STEERING_ANGLE_2: every
message but the gain is the same, the gain is never above the other controller's, every state of the chain is the same
on every frame, the gain goes to 0 exactly on the armed frames of the two tests with a hand and comes back only by the
way back that follows them, on whose frames the gain's rise never adds more to gain x distance than the force step - or,
toward the request only, what the rise cap gives - in rain no frame is cut, and a drive without a press flag, driver_pressed or a wheel-outrun passive frame sends the same message on
every frame."""
import ast
import hashlib
import inspect
import math
import random
import re
import textwrap
from collections import deque

import numpy as np
import pytest

import opendbc.car.hyundai.carcontroller as ccmod
from opendbc.car.hyundai.values import CarControllerParams as P
from opendbc.car.lateral import get_max_angle_delta_vm
from phase_tests.harness import Sim

KPH = 1 / 3.6
C = ccmod.CarController
PAC = ccmod._P203_PAC             # the step's own state
SWITCHES = ("PULL_AWAY_CUT", "PULL_AWAY_CUT_DEG_C", "PULL_AWAY_CUT_ARM_FRAMES", "PULL_AWAY_CUT_BRIDGE_FRAMES", "PULL_AWAY_CUT_FORCE_STEP_C",
            "PULL_AWAY_CUT_GAIN_STEP")
ARM = 200
BRIDGE = 20
STEP = 2.0                        # PULL_AWAY_CUT_FORCE_STEP_C: gain x 0.1 deg counts a frame
GAIN = 0.12                       # PULL_AWAY_CUT_GAIN_STEP: the gain itself a frame


@pytest.fixture(autouse=True)
def _restore():
  saved = {k: getattr(P, k) for k in SWITCHES}
  yield
  for k, v in saved.items():
    setattr(P, k, v)


def test_shipped_values():
  assert P.PULL_AWAY_CUT is True and P.PULL_AWAY_CUT_DEG_C == 10 and P.PULL_AWAY_CUT_ARM_FRAMES == ARM
  assert P.PULL_AWAY_CUT_BRIDGE_FRAMES == BRIDGE and P.PULL_AWAY_CUT_FORCE_STEP_C == STEP
  assert P.PULL_AWAY_CUT_GAIN_STEP == GAIN == P.MATCH_HANDOVER_RATE      # (the chain's own rate at a let-go handover)
  assert not hasattr(P, "PULL_AWAY_CUT_PAST_BRIDGE")       # (past the bridge nothing is cut: there is no such switch)
  assert PAC == {"pac_age", "pac_hand", "pac_cap", "pac_cut"}
  # the log bit: free in carStateSP.mdpsZeroFlags (a UInt8)
  bits = [ccmod.MZF_ACTIVE, ccmod.MZF_HAND, ccmod.MZF_PRETURN, ccmod.MZF_AVOID, ccmod.MZF_PULL]
  assert ccmod.MZF_PULL == 1 << 4 and len(set(bits)) == 5 and all(0 < b < 256 for b in bits)
  # the hand tests and the press thresholds are not this phase's
  assert (P.LANE_AVOID_OFF_WIRE_HARD_NM, P.FAST_RETURN_NM, P.ACIGAIN_PRESS_RAW_NM, P.FAST_RETURN_TOP_NM) == (115.0, 120.0, 350.0, 280.0)
  # the rise cap the climb back reads
  assert (P.ACIGAIN_RATE_UP_CAP_SPEEDS_KPH, P.ACIGAIN_RATE_UP_CAP_V, P.ACIGAIN_RATE_UP_CAP_RAIN_V) == ([60.0, 100.0], [0.04, 0.012], [0.02, 0.008])


# ====================================================================== where the step stands, what it reads and writes
def _self_names(fn):
  """(the attributes of self a method reads or writes, the ones it assigns)"""
  tree = ast.parse(textwrap.dedent(inspect.getsource(fn)))
  seen, written = set(), set()
  for node in ast.walk(tree):
    if isinstance(node, ast.Attribute) and isinstance(node.value, ast.Name) and node.value.id == "self":
      seen.add(node.attr)
      if isinstance(node.ctx, ast.Store):
        written.add(node.attr)
    if (isinstance(node, ast.Call) and isinstance(node.func, ast.Name) and node.func.id in ("getattr", "setattr")
        and node.args and isinstance(node.args[0], ast.Name) and node.args[0].id == "self"):
      seen.add(node.args[1].value)
      if node.func.id == "setattr":
        written.add(node.args[1].value)
  return seen, written


def test_the_step_reads_no_hands_on_signal_and_writes_only_its_own_state():
  assert list(inspect.signature(C._pull_away_cut).parameters) == ["self", "gain_tx", "bus_tx", "b0", "req", "wheel", "s2", "anchored", "grip",
                                                                  "hand", "active", "v_ego"]
  seen, written = _self_names(C._pull_away_cut)
  assert written == PAC
  assert seen == PAC | {"p145_kind", "wheel_outrun_passive", "rain_w", "rain_lim_rate"}
  # ... and nothing else in the controller reads that state but the log bit (and the clone comparison, by its name set)
  src = inspect.getsource(ccmod)
  own = inspect.getsource(C._pull_away_cut)
  rest = src.replace(own, "")
  assert [m for m in re.findall(r"pac_(?:age|hand|cap|cut)", rest)] == ["pac_age", "pac_hand", "pac_cap", "pac_cut", "pac_cut", "pac_cut"]
  assert "'pac_age', 'pac_hand', 'pac_cap', 'pac_cut'" in rest
  assert "getattr(self, 'pac_cut', False)" in inspect.getsource(C.mdps_zero_flags.fget)
  assert "pac_" not in inspect.getsource(C.__init__)        # with the kill the controller has none of it
  # the hand it is given is the chain's own hand frame (EPS flag, driver_pressed, raw |torque| >= FAST_RETURN_NM: every
  # strict frame), the grip the two flags; the step itself reads no torque and no hands-on-detection value
  frame = inspect.getsource(C.create_canfd_msgs)
  assert "_hand_any = fr_grip or _tqa >= CarControllerParams.FAST_RETURN_NM" in frame
  assert re.search(r"self\._pull_away_cut\(gain_tx, bus_tx, _pac_b0, op_curv_safe, steer_angle_safe, _mz_s2, heavy_grip_anchor, "
                   r"fr_grip,\s+_hand_any, ", frame)
  assert not re.search(r"hod|torque|_tqa", own.split('"""')[2], re.I)


def test_the_step_is_the_last_thing_on_the_message_and_changes_the_gain_only():
  src = inspect.getsource(C.create_canfd_msgs)
  assert src.count("self._pull_away_cut(") == 1
  at = src.index("self._pull_away_cut(")
  # written as the two steps before it, a pair of gain and angle: the angle it gives is the one it was given - every return
  # of the step hands back the name bus_tx, which the step never assigns
  assert src[:at].rstrip().endswith("gain_tx, bus_tx =")
  body = ast.parse(textwrap.dedent(inspect.getsource(C._pull_away_cut)))
  rets = [n for n in ast.walk(body) if isinstance(n, ast.Return)]
  assert len(rets) == 3 and all(isinstance(r.value, ast.Tuple) and len(r.value.elts) == 2 and isinstance(r.value.elts[1], ast.Name)
                                and r.value.elts[1].id == "bus_tx" for r in rets)
  assert not [n for n in ast.walk(body) if isinstance(n, ast.Name) and n.id == "bus_tx" and isinstance(n.ctx, ast.Store)]
  assert src.index("self._lane_avoid_bus(") < src.index("self._tx_envelope_passive(") < src.index("self._preturn_off_wire(") < at
  # the chain's own angle is read before the two angle steps
  assert src.index("_pac_b0 = bus_tx") < src.index("self._lane_avoid_bus(")
  # between the step and the packer the angle and the gain are set by Phase 204's cap and by Phase 217's press floor
  # (values.py PRESS_FLOOR, its own bounds in test_phase217.py), Phase 221's step (its bounds in test_phase221.py) and Phase 263's (test_phase263.py) only: Phase 204's cap (values.py
  # HOLD_CLIMB_COUNTS, later in the same build), one more min on it - the gain goes down to that cap where it is above it,
  # so the message is at most what this step gave
  tail = src[at:src.index("create_steering_messages(", at)]
  sets = [m.group(0) for m in re.finditer(r"[^\n]*\b(gain_tx|bus_tx)\s*(,[^=\n]*)?=[^=][^\n]*", tail.split("\n", 3)[3])]
  assert [x.strip() for x in sets] == ["gain_tx, self.hcc_bound = self.hcc_cap, True", 'gain_tx, bus_tx, wire_active = self._press_floor(', 'gain_tx, bus_tx = self._avoid_first_off_wire(',
                                       'gain_tx, bus_tx = self._hand_lane_gap_wire(',
                                       # (Phase 325, later: the gain first after a let-go, its bounds in test_phase325.py)
                                       'gain_tx, bus_tx = self._letgo_hold_first(',
                                       # (Phase 319, later: one more min on the gain, its bounds in test_phase319.py)
                                       'gain_tx = self._grab_gain_fall(gain_tx, bus_tx, _af_act, _ggf_yield, steer_torque_safe, steer_angle_safe, _mz_s2,',
                                       # (Phase 327, later: the output check's passive frame - gain 0 at the wheel angle; test_phase327.py)
                                       '_oc_wire, gain_tx, bus_tx = False, 0.0, meas_angle_for_panda']
  assert re.search(r"and gain_tx is not None and gain_tx > self\.hcc_cap \+ 1e-9\):\n\s+gain_tx, self\.hcc_bound = self\.hcc_cap, True", tail)
  assert "apply_angle=bus_tx" in src[at:] and "effective_aci_gain=gain_tx" in src[at:]


# ====================================================================== the step on its own
def _sas(c):
  """steeringAngleDeg of a 0.1 deg count as carState carries it: a float32 of count x 0.1"""
  return float(np.float32(c * 0.1))


def _s2(c):
  """STEERING_ANGLE_2 of a count as the CAN parser gives it: count x 0.1"""
  return c * 0.1


def _gain(o, g, n, *rest):
  """the step with its own arguments: the gain it gives (the bus angle comes back as the object it was given)"""
  g_out, n_out = C._pull_away_cut(o, g, n, *rest)
  assert n_out is n
  return g_out


class _Unit:
  """what the step reads of the controller besides its arguments"""
  def __init__(self, rain_w=0.0, rain_lim_rate=None, kind=None):
    self.p145_kind, self.rain_w, self.rain_lim_rate, self.wheel_outrun_passive = kind, rain_w, rain_lim_rate, False


def _step(o, g, n, b0, req, w, s, hga=False, grip=False, act=True, v_kph=50.0, out=False, hand=True):
  """one frame of the step, the angles as 0.1 deg counts (n: the angle sent, b0: the chain's own before the two angle steps,
  w / s: steeringAngleDeg / STEERING_ANGLE_2, s None: none), req in deg; out: this frame is a wheel-outrun passive frame;
  grip: the EPS press flag or driver_pressed; hand: a hand frame of the chain's test (grip, or raw torque at 120 Nm or
  more - which does not arm: where a test here says nothing, every frame has such a hand)"""
  o.wheel_outrun_passive = bool(out)
  return _gain(o, g, n / 10.0, b0 / 10.0, req, _sas(w), None if s is None else _s2(s), hga, grip, bool(hand or grip), act, v_kph * KPH)


def _far(n, b, w, s):
  """both angles 1 deg or more (10 counts) from the wheel, on one side of it, in both angle frames"""
  d = (n - w, n - s, b - w, b - s)
  return all(x >= 10 for x in d) or all(x <= -10 for x in d)


def _expect(n, b, w, s, req, hga, grip=True, here=True):
  """the two tests in counts: (A) the request (as a 0.1 deg count) 10 counts or more on the other side of the wheel in
  both frames; (B) the request anchored, with a hand (here: a hand frame now or within the bridge) - under a press (grip)
  wherever the request is, in the hold after it where the request is not on the bus angle's side of the wheel in either
  frame. A request that is no number: only (B) under a press"""
  if not _far(n, b, w, s):
    return False
  side, r = (1 if n > w else -1), (int(round(req * 10.0)) if np.isfinite(req) else None)
  if hga:
    return bool(grip) or bool(here and r is not None and side * (r - w) <= 0 and side * (r - s) <= 0)
  return r is not None and side * (w - r) >= 10 and side * (s - r) >= 10


def _dist(n, w, s):
  """what the wheel feels is the gain times this: the farther of the two angle frames, 0.1 deg counts, a count at least"""
  return max(abs(n - w), abs(n - (w if s is None else s)), 1)


def _toward(n, w, s, req):
  """the angle sent pulls toward the request: the upper request (as a 0.1 deg count) on the angle's side of the wheel in
  both angle frames, and the angle sent less than 10 counts (a degree) beyond the request"""
  s = w if s is None else s
  if not np.isfinite(req):
    return False
  r = int(round(req * 10.0))
  return (n - w) * (r - w) > 0 and (n - s) * (r - s) > 0 and (n - r) * (1 if n > w else -1) < 10


def _back(cap, dist, up, chain, wet=False, toward=True):
  """the way back in one frame: the cap rises by the largest step on the 0.004 grid that adds the force step to gain x
  dist at most and is the gain step at most; toward the request (and not on a frame of the two tests' geometry) by the
  chain's own rise cap at least, on every other frame by one grid step at least; a way back still on when rain begins:
  the rain rise cap at most; never above the chain's gain"""
  rise = max(up if toward else 0.004, min(P.PULL_AWAY_CUT_GAIN_STEP, P.PULL_AWAY_CUT_FORCE_STEP_C / dist))
  if wet:
    rise = min(rise, up)
  return min(chain, min(1.0, math.floor((cap + rise) / 0.004 + 1e-6) * 0.004))


def _climb(n, dist, up, chain):
  """the gains of n frames of the way back after a frame at gain 0, the angle sent standing dist counts from the wheel"""
  out, cap = [], 0.0
  for _ in range(n):
    g = chain if cap is None else _back(cap, dist, up, chain)
    cap = None if g >= chain - 1e-6 else g
    out.append(g)
  return out


def _cols(F):
  return {k: ([int(c) for c in v] if k in ("act", "hga", "grip", "out") else [int(x) for x in v.split()]) for k, v in F.items()}


# Drive f4, index 64096 - 64197 (648.13 - 649.16 s, 49 km/h), frame by frame as the whole controller ran it on the replayed
# drive: act = an active frame, g = the message gain without the step and on = with it (0.004 steps), bus = the angle sent
# (0.1 deg; the two angle steps had nothing on it: the chain's own angle is the same), req = the upper request (0.01 deg),
# sas / s2 = steeringAngleDeg / STEERING_ANGLE_2 (0.1 deg), hga = heavy_grip_anchor (its hold included), grip = the EPS
# press flag or driver_pressed, out = a wheel-outrun passive frame, tq = the raw column torque (Nm).
F4_648 = dict(
  act="111110000000000000011111111111111111111111111111111111111111111111111111111111111111111111111111111111",
  g=("17 18 19 20 21 0 0 0 0 0 0 0 0 0 0 0 0 0 0 3 6 9 12 15 18 21 24 27 30 33 36 39 38 38 38 38 38 33 30 30 14 14 14 14 14 14 14 14 14 14 14 14 "
     "14 14 14 14 14 14 14 14 13 13 13 13 13 13 13 13 13 13 13 13 13 13 13 13 12 12 12 12 12 12 12 12 12 12 12 12 12 12 11 11 11 11 11 11 11 11 11 "
     "11 11 11"),
  on=("17 18 19 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 3 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 "
      "0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 11 11 11 11 11 11"),
  bus=("218 214 210 206 202 166 166 158 149 133 133 126 113 113 98 93 87 81 76 80 84 88 92 96 100 104 108 112 116 120 124 128 132 136 140 142 140 "
       "139 135 131 127 123 119 115 111 107 103 99 95 91 87 83 79 75 71 66 61 56 51 46 41 36 31 26 21 16 11 6 1 -4 -9 -14 -19 -24 -29 -34 -39 -44 "
       "-49 -54 -59 -64 -69 -74 -79 -84 -89 -94 -99 -104 -109 -114 -119 -124 -129 -134 -139 -144 -149 -153 -155 -155"),
  req=("-1281 -1281 -1281 -1357 -1418 -1417 -1417 -1447 -1477 -1506 -1537 -1567 -1597 -1627 -1657 -1686 -1712 -1635 -1558 -1482 -1413 -1414 -1336 "
       "-1305 -1310 -1310 -1340 -1370 -1402 -1403 -1403 -1403 -1433 -1464 -1493 -1523 -1553 -1583 -1613 -1689 -1727 -1754 -1754 -1759 -1759 -1759 "
       "-1835 -1848 -1848 -1852 -1853 -1867 -1867 -1871 -1871 -1872 -1798 -1725 -1655 -1648 -1649 -1576 -1504 -1433 -1410 -1410 -1357 -1358 -1361 "
       "-1361 -1361 -1354 -1354 -1356 -1356 -1356 -1349 -1350 -1352 -1352 -1353 -1286 -1256 -1262 -1262 -1263 -1200 -1200 -1209 -1210 -1210 -1191 "
       "-1191 -1196 -1197 -1197 -1143 -1144 -1147 -1148 -1149 -1088"),
  sas=("216 211 204 196 187 178 169 160 152 144 136 129 123 117 105 100 94 89 84 78 73 68 62 57 50 44 38 32 26 19 14 8 4 -2 -7 -11 -15 -20 -30 -35 "
       "-35 -39 -43 -54 -54 -59 -63 -68 -78 -83 -83 -88 -94 -103 -103 -108 -113 -122 -126 -126 -131 -135 -139 -146 -146 -148 -151 -153 -156 -156 "
       "-157 -157 -157 -157 -157 -157 -157 -157 -157 -157 -157 -157 -157 -157 -157 -157 -157 -157 -157 -157 -156 -155 -155 -154 -154 -153 -153 -153 "
       "-153 -154 -155 -155"),
  s2=("207 202 197 191 183 166 166 158 149 133 133 126 113 113 98 93 87 81 76 72 68 62 57 53 47 36 30 25 19 14 14 5 1 -2 -6 -9 -13 -17 -20 -25 -30 "
      "-35 -40 -45 -50 -55 -61 -66 -72 -77 -83 -88 -93 -98 -102 -107 -111 -116 -120 -124 -128 -132 -136 -140 -143 -146 -148 -150 -151 -152 -152 "
      "-152 -152 -152 -152 -152 -152 -152 -151 -151 -151 -151 -151 -151 -151 -151 -151 -150 -150 -150 -150 -150 -149 -148 -147 -147 -147 -147 -147 "
      "-147 -147 -148"),
  hga="111111000000000000000000000000000000001111111111111111111111111111111111111111111111111111111111111111",
  grip="111100000000000000000000000000000000001111111111111111111111111111111111111111111111111111111111111111",
  out="000001111111111111100000000000000000000000000000000000000000000000000000000000000000000000000000000000",
  tq=("269 204 121 88 49 -8 -8 -34 -34 -9 -9 -13 29 29 -18 134 165 44 -3 106 88 -51 -36 -27 -79 -133 -109 -143 -198 -205 -205 -270 -318 -363 -382 "
      "-418 -448 -492 -582 -610 -588 -552 -548 -559 -555 -546 -509 -482 -469 -474 -490 -487 -495 -484 -505 -512 -510 -514 -527 -540 -533 -538 -534 "
      "-538 -526 -501 -490 -470 -492 -489 -483 -483 -482 -483 -477 -480 -479 -487 -498 -497 -499 -495 -502 -495 -464 -429 -463 -480 -455 -414 -389 "
      "-397 -407 -421 -413 -397 -404 -426 -440 -459 -465 -470"),
)
F4_977 = dict(
  act="111000000000000000000000000000011111111111111111111111111111111111111111111111111111111111111111111111111111111111111111111111111111",
  g=("2 3 4 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 3 6 9 12 15 18 21 24 27 30 33 36 39 42 45 48 51 54 57 60 63 66 69 72 75 78 81 "
     "84 87 90 93 96 99 102 105 108 111 114 117 120 121 122 123 124 125 126 127 128 129 130 131 132 133 134 135 136 137 138 139 140 141 142 143 "
     "144 145 146 147 148 149 150 151 152 153 154 155 156 157 158 159 160 161 162 163 164 165 166 167 168 169 170 171 172 173 174 175 176 177 178 "
     "179 180 181"),
  bus=("99 100 99 88 84 81 77 73 70 66 63 59 55 49 49 46 38 35 35 31 26 19 15 11 8 6 3 2 0 -1 -2 -1 0 1 2 3 4 5 6 7 8 9 10 11 12 13 14 15 16 16 17 "
       "18 19 20 21 22 23 24 25 26 27 28 29 30 31 32 33 34 35 36 37 38 39 40 41 42 43 44 45 46 47 48 49 50 51 52 53 54 55 56 57 58 59 60 61 62 63 64 "
       "65 66 67 68 69 70 71 72 73 74 75 76 77 78 79 80 81 82 83 84 85 85 84 83 82 81 80 80 79 78 77 76 76 76"),
  req=("784 784 784 785 787 787 786 785 782 782 781 778 777 768 767 767 764 763 740 732 732 720 720 697 697 697 687 686 671 670 670 659 659 660 659 "
       "652 651 651 674 681 680 679 678 701 721 720 719 719 742 765 774 774 775 789 787 787 788 789 798 807 810 819 830 841 852 856 866 879 891 900 "
       "897 901 915 929 938 935 939 956 973 991 998 1006 1000 997 995 987 987 977 972 969 962 961 949 945 944 937 937 935 934 935 930 931 932 932 "
       "927 927 913 914 914 908 908 909 896 896 891 891 878 864 858 849 849 835 822 812 808 807 794 781 774 770 770 771"),
  sas=("105 103 98 94 91 88 84 80 76 73 69 65 62 58 54 50 46 41 36 31 27 23 19 15 12 9 7 6 4 3 2 1 0 -1 -2 -2 -2 -2 -2 -2 -2 -2 -2 -2 -2 -2 -2 -2 -2 "
       "-2 -1 -1 0 0 0 0 0 0 0 0 1 1 1 1 2 2 2 2 2 3 3 4 4 5 6 6 7 8 8 9 10 11 12 13 14 15 15 16 17 17 18 19 19 20 21 22 22 23 24 25 26 27 27 29 29 "
       "31 31 31 32 32 33 33 33 35 35 38 38 39 40 42 44 44 45 47 47 50 50 52 52 55 56 56"),
  s2=("96 94 91 88 84 81 77 73 70 66 63 59 55 49 49 46 38 35 35 31 26 19 15 11 8 6 3 2 0 -1 -2 -3 -3 -4 -4 -4 -4 -4 -4 -4 -4 -4 -4 -3 -3 -3 -3 -3 "
      "-2 -2 -2 -1 -1 0 0 0 0 0 0 0 1 1 1 1 1 3 3 3 4 5 5 6 7 7 7 9 10 11 11 13 14 14 14 16 17 18 19 20 21 21 22 23 23 23 26 26 27 27 28 30 30 32 "
      "33 33 35 36 36 36 38 38 39 40 41 41 42 43 45 46 47 48 50 50 52 53 54 55 56 57 59 60 61 62"),
  hga="111111111111100000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000",
  grip="111111000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000",
  out="000111111111111111111111111111100000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000",
)


# Drive f4, index 42900 - 42991 (433.85 - 434.77 s, 74 - 79 km/h), the same columns: a slow reversal. The press flags end at
# 42916, the last frame with raw torque at 120 Nm or more is 42929, the wheel-outrun passive ends at 42945; then the governor
# heads away from the wheel - the bus angle goes -3.0 -> -7.0 deg while the wheel stands at -2.0 and the upper request is
# +1.0 .. +3.1, the gain re-ramps to 0.456 with the raw torque under 100 Nm (no hand frame for 61 frames): gain x (bus -
# wheel) 1.44 deg, 0.34 deg*s.
F4_434 = dict(
  act="00000011000000000000000000000000000000000000001111111111111111111111111111111111111111111111",
  g=("0 0 0 0 0 0 0 1 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 3 6 9 12 15 18 21 24 27 30 33 36 39 42 45 48 51 "
     "54 57 60 63 66 69 72 75 78 81 84 87 87 90 96 99 102 105 108 109 110 111 114 121 128 135 141 145 148"),
  on=("0 0 0 0 0 0 0 1 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 3 6 9 0 15 18 21 24 27 30 33 36 39 42 45 48 51 "
     "54 57 60 63 66 69 72 75 78 81 84 87 87 90 96 99 102 105 108 109 110 111 114 121 128 135 141 145 148"),
  bus=("-252 -251 -253 -252 -250 -245 -247 -247 -235 -234 -230 -222 -217 -210 -205 -197 -189 -183 -175 -166 -159 -151 -144 -136 -129 -122 -115 -109 "
     "-103 -96 -90 -85 -79 -74 -68 -63 -58 -54 -50 -46 -42 -38 -35 -33 -30 -28 -30 -32 -34 -36 -38 -40 -42 -44 -46 -48 -50 -52 -54 -56 -58 -60 -62 "
     "-64 -66 -68 -70 -70 -68 -68 -66 -65 -63 -61 -60 -58 -56 -54 -52 -50 -49 -47 -45 -43 -42 -40 -38 -37 -35 -33 -31 -30"),
  req=("-251 -228 -215 -220 -216 -199 -190 -186 -194 -193 -166 -149 -137 -136 -131 -127 -119 -112 -109 -105 -102 -96 -90 -78 -72 -66 -60 -54 -39 -33 "
     "-27 -21 -15 -1 5 11 17 23 34 40 49 58 67 76 84 93 102 111 118 127 136 143 150 155 163 171 179 187 195 204 213 214 214 215 215 215 197 197 "
     "201 201 201 203 209 209 209 209 222 222 230 230 263 275 274 280 279 311 311 311 318 318 350 350"),
  sas=("-270 -268 -265 -263 -262 -262 -254 -254 -250 -242 -242 -238 -232 -225 -210 -203 -203 -195 -187 -170 -170 -153 -146 -139 -131 -124 -117 -110 "
     "-104 -98 -91 -85 -80 -75 -69 -63 -59 -54 -49 -45 -41 -37 -35 -33 -30 -28 -27 -26 -25 -24 -23 -22 -22 -22 -22 -22 -21 -21 -21 -21 -20 -21 -21 "
     "-21 -20 -21 -20 -20 -20 -20 -20 -19 -19 -19 -19 -19 -19 -20 -20 -20 -20 -20 -20 -20 -21 -21 -22 -23 -23 -23 -23 -23"),
  s2=("-252 -251 -253 -252 -250 -245 -243 -239 -235 -234 -230 -222 -217 -210 -205 -197 -189 -183 -175 -166 -159 -151 -144 -136 -129 -122 -115 -109 "
     "-103 -96 -90 -85 -79 -74 -68 -63 -58 -54 -50 -46 -42 -38 -35 -33 -30 -28 -26 -25 -24 -23 -23 -22 -22 -21 -20 -20 -20 -20 -20 -20 -20 -20 -20 "
     "-19 -19 -19 -20 -20 -20 -20 -20 -21 -21 -21 -21 -22 -22 -22 -24 -24 -24 -25 -26 -27 -27 -29 -29 -29 -30 -30 -30 -30"),
  hga="11111111111111111111111111000000000000000000000000000000000000000000000000000000000000000000",
  grip="11111111111111111000000000000000000000000000000000000000000000000000000000000000000000000000",
  out="00000000111111111111111111111111111111111111110000000000000000000000000000000000000000000000",
  tq=("-482 -51 57 -266 -497 -572 -387 43 -26 -310 -343 -306 -28 -124 -205 -161 -123 -88 -124 -97 16 -57 -104 -155 -126 -49 -58 -111 -131 -128 -72 "
     "-44 -84 -114 -115 -66 -2 -36 -60 -73 -25 16 -38 -61 -71 -42 -8 -37 -27 -50 -18 -4 -24 -46 -60 -41 -18 -8 -16 -16 -8 -1 -4 -28 -28 -19 8 7 17 "
     "17 55 70 70 64 64 90 90 92 83 92 92 95 74 63 63 75 75 72 91 91 102 120"),
)
# Drive f4, index 117560 - 117621 (1188.52 - 1189.14 s, 47 - 56 km/h), the same columns: in a bend the hand's torque falls
# from -363 Nm through 0 (the press flags end at 117590, raw torque under 120 Nm from 117596) while the wheel runs from
# -11.5 to -5.0 deg toward a request of +7 .. +14 deg and the bus angle follows it from behind, then passes it.
F4_1188 = dict(
  act="11111111111111111111111111111111111111111111111111111111111111",
  g=("10 0 0 0 10 0 0 0 10 0 0 0 0 0 0 0 0 0 0 0 0 0 0 10 20 30 40 43 49 57 66 76 84 91 97 103 108 113 119 125 133 142 151 159 166 172 177 180 182 "
     "184 185 186 187 189 193 193 193 198 203 208 213 218"),
  on=("10 0 0 0 10 0 0 0 10 0 0 0 0 0 0 0 0 0 0 0 0 0 0 10 20 30 40 43 0 0 0 0 0 0 0 0 0 0 30 60 90 120 150 159 166 172 177 180 182 184 185 186 187 "
     "189 193 193 193 198 203 208 213 218"),
  bus=("-115 -114 -113 -111 -110 -109 -108 -106 -105 -104 -103 -101 -101 -99 -98 -98 -96 -96 -92 -92 -91 -89 -87 -86 -85 -84 -83 -82 -81 -80 -79 -77 "
     "-76 -75 -73 -70 -67 -64 -60 -56 -51 -46 -41 -36 -31 -26 -22 -18 -14 -10 -6 -2 2 6 10 14 18 22 26 30 34 38"),
  req=("713 712 773 806 805 803 803 865 908 907 902 902 966 1030 1052 1051 1050 983 954 949 949 948 928 927 924 923 922 991 1060 1106 1105 1104 1133 "
     "1163 1191 1220 1249 1278 1307 1312 1311 1310 1327 1326 1324 1323 1322 1351 1381 1397 1396 1395 1424 1453 1479 1478 1477 1437 1436 1436 1435 "
     "1434"),
  sas=("-115 -114 -113 -111 -110 -109 -108 -106 -105 -104 -103 -101 -101 -99 -98 -98 -96 -96 -92 -92 -91 -89 -87 -83 -83 -78 -78 -75 -70 -67 -65 -62 "
     "-60 -58 -56 -55 -53 -52 -51 -50 -50 -50 -50 -50 -50 -50 -50 -50 -50 -49 -49 -49 -49 -47 -46 -44 -44 -40 -36 -33 -28 -23"),
  s2=("-109 -107 -106 -106 -103 -102 -101 -100 -99 -97 -97 -95 -94 -93 -93 -92 -91 -90 -88 -87 -85 -83 -81 -79 -77 -75 -72 -70 -68 -65 -63 -61 -59 "
     "-58 -56 -55 -54 -54 -54 -53 -53 -53 -53 -53 -53 -53 -53 -53 -54 -54 -54 -54 -53 -52 -51 -49 -46 -43 -40 -37 -33 -29"),
  hga="11111111111111111111111000000000000000000000000000000000000000",
  grip="11111111111111111111111111111110000000000000000000000000000000",
  out="00000000000000000000000000000000000000000000000000000000000000",
  tq=("-363 -357 -348 -348 -371 -353 -339 -337 -341 -332 -351 -362 -356 -337 -311 -320 -311 -298 -301 -300 -292 -297 -300 -313 -292 -304 -278 -263 "
     "-252 -249 -249 -180 -197 -151 -166 -131 -88 -65 -35 -34 -25 -37 -21 -20 -22 -38 -36 -24 -1 9 31 28 39 68 61 47 4 29 48 59 67 70"),
)


def _f4(F, on=True, flip=False, v_kph=49.0, hands=True):
  """the frames of a logged window through the step (flip: the request mirrored about the wheel); the gains in 0.004 steps.
  A hand frame: the press flags, or the logged raw torque at 120 Nm or more (a window without the torque: hands)"""
  P.PULL_AWAY_CUT = on
  d = _cols(F)
  o, out, low = _Unit(), [], []
  for k in range(len(d["g"])):
    req = d["req"][k] / 100.0
    if flip:
      req = 2.0 * d["sas"][k] / 10.0 - req
    g_in = d["g"][k] * 0.004
    hand = abs(d["tq"][k]) >= 120 if "tq" in d else hands     # (the EPS flag and driver_pressed are added by _step)
    g = _step(o, g_in, d["bus"][k], d["bus"][k], req, d["sas"][k], d["s2"][k], bool(d["hga"][k]), bool(d["grip"][k]), bool(d["act"][k]),
              v_kph, bool(d["out"][k]), hand)
    assert g <= g_in
    out.append(int(round(g / 0.004))); low.append(bool(getattr(o, "pac_cut", False)))
    assert low[-1] == (g < g_in)
  return d, out, low


def _opposite(d, gains):
  """gain x degrees of the bus angle against the driver's torque, the smaller of the two angle frames: (peak, integral deg*s)"""
  x = []
  for k, g in enumerate(gains):
    sg = (d["tq"][k] > 0) - (d["tq"][k] < 0)
    x.append(g * 0.004 * max(0.0, min(sg * (d["sas"][k] - d["bus"][k]), sg * (d["s2"][k] - d["bus"][k])) / 10.0))
  return max(x), sum(x) * 0.01


def test_f4_648_the_gain_is_0_from_the_first_frame_the_bus_angle_is_a_degree_beyond_the_wheel_away_from_the_request():
  d, out, low = _f4(F4_648)
  assert out == d["on"]                      # what the whole controller sent on the replayed drive, frame by frame
  first = next(k for k in range(19, len(out))
               if d["act"][k] and _expect(d["bus"][k], d["bus"][k], d["sas"][k], d["s2"][k], d["req"][k] / 100.0, False))
  # index 64115 (19): the first active frame after the wheel-outrun passive, the bus angle 0.2 / 0.8 deg from the wheel: as is.
  # 64116: 1.1 / 1.6 deg beyond the wheel, the request (-14.1 deg) on the other side of it: 0, and 0 while it lasts.
  assert first == 20 and out[19] == d["g"][19] == 3 and (d["bus"][20] - d["sas"][20], d["bus"][20] - d["s2"][20]) == (11, 16)
  assert out[20:96] == [0] * 76 and (min(d["g"][20:96]), max(d["g"][20:96])) == (6, 39)
  # ... through the press (64134 on): the request anchored on the wheel, the bus angle still up to 17.8 deg away from it
  assert d["hga"][38:96] == [1] * 58 and d["hga"][20:38] == [0] * 18 and max(d["bus"][k] - d["sas"][k] for k in range(38, 96)) == 178
  # the last frame before the bus angle is within a degree of both: 64191; then the chain's gain at once (0.044: the bus
  # angle 0.4 / 0.2 deg from the wheel, gain x distance rises by 0.18 gain x counts, under the force step)
  assert d["g"][96] == 11 and out[96:] == d["g"][96:] and not any(low[96:])
  assert _dist(d["bus"][96], d["sas"][96], d["s2"][96]) * 11 * 0.004 < STEP and 11 * 0.004 < GAIN
  # two frames before the passive: the request anchored, the bus angle trailing the wheel the hand unwinds by 1.0 - 1.9 deg
  assert out[:5] == [17, 18, 19, 0, 0] and d["hga"][:5] == [1] * 5
  # gain x degrees against the driver's torque: peak 2.33 -> 0.03, integral 0.63 -> 0.001 deg*s
  p0, i0 = _opposite(d, d["g"])
  p1, i1 = _opposite(d, out)
  assert 2.3 < p0 < 2.4 and 0.6 < i0 < 0.7
  assert p1 < 0.04 and i1 < 0.002
  # the hand through the reversal: the press flags end at 64099, the raw torque is under 120 Nm for 11 frames, at 134 /
  # 165 Nm for two, under 120 for 8 more while it changes sign (64113 - 64120), and -133 at 64121: never more than 11
  # frames without a hand frame - the bridge carries the step. With a bridge of 7 frames 64120 would go out as it is.
  # At 64120 the gain then comes back by the way back's rule: the bus angle 5.3 deg from the wheel, away from the
  # request, the force step gives 0.036 (the chain's own rise cap of 0.040 is the floor only toward the request) - not
  # the chain's 0.072 at once. With no bridge at all (0) the frames
  # without a hand frame go out as they are, 64116 - 64120 among them.
  hand = [bool(d["grip"][k]) or abs(d["tq"][k]) >= 120 for k in range(len(out))]
  gap, longest = 0, 0
  for h in hand:
    gap = 0 if h else gap + 1
    longest = max(longest, gap)
  assert longest == 11 and hand[15:17] == [True, True] and not any(hand[17:25]) and hand[25] and d["tq"][25] == -133
  P.PULL_AWAY_CUT_BRIDGE_FRAMES = 7
  d, out7, low = _f4(F4_648)
  assert out7[20:24] == [0] * 4 and (out7[24], d["g"][24]) == (9, 18) and out7[25] == 0
  assert _dist(d["bus"][24], d["sas"][24], d["s2"][24]) == 53
  P.PULL_AWAY_CUT_BRIDGE_FRAMES = 0
  out0 = _f4(F4_648)[1]
  assert out0[20:25] == d["g"][20:25] and out0[25] == 0 and out0[4] == d["g"][4] == 21
  P.PULL_AWAY_CUT_BRIDGE_FRAMES = BRIDGE
  assert _f4(F4_648)[1] == out               # (with the bridge as shipped the event is the same with it)


def test_f4_648_with_the_kill_the_message_is_the_chains():
  d, out, low = _f4(F4_648, on=False)
  assert out == d["g"] and not any(low)


def test_f4_977_a_let_go_in_a_curve_with_the_bus_angle_on_the_requests_side_is_not_cut():
  for hands in (True, False):                # (a hand frame on every frame of the window, or on the press frames only)
    d, out, low = _f4(F4_977, v_kph=101.0, hands=hands)
    assert out == d["g"] and not any(low)
  # armed all the way (the press, then 28 wheel-outrun passive frames), and the bus angle is a degree or more from the wheel
  # in both frames on 92 of the active frames after them - on the side of the request (+6.5 .. +9 deg)
  assert sum(d["out"]) == 28 and d["grip"][:6] == [1] * 6
  away = [k for k in range(31, len(out)) if d["act"][k] and _far(d["bus"][k], d["bus"][k], d["sas"][k], d["s2"][k])]
  assert len(away) == AWAY_977 and all(d["bus"][k] > d["sas"][k] and d["req"][k] > 10 * max(d["sas"][k], d["s2"][k]) for k in away)
  # the same frames with the request mirrored to the other side of the wheel are the 648 s case: gain 0 on each of them
  d, out, low = _f4(F4_977, flip=True, v_kph=101.0)
  assert all(out[k] == 0 for k in away) and all(d["g"][k] > 0 for k in away)


AWAY_977 = 92


def test_f4_434_a_reversal_with_the_torque_under_120_nm_for_longer_than_the_bridge_is_not_covered():
  d, out, low = _f4(F4_434, v_kph=78.0)
  assert out == d["on"]                      # what the whole controller sent on the replayed drive, frame by frame
  hand = [bool(d["grip"][k]) or abs(d["tq"][k]) >= 120 for k in range(len(out))]
  assert max(k for k in range(86) if hand[k]) == 29 and not any(hand[30:91]) and hand[91]
  # 42949 (49): the first frame the bus angle is a degree beyond the wheel in both frames, the request 3.7 deg across it, 20
  # frames after the last hand frame (42929): 0. 42950 on: past the bridge nothing is cut, and the way back has nothing to
  # hold: the chain's own gain is re-ramping from 0 (0.060 with the bus angle 1.5 deg from the wheel, 0.9 gain x counts,
  # under the force step) - the chain's gain, as without the step
  assert out[46:49] == d["g"][46:49] == [3, 6, 9] and out[49] == 0 and out[:49] + out[50:] == d["g"][:49] + d["g"][50:]
  # ... although test (A) holds on every frame to 42985: gain x degrees of the bus angle beyond the wheel (steeringAngleDeg)
  # peaks at 1.44 and sums to 0.34 deg*s there
  assert all(_expect(d["bus"][k], d["bus"][k], d["sas"][k], d["s2"][k], d["req"][k] / 100.0, False) for k in range(49, 86))
  assert (min(d["g"][49:86]), max(d["g"][49:86])) == (12, 114)
  pull = [d["g"][k] * 0.004 * (d["sas"][k] - d["bus"][k]) / 10.0 for k in range(49, 86)]
  assert 1.4 < max(pull) < 1.5 and 0.33 < sum(pull) * 0.01 < 0.35
  assert _dist(d["bus"][50], d["sas"][50], d["s2"][50]) * d["g"][50] * 0.004 <= STEP and d["g"][50] * 0.004 <= GAIN


def test_f4_1188_the_gain_is_back_in_six_frames_as_the_bus_angle_comes_onto_the_wheel():
  d, out, low = _f4(F4_1188, v_kph=50.0)
  assert out == d["on"]                      # what the whole controller sent on the replayed drive, frame by frame
  # 117588 - 117597 (28 - 37): the bus angle 1.0 - 1.9 deg beyond the wheel away from a request 16 - 18 deg across it, under
  # the press flag (to 117590), raw torque at 120 Nm or more (to 117595) and inside the bridge: 0
  assert out[28:38] == [0] * 10 and d["grip"][28:31] == [1, 1, 1] and not any(d["grip"][31:]) and abs(d["tq"][35]) >= 120 > abs(d["tq"][36])
  # 117598 on: within a degree of the wheel - the way back. The bus angle stands 0.9, 0.6, 0.2 deg from the farther angle
  # frame and then passes the wheel toward the request (0.7, 1.2 deg): the force step would allow 0.167 a frame or
  # more, the gain step makes it 0.120 - five frames under the chain's gain (0.476 .. 0.604), whatever the side the angle
  # is on and with no press on the frames (the chain's own rise cap alone took until 117616)
  assert out[38:44] == [30, 60, 90, 120, 150, 159] and d["g"][38:44] == [119, 125, 133, 142, 151, 159] and out[43:] == d["g"][43:]
  assert not any(low[43:]) and all(low[38:43])
  dist = [_dist(d["bus"][k], d["sas"][k], d["s2"][k]) for k in range(38, 43)]
  assert dist == [9, 6, 2, 7, 12] and all((out[k] - out[k - 1]) * 0.004 * x <= STEP + 1e-9 for k, x in zip(range(38, 43), dist))
  assert [out[38], out[39]] == [round(_back(0.0, 9, 0.04, 1.0) / 0.004), round(_back(0.12, 6, 0.04, 0.5) / 0.004)]


@pytest.mark.parametrize("seed", [1, 2, 3])
def test_the_two_tests_by_counts_in_every_float_form(seed):
  rng = random.Random(seed)
  n_cut = n_a = n_b = n_edge = 0
  for _ in range(40000):
    w = rng.randint(-3000, 3000)
    s = w + rng.choice([0, 0, rng.randint(-15, 15)])
    n = w + rng.choice([rng.randint(-25, 25), 10, -10, 9, -9, 11, -11])
    b = n + rng.choice([0, 0, 0, rng.randint(-25, 25)])
    req = ((w + rng.choice([rng.randint(-200, 200), rng.randint(-30, 30), 10, -10, 9, -9, 11, -11, 1, -1, 0])) / 10.0
           + rng.choice([0.0, 0.03, -0.03]))
    hga = rng.random() < 0.3
    s_in = None if rng.random() < 0.1 else s
    want = _expect(n, b, w, w if s_in is None else s, req, hga)
    g = _step(_Unit(), 0.5, n, b, req, w, s_in, hga, grip=True)
    assert g == (0.0 if want else 0.5), (w, s_in, n, b, req, hga)
    # the chain's angle in the sensors' float form as well (count x 0.1): the same answer
    o = _Unit()
    assert _gain(o, 0.5, n / 10.0, b * 0.1, req, _sas(w), None if s_in is None else s_in / 10.0, hga, True, True, True, 20.0) == g
    n_cut += want; n_a += want and not hga; n_b += want and hga
    n_edge += min(abs(n - w), abs(n - s)) == 10 and want
  assert n_cut > 4000 and n_a > 1500 and n_b > 2000 and n_edge > 300


def test_a_degree_is_ten_counts_in_both_angle_frames():
  for w in range(-400, 401, 3):
    for side in (1, -1):
      req = (w - side * 50) / 10.0
      assert _step(_Unit(), 0.3, w + side * 10, w + side * 10, req, w, w, grip=True) == 0.0
      assert _step(_Unit(), 0.3, w + side * 9, w + side * 9, req, w, w, grip=True) == 0.3
      # one frame says a degree, the other 0.9: as is; the two sensors on either side of the angle: as is
      assert _step(_Unit(), 0.3, w + side * 10, w + side * 10, req, w, w + side, grip=True) == 0.3
      assert _step(_Unit(), 0.3, w + side * 10, w + side * 10, req, w, w + side * 25, grip=True) == 0.3
      # without STEERING_ANGLE_2 the one frame there is decides
      assert _step(_Unit(), 0.3, w + side * 10, w + side * 10, req, w, None, grip=True) == 0.0
      # (A) needs the request across the wheel in both frames; (B) does not ask where it is
      assert _step(_Unit(), 0.3, w + side * 30, w + side * 30, (w + side * 5) / 10.0, w, w, grip=True) == 0.3
      assert _step(_Unit(), 0.3, w + side * 30, w + side * 30, (w + side * 5) / 10.0, w, w + side * 12, grip=True) == 0.3
      assert _step(_Unit(), 0.3, w + side * 30, w + side * 30, (w + side * 5) / 10.0, w, w, hga=True, grip=True) == 0.0
      assert _step(_Unit(), 0.3, w + side * 9, w + side * 9, (w + side * 5) / 10.0, w, w, hga=True, grip=True) == 0.3
      # (A): the request a degree or more across the wheel, in both frames - 0.9 deg, or a degree in one frame only: as is
      assert _step(_Unit(), 0.3, w + side * 30, w + side * 30, (w - side * 10) / 10.0, w, w, grip=True) == 0.0
      assert _step(_Unit(), 0.3, w + side * 30, w + side * 30, (w - side * 9) / 10.0, w, w, grip=True) == 0.3
      assert _step(_Unit(), 0.3, w + side * 30, w + side * 30, (w - side * 4) / 10.0, w, w, grip=True) == 0.3
      assert _step(_Unit(), 0.3, w + side * 30, w + side * 30, (w - side * 10) / 10.0, w, w - side, grip=True) == 0.3
      assert _step(_Unit(), 0.3, w + side * 30, w + side * 30, (w - side * 11) / 10.0, w, w - side, grip=True) == 0.0
      assert _step(_Unit(), 0.3, w + side * 30, w + side * 30, (w - side * 10) / 10.0, w, None, grip=True) == 0.0


def test_the_two_angle_steps_standing_beyond_the_wheel_on_their_own_are_never_cut():
  # the avoidance share / the pre-turn removal put the angle sent 1 - 3 deg beyond the wheel while the chain's own angle is
  # within a degree of it (or on the other side): as is, armed or not, anchored or not; and the chain's angle alone neither
  for w in (-123, 0, 57):
    for side in (1, -1):
      req = (w - side * 40) / 10.0
      for hga in (False, True):
        for shift in (10, 16, 30):
          for b in (w, w + side * 9, w - side * 9, w - side * 30):
            assert _step(_Unit(), 0.6, w + side * shift, b, req, w, w, hga=hga, grip=True) == 0.6
            assert _step(_Unit(), 0.6, b, w + side * shift, req, w, w, hga=hga, grip=True) == 0.6
          # both there: cut
          assert _step(_Unit(), 0.6, w + side * shift, w + side * 10, req, w, w, hga=hga, grip=True) == 0.0


def _geometry(k, side=1):
  """a frame of test (A): wheel 2.0 deg, both angles 1.5 deg beyond it, the request 5 deg on the other side"""
  return dict(n=20 + side * 15, b0=20 + side * 15, req=2.0 - side * 5.0, w=20, s=20)


# a frame of no test with no pull toward the request: both angles half a degree beyond the wheel, away from the request
_NEAR = dict(n=25, b0=25, req=-3.0, w=20, s=20)
# ... and one with the pull toward it: the request 7 deg away on the angles' side of the wheel
_TOW = dict(n=25, b0=25, req=9.0, w=20, s=20)


def test_armed_by_a_press_flag_or_a_wheel_outrun_passive_frame_for_200_frames_and_never_by_the_geometry():
  # never armed: the frames of test (A) and of test (B) are sent as they are, however long
  o = _Unit()
  for k in range(600):
    assert _step(o, 0.4, **_geometry(k), hga=k % 2 == 0) == 0.4 and o.pac_cut is False and o.pac_cap is None
  assert o.pac_age == ARM + 1              # (held at the first value past the window: as a controller armed long ago)
  for arm in (dict(grip=True), dict(out=True, act=False)):
    o = _Unit()
    assert _step(o, 0.4, 20, 20, 0.0, 20, 20, **arm) == 0.4 and o.pac_age == 0        # the arming frame itself: nothing to cut
    for k in range(1, ARM + 1):
      assert _step(o, 0.4, **_geometry(k)) == 0.0 and o.pac_age == k and o.pac_cut
    # frame 201 after the last press frame: no longer armed - the way back, whatever the angles (1.5 deg from the wheel:
    # the force step allows 0.132 a frame, the gain step 0.120; the rise cap alone would be 0.040)
    got = [_step(o, 0.4, **_geometry(k)) for k in range(12)]
    assert got == pytest.approx(_climb(12, 15, 0.04, 0.4)) and got[:3] == pytest.approx([0.12, 0.24, 0.36]) and got[3:] == [0.4] * 9
    assert o.pac_cap is None and not o.pac_cut
  # a press frame in between arms it again for 200 frames from that frame
  o = _Unit()
  _step(o, 0.4, 20, 20, 0.0, 20, 20, grip=True)
  for k in range(150):
    _step(o, 0.4, 20, 20, 0.0, 20, 20)
  _step(o, 0.4, 20, 20, 0.0, 20, 20, grip=True)
  assert [_step(o, 0.4, **_geometry(k)) for k in range(ARM)] == [0.0] * ARM and _step(o, 0.4, **_geometry(0)) == pytest.approx(0.12)
  # the window and the distance are the constants
  P.PULL_AWAY_CUT_ARM_FRAMES, P.PULL_AWAY_CUT_DEG_C = 3, 16
  o = _Unit()
  _step(o, 0.4, 20, 20, 0.0, 20, 20, grip=True)
  assert [_step(o, 0.4, **_geometry(k)) for k in range(3)] == [0.4, 0.4, 0.4]            # 1.5 deg: under 16 counts
  o = _Unit()
  _step(o, 0.4, 20, 20, 0.0, 20, 20, grip=True)
  assert [_step(o, 0.4, 36, 36, -3.0, 20, 20) for k in range(4)] == pytest.approx([0.0, 0.0, 0.0, 0.12])


def test_past_the_bridge_nothing_is_cut_and_the_gain_comes_back_by_the_force_step():
  # armed by a press; after it the frames of test (A) with no hand frame at all: 0 for the 20 frames of the bridge, then
  # nothing is cut any more and the gain comes back by the way back's rule although the angle sent still stands 1.5 deg
  # beyond the wheel, away from the request: 0.120 a frame (gain x 15 counts rises by 1.8, under the force step), not the
  # chain's 0.4 in one frame
  o = _Unit()
  _step(o, 0.4, 20, 20, 0.0, 20, 20, grip=True)
  got = [_step(o, 0.4, **_geometry(k), hand=False) for k in range(59)]
  assert got[:BRIDGE] == [0.0] * BRIDGE and got[BRIDGE:] == pytest.approx(_climb(59 - BRIDGE, 15, 0.04, 0.4))
  assert got[BRIDGE:BRIDGE + 4] == pytest.approx([0.12, 0.24, 0.36, 0.4]) and got[-1] == 0.4
  assert max(b * 15 - a * 15 for a, b in zip(got, got[1:])) <= STEP + 1e-9 and max(b - a for a, b in zip(got, got[1:])) <= GAIN + 1e-9
  assert o.pac_hand == BRIDGE + 1 and o.pac_cap is None and not o.pac_cut
  # a hand frame by the raw torque (120 Nm or more: it does not arm, the press 60 frames ago did) opens the bridge again
  assert _step(o, 0.4, **_geometry(0), hand=True) == 0.0 and o.pac_hand == 0 and o.pac_age == 60
  assert [_step(o, 0.4, **_geometry(k), hand=False) for k in range(BRIDGE + 1)] == [0.0] * BRIDGE + [pytest.approx(0.12)]
  # at 100 km/h (the rise cap 0.012 a frame) and the chain's gain at 1.0: 8 frames by the gain step
  o = _Unit()
  _step(o, 1.0, 20, 20, 0.0, 20, 20, grip=True, v_kph=100.0)
  got = [_step(o, 1.0, **_geometry(k), hand=False, v_kph=100.0) for k in range(BRIDGE + 20)]
  assert got[:BRIDGE] == [0.0] * BRIDGE and got[BRIDGE:] == pytest.approx(_climb(20, 15, 0.012, 1.0)) and got[BRIDGE + 7] < 1.0 == got[BRIDGE + 8]
  # past the bridge a frame with the angle sent on the wheel, a count or 0.9 deg from it: the force step would allow the
  # chain's gain (or 0.220), the gain step gives 0.120 a frame; and a frame of test (A) after that is not cut: no hand
  # frame within the bridge
  for frame in (dict(n=20, b0=20, req=0.0, w=20, s=20), dict(n=21, b0=21, req=-3.0, w=20, s=20), dict(n=29, b0=29, req=-3.0, w=20, s=20),
                dict(n=29, b0=29, req=9.0, w=20, s=20)):
    o = _Unit()
    _step(o, 0.9, 20, 20, 0.0, 20, 20, grip=True, v_kph=100.0)
    assert [_step(o, 0.9, **_geometry(k), hand=False, v_kph=100.0) for k in range(BRIDGE)] == [0.0] * BRIDGE
    assert [_step(o, 0.9, **frame, hand=False, v_kph=100.0) for k in range(8)] == pytest.approx([0.12 * (k + 1) for k in range(7)] + [0.9])
    assert not o.pac_cut and _step(o, 0.9, **_geometry(0), hand=False, v_kph=100.0) == 0.9
  # a hand frame by the raw torque only every 23 frames (it does not arm, the press did): 0 on that frame and the 20 of
  # its bridge, then two frames of the way back before the next one - gain x distance never above two force steps (0.4
  # gain x deg; here 0.36), where the chain's own is 0.6 x 1.5 deg: a bounded ripple, not 0 / the chain's gain / 0
  o = _Unit()
  _step(o, 0.6, 20, 20, 0.0, 20, 20, grip=True)
  got = [_step(o, 0.6, **_geometry(k), hand=k % 23 == 0) for k in range(ARM)]
  assert got[:46] == [0.0] * 21 + [pytest.approx(0.12), pytest.approx(0.24)] + [0.0] * 21 + [pytest.approx(0.12), pytest.approx(0.24)]
  assert max(got) * 15 <= 2 * STEP and sum(1 for g in got if g > 0.0) == 16
  # with a longer period the ripple is NOT bounded by two force steps: one every 30 frames gives 9 frames of the way back,
  # each a force step at most, and here the gain is at the chain's 0.6 after five of them - the drop at the next hand
  # frame is the chain's own level (0.6 x 1.5 deg)
  o = _Unit()
  _step(o, 0.6, 20, 20, 0.0, 20, 20, grip=True)
  got = [_step(o, 0.6, **_geometry(k), hand=k % 30 == 0) for k in range(ARM)]
  assert got[:31] == [0.0] * 21 + [pytest.approx(0.12 * k) for k in range(1, 5)] + [0.6] * 5 + [0.0]
  assert max((b - a) * 15 for a, b in zip(got, got[1:])) <= STEP + 1e-9
  # ... and with one every 22 frames or fewer the gain stays at 0
  o = _Unit()
  _step(o, 0.6, 20, 20, 0.0, 20, 20, grip=True)
  assert [_step(o, 0.6, **_geometry(k), hand=k % 21 == 0) for k in range(ARM)] == [0.0] * ARM
  # a hand that comes back inside the bridge, or none at all: the way back goes on from where it was, the same either way
  for back_at in (3, None):
    o = _Unit()
    _step(o, 0.9, 20, 20, 0.0, 20, 20, grip=True, v_kph=100.0)
    assert _step(o, 0.9, **_geometry(0), hand=False, v_kph=100.0) == 0.0
    got = [_step(o, 0.9, **_NEAR, hand=k == back_at, v_kph=100.0) for k in range(BRIDGE + 3)]
    assert got == pytest.approx(_climb(BRIDGE + 3, 5, 0.012, 0.9)) and got[:3] == pytest.approx([0.12, 0.24, 0.36]) and got[7:] == [0.9] * (BRIDGE - 4)
    assert o.pac_cap is None and not o.pac_cut
  # the bridge is the constant; 0: the hand frames themselves only
  P.PULL_AWAY_CUT_BRIDGE_FRAMES = 3
  o = _Unit()
  _step(o, 0.4, 20, 20, 0.0, 20, 20, grip=True)
  assert [_step(o, 0.4, **_geometry(k), hand=False) for k in range(5)] == pytest.approx([0.0, 0.0, 0.0, 0.12, 0.24]) and o.pac_hand == 4
  P.PULL_AWAY_CUT_BRIDGE_FRAMES = 0
  o = _Unit()
  _step(o, 0.4, 20, 20, 0.0, 20, 20, grip=True)
  assert _step(o, 0.4, **_geometry(0), hand=False) == 0.4 and _step(o, 0.4, **_geometry(0)) == 0.0
  assert _step(o, 0.4, **_geometry(0), hand=False) == pytest.approx(0.12)


def test_the_way_back_is_the_force_step_whatever_the_flags_and_the_side_of_the_angle():
  # a press, a cut frame, then a frame of no test: the gain is the largest on the 0.004 grid for which gain x (the 0.1 deg
  # counts the angle sent stands from the farther angle frame, 1 at least) is one force step, and one gain step (0.12) at
  # most - the same under a press, on a
  # hand frame by the raw torque (which a freed wheel's ringing column makes as well), inside the bridge with no hand on
  # the frame, with the request on the angle's side of the wheel, across it, on it, or no number
  def cut_frame(v_kph=100.0, chain=0.7):
    o = _Unit()
    _step(o, chain, 20, 20, 0.0, 20, 20, grip=True, v_kph=v_kph)
    assert _step(o, chain, **_geometry(0), v_kph=v_kph) == 0.0 and o.pac_cap == 0.0 and o.pac_cut
    return o
  for d, s, dist, want in ((0, 20, 1, 0.12), (1, 20, 1, 0.12), (-1, 20, 1, 0.12), (2, 20, 2, 0.12), (5, 20, 5, 0.12), (9, 20, 9, 0.12),
                           (10, 20, 10, 0.12), (30, 20, 30, 0.064), (-30, 20, 30, 0.064), (10, 19, 11, 0.12), (10, 25, 10, 0.12),
                           (3, 40, 17, 0.116), (9, None, 9, 0.12),
                           (120, 20, 120, 0.016), (240, 20, 240, 0.012)):   # (24 deg away the force step is under the rise cap of 100 km/h: the cap)
    assert _dist(20 + d, 20, s) == dist and _back(0.0, dist, 0.012, 0.7) == pytest.approx(want)
    for req in (9.0, -9.0, 2.0, 2.4, float("nan")):
      if _expect(20 + d, 20 + d, 20, 20 if s is None else s, req, False):
        continue                               # (a frame of test (A): 0 again)
      # (the rise cap is the floor only where the request is on the angle's side of the wheel in both angle frames; here
      # it matters 24 deg away alone: 0.008 a frame with the request on the wheel, across it or no number, 0.012 toward it)
      tw = _toward(20 + d, 20, s, req)
      want_here = _back(0.0, dist, 0.012, 0.7, toward=tw)
      assert want_here == pytest.approx(want if (tw or d != 240) else 0.008)
      for kw in (dict(grip=True), dict(hand=True), dict(hand=False)):
        o = cut_frame()
        g = _step(o, 0.7, 20 + d, 20 + d, req, 20, s, v_kph=100.0, **kw)
        assert g == pytest.approx(want_here) and o.pac_cut and o.pac_cap == g, (d, s, req, kw)
        # the next frame at the same place: one more step
        assert _step(o, 0.7, 20 + d, 20 + d, req, 20, s, v_kph=100.0, **kw) == pytest.approx(_back(g, dist, 0.012, 0.7, toward=tw))
  # the angle sent coming nearer to the wheel frame by frame (a wheel that runs back to it): 3 deg away the force step
  # gives 0.064 a frame, 2 deg away 0.100, from 1 deg on the gain step is the smaller: 0.120
  o = cut_frame()
  got = [_step(o, 0.7, 20 + d, 20 + d, 9.0, 20, 20, hand=False, v_kph=100.0) for d in (30, 20, 10, 0)]
  assert got == pytest.approx([0.064, 0.164, 0.284, 0.404])
  assert all((b - a) * d <= STEP + 1e-9 for a, b, d in zip([0.0] + got, got, (30, 20, 10, 1)))
  # ... and going away from it: the gain goes on rising, by the smaller step of the larger distance (half a degree away
  # 0.120, 6 deg away 0.032 more)
  o = cut_frame()
  assert [_step(o, 0.7, 20 + d, 20 + d, 2.0, 20, 20, v_kph=100.0) for d in (5, 60)] == pytest.approx([0.12, 0.152])
  # a press flag that flickers under a hand with the request anchored and on the bus angle's side of the wheel, 8.9 deg
  # away (two frames with the flag: test (B), 0; two without: the hold does not cut there): on each edge the gain comes
  # back by the rule - 0.020 a frame (gain x 8.9 deg rises by 0.18), not the chain's 0.188 at once (1.67 gain x deg)
  o = _Unit()
  got = [_step(o, 0.188, 109, 109, 16.0, 20, 20, hga=True, grip=(k // 2) % 2 == 0, v_kph=100.0) for k in range(12)]
  assert got == pytest.approx([0.0, 0.0, 0.02, 0.04] * 3)
  # the step is the constant: 0 leaves the chain's rise cap alone (toward the request), 0.5 is a quarter of the force step
  P.PULL_AWAY_CUT_FORCE_STEP_C = 0.0
  o = cut_frame()
  assert [_step(o, 0.7, **_TOW, v_kph=100.0) for k in range(3)] == pytest.approx([0.012, 0.024, 0.036])
  P.PULL_AWAY_CUT_FORCE_STEP_C = 0.5
  o = cut_frame()
  assert [_step(o, 0.7, **_NEAR, v_kph=100.0) for k in range(3)] == pytest.approx([0.1, 0.2, 0.3])
  # the gain step is the constant: 0 leaves the rise cap, a large one the force step alone (half a degree away: 0.4 a frame)
  P.PULL_AWAY_CUT_FORCE_STEP_C, P.PULL_AWAY_CUT_GAIN_STEP = STEP, 0.0
  o = cut_frame()
  assert [_step(o, 0.7, **_TOW, v_kph=100.0) for k in range(3)] == pytest.approx([0.012, 0.024, 0.036])
  P.PULL_AWAY_CUT_GAIN_STEP = 1.0
  o = cut_frame()
  assert [_step(o, 0.7, **_NEAR, v_kph=100.0) for k in range(3)] == pytest.approx([0.4, 0.7, 0.7])
  # rain beginning while a cut is in force (the cut was made on the dry road): the frame of the two tests is not cut any
  # more, and the way back that is on rises by the rain rise cap of the speed at most (0.008 a frame at 100 km/h), and by
  # the Phase 133 rate where that is lower - the wet road's own limits, on the wheel, toward the request and on a frame
  # of the tests' geometry (where the force step, 0.133 at 1.5 deg, would allow more)
  P.PULL_AWAY_CUT_GAIN_STEP = GAIN
  for lim, want in ((None, [0.008, 0.016, 0.024]), (0.004, [0.004, 0.008, 0.012]), (0.5, [0.008, 0.016, 0.024])):
    for frame in (dict(n=20, b0=20, req=2.0, w=20, s=20), _TOW, _geometry(0)):
      o = cut_frame()
      o.rain_w, o.rain_lim_rate = 1.0, lim
      assert [_step(o, 0.7, **frame, v_kph=100.0) for k in range(3)] == pytest.approx(want) and o.pac_cut
  o = cut_frame()                              # (the Phase 133 limit on with the rain weight already down: the dry rise cap)
  o.rain_w, o.rain_lim_rate = 0.0, 0.5
  assert _step(o, 0.7, 20, 20, 2.0, 20, 20, v_kph=100.0) == pytest.approx(0.012)
  # ... far from the wheel away from the request the force step is the smaller one in rain as well (6 deg: 0.032, under
  # the 0.04 the Phase 133 rate would allow), and the way back ends at the chain's gain: rain or not, the cap is gone
  o = cut_frame(v_kph=50.0)
  o.rain_w, o.rain_lim_rate = 0.0, 0.04
  assert _step(o, 0.7, 80, 80, 2.0, 20, 20, v_kph=50.0) == pytest.approx(0.032)
  o = cut_frame(chain=0.02)
  o.rain_w = 1.0
  assert [_step(o, 0.02, **_NEAR, v_kph=100.0) for k in range(4)] == pytest.approx([0.008, 0.016, 0.02, 0.02]) and o.pac_cap is None and not o.pac_cut
  # rain ending: the step acts again (still armed, a hand frame)
  o.rain_w = 0.0
  assert _step(o, 0.7, **_geometry(0), v_kph=100.0) == 0.0


@pytest.mark.parametrize("rain_w,lim", [(1.0, None), (1.0, 0.012), (0.5, None), (0.0, 0.02), (None, None)])
def test_in_rain_the_step_starts_no_cut_a_press_and_a_reversal_go_out_as_the_chains(rain_w, lim):
  # the rain weight up (RAIN_CLIMB_MIN_W or more) or the Phase 133 limit on: the 648 s press and reversal of drive f4
  # frame by frame through the step - the chain's gain on every frame, no cap, no log bit; with the weight under the
  # threshold and no limit (the dry road) the same frames are cut
  rain_w = P.RAIN_CLIMB_MIN_W if rain_w is None else rain_w
  d = _cols(F4_648)
  o, low = _Unit(rain_w=rain_w, rain_lim_rate=lim), 0
  for k in range(len(d["g"])):
    g_in = d["g"][k] * 0.004
    g = _step(o, g_in, d["bus"][k], d["bus"][k], d["req"][k] / 100.0, d["sas"][k], d["s2"][k], bool(d["hga"][k]), bool(d["grip"][k]),
              bool(d["act"][k]), 49.0, bool(d["out"][k]), abs(d["tq"][k]) >= 120)
    assert g == g_in and o.pac_cap is None and not o.pac_cut
  o = _Unit(rain_w=P.RAIN_CLIMB_MIN_W * 0.99)
  for k in range(len(d["g"])):
    g_in = d["g"][k] * 0.004
    low += _step(o, g_in, d["bus"][k], d["bus"][k], d["req"][k] / 100.0, d["sas"][k], d["s2"][k], bool(d["hga"][k]), bool(d["grip"][k]),
                 bool(d["act"][k]), 49.0, bool(d["out"][k]), abs(d["tq"][k]) >= 120) < g_in
  assert low > 60
  # every frame of the two tests, under a press, in the anchor's hold, armed by a wheel-outrun passive frame: as is
  o = _Unit(rain_w=rain_w, rain_lim_rate=lim)
  _step(o, 0.6, 20, 20, 0.0, 20, 20, grip=True, out=True)
  for k in range(60):
    for kw in (dict(grip=True), dict(hand=True), dict(hga=True, grip=True), dict(hga=True), dict(hand=False)):
      assert _step(o, 0.6, **_geometry(k % 7, side=1 if k % 2 else -1), **kw) == 0.6 and o.pac_cap is None and not o.pac_cut


def test_a_let_go_in_rain_at_49_kph_with_the_angle_on_the_requests_side_is_not_lowered():
  # the shape of a let-go on a wet road (49 km/h: the rain rise cap 0.02 a frame, the chain's own climb): a press with the
  # two tests' geometry, then nobody on the wheel and the angle sent 3 deg from it on the request's side while the chain's
  # gain climbs at the rain cap. A cap of this step could never catch up with that climb; in rain there is none - the
  # chain's gain on every frame
  o = _Unit(rain_w=1.0, rain_lim_rate=0.02)
  for k in range(30):
    assert _step(o, 0.3, **_geometry(k), grip=True, v_kph=49.0) == 0.3
  g = 0.0
  for k in range(60):
    g = min(g + 0.02, 1.0)
    assert _step(o, g, 50, 50, 9.0, 20, 21, hand=k < 10 and k % 2 == 0, v_kph=49.0) == g and o.pac_cap is None and not o.pac_cut


def test_where_the_cut_ends_with_the_angle_15_to_20_deg_from_the_wheel_the_gain_comes_back_by_the_force_step_alone():
  # up to 60 km/h the chain's rise cap is 0.04 a frame: with the angle sent 15 - 20 deg from the wheel that is 0.6 - 0.8
  # gain x deg a frame. It is the floor of the way back only where the angle pulls toward the request.
  for v_kph in (30.0, 49.0, 60.0):
    for dist in (150, 170, 190, 200):
      per = math.floor(STEP / dist / 0.004 + 1e-6) * 0.004        # (0.012 at 15 deg, 0.008 from 17 deg on)
      assert per == pytest.approx(0.012 if dist <= 166 else 0.008) and per * dist <= STEP
      far = dict(n=20 + dist, b0=20 + dist, req=-3.0, w=20, s=20)
      # (1) the arming runs out under a hand that goes on (raw torque at 120 Nm or more on every frame, no flag): 0 for
      # the 200 frames, then - the geometry of test (A) still there - the force step alone
      o = _Unit()
      _step(o, 0.6, 20, 20, 0.0, 20, 20, grip=True, v_kph=v_kph)
      got = [_step(o, 0.6, **far, hand=True, v_kph=v_kph) for k in range(ARM + 30)]
      assert got[:ARM] == [0.0] * ARM and o.pac_age == ARM + 1 and o.pac_hand == 0
      assert got[ARM:] == pytest.approx([per * (k + 1) for k in range(30)])
      assert max((b - a) * dist for a, b in zip(got, got[1:])) <= STEP + 1e-9
      # (2) the bridge runs out (no hand frame for more than 20 frames), still armed, the geometry still there
      o = _Unit()
      _step(o, 0.6, 20, 20, 0.0, 20, 20, grip=True, v_kph=v_kph)
      got = [_step(o, 0.6, **far, hand=False, v_kph=v_kph) for k in range(BRIDGE + 30)]
      assert got[:BRIDGE] == [0.0] * BRIDGE and got[BRIDGE:] == pytest.approx([per * (k + 1) for k in range(30)])
      # (3) the wheel comes within a degree of the request (test (A) says no, in one angle frame or in both), the request
      # on the wheel, no request: the force step alone as well - only pull away from the request is held back
      # the same where the wheel has passed the request and the angle sent stands far beyond both (the request 0.9 or 5
      # deg from the wheel on the angle's side, the angle 9 deg or more beyond the request)
      for req, s in ((1.5, 20), (1.1, 20), (2.0, 20), (2.4, 30), (float("nan"), 20), (2.9, 20), (7.0, 22), (dist / 10.0 + 0.9, 20)):
        o = _Unit()
        _step(o, 0.6, 20, 20, 0.0, 20, 20, grip=True, v_kph=v_kph)
        assert _step(o, 0.6, **far, v_kph=v_kph) == 0.0
        frame = dict(far, req=req, s=s)
        assert not _expect(frame["n"], frame["b0"], 20, s, req, False) and not _toward(frame["n"], 20, s, req)
        got = [0.0] + [_step(o, 0.6, **frame, hand=k % 2 == 0, v_kph=v_kph) for k in range(20)]
        assert all(0.0 < b - a and (b - a) * dist <= STEP + 1e-9 for a, b in zip(got, got[1:])), (req, s, got)
      # (4) under a press with the request anchored (test (B)) past the arming: cannot be - a press arms. In the anchor's
      # hold with the request on the wheel (test (B) without a press) past the bridge: the force step alone
      o = _Unit()
      _step(o, 0.6, 20, 20, 0.0, 20, 20, grip=True, v_kph=v_kph)
      got = [_step(o, 0.6, **dict(far, req=2.0), hga=True, hand=False, v_kph=v_kph) for k in range(BRIDGE + 5)]
      assert got[:BRIDGE] == [0.0] * BRIDGE and got[BRIDGE:] == pytest.approx([per * (k + 1) for k in range(5)])
      # toward the request (the request on the angle's side of the wheel in both angle frames) the chain's rise cap stays
      # the floor: a wheel let go is pulled back as fast as without the step
      o = _Unit()
      _step(o, 0.6, 20, 20, 0.0, 20, 20, grip=True, v_kph=v_kph)
      assert _step(o, 0.6, **far, v_kph=v_kph) == 0.0
      for req in (2.0 + dist / 10.0 + 3.0, 2.0 + dist / 10.0, 2.0 + dist / 10.0 - 0.9):
        o = _Unit()
        _step(o, 0.6, 20, 20, 0.0, 20, 20, grip=True, v_kph=v_kph)
        assert _step(o, 0.6, **far, v_kph=v_kph) == 0.0
        tow = dict(far, req=req)
        assert _toward(tow["n"], 20, 20, tow["req"])
        assert [_step(o, 0.6, **tow, hand=False, v_kph=v_kph) for k in range(3)] == pytest.approx([0.04, 0.08, 0.12])
  # the one grid step a frame is the least: beyond 50 deg it is more than the force step (60 deg: 0.24 gain x deg)
  o = _Unit()
  _step(o, 0.6, 20, 20, 0.0, 20, 20, grip=True)
  assert _step(o, 0.6, 620, 620, -3.0, 20, 20) == 0.0 and _step(o, 0.6, 620, 620, 1.5, 20, 20) == pytest.approx(0.004)


def test_the_two_tests_without_a_press_on_the_frame_by_counts():
  # no flag on the frame, the step armed 8 frames ago; the last hand frame the frame before (inside the bridge) or 21
  # frames ago (past it): both tests only inside the bridge, test (B) only where the upper request is not on the bus
  # angle's side of the wheel
  rng = random.Random(11)
  n_a = n_b = n_side = n_past = 0
  for _ in range(40000):
    w = rng.randint(-3000, 3000)
    s = w + rng.choice([0, 0, rng.randint(-15, 15)])
    n = w + rng.choice([rng.randint(-25, 25), 10, -10, 11, -11, 15, -15])
    b = n + rng.choice([0, 0, 0, rng.randint(-25, 25)])
    req = ((w + rng.choice([rng.randint(-200, 200), rng.randint(-30, 30), 10, -10, 9, -9, 11, -11, 1, -1, 0])) / 10.0
           + rng.choice([0.0, 0.03, -0.03]))
    hga, here = rng.random() < 0.5, rng.random() < 0.7
    s_in = None if rng.random() < 0.1 else s
    s_e = w if s_in is None else s
    o = _Unit()
    o.pac_age, o.pac_hand, o.pac_cap, o.pac_cut = 7, (0 if here else BRIDGE), None, False
    want = _expect(n, b, w, s_e, req, hga, grip=False, here=here) and here
    g = _step(o, 0.5, n, b, req, w, s_in, hga, hand=False)
    assert g == (0.0 if want else 0.5), (w, s_in, n, b, req, hga, here)
    assert o.pac_age == 8 and o.pac_hand == (1 if here else BRIDGE + 1)
    far = _far(n, b, w, s_e)
    n_a += want and not hga; n_b += want and hga; n_side += far and hga and here and not want; n_past += far and hga and not here
    # past the bridge every frame is the chain's whatever the request; under a press an anchored one is 0 wherever it is
    assert here or g == 0.5
    if far and hga:
      assert _step(_Unit(), 0.5, n, b, req, w, s_in, hga, grip=True) == 0.0
  assert n_a > 1000 and n_b > 1500 and n_side > 1000 and n_past > 1500


def test_f4_248_the_request_0_4_deg_across_the_wheel_is_not_a_pull_away():
  # index 24554 (248.40 s, 25 km/h), 90 frames after a press, raw torque -98 Nm, the chain's gain 1.000: the bus angle
  # 16.1 deg is 1.8 / 1.1 deg beyond the wheel (14.3 / 15.0) and the request 13.89 deg, 0.4 deg across steeringAngleDeg.
  frame = dict(n=161, b0=161, req=13.892, w=143, s=150)
  for hand in (False, True):                  # nobody on the wheel as logged, or a hand / a shock of 120 Nm on that frame
    o = _Unit()
    _step(o, 1.0, 143, 143, 14.3, 143, 150, grip=True)
    for k in range(89):
      _step(o, 1.0, 143, 143, 14.3, 143, 150, hand=False)
    assert _step(o, 1.0, **frame, hand=hand) == 1.0 and not o.pac_cut and o.pac_age == 90
    # the request a degree across the wheel in both frames (13.3 deg): with no hand frame within the bridge as is, with one 0
    assert _step(o, 1.0, **dict(frame, req=13.3), hand=hand) == (0.0 if hand else 1.0)
    # ... a degree across STEERING_ANGLE_2 but 0.9 across steeringAngleDeg: no test - the way back after the frame at 0
    # (the bus angle 1.8 deg from the wheel: 0.108), the chain's gain where nothing was cut
    assert _step(o, 1.0, **dict(frame, req=13.4), hand=hand) == pytest.approx(_back(0.0, 18, 0.04, 1.0) if hand else 1.0)
    assert _back(0.0, 18, 0.04, 1.0) == pytest.approx(0.108)


def test_a_road_shock_within_two_seconds_after_a_press_lowers_nothing_the_two_tests_do_not():
  o = _Unit()
  _step(o, 0.5, 20, 20, 0.0, 20, 20, grip=True)                     # the last press frame
  for k in range(100):
    assert _step(o, 0.5, 29, 29, -3.0, 20, 20, hand=False) == 0.5
  # a shock (raw torque at 120 Nm or more, no flag) 101 frames after the press with the bus angle 0.9 deg from the wheel:
  # as is, on the shock frame and after it
  assert _step(o, 0.5, 29, 29, -3.0, 20, 20, hand=True) == 0.5
  assert [_step(o, 0.5, 29, 29, -3.0, 20, 20, hand=False) for k in range(BRIDGE + 5)] == [0.5] * (BRIDGE + 5)
  # the request anchored (the hold) with both angles 1.5 deg beyond the wheel, no hand frame within the bridge: as is
  assert [_step(o, 0.5, 35, 35, 2.0, 20, 20, hga=True, hand=False) for k in range(5)] == [0.5] * 5
  # a shock frame there with the request on the bus angle's side of the wheel: as is; with the request on the wheel: 0 on it
  # and for its bridge (test (B) needs a hand frame), then the way back (1.5 deg from the wheel: 0.120 a frame)
  assert _step(o, 0.5, 35, 35, 3.5, 20, 20, hga=True, hand=True) == 0.5
  got = [_step(o, 0.5, 35, 35, 2.0, 20, 20, hga=True, hand=k == 0) for k in range(BRIDGE + 3)]
  assert got == [0.0] * (BRIDGE + 1) + [pytest.approx(0.12), pytest.approx(0.24)] and o.pac_age == 155
  assert [_step(o, 0.5, 20, 20, 2.0, 20, 20, hand=False) for k in range(3)] == pytest.approx([0.36, 0.48, 0.5]) and o.pac_cap is None
  # the angles of test (A): as they are before the shock frame, 0 on it and for its bridge
  assert [_step(o, 0.5, **_geometry(k), hand=k == 3) for k in range(8)] == [0.5] * 3 + [0.0] * 5
  # more than 2 s after the last press frame the same shocks change nothing
  o = _Unit()
  _step(o, 0.5, 20, 20, 0.0, 20, 20, grip=True)
  for k in range(ARM):
    assert _step(o, 0.5, 20, 20, 0.0, 20, 20, hand=False) == 0.5
  assert [_step(o, 0.5, **_geometry(k), hand=True) for k in range(40)] == [0.5] * 40 and not o.pac_cut
  assert [_step(o, 0.5, 35, 35, 2.0, 20, 20, hga=True, hand=True) for k in range(40)] == [0.5] * 40 and not o.pac_cut


def test_the_request_anchored_under_a_press_is_cut_wherever_the_request_is():
  # test (B) as before: the press flag set, the request anchored on the wheel, both angles 1.5 deg behind a wheel the hand
  # moves - 0 whether the upper request is on the bus angle's side, on the wheel or far across it
  for req in (3.5, 2.0, 1.6, -9.0):
    o = _Unit()
    for k in range(30):
      assert _step(o, 0.056, 35, 35, req, 20, 20, hga=True, grip=True) == 0.0 and o.pac_cut
    # the bus angle within a degree again (0.9 deg: the force step allows 0.220): the chain's gain, press or not
    assert _step(o, 0.056, 29, 29, req, 20, 20, hga=True, grip=True) == 0.056 and o.pac_cap is None
    assert _step(o, 0.056, 29, 29, req, 20, 20, hga=True, grip=True) == 0.056
  # not anchored, the request on the bus angle's side: as is under the same press
  assert _step(_Unit(), 0.056, 35, 35, 3.5, 20, 20, grip=True) == 0.056
  # the anchor's hold after the last hand frame, the request on the wheel: inside the bridge as under the press, then
  # (past the bridge test (B) is over) the way back
  o = _Unit()
  _step(o, 0.2, 35, 35, 2.0, 20, 20, hga=True, grip=True)
  got = [_step(o, 0.2, 35, 35, 2.0, 20, 20, hga=True, hand=False) for k in range(BRIDGE + 4)]
  assert got == [0.0] * BRIDGE + [pytest.approx(0.12), 0.2, 0.2, 0.2]


def test_in_the_anchors_hold_after_a_press_the_request_on_the_bus_angles_side_is_not_cut():
  # a let-go: the flag is off, the hold still anchors the request, the freed wheel runs away from a bus angle that stands
  # 1.3 deg or more from it. The upper request on the bus angle's side of the wheel in a frame: the angle pulls toward it -
  # as is. On the wheel or across it in both frames: 0, as under the press. (request, steeringAngleDeg, STEERING_ANGLE_2
  # in 0.1 deg counts, the bus angle above both; and the mirror image)
  for hand in (True, False):                      # a hand frame by the raw torque, or a frame inside the bridge
    for side in (1, -1):
      for req_c, w, s, cut in ((20, 20, 20, True), (-90, 20, 20, True), (19, 20, 20, True), (21, 20, 20, False), (35, 20, 20, False),
                               (90, 20, 20, False), (21, 20, 22, False), (21, 22, 20, False), (20, 20, 22, True), (22, 22, 22, True),
                               (23, 22, 22, False)):
        n = max(w, s) + 13
        if side < 0:
          req_c, w, s, n = -req_c, -w, -s, -n
        o = _Unit()
        _step(o, 0.2, w, w, w / 10.0, w, s, hga=True, grip=True)                   # the last press frame
        g = _step(o, 0.2, n, n, req_c / 10.0, w, s, hga=True, hand=hand)
        assert g == (0.0 if cut else 0.2) and o.pac_cut == cut, (hand, side, req_c, w, s)
        # the same frame under the press is 0 wherever the request is
        assert _step(_Unit(), 0.2, n, n, req_c / 10.0, w, s, hga=True, grip=True) == 0.0
  # after a cut in the hold, the request moving to the bus angle's side: not cut any more, the way back (1.5 deg from the
  # wheel: 0.120 a frame)
  o = _Unit()
  _step(o, 0.6, 20, 20, 2.0, 20, 20, hga=True, grip=True)
  assert _step(o, 0.6, 35, 35, 2.0, 20, 20, hga=True, hand=False) == 0.0
  assert [_step(o, 0.6, 35, 35, 8.0, 20, 20, hga=True, hand=False) for k in range(3)] == pytest.approx([0.12, 0.24, 0.36]) and o.pac_cut


def _up(v_kph, rain_w=0.0):
  dry = float(np.interp(v_kph, P.ACIGAIN_RATE_UP_CAP_SPEEDS_KPH, P.ACIGAIN_RATE_UP_CAP_V))
  return dry + min(rain_w, 1.0) * (float(np.interp(v_kph, P.ACIGAIN_RATE_UP_CAP_SPEEDS_KPH, P.ACIGAIN_RATE_UP_CAP_RAIN_V)) - dry)


@pytest.mark.parametrize("v_kph,rain_w,lim", [(30.0, 0.0, None), (60.0, 0.0, None), (72.0, 0.0, None), (80.0, 0.0, None), (100.0, 0.0, None),
                                              (130.0, 0.0, None), (50.0, 1.0, 0.02), (100.0, 1.0, 0.008), (80.0, 0.5, 0.03), (80.0, 0.5, 0.004),
                                              (90.0, 0.0005, None), (90.0, 1.0, 0.001)])
def test_the_way_back_is_never_slower_than_the_37a_rise_cap_of_the_speed_and_never_above_the_chains_gain(v_kph, rain_w, lim):
  # the force step at 0: what is left is the floor of the way back toward the request, the chain's own rise cap (the cut
  # is made on the dry road; with rain_w / lim, rain begins on the frame after it: the rain rise cap). Away from the
  # request, or with the angle sent on the wheel, the floor is one grid step a frame
  P.PULL_AWAY_CUT_FORCE_STEP_C = 0.0
  up = _up(v_kph, rain_w if rain_w >= P.RAIN_CLIMB_MIN_W else 0.0)
  if lim is not None:
    up = min(up, lim)
  assert {(30.0, 0.0): 0.04, (60.0, 0.0): 0.04, (100.0, 0.0): 0.012, (130.0, 0.0): 0.012, (50.0, 1.0): 0.02, (100.0, 1.0): 0.008}.get(
    (v_kph, rain_w), up) == pytest.approx(up)
  up = max(up, 0.004)                       # (one grid step a frame at least)
  for slow in (dict(n=20, b0=20, req=0.0, w=20, s=20, grip=True), _NEAR):
    o = _Unit()
    _step(o, 0.6, 20, 20, 0.0, 20, 20, grip=True, v_kph=v_kph)
    assert _step(o, 0.6, **_geometry(0), v_kph=v_kph) == 0.0
    o.rain_w, o.rain_lim_rate = rain_w, lim
    assert [_step(o, 0.6, **slow, v_kph=v_kph) for k in range(3)] == pytest.approx([0.004, 0.008, 0.012])
  # the climbing frames: the bus angle half a degree beyond the wheel on the request's side, under a press or on a hand
  # frame by the raw torque
  for climb in (dict(_TOW, grip=True), _TOW):
    o = _Unit()
    _step(o, 0.6, 20, 20, 0.0, 20, 20, grip=True, v_kph=v_kph)
    for k in range(5):
      assert _step(o, 0.6, **_geometry(k), v_kph=v_kph) == 0.0
    o.rain_w, o.rain_lim_rate = rain_w, lim
    last, got = 0.0, []
    for k in range(400):
      chain = 0.6 if k < 3 else 0.9           # (the chain's own gain moves on meanwhile)
      g = _step(o, chain, **climb, v_kph=v_kph)
      got.append(g)
      # on the 0.004 grid, at most the cap above the gain sent last and less than a grid step under it, never above the chain's
      assert g <= chain and g - last <= up + 1e-9 and abs(g / 0.004 - round(g / 0.004)) < 1e-6
      assert g == chain or g - last > up - 0.004 - 1e-9, (k, g, last)
      assert o.pac_cut == (g < chain) and (o.pac_cap is None) == (g == chain)
      last = g
    n_low = sum(1 for g in got if g < 0.9)
    assert got[-1] == 0.9 and 0 < n_low <= 0.9 / (int(up / 0.004 + 1e-6) * 0.004) + 1
    if (v_kph, rain_w) == (100.0, 0.0):
      assert got[:4] == pytest.approx([0.012, 0.024, 0.036, 0.048]) and n_low == 74
    if (v_kph, rain_w) == (60.0, 0.0):
      assert got[:4] == pytest.approx([0.04, 0.08, 0.12, 0.16]) and n_low == 22


def test_the_climb_back_follows_a_falling_chain_gain_restarts_at_a_new_cut_and_ends_at_a_passive_frame():
  P.PULL_AWAY_CUT_FORCE_STEP_C = 0.0       # (the rise cap alone, toward the request: 0.04 a frame at this speed)
  o = _Unit()
  _step(o, 0.6, 20, 20, 0.0, 20, 20, grip=True)
  assert _step(o, 0.6, **_geometry(0)) == 0.0
  assert _step(o, 0.6, **_TOW) == pytest.approx(0.04) and _step(o, 0.6, **_TOW) == pytest.approx(0.08)
  assert _step(o, 0.02, **_TOW) == 0.02 and o.pac_cap is None        # the chain's gain under the climb: the chain's, climb over
  assert _step(o, 0.6, **_TOW) == 0.6
  assert _step(o, 0.6, **_geometry(0)) == 0.0 and _step(o, 0.6, **_TOW) == pytest.approx(0.04)
  assert _step(o, 0.6, **_geometry(0)) == 0.0                                       # a new cut during the climb
  # a frame of the two tests with the chain's gain at 0 is not a cut and starts no climb
  assert _step(o, 0.0, **_geometry(0)) == 0.0 and not o.pac_cut and o.pac_cap is None
  assert _step(o, 0.6, **_TOW) == 0.6
  # a passive frame (also one of the tests' geometry) passes what it gets and ends the climb
  assert _step(o, 0.6, **_geometry(0)) == 0.0 and _step(o, 0.6, **_TOW) == pytest.approx(0.04)
  assert _step(o, 0.6, **_geometry(0), act=False) == 0.6 and o.pac_cap is None and not o.pac_cut
  assert _step(o, 0.6, **_TOW) == 0.6
  # no gain on the frame (the camera's own goes out), a non-finite angle: as is
  assert _step(o, None, **_geometry(0)) is None
  assert _gain(o, 0.6, float("nan"), 3.5, -3.0, 2.0, 2.0, False, False, True, True, 20.0) == 0.6
  assert _gain(o, 0.6, 3.5, 3.5, -3.0, float("inf"), 2.0, False, False, True, True, 20.0) == 0.6
  # a request that is no number: test (A) says no; test (B) does not ask under a press and says no in the hold after it
  assert _gain(o, 0.6, 3.5, 3.5, float("nan"), 2.0, 2.0, False, False, True, True, 20.0) == 0.6
  assert _gain(o, 0.6, 3.5, 3.5, float("nan"), 2.0, 2.0, True, False, True, True, 20.0) == 0.6
  assert _gain(o, 0.6, 3.5, 3.5, float("nan"), 2.0, 2.0, True, True, True, True, 20.0) == 0.0
  # a gain that is no number is passed as it is, on a frame of a test and on a climbing frame (the frame fails as without the step)
  nan = float("nan")
  assert _gain(o, nan, 3.5, 3.5, 2.0, 2.0, 2.0, True, True, True, True, 20.0) is nan and o.pac_cap is None and not o.pac_cut
  assert _step(o, 0.6, **_geometry(0), grip=True) == 0.0 and _step(o, nan, **_TOW, grip=True) is nan and o.pac_cap is None
  assert _step(o, float("inf"), **_geometry(0), grip=True) == float("inf")
  assert _step(o, 0.6, 20, 20, 0.0, 20, 20, act=False) == 0.6
  # the other side: the mirror image is the same step
  o = _Unit()
  _step(o, 0.6, 20, 20, 0.0, 20, 20, grip=True)
  assert _step(o, 0.6, **_geometry(0, side=-1)) == 0.0


def test_kill_and_the_phase_145_clones_get_the_gain_back_and_no_state():
  for o, on in ((_Unit(), False), (_Unit(kind="p138"), True)):
    P.PULL_AWAY_CUT = on
    before = dict(vars(o))
    for k in range(50):
      g_in = 0.1 + 0.01 * k
      assert _step(o, g_in, **_geometry(k), grip=k < 5, hga=True) is g_in
    assert vars(o) == dict(before, wheel_outrun_passive=False)


# ====================================================================== drives through the whole controller
LOG = {}                # id(controller) -> what the step got and gave, per frame
NO_S2 = dict(on=False)  # this frame arrives without STEERING_ANGLE_2 (fixture rec)


def _plain(cc):
  """every plain value of a controller but the step's own (histories as tuples, a Phase 145 clone by its own plain values).
  Two log values of later phases of the same build follow the gain sent, which this step lowers: of Phase 205's record
  (gain_log) the three places before the step and every cause bit but the count-form cap's are kept, the fourth place
  (the gain sent) is not; Phase 204's flag hcc_bound (its cap, the min after this step, lowered the gain it got) is left
  out - nothing in the chain reads either (test_phase205.py pins them with this step on)"""
  out = {}
  for k, v in vars(cc).items():
    if k in PAC or k == 'hcc_bound':
      continue
    if k == 'gain_log':
      out[k] = (v[0] & 0xFFFFFF, v[1] & ~ccmod.GC_HOLD_COUNTS)
      continue
    if v is None or isinstance(v, (bool, int, float, str, tuple)):
      out[k] = v
    elif isinstance(v, (list, deque)):
      out[k] = tuple(v)
    elif isinstance(v, C):
      out[k] = _plain(v)
  return out


def _same(a, b):
  return a == b or repr(a) == repr(b)      # (NaN equals NaN)


@pytest.fixture
def rec(monkeypatch):
  """every controller (not the clones of Phase 145, which do not run the step) records what the step got and gave, and
  that the call left every other value of the controller as it was; a frame flagged in NO_S2 arrives without
  STEERING_ANGLE_2"""
  real, frame = C._pull_away_cut, C.create_canfd_msgs

  def cut(self, gain_tx, bus_tx, b0, req, wheel, s2, anchored, grip, hand, active, v_ego):
    main = self.p145_kind is None
    before = _plain(self) if main else None
    g, n = real(self, gain_tx, bus_tx, b0, req, wheel, s2, anchored, grip, hand, active, v_ego)
    assert n is bus_tx
    if main:
      assert _same(before, _plain(self))
      LOG.setdefault(id(self), []).append(dict(g0=gain_tx, g=g, n=bus_tx, b0=b0, req=req, wheel=wheel, s2=s2, hga=bool(anchored), grip=bool(grip),
                                               hand=bool(hand), act=bool(active), v=v_ego, out=bool(self.wheel_outrun_passive)))
    return g, n

  def msgs(self, a, b, c, d, e, hud, CS, CC):
    if NO_S2["on"]:
      CS.mdps_angle_2 = None
    return frame(self, a, b, c, d, e, hud, CS, CC)

  monkeypatch.setattr(C, "_pull_away_cut", cut)
  monkeypatch.setattr(C, "create_canfd_msgs", msgs)
  LOG.clear(); NO_S2["on"] = False
  yield
  LOG.clear(); NO_S2["on"] = False


class _Road:
  """the wheel, the driver and the request of a drive. Free, the wheel follows the bus angle (4 frames of delay, a first-order
  lag, at most 0.3 deg a frame and under the governor's allowance of the speed: a free wheel is no wheel-outrun passive); it
  never reads the gain, so it is the same wheel with the switch on and off. The two
  sensors differ by a constant and, while the wheel moves, by its speed (up to 1.2 deg): steeringAngleDeg as carState
  carries it, STEERING_ANGLE_2 as the CAN parser gives it. The request moves between curves, the pre-turn add and the
  avoidance share come and go. One event per stretch of 120 - 320 frames:
    shock   1 - 3 frames of 125 - 340 Nm, the wheel jumps up to 0.5 deg with it (no press flag)
    stand   the wheel does not follow for 70 frames
    flip    the wheel stands, the request goes 3 deg to one side of it and then jumps 4 - 9 deg to the other side
    press   a hand ramps to 450 - 600 Nm, holds and turns the wheel at up to 0.3 deg a frame, then lets go
    grab    10 frames of 450 Nm on a standing wheel
    swerve  the 648 s pattern: 500 Nm and the wheel 8 - 18 deg away at 0.4 deg a frame, then the torque falls to nothing,
            stays there for 12 - 25 frames and builds up the other way while the wheel unwinds at 0.5 - 0.9 deg a frame all
            the time (at speed as much slower as the governor's allowance is under 0.75 deg a frame), 5 - 15 deg past where
            it started; held there, then let go
    letgo   the 977 s pattern: in a curve the hand holds the wheel 2 - 5 deg tighter than the request, then loosens (the
            torque falls to 150 Nm and fades) while the wheel runs toward 0 at 0.35 deg a frame, then follows again
  hands=False: only the first three. On some stretches a blinker, a few frames with lateral off, frames without
  STEERING_ANGLE_2 (gaps=True, with the fixture rec); a rejected echo on 0.2 % of the frames; rain: the wiper from the start."""
  def __init__(self, seed, v_kph, allow, hands=True, rain=False, gaps=False):
    self.rng, self.v, self.allow, self.hands, self.rain, self.gaps = random.Random(seed), v_kph, allow, hands, rain, gaps
    self.base = self.corner = self.share = self.w = self.diff = 0.0
    self.base_t = self.corner_t = self.share_t = 0.0
    self.bias = self.rng.uniform(-0.3, 0.3)
    self.past = [0.0] * 4
    self.ev, self.left, self.t, self.p = "none", 0, 0, {}

  def frame(self):
    rng = self.rng
    if self.left <= 0:
      self.left, self.t = rng.randint(120, 320), 0
      self.ev = rng.choice(["none", "shock", "shock", "stand", "flip", "flip"]
                           + (["press", "press", "grab", "swerve", "swerve", "swerve", "letgo", "letgo"] if self.hands else []))
      self.base_t = rng.choice([0.0, 2.0, -2.0, 6.0, -6.0, 9.0, -9.0])
      self.corner_t = rng.choice([0.0, 0.0, 1.0, -1.0, 0.5, -0.5])
      self.share_t = rng.choice([0.0, 0.8, -0.8, 1.6, -1.6, 3.0, -3.0])
      self.p = dict(sg=rng.choice([1.0, -1.0]), amp=rng.uniform(125.0, 340.0), ln=rng.randint(1, 3), hard=rng.uniform(450.0, 600.0),
                    rate=rng.choice([0.0, 0.05, -0.05, 0.15, -0.15, 0.3, -0.3]), hold=rng.randint(40, 110), far=rng.uniform(8.0, 18.0),
                    back=rng.uniform(0.5, 0.9) * min(1.0, self.allow / 0.75), beyond=rng.uniform(5.0, 15.0), turn=rng.randint(12, 25),
                    tight=rng.uniform(2.0, 5.0),
                    jump=rng.uniform(4.0, 9.0), blink=rng.random() < 0.12, lat_off=rng.random() < 0.06, gap=self.gaps and rng.random() < 0.2,
                    w0=self.w, ph=0, t0=0)
    self.left -= 1; self.t += 1
    t, p, ev, w0 = self.t, self.p, self.ev, self.w
    sg = p["sg"]
    step = 0.03
    if ev == "flip" and 20 <= t < 55:
      self.base_t, step = (p["w0"] if t == 20 else self.base_t), 0.06
      if t == 20:
        p["w0"] = self.w
        self.base_t = self.w + sg * 3.0
    elif ev == "flip" and t == 55:
      self.base = self.base_t = p["w0"] - sg * p["jump"]
    self.base += max(min(self.base_t - self.base, step), -step)
    self.corner += max(min(self.corner_t - self.corner, 0.01), -0.01)
    self.share += max(min(self.share_t - self.share, 0.1), -0.1)
    tq, held = rng.uniform(-30.0, 30.0), False
    if ev == "shock" and 30 <= t < 30 + p["ln"]:
      tq = sg * p["amp"]
      if t == 30:
        self.w += rng.choice([1.0, -1.0]) * 0.1 * rng.randint(0, 5)
    elif (ev == "stand" and 20 <= t < 90) or (ev == "flip" and 20 <= t < 80):
      held = True
    elif ev == "grab" and 30 <= t < 40:
      tq, held = sg * 450.0, True
    elif ev == "press" and 30 <= t < 54 + p["hold"]:
      held = True
      tq = sg * p["hard"] * min((t - 29) / 8.0, 1.0, (54 + p["hold"] - t) / 8.0)
      if 38 <= t < 38 + p["hold"] // 2:
        self.w += p["rate"]
    elif ev == "swerve" and t >= 30 and p["ph"] < 4:
      held = True
      if p["ph"] == 0:                       # out
        tq = sg * 500.0 * min((t - 29) / 6.0, 1.0)
        self.w += sg * 0.4
        if abs(self.w - p["w0"]) >= p["far"]:
          p["ph"], p["t0"] = 1, t
      elif p["ph"] == 1:                     # the reversal: the torque falls to nothing in 6 frames, stays there for 12 - 25 and
        x = t - p["t0"]                      # builds up the other way over 12, the wheel already on its way back all the time
        tq += sg * 500.0 * (max(1.0 - x / 6.0, 0.0) - min(max((x - 6 - p["turn"]) / 12.0, 0.0), 1.0))
        self.w -= sg * p["back"]
        if sg * (self.w - p["w0"]) <= -p["beyond"]:
          p["ph"], p["t0"] = 2, t
      elif p["ph"] == 2:                     # held on the other side
        tq = -sg * 450.0
        if t - p["t0"] >= 30:
          p["ph"], p["t0"] = 3, t
      else:                                  # let go
        tq = -sg * 450.0 * (1.0 - (t - p["t0"]) / 8.0)
        if t - p["t0"] >= 8:
          p["ph"] = 4
    elif ev == "letgo" and t >= 30 and p["ph"] < 3:
      held = True
      side = 1.0 if self.base_t > 0 else (-1.0 if self.base_t < 0 else sg)
      if p["ph"] == 0:                       # the hand takes the wheel to the request and a little tighter
        tq = side * 450.0 * min((t - 29) / 6.0, 1.0)
        tgt = self.base + side * p["tight"]
        self.w += max(min(tgt - self.w, 0.15), -0.15)
        if t >= 80:
          p["ph"], p["t0"] = 1, t
      elif p["ph"] == 1:                     # loosening: still some torque toward the curve, the wheel runs to centre
        tq = side * max(450.0 - 30.0 * (t - p["t0"]), 150.0 - 5.0 * (t - p["t0"] - 10), 0.0)
        self.w -= side * 0.35 if side * self.w > 0.0 else 0.0
        if t - p["t0"] >= 28 or side * self.w <= 0.0:
          p["ph"] = 3
    if not held:
      lim = min(0.3, 0.9 * self.allow)
      self.w += max(min(0.01 / 0.07 * (self.past[0] - self.w), lim), -lim)
    self.diff += 0.3 * (max(min(12.0 * (self.w - w0), 1.2), -1.2) - self.diff)
    NO_S2["on"] = bool(p["gap"] and 25 <= t < 75)
    kw = dict(v=self.v * KPH, tq=tq, wheel=_sas(int(round(self.w * 10.0))), mdps_angle_2=_s2(int(round((self.w + self.bias + self.diff) * 10.0))),
              cmd=self.base + self.corner, corner_ahead_add_deg=self.corner, lane_avoid_withheld_deg=self.share, cruise_enabled=True,
              lane_prob_min=1.0, lfa_state=0, blinker=bool(p["blink"] and 10 <= t < 100), lat_active=not (p["lat_off"] and 100 <= t < 112),
              tx_rejected=rng.random() < 0.002)
    if self.rain:
      kw.update(wiper=True, wiper_mode=2)
    return kw

  def sent(self, act, bus):
    self.past.append(bus if act else self.w); self.past.pop(0)


def _allow(cc, v_kph):
  """the governor's allowance of the speed, deg a frame"""
  return float(min(get_max_angle_delta_vm(max(v_kph * KPH, 1.0), cc.BASELINE_VM, cc.params), cc.params.ANGLE_LIMITS.MAX_ANGLE_RATE))


def _msg(s):
  m = s.lkas_alt()
  act = m["LKAS_ANGLE_ACTIVE"] == 2
  return act, float(m["ADAS_StrAnglReqVal"]), (float(m["ADAS_ACIAnglTqRedcGainVal"]) if act else 0.0)


def _but_gain(msgs):
  return [(n, b, {k: v for k, v in d.items() if not (n == "LKAS_ALT" and k == "ADAS_ACIAnglTqRedcGainVal")}) for n, b, d in msgs]


def _pair(seed, n, v_kph, **kw):
  """two controllers frame by frame on the same wheel, PULL_AWAY_CUT on and off (fixture rec). Asserted on every frame: every
  message but the gain is the same; the gain with the switch is not above the one without, nor is gain x |bus - wheel| in
  either angle frame; every value of the controller but the step's own is the same; the controller without the switch
  has no state of the step; the log bit is set exactly where the gain is lower; the hand the step is given is the EPS
  flag, driver_pressed or raw torque at 120 Nm or more; the gain is 0 exactly on the armed frames of the two tests with a
  hand now or within the bridge (test (B) without a press on the frame only with the request not on the bus angle's side
  of the wheel; the arming, the hand and the tests recomputed here from what the step was given); any other lower gain is
  the way back that follows such a frame: on every frame lowered now or the frame before (a frame of the way back, its
  last one included) the gain's rise times the distance (the farther angle frame, 0.1 deg counts, 1 at least) is at most
  the force step - or, only where the request is on the angle's side of the wheel in both angle frames and the frame is not
  one of the two tests' geometry, what the 37a rise cap gives on that frame (elsewhere a grid step at least) - and the
  gain's rise at most the gain step; and a frame still held down is not under both by a grid step or more: the way back
  is not slower than the rule either. Nothing is cut past the bridge. In rain (the rain weight up or the Phase 133 limit
  on) no frame is cut, and a way back still on rises by the rain rise cap at most. Returns the counts (step: the largest such rise x distance, gain x counts; over: the frames of
  the way back where it is above the force step - the rise cap's; far: frames of the way back with the angle 10 deg or
  more from the wheel and no pull toward the request; wet_low: lowered frames in rain; rise / off_rise: the largest one-frame rise of gain x
  distance, the angle's motion included, on a frame of the way back / of the controller without the step in the drive)."""
  LOG.clear()
  on, off = Sim(), Sim()
  road = _Road(seed, v_kph, _allow(on.cc, v_kph), **kw)
  c = dict(frames=0, act=0, grip=0, out=0, armed=0, low=0, cut=0, cut_a=0, cut_b=0, climb=0, alone=0, alone_any=0, side=0, unarmed=0, no_s2=0,
           rain=0, rej=0, blink=0, shock=0, deficit=0.0, raw=0, bridge=0, past=0, back=0, near=0, hold=0, nobody=0, climb_past=0,
           climb_press=0, rise=0.0, over=0, off_rise=0.0, step=0.0, far=0, wet_low=0, wet_test=0)
  age, away, prev_low, g_prev, f_prev, f0_prev = 10 ** 6, 10 ** 6, False, 0.0, 0.0, 0.0
  for k in range(n):
    f = road.frame()
    P.PULL_AWAY_CUT = True
    m1 = on.step(**f)
    P.PULL_AWAY_CUT = False
    m0 = off.step(**f)
    assert _but_gain(m1) == _but_gain(m0)
    (act, bus, g1), (act0, bus0, g0) = _msg(on), _msg(off)
    assert (act, bus) == (act0, bus0) and g1 <= g0
    for x in (f["wheel"], f["mdps_angle_2"]):
      assert g1 * abs(bus - x) <= g0 * abs(bus - x)
    assert _same(_plain(on.cc), _plain(off.cc)) and not PAC & set(vars(off.cc)) and PAC <= set(vars(on.cc))
    low = g1 < g0
    assert on.cc.mdps_zero_flags == off.cc.mdps_zero_flags | (ccmod.MZF_PULL if low else 0) and not off.cc.mdps_zero_flags & ccmod.MZF_PULL
    r, r0 = LOG[id(on.cc)], LOG[id(off.cc)]
    assert len(r) == len(r0) == k + 1
    r, r0 = r[-1], r0[-1]
    # the step got the same frame in both, and the gain it got is the message gain of the controller without it
    assert _same({a: b for a, b in r.items() if a != "g"}, {a: b for a, b in r0.items() if a != "g"}) and r0["g"] is r0["g0"]
    assert not r["act"] or r["g0"] is None or (act and r["g0"] == g0 and r["g"] == g1)
    assert r["hand"] == (r["grip"] or abs(f["tq"]) >= P.FAST_RETURN_NM)
    age = 0 if (r["grip"] or r["out"]) else age + 1
    away = 0 if r["hand"] else away + 1
    armed, here = age <= ARM, away <= BRIDGE
    cn, cb, cw = int(round(r["n"] * 10.0)), int(round(r["b0"] * 10.0)), int(round(r["wheel"] * 10.0))
    cs = cw if r["s2"] is None else int(round(r["s2"] * 10.0))
    live = r["act"] and r["g0"] is not None
    cond = live and here and _expect(cn, cb, cw, cs, r["req"], r["hga"], r["grip"], here)
    dist = _dist(cn, cw, cs)
    wet = on.cc.rain_w >= P.RAIN_CLIMB_MIN_W or on.cc.rain_lim_rate is not None
    c["wet_low"] += bool(low and wet); c["wet_test"] += bool(wet and armed and cond and g0 > 0.0)
    if armed and cond and not wet:
      assert r["g"] == 0.0
    if low and wet:
      # rain: no cut; only a way back that was on goes on, by the rain rise cap at most
      up_wet = _up(v_kph, on.cc.rain_w if on.cc.rain_w >= P.RAIN_CLIMB_MIN_W else 0.0)
      up_wet = max(up_wet if on.cc.rain_lim_rate is None else min(up_wet, on.cc.rain_lim_rate), 0.004)
      assert prev_low and 0.0 < g1 - g_prev <= up_wet + 1e-6
    if low:
      if g1 == 0.0:
        assert armed and cond and here and not wet   # (nothing is cut past the bridge, nothing in rain)
        c["cut"] += 1; c["cut_a"] += not r["hga"]; c["cut_b"] += r["hga"]
        c["past"] += not here
      else:
        assert prev_low                  # the way back follows a lowered frame
        c["climb"] += 1; c["climb_past"] += not here; c["climb_press"] += r["grip"]
        # ... and is not slower than the rule: the next grid step would be above the force step or the gain step (in rain
        # the rise cap, a grid step at least)
        assert (g1 + 0.004 - g_prev) * dist > STEP - 1e-6 or g1 + 0.004 > g_prev + (0.004 if wet else GAIN) - 1e-6
      c["deficit"] += g0 - g1
      c["raw"] += r["hand"] and not r["grip"]; c["bridge"] += here and not r["hand"]
    if prev_low and live and act and g1 > 0.0:
      # a frame of the way back (held down still, or its last frame): the gain's rise x distance is the force step at
      # most, or - toward the request only - what the rise cap of the speed gives on this frame (elsewhere one grid
      # step); the gain's rise the gain step at most
      step = (g1 - g_prev) * dist
      tow = _toward(cn, cw, cs, r["req"]) and not _expect(cn, cb, cw, cs, r["req"], r["hga"], r["grip"], True)
      assert step <= max(STEP, (_up(v_kph) if tow else 0.004) * dist) + 1e-6, (k, g_prev, g1, dist)
      c["far"] += bool(dist >= 100 and not tow)
      assert g1 - g_prev <= max(_up(v_kph), GAIN) + 1e-6
      c["step"] = max(c["step"], step); c["over"] += step > STEP + 1e-6
      c["rise"] = max(c["rise"], g1 * dist - f_prev)
      c["back"] += not low
    c["off_rise"] = max(c["off_rise"], g0 * dist - f0_prev) if (act and live) else c["off_rise"]
    # an armed frame of test (A) with no hand frame within the bridge: not cut
    c["nobody"] += bool(live and armed and not here and g0 > 0.0 and not r["hga"] and _expect(cn, cb, cw, cs, r["req"], False))
    # the anchor's hold with the request on the bus angle's side of the wheel, a hand frame now or within the bridge: as is
    c["hold"] += bool(live and armed and here and g0 > 0.0 and r["hga"] and not r["grip"] and _far(cn, cb, cw, cs) and not cond)
    # an armed frame of test (A)'s angles whose request is less than a degree across the wheel: as is
    c["near"] += bool(live and armed and here and g0 > 0.0 and not r["hga"] and not cond and _far(cn, cb, cw, cs)
                      and (cn - cw) * (r["req"] * 10.0 - cw) < 0 and (cn - cs) * (r["req"] * 10.0 - cs) < 0)
    # the frames the step leaves alone on purpose
    sent_only = (live and g0 > 0.0 and _expect(cn, cn, cw, cs, r["req"], r["hga"], r["grip"], True)
                 and not _expect(cn, cb, cw, cs, r["req"], r["hga"], r["grip"], True))
    on_req_side = live and g0 > 0.0 and not r["hga"] and _far(cn, cb, cw, cs) and not _expect(cn, cb, cw, cs, r["req"], False)
    assert not (sent_only or on_req_side) or g1 == g0 or (prev_low and g1 > 0.0)
    c["frames"] += 1; c["act"] += act; c["grip"] += r["grip"]; c["out"] += r["out"]; c["armed"] += armed; c["low"] += low
    c["alone"] += bool(sent_only and armed); c["alone_any"] += bool(sent_only); c["side"] += bool(on_req_side and armed)
    c["unarmed"] += bool(live and not armed and g0 > 0.0 and _expect(cn, cb, cw, cs, r["req"], r["hga"]))   # (the angles of the two tests, never armed)
    c["no_s2"] += r["s2"] is None; c["rain"] += on.cc.rain_w >= P.RAIN_CLIMB_MIN_W; c["rej"] += f["tx_rejected"]; c["blink"] += f["blinker"]
    c["shock"] += 120.0 <= abs(f["tq"]) and not r["grip"]
    prev_low, g_prev, f_prev, f0_prev = low, g1, g1 * dist, g0 * dist
    road.sent(act, bus)
  assert set(vars(on.cc)) - set(vars(off.cc)) == PAC
  return c


def _sum(rows):
  tot = {}
  for c in rows:
    for a, b in c.items():
      tot[a] = max(tot.get(a, 0.0), b) if a in ("rise", "off_rise", "step") else tot.get(a, 0) + b
  return tot


@pytest.mark.usefixtures("before_phase325")   # (Phase 325, later: reads the message gain as the chain's last gain)
@pytest.mark.usefixtures("before_phase319")   # (Phase 319, later: reads the message gain as the chain's last gain)
@pytest.mark.usefixtures("before_phase217")   # (Phase 217, later: the press floor held off - the rule this test pins: under a press no more gain, force or bus motion than the build before)
@pytest.mark.usefixtures("before_phase214")   # (Phase 214, later: its log state hand_log follows the gain sent, which this switch changes - held off)
@pytest.mark.parametrize("v_kph", [30.0, 50.0, 80.0, 110.0])
def test_drives_with_hands_the_gain_is_only_lowered_and_everything_else_is_the_same(rec, v_kph):
  tot = _sum(_pair(seed, 3000, v_kph) for seed in (2031, 2032))
  assert tot["act"] > 3000 and tot["grip"] > 500 and tot["armed"] > 1500 and tot["shock"] > 80 and tot["blink"] > 100 and tot["rej"] > 3
  assert v_kph < 50.0 or tot["out"] > 40          # (at 30 km/h the governor follows these hands: no wheel-outrun passive)
  # both tests cut, the climb back follows, and what is to be left alone was there: the bus angle a degree or more from the
  # wheel on the request's side (armed, not anchored, the gain above 0)
  assert tot["cut"] > 60 and tot["cut_a"] > 10 and tot["cut_b"] > 40 and tot["climb"] >= 1 and tot["side"] > 30
  # lowered on a frame with raw torque at 120 Nm or more and no flag (at 30 and 50 km/h these hands leave no such frame
  # on the chain of 733865437a; the slow reversals and the unit tests have them at every speed); armed frames of test
  # (A)'s angles with the request less than a degree across the wheel, left as they are
  assert (v_kph < 80.0 or tot["raw"] > 2) and tot["near"] > 1
  # lowered inside the bridge with no hand on that frame (at 110 km/h these hands leave no such frame); the way back held
  # the gain down past the bridge and under a press flag, and ended (back: its last frame, the chain's gain again)
  assert v_kph > 80.0 or tot["bridge"] >= 20
  assert tot["back"] >= 1 and (v_kph > 80.0 or (tot["climb_past"] > 2 and tot["back"] > 3)) and (v_kph >= 50.0 or tot["climb_press"] >= 1)
  # the largest one-frame rise of gain x distance on a frame of the way back (the angle's motion included) is not above
  # the largest one the controller without the step makes in the same drives; what the gain's rise adds is above the
  # force step only where the rise cap of the speed gives more (the angle sent far from the wheel at the 0.04 a frame
  # of the low speeds: none at 80 and 110 km/h)
  assert 0.0 < tot["rise"] <= tot["off_rise"] and (v_kph < 80.0 or (tot["over"] == 0 and tot["step"] <= STEP + 1e-6))
  assert tot["wet_low"] == 0
  # the anchor's hold with the request on the bus angle's side of the wheel, a hand frame now or within the bridge: as is
  assert v_kph > 50.0 or tot["hold"] > 5
  # armed frames of test (A) with no hand frame within the bridge: not cut - nothing goes to 0 past the bridge
  assert (v_kph < 50.0 or tot["nobody"] > 3) and tot["past"] == 0


@pytest.fixture
def whole_share():
  """the avoidance share whole on the bus while the wheel stands: without Phase 201's limit, Phase 190's play and its limit
  against the wheel"""
  saved = P.POST_STEP_BEYOND_LIMIT, P.LANE_AVOID_OFF_WIRE_PLAY, P.LANE_AVOID_OFF_WIRE_AHEAD
  P.POST_STEP_BEYOND_LIMIT, P.LANE_AVOID_OFF_WIRE_PLAY, P.LANE_AVOID_OFF_WIRE_AHEAD = False, 0, 1000
  yield
  P.POST_STEP_BEYOND_LIMIT, P.LANE_AVOID_OFF_WIRE_PLAY, P.LANE_AVOID_OFF_WIRE_AHEAD = saved


@pytest.mark.usefixtures("before_phase325")   # (Phase 325, later: reads the message gain as the chain's last gain)
@pytest.mark.usefixtures("before_phase319")   # (Phase 319, later: reads the message gain as the chain's last gain)
@pytest.mark.usefixtures("before_phase217")   # (Phase 217, later: the press floor held off - the rule this test pins: under a press no more gain, force or bus motion than the build before)
@pytest.mark.usefixtures("before_phase214")   # (Phase 214, later: its log state hand_log follows the gain sent, which this switch changes - held off)
def test_drives_with_the_share_whole_on_the_bus(rec, whole_share):
  tot = _sum(_pair(seed, 3000, v) for seed, v in ((2081, 40.0), (2082, 60.0)))
  # armed frames with the angle sent a degree or more beyond the wheel (the request across it, or anchored) and the chain's
  # own angle not: sent as they are
  assert tot["alone"] > 5 and tot["cut"] > 50


@pytest.mark.usefixtures("before_phase325")   # (Phase 325, later: reads the message gain as the chain's last gain)
@pytest.mark.usefixtures("before_phase319")   # (Phase 319, later: reads the message gain as the chain's last gain)
@pytest.mark.usefixtures("before_phase217")   # (Phase 217, later: the press floor held off - the rule this test pins: under a press no more gain, force or bus motion than the build before)
@pytest.mark.usefixtures("before_phase214")   # (Phase 214, later: its log state hand_log follows the gain sent, which this switch changes - held off)
def test_drives_with_hands_in_rain_and_without_steering_angle_2(rec):
  tot = _sum(_pair(seed, 3000, v, rain=True) for seed, v in ((2051, 60.0), (2052, 100.0)))
  # rain from the first frame on: armed frames of the two tests with a hand were there, and not one frame of the two
  # drives is lowered (a way back still on when rain begins is the unit tests')
  assert tot["rain"] > 4000 and tot["wet_test"] > 20 and tot["grip"] > 500
  assert tot["low"] == tot["cut"] == tot["climb"] == tot["wet_low"] == 0 and tot["deficit"] == 0.0
  tot = _sum(_pair(seed, 3000, v, gaps=True) for seed, v in ((2061, 45.0), (2062, 90.0)))
  assert tot["no_s2"] > 200 and tot["cut"] > 50


def test_drives_without_a_press_send_the_same_message_on_every_frame(rec):
  # road shocks of 125 - 340 Nm, a wheel that stands, a request that jumps across it, the share and the pre-turn removal on
  # the bus: never armed, not one frame differs - also not the frames whose angles are those of the two tests
  tot = _sum(_pair(seed, 4000, v, hands=False) for seed, v in ((2041, 40.0), (2044, 70.0), (2047, 85.0), (2043, 100.0)))
  assert tot["grip"] == tot["out"] == tot["armed"] == tot["low"] == tot["cut"] == tot["climb"] == 0 and tot["deficit"] == 0.0
  assert tot["act"] > 15000 and tot["shock"] > 30 and tot["unarmed"] > 40 and tot["blink"] > 100 and tot["rej"] > 10


def test_a_road_shock_that_makes_a_wheel_outrun_passive_frame_arms_the_step():
  # not the torque: the passive frame. Raw torque at 120 Nm or more on every frame arms nothing; the wheel-outrun passive
  # frame the controller sends after a jerk of the wheel arms the step for 200 frames
  o = _Unit()
  assert [_step(o, 0.4, **_geometry(k)) for k in range(5)] == [0.4] * 5
  assert _step(o, 0.0, 20, 20, 0.0, 20, 20, act=False, out=True) == 0.0
  assert [_step(o, 0.4, **_geometry(k)) for k in range(ARM)] == [0.0] * ARM and _step(o, 0.4, **_geometry(0)) == pytest.approx(0.12)
  # ... and with no hand frame after that passive frame it changes nothing
  o = _Unit()
  assert _step(o, 0.0, 20, 20, 0.0, 20, 20, act=False, out=True, hand=False) == 0.0
  assert [_step(o, 0.4, **_geometry(k), hand=False) for k in range(ARM)] == [0.4] * ARM and not o.pac_cut
  o = _Unit()
  assert _step(o, 0.0, 20, 20, 0.0, 20, 20, act=False, out=True, hand=False) == 0.0
  assert [_step(o, 0.4, 35, 35, 2.0, 20, 20, hga=True, hand=False) for k in range(ARM)] == [0.4] * ARM and not o.pac_cut


def test_a_drive_without_a_press_in_which_a_shock_made_wheel_outrun_passive_frames(rec):
  # 70 km/h, one of the shocks jerks the wheel past the governor for two frames: 9 wheel-outrun passive frames, 209 armed
  # frames; every frame-by-frame rule of _pair holds, and in this drive no armed frame met a test
  c = _pair(2042, 4000, 70.0, hands=False)
  assert c["grip"] == 0 and c["out"] == 9 and c["armed"] == 209 and c["low"] == 0


# ====================================================================== let-goes with nobody on the wheel after them
def _let_go(v_kph, req, hold_at, fall, fall_to, ring_nm=0.0, ring_len=0, n_after=260):
  """a bend with the request req through two controllers, PULL_AWAY_CUT on and off (fixture rec): a hand takes the wheel to
  hold_at with 500 Nm and holds it, then lets go within 4 frames. From the frame it is gone the freed wheel runs on its own
  at `fall` deg a frame to fall_to (the same wheel for both controllers), stays there for 10 frames and then follows the bus
  angle (13 frames of delay, a first-order lag); its raw torque rings at +-ring_nm, with no flag, for ring_len frames.
  Returns the frames from the let-go on: (gain without the step, with it, bus, steeringAngleDeg, STEERING_ANGLE_2, what the
  step was given)."""
  LOG.clear()
  on, off = Sim(), Sim()
  w, past, rows, rel, k, ph, t_ph = 0.0, [0.0] * 13, [], None, 0, 0, 0
  sg = 1.0 if hold_at >= req else -1.0
  while rel is None or k < rel + n_after:
    assert k < 3000
    tq, free = 0.0, k < 400 or ph == 4
    if k < 400:
      pass
    elif ph == 0:                            # the hand takes the wheel to hold_at and holds it for 40 frames
      tq = sg * 500.0 * min((k - 399) / 6.0, 1.0)
      w += max(min(hold_at - w, 0.15), -0.15)
      if abs(w - hold_at) < 1e-9:
        t_ph += 1
        if t_ph >= 40:
          ph, t_ph = 1, 0
    elif ph == 1:                            # it lets go: the torque to nothing in 4 frames
      t_ph += 1
      tq = sg * 500.0 * max(1.0 - t_ph / 4.0, 0.0)
      if t_ph >= 4:
        ph, t_ph, rel = 2, 0, k + 1
    elif ph == 2:                            # the freed wheel on its own way
      w += max(min(fall_to - w, fall), -fall)
      if abs(w - fall_to) < 1e-9:
        ph, t_ph = 3, 0
    elif ph == 3:
      t_ph += 1
      if t_ph >= 10:
        ph = 4
    if rel is not None and rel <= k < rel + ring_len:
      tq = ring_nm * (1 if k % 2 else -1)
    if free:
      w += max(min(0.01 / 0.07 * (past[0] - w), 0.3), -0.3)
    f = dict(v=v_kph * KPH, tq=tq, wheel=_sas(int(round(w * 10.0))), mdps_angle_2=_s2(int(round((w + 0.2) * 10.0))), cmd=req, cruise_enabled=True,
             lane_prob_min=1.0, lfa_state=0)
    P.PULL_AWAY_CUT = True
    on.step(**f)
    P.PULL_AWAY_CUT = False
    off.step(**f)
    (act, bus, g1), (act0, bus0, g0) = _msg(on), _msg(off)
    assert (act, bus) == (act0, bus0) and g1 <= g0
    if rel is not None and k >= rel:
      rows.append((g0, g1, bus, f["wheel"], f["mdps_angle_2"], LOG[id(on.cc)][-1]))
    past.append(bus if act else w); past.pop(0)
    k += 1
  return rows


def _after_the_flag(rows, req):
  """of the frames after the last press-flag frame: (lowered, at 0, the last lowered frame counted from the let-go, lowered
  with the bus angle on the request's side of the wheel in both frames, gain x degrees toward the request taken away in
  deg*s, the same of the build without the step over 1.5 s)"""
  last = max([k for k, r in enumerate(rows) if r[5]["grip"]] or [-1])
  low = [(k, r) for k, r in enumerate(rows) if k > last and r[1] < r[0]]
  both = sum(1 for k, r in low if (r[2] - r[3]) * (req - r[3]) > 0 and (r[2] - r[4]) * (req - r[4]) > 0)
  took = sum((r[0] - r[1]) * max(0.0, (1.0 if req > r[3] else -1.0) * (r[2] - r[3])) for k, r in low) * 0.01
  whole = sum(r[0] * max(0.0, (1.0 if req > r[3] else -1.0) * (r[2] - r[3])) for r in rows[:150]) * 0.01
  return len(low), sum(1 for k, r in low if r[1] == 0.0), (low[-1][0] if low else -1), both, took, whole


@pytest.mark.usefixtures("before_phase217")   # (Phase 217, later: the press floor held off - the rule this test pins: under a press no more gain, force or bus motion than the build before)
def test_a_freed_wheel_whose_column_torque_rings_loses_no_pull_toward_the_request(rec):
  # 100 km/h, the request +8 deg, the hand held the wheel at +18 and let go; the freed wheel runs at 0.15 deg a frame through
  # the request to +4 while the bus angle follows from behind, the raw torque rings at 200 Nm for 150 frames with no flag: a
  # hand frame on every one of them. The gain is 0 while the bus angle trails a degree beyond the wheel away from the
  # request (27 frames), and is back by the force step 4 frames later, before the wheel has passed the request: 31 lowered
  # frames, the last 63 frames after the let-go, none with the bus angle on the request's side of the wheel - nothing of
  # the 1.11 deg*s of pull toward the request is taken away (with the rise cap alone on every hand frame: 104 frames, the
  # last after 136, 0.50 deg*s)
  rows = _let_go(100.0, 8.0, 18.0, 0.15, 4.0, ring_nm=200.0, ring_len=150)
  n_low, n_zero, last, both, took, whole = _after_the_flag(rows, 8.0)
  assert sum(1 for r in rows[3:150] if r[5]["hand"] and not r[5]["grip"]) == 147
  assert n_zero == 27 and all(r[5]["hand"] and not r[5]["grip"] and not r[5]["hga"] for r in rows if r[1] == 0.0 and r[0] > 0.0)
  assert all((r[2] - r[3]) * (8.0 - r[3]) < 0 for r in rows if r[1] == 0.0 and r[0] > 0.0)      # (the bus angle on the far side of the wheel)
  assert (n_low, last, both) == (31, 63, 0) and took < 1e-9 and whole > 1.0
  # the way back on those frames: the gain's rise x distance (the farther angle frame) is the force step a frame at most
  assert max((q[1] - p[1]) * max(abs(q[2] - q[3]), abs(q[2] - q[4]), 0.1) * 10.0
             for p, q in zip(rows, rows[1:]) if p[1] < p[0] or q[1] < q[0]) <= STEP + 1e-6
  # the torque ringing at 125 Nm for 60 frames only: 35 lowered frames, none with the bus angle on the request's side in both
  # angle frames
  n_low, n_zero, last, both, took, whole = _after_the_flag(_let_go(100.0, 8.0, 18.0, 0.15, 4.0, ring_nm=125.0, ring_len=60), 8.0)
  assert (n_low, n_zero, last, both) == (35, 27, 67, 0) and took < 0.002 and whole > 1.4
  # the same let-go at 40 km/h with the wheel at 0.4 deg a frame
  n_low, n_zero, last, both, took, whole = _after_the_flag(_let_go(40.0, 8.0, 18.0, 0.4, 4.0, ring_nm=200.0, ring_len=150), 8.0)
  assert 0 < n_low < 40 and took < 0.08 and whole > 1.0


@pytest.mark.usefixtures("before_phase217")   # (Phase 217, later: the press floor held off - the rule this test pins: under a press no more gain, force or bus motion than the build before)
def test_a_let_go_of_a_wheel_held_tighter_than_the_request_with_quiet_torque_is_sent_as_it_is(rec):
  # 100 km/h, the request +8 deg, the hand held the wheel at +18 and let go, the torque quiet: 33 frames later the bus angle
  # trails a degree beyond the freed wheel, away from the request - past the bridge, where nothing is cut: not one frame
  # is lowered after the last press-flag frame (27 frames of test (A) with nobody on the wheel go out as they are: what
  # the freed wheel does without the trailing bus angle is not measured, so the step does not take it away)
  rows = _let_go(100.0, 8.0, 18.0, 0.15, 4.0)
  assert _after_the_flag(rows, 8.0)[:3] == (0, 0, -1)
  quiet = [k for k, r in enumerate(rows) if r[0] > 0.0 and not r[5]["hga"]
           and _expect(*(int(round(x * 10.0)) for x in (r[2], r[5]["b0"], r[3], r[4])), 8.0, False)]
  assert len(quiet) == 27 and not any(rows[k][5]["hand"] for k in quiet)


def test_a_let_go_of_a_wheel_held_looser_than_the_request_is_not_lowered(rec):
  # 50 km/h, the request +8 deg, the hand held the wheel at +2 and let go; the freed wheel runs on toward the centre at 0.3
  # deg a frame while the anchor's hold still stands and the bus angle is on the request's side of it: nothing lowered after
  # the last press-flag frame, with quiet torque or ringing at 160 Nm
  for ring in (0.0, 160.0):
    rows = _let_go(50.0, 8.0, 2.0, 0.3, -1.0, ring_nm=ring, ring_len=120)
    after = _after_the_flag(rows, 8.0)
    assert after[0] == 0 and after[5] > 0.5
    # with quiet torque the frames of the hold were there: anchored, no flag, the bus angle more than a degree from the wheel
    # on the request's side (they went out at gain 0 before)
    hold = [r for r in rows if r[5]["hga"] and not r[5]["grip"] and r[0] > 0.0 and r[2] - r[3] > 1.05 and r[2] - r[4] > 1.05]
    assert ring > 0.0 or (len(hold) >= 4 and all(r[1] == r[0] for r in hold))


def _slow_reversal(v_kph, period, n_rev=120):
  """two controllers, PULL_AWAY_CUT on and off, on the same prescribed wheel (fixture rec): the request goes right at 0.05
  deg a frame, a hand takes the wheel 7 deg to the left with 480 Nm, lets go of the torque in 4 frames and then unwinds
  the wheel to the right at 0.2 deg a frame with 96 Nm - under the 120 Nm of a hand frame - and one frame of 135 Nm every
  `period` frames; the bus angle heads on to the left and trails the wheel. Rows from the reversal on: (gain without the
  step, with it, the 0.1 deg counts the angle sent stands from the farther angle frame, a frame of test (A), a hand frame
  within the bridge)"""
  LOG.clear()
  on, off = Sim(), Sim()
  w, req, past, rows, away = 0.0, 0.0, [0.0] * 8, [], 10 ** 6
  for k in range(444 + 100):
    tq, held = 0.0, 300 <= k < 444
    if 300 <= k < 320:
      tq = -480.0 * min((k - 299) / 6.0, 1.0)
    elif 320 <= k < 324:
      tq = -480.0 * (1.0 - (k - 319) / 4.0)
    elif 324 <= k < 324 + n_rev:
      tq = 135.0 if (k - 324) % period == 0 else 96.0
    if 300 <= k < 324:
      w -= 0.3
    elif held:
      w += 0.2
    else:
      w += max(min(0.01 / 0.07 * (past[0] - w), 0.3), -0.3)
    if k >= 300:
      req = min(req + 0.05, 7.0)
    f = dict(v=v_kph * KPH, tq=tq, wheel=_sas(int(round(w * 10))), mdps_angle_2=_s2(int(round((w + 0.3) * 10))), cmd=req, cruise_enabled=True,
             lane_prob_min=1.0, lfa_state=0)
    P.PULL_AWAY_CUT = True
    m1 = on.step(**f)
    P.PULL_AWAY_CUT = False
    m0 = off.step(**f)
    (act, bus, g1), (act0, bus0, g0) = _msg(on), _msg(off)
    assert _but_gain(m1) == _but_gain(m0) and (act, bus) == (act0, bus0) and g1 <= g0 and _same(_plain(on.cc), _plain(off.cc))
    r = LOG[id(on.cc)][-1]
    away = 0 if r["hand"] else away + 1
    cn, cb, cw, cs = (int(round(x * 10.0)) for x in (r["n"], r["b0"], r["wheel"], r["s2"]))
    if k >= 324:
      rows.append((g0, g1, _dist(cn, cw, cs), bool(r["act"] and not r["hga"] and _expect(cn, cb, cw, cs, r["req"], False)), away <= BRIDGE))
    past.append(bus if act else w); past.pop(0)
  P.PULL_AWAY_CUT = True
  return rows


@pytest.mark.usefixtures("before_phase319")   # (Phase 319, later: reads the message gain as the chain's last gain)
@pytest.mark.usefixtures("before_phase217")   # (Phase 217, later: the press floor held off - the rule this test pins: under a press no more gain, force or bus motion than the build before)
@pytest.mark.usefixtures("before_phase214")   # (Phase 214, later: its log state hand_log follows the gain sent, which this switch changes - held off)
def test_a_slow_reversal_with_a_hand_frame_now_and_then_gets_a_bounded_ripple_not_the_chains_gain_and_0_again(rec):
  # 120 km/h, a hand frame every 23 frames: past the 20 frames of the bridge the angle sent still stands 2 - 5 deg beyond
  # the wheel, away from the request, and the chain's gain is 0.38 - 0.52. In one frame that would be 0.8 and 2.4 gain x
  # deg, and 0 again at the next hand frame. The way back gives one or two frames of one force step each
  rows = _slow_reversal(120.0, 23)
  f1 = [g1 * d for g0, g1, d, a, here in rows]
  f0 = [g0 * d for g0, g1, d, a, here in rows]
  zero = [k for k, r in enumerate(rows) if r[1] == 0.0 and r[0] > 0.0]
  assert len(zero) >= 30 and all(rows[k][3] and rows[k][4] for k in zero)                 # (0: test (A) with a hand frame within the bridge)
  assert all(r[1] == 0.0 for r in rows if r[3] and r[4])
  gap = [k for k, r in enumerate(rows) if r[3] and not r[4]]                             # (test (A) past the bridge: not cut)
  assert len(gap) == 3 and all(0.0 < rows[k][1] < rows[k][0] for k in gap)
  assert max(f1[k] for k in gap) <= 2 * STEP + 1e-6 and min(f0[k] for k in gap) > 8.0 and max(f0[k] for k in gap) > 24.0
  # on every frame lowered now or the frame before: the gain's rise x distance is the force step at most (the rise cap of
  # this speed gives less), and gain x distance with the angle's motion rises by less than the largest one-frame rise of
  # the controller without the step on these frames (0.24 gain x deg)
  way = [k for k in range(1, len(rows)) if rows[k][1] < rows[k][0] or rows[k - 1][1] < rows[k - 1][0]]
  own = max((rows[k][1] - rows[k - 1][1]) * rows[k][2] for k in way)
  rel = max(f1[k] - f1[k - 1] for k in way)
  off_rise = max(b - a for a, b in zip(f0, f0[1:]))
  assert 0.9 * STEP < own <= STEP + 1e-6 and rel < off_rise and 2.3 < off_rise < 2.5
  # a hand frame every 21 frames: no gap, 0 on every frame of test (A)
  rows = _slow_reversal(120.0, 21)
  assert sum(1 for r in rows if r[3]) > 30 and all(r[1] == 0.0 and r[4] for r in rows if r[3])


# ====================================================================== the kill
def _single(seed, n, v_kph, on, **kw):
  """one controller on a drive of _Road: per frame (active, bus 0.1 deg, gain), the Sim"""
  P.PULL_AWAY_CUT = on
  s, rows = Sim(), []
  road = _Road(seed, v_kph, _allow(s.cc, v_kph), **kw)
  for k in range(n):
    s.step(**road.frame())
    act, bus, g = _msg(s)
    rows.append((act, int(round(bus * 10.0)), g))
    road.sent(act, bus)
  return rows, s


# message and controller state of four drives with the switch off, as written by the build before this phase: it pins
# 733865437a (the car code of Phases 201, 202, 204 and 205 as shipped), written by that tree's own car code
KILL_DIGEST = "b2759d0ab92b9181fca56be1"


def _digest(on):
  h, hm = hashlib.sha256(), hashlib.sha256()
  for seed, v, kw in ((2071, 40.0, {}), (2072, 75.0, {}), (2073, 100.0, dict(rain=True)), (2074, 120.0, {})):
    rows, sim = _single(seed, 2500, v, on, **kw)
    h.update(repr(rows).encode()); hm.update(repr(rows).encode())
    h.update(repr(sorted((k, v) for k, v in vars(sim.cc).items() if isinstance(v, (bool, int, float, str, tuple, type(None))))).encode())
  return h.hexdigest()[:24], hm.hexdigest()[:24]


@pytest.mark.usefixtures("before_phase319")   # (Phase 319, later: digests of an earlier build over drives with sudden grabs)
@pytest.mark.usefixtures("before_phase264")   # (Phase 264, later: digests of earlier builds over drives with a let-go below 60 km/h)
@pytest.mark.usefixtures("before_phase217")   # (Phase 217, later: the press floor held off - a digest / exact compare with an earlier build)
@pytest.mark.usefixtures("before_phase215")   # (Phase 215, later: the raw-torque leg of the strict frame held at 120 Nm, the rule of the build this test pins)
@pytest.mark.usefixtures("_before_phase213")   # (Phase 213, later: the digest covers every attribute of the controller; the step adds two)
@pytest.mark.usefixtures("before_phase207")   # (Phase 207, later: its log bit in mdps_zero_flags and the attribute behind it held off)
def test_kill_is_the_build_before():
  off, on = _digest(False), _digest(True)
  assert off[0] == KILL_DIGEST
  assert on[0] != off[0] and on[1] != off[1]        # (the drives do have frames the step lowers)
