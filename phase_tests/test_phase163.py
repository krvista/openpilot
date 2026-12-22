"""Phase 163: the recursive curvature state of controlsd stays finite (CURVATURE_STATE_FINITE_GUARD).

One frame of NaN in carState.vEgo or vehicleParameters.roll (or, with lateral off, in the wheel angle the state follows)
made clip_curvature return NaN; the next frame clipped around that NaN, so Controls.desired_curvature stayed NaN for the
rest of the run and the actuator finite-guard sent 0 deg every frame with latActive True. An infinite roll gave the finite
limit +-MAX_CURVATURE for a frame instead. The guard keeps the last state on a frame whose result, speed or roll is not
finite (held MODEL_NONFINITE_HOLD_S, then bled to 0 at MODEL_NONFINITE_RAMP_END_S - the model action's rule with its own
frame count).

The tests drive the real Controls.state_control (the stand-in of test_noncontrol_controlsd_state with the car's vehicle
model and the real angle controller, lane terms as shipped). Scope of the guard: the STATE. On the non-finite frames
themselves the angle of a NaN vEgo is still the actuator finite-guard's 0 deg, as before (a NaN roll is held by the angle
controller's own roll filter); what changes is that the state stays usable and the command tracks again afterwards.
Outside the guard: an infinite vEgo raises ZeroDivisionError in the angle controller's vehicle model (curvature_factor
is 0 there), with the guard and without it, as before.
"""
import collections
import hashlib
import math
import os
import random

import numpy as np
import pytest

from phase_tests import test_noncontrol_controlsd_state as H
from phase_tests.harness import make_cp
from phase_tests.test_phase73 import model
from opendbc.car.vehicle_model import VehicleModel
import openpilot.selfdrive.controls.controlsd as cd
import openpilot.selfdrive.controls.lib.latcontrol_angle as lca

ROOT = os.path.normpath(os.path.join(os.path.dirname(__file__), ".."))
NAN = float("nan")
K = 1e-3                                           # 1.0 m/s2 at 31.6 m/s; inside the limits at V
V = 25.0
HOLD_N = int(round(cd.MODEL_NONFINITE_HOLD_S / cd.DT_CTRL))
END_N = int(round(cd.MODEL_NONFINITE_RAMP_END_S / cd.DT_CTRL))


def mk():
  s = H.mk_controls()
  CP = make_cp()
  s.VM, s.LaC = VehicleModel(CP), lca.LatControlAngle(CP, None, None, cd.DT_CTRL)
  s.get_hand_flags = lambda sm: 0
  s.sm['carState'].vEgo = V
  return s


def wheel(s):
  return math.degrees(s.VM.get_steer_from_curvature(-s.desired_curvature, V, 0.0))


def step(s, i, v=V, roll=0.0, k=K, lat=True, ang=None):
  """One frame on a steady bend (the wheel follows the request unless `ang` is given, a new model frame every 5th tick)."""
  cs = s.sm['carState']
  cs.vEgo = v
  cs.steeringAngleDeg = wheel(s) if ang is None else ang
  s.sm['vehicleParameters'].roll = roll
  s.get_lat_active = lambda sm: lat
  if i % 5 == 0:
    s.sm['modelV2'] = model(k_plan=k)
    s.sm.logMonoTime['modelV2'] = i
  CC, _ = cd.Controls.state_control(s)
  return CC


def bad(what):
  return {"v": NAN} if what == "vEgo" else {"roll": NAN}


def settle(s, n=400):
  for i in range(n):
    step(s, i)
  assert s.desired_curvature == pytest.approx(K, rel=0.1)   # (the shipped trim and lane terms sit a few % under K)
  return n


@pytest.mark.parametrize("what", ["vEgo", "roll"])
def test_one_nonfinite_frame_keeps_the_state_and_tracking_resumes(what):
  s, twin = mk(), mk()
  n = settle(s)
  settle(twin)
  before = s.desired_curvature
  CC = step(s, n, **bad(what))
  step(twin, n)
  assert s.desired_curvature == before                     # that frame: the last finite state, as it was
  assert CC.latActive and float(CC.actuators.curvature) == pytest.approx(before, rel=1e-6)   # (a float32 field)
  assert s._kstate_nonfinite_frames == 1
  for i in range(n + 1, n + 400):
    CC = step(s, i)
    step(twin, i)
    assert math.isfinite(s.desired_curvature)
    assert s._kstate_nonfinite_frames == 0                 # cleared by the first finite result
  # the same command as a run that never saw the frame
  assert s.desired_curvature == pytest.approx(twin.desired_curvature, rel=1e-4)
  assert float(CC.actuators.steeringAngleDeg) == pytest.approx(
    math.degrees(s.VM.get_steer_from_curvature(-s.desired_curvature, V, 0.0)), rel=1e-5)
  assert abs(float(CC.actuators.steeringAngleDeg)) > 0.5


@pytest.mark.parametrize("what", ["vEgo", "roll"])
def test_outage_holds_then_bleeds_to_straight_and_recovers(what):
  s = mk()
  n = settle(s)
  held = s.desired_curvature
  prev = abs(held)
  for j in range(1, END_N + 50):
    step(s, n + j - 1, **bad(what))
    k = s.desired_curvature
    assert math.isfinite(k) and s._kstate_nonfinite_frames == j
    if j <= HOLD_N:
      assert k == held, j                                  # pure hold: no step in the command
    else:
      assert abs(k) < prev or k == 0.0, j                  # then only toward straight
    if j >= END_N:
      assert k == 0.0, j                                   # "bleed, not hold": nothing stale after RAMP_END_S
    prev = abs(k)
  n += END_N + 49
  for i in range(n, n + 600):                              # the input is finite again: back on the request
    step(s, i)
  assert s._kstate_nonfinite_frames == 0
  assert s.desired_curvature == pytest.approx(held, rel=0.02)


@pytest.mark.parametrize("roll", [float("inf"), -float("inf")])
def test_infinite_roll_frame_does_not_throw_the_state_to_the_curvature_limit(roll, monkeypatch):
  # clip_curvature turns an infinite roll into the FINITE limit +-MAX_CURVATURE, so the result alone does not show it
  s = mk()
  n = settle(s)
  before = s.desired_curvature
  want = math.degrees(s.VM.get_steer_from_curvature(-before, V, 0.0))
  CC = step(s, n, roll=roll)
  assert s.desired_curvature == before and s._kstate_nonfinite_frames == 1
  assert float(CC.actuators.steeringAngleDeg) == pytest.approx(want, abs=0.02)   # (the angle controller holds its roll)
  step(s, n + 1)
  assert s._kstate_nonfinite_frames == 0 and s.desired_curvature == pytest.approx(before, rel=0.02)
  # kill = Phase 161: 0.2 1/m for that frame (hundreds of degrees requested), the acceleration limit on the next
  monkeypatch.setattr(cd, "CURVATURE_STATE_FINITE_GUARD", False)
  s = mk()
  n = settle(s)
  CC = step(s, n, roll=roll)
  assert s.desired_curvature == math.copysign(0.2, roll) and abs(float(CC.actuators.steeringAngleDeg)) > 100.0
  step(s, n + 1)
  assert abs(s.desired_curvature) == pytest.approx(3.0 / V ** 2, rel=1e-6)


def test_lateral_off_clears_the_count_and_a_reengage_holds_first():
  s = mk()
  n = settle(s)
  for i in range(n, n + 100):                              # 1 s of NaN speed: past the hold, partly bled
    step(s, i, v=NAN)
  n += 100
  assert s._kstate_nonfinite_frames == 100 and 0.0 < abs(s.desired_curvature) < 0.9 * K
  step(s, n, v=NAN, lat=False)
  n += 1
  assert s._kstate_nonfinite_frames == 1                   # cleared by lateral-off, then this frame's own count
  kept = s.desired_curvature
  for i in range(n, n + HOLD_N - 1):                       # re-engage on a still non-finite input: the hold comes first
    step(s, i, v=NAN)
    assert s.desired_curvature == kept
  step(s, n + HOLD_N - 1, v=NAN)
  assert abs(s.desired_curvature) < abs(kept)


def test_lateral_off_nonfinite_wheel_angle_does_not_latch(monkeypatch):
  # with lateral off the state follows the wheel's curvature: a NaN wheel angle there reaches the same recursion through
  # the request (speed and roll finite, the RESULT is NaN). With lateral on a NaN wheel angle never reached the state.
  s = mk()
  n = settle(s)
  before, a0 = s.desired_curvature, wheel(s)
  step(s, n, lat=False, ang=NAN)
  assert s.desired_curvature == before and s._kstate_nonfinite_frames == 1
  for i in range(n + 1, n + 400):
    CC = step(s, i, ang=a0)
    assert s._kstate_nonfinite_frames == 0
  assert s.desired_curvature == pytest.approx(before, rel=0.02)
  assert float(CC.actuators.steeringAngleDeg) == pytest.approx(a0, rel=0.02) and abs(a0) > 0.5
  # kill = Phase 161: NaN from that frame on - after the re-engage 0 deg for the rest of the run
  monkeypatch.setattr(cd, "CURVATURE_STATE_FINITE_GUARD", False)
  s = mk()
  n = settle(s)
  step(s, n, lat=False, ang=NAN)
  for i in range(n + 1, n + 400):
    CC = step(s, i, ang=a0)
  assert math.isnan(s.desired_curvature)
  assert CC.latActive and float(CC.actuators.curvature) == 0.0 and float(CC.actuators.steeringAngleDeg) == 0.0


def test_a_nonfinite_previous_state_ends_at_zero_not_nan():
  # cannot arise with the guard on from the start (the state starts at 0.0 and every result is kept finite)
  s = mk()
  n = settle(s)
  steady = s.desired_curvature
  s.desired_curvature = NAN
  step(s, n)
  assert s.desired_curvature == 0.0
  for i in range(n + 1, n + 600):
    step(s, i)
  assert s.desired_curvature == pytest.approx(steady, rel=0.02)


@pytest.mark.parametrize("what", ["vEgo", "roll"])
def test_kill_reproduces_the_permanent_latch(what, monkeypatch):
  monkeypatch.setattr(cd, "CURVATURE_STATE_FINITE_GUARD", False)
  s = mk()
  n = settle(s)
  a0 = wheel(s)
  step(s, n, **bad(what))
  for i in range(n + 1, n + 400):
    CC = step(s, i, ang=a0)                                # (a finite wheel angle: the latch is the recursion's own)
  assert math.isnan(s.desired_curvature)                   # Phase 161: one frame, NaN for the rest of the run
  assert CC.latActive and float(CC.actuators.curvature) == 0.0 and float(CC.actuators.steeringAngleDeg) == 0.0
  assert "_kstate_nonfinite_frames" not in vars(s)         # the kill writes nothing


# ---------------------------------------------------------------- finite inputs: per-tick digest equals the kill's
def _plain(v, depth=0):
  if v is None or isinstance(v, (bool, int, float, str)):
    return repr(v)
  if isinstance(v, (np.floating, np.integer, np.bool_)):
    return repr(v.item())
  if isinstance(v, np.ndarray):
    return v.tobytes().hex()
  if isinstance(v, (list, tuple, collections.deque)):
    return "[" + ",".join(str(_plain(x, depth + 1)) for x in v) + "]"
  if depth == 0 and type(v).__module__.startswith("openpilot.") and hasattr(v, "__dict__"):
    return "{" + ",".join(f"{k}={_plain(x, 1)}" for k, x in sorted(vars(v).items())) + "}"
  return None                                              # inputs and stand-ins (sm, CP, the model frame cache, ...)


def _digest(s, CC, lg):
  """Everything state_control hands on and everything it keeps: the CarControl and lateral-log bytes, and every plain
  attribute of Controls and of its helper objects (attribute NAMES included - a new attribute changes the digest)."""
  h = hashlib.sha256(CC.to_bytes())
  h.update(lg.to_bytes())
  for name in sorted(vars(s)):
    p = _plain(vars(s)[name]) if name != "_ant_pkey" else None   # (a cache key made of object ids)
    if p is not None:
      h.update(f"{name}={p};".encode())
  return h.digest()[:8]


def _fuzz(seed, n=3000):
  """Seeded finite inputs over the envelope: speed 0-45 m/s (standstill and the minimum-speed edge included), bank, bends
  to beyond the lateral-acceleration limit, lane offset / width / confidence, hand torque and press, blinkers, blind
  spots, lateral on / off, departure flags, lane-change states."""
  rnd = random.Random(seed)
  s = mk()
  s.CP.minSteerSpeed, s.CP.steerAtStandstill = 5.0 / 3.6, False
  cs, vp, da = s.sm['carState'], s.sm['vehicleParameters'], s.sm['driverAssistance']
  v, k, roll, ang, lat = rnd.uniform(0.0, 40.0), 0.0, 0.0, 0.0, True
  centre, probs, width, tq = 0.0, 0.95, 3.4, 0.0
  out, stats = [], collections.Counter()
  for i in range(n):
    if rnd.random() < 0.01:
      lat = rnd.random() < 0.8
    if rnd.random() < 0.02:
      k = rnd.choice([0.0, rnd.uniform(-2e-3, 2e-3), rnd.uniform(-2e-2, 2e-2)])
    if rnd.random() < 0.02:
      centre, width = rnd.uniform(-0.8, 0.8), rnd.uniform(2.8, 4.2)
      probs = rnd.choice([0.95, 0.95, rnd.uniform(0.0, 1.0), 0.05])
    if rnd.random() < 0.01:
      roll = rnd.uniform(-0.12, 0.12)
    if rnd.random() < 0.01:
      tq = rnd.choice([0.0, 0.0, rnd.uniform(-400.0, 400.0)])
    if rnd.random() < 0.004:
      cs.leftBlinker, cs.rightBlinker = rnd.choice([(False, False), (False, False), (True, False), (False, True)])
      cs.leftBlindspot, cs.rightBlindspot = rnd.random() < 0.3, rnd.random() < 0.3
      da.leftLaneDeparture, da.rightLaneDeparture = rnd.random() < 0.2, rnd.random() < 0.2
    v = min(max(v + rnd.uniform(-0.06, 0.06) + (rnd.uniform(-8.0, 8.0) if rnd.random() < 0.003 else 0.0), 0.0), 45.0)
    ang += 0.2 * (math.degrees(s.VM.get_steer_from_curvature(-s.desired_curvature, max(v, 1.0), 0.0)) - ang) + rnd.uniform(-0.05, 0.05)
    cs.vEgo, cs.steeringAngleDeg, cs.steeringTorque, cs.steeringPressed = v, ang, tq, abs(tq) > 280.0
    cs.standstill = v < 0.1
    vp.roll = roll
    s.get_lat_active = lambda sm, a=lat: a
    if i % 5 == 0:
      m = model(k_plan=k + rnd.uniform(-2e-5, 2e-5), centre=centre, width=width, probs=probs)
      if rnd.random() < 0.02:
        m.meta.laneChangeState = cd.LaneChangeState.laneChangeStarting
        m.meta.laneChangeDirection = cd.LaneChangeDirection.left
      s.sm['modelV2'] = m
      s.sm.logMonoTime['modelV2'] = i
    CC, lg = cd.Controls.state_control(s)
    out.append(_digest(s, CC, lg))
    assert math.isfinite(s.desired_curvature)
    stats["active"] += bool(CC.latActive)
    stats["off"] += not CC.latActive
    stats["pressed"] += bool(cs.steeringPressed)
    stats["limited"] += bool(CC.latActive) and abs(s.desired_curvature) * max(v, 1.0) ** 2 > 2.5
  return out, stats, s


@pytest.mark.parametrize("seed", [2, 3, 4, 6])
def test_finite_inputs_digest_equals_kill(seed, monkeypatch):
  on, stats, s = _fuzz(seed)
  assert stats["active"] > 500 and stats["off"] > 100 and stats["pressed"] > 20 and stats["limited"] > 20, stats
  assert "_kstate_nonfinite_frames" not in vars(s)         # finite inputs: no new state on the object either
  monkeypatch.setattr(cd, "CURVATURE_STATE_FINITE_GUARD", False)
  kill, _, _ = _fuzz(seed)
  diff = [i for i, (a, b) in enumerate(zip(on, kill, strict=True)) if a != b]
  assert not diff, (len(diff), diff[:5])
  assert len(set(on)) > len(on) // 2                       # the digest moves with the state (not a constant)


def test_shipped_on_and_docs():
  assert cd.CURVATURE_STATE_FINITE_GUARD is True
  c = open(os.path.join(ROOT, "CHANGELOG.md"), encoding="utf-8").read()
  assert "Phase 163" in c and "CURVATURE_STATE_FINITE_GUARD" in c
  r = open(os.path.join(ROOT, "tools/i6nv3_bench/STEERING_RULES.md"), encoding="utf-8").read()
  assert "`CURVATURE_STATE_FINITE_GUARD = False`" in r
