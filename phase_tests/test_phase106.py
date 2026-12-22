"""Phase 106 (report 140): while the driver presses, the request keeps only the model's curvature - on the wire only.

controlsd: our additive lane terms fade out over PRESS_FADE_OUT_S while pressed (EPS flag or handFlags HAND_PRESS) and
back in over PRESS_FADE_IN_S (smoothstep). actuators stay the request WITHOUT the fade (every controlsd state too); the
fade goes out as CarControlSP.pressFadeDeg, bounded so the faded request lies between the request and the wheel.
CarController: every path (gain included) reads the request as before; only the wire moves by pressFadeDeg, toward the
wheel, never past it, never further from it than the normal wire, inside the panda governor from the angle sent last."""
import math
import random

import pytest

from phase_tests.harness import Sim
from phase_tests.harness_noncontrol import FakeParams  # noqa: F401 (stub install side effect)
from phase_tests import test_noncontrol_controlsd_state as H
from phase_tests.test_phase89 import ctl_model
from opendbc.car.hyundai.values import CarControllerParams as P
from opendbc.car.lateral import get_max_angle_delta_vm
import openpilot.selfdrive.controls.controlsd as cd

KPH = 1 / 3.6


class _VM(H._VM):
  def calc_curvature(self, angle, v, roll):
    return angle / 45.0                                                  # wheel angle (rad) -> curvature

  def get_steer_from_curvature(self, curv, v, roll):
    return curv * 45.0


@pytest.fixture
def switches():
  keep = cd.LEARN_FREEZE_HANDS, cd.PRESS_MODEL_ONLY
  cd.LEARN_FREEZE_HANDS = False                                        # Phase 106 alone
  yield
  cd.LEARN_FREEZE_HANDS, cd.PRESS_MODEL_ONLY = keep


# ------------------------------------------------------------------ controlsd
def drive(on, n=900, press=lambda i: False, eps=False, wheel_k=None, centre=0.25, k=0.001):
  """the car `centre` m off the lane centre in a gentle curve; press frames (HAND_PRESS, or the EPS flag); the wheel held
  at curvature wheel_k (None = follows the command). Per frame: (actuators curvature, angle, pressFadeDeg, wheel angle)."""
  cd.PRESS_MODEL_ONLY = on
  s = H.mk_controls(); s.VM = _VM()
  cs = s.sm['carState']; cs.vEgo = 22.0
  m = ctl_model(k, centre=centre); s.sm.logMonoTime['modelV2'] = 1
  out = []
  for i in range(n):
    p = bool(press(i))
    cs.steeringPressed = p and eps
    f = (cd.HAND_PRESS | cd.HAND_ON) if (p and not eps) else 0
    s.get_hand_flags = (lambda sm, f=f: f)
    wk = s.desired_curvature if wheel_k is None else wheel_k
    cs.steeringAngleDeg = math.degrees(-wk * 45.0)
    s.sm['modelV2'] = m
    CC, _ = cd.Controls.state_control(s)
    out.append((float(CC.actuators.curvature), float(CC.actuators.steeringAngleDeg), s.press_fade_deg, cs.steeringAngleDeg))
  return out


def lane_term():
  return drive(False, n=400)[-1][0] - drive(False, n=400, centre=0.0)[-1][0]


def test_actuators_never_change_and_kill_switch(switches):
  press = lambda i: 300 <= i < 600  # noqa: E731
  for kw in (dict(), dict(press=press), dict(press=press, eps=True), dict(press=press, wheel_k=-0.004)):
    on, off = drive(True, **kw), drive(False, **kw)
    assert [r[:2] for r in on] == [r[:2] for r in off]                # the request itself is HEAD's
    assert all(r[2] == 0.0 for r in off)                               # kill switch: no fade ever
  assert all(r[2] == 0.0 for r in drive(True))                         # no press: no fade


def test_a_term_against_the_wheel_is_faded_and_one_on_the_drivers_side_is_not(switches):
  t = lane_term()
  assert abs(t) > 2e-5
  press = lambda i: 400 <= i < 700  # noqa: E731
  away = drive(True, press=press, wheel_k=0.001 - math.copysign(0.004, t))
  faded = away[690][1] - away[690][2]                                  # the faded request (angle)
  assert faded == pytest.approx(math.degrees(-0.001 * 45.0), abs=1e-5)  # only the model's curvature
  toward = drive(True, press=press, wheel_k=0.001 + math.copysign(0.004, t))
  assert all(r[2] == 0.0 for r in toward)


@pytest.mark.parametrize("eps", [False, True])
@pytest.mark.parametrize("side", [-1.0, -0.2, 0.2, 1.0])
def test_fade_toward_the_wheel_only_and_smooth(switches, eps, side):
  t = lane_term()
  press = lambda i: 300 <= i < 600 or 700 <= i < 720  # noqa: E731
  out = drive(True, press=press, eps=eps, wheel_k=0.001 + side * math.copysign(abs(t) * 3.0, t))
  full = abs(math.degrees(t * 45.0))
  prev = 0.0
  for _c, ang, fade, wheel in out:
    gap = ang - wheel
    assert fade * gap >= 0.0 and abs(fade) <= abs(gap) * (1 + 1e-5) + 1e-9   # toward the wheel, never past it
    assert abs(fade - prev) <= 1.5 * cd.DT_CTRL / cd.PRESS_FADE_OUT_S * full * 1.3 + 1e-9
    prev = fade
  assert out[-1][2] == 0.0                                             # back in full after the release


def test_fade_times(switches):
  t = lane_term()
  press = lambda i: 400 <= i < 700  # noqa: E731
  d = [abs(r[2]) for r in drive(True, press=press, wheel_k=0.001 - math.copysign(0.004, t))]
  full = max(d[600:700])
  assert d[400 + int(cd.PRESS_FADE_OUT_S / cd.DT_CTRL) - 3] < full     # still fading just before 0.3 s
  assert d[700 + int(cd.PRESS_FADE_IN_S / cd.DT_CTRL) + 2] == 0.0      # in full 0.4 s after the release
  assert d[720] > 0.3 * full                                           # and not at once


# ------------------------------------------------------------------ car controller
def cc_run(fade_fn, seed=0, n=900):
  """an open-loop drive with presses / light hands / a wheel that wanders; pressFadeDeg per frame from fade_fn(i, req,
  wheel). Per frame: (wire, gain, internal request, flags, wheel, delta allowed per frame)."""
  rnd = random.Random(seed)
  s = Sim()
  out = []
  wheel = 0.0
  for i in range(n):
    v = 60.0 * KPH if i < 600 else 30.0 * KPH
    req = 3.0 * math.sin(i / 90.0)
    ph = (i // 150) % 4
    tq = (420.0 if ph == 1 else (180.0 if ph == 2 else 20.0)) * (1 if (i // 600) % 2 == 0 else -1) + rnd.uniform(-15, 15)
    wheel += (0.02 * (req - wheel)) if ph in (0, 3) else rnd.uniform(-0.05, 0.08)
    s.cc._cc_sp.pressFadeDeg = float(fade_fn(i, req, wheel))
    s.step(v=v, tq=tq, wheel=wheel, cmd=req, pressed=ph == 1)
    m = s.lkas_alt()
    # the panda's own per-frame allowance: int(delta(v - 1 m/s) * 10) + 1 CAN units
    dmax = (int(min(get_max_angle_delta_vm(max(v - 1.0, 1.0), s.cc.BASELINE_VM, s.cc.params),
                    s.cc.params.ANGLE_LIMITS.MAX_ANGLE_RATE) * 10.0) + 1) / 10.0
    out.append((m['ADAS_StrAnglReqVal'], m['ADAS_ACIAnglTqRedcGainVal'], s.cc.apply_angle_last, s.cc.steer_debug_flags, wheel,
                dmax, m['LKAS_ANGLE_ACTIVE'], s.cc.aci_gain_sent))
  return out


def test_car_controller_zero_fade_is_identity():
  a = cc_run(lambda i, r, w: 0.0)
  b = cc_run(lambda i, r, w: -0.0)
  assert a == b


@pytest.mark.parametrize("seed", [0, 1, 2])
@pytest.mark.parametrize("amp", [0.5, 2.0, 8.0])
def test_car_controller_strict_identity_but_the_wire(seed, amp):
  """gain state, internal request and flags bit-identical to the drive without a fade; the sent gain never higher; the
  force gain x |wire - wheel| never above the normal one; panda delta respected"""
  base = cc_run(lambda i, r, w: 0.0, seed=seed)
  rnd = random.Random(100 + seed)
  sgn = [rnd.choice((-1.0, 1.0)) for _ in range(20)]
  got = cc_run(lambda i, r, w: (r - w) * min(1.0, amp / 8.0) if (i // 150) % 4 in (1, 2) else sgn[i // 50 % 20] * amp * 0.0,
               seed=seed)
  moved = 0
  for k, (g, b) in enumerate(zip(got, base, strict=True)):
    assert g[2:4] == b[2:4] and g[7] == b[7]                           # gain state, request, flags: identical
    assert g[1] <= b[1]                                                # gain on the wire: never more (lower only where the
                                                                       # governor keeps the wire from the band)
    wire, wire0, wheel = g[0], b[0], b[4]
    if g[1] > 0.0:
      assert abs(wire - wheel) <= abs(wire0 - wheel) + 1e-9 or g[1] < b[1]
      assert (wire - wheel) * (wire0 - wheel) >= 0.0                   # never across the wheel with any gain
    assert g[1] * abs(wire - wheel) <= b[1] * abs(wire0 - wheel) + 1e-9
    if k and g[6] == 2 and got[k - 1][6] == 2:
      assert abs(wire - got[k - 1][0]) <= g[5] + 1e-6                  # inside the panda's per-frame delta
    if k:
      assert g[1] - got[k - 1][1] <= max(b[1] - base[k - 1][1], P.ACIGAIN_RATE_UP_CAP_V[0]) + 1e-6   # no gain step up
    moved += wire != wire0
  assert moved > 0


def test_car_controller_wire_rejoins_after_the_fade():
  got = cc_run(lambda i, r, w: (r - w) if 300 <= i < 450 else 0.0)     # a light hand (180 Nm, below the press flag)
  base = cc_run(lambda i, r, w: 0.0)
  assert any(g[0] != b[0] for g, b in zip(got[300:450], base[300:450], strict=True))
  assert got[550:] == base[550:]
  P_keep = P.PRESS_FADE_WIRE
  try:
    P.PRESS_FADE_WIRE = False
    assert cc_run(lambda i, r, w: (r - w) if 300 <= i < 450 else 0.0) == base
  finally:
    P.PRESS_FADE_WIRE = P_keep
