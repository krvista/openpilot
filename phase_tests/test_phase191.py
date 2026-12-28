"""Phase 191 (report 222): the delay estimator (lagd) reads the curvature the bus carried.

Since Phases 182 / 183 / 189 the hands-off bus angle is not the request: the corner pre-turn add is in the request and off
the bus, the lane shares are on the bus and not in the request. lagd correlated the request with the yaw rate and read a
longer delay. It now takes the request minus the steps on the bus (carStateSP.mdpsZeroBusDeg without the zero-offset shift,
mdpsZeroCompDeg). Pinned here: the correction (size, sign, speed), the zero-offset shift alone changes nothing, a stale or
missing carStateSP changes nothing, the kill; and in a closed loop of request -> bus -> wheel with a step on the bus the
estimated delay is the one without the step.

And three corrections of Phases 183 - 190 from going through driving situations: without a hand the share falls one step every
LANE_AVOID_OFF_WIRE_FALL_FRAMES frames (rain mode, a blinker, lost lines); a hand that pushes the way the share points keeps it,
inside the hand range (LANE_AVOID_OFF_WIRE_KEEP_WITH_HAND); the withheld share is gated off in a lane that reads wider than
LANE_AVOID_WITHHELD_WIDTH_M at the car."""
import math
import types

import numpy as np
import pytest

from phase_tests.harness_noncontrol import FakeParams  # noqa: F401 (stub install side effect)
from opendbc.car.hyundai.interface import CarInterface
from opendbc.car.vehicle_model import VehicleModel
import openpilot.selfdrive.controls.controlsd as cd
import openpilot.selfdrive.locationd.lagd as lagd
from opendbc.car.hyundai.values import CarControllerParams as P
from phase_tests import test_phase189 as t189
from phase_tests import test_phase190 as t190

CP = CarInterface.get_non_essential_params("HYUNDAI_IONIQ_6_N")
V = 20.0


def _est(cp=CP):
  return lagd.LateralLagEstimator(cp, 0.05, **lagd.lagd_profile(types.SimpleNamespace(brand="hyundai", steerControlType="angle", steerActuatorDelay=0.1)))


def _la(e, t, k_req, sp=None, v=V):
  """the desired lateral acceleration update_points hands to the buffer at time t"""
  got = []
  e.points = types.SimpleNamespace(update=lambda tt, d, a, ok: got.append(d))
  e.t, e.v_ego, e.yaw_rate, e.yaw_rate_std, e.pose_valid, e.desired_curvature = t, v, 0.01, 0.0, True, k_req
  if sp is not None:
    e.handle_log(t, "carStateSP", sp)
  e.update_points()
  return got[0]


@pytest.fixture
def sw():
  saved = lagd.LAGD_BUS_STEPS
  lagd.LAGD_BUS_STEPS = True
  yield
  lagd.LAGD_BUS_STEPS = saved


def test_shipped_values():
  assert lagd.LAGD_BUS_STEPS is True and lagd.LAGD_BUS_STEPS_FRESH_S == 0.5


@pytest.mark.parametrize("v", [10.0, 20.0, 33.0])
@pytest.mark.parametrize("step", [1.0, -2.5, 0.3])
def test_the_request_minus_the_steps_on_the_bus(sw, v, step):
  vm = VehicleModel(CP)
  sp = types.SimpleNamespace(gatewayFlags=0, mdpsZeroBusDeg=step + 0.4, mdpsZeroCompDeg=0.4)
  k = 2e-3 - vm.calc_curvature(math.radians(step), v, 0.0)        # curvature + = right, wheel angle + = left
  assert _la(_est(), 1.0, 2e-3, sp, v) == pytest.approx(k * v * v, rel=1e-9)
  assert abs(k - 2e-3) > 1e-5 and (k - 2e-3) * step < 0.0           # a step to the left: less curvature to the right


def test_the_zero_offset_shift_alone_changes_nothing(sw):
  sp = types.SimpleNamespace(gatewayFlags=0, mdpsZeroBusDeg=0.4, mdpsZeroCompDeg=0.4)
  assert _la(_est(), 1.0, 2e-3, sp) == 2e-3 * V * V
  assert _la(_est(), 1.0, 2e-3, types.SimpleNamespace(gatewayFlags=0)) == 2e-3 * V * V       # a log without the fields
  assert _la(_est(), 1.0, 2e-3) == 2e-3 * V * V                                               # no carStateSP at all


def test_stale_non_finite_and_missing_vehicle_model(sw):
  e = _est()
  sp = types.SimpleNamespace(gatewayFlags=0, mdpsZeroBusDeg=1.0, mdpsZeroCompDeg=0.0)
  assert _la(e, 1.0, 2e-3, sp) != 2e-3 * V * V
  assert _la(e, 1.0 + lagd.LAGD_BUS_STEPS_FRESH_S - 0.01, 2e-3) != 2e-3 * V * V
  assert _la(e, 1.0 + lagd.LAGD_BUS_STEPS_FRESH_S + 0.01, 2e-3) == 2e-3 * V * V               # older than that: the request
  for bad in (math.nan, math.inf):
    assert _la(_est(), 1.0, 2e-3, types.SimpleNamespace(gatewayFlags=0, mdpsZeroBusDeg=bad, mdpsZeroCompDeg=0.0)) == 2e-3 * V * V
  e = _est(types.SimpleNamespace(brand="hyundai", steerControlType="angle", steerActuatorDelay=0.1))   # no vehicle model
  assert e.VM is None and _la(e, 1.0, 2e-3, sp) == 2e-3 * V * V


def test_kill_is_the_request(sw):
  lagd.LAGD_BUS_STEPS = False
  sp = types.SimpleNamespace(gatewayFlags=0, mdpsZeroBusDeg=2.0, mdpsZeroCompDeg=0.0)
  assert _la(_est(), 1.0, 2e-3, sp) == 2e-3 * V * V


def test_closed_loop_delay_is_the_one_without_the_step(sw):
  # request -> bus (request plus a step that leads the curve, as the pre-turn removal makes it lag) -> wheel 0.3 s later.
  # 20 Hz samples through the estimator's own input path and its correlation
  vm = VehicleModel(CP)
  n, dly = 6000, 6
  t = np.arange(n) * 0.05
  k_req = 3e-3 * np.sin(2 * math.pi * t / 12.0)
  step_deg = -1.0 * np.sin(2 * math.pi * (t + 0.8) / 12.0)          # a step on the bus out of phase with the request
  k_bus = k_req - np.array([vm.calc_curvature(math.radians(float(x)), V, 0.0) for x in step_deg])
  k_car = np.r_[np.zeros(dly), k_bus[:-dly]]
  out = {}
  for on in (True, False):
    lagd.LAGD_BUS_STEPS = on
    e = _est(); des = []
    e.points = types.SimpleNamespace(update=lambda tt, d, a, ok: des.append(d))
    for i in range(n):
      e.t, e.v_ego, e.yaw_rate, e.yaw_rate_std, e.pose_valid, e.desired_curvature = float(t[i]), V, float(k_car[i] * V), 0.0, True, float(k_req[i])
      e.handle_log(float(t[i]), "carStateSP", types.SimpleNamespace(gatewayFlags=0, mdpsZeroBusDeg=float(step_deg[i]) + 0.3, mdpsZeroCompDeg=0.3))
      e.update_points()
    ok = np.ones(n - 200, bool)
    out[on] = lagd.LateralLagEstimator.actuator_delay(np.array(des[200:]), k_car[200:] * V * V, ok, 0.05, lagd.MIN_LAG, lagd.MAX_LAG)[0]
  assert out[True] == pytest.approx(dly * 0.05, abs=0.02) and abs(out[False] - dly * 0.05) > 0.05, out


# ---- the share on the bus -----------------------------------------------------------------------------------------------------

@pytest.fixture
def shipped():
  saved = {k: getattr(P, k) for k in t190.SWITCHES}
  yield
  for k, v in saved.items():
    setattr(P, k, v)


def test_shipped_values_of_the_car_side():
  assert P.LANE_AVOID_OFF_WIRE_FALL_FRAMES == 3 and P.LANE_AVOID_OFF_WIRE_KEEP_WITH_HAND is True
  assert cd.LANE_AVOID_WITHHELD_WIDTH_M == 4.0 < cd.LANE_CENTER_WIDTH_M[1] and cd.LANE_AVOID_WITHHELD_WIDTH_HYST_M == 0.3
  assert P.LANE_AVOID_OFF_WIRE_FALL_MIN == 3


@pytest.mark.parametrize("kw", [dict(blinker=lambda k: k >= 400), dict(add=lambda k: 2.0 if k < 400 else 0.0), dict(blinker_right=lambda k: k >= 400)],
                         ids=["blinker", "cut to 0", "blinker right"])   # (rain mode takes the same gate as a blinker)
def test_without_a_hand_the_share_falls_a_step_every_third_frame(shipped, kw):
  rows, _ = t190._run(520, t190._curve(**kw))
  q = [r[3] for r in rows]
  k0 = next(k for k in range(400, 520) if abs(q[k]) < abs(q[399]))
  assert abs(q[399]) >= 15 and k0 <= 403
  assert all(abs(q[k]) - abs(q[k + 3]) <= 1 for k in range(399, 500)) and all(abs(b) <= abs(a) for a, b in zip(q[k0:], q[k0 + 1:]))
  assert q[k0 + 3 * abs(q[399]) + 6] == 0
  assert max(abs(rows[k + 10][1] - rows[k][1]) for k in range(395, 500)) <= 0.45        # the bus in 0.1 s (it was 1.0 deg)
  P.LANE_AVOID_OFF_WIRE_FALL_FRAMES = 1
  fast, _ = t190._run(520, t190._curve(**kw))
  assert max(abs(fast[k + 10][1] - fast[k][1]) for k in range(395, 500)) >= 0.9


@pytest.mark.parametrize("nm", [130.0, 220.0])
def test_a_hand_that_pushes_the_way_of_the_share_keeps_it(shipped, nm):
  # a curve to the left, the share to the outside (right, negative); the driver pushes the wheel 1.5 deg further out and holds
  def inp(k):
    x = t190._curve(add=2.0, tq=lambda k: -nm if k >= 400 else 0.0)(k)
    if k >= 400:
      x["road"] = x["road"] - 1.5
      x["add"] = 0.0                       # (controlsd cuts the published share on a press)
    return x
  hold = lambda k: k >= 400  # noqa: E731
  keep, _ = t190._run(480, inp, hold=hold)
  P.LANE_AVOID_OFF_WIRE_KEEP_WITH_HAND = False
  drop, _ = t190._run(480, inp, hold=hold)
  f = lambda r: r[2] * abs(r[1] - r[4])  # noqa: E731
  assert keep[399][3] <= -15 and all(r[3] <= -10 for r in keep[405:480]) and drop[479][3] == 0
  assert sum(f(r) for r in keep[400:480]) < 0.75 * sum(f(r) for r in drop[400:480])
  for r in keep[400:]:                     # and only ever toward the wheel
    assert (r[1] - r[4]) * (r[1] - r[3] * 0.1 - r[4]) >= -1e-9 and abs(r[1] - r[4]) <= abs(r[1] - r[3] * 0.1 - r[4]) + 1e-9


def test_a_hand_against_the_share_and_a_hand_that_lets_go(shipped):
  # pushing to the inside (against the share): taken off as before; and after the outward hand has gone the share falls
  inp = t190._curve(add=lambda k: 2.0 if k < 400 else 0.0, tq=lambda k: 150.0 if 400 <= k < 460 else 0.0)
  rows, _ = t190._run(520, inp)
  assert rows[399][3] <= -15 and rows[459][3] == 0
  inp = t190._curve(add=lambda k: 2.0 if k < 400 else 0.0, tq=lambda k: -150.0 if 400 <= k < 430 else 0.0)
  rows, _ = t190._run(600, inp)
  assert rows[599][3] == 0


@pytest.mark.usefixtures("before_phase350")   # (Phase 350, later: reads the message gain as the chain's last gain)
@pytest.mark.parametrize("seed", [191, 1910])
def test_strict_frames_never_above_the_message_without_the_share_as_shipped(shipped, seed):
  X = t190._stream(seed, 6000)
  on, _ = t190._run(len(X), lambda k: X[k])
  Y = [dict(x, road=r[4]) for x, r in zip(X, on)]
  a, _ = t190._run(len(X), lambda k: Y[k], follow=0.0)
  z, _ = t190._run(len(X), lambda k: Y[k], share=False, follow=0.0)
  n = 0
  for k, (o, b) in enumerate(zip(a, z)):
    if o[6] or b[6]:
      n += 1
      assert o[2] <= b[2] + 1e-9, k
      for w in (o[4], o[5]):
        assert o[2] * abs(o[1] - w) <= b[2] * abs(b[1] - w) + 1e-9, k
  assert n > 700


# ---- controlsd: the withheld share in a lane that reads wide --------------------------------------------------------------------

@pytest.mark.parametrize("width,on", [(3.0, True), (3.9, True), (4.2, False), (4.5, False)])
def test_the_withheld_share_is_off_in_a_wide_lane(width, on):
  saved = cd.LANE_INNER_SHARE, cd.LANE_AVOID_WITHHELD_WIDTH_M
  cd.LANE_INNER_SHARE = False
  try:
    st = lambda k: dict(k=1.5e-3, py=0.85 if k >= 450 else 0.0, width=width if k >= 300 else 3.0)  # noqa: E731
    w = t189._chain(700, st, on=False)
    cd.LANE_AVOID_WITHHELD_WIDTH_M = 1000.0
    ref = t189._chain(700, st, on=False)
  finally:
    cd.LANE_INNER_SHARE, cd.LANE_AVOID_WITHHELD_WIDTH_M = saved
  assert w[0] == ref[0]                                             # the request never changes
  assert np.abs(ref[1]).max() > 0.2
  assert (np.array_equal(w[1], ref[1])) if on else (not w[1][320:].any())


def test_the_wide_lane_gate_does_not_flicker_and_leaves_the_inner_share_alone():
  rng = np.random.default_rng(191)
  noise = np.repeat(rng.normal(0.0, 0.03, 200), 5)
  st = lambda k: dict(k=1.5e-3, py=0.85 if k >= 450 else 0.0, width=3.97 + float(noise[k]) if k >= 300 else 3.0)  # noqa: E731
  saved = cd.LANE_INNER_SHARE
  cd.LANE_INNER_SHARE = False
  try:
    w = t189._chain(1000, st, on=False)[1]
  finally:
    cd.LANE_INNER_SHARE = saved
  on = np.abs(w[460:]) > 0.05
  assert int(np.abs(np.diff(on.astype(int))).sum()) <= 2
  # the inner margin share has its own width gate (2.2 - 4.6 m): at 4.3 m it is still there
  cut = lambda k: dict(k=3e-3, py=0.8 if 300 <= k < 700 else 0.0, width=4.3)  # noqa: E731
  a, b = t189._chain(800, cut), t189._chain(800, cut, on=False)
  assert np.abs(a[1] - b[1])[500:700].max() > 0.08


def test_the_wide_lane_state_resets_and_a_non_finite_width_reads_wide():
  s = t189._chain(400, lambda k: dict(k=1.5e-3, width=4.4), on=False, lat=lambda k: k < 390)[3]
  assert s._lc_wh_wide is False
  s = t189._chain(400, lambda k: dict(k=1.5e-3, width=4.4), on=False)[3]
  assert s._lc_wh_wide is True


def test_a_rejected_echo_takes_the_share_off_as_before(shipped):
  for tq in (0.0, -150.0):                       # hands off, and a hand that pushes the way of the share
    inp = t190._curve(tx_rejected=lambda k: k == 400, tq=lambda k, tq=tq: tq if k >= 398 else 0.0)
    new, _ = t190._run(410, inp)
    P.LANE_AVOID_OFF_WIRE_FALL_FRAMES, P.LANE_AVOID_OFF_WIRE_KEEP_WITH_HAND = 1, False
    old, _ = t190._run(410, inp)
    P.LANE_AVOID_OFF_WIRE_FALL_FRAMES, P.LANE_AVOID_OFF_WIRE_KEEP_WITH_HAND = 3, True
    assert new[400][3] == old[400][3] and new[400][1:3] == old[400][1:3]


def test_small_changes_of_the_share_are_followed_at_once(shipped):
  # the share goes down by 0.2 deg: below FALL_MIN, one step per frame as before
  rows, _ = t190._run(440, t190._curve(add=lambda k: 2.0 if k < 400 else 1.8))
  q = [abs(r[3]) for r in rows]
  assert q[399] - q[404] >= 1 and q[399] - q[439] in (1, 2, 3)


@pytest.mark.parametrize("nm", [70.0, 130.0, 220.0])
def test_under_a_blinker_a_hand_does_not_keep_the_share(shipped, nm):
  def inp(k):
    x = t190._curve(add=1.9, tq=lambda k: -nm if k >= 400 else 0.0, blinker=lambda k: k >= 400)(k)
    if k >= 400:
      x["road"] = x["road"] - 1.5
    return x
  rows, _ = t190._run(520, inp, hold=lambda k: k >= 400)
  assert rows[399][3] <= -15 and rows[400 + 3 * 20 + 10][3] == 0 and all(r[3] == 0 for r in rows[480:])
