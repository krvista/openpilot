"""End-to-end guards on controlsd's RECURSIVE lateral state.

The audit's _lookahead_curvature tests only check the helper's return value.
These drive the real Controls.state_control() so they actually prove the thing
that matters: a single non-finite model frame must not permanently latch
desired_curvature (which zeroes the steering command for the rest of the drive
via the actuator finite-guard).

Phase 89: the stub runs the only path there is (the model's action, direct). The
tests of this module are about the guards on that command, so the additions on
top of it - lane-centre term, entry lead; own suites: 73 / 77 / 78 / 82 / 83 -
are switched off here (_no_lane_terms).
"""
import math
import types
import collections

import pytest

from phase_tests.harness_noncontrol import FakeParams  # noqa: F401 (stub install side effect)

from opendbc.car.structs import car
from openpilot.cereal import log
import openpilot.selfdrive.controls.controlsd as cd

from openpilot.selfdrive.modeld.constants import ModelConstants

# The real modelV2 x grid (33 points, 0..192 m).
XS = [float(x) for x in ModelConstants.X_IDXS]
N_PTS = len(XS)
K = 0.006


@pytest.fixture(autouse=True)
def _no_lane_terms():
  saved = (cd.LANE_CENTER_WEIGHT, cd.LANE_CENTER_KI, cd.ENTRY_LEAD_S)
  cd.LANE_CENTER_WEIGHT, cd.LANE_CENTER_KI, cd.ENTRY_LEAD_S = 0.0, 0.0, 0.0
  yield
  cd.LANE_CENTER_WEIGHT, cd.LANE_CENTER_KI, cd.ENTRY_LEAD_S = saved


def mk_model(fallback=K, lane_nan_idx=None, k_lane=None):
  """Parabolic path of curvature K (lane lines follow k_lane if given, else the path)."""
  xs = list(XS)
  ys = [0.5 * K * x * x for x in xs]
  kl = K if k_lane is None else k_lane
  yls = [0.5 * kl * x * x for x in xs]
  yl = [-1.8 + y for y in yls]
  yr = [1.8 + y for y in yls]
  if lane_nan_idx is not None:
    yl[lane_nan_idx] = float('nan')
  ln = lambda Y: types.SimpleNamespace(x=list(xs), y=Y)  # noqa: E731
  return types.SimpleNamespace(
    action=types.SimpleNamespace(desiredCurvature=fallback),
    position=types.SimpleNamespace(x=xs, y=ys, yStd=[0.01] * N_PTS),
    laneLines=[ln(yl), ln(yl), ln(yr), ln(yr)],
    laneLineProbs=[0.9, 0.95, 0.95, 0.9],
    meta=types.SimpleNamespace(laneChangeState=log.LaneChangeState.off,
                               laneChangeDirection=log.LaneChangeDirection.none),
  )


class _SM(dict):
  valid = {'driverAssistance': True}
  updated = {'extrinsicsCalibration': False, 'deviceMotion': False}
  logMonoTime: dict = {}

  def all_checks(self, s=None):
    return True


class _VM:
  def update_params(self, x, sr):
    pass

  def calc_curvature(self, angle, v, roll):
    return 0.0

  def get_steer_from_curvature(self, curv, v, roll):
    return curv * 15.0


class _LoC:
  long_control_state = log.LongitudinalPersonality.standard

  def reset(self):
    pass

  def update(self, *a):
    return 0.0


class _LaC:
  def reset(self):
    pass

  def update(self, active, CS, VM, lp, lim, desired_curvature, pose, curv_limited, delay):
    lg = log.ControlsState.LateralAngleState.new_message()
    lg.active = active
    return 0.0, math.degrees(VM.get_steer_from_curvature(-desired_curvature, CS.vEgo, 0.0)), lg


def mk_controls():
  s = cd.Controls.__new__(cd.Controls)
  s.sm = _SM({
    'carState': types.SimpleNamespace(vEgo=20.0, steeringAngleDeg=0.0, standstill=False,
                                      steerFaultTemporary=False, steerFaultPermanent=False,
                                      leftBlinker=False, rightBlinker=False, leftBlindspot=False, rightBlindspot=False, vCruise=100.0,
                                      vCruiseCluster=100.0, canValid=True, steeringPressed=False, steeringTorque=0.0),
    'vehicleParameters': types.SimpleNamespace(stiffnessFactor=1.0, steerRatio=15.0, angleOffsetDeg=0.0, roll=0.0),
    'lateralDelay': types.SimpleNamespace(lateralDelay=0.2),
    'longitudinalPlan': types.SimpleNamespace(aTarget=0.0, shouldStop=False, hasLead=False),
    'modelV2': mk_model(),
    'selfdriveState': types.SimpleNamespace(enabled=True, active=True, personality=None, alertHudVisual=None),
    'onroadEvents': [],
    'driverAssistance': types.SimpleNamespace(leftLaneDeparture=False, rightLaneDeparture=False),
  })
  s.CP = types.SimpleNamespace(steerControlType=car.CarParams.SteerControlType.angle,
                               minSteerSpeed=0.0, steerAtStandstill=True,
                               openpilotLongitudinalControl=False,
                               lateralTuning=types.SimpleNamespace(which=lambda: 'angle'))
  s.CP_SP = types.SimpleNamespace(pcmCruiseSpeed=True)
  s.CI = types.SimpleNamespace(get_pid_accel_limits=lambda *a: (-1.0, 1.0))
  s.VM, s.LoC, s.LaC = _VM(), _LoC(), _LaC()
  s.get_lat_active = lambda sm: True
  s.calibrated_pose = None
  s.steer_limited_by_safety = False
  s.curvature = s.desired_curvature = s.predicted_lat_accel_ratio = 0.0
  s.bsm_guard = cd.BsmLaneGuard(0.01)   # Phase 37b (Controls built via __new__)
  s.lowconf_cap = cd.LowConfRateCap(0.01)   # Phase 41
  s.lane_dropout = False; s.lane_dropout_clear_frames = 0; s.lane_dropout_frames = 0   # Phase 39
  s.lane_dropout_low_frames = 0; s.lane_dropout_armed = True; s.lane_dropout_rearm_frames = 0   # Phase 39-2
  s.lane_dropout_lc_holdoff = 0; s.lane_dropout_hold_k = 0.0; s.lane_dropout_k_hist = collections.deque(maxlen=31)
  s._turn_peak_buf = collections.deque(maxlen=50); s._turn_peak_cur = 0.0; s._turn_peak_n = 0   # Phase 56
  s._mf = None   # _ModelFrame cache
  s._model_nonfinite_frames = 0
  return s


def run(s, n, model):
  out = None
  for _ in range(n):
    s.sm['modelV2'] = model
    CC, _ = cd.Controls.state_control(s)
    out = (float(CC.actuators.curvature), float(CC.actuators.steeringAngleDeg))
  return out


class TestRecursiveStatePoisoning:
  def test_single_nonfinite_model_frame_fully_recovers(self):
    s = mk_controls()
    run(s, 200, mk_model())
    steady = s.desired_curvature
    assert steady == pytest.approx(K, rel=1e-3)
    run(s, 1, mk_model(fallback=float('nan')))
    out = run(s, 400, mk_model())
    assert math.isfinite(s.desired_curvature)
    # command back to steady, i.e. NOT stuck at the finite-guard's 0.0
    assert out[0] == pytest.approx(steady, rel=1e-6)
    assert abs(out[1]) > 1.0

  def test_sustained_nonfinite_model_does_not_latch_a_stale_turn(self):
    s = mk_controls()
    run(s, 200, mk_model())
    assert s.desired_curvature == pytest.approx(K, rel=1e-3)
    nan_model = mk_model(fallback=float('nan'))
    held = run(s, int(cd.MODEL_NONFINITE_HOLD_S / cd.DT_CTRL), nan_model)
    assert held[0] == pytest.approx(K, rel=1e-3)  # brief hold: no jerk
    out = run(s, int(3.0 / cd.DT_CTRL), nan_model)
    assert math.isfinite(out[0]) and abs(out[0]) < 0.05 * K

  # Phase 163: the same latch through clip_curvature's own inputs (a NaN speed or roll makes its bounds NaN)
  @pytest.mark.parametrize("field", ["vEgo", "roll"])
  def test_single_nonfinite_speed_or_roll_frame_fully_recovers(self, field):
    s = mk_controls()
    run(s, 200, mk_model())
    steady = s.desired_curvature
    assert steady == pytest.approx(K, rel=1e-3)
    src = s.sm['carState'] if field == "vEgo" else s.sm['vehicleParameters']
    good = getattr(src, field)
    setattr(src, field, float('nan'))
    out = run(s, 1, mk_model())
    assert s.desired_curvature == steady and out[0] == pytest.approx(steady, rel=1e-6)   # held on the frame itself
    setattr(src, field, good)
    out = run(s, 400, mk_model())
    assert math.isfinite(s.desired_curvature)
    assert out[0] == pytest.approx(steady, rel=1e-6)
    assert abs(out[1]) > 1.0

  @pytest.mark.parametrize("field", ["vEgo", "roll"])
  def test_sustained_nonfinite_speed_or_roll_does_not_latch_a_stale_turn(self, field):
    s = mk_controls()
    run(s, 200, mk_model())
    setattr(s.sm['carState'] if field == "vEgo" else s.sm['vehicleParameters'], field, float('nan'))
    held = run(s, int(cd.MODEL_NONFINITE_HOLD_S / cd.DT_CTRL), mk_model())
    assert held[0] == pytest.approx(K, rel=1e-3)  # brief hold: no jerk
    out = run(s, int(3.0 / cd.DT_CTRL), mk_model())
    assert out[0] == 0.0 and math.isfinite(s.desired_curvature)

  @pytest.mark.parametrize("field,value,head", [("vEgo", float('inf'), 0.0), ("roll", float('inf'), 0.2), ("roll", -float('inf'), -0.2)])
  def test_infinite_speed_or_roll_frame_holds_the_state(self, field, value, head, monkeypatch):
    # these give a FINITE clip_curvature result (0 / the +-MAX_CURVATURE limit): the state jumped there for a frame.
    # (This stand-in's vehicle model takes an infinite speed. With the car's model the angle controller raises
    # ZeroDivisionError on an infinite-vEgo frame, with the guard and without it - outside the scope of the guard.)
    for guard in (True, False):
      monkeypatch.setattr(cd, "CURVATURE_STATE_FINITE_GUARD", guard)
      s = mk_controls()
      run(s, 200, mk_model())
      steady = s.desired_curvature
      src = s.sm['carState'] if field == "vEgo" else s.sm['vehicleParameters']
      good = getattr(src, field)
      setattr(src, field, value)
      run(s, 1, mk_model())
      assert s.desired_curvature == (steady if guard else head)
      setattr(src, field, good)
      out = run(s, 400, mk_model())
      assert out[0] == pytest.approx(steady, rel=1e-6)

  @pytest.mark.parametrize("field", ["vEgo", "roll"])
  def test_speed_or_roll_guard_kill_restores_the_latch(self, field, monkeypatch):
    monkeypatch.setattr(cd, "CURVATURE_STATE_FINITE_GUARD", False)
    s = mk_controls()
    run(s, 200, mk_model())
    src = s.sm['carState'] if field == "vEgo" else s.sm['vehicleParameters']
    good = getattr(src, field)
    setattr(src, field, float('nan'))
    run(s, 1, mk_model())
    setattr(src, field, good)
    out = run(s, 400, mk_model())
    assert math.isnan(s.desired_curvature) and out == (0.0, 0.0)   # the actuator finite-guard's 0 for the rest of the run


def mk_model_dropout(k_plan, lane_prob):
  m = mk_model(fallback=k_plan)
  m.laneLineProbs = [lane_prob, lane_prob, lane_prob, lane_prob]
  return m


class TestLaneDropoutLatch:
  # Phase 39-2 (route 00000005): HOLD the pre-dropout command; enter after 0.3 s below 0.15 at
  # >= 40 km/h, never with a blinker / lane change; one hold per blackout (re-arm needs lines back).
  # fixture vEgo = 20 m/s = 72 km/h
  def test_dropout_holds_the_pre_dropout_command_not_the_plan(self):
    s = mk_controls()
    run(s, 200, mk_model())                       # steady on K with good lanes
    steady = s.desired_curvature
    out = run(s, 200, mk_model_dropout(k_plan=4 * K, lane_prob=0.13))   # 2 s dropout with a 4x plan spike
    assert s.lane_dropout
    # held at the PRE-dropout command (the 0.3 s entry debounce let the blend move a little; the hold rewinds it)
    assert out[0] == pytest.approx(steady, rel=0.05), (out[0], steady)
    assert abs(out[0] - 4 * K) > 2.5 * K

  def test_entry_needs_0_3_s_below_entry_threshold(self):
    s = mk_controls(); run(s, 200, mk_model())
    run(s, 25, mk_model_dropout(k_plan=K, lane_prob=0.13))       # 0.25 s: not yet
    assert not s.lane_dropout
    run(s, 10, mk_model_dropout(k_plan=K, lane_prob=0.13))       # 0.35 s: latched
    assert s.lane_dropout
    s2 = mk_controls(); run(s2, 200, mk_model())
    for _ in range(10):                                          # dips of 0.2 s never latch
      run(s2, 20, mk_model_dropout(k_plan=K, lane_prob=0.13)); run(s2, 1, mk_model_dropout(k_plan=K, lane_prob=0.5))
    assert not s2.lane_dropout

  def test_between_entry_and_hi_does_not_latch(self):
    # 0.15 <= lane_min < 0.30: no latch (the 6g-2 blend/floor handles that band); most of the 74 route-5 latches were 0.13-0.19 dips
    s = mk_controls(); run(s, 200, mk_model())
    run(s, 100, mk_model_dropout(k_plan=K, lane_prob=0.17))
    assert not s.lane_dropout

  def test_exit_needs_hi_for_half_a_second_then_plan_resumes(self):
    s = mk_controls()
    run(s, 200, mk_model())
    run(s, 100, mk_model_dropout(k_plan=K, lane_prob=0.13))
    assert s.lane_dropout
    run(s, 20, mk_model_dropout(k_plan=K, lane_prob=0.5))        # 0.2 s above HI: still latched
    assert s.lane_dropout
    run(s, 40, mk_model_dropout(k_plan=K, lane_prob=0.5))        # 0.6 s: released
    assert not s.lane_dropout
    out = run(s, 300, mk_model())
    assert out[0] == pytest.approx(K, rel=1e-2)

  def test_no_latch_below_40_kmh_and_speed_drop_releases(self):
    s = mk_controls(); run(s, 200, mk_model())
    s.sm['carState'].vEgo = 30.0 / 3.6
    run(s, 200, mk_model_dropout(k_plan=K, lane_prob=0.13))
    assert not s.lane_dropout
    s.sm['carState'].vEgo = 20.0
    run(s, 200, mk_model())
    run(s, 100, mk_model_dropout(k_plan=K, lane_prob=0.13)); assert s.lane_dropout
    s.sm['carState'].vEgo = 30.0 / 3.6
    run(s, 1, mk_model_dropout(k_plan=K, lane_prob=0.13)); assert not s.lane_dropout

  def test_no_latch_with_blinker_or_lane_change_and_holdoff_after(self):
    s = mk_controls(); run(s, 200, mk_model())
    s.sm['carState'].leftBlinker = True
    run(s, 200, mk_model_dropout(k_plan=K, lane_prob=0.13)); assert not s.lane_dropout
    s.sm['carState'].leftBlinker = False
    run(s, 80, mk_model_dropout(k_plan=K, lane_prob=0.13)); assert not s.lane_dropout   # 0.8 s holdoff still running
    run(s, 40, mk_model_dropout(k_plan=K, lane_prob=0.13)); assert s.lane_dropout       # 1.2 s: holdoff over, 0.3 s low met
    m = mk_model_dropout(k_plan=K, lane_prob=0.13); m.meta.laneChangeState = log.LaneChangeState.laneChangeStarting
    run(s, 1, m); assert not s.lane_dropout                                              # a lane change ends the hold at once

  def test_kill_restores_blend(self):
    old = cd.LANE_DROPOUT_LATCH; old_cap = cd.LOWCONF_CAP_DPS
    try:
      cd.LANE_DROPOUT_LATCH = False
      cd.LOWCONF_CAP_DPS = 0.0     # Phase 41 also acts at lane_prob 0.13 (rate cap); this test is about the 39 kill alone
      s = mk_controls(); run(s, 200, mk_model())
      out = run(s, 300, mk_model_dropout(k_plan=4 * K, lane_prob=0.13))
      assert not s.lane_dropout and abs(out[0]) > 1.2 * K        # blend moves TOWARD the spike (pre-39)
    finally:
      cd.LANE_DROPOUT_LATCH = old; cd.LOWCONF_CAP_DPS = old_cap

  def test_max_duration_hands_back_and_no_relatch_until_lines_return(self):
    s = mk_controls(); run(s, 200, mk_model())
    run(s, 250, mk_model_dropout(k_plan=K, lane_prob=0.13))     # 2.5 s: still latched
    assert s.lane_dropout
    run(s, 100, mk_model_dropout(k_plan=K, lane_prob=0.13))     # 3.5 s: released even though still < entry
    assert not s.lane_dropout
    run(s, 1000, mk_model_dropout(k_plan=K, lane_prob=0.13))    # 10 s more with no lines: no re-latch (route 5 cycled every 6 s)
    assert not s.lane_dropout
    run(s, 50, mk_model_dropout(k_plan=K, lane_prob=0.5))       # 0.5 s of lines: not yet re-armed
    run(s, 100, mk_model_dropout(k_plan=K, lane_prob=0.13)); assert not s.lane_dropout
    run(s, 110, mk_model_dropout(k_plan=K, lane_prob=0.5))      # 1.1 s of lines: re-armed
    run(s, 100, mk_model_dropout(k_plan=K, lane_prob=0.13)); assert s.lane_dropout

  def test_second_hold_uses_a_fresh_command_not_the_previous_corner(self):
    # review: k_hist must be cleared on release, or a corner command from seconds ago becomes the hold
    s = mk_controls(); run(s, 200, mk_model(fallback=3 * K))        # in a 3K corner
    run(s, 100, mk_model_dropout(k_plan=3 * K, lane_prob=0.13)); assert s.lane_dropout
    run(s, 60, mk_model_dropout(k_plan=3 * K, lane_prob=0.5)); assert not s.lane_dropout   # lines back: normal release
    run(s, 300, mk_model(fallback=0.0))                             # 3 s on a straight
    out = run(s, 100, mk_model_dropout(k_plan=4 * K, lane_prob=0.13)); assert s.lane_dropout
    assert abs(out[0]) < 0.3 * K, out[0]                            # holds the straight, not the 3K corner

  def test_steer_fault_blip_does_not_rearm(self):
    s = mk_controls(); run(s, 200, mk_model())
    run(s, 350, mk_model_dropout(k_plan=K, lane_prob=0.13)); assert not s.lane_dropout and not s.lane_dropout_armed   # max-duration release
    s.sm['carState'].steerFaultTemporary = True; run(s, 1, mk_model_dropout(k_plan=K, lane_prob=0.13)); s.sm['carState'].steerFaultTemporary = False
    run(s, 100, mk_model_dropout(k_plan=K, lane_prob=0.13)); assert not s.lane_dropout

  def test_exit_counter_resets_on_in_band_frame(self):
    s = mk_controls(); run(s, 200, mk_model())
    run(s, 100, mk_model_dropout(k_plan=K, lane_prob=0.13))
    for _ in range(4):                                          # 4 x (0.4 s above HI, 1 frame in band): never 0.5 s continuous
      run(s, 40, mk_model_dropout(k_plan=K, lane_prob=0.5)); run(s, 1, mk_model_dropout(k_plan=K, lane_prob=0.25))
    assert s.lane_dropout

