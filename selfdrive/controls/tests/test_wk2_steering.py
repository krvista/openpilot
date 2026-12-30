from types import SimpleNamespace

from openpilot.selfdrive.controls.lib.low_speed_reengage import LowSpeedReengage
from openpilot.selfdrive.controls.lib.wk2_steering import BrakeReentry, DriverYield, SteeringReserve, STEER_MAX, WK2, low_speed_curve, steering_delay
from opendbc.car.chrysler.carcontroller import wind_down, LOW_SPEED_TORQUE_CUT
from opendbc.car.chrysler.values import CAR, CarControllerParams
from opendbc.car.lateral import apply_meas_steer_torque_limits


def test_braking_dropout_and_recovery(tmp_path):
  cp = SimpleNamespace(carFingerprint=WK2, brand='chrysler', minSteerSpeed=17.5)
  assert WK2 == CAR.JEEP_GRAND_CHEROKEE_2019
  limits = CarControllerParams(cp)
  assert limits.STEER_MAX == STEER_MAX
  for sign in (-1, 1):
    guard = BrakeReentry()
    lsr = LowSpeedReengage(cp, state_path=str(tmp_path / 'state'), read_only=True)
    lsr.lat_active_prev = True
    torque = 177 * sign
    speed = 56.84 / 3.6
    for i in range(120):
      applied = torque / STEER_MAX
      floor = lsr.min_lat_speed(speed, -2.24, applied)
      blocked = guard.blocked(lsr, speed, -2.24, applied, floor)
      if torque:
        assert blocked or speed <= floor  # no re-entry while torque is still winding down
      elif speed > lsr.entry_floor() and guard.ready_frames == 0:
        assert not blocked  # wound down: re-entry no longer waits for the braking to ease
      lsr.update(False, speed, False, applied_torque=applied)
      assert lsr.entry_timer == 0.
      if i % 2 == 0:
        torque = wind_down(torque, limits.STEER_DELTA_DOWN, speed, LOW_SPEED_TORQUE_CUT)
      speed -= 0.0224
      if speed < LOW_SPEED_TORQUE_CUT:
        assert not torque
    assert torque == 0
    assert not guard.blocked(lsr, 15., 0., 0., lsr.entry_floor())
    lsr.update(True, 15., False)
    assert 0 < lsr.torque_scale <= 0.011


def test_delayed_output_and_interrupted_recovery():
  lsr = LowSpeedReengage(SimpleNamespace(brand='chrysler', minSteerSpeed=17.5), read_only=True, state_path='/dev/null')
  guard = BrakeReentry()
  assert not guard.blocked(lsr, 15., -1., 0., 14.)
  assert guard.blocked(lsr, 15., -1., 0.3, 14.)
  for interruption in [(14., 0., 0.), (15., 0., 0.2)]:
    for _ in range(19):
      assert guard.blocked(lsr, 15., 0., 0., 14.)
    assert guard.blocked(lsr, *interruption, 14.)
  for i in range(20):
    assert guard.blocked(lsr, 15., 0., 0., 14.) == (i < 19)
  assert guard.blocked(lsr, 15., -1., 0.3, 14.)
  for i in range(20):  # still braking, torque wound down: 200 ms and re-entry is allowed
    assert guard.blocked(lsr, 15., -1., 0., 14.) == (i < 19)
  assert guard.blocked(lsr, 15., -1., 0.3, 14.)
  assert not guard.blocked(lsr, 18., 0., 0., 14.)
  lsr.enabled = False
  assert not guard.blocked(lsr, 15., -1., 0.3, 14.)


def test_driver_yield_limits_and_recovery():
  limits = CarControllerParams(SimpleNamespace(carFingerprint=WK2))
  for sign in (-1, 1):
    guard = DriverYield()
    output = sign * 200
    for i in range(200):
      request = guard.update(True, True, -200 * sign, output, output / STEER_MAX, sign * 0.8)
      assert 0.72 <= request * sign <= 0.8
      if i < 49:
        assert request == sign * 0.8
      if i % 2 == 0:
        output = apply_meas_steer_torque_limits(round(request * STEER_MAX), output, output, limits)
    assert abs(output) == 188
    for _ in range(20):
      restored = guard.update(True, False, 0, output, output / STEER_MAX, sign * 0.8)
      assert 0 <= sign * (restored - request) <= 0.00401
      request = restored
    assert request == sign * 0.8


def test_no_yield_for_same_direction_or_unconfirmed_input():
  for driver, motor, applied in [(200, 120, 0.7), (-120, 120, 0.7), (-200, -120, 0.7), (-200, 120, 0.1)]:
    guard = DriverYield()
    for _ in range(200):
      assert guard.update(True, True, driver, motor, applied, 1.) == 1.
  for changed in [(True, True, 180, 1.), (True, True, -180, -1.), (False, False, 0, 0.)]:
    guard = DriverYield()
    for _ in range(100):
      guard.update(True, True, -200, 150, 0.7, 1.)
    active, pressed, driver, request = changed
    assert guard.update(active, pressed, driver, 150, 0.7, request) == request
    assert guard.scale == 1.


def test_reserve_requires_persistence_and_rearms():
  for sign in (-1, 1):
    reserve = SteeringReserve()
    for _ in range(100):
      assert not reserve.update(True, sign, 3 * sign, 2 * sign)
      assert not reserve.update(True, sign, -3 * sign, -2.9 * sign)
      assert not reserve.update(False, sign, -3 * sign, -2 * sign)
    for _ in range(2):
      alerts = [i for i in range(1100) if reserve.update(True, sign, -3 * sign, -2.7 * sign)]
      assert alerts == [39]
      assert not reserve.update(False, 0., 0., 0.)


def test_braking_sweep_does_not_cycle_or_leave_torque(tmp_path):
  cp = SimpleNamespace(brand='chrysler', minSteerSpeed=17.5)
  for initial in (-261, -120, 120, 261):
    for deceleration in (0.5, 1., 2., 3., 5.):
      for phase in (0, 1):
        guard = BrakeReentry()
        lsr = LowSpeedReengage(cp, state_path=str(tmp_path / 'state'), read_only=True)
        torque = initial
        dropped = False
        reentries = 0
        prev_active = True
        for i in range(1200):
          speed = 18. - i * deceleration * 0.01
          floor = lsr.min_lat_speed(speed, -deceleration, torque / STEER_MAX)
          blocked = guard.blocked(lsr, speed, -deceleration, torque / STEER_MAX, floor)
          active = speed > floor and not blocked
          assert not (active and torque and not prev_active)  # never re-enters with torque left
          reentries += active and not prev_active
          prev_active = active
          dropped |= not active
          lsr.update(active, speed, False, applied_torque=torque / STEER_MAX)
          if i % 2 == phase:
            if active:  # ramp back up after a re-entry, as the car controller does
              torque = max(-abs(initial), min(abs(initial), torque + 3 * (1 if initial > 0 else -1)))
            else:
              torque = wind_down(torque, 8, speed, LOW_SPEED_TORQUE_CUT)
          if speed < LOW_SPEED_TORQUE_CUT - 0.1:
            assert not torque and dropped
            break
        assert dropped
        assert reentries <= 1  # at most one re-entry per braking, and the braking floor still ends it in time


def test_low_speed_curve_envelope():
  from openpilot.selfdrive.controls.tests.test_curve_centering import make_model
  for width in [2.4, 4.4, float('nan')]:
    assert not low_speed_curve(15., make_model(15., 0.5, 0., width=width))
  md = make_model(15., 0.5, 0.)
  md.laneLines[1].y = []
  assert not low_speed_curve(15., md)
  md = make_model(15., 0.5, 0.)
  md.laneLineProbs = [1., 1., float('nan'), 1.]
  assert not low_speed_curve(15., md)
  md.laneLineProbs = []
  assert not low_speed_curve(15., md)
  for sign in (-1, 1):
    assert low_speed_curve(15., make_model(15., sign * 0.5, 0., prob=0.71))
    for speed, accel, prob in [(47.6 / 3.6, 0.5, 1.), (17.5, 0.5, 1.), (15., 0.149, 1.), (15., 0.801, 1.),
                               (15., 0.5, 0.69), (15., 0.5, float('nan')), (15., float('nan'), 1.)]:
      assert not low_speed_curve(speed, make_model(speed, sign * accel, 0., prob=prob))


def test_opposing_growth_only_after_continuous_confirmation():
  for sign in (-1, 1):
    guard = DriverYield()

    def sample(request, driver=-140, eligible=True, sign=sign, guard=guard):
      return sign * guard.update(True, True, sign * driver, sign * 120, sign * 0.6, sign * request, eligible)

    for _ in range(30):
      assert sample(0.7) == 0.7
    assert abs(sample(0.7) - 0.698) < 1.e-9
    for _ in range(50):
      value = sample(0.7)
      assert 0.96 * 0.7 <= value <= 0.7
    assert abs(value - 0.96 * 0.7) < 1.e-9
    assert sample(0.59) == 0.59
    assert sample(0.6) == 0.6
    assert sample(0.75) < 0.75
    assert sample(0.75, eligible=False) == 0.75
    for _ in range(29):
      assert sample(0.75) == 0.75
    assert sample(0.75, -139) == 0.75
    for _ in range(30):
      assert sample(0.75) == 0.75
    assert sample(0.75, 150) == 0.75
    for _ in range(200):
      assert 0.9 <= sample(1., -200) <= 1.
    assert sample(1., -200) == 0.9


def test_reserve_opposite_response_and_s_turn():
  for sign in (-1, 1):
    guard = SteeringReserve()
    for _ in range(39):
      assert not guard.update(True, sign, -sign * 1.1, sign * 1.1)
    assert not guard.update(True, sign, -sign * 1.1, float('nan'))
    for _ in range(39):
      assert not guard.update(True, sign, -sign * 1.1, sign * 1.1)
    for _ in range(39):
      assert not guard.update(True, -sign, sign * 1.1, -sign * 1.1)
    assert guard.update(True, -sign, sign * 1.1, -sign * 1.1)


def test_wk2_delay_fallback():
  assert steering_delay(0.36, 0.25, True, 0.1) == 0.36
  assert steering_delay(0.36, 0.25, False, 0.1) == 0.25
  for bad in [0., -1., 0.149, 1.01, float('nan'), float('inf')]:
    assert steering_delay(bad, 0.31, True, 0.1) == 0.31
  assert steering_delay(float('nan'), float('nan'), True, 0.17) == 0.17
  assert steering_delay(0., -1., False, 0.) == 0.2


def test_incomplete_or_nonfinite_torque_plan_falls_back():
  from cereal import log
  from openpilot.selfdrive.modeld.constants import ModelConstants
  from openpilot.sunnypilot.selfdrive.controls.lib.latcontrol_torque_ext_base import LatControlTorqueExtBase
  ext = LatControlTorqueExtBase.__new__(LatControlTorqueExtBase)
  ext.update_model_v2(None)
  assert not ext.model_valid
  model = log.ModelDataV2.new_message()
  grid = [0.] * len(ModelConstants.T_IDXS)
  model.orientation.x = model.orientation.y = model.acceleration.y = grid
  for field, key in [(model.orientation, 'x'), (model.orientation, 'y'), (model.acceleration, 'y')]:
    for bad in [grid[:-1], grid + [0.], grid[:-1] + [float('nan')], [float('inf')] + grid[1:]]:
      setattr(field, key, bad)
      ext.update_model_v2(model)
      assert not ext.model_valid
    setattr(field, key, grid)
    ext.update_model_v2(model)
    assert ext.model_valid


def test_trace_flush_and_drop_on_failure(monkeypatch):
  from openpilot.common.wk2_trace import SteeringTrace, cloudlog
  records = []
  trace = SteeringTrace('test', 'id value')
  monkeypatch.setattr(cloudlog, 'event', lambda name, **kw: records.append((name, kw)))
  trace.add(1)
  assert not trace.rows
  for i in range(10):
    trace.add(i, float('nan'))
  assert records == [('test', {'columns': 'id value', 'samples': [[i, None] for i in range(10)]})]
  trace.add(11, 0., flush=True)
  assert records[-1][1]['samples'] == [[11, 0.]]

  def broken(*args, **kw):
    raise OSError

  monkeypatch.setattr(cloudlog, 'event', broken)
  for i in range(30):
    trace.add(i, 0.)
  assert not trace.rows


def test_invalid_selected_request_disables_lateral_before_clipping():
  from openpilot.selfdrive.controls.lib.wk2_steering import valid_steering_target

  class Services(dict):
    valid = {'lateralManeuverPlan': False}

  action = SimpleNamespace(desiredCurvature=0.01)
  maneuver = SimpleNamespace(desiredCurvature=0.)
  sm = Services(modelV2=SimpleNamespace(action=action), lateralManeuverPlan=maneuver)
  for plan in [action, maneuver]:
    sm.valid['lateralManeuverPlan'] = plan is maneuver
    assert valid_steering_target(sm)
    for bad in [float('nan'), float('inf'), -float('inf')]:
      plan.desiredCurvature = bad
      assert not valid_steering_target(sm)
      sm.valid['lateralManeuverPlan'] = plan is not maneuver
      assert valid_steering_target(sm)
      sm.valid['lateralManeuverPlan'] = plan is maneuver
    plan.desiredCurvature = -0.01
    assert valid_steering_target(sm)


def test_reserve_preview_preserves_regular_warning_and_cooldown():
  for sign in (-1, 1):
    guard = SteeringReserve()
    regular, preview = [], []
    for i in range(1100):
      # A second turn during cooldown cannot start another preview.
      active = i < 60 or 100 <= i < 150 or i >= 1040
      if guard.update(active, -sign, sign * 2., sign, preview_allowed=True):
        regular.append(i)
      if guard.preview:
        preview.append(i)
    assert regular == [39, 1079]
    assert preview == [*range(24, 39), *range(1064, 1079)]


def test_reserve_preview_requires_one_clear_sustained_turn():
  for break_at, changed in [
    (0, (True, -1., 2., 1., False)),  # driver input even at the beginning of the window
    (10, (True, -1.01, 2., 1., True)),  # impossible normalized torque
    (10, (True, -.98, 2., 1., True)),  # only 14 severe samples remain
    (10, (True, -1., 1.5, .5, True)),
    (10, (True, -1., 2., 1.5, True)),
    (24, (True, -1., 2., 1., False)),
  ]:
    guard = SteeringReserve()
    for i in range(40):
      active, applied, desired, actual, clear = changed if i == break_at else (True, -1., 2., 1., True)
      assert guard.update(active, applied, desired, actual, preview_allowed=clear) == (i == 39)
      assert not guard.preview

  guard = SteeringReserve()
  for i in range(25):
    assert not guard.update(True, -1. if i >= 10 else -.96, 2., 1., preview_allowed=True)
  assert guard.preview


def test_reserve_preview_interruptions_never_suppress_normal_warning():
  for args in [(False, -1., 2., 1., True), (True, -1., 2., float('nan'), True),
               (True, 1., -2., -1., True), (True, -1., 2., 1., False), (True, -1., 2., 2., True)]:
    guard = SteeringReserve()
    for _ in range(25):
      assert not guard.update(True, -1., 2., 1., preview_allowed=True)
    assert guard.preview
    assert not guard.update(*args[:4], preview_allowed=args[4])
    assert not guard.preview
    assert not guard.update(False, 0., 0., 0.)
    for i in range(40):
      assert guard.update(True, -1., 2., 1., preview_allowed=True) == (i == 39)
      assert not guard.preview


def test_finite_params_keep_the_last_good_value():
  from openpilot.selfdrive.controls.lib.wk2_steering import FiniteParams
  good = dict(stiffnessFactor=1.1, steerRatio=16.5, angleOffsetDeg=0.4, roll=0.02)
  fp = FiniteParams(15.)
  start = fp.update(SimpleNamespace(**dict.fromkeys(good, float('nan'))))
  assert (start.stiffnessFactor, start.steerRatio, start.angleOffsetDeg, start.roll) == (1., 15., 0., 0.)
  lp = SimpleNamespace(**good)
  assert fp.update(lp) is lp  # untouched while finite
  for name in good:
    for value in (float('nan'), float('inf'), -float('inf')):
      moved = good | {k: v + 0.01 for k, v in good.items()} | {name: value}
      out = vars(fp.update(SimpleNamespace(**moved)))
      assert out == {k: good[k] if k == name else good[k] + 0.01 for k in good}  # the other fields stay live
      fp.update(lp)
