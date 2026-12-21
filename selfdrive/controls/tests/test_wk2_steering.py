from types import SimpleNamespace

from openpilot.selfdrive.controls.lib.low_speed_reengage import LowSpeedReengage
from openpilot.selfdrive.controls.lib.wk2_steering import BrakeReentry, DriverYield, SteeringReserve, STEER_MAX, WK2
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
