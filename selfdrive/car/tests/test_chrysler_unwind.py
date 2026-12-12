from opendbc.car.car_helpers import interfaces
from opendbc.car.chrysler.values import CAR, CarControllerParams
from opendbc.car.lateral import apply_meas_steer_torque_limits

from openpilot.selfdrive.car.tests.test_chrysler_wind_down import make, ramp_up, step


def params(car):
  return CarControllerParams(interfaces[car].get_non_essential_params(car))


def test_wk2_unwinds_faster_others_unchanged():
  wk2 = params(CAR.JEEP_GRAND_CHEROKEE_2019)
  assert (wk2.STEER_DELTA_UP, wk2.STEER_DELTA_DOWN, wk2.STEER_MAX) == (3, 8, 261)
  for car in (CAR.JEEP_GRAND_CHEROKEE, CAR.CHRYSLER_PACIFICA_2020, CAR.CHRYSLER_PACIFICA_2018):
    p = params(car)
    assert (p.STEER_DELTA_UP, p.STEER_DELTA_DOWN) == (3, 3)


def test_wk2_limits_toward_zero_and_across_it():
  p = params(CAR.JEEP_GRAND_CHEROKEE_2019)
  assert apply_meas_steer_torque_limits(0, 200, 200, p) == 192    # unwinding: 8 per frame
  assert apply_meas_steer_torque_limits(0, -200, -200, p) == -192
  assert apply_meas_steer_torque_limits(-100, 5, 5, p) == -3      # crossing zero: still STEER_DELTA_UP
  assert apply_meas_steer_torque_limits(261, 100, 100, p) == 103  # winding up: unchanged


def test_wk2_carcontroller_unwinds_8_per_frame():
  cc, cs = make()
  ramp_up(cc, cs)
  last = cc.apply_torque_last
  assert step(cc, cs, True, True, True, torque=0.0, frames=2) == last - 8  # 50 Hz: one command per 2 frames
