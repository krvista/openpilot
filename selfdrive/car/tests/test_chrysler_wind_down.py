from cereal import car
from opendbc.car import structs
from opendbc.car.car_helpers import interfaces
from opendbc.car.chrysler.values import CAR

CAR_NAME = CAR.JEEP_GRAND_CHEROKEE_2019
V = 55 / 3.6  # lateral pauses here with MADS still engaged (low-speed hold floor), above the torque cut


def make():
  CI = interfaces[CAR_NAME]
  CP = CI.get_non_essential_params(CAR_NAME)
  CP_SP = CI.get_non_essential_params_sp(CP, CAR_NAME)
  ci = CI(CP, CP_SP)
  cs = ci.CS
  cs.out = structs.CarState(vEgo=V, steeringTorqueEps=0.)
  cs.lkas_car_model, cs.button_counter, cs.auto_high_beam = 0, 0, 0
  cs.lkas_heartbit = dict.fromkeys(("LKAS_DISABLED", "AUTO_HIGH_BEAM", "FORWARD_1", "FORWARD_2", "FORWARD_3"), 0)
  return ci.CC, cs


def step(cc, cs, lat_active, enabled, mads_enabled, torque=1.0, frames=2):
  CC = car.CarControl.new_message(latActive=lat_active, enabled=enabled)
  CC.actuators.torque = torque
  CC = CC.as_reader()
  CC_SP = structs.CarControlSP()
  CC_SP.mads.enabled = mads_enabled
  for _ in range(frames):
    cs.out.steeringTorqueEps = cc.apply_torque_last  # EPS motor follows the command
    cc.update(CC, CC_SP, cs, 0)
  return cc.apply_torque_last


def ramp_up(cc, cs):
  for _ in range(300):  # past the 2 s LKAS-bit lockout, then the 3/frame torque ramp
    step(cc, cs, True, False, True)
  assert cc.apply_torque_last > 100


def test_winds_down_while_mads_still_engaged():
  cc, cs = make()
  ramp_up(cc, cs)
  last = cc.apply_torque_last
  after = step(cc, cs, False, False, True)
  assert 0 < after < last  # stepped down by STEER_DELTA_DOWN, not cut


def test_cuts_at_once_after_a_full_disengage():
  # panda no longer allows lateral after MADS/openpilot disengage and would block any non-zero torque frame
  cc, cs = make()
  ramp_up(cc, cs)
  assert step(cc, cs, False, False, False) == 0
