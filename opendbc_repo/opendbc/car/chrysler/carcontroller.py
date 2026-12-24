from opendbc.can import CANPacker
from opendbc.car import Bus, DT_CTRL
from opendbc.car.lateral import apply_meas_steer_torque_limits
from opendbc.car.chrysler import chryslercan
from opendbc.car.chrysler.values import CAR, CUSW_CARS, RAM_CARS, CarControllerParams, ChryslerFlags, RAM_DT
from opendbc.car.interfaces import CarControllerBase

from opendbc.sunnypilot.car.chrysler.carcontroller_ext import CarControllerExt
from opendbc.sunnypilot.car.chrysler.icbm import IntelligentCruiseButtonManagementInterface
from opendbc.sunnypilot.car.chrysler.mads import MadsCarController
from opendbc.sunnypilot.car.chrysler.values_ext import ChryslerFlagsSP

# HIGHER_MIN_STEERING_SPEED EPS (WK2): torque left on below this speed is cut at once instead of wound down. The EPS
# sets a PERMANENT LKAS fault after ~0.7 s of torque below ~47.4 km/h (drivelog 95-97); on a4 (d2ed7f5c5) a full-torque
# curve under hard braking (-1.5..-2 m/s^2) dropped lateral at the 47.9 km/h floor with 261 units on, and 0.96 s into
# the 1.74 s wind-down, at 41.8 km/h with 114 units left, the EPS faulted (lateral lost for 14.6 min). Panda allows a
# cut to 0 (it only limits moving away from 0), as a driver override already does.
LOW_SPEED_TORQUE_CUT = 47.6 / 3.6  # m/s


def wind_down(apply_torque_last: int, delta_down: int, v_ego: float, cut_speed: float) -> int:
  """One step of the no-override wind-down toward 0, or 0 at once below cut_speed."""
  if v_ego < cut_speed:
    return 0
  if apply_torque_last > 0:
    return max(apply_torque_last - delta_down, 0)
  return min(apply_torque_last + delta_down, 0)


class WK2TorqueRecovery:
  """Suppress a one-step rebound as the target unwinds during a sustained driver override (50 Hz)."""
  def __init__(self):
    self.reset()

  def reset(self):
    self.reference: int | None = None
    self.direction = 0
    self.high_frames = 0
    self.exit_frames = 0
    self.high_target = 0.
    self.low_target = 0.
    self.recovery_frames = 0

  def update(self, CC, CS, request: int, last: int, limits: CarControllerParams) -> int:
    motor = CS.steeringTorqueEps
    # Carry a separate unmodified command until the two agree. Repeated dips cannot stack the
    # reduction, and a quick unwind through zero must not start the opposite command earlier.
    previous = last if self.reference is None else self.reference
    reference = apply_meas_steer_torque_limits(request, previous, motor, limits)

    direction = 1 if last > 0 else -1
    # Torque is left-positive, curvature right-positive. Compare in the direction of assistance.
    target = -direction * CC.actuators.curvature * CS.vEgo ** 2
    actual = -direction * CC.currentCurvature * CS.vEgo ** 2
    opposing = (CS.canValid and not (CS.steerFaultTemporary or CS.steerFaultPermanent or CS.leftBlinker or CS.rightBlinker
                                     or CC.leftBlinker or CC.rightBlinker or CS.leftBlindspot or CS.rightBlindspot)
                and CS.vEgo > 17.5 and CS.steeringPressed and direction * CS.steeringTorque <= -140
                and direction * request > 0 and 0. < target < 2.5 and 0. < actual < 1.)
    # Discard an unfinished exit if demand rises again, even in the same direction.
    if not opposing or direction != self.direction or (self.exit_frames and target > self.low_target + 0.15):
      self.high_frames = self.exit_frames = self.recovery_frames = 0
    self.direction = direction

    # First require 200 ms of high demand and undertracking. No change during the deficit.
    high = opposing and abs(last) >= 100 and abs(request) >= 150 and direction * motor > 0 and target > max(0.8, actual + 0.45)
    self.high_frames = min(10, self.high_frames + 1) if high else 0
    if self.high_frames == 10:
      self.exit_frames = 60  # at most 1.2 s after high demand ends
      self.high_target = self.low_target = target
    elif self.exit_frames:
      self.exit_frames -= 1
      self.low_target = min(self.low_target, target)

    # Only filter renewed growth immediately after a decrease. A sustained rise resumes at the
    # normal rate. Stop on a new turn, release, or renewed tracking deficit.
    goal = reference
    unwinding = (self.exit_frames > 0 and self.high_target - target > 0.25 and target <= min(1.2, actual + 0.45)
                 and abs(request) <= 175 and abs(last) >= 15)
    if not unwinding:
      self.recovery_frames = 0
    elif direction * reference < abs(last):
      self.recovery_frames = 3  # 60 ms
    elif self.recovery_frames:
      self.recovery_frames -= 1
      goal = direction * min(abs(reference), max(abs(last), abs(reference) - limits.STEER_DELTA_UP))

    # Always use the actual motor measurement and last transmitted torque for the final limits.
    output = reference
    if previous != last or goal != reference:
      output = apply_meas_steer_torque_limits(goal, last, motor, limits)
    self.reference = reference if reference != output else None
    return output


class CarController(CarControllerBase, MadsCarController, CarControllerExt, IntelligentCruiseButtonManagementInterface):
  def __init__(self, dbc_names, CP, CP_SP):
    CarControllerBase.__init__(self, dbc_names, CP, CP_SP)
    MadsCarController.__init__(self)
    CarControllerExt.__init__(self, CP, CP_SP)
    IntelligentCruiseButtonManagementInterface.__init__(self, CP, CP_SP)
    self.apply_torque_last = 0
    self.torque_recovery = WK2TorqueRecovery() if CP.carFingerprint == CAR.JEEP_GRAND_CHEROKEE_2019 else None

    self.hud_count = 0
    self.last_lkas_falling_edge = 0
    self.lkas_control_bit_prev = False
    self.last_button_frame = 0

    self.packer = CANPacker(dbc_names[Bus.pt])
    self.params = CarControllerParams(CP)

  def update(self, CC, CC_SP, CS, now_nanos):
    MadsCarController.update(self, CC, CC_SP, CS)
    can_sends = []

    lkas_active = CC.latActive and self.lkas_control_bit_prev

    # cruise buttons
    if (self.frame - self.last_button_frame) * DT_CTRL > 0.05:
      das_bus = 2 if self.CP.carFingerprint in RAM_CARS else 0

      # ACC cancellation
      if CC.cruiseControl.cancel:
        self.last_button_frame = self.frame
        can_sends.append(chryslercan.create_cruise_buttons(self.packer, CS.button_counter + 1, das_bus, cancel=True))

      # ACC resume from standstill
      elif CC.cruiseControl.resume:
        self.last_button_frame = self.frame
        can_sends.append(chryslercan.create_cruise_buttons(self.packer, CS.button_counter + 1, das_bus, resume=True))

    # HUD alerts
    if self.frame % 25 == 0:
      if CS.lkas_car_model != -1:
        can_sends.append(chryslercan.create_lkas_hud(self.packer, self.CP, lkas_active, CC.hudControl.visualAlert,
                                                     self.hud_count, CS.lkas_car_model, CS.auto_high_beam, self.mads))
        self.hud_count += 1

    # steering
    if self.frame % self.params.STEER_STEP == 0:

      # TODO: can we make this more sane? why is it different for all the cars?
      lkas_control_bit = self.lkas_control_bit_prev
      if self.CP_SP.flags & ChryslerFlagsSP.NO_MIN_STEERING_SPEED or self.CP.carFingerprint in RAM_DT:
        lkas_control_bit = CarControllerExt.get_lkas_control_bit(self, CS, CC, lkas_control_bit)
      elif CS.out.vEgo > self.CP.minSteerSpeed:
        lkas_control_bit = True
      elif self.CP.flags & ChryslerFlags.HIGHER_MIN_STEERING_SPEED:
        # controls decides where lateral runs below minSteerSpeed (it searches for the lowest speeds this EPS
        # accepts, see selfdrive/controls/lib/low_speed_reengage.py), so the bit follows CC.latActive there: up
        # whenever lateral is requested, and once it no longer is, down only below minSteerSpeed - 3.5 (as before
        # the search; 50-63 km/h with the bit up and no torque is the long-standing behaviour) and only after the
        # wind-down below has taken the torque to zero.
        if CC.latActive:
          lkas_control_bit = True
        elif CS.out.vEgo < (self.CP.minSteerSpeed - 3.5) and self.apply_torque_last == 0:
          lkas_control_bit = False
      elif self.CP.carFingerprint in RAM_CARS:
        if CS.out.vEgo < (self.CP.minSteerSpeed - 0.5):
          lkas_control_bit = False
      elif self.CP.carFingerprint in CUSW_CARS:
        if CS.out.vEgo < (self.CP.minSteerSpeed - 2.0):
          lkas_control_bit = False

      # EPS faults if LKAS re-enables too quickly
      lkas_control_bit = lkas_control_bit and (self.frame - self.last_lkas_falling_edge > 200)

      if not lkas_control_bit and self.lkas_control_bit_prev:
        self.last_lkas_falling_edge = self.frame
      self.lkas_control_bit_prev = lkas_control_bit

      # steer torque
      new_torque = int(round(CC.actuators.torque * self.params.STEER_MAX))
      if self.torque_recovery is not None and lkas_active and lkas_control_bit:
        apply_torque = self.torque_recovery.update(CC, CS.out, new_torque, self.apply_torque_last, self.params)
      else:
        apply_torque = apply_meas_steer_torque_limits(new_torque, self.apply_torque_last, CS.out.steeringTorqueEps, self.params)
        if self.torque_recovery is not None:
          self.torque_recovery.reset()
      if not lkas_active or not lkas_control_bit:
        # No wind-down while the EPS reports a temporary LKAS fault: it is rejecting torque and
        # the ramp only prolongs the fault (seen on a WK2 override-induced fault).
        # Only while openpilot or MADS is still engaged (e.g. lateral paused below the low-speed floor): after a full
        # disengage panda no longer allows lateral and blocks any non-zero torque frame, so cut to zero at once there.
        lateral_allowed = CC.enabled or CC_SP.mads.enabled
        if lateral_allowed and lkas_control_bit and not CS.out.steeringPressed and not CS.out.steerFaultTemporary \
            and self.apply_torque_last != 0:
          # Assist deactivated without driver override (e.g. speed dropped below the
          # min-steer-speed hold window mid-corner): wind torque down at STEER_DELTA_DOWN
          # instead of cutting to zero in a single step. Driver override still cuts
          # immediately, and once the LKAS control bit is down the EPS ignores torque anyway.
          cut_speed = LOW_SPEED_TORQUE_CUT if self.CP.flags & ChryslerFlags.HIGHER_MIN_STEERING_SPEED else 0.
          apply_torque = wind_down(self.apply_torque_last, self.params.STEER_DELTA_DOWN, CS.out.vEgo, cut_speed)
        else:
          apply_torque = 0
      self.apply_torque_last = apply_torque

      can_sends.append(chryslercan.create_lkas_command(self.packer, self.CP, int(apply_torque), lkas_control_bit))

    if self.frame % 10 == 0 and self.CP.carFingerprint not in (RAM_CARS | CUSW_CARS):
      can_sends.append(MadsCarController.create_lkas_heartbit(self.packer, CS.lkas_heartbit, self.mads))

    # Intelligent Cruise Button Management
    can_sends.extend(IntelligentCruiseButtonManagementInterface.update(self, CS, CC_SP, self.packer, self.frame, self.last_button_frame))

    self.frame += 1

    new_actuators = CC.actuators.as_builder()
    new_actuators.torque = self.apply_torque_last / self.params.STEER_MAX
    new_actuators.torqueOutputCan = self.apply_torque_last

    return new_actuators, can_sends
