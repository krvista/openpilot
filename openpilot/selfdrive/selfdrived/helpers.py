import math
from enum import StrEnum, auto

from openpilot.cereal import messaging
from opendbc.car.structs import car
from openpilot.common.realtime import DT_CTRL
from openpilot.selfdrive.locationd.helpers import Pose
from opendbc.car import ACCELERATION_DUE_TO_GRAVITY
from opendbc.car.lateral import ISO_LATERAL_ACCEL
from opendbc.car.interfaces import ACCEL_MIN, ACCEL_MAX

MIN_EXCESSIVE_ACTUATION_COUNT = int(0.25 / DT_CTRL)
MIN_LATERAL_ENGAGE_BUFFER = int(1 / DT_CTRL)
MIN_ENGAGE_BUFFER = MIN_LATERAL_ENGAGE_BUFFER

# Phase 109 (upstream openpilot 9ada6b94a): excessive-actuation false-positive fix. The lateral check also needs the
# steering angle (controlsState.curvature) to agree with the yaw rate and a valid paramsd (roll / angle offset), and the
# longitudinal check gets the same 1 s engage buffer. Kill: EXCESSIVE_ACT_AGREE = False (previous behaviour).
EXCESSIVE_ACT_AGREE = True


class ExcessiveActuationType(StrEnum):
  LONGITUDINAL = auto()
  LATERAL = auto()


class ExcessiveActuationCheck:
  def __init__(self):
    self._excessive_counter = 0
    self._engaged_counter = 0
    self._long_engaged_counter = 0

  def update(self, sm: messaging.SubMaster, CS: car.CarState, calibrated_pose: Pose) -> ExcessiveActuationType | None:
    # CS.aEgo can be noisy to bumps in the road, transitioning from standstill, losing traction, etc.
    # longitudinal
    accel_calibrated = calibrated_pose.acceleration.x
    long_excessive_accel = accel_calibrated > ACCEL_MAX * 2 or accel_calibrated < ACCEL_MIN * 2
    if EXCESSIVE_ACT_AGREE:
      self._long_engaged_counter = self._long_engaged_counter + 1 if sm['carControl'].longActive else 0
      excessive_long_actuation = self._long_engaged_counter > MIN_ENGAGE_BUFFER and long_excessive_accel
    else:
      excessive_long_actuation = sm['carControl'].longActive and long_excessive_accel

    # lateral
    yaw_rate = calibrated_pose.angular_velocity.yaw
    roll = sm['vehicleParameters'].roll
    roll_compensated_lateral_accel = (CS.vEgo * yaw_rate) - (math.sin(roll) * ACCELERATION_DUE_TO_GRAVITY)

    # A loose mount can give a false yaw rate, so the steering angle must agree. Both need a valid paramsd roll and angle offset
    if EXCESSIVE_ACT_AGREE:
      steering_lateral_accel = (CS.vEgo ** 2 * sm['controlsState'].curvature) - (math.sin(roll) * ACCELERATION_DUE_TO_GRAVITY)
      steering_agrees = roll_compensated_lateral_accel * steering_lateral_accel > 0 and abs(steering_lateral_accel) > ISO_LATERAL_ACCEL
      lat_counting = sm['carControl'].latActive and not CS.steeringPressed and sm['vehicleParameters'].valid
    else:
      steering_agrees = True
      lat_counting = sm['carControl'].latActive and not CS.steeringPressed

    # Prevent false positives after overriding
    excessive_lat_actuation = False
    self._engaged_counter = self._engaged_counter + 1 if lat_counting else 0
    if self._engaged_counter > MIN_LATERAL_ENGAGE_BUFFER:
      if abs(roll_compensated_lateral_accel) > ISO_LATERAL_ACCEL * 2 and steering_agrees:
        excessive_lat_actuation = True

    # deviceMotion acceleration can be noisy due to bad mounting or aliased deviceMotion measurements
    device_motion_valid = abs(CS.aEgo - accel_calibrated) < 2
    self._excessive_counter = self._excessive_counter + 1 if device_motion_valid and (excessive_long_actuation or excessive_lat_actuation) else 0

    excessive_type = None
    if self._excessive_counter > MIN_EXCESSIVE_ACTUATION_COUNT:
      if excessive_long_actuation:
        excessive_type = ExcessiveActuationType.LONGITUDINAL
      else:
        excessive_type = ExcessiveActuationType.LATERAL

    return excessive_type
