#!/usr/bin/env python3
import math
from numbers import Number

from cereal import car, log
import cereal.messaging as messaging
from openpilot.common.constants import CV
from openpilot.common.params import Params
from openpilot.common.realtime import config_realtime_process, DT_CTRL, Priority, Ratekeeper
from openpilot.common.swaglog import cloudlog
from openpilot.common.wk2_trace import SteeringTrace

from opendbc.car.car_helpers import interfaces
from opendbc.car.vehicle_model import VehicleModel
from openpilot.sunnypilot.modeld_v2.camera_offset_helper import read_adaptive_shifts
from openpilot.selfdrive.controls.lib.curve_centering import CurveCentering, read_camera_offset, read_enabled as curve_centering_enabled
from openpilot.selfdrive.controls.lib.curve_exit_lead import CurveExitLead
from openpilot.selfdrive.controls.lib.straight_centering import StraightCentering, PARAM as STRAIGHT_CENTERING
from openpilot.sunnypilot.livedelay.helpers import get_model_lat_lead
from openpilot.selfdrive.controls.lib.low_speed_reengage import LowSpeedReengage, read_toggle as read_low_speed_reengage, \
                                                               default_state_path as low_speed_state_path
from openpilot.selfdrive.controls.lib.wk2_steering import WK2, BrakeReentry, DriverYield, FiniteParams, low_speed_curve, valid_steering_target
from openpilot.selfdrive.controls.lib.drive_helpers import clip_curvature
from openpilot.selfdrive.controls.lib.latcontrol import LatControl
from openpilot.selfdrive.controls.lib.latcontrol_pid import LatControlPID
from openpilot.selfdrive.controls.lib.latcontrol_angle import LatControlAngle, STEER_ANGLE_SATURATION_THRESHOLD
from openpilot.selfdrive.controls.lib.latcontrol_torque import LatControlTorque
from openpilot.selfdrive.controls.lib.longcontrol import LongControl
from openpilot.selfdrive.modeld.modeld import LAT_SMOOTH_SECONDS
from openpilot.selfdrive.locationd.helpers import PoseCalibrator, Pose

from openpilot.sunnypilot.selfdrive.controls.controlsd_ext import ControlsExt

State = log.SelfdriveState.OpenpilotState
LaneChangeState = log.LaneChangeState
LaneChangeDirection = log.LaneChangeDirection

ACTUATOR_FIELDS = tuple(car.CarControl.Actuators.schema.fields.keys())


class Controls(ControlsExt):
  def __init__(self) -> None:
    self.params = Params()
    cloudlog.info("controlsd is waiting for CarParams")
    self.CP = messaging.log_from_bytes(self.params.get("CarParams", block=True), car.CarParams)
    cloudlog.info("controlsd got CarParams")

    # Initialize sunnypilot controlsd extension and base model state
    ControlsExt.__init__(self, self.CP, self.params)

    self.CI = interfaces[self.CP.carFingerprint](self.CP, self.CP_SP)

    self.sm = messaging.SubMaster(['liveDelay', 'liveParameters', 'liveTorqueParameters', 'modelV2', 'selfdriveState',
                                   'liveCalibration', 'livePose', 'longitudinalPlan', 'lateralManeuverPlan', 'carState', 'carOutput',
                                   'driverMonitoringState', 'onroadEvents', 'driverAssistance', 'liveDelay'] + self.sm_services_ext,
                                  poll='selfdriveState')
    self.pm = messaging.PubMaster(['carControl', 'controlsState'] + self.pm_services_ext)

    self.steer_limited_by_safety = False
    self.curvature = 0.0
    self.desired_curvature = 0.0
    self.lat_active_prev = False

    self.pose_calibrator = PoseCalibrator()
    self.calibrated_pose: Pose | None = None

    self.curve_centering = CurveCentering(curve_centering_enabled(self.params), read_camera_offset(self.params))
    self.curve_exit_lead = CurveExitLead(curve_centering_enabled(self.params, "CurveExitLead"))
    self.car_fingerprint = str(self.CP.carFingerprint)
    self.straight_centering = StraightCentering(self.car_fingerprint == WK2 and curve_centering_enabled(self.params, STRAIGHT_CENTERING))
    self.low_speed_reengage = LowSpeedReengage(self.CP, read_low_speed_reengage(self.params), low_speed_state_path())
    self.brake_reentry = BrakeReentry() if self.car_fingerprint == WK2 else None
    self.finite_params = FiniteParams(self.CP.steerRatio) if self.car_fingerprint == WK2 else None
    self.driver_yield = DriverYield() if self.car_fingerprint == WK2 else None
    self.steering_trace = SteeringTrace("wk2_control", "carStateNs modelFrame active waiting floorKph ramp planLagMs lagMs " +
                                        "centerAy exitAy nnlc preYield postYield applied limitMargin straightAy") if self.driver_yield else None
    self.LoC = LongControl(self.CP, self.CP_SP)
    self.VM = VehicleModel(self.CP)
    self.LaC: LatControl
    if self.CP.steerControlType == car.CarParams.SteerControlType.angle:
      self.LaC = LatControlAngle(self.CP, self.CP_SP, self.CI, DT_CTRL)
    elif self.CP.lateralTuning.which() == 'pid':
      self.LaC = LatControlPID(self.CP, self.CP_SP, self.CI, DT_CTRL)
    elif self.CP.lateralTuning.which() == 'torque':
      self.LaC = LatControlTorque(self.CP, self.CP_SP, self.CI, DT_CTRL)

    self.LaC = ControlsExt.initialize_lateral_control(self, self.LaC, self.CI, DT_CTRL)

  def update(self):
    self.sm.update(15)
    if self.sm.updated["liveCalibration"]:
      self.pose_calibrator.feed_live_calib(self.sm['liveCalibration'])
    if self.sm.updated["livePose"]:
      device_pose = Pose.from_live_pose(self.sm['livePose'])
      self.calibrated_pose = self.pose_calibrator.build_calibrated_pose(device_pose)

  def state_control(self):
    CS = self.sm['carState']

    # Update VehicleModel
    lp = self.sm['liveParameters']
    if self.finite_params is not None:
      lp = self.finite_params.update(lp)
    x = max(lp.stiffnessFactor, 0.1)
    sr = max(lp.steerRatio, 0.1)
    self.VM.update_params(x, sr)

    steer_angle_without_offset = math.radians(CS.steeringAngleDeg - lp.angleOffsetDeg)
    self.curvature = -self.VM.calc_curvature(steer_angle_without_offset, CS.vEgo, lp.roll)

    # Update Torque Params
    if self.CP.lateralTuning.which() == 'torque':
      torque_params = self.sm['liveTorqueParameters']
      if self.sm.all_checks(['liveTorqueParameters']) and torque_params.useParams:
        self.LaC.update_live_torque_params(torque_params.latAccelFactorFiltered, torque_params.latAccelOffsetFiltered,
                                           torque_params.frictionCoefficientFiltered)

        self.LaC.extension.update_limits()

      self.LaC.extension.update_model_v2(self.sm['modelV2'])

      self.LaC.extension.update_lateral_lag(self.lat_delay)

    long_plan = self.sm['longitudinalPlan']
    model_v2 = self.sm['modelV2']

    CC = car.CarControl.new_message()
    CC.enabled = self.sm['selfdriveState'].enabled

    # Check which actuators can be enabled
    # minSteerSpeed hysteresis: EPS units with a high minimum steer speed keep assisting
    # below that speed once torque is already flowing (Chrysler HIGHER_MIN_STEERING_SPEED
    # EPS engages at 17.5 m/s but holds assist on the way down — "17 on the way up, 13 on
    # the way down once engaged" per opendbc, and the carcontroller already holds the LKAS
    # bit to minSteerSpeed - 3). Cutting latActive exactly at minSteerSpeed removes all
    # steering torque in a single step mid-corner (drivelog: 32/32 cuts at exactly
    # minSteerSpeed, up to saturated torque). Once lateral is active, hold it down to
    # minSteerSpeed - 3.0 (stays above the carcontroller's LKAS-bit drop at -3.5 so the
    # wind-down happens while the EPS still accepts torque). Entry is unchanged.
    # Hold floor widened from -2.5 after 21 WK2 routes on the -2.5 build: 12,121 assisted frames in
    # [-2.5, 0) with EPS motor torque tracking the command (corr 0.82, gain 80% of
    # >= minSteerSpeed), and 89 ramp-band frames in [-3.0, -2.5) with corr 0.93 / gain
    # 100%; the only steer faults coincided with driver override, not low-speed torque.
    # Since then LowSpeedReengage owns both speeds and searches for the lowest the EPS accepts (see low_speed_reengage.py).
    min_lat_speed = self.low_speed_reengage.min_lat_speed(CS.vEgo, CS.aEgo, self.sm['carOutput'].actuatorsOutput.torque)
    standstill = abs(CS.vEgo) <= min_lat_speed or CS.standstill

    if self.brake_reentry is not None:
      blocked = self.brake_reentry.blocked(self.low_speed_reengage, CS.vEgo, CS.aEgo, self.sm['carOutput'].actuatorsOutput.torque, min_lat_speed)
      standstill = standstill or blocked

    # Get which state to use for active lateral control
    _lat_active = self.get_lat_active(self.sm)
    if self.car_fingerprint == WK2 and not valid_steering_target(self.sm):
      # Use the inactive path (measured curvature and controller reset).
      # Zeroing the final actuator alone leaves NaNs in future requests.
      _lat_active = False

    CC.latActive = _lat_active and not CS.steerFaultTemporary and not CS.steerFaultPermanent and \
                   (not standstill or self.CP.steerAtStandstill)
    self.lat_active_prev = CC.latActive
    self.low_speed_reengage.update(CC.latActive, CS.vEgo, CS.steerFaultTemporary or CS.steerFaultPermanent, CS.steeringPressed,
                                   self.sm['carOutput'].actuatorsOutput.torque, CS.steeringTorqueEps, CS.steeringTorque)
    CC.longActive = CC.enabled and not any(e.overrideLongitudinal for e in self.sm['onroadEvents']) and \
                    (self.CP.openpilotLongitudinalControl or not self.CP_SP.pcmCruiseSpeed)

    actuators = CC.actuators
    actuators.longControlState = self.LoC.long_control_state

    # Enable blinkers while lane changing
    if model_v2.meta.laneChangeState != LaneChangeState.off:
      CC.leftBlinker = model_v2.meta.laneChangeDirection == LaneChangeDirection.left
      CC.rightBlinker = model_v2.meta.laneChangeDirection == LaneChangeDirection.right

    if not CC.latActive:
      self.LaC.reset()
    if not CC.longActive:
      self.LoC.reset()

    # accel PID loop
    pid_accel_limits = self.CI.get_pid_accel_limits(self.CP, self.CP_SP, CS.vEgo, CS.vCruise * CV.KPH_TO_MS)
    actuators.accel = float(self.LoC.update(CC.longActive, CS, long_plan.aTarget, long_plan.shouldStop, pid_accel_limits))

    # Steering PID loop and lateral MPC
    # Reset desired curvature to current to avoid violating the limits on engage
    curve_centering = exit_delta = straight_centering = 0.
    if self.sm.valid['lateralManeuverPlan']:
      self.straight_centering.reset()
      new_desired_curvature = self.sm['lateralManeuverPlan'].desiredCurvature if CC.latActive else self.curvature
    else:
      curve_centering = self.curve_centering.update(CC.latActive, model_v2, self.sm.updated['modelV2'], CS,
                                                    self.sm['carOutput'].actuatorsOutput.torque)
      straight_centering = self.straight_centering.update(CC.latActive, model_v2, self.sm.updated['modelV2'], CS, self.curvature)
      model_curvature = self.curve_exit_lead.update(model_v2, CS.vEgo, model_v2.action.desiredCurvature,
                                                    self.lat_delay + get_model_lat_lead(self.car_fingerprint, CS.vEgo))  # as modeld
      exit_delta = model_curvature - model_v2.action.desiredCurvature
      new_desired_curvature = model_curvature + curve_centering + straight_centering if CC.latActive else self.curvature
    self.desired_curvature, curvature_limited = clip_curvature(CS.vEgo, self.desired_curvature, new_desired_curvature, lp.roll)
    # Tracking uses the latest lagd sample, while NNLC lookahead and curve
    # exit use the slower plan cadence. Respect the fixed setting in both.
    lag = self.wk2_delay(self.sm, self.lat_delay) if self.car_fingerprint == WK2 else self.sm["liveDelay"].lateralDelay
    lat_delay = lag + LAT_SMOOTH_SECONDS

    actuators.curvature = self.desired_curvature
    steer, steeringAngleDeg, lac_log = self.LaC.update(CC.latActive, CS, self.VM, lp,
                                                       self.steer_limited_by_safety, self.desired_curvature,
                                                       self.calibrated_pose, curvature_limited, lat_delay)
    actuators.torque = float(steer) * self.low_speed_reengage.torque_scale  # 1 except just after a low-speed entry
    if self.driver_yield is not None:
      limit_growth = (CC.latActive and CS.steeringPressed and CS.canValid and not self.sm.valid['lateralManeuverPlan']
                      and not (CS.leftBlinker or CS.rightBlinker or CS.leftBlindspot or CS.rightBlindspot)
                      and model_v2.meta.laneChangeState == LaneChangeState.off
                      and self.sm.all_checks(['carState', 'carOutput', 'modelV2'])
                      and low_speed_curve(CS.vEgo, model_v2))
      actuators.torque = self.driver_yield.update(CC.latActive, CS.steeringPressed, CS.steeringTorque, CS.steeringTorqueEps,
                                                 self.sm['carOutput'].actuatorsOutput.torque, actuators.torque, limit_growth)
    actuators.steeringAngleDeg = float(steeringAngleDeg)
    # Ensure no NaNs/Infs
    for p in ACTUATOR_FIELDS:
      attr = getattr(actuators, p)
      if not isinstance(attr, Number):
        continue

      if not math.isfinite(attr):
        cloudlog.error(f"actuators.{p} not finite {actuators.to_dict()}")
        setattr(actuators, p, 0.0)

    if self.steering_trace is not None:
      # carStateNs and modelFrame join the trace to the logged torqueState
      # (P/I/D/feedforward), raw model curvature, carOutput and EPS feedback.
      self.trace_state = (min_lat_speed, lat_delay, curve_centering, exit_delta, steer, straight_centering)

    return CC, lac_log

  def publish(self, CC, lac_log):
    CS = self.sm['carState']

    # Orientation and angle rates can be useful for carcontroller
    # Only calibrated (car) frame is relevant for the carcontroller
    CC.currentCurvature = self.curvature
    if self.calibrated_pose is not None:
      CC.orientationNED = self.calibrated_pose.orientation.xyz.tolist()
      CC.angularVelocity = self.calibrated_pose.angular_velocity.xyz.tolist()

    CC.cruiseControl.override = CC.enabled and not CC.longActive and (self.CP.openpilotLongitudinalControl or not self.CP_SP.pcmCruiseSpeed)
    # Suppress cancel during the boot window while selfdrived is not yet engageable. If the user
    # enables ACC before openpilot finishes initializing, an immediate cancel spam can put some ACC
    # ECUs (e.g. Chrysler/Jeep) into a hard fault that survives until ignition cycle. Time-bounded
    # to the first 10 s so a mid-drive NO_ENTRY condition (engageable=False) can never suppress the
    # cancel that keeps the car's cruise state in sync with openpilot.
    CC.cruiseControl.cancel = (CS.cruiseState.enabled and (not CC.enabled or not self.CP.pcmCruise)
                               and (self.sm['selfdriveState'].engageable or self.sm.frame * DT_CTRL > 10.))
    CC.cruiseControl.resume = CC.enabled and CS.cruiseState.standstill and not self.sm['longitudinalPlan'].shouldStop

    hudControl = CC.hudControl
    hudControl.setSpeed = float(CS.vCruiseCluster * CV.KPH_TO_MS)
    hudControl.speedVisible = CC.enabled
    hudControl.lanesVisible = CC.enabled
    hudControl.leadVisible = self.sm['longitudinalPlan'].hasLead
    hudControl.leadDistanceBars = self.sm['selfdriveState'].personality.raw + 1
    hudControl.visualAlert = self.sm['selfdriveState'].alertHudVisual

    hudControl.rightLaneVisible = True
    hudControl.leftLaneVisible = True
    if self.sm.valid['driverAssistance']:
      hudControl.leftLaneDepart = self.sm['driverAssistance'].leftLaneDeparture
      hudControl.rightLaneDepart = self.sm['driverAssistance'].rightLaneDeparture

    if self.get_lat_active(self.sm):
      CO = self.sm['carOutput']
      if self.CP.steerControlType == car.CarParams.SteerControlType.angle:
        self.steer_limited_by_safety = abs(CC.actuators.steeringAngleDeg - CO.actuatorsOutput.steeringAngleDeg) > \
                                              STEER_ANGLE_SATURATION_THRESHOLD
      else:
        self.steer_limited_by_safety = abs(CC.actuators.torque - CO.actuatorsOutput.torque) > 1e-2

    # TODO: both controlsState and carControl valids should be set by
    #       sm.all_checks(), but this creates a circular dependency

    # controlsState
    dat = messaging.new_message('controlsState')
    dat.valid = CS.canValid
    cs = dat.controlsState

    cs.curvature = self.curvature
    cs.longitudinalPlanMonoTime = self.sm.logMonoTime['longitudinalPlan']
    cs.lateralPlanMonoTime = self.sm.logMonoTime['modelV2']
    cs.desiredCurvature = self.desired_curvature
    cs.longControlState = self.LoC.long_control_state
    cs.upAccelCmd = float(self.LoC.pid.p)
    cs.uiAccelCmd = float(self.LoC.pid.i)
    cs.ufAccelCmd = float(self.LoC.pid.f)
    cs.forceDecel = bool((self.sm['driverMonitoringState'].alertLevel == log.DriverMonitoringState.AlertLevel.three) or
                         (self.sm['selfdriveState'].state == State.softDisabling))

    lat_tuning = self.CP.lateralTuning.which()
    if self.CP.steerControlType == car.CarParams.SteerControlType.angle:
      cs.lateralControlState.angleState = lac_log
    elif lat_tuning == 'pid':
      cs.lateralControlState.pidState = lac_log
    elif lat_tuning == 'torque':
      cs.lateralControlState.torqueState = lac_log

    self.pm.send('controlsState', dat)

    # carControl
    cc_send = messaging.new_message('carControl')
    cc_send.valid = CS.canValid
    cc_send.carControl = CC
    self.pm.send('carControl', cc_send)

    # Sample after publishing actuators. Include low-speed waiting even when lateral is off.
    if self.steering_trace is not None:
      waiting = self.brake_reentry.waiting
      running = CC.latActive or waiting
      if (running and self.sm.updated['modelV2']) or (not running and self.steering_trace.rows):
        floor, delay, center, exit_delta, steer, straight = self.trace_state
        scale = self.low_speed_reengage.torque_scale
        applied = self.sm['carOutput'].actuatorsOutput.torque
        self.steering_trace.add(self.sm.logMonoTime['carState'], self.sm['modelV2'].frameId, CC.latActive, waiting,
                                round(floor * 3.6, 2), round(scale, 4), round(self.lat_delay * 1000, 2), round(delay * 1000, 2),
                                round(float(center * CS.vEgo**2), 5), round(float(exit_delta * CS.vEgo**2), 5),
                                bool(getattr(getattr(self.LaC, 'extension', None), '_nnlc_enabled', False)),
                                round(float(steer * scale), 5), round(CC.actuators.torque, 5), round(applied, 5),
                                round(1. - abs(applied), 5), round(float(straight * CS.vEgo**2), 5), flush=not running)

  def run(self):
    rk = Ratekeeper(100, print_delay_threshold=None)
    while True:
      self.update()
      CC, lac_log = self.state_control()
      self.publish(CC, lac_log)
      self.get_params_sp(self.sm)
      if self.sm.frame % 500 == 0:  # follow a CameraOffset change in Settings, as modeld does
        self.curve_centering.set_camera_offset(read_camera_offset(self.params))
        self.low_speed_reengage.enabled = read_low_speed_reengage(self.params)
      if self.sm.frame % 10 == 0:  # plus the shift modeld learned on top of it (fades out over curve entry)
        shift, edge = read_adaptive_shifts()
        self.curve_centering.set_adaptive_shift(shift)
        self.straight_centering.set_shift(shift, edge)
      self.run_ext(self.sm, self.pm)
      rk.monitor_time()


def main():
  config_realtime_process(4, Priority.CTRL_HIGH)
  controls = Controls()
  controls.run()


if __name__ == "__main__":
  main()
