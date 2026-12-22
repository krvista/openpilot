#!/usr/bin/env python3
import math
import os
import time
import threading

import openpilot.cereal.messaging as messaging

from openpilot.cereal import log, custom
from opendbc.car.structs import car
from openpilot.cereal.visionipc import VisionStreamType
from msgq.visionipc import VisionIpcClient


from openpilot.common.params import Params
from openpilot.common.realtime import config_realtime_process, Priority, Ratekeeper, DT_CTRL
from openpilot.common.swaglog import cloudlog
from openpilot.common.gps import get_gps_location_service

from openpilot.selfdrive.car.car_events import CarEvents
from openpilot.selfdrive.locationd.helpers import PoseCalibrator, Pose
from openpilot.selfdrive.selfdrived.events import Events, ET
import openpilot.selfdrive.selfdrived.events as events_mod
from openpilot.common import stock_lfa_capture
from openpilot.selfdrive.selfdrived.helpers import ExcessiveActuationCheck
from openpilot.selfdrive.selfdrived.state import StateMachine
from openpilot.selfdrive.selfdrived.alertmanager import AlertManager, set_offroad_alert

from openpilot.common.version import get_build_metadata
from openpilot.common.hardware import HARDWARE

from openpilot.sunnypilot.mads.mads import ModularAssistiveDrivingSystem
from openpilot.sunnypilot import get_sanitize_int_param
from openpilot.sunnypilot.selfdrive.car.car_specific import CarSpecificEventsSP
from openpilot.sunnypilot.selfdrive.car.cruise_helpers import CruiseHelper
from openpilot.sunnypilot.selfdrive.car.intelligent_cruise_button_management.controller import IntelligentCruiseButtonManagement
from openpilot.sunnypilot.selfdrive.selfdrived.button_state_tracker import ButtonStateTracker
from openpilot.sunnypilot.selfdrive.selfdrived.events import EventsSP
from openpilot.sunnypilot.selfdrive.selfdrived.lateral_info import LateralInfo, HeavyRainNotice

DEVICE_STATE_DEAD_S = 15.0   # i6n: hardwared silent this long -> commIssue (a 7 s hiccup is not)
# i6n Phase 46 (report §32): on this device the driving model's first output comes 10-11.6 s after the first carState
# (modeld_tinygrad spends 11-13 s before main() on every boot, 12/12 drives), so the upstream 6 s initialization
# timeout fired every drive and showed "Communication Issue Between Processes" (11 s) and "openpilot Unavailable"
# (16 s) to a driver who was already moving. While the model has not published yet, keep "initializing" (both are
# no-entry, so engagement timing is unchanged; MADS still engages by itself the moment everything is valid); once it
# has, give the rest of the pipeline INIT_AFTER_MODEL_S, then fall back to the upstream path so a real failure still
# surfaces as commIssue. REPLAY keeps the upstream 6 s. Kill: INIT_MODEL_WAIT_MAX_S = 6.0.
INIT_TIMEOUT_S = 6.0
# i6n Phase 140 (audit ctl-3): controlsd holds the last command for MODEL_NONFINITE_HOLD_S (0.2 s) when the model action
# is non-finite and then ramps it to straight - silently, with lateral still shown on. Once the action has been
# non-finite for MODEL_OUTPUT_INVALID_S (= controlsd MODEL_NONFINITE_HOLD_S: the frame the command stops being the held
# one and starts to bleed away; a one-frame glitch inside the pure hold stays silent) the fault event
# modelOutputInvalid is raised: MADS soft-disables, no entry while it lasts. A fault alert, not a hands-off warning;
# the hold / ramp in controlsd is unchanged. Kill: MODEL_OUTPUT_INVALID_EVENT = False.
MODEL_OUTPUT_INVALID_EVENT = True
MODEL_OUTPUT_INVALID_S = 0.20
INIT_MODEL_WAIT_MAX_S = 30.0
INIT_AFTER_MODEL_S = 3.0
# Phase 46 review: card only writes ControlsReady (-> pandad switches the panda out of ELM327) after selfdrived is
# initialized, so the upstream "safety mode mismatch allowed for 10 s after start" grace silently assumed
# initialization by 6 s. With initialization at 11-14 s it raised controlsMismatch on every boot (already once
# today: route 37, 11.7 s, initialized 11.1 s). The grace now also runs from initialization.
SAFETY_MODE_GRACE_AFTER_INIT_S = 4.0
# Phase 81b (report 112): the panda's 1 Hz RX check can land on the safety-mode switch at boot (a9 11.64-12.56 s) - same
# grace as the mode mismatch. Kill: False.
RX_CHECK_BOOT_GRACE = True
# Phase 86 (routes b4 / b5 / aa / ac, report 118.2 / 119): 8 of the 15 "take control / turn exceeds limit" alerts came
# while the driver was already steering across the lane with the blinker on. The lane change waits in preLaneChange
# (the confirming nudge needs steeringPressed = 350, the driver pushes 150-349, so the 2 s "recent press" guard below
# never starts), the model has no lane-change desire and asks to steer back (1-2 m/s2), the car controller yields
# to the blinker (authority 0.15-0.45) and the unmet request counts as saturation. A driver who holds the column
# torque toward the blinker side is steering: no steerSaturated while one blinker is on, the state is preLaneChange
# and that torque was >= LC_PUSH_TORQUE for LC_PUSH_FRAMES frames in a row within the last LC_PUSH_HOLD_S (he eases
# off or counter-steers once across while the request is still unmet: 0.29-1.12 s in the eight cases; 150 for 8 frames
# is the "driver involved" measure of Phase 85, a road impact changes sign within 2-3 samples). Only the event: lane
# change, steering and lac.saturated are untouched, and with hands off the alert fires as before. Kill: False.
LC_PUSH_SAT_EXEMPT = True
LC_PUSH_TORQUE = 150.0     # carState.steeringTorque (column torque, + = left)
LC_PUSH_FRAMES = 8
LC_PUSH_HOLD_S = 1.5
# Phase 95 (routes b4 / b6): two more of the logged "take control / turn exceeds limit" alerts (b4 710.8 s, b6 3775.5 s,
# 30-33 km/h) came while the driver held the wheel with 140-380 of column torque, under the steeringPressed threshold
# of 350 or only briefly above it: the car controller yields to the hand (authority 0.4-0.9), the wheel stays behind
# the request and the unmet request counts as saturation. A driver who holds that torque already has the wheel: no
# steerSaturated when the column torque was >= LC_PUSH_TORQUE on one side for LC_PUSH_FRAMES frames in a row within
# the last LC_PUSH_HOLD_S (the Phase 85 "driver involved" measure; a road impact changes sign within 2-3 samples).
# Either direction, no blinker needed. Only the event: steering, steeringPressed and lac.saturated are untouched, and
# with hands off the alert fires as before. Kill: False.
HAND_HOLD_SAT_EXEMPT = True
# Phase 118 (routes c3 / c9, all logs: 28 of 32 'take control / turn exceeds limit' alerts): on this platform the
# saturation input is "the car controller's output differs from op's request by > 2.5 deg". With a hand resting on the
# wheel (hold-compensated torque >= 60 Nm) the Phase 58 hand-on gap cap keeps the request within 6 deg of the wheel ON
# PURPOSE (SF_HAND_GAP in carStateSP.steerFlags), so the gap grows whenever the model turns in further while the hand
# holds - c9 155.5 s: 37 km/h, model 1.77 m/s2, wheel held at -28 deg, request -41, output -35; c3 403.0 s the same at
# 27 km/h. That is op holding back for the hand, not a steering limit, and the driver already has the wheel. No
# steerSaturated while SF_HAND_GAP bound within the last HAND_GAP_SAT_HOLD_S AND the model's lateral acceleration is
# below HAND_GAP_SAT_MAX_ACCEL: a request at op's own 3 m/s2 cap (c5 106 km/h 3.2 m/s2, c7 44 km/h 3.6 m/s2) still
# alerts, hand or not. Only the event: steering and lac.saturated are untouched. Kill: False.
HAND_GAP_SAT_EXEMPT = True
HAND_GAP_SAT_HOLD_S = 0.5
HAND_GAP_SAT_MAX_ACCEL = 2.9     # m/s2, below MAX_LATERAL_ACCEL_NO_ROLL (3.0, drive_helpers)
SF_HAND_GAP = 1 << 29            # opendbc hyundai carcontroller.py SF_HAND_GAP (carStateSP.steerFlags)
# Phase 134 (report §159, t182; route cc 12-07 08:14:55 KST): the lane-dropout prompt ("Lane Lines Lost") is not shown
# while the driver is clearly steering: column torque |carState.steeringTorque| >= LANE_DROPOUT_HAND_NM now, or an EPS
# press (steeringPressed) within the last LANE_DROPOUT_HAND_HOLD_S. Display only: controlsd's latch, controlsState.
# laneDropout and the steering are untouched (the latch itself already ends on a press). No HOD input. Kill:
# LANE_DROPOUT_HAND_SUPPRESS = False.
LANE_DROPOUT_HAND_SUPPRESS = True
LANE_DROPOUT_HAND_NM = 120.0     # the car controller's strict raw-torque level (FAST_RETURN_NM / LC_HOLD_TURN_STRICT_NM)
LANE_DROPOUT_HAND_HOLD_S = 2.0      # Phase 148 (report §179 8.5 / §180): 1.0 -> 2.0 s (e1 07:58:20, e3 08:14:18 prompts 1.3 s after a press)
# Phase 146 (report §178, upstream v1.0 dc87154): file reads can block for 100+ ms when the disk is busy (Phase 141 log-1
# fdatasyncs rlog/qlog every 2 s, ~10 % free space), so the two per-frame Params reads of the 100 Hz loop (UsbGpuLoading /
# UsbGpuActive, upstream ChestnutLoading / ChestnutActive) move to params_thread (10 Hz); update_events uses the cached
# values with the same edge logic (bigModelFailed once per failure), shown up to 0.1 s later. Kill:
# SELFDRIVED_PARAMS_OFFLOOP = False (read in update_events every frame, as before).
SELFDRIVED_PARAMS_OFFLOOP = True
# Phase 146 (report §178, upstream v1.0 68d829c): the defaults of deviceMotion / vehicleParameters before the first message
# are not a localizer failure - posenetInvalid / locationdTemporaryError / paramsdTemporaryError are raised only once that
# message was received (a real fault after the first message alerts as before; a localizer that never starts is still
# caught by the liveness checks: commIssue / processNotRunning). Kill: LOCALIZER_SEEN_GUARD = False.
LOCALIZER_SEEN_GUARD = True


class HandHold:
  """Phase 95: the driver held the column torque on one side within the last LC_PUSH_HOLD_S."""
  def __init__(self):
    self.count = 0      # frames in a row with the torque on one side (signed: + = left)
    self.age = -1       # frames since the last qualified hold (-1 = none)

  def update(self, steering_torque: float) -> bool:
    if not HAND_HOLD_SAT_EXEMPT:
      self.count = 0
      self.age = -1
      return False
    if steering_torque >= LC_PUSH_TORQUE:
      self.count = max(self.count, 0) + 1
    elif steering_torque <= -LC_PUSH_TORQUE:
      self.count = min(self.count, 0) - 1
    else:
      self.count = 0
    if abs(self.count) >= LC_PUSH_FRAMES:
      self.age = 0
    elif self.age >= 0:
      self.age += 1
    return 0 <= self.age * DT_CTRL < LC_PUSH_HOLD_S


class BlinkerPush:
  """Phase 86: the driver pushed toward the blinker side during preLaneChange within the last LC_PUSH_HOLD_S."""
  def __init__(self):
    self.count = 0      # frames in a row with the torque toward the blinker side
    self.age = -1       # frames since the last qualified push (-1 = none)
    self.side = 0.0     # blinker side of the count (+ = left)

  def update(self, left_blinker: bool, right_blinker: bool, steering_torque: float, pre_lane_change: bool) -> bool:
    side = (1.0 if left_blinker else 0.0) - (1.0 if right_blinker else 0.0)   # both (hazard) or none -> 0
    if not LC_PUSH_SAT_EXEMPT or side == 0.0 or side != self.side or not pre_lane_change:
      self.count = 0
      self.age = -1
      self.side = side
      if not LC_PUSH_SAT_EXEMPT or side == 0.0 or not pre_lane_change:
        return False
    self.count = self.count + 1 if steering_torque * side >= LC_PUSH_TORQUE else 0
    if self.count >= LC_PUSH_FRAMES:
      self.age = 0
    elif self.age >= 0:
      self.age += 1
    return 0 <= self.age * DT_CTRL < LC_PUSH_HOLD_S


class HandGapRecent:
  """Phase 118: the car controller's hand-on gap cap bound the request within the last HAND_GAP_SAT_HOLD_S."""
  def __init__(self):
    self.age = -1       # frames since the flag was last seen (-1 = none)

  def update(self, steer_flags: int) -> bool:
    if not HAND_GAP_SAT_EXEMPT:
      self.age = -1
      return False
    if int(steer_flags) & SF_HAND_GAP:
      self.age = 0
    elif self.age >= 0:
      self.age += 1
    return 0 <= self.age * DT_CTRL < HAND_GAP_SAT_HOLD_S


class LaneDropoutHand:
  """Phase 134: the driver is steering (|column torque| >= LANE_DROPOUT_HAND_NM now, or an EPS press within the last
  LANE_DROPOUT_HAND_HOLD_S)."""
  def __init__(self):
    self.age = -1       # frames since the last press (-1 = none)

  def update(self, steering_pressed: bool, steering_torque: float) -> bool:
    if not LANE_DROPOUT_HAND_SUPPRESS:
      self.age = -1
      return False
    if steering_pressed:
      self.age = 0
    elif self.age >= 0:
      self.age += 1
    tq = abs(steering_torque) if math.isfinite(steering_torque) else 0.0
    return tq >= LANE_DROPOUT_HAND_NM or 0 <= self.age * DT_CTRL < LANE_DROPOUT_HAND_HOLD_S


def unused_lateral_services(CP) -> list[str]:
  """i6n Phase 46: angle-control cars never read torqued's output (controlsd applies lateralTorqueParameters only under
  torque tuning), yet its first valid message trails the model by ~1 s at boot (17.0-19.0 s), which held the boot
  engage back and left a "lateralTorqueParameters / Communication Issue" alert up 2.6-3 s after op had started
  steering. Dropped from selfdrived's alive / frequency / valid checks only; a dead torqued is still caught by
  managerState (processNotRunning)."""
  return ['lateralTorqueParameters'] if CP.steerControlType == car.CarParams.SteerControlType.angle else []
# Phase 138 (audit eng-2): selfdrive.enabled never sets on this car (pcmEnable blocked), so a no-entry alert outlived a
# MADS engage. Clear NO_ENTRY (and the PERMANENT cruiseMainRequired) on the MADS active rising edge. Kill: False.
MADS_ENGAGE_CLEARS_NO_ENTRY = True

REPLAY = "REPLAY" in os.environ
SIMULATION = "SIMULATION" in os.environ
TESTING_CLOSET = "TESTING_CLOSET" in os.environ

LONGITUDINAL_PERSONALITY_MAP = {v: k for k, v in log.LongitudinalPersonality.schema.enumerants.items()}

ThermalStatus = log.DeviceState.ThermalStatus
State = log.SelfdriveState.OpenpilotState
PandaType = log.PandaState.PandaType
LaneChangeState = log.LaneChangeState
LaneChangeDirection = log.LaneChangeDirection
EventName = log.OnroadEvent.EventName
ButtonType = car.CarState.ButtonEvent.Type
SafetyModel = car.CarParams.SafetyModel
AlertLevel = log.DriverMonitoringState.AlertLevel
MonitoringPolicy = log.DriverMonitoringState.MonitoringPolicy
TurnDirection = custom.ModelDataV2SP.TurnDirection

IGNORED_SAFETY_MODES = (SafetyModel.silent, SafetyModel.noOutput)


class SelfdriveD(CruiseHelper):
  def __init__(self, CP=None, CP_SP=None):
    self.params = Params()

    # Ensure the current branch is cached, otherwise the first cycle lags
    build_metadata = get_build_metadata()

    if CP is None:
      cloudlog.info("selfdrived is waiting for CarParams")
      self.CP = messaging.log_from_bytes(self.params.get("CarParams", block=True), car.CarParams)
      cloudlog.info("selfdrived got CarParams")
    else:
      self.CP = CP

    if CP_SP is None:
      cloudlog.info("selfdrived is waiting for CarParamsSP")
      self.CP_SP = messaging.log_from_bytes(self.params.get("CarParamsSP", block=True), custom.CarParamsSP)
      cloudlog.info("selfdrived got CarParamsSP")
    else:
      self.CP_SP = CP_SP

    self.car_events = CarEvents(self.CP)

    self.pose_calibrator = PoseCalibrator()
    self.calibrated_pose: Pose | None = None
    self.excessive_actuation_check = ExcessiveActuationCheck()
    self.excessive_actuation = self.params.get("Offroad_ExcessiveActuation") is not None
    self.big_model_loading = False
    self.big_model_active = False
    self.big_model_failed = False
    self.big_model_ready_t = 0.
    # Phase 146: read once here, then by params_thread (SELFDRIVED_PARAMS_OFFLOOP)
    self.usbgpu_loading = self.params.get_bool("UsbGpuLoading")
    self.usbgpu_active = self.params.get("UsbGpuActive")

    # Setup sockets
    self.pm = messaging.PubMaster(['selfdriveState', 'onroadEvents'] + ['selfdriveStateSP', 'onroadEventsSP'])

    self.gps_location_service = get_gps_location_service(self.params)
    self.gps_packets = [self.gps_location_service]
    self.sensor_packets = ["accelerometer", "gyroscope"]
    self.camera_packets = ["narrowRoadCameraState", "cabinCameraState", "wideRoadCameraState"]

    # TODO: de-couple selfdrived with card/conflate on carState without introducing controls mismatches
    self.car_state_sock = messaging.sub_sock('carState', timeout=20)

    ignore = self.sensor_packets + self.gps_packets + ['alertDebug', 'lateralManeuverPlan'] + ['modelDataV2SP', 'longitudinalPlanSP']
    if SIMULATION:
      ignore += ['cabinCameraState', 'managerState']
    if REPLAY:
      # no vipc in replay will make them ignored anyways
      ignore += ['narrowRoadCameraState', 'wideRoadCameraState']
    # i6n (route 00000005 seg 19): hardwared's 2 Hz deviceState stalled for 7.2 s once in a
    # 38-min drive (nothing else in the control path missed a frame) and that alone raised
    # commIssue -> "TAKE CONTROL IMMEDIATELY" + soft disable at 14 km/h. deviceState is not
    # in the control loop, so a hiccup is not a takeover; a hardwared that is truly gone is
    # still caught: process death via managerState (processNotRunning) and a hung thread via
    # the DEVICE_STATE_DEAD_S escalation below (the thermal values it carries would be frozen).
    ignore += unused_lateral_services(self.CP)   # i6n Phase 46
    ignore += ['carStateSP']   # i6n Phase 75o: display input only, must never raise commIssue
    ignore_liveness = ignore + ['deviceState']
    self.device_state_dead_frames = 0
    self.sm = messaging.SubMaster(['deviceState', 'pandaStates', 'peripheralState', 'modelV2', 'extrinsicsCalibration',
                                   'carOutput', 'driverMonitoringState', 'longitudinalPlan', 'deviceMotion', 'lateralDelay',
                                   'managerState', 'vehicleParameters', 'radarState', 'lateralTorqueParameters',
                                   'controlsState', 'carControl', 'driverAssistance', 'alertDebug', 'userBookmark',
                                   'lateralManeuverPlan', 'modelDataV2SP', 'longitudinalPlanSP', 'carStateSP'] + \
                                   self.camera_packets + self.sensor_packets + self.gps_packets,
                                  ignore_alive=ignore_liveness, ignore_avg_freq=ignore_liveness,
                                  ignore_valid=ignore, frequency=int(1/DT_CTRL))

    # read params
    self.is_metric = self.params.get_bool("IsMetric")
    self.is_ldw_enabled = self.params.get_bool("IsLdwEnabled")
    self.disengage_on_accelerator = self.params.get_bool("DisengageOnAccelerator")

    car_recognized = self.CP.brand != 'mock'

    # cleanup old params
    if not self.CP.alphaLongitudinalAvailable:
      self.params.remove("AlphaLongitudinalEnabled")
    if not self.CP.openpilotLongitudinalControl:
      self.params.remove("ExperimentalMode")

    self.CS_prev = car.CarState.new_message()
    self._mads_active_prev = False   # Phase 138 (audit eng-2)
    self.AM = AlertManager()
    self.events = Events()
    self.curve_advisory_active = False

    self.initialized = False
    self.init_model_seen_frame: int | None = None   # Phase 46: first frame modelV2 was seen while initializing
    self.init_frame: int | None = None              # Phase 46: frame selfdrived became initialized
    self.enabled = False
    self.active = False
    self.mismatch_counter = 0
    self.cruise_mismatch_counter = 0
    self.last_steering_pressed_frame = 0
    self.lc_push = BlinkerPush()   # Phase 86
    self.hand_hold = HandHold()    # Phase 95
    self.hand_gap = HandGapRecent()   # Phase 118
    self.lane_dropout_hand = LaneDropoutHand()   # Phase 134
    self.distance_traveled = 0
    self.last_functional_fan_frame = 0
    self.events_prev = []
    self.logged_comm_issue = None
    self.not_running_prev = None
    self.experimental_mode = False
    self.personality = get_sanitize_int_param(
      "LongitudinalPersonality",
      min(log.LongitudinalPersonality.schema.enumerants.values()),
      max(log.LongitudinalPersonality.schema.enumerants.values()),
      self.params
    )
    self.recalibrating_seen = False
    self.dm_lockout_set = False
    self.dm_uncertain_alerted = False
    self.state_machine = StateMachine()
    self.rk = Ratekeeper(100, print_delay_threshold=None)

    self.ignored_processes = {'mapd', }

    # Determine startup event
    is_remote = build_metadata.openpilot.comma_remote or build_metadata.openpilot.sunnypilot_remote
    self.startup_event = EventName.startup if is_remote and build_metadata.tested_channel else EventName.startupMaster
    if HARDWARE.get_device_type() == 'mici':
      self.startup_event = None
    if not car_recognized:
      self.startup_event = EventName.startupNoCar
    elif car_recognized and self.CP.passive:
      self.startup_event = EventName.startupNoControl
    elif self.CP.secOcRequired and not self.CP.secOcKeyAvailable:
      self.startup_event = EventName.startupNoSecOcKey

    if not car_recognized:
      self.events.add(EventName.carUnrecognized, static=True)
      set_offroad_alert("Offroad_CarUnrecognized", True)
    elif self.CP.passive:
      self.events.add(EventName.dashcamMode, static=True)
    # Phase 141 (ui-5): read once - which reason the Dashcam Mode text names (no Params read in the alert path)
    events_mod.DASHCAM_CAPTURE = bool(self.CP.passive and stock_lfa_capture.capture_requested(self.params))

    self.events_sp = EventsSP()
    self.events_sp_prev = []

    self.mads = ModularAssistiveDrivingSystem(self)
    self.icbm = IntelligentCruiseButtonManagement(self.CP, self.CP_SP)

    self.car_events_sp = CarSpecificEventsSP(self.CP, self.CP_SP)

    self.lateral_info = LateralInfo()   # i6n Phase 75o
    self.heavy_rain = HeavyRainNotice()  # i6n Phase 151
    self.model_nonfinite_frames = 0     # i6n Phase 140 (audit ctl-3): consecutive frames with a non-finite model action
    CruiseHelper.__init__(self, self.CP)
    self.button_state_tracker = ButtonStateTracker()

  def update_model_output_invalid(self):
    """i6n Phase 140 (audit ctl-3): the model action non-finite for MODEL_OUTPUT_INVALID_S -> the fault event."""
    nf = bool(self.sm.seen['modelV2']) and not math.isfinite(self.sm['modelV2'].action.desiredCurvature)
    self.model_nonfinite_frames = getattr(self, 'model_nonfinite_frames', 0) + 1 if nf else 0
    if MODEL_OUTPUT_INVALID_EVENT and self.model_nonfinite_frames >= round(MODEL_OUTPUT_INVALID_S / DT_CTRL):
      self.events_sp.add(custom.OnroadEventSP.EventName.modelOutputInvalid)

  def update_events(self, CS):
    """Compute onroadEvents from carState"""

    self.events.clear()
    self.events_sp.clear()

    if self.sm['controlsState'].lateralControlState.which() == 'debugState':
      self.events.add(EventName.joystickDebug)
      self.startup_event = None

    loading, big_active = self.usbgpu_params()
    if self.big_model_loading and not loading:
      self.big_model_ready_t = time.monotonic()
    self.big_model_loading = loading
    if self.big_model_loading:
      self.events.add(EventName.bigModelLoading)

    usbgpu_present = self.sm['deviceState'].chestnutPresent
    model_unavailable = big_active is True and self.sm.seen['modelV2'] and not self.sm.alive['modelV2']
    big_failed = big_active is False or model_unavailable or (self.big_model_active and not usbgpu_present)
    if big_failed and not self.big_model_failed:
      self.events.add(EventName.bigModelFailed)
    self.big_model_failed = big_failed

    # soft disable if the big model fails
    if big_active:
      self.big_model_active = True
    if not self.enabled and not model_unavailable:
      self.big_model_active = False

    if self.sm.recv_frame['lateralManeuverPlan'] > 0:
      self.events.add(EventName.lateralManeuver)
      self.startup_event = None
    elif self.sm.recv_frame['alertDebug'] > 0:
      self.events.add(EventName.longitudinalManeuver)
      self.startup_event = None

    # Add startup event
    if self.startup_event is not None:
      self.events.add(self.startup_event)
      self.startup_event = None

    # Don't add any more events if not initialized
    if not self.initialized:
      self.events.add(EventName.selfdriveInitializing)
      return

    # Check for user bookmark press
    if self.sm.updated['userBookmark']:
      self.events.add(EventName.userBookmark)

    # (i6nv2's audioFeedback event block removed: the service is DEPRECATED in
    # this base and was never subscribed — KeyError crashed selfdrived 3 s after
    # init on the first i6nv3 road test, route 00000000/1 2026-09-06.)

    # i6nv2: the CCNC angle-control silent-failure alerts (lateralAccelLimit /
    # steerAngleLimit / cameraDataStale) and the curveSpeedAdvisory heads-up are
    # i6n cereal extensions — they need EventName enum members + CarOutput
    # *Tripped flags (opendbc car.capnp) + ControlsState.predictedLatAccelRatio,
    # none of which exist in the 04-10 base cereal schema (re-checked on the cfb38312 rebase: still absent — enabling now means ADDING the schema fields, feasible since opendbc/cereal are vendored; queued as an i6nv3 follow-up so the Phase 5e/F1 alert counters finally reach the driver). Reading co.vmLimitTripped
    # or EventName.lateralAccelLimit here would AttributeError-crash selfdrived on
    # engage ("system unresponsive"). These are telemetry/advisory alerts only — the
    # actual angle/lateral-accel limiting still happens in carcontroller + panda —
    # so the block is disabled until i6nv2 carries i6n's cereal (needs a rebuild).

    # Don't add any more events while in dashcam mode
    if self.CP.passive:
      return

    # Block resume if cruise never previously enabled
    resume_pressed = any(be.type in (ButtonType.accelCruise, ButtonType.resumeCruise) for be in CS.buttonEvents)
    if not self.CP.pcmCruise and CS.vCruise > 250 and resume_pressed:
      self.events.add(EventName.resumeBlocked)

    # Handle DM
    if not self.CP.notCar:
      # Block engaging until lockout times out or ignition reset
      if self.sm['driverMonitoringState'].lockout and not self.dm_lockout_set:
        self.params.put_bool("DriverTooDistracted", True)
        self.dm_lockout_set = True
      elif not self.sm['driverMonitoringState'].lockout and self.dm_lockout_set:
        self.params.remove("DriverTooDistracted")
        self.dm_lockout_set = False
      # No entry conditions
      if self.sm['driverMonitoringState'].lockout or self.sm['driverMonitoringState'].alwaysOnLockout:
        self.events.add(EventName.tooDistracted)
      # Alerts
      vision_dm = self.sm['driverMonitoringState'].activePolicy == MonitoringPolicy.vision
      if self.sm['driverMonitoringState'].alertLevel == AlertLevel.one:
        self.events.add(EventName.driverDistracted1 if vision_dm else EventName.driverUnresponsive1)
      elif self.sm['driverMonitoringState'].alertLevel == AlertLevel.two:
        self.events.add(EventName.driverDistracted2 if vision_dm else EventName.driverUnresponsive2)
      elif self.sm['driverMonitoringState'].alertLevel == AlertLevel.three:
        self.events.add(EventName.driverDistracted3 if vision_dm else EventName.driverUnresponsive3)
      # Warn consistent DM uncertainty
      if self.sm['driverMonitoringState'].visionPolicyState.uncertainOffroadAlertPercent >= 100 and not self.dm_uncertain_alerted:
        set_offroad_alert("Offroad_DriverMonitoringUncertain", True)
        self.dm_uncertain_alerted = True
      self.events_sp.add_from_msg(self.sm['longitudinalPlanSP'].events)

    # Add car events, ignore if CAN isn't valid
    if CS.canValid:
      car_events = self.car_events.update(CS, self.CS_prev, self.sm['carControl']).to_msg()
      self.events.add_from_msg(car_events)

      car_events_sp = self.car_events_sp.update(CS, self.events).to_msg()
      self.events_sp.add_from_msg(car_events_sp)

      if self.CP.notCar:
        # wait for everything to init first
        if self.sm.frame > int(2. / DT_CTRL) and self.initialized:
          # body always wants to enable
          self.events.add(EventName.pcmEnable)

      # Disable on rising edge of accelerator or brake. Also disable on brake when speed > 0
      if (CS.gasPressed and not self.CS_prev.gasPressed and self.disengage_on_accelerator) or \
        (CS.brakePressed and (not self.CS_prev.brakePressed or not CS.standstill)) or \
        (CS.regenBraking and (not self.CS_prev.regenBraking or not CS.standstill)):
        self.events.add(EventName.pedalPressed)

    # Create events for temperature, disk space, and memory
    if self.sm['deviceState'].thermalStatus >= ThermalStatus.overheated:
      self.events.add(EventName.overheat)
    if self.sm['deviceState'].freeSpacePercent < 7 and not SIMULATION:
      self.events.add(EventName.outOfSpace)
    if self.sm['deviceState'].memoryUsagePercent > 90 and not SIMULATION:
      self.events.add(EventName.lowMemory)

    # Alert if fan isn't spinning for 5 seconds
    if self.sm['peripheralState'].pandaType != log.PandaState.PandaType.unknown:
      if self.sm['peripheralState'].fanSpeedRpm < 500 and self.sm['deviceState'].fanSpeedPercentDesired > 50:
        # allow enough time for the fan controller in the panda to recover from stalls
        if (self.sm.frame - self.last_functional_fan_frame) * DT_CTRL > 15.0:
          self.events.add(EventName.fanMalfunction)
      else:
        self.last_functional_fan_frame = self.sm.frame

    # Handle calibration status
    cal_status = self.sm['extrinsicsCalibration'].calStatus
    if cal_status != log.ExtrinsicsCalibration.Status.calibrated:
      if cal_status == log.ExtrinsicsCalibration.Status.uncalibrated:
        self.events.add(EventName.calibrationIncomplete)
      elif cal_status == log.ExtrinsicsCalibration.Status.recalibrating:
        if not self.recalibrating_seen:
          set_offroad_alert("Offroad_Recalibration", True)
        self.recalibrating_seen = True
        self.events.add(EventName.calibrationRecalibrating)
      else:
        self.events.add(EventName.calibrationInvalid)

    # Lane departure warning
    # The IsLdwEnabled toggle gates the user-facing warning for BOTH the
    # manual-driving (desirePrediction) and the op-active (ldw.py 6g-4) paths.
    # Phase 6h-6 forced the alert on whenever lateral was active ("flags fired
    # but no event on 0x4a seg31"), but that misdiagnosis bypassed the toggle:
    # on a device with the toggle OFF the warning still surfaced during every
    # op-active drift (confirmed on ccnc-drivelog 0x50/0x51). Respect the toggle
    # here; the camera-ECU lane-departure steering suppression in controlsd
    # (a separate, always-on safety behaviour) is unaffected.
    if self.is_ldw_enabled and self.sm.valid['driverAssistance']:
      if self.sm['driverAssistance'].leftLaneDeparture or self.sm['driverAssistance'].rightLaneDeparture:
        self.events.add(EventName.ldw)

    # i6n Phase 39: controlsd's lane-dropout latch -> visual prompt (Phase 134: not while the driver is steering)
    _ld_hand = self.lane_dropout_hand.update(bool(CS.steeringPressed), float(CS.steeringTorque))
    if self.sm['controlsState'].laneDropout and not _ld_hand:
      self.events.add(EventName.laneDropout)

    # ******************************************************************************************
    #  NOTE: To fork maintainers.
    #  Disabling or nerfing safety features will get you and your users banned from our servers.
    #  We recommend that you do not change these numbers from the defaults.
    if self.sm.updated['extrinsicsCalibration']:
      self.pose_calibrator.feed_extrinsics_calibration(self.sm['extrinsicsCalibration'])
    if self.sm.updated['deviceMotion']:
      device_motion = Pose.from_device_motion(self.sm['deviceMotion'])
      self.calibrated_pose = self.pose_calibrator.build_calibrated_pose(device_motion)

    if self.calibrated_pose is not None and not self.CP.notCar:
      excessive_actuation = self.excessive_actuation_check.update(self.sm, CS, self.calibrated_pose)
      if not self.excessive_actuation and excessive_actuation is not None:
        set_offroad_alert("Offroad_ExcessiveActuation", True, extra_text=str(excessive_actuation))
        self.excessive_actuation = True

    if self.excessive_actuation:
      self.events.add(EventName.excessiveActuation)
    # ******************************************************************************************

    # Handle lane change
    if self.sm['modelV2'].meta.laneChangeState == LaneChangeState.preLaneChange:
      direction = self.sm['modelV2'].meta.laneChangeDirection
      mdv2sp = self.sm['modelDataV2SP']

      if (CS.leftBlindspot and direction == LaneChangeDirection.left) or \
         (CS.rightBlindspot and direction == LaneChangeDirection.right):
        self.events.add(EventName.laneChangeBlocked)

      elif (mdv2sp.leftLaneChangeEdgeBlock and direction == LaneChangeDirection.left) or \
           (mdv2sp.rightLaneChangeEdgeBlock and direction == LaneChangeDirection.right):
        self.events_sp.add(custom.OnroadEventSP.EventName.laneChangeRoadEdge)

      else:
        if direction == LaneChangeDirection.left:
          self.events.add(EventName.preLaneChangeLeft)
        else:
          self.events.add(EventName.preLaneChangeRight)
    elif self.sm['modelV2'].meta.laneChangeState in (LaneChangeState.laneChangeStarting,
                                                    LaneChangeState.laneChangeFinishing):
      self.events.add(EventName.laneChange)

    # Handle lane turn
    lane_turn_direction = self.sm['modelDataV2SP'].laneTurnDirection
    if lane_turn_direction == TurnDirection.turnLeft:
      self.events_sp.add(custom.OnroadEventSP.EventName.laneTurnLeft)
    elif lane_turn_direction == TurnDirection.turnRight:
      self.events_sp.add(custom.OnroadEventSP.EventName.laneTurnRight)

    for i, pandaState in enumerate(self.sm['pandaStates']):
      # All pandas must match the list of safetyConfigs, and if outside this list, must be silent or noOutput
      if i < len(self.CP.safetyConfigs):
        safety_mismatch = pandaState.safetyModel != self.CP.safetyConfigs[i].safetyModel or \
                          pandaState.safetyParam != self.CP.safetyConfigs[i].safetyParam or \
                          pandaState.alternativeExperience != self.CP.alternativeExperience
      else:
        safety_mismatch = pandaState.safetyModel not in IGNORED_SAFETY_MODES

      # safety mismatch allows some time for pandad to set the safety mode and publish it back from panda
      rx_invalid = pandaState.safetyRxChecksInvalid and (self.safety_mode_grace_over() or not RX_CHECK_BOOT_GRACE)
      if (safety_mismatch and self.safety_mode_grace_over()) or rx_invalid or self.mismatch_counter >= 200:
        self.events.add(EventName.controlsMismatch)

      if log.PandaState.FaultType.relayMalfunction in pandaState.faults:
        self.events.add(EventName.relayMalfunction)

    # Handle HW and system malfunctions
    # Order is very intentional here. Be careful when modifying this.
    # All events here should at least have NO_ENTRY and SOFT_DISABLE.
    num_events = len(self.events)

    if self.big_model_active and big_failed:
      self.events.add(EventName.bigModelFailed)

    not_running = {p.name for p in self.sm['managerState'].processes if not p.running and p.shouldBeRunning}
    if self.sm.recv_frame['managerState'] and len(not_running):
      if not_running != self.not_running_prev:
        cloudlog.event("process_not_running", not_running=not_running, error=True)
      self.not_running_prev = not_running
    if self.sm.recv_frame['managerState'] and (not_running - self.ignored_processes):
      self.events.add(EventName.processNotRunning)
    else:
      if not SIMULATION and not self.rk.lagging:
        if not self.sm.all_alive(self.camera_packets):
          self.events.add(EventName.cameraMalfunction)
        elif not self.sm.all_freq_ok(self.camera_packets):
          self.events.add(EventName.cameraFrameRate)
    if not REPLAY and self.rk.lagging:
      self.events.add(EventName.selfdrivedLagging)
    if self.CP.openpilotLongitudinalControl:
      if self.sm['radarState'].radarErrors.canError:
        self.events.add(EventName.canError)
      elif self.sm['radarState'].radarErrors.radarUnavailableTemporary:
        self.events.add(EventName.radarTempUnavailable)
      elif any(self.sm['radarState'].radarErrors.to_dict().values()):
        self.events.add(EventName.radarFault)
    if CS.canTimeout:
      self.events.add(EventName.canBusMissing)
    elif not CS.canValid:
      self.events.add(EventName.canError)

    # generic catch-all. ideally, a more specific event should be added above instead
    has_disable_events = self.events.contains(ET.NO_ENTRY) and (self.events.contains(ET.SOFT_DISABLE) or self.events.contains(ET.IMMEDIATE_DISABLE))
    no_system_errors = (not has_disable_events) or (len(self.events) == num_events)
    warmup_sec = 5.
    big_model_settling = self.big_model_loading or time.monotonic() < self.big_model_ready_t + warmup_sec
    # i6n: deviceState is exempt from the alive check above; escalate only a long silence
    self.device_state_dead_frames = 0 if self.sm.alive['deviceState'] else self.device_state_dead_frames + 1
    if self.device_state_dead_frames > int(DEVICE_STATE_DEAD_S / DT_CTRL) and not SIMULATION:
      self.events.add(EventName.commIssue)
    if not self.sm.all_checks() and no_system_errors and not big_model_settling:  # the load holds modelV2 and friends back on purpose
      if not self.sm.all_alive():
        self.events.add(EventName.commIssue)
      elif not self.sm.all_freq_ok():
        self.events.add(EventName.commIssueAvgFreq)
      else:
        self.events.add(EventName.commIssue)

      logs = {
        'invalid': [s for s, valid in self.sm.valid.items() if not valid],
        'not_alive': [s for s, alive in self.sm.alive.items() if not alive],
        'not_freq_ok': [s for s, freq_ok in self.sm.freq_ok.items() if not freq_ok],
      }
      if logs != self.logged_comm_issue:
        cloudlog.event("commIssue", error=True, **logs)
        self.logged_comm_issue = logs
    else:
      self.logged_comm_issue = None

    if not self.CP.notCar and not big_model_settling:  # localization has nothing to work with during the load
      # Phase 146: the defaults of a message that was never received are not a localizer failure (LOCALIZER_SEEN_GUARD)
      if self.localizer_seen('deviceMotion') and not self.sm['deviceMotion'].posenetOK:
        self.events.add(EventName.posenetInvalid)
      if self.localizer_seen('deviceMotion') and not self.sm['deviceMotion'].inputsOK:
        self.events.add(EventName.locationdTemporaryError)
      if (self.localizer_seen('vehicleParameters') and not self.sm['vehicleParameters'].valid and cal_status == log.ExtrinsicsCalibration.Status.calibrated and
          not TESTING_CLOSET and (not SIMULATION or REPLAY)):
        self.events.add(EventName.paramsdTemporaryError)

    # conservative HW alert. if the data or frequency are off, locationd will throw an error
    if any((self.sm.frame - self.sm.recv_frame[s])*DT_CTRL > 10. for s in self.sensor_packets):
      self.events.add(EventName.sensorDataInvalid)

    if not REPLAY:
      # Check for mismatch between openpilot and car's PCM
      cruise_mismatch = CS.cruiseState.enabled and (not self.enabled or not self.CP.pcmCruise)
      if self.mads.enabled:
        cruise_mismatch = False
      self.cruise_mismatch_counter = self.cruise_mismatch_counter + 1 if cruise_mismatch else 0
      if self.cruise_mismatch_counter > int(6. / DT_CTRL):
        self.events.add(EventName.cruiseMismatch)

    # Send a "steering required alert" if saturation count has reached the limit
    if CS.steeringPressed:
      self.last_steering_pressed_frame = self.sm.frame
    recent_steer_pressed = (self.sm.frame - self.last_steering_pressed_frame)*DT_CTRL < 2.0
    controlstate = self.sm['controlsState']
    lac = getattr(controlstate.lateralControlState, controlstate.lateralControlState.which())
    # Phase 86: the driver is already steering toward the blinker side while the lane change waits for its nudge
    lc_push = self.lc_push.update(CS.leftBlinker, CS.rightBlinker, CS.steeringTorque,
                                  self.sm['modelV2'].meta.laneChangeState == LaneChangeState.preLaneChange)
    hand_hold = self.hand_hold.update(CS.steeringTorque)   # Phase 95
    _cs_sp = self.sm['carStateSP'] if (self.sm.alive['carStateSP'] and self.sm.seen['carStateSP']) else None
    hand_gap = self.hand_gap.update(int(getattr(_cs_sp, 'steerFlags', 0)) if _cs_sp is not None else 0)   # Phase 118
    if lac.active and not recent_steer_pressed and not self.CP.notCar:
      clipped_speed = max(CS.vEgo, 0.3)
      actual_lateral_accel = controlstate.curvature * (clipped_speed**2)
      desired_lateral_accel = self.sm['modelV2'].action.desiredCurvature * (clipped_speed**2)
      undershooting = abs(desired_lateral_accel) / abs(1e-3 + actual_lateral_accel) > 1.2
      turning = abs(desired_lateral_accel) > 1.0
      # TODO: lac.saturated includes speed and other checks, should be pulled out
      held_for_hand = hand_gap and abs(desired_lateral_accel) < HAND_GAP_SAT_MAX_ACCEL   # Phase 118
      if undershooting and turning and lac.saturated and not lc_push and not hand_hold and not held_for_hand:
        self.events.add(EventName.steerSaturated)

    # Check for FCW
    stock_long_is_braking = self.enabled and not self.CP.openpilotLongitudinalControl and CS.aEgo < -1.25
    model_fcw = self.sm['modelV2'].meta.hardBrakePredicted and not CS.brakePressed and not stock_long_is_braking
    planner_fcw = self.sm['longitudinalPlan'].fcw and self.enabled
    if (planner_fcw or model_fcw) and not self.CP.notCar:
      self.events.add(EventName.fcw)

    # GPS checks
    gps_ok = self.sm.recv_frame[self.gps_location_service] > 0 and (self.sm.frame - self.sm.recv_frame[self.gps_location_service]) * DT_CTRL < 2.0
    if not gps_ok and self.sm['deviceMotion'].inputsOK and (self.distance_traveled > 1500):
      self.events.add(EventName.noGps)
    if gps_ok:
      self.distance_traveled = 0
    self.distance_traveled += abs(CS.vEgo) * DT_CTRL

    # TODO: fix simulator
    if not SIMULATION or REPLAY:
      if self.sm['modelV2'].frameDropPerc > 1:
        self.events.add(EventName.modeldLagging)

    # mute canBusMissing event if in Park, as it sometimes may trigger a false alarm with MADS in Paused state
    if CS.gearShifter == car.CarState.GearShifter.park and self.mads.enabled:
      self.events.remove(EventName.canBusMissing)

    # i6n Phase 75o: steering request passive / factory LFA steering / hold-off paused (carStateSP, when fresh)
    cs_sp = self.sm['carStateSP'] if (self.sm.alive['carStateSP'] and self.sm.seen['carStateSP']) else None
    for e in self.lateral_info.update(CS, cs_sp, self.sm['carControl'].latActive, bool(self.mads.enabled)):
      self.events_sp.add(e)

    # i6n Phase 151: heavy-rain notice (wiper lever LOW / HIGH, MADS active; informational, never over a status line)
    for e in self.heavy_rain.update(cs_sp, bool(self.mads.active), self.sm['carControl'].latActive, self.events_sp.names):
      self.events_sp.add(e)

    self.update_model_output_invalid()   # i6n Phase 140 (audit ctl-3)

    CruiseHelper.update(self, CS, self.events_sp, self.experimental_mode)

    # decrement personality on distance button press
    if self.CP.openpilotLongitudinalControl:
      if any(not be.pressed and be.type == ButtonType.gapAdjustCruise for be in CS.buttonEvents):
        if not self.experimental_mode_switched:
          self.personality = (self.personality - 1) % 3
          self.params.put('LongitudinalPersonality', self.personality)
          self.events.add(EventName.personalityChanged)
        self.experimental_mode_switched = False

    self.icbm.run(CS, self.sm['carControl'], self.sm['longitudinalPlanSP'], self.is_metric)

  def _replayed_car_state(self):
    """Phase 138 (audit eng-3): no carState this frame -> the previous one WITHOUT its button edges (a replayed LFA
    press would toggle MADS twice). CS_prev is a builder at start (copy) and a reader afterwards (as_builder)."""
    try:
      CS = self.CS_prev.as_builder()
    except AttributeError:
      CS = self.CS_prev.copy()
    CS.buttonEvents = []
    return CS

  def data_sample(self):
    _car_state = messaging.recv_one(self.car_state_sock)
    CS = _car_state.carState if _car_state else self._replayed_car_state()

    self.sm.update(0)

    if not self.initialized:
      all_valid = CS.canValid and self.sm.all_checks()
      timed_out = self.init_timed_out()
      if all_valid or timed_out or (SIMULATION and not REPLAY):
        available_streams = VisionIpcClient.available_streams("camerad", block=False)
        if VisionStreamType.VISION_STREAM_NARROW_ROAD not in available_streams:
          self.sm.ignore_alive.append('narrowRoadCameraState')
          self.sm.ignore_valid.append('narrowRoadCameraState')
        if VisionStreamType.VISION_STREAM_WIDE_ROAD not in available_streams:
          self.sm.ignore_alive.append('wideRoadCameraState')
          self.sm.ignore_valid.append('wideRoadCameraState')

        if REPLAY and any(ps.controlsAllowed for ps in self.sm['pandaStates']):
          self.state_machine.state = State.enabled

        self.initialized = True
        self.init_frame = self.sm.frame   # Phase 46
        cloudlog.event(
          "selfdrived.initialized",
          dt=self.sm.frame*DT_CTRL,
          timeout=timed_out,
          canValid=CS.canValid,
          invalid=[s for s, valid in self.sm.valid.items() if not valid],
          not_alive=[s for s, alive in self.sm.alive.items() if not alive],
          not_freq_ok=[s for s, freq_ok in self.sm.freq_ok.items() if not freq_ok],
          error=True,
        )

    # When the panda and selfdrived do not agree on controls_allowed
    # we want to disengage openpilot. However the status from the panda goes through
    # another socket other than the CAN messages and one can arrive earlier than the other.
    # Therefore we allow a mismatch for two samples, then we trigger the disengagement.
    if not self.enabled:
      self.mismatch_counter = 0

    # All pandas not in silent mode must have controlsAllowed when openpilot is enabled
    if self.enabled and any(not ps.controlsAllowed for ps in self.sm['pandaStates']
           if ps.safetyModel not in IGNORED_SAFETY_MODES):
      self.mismatch_counter += 1

    return CS

  def update_alerts(self, CS):
    clear_event_types = set()
    if ET.WARNING not in self.state_machine.current_alert_types:
      clear_event_types.add(ET.WARNING)
    if self.enabled:
      clear_event_types.add(ET.NO_ENTRY)
    mads_active = bool(getattr(self.mads, 'active', False))
    if MADS_ENGAGE_CLEARS_NO_ENTRY and mads_active and not self._mads_active_prev:   # Phase 138 (audit eng-2)
      clear_event_types.add(ET.NO_ENTRY)
      entry = self.AM.alerts.get('cruiseMainRequired/permanent')
      if entry is not None:
        entry.end_frame = -1
    self._mads_active_prev = mads_active

    pers = LONGITUDINAL_PERSONALITY_MAP[self.personality]
    callback_args = [self.CP, CS, self.sm, self.is_metric,
                     self.state_machine.soft_disable_timer, pers]

    alerts = self.events.create_alerts(self.state_machine.current_alert_types, callback_args)
    alerts_sp = self.events_sp.create_alerts(self.state_machine.current_alert_types, callback_args)

    self.AM.add_many(self.sm.frame, alerts + alerts_sp)
    self.AM.process_alerts(self.sm.frame, clear_event_types)

  def publish_selfdriveState(self, CS):
    # selfdriveState
    ss_msg = messaging.new_message('selfdriveState')
    ss_msg.valid = True
    ss = ss_msg.selfdriveState
    ss.enabled = self.enabled
    ss.active = self.active
    ss.state = self.state_machine.state
    ss.engageable = not self.events.contains(ET.NO_ENTRY)
    ss.experimentalMode = self.experimental_mode
    ss.personality = self.personality

    ss.alertText1 = self.AM.current_alert.alert_text_1
    ss.alertText2 = self.AM.current_alert.alert_text_2
    ss.alertSize = self.AM.current_alert.alert_size
    ss.alertStatus = self.AM.current_alert.alert_status
    ss.alertType = self.AM.current_alert.alert_type
    ss.alertSound = self.AM.current_alert.audible_alert
    ss.alertHudVisual = self.AM.current_alert.visual_alert

    self.pm.send('selfdriveState', ss_msg)

    # onroadEvents - logged every second or on change
    if (self.sm.frame % int(1. / DT_CTRL) == 0) or (self.events.names != self.events_prev):
      ce_send = messaging.new_message('onroadEvents', len(self.events))
      ce_send.valid = True
      ce_send.onroadEvents = self.events.to_msg()
      self.pm.send('onroadEvents', ce_send)
    self.events_prev = self.events.names.copy()

    # selfdriveStateSP
    ss_sp_msg = messaging.new_message('selfdriveStateSP')
    ss_sp_msg.valid = True
    ss_sp = ss_sp_msg.selfdriveStateSP
    mads = ss_sp.mads
    mads.state = self.mads.state_machine.state
    mads.enabled = self.mads.enabled
    mads.active = self.mads.active
    mads.available = self.mads.enabled_toggle

    icbm = ss_sp.intelligentCruiseButtonManagement
    icbm.state = self.icbm.state
    icbm.sendButton = self.icbm.cruise_button
    icbm.vTarget = self.icbm.v_target

    self.button_state_tracker.publish(ss_sp)

    self.pm.send('selfdriveStateSP', ss_sp_msg)

    # onroadEventsSP - logged every second or on change
    if (self.sm.frame % int(1. / DT_CTRL) == 0) or (self.events_sp.names != self.events_sp_prev):
      ce_send_sp = messaging.new_message('onroadEventsSP')
      ce_send_sp.valid = True
      ce_send_sp.onroadEventsSP.events = self.events_sp.to_msg()
      self.pm.send('onroadEventsSP', ce_send_sp)
    self.events_sp_prev = self.events_sp.names.copy()

  def init_timed_out(self) -> bool:
    """Phase 46: give up waiting for all_checks() — upstream 6 s, extended while the driving model is still starting."""
    t = self.sm.frame * DT_CTRL
    if self.init_model_seen_frame is None and self.sm.seen['modelV2']:
      self.init_model_seen_frame = self.sm.frame
    if t <= INIT_TIMEOUT_S:
      return False
    if REPLAY:
      return True
    if self.init_model_seen_frame is None:
      return t > INIT_MODEL_WAIT_MAX_S
    return (self.sm.frame - self.init_model_seen_frame) * DT_CTRL > INIT_AFTER_MODEL_S or t > INIT_MODEL_WAIT_MAX_S

  def safety_mode_grace_over(self) -> bool:
    """Phase 46: pandad may still be switching the safety mode — 10 s after start (upstream) AND 4 s after init."""
    if self.sm.frame * DT_CTRL <= 10.:
      return False
    return self.init_frame is None or (self.sm.frame - self.init_frame) * DT_CTRL > SAFETY_MODE_GRACE_AFTER_INIT_S

  def usbgpu_params(self):
    """Phase 146: (UsbGpuLoading, UsbGpuActive) - the params_thread cache, or a file read here when killed."""
    if SELFDRIVED_PARAMS_OFFLOOP:
      return self.usbgpu_loading, self.usbgpu_active
    loading = self.params.get_bool("UsbGpuLoading")
    return loading, self.params.get("UsbGpuActive")

  def localizer_seen(self, service: str) -> bool:
    """Phase 146: deviceMotion / vehicleParameters alerts only once the message was received."""
    return bool(self.sm.seen[service]) or not LOCALIZER_SEEN_GUARD

  def step(self):
    CS = self.data_sample()
    self.update_events(CS)
    if not self.CP.passive and self.initialized:
      self.enabled, self.active = self.state_machine.update(self.events)
    if not self.CP.notCar:
      self.mads.update(CS)
    self.update_alerts(CS)

    self.button_state_tracker.update(CS)
    self.publish_selfdriveState(CS)

    self.CS_prev = CS

  # file reads can block for 100+ ms when the disk is busy, so keep them off the 100 Hz loop (Phase 146)
  def params_thread(self, evt):
    while not evt.is_set():
      if SELFDRIVED_PARAMS_OFFLOOP:
        self.usbgpu_loading = self.params.get_bool("UsbGpuLoading")
        self.usbgpu_active = self.params.get("UsbGpuActive")
      self.is_metric = self.params.get_bool("IsMetric")
      self.is_ldw_enabled = self.params.get_bool("IsLdwEnabled")
      self.disengage_on_accelerator = self.params.get_bool("DisengageOnAccelerator")
      self.experimental_mode = self.params.get_bool("ExperimentalMode") and self.CP.openpilotLongitudinalControl
      self.personality = self.params.get("LongitudinalPersonality", return_default=True)

      self.mads.read_params()
      time.sleep(0.1)

  def run(self):
    e = threading.Event()
    t = threading.Thread(target=self.params_thread, args=(e, ))
    try:
      t.start()
      while True:
        self.step()
        self.rk.monitor_time()
    finally:
      e.set()
      t.join()


def main():
  # i6n: card + controlsd + selfdrived shared core 4 at 95-98 % on comma 4 (route 00000005: 49 + 22 + 23 %),
  # the source of the p99 loop jitter. selfdrived only consumes messages and builds events/alerts, so it
  # moves to core 5 (radard + plannerd, both CTRL_LOW at 20 Hz; the rest of that core's load is unpinned
  # SCHED_OTHER work the scheduler can move). Not core 6: camerad's isolated core is meant to hold a
  # single non-RT poll loop (system/camerad/main.cc), which a SCHED_FIFO neighbour would preempt.
  # Upstream pins all three to core 4.
  config_realtime_process(5, Priority.CTRL_HIGH)
  s = SelfdriveD()
  s.run()

if __name__ == "__main__":
  main()
