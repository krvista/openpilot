#!/usr/bin/env python3
import math
import os
import time
import threading

import openpilot.cereal.messaging as messaging

from openpilot.cereal import log, custom
from opendbc.car.structs import car

from openpilot.common.params import Params
from openpilot.common import stock_lfa_capture
from openpilot.common.realtime import config_realtime_process, Priority, Ratekeeper
from openpilot.common.swaglog import cloudlog, ForwardingHandler

from opendbc.car import DT_CTRL, structs
from opendbc.car.can_definitions import CanData, CanRecvCallable, CanSendCallable
from opendbc.car.carlog import carlog
from opendbc.car.fw_versions import ObdCallback
from opendbc.car.car_helpers import get_car, interfaces
from opendbc.car.interfaces import CarInterfaceBase, RadarInterfaceBase
from openpilot.selfdrive.pandad import can_capnp_to_list, can_list_to_can_capnp
from openpilot.selfdrive.car.cruise import VCruiseHelper
from openpilot.selfdrive.car.steering_log import lkas_payload, publish_steering
from openpilot.selfdrive.car.helpers import convert_carControlSP, convert_to_capnp
from openpilot.selfdrive.controls.lib.side_room import summary as side_vehicles
from openpilot.selfdrive.controls.lib.desire_helper import SoftLaneChangePush

from openpilot.sunnypilot.mads.helpers import set_alternative_experience, set_car_specific_params
from openpilot.sunnypilot.selfdrive.car import interfaces as sunnypilot_interfaces

REPLAY = "REPLAY" in os.environ
# i6n Phase 148 (report §179 5.2 / §180): log cleanup. FCAM_LANES_LOG: carStateSP.fcamLane* (Phase 130, with
# controlsState.laneOneSide*) not written; True brings them back (with controlsd LANE_ONESIDE_LOG, the Phase 130 flag).
# capnp structs are fixed size, so this does not shrink the raw rlog; only the compressed size gains (<= ~1.3 kB/s).
# Phase 205: looked at again for the lane telemetry and left off - the same lines are in every rlog as the raw 0x1B5
# (the route extractor's fcam_l / fcam_r / fcam_ql / fcam_qr), so writing them here again would cost that size for nothing new.
# MDPS_ZERO_LOG_ON_CHANGE: carStateSP.mdpsZeroOffset* (Phase 131) only on the frames where the offset or its validity
# changed, and again every MDPS_ZERO_LOG_REFRESH_FRAMES (10 s at 100 Hz, so each segment carries the value) - the other
# frames read 0 / 0 / False; the route extractor holds the last written value; False = every frame.
FCAM_LANES_LOG = False
MDPS_ZERO_LOG_ON_CHANGE = True
MDPS_ZERO_LOG_REFRESH_FRAMES = 1000
# i6n Phase 327: log-only work of the step (the carStateSP values that nothing but the log reads, _state_log; the final
# bus record and its payload) cannot end the process. An exception there is counted (Car.log_faults) and the first one is
# logged with its traceback; that frame's carStateSP carries none of the log-only values (the final bus record: not
# valid). Outside of it and as before: CI.update / CI.apply / sendcan, and the carStateSP values another process reads
# (_state_inputs: the hand flags, the paused state, the rain weight, the zero-offset steps, the soft push...) - blanking
# those would let controlsd steer as with no hand on the wheel, so an exception there still ends card. Nothing changes
# while nothing raises. Kill: False (the exception leaves the step and ends card, as before).
FAULT_GUARD = True

EventName = log.OnroadEvent.EventName

# forward
carlog.addHandler(ForwardingHandler(cloudlog))


def obd_callback(params: Params) -> ObdCallback:
  def set_obd_multiplexing(obd_multiplexing: bool):
    if params.get_bool("ObdMultiplexingEnabled") != obd_multiplexing:
      cloudlog.warning(f"Setting OBD multiplexing to {obd_multiplexing}")
      params.remove("ObdMultiplexingChanged")
      params.put_bool("ObdMultiplexingEnabled", obd_multiplexing, block=True)
      params.get_bool("ObdMultiplexingChanged", block=True)
      cloudlog.warning("OBD multiplexing set successfully")
  return set_obd_multiplexing


def can_comm_callbacks(logcan: messaging.SubSocket, sendcan: messaging.PubSocket) -> tuple[CanRecvCallable, CanSendCallable]:
  def can_recv(wait_for_one: bool = False) -> list[list[CanData]]:
    """
    wait_for_one: wait the normal logcan socket timeout for a CAN packet, may return empty list if nothing comes

    Returns: CAN packets comprised of CanData objects for easy access
    """
    ret = []
    for can in messaging.drain_sock(logcan, wait_for_one=wait_for_one):
      ret.append([CanData(msg.address, msg.dat, msg.src) for msg in can.can])
    return ret

  def can_send(msgs: list[CanData]) -> None:
    sendcan.send(can_list_to_can_capnp(msgs, msgtype='sendcan'))

  return can_recv, can_send


def load_cached_params_raw(params) -> bytes | None:
  """CarParams to seed fingerprinting from (see opendbc car_helpers.fingerprint).
  CarParamsCache is CLEAR_ON_MANAGER_START, so at boot it is always empty and upstream's
  cache only ever serves a card restart within one power cycle. i6nv3 (route 00000013,
  first boot with FW_CACHE_WITHOUT_VIN): the full FW query still ran because of that.
  Fall back to CarParamsPersistent, which card rewrites from the live CarParams every
  drive, so the boot-time query (and its OBD-multiplexing windows) is skipped from the
  second boot on. Kill: return params.get("CarParamsCache")."""
  raw = params.get("CarParamsCache")
  if raw is None:
    raw = params.get("CarParamsPersistent")
  return raw


def load_cached_params(params):
  """Parsed CarParams from load_cached_params_raw, or None.
  To force a fresh FW query / move to another car: remove CarParamsPersistent.
  Phase 138 (audit boot-1): CarParamsPersistent survives reboots, so an unreadable blob would kill card on every
  boot. Decode the fields fingerprint() reads inside the guard (pycapnp is lazy); on failure drop both keys and run
  the full FW query."""
  raw = load_cached_params_raw(params)
  if raw is None:
    return None
  try:
    with car.CarParams.from_bytes(raw) as _cp:
      _ = (_cp.brand, _cp.carVin, _cp.carFingerprint, len(_cp.carFw),
           [(f.ecu, f.fwVersion, f.address, f.subAddress, f.brand, f.request, f.bus, f.logging, f.obdMultiplexing) for f in _cp.carFw])
      cached_params = _cp
  except Exception:
    cloudlog.exception("card: cached CarParams unreadable, removing and running the full FW query")
    params.remove("CarParamsCache")
    params.remove("CarParamsPersistent")
    return None
  return cached_params


class Car:
  CI: CarInterfaceBase
  RI: RadarInterfaceBase
  CP: car.CarParams
  CP_SP: structs.CarParamsSP
  CP_SP_capnp: custom.CarParamsSP
  log_faults = 0   # Phase 327: exceptions caught in side work since the start (FAULT_GUARD)

  def __init__(self, CI=None, RI=None) -> None:
    self.can_sock = messaging.sub_sock('can', timeout=20)
    self.sm = messaging.SubMaster(['pandaStates', 'carControl', 'onroadEvents'] + ['carControlSP', 'longitudinalPlanSP'])
    self.pm = messaging.PubMaster(['sendcan', 'carState', 'carParams', 'carOutput', 'radarTracks'] + ['carParamsSP', 'carStateSP'])

    self._lkas_payload = None
    self.can_rcv_cum_timeout_counter = 0
    self._mz_logged = None   # Phase 148: the (offset, valid) last written to carStateSP.mdpsZeroOffset*
    self._mz_age = 0         # Phase 148: carState frames since that write

    self.CC_prev = car.CarControl.new_message()
    self.CS_prev = car.CarState.new_message()
    self.CS_SP_prev = custom.CarStateSP.new_message()
    self.initialized_prev = False

    self.last_actuators_output = structs.CarControl.Actuators()

    self.params = Params()

    self.can_callbacks = can_comm_callbacks(self.can_sock, self.pm.sock['sendcan'])

    is_release = False  # self.params.get_bool("IsReleaseBranch")
    is_release_sp = self.params.get_bool("IsReleaseSpBranch")

    if CI is None:
      # wait for one pandaState and one CAN packet
      print("Waiting for CAN messages...")
      while True:
        can = messaging.recv_one_retry(self.can_sock)
        if len(can.can) > 0:
          break

      alpha_long_allowed = self.params.get_bool("AlphaLongitudinalEnabled")

      cached_params = load_cached_params(self.params)

      fixed_fingerprint = (self.params.get("CarPlatformBundle") or {}).get("platform", None)
      init_params_list_sp = sunnypilot_interfaces.initialize_params(self.params)

      self.CI = get_car(*self.can_callbacks, obd_callback(self.params), alpha_long_allowed, is_release, cached_params,
                        fixed_fingerprint, init_params_list_sp, is_release_sp)
      sunnypilot_interfaces.setup_interfaces(self.CI, self.params)
      self.RI = interfaces[self.CI.CP.carFingerprint].RadarInterface(self.CI.CP, self.CI.CP_SP)
      self.CP = self.CI.CP
      self.CP_SP = self.CI.CP_SP

      # continue onto next fingerprinting step in pandad
      self.params.put_bool("FirmwareQueryDone", True, block=True)
    else:
      self.CI, self.CP, self.CP_SP = CI, CI.CP, CI.CP_SP
      self.RI = RI

    self.CP.alternativeExperience = 0
    # mads
    set_alternative_experience(self.CP, self.CP_SP, self.params)
    set_car_specific_params(self.CP, self.CP_SP, self.params)

    # Dynamic Experimental Control
    self.dynamic_experimental_control = self.params.get_bool("DynamicExperimentalControl")

    openpilot_enabled_toggle = self.params.get_bool("OpenpilotEnabledToggle")
    # i6n Phase 70: stock-LFA capture — this drive runs passive (panda noOutput, the factory camera stays connected,
    # logging as usual); see common/stock_lfa_capture.py
    self.stock_lfa_capture = stock_lfa_capture.capture_requested(self.params)
    if self.stock_lfa_capture:
      cloudlog.warning("stock LFA capture: this drive runs passive")
    controller_available = stock_lfa_capture.controller_allowed(self.CI.CC is not None, openpilot_enabled_toggle,
                                                                self.stock_lfa_capture, self.CP.dashcamOnly)
    self.CP.passive = not controller_available or self.CP.dashcamOnly
    if self.CP.passive:
      safety_config = structs.CarParams.SafetyConfig()
      safety_config.safetyModel = structs.CarParams.SafetyModel.noOutput
      self.CP.safetyConfigs = [safety_config]

    if self.CP.secOcRequired:
      # Copy user key if available
      try:
        with open("/cache/params/SecOCKey") as f:
          user_key = f.readline().strip()
          if len(user_key) == 32:
            self.params.put("SecOCKey", user_key, block=True)
      except Exception:
        pass

      secoc_key = self.params.get("SecOCKey")
      if secoc_key is not None:
        saved_secoc_key = bytes.fromhex(secoc_key.strip())
        if len(saved_secoc_key) == 16:
          self.CP.secOcKeyAvailable = True
          self.CI.CS.secoc_key = saved_secoc_key
          if controller_available:
            self.CI.CC.secoc_key = saved_secoc_key
        else:
          cloudlog.warning("Saved SecOC key is invalid")

    # Write previous route's CarParams
    prev_cp = self.params.get("CarParamsPersistent")
    if prev_cp is not None:
      self.params.put("CarParamsPrevRoute", prev_cp, block=True)

    # Write CarParams for controls and radard
    cp_bytes = self.CP.to_bytes()
    self.params.put("CarParams", cp_bytes, block=True)
    self.params.put("CarParamsCache", cp_bytes)
    self.params.put("CarParamsPersistent", cp_bytes)

    # Write CarParamsSP for controls
    # convert to pycapnp representation for caching and logging
    self.CP_SP_capnp = convert_to_capnp(self.CP_SP)
    cp_sp_bytes = self.CP_SP_capnp.to_bytes()
    self.params.put("CarParamsSP", cp_sp_bytes, block=True)
    self.params.put("CarParamsSPCache", cp_sp_bytes)
    self.params.put("CarParamsSPPersistent", cp_sp_bytes)

    self.v_cruise_helper = VCruiseHelper(self.CP, self.CP_SP)
    self.lc_soft_push = SoftLaneChangePush()   # i6n Phase 128

    self.is_metric = self.params.get_bool("IsMetric")
    self.experimental_mode = self.params.get_bool("ExperimentalMode")

    # card is driven by can recv, expected at 100Hz
    self.rk = Ratekeeper(100, print_delay_threshold=None)

    # log fingerprint in sentry
    sunnypilot_interfaces.log_fingerprint(self.CP)

  def _log_fault(self, what: str) -> None:
    """Phase 327: called from an except block of side work. Counts the fault and logs the first one; the kill raises it."""
    if not FAULT_GUARD:
      raise  # noqa: PLE0704 - the exception being handled by the caller
    self.log_faults += 1
    if self.log_faults == 1:
      cloudlog.exception(f"card: {what} failed, steering goes on (first fault; later ones are only counted)")

  def _state_inputs(self, CS: car.CarState, CS_SP: custom.CarStateSP) -> None:
    """The carStateSP values that controlsd, modeld, selfdrived, lagd or the driver monitoring read (Phase 327: out of
    state_update, unchanged; not under FAULT_GUARD)."""
    # i6n Phase 27: surface the carcontroller's intentional-passive latches
    # (parking mode / low-speed passthrough / angle-passive) to the UI. Read
    # from the previous control step (10 ms stale — fine for display); brands
    # without the attribute report False.
    CS_SP.lateralControlPaused = bool(getattr(self.CI.CC, 'lat_passive_indicated', False))
    # i6n Phase 46: which CarController latches / yield paths shaped the last LKAS_ALT (telemetry, SF_* bits)
    CS_SP.steerFlags = int(getattr(self.CI.CC, 'steer_debug_flags', 0)) & 0xFFFFFFFF
    # i6n Phase 72: what the vehicle's ADAS controller did with our request on the last control step (GW_* bits)
    CS_SP.gatewayFlags = int(getattr(self.CI.CC, 'gw_flags', 0)) & 0xFF
    # i6n Phase 75: why the request was passive with lateral on (PR_* code, 0 = not passive)
    CS_SP.lateralPausedReason = int(getattr(self.CI.CC, 'lat_passive_reason', 0)) & 0xFF
    # i6n Phase 105: a hand on the wheel as the car controller saw it (HF_* bits)
    # plus HF_HOD (1 << 2) while the capacitive hands-on state (Phase 99, input only) reads 1-4 (touch / grip): controlsd
    # uses that bit only to hold its learning states, never to gate or scale steering
    _hod = getattr(self.CI.CS, 'hod_state', -1)
    CS_SP.handFlags = (int(getattr(self.CI.CC, 'hand_flags', 0)) | ((1 << 2) if 1 <= _hod <= 4 else 0)) & 0xFF
    # i6n Phase 128: a soft push toward the blinker side at the carState rate, for the desire helper (20 Hz)
    CS_SP.laneChangeSoftPush = self.lc_soft_push.update(bool(CS.leftBlinker), bool(CS.rightBlinker), float(CS.steeringTorque))
    # i6n Phase 142 (ui-6): the rain-mode weight of the last control step, for the UI droplet (display only)
    _rw = float(getattr(self.CI.CC, 'rain_w', 0.0) or 0.0)
    CS_SP.rainWeight = min(1.0, max(0.0, _rw)) if math.isfinite(_rw) else 0.0
    CS_SP.rainActive = bool(getattr(self.CI.CC, 'rain_active', False))   # Phase 143: the flag itself (droplet on / off)
    # i6n Phase 155: the fast MDPS zero offset of this frame and the part the wire applies (every frame: controlsd's
    # lane-centre b feed-forward reads their difference)
    _fz = getattr(self.CI.CS, 'mdps_zero_fast', None)
    _fc, _fnb = (float(_fz[0]), int(_fz[2])) if _fz is not None else (0.0, 0)
    _fc = _fc if math.isfinite(_fc) else 0.0
    _on = getattr(self.CI.CC, 'mdps_zero_comp_on', None)
    CS_SP.mdpsZeroFastDeg = _fc
    CS_SP.mdpsZeroCompDeg = _fc if (_on is not None and _on()) else 0.0
    CS_SP.mdpsZeroCompBlocks = max(0, min(_fnb, 65535))
    _bus = getattr(self.CI.CC, 'mdps_zero_bus_deg', None)   # review r1: the shift really on the bus
    _bd = float(_bus()) if _bus is not None else 0.0
    CS_SP.mdpsZeroBusDeg = _bd if math.isfinite(_bd) else 0.0
    # i6n Phase 151: the wiper lever position for selfdrived's heavy-rain notice (display only); -1 = not known
    _wm = getattr(self.CI.CS, 'wiper_mode', None)
    _ws = bool(getattr(self.CI.CS, 'wiper_stale', True))
    CS_SP.wiperMode = -1 if (_wm is None or _ws) else (int(_wm) & 3)

  def _side_vehicles(self, CS: car.CarState, CS_SP: custom.CarStateSP) -> None:
    """Phase 332: the vehicle being passed on each side, from the factory unit's object list (controlsd SIDE_ROOM)."""
    fo = getattr(self.CI.CS, 'front_objects', None)
    if fo is None:
      return
    flags, *m = side_vehicles(fo.objects(), float(CS.vEgo))
    if flags:
      (CS_SP.sideVehLeftCm, CS_SP.sideVehLeftEdgeCm, CS_SP.sideVehRightCm,
       CS_SP.sideVehRightEdgeCm) = (max(int(round(100.0 * x)), 0) for x in m)
      CS_SP.sideVehFlags = flags

  def _state_log(self, CS: car.CarState, CS_SP: custom.CarStateSP) -> None:
    """The carStateSP values that only the log reads (Phase 327: out of state_update, unchanged; under FAULT_GUARD)."""
    # i6n Phase 117: drive-mode ESC state (input only; -1 unknown), log only since Phase 137
    CS_SP.escModeSta = max(-1, min(15, int(getattr(self.CI.CS, 'esc_mode', -1))))
    # i6n Phase 130: the factory camera's lane lines (input only; qualities -1 = unknown), read by controlsd for its
    # log-only one-sided mismatch flag. Phase 148: not written (FCAM_LANES_LOG; the route extractor reads the raw 0x1B5)
    if FCAM_LANES_LOG:
      _fl, _fr, _ql, _qr = getattr(self.CI.CS, 'fcam_lines', (0.0, 0.0, -1, -1))
      CS_SP.fcamLaneLeftM, CS_SP.fcamLaneRightM = float(_fl), float(_fr)
      CS_SP.fcamLaneQualLeft, CS_SP.fcamLaneQualRight = max(-1, min(7, int(_ql))), max(-1, min(7, int(_qr)))
    # i6n Phase 131: the MDPS zero offset learned this ignition (log only). Phase 148: written only on the frames where
    # the offset or its validity changed, and every MDPS_ZERO_LOG_REFRESH_FRAMES (MDPS_ZERO_LOG_ON_CHANGE; the learning
    # itself is unchanged)
    _b, _n, _ok = getattr(self.CI.CS, 'mdps_zero', (0.0, 0, False))
    _mz = (float(_b), bool(_ok))
    self._mz_age = getattr(self, "_mz_age", 0) + 1
    if not MDPS_ZERO_LOG_ON_CHANGE or _mz != getattr(self, "_mz_logged", None) or self._mz_age >= MDPS_ZERO_LOG_REFRESH_FRAMES:
      self._mz_logged, self._mz_age = _mz, 0
      CS_SP.mdpsZeroOffsetDeg, CS_SP.mdpsZeroOffsetN = float(_b), max(0, min(int(_n), 2 ** 32 - 1))
      CS_SP.mdpsZeroOffsetValid = bool(_ok)
    _mzf = int(getattr(self.CI.CC, 'mdps_zero_flags', 0))   # review r2 (MZF_*; not in steerGuardFlags)
    CS_SP.mdpsZeroFlags = _mzf & 0xFF
    # i6n Phase 198 (log only): two of the steps in mdpsZeroBusDeg on their own (the lane share, the pre-turn removal) and
    # why the lane share on the bus is not the one requested (carcontroller LSB_*)
    CS_SP.laneShareBusDeg = int(getattr(self.CI.CC, 'la_q', 0) or 0) / 10.0
    CS_SP.preturnOffBusDeg = int(getattr(self.CI.CC, 'pto_c', 0) or 0) / 10.0
    CS_SP.laneShareBusFlags = int(getattr(self.CI.CC, 'la_why', 0) or 0) & 0xFF
    # i6n Phase 205 (log only): the message gain at four places of the car controller's chain (one byte each, gain / 0.004)
    # and why it is held down, with the hand-back states the other flag words lack (carcontroller GC_* / HB_*)
    _gl = getattr(self.CI.CC, 'gain_log', None) or (0, 0)
    _gs = int(_gl[0] or 0)
    CS_SP.gainStageOwn, CS_SP.gainStageShift = _gs & 0xFF, (_gs >> 8) & 0xFF
    CS_SP.gainStageLast, CS_SP.gainStageSent = (_gs >> 16) & 0xFF, (_gs >> 24) & 0xFF
    CS_SP.gainCauseFlags = int(_gl[1] or 0) & 0xFFFF
    # i6n Phase 214 (log only): the hand confidence with memory, the gain its law would send, the torque low-pass behind
    # it and the gain a light hand would keep (carcontroller _hand_conf_step; 0 with HAND_CONF_LOG off)
    _hl = getattr(self.CI.CC, 'hand_log', None)
    _hl = int(_hl[6] or 0) if _hl else 0
    CS_SP.handConfidence, CS_SP.handShadowGain = _hl & 0xFF, (_hl >> 8) & 0xFF
    CS_SP.handTorqueEma, CS_SP.handHoldGain = (_hl >> 16) & 0xFF, (_hl >> 24) & 0xFF
    # i6n Phase 145: the clone guard (GF_* bits: bound / pre-138 clone / dry clone / clone failed), telemetry only
    CS_SP.steerGuardFlags = int(getattr(self.CI.CC, 'guard_flags', 0)) & 0xFF

  def state_update(self) -> tuple[car.CarState, custom.CarStateSP, structs.RadarDataT | None]:
    """carState update loop, driven by can"""

    can_strs = messaging.drain_sock_raw(self.can_sock, wait_for_one=True)
    can_list = can_capnp_to_list(can_strs)

    # Update carState from CAN
    CS, _sp = self.CI.update(can_list)
    CS_SP = convert_to_capnp(_sp)
    try:
      self._state_log(CS, CS_SP)
    except Exception:  # Phase 327
      self._log_fault("carStateSP log values")
      CS_SP = convert_to_capnp(_sp)   # none of them this frame, not a half-written set
    self._state_inputs(CS, CS_SP)
    try:
      self._side_vehicles(CS, CS_SP)
    except Exception:  # Phase 332: no list this frame
      self._log_fault("side vehicles")
      CS_SP.sideVehFlags = 0

    try:
      publish_steering(CS_SP, self.CI.CC, self._lkas_payload)
    except Exception:  # Phase 327
      self._log_fault("final bus record")
      CS_SP.finalBusValid = CS_SP.finalBusCounterValid = False
    self._lkas_payload = None  # do not repeat a packet when controls_update skips apply

    # Update radar tracks from CAN
    RD: structs.RadarDataT | None = self.RI.update(can_list)

    self.sm.update(0)

    can_rcv_valid = len(can_strs) > 0

    # Check for CAN timeout
    if not can_rcv_valid:
      self.can_rcv_cum_timeout_counter += 1

    if can_rcv_valid and REPLAY:
      self.can_log_mono_time = messaging.log_from_bytes(can_strs[0]).logMonoTime

    self.v_cruise_helper.update_speed_limit_assist(self.is_metric, self.sm['longitudinalPlanSP'])
    self.v_cruise_helper.update_v_cruise(CS, self.sm['carControl'].enabled, self.is_metric)
    if self.sm['carControl'].enabled and not self.CC_prev.enabled:
      # Use CarState w/ buttons from the step selfdrived enables on
      self.v_cruise_helper.initialize_v_cruise(self.CS_prev, self.experimental_mode, self.dynamic_experimental_control)

    # TODO: mirror the carState.cruiseState struct?
    CS.vCruise = float(self.v_cruise_helper.v_cruise_kph)
    CS.vCruiseCluster = float(self.v_cruise_helper.v_cruise_cluster_kph)

    return CS, CS_SP, RD

  def state_publish(self, CS: car.CarState, CS_SP: custom.CarStateSP, RD: structs.RadarDataT | None):
    """carState and carParams publish loop"""

    # carParams - logged every 50 seconds (> 1 per segment)
    if self.sm.frame % int(50. / DT_CTRL) == 0:
      cp_send = messaging.new_message('carParams')
      cp_send.valid = True
      cp_send.carParams = self.CP
      self.pm.send('carParams', cp_send)

    # publish new carOutput
    co_send = messaging.new_message('carOutput')
    co_send.valid = self.sm.all_checks(['carControl'])
    co_send.carOutput.actuatorsOutput = self.last_actuators_output
    self.pm.send('carOutput', co_send)

    # kick off controlsd step while we actuate the latest carControl packet
    cs_send = messaging.new_message('carState')
    cs_send.valid = CS.canValid
    cs_send.carState = CS
    cs_send.carState.canErrorCounter = self.can_rcv_cum_timeout_counter
    cs_send.carState.cumLagMs = -self.rk.remaining * 1000.
    self.pm.send('carState', cs_send)

    if RD is not None:
      tracks_msg = messaging.new_message('radarTracks')
      tracks_msg.valid = not any(RD.errors.to_dict().values())
      tracks_msg.radarTracks = RD
      self.pm.send('radarTracks', tracks_msg)

    # carParamsSP - logged every 50 seconds (> 1 per segment)
    if self.sm.frame % int(50. / DT_CTRL) == 0:
      cp_sp_send = messaging.new_message('carParamsSP')
      cp_sp_send.valid = True
      cp_sp_send.carParamsSP = self.CP_SP_capnp
      self.pm.send('carParamsSP', cp_sp_send)

    cs_sp_send = messaging.new_message('carStateSP')
    cs_sp_send.valid = CS.canValid
    cs_sp_send.carStateSP = CS_SP
    self.pm.send('carStateSP', cs_sp_send)

  def controls_update(self, CS: car.CarState, CC: car.CarControl, CC_SP: custom.CarControlSP):
    """control update loop, driven by carControl"""

    if not self.initialized_prev:
      # Initialize CarInterface, once controls are ready
      # TODO: this can make us miss at least a few cycles when doing an ECU knockout
      self.CI.init(self.CP, self.CP_SP, *self.can_callbacks)
      # signal pandad to switch to car safety mode
      self.params.put_bool("ControlsReady", True)

    if self.sm.all_alive(['carControl']):
      # send car controls over can
      now_nanos = self.can_log_mono_time if REPLAY else int(time.monotonic() * 1e9)
      self.last_actuators_output, can_sends = self.CI.apply(CC, convert_carControlSP(CC_SP), now_nanos)
      self.pm.send('sendcan', can_list_to_can_capnp(can_sends, msgtype='sendcan', valid=CS.canValid))

      try:
        self._lkas_payload = lkas_payload(self.CI.CC, can_sends)
      except Exception:  # Phase 327
        self._log_fault("final bus payload")
        self._lkas_payload = None
      self.CC_prev = CC

  def step(self):
    CS, CS_SP, RD = self.state_update()

    self.state_publish(CS, CS_SP, RD)

    initialized = (not any(e.name == EventName.selfdriveInitializing for e in self.sm['onroadEvents']) and
                   self.sm.seen['onroadEvents'])
    if not self.CP.passive and initialized:
      self.controls_update(CS, self.sm['carControl'], self.sm['carControlSP'])

    self.initialized_prev = initialized
    self.CS_prev = CS
    self.CS_SP_prev = CS_SP

  def params_thread(self, evt):
    while not evt.is_set():
      self.is_metric = self.params.get_bool("IsMetric")
      self.experimental_mode = self.params.get_bool("ExperimentalMode") and self.CP.openpilotLongitudinalControl

      # sunnypilot
      self.dynamic_experimental_control = self.params.get_bool("DynamicExperimentalControl")
      self.v_cruise_helper.read_custom_set_speed_params()

      time.sleep(0.1)

  def card_thread(self):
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
  config_realtime_process(4, Priority.CTRL_HIGH)
  car = Car()
  car.card_thread()


if __name__ == "__main__":
  main()
