"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import math
import time

import openpilot.cereal.messaging as messaging
from openpilot.cereal import log, custom

from opendbc.car import structs
from openpilot.common.params import Params
from openpilot.common.swaglog import cloudlog
from openpilot.common.time_helpers import system_time_valid
from openpilot.sunnypilot import PARAMS_UPDATE_PERIOD
from openpilot.sunnypilot.livedelay.helpers import get_lat_delay
from openpilot.sunnypilot.modeld_v2.modeld_base import ModelStateBase
from openpilot.sunnypilot.selfdrive.controls.lib.blinker_pause_lateral import BlinkerPauseLateral
from openpilot.sunnypilot.selfdrive.controls.lib.latcontrol_torque_v0 import LatControlTorque as LatControlTorqueV0

# Phase 75 (report §103):
# 75l  CarControlSP.latGranted = the panda allows lateral (pandaStates.controlsAllowedLateral, the field the MADS mismatch
#      check uses; pandas in silent / noOutput are skipped as there). After an LFA-button re-enable the panda grants at
#      its next 1 Hz heartbeat check, 0-1 s later, and rejected every active frame until then; the car controller now
#      sends passive frames meanwhile. pandaStates is 10 Hz, so a normal engage starts at most ~0.1 s later. Missing /
#      stale / empty pandaStates -> True (as before Phase 75; the panda enforces either way), so it cannot deadlock.
#      Kill: LAT_GRANT_FROM_PANDA = False.
# 75k  request paused: the car controller is not delivering the request by design (carStateSP.lateralControlPaused /
#      lateralPausedReason) or, in the solo profile, the factory LFA is steering (gatewayFlags) - the saturation alert
#      stays off then (latcontrol_angle.py). A missing / stale carStateSP reads as not paused.
LAT_GRANT_FROM_PANDA = True
IGNORED_SAFETY_MODES = (structs.CarParams.SafetyModel.silent, structs.CarParams.SafetyModel.noOutput)
GW_SOLO_LFA_ACTIVE = (1 << 4) | (1 << 2)   # carStateSP.gatewayFlags: GW_SOLO | GW_LFA_ACTIVE (opendbc hyundai carcontroller.py)
GW_SOLO_FOLLOW = (1 << 4) | (1 << 6)       # GW_SOLO | GW_FOLLOW: the follow band holds the request on the wheel (icon 2 / 3)
PAUSED_WHILE_FOLLOW_BAND = True            # Phase 75k kill switch for the follow-band term
# Phase 142 (log-8): the boot-time GNSS assist (pigeond) can bring the first fix forward. 'No GPS fix yet since start' is a
# parking-latch signature (Phase 76) that arms the latch ~3 s after the car controller starts at a departure (route
# logs: 8-12 s into the route on all 7 GPS-only departures b0-cd). So that an earlier fix can never remove a latch that
# today arms on it, gpsFixSeen only latches on a frame with a fix once more than GPS_FIX_SEEN_MIN_FRAMES controlsd frames
# have passed since start (a fix before that counts on the first frame with a fix after it). On every recorded route
# this changes nothing (the latch armed before the first fix, or on P / R / 300 deg). It can only keep the latch's
# signature on longer: no steering authority is added. Kill: GPS_FIX_SEEN_MIN_FRAMES = 0 (HEAD).
# The guard only applies when the assist could have run for this start: pigeond sends it only while the system clock is
# invalid (a cold boot), so the guard is armed only if the clock is invalid when controlsd starts. On a start with a
# valid clock (an OnroadCycleRequested cycle, e.g. the stock-LFA-capture toggle, or a manager / controlsd restart
# mid-drive) a fix counts on its first frame, exactly as HEAD, so no extra GPS-only latch arm on a warm restart.
GPS_FIX_SEEN_MIN_FRAMES = 1500             # 15 s at 100 Hz
# Phase 146 (report §178, sunnypilot 5c747cc): the two leads of carControlSP are read from radarState (20 Hz) once per
# radarState message instead of field by field on every 100 Hz frame (~20 us per frame on x86); the message is built from
# the cached values, so carControlSP is the same bytes (test_phase146). Kill: LEAD_CACHE = False.
LEAD_CACHE = True


def gps_fix_guard_frames() -> int:
  """Phase 142: GPS_FIX_SEEN_MIN_FRAMES when the clock is invalid now (the GNSS assist can run), else 0 (HEAD)"""
  try:
    return GPS_FIX_SEEN_MIN_FRAMES if not system_time_valid() else 0
  except Exception:  # cannot tell: keep the guard (it can only keep the latch signature on longer)
    return GPS_FIX_SEEN_MIN_FRAMES


def _fresh(sm, service: str) -> bool:
  """the service has been received and is alive (False for a SubMaster without it)"""
  alive = getattr(sm, "alive", None)
  seen = getattr(sm, "seen", None)
  return bool(alive is not None and seen is not None and alive.get(service, False) and seen.get(service, False))


class ControlsExt(ModelStateBase):
  def __init__(self, CP: structs.CarParams, params: Params):
    ModelStateBase.__init__(self)
    self.CP = CP
    self.params = params
    self._param_update_time: float = 0.0
    self.blinker_pause_lateral = BlinkerPauseLateral()

    cloudlog.info("controlsd_ext is waiting for CarParamsSP")
    self.CP_SP = messaging.log_from_bytes(params.get("CarParamsSP", block=True), custom.CarParamsSP)
    cloudlog.info("controlsd_ext got CarParamsSP")

    self.sm_services_ext = ['radarState', 'selfdriveStateSP', 'pandaStates', 'carStateSP',   # Phase 75: + pandaStates, carStateSP
                            'gpsLocationExternal',                                        # Phase 76
                            'liveLocationKalman']                                         # Phase 151: slip guard yaw
    self._gps_fix_seen = False
    self._gps_frames = 0                   # Phase 142: controlsd frames since start (capped)
    self._gps_fix_guard = gps_fix_guard_frames()   # Phase 142: 1500 on a cold boot (clock invalid), else 0
    self.pm_services_ext = ['carControlSP']

  def initialize_lateral_control(self, lac, CI, dt):
    enforce_torque_control = self.params.get_bool("EnforceTorqueControl")
    torque_versions = self.params.get("TorqueControlTune")
    if not enforce_torque_control:
      if self.CP.lateralTuning.which() == 'torque':
        return LatControlTorqueV0(self.CP, self.CP_SP, CI, dt)  # FIXME-SP: revert when upstream fixes tuning issues with v1
      return lac

    if torque_versions == 0.0:  # v0
      return LatControlTorqueV0(self.CP, self.CP_SP, CI, dt)
    else:
      return lac

  def get_params_sp(self, sm: messaging.SubMaster) -> None:
    if time.monotonic() - self._param_update_time > PARAMS_UPDATE_PERIOD:
      self.blinker_pause_lateral.get_params()

      if self.CP.lateralTuning.which() == 'torque':
        self.lat_delay = get_lat_delay(self.params, sm["lateralDelay"].lateralDelay)

      self._param_update_time = time.monotonic()

  def get_lat_active(self, sm: messaging.SubMaster) -> bool:
    if self.blinker_pause_lateral.update(sm['carState']):
      return False

    ss_sp = sm['selfdriveStateSP']
    if ss_sp.mads.available:
      return bool(ss_sp.mads.active)

    # MADS not available, use stock state to engage
    return bool(sm['selfdriveState'].active)

  @staticmethod
  def get_lat_granted(sm: messaging.SubMaster) -> bool:
    """Phase 75l: every panda in a car safety mode allows lateral; True when the panda state is not known."""
    if not LAT_GRANT_FROM_PANDA or not _fresh(sm, 'pandaStates'):
      return True
    return not any(not ps.controlsAllowedLateral for ps in sm['pandaStates']
                   if ps.safetyModel not in IGNORED_SAFETY_MODES)

  @staticmethod
  def get_hand_flags(sm: messaging.SubMaster) -> int:
    """Phase 105: carStateSP.handFlags of the car controller's last step (HF_* bits); 0 when missing / stale."""
    if not _fresh(sm, 'carStateSP'):
      return 0
    return int(getattr(sm['carStateSP'], 'handFlags', 0))

  @staticmethod
  def get_fcam_lines(sm: messaging.SubMaster) -> tuple[float, float, int, int]:
    """Phase 130: the factory camera's lane lines from carStateSP (left y, right y, left quality, right quality; m, + =
    right); qualities -1 when missing / stale."""
    if not _fresh(sm, 'carStateSP'):
      return 0.0, 0.0, -1, -1
    cs_sp = sm['carStateSP']
    return (float(getattr(cs_sp, 'fcamLaneLeftM', 0.0)), float(getattr(cs_sp, 'fcamLaneRightM', 0.0)),
            int(getattr(cs_sp, 'fcamLaneQualLeft', -1)), int(getattr(cs_sp, 'fcamLaneQualRight', -1)))

  @staticmethod
  def get_request_paused(sm: messaging.SubMaster) -> bool:
    """Phase 75k: the car controller reports the request as passive, the factory LFA as steering, or the request as
    held on the wheel by the follow band while the factory LFA releases."""
    if not _fresh(sm, 'carStateSP'):
      return False
    cs_sp = sm['carStateSP']
    return bool(cs_sp.lateralControlPaused or cs_sp.lateralPausedReason != 0
                or (cs_sp.gatewayFlags & GW_SOLO_LFA_ACTIVE) == GW_SOLO_LFA_ACTIVE
                or (PAUSED_WHILE_FOLLOW_BAND and (cs_sp.gatewayFlags & GW_SOLO_FOLLOW) == GW_SOLO_FOLLOW))

  @staticmethod
  def get_lead_data(_lead, src: log.RadarState.LeadData) -> None:
    _lead.dRel = src.dRel
    _lead.yRel = src.yRel
    _lead.vRel = src.vRel
    _lead.aRel = src.deprecated.aRel
    _lead.vLead = src.vLead
    _lead.dPath = src.deprecated.dPath
    _lead.vLat = src.deprecated.vLat
    _lead.vLeadK = src.vLeadK
    _lead.aLeadK = src.aLeadK
    _lead.fcw = src.deprecated.fcw
    _lead.status = src.present
    _lead.aLeadTau = src.aLeadTau
    _lead.modelProb = src.modelProb
    _lead.radar = src.radar
    _lead.radarTrackId = src.radarTrackId

  @staticmethod
  def lead_dict(src: log.RadarState.LeadData) -> dict:
    """Phase 146: get_lead_data's fields as a dict (CarControlSP.LeadData)."""
    return {
      'dRel': src.dRel,
      'yRel': src.yRel,
      'vRel': src.vRel,
      'aRel': src.deprecated.aRel,
      'vLead': src.vLead,
      'dPath': src.deprecated.dPath,
      'vLat': src.deprecated.vLat,
      'vLeadK': src.vLeadK,
      'aLeadK': src.aLeadK,
      'fcw': src.deprecated.fcw,
      'status': src.present,
      'aLeadTau': src.aLeadTau,
      'modelProb': src.modelProb,
      'radar': src.radar,
      'radarTrackId': src.radarTrackId,
    }

  def lead_dicts(self, sm) -> tuple[dict, dict]:
    """Phase 146: (leadOne, leadTwo) dicts, read again only when a new radarState arrived (sm.recv_frame)."""
    try:
      frame = sm.recv_frame['radarState']
    except Exception:  # a SubMaster stand-in without recv_frame: read every time
      frame = None
    leads = getattr(self, '_leads', None)
    if frame is None or leads is None or frame != getattr(self, '_lead_frame', None):
      rs = sm['radarState']
      leads = (ControlsExt.lead_dict(rs.leadOne), ControlsExt.lead_dict(rs.leadTwo))
      self._leads, self._lead_frame = leads, frame
    return leads

  def update_gps_fix_seen(self, sm) -> bool:
    """Phase 76: latched 'GPS has had a fix since start'; Phase 142: on a start with an invalid clock a fix counts only
    once more than GPS_FIX_SEEN_MIN_FRAMES frames (calls) have passed since start. Call once per controlsd frame."""
    self._gps_frames = min(getattr(self, '_gps_frames', 0) + 1, 10**9)
    try:
      if (sm.seen['gpsLocationExternal'] and sm['gpsLocationExternal'].hasFix
          and self._gps_frames > getattr(self, '_gps_fix_guard', GPS_FIX_SEEN_MIN_FRAMES)):
        self._gps_fix_seen = True
    except Exception:  # a missing service leaves the signature on until the latch's own exits
      pass
    return bool(getattr(self, '_gps_fix_seen', False))

  def state_control_ext(self, sm: messaging.SubMaster) -> custom.CarControlSP:
    if LEAD_CACHE:   # Phase 146
      lead_one, lead_two = ControlsExt.lead_dicts(self, sm)
      CC_SP = custom.CarControlSP.new_message(leadOne=lead_one, leadTwo=lead_two)
    else:
      CC_SP = custom.CarControlSP.new_message()

      self.get_lead_data(CC_SP.leadOne, sm['radarState'].leadOne)
      self.get_lead_data(CC_SP.leadTwo, sm['radarState'].leadTwo)

    # MADS state
    mads_src = sm['selfdriveStateSP'].mads
    CC_SP.mads.state = mads_src.state
    CC_SP.mads.enabled = mads_src.enabled
    CC_SP.mads.active = mads_src.active
    CC_SP.mads.available = mads_src.available

    # ICBM state
    icbm_src = sm['selfdriveStateSP'].intelligentCruiseButtonManagement
    CC_SP.intelligentCruiseButtonManagement.state = icbm_src.state
    CC_SP.intelligentCruiseButtonManagement.sendButton = icbm_src.sendButton
    CC_SP.intelligentCruiseButtonManagement.vTarget = icbm_src.vTarget

    # Phase 37b-2: op is actively crossing (not merely queued in preLaneChange)
    CC_SP.lateralLaneChangeActive = bool(sm['modelV2'].meta.laneChangeState == log.LaneChangeState.laneChangeStarting)

    # Phase 45: lane-line confidence for the car controller's parking-latch release (0.0 if unavailable/non-finite)
    # (each prob is checked: min(0.9, nan) returns 0.9 in Python, so a NaN on one side must not slip through)
    probs = sm['modelV2'].laneLineProbs
    pl, pr = (float(probs[1]), float(probs[2])) if len(probs) >= 4 else (0.0, 0.0)
    ok = sm.valid['modelV2'] and sm.alive['modelV2'] and math.isfinite(pl) and math.isfinite(pr)
    CC_SP.laneLineProbMin = min(pl, pr) if ok else 0.0

    # Phase 75l: the panda's lateral permission (see LAT_GRANT_FROM_PANDA)
    CC_SP.latGranted = self.get_lat_granted(sm)

    # Phase 76: latched 'GPS has had a fix since start' for the parking-mode signature
    CC_SP.gpsFixSeen = ControlsExt.update_gps_fix_seen(self, sm)   # explicit: also on a bare test stand-in for self

    # Phase 106: how far the car controller may move its wire off the request toward the wheel (controlsd.py PRESS_*)
    fade = float(getattr(self, 'press_fade_deg', 0.0))
    CC_SP.pressFadeDeg = fade if math.isfinite(fade) else 0.0
    # Phase 107c: corner-ahead firm-up weight from controlsd's anticipation (0.0 when off / not computed)
    ca = float(getattr(self, '_ant_firm', 0.0) or 0.0)
    CC_SP.cornerAhead = min(max(ca, 0.0), 1.0) if math.isfinite(ca) else 0.0
    ad = float(getattr(self, '_ant_add_deg', 0.0) or 0.0)
    CC_SP.cornerAheadAddDeg = min(max(ad, -5.0), 5.0) if math.isfinite(ad) else 0.0
    # Phase 151: the slip / understeer guard's held side (controlsd rain_guard.py; the car controller acts on it in rain)
    try:
      sh = int(getattr(self, 'slip_hold_side', 0) or 0)
    except (TypeError, ValueError):
      sh = 0
    CC_SP.slipHoldSide = sh if sh in (-1, 1) else 0
    # Phase 183: the lane terms the Phase 83 release withholds from the request, wheel degrees (controlsd LANE_AVOID_WITHHELD)
    wh = float(getattr(self, '_lc_wh_deg', 0.0) or 0.0)
    CC_SP.laneAvoidWithheldDeg = min(max(wh, -5.0), 5.0) if math.isfinite(wh) else 0.0
    # Phase 198 (log only): its two parts after their gates and why the inner share is 0 or reduced (controlsd LIS_*)
    for name, attr in (('laneShareWithheldDeg', '_lc_wh_part'), ('laneShareInnerDeg', '_lc_wh_inner')):
      part = float(getattr(self, attr, 0.0) or 0.0)
      setattr(CC_SP, name, min(max(part, -5.0), 5.0) if math.isfinite(part) else 0.0)
    CC_SP.laneShareInnerFlags = int(getattr(self, '_lc_wh_why', 0) or 0) & 0xFFFF
    # Phase 210 (log only): the inner part times the weight fraction the lower schedule gives (controlsd LANE_WEAK_SHARE; not written when 0)
    weak = float(getattr(self, '_lc_wh_weak', 0.0) or 0.0)
    if weak != 0.0 and math.isfinite(weak):
      CC_SP.laneShareWeakDeg = min(max(weak, -5.0), 5.0)
    # Phase 205 (log only): bits 13-15 of the same word (controlsd LLF_*: the request on the lateral-acceleration limit,
    # the lane opens left / right) and the 1 s change of the car's pitch in 0.05 deg
    _lg = getattr(self, '_lg', None)
    CC_SP.laneShareInnerFlags = CC_SP.laneShareInnerFlags | (int(getattr(_lg, 'bits', 0) or 0) & 0xE000)
    try:
      CC_SP.pitchChange1s = max(-127, min(127, int(getattr(_lg, 'pitch', 0) or 0)))
    except (TypeError, ValueError, OverflowError):
      CC_SP.pitchChange1s = 0

    return CC_SP

  @staticmethod
  def publish_ext(CC_SP: custom.CarControlSP, sm: messaging.SubMaster, pm: messaging.PubMaster) -> None:
    cc_sp_send = messaging.new_message('carControlSP')
    cc_sp_send.valid = sm['carState'].canValid
    cc_sp_send.carControlSP = CC_SP

    pm.send('carControlSP', cc_sp_send)

  def run_ext(self, sm: messaging.SubMaster, pm: messaging.PubMaster) -> None:
    CC_SP = self.state_control_ext(sm)
    self.publish_ext(CC_SP, sm, pm)
