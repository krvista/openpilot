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
from openpilot.selfdrive.controls.lib.place_memory import PlaceMemory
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
# Phase 327: side work of the control loop (the 3 s param refresh, get_params_sp; controlsd's log-only step, Phase 205) cannot end
# the process. An exception there is counted (Controls.log_faults) and the first one is logged with its traceback; the
# params keep their last values, the log-only fields what that step last wrote. Nothing changes while nothing raises.
# Kill: False (the exception leaves the loop and ends controlsd, as before).
FAULT_GUARD = True
# Phase 212 (log only: nothing reads it): the place memory (selfdrive/controls/lib/place_memory.py). The car keeps a
# table of the places it drove through hands-free and of the driver interventions that began there, and publishes in
# carControlSP what that memory knows about the place 2.5 s ahead and whether it would act there (placeId / placeFlags /
# placePasses / placeInterventions / placeBias / placeConfidence; the place is named by a serial number, never by a
# position). It steers nothing: place_memory_step reads carState, the GPS fix, the model frame's cached lane lines,
# controlsd's two curvatures and the pitch change already in the message, and writes only its own object (self._place), which no control law reads. The car's
# hands-on-detection label is not read.
# The table holds cell indices, i.e. where the car has driven. It is kept in the PlaceMemoryTable param on the device
# (not logged, not backed up, not served by sunnylinkd): loaded once when controlsd starts, and written from
# get_params_sp. That is the control process itself, between two control steps (after the step's carControl is sent):
# the copy of the table (213 kB), its checksum and the hand-over to Params' queued writer take time there, so the save
# never runs while lateral is on and the car moves. It runs only when the table has changed AND lateral is off or the
# car stands (below PLACE_MEMORY_SAVE_STILL_MPS), at least PLACE_MEMORY_SAVE_MIN_S after the save before. There is no
# save at shutdown: what was learned after the last such moment of a drive is lost.
# A missing, short, foreign-version or damaged value starts an empty table; any error in loading, stepping or saving
# is caught and leaves the fields 0. A fault is made visible: the first failure to read or to write the param (e.g. a
# params library built before the key existed) logs one warning and sets bit 7 of placeConfidence
# (PLACE_MEMORY_UNSAVED: the table is not persisted) from then on; faults of the step are counted (to 255) and the
# first logs one warning. Nothing is logged per frame.
# Kill: PLACE_MEMORY_LOG = False - no object, no table read or written, the fields are never set (the message of the build
# before plus the one zero data word the schema adds). To forget what was learned: remove the PlaceMemoryTable param.
PLACE_MEMORY_LOG = True
PLACE_MEMORY_PARAM = "PlaceMemoryTable"
PLACE_MEMORY_SAVE_MIN_S = 60.
PLACE_MEMORY_SAVE_STILL_MPS = 0.5
PLACE_MEMORY_UNSAVED = 0x80        # bit 7 of placeConfidence (its value is 0-100): the table is not persisted
PLACE_MEMORY_PITCH_UNIT_DEG = 0.05   # controlsd PITCH_LOG_UNIT_DEG (the unit of pitchChange1s)
PLACE_MEMORY_FIELDS = ('placeId', 'placeFlags', 'placePasses', 'placeInterventions', 'placeBias', 'placeConfidence')


def gps_fix_guard_frames() -> int:
  """Phase 142: GPS_FIX_SEEN_MIN_FRAMES when the clock is invalid now (the GNSS assist can run), else 0 (HEAD)"""
  try:
    return GPS_FIX_SEEN_MIN_FRAMES if not system_time_valid() else 0
  except Exception:  # cannot tell: keep the guard (it can only keep the latch signature on longer)
    return GPS_FIX_SEEN_MIN_FRAMES


def place_memory_load(params):
  """Phase 212: the place memory with the table of the param (an empty one when the param is missing or refused, or
  cannot be read); None with the switch off."""
  if not PLACE_MEMORY_LOG:
    return None
  try:
    mem = PlaceMemory(params.get(PLACE_MEMORY_PARAM))
  except Exception as e:  # an unknown key, an unreadable value: start empty, and say so (once: this runs once)
    mem = PlaceMemory()
    mem.unsaved = True
    _place_warn(f"place memory: the table param cannot be read ({type(e).__name__}); starting empty, not persisted")
  if mem.loaded < 0:
    _place_warn("place memory: the stored table was refused (length, version or checksum); starting empty")
  try:
    cloudlog.info(f"place memory: {mem.loaded} records loaded")
  except Exception:
    pass
  return mem


def _place_warn(text: str) -> None:
  try:
    cloudlog.warning(text)
  except Exception:
    pass


def _place_fault(self) -> None:
  """Phase 212: a fault of the step - counted on the object (to 255), one warning for the first."""
  try:
    n = getattr(self, '_place_faults', 0)
    self._place_faults = min(n + 1, 255)
    if n == 0:
      _place_warn("place memory: the step failed; its fields read 0 on such frames")
  except Exception:
    pass


def place_memory_step(self, sm, pitch: int = 0) -> tuple:
  """Phase 212 (log only): one control step of the place memory; the six values for carControlSP (all 0 with the
  switch off or after an error). Reads carState, gpsLocationExternal when a new message arrived, the lane-change
  state, the model frame's cached lines and the two curvatures; pitch = the pitch change the message carries
  (pitchChange1s). Writes self._place only."""
  if not PLACE_MEMORY_LOG:
    return (0, 0, 0, 0, 0, 0)
  try:
    mem = getattr(self, '_place', None)
    if mem is None:
      mem = self._place = PlaceMemory()        # a stand-in for self that was not built by __init__: an empty table
    if sm.updated['gpsLocationExternal']:
      gps = sm['gpsLocationExternal']
      mem.fix(gps.latitude, gps.longitude, bool(gps.hasFix))
    cs = sm['carState']
    mf = getattr(self, '_mf', None)
    if mf is not mem.model or mf is None:      # the lane-change state is read once per model frame
      mem.model = mf
      lcs = sm['modelV2'].meta.laneChangeState
      mem.lane_change = getattr(lcs, 'raw', lcs) != 0
    out = mem.step(cs.vEgo, bool(getattr(self, '_lat_active_raw', False) and getattr(self, '_lat_speed_ok', False)),
                   bool(cs.steeringPressed), cs.steeringTorque,
                   bool(cs.leftBlinker or cs.rightBlinker or mem.lane_change),
                   float(getattr(self, 'curvature', 0.0)), float(getattr(self, 'desired_curvature', 0.0)),
                   PLACE_MEMORY_PITCH_UNIT_DEG * pitch, mf.bsm_lane if mf is not None else None)
    if mem.errors and not mem.reported:        # the module caught a fault of its own: one warning
      mem.reported = True
      _place_warn("place memory: a step or a fix failed inside the module; its fields read 0 on such frames")
    if mem.unsaved:
      out = (out[0], out[1], out[2], out[3], out[4], out[5] | PLACE_MEMORY_UNSAVED)
    return out
  except Exception:
    _place_fault(self)
    return (0, 0, 0, 0, 0, 0)


def place_memory_save(self, sm) -> bool:
  """Phase 212: write the table to its param when it has changed, lateral is off or the car stands, and the save before
  is PLACE_MEMORY_SAVE_MIN_S old (see PLACE_MEMORY_LOG). Called from get_params_sp: in the control process, between two
  control steps - never with lateral on while the car moves. True = written."""
  if not PLACE_MEMORY_LOG:
    return False
  try:
    mem = getattr(self, '_place', None)
    if mem is None or not mem.dirty or getattr(self, '_place_save_off', False):
      return False
    v = sm['carState'].vEgo
    if getattr(self, '_lat_active_raw', False) and not (0.0 <= v < PLACE_MEMORY_SAVE_STILL_MPS):
      return False                                    # lateral is on and the car moves: never here
    now = time.monotonic()
    if now - getattr(self, '_place_saved_t', 0.0) < PLACE_MEMORY_SAVE_MIN_S:
      return False
    self._place_saved_t = now
    self.params.put(PLACE_MEMORY_PARAM, mem.dump())   # non-blocking; written atomically by Params
    return True
  except Exception as e:
    try:
      self._place_save_off = True                     # e.g. a params build without the key: stop trying, and say so once
      self._place.unsaved = True
      _place_warn(f"place memory: the table cannot be written ({type(e).__name__}); not persisted")
    except Exception:
      pass
    return False


def _fresh(sm, service: str) -> bool:
  """the service has been received and is alive (False for a SubMaster without it)"""
  alive = getattr(sm, "alive", None)
  seen = getattr(sm, "seen", None)
  return bool(alive is not None and seen is not None and alive.get(service, False) and seen.get(service, False))


class ControlsExt(ModelStateBase):
  log_faults = 0   # Phase 327: exceptions caught in side work since the start (FAULT_GUARD)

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
    if PLACE_MEMORY_LOG:   # Phase 212 (log only)
      self._place = place_memory_load(params)
      self._place_saved_t = time.monotonic()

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

      if PLACE_MEMORY_LOG:   # Phase 212 (log only): the table to its param, when it is time
        place_memory_save(self, sm)

      self._param_update_time = time.monotonic()

  def _log_fault(self, what: str, params: bool = False) -> None:
    """Phase 327: called from an except block of side work. Counts the fault and logs the first one; the kill raises it.
    params: the fault was in get_params_sp - its next try is a period later, the values it read before stay."""
    if not FAULT_GUARD:
      raise  # noqa: PLE0704 - the exception being handled by the caller
    self.log_faults += 1
    if self.log_faults == 1:
      cloudlog.exception(f"controlsd: {what} failed, the control step goes on (first fault; later ones are only counted)")
    if params:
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
  def get_side_vehicles(sm: messaging.SubMaster) -> tuple[int, tuple[float, float], tuple[float, float]]:
    """Phase 332: the vehicle being passed on each side from carStateSP (flags, left (distance, near edge), right, m);
    flags 0 when missing / stale."""
    if not _fresh(sm, 'carStateSP'):
      return 0, (0.0, 0.0), (0.0, 0.0)
    s = sm['carStateSP']
    return (int(getattr(s, 'sideVehFlags', 0)),
            (0.01 * getattr(s, 'sideVehLeftCm', 0), 0.01 * getattr(s, 'sideVehLeftEdgeCm', 0)),
            (0.01 * getattr(s, 'sideVehRightCm', 0), 0.01 * getattr(s, 'sideVehRightEdgeCm', 0)))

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
    # Phase 263: the gap Phase 115 allows between the wheel and the wire, 0.01 deg, at least 1 while there is one (not written when 0)
    hg = float(getattr(self, 'hand_gap_deg', 0.0))
    if hg > 0.0 and math.isfinite(hg):
      CC_SP.handGapCdeg = max(1, min(int(round(hg * 100.0)), 65535))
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
    # Phase 221: how much of it the car controller takes off the bus again on frames without a hand (not written when 0)
    af = 100.0 * (1.0 - float(getattr(self, '_lc_wh_af', 1.0)))
    if af > 0.0:
      CC_SP.laneAvoidFirstPct = min(int(round(af)), 100)
    # Phase 332 (log only): the shift beside a vehicle being passed
    sr = getattr(self, '_side_room', None)
    if sr is not None and sr.s:
      CC_SP.sideShiftCm = int(round(100.0 * sr.s))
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
    # Phase 212 (log only): the place memory's shadow (PLACE_MEMORY_LOG above; with the switch off no field is set)
    if PLACE_MEMORY_LOG:
      place = place_memory_step(self, sm, CC_SP.pitchChange1s)
      if place[0] or place[1] or place[5]:
        try:
          (CC_SP.placeId, CC_SP.placeFlags, CC_SP.placePasses, CC_SP.placeInterventions, CC_SP.placeBias,
           CC_SP.placeConfidence) = place
        except Exception:  # a value the field does not take: the rest stay 0
          pass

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
