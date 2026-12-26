"""Test harness: drives the REAL opendbc hyundai CarController (ccnc angle path)
frame-by-frame with synthetic CS/CC, without the full openpilot stack.

Only CANPacker is stubbed (returns (name, bus, values) tuples); everything else
(CarControllerParams, VehicleModel, apply_steer_angle_limits_vm, all Phase 5..14
state machines) is the real code under test.

PRE73_RULES: the car-controller switches of the phases that changed the rules the older suites were written against
(parking v2, engage taper, first-frame anchor, TX governor, grant gate, ...) at their kill values. A test module that
imports the autouse fixture pre73_rules runs with them - it keeps testing the older layer, which is still reachable
through those switches; every other module runs the shipped configuration.
"""
import os
import sys
import types

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
for p in (os.path.join(REPO, 'opendbc_repo'), REPO):
  if p not in sys.path:
    sys.path.insert(0, p)

import numpy as np
import pytest

from opendbc.car import structs, Bus
import opendbc.car.hyundai.carcontroller as ccmod
from opendbc.car.hyundai.interface import CarInterface
from opendbc.car.hyundai.values import HyundaiFlags

DT = 0.01  # 100 Hz

PRE73_RULES = dict(PARKING_V2=False, ENGAGE_TAPER_FRAMES=0, TX_GOVERNOR_MIRROR=False, FIRST_FRAME_ANCHOR=False,
                   ACIGAIN_LOWSPEED_RAISE_V=[0.0, 0.0, 0.0], ROAD_STOP_NO_PARKING=False,
                   PARKING_STALE_SIGNATURE_CLEAR=False, PASSIVE_INDICATE_CAM_FAULT=False, LAT_GRANT_GATE=False,
                   ACI_HOLD_ZERO_UNRELAYED=False)


@pytest.fixture(autouse=True)
def pre73_rules():
  """Autouse in every test module that imports it: CarControllerParams switches at harness.PRE73_RULES for the test."""
  P = ccmod.CarControllerParams
  old = {k: getattr(P, k) for k in PRE73_RULES}
  for k, v in PRE73_RULES.items():
    setattr(P, k, v)
  try:
    yield
  finally:
    for k, v in old.items():
      setattr(P, k, v)


class FakePacker:
  def __init__(self, *a, **k):
    pass

  def make_can_msg(self, name, bus, values):
    return (name, bus, dict(values))


def make_cp():
  CP = CarInterface.get_non_essential_params('HYUNDAI_IONIQ_6_N')
  # fingerprint-driven flags (0x110 on cam bus) that get_non_essential_params can't see
  CP.flags |= HyundaiFlags.CANFD_LKA_STEER_MSG.value | HyundaiFlags.CANFD_LKA_STEER_MSG_ALT.value
  return CP


CAM_MSG_TEMPLATE = {
  "COUNTER": 0, "LKA_MODE": 2, "LKA_AVAILABLE": 0, "LKA_WARNING": 0,
  "LKA_ICON": 1, "FCA_SYSWARN": 0, "LFA_BUTTON": 0, "LKA_ASSIST": 0,
  "DAMP_FACTOR": 0, "STEER_MODE": 0, "NEW_SIGNAL_2": 0,
  "LKAS_BYTE9_HIDDEN": 0x5, "LKAS_ANGLE_ACTIVE": 1, "HAS_LANE_SAFETY": 0,
  "ADAS_StrAnglReqVal": 0.0, "ADAS_ACIAnglTqRedcGainVal": 0.0,
  "LKAS_BYTE7_BITS4_5": 0, "LKAS_BYTE7_BIT7": 0, "LKAS_BYTE13": 0,
  "LKAS_BYTE28": 0, "LKAS_BYTE29": 0, "LKAS_BYTE30": 0, "LKAS_BYTE31": 0,
}

# steeringPressed debounce as in hyundai carstate for this platform:
# |torque| > 350 sustained 5 frames.
PRESS_THRESHOLD_NM = 350.0
PRESS_DEBOUNCE_FRAMES = 5


class Sim:
  def __init__(self):
    self._mdps_can_prev = None   # Phase 38-3
    self._orig_packer = ccmod.CANPacker
    ccmod.CANPacker = FakePacker
    try:
      CP = make_cp()
      CP_SP = structs.CarParamsSP()
      self.cc = ccmod.CarController({Bus.pt: 'hyundai_canfd_generated'}, CP, CP_SP)
    finally:
      ccmod.CANPacker = self._orig_packer
    self.cc._cc_sp = types.SimpleNamespace(mads=types.SimpleNamespace(enabled=False))
    self.cam_counter = 0
    self._press_frames = 0
    self.last_msgs = []

  # convenience state accessors
  @property
  def s(self):
    return self.cc

  def lkas_alt(self):
    for m in self.last_msgs:
      if m[0] == "LKAS_ALT":
        return m[2]
    return None

  def effective_lat_active(self):
    m = self.lkas_alt()
    return m is not None and m["LKAS_ANGLE_ACTIVE"] == 2

  def tx_angle(self):
    return self.lkas_alt()["ADAS_StrAnglReqVal"]

  def tx_gain(self):
    return self.lkas_alt()["ADAS_ACIAnglTqRedcGainVal"]

  def step(self, v=15.0, tq=0.0, wheel=0.0, cmd=0.0, lat_active=True,
           pressed=None, blinker=False, lead_dist=None, gear='drive',
           door=False, belt=False, standstill=None, cruise_available=True,
           v_raw=None, enabled=None, bs_l=False, bs_r=False, wheel_rate=0.0,
           wiper=False, wiper_stale=False, wiper_mode=None, blinker_right=False, cc_blinker_left=False, cc_blinker_right=False, cc_lc_active=False, mdps_angle_2=None, tx_rejected=False, mdps_step_can=None, a_ego=0.0, gas=False, lane_prob_min=0.0,
           lfa_state=-1, gw_req_angle=None, gw_req_lvl2=2, cam_lfa_button=0, lat_granted=True, cruise_enabled=False, gps_fix_seen=True,
           fault_lfa=0, press_fade_deg=None, corner_ahead=None, corner_ahead_add_deg=None, slip_hold_side=None,
           mdps_zero_fast=None, lane_avoid_withheld_deg=None, lane_avoid_first=None, hand_gap_cdeg=None):
    """Run one 100 Hz control frame through the real create_canfd_msgs.

    Phase 166: press_fade_deg / corner_ahead / corner_ahead_add_deg / slip_hold_side = CarControlSP.pressFadeDeg /
    cornerAhead / cornerAheadAddDeg / slipHoldSide (Phase 183: lane_avoid_withheld_deg = laneAvoidWithheldDeg), mdps_zero_fast = CarState.mdps_zero_fast (target c deg, estimate deg,
    blocks; a bare number = the target). None (the default) leaves the field as it is, so tests that set
    sim.cc._cc_sp.<field> themselves keep working and every existing digest is unchanged."""
    cc = self.cc
    out = structs.CarState()
    out.vEgoRaw = float(v if v_raw is None else v_raw)
    out.vEgo = float(v) if np.isfinite(v) else 0.0
    out.steeringTorque = float(tq)
    out.steeringAngleDeg = float(wheel)
    out.steeringRateDeg = float(wheel_rate)
    out.aEgo = float(a_ego)
    out.gasPressed = bool(gas)
    out.leftBlinker = bool(blinker)
    out.rightBlinker = bool(blinker_right)
    out.leftBlindspot = bool(bs_l)
    out.rightBlindspot = bool(bs_r)
    out.doorOpen = bool(door)
    out.seatbeltUnlatched = bool(belt)
    out.standstill = bool(standstill if standstill is not None else (np.isfinite(v) and v < 0.1))
    out.gearShifter = gear
    out.cruiseState.available = bool(cruise_available)
    out.cruiseState.enabled = bool(cruise_enabled)   # Phase 75f

    # emulate carstate's debounced steeringPressed unless forced
    if pressed is None:
      if np.isfinite(tq) and abs(tq) > PRESS_THRESHOLD_NM:
        self._press_frames += 1
      else:
        self._press_frames = 0
      pressed = self._press_frames >= PRESS_DEBOUNCE_FRAMES
    out.steeringPressed = bool(pressed)

    cam = dict(CAM_MSG_TEMPLATE)
    cam["LFA_BUTTON"] = int(cam_lfa_button)   # Phase 72: the steering-wheel LFA button as the camera reports it
    cam["COUNTER"] = self.cam_counter
    self.cam_counter = (self.cam_counter + 1) % 256

    CS = types.SimpleNamespace(out=out, lkas_alt_cam_msg=cam, fault_lfa=int(fault_lfa),
                               msg_161=None, lfa_block_msg=None, is_metric=True,
                               main_cruise_enabled=True,
                               wiper_front_on=bool(wiper), wiper_stale=bool(wiper_stale),
                               mdps_angle_2=float(mdps_angle_2) if mdps_angle_2 is not None else (float(wheel) if np.isfinite(wheel) else 0.0),
                               tx_rejected=bool(tx_rejected))
    # Phase 38-3: per-CAN-sample wheel step (carstate.mdps_angle_2_step_can); default = one sample per frame
    _m_can = int(round(CS.mdps_angle_2 * 10.0))
    CS.mdps_angle_2_step_can = int(mdps_step_can) if mdps_step_can is not None else (abs(_m_can - self._mdps_can_prev) if self._mdps_can_prev is not None else 0)
    self._mdps_can_prev = _m_can

    # Phase 72: factory LFA state (LFAHDA_CLUSTER.LFA_ICON, -1 = unknown) and the request the MDPS receives
    if wiper_mode is not None:   # Phase 147: the lever position (carstate.wiper_mode); None = field absent (bit 0 only)
      CS.wiper_mode = int(wiper_mode)
    CS.lfa_state = int(lfa_state)
    CS.gw_req_valid = gw_req_angle is not None
    CS.gw_req_angle = float(gw_req_angle) if gw_req_angle is not None else 0.0
    CS.gw_req_lvl2 = int(gw_req_lvl2)
    if mdps_zero_fast is not None:   # Phase 166 (carstate Phase 155: the fast learner's output)
      CS.mdps_zero_fast = tuple(mdps_zero_fast) if isinstance(mdps_zero_fast, (tuple, list)) else (float(mdps_zero_fast),) * 2 + (0,)

    CC = structs.CarControl()
    CC.latActive = bool(lat_active)
    CC.enabled = bool(lat_active if enabled is None else enabled)
    CC.actuators.steeringAngleDeg = float(cmd)
    CC.leftBlinker = bool(cc_blinker_left)
    CC.rightBlinker = bool(cc_blinker_right)
    cc._cc_sp.lateralLaneChangeActive = bool(cc_lc_active)
    cc._cc_sp.laneLineProbMin = float(lane_prob_min)   # Phase 45
    cc._cc_sp.latGranted = bool(lat_granted)           # Phase 75e
    cc._cc_sp.gpsFixSeen = bool(gps_fix_seen)          # Phase 76
    if press_fade_deg is not None:                     # Phase 166 (None = left as is)
      cc._cc_sp.pressFadeDeg = float(press_fade_deg)
    if corner_ahead is not None:
      cc._cc_sp.cornerAhead = float(corner_ahead)
    if corner_ahead_add_deg is not None:
      cc._cc_sp.cornerAheadAddDeg = float(corner_ahead_add_deg)
    if slip_hold_side is not None:
      cc._cc_sp.slipHoldSide = int(slip_hold_side)
    if lane_avoid_withheld_deg is not None:            # Phase 183
      cc._cc_sp.laneAvoidWithheldDeg = float(lane_avoid_withheld_deg)
    if lane_avoid_first is not None:                   # Phase 221
      cc._cc_sp.laneAvoidFirstPct = int(lane_avoid_first)
    if hand_gap_cdeg is not None:                      # Phase 263
      cc._cc_sp.handGapCdeg = int(hand_gap_cdeg)

    # lead data (LeadDataCarController outputs)
    cc.lead_visible = lead_dist is not None
    cc.lead_distance = float(lead_dist) if lead_dist is not None else 0.0

    self.last_msgs = cc.create_canfd_msgs(bool(lat_active), 0, 0.0, 0.0, False, None, CS, CC)
    cc.frame += 1
    return self.last_msgs


def count_transitions(seq):
  return sum(1 for a, b in zip(seq, seq[1:]) if bool(a) != bool(b))


def run_signal(sim, n, tq_fn=None, **fixed):
  """Step n frames; tq_fn(i)->Nm. Returns dict of traces."""
  traces = {k: [] for k in ('low_speed_cam_latched', 'low_speed_scen_ok', 'in_low_speed_zone',
                            'angle_passive_active', 'blinker_anchor_on', 'parking_mode_active',
                            'traffic_following', 'eff_active', 'apply', 'gain')}
  for i in range(n):
    kw = dict(fixed)
    if tq_fn is not None:
      kw['tq'] = tq_fn(i)
    for k, v in list(kw.items()):
      if callable(v) and k != 'tq':
        kw[k] = v(i)
    sim.step(**kw)
    s = sim.s
    traces['low_speed_cam_latched'].append(s.low_speed_cam_latched)
    traces['low_speed_scen_ok'].append(s.low_speed_scen_ok)
    traces['in_low_speed_zone'].append(s.in_low_speed_zone)
    traces['angle_passive_active'].append(s.angle_passive_active)
    traces['blinker_anchor_on'].append(s.blinker_anchor_on)
    traces['parking_mode_active'].append(s.parking_mode_active)
    traces['traffic_following'].append(s.traffic_following)
    traces['eff_active'].append(sim.effective_lat_active())
    traces['apply'].append(s.apply_angle_last)
    traces['gain'].append(s.aci_gain_last)
  return traces
