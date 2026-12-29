import copy
import math
from collections import deque
from opendbc.can import CANPacker
from opendbc.car import Bus, DT_CTRL, make_tester_present_msg, structs
from opendbc.car.scalar import interp as _interp, clip as _clip, sign as _sign   # bit-identical scalar np.interp/clip/sign (see scalar.py)
from opendbc.car.lateral import apply_driver_steer_torque_limits, apply_steer_angle_limits_vm, common_fault_avoidance, get_max_angle_delta_vm, get_max_angle_vm
from opendbc.car.carlog import carlog
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.hyundai import hyundaicanfd, hyundaican
from opendbc.car.hyundai.hyundaicanfd import CanBus
from opendbc.car.hyundai.values import HyundaiFlags, Buttons, CarControllerParams, CAR
from opendbc.car.interfaces import CarControllerBase
from opendbc.car.vehicle_model import VehicleModel

from opendbc.sunnypilot.car.hyundai.escc import EsccCarController
from opendbc.sunnypilot.car.hyundai.icbm import IntelligentCruiseButtonManagementInterface
from opendbc.sunnypilot.car.hyundai.longitudinal.controller import LongitudinalController
from opendbc.sunnypilot.car.hyundai.lead_data_ext import LeadDataCarController
from opendbc.sunnypilot.car.hyundai.mads import MadsCarController

VisualAlert = structs.CarControl.HUDControl.VisualAlert
LongCtrlState = structs.CarControl.Actuators.LongControlState

# EPS faults if you apply torque while the steering angle is above 90 degrees for more than 1 second
# All slightly below EPS thresholds to avoid fault
MAX_ANGLE = 85
MAX_ANGLE_FRAMES = 89
MAX_ANGLE_CONSECUTIVE_FRAMES = 2

# Width of the synthetic LFA_BUTTON pulse op emits on each MADS enabled-state
# edge to keep the cluster's LFA green icon in lockstep with MADS. 2 frames at
# 100 Hz ≈ 20 ms — same envelope the stock camera uses when it ACKs a real
# wheel-button press, so the gateway's edge-detector behaves identically.
LFA_SYNC_PULSE_FRAMES = 2

# Upstream (hkg-angle-steering-2025): on some HKG CAN / CAN FD non-ALT_BUTTONS
# cars the cancel button is a pause/resume toggle; delay the send ~100 ms so
# factory SCC can disengage on brake first. CAN-path only (our CCNC car is
# CAN FD ALT_BUTTONS and never takes it).
CANCEL_BUTTON_DELAY_FRAMES = 10

# Secondary safety VM uses this platform's CarSpecs to enforce a more
# conservative lateral accel/jerk envelope than the on-device i6n VM.
ANGLE_SAFETY_BASELINE_MODEL = "KIA_SPORTAGE_HEV_2026"


# Phase 62 (report §72): cars whose panda angle-model entry carries their OWN CarSpecs. For these the secondary safety
# VM is the car's own model (it must mirror the panda table exactly); every other car keeps the Sportage baseline.
ANGLE_SAFETY_OWN_SPECS = ("HYUNDAI_IONIQ_6_N",)


def get_baseline_safety_cp(car_fingerprint=None):
  from opendbc.car.hyundai.interface import CarInterface
  model = car_fingerprint if car_fingerprint in ANGLE_SAFETY_OWN_SPECS else ANGLE_SAFETY_BASELINE_MODEL
  return CarInterface.get_non_essential_params(model)


def is_ccnc_angle_platform(flags):
  """True for Hyundai/Kia cars on the HDA2-ALT + CCNC angle-control path.

  The path is entirely flag-gated (no fingerprint check) so new members
  only need `HyundaiFlags.CCNC | HyundaiFlags.CANFD_LKA_STEER_MSG_ALT` in
  values.py to inherit the full behaviour (rate limiter, hysteresis,
  camera-ref blend, low-speed camera passthrough, ACI gain policy,
  op-only alert suppression). Ioniq 6 N 2026 is the first member;
  future 2025+ MY Hyundai/Kia/Genesis HDA2-ALT CCNC trims should
  reuse this helper.
  """
  f = int(flags)    # plain int tests: IntFlag & IntFlag builds a new flag object on every test
  return bool(f & _F_CCNC) and bool(f & _F_LKA_ALT)


_F_CCNC = int(HyundaiFlags.CCNC)
_F_LKA_ALT = int(HyundaiFlags.CANFD_LKA_STEER_MSG_ALT)
_F_LKA = int(HyundaiFlags.CANFD_LKA_STEER_MSG)
_F_BLINKERS = int(HyundaiFlags.CANFD_ENABLE_BLINKERS)


# Low-speed freeze latch (hysteresis 20/22 km/h).
# Below 20 km/h, hand the wheel back to the driver / EPS so caster torque
# can self-center the wheel - needed for parking-lot maneuvers, where the
# user routinely reaches ~20 km/h.
LOW_SPEED_PASSTHROUGH_ENTER_MS = 20.0 / 3.6   # ~ 5.56 m/s
LOW_SPEED_PASSTHROUGH_EXIT_MS  = 25.0 / 3.6   # Phase 24b: 22 -> 25 (경계 배회 차단; 0x3c-3d TX 발진 2건이 정확히 22km/h 경계)

# Traffic-following lead distance hysteresis. When a lead is closer than
# this, op stays engaged below the freeze threshold so the wheel is held
# (stop-and-go traffic).
# Phase 13a: widened 3/5 -> 8/12 m. The 3 m gate only recognized bumper-to-
# bumper standstill; queue crawling at 10-20 km/h runs 5-12 m gaps, exactly
# the regime the low-speed scenario gate should keep steering in.
TRAFFIC_FOLLOW_NEAR_M = 8.0
TRAFFIC_FOLLOW_FAR_M  = 12.0

# Failsafe: if apply_steer_angle_limits_vm returns None (lateral accel
# limit violated and rate limit cannot pull back fast enough) for this
# many consecutive frames, force STEER_REQ=0 instead of holding a
# frozen angle with the active flag. 50 ms is short enough to filter
# momentary rate-limit blips and shorter than the 500 ms alert window.
# Phase 5e introduced this (commit 6df2939); Phase 6d adds the
# angle-passive latch as an additional false-reason on the same chain.
VM_REJECT_FORCE_PASSIVE_FRAMES = 5

# Parking-mode latch — layered on top of the <20 km/h low_speed_cam_latched
# passthrough. The low-speed latch hands the wheel back for caster self-
# centering whenever speed is low; this stickier latch additionally keeps op
# passive up to ~30 km/h once a clear parking signature is seen, so the driver
# retains full manual control through lot ramps / tight maneuvers without op
# fighting the wheel. Entry requires BOTH a sustained low-speed window AND at
# least one large-wheel event during it; exit needs a sustained higher speed
# (hysteresis above the 30 km/h entry) so a 30 km/h crawl does not chatter the
# latch on/off. ENTER_WHEEL_DEG = 270° ≈ 18° road wheel ≈ 9 m turn radius
# (steerRatio 14.96): clearly tighter than city-intersection turns (~180°) so
# the latch is specific to parking-lot maneuvers. ccnc-drivelog route 0x39
# parking sections measured 180-360° on 48% of frames, so 270° is reliably
# crossed at least once on a multi-floor spiral ramp.
PARKING_MODE_ENTER_MS             = 30.0 / 3.6   # ≤30 km/h sustained to arm
PARKING_MODE_ENTER_SUSTAIN_FRAMES = 300          # 3 s @ 100 Hz
PARKING_MODE_ENTER_WHEEL_DEG      = 270.0        # ≈9 m radius parking turn
PARKING_MODE_EXIT_MS              = 33.0 / 3.6   # exit hysteresis above entry
PARKING_MODE_EXIT_SUSTAIN_FRAMES  = 200          # 2 s @ 100 Hz
# Phase 14-4 S3': lead-less lot-crawl signature. Window must stay under
# CREEP_MAX (25 km/h — lot aisles spike to 20-22) with no lead in the
# traffic-follow window, for CREEP_FRAMES, AND show the lot pattern: a dip
# below CREEP_DIP or a window mean under CREEP_MEAN. Steady 20-25 km/h
# surface-street cruising (school zones, alleys) has no dip and a high mean,
# so it does not arm.
PARKING_CREEP_MAX_MS   = 25.0 / 3.6
PARKING_CREEP_DIP_MS   = 8.0 / 3.6
PARKING_CREEP_MEAN_MS  = 12.0 / 3.6
PARKING_CREEP_FRAMES   = 1000                    # 10 s @ 100 Hz
# Phase 45 (i6nv3 0x2e-0x38, report §31): release the parking latch once the car is plainly on a marked road. The
# latch otherwise holds op passive until > 33 km/h for 2 s, which near home/office took 157-433 s after boot. Lane-line
# clarity separates "out of the lot" from lot/alley driving: on 10 drives, min(inner lane probs) >= 0.8 for 3 s at
# >= 15 km/h with |wheel| < 30 deg released earlier on 5/11 with zero wrong releases (no >= 270 deg turn afterwards)
# and handed back 2.6 min of op steering (GPS fix came 164-367 s after boot and only delayed the release). Source:
# CarControlSP.laneLineProbMin (0.0 when unknown -> never releases). A new parking signature re-arms the latch as
# before. Kill: PARKING_RELEASE_FRAMES = 0.
PARKING_RELEASE_LANE_PROB = 0.8
PARKING_RELEASE_MIN_MS    = 15.0 / 3.6
PARKING_RELEASE_WHEEL_DEG = 30.0
PARKING_RELEASE_FRAMES    = 300                    # 3 s @ 100 Hz
PARKING_RELEASE_CMD_GAP_DEG = 10.0                 # review: op's request must be near the wheel at hand-back
PARKING_RELEASE_CREEP_HOLDOFF_FRAMES = 2000        # review: 20 s after a road release the creep signature cannot re-arm

# Phase 46: carStateSP.steerFlags (mirrored by card.py from self.steer_debug_flags, one control step stale) — which
# latch / yield path shaped this frame's LKAS_ALT, so drive-log judgments stop re-deriving them from inputs (report §26
# "observability" gap; attrib_replay parity was 87-91 %). Telemetry only: nothing reads these bits back.
SF_EFF_ACTIVE         = 1 << 0    # op actively steering (effective_lat_active)
SF_WIRE_ACTIVE        = 1 << 1    # LKAS_ALT carried an active frame (TX governor / wheel-outrun may make it passive)
SF_PASSTHROUGH        = 1 << 2    # low-speed passthrough (13a / 26)
SF_LOWSPEED_LATCH     = 1 << 3    # low-speed grip latch part of the passthrough
SF_SCENARIO_BLOCK     = 1 << 4    # 13a scenario gate part of the passthrough
SF_ANGLE_PASSIVE      = 1 << 5    # 6d angle-passive
SF_PARKING            = 1 << 6    # parking-mode latch
SF_PARKING_RELEASING  = 1 << 7    # Phase 45 lane-clear release window counting
SF_DRIVER_PRESSED     = 1 << 8    # hold-compensated, debounced driver press (real_grip)
SF_EPS_PRESSED        = 1 << 9    # carState.steeringPressed (EPS raw >= 350, debounced)
SF_HEAVY_GRIP_ANCHOR  = 1 << 10   # apply pinned to the wheel by the grip anchor
SF_ANCHOR_HOLD        = 1 << 11   # 42c anchor hold after a pressed-arm anchor
SF_FAST_FLOOR         = 1 << 12   # 42a / 44a fast-descent floor (press or EPS flag)
SF_TQ_ARM_FLOOR       = 1 << 13   # 35a torque-arm descent floor
SF_SHOVE              = 1 << 14   # 42b shove descent
SF_ACCEL_YIELD        = 1 << 15   # 43b ceiling scaled down under hard driver acceleration
SF_BOOST_SUPPRESSED   = 1 << 16   # error boost held off (grip / BSM caution / anchor transient)
SF_BLIND_CAUTION      = 1 << 17   # 33 BSM-gated large-correction softening
SF_CITY_RELEASE       = 1 << 18   # 39a city release recovery
SF_ANCHORED_RECOVERY  = 1 << 19   # 35b anchored recovery
SF_BLINKER_CONCESSION = 1 << 20   # 5d / 37b blinker ceiling
SF_POST_GRIP          = 1 << 21   # 29 post-grip tapers
SF_VM_REJECT          = 1 << 22   # 5e persistent VM rejection
SF_REVERSE            = 1 << 23   # post-reverse passive
SF_CAM_FAULT          = 1 << 24   # camera stale / LFA fault passive
SF_WHEEL_OUTRUN       = 1 << 25   # 38-3 wheel-outrun passive
SF_TX_REJECTED        = 1 << 26   # panda rejected the previous LKAS_ALT echo
SF_TX_SATURATED       = 1 << 27   # 38 TX governor held the wire behind the request
SF_HOD_TOUCH          = 1 << 28   # Phase 51: brief light touch exempted from the yield (HOD-silencing touch)
SF_HAND_GAP           = 1 << 29   # Phase 58: hand-on gap cap bound the request this frame
SF_MDPS_COMP          = 1 << 30   # (logs before Phase 89 only) Phase 59 MDPS inverse-model compensator shaping the request
SF_ENTRY_BOOST        = 1 << 31   # (logs before Phase 89 only) Phase 63b corner-entry boost / Phase 69b corner-exit lead

# Phase 145 (values.py P138_SHADOW): what CarController.update() and the sunnypilot mixins (MADS, lead data, longitudinal,
# ESCC, ICBM) set before create_canfd_msgs - inputs only; the pre-138 clone takes them from the controller every frame
_P138_SYNC = frozenset((
  'frame', '_cc_sp', 'apply_torque_last', 'angle_limit_counter',
  'cancel_counter', 'last_button_frame',
  'mads', 'lat_disengage_blink', 'lat_disengage_init', 'prev_lat_active', 'lkas_icon', 'lfa_icon', 'main_cruise_enabled',
  'lead_one', 'lead_two', 'lead_distance', 'lead_rel_speed', 'lead_visible', '_lead_on_counter', '_lead_off_counter',
  'gap_counter', 'object_gap',
  'tuning', 'car_config', 'long_control_state_last', 'stopping', 'stopping_count', 'accel_cmd', 'desired_accel',
  'actual_accel', 'accel_last', 'jerk_upper', 'jerk_lower', 'comfort_band_upper', 'comfort_band_lower',
  'ESCC', 'car_state', 'escc_aeb_dec_cmd', 'escc_aeb_dec_cmd_act', 'escc_aeb_warning', 'escc_cmd_act', 'use_escc',
  'CC_SP', 'ICBM', 'button_frame',
))
_P145_OWN = frozenset(('p145_kind', 'p138_shadow', 'p138_v', 'p138_diff', 'p138_frames', 'p138_stepped', 'p138_cap',
                       'p138_bound', 'dry_shadow', 'dry_stepped', 'dry_tail', 'p145_failed', 'p145_failures'))
# Phase 264: the let-go lift's own state. A clone runs without the lift, so it never holds these values
_P264_LGL = frozenset(('lgl_on', 'lgl_done', 'lgl_open', 'lgl_win', 'lgl_go', 'lgl_did', 'lgl_force', 'lgl_turn', 'lgl_bl_age', 'lgl_run',
                       'lgl_wheel', 'lgl_drop', 'lgl_save', 'lgl_keep', 'lgl_req', 'lgl_yield', 'lgl_fall', 'lgl_from', 'lgl_lead', 'lgl_aim', 'lgl_calm', 'lgl_plain',
                       'lgl_away'))
# Phase 325: the state of the first stage of the same let-go window, on the message (values.py LETGO_HOLD_FIRST; before
# Phase 319's step: nothing of the chain reads it, a clone never runs it). Not in __init__: it exists only while the stage runs.
_P325_LGH = frozenset(('lgh_c', 'lgh_b_c', 'lgh_gain', 'lgh_force', 'lgh_end', 'lgh_in'))
# the rain weight's residual (tau 10 s, never exactly 0) and the rates blended by it
# Phase 148: the hold-climb freeze's own state and the message gain it lowered. A clone never runs the freeze (it is the
# path without it), so the convergence check skips these (as before Phase 148, which had none of them, except
# aci_gain_wire: hcf_pre, the gain before the freeze, is compared in its place below; rain_lim_rate is set afresh every
# frame).
_P148_HCF = frozenset(('hcf_run', 'hcf_on', 'hcf_frames', 'hcf_cap', 'hcf_bound', 'aci_gain_wire', 'rain_lim_rate',
                       'hcf_ret', 'hcf_flat',    # (Phase 150: hcf_ret; Phase 152: hcf_flat)
                       'hcf_low', 'hcf_floor', 'hcf_since', 'hcf_rg', 'hcf_sgn', 'hcf_regrab'))   # (Phase 154)
# Phase 155: the MDPS zero-offset wire shift's own state (a post-step on the message only; review r1: nothing upstream
# reads it, so a clone - which never runs the shift - needs none of it).
_P155_MZC = frozenset(('mzc_bus_c', 'mzc_bus_last_c', 'mzc_quiet', 'mzc_step_age', 'mzc_gain_cap',
                       'mzc_active', 'mzc_hand', 'mzc_lag', 'mzc_resync', 'mzc_gain_sent', 'mzc_tq_run'))
# Phase 162: the trend catch-up's own state (the trend detector reads the band output only and nothing reads it back;
# the step is a post-step on the message only). A clone never runs either, so the convergence check skips them (with the
# kill they never change).
_P162_CC = frozenset(('cmd_lead', 'cmd_trend_dir', 'cmd_trend_deg', 'cmd_trend_frames', 'cmd_lead_quiet', 'cmd_trend_w',
                      'cc_qw', 'cc_wire_last_c', 'cc_q', 'cc_bus_last_c', 'cc_gain_cap', 'cc_hold', 'cc_active', 'cc_lag'))
# Phase 172: the last bus step's own state (values.py TX_ENVELOPE_PASSIVE; after the shift, so a clone never runs it).
_P172_TXL = frozenset(('txl_passive', 'txl_ref_c', 'txl_meas_c', 'txl_v_blk', 'txl_v_prev', 'txl_v_n', 'txl_v_last'))
# Phase 182: the pre-turn removal's own state (values.py CORNER_PRETURN_OFF_WIRE; the last step on the message, after
# Phase 172: nothing in the chain reads it, a clone never runs it).
_P182_PTO = frozenset(('pto_c', 'pto_bus_last_c', 'pto_b_last_c', 'pto_b0_last_c', 'pto_gain_cap', 'pto_lag', 'pto_in',
                       'pto_wire_off'))
# Phase 183: the avoidance add's own state (values.py LANE_AVOID_RELEASE_OFF_WIRE; a post-step on the message only, after
# Phase 176's lift and before Phase 172's step; nothing upstream reads it, a clone never runs it).
_P183_LA = frozenset(('la_q', 'la_bus_last_c', 'la_w', 'la_quiet', 'la_light_run', 'la_soft_run', 'la_gain_cap', 'la_active',
                      'la_lag', 'la_why'))
# Phase 221: the state of the step that takes the lane share off while the model avoids (the last step on the message; nothing
# reads it but the telemetry, a clone never runs it). Not in __init__: the attributes exist only while a shift or a cut is there.
_P221_AF = frozenset(('af_c', 'af_b_c', 'af_cap'))
# Phase 263: the state of the step that keeps the hand-lane gap on the bus angle itself (values.py HAND_LANE_GAP_ON_WIRE /
# HAND_LANE_GAP_RELIEF; after Phase 221's, the last step on the message; nothing of the chain reads it, a clone never runs
# it). Not in __init__: the attributes exist only while there is a gap, a shift, a cut or a blinker, so with the kill none does.
_P263_HLG = frozenset(('hlg_c', 'hlg_b_c', 'hlg_cap', 'hlg_tq', 'hlg_open', 'hlg_run', 'hlg_blink'))
# Phase 319: the state of the step that lowers the message gain at a sudden grab (values.py GRAB_GAIN_FALL; the last step on
# the message: nothing reads it, a clone never runs it). Not in __init__: the attributes exist only while there is a torque
# run, a cap or a blinker within its wait, so with the kill none does.
_P319_GGF = frozenset(('ggf_side', 'ggf_run', 'ggf_last', 'ggf_blink', 'ggf_cap', 'ggf_hand', 'ggf_floor', 'ggf_wait', 'ggf_low', 'ggf_ret',
                       'ggf_turn', 'ggf_keep', 'ggf_kside', 'ggf_idle', 'ggf_klow', 'ggf_kwait', 'ggf_kret'))   # (the last six: Phase 330)
_P330_KEEP = frozenset(('ggf_keep', 'ggf_kside', 'ggf_idle', 'ggf_klow', 'ggf_kwait', 'ggf_kret'))   # (_grab_gain_keep's part of it)
# Phase 201: the held lead of the avoidance add (values.py POST_STEP_BEYOND_RISE_FRAMES). Not set in __init__: the
# attributes exist only once the step has run with POST_STEP_BEYOND_LIMIT on (the kill writes nothing); a clone never runs it.
_P201_LA = frozenset(('la_ahead', 'la_ahead_run'))
# Phase 184: the climb-back lift's own state (values.py POST_STEP_CUT_RISE; after the post-steps, a clone never runs it).
_P184_PCR = frozenset(('pcr_last', 'pcr_lifted', 'pcr_quiet'))
# Phase 204: the count-form instance of the hold-climb freeze (values.py HOLD_CLIMB_COUNTS): its registers, the gain it
# sent last, its cap and the telemetry bit. Nothing in the chain reads them (the cap is the last min on the message
# gain); a clone never runs the freeze, so the convergence check skips them (with the kill they never change).
_P204_HCC = frozenset(('hcc_st', 'hcc_last', 'hcc_cap', 'hcc_bound'))
# the registers of one freeze instance in the order of hcc_st, at rest (hcf_run, hcf_on, hcf_frames, hcf_cap, hcf_ret,
# hcf_flat, hcf_low, hcf_floor, hcf_since, hcf_rg, hcf_sgn, hcf_regrab)
_HCC_REST = (0, False, 0, None, 0, None, 0, None, 0, None, 0.0, False)
# Phase 205: the gain telemetry (log only, written at the end of the controller's own step; a clone never writes it).
_P205_LOG = frozenset(('gain_log',))
# Phase 207 (log only, values.py AFTERMATH_CUT_LOG): an aftermath cap holds the gain down this frame (nothing reads it,
# a clone never writes it). Not in __init__: the control step sets it, so with the kill the controller has none.
_P207_LOG = frozenset(('acr_low',))
# Phase 213: the hard-frames-only step's own state (values.py MDPS_ZERO_CUT_HARD_ONLY; after the Phase 184 lift, a clone
# never runs it). Not in __init__: only the step writes them, so with the kill the controller has none.
_P213_ZCH = frozenset(('mzc_hard_lim', 'mzc_hard_lift'))
# Phase 214 (log only, values.py HAND_CONF_LOG): the hand confidence's own registers and its packed record (nothing reads
# them, a clone never writes them). Not in __init__: the control step sets it, so with the kill the controller has none.
_P214_LOG = frozenset(('hand_log',))
# Phase 203: the pull-away cut's own state (values.py PULL_AWAY_CUT; the last step on the message gain, nothing reads it,
# a clone never runs it). Not in __init__: the step sets it on its first frame, so with the kill the controller has none.
_P203_PAC = frozenset(('pac_age', 'pac_hand', 'pac_cap', 'pac_cut'))
# Phase 217: the press floor's own state (values.py PRESS_FLOOR; the last step on the message, nothing of the chain reads
# it, a clone never runs it). Not in __init__: the step sets it on its first frame, so with the kill the controller has none.
_P217_PF = frozenset(('pf_age', 'pf_blink', 'pf_last_c', 'pf_base_c', 'pf_gain', 'pf_hold', 'pf_cap', 'pf_on'))
_P145_RAIN_W = frozenset(('rain_w', 'ant_rate_cap', 'climb_cap', 'mh_rate', 'climb_floor', 'fr_gain_rate'))
# Phase 151 (values.py RAIN_POSTFILTER): the output stages only the controller runs (a Phase 145 clone is the path without
# them - the normal path): the rain wire filter's chain of the angle really sent and the Phase 133 limit's own state. No
# phase machine reads them; the convergence check skips them while RAIN_POSTFILTER (with the kill nothing changes).
_P151_POST = frozenset(('rpf_f', 'rpf_on', 'rpf_sent', 'rpf_diff', 'rpf_fb', 'rpf_hold_bound', 'rpf_tx_hist', 'slip_hold',
                        'rain_lim_last', 'rain_lim_on', 'hcf_norm_last', 'rpf_gcap', 'rpf_hcf_r',
                        'rpf_hcf_flat', 'rpf_hcf_ret', 'rpf_hcf_floor', 'rpf_hcf_rg'))
_P138_DORMANT = frozenset(('fr_angle', 'fr_rate', 'fr_gain', 'fr_frames', 'fr_after_gain', 'fr_after_wire', 'fr_restarts', 'mh_gain'))
# objects (not plain values or containers) a Phase 145 clone shares with the controller: constants and inputs, only read
# inside create_canfd_msgs (the packer is not shared: _p145_own_packer). test_phase145 fails on any other shared object.
_P145_SHARED = frozenset(('CP', 'CP_SP', 'CAN', 'VM', 'BASELINE_VM', 'params', 'ESCC', '_cc_sp', 'car_config', 'tuning'))


# Phase 145 telemetry (card.py -> carStateSP.steerGuardFlags, CarController.guard_flags): the Phase 145 clones and guard
GF_BOUND      = 1 << 0   # a clone bound the sent wire or gain this frame (p138_bound)
GF_P138       = 1 << 1   # the pre-138 clone is running (values.py P138_SHADOW)
GF_DRY        = 1 << 2   # the dry clone is running (values.py RAIN_DRY_SHADOW)
GF_FAILED     = 1 << 3   # a clone's run failed this frame and it was dropped (no cap from it; p145_failures counts them)
GF_HOLD_FREEZE = 1 << 4  # Phase 148: the hold-climb freeze lowered the message gain this frame (values.py HOLD_CLIMB_FREEZE)
GF_RAIN_SLEW  = 1 << 5   # Phase 151: the rain output stage sent a wire other than the normal one (slew / panda window)
GF_SLIP_HOLD  = 1 << 6   # Phase 151: the slip hold stopped outward wire motion this frame (CarControlSP.slipHoldSide)
GF_RAIN_GAIN  = 1 << 7   # Phase 151: the Phase 133 rain gain limit bound this frame (reported only with RAIN_POSTFILTER)
# Phase 155 review r2: the wire shift's own telemetry (card.py -> carStateSP.mdpsZeroFlags, CarController.mdps_zero_flags),
# kept out of steerGuardFlags (Phase 151 uses its bits 5-7).
MZF_ACTIVE    = 1 << 0   # Phase 155: the bus angle carries an MDPS zero-offset shift this frame (values.py MDPS_ZERO_COMP)
MZF_HAND      = 1 << 1   # Phase 155: a hand cut the shift back toward the wheel, or lowered the message gain, this frame
#                          (Phase 162: also when the trend catch-up step lowered the message gain under a hand; Phase 182:
#                          also when the pre-turn removal lowered it: a window-bound hand frame and its climb back)
MZF_PRETURN   = 1 << 2   # Phase 182: the last step moved the bus angle this frame (the corner pre-turn add taken off it)
MZF_AVOID     = 1 << 3   # Phase 183: the bus angle carries the avoidance release's withheld share this frame
MZF_PULL      = 1 << 4   # Phase 203 (log only): the pull-away cut lowered the message gain this frame (to 0, or its climb back)
MZF_AFTER     = 1 << 5   # Phase 207 (log only, values.py AFTERMATH_CUT_LOG): an aftermath cap (Phase 121 / 140 / 124) holds the
#                          gain down this frame: its cut to 0 on a strict hand frame inside the window, or its climb back
# Phase 198 (log only; card.py -> carStateSP.laneShareBusFlags, CarController.la_why): why the lane share on the bus
# (la_q) is not the one requested this frame
LSB_HELD      = 1 << 0   # a held hand (the weight falls / is 0)
LSB_HARD      = 1 << 1   # a hard hand frame (the hand range)
LSB_GATED     = 1 << 2   # blinker / lane-change hold / rain / LFA band, or a rejected echo (weight 0)
LSB_WHEEL     = 1 << 3   # where the add is to go is outside of the range against the wheel (hand range, or AHEAD without one)
LSB_WINDOW    = 1 << 4   # the panda window held it back
LSB_FADE      = 1 << 5   # the weight is below 1 without a gate: fading out, the quiet time after a hand, fading back in
LSB_RATE      = 1 << 6   # held back by the step limit / play / slow fall
# Phase 205 (log only; card.py -> carStateSP.gainStage* / gainCauseFlags, CarController.gain_log): the message gain at
# four places of the chain and which law holds it down this frame, so a gain cut can be read from the log. Written at the
# end of the step, read by nothing here. GC_LAST_*: the last step (the pre-turn removal, which also judges the lane
# share's hand frame) lowered the gain, and how the angle sent stands to the message before both angle steps (one bit per
# wheel sensor, so two of them can be set):
GC_LAST_ACROSS = 1 << 0   # on the other side of a wheel sensor's value than that message (by half a 0.1 deg count or more)
GC_LAST_COUNT  = 1 << 1   # on a sensor's own count and read as across it (the float of count x 0.1; only without POST_STEP_ON_WHEEL)
GC_LAST_RATIO  = 1 << 2   # farther from a sensor's value than that message: the force ratio
GC_SHARE       = 1 << 3   # the lane share could not get into its hand range (the cut is the share's), or its own climb back
GC_P107        = 1 << 4   # the Phase 107 / 120 force ratio on the wire shift, or its climb back (wire_gain_cap)
GC_ZERO        = 1 << 5   # the zero-offset step's cut or its climb back (mzc_gain_cap)
GC_CATCHUP     = 1 << 6   # the trend catch-up step's cut or its climb back (cc_lag)
GC_FR_AFTER    = 1 << 7   # the aftermath of a fast-return lead that ended early (fr_after: its gain ramp)
GC_LIFT        = 1 << 8   # the Phase 184 lift raised the message gain this frame (pcr_lifted), or Phase 213's (mzc_hard_lift)
GC_LAST_LOW    = 1 << 9   # the last step holds the gain down this frame: a cut (one of bits 0-2) or its climb back (none of them)
# ... and the hand-back states that carStateSP.steerFlags / steerGuardFlags do not carry (those have: wheel-outrun passive
# SF_WHEEL_OUTRUN, the request anchored on the wheel SF_HEAVY_GRIP_ANCHOR and its hold SF_ANCHOR_HOLD, the freeze lowering
# the gain GF_HOLD_FREEZE):
HB_FREEZE_ON   = 1 << 10  # the hold-climb freeze is on (hcf_on), whether or not it lowers the gain this frame
HB_TAPER       = 1 << 11  # the engage taper holds the request at its rate cap this frame (Phase 73b, ENGAGE_TAPER_FRAMES after an
#                           anchor; not on a frame that anchors the request again)
HB_TAPER_TAIL  = 1 << 12  # ... its tail does (Phase 92)
GC_ENVELOPE    = 1 << 13  # Phase 172 sent this frame passive (txl_passive): the gain sent is 0
GC_KEEP        = 1 << 14  # the Phase 176 lift raised the message gain to the kept path's this frame (after the catch-up step)
GC_HOLD_COUNTS = 1 << 15  # Phase 204: the count-form freeze cap lowered the message gain this frame (hcc_bound; values.py
#                           HOLD_CLIMB_COUNTS: the last min, after the two last steps - the gain sent is that cap); never
#                           set with the switch off


# Phase 72 telemetry (card.py -> carStateSP.gatewayFlags): what the vehicle's ADAS controller is doing with our request
GW_VALID      = 1 << 0   # LFAHDA_CLUSTER and ADAS_CMD_35_10ms both received lately
GW_LFA_ON     = 1 << 1   # factory LFA switched on (icon 1 / 2 / 3)
GW_LFA_ACTIVE = 1 << 2   # factory LFA active (icon 2): the controller sends its own request to the MDPS
GW_RELAY      = 1 << 3   # the controller's request equals one of our last transmitted angles (relayed)
GW_SOLO       = 1 << 4   # Phase 72 profile in use (Phase 89: always on this platform; 0 in logs of the pre-72 behaviour)
GW_PULSE      = 1 << 5   # an LFA button pulse is being sent this frame
GW_FOLLOW     = 1 << 6   # 72c bound the request to the wheel band this frame
GW_GAVE_UP    = 1 << 7   # hold-off paused: the car kept switching the factory LFA back on

# Phase 105 (card.py -> carStateSP.handFlags, read by controlsd): a hand on the wheel on the last control step
HF_HAND   = 1 << 0   # press or torque (HF_HOD is separate: controlsd decides whether it counts)
HF_PRESS  = 1 << 1   # EPS pressed flag or driver_pressed
HF_HOD    = 1 << 2   # set by card.py, not here: capacitive HOD 1-4, valid and fresh (Phase 99 CarState HOD state)
HF_TORQUE = 1 << 3   # hold-compensated driver torque >= HAND_ON_NM

# Phase 75i (card.py -> carStateSP.lateralPausedReason): why the request is passive although lateral is on (0 = it is
# not). One cause per frame, in this order of precedence. Telemetry / display only.
PR_NONE         = 0
PR_CAM_STALE    = 1    # camera LKAS_ALT not advancing
PR_LFA_FAULT    = 2    # FAULT_LFA
PR_REVERSE      = 3    # reverse / the crawl after it
PR_PARKING      = 4    # parking-mode latch
PR_ANGLE        = 5    # angle-passive (driver turning)
PR_LOWSPEED_GRIP = 6   # low-speed grip latch
PR_SCENARIO     = 7    # low-speed scenario gate
PR_VM_REJECT    = 8    # request outside the lateral envelope
PR_NOT_GRANTED  = 9    # waiting for the panda's lateral permission
PR_WHEEL_OUTRUN = 10   # wheel moving faster than an active frame may follow
PR_OUTPUT       = 11   # Phase 327: the output check held an active frame back (a value the message cannot carry)


def compute_hold_torque(v_ego, lat_acc):
  """Phase 31 hold-torque model (values.py ACIGAIN_HOLD_*): op's own
  torsion-bar contribution while actively steering, comp(v, la) =
  B(v) + G(v) * S(la). Pure function so the model is unit-testable in
  isolation (review 31b) — the kill switch (BASE_V/LAGAIN_V all-zero) and
  the cap headroom are pinned in phase_tests/test_driver_domain.py."""
  base = float(_interp(v_ego, CarControllerParams.ACIGAIN_HOLD_BASE_SPEEDS_MS,
                         CarControllerParams.ACIGAIN_HOLD_BASE_V))
  gain = float(_interp(v_ego, CarControllerParams.ACIGAIN_HOLD_BASE_SPEEDS_MS,
                         CarControllerParams.ACIGAIN_HOLD_LAGAIN_V))
  shape = float(_interp(lat_acc, CarControllerParams.ACIGAIN_HOLD_LA_BP,
                          CarControllerParams.ACIGAIN_HOLD_LA_S))
  return min(base + gain * shape, CarControllerParams.ACIGAIN_HOLD_MAX_NM)


def compute_torque_reduction_gain(steering_torque, v_ego_kph, lat_active, last_gain, steering_error, blinker_on=False,
                                  grip_start=30.0, grip_full=140.0, grip_floor=0.15, suppress_error_boost=False,
                                  post_grip=False, rate_dn_floor=0.0, anchored_recovery=False, curve_deg=0.0, rate_up_cap=0.04,
                                  city_release=False, ceiling_scale=1.0, lowspeed_raise=False, firm=0.0):
  # Phase 22: the yield input is now DRIVER torque (caller subtracts the
  # op holding-torque baseline — see the call site). Parked-car measurement
  # proved the long-assumed "+90..180 Nm sensor offset" was actually the
  # MDPS's own holding effort read back through the torsion bar (parked
  # |tq| p99 = 3 Nm), so the raw-torque curve was self-yielding in curves
  # (hold p50 223 Nm ate 40-60% of authority hands-off). Driver-domain
  # breakpoints 30->140 (hands-off) / values.py 110 (pressed) are replay-
  # calibrated to keep 21b's felt resist on GENUINE driver input (+/-0%)
  # while restoring 100% hands-off curve authority (was 56%).
  # Kill: restore 90/300/0.15 here, 220 in values, and ACIGAIN_HOLD_BASE_V/
  # LAGAIN_V all-zero — all together (the domains are coupled).
  # Reference sunnypilot 17-line ACIGain shape (Phase 1 commit 54ab570),
  # augmented across Phase 5 and Phase 6 by stateless hooks that each
  # take a single per-frame signal as input:
  #   - Phase 5c (B3) — rate_up drift-recovery boost on |steering_error|.
  #   - Phase 5d (A2) — blinker ceiling cap to yield during lane changes.
  #   - Phase 6a (N6a) — torque interp [100, 350] aligned with the
  #                       100 Nm deadzone (was [140, 420]).
  #   - Phase 6c-2 (N7b commit b6e5842) — torque-aware suppression of
  #                       the error_mult boost so grip-induced error
  #                       does not amplify the ceiling against the driver.
  if lat_active:
    # Phase 6h-4: lower the hands-off MDPS authority ceiling toward the stock
    # operating point. Stage 0 (1.24M frames): the factory camera ALWAYS runs
    # ACIGain == 0 — low authority is this MDPS's normal regime ("3-10x more
    # accurate" claim retired as tautological, but the gain==0 operating point
    # stands). Lower stiffness = less command-dither/road-texture transmission.
    # Combined-build decision (X3): deployed at the HALF-STEP rung because this
    # build also changes command shaping (6h-1/2) and a tracking regression
    # could not be attributed at the full step. Ladder:
    # [0.4,0.62,0.85,1.0] (pre / kill switch) -> [0.32,0.5,0.75,0.95] (this) ->
    # [0.25,0.35,0.65,0.9] (full step, only after the W4 on-road gate passes).
    # Phase 19a: low-speed ceiling lowered to the 6h-4 ladder's full-step
    # LOW-END ([0.32,0.5] -> [0.25,0.40]); Phase 24a: one more step to
    # [0.18, 0.30] — 0x3c-0x3d residual low-speed shake sits in 20-30 km/h
    # windows where the COMMAND is quiet (|cmd|<4°, cmdRMS~0.1) but the wheel
    # shakes above TX: road-MDPS interaction amplified by hold authority, so
    # transmission scales with this ceiling. Doubles as the requested softer
    # low-speed hold. The 40/120 km/h points stay: highway authority carries
    # the tracking/trim work. Kill: [0.25,0.40,...] (24a) / [0.32,0.5,...] (19a).
    # Phase 32 (0x4a-0x4b): low-speed 0.8-2.5 Hz shake returned (+47% p50)
    # after the Phase 31 phantom-yield removal. Review-corrected mechanism
    # accounting: mean low-speed authority rose only +10% (0.251 -> 0.275;
    # at-ceiling fraction 52 -> 67%), transmission wheel/TX +17%, source
    # churn ~unchanged — which explains roughly HALF the RMS rise; the
    # remainder is an OPEN item (see values.py CMD_HYSTERESIS note). The
    # Phase 33b (0x4f/0x50): the reserve ceiling step was deployed and then
    # ROLLED BACK by its own kill criterion. Measured on-road: shake effect
    # ZERO (p50 0.302 -> 0.308) while low-speed curve-following collapsed
    # 0.73 -> 0.41 wheel/plan — the pre-agreed tracking-degradation trigger.
    # The zero shake effect closed the residual-shake investigation
    # (review-measured, CLOSED not open): the 0.30-vs-0.242 aggregate gap
    # vs the 29b baseline is a COMPOSITION ARTIFACT — shake per unit of
    # wheel motion is IDENTICAL across builds (0.346 vs 0.346, matched
    # plan-band), and the baseline's advantage exists only while its
    # dead-quiet windows (phantom deep-yield had op effectively off,
    # driver_tq>140 on 17.6% of low-speed frames) are included: gate the
    # windows on wheelStd>=0.4 and the gap INVERTS (base 0.352 vs 0.328).
    # Lesson: the aggregate quiet-window shake metric cannot distinguish
    # "less shake" from "less steering" — normalize by motion before it
    # drives another change. 24a ladder restored:
    base_ceiling = _interp(v_ego_kph, [0, 20, 40, 120], [0.18, 0.30, 0.75, 0.95])
    # Phase 36: continuous curve-conditional raise at low speed (see
    # values.py ACIGAIN_CURVE_*). curve_deg is the caller's fast-rise /
    # slow-fall EMA of |commanded angle|; w ramps 0 -> 1 over 3 -> 12 deg,
    # no threshold.
    curve_ceiling = _interp(v_ego_kph, CarControllerParams.ACIGAIN_CURVE_CEILING_SPEEDS_KPH,
                              CarControllerParams.ACIGAIN_CURVE_CEILING_V)
    curve_w = _interp(curve_deg, CarControllerParams.ACIGAIN_CURVE_RAMP_DEG, [0.0, 1.0])
    base_ceiling = base_ceiling + curve_w * (curve_ceiling - base_ceiling)
    # Error-based boost reduction gain: at 0 kph, ignore errors under 1.25°.
    error_start = _interp(v_ego_kph, [0, 20, 40, 120], [1.25, 0.5, 0.3, 0.2])
    error_mult_raw = _interp(abs(steering_error), [error_start, error_start*2], [1.0, 2])
    if firm > 0.0:   # Phase 107c: a corner ahead pre-arms the hands-off boost (at most its own 2x)
      error_mult_raw = max(error_mult_raw, 1.0 + min(firm, 1.0))
    # Phase 19b: the drift-recovery boost is a low-speed noise AMPLIFIER —
    # creep-band command oscillation opens |steering_error| past error_start
    # (measured firing 43-53% of hands-off low-speed time on 0x36-0x37), so
    # the boost doubled MDPS authority exactly when the command was noisiest.
    # Gate it out below 15 km/h, full strength again from 25 km/h; highway
    # drift recovery (its actual purpose) is untouched.
    # Kill switch: [0.0, 0.0] speeds -> boost always full.
    boost_speed_gate = _interp(v_ego_kph, [15.0, 25.0], [0.0, 1.0])
    error_mult_raw = 1.0 + (error_mult_raw - 1.0) * boost_speed_gate
    # Phase 6c-2 N7b: the error_mult boost was designed to recover op
    # tracking when hands-off drift opens steering_error (i.e. ACIGain
    # ceiling 1→2x to push MDPS harder back onto the desired angle).
    # Under driver grip, the driver is the source of the error — boosting
    # MDPS then fights the driver. Drivelog 0000001f (Phase 6a build,
    # 71.5k urban frames in rain) measured sustained 200+ Nm grip with
    # mean dynamic_ceiling=1.0 (saturated) while the driver was actively
    # turning the wheel. Linearly suppress the boost from full at the
    # 100 Nm deadzone to zero at the 180 Nm low-v full-override point;
    # above 180 Nm there is no boost at all. The base_ceiling × 1 line
    # remains, so light-grip / hands-off recovery is unchanged.
    torque_suppress = _interp(abs(steering_torque), [30, 110], [1.0, 0.0])  # Phase 22: driver-domain
    # Phase 9: in yield-by-authority mode the command no longer tracks the wheel,
    # so steering_error reflects the driver's own divergence during grip; boosting
    # MDPS back to op's angle would then FIGHT the driver. The caller sets
    # suppress_error_boost on real grip (debounced steeringPressed) to disable the
    # boost — hands-off drift recovery (the boost's purpose) is kept because the
    # caller leaves it enabled whenever the driver is not pressing.
    # Phase 29: taper the boost away at delivery-scale errors, but ONLY in
    # the post-grip regime (caller passes post_grip = anchor_recent > 0).
    # Review-measured hands-off drift |apply-wheel| is NOT small — p50 2.22 /
    # p75 3.83 / p90 6.87° (dominated by the sustained-curve MDPS delivery
    # deficit) — so a magnitude-only taper killed the boost on 42.5% of
    # hands-off >=25 km/h frames, regressing exactly the curve-authority
    # work of Phases 12a/22/23/25. Grip-evidence gating (recent pressed
    # anchor OR armed episode memory) cuts the taper exposure to 24.3%
    # (anchor-only would be 10.3% but misses the sub-anchor 150-300 Nm
    # release class) while preserving the field-event catch (t=3.05
    # release had anchor_recent = 103).
    big_err_taper = _interp(abs(steering_error), [2.5, 4.0], [1.0, 0.0]) if post_grip else 1.0
    error_mult = 1.0 if suppress_error_boost else (1.0 + (error_mult_raw - 1.0) * torque_suppress * big_err_taper)
    dynamic_ceiling = min(1.0, base_ceiling * error_mult)
    # Phase 75h: low-speed hands-off ceiling at least the raised rungs (solo; values.py ACIGAIN_LOWSPEED_RAISE_*). A floor
    # under the ceiling, not a new base: the error boost is not multiplied up, and the blinker ceiling below stays as is.
    if lowspeed_raise and not blinker_on:
      dynamic_ceiling = max(dynamic_ceiling, min(1.0, float(_interp(v_ego_kph, CarControllerParams.ACIGAIN_LOWSPEED_RAISE_SPEEDS_KPH,
                                                                    CarControllerParams.ACIGAIN_LOWSPEED_RAISE_V))))
    dynamic_ceiling *= ceiling_scale   # Phase 43b: accel yield (1.0 = off)
    # Phase 5d A2 (commit 4a4d29b): when the driver signals intent with
    # the blinker, force the MDPS ceiling down so a light-grip lane
    # change does not have to fight op torque. 0.45 mirrors the
    # sunnypilot 18d75ca 4-level descent at the moderate point of the
    # original curve. Combined with the Phase 5b (B2) blinker driver-
    # torque deadzone shift (70/130/220), this gives both command-side
    # (B1 blend on lowered override) and authority-side yield.
    if blinker_on:
      # Phase 10b: lowered from 0.45 -> 0.28. ccnc-drivelog 0x07-0x0a measured the
      # driver applying ~2.4x torque during blinker lane changes; holding 45% MDPS
      # authority made them fight op.
      # Phase 10c review: 10b's flat 0.28 also stripped authority when the blinker
      # was on but the driver was NOT pressing (signaled lane-keep / model-initiated
      # lane change), leaving only 28% MDPS follow-through with nobody at the wheel.
      # Gate the drop on driver torque instead: hands-off keeps the pre-10b 0.45,
      # and the ceiling tapers to 0.28 as real force comes in, so the yield the
      # 10b data asked for still happens exactly when the driver acts.
      # Phase 12c: the 10c breakpoints ([45, 100] — the blinker deadzone/override
      # band) sit below the +90..180 Nm column-torque offset, so hands-off already
      # measured >=100 Nm and the intended 0.45 never applied (0x10-0x28: hands-off
      # blinker gain p50 = 0.260). Taper over the offset-clearing band instead —
      # see ACIGAIN_BLINKER_GATE_* in values.py for the sim numbers.
      # Kill switches: [0.45, 0.45] = pre-10b flat; [0.28, 0.28] = 10b flat.
      ceiling_blinker = float(_interp(
        abs(steering_torque),
        [CarControllerParams.ACIGAIN_BLINKER_GATE_START_NM,
         CarControllerParams.ACIGAIN_BLINKER_GATE_FULL_NM],
        [0.45, 0.28]))
      dynamic_ceiling = min(dynamic_ceiling, ceiling_blinker)
    # Phase 9: authority reduction band is parameterized. Under real grip the
    # caller passes [100,260]->[ceiling,0.10] so authority drops harder to absorb
    # the removed command-blend's yield; hands-off keeps the legacy band
    # [100,350]->[ceiling,0.19].
    target = _interp(abs(steering_torque), [grip_start, grip_full], [dynamic_ceiling, grip_floor])
  else:
    target = 0.0
  delta = target - last_gain
  rate_dn = _interp(abs(steering_torque), [0, 300, 700], [0.004, 0.01, 0.04])
  # Phase 35a: at speed a real push must drop authority promptly — the
  # caller passes a speed-scheduled floor (0.03/frame from 60 km/h), already
  # gated on real grip evidence (driver_pressed OR driver_tq >= GATE_NM 160),
  # so a resting hand keeps the slow curve (verification round: a gate at the
  # arm level 100 ratcheted hands-off authority down 8%).
  if rate_dn_floor > 0.0:
    rate_dn = max(rate_dn, rate_dn_floor)
  # Phase 42b: a real shove empties authority within ~0.1 s (see values.py ACIGAIN_SHOVE_*)
  if CarControllerParams.ACIGAIN_SHOVE_RATE_DN > 0.0 and abs(steering_torque) >= CarControllerParams.ACIGAIN_SHOVE_NM:
    rate_dn = max(rate_dn, CarControllerParams.ACIGAIN_SHOVE_RATE_DN)
  # Phase 5c B3 (commit 41a16ad): when |steering_error| > 0.5°, climb up
  # to 10× faster so ACIGain recovers from a brief grip event within
  # ~250 ms instead of 2.5 s. Below 0.5° rate_up matches the sunnypilot
  # reference 0.004 — no behaviour change on the steady-state path. The
  # 0.04 cap matches the legacy err_boost shape verified against
  # drivelog 0000001f (drift event ACIGain mean 0.977 with the boost
  # vs 0.583 with only the reference rate_up).
  # Phase 29 (scenario-sweep finding): non-monotonic — the 10x
  # fast recovery is for DRIFT-scale errors (0.5-2.5°); at delivery-scale
  # errors (2.5°+ = a stored driver-made divergence being released, or a
  # road kick) recovering authority fast slams the wheel toward the stale
  # command. Back off to sub-reference rate there: converge first (wheel
  # glides to the command at low authority), then recover.
  # Phase 29: in the post-grip regime only (anchor_recent > 0), fast
  # recovery is confined below the leash boundary (2.0°) — beyond it the
  # rate drops to the reference 0.004, exactly one gain quantum, NOT lower
  # (sub-quantum rates round away against the 0.004 quantizer and freeze
  # the gain outright — a re-engagement deadlock). Outside the post-grip
  # regime the legacy drift-recovery shape is kept unchanged: hands-off
  # |apply-wheel| sits at p50 2.22° (deficit curves), so a magnitude-only
  # taper cut the mean hands-off recovery rate to 28% of legacy — rejected
  # in review.
  if post_grip:
    # Phase 35b: when apply was recently pinned to the wheel (anchor /
    # one-shot) the >2 deg region is a fresh, VM-rate-limited chase of the
    # live plan, not a stale command — recover 3x faster there (see
    # values.py ANCHORED_RECOVERY_*; Hannam bridge handover case).
    # Phase 39a: at city speed with the hands really off (caller: v <= CITY_RELEASE_SPEED_KPH,
    # driver_tq < CITY_RELEASE_HANDS_OFF_NM, no real grip) the tail recovers at CITY_RELEASE_RATE_UP
    # so the wheel follows the plan within ~0.8 s of a release instead of 2.5 s (see values.py).
    if anchored_recovery:
      tail = CarControllerParams.ANCHORED_RECOVERY_RATE_UP
    elif city_release:
      tail = CarControllerParams.CITY_RELEASE_RATE_UP
    else:
      tail = 0.004
    rate_up = float(_interp(abs(steering_error), [0.5, 1.5, 2.0], [0.004, 0.04, tail]))
  else:
    rate_up = float(_interp(abs(steering_error), [0.5, 1.5], [0.004, 0.04]))
  if firm > 0.0 and lat_active:   # Phase 107c (still under the 37a cap below)
    rate_up = max(rate_up, CarControllerParams.ANT_FIRM_RATE_UP * min(firm, 1.0))
  rate_up = min(rate_up, rate_up_cap)   # Phase 37a: speed/rain-tapered rise cap
  gain = last_gain + max(-rate_dn, min(rate_up, delta))
  return round(gain / 0.004) * 0.004


def _aci_gain_path_step(st, kw, tq, v_kph, lat, err, floor_pre, floor, press_fast, release, hold0, ant_active, firm, add):
  """Phase 176: one frame of the ACI gain path of create_canfd_msgs (Phase 97 reference and release, the unrelayed hold
  at 0, the Phase 107c shadow and its min) on its own state st = (gain, Phase 97 reference, 107c shadow, 107c shadow
  reference) with the gain keywords kw. Returns the new state."""
  last, ref, sl, sr = st
  q = 0.004
  if press_fast:
    ref = compute_torque_reduction_gain(tq, v_kph, lat, ref, err, rate_dn_floor=floor_pre, **kw)
  g = compute_torque_reduction_gain(tq, v_kph, lat, last, err, rate_dn_floor=floor, **kw)
  if press_fast and release and g < ref:
    g = min(ref, max(g, math.floor((last + kw['rate_up_cap']) / q + 1e-6) * q))
  if hold0:
    g, ref = 0.0, 0.0
  if ant_active:
    kw0 = dict(kw, firm=0.0)
    if press_fast:
      sr = compute_torque_reduction_gain(tq, v_kph, lat, sr, err - add, rate_dn_floor=floor_pre, **kw0)
    s = compute_torque_reduction_gain(tq, v_kph, lat, sl, err - add, rate_dn_floor=floor, **kw0)
    if press_fast and release and s < sr:
      s = min(sr, max(s, math.floor((sl + kw['rate_up_cap']) / q + 1e-6) * q))
    if hold0:
      s, sr = 0.0, 0.0
    sl = s
    if not press_fast:
      sr = s
    if firm <= 0.0 and g > s:
      g, ref = s, min(ref, sr)
  if not press_fast:
    ref = g
  return (g, ref, sl, sr)


def sp_smooth_angle(v_ego_raw: float, apply_angle: float, apply_angle_last: float) -> float:
  """Speed-dependent, slew/maneuver-aware EMA on the commanded steering angle.

  Light smoothing at low speed (alpha 0.3 up to 8.5 m/s, rising to 1.0 at SMOOTHING_ANGLE_MAX_VEGO =
  18 m/s; the caller skips this function at and above that speed). The alpha 0.05 of the first
  version is history (kill values in values.py).

  Phase 6g-1: the speed-alpha alone lagged corner-entry commands (no lead comp),
  so a real bend ran wide before op caught up. Release the EMA as the command gap
  grows past a jitter floor: small |gap| (oscillation) keeps the heavy speed-alpha
  (저속 떨림 absorption), a sustained/large |gap| (real maneuver) passes through.

  Phase 6g-2: cap the released alpha at SMOOTHING_ANGLE_RELEASE_MAX so a command
  overshoot is not slammed to the wheel ("휙").

  Phase 6h-1: the gap-release path is disabled via SMOOTHING_ANGLE_RELEASE_HI_DEG = 1e6
  (constants-only switch), so this is a light linear filter (alpha >= 0.3).

  Phase 91: the low-speed 0.1 deg hold (commands closer than 0.1 deg to the last one were not
  sent below 40 km/h) is gone; every command change that reaches this function goes through the EMA.
  The caller's Phase 12b / 32 backlash band in front of it (CMD_HYSTERESIS_V: 0.50 deg up to 7 m/s,
  0.15 deg from 12 m/s) is unchanged and still absorbs command changes smaller than the band.
  """
  gap = abs(apply_angle - apply_angle_last)
  adjusted_alpha = _interp(v_ego_raw, CarControllerParams.SMOOTHING_ANGLE_VEGO_MATRIX,
                              CarControllerParams.SMOOTHING_ANGLE_ALPHA_MATRIX)
  adjusted_alpha = float(min(float(adjusted_alpha), 1.))
  # Maneuver release: scale alpha up with |gap| between LO and HI degrees, but only
  # up to RELEASE_MAX (6g-2a) so a fast catch-up keeps ~30% damping. If the speed
  # alpha already exceeds RELEASE_MAX (high speed) the release adds nothing.
  release = float(_interp(gap, [CarControllerParams.SMOOTHING_ANGLE_RELEASE_LO_DEG,
                                  CarControllerParams.SMOOTHING_ANGLE_RELEASE_HI_DEG], [0.0, 1.0]))
  headroom = max(CarControllerParams.SMOOTHING_ANGLE_RELEASE_MAX - adjusted_alpha, 0.0)
  adjusted_alpha_limited = adjusted_alpha + headroom * release
  return (apply_angle * adjusted_alpha_limited) + (apply_angle_last * (1 - adjusted_alpha_limited))


def _output_ok(angle, gain, angle_max):
  """Phase 327: can an active LKAS_ALT carry this angle (deg) and gain? Finite, |angle| <= angle_max, 0 <= gain <= 1."""
  try:
    return bool(math.isfinite(angle) and abs(angle) <= angle_max and math.isfinite(gain) and 0.0 <= gain <= 1.0)
  except TypeError:   # not a number at all
    return False


def _after_cap_step(gain_tx, cap, open_, strict_hand):
  """Phase 165: the message-gain cap of the Phase 121 / 140 / 124 aftermath windows (one rule, three states): 0 on a strict
  hand frame while the window is open, back up at the 37a rise cap on the 0.004 grid, dropped once the gain is at or
  below it outside the window. Returns (gain_tx, cap)."""
  if gain_tx is None or not (open_ or cap is not None):
    return gain_tx, cap
  if open_ and strict_hand:
    cap = 0.0
  elif cap is not None:
    cap = min(1.0, math.floor((cap + CarControllerParams.ACIGAIN_RATE_UP_CAP_V[0]) / 0.004 + 1e-6) * 0.004)
  if cap is not None:
    if gain_tx <= cap + 1e-9:
      cap = None if not open_ else cap
    gain_tx = min(gain_tx, cap) if cap is not None else gain_tx
  return gain_tx, cap


def _hand_conf_step(st, tq, strict, gain_sent, sending):
  """Phase 214 (log only, values.py HAND_CONF_LOG): one frame of the hand confidence with memory and of the two gains a
  law driven by it would send. st = [torque low-pass, confidence, memory, quiet frames, hold gain, frame count, record,
  frames since a strict frame, HAND_CONF_HOLD_BLOCKS block maxima of the gain sent] (changed in place); tq = raw column
  torque; strict = EPS press flag, driver_pressed or raw |torque| >= FAST_RETURN_NM; gain_sent = the gain in the
  message; sending = the message is active. The record (one int, read by card.py): confidence x 255, the shadow gain /
  0.004, |low-pass| / 4 Nm (255 = 1020 Nm or more), the hold gain / 0.004 - one byte each from the lowest.
  Shadow gain = min(gain sent, 1 - confidence): never above the gain sent, and equal to it whenever the confidence is
  0, i.e. with no strict frame in the last 1 / HAND_CONF_DECAY_SLOW frames.
  Hold gain = the gain sent on a strict frame; within HAND_CONF_HOLD_AFTER_FRAMES of one max(gain sent, min(level x
  (1 - confidence), last hold gain + HAND_CONF_HOLD_RISE)) with level = the largest gain sent in the last blocks; after
  that back to the gain sent by HAND_CONF_HOLD_RISE a frame (0 on a frame that does not send).
  Reads no controller state, sends nothing."""
  P = CarControllerParams
  ema = st[0] + (tq - st[0]) / P.HAND_CONF_EMA_FRAMES
  if -1e-9 < ema < 1e-9:
    ema = 0.0            # (no tail of tiny floats: a long quiet time leaves exactly the fresh state)
  m = abs(ema)
  ev = min(max((m - P.HAND_CONF_LO_NM) / (P.HAND_CONF_HI_NM - P.HAND_CONF_LO_NM), 0.0), 1.0) if strict else 0.0
  mem = st[2] + ev - st[2] / P.HAND_CONF_MEM_TAU
  if mem < 1e-9:
    mem = 0.0
  quiet = min(st[3] + 1, int(P.HAND_CONF_QUIET_FRAMES)) if m < P.HAND_CONF_QUIET_NM else 0
  dec = P.HAND_CONF_DECAY_FAST + (P.HAND_CONF_DECAY_SLOW - P.HAND_CONF_DECAY_FAST) * min(1.0, mem / P.HAND_CONF_MEM_FULL)
  if quiet >= P.HAND_CONF_QUIET_FRAMES:
    dec = P.HAND_CONF_DECAY_FAST
  conf = max(ev, st[1] - dec)
  sent = gain_sent if (sending and gain_sent is not None and gain_sent == gain_sent) else 0.0
  sent = max(0, min(int(math.floor(sent / 0.004 + 0.5)), 250)) * 0.004   # (on the grid of the Phase 205 stage byte)
  shadow = min(sent, 1.0 - conf)
  nb = int(P.HAND_CONF_HOLD_BLOCKS)
  since = 0 if strict else min(st[7] + 1, int(P.HAND_CONF_HOLD_AFTER_FRAMES) + 1)
  if not sending:
    hold, cnt = 0.0, 0
    st[8:] = [0.0] * nb
  else:
    cnt = st[5] + 1 if st[5] + 1 < nb * P.HAND_CONF_HOLD_BLOCK_FRAMES else 0
    i = 8 + cnt // P.HAND_CONF_HOLD_BLOCK_FRAMES
    st[i] = sent if cnt % P.HAND_CONF_HOLD_BLOCK_FRAMES == 0 else max(st[i], sent)
    if since == 0:
      hold = sent
    elif since <= P.HAND_CONF_HOLD_AFTER_FRAMES:
      hold = max(sent, min(max(st[8:]) * (1.0 - conf), st[4] + P.HAND_CONF_HOLD_RISE))
    else:
      hold = max(sent, st[4] - P.HAND_CONF_HOLD_RISE)
  st[0], st[1], st[2], st[3], st[4], st[5], st[7] = ema, conf, mem, quiet, hold, cnt, since
  st[6] = (max(0, min(int(math.floor(conf * 255.0 + 0.5)), 255))
           | max(0, min(int(math.floor(shadow / 0.004 + 0.5)), 250)) << 8
           | max(0, min(int(math.floor(m / 4.0 + 0.5)), 255)) << 16
           | max(0, min(int(math.floor(hold / 0.004 + 0.5)), 250)) << 24)


def process_hud_alert(enabled, fingerprint, hud_control):
  sys_warning = (hud_control.visualAlert in (VisualAlert.steerRequired, VisualAlert.ldw))

  # initialize to no line visible
  # TODO: this is not accurate for all cars
  sys_state = 1
  if hud_control.leftLaneVisible and hud_control.rightLaneVisible or sys_warning:  # HUD alert only display when LKAS status is active
    sys_state = 3 if enabled or sys_warning else 4
  elif hud_control.leftLaneVisible:
    sys_state = 5
  elif hud_control.rightLaneVisible:
    sys_state = 6

  # initialize to no warnings
  left_lane_warning = 0
  right_lane_warning = 0
  if hud_control.leftLaneDepart:
    left_lane_warning = 1 if fingerprint in (CAR.GENESIS_G90, CAR.GENESIS_G80) else 2
  if hud_control.rightLaneDepart:
    right_lane_warning = 1 if fingerprint in (CAR.GENESIS_G90, CAR.GENESIS_G80) else 2

  return sys_warning, sys_state, left_lane_warning, right_lane_warning


# The steps that shift the bus angle after the wire, by the register that holds the shift (0.1 deg). A new step gets one line
# here; the three lists below are made from it. Columns:
#   sum:   in mdps_zero_bus_deg (the log and the lag learner). hlg_c is not: the report's Phase 263 section has the reason.
#   relay: taken off the gateway's request in _gw_relayed, in the first or the second subtraction (None: not read there).
#   clone: what lets the relay bit differ in the clone comparison: 'moves' = the shift is not 0, 'runs' = the register
#          exists, None = nothing.
# The press floor's lean has no register of its own (pf_last_c - pf_base_c) and is in none of the three.
_BUS_SHIFTS = (
  # register    sum    relay  clone
  ('mzc_bus_c', True,  1,     None),      # Phase 155 (in the sum only while the step is on)
  ('cc_q',      True,  1,     None),      # Phase 162
  ('la_q',      True,  1,     'moves'),   # Phase 183
  ('pto_c',     True,  1,     'moves'),   # Phase 182
  ('af_c',      True,  2,     None),      # Phase 221 (this one and the next two: no attribute while there is none)
  ('hlg_c',     False, 2,     None),      # Phase 263
  ('lgh_c',     True,  2,     'runs'),    # Phase 325
)
_SHIFTS_SUM = tuple(n for n, in_sum, _, _ in _BUS_SHIFTS if in_sum)
_SHIFTS_RELAY = tuple(tuple(n for n, _, part, _ in _BUS_SHIFTS if part == p) for p in (1, 2))
_SHIFTS_CLONE = tuple((n, how) for n, _, _, how in _BUS_SHIFTS if how is not None)


class CarController(CarControllerBase, EsccCarController, LeadDataCarController, LongitudinalController, MadsCarController,
                    IntelligentCruiseButtonManagementInterface):
  # Phase 327 (values.py OUTPUT_CHECK): active frames the output check sent passive this ignition. On the class: no
  # instance holds it until the check fires, its state is the build before's
  oc_faults = 0
  # Phase 264: the same lift from the PRESENT wheel, for both let-go latches below 60 km/h (values.py LETGO_LIFT_*).
  # Defaults on the class: with LETGO_LIFT = False no instance ever holds them, its state is the build before's
  lgl_on = False           # a latch is held but op steers from the wheel (every frame since the lift was a let-go)
  lgl_done = False         # this let-go had its lift and it was taken back: none until the next hand frame
  lgl_open = False         # a lift happened and one of the two latches is still held (keeps the aftermath armed)
  lgl_win = False          # from a lift / a blinker's lead until its aftermath window is over
  lgl_go = False           # the let-go with the lift / the blinker's lead is still running (no hand since)
  lgl_did = False          # ... and had a lift (a blinker alone starts no lead: the same let-go without one has none)
  lgl_force = None         # the last limit on gain x |bus - wheel| while the lift's force limit still binds
  lgl_turn = False         # that limit came from a blinker / lane change
  lgl_bl_age = 10**6       # frames since a blinker / lane change
  lgl_run = 0              # frames in a row the wheel ran away from the request faster than a free wheel
  lgl_wheel = None         # the last wheel angles (LETGO_LIFT_RATE_FRAMES + 1)
  lgl_keep = False         # a blinker during this let-go: its lead / lift runs as without one
  lgl_req = None           # the last requests (LETGO_LIFT_REQ_FRAMES + 1)
  lgl_away = 1.0           # gain cap with a blinker away from the held side (None: a lift has just begun)
  lgl_from = 0.0           # |wheel| where the lift began
  lgl_lead = 0.0           # deg the bus angle leads a falling request toward straight
  lgl_aim = None           # ... the angle that gives, on a frame that does
  lgl_fall = 0.0           # deg/s the request falls back toward straight (at once up, fading down)
  lgl_yield = None         # gain cap while the wheel unwinds by itself behind a request that falls back
  lgl_plain = 0            # let-go frames in a row without a blinker
  lgl_calm = 0             # frames since the last strict hand frame
  lgl_drop = False         # this frame took the lift back: a passive frame goes out (the bus angle is the wheel's again)
  lgl_save = None          # the state the held latch keeps, given back when the lift is taken back

  def __init__(self, dbc_names, CP, CP_SP):
    CarControllerBase.__init__(self, dbc_names, CP, CP_SP)
    EsccCarController.__init__(self, CP, CP_SP)
    MadsCarController.__init__(self)
    LeadDataCarController.__init__(self, CP)
    LongitudinalController.__init__(self, CP, CP_SP)
    IntelligentCruiseButtonManagementInterface.__init__(self, CP, CP_SP)
    self.CAN = CanBus(CP)
    self.params = CarControllerParams(CP)
    self.packer = CANPacker(dbc_names[Bus.pt])
    self.angle_limit_counter = 0

    self.accel_last = 0
    self.apply_torque_last = 0
    self.cancel_counter = 0
    self.apply_angle_last = 0.0
    self.car_fingerprint = CP.carFingerprint
    self.last_button_frame = 0
    # Low-speed camera passthrough latch (kept-feature #11): hands back the
    # wheel to caster torque for parking-lot self-centering. Hysteresis on
    # vEgoRaw plus traffic_following keeps op engaged when a close lead is
    # present (stop-and-go traffic).
    self.low_speed_cam_latched = False
    self.traffic_following = False
    # Phase 12b (P2): desired-angle hysteresis (backlash) filter state.
    self.cmd_hyst = 0.0
    # Phase 162 (values.py CMD_CATCHUP): trend catch-up. The trend of the band output above (cmd_hyst itself is never
    # changed by it) and the 0.1-deg step it puts on the bus angle as a post-step on the message (before Phase 172's).
    self.cmd_lead = 0.0           # the lead the trend asks for (deg, signed; never added to the request)
    self.cmd_trend_dir = 0        # direction of the band output's last move (-1 / 0 / +1)
    self.cmd_trend_deg = 0.0      # how far it has moved in that direction
    self.cmd_trend_frames = 0     # frames since it took that direction
    self.cmd_lead_quiet = 0       # frames without a hand (soft or hard), up to CMD_CATCHUP_QUIET_FRAMES
    self.cmd_trend_w = 0.0        # the speed x centre-region weight of the last band frame (0..1)
    self.cc_hold = 0              # frames a step that should come off has waited for the wire to absorb it
    self.cc_qw = 0                # the step in the wire frame last frame (CAN units: -1 / 0 / +1; no zero-offset shift read)
    self.cc_wire_last_c = None    # wire + that step last frame (CAN units)
    self.cc_q = 0                 # the step really on the bus last frame (= cc_qw unless a hand / the window with a shift)
    self.cc_bus_last_c = None     # the bus angle sent last frame with the step (CAN units; the panda's reference)
    self.cc_gain_cap = None       # the message gain after a hand frame the window could not clear (climbs back)
    self.cc_active = False        # telemetry: a step is on the bus this frame
    self.cc_lag = False           # telemetry: a hard hand frame the panda window could not clear (gain lowered)
    # Phase 183 (values.py LANE_AVOID_RELEASE_OFF_WIRE): the share of the lane terms the Phase 83 release withholds
    # (CarControlSP.laneAvoidWithheldDeg) on the bus angle, a post-step on the message only (before Phase 172's)
    self.la_q = 0                 # the add on the bus last frame (CAN units)
    self.la_bus_last_c = None     # this step's bus angle of last frame (CAN units; after a passive frame its
                                  # STEERING_ANGLE_2): what was sent, but for the pre-turn removal after it (pto_c), which
                                  # takes its own window from the angle really sent (pto_bus_last_c)
    self.la_w = 0.0               # weight 0..1 (0 at once on a held hand, back after the quiet time)
    self.la_quiet = 0             # frames without a held hand
    self.la_light_run = 0         # consecutive frames at or above LANE_AVOID_OFF_WIRE_LIGHT_NM
    self.la_soft_run = 0          # consecutive frames at or above LANE_AVOID_OFF_WIRE_SOFT_NM
    self.la_gain_cap = None       # the message gain after a hand frame the window could not clear (climbs back)
    self.la_active = False        # telemetry: the add is on the bus this frame
    self.la_lag = False           # a hand frame in which the window kept the add out of the hand range (the cut's condition)
    self.la_why = 0               # Phase 198 telemetry (LSB_*): why the add on the bus is not the one requested
    # Phase 13a: low-speed scenario gate state.
    self.in_low_speed_zone = False
    # Phase 18: creep-zone latch (10/12 km/h hysteresis).
    self.in_creep_zone = False
    self.low_speed_scen_ok = True
    self.lowv_scen_dwell = 0
    self.lowv_release_frames = 0
    self.lsg_regrab_left = 0         # Phase 124: frames left in the re-grab window after a let-go release
    self.lsg_regrab_run = 0          # Phase 124: consecutive re-grab frames
    self.lsg_head_release = 0        # Phase 124: the release count HEAD's rule would have (no hold)
    self.lsg_after_armed = False     # Phase 124: the latch now differs from HEAD's (hold past HEAD's release / re-grab)
    self.lsg_after_left = 0          # Phase 124: frames left of the aftermath window after the latch ended
    self.lsg_after_cap = None        # Phase 124: aftermath cap on the message gain
    # Phase 14-2: stateful blinker anchor.
    self.blinker_anchor_on = False
    self.blinker_anchor_fire = 0
    self.blinker_anchor_hold = 0
    self.blinker_anchor_release = 0
    # Phase 14-4 S3': lead-less lot-crawl window.
    self.creep_frames = 0
    self.creep_min = float('inf')
    self.creep_sum = 0.0
    # Phase 14-1: angle_passive redesigned entry/exit counters.
    self.intent_disagree_frames = 0
    self.angle_passive_release_frames = 0
    # Phase 121: early end of the angle-passive latch on a clean let-go (values.py ANGLE_PASSIVE_EARLY_*). The latch
    # itself (angle_passive_active and its counters) runs exactly as before; this only lifts its passivity.
    self.ap_early_out = False     # the latch is held but op steers (every frame since the early end was a let-go)
    self.ap_wheel0 = 0.0          # the wheel in the last frame that was not a let-go (where the hand left it)
    self.ap_after_armed = False   # an early end happened and the latch has not ended yet
    self.ap_after_left = 0        # frames left of the aftermath window after the latch ended
    self.ap_after_cap = None      # aftermath cap on the message gain (0 in a hand frame, then up at the 37a rise cap)
    # Phase 140 (audit cc2-1): the VM-reject passive anchors the request to the wheel (values.py VM_REJECT_ANCHOR).
    self.vmr_anchor_sole = False  # last frame's anchor was the VM-reject term alone (HEAD would not have anchored)
    self.vmr_after_armed = False  # a VM-reject passive in which op anchored where HEAD would not (not ended yet)
    self.vmr_after_left = 0       # frames left of the aftermath window after that passive ended
    self.vmr_after_cap = None     # aftermath cap on the message gain (0 in a hand frame, then up at the 37a rise cap)
    self.vmr_prev_persistent = False
    self.vmr_head_stuck = False   # HEAD would still be stuck in PR_VM_REJECT (cleared only by a HEAD anchor / lat off)
    # CCNC angle-control vehicle models.
    # VM uses the on-device i6n CP. BASELINE_VM uses KIA_SPORTAGE_HEV_2026
    # CarSpecs as a second, safety-baseline check after the i6n VM in
    # apply_steer_angle_limits_vm — both must accept the angle. Mirrors the
    # reference sunnypilot implementation and panda's hardcoded safety params.
    # R3 (2026-06-10 review): the specs are NOT identical — Sportage HEV 2026
    # (mass 1812, wb 2.756, sR 13.7) vs Ioniq 6 N (2175, 2.965, 14.96). For the
    # same lateral-jerk budget the baseline converts to a ~15% LOWER angle rate
    # (e.g. 77.7 vs 91.2 deg/s at 10 m/s), so the dual check's effective limit
    # is the stricter Sportage one. Accepted: strictly conservative, mirrors
    # panda's hardcoded baseline. If corner-entry rate budget ever needs the
    # full i6n envelope, revisit ANGLE_SAFETY_BASELINE_MODEL together with the
    # panda safety params (firmware) — not independently here.
    # Phase 62: for the Ioniq 6 N the panda now enforces the car's own specs (hyundai_canfd_angle_models.h [11]), so the
    # secondary VM is the car's own model too (get_baseline_safety_cp) — the two must stay identical.
    if is_ccnc_angle_platform(CP.flags):
      self.VM = VehicleModel(CP)
      self.BASELINE_VM = VehicleModel(get_baseline_safety_cp(str(CP.carFingerprint)))
    # F1: camera staleness tracker (kept-feature #10) — LKAS_ALT COUNTER
    # advance is monitored so a stale link forces passive output.
    self.cam_msg_last_frame = 0
    self.cam_msg_last_counter = -1
    # ACIGain (ADAS_ACIAnglTqRedcGainVal) rate-limit state. Decoupled from
    # apply_torque_last so the torque-control branch (non-ccnc) and the
    # angle-control branch can rate-limit their own outputs independently.
    self.aci_gain_last = 0.0
    # Phase 97: the gain as it would be without the faster press descent (values.py ACIGAIN_PRESS_RATE_DN). Read
    # only by the Phase 85 driver evidence, so a lower gain left over after a short press is not read as the driver.
    self.aci_gain_ref = 0.0
    self.press_raw_cnt = 0          # Phase 98: consecutive frames with raw |steeringTorque| >= ACIGAIN_PRESS_RAW_NM
    self.press_raw_early = False
    # Phase 26: hold-compensated driver-torque domain state (see the block at
    # the top of update()). hold_comp starts at the straight-line baseline so
    # the first frames after init behave like a straight, not like zero
    # compensation.
    # Starts at 0: op is not actuating at init, so the bar reading (if any)
    # is entirely the driver's.
    self.hold_comp_last = 0.0
    # Phase 34b: still-straight crawl gate state (rate hysteresis 10/14).
    self.crawl_still_on = False
    self.driver_pressed_cnt = 0
    self.driver_pressed = False
    self.hand_flags = 0            # Phase 105: HF_* of the last step (card.py -> carStateSP.handFlags)
    self.anchor_hold_left = 0      # Phase 42c: frames of wheel-anchor hold left after a pressed-arm anchor ends
    self.anchor_hold_low = 0       # Phase 42c: consecutive frames with driver_tq below ANCHOR_HOLD_NM during the hold
    # Phase 26b (review fix): previous frame's effective_lat_active — the
    # hold compensation only applies while op was actually actuating.
    self.prev_eff_lat_active = False
    # Phase 33: BSM occupancy holds (debounce radar flicker, 1 s).
    self.blind_left_hold = 0
    self.blind_right_hold = 0
    self.blind_caution_on = False
    self.blinker_concession = False
    self.lc_release_frames = 0     # Phase 80c: frames released during op's own lane change
    self.lc_released = False
    self.tx_angle_last = 0.0   # Phase 38: last TRANSMITTED angle (panda desired_angle_last mirror)
    self.tx_sat_frames = 0     # Phase 38: consecutive frames the governor clipped by > RESYNC_DEG
    # Phase 172 (values.py TX_ENVELOPE_PASSIVE): this frame went out passive in place of a frame the panda had to drop;
    # the panda's reference after the frame sent (CAN units, None: not known), the wheel then, the lowest recent speed
    self.txl_passive = False
    self.txl_ref_c = None
    self.txl_meas_c = None
    self.txl_v_blk, self.txl_v_prev, self.txl_v_n, self.txl_v_last = 1e3, 1e3, 0, 0.0   # (m/s; 1e3: no speed yet)
    # Phase 182 (values.py CORNER_PRETURN_OFF_WIRE): the corner pre-turn add taken off the bus angle, the last post-step
    self.pto_c = 0                # bus angle sent - the build's bus angle this frame (CAN units; 0 = the build's angle)
    self.pto_bus_last_c = None    # the bus angle really sent last frame (CAN units; the panda's reference), None: not known
    self.pto_b_last_c = None      # the build's bus angle last frame (CAN units: its own step, the step limit)
    self.pto_b0_last_c = None     # ... before the avoidance add (Phase 183; the same without it)
    self.pto_in = None            # from _lane_avoid_bus: this frame's bus angle before the add (deg, CAN units) and la_lag
    self.pto_wire_off = 0.0       # what the Phase 106 / 120 shift really took off the wire this frame (deg)
    self.pto_gain_cap = None      # the message gain after a hand frame the window could not clear (climbs back)
    self.pto_lag = False          # telemetry: this step lowered the message gain (a window-bound hand frame / its climb back)
    self.wheel_outrun_passive = False   # Phase 38-3: wheel moving faster than the panda allows an active command to follow
    self.wheel_outrun_quiet = 0
    self.wheel_outrun_hot = 0           # consecutive over-allowance frames (entry debounce)
    self.wheel_outrun_frames = 0        # frames spent passive in this episode (dwell cap)
    self.wheel_outrun_driver_age = 10 ** 6   # Phase 85: frames since the driver last had a part in the wheel's motion
    self.wheel_outrun_tq_run = 0             # Phase 85: consecutive frames of column torque above DRIVER_NM, signed
    self.meas_can_prev = None
    # Phase 37a rain mode: wiper debounce counters and the ramped weight 0..1
    self.wiper_on_frames = 0
    self.wiper_off_frames = 0
    # Phase 51: HOD-touch debounce (frames of continuous driver torque above the yield start), refractory and arm
    self.hod_touch_frames = 0
    self.hod_touch_clear_frames = 10**6
    self.hod_touch_armed = False
    self.hod_touch_exempt = False
    # Phase 58: hand-on gap cap (values.py HAND_GAP_*)
    self.hand_gap_on = False
    self.hand_gap_quiet = 0
    self.hand_gap_cap = None      # deg; None = inactive
    self.hand_gap_binding = False
    # Phase 104: fast return after a clean let-go (values.py FAST_RETURN_*) - an overlay, the normal state is untouched
    self.fr_episode = False       # a press happened and no lead has been started for it yet
    self.fr_quiet = 0             # consecutive clean let-go frames
    self.fr_on = False            # the lead is being transmitted
    self.fr_angle = 0.0           # lead request (deg)
    self.fr_rate = 0.0            # lead slew (deg/s)
    self.fr_gain = 0.0            # lead gain
    self.fr_frames = 0            # frames since the lead started
    self.fr_tx_norm = 0.0         # the wire the normal path alone would have sent (governor run on the normal request)
    self.fr_restarts = 0          # restarts of the lead after a torque-only end, this press episode
    self.fr_after_wire = False    # in the aftermath: the wire is back on the normal path (the cap only ramps out)
    self.fr_tq_ema = 0.0          # EMA of raw |steeringTorque| (alpha 0.3)
    self.fr_tq_hist = deque(maxlen=CarControllerParams.FAST_RETURN_FALL_FRAMES + 1)
    self.fr_falling = False       # this frame: torque in [FAST_RETURN_NM, FAST_RETURN_TOP_NM) and falling
    self.fr_tq_raw = deque(maxlen=4)  # raw |torque| of the last 4 frames
    self.fr_gain_cap = None           # gain the fast return held below normal last frame (climbs back at the rise cap)
    self.fr_fall_run = 0              # consecutive frames the torque has been falling
    self.fr_after = False         # a lead ended early and the wire is not yet back on the normal path
    self.fr_after_gain = 0.0      # gain cap in that aftermath (0 while gripping, then a ramp; never above the normal gain)
    self.fr_hold = False          # after a lead ended early: the wire holds the lead's angle until the normal request
                                  # reaches it or pins to the wheel (no step back toward a request the lead had left)
    self.aci_gain_sent = 0.0      # the gain on the wire (= aci_gain_last unless the lead raised it)
    # Phase 108: matched handover (values.py MATCH_HANDOVER_*) - an overlay on the message gain only
    self.mh_armed = False         # a press happened and no handover has been started for it yet
    self.mh_on = False            # the handover gain is on the message
    self.mh_gain = 0.0            # handover gain (before the torque map)
    self.mh_wheel = 0.0           # the wheel in the last frame that was not a let-go
    self.mh_gain_last = 0.0       # the gain on the message last frame (0 when the wire was passive)
    self.wire_sent_last = 0.0     # Phase 106: the angle really on the wire last frame (= tx_angle_last unless pressFadeDeg)
    self.wire_fade_on = False     # Phase 106: the last frame's wire was off the normal wire
    self.aci_gain_wire = 0.0      # Phase 106: the gain on the message (= aci_gain_sent unless the shifted wire lags)
    self.wire_gain_cap = None     # Phase 106: the lowered gain of the last frame, while below the normal gain
    # Phase 145 (values.py P138_SHADOW): the pre-138 clone and the values the pre-138 rule holds while lateral is off
    self.p145_kind = None         # None: the controller; 'p138' / 'dry': a Phase 145 clone (never clones itself)
    self.p138_shadow = None       # the clone running the pre-138 rule (None = it would be in this controller's state)
    self.p138_v = (False, False, 0)   # (fr_episode, mh_armed, fr_restarts) under the pre-138 rule, while p138_diff
    self.p138_diff = False        # those differ from this controller's (set on lateral-off frames only)
    self.p138_frames = 0          # frames the clone has run
    self.p138_stepped = False     # the clone ran this frame (its sent wire / gain are this frame's)
    self.p138_cap = None          # the lowered message gain of the last frame (climbs back at the 37a rise cap)
    self.p138_bound = False       # telemetry: a clone bound the wire or the gain this frame
    # Phase 145 (values.py RAIN_DRY_SHADOW): the clone with the rain input forced off, while rain mode can act
    self.dry_shadow = None
    self.dry_stepped = False
    self.dry_tail = 0             # frames rain mode has been off (rain_w < RAIN_CLIMB_MIN_W) with the dry clone running
    self.p145_failed = False      # telemetry: a clone's run failed this frame (it was dropped)
    self.p145_failures = 0        # clone runs that failed this ignition (each drops that clone: no cap from it)
    # Phase 111 / 112: caps on the message gain (values.py EARLY_YIELD_* / LC_HOLD_*), min with the normal gain
    self.ey_cap = 1.0             # Phase 111: early-yield cap
    self.ey_hold = 0              # Phase 111: frames the target has been above the cap
    self.ey_quiet = 0             # Phase 111: frames with raw |torque| below the start
    self.ey_post = False          # Phase 111: a press in this hand episode (the release is Phase 104 / 108's)
    self.eym = (1.0, 0, 0, False)  # Phase 129: the MADS-only early-yield machine (cap, hold, quiet, post), Phase 111's rules
    self.cym = (1.0, 0, 0, False)  # Phase 144: the curve-side (outward push) early-yield machine, Phase 111's rules
    self.cy_run = 0               # Phase 144: consecutive gated frames with an outward push at or above the start
    self.lc_cap = 1.0             # Phase 112: lane-change hold cap
    self.lc_on = False            # Phase 112: holding (blinker on after a push)
    self.lc_fast = False          # Phase 112: after the hold, the cap rises at the 37a rise cap (let-go) - else gently
    self.lc_pending = False       # Phase 112: a push not yet used to arm a hold
    self.lc_push_age = 10**6      # Phase 112: frames since the last push frame
    self.lc_frames = 0            # Phase 112: frames since the hold was armed
    self.lc_letgo = 0             # Phase 112: frames with raw |torque| below LC_HOLD_LETGO_NM
    self.lc_bl_last = False       # Phase 114: blinker last frame (for the edge speed)
    self.lc_edge_kph = 0.0        # Phase 114: speed at the last blinker-on edge
    self.lc_turn_age = 10**6      # Phase 114: frames since |wheel| >= LC_HOLD_TURN_DEG
    self.lc_sh = (1.0, False, False, False, 10**6, 0)   # Phase 114: the ungated (HEAD) Phase 112 machine, for strict frames
    self.lc_tg_cap = 1.0          # Phase 114: strict-frame cap (the ungated cap), rising at the 37a rise cap out of strict
    self.lc_xt = (0.0, 0.0, 0, 0)  # Phase 122: (floor, return rate per frame, blinker-gap frames, side of the hold)
    self.lc_g_ref = None          # Phase 122: the gain before the push (last no-press, light-hand frame out of a hold)
    self.lc_sa = (1.0, False, False, False, 10**6, 0)   # Phase 127: the soft-push-armed copy of the gated machine
    self.lc_sa_xt = (0.0, 0.0, 0, 0)  # Phase 127: its Phase 122 state
    self.lc_sa_cnt = 0            # Phase 127: frames in a row of raw torque >= LC_HOLD_SOFT_ARM_NM toward the blinker side
    self.lc_sa_done = False       # Phase 127: the soft machine has armed in this blinker episode (arms once per episode)
    self.lc_sa_off = 0            # Phase 127: blinker-off frames in a row (a lamp gap shorter than the debounce is no new episode)
    self.ant_firm = 0.0           # Phase 107c: corner-ahead firm-up weight in use this frame (0 = none)
    self.ant_quiet = 0            # Phase 107c: frames since the last hand evidence
    self.ant_sh_last = 0.0        # Phase 107c: the gain without the firm-up / the add (last value / Phase 97 reference)
    self.ant_add_deg = 0.0        # Phase 107: the anticipation add in the request (CarControlSP.cornerAheadAddDeg)
    self.ant_add_peak = 0.0       # Phase 107: recent peak |add| (deg) and its hold counter
    self.ant_add_hold = 0
    self.ant_capped = False       # Phase 107: the sent gain was capped on the last frame (ramps back at the rise cap)
    self.ant_hand = False         # Phase 120: hand frame with the add taken off the wire (not the gain) this frame
    self.ant_wire_w = 0.0         # Phase 120: share of the add taken off the wire (1 in a hand frame, then down)
    self.ant_g107 = 0.0           # Phase 120: the gain the Phase 107 cap alone would send (the kill-switch gain chain)
    self.ant_g107_capped = False  # Phase 120: ... and whether that chain was capped on the last frame
    self.ant_rate_cap = 0.04
    self.ant_sh_ref = 0.0
    self.ay_keep = False          # Phase 176: the keep conditions hold this frame (the kept path runs without the 43b scale)
    self.ay_curve_hold = 0        # Phase 176: frames left of the curve condition
    self.ay_bl_age = 10**6        # Phase 176: frames since the last blinker / lane-change frame
    self.ay_tq_run = 0            # Phase 176: frames in a row with raw |torque| >= ACCEL_YIELD_CURVE_NM
    self.ay_hand_age = 0          # Phase 176: frames since the last hand frame
    self.ay_sh = None             # Phase 176: the kept path's gain state while it runs (None = equal to the build's)
    self.ay_lifted = False        # Phase 176: the message carried the kept path's gain this frame
    self.ay_msg_last = None       # Phase 176: the message gain of the last active frame (the lift's rise limit)
    self.rain_active = False
    self.rain_w = 0.0
    # Phase 133: rain-scaled climb limit on the message gain (values.py RAIN_CLIMB_SCALE)
    self.climb_cap = CarControllerParams.ACIGAIN_RATE_UP_CAP_V[0]   # overlay climb-backs (0.04 dry)
    self.fr_gain_rate = CarControllerParams.FAST_RETURN_GAIN_RATE    # Phase 104 lead frames
    self.mh_rate = CarControllerParams.MATCH_HANDOVER_RATE           # Phase 108 handover frames
    self.climb_floor = CarControllerParams.ACIGAIN_RATE_UP_CAP_V[0]  # the normal path's own 37a cap (never limited)
    self.rain_lim_last = 0.0      # the message gain sent last frame (0 when the wire was passive)
    # Phase 148 (values.py HOLD_CLIMB_*): no gain rise while a hand holds against op below the press threshold
    self.hcf_run = 0              # consecutive frames of an opposing hold (raw >= HOLD_CLIMB_NM, no EPS flag)
    self.hcf_on = False           # the freeze is on (until raw |torque| < HOLD_CLIMB_RELEASE_NM)
    self.hcf_frames = 0           # frames since the freeze started
    self.hcf_cap = None           # the cap on the message gain (None: no cap; climbs back after release: 0.2 s with
                                  # HOLD_CLIMB_SOFT, the 37a rise cap without)
    self.hcf_bound = False        # telemetry: the cap lowered the message gain this frame
    self.hcf_ret = 0              # Phase 150 (HOLD_CLIMB_SOFT): frames since the release (the cap's 0.2 s climb-back)
    self.hcf_flat = None          # Phase 152 (HOLD_CLIMB_SOFT_FLAT): the fixed level set at the onset (0.8 x the gain sent
                                  # the frame before it); None: not on / not flat
    self.hcf_low = 0              # Phase 154 (HOLD_CLIMB_RELEASE_FRAMES): frames in a row below HOLD_CLIMB_RELEASE_NM while on
    self.hcf_floor = None         # Phase 154 (HOLD_CLIMB_RATCHET_FLOOR): the ratchet's floor (0.5 x the gain sent before the
                                  # onset); None: not on
    self.hcf_since = 0            # Phase 154 (HOLD_CLIMB_REGRAB_FRAMES): frames since the release
    self.hcf_rg = None            # Phase 154: (level, floor, side) kept after a release for a re-grab; None: no window
    self.hcf_sgn = 0.0            # Phase 154: the side the hand pushes (sign of the torque at the onset)
    self.hcf_regrab = False       # Phase 154: this freeze started as a re-grab (read by the rain ratchet, Phase 151)
    self.hcf_pre = 0.0            # the message gain before the freeze (= aci_gain_wire without it; Phase 145 compares this)
    # Phase 204 (values.py HOLD_CLIMB_COUNTS): the same freeze a second time, its run decided on 0.1 deg counts
    self.hcc_st = _HCC_REST       # its registers (the hcf_* values of that instance, in the order of _HCC_REST)
    self.hcc_last = 0.0           # the normal-path gain that instance sent last frame (its own 'gain sent the frame before')
    self.hcc_cap = None           # its cap after this frame's step: the last min on the message gain (None: no cap)
    self.hcc_bound = False        # telemetry: that cap lowered the message gain this frame
    # Phase 155 (values.py MDPS_ZERO_COMP): the MDPS zero-offset shift of the bus angle (CAN units, 0.1 deg)
    self.mzc_bus_c = 0            # the shift applied last frame: bus = wire + it
    self.mzc_bus_last_c = None    # the bus angle sent last frame (CAN units; the panda's reference)
    self.mzc_quiet = 10 ** 6      # frames without a hand (the shift returns after MDPS_ZERO_COMP_QUIET_FRAMES)
    self.mzc_step_age = 0         # frames since the last hands-off 0.1-deg step
    self.mzc_gain_cap = None      # after a strict frame the window could not clear: the message gain's climb-back cap
    self.mzc_active = False       # telemetry: bus != internal wire this frame
    self.mzc_hand = False         # telemetry: a hand cut the shift this frame
    self.mzc_lag = False          # telemetry: hand frame, window short of the allowed shift -> message gain lowered
    self.mzc_resync = False       # the governor resynced to STEERING_ANGLE_2 this frame (the shift's window reference)
    self.mzc_gain_sent = 0.0      # telemetry: the gain on the message (aci_gain_wire stays HEAD's)
    self.mzc_tq_run = 0           # Phase 158: consecutive frames with raw |torque| >= MDPS_ZERO_COMP_HAND_NM
    self.pcr_last = None          # Phase 184: the message gain of the last active frame (its own climb from it)
    self.pcr_lifted = False       # Phase 184: telemetry - this frame's message gain was lifted above the base build's
    self.gain_log = [0, 0]        # Phase 205 (log only): the message gain at four places of the last control step, one byte
    #                               each from the lowest (gain / 0.004), and its GC_* / HB_* bits (one list: no plain state added)
    self.pcr_quiet = 0            # Phase 184: consecutive active frames with no hand by any test of the chain
    self.rain_lim_on = False      # the limit bound this frame
    self.rain_lim_rate = None     # Phase 148: this frame's rain climb rate (None: the limit cannot act); the freeze's ramp
    # Phase 151 (values.py RAIN_POSTFILTER): the rain output stage (_rain_wire_filter); the normal chain is untouched
    self.rpf_f = None             # the filter's float position (sub-CAN-unit slew), None = restart from the angle sent
    self.rpf_on = False           # telemetry: the sent wire is not the normal wire this frame
    self.rpf_sent = 0.0           # the angle really sent last frame (= wire_sent_last unless rpf_diff)
    self.rpf_diff = False         # ... and it differed from the normal chain's (the panda's reference is rpf_sent)
    self.rpf_fb = False           # telemetry: the panda window could not reach [wheel, normal wire] (gain force rule)
    self.rpf_hold_bound = False   # telemetry: the slip hold stopped outward motion this frame
    self.rpf_tx_hist = deque(maxlen=CarControllerParams.GW_RELAY_HIST)   # the angles really sent (the relay check)
    self.hcf_norm_last = 0.0      # the normal path's final message gain last frame (the freeze's own reference)
    self.rpf_gcap = None          # the filter's gain limit last frame while it was below the gain (_rpf_climb climb-back)
    self.rpf_hcf_r = None         # RAIN_HOLD_RATCHET: the cap on the final message gain (a rain hold and its let-go), None = off
    self.rpf_hcf_flat = None      # ... its fixed level (0.8 x the final gain sent before the onset, as Phase 152)
    self.rpf_hcf_ret = 0          # ... frames of its climb-back since the let-go
    self.rpf_hcf_floor = 0.0      # ... Phase 154 floor (HOLD_CLIMB_RATCHET_FLOOR x the final gain sent before the onset)
    self.rpf_hcf_rg = None        # ... Phase 154 (level, floor) of the rain hold before, for a re-grab of the normal freeze
    self.slip_hold = 0            # CarControlSP.slipHoldSide in use this frame (0 none, +-1 the held side)
    # Phase 28 (0x41 yank fix): override-episode memory + anchor-recency +
    # re-arm edge for the release re-anchor / boost hold-off.
    self.reanchor_arm = 0
    # Phase 35b: frames since apply was last pinned to the wheel
    self.frames_since_apply_anchor = 10**6
    self.taper_driver = False        # Phase 77: the last anchor was the driver's hand
    self.engage_tail = False         # Phase 92: the request has not caught up since the engage taper (values.py ENGAGE_TAPER_TAIL_FRAMES)
    # Phase 36: asymmetric EMA (rise 0.15 s / fall 0.5 s) of |commanded angle|
    # driving the curve ceiling ramp
    self.curve_meas_lp = 0.0
    self.reanchor_ready = False
    self.anchor_recent_frames = 0
    # Phase 30: release-edge timer for the one-shot (init large: no edge yet).
    self.frames_since_drv_release = 1000
    # Phase 27: display-only flag mirrored into carStateSP.lateralControlPaused
    # by card.py — True while op is intentionally passive (parking mode /
    # low-speed passthrough / angle-passive) with CC.latActive still set.
    self.lat_passive_indicated = False
    self.steer_debug_flags = 0      # Phase 46: SF_* of the last control step (card.py -> carStateSP.steerFlags)

    # Owned by openpilot so ADAS DRV sees a clean +1 sequence regardless of
    # camera-TX rate vs our frame%5==0 downsample.
    self.suppress_lfa_counter = 0
    # frames left of an LFA_BUTTON=1 pulse on LKAS_ALT (LFA_SYNC_PULSE_FRAMES each; sent by the hold-off loop)
    self.lfa_sync_pulse_remaining = 0
    # Phase 72 (values.py LFA_HOLD_OFF_* / GW_*): factory-LFA hold-off loop, relay check, follow band
    self.lfa_hold_on_frames = 0       # consecutive frames with the factory LFA switched on (icon 1 / 2)
    self.lfa_hold_wait = 0            # frames until the next pulse may be sent
    self.lfa_hold_tries = 0           # pulses since the factory LFA was last seen off
    self.lfa_hold_pulses = deque()    # frame numbers of the pulses inside the rate window
    self.lfa_hold_give_up = 0         # frames left of the pause after too many pulses
    self.gw_tx_hist = deque(maxlen=CarControllerParams.GW_RELAY_HIST)   # our last transmitted angles
    self.wire_tx_hist = deque(maxlen=CarControllerParams.GW_RELAY_HIST)  # Phase 106: the same for the wire really sent
    self.gw_relay = False
    self.gw_follow = False
    self.gw_flags = 0
    self.road_context = False         # Phase 73a: the car has been driving on the road since the last parking signature
    # Phase 75 (values.py)
    self.lfa_hold_off_seen = 0        # 75b: consecutive frames with the factory LFA seen off (icon 0)
    self.lfa_hold_clears = deque()    # 75b: frame numbers at which a retry wait was cleared, inside the rate window
    self.lfa_fast_left = 0            # 75f: frames left of the fast-confirm window after a cruise-engagement edge
    self.cruise_enabled_prev = None   # 75f: cruiseState.enabled of the previous frame (None = no frame yet)
    self.first_ctrl_frame = True      # 75d
    self.lat_ungranted = False        # 75e: lateral on but not granted by the panda (CarControlSP.latGranted False)
    self.tx_rej_run = 0               # 75e: consecutive frames the panda rejected
    self.gw_band_prev = False         # 75g: the follow band applied / bound on the previous frame
    self.gw_bound_prev = False
    self.lowv_creep_open = False      # 75h: the scenario gate is re-opening because the creep zone was left
    self.lowv_creep_prev = False
    self.lat_passive_reason = 0       # 75i: PR_* of the last control step (card.py -> carStateSP.lateralPausedReason)
    # Phase 138 (audit cc1-3/cc2-5) / Phase 165: the write-only VM-limit / max-angle counters are gone (no card.py
    # alert ever read them). alert_cam_stale_frames feeds cam_stale_tripped below.
    self.alert_cam_stale_frames = 0
    self.was_in_reverse = False
    # Phase 5e failsafe: persistent VM rate-limit rejection counter.
    self.vm_reject_consecutive_frames = 0
    # Phase 6d: 1-bool latch for angle-aware passive hysteresis. Set
    # True when |wheel| ≥ ANGLE_PASSIVE_ENTER_WHEEL_DEG AND |torque|
    # with debounced steeringPressed (Phase 14-1); cleared when the grip releases
    # below ANGLE_PASSIVE_EXIT_TORQUE_NM or lat_active goes False.
    # Mirrors the Phase 5e vm_reject_consecutive_frames latch pattern
    # (1-bool / 1-counter "essential hysteresis", not a state machine).
    self.angle_passive_active = False
    # Phase 6e-1: counter for the 5-frame transient-blip filter on
    # angle_passive entry. Resets whenever the entry conjunction
    # becomes false or lat_active goes false.
    self.angle_passive_enter_frames = 0
    # Parking-mode latch (see PARKING_MODE_* constants). Arms on a sustained
    # ≤30 km/h window that contains a parking signature (≥270° wheel event OR
    # a reverse-gear event); holds op passive until a sustained >33 km/h
    # release, then re-arms clean.
    self.parking_low_speed_frames = 0
    self.parking_signature_seen = False
    self.parking_mode_active = False
    self.parking_road_frames = 0     # Phase 45: consecutive marked-road frames while latched
    self.parking_creep_holdoff = 0   # Phase 45 review: frames left in which the creep signature cannot arm
    self.parking_exit_frames = 0
    self.parking_gps_sig = True      # Phase 76: no GPS fix yet since start (cleared by the first fix / release)
    self.parking_gps_only = False    # Phase 101a: the latch was armed by 'no GPS fix yet' alone
    self.dist_since_start = 0.0      # Phase 101a: metres driven since the controller started
    self.parking_engage_window = 0   # Phase 101b: frames left of the driver-engagement release window
    self.parking_engage_prev = False # Phase 101b: cruise or MADS enabled on the previous frame
    self.parking_engaged = False     # Phase 103: the driver engaged on this latch
    self.parking_engage_age = 10**9  # Phase 103: frames since the last engagement edge
    self.parking_engaged_frames = 0  # Phase 103: consecutive faint-lane road frames while engaged
    self.parking_road_armed = False  # Phase 116: the latch armed after the car had been on the road
    self.parking_quiet_frames = 0    # Phase 116: frames since |wheel| >= PARKING_V2_STALE_QUIET_DEG
    self.parking_stale_frames = 0    # Phase 116: consecutive straight road-speed frames on a road latch
    # Phase 14-4 S1b: cold-start-at-low-speed departure signature (decided once).
    self.boot_parking_pending = True

  def _lfa_hold_off(self, lfa_state: int, fast_confirm: bool = False) -> bool:
    """Phase 72a: keep the factory LFA switched off (values.py LFA_HOLD_OFF_*). Returns True on the frames the LFA
    button bit of LKAS_ALT must be high. lfa_state = LFAHDA_CLUSTER.LFA_ICON (0 off, 1 on / standby, 2 active,
    3 releasing, -1 unknown). One pulse = LFA_SYNC_PULSE_FRAMES frames; the controller toggles ~0.1 s later.
    fast_confirm (Phase 75f): inside the window after a cruise-engagement edge - the short confirm time, for one pulse."""
    P = CarControllerParams
    if self.lfa_sync_pulse_remaining > 0:        # rest of a pulse already started
      self.lfa_sync_pulse_remaining -= 1
      return True
    if self.lfa_hold_wait > 0:
      self.lfa_hold_wait -= 1
    if self.lfa_hold_give_up > 0:
      self.lfa_hold_give_up -= 1
    while self.lfa_hold_pulses and self.frame - self.lfa_hold_pulses[0] >= P.LFA_HOLD_OFF_WINDOW_FRAMES:
      self.lfa_hold_pulses.popleft()
    if lfa_state == 0:
      self.lfa_hold_on_frames = 0
      self.lfa_hold_tries = 0
      # Phase 75b: really off (not one sample) -> the wait left from the last pulse is over, a new switch-on is answered
      # after the confirm time. Only LFA_HOLD_OFF_CLEAR_MAX times per rate window: a car that keeps switching it back
      # on gets the old spacing after that.
      self.lfa_hold_off_seen = min(self.lfa_hold_off_seen + 1, 10**6)
      while self.lfa_hold_clears and self.frame - self.lfa_hold_clears[0] >= P.LFA_HOLD_OFF_WINDOW_FRAMES:
        self.lfa_hold_clears.popleft()
      if (self.lfa_hold_wait > 0 and 0 < P.LFA_HOLD_OFF_CLEAR_FRAMES <= self.lfa_hold_off_seen
          and len(self.lfa_hold_clears) < P.LFA_HOLD_OFF_CLEAR_MAX):
        self.lfa_hold_wait = 0
        self.lfa_hold_clears.append(self.frame)
      return False
    self.lfa_hold_off_seen = 0
    if lfa_state not in (1, 2):                  # unknown, or releasing (a pulse now could switch it back on)
      self.lfa_hold_on_frames = 0
      return False
    confirm = P.LFA_HOLD_OFF_CONFIRM_FRAMES
    if fast_confirm and 0 < P.LFA_HOLD_OFF_FAST_CONFIRM_FRAMES < confirm:
      confirm = P.LFA_HOLD_OFF_FAST_CONFIRM_FRAMES
    self.lfa_hold_on_frames = min(self.lfa_hold_on_frames + 1, P.LFA_HOLD_OFF_CONFIRM_FRAMES)
    if self.lfa_hold_on_frames < confirm or self.lfa_hold_wait > 0 or self.lfa_hold_give_up > 0:
      return False
    return self._lfa_hold_pulse()

  def _lfa_hold_pulse(self) -> bool:
    """One LFA button pulse under the 72a rate limit."""
    P = CarControllerParams
    if len(self.lfa_hold_pulses) >= P.LFA_HOLD_OFF_MAX_PULSES:   # the car keeps switching it back on: stop for a while
      self.lfa_hold_give_up = P.LFA_HOLD_OFF_GIVE_UP_FRAMES
      self.lfa_hold_pulses.clear()
      return False
    self.lfa_hold_tries += 1
    self.lfa_hold_wait = P.LFA_HOLD_OFF_WAIT_FRAMES[min(self.lfa_hold_tries, len(P.LFA_HOLD_OFF_WAIT_FRAMES)) - 1]
    self.lfa_hold_on_frames = 0
    self.lfa_hold_pulses.append(self.frame)
    self.lfa_sync_pulse_remaining = LFA_SYNC_PULSE_FRAMES - 1
    self.lfa_fast_left = 0                       # Phase 75f: one fast pulse per cruise edge
    return True

  def _update_rain(self, CS) -> None:
    """Phase 37a / 143 / 145 rain mode: CCNC_WIPER -> debounced flag rain_active -> ramped weight rain_w (tau up 3 s, down 10 s).

    Phase 37a: FRONT_WIPER_ON (0x35c byte 18 bit 0) ON for RAIN_WIPER_ON_FRAMES (5 s) sets the flag; not-ON (bit 0, or
    the message stale > 1 s) for RAIN_WIPER_OFF_FRAMES (60 s) clears it.
    Phase 145 (report §173 wiper test): the bit is the front-wiper switch POSITION AUTO (1 from the moment the stalk is
    put in AUTO, wipes or not; the wipes themselves are on 0x3D7), so this is the owner's switch-based rule: rain mode
    5 s after the switch goes to AUTO, off 60 s after it leaves AUTO (Phase 145; since Phase 147 AUTO, LOW or HIGH,
    below): the Phase 37a debounce. (The Phase 143 600 s latch, off since Phase 145, was removed in Phase 170.)
    Phase 147 (report §179): the input is the whole lever position FRONT_WIPER_MODE (byte 18 bits 0-1: 1 AUTO, 2 LOW,
    3 HIGH) instead of bit 0 (which LOW leaves 0): rain mode 5 s after the lever is put in AUTO, LOW or HIGH, off 60 s
    after it leaves all three; a mist (0x40) reads OFF. (Its kill switch RAIN_WIPER_MODE was removed in Phase 170.)
    Phase 145 (values.py RAIN_DRY_SHADOW): the dry clone sees no rain (flag off, weight 0); the controller is unchanged.
    """
    stale = bool(getattr(CS, "wiper_stale", True))
    # Phase 147: the lever in AUTO, LOW or HIGH (FRONT_WIPER_MODE != 0; a mist reads 0); a CarState without the field
    # (older harnesses): bit 0 only (AUTO / HIGH, Phase 145)
    _mode = getattr(CS, "wiper_mode", None)
    if _mode is not None:
      wiper_on = int(_mode) != 0 and not stale
    else:
      wiper_on = bool(getattr(CS, "wiper_front_on", False)) and not stale
    if wiper_on:
      self.wiper_on_frames = min(self.wiper_on_frames + 1, 10**6); self.wiper_off_frames = 0
    else:
      self.wiper_off_frames = min(self.wiper_off_frames + 1, 10**6); self.wiper_on_frames = 0
    if self.wiper_on_frames >= CarControllerParams.RAIN_WIPER_ON_FRAMES:
      self.rain_active = True
    elif self.wiper_off_frames >= CarControllerParams.RAIN_WIPER_OFF_FRAMES:
      self.rain_active = False
    _rt = CarControllerParams.RAIN_RAMP_UP_TAU_S if self.rain_active else CarControllerParams.RAIN_RAMP_DN_TAU_S
    self.rain_w += (DT_CTRL / (_rt + DT_CTRL)) * ((1.0 if self.rain_active else 0.0) - self.rain_w)
    if getattr(self, 'p145_kind', None) == 'dry':
      self.rain_active, self.rain_w = False, 0.0   # (the debounce counters run as in the controller)

  def _rain_w_int(self) -> float:
    """Phase 151: the rain weight the INTERNAL paths read (37a rise-cap / recovery jerk tables, 37c yield start, Phase 104
    post-release jerk table): 0 with RAIN_POSTFILTER (rain acts only at the output stage), else rain_w (Phase 150)."""
    return 0.0 if CarControllerParams.RAIN_POSTFILTER else self.rain_w

  def _rain_climb_rates(self, v_kph: float) -> None:
    """Phase 133 (values.py RAIN_CLIMB_SCALE): this frame's climb rates of the message gain in rain. climb_cap = 0.04 +
    rain_w x (the rain table at v - 0.04) for the overlay climb-backs, the Phase 104 lead rate toward min(itself, the rain
    table), the Phase 108 rate toward MATCH_HANDOVER_RATE_RAIN, and climb_floor = the normal path's own 37a cap (dry taper
    blended to the rain table, as gain_kw), which the limit never goes below. With rain_w below RAIN_CLIMB_MIN_W (the
    10 s decay after rain never reaches 0 exactly) or the kill switch: the dry constants."""
    P = CarControllerParams
    up0, fr0, mh0 = P.ACIGAIN_RATE_UP_CAP_V[0], P.FAST_RETURN_GAIN_RATE, P.MATCH_HANDOVER_RATE
    w = self.rain_w
    if not P.RAIN_CLIMB_SCALE or not (w >= P.RAIN_CLIMB_MIN_W) or not math.isfinite(v_kph):
      self.climb_cap, self.fr_gain_rate, self.mh_rate, self.climb_floor = up0, fr0, mh0, up0
      return
    w = min(w, 1.0)
    rc = float(_interp(v_kph, P.ACIGAIN_RATE_UP_CAP_SPEEDS_KPH, P.ACIGAIN_RATE_UP_CAP_RAIN_V))
    rd = float(_interp(v_kph, P.ACIGAIN_RATE_UP_CAP_SPEEDS_KPH, P.ACIGAIN_RATE_UP_CAP_V))
    self.climb_cap = min(up0, up0 + w * (rc - up0))
    self.fr_gain_rate = min(fr0, fr0 + w * (min(fr0, rc) - fr0))
    self.mh_rate = min(mh0, mh0 + w * (P.MATCH_HANDOVER_RATE_RAIN - mh0))
    self.climb_floor = rd + w * (rc - rd)

  def _rain_climb_limit(self, gain_tx, wire_active: bool):
    """Phase 133: the message gain rises no faster than this frame's rain rate above the gain sent last frame: the
    Phase 108 rate in a handover frame, the Phase 104 lead rate in a lead frame, climb_cap otherwise, never below the
    normal path's own cap (also in a lead frame, which keeps the limit continuous as rain_w falls; in full rain the
    lead rate and that cap are equal). The step is rounded to the 0.004 grid as the normal path rounds its own step, so
    a rate just under a grid step keeps that step. Only min(gain, ...): never above the gain without it, descents pass,
    and no controller state reads it back (every phase machine runs exactly as without it). Dry (rain_w below
    RAIN_CLIMB_MIN_W) or the kill switch: the gain as is."""
    out = gain_tx
    self.rain_lim_on = False
    self.rain_lim_rate = None
    if CarControllerParams.RAIN_POSTFILTER and self.p145_kind is not None:
      return gain_tx                  # Phase 151: a clone is the normal path (no output stage; rain_lim_last not used)
    if (gain_tx is not None and wire_active and CarControllerParams.RAIN_CLIMB_SCALE
        and self.rain_w >= CarControllerParams.RAIN_CLIMB_MIN_W):
      r = self.mh_rate if self.mh_on else (self.fr_gain_rate if self.fr_on else self.climb_cap)
      r = max(r, self.climb_floor)
      self.rain_lim_rate = r
      lim = round((self.rain_lim_last + r) / 0.004) * 0.004
      if lim < gain_tx:
        out, self.rain_lim_on = max(lim, 0.0), True
    self.rain_lim_last = out if (out is not None and wire_active) else 0.0
    return out

  def _rain_wire_filter(self, wire_n: float, gain_tx, wheel: float, gov_can, l_norm: int, tx_rejected: bool, active: bool,
                        v_ego: float, hold_side: int, hand: bool):
    """Phase 151 (values.py RAIN_POSTFILTER / RAIN_SLEW_JERK / RAIN_SLIP_HOLD): the rain output stage on the wire. wire_n =
    the normal path's final wire (after Phase 106 / 115 / 120 / 145, CAN-exact); l_norm = the normal chain's panda
    reference this frame (CAN units: the governor's reference, or the normal wire sent last frame while it was shifted).
    Returns (wire to send, the gain-force limit or None). Never writes the normal chain: its own chain is the angle
    really sent (rpf_sent / rpf_diff), which is the panda's reference while it differs from the normal one.
      - away from the wheel (|wire - wheel| growing on the normal wire's side): at most the jerk-equivalent cap from the
        last position; 0 outward on the slip-hold side; a no-hand step that keeps the side and reduces |wire| is free
      - toward the wheel: never slowed; a crossing of the wheel restarts from the wheel (B3)
      - the result is projected onto [wheel, wire_n] (the wheel rounded toward wire_n: never across it, R13) and into the
        panda window from the angle really sent; if that window cannot reach the segment, the nearest allowed angle is
        sent and the gain limit makes gain x |wire - wheel| <= the normal one (0 across the wheel) - the caller applies
        it as the final min (B2).
      - slip hold, no hand, the step outward on the held side: the wheel bound is rounded toward the inside (not toward
        wire_n) and the angle never goes further out than the angle really sent last frame, so a wheel creeping outward
        is not followed (up to 0.1 deg across the wheel to the inside, the gain then scaled so gain x |wire - wheel| is
        not above the normal one)
      - after a gain limit (fallback / hold rounding) the limit climbs back at ACIGAIN_RATE_UP_CAP_V[0] / frame from the
        limited gain (_rpf_climb; filter state only, the normal chain is untouched)
    A clone, the kill switch, an inactive wire, or no governor: the normal wire (and the chain is reset)."""
    P = CarControllerParams
    self.rpf_on = self.rpf_fb = self.rpf_hold_bound = False
    if not P.RAIN_POSTFILTER or self.p145_kind is not None:
      return wire_n, None
    if (not active or gov_can is None or not P.TX_GOVERNOR
        or not (math.isfinite(wheel) and math.isfinite(wire_n) and math.isfinite(v_ego))):
      self.rpf_f, self.rpf_diff, self.rpf_sent, self.slip_hold, self.rpf_gcap = None, False, wire_n, 0, None
      return wire_n, None
    w = min(self.rain_w, 1.0)
    rain = w >= P.RAIN_CLIMB_MIN_W
    jmax = self.params.ANGLE_LIMITS.MAX_LATERAL_JERK
    J = jmax + w * (P.RAIN_SLEW_JERK - jmax) if rain else math.inf
    if J >= P.RAIN_SLEW_OFF_JERK:
      J = math.inf                    # the rain_w decay tail: no slew (the VM conversion is stricter than the panda's)
    hold = int(hold_side) if (rain and P.RAIN_SLIP_HOLD and hold_side in (-1, 1)) else 0
    self.slip_hold = hold
    d_c, a_c, _ = gov_can
    # the panda's reference: the angle really sent last frame (a rejected echo: the measured angle, as the normal chain)
    l_c = int(round(self.rpf_sent * 10.0)) if (self.rpf_diff and not tx_rejected) else int(l_norm)
    if J == math.inf and hold == 0 and l_c == int(l_norm):
      self.rpf_f, self.rpf_diff, self.rpf_sent = None, False, wire_n
      return wire_n, self._rpf_climb(None, gain_tx)   # idle on the normal chain: the normal wire as is (dry: bit-identical)
    prev = self.rpf_f if (self.rpf_f is not None and abs(self.rpf_f * 10.0 - l_c) < 1.0) else l_c / 10.0
    if (prev - wheel) * (wire_n - wheel) < 0.0:
      prev = wheel                    # B3: the wheel crossed between them - restart from the wheel on the wire's side
    step = wire_n - prev
    away = step * (wire_n - wheel) > 0.0 and abs(wire_n - wheel) > abs(prev - wheel)
    tgt = wire_n
    hold_in = False                   # slip hold, no hand, outward on the held side: the wheel bound rounded to the inside
    if away:
      if hold != 0 and step * hold > 0.0:
        lim = 0.0                     # slip hold: no further out on the held side
        self.rpf_hold_bound = True
        hold_in = not hand
      elif not hand and prev * wire_n > 0.0 and abs(wire_n) < abs(prev):
        lim = math.inf                # R5: unwinding toward straight with no hand on is never slowed
      elif J < math.inf:
        vs = max(v_ego, 1.0)
        lim = min(math.degrees(self.VM.get_steer_from_curvature(J / vs ** 2, vs, 0)),
                  math.degrees(self.BASELINE_VM.get_steer_from_curvature(J / vs ** 2, vs, 0))) * DT_CTRL
      else:
        lim = math.inf
      if lim < abs(step):
        tgt = prev + math.copysign(lim, step)
    lo, hi = min(wheel, wire_n), max(wheel, wire_n)
    tgt = min(max(tgt, lo), hi)       # on the segment [wheel, wire_n]
    wn_c = int(round(wire_n * 10.0))
    if wire_n > wheel:
      wh_c, c = math.ceil(wheel * 10.0 - 1e-9), math.floor(tgt * 10.0 + 1e-9)   # rounded toward the wheel / the wire
      if hold_in:
        wh_c = math.floor(wheel * 10.0 + 1e-9)   # (held side +: the wheel bound rounded to the inside, never outward)
    elif wire_n < wheel:
      wh_c, c = math.floor(wheel * 10.0 + 1e-9), math.ceil(tgt * 10.0 - 1e-9)
      if hold_in:
        wh_c = math.ceil(wheel * 10.0 - 1e-9)
    else:
      wh_c = c = wn_c
    s_lo, s_hi = min(wh_c, wn_c), max(wh_c, wn_c)
    ilo, ihi = max(l_c - d_c, -a_c), min(l_c + d_c, a_c)
    g_lim = None
    if max(ilo, s_lo) <= min(ihi, s_hi):
      c = int(min(max(c, max(ilo, s_lo)), min(ihi, s_hi)))
      if hold_in:                     # never further out than the angle really sent last frame (the window holds l_c)
        c = int(max(min(c, max(l_c, s_lo)), s_lo)) if hold > 0 else int(min(max(c, min(l_c, s_hi)), s_hi))
        if gain_tx is not None:
          e_s, e_n = abs(c / 10.0 - wheel), abs(wire_n - wheel)
          if e_s > e_n + 1e-9:        # (across the wheel to the inside by < 0.1 deg: force not above the normal one)
            g_lim = math.floor(max(float(gain_tx) * e_n / e_s, 0.0) / 0.004 + 1e-6) * 0.004
      self.rpf_f = tgt
    else:
      c = ihi if ihi < s_lo else ilo  # out of reach: the nearest angle the panda allows
      self.rpf_f, self.rpf_fb = None, True
      out = c / 10.0
      if gain_tx is not None:
        e_s, e_n = abs(out - wheel), abs(wire_n - wheel)
        if (out - wheel) * (wire_n - wheel) < 0.0 or (e_n <= 1e-9 and e_s > 1e-9):
          g_lim = 0.0                 # across the wheel: no force the other way
        elif e_s > e_n + 1e-9:
          g_lim = math.floor(max(float(gain_tx) * e_n / e_s, 0.0) / 0.004 + 1e-6) * 0.004
    out = c / 10.0
    self.rpf_diff = c != wn_c
    self.rpf_on = self.rpf_diff
    self.rpf_sent = out
    if not self.rpf_diff and J == math.inf and hold == 0:
      self.rpf_f = None               # back on the normal wire with nothing to do: idle again next frame
    return out, self._rpf_climb(g_lim, gain_tx)

  def _rpf_climb(self, g_lim, gain_tx):
    """Phase 151: after a frame whose gain the rain wire filter limited, the limit climbs back at
    ACIGAIN_RATE_UP_CAP_V[0] / frame from the limited gain (one more min; no step from 0 to the normal gain). Filter
    state only (rpf_gcap); None when nothing limits. (Its kill switch RAIN_FB_CLIMB was removed in Phase 170.)"""
    P = CarControllerParams
    if self.rpf_gcap is not None:
      cap = math.floor((self.rpf_gcap + P.ACIGAIN_RATE_UP_CAP_V[0]) / 0.004 + 1e-6) * 0.004
      g_lim = cap if g_lim is None else min(g_lim, cap)
    if g_lim is not None and gain_tx is not None and float(gain_tx) > g_lim + 1e-9:
      self.rpf_gcap = g_lim
    else:
      self.rpf_gcap = None
    return g_lim

  @staticmethod
  def _lc_hold_step(st, press: bool, letgo: bool, blinker_on: bool, v_kph: float, gain, active: bool, ok: bool, xt=None,
                    side: int = 0, g_ref=None):
    """Phase 112 hold machine, one frame. st = (cap, on, fast, pending, push_age, frames); ok = Phase 114 turn gate.
    xt = Phase 122 state (floor, return rate, blinker-gap frames, side of the hold), or None = Phase 112 as before; side =
    the blinker side now (1 left, 2 right, 3 both); g_ref = the gain before the push. Returns (st, xt)."""
    P = CarControllerParams
    cap, on, fast, pend, age, fr = st
    floor, rate, gap, hside = xt if xt is not None else (P.LC_HOLD_GAIN, 0.0, 0, 0)
    deb = P.LC_HOLD_GAP_DEBOUNCE_FRAMES if xt is not None else 0
    ret = P.LC_HOLD_RETURN_S / DT_CTRL if xt is not None else 0.0
    if press:
      age = 0
      pend = not on   # a push during a hold belongs to that hold (no re-arm after its time limit)
    else:
      age = min(age + 1, 10**6)
      if age > P.LC_HOLD_PRE_FRAMES and not blinker_on:
        pend = False
    if not on and pend and blinker_on and v_kph >= P.LC_HOLD_MIN_KPH and ok:
      on, pend, fr, fast = True, False, 0, False
      if gain is not None and active:
        cap = min(cap, gain)   # from the gain on the message now (no step)
      if xt is not None:       # Phase 122 (A): the floor from the gain before the push
        ref = g_ref if g_ref is not None else (gain if (gain is not None and active) else 0.0)
        floor, rate, gap, hside = max(P.LC_HOLD_GAIN, P.LC_HOLD_FLOOR_FRAC * float(ref)), 0.0, 0, side
    if on:
      fr += 1
      if letgo:
        on, fast = False, True
      elif fr > P.LC_HOLD_MAX_FRAMES:
        on, fast = False, False
        if ret > 0:            # Phase 122 (D2): the timeout takes the quick return too
          rate = max(1.0 - cap, 0.0) / ret
      elif not blinker_on:
        if deb > 0:            # Phase 122 (D1): a short gap does not end the hold; the return runs from blinker off
          gap += 1
          if gap == 1:
            rate = max(1.0 - cap, 0.0) / ret if ret > 0 else 0.0
          if gap >= deb:
            on = False
        else:
          on, fast = False, False
          if ret > 0:          # Phase 122 (B): the quick return
            rate = max(1.0 - cap, 0.0) / ret
      elif gap > 0:            # Phase 122 (D1): the blinker is back inside the gap
        if side == hside:
          gap, fr = 0, 0       # same side: the hold resumes (a new change of a double change)
        else:
          on = False           # the other side: the hold ends, the return goes on
    if on and gap == 0:
      if cap > floor:
        cap = max(floor, cap - P.LC_HOLD_RATE_DN)
      else:                    # Phase 122 (A): a gain already below the floor at the arm comes up to it
        cap = min(floor, cap + P.ACIGAIN_RATE_UP_CAP_V[0])
    elif cap < 1.0:
      fast = fast or letgo
      if fast:
        up = P.ACIGAIN_RATE_UP_CAP_V[0]
      elif rate > 0.0:
        up = min(rate, P.ACIGAIN_RATE_UP_CAP_V[0])
      else:
        up = P.LC_HOLD_RATE_UP
      cap = min(1.0, cap + up)
    return (cap, on, fast, pend, age, fr), ((floor, rate, gap, hside) if xt is not None else None)

  def _rain_hold_ratchet(self, gain_tx, active: bool):
    """Phase 151 (review round 2, values.py RAIN_HOLD_RATCHET): the Phase 148 / 152 freeze on the real output in rain.
    With RAIN_POSTFILTER the freeze runs on the normal path (flat at 0.8 x the normal gain), and the message gain is
    min(that, the Phase 133 rain limit, the filter's limit); the rain limit can still be climbing below the flat level at
    the hold onset (a hold 0.4-0.8 s after a press release), so without this the message gain could rise during a hold.
    Armed on a hold frame (hcf_on, the normal freeze's own detection) with rain_w >= RAIN_CLIMB_MIN_W: the cap starts at the
    final message gain sent the frame before, drops at HOLD_CLIMB_DROP_RATE to 0.8 x that gain (HOLD_CLIMB_SOFT_FLAT;
    without it: stays) and follows the message gain down, so the message gain never rises during the hold. Kept to the
    let-go even if rain_w falls; after it the cap climbs back as the Phase 150 release (at least ACIGAIN_RATE_UP_CAP_V[0]
    / frame, back to the gain within HOLD_CLIMB_RETURN_FRAMES). Only min(gain, cap); no other stage reads it back. Dry
    (rain_w below RAIN_CLIMB_MIN_W at every hold frame) never arms it: bit-identical; a hold armed in rain keeps it to
    its let-go also once rain_w falls below (only lower, never above the path without it). Phase 154 (with the flat level and
    the ratchet): the release follows the normal freeze's debounced hcf_on; the cap never goes below
    HOLD_CLIMB_RATCHET_FLOOR x the final gain sent before the onset (rpf_hcf_floor); a re-grab of the normal freeze
    (hcf_regrab) brings the rain hold back on that frame with the level and floor of the hold before. Kill:
    RAIN_HOLD_RATCHET = False."""
    P = CarControllerParams
    if not (P.RAIN_HOLD_RATCHET and P.HOLD_CLIMB_FREEZE) or self.p145_kind is not None or gain_tx is None or not active:
      self.rpf_hcf_r, self.rpf_hcf_flat, self.rpf_hcf_ret = None, None, 0
      self.rpf_hcf_floor, self.rpf_hcf_rg = 0.0, None
      return gain_tx
    g = float(gain_tx)
    p154 = P.HOLD_CLIMB_SOFT and P.HOLD_CLIMB_SOFT_FLAT and P.HOLD_CLIMB_RATCHET
    if self.hcf_on:
      # Phase 154 (in rain): the normal freeze re-grabbed (same side, during the climb-back / within
      # HOLD_CLIMB_REGRAB_FRAMES) - the rain hold comes back on this frame with the level and floor of the hold before,
      # from the current cap (the final gain sent the frame before, not above the climb-back cap, not below the floor)
      if (p154 and self.hcf_frames == 1 and bool(getattr(self, 'hcf_regrab', False))
          and self.rpf_hcf_rg is not None):
        self.rpf_hcf_flat, self.rpf_hcf_floor = self.rpf_hcf_rg
        _last = max(self.rpf_hcf_floor, math.floor(float(self.aci_gain_wire) / 0.004 + 1e-6) * 0.004)
        self.rpf_hcf_r = _last if self.rpf_hcf_r is None else min(self.rpf_hcf_r, _last)
        self.rpf_hcf_ret = 0
      if self.hcf_frames == 1:
        self.rpf_hcf_rg = None
      if self.rpf_hcf_r is None and self.rain_w >= P.RAIN_CLIMB_MIN_W:   # the output stage's own rain threshold
        _last = float(self.aci_gain_wire)      # the final message gain sent the frame before the onset
        self.rpf_hcf_r = math.floor(_last / 0.004 + 1e-6) * 0.004
        self.rpf_hcf_flat = (math.floor(P.HOLD_CLIMB_SCALE * _last / 0.004 + 1e-6) * 0.004
                             if (P.HOLD_CLIMB_SOFT and P.HOLD_CLIMB_SOFT_FLAT) else None)
        # Phase 154: the floor, from the same gain (0 without Phase 154: follows the gain all the way down)
        self.rpf_hcf_floor = (math.floor(P.HOLD_CLIMB_RATCHET_FLOOR * _last / 0.004 + 1e-6) * 0.004 if p154 else 0.0)
        self.rpf_hcf_ret = 0
      if self.rpf_hcf_r is None:
        return gain_tx
      if self.rpf_hcf_flat is not None:
        _down = math.floor((self.rpf_hcf_r - P.HOLD_CLIMB_DROP_RATE) / 0.004 + 1e-6) * 0.004
        self.rpf_hcf_r = min(self.rpf_hcf_r, max(self.rpf_hcf_flat, _down))
      # follows the gain down: no rise back while held (Phase 154: not below the floor; the message gain still follows
      # a lower gain_tx: min(gain_tx, cap))
      self.rpf_hcf_r = min(self.rpf_hcf_r, max(self.rpf_hcf_floor, g) if self.rpf_hcf_floor > 0.0 else g)
    elif self.rpf_hcf_r is not None:
      if self.rpf_hcf_flat is not None and p154 and P.HOLD_CLIMB_REGRAB_FRAMES > 0:
        self.rpf_hcf_rg = (self.rpf_hcf_flat, self.rpf_hcf_floor)   # Phase 154: kept for a re-grab
      self.rpf_hcf_flat = None
      if not P.HOLD_CLIMB_RELEASE_RAMP or self.rpf_hcf_ret >= P.HOLD_CLIMB_RETURN_FRAMES or g <= self.rpf_hcf_r + 1e-9:
        self.rpf_hcf_r, self.rpf_hcf_ret = None, 0
        return gain_tx
      left = max(1, P.HOLD_CLIMB_RETURN_FRAMES - 2 - self.rpf_hcf_ret)
      step = max(P.ACIGAIN_RATE_UP_CAP_V[0], (g - self.rpf_hcf_r) / left)
      self.rpf_hcf_r = min(1.0, math.ceil((self.rpf_hcf_r + step) / 0.004 - 1e-6) * 0.004)
      self.rpf_hcf_ret += 1
      if g <= self.rpf_hcf_r + 1e-9:
        self.rpf_hcf_r, self.rpf_hcf_ret = None, 0
        return gain_tx
    else:
      return gain_tx
    if g > self.rpf_hcf_r + 1e-9:
      self.hcf_bound = True
      return self.rpf_hcf_r
    return gain_tx

  def _hold_climb_freeze(self, gain_tx, active: bool, tq_raw: float, err: float, eps_press: bool, hod: int, cnt=None):
    """Phase 148 (values.py HOLD_CLIMB_*): a cap on the message gain while a hand holds against op below the press
    threshold. tq_raw = raw column torque; err = op's normal wire (tx_angle, before the Phase 106 fade) - wheel, the side
    op pulls to; hod = the CarState capacitive HOD state (Phase 99, -1 unknown). The run counts frames with raw |torque|
    >= HOLD_CLIMB_NM pushing against err's sign (|err| >= HOLD_CLIMB_MIN_DEG) and no EPS press flag; at
    HOLD_CLIMB_FRAMES (HOLD_CLIMB_FRAMES_HOD0 while HOD reads 0) the cap is set to the gain sent last frame and follows
    the gain down (never up), and after HOLD_CLIMB_DECAY_FRAMES it is lowered at HOLD_CLIMB_DECAY_RATE toward
    HOLD_CLIMB_FLOOR. Raw |torque| below HOLD_CLIMB_RELEASE_NM ends it and the cap climbs back at the 37a rise cap (in
    rain no faster than the Phase 133 rate of this frame) until the gain is under it (HOLD_CLIMB_RELEASE_RAMP; False:
    the cap is dropped on the let-go frame). Applied last (after the Phase 145 guard and the Phase 133 rain limit):
    only min(gain, cap), and no other limit reads it back. A Phase 145 clone does not run it. Phase 204: cnt = err in
    0.1 deg counts for the count-form instance (_hold_climb_counts): the run then counts |cnt| >= HOLD_CLIMB_MIN_DEG in
    counts with the side from cnt; None (every other caller): the float comparison of err, as before."""
    P = CarControllerParams
    self.hcf_bound = False
    if not P.HOLD_CLIMB_FREEZE or self.p145_kind is not None:
      return gain_tx                  # (a Phase 145 clone is the path without the freeze)
    if gain_tx is None or not active:
      self.hcf_run, self.hcf_on, self.hcf_frames, self.hcf_cap, self.hcf_ret, self.hcf_flat = 0, False, 0, None, 0, None
      self.hcf_low, self.hcf_floor, self.hcf_since, self.hcf_rg, self.hcf_sgn = 0, None, 0, None, 0.0   # (Phase 154)
      self.hcf_regrab = False
      return gain_tx
    if P.HOLD_CLIMB_SOFT:
      return self._hold_climb_soft(gain_tx, tq_raw, err, eps_press, hod, cnt)
    t = tq_raw if math.isfinite(tq_raw) else 0.0
    e = err if math.isfinite(err) else 0.0
    a = abs(t)
    if cnt is None:
      opp = a >= P.HOLD_CLIMB_NM and abs(e) >= P.HOLD_CLIMB_MIN_DEG and t * e < 0.0 and not eps_press
    else:                             # Phase 204: the gap and the side in 0.1 deg counts
      opp = a >= P.HOLD_CLIMB_NM and abs(cnt) >= P.HOLD_CLIMB_MIN_DEG * 10.0 - 1e-6 and t * cnt < 0.0 and not eps_press
    self.hcf_run = min(self.hcf_run + 1, 10**6) if opp else 0
    if self.hcf_on and a < P.HOLD_CLIMB_RELEASE_NM:
      self.hcf_on, self.hcf_frames = False, 0
      if not P.HOLD_CLIMB_RELEASE_RAMP:
        self.hcf_cap = None           # instant release: this let-go frame already gets the uncapped gain (a step)
    elif not self.hcf_on and self.hcf_run >= (P.HOLD_CLIMB_FRAMES_HOD0 if hod == 0 else P.HOLD_CLIMB_FRAMES):
      self.hcf_on, self.hcf_frames = True, 0
      _last = math.floor(float(self.aci_gain_wire) / 0.004 + 1e-6) * 0.004
      self.hcf_cap = _last if self.hcf_cap is None else min(self.hcf_cap, _last)
    if self.hcf_on:
      self.hcf_frames = min(self.hcf_frames + 1, 10**6)
      # a ratchet: follows a falling gain - this frame's, and the one sent last frame (after the Phase 145 / 133 limits)
      self.hcf_cap = min(self.hcf_cap, math.floor(min(float(gain_tx), float(self.aci_gain_wire)) / 0.004 + 1e-6) * 0.004)
      if self.hcf_frames > P.HOLD_CLIMB_DECAY_FRAMES and self.hcf_cap > P.HOLD_CLIMB_FLOOR:
        self.hcf_cap = max(P.HOLD_CLIMB_FLOOR, math.floor((self.hcf_cap - P.HOLD_CLIMB_DECAY_RATE) / 0.004 + 1e-6) * 0.004)
    elif self.hcf_cap is not None:
      if gain_tx <= self.hcf_cap + 1e-9:
        self.hcf_cap = None           # the gain is under the cap: done
      else:
        up = math.floor((self.hcf_cap + P.ACIGAIN_RATE_UP_CAP_V[0]) / 0.004 + 1e-6) * 0.004
        if self.rain_lim_rate is not None:   # in rain no faster than the Phase 133 rate (as that limit rounds its step)
          up = min(up, round((self.hcf_cap + self.rain_lim_rate) / 0.004) * 0.004)
        self.hcf_cap = min(1.0, up)
    if self.hcf_cap is not None and gain_tx > self.hcf_cap + 1e-9:
      self.hcf_bound = True
      return self.hcf_cap
    return gain_tx

  def _hold_climb_soft(self, gain_tx, tq_raw: float, err: float, eps_press: bool, hod: int, cnt=None):
    """Phase 150 (values.py HOLD_CLIMB_SOFT): the Phase 148 freeze with the same onset / release, but at most about
    20 % lower. While on: cap = max(HOLD_CLIMB_SCALE x gain_tx, cap - HOLD_CLIMB_DROP_RATE) from the gain sent the frame
    before the onset (it follows gain_tx up once there). Release: the cap climbs by max(0.04, gap / frames left) to
    gain_tx and is dropped when the gain is under it, HOLD_CLIMB_RETURN_FRAMES after the release frame at the latest.
    Only min(gain_tx, cap). Phase 152 (HOLD_CLIMB_SOFT_FLAT): at the onset hcf_flat = HOLD_CLIMB_SCALE x the gain sent the
    frame before; while on the cap moves down at HOLD_CLIMB_DROP_RATE to hcf_flat and never rises (the message gain still
    follows a lower gain_tx: min(gain_tx, cap)); the release climb-back is the same, without the HOLD_CLIMB_SCALE x gain_tx
    floor (with a fixed level that floor would step up on the let-go frame). Phase 153 (HOLD_CLIMB_RATCHET, with the flat
    level): while on, the cap also follows gain_tx down every frame (min(cap, floor(gain_tx))), so the message gain never
    rises while the freeze is on; the release is unchanged. Phase 154 (with the flat level and the ratchet): the release
    needs raw |torque| < HOLD_CLIMB_RELEASE_NM for HOLD_CLIMB_RELEASE_FRAMES frames in a row or < HOLD_CLIMB_RELEASE_HARD_NM
    once (else the freeze stays on); the ratchet never goes below HOLD_CLIMB_RATCHET_FLOOR x the gain sent the frame before
    the onset (hcf_floor; the message gain still follows a lower gain_tx); an opposing hold on the same side during the
    climb-back or within HOLD_CLIMB_REGRAB_FRAMES after the release re-enters the freeze on that frame from the current cap
    (the gain sent the frame before, not above the climb-back cap, not below the floor) with the same level and floor.
    Phase 204: cnt as in _hold_climb_freeze (None: the float comparison of err)."""
    P = CarControllerParams
    t = tq_raw if math.isfinite(tq_raw) else 0.0
    e = err if math.isfinite(err) else 0.0
    a = abs(t)
    if cnt is None:
      opp = a >= P.HOLD_CLIMB_NM and abs(e) >= P.HOLD_CLIMB_MIN_DEG and t * e < 0.0 and not eps_press
    else:                             # Phase 204: the gap and the side in 0.1 deg counts
      opp = a >= P.HOLD_CLIMB_NM and abs(cnt) >= P.HOLD_CLIMB_MIN_DEG * 10.0 - 1e-6 and t * cnt < 0.0 and not eps_press
    self.hcf_run = min(self.hcf_run + 1, 10**6) if opp else 0
    g = float(gain_tx)
    tgt = math.floor(P.HOLD_CLIMB_SCALE * g / 0.004 + 1e-6) * 0.004    # the lowest the cap goes this frame
    p154 = P.HOLD_CLIMB_SOFT_FLAT and P.HOLD_CLIMB_RATCHET   # Phase 154 acts on the Phase 153 freeze only
    if self.hcf_on:                   # Phase 154: the release debounce (frames in a row below the release level)
      self.hcf_low = min(self.hcf_low + 1, 10**6) if a < P.HOLD_CLIMB_RELEASE_NM else 0
    elif self.hcf_rg is not None:     # Phase 154: the re-grab window after a release
      self.hcf_since = min(self.hcf_since + 1, 10**6)
      if self.hcf_cap is None and self.hcf_since > P.HOLD_CLIMB_REGRAB_FRAMES:
        self.hcf_rg = None
    if self.hcf_on and a < P.HOLD_CLIMB_RELEASE_NM and (not p154 or self.hcf_low >= P.HOLD_CLIMB_RELEASE_FRAMES
                                                        or a < P.HOLD_CLIMB_RELEASE_HARD_NM):
      if p154 and P.HOLD_CLIMB_REGRAB_FRAMES > 0:
        self.hcf_rg, self.hcf_since = (self.hcf_flat, self.hcf_floor, self.hcf_sgn), 0
      self.hcf_on, self.hcf_frames, self.hcf_ret, self.hcf_flat = False, 0, 0, None
      self.hcf_low, self.hcf_floor = 0, None
      if not P.HOLD_CLIMB_RELEASE_RAMP:
        self.hcf_cap = None           # instant release (a step of at most ~20 %; with the flat level more)
    elif not self.hcf_on and opp and p154 and self.hcf_rg is not None and t * self.hcf_rg[2] > 0.0:
      # Phase 154: the hand is back (the same side) during the climb-back / within HOLD_CLIMB_REGRAB_FRAMES: frozen again
      # on this frame, from the current cap, with the level and floor of the hold before (not reset)
      self.hcf_on, self.hcf_frames, self.hcf_ret, self.hcf_low, self.hcf_regrab = True, 0, 0, 0, True
      self.hcf_flat, self.hcf_floor, self.hcf_sgn = self.hcf_rg
      # the cap: the gain sent last frame (and not above the climb-back cap) but, like the ratchet, not below the floor
      _last = max(self.hcf_floor or 0.0, math.floor(float(self.aci_gain_wire) / 0.004 + 1e-6) * 0.004)
      self.hcf_cap = _last if self.hcf_cap is None else min(self.hcf_cap, _last)
      self.hcf_rg = None
    elif not self.hcf_on and self.hcf_run >= (P.HOLD_CLIMB_FRAMES_HOD0 if hod == 0 else P.HOLD_CLIMB_FRAMES):
      self.hcf_on, self.hcf_frames, self.hcf_ret, self.hcf_low, self.hcf_rg = True, 0, 0, 0, None
      self.hcf_regrab = False
      self.hcf_sgn = 1.0 if t > 0.0 else -1.0
      _last = math.floor(float(self.aci_gain_wire) / 0.004 + 1e-6) * 0.004
      self.hcf_cap = _last if self.hcf_cap is None else min(self.hcf_cap, _last)
      if P.HOLD_CLIMB_SOFT_FLAT:      # Phase 152: the level is set once, from the gain sent the frame before the onset
        self.hcf_flat = math.floor(P.HOLD_CLIMB_SCALE * float(self.aci_gain_wire) / 0.004 + 1e-6) * 0.004
      # Phase 154: the ratchet's floor, from the same gain (0: the Phase 153 ratchet)
      self.hcf_floor = math.floor(P.HOLD_CLIMB_RATCHET_FLOOR * float(self.aci_gain_wire) / 0.004 + 1e-6) * 0.004
    if self.hcf_on:
      self.hcf_frames = min(self.hcf_frames + 1, 10**6)
      _down = math.floor((self.hcf_cap - P.HOLD_CLIMB_DROP_RATE) / 0.004 + 1e-6) * 0.004
      if self.hcf_flat is not None:   # Phase 152: down to the fixed level, never up
        self.hcf_cap = min(self.hcf_cap, max(self.hcf_flat, _down))
        if P.HOLD_CLIMB_RATCHET:      # Phase 153: a lower gain becomes the new cap (the gain sent this frame)
          # Phase 154: never below the floor (the message gain still follows a lower gain_tx: min(gain_tx, cap))
          self.hcf_cap = min(self.hcf_cap, max(self.hcf_floor or 0.0, math.floor(g / 0.004 + 1e-6) * 0.004))
      else:
        self.hcf_cap = max(tgt, _down)
    elif self.hcf_cap is not None:
      if self.hcf_ret >= P.HOLD_CLIMB_RETURN_FRAMES or g <= self.hcf_cap + 1e-9:
        self.hcf_cap = None           # back to the gain without the freeze (0.2 s after the release at the latest)
      else:
        left = max(1, P.HOLD_CLIMB_RETURN_FRAMES - 2 - self.hcf_ret)
        step = max(P.ACIGAIN_RATE_UP_CAP_V[0], (g - self.hcf_cap) / left)
        _lo = 0.0 if P.HOLD_CLIMB_SOFT_FLAT else tgt   # (Phase 152: no step up to 0.8 x gain_tx on the let-go)
        self.hcf_cap = min(1.0, max(_lo, math.ceil((self.hcf_cap + step) / 0.004 - 1e-6) * 0.004))
        self.hcf_ret += 1
        if g <= self.hcf_cap + 1e-9:
          self.hcf_cap = None
    if self.hcf_cap is not None and g > self.hcf_cap + 1e-9:
      self.hcf_bound = True
      return self.hcf_cap
    return gain_tx

  def _hold_climb_counts(self, gain_in, active: bool, tq_raw: float, err: float, eps_press: bool, hod: int) -> None:
    """Phase 204 (values.py HOLD_CLIMB_COUNTS): one frame of the count-form instance of the freeze. The float32 wheel
    sensor decides the float comparison of the run when the gap is exactly HOLD_CLIMB_MIN_DEG (5 counts read 0.4999998
    or 0.5000002), so the run restarts on some wheel values and the freeze starts late or not at all. This runs
    _hold_climb_freeze a second time on its own registers (hcc_st) with the gap rounded to 0.1 deg counts (both angles
    are grid values on the car, so the rounded difference is the difference of their counts), from the same inputs as
    the call before it: gain_in = the gain that call got, its own gain of the frame before (hcc_last) in place of
    aci_gain_wire. The registers of the freeze proper, hcf_bound and aci_gain_wire are put back, so that freeze and
    everything that reads it are as with the switch off. Result: hcc_cap, applied as the last min on the message gain
    in create_canfd_msgs. A Phase 145 clone does not run it."""
    P = CarControllerParams
    if not (P.HOLD_CLIMB_COUNTS and P.HOLD_CLIMB_FREEZE) or self.p145_kind is not None:
      return
    cnt = int(round(err * 10.0)) if math.isfinite(err) else 0
    _sv = (self.hcf_run, self.hcf_on, self.hcf_frames, self.hcf_cap, self.hcf_ret, self.hcf_flat, self.hcf_low,
           self.hcf_floor, self.hcf_since, self.hcf_rg, self.hcf_sgn, self.hcf_regrab)
    _sb, _sw = self.hcf_bound, self.aci_gain_wire
    (self.hcf_run, self.hcf_on, self.hcf_frames, self.hcf_cap, self.hcf_ret, self.hcf_flat, self.hcf_low,
     self.hcf_floor, self.hcf_since, self.hcf_rg, self.hcf_sgn, self.hcf_regrab) = self.hcc_st
    self.aci_gain_wire = self.hcc_last
    try:
      _g = self._hold_climb_freeze(gain_in, active, tq_raw, err, eps_press, hod, cnt)
      self.hcc_st = (self.hcf_run, self.hcf_on, self.hcf_frames, self.hcf_cap, self.hcf_ret, self.hcf_flat, self.hcf_low,
                     self.hcf_floor, self.hcf_since, self.hcf_rg, self.hcf_sgn, self.hcf_regrab)
      self.hcc_cap = self.hcf_cap
      self.hcc_last = _g if _g is not None else 0.0
    finally:
      (self.hcf_run, self.hcf_on, self.hcf_frames, self.hcf_cap, self.hcf_ret, self.hcf_flat, self.hcf_low,
       self.hcf_floor, self.hcf_since, self.hcf_rg, self.hcf_sgn, self.hcf_regrab) = _sv
      self.hcf_bound, self.aci_gain_wire = _sb, _sw

  def _ay_lift(self, gain_tx, active: bool):
    """Phase 176: the message gain of a keep frame (or of the kept path's way back down): max(gain_tx, the kept path's
    gain) when the kept path runs (ay_sh), the frame is active, gain_tx is the gain path's own gain (aci_gain_last: no cap,
    lead or handover changed it this frame) and no cap or climb-back of the chain is engaged; gain_tx otherwise. Writes
    no state the chain reads; clears SF_ACCEL_YIELD on a lifted frame (telemetry)."""
    P = CarControllerParams
    self.ay_lifted = False
    if not active:
      self.ay_sh = None             # (a passive frame: the kept path starts again from the build's state)
    if self.ay_sh is None or gain_tx is None or not active or abs(gain_tx - self.aci_gain_last) > 1e-9:
      return gain_tx
    for k in ('hcf_cap', 'p138_cap', 'wire_gain_cap', 'fr_gain_cap', 'ap_after_cap', 'vmr_after_cap', 'lsg_after_cap',
              'mzc_gain_cap', 'cc_gain_cap'):   # (cc_gain_cap: the Phase 162 step's own climb-back after a hand cut)
      if getattr(self, k, None) is not None:
        return gain_tx
    for k in ('fr_on', 'fr_hold', 'fr_after', 'mh_on', 'ant_capped', 'hcf_on', 'rain_active', 'rain_lim_on'):
      if getattr(self, k, False):
        return gain_tx
    if float(getattr(self, 'rain_w', 0.0) or 0.0) >= P.RAIN_CLIMB_MIN_W:
      return gain_tx
    caps = [getattr(self, k, 1.0) for k in ('ey_cap', 'lc_cap', 'lc_tg_cap')]
    caps += [st[0] for st in (getattr(self, k, None) for k in ('eym', 'cym', 'lc_sa')) if st]
    if min(caps) < 1.0 - 1e-9:
      return gain_tx
    g = min(1.0, self.ay_sh[0])
    # a lift never raises the message faster than the gain path's own rise cap (37a, on the 0.004 grid) from the last
    # message: when a blocker above clears, the message climbs back from the build's gain instead of jumping to the kept
    # path's (integration review: up to +0.5 in one frame after an armed fast-return lead or a cap released)
    if self.ay_msg_last is None:
      return gain_tx
    g = min(g, max(gain_tx, math.floor((self.ay_msg_last + P.ACIGAIN_RATE_UP_CAP_V[0]) / 0.004 + 1e-6) * 0.004))
    if g > gain_tx + 1e-9:
      self.ay_lifted = True
      self.steer_debug_flags &= ~SF_ACCEL_YIELD
      return g
    return gain_tx

  def _ey_step(self, st, a: float, press: bool, gate: bool, nm):
    """Phase 111 / 129: one frame of the early-yield machine on st = (cap, hold, quiet, post) with the start table nm.
    Since Phase 165 the one implementation: the Phase 111 block of _gain_caps (nm = EARLY_YIELD_NM) calls it too."""
    P = CarControllerParams
    cap, hold, quiet, post = st
    quiet = min(quiet + 1, 10**6) if a < nm[0] else 0
    if press:
      post = True
    elif quiet >= P.EARLY_YIELD_QUIET_FRAMES:
      post = False
    # after a press, a let-go (Phase 104's: raw below FAST_RETURN_NM or falling) is Phase 104 / 108's release: the cap
    # gets out of the way at the 37a rise cap. A hand that stays heavy after the press keeps the normal tracking (a
    # fast rise there pumps against a hand hovering at the flag).
    letgo_post = post and not press and (a < P.FAST_RETURN_NM or bool(getattr(self, 'fr_falling', False)))
    if quiet >= P.EARLY_YIELD_QUIET_FRAMES or letgo_post:
      hold, cap = 0, min(1.0, cap + P.EARLY_YIELD_RATE_FAST)   # the hand is gone / letting go after a press
    else:
      tgt = math.floor(float(_interp(a, nm, P.EARLY_YIELD_GAIN)) / 0.004 + 1e-6) * 0.004 if gate else 1.0
      if tgt < cap:
        cap, hold = max(tgt, cap - P.EARLY_YIELD_RATE_DN), 0
      else:                                  # peak hold, then the slow rise (also out of the gate: no gate-edge pumping)
        hold += 1
        if hold >= P.EARLY_YIELD_HOLD_FRAMES:
          cap = min(tgt, cap + P.EARLY_YIELD_RATE_UP)
    return (cap, hold, quiet, post)

  def _lc_soft_arm_step(self, CS, tq_raw: float, letgo: bool, blinker_on: bool, side: int, v_kph: float, gain,
                        active: bool) -> None:
    """Phase 127 (values.py LC_HOLD_SOFT_ARM_*): a separate copy of the gated Phase 112 / 114 / 122 machine, armed by a
    soft push toward the blinker side instead of a press. Its cap (self.lc_sa[0]) only enters the final min() of
    _gain_caps, so it can only lower the gain; nothing else reads it."""
    P = CarControllerParams
    if P.LC_HOLD_SOFT_ARM_NM <= 0.0:
      self.lc_sa, self.lc_sa_xt, self.lc_sa_cnt, self.lc_sa_done = (1.0, False, False, False, 10**6, 0), (0.0, 0.0, 0, 0), 0, False
      self.lc_sa_off = 0
      return
    t = tq_raw if math.isfinite(tq_raw) else 0.0
    toward = (side == 1 and t >= P.LC_HOLD_SOFT_ARM_NM) or (side == 2 and t <= -P.LC_HOLD_SOFT_ARM_NM)
    self.lc_sa_cnt = self.lc_sa_cnt + 1 if (blinker_on and toward) else 0
    self.lc_sa_off = 0 if blinker_on else min(self.lc_sa_off + 1, 10**6)
    if self.lc_sa_off >= max(1, P.LC_HOLD_GAP_DEBOUNCE_FRAMES):
      self.lc_sa_done = False   # a new blinker episode (off for longer than a lamp gap) may arm once more
    _w = float(CS.out.steeringAngleDeg)
    # the push counts only on a frame that may arm: once per episode, fast enough, wheel near centre (no junction turn)
    push = (self.lc_sa_cnt >= P.LC_HOLD_SOFT_ARM_FRAMES and not self.lc_sa_done and v_kph >= P.LC_HOLD_SOFT_ARM_MIN_KPH
            and math.isfinite(_w) and abs(_w) < P.LC_HOLD_SOFT_ARM_MAX_DEG)
    ok = self.lc_edge_kph >= P.LC_HOLD_TURN_EDGE_KPH and self.lc_turn_age > P.LC_HOLD_TURN_FRAMES
    st, xt = self._lc_hold_step(self.lc_sa, push, letgo, blinker_on, v_kph, gain, active, ok,
                                self.lc_sa_xt, side, self.lc_g_ref)
    if not st[1]:
      st = st[:3] + (False,) + st[4:]   # no pending arm: it arms on the push frame or not at all
    else:
      self.lc_sa_done = True
    self.lc_sa = st
    if xt is not None:
      self.lc_sa_xt = xt

  def _letgo_lift(self, CC, clean, grip, tqa, turn, kph, req, wheel, scen_ok):
    """Phase 264 (values.py LETGO_LIFT_*): while the angle-passive latch or the low-speed grip latch holds op passive after
    a clean let-go, lift only the passivity once the request lies beside the PRESENT wheel. The latches and their
    counters run on; the first frame that breaks a condition is passive again and gets the latch's own state back.
    Returns True while op steers under a held latch."""
    P = CarControllerParams
    self.lgl_bl_age = 0 if (turn or CC.leftBlinker or CC.rightBlinker or self.lc_on) else min(self.lgl_bl_age + 1, 10**6)
    if self.lgl_wheel is None:
      self.lgl_wheel = deque(maxlen=P.LETGO_LIFT_RATE_FRAMES + 1)
    self.lgl_wheel.append(wheel)
    if self.lgl_req is None or req is None:
      self.lgl_req = deque(maxlen=P.LETGO_LIFT_REQ_FRAMES + 1)
    if req is not None:
      self.lgl_req.append(req)
    # (the request moves in steps: its fall toward straight counts at once and fades out)
    if self.lgl_go and self.lgl_did:
      self.lgl_fall = max(self._letgo_back(wheel), self.lgl_fall * P.LETGO_LIFT_LEAD_FADE, 0.0)
      lead = min(max(self.lgl_fall - P.LETGO_LIFT_LEAD_DPS, 0.0) * P.LETGO_LIFT_LEAD_S, P.LETGO_LIFT_LEAD_DEG)
      self.lgl_lead = min(max(lead, self.lgl_lead - P.LETGO_LIFT_LEAD_STEP), self.lgl_lead + P.LETGO_LIFT_LEAD_STEP)
    else:
      self.lgl_fall = self.lgl_lead = 0.0
    self.lgl_aim = None
    lat = bool(CC.latActive)
    self.lgl_drop = False
    held = (self.angle_passive_active and not self.ap_early_out) or self.low_speed_cam_latched
    if self.lgl_win and not self.ap_after_armed and self.ap_after_left <= 0 and self.lgl_yield is None:
      self.lgl_win, self.lgl_go, self.lgl_force, self.lgl_away = False, False, None, 1.0
    if not clean:
      self.lgl_done = False
    if grip or (tqa >= P.FAST_RETURN_NM and not self.fr_falling):
      self.lgl_go = self.lgl_did = False      # a hand (a blinker is none)
    if not lat or not (self.angle_passive_active or self.low_speed_cam_latched):
      self.lgl_open = False       # both latches are gone: the aftermath window starts
    if not lat or (self.lgl_on and not held):
      self.lgl_on, self.lgl_save, self.lgl_run = False, None, 0
      return False
    if not held:
      return False
    ok = (clean and tqa < P.LETGO_LIFT_NM and req is not None and not self.lc_on
          and P.LETGO_LIFT_MIN_KPH <= kph and not self.parking_mode_active and not self.was_in_reverse
          and not self.lat_ungranted and self.vm_reject_consecutive_frames == 0
          and not (self.in_low_speed_zone and not (self.low_speed_scen_ok and scen_ok)))
    if ok:
      side = math.copysign(1.0, req)
      ran = -side * (wheel - self.lgl_wheel[0]) / (max(len(self.lgl_wheel) - 1, 1) * DT_CTRL)   # deg/s away from the request
      self.lgl_run = self.lgl_run + 1 if ran > P.LETGO_LIFT_RUN_PER_S * abs(wheel) + P.LETGO_LIFT_RUN_DPS else 0
      ok = side * wheel > -P.LETGO_LIFT_CROSS_DEG and self.lgl_run < P.LETGO_LIFT_RUN_FRAMES
      # (a wheel beyond the vehicle-model limit: the latch would end into the reject passive, the lift would not)
      ok = ok and abs(wheel) <= min(get_max_angle_vm(max(kph * CV.KPH_TO_MS, 1.0), m, self.params) for m in (self.VM, self.BASELINE_VM))
    if not self.lgl_on:
      if not (ok and not self.lgl_done and self.fr_quiet >= P.FAST_RETURN_FRAMES and kph < P.LETGO_LIFT_MAX_KPH
              and abs(req) >= P.LETGO_LIFT_MIN_DEG
              and -P.LETGO_LIFT_BEHIND_DEG <= side * (req - wheel) <= float(_interp(kph, P.LETGO_LIFT_SPEEDS_KPH, P.LETGO_LIFT_AHEAD_V))):
        return False
      self.lgl_save, self.lgl_from = (self.fr_episode, self.fr_restarts, self.mh_armed), abs(wheel)
      self.lgl_on = self.lgl_did = self.lgl_go = self.lgl_open = self.lgl_win = self.ap_after_armed = True
      # (from the force of the last frame: 0 after a passive one)
      self.lgl_force, self.lgl_yield, self.lgl_fall, self.lgl_away = self.mh_gain_last * abs(self.tx_angle_last - wheel), None, 0.0, None
    elif not ok:
      # passive again: what the held latch would have kept (the lead and the handover not used, the gain path at 0)
      ep, rs, mh = self.lgl_save
      if not grip:
        self.fr_episode, self.fr_restarts, self.mh_armed = ep, rs, mh
      self.fr_on = self.fr_hold = self.fr_after = False
      self.fr_gain_cap = None
      self.aci_gain_last = self.aci_gain_ref = self.ant_sh_last = self.ant_sh_ref = 0.0
      self.lgl_drop = True
      self.lgl_on, self.lgl_open, self.lgl_save, self.lgl_run, self.lgl_done = False, False, None, 0, clean
      self.lgl_force = None
      return False
    return True

  def _letgo_back(self, wheel: float) -> float:
    """The one measure of a falling request in the let-go window (the lead of a lift, the hold of the message's first stage):
    deg/s the request goes back toward straight on the wheel's side, over the kept requests (LETGO_LIFT_REQ_FRAMES)."""
    q = self.lgl_req
    return math.copysign(1.0, wheel) * (q[0] - q[-1]) / (max(len(q) - 1, 1) * DT_CTRL) if q else 0.0

  def _letgo_yield(self, gain, gap, wheel, sending):
    """Phase 264 (values.py LETGO_LIFT_YIELD_*): the message gain while the wheel stands outside the place a falling request
    leads it to and the bus angle (rate window) cannot pull it there faster than it returns by itself: down. Only lowers."""
    P = CarControllerParams
    if gain is None or not sending or not self.lgl_go or not self.lgl_req or P.LETGO_LIFT_LEAD_S <= 0.0:
      self.lgl_yield = None
      return gain
    side, req = math.copysign(1.0, wheel), self.lgl_req[-1]
    want = 1.0
    if self.lgl_lead > 0.0:
      u = self.lgl_wheel
      run = max(side * (wheel - u[0]) / (max(len(u) - 1, 1) * DT_CTRL), 0.0)     # deg/s, the wheel outward
      out = side * wheel + run * P.LETGO_LIFT_YIELD_RUN_S - max(side * req - self.lgl_lead, 0.0)
      pull = gain * max(-side * gap, 0.0) / max(abs(wheel), 1.0)
      want -= float(_interp(out, P.LETGO_LIFT_YIELD_DEG, [0.0, 1.0])) * float(_interp(pull, P.LETGO_LIFT_YIELD_PULL, [1.0, 0.0]))
    last = gain if self.lgl_yield is None else self.lgl_yield
    up = P.LETGO_LIFT_YIELD_UP[int(gap * wheel < 0.0)]
    want = min(max(want, last - P.LETGO_LIFT_YIELD_DN), last + up)
    if want >= gain:
      self.lgl_yield = None
      return gain
    self.lgl_yield = want
    return math.floor(want / 0.004 + 1e-6) * 0.004

  def _letgo_force(self, gain, gap, sending, wheel=0., blinker=0):
    """Phase 264: the message gain so that gain x |bus - wheel| of a lift grows by LETGO_LIFT_FORCE_STEP a frame at most and
    stays within LETGO_LIFT_FORCE_MAX while a latch is held; afterwards the step limit alone runs until it no longer binds,
    by LETGO_LIFT_TURN_STEP from twice that force on (a wheel pulled out faster cannot turn back with the request).
    A blinker / lane change after a hand while a cut lead still stands out: from LETGO_LIFT_FORCE_TURN on by
    LETGO_LIFT_TURN_STEP a frame (a fixed limit would hold itself: a force too small to bring the wheel to the lead never
    ends the lead). First the two gain limits: the yield above, and the one of a blinker away from the held side."""
    P = CarControllerParams
    gain = self._letgo_yield(gain, gap, wheel, sending)
    if self.lgl_yield is not None and self.lgl_force is None and gain is not None:
      self.lgl_force = gain * abs(gap)     # (the force comes back by LETGO_LIFT_FORCE_STEP a frame after it)
    # a blinker away from the held side: the gain that pulls the wheel outward goes down to LETGO_LIFT_AWAY_GAIN
    away = self.lgl_go and ((wheel < 0.0 and blinker == 1) or (wheel > 0.0 and blinker == -1))
    if self.lgl_away is None:           # (a lift under a blinker that was on already starts there)
      self.lgl_away = P.LETGO_LIFT_AWAY_GAIN if away else 1.0
    self.lgl_away = (max(self.lgl_away - P.LETGO_LIFT_AWAY_STEP, P.LETGO_LIFT_AWAY_GAIN) if away
                     else min(self.lgl_away + P.LETGO_LIFT_AWAY_STEP, 1.0))
    if gain is not None and gap * wheel > 0.0 and gain > self.lgl_away:
      gain = math.floor(self.lgl_away / 0.004 + 1e-6) * 0.004
    # a bus angle that pulls the wheel away from straight, further than the request (or the led angle) stands (the rate window
    # or a cut lead under a blinker holds it there): the force of that place at most, by more leads less while a latch is held
    over = False
    if (gain is not None and sending and (self.lgl_go or self.lgl_bl_age <= P.LETGO_LIFT_BLINKER_FRAMES) and self.lgl_req
        and P.LETGO_LIFT_LEAD_S > 0.0 and gap * (wheel + gap) > 0.0):
      side = math.copysign(1.0, gap)      # (the way it pulls, not the wheel's sign: that one flips as the wheel crosses straight)
      free = side * ((self.lgl_req[-1] if self.lgl_aim is None else self.lgl_aim) - wheel) + P.LETGO_LIFT_AIM_DEG
      if self.lgl_on and self.lgl_aim is not None:
        # (a wheel that is only now pulled outward would meet the request coming back; a big angle returns fast by itself. The
        # angle at the lift, not the present one: a wheel that falls inside would lose its hold and fall further)
        free -= float(_interp(self.lgl_from, P.LETGO_LIFT_AIM_WHEEL_DEG, P.LETGO_LIFT_AIM_LEADS)) * self.lgl_lead
      if abs(gap) > free:
        gain, over = math.floor(gain * max(free, 0.0) / abs(gap) / 0.004 + 1e-6) * 0.004, True
        if self.lgl_force is None:
          self.lgl_force = gain * abs(gap)     # (its end gives the force back by steps, too)
    turn = (not self.lgl_go and self.lgl_bl_age <= P.LETGO_LIFT_BLINKER_FRAMES
            and (self.fr_on or self.fr_hold))     # (its lead still stands out)
    first, self.lgl_turn = turn and not self.lgl_turn, turn
    much = gain is not None and gain * abs(gap) > 2.0 * P.LETGO_LIFT_FORCE_MAX
    if much and self.lgl_go and self.lgl_force is None:
      # (the bus angle follows the request faster than a wheel that stays: from there on by the small step, too)
      self.lgl_force = 2.0 * P.LETGO_LIFT_FORCE_MAX
    if gain is None or (self.lgl_force is None and not first):
      return gain
    if not sending:
      self.lgl_force = 0.0
      return gain
    pull = False
    if first:
      lim = min(P.LETGO_LIFT_FORCE_TURN, math.inf if self.lgl_force is None else self.lgl_force + P.LETGO_LIFT_FORCE_STEP)
    else:
      # (a wheel that stands outside a falling request is pulled back toward straight sooner and with more)
      pull = self.lgl_lead > 0.0 and gap * wheel < 0.0 and bool(self.lgl_req) and (wheel - self.lgl_req[-1]) * wheel > 0.0
      slow = turn or self.lgl_force >= 2.0 * P.LETGO_LIFT_FORCE_MAX and not pull
      lim = self.lgl_force + (P.LETGO_LIFT_TURN_STEP if slow else P.LETGO_LIFT_PULL_STEP if pull else P.LETGO_LIFT_FORCE_STEP)
    if self.lgl_on:
      lim = min(lim, P.LETGO_LIFT_PULL_MAX if pull else P.LETGO_LIFT_FORCE_MAX)
    elif self.lgl_keep:
      lim = min(lim, 2.0 * P.LETGO_LIFT_FORCE_MAX)
    if gain * abs(gap) > lim:
      gain = math.floor(lim / abs(gap) / 0.004 + 1e-6) * 0.004
      self.lgl_force = lim       # (the limit, not the force sent: the 0.004 grid may round a step away)
    else:
      self.lgl_force = gain * abs(gap) if self.lgl_on or turn or over or much or self.lgl_yield is not None else None
    return gain

  def _letgo_hold_first(self, CS, gain_tx, bus_tx: float, wheel: float, s2, gov_can, hand: bool, off: bool, kph: float, active: bool):
    """Phase 325 (values.py LETGO_HOLD_*): the first stage of the let-go window, on the finished message - the gain comes
    first, with the bus angle near the wheel, and the bus angle goes to the request from there. The window itself is Phase
    264's: its requests and their fall (_letgo_back), its time since the hand (lgl_calm), its lead and yield, its clean
    let-go frames (fr_quiet), its blinker age, its speeds and its force limit. What Phase 264 does to the gain inside the
    chain (_letgo_force) is in (gain_tx, bus_tx) already: that IS the message of the build with the switch off on every
    frame, and nothing of the chain reads this stage's state. lgh_c: the shift of the bus angle (0.1 deg), lgh_gain: the
    gain sent last, lgh_in: the build's gain of that frame, lgh_force: the limit on gain x |bus - wheel|, lgh_end: on the way back
    to the build's message for good.
    The force is taken off with the bus angle first and with the gain only for what is left (the gain is what holds a free
    wheel); a bus angle that pulls away from the request (the request on the other side of the wheel) never has more than
    the build's force (Phase 203).
    Hand frame or `off` (blinker, rain, a frame of the press floor): gain and gain x |bus - wheel| not above the build's in both angle
    frames, the angle back at the panda's window. Returns (gain, bus angle)."""
    P, k0 = CarControllerParams, getattr(self, 'lgh_c', None)
    s2_ok = s2 is not None and math.isfinite(s2) and math.isfinite(wheel)
    off = bool(off or hand or not s2_ok)
    ok = bool(active and gov_can is not None and gain_tx is not None and math.isfinite(bus_tx) and not getattr(CS, "tx_rejected", False))
    q, calm = self.lgl_req, self.lgl_calm          # (the let-go state, read here once)
    short, room, req, side = 0.0, None, 0.0, 0.0
    if ok and not off and q:
      req, side = q[-1], math.copysign(1.0, q[-1])
      if side * wheel > 0.0:
        # (less the way a falling request goes in LETGO_HOLD_AHEAD_S: the wheel is on its way back, too)
        fall = max(self._letgo_back(wheel), 0.0)
        room = side * (req - wheel)
        if (abs(req) >= P.LETGO_LIFT_MIN_DEG and calm < P.LETGO_HOLD_FRAMES and self.lgl_yield is None
            and fall <= P.LETGO_HOLD_FALL_SHARE * gov_can[0] * 0.1 / DT_CTRL):
          short = room - max(self.lgl_lead, max(fall - P.LETGO_HOLD_FALL_DPS, 0.0) * P.LETGO_HOLD_AHEAD_S)
    if not ok or (k0 is None and (off or short <= 0.0 or gain_tx >= P.LETGO_HOLD_GAIN or self.fr_quiet < P.FAST_RETURN_FRAMES
                                  or calm > P.LETGO_HOLD_START_FRAMES or bool(self.gw_band_prev) or bool(self.slip_hold)
                                  or not P.LETGO_LIFT_MIN_KPH <= kph < P.LETGO_LIFT_MAX_KPH)):
      if k0 is not None:
        del self.lgh_c, self.lgh_b_c, self.lgh_gain, self.lgh_force, self.lgh_end, self.lgh_in
      return gain_tx, bus_tx
    b_c = int(round(bus_tx * 10.0))
    if k0 is None:                     # (the angle sent last frame is not known here: the stage starts next frame)
      self.lgh_c, self.lgh_b_c, self.lgh_gain, self.lgh_force, self.lgh_end, self.lgh_in = 0, b_c, gain_tx, gain_tx * abs(bus_tx - wheel), False, gain_tx
      return gain_tx, bus_tx
    d_c, a_c = max(gov_can[0], abs(b_c - self.lgh_b_c)), max(gov_can[1], abs(b_c))   # (as Phase 221's window)
    ref = self.lgh_b_c + k0            # the angle really sent last frame (the panda's reference)
    wlo, whi = max(ref - d_c, -a_c), min(ref + d_c, a_c)
    if wlo > whi:
      wlo = whi = int(_clip(b_c, ref - d_c, ref + d_c))
    # (as a lift: it goes on above LETGO_LIFT_MAX_KPH, not below LETGO_LIFT_MIN_KPH)
    self.lgh_end = self.lgh_end or off or calm >= P.LETGO_HOLD_FRAMES or kph < P.LETGO_LIFT_MIN_KPH
    if off:
      n_c = int(_clip(b_c, wlo, whi))
      gain = gain_tx if n_c == b_c else self._cc_force_gain(gain_tx, bus_tx, n_c / 10.0, wheel, s2, s2_ok, True)
      if self.lgl_bl_age > P.LETGO_LIFT_BLINKER_FRAMES:      # (a hand after a cut: up by steps; a blinker frame is the build's)
        gain = min(gain, math.floor((self.lgh_gain + P.LETGO_HOLD_RATE) / 0.004 + 1e-6) * 0.004)
    else:
      # (the stage adds no step of its own to the gain; a step the build's own gain makes this frame goes through)
      up = max(P.LETGO_HOLD_RATE, gain_tx - self.lgh_in)
      # the limit on the force: its own, by steps to LETGO_LIFT_FORCE_MAX, or the build's where that has more
      self.lgh_force = min(self.lgh_force + P.LETGO_HOLD_FORCE_STEP, P.LETGO_LIFT_FORCE_MAX)
      lim = max(self.lgh_force, gain_tx * abs(bus_tx - wheel))
      if side and side * (bus_tx - wheel) < 0.0 < side * (req - wheel):
        lim = gain_tx * abs(bus_tx - wheel)   # (a bus angle that pulls away from the request: never more than the build, Phase 203)
      if short > 0.0 and not self.lgh_end:
        gain = max(gain_tx, min(self.lgh_gain + P.LETGO_HOLD_RATE, P.LETGO_HOLD_GAIN))
        n_c = int(round((wheel + _clip(bus_tx - wheel, -lim / gain, lim / gain)) * 10.0))
      else:                            # back to the build's message
        # (the angle by small steps outward only: a request that falls takes it along at the rate the panda allows)
        step = P.LETGO_HOLD_BACK_DEG * 10.0 if (b_c - ref) * wheel > 0.0 else d_c
        gain = self.lgh_gain + _clip(gain_tx - self.lgh_gain, -P.LETGO_HOLD_BACK_RATE, max(P.LETGO_HOLD_BACK_RATE, gain_tx - self.lgh_in))
        n_c = int(_clip(b_c, ref - step, ref + step))
      n_c = int(_clip(n_c, wlo, whi))
      d = abs(n_c / 10.0 - wheel)
      if room is not None and side * (n_c / 10.0 - wheel) > 0.0:
        # (as Phase 264: a bus angle still beyond a request that fell pulls with the force of the request's own place only,
        # + LETGO_HOLD_CUT_DEG: a request that only dips must not let the wheel fall. The bus angle goes there first and the
        # gain goes down only for what the panda's window leaves: the gain is what holds the wheel)
        cut = max(room + P.LETGO_HOLD_CUT_DEG, 0.0)
        if room < 0.0 and gain > 0.0:      # (the request across the wheel: this pull is away from it, the build's at most)
          cut = min(cut, gain_tx * max(side * (bus_tx - wheel), 0.0) / gain)
        if d > cut:
          n_c = int(_clip(int(side) * math.floor((side * wheel + cut) * 10.0 + 1e-6), wlo, whi))
          d = abs(n_c / 10.0 - wheel)
        if side * (n_c / 10.0 - wheel) > 1e-6:   # (still beyond the wheel: the window; not the rounding of an angle at the wheel)
          lim = min(lim, gain * cut)
      gain = min(gain, lim / d if d > 0.0 else gain, self.lgh_gain + up)     # (after a cut by steps, too)
      gain = math.floor(gain / 0.004 + 1e-6) * 0.004
    self.lgh_c, self.lgh_b_c, self.lgh_gain, self.lgh_in = n_c - b_c, b_c, gain, gain_tx
    if self.lgh_end and n_c == b_c and abs(gain - gain_tx) < 1e-6:
      del self.lgh_c, self.lgh_b_c, self.lgh_gain, self.lgh_force, self.lgh_end, self.lgh_in
    return gain, (bus_tx if n_c == b_c else n_c / 10.0)

  def _gain_caps(self, CS, lat_on: bool, gain, active: bool, tq_raw: float, v_kph: float, blinker_on: bool, k_req: float):
    """Phase 111 (early yield) and Phase 112 (lane-change hold), values.py EARLY_YIELD_* / LC_HOLD_*. Both are caps on the
    message gain: the result is min(gain, caps) on the 0.004 grid, never above the gain passed in. Nothing of the normal
    path is read back from them. Lateral off resets both; a passive frame leaves them as they are."""
    P = CarControllerParams
    # Phase 114: blinker-edge speed and frames since a big wheel angle (tracked with lateral off too)
    if blinker_on and not self.lc_bl_last:
      self.lc_edge_kph = v_kph
    self.lc_bl_last = blinker_on
    _w = float(CS.out.steeringAngleDeg)
    self.lc_turn_age = 0 if (math.isfinite(_w) and abs(_w) >= P.LC_HOLD_TURN_DEG) else min(self.lc_turn_age + 1, 10**6)
    if not lat_on:
      self.ey_cap, self.ey_hold, self.ey_quiet, self.ey_post = 1.0, 0, 0, False
      self.eym = (1.0, 0, 0, False)
      self.cym, self.cy_run = (1.0, 0, 0, False), 0
      self.lc_cap, self.lc_on, self.lc_fast, self.lc_pending, self.lc_push_age, self.lc_frames, self.lc_letgo = \
        1.0, False, False, False, 10**6, 0, 0
      self.lc_sh, self.lc_tg_cap = (1.0, False, False, False, 10**6, 0), 1.0
      self.lc_xt, self.lc_g_ref = (0.0, 0.0, 0, 0), None
      self.lc_sa, self.lc_sa_xt, self.lc_sa_cnt, self.lc_sa_done = (1.0, False, False, False, 10**6, 0), (0.0, 0.0, 0, 0), 0, False
      self.lc_sa_off = 0
      return gain
    a = abs(tq_raw) if math.isfinite(tq_raw) else 0.0
    press = bool(CS.out.steeringPressed) or self.driver_pressed
    q = 0.004
    # Phase 112: lane-change hold
    if P.LC_HOLD:
      self.lc_letgo = self.lc_letgo + 1 if a < P.LC_HOLD_LETGO_NM else 0
      letgo = self.lc_letgo >= P.LC_HOLD_LETGO_FRAMES
      st = (self.lc_cap, self.lc_on, self.lc_fast, self.lc_pending, self.lc_push_age, self.lc_frames)
      strict = press or (a >= max(P.LC_HOLD_TURN_STRICT_NM, P.RAW_PRESS_NM) and not bool(getattr(self, 'fr_falling', False)))   # (Phase 215)
      # Phase 122: floor / quick return / gap debounce on the gated machine (values.py LC_HOLD_FLOOR_FRAC ...; all three
      # 0 = Phase 114). Phase 170 removed the switches LC_HOLD_TURN_GATE and LC_HOLD_TIMEOUT_RAMP and the Phase 112
      # path without the gate and without Phase 122 (the ungated machine lc_sh still runs as the strict-frame cap).
      xt = self.lc_xt
      side = (1 if CS.out.leftBlinker else 0) | (2 if CS.out.rightBlinker else 0)
      if not self.lc_on and not press and a < P.LC_HOLD_LETGO_NM and gain is not None and active:
        self.lc_g_ref = float(gain)   # the gain before the push (light hand, no press, out of a hold)
      # Phase 114: no arm on a junction turn - the blinker came on below LC_HOLD_TURN_EDGE_KPH, or |wheel| >=
      # LC_HOLD_TURN_DEG in the last LC_HOLD_TURN_FRAMES. In strict frames (press, or raw |torque| >= 120 Nm not
      # falling) the gain is capped at the ungated (HEAD) machine's, so it is never above HEAD under a hand.
      # Phase 122: that machine stays Phase 112 as before; only while the gated hold is on with the blinker on (not in
      # a blinker gap) is the strict cap raised to its floor (the owner-approved 10 %), so the quick return and the gap
      # never give a pressing hand more than HEAD.
      ok = self.lc_edge_kph >= P.LC_HOLD_TURN_EDGE_KPH and self.lc_turn_age > P.LC_HOLD_TURN_FRAMES
      self.lc_sh = self._lc_hold_step(self.lc_sh, press, letgo, blinker_on, v_kph, gain, active, True)[0]
      st, xt = self._lc_hold_step(st, press, letgo, blinker_on, v_kph, gain, active, ok, xt, side, self.lc_g_ref)
      if strict:
        self.lc_tg_cap = max(self.lc_sh[0], xt[0]) if (xt is not None and st[1] and xt[2] == 0) else self.lc_sh[0]
      else:
        self.lc_tg_cap = min(1.0, self.lc_tg_cap + P.ACIGAIN_RATE_UP_CAP_V[0])
      self.lc_xt = xt
      self.lc_cap, self.lc_on, self.lc_fast, self.lc_pending, self.lc_push_age, self.lc_frames = st
      self._lc_soft_arm_step(CS, tq_raw, letgo, blinker_on, side, v_kph, gain, active)
    else:
      self.lc_cap, self.lc_on, self.lc_tg_cap = 1.0, False, 1.0
      self.lc_sa, self.lc_sa_cnt, self.lc_sa_done, self.lc_sa_off = (1.0, False, False, False, 10**6, 0), 0, False, 0
    # Phase 111: early yield
    if P.EARLY_YIELD:
      # (Phase 122: a hold kept through a blinker gap counts as ended here, as before Phase 122, so the early-yield cap
      # under a hand after the change is HEAD's)
      lc_hold_bl = self.lc_on and self.lc_xt[2] == 0
      gate = (bool(CS.out.cruiseState.enabled) and v_kph >= P.EARLY_YIELD_MIN_KPH and not blinker_on and not lc_hold_bl
              and math.isfinite(k_req) and abs(k_req) <= P.EARLY_YIELD_STRAIGHT_K)
      self.ey_cap, self.ey_hold, self.ey_quiet, self.ey_post = self._ey_step(
        (self.ey_cap, self.ey_hold, self.ey_quiet, self.ey_post), a, press, gate, P.EARLY_YIELD_NM)
    else:
      self.ey_cap, self.ey_post = 1.0, False
    # Phase 129: MADS-only (lateral on, cruise off) runs its own copy of the Phase 111 machine from its own start
    # (values.py EARLY_YIELD_MADS*), applied in MADS-only frames only: the Phase 111 machine above and every ACC frame
    # stay exactly as before
    eym = 1.0
    if P.EARLY_YIELD and P.EARLY_YIELD_MADS:
      cru = bool(CS.out.cruiseState.enabled)
      lc_hold_bl = self.lc_on and self.lc_xt[2] == 0
      gate_m = (not cru and v_kph >= P.EARLY_YIELD_MADS_MIN_KPH and not blinker_on and not lc_hold_bl
                and math.isfinite(k_req) and abs(k_req) <= P.EARLY_YIELD_STRAIGHT_K)
      self.eym = self._ey_step(self.eym, a, press, gate_m, P.EARLY_YIELD_MADS_NM)
      eym = 1.0 if cru else self.eym[0]
    else:
      self.eym = (1.0, 0, 0, False)
    # Phase 144: curve-side early yield (values.py CURVE_YIELD*): a third copy of the Phase 111 machine, ACC and MADS, in
    # op's curves only (CURVE_YIELD_K on |k_req|, above the straight gate), fed only by torque pushing OUT of op's curve
    # (k_req is left+ like the torque: tq * k_req < 0); a push into the curve counts as no hand. Onset: the push must stay
    # at or above the start for CURVE_YIELD_ONSET_FRAMES gated frames in a row before the machine sees it (hands-off
    # outward spikes in curves last <= 5 frames); once the cap is below 1 it is fed every frame until the hand is gone.
    # Cap on the message gain.
    cy = 1.0
    if P.EARLY_YIELD and P.CURVE_YIELD:
      nm_c = P.CURVE_YIELD_NM
      _t = tq_raw if math.isfinite(tq_raw) else 0.0
      _k = k_req if math.isfinite(k_req) else 0.0
      a_out = abs(_t) if _t * _k < 0.0 else 0.0
      lc_hold_bl = self.lc_on and self.lc_xt[2] == 0
      gate_c = (v_kph >= P.CURVE_YIELD_MIN_KPH and not blinker_on and not lc_hold_bl
                and P.CURVE_YIELD_K[0] < abs(_k) <= P.CURVE_YIELD_K[1])
      self.cy_run = min(self.cy_run + 1, 10**6) if (gate_c and a_out >= nm_c[0]) else 0
      if self.cy_run < P.CURVE_YIELD_ONSET_FRAMES and self.cym[0] >= 1.0:
        a_out = 0.0                            # not (yet) a held push: no hand for this machine
      self.cym = self._ey_step(self.cym, a_out, press, gate_c, nm_c)
      cy = self.cym[0]
    else:
      self.cym, self.cy_run = (1.0, 0, 0, False), 0
    if gain is None or not active:
      return gain
    cap = math.floor(min(self.ey_cap, eym, cy, self.lc_cap, self.lc_tg_cap, self.lc_sa[0]) / q + 1e-6) * q   # the caps run unquantised (a 0.0025 rise must not freeze)
    return min(gain, cap) if cap < gain else gain

  def mdps_zero_comp_on(self) -> bool:
    """Phase 155: True when the wire carries the learned MDPS zero offset (values.py MDPS_ZERO_COMP, CCNC angle
    platform). card.py then publishes carStateSP.mdpsZeroCompDeg = the learner's target, so controlsd's b feed-forward
    (LANE_CENTER_I_FF_B, removed in Phase 170) was exactly 0 - the two never corrected the same offset twice."""
    return bool(CarControllerParams.MDPS_ZERO_COMP and is_ccnc_angle_platform(self.CP.flags))

  def mdps_zero_bus_deg(self) -> float:
    """Phase 155 review r1: the shift on the bus at the last step (deg; card.py -> carStateSP.mdpsZeroBusDeg).
    Phase 162: bus angle - wire in total, i.e. with the trend catch-up step (cc_q; 0 with its kill). Phase 183: and the
    avoidance add (la_q). Phase 182: and the pre-turn removal (pto_c); both 0 with their kills. Phase 221: and the part of
    the avoidance add taken off again (af_c; no attribute while there is none). Phase 325: and the shift of the let-go
    window's first stage (lgh_c; no attribute while it does not run)."""
    return sum(getattr(self, n, 0) for n in _SHIFTS_SUM if n != 'mzc_bus_c' or self.mdps_zero_comp_on()) / 10.0

  def _mdps_zero_comp(self, CS, gain_tx, wire_tx: float, wheel: float, s2, gov_can, grip: bool, tqa: float,
                      active: bool):
    """Phase 155 (values.py MDPS_ZERO_COMP): bus angle = wire + shift, the shift k (0.1-deg grid) following the learned
    MDPS zero offset c (CarState.mdps_zero_fast[0]; sign: + = left, bus = wire + c ~ wire + b). The controller itself
    runs exactly as without the phase (review r1: no internal frame - the measured angle, the governor and every gain
    path are HEAD's; aci_gain_wire stays HEAD's message gain): this is a post-step on the bus angle and the message gain
    only. Hands off (no hand for MDPS_ZERO_COMP_QUIET_FRAMES): one 0.1 step per MDPS_ZERO_COMP_STEP_FRAMES toward c when
    |c - k| >= MDPS_ZERO_COMP_HYST_DEG. A hand (EPS flag, driver_pressed, raw |torque| >= MDPS_ZERO_COMP_HAND_NM): k goes
    at once (within the panda window) into the range [lo, hi] that only moves the bus toward the wheel in BOTH frames
    (steeringAngleDeg and STEERING_ANGLE_2), never past either, so |bus - wheel| <= |wire - wheel| in both; a hand frame
    the window cannot clear lowers the message gain by the force ratio (gain x |bus - wheel| <= gain x |wire - wheel| in
    both frames), and the gain climbs back at the 37a rise cap, never above this frame's HEAD gain. Between
    MDPS_ZERO_COMP_PREFADE_NM and HAND_NM the part outside [lo, hi] comes off at MDPS_ZERO_COMP_DOWN_DEG / frame. While
    the factory-LFA follow band binds (Phase 72c/75g) k goes to 0. The bus always stays within the panda window from the
    bus angle sent last (from STEERING_ANGLE_2 after a rejected echo or a governor resync), so after an engagement or a
    resync k restarts from what the window allows. Passive frames send STEERING_ANGLE_2 (= HEAD). Returns (gain, bus
    angle). The Phase 145 clones do not run it."""
    P = CarControllerParams
    resync, self.mzc_resync = self.mzc_resync, False
    if not P.MDPS_ZERO_COMP or self.p145_kind is not None:
      return gain_tx, wire_tx
    self.mzc_active = self.mzc_hand = self.mzc_lag = False
    k0 = int(self.mzc_bus_c)
    fz = getattr(CS, 'mdps_zero_fast', None)
    try:
      tgt = float(fz[0]) if fz is not None else 0.0
    except (TypeError, ValueError, IndexError):
      tgt = 0.0
    s2_ok = s2 is not None and math.isfinite(s2) and math.isfinite(wheel)
    if not (math.isfinite(tgt) and s2_ok):
      tgt = 0.0
    tgt = float(_clip(tgt, -P.MDPS_ZERO_COMP_MAX_DEG, P.MDPS_ZERO_COMP_MAX_DEG))
    strict = bool(grip) or (tqa >= P.FAST_RETURN_NM and not self.fr_falling)
    strict = strict or not s2_ok
    # Phase 158 (values.py MDPS_ZERO_COMP_HAND_DEBOUNCE): the raw-torque part of the hand test counts only after N
    # consecutive frames at or above MDPS_ZERO_COMP_HAND_NM (non-driver torque near the lane edge is mostly 3-4 frame
    # wheel-motion spikes); strict (EPS flag, driver_pressed, >= FAST_RETURN_NM steady) stays instant. A raw frame not
    # yet counted (pending) holds the shift where it is: no step, no take-off, no gain cut. N <= 1: Phase 156 exactly.
    _raw = tqa >= P.MDPS_ZERO_COMP_HAND_NM
    self.mzc_tq_run = min(self.mzc_tq_run + 1, 10 ** 6) if _raw else 0
    _n = int(P.MDPS_ZERO_COMP_HAND_DEBOUNCE)
    hand = strict or (_raw and (_n <= 1 or self.mzc_tq_run >= _n))
    # (pre-fade band PREFADE_NM .. HAND_NM; with PREFADE_NM < HAND_NM a pending raw frame fades as the band does)
    pre = (not hand) and tqa >= P.MDPS_ZERO_COMP_PREFADE_NM and P.MDPS_ZERO_COMP_PREFADE_NM < P.MDPS_ZERO_COMP_HAND_NM
    pend = (not hand) and (not pre) and _raw
    band = bool(self.gw_band_prev)
    if not pend:
      self.mzc_quiet = 0 if (hand or pre) else min(self.mzc_quiet + 1, 10 ** 6)
    w_c = int(round(wire_tx * 10.0))
    if not active:
      # passive: the message carries STEERING_ANGLE_2 (as HEAD), the panda's reference for the next active frame
      self.mzc_bus_last_c = int(round(s2 * 10.0)) if s2_ok else w_c
      # review r2: no shift on a passive frame (telemetry and controlsd's widening read 0; the next engagement ramps the
      # shift in from 0 within the window)
      self.mzc_bus_c = 0
      self.mzc_gain_cap = None
      self.mzc_step_age = P.MDPS_ZERO_COMP_STEP_FRAMES
      return gain_tx, wire_tx
    if not s2_ok:
      # no STEERING_ANGLE_2 this frame (it is never missing on a CCNC car): treated as a strict hand (nothing allowed)
      da = ds = 0.0
    else:
      da, ds = wheel * 10.0 - w_c, s2 * 10.0 - w_c
    # the shift a hand allows: toward the wheel in both frames, never past either (CAN units)
    if da > 0.0 and ds > 0.0:
      lo, hi = 0, int(math.floor(min(da, ds) + 1e-9))
    elif da < 0.0 and ds < 0.0:
      lo, hi = -int(math.floor(min(-da, -ds) + 1e-9)), 0
    else:
      lo = hi = 0
    lim_c = int(round(P.MDPS_ZERO_COMP_MAX_DEG * 10.0))
    if hand:
      k1 = int(_clip(k0, lo, hi))     # at once (the window below); every hand frame, strict or not
      self.mzc_step_age = P.MDPS_ZERO_COMP_STEP_FRAMES
    elif pre or band:
      want = 0 if band else int(_clip(k0, lo, hi))
      st = max(int(round(P.MDPS_ZERO_COMP_DOWN_DEG * 10.0)), 1)
      k1 = k0 + int(_clip(want - k0, -st, st))
      self.mzc_step_age = P.MDPS_ZERO_COMP_STEP_FRAMES
    elif pend:
      k1 = k0                         # Phase 158: a raw frame not yet counted as a hand holds the shift
    elif self.mzc_quiet < P.MDPS_ZERO_COMP_QUIET_FRAMES:
      k1 = k0
      self.mzc_step_age = P.MDPS_ZERO_COMP_STEP_FRAMES
    else:
      t_c = tgt * 10.0
      self.mzc_step_age = min(self.mzc_step_age + 1, 10 ** 6)
      k1 = k0
      # review r1: a step AWAY from 0 needs a full grid step of target (MDPS_ZERO_COMP_HYST_OUT_DEG; b ~ 0 drives with a
      # target of 0.07-0.1 no longer get a 0.1 shift), a step back toward 0 MDPS_ZERO_COMP_HYST_DEG
      hy = P.MDPS_ZERO_COMP_HYST_OUT_DEG if abs(t_c) > abs(k0) else P.MDPS_ZERO_COMP_HYST_DEG
      if abs(t_c - k0) >= hy * 10.0 - 1e-9 and self.mzc_step_age >= P.MDPS_ZERO_COMP_STEP_FRAMES:
        k1 = k0 + (1 if t_c > k0 else -1)
        self.mzc_step_age = 0
    k1 = int(_clip(k1, -lim_c, lim_c))
    # Phase 156: a Phase 151 slip hold (rain; slip_hold = the held side, set by the rain output stage this frame) - the
    # shift never moves the bus further out on the held side (the hold's contract: no outward motion there)
    _sh = int(getattr(self, 'slip_hold', 0) or 0)
    if _sh and (k1 - k0) * _sh > 0:
      k1 = k0
    # the panda's reference: the bus angle sent last (a rejected echo / a governor resync: STEERING_ANGLE_2)
    # Phase 156 (review): on a governor resync the panda still holds the angle really sent (it resets to the measured
    # angle only after a rejection). The window starts from STEERING_ANGLE_2 only when the wire itself jumped there
    # (HEAD's dry resync); when an output stage kept the wire within the window of what was sent (the Phase 151 rain
    # slew), it stays on the bus angle sent last - centring it on STEERING_ANGLE_2 then pushed the shift far past
    # MDPS_ZERO_COMP_MAX_DEG and the bus out of the panda window.
    _last = self.mzc_bus_last_c
    if bool(getattr(CS, "tx_rejected", False)) and s2_ok:
      ref = int(round(s2 * 10.0))
    elif _last is None:
      ref = int(round(s2 * 10.0)) if s2_ok else w_c
    elif resync and s2_ok:
      _jump = gov_can is None or abs(w_c - (int(_last) - k0)) > int(gov_can[0])
      ref = int(round(s2 * 10.0)) if _jump else int(_last)
    else:
      ref = int(_last)
    if gov_can is not None:
      _d_c, _a_c, _ = gov_can
      wlo, whi = max(ref - _d_c, -_a_c) - w_c, min(ref + _d_c, _a_c) - w_c   # the shifts the window allows
    else:   # (TX_GOVERNOR killed: no window; the shift moves at most one 0.1 step per frame, also when a hand takes it off)
      wlo, whi = k0 - 1, k0 + 1
    k = int(_clip(k1, wlo, whi)) if wlo <= whi else 0
    # Phase 156 (review): the shift never beyond MDPS_ZERO_COMP_MAX_DEG while the window allows it (the window wins)
    if wlo <= whi and max(wlo, -lim_c) <= min(whi, lim_c):
      k = int(_clip(k, max(wlo, -lim_c), min(whi, lim_c)))
    self.mzc_hand = (hand or pre) and k != k0
    bus_c = w_c + k
    self.mzc_bus_c = k
    self.mzc_bus_last_c = bus_c
    self.mzc_active = k != 0
    if gain_tx is not None:
      g0 = gain_tx                     # = HEAD's message gain this frame (the controller ran as without the phase)
      if hand and not (lo <= k <= hi):
        # the window could not clear the shift a hand allows: force (gain x gap) not above the wire's, both frames
        self.mzc_lag = True
        bus = bus_c / 10.0
        r = 1.0 if s2_ok else 0.0      # no STEERING_ANGLE_2: nothing to compare in its frame, gain 0 (as _cc_force_gain)
        for wh in ((wheel, s2) if s2_ok else ()):
          gn, gs = abs(wire_tx - wh), abs(bus - wh)
          if (bus - wh) * (wire_tx - wh) < 0.0:
            r = 0.0
          elif gs > gn + 1e-9:
            r = min(r, gn / gs)
        gain_tx = math.floor(max(gain_tx * r, 0.0) / 0.004 + 1e-6) * 0.004
      if self.mzc_gain_cap is not None:   # the climb back after a cut, never above g0 (HEAD)
        # Phase 156 (review): no rise while the hold freeze / the rain hold ratchet is on (their no-rise rule), and in
        # rain no faster than this frame's Phase 133 rate (their state never sees this cut)
        if bool(getattr(self, 'hcf_on', False)):
          up = 0.0
        else:
          up = P.ACIGAIN_RATE_UP_CAP_V[0]
          if getattr(self, 'rain_lim_rate', None) is not None:
            up = min(up, float(self.rain_lim_rate))
        gain_tx = min(gain_tx, min(1.0, math.floor((self.mzc_gain_cap + up) / 0.004 + 1e-6) * 0.004))
      self.mzc_gain_cap = gain_tx if gain_tx < g0 - 1e-6 else None
    if k == 0:
      return gain_tx, wire_tx
    return gain_tx, bus_c / 10.0

  def _cmd_catchup(self, d_band: float, hyst: float, v_ego: float, raw_tq: float, pressed: bool) -> None:
    """Phase 162 (values.py CMD_CATCHUP): the trend of the band output and the lead it asks for (self.cmd_lead, deg).
    d_band = this frame's move of the band output cmd_hyst, hyst = this frame's band width. The band state is only read.
    A trend = the band output has moved more than CMD_CATCHUP_D0_DEG one way and has held that direction for
    CMD_CATCHUP_MIN_FRAMES; a move the other way restarts both. The lead goes to KAPPA x (distance - D0), at most the
    band width, weighted by speed and by the lateral acceleration the band output stands for (0 in the centre region),
    at CMD_CATCHUP_UP_DPS, and back down at CMD_CATCHUP_DOWN_DPS. A hand (raw |torque| >= CMD_CATCHUP_SOFT_NM, EPS
    flag, driver_pressed): target 0 until CMD_CATCHUP_QUIET_FRAMES without one."""
    P = CarControllerParams
    if d_band > 0.0:
      if self.cmd_trend_dir != 1:
        self.cmd_trend_dir, self.cmd_trend_deg, self.cmd_trend_frames = 1, 0.0, 0
      self.cmd_trend_deg = min(self.cmd_trend_deg + d_band, 1e3)
    elif d_band < 0.0:
      if self.cmd_trend_dir != -1:
        self.cmd_trend_dir, self.cmd_trend_deg, self.cmd_trend_frames = -1, 0.0, 0
      self.cmd_trend_deg = min(self.cmd_trend_deg - d_band, 1e3)
    self.cmd_trend_frames = min(self.cmd_trend_frames + 1, 100000)
    if raw_tq >= P.CMD_CATCHUP_SOFT_NM or pressed:
      self.cmd_lead_quiet = 0
    else:
      self.cmd_lead_quiet = min(self.cmd_lead_quiet + 1, P.CMD_CATCHUP_QUIET_FRAMES)
    w = float(_interp(v_ego, P.CMD_CATCHUP_SPEEDS_MS, (0.0, 1.0)))
    if w > 0.0 and P.CMD_CATCHUP_CENTRE_ALAT[1] > 0.0:
      a_lat = abs(self.VM.calc_curvature(math.radians(self.cmd_hyst), max(v_ego, 1.0), 0.0)) * v_ego * v_ego
      w *= float(_interp(a_lat, P.CMD_CATCHUP_CENTRE_ALAT, (0.0, 1.0)))
    self.cmd_trend_w = w
    tgt = 0.0
    if (self.cmd_lead_quiet >= P.CMD_CATCHUP_QUIET_FRAMES and self.cmd_trend_dir != 0
        and self.cmd_trend_frames >= P.CMD_CATCHUP_MIN_FRAMES):
      tgt = self.cmd_trend_dir * w * float(_clip(P.CMD_CATCHUP_KAPPA * (self.cmd_trend_deg - P.CMD_CATCHUP_D0_DEG), 0.0, hyst))
    o = self.cmd_lead
    step = (P.CMD_CATCHUP_UP_DPS if (abs(tgt) > abs(o) and tgt * o >= 0.0) else P.CMD_CATCHUP_DOWN_DPS) * DT_CTRL
    self.cmd_lead = o + float(_clip(tgt - o, -step, step))

  @staticmethod
  def _cc_hand_range(a_c: int, wheel: float, s2, s2_ok: bool):
    """Phase 162: the steps (CAN units) that only move the angle a_c toward the wheel in BOTH frames (steeringAngleDeg
    and STEERING_ANGLE_2), never past either: (lo, hi); (0, 0) where the two frames disagree or one is missing."""
    if s2_ok:
      da, ds = wheel * 10.0 - a_c, s2 * 10.0 - a_c
      if da > 0.0 and ds > 0.0:
        return 0, int(math.floor(min(da, ds) + 1e-9))
      if da < 0.0 and ds < 0.0:
        return -int(math.floor(min(-da, -ds) + 1e-9)), 0
    return 0, 0

  @staticmethod
  def _cc_force_gain(gain: float, ref: float, ang: float, wheel: float, s2, s2_ok: bool, side: bool,
                     catchup: bool = False) -> float:
    """Phase 162: the largest gain on the 0.004 grid with gain x |ang - wheel| <= `gain` x |ref - wheel| in both frames
    (side: 0 when ang is on the other side of the wheel than ref; no STEERING_ANGLE_2: 0).
    Phase 202 (values.py POST_STEP_ON_WHEEL): an angle within POST_STEP_ON_WHEEL_DEG of a sensor's value stands on that
    wheel, not on its other side (the sensors arrive as CAN count x 0.1, the angle as count / 10.0: not the same float
    for a third of the counts, so an angle exactly on the wheel read as across it). Only the side test has the
    tolerance: the force bound above holds in both frames as before, and the force toward the other side than the
    build's is at most gain x POST_STEP_ON_WHEEL_DEG. catchup: a call of the trend catch-up step, which keeps the test
    without the tolerance unless POST_STEP_ON_WHEEL_CATCHUP is on."""
    if not s2_ok:
      return 0.0
    P = CarControllerParams
    tol = P.POST_STEP_ON_WHEEL_DEG if (P.POST_STEP_ON_WHEEL and (P.POST_STEP_ON_WHEEL_CATCHUP or not catchup)) else 0.0
    r = 1.0
    for wh in (wheel, s2):
      gn, gs = abs(ref - wh), abs(ang - wh)
      if side and (ang - wh) * (ref - wh) < 0.0 and gs > tol:   # (tol 0.0: gs > 0.0 is true whenever the product is < 0.0)
        r = 0.0
      elif gs > gn + 1e-9:
        r = min(r, gn / gs)
    return gain if r >= 1.0 else math.floor(max(gain * r, 0.0) / 0.004 + 1e-6) * 0.004

  @staticmethod
  def _last_cut_why(ref: float, ang: float, wheel: float, s2, s2_ok: bool) -> int:
    """Phase 205 (log only): how the angle the last step sent (ang) stands to the message before both angle steps (ref)
    in the two wheel frames, in the terms of _cc_force_gain's side test and force bound: GC_LAST_ACROSS / GC_LAST_COUNT
    (the side test gives 0: by half a count or more / on that sensor's own count) and GC_LAST_RATIO (farther from the
    sensor than ref). No STEERING_ANGLE_2: GC_LAST_ACROSS (the gain is 0 there). 0: neither holds (a climb back)."""
    if not s2_ok:
      return GC_LAST_ACROSS
    P = CarControllerParams
    tol = P.POST_STEP_ON_WHEEL_DEG if P.POST_STEP_ON_WHEEL else 0.0
    why = 0
    for wh in (wheel, s2):
      gn, gs = abs(ref - wh), abs(ang - wh)
      if (ang - wh) * (ref - wh) < 0.0 and gs > tol:
        why |= GC_LAST_ACROSS if gs >= 0.05 else GC_LAST_COUNT
      elif gs > gn + 1e-9:
        why |= GC_LAST_RATIO
    return why

  @staticmethod
  def _post_beyond(d_c: int) -> int:
    """Phase 201 (values.py POST_STEP_BEYOND_LIMIT): the 0.1 deg steps the avoidance add may stand beyond the wheel on a
    frame without a hand, for a governor step d_c - that step (what the window of a hand frame can take back) less
    POST_STEP_BEYOND_MARGIN for the wheel's and the build's own move in that frame, at least POST_STEP_BEYOND_MIN and at
    most Phase 190's LANE_AVOID_OFF_WIRE_AHEAD. The lead of one frame; _post_beyond_held is the one the step uses."""
    P = CarControllerParams
    return int(_clip(int(d_c) - P.POST_STEP_BEYOND_MARGIN, min(P.POST_STEP_BEYOND_MIN, P.LANE_AVOID_OFF_WIRE_AHEAD),
                     P.LANE_AVOID_OFF_WIRE_AHEAD))

  def _post_beyond_held(self, gov_can) -> int:
    """Phase 201: the lead the avoidance add uses this frame. _post_beyond of the frame's governor step, held: it falls
    at once and rises by one step only after POST_STEP_BEYOND_RISE_FRAMES frames in a row with the frame's lead above the
    one held (0: the lead of the frame) - the governor's step follows the raw speed, and at the speeds where it changes
    the lead would otherwise toggle with the speed noise and the bus with it. Called once on every active frame of the
    step with POST_STEP_BEYOND_LIMIT on, hand or not (a rejected echo is such a frame: the count goes on). State: la_ahead
    (None: nothing held, the next frame takes its own lead), la_ahead_run (frames in a row above it); both only written
    here and on the step's passive frames with the switch on. No governor (TX_GOVERNOR killed): nothing held, and
    Phase 190's LANE_AVOID_OFF_WIRE_AHEAD as without the limit. Cost: one clip and a count per frame."""
    P = CarControllerParams
    if gov_can is None:
      self.la_ahead, self.la_ahead_run = None, 0
      return P.LANE_AVOID_OFF_WIRE_AHEAD
    a = self._post_beyond(gov_can[0])
    held = getattr(self, 'la_ahead', None)
    rise = int(P.POST_STEP_BEYOND_RISE_FRAMES)
    if rise <= 0 or held is None or a <= held:
      self.la_ahead, self.la_ahead_run = a, 0
    else:
      self.la_ahead_run = int(getattr(self, 'la_ahead_run', 0)) + 1
      if self.la_ahead_run >= rise:
        self.la_ahead, self.la_ahead_run = held + 1, 0
    return int(self.la_ahead)

  def _cmd_catchup_bus(self, CS, gain_w, wire_tx: float, gain_tx, bus_tx: float, wheel: float, s2, gov_can, grip: bool,
                       tqa: float, active: bool, resync: bool):
    """Phase 162 (values.py CMD_CATCHUP): the trend catch-up step, the last post-step on the message before the Phase 172
    envelope step (which only turns a frame the panda must drop passive): bus angle =
    bus_tx + q x 0.1 deg, q in {-1, 0, +1}. (gain_w, wire_tx) = the controller's gain and wire, (gain_tx, bus_tx) = the
    same after the MDPS zero-offset shift. Everything before this call ran exactly as with the kill, so (gain_tx,
    bus_tx) IS the message of the build with the switch off in every frame; the step and a lower gain are the only
    things added, and with q = 0 and no cut the inputs are returned untouched.
    (1) The step in the wire frame, qw (what goes on the bus when there is no zero-offset shift; it reads nothing of
    the shift): toward the sign of cmd_lead while |cmd_lead| >= CMD_CATCHUP_Q_ON_DEG, one grid step per frame. A hard
    hand (EPS flag, driver_pressed, raw |torque| >= CMD_CATCHUP_HARD_NM - below FAST_RETURN_NM, so every strict frame is
    one - or no STEERING_ANGLE_2): qw goes at once into the range that only moves the wire toward the wheel in both
    angle frames, never past either, and the lead restarts after CMD_CATCHUP_QUIET_FRAMES. No wire step: wire + qw never
    moves more in one frame than the wire itself does, or one 0.1 step (so the step is put on / taken off in a frame
    in which that does not add to the wire's own move), inside the governor's window. A hard frame in which it could
    not come off lowers the gain by the force ratio against the wire.
    No step is asked for (target 0, trend restarted) while a blinker is on or the Phase 112 lane-change hold is active,
    in rain mode (the Phase 151 output stages have their own slew / hold contracts), while the factory-LFA follow band
    binds, without STEERING_ANGLE_2, after a rejected echo and on a governor resync. A Phase 151 slip hold: the step
    never moves the wire further out on the held side. A rejected echo is read as the tree reads it everywhere: the
    panda has reset its reference to the measured angle, so the step restarts from 0 inside the window from
    STEERING_ANGLE_2.
    Quiet removal (CMD_CATCHUP_HOLD_FRAMES): a step that should come off while the band output still points its way
    (a soft hand, the quiet time, the lead fading), with no hard hand and no gate, outside the centre region (weight
    1), waits for a frame in which the wire's own move in the step's direction absorbs it (the bus angle stays where
    it is) or for the wire to turn (it then comes off in the direction of travel), for at most
    CMD_CATCHUP_HOLD_FRAMES soft frames (a hard frame that keeps a step toward the wheel restarts the count, so
    intermittent presses can keep it longer - always toward the wheel). Taking it off while the wire stands still moves the bus one grid step back against its
    last move - a reversal the build with the switch off does not have. A hard hand never waits, and neither does a
    step whose band output has turned (the request is coming back: the step leaves ahead of the wire's own step back).
    (2) On the bus, with the zero-offset shift: q = qw, except that a hard hand keeps only a step toward the wheel as
    seen from bus_tx (both frames, never past), a hand by the shift's own test (raw >= MDPS_ZERO_COMP_HAND_NM for
    MDPS_ZERO_COMP_HAND_DEBOUNCE frames, or its pre-fade band) no step past the wheel, and the bus stays within the
    governor's window from the bus angle really sent last (from
    STEERING_ANGLE_2 after a passive frame or a rejected echo; when bus_tx itself is outside it - HEAD's resync jump -
    the step is 0). The message gain is at most gain_tx and at most the wire frame's, and
      - hard frames: gain x |bus - wheel| <= gain_tx x |bus_tx - wheel| in both frames (never more than the build with
        the switch off: the owner's strict-frame rule);
      - frames the shift counts as a hand: gain x |bus - wheel| <= the wire frame's gain x |wire + qw - wheel| in both
        frames (the shift's own hand contract, taken against the wire frame; a raw frame it has not counted yet stays
        free, as for the shift itself). The wire frame's gain here has no memory of its own earlier cut, so while the
        build without the shift is still climbing back from one this bound is slightly above that build: 6 of 43,727
        fuzz hand frames, at most +0.008 deg x gain. The strict-frame rule above has no such exception.
    After a lowered frame the gain climbs back at the 37a rise cap. Passive frames: no step. The Phase 145 clones do
    not run it. Returns (gain, bus angle)."""
    P = CarControllerParams
    if not P.CMD_CATCHUP or self.p145_kind is not None:
      return gain_tx, bus_tx
    self.cc_active = self.cc_lag = False
    if not active:
      # passive: the message carries STEERING_ANGLE_2 (as with the kill), the panda's reference for the next active frame
      self.cc_qw, self.cc_wire_last_c, self.cc_q, self.cc_bus_last_c, self.cc_gain_cap = 0, None, 0, None, None
      self.cmd_lead, self.cc_hold = 0.0, 0
      return gain_tx, bus_tx
    w_c, b_c = int(round(wire_tx * 10.0)), int(round(bus_tx * 10.0))
    s2_ok = s2 is not None and math.isfinite(s2) and math.isfinite(wheel)
    s2_c = int(round(s2 * 10.0)) if s2_ok else None
    rejected = bool(getattr(CS, "tx_rejected", False)) and s2_ok
    hard = bool(grip) or tqa >= P.CMD_CATCHUP_HARD_NM or not s2_ok
    gated = (bool(CS.out.leftBlinker or CS.out.rightBlinker) or self.lc_on or self.rain_active
             or self.rain_w >= P.RAIN_CLIMB_MIN_W or bool(self.gw_band_prev) or not s2_ok or rejected or resync)
    if gated:
      self.cmd_lead = 0.0
      self.cmd_trend_dir, self.cmd_trend_deg, self.cmd_trend_frames = 0, 0.0, 0
    if hard:
      self.cmd_lead, self.cmd_lead_quiet = 0.0, 0
    qt = 0
    if abs(self.cmd_lead) >= P.CMD_CATCHUP_Q_ON_DEG:
      qt = 1 if self.cmd_lead > 0.0 else -1
    if gov_can is not None:
      _d_c, _a_c, _ = gov_can
    # (1) the step in the wire frame
    qw0 = int(self.cc_qw)
    lo, hi = self._cc_hand_range(w_c, wheel, s2, s2_ok)
    ref = self.cc_wire_last_c
    if rejected or ref is None:                # the reference is STEERING_ANGLE_2 again (passive frames carry it)
      ref = ref0 = s2_c if s2_ok else w_c
    else:
      ref0 = ref - qw0                         # the wire of last frame
    hold = 0
    if hard:
      want = int(_clip(qw0, lo, hi))           # at once (the rules below); a step toward the wheel may stay
    else:
      want = qw0 + (1 if qt > qw0 else (-1 if qt < qw0 else 0))
      if (qw0 != 0 and want != qw0 and not gated and self.cmd_trend_w >= 1.0 and P.CMD_CATCHUP_HOLD_FRAMES > 0
          and self.cmd_trend_dir != -qw0):
        # quiet removal (outside the centre region, no hard hand, no gate, the band output has NOT turned): taking the
        # step off while the wire stands still moves the bus one grid step BACK against the move it has just made - a
        # reversal the build with the switch off does not have. Wait for a frame in which the wire's own move in the
        # step's direction absorbs it (the bus stays where it is), or for the wire to turn (the step then comes off in
        # the direction of travel), at most CMD_CATCHUP_HOLD_FRAMES soft frames (a hard frame that keeps a step toward
        # the wheel restarts the count, so intermittent presses can keep it longer - always toward the wheel). Once the
        # band output itself has turned the step comes off at once: that is the request turning, and the bus then leads
        # the wire's own step back.
        _dw = (w_c - ref0) * qw0
        if _dw < 0:
          hold = int(P.CMD_CATCHUP_HOLD_FRAMES)   # the wire turned (this frame the no-wire-step rule keeps the step)
        elif _dw == 0 and self.cc_hold < P.CMD_CATCHUP_HOLD_FRAMES:
          hold, want = self.cc_hold + 1, qw0
    self.cc_hold = hold
    _sh = int(getattr(self, 'slip_hold', 0) or 0)
    if _sh and (want - qw0) * _sh > 0:
      want = qw0                               # Phase 151 slip hold: no outward motion on the held side
    lim = max(abs(w_c - ref0), 1)
    wlo, whi = max(ref - lim - w_c, -1), min(ref + lim - w_c, 1)
    if gov_can is not None:
      wlo, whi = max(wlo, max(ref - _d_c, -_a_c) - w_c), min(whi, min(ref + _d_c, _a_c) - w_c)
    # (the window only ever holds the step back: the asked step if it fits, else last frame's, else none - it never
    # puts a step on that nothing asked for, e.g. on a first active frame whose wire is outside the window)
    qw = want if wlo <= want <= whi else (qw0 if wlo <= qw0 <= whi else 0)
    lag = hard and not (lo <= qw <= hi)
    g_w = gain_w
    if lag and gain_w is not None:
      g_w = self._cc_force_gain(gain_w, wire_tx, (w_c + qw) / 10.0, wheel, s2, s2_ok, True, catchup=True)
    # (2) on the bus, with the zero-offset shift. counted: a hand by the shift's own test this frame (EPS flag,
    # driver_pressed, raw >= FAST_RETURN_NM not falling; Phase 158: other raw torque from the N-th frame in a row -
    # mzc_tq_run is only read; its pre-fade band). A raw frame it has not counted yet is no hand for it.
    _n = int(P.MDPS_ZERO_COMP_HAND_DEBOUNCE)
    counted = (bool(grip) or not s2_ok or (tqa >= P.FAST_RETURN_NM and not self.fr_falling)
               or (tqa >= P.MDPS_ZERO_COMP_HAND_NM and (_n <= 1 or self.mzc_tq_run >= _n))
               or P.MDPS_ZERO_COMP_PREFADE_NM <= tqa < P.MDPS_ZERO_COMP_HAND_NM)
    q = qw
    lo_b, hi_b = lo, hi
    if b_c != w_c:
      lo_b, hi_b = self._cc_hand_range(b_c, wheel, s2, s2_ok)
      if hard:
        q = int(_clip(q, lo_b, hi_b))
      elif counted:
        # a hand the shift counts: the step does not carry the shifted bus past the wheel
        q = min(q, hi_b) if hi_b > 0 else (max(q, lo_b) if lo_b < 0 else 0)
    ref_b = self.cc_bus_last_c
    if rejected or ref_b is None:
      ref_b = s2_c if s2_ok else b_c
    if gov_can is not None:
      blo, bhi = max(max(ref_b - _d_c, -_a_c) - b_c, -1), min(min(ref_b + _d_c, _a_c) - b_c, 1)
      _q0 = int(self.cc_q)
      q = q if blo <= q <= bhi else (_q0 if blo <= _q0 <= bhi else 0)   # as above: held back, never pushed
    self.cc_qw, self.cc_wire_last_c = qw, w_c + qw
    self.cc_q, self.cc_bus_last_c = q, b_c + q
    self.cc_active = q != 0
    gain = gain_tx
    if gain_tx is not None:
      if g_w is not None and g_w < gain:
        gain = g_w                             # never above the wire frame's gain
      bus = (b_c + q) / 10.0
      if hard and not (lo_b <= q <= hi_b):
        # the step a hard hand does not allow is still on the bus: force not above the incoming message's
        gain = min(gain, self._cc_force_gain(gain_tx, bus_tx, bus, wheel, s2, s2_ok, True, catchup=True))
      if g_w is not None and counted and (q != 0 or qw != 0) and (b_c != w_c or q != qw):
        # a step together with a zero-offset shift on the bus: force not above the wire frame's (the build without the
        # shift). Without a step in either frame the incoming message is left as the shift made it.
        gain = min(gain, self._cc_force_gain(g_w, (w_c + qw) / 10.0, bus, wheel, s2, s2_ok, False, catchup=True))
      if self.cc_gain_cap is not None:         # the climb back after a cut (as the zero-offset shift's)
        if bool(getattr(self, 'hcf_on', False)):
          up = 0.0
        else:
          up = P.ACIGAIN_RATE_UP_CAP_V[0]
          if getattr(self, 'rain_lim_rate', None) is not None:
            up = min(up, float(self.rain_lim_rate))
        gain = min(gain, min(1.0, math.floor((self.cc_gain_cap + up) / 0.004 + 1e-6) * 0.004))
      self.cc_gain_cap = gain if gain < (gain_w if gain_w is not None else gain_tx) - 1e-6 else None
      self.cc_lag = lag or gain < gain_tx - 1e-9   # this step lowered the message gain (the cut or its climb back)
    if q == 0:
      return gain, bus_tx
    return gain, (b_c + q) / 10.0

  def _lane_avoid_bus(self, CS, gain_tx, bus_tx: float, wheel: float, s2, gov_can, grip: bool, tqa: float,
                      active: bool):
    """Phase 183 (values.py LANE_AVOID_RELEASE_OFF_WIRE): the share of the lane terms the Phase 83 release withholds
    from the request (CarControlSP.laneAvoidWithheldDeg) on the bus angle, the last post-step before Phase 172's:
    bus = bus_tx + q x 0.1 deg. (gain_tx, bus_tx) arrive as the message of the build with the switch off (every step
    before this one ran exactly as without it). q follows round(w x add) inside the panda window from the bus angle
    this step gave last frame (STEERING_ANGLE_2 after a rejected echo; the pre-turn removal after it keeps the window of
    the angle really sent).
    A hand frame (hard: EPS flag, driver_pressed, raw >= LANE_AVOID_OFF_WIRE_HARD_NM - every strict frame -, no
    STEERING_ANGLE_2; or a held hand below) puts q at once into the range that only moves the bus toward the wheel in
    BOTH angle frames, never past either (Phase 162's hand range), so gain_tx x |bus - wheel| is not above the incoming
    message's; where the window cannot get it there the gain is lowered by the force ratio (0 across the wheel) and
    climbs back at the 37a rise cap, never above gain_tx. While a hand holds (EPS flag, driver_pressed, raw >= SOFT_NM for
    SOFT_FRAMES or >= LIGHT_NM for LIGHT_FRAMES in a row) w goes to 0 over FADE_OUT_FRAMES (Phase 190; at once with
    LANE_AVOID_OFF_WIRE_GENTLE off), back after QUIET_FRAMES without one over FADE_IN_FRAMES; q moves at most STEPS x 0.1
    deg per frame, except into the hand range and inside the panda window, and has PLAY x 0.1 deg of play with the bus
    (Phase 190). Without a hand it stands at most AHEAD steps beyond the wheel (Phase 190), and no more than the window
    of a hand frame can take back less a margin, at least POST_STEP_BEYOND_MIN (Phase 201, _post_beyond_held: this
    step's angle is never left farther beyond the range between the incoming angle and the wheel than without the limit
    or than that lead; the pre-turn removal after it is not limited and runs as without it; where its shift of last
    frame stands the other way the add keeps Phase 190's lead as far as both together stay within the lead on the add's
    side, POST_STEP_BEYOND_SUM). With q = 0 and no cap the inputs are returned untouched.
    With the pre-turn removal on (CORNER_PRETURN_OFF_WIRE) the gain is not lowered here but in that last step, from pto_in:
    this step's record of the angle sent leaves the removal out, so the real angle can be on the other side of the wheel.
    Passive frames: no add. The Phase 145 clones do not run it. Returns (gain, bus angle)."""
    P = CarControllerParams
    if not P.LANE_AVOID_RELEASE_OFF_WIRE or self.p145_kind is not None:
      return gain_tx, bus_tx
    self.la_active = self.la_lag = False
    self.pto_in = None
    s2_ok = s2 is not None and math.isfinite(s2) and math.isfinite(wheel)
    self.la_light_run = min(self.la_light_run + 1, 10 ** 6) if tqa >= P.LANE_AVOID_OFF_WIRE_LIGHT_NM else 0
    self.la_soft_run = min(self.la_soft_run + 1, 10 ** 6) if tqa >= P.LANE_AVOID_OFF_WIRE_SOFT_NM else 0
    hard = bool(grip) or tqa >= P.LANE_AVOID_OFF_WIRE_HARD_NM or not s2_ok
    held = (bool(grip) or self.la_soft_run >= P.LANE_AVOID_OFF_WIRE_SOFT_FRAMES
            or self.la_light_run >= P.LANE_AVOID_OFF_WIRE_LIGHT_FRAMES)
    hand = hard or held
    self.la_quiet = 0 if held else min(self.la_quiet + 1, P.LANE_AVOID_OFF_WIRE_QUIET_FRAMES)   # (only >= QUIET is read)
    if not active or gain_tx is None:
      # passive (or no camera message, no LKAS_ALT): the message carries STEERING_ANGLE_2 (as with the kill), the panda's
      # reference for the next active frame
      self.la_q, self.la_w, self.la_gain_cap = 0, 0.0, None
      self.la_why = 0
      self.la_bus_last_c = int(round(s2 * 10.0)) if s2_ok else None
      if P.POST_STEP_BEYOND_LIMIT:
        self.la_ahead, self.la_ahead_run = None, 0   # Phase 201: nothing held (the first active frame takes its own lead)
      return gain_tx, bus_tx
    try:
      add = float(getattr(self._cc_sp, 'laneAvoidWithheldDeg', 0.0) or 0.0)
    except (TypeError, ValueError):
      add = 0.0
    if not math.isfinite(add):
      add = 0.0
    add = float(_clip(add, -P.LANE_AVOID_OFF_WIRE_MAX_DEG, P.LANE_AVOID_OFF_WIRE_MAX_DEG))
    gated = (bool(CS.out.leftBlinker or CS.out.rightBlinker) or self.lc_on or self.rain_active
             or self.rain_w >= P.RAIN_CLIMB_MIN_W or bool(self.gw_band_prev))
    rejected = bool(getattr(CS, "tx_rejected", False)) and s2_ok
    gentle = P.LANE_AVOID_OFF_WIRE_GENTLE        # Phase 190
    if gated or (rejected and self.la_bus_last_c is not None) or (held and not gentle):
      self.la_w = 0.0                          # (a rejected echo: the add comes back from 0 as well)
    elif held:
      self.la_w = max(self.la_w - 1.0 / max(P.LANE_AVOID_OFF_WIRE_FADE_OUT_FRAMES, 1), 0.0)
    elif self.la_quiet >= P.LANE_AVOID_OFF_WIRE_QUIET_FRAMES:
      self.la_w = min(self.la_w + 1.0 / max(P.LANE_AVOID_OFF_WIRE_FADE_IN_FRAMES, 1), 1.0)
    q0 = int(self.la_q)
    want = int(round(self.la_w * add * 10.0)) if self.la_w > 0.0 else 0
    _sh = int(getattr(self, 'slip_hold', 0) or 0)
    if _sh and (want - q0) * _sh > 0:
      want = q0                                # Phase 151 slip hold: no outward motion on the held side
    want_all = want                            # (Phase 191: where the add is to go, before the play and the step limit)
    b_c = int(round(bus_tx * 10.0))
    h_lo, h_hi = self._cc_hand_range(b_c, wheel, s2, s2_ok)
    # Phase 201: ... and no more than the window of a hand frame can take back (the held lead, counted on every active frame)
    ahead = self._post_beyond_held(gov_can) if P.POST_STEP_BEYOND_LIMIT else P.LANE_AVOID_OFF_WIRE_AHEAD
    if hand:
      f_lo, f_hi = h_lo, h_hi                  # a hand: only toward the wheel in both frames, never past either
    elif gentle:                               # none: at most AHEAD steps beyond the wheel (what a hard frame would have to take back)
      f_lo, f_hi = min(h_lo - ahead, 0), max(h_hi + ahead, 0)
      if P.POST_STEP_BEYOND_LIMIT and P.POST_STEP_BEYOND_SUM and ahead < P.LANE_AVOID_OFF_WIRE_AHEAD and self.pto_c:
        # Phase 201: the pre-turn removal (the step after this one, not limited) stands the other way: the add keeps
        # Phase 190's lead on its own side as far as the two together stay within the lead there - holding the add back
        # alone would leave the angle sent farther beyond the wheel on the removal's side than without the limit
        _k = int(self.pto_c)                   # (the removal's shift of last frame)
        if _k < 0:
          f_hi = min(max(h_hi + P.LANE_AVOID_OFF_WIRE_AHEAD, 0), max(f_hi, h_hi + ahead - _k))
        else:
          f_lo = max(min(h_lo - P.LANE_AVOID_OFF_WIRE_AHEAD, 0), min(f_lo, h_lo - ahead - _k))
    if gentle and not rejected:                # Phase 190
      if want and not hard and self.la_bus_last_c is not None:
        # a play on the SUM: the bus stays where it is as long as an add of up to PLAY steps less than want holds it there
        if not hand:
          want = int(_clip(want, f_lo, f_hi))
        less = want - int(math.copysign(min(P.LANE_AVOID_OFF_WIRE_PLAY, abs(want)), want))
        want = int(_clip(self.la_bus_last_c - b_c, min(less, want), max(less, want)))
      want = int(_clip(want, q0 - P.LANE_AVOID_OFF_WIRE_STEPS, q0 + P.LANE_AVOID_OFF_WIRE_STEPS))   # and no faster than this
    if gentle and not rejected and q0 and want * q0 >= 0 and abs(want) < abs(q0):   # Phase 191: the add is being taken off
      if hand:
        # a hand that pushes the way the add points keeps it (the hand range below still applies): taking it off would turn
        # the bus against that hand
        # (under a blinker / lane-change hold / rain / LFA band it still goes, at the slow rate)
        if (P.LANE_AVOID_OFF_WIRE_KEEP_WITH_HAND and float(getattr(CS.out, 'steeringTorque', 0.0) or 0.0) * q0 > 0.0
            and (not gated or self.frame % max(P.LANE_AVOID_OFF_WIRE_FALL_FRAMES, 1))):
          want = q0
      elif (q0 * b_c < 0 and (want_all * q0 <= 0 or abs(q0) - abs(want_all) >= P.LANE_AVOID_OFF_WIRE_FALL_MIN)
            and self.frame % max(P.LANE_AVOID_OFF_WIRE_FALL_FRAMES, 1)):
        # without a hand an add that is being taken off (FALL_MIN steps or more to go: rain, blinker, lost lines) falls one
        # step every FALL_FRAMES frames - while it turns the wheel less; one that turns it more (the bend has changed side)
        # leaves at the step limit, and the add's own small changes are followed as before
        want = q0
    if hand or gentle:
      want = int(_clip(want, f_lo, f_hi))      # (the two ranges above go first, whatever the play and the step limit want)
    ref = self.la_bus_last_c                   # the angle sent last frame (after a passive frame: its STEERING_ANGLE_2)
    if ref is None or rejected:
      ref = int(round(s2 * 10.0)) if s2_ok else b_c   # (a rejected echo: the panda's reference is the measured angle)
    if gov_can is not None:
      _d_c, _a_c, _ = gov_can
      lo, hi = max(ref - _d_c, -_a_c) - b_c, min(ref + _d_c, _a_c) - b_c   # the adds the window allows on this bus
    else:   # (TX_GOVERNOR killed: no window; the add moves at most one 0.1 step per frame)
      lo, hi = q0 - 1, q0 + 1
    # the window only holds the add back: q goes from q0 toward want as far as the window allows, never beyond want and
    # never the other way. Where the window holds nothing between them (at the lateral-acceleration envelope: the
    # incoming bus moved toward it under an add pointing that way) the add shrinks toward 0 only as far as the window
    # needs, never past 0. Where it holds nothing there either the incoming bus itself left the window (the build's own
    # resync, an envelope that shrinks faster than the window): the add between 0 and last frame's that is nearest to the
    # window - the bus then never moves farther in this frame than the incoming one does.
    wlo, whi = lo, hi
    # Phase 198 (log only): why the add is not round(add x 10) this frame
    go = int(_clip(want_all, f_lo, f_hi)) if (hand or gentle) else want_all
    self.la_why = ((LSB_HELD if held else 0) | (LSB_HARD if hard else 0) | (LSB_FADE if self.la_w < 1.0 and not (gated or rejected) else 0)
                   | (LSB_GATED if gated or rejected else 0)
                   | (LSB_WHEEL if go != want_all else 0) | (LSB_RATE if want != go else 0)
                   | (0 if wlo <= want <= whi else LSB_WINDOW))
    lo, hi = max(wlo, min(q0, want)), min(whi, max(q0, want))
    if lo > hi:
      lo, hi = max(wlo, min(q0, 0)), min(whi, max(q0, 0))
      want = q0
    q = int(_clip(want, lo, hi)) if lo <= hi else int(_clip(_clip(q0, wlo, whi), min(q0, 0), max(q0, 0)))
    self.la_q, self.la_bus_last_c = q, b_c + q
    self.la_active = q != 0
    gain = gain_tx
    self.la_lag = hand and not h_lo <= q <= h_hi
    if P.CORNER_PRETURN_OFF_WIRE:
      # the pre-turn removal (Phase 182) still moves this angle: whether the wheel is nearer or beyond, and so the cut, is
      # judged there, once, on the angle really sent, against this step's incoming message
      self.pto_in = (bus_tx, b_c, self.la_lag)
      return gain_tx, (bus_tx if q == 0 else (b_c + q) / 10.0)
    strict = bool(grip) or tqa >= P.FAST_RETURN_NM or not s2_ok
    if self.la_lag and (strict or abs((b_c + q) / 10.0 - s2) > abs(bus_tx - s2) + 1e-9):
      # the window could not get the add into the hand range: force not above the incoming message's (both frames)
      # (across the wheel: 0 on a strict frame, else the force ratio alone, and only farther from the MDPS's own angle)
      gain = min(gain, self._cc_force_gain(gain_tx, bus_tx, (b_c + q) / 10.0, wheel, s2, s2_ok, strict))
    if self.la_gain_cap is not None:           # the climb back after a cut (as the zero-offset shift's)
      # (also while the Phase 148 hold freeze is on: the incoming gain carries the freeze already and is never exceeded -
      # stopping here as well would keep this step's own cut for the whole hold, far below the frozen level)
      up = P.ACIGAIN_RATE_UP_CAP_V[0]
      if getattr(self, 'rain_lim_rate', None) is not None:
        up = min(up, float(self.rain_lim_rate))
      up = max(up, self._post_cut_up())     # (Phase 184: at once from the 3rd frame without a hand)
      gain = min(gain, min(1.0, math.floor((self.la_gain_cap + up) / 0.004 + 1e-6) * 0.004))
    self.la_gain_cap = gain if gain < gain_tx - 1e-6 else None
    if q == 0:
      return gain, bus_tx
    return gain, (b_c + q) / 10.0

  def _post_cut_rise(self, gain_tx, g_free, active: bool, grip: bool, tqa: float, s2_ok: bool):
    """Phase 184 (values.py POST_STEP_CUT_RISE): the climb back after a gain cut of either post-step - the MDPS
    zero-offset shift's (mzc_gain_cap, Phase 156) and the trend catch-up step's (cc_gain_cap, Phase 162) - in one place.
    Both steps and both 0.04 / frame climb-backs ran exactly as in the base build (their state is the base's in every
    frame, so they are the base's climb); gain_tx is the base build's message gain of this frame (after the Phase 176
    lift, which never acts while a climb-back is engaged), g_free the gain the two steps received (the controller's gain:
    with no cut of their own this frame, the message gain without their climb-backs). On a frame with no hand by any
    test of the chain - no EPS flag, no driver_pressed, raw |torque| below the lowest of MDPS_ZERO_COMP_HAND_NM /
    PREFADE_NM, CMD_CATCHUP_SOFT_NM / HARD_NM and FAST_RETURN_NM, STEERING_ANGLE_2 present (neither step cuts on such a
    frame) - from the POST_STEP_CUT_QUIET_FRAMES-th such frame in a row (a hand that comes and goes - raw torque around
    60 Nm, a re-grab within a few frames - keeps the base's climb instead of a message that flips between it and the
    full gain), while one of the two climb-backs is engaged, with no hold freeze and no rain, the message gain goes
    toward g_free at most POST_STEP_CUT_RISE per frame above the gain sent last frame (1.0: at once). Every other frame
    (every hand frame by any test, so every strict frame) carries gain_tx, the base build's message, unchanged; the bus
    angle is never touched. Writes nothing the chain reads (pcr_last, its own climb; pcr_quiet, its count; pcr_lifted,
    telemetry). The Phase 145 clones do not run it. Returns the message gain."""
    P = CarControllerParams
    self.pcr_lifted = False
    if self.p145_kind is not None:
      return gain_tx
    if gain_tx is None or g_free is None or not active:
      self.pcr_last, self.pcr_quiet = None, 0
      return gain_tx
    g = gain_tx
    nm = min(P.MDPS_ZERO_COMP_HAND_NM, P.MDPS_ZERO_COMP_PREFADE_NM, P.CMD_CATCHUP_SOFT_NM, P.CMD_CATCHUP_HARD_NM,
             P.FAST_RETURN_NM)
    hand = bool(grip) or not tqa < nm or not s2_ok
    self.pcr_quiet = 0 if hand else min(self.pcr_quiet + 1, 10 ** 6)
    engaged = self.mzc_gain_cap is not None or self.cc_gain_cap is not None
    rain = (bool(self.rain_active) or float(self.rain_w or 0.0) >= P.RAIN_CLIMB_MIN_W
            or getattr(self, 'rain_lim_rate', None) is not None)
    if (engaged and not hand and self.pcr_quiet >= max(int(P.POST_STEP_CUT_QUIET_FRAMES), 1)
        and not bool(getattr(self, 'hcf_on', False)) and not rain and g_free > gain_tx + 1e-9):
      r = float(P.POST_STEP_CUT_RISE)
      if r >= 1.0:
        g = g_free
      elif self.pcr_last is not None:
        g = min(g_free, max(gain_tx, math.floor((self.pcr_last + r) / 0.004 + 1e-6) * 0.004))
      self.pcr_lifted = g > gain_tx + 1e-9
    self.pcr_last = g
    return g

  def _lfa_return_rise(self, gain_tx, lfa_state: int, active: bool, grip: bool, tqa: float):
    """Phase 220 (values.py LFA_RETURN_RISE): the message gain's way back after the factory LFA was active on its own.
    lfr = [the gain to come back to, the lift's own level, frames left]; the attribute exists only from the first frame
    with the factory LFA active until the way back is over. Reads the chain, writes nothing the chain reads."""
    P = CarControllerParams
    st = getattr(self, 'lfr', None)
    rain = (bool(self.rain_active) or float(self.rain_w or 0.0) >= P.RAIN_CLIMB_MIN_W
            or getattr(self, 'rain_lim_rate', None) is not None)
    if gain_tx is None or not active or rain or self.p145_kind is not None:
      self.__dict__.pop('lfr', None)
      return gain_tx
    if lfa_state == 2:              # the car steers on its own: our gain stays 0; the goal is the gain sent last before it
      if st is None:
        # (pf_gain: the message gain of the last frame, Phase 217; without that step there is no goal and no lift)
        self.lfr = [float(getattr(self, 'pf_gain', 0.0)), 0.0, int(P.LFA_RETURN_MAX_FRAMES)]
      else:
        st[1] = 0.0
      return gain_tx
    if st is None:
      return gain_tx
    if gain_tx >= st[0] or st[2] <= 0:
      del self.lfr
      return gain_tx
    st[2] -= 1
    if grip or not tqa < P.LFA_RETURN_HAND_NM or bool(getattr(self, 'hcf_on', False)):
      st[1] = gain_tx
      return gain_tx
    st[1] = min(st[0], math.floor((max(st[1], gain_tx) + P.LFA_RETURN_RISE) / 0.004 + 1e-6) * 0.004)
    return max(gain_tx, st[1])

  def _zero_cut_hard_only(self, gain_tx, g_free, active: bool, grip: bool, tqa: float, s2_ok: bool):
    """Phase 213 (values.py MDPS_ZERO_CUT_HARD_ONLY): the gain cut of the zero-offset shift reaches the message only
    through hard frames. The shift, the catch-up step, both climb-backs and the Phase 184 lift ran exactly as with the
    switch off (their state is that build's in every frame); gain_tx is that build's message gain of this frame, g_free
    the gain the two steps received (the controller's gain). A hard frame - EPS flag, driver_pressed, raw |torque| >=
    MDPS_ZERO_CUT_HARD_NM (not above CMD_CATCHUP_HARD_NM, so below FAST_RETURN_NM: every strict frame is one), no
    STEERING_ANGLE_2 - carries gain_tx unchanged, and so does a frame on which the catch-up step lowered the gain
    itself (cc_lag), a hold-freeze frame and a rain frame. Every other frame carries the gain the message would have
    if only those frames had lowered it: g_free, or after such a frame the climb from its gain at the 37a rise cap
    (mzc_hard_lim, this step's own record; the same rate as the two climb-backs, so after a cut on a hard frame the
    message climbs exactly as with the switch off) - never below gain_tx, never above g_free. So a raw torque of 60 to
    MDPS_ZERO_CUT_HARD_NM with no press flag - a road ripple as much as a light hand; the shift's hand test cannot
    tell them apart - no longer takes the gain to 0 while the panda window takes the shift off the bus (one 0.1 step
    a frame from 91 km/h): the shift still leaves the bus as fast as the window allows, the gain stays. The bus angle
    is never touched. Writes nothing the chain reads and nothing of another step (mzc_hard_lim; mzc_hard_lift: it
    lifted this frame - telemetry only: the Phase 205 record then carries GC_LIFT, a lift after the two post-steps).
    The Phase 145 clones do not run it. Returns the message gain."""
    P = CarControllerParams
    if self.p145_kind is not None:
      return gain_tx
    self.mzc_hard_lift = False
    if gain_tx is None or g_free is None or not active:
      self.mzc_hard_lim = None
      return gain_tx
    hard = bool(grip) or not tqa < P.MDPS_ZERO_CUT_HARD_NM or not s2_ok
    rain = (bool(self.rain_active) or float(self.rain_w or 0.0) >= P.RAIN_CLIMB_MIN_W
            or getattr(self, 'rain_lim_rate', None) is not None)
    g = gain_tx
    if not (hard or self.cc_lag or rain or bool(getattr(self, 'hcf_on', False))) and g_free > gain_tx + 1e-9:
      lim = getattr(self, 'mzc_hard_lim', None)
      t = g_free
      if lim is not None:
        t = min(g_free, min(1.0, math.floor((lim + P.ACIGAIN_RATE_UP_CAP_V[0]) / 0.004 + 1e-6) * 0.004))
      if t > gain_tx + 1e-9:
        g, self.mzc_hard_lift = t, True   # (the Phase 205 record reads it: GC_LIFT, a lift after the two post-steps)
    self.mzc_hard_lim = g if g < g_free - 1e-6 else None
    return g

  def _post_cut_up(self) -> float:
    """Phase 184 for the two post-steps after it, the avoidance add's (la_gain_cap, Phase 183) and the pre-turn removal's
    (pto_gain_cap, Phase 182): how much their climb-back after a gain cut may rise this frame - POST_STEP_CUT_RISE on the
    frames _post_cut_rise lifts on (no hand by any test for POST_STEP_CUT_QUIET_FRAMES frames, no hold freeze, no rain),
    else 0 (their own 37a rate). Neither goes above the gain it received, and a hand frame (every strict frame) is never
    such a frame. pcr_quiet stays 0 with POST_STEP_CUT_RISE = 0.0 (_post_cut_rise is not called then)."""
    P = CarControllerParams
    if (self.pcr_quiet < max(int(P.POST_STEP_CUT_QUIET_FRAMES), 1) or bool(getattr(self, 'hcf_on', False)) or self.rain_active
        or float(self.rain_w or 0.0) >= P.RAIN_CLIMB_MIN_W or getattr(self, 'rain_lim_rate', None) is not None):
      return 0.0
    return float(P.POST_STEP_CUT_RISE)

  def _gw_relayed(self, CS) -> bool:
    """Phase 72: True while the vehicle's ADAS controller hands OUR request to the MDPS - its request (ADAS_CMD_35_10ms)
    equals one of the angles we transmitted in the last GW_RELAY_HIST frames (it follows ours by ~30 ms)."""
    if not (getattr(CS, 'gw_req_valid', False) and int(getattr(CS, 'gw_req_lvl2', 0)) == 2 and self.gw_tx_hist):
      return False
    req = float(getattr(CS, 'gw_req_angle', 0.0))
    first, second = ([getattr(self, n, 0) for n in names] for names in _SHIFTS_RELAY)
    if any(first):
      # Phase 155: the gateway relays the bus angle; the histories are internal (Phase 162: both shifts on the bus; the
      # relayed request is a few frames old while cc_q is this frame's - 0.1 deg against a 0.5 deg tolerance. The result
      # is the GW_RELAY telemetry bit only, and a replay of a log recorded without the step differs in that bit.
      # Phase 183 / 182: the avoidance add and the pre-turn removal as well, la_q / pto_c of the last frame.)
      req -= sum(first) / 10.0
    _rh = self.rpf_tx_hist if (CarControllerParams.RAIN_POSTFILTER and self.p145_kind is None) else ()
    req -= sum(second) / 10.0   # Phases 221, 263, 325; Phase 265: once, not per history entry (same order of operations)
    # The old min() was NaN if the first difference was NaN, and ignored later NaNs.
    if math.isnan(req - self.gw_tx_hist[0]):
      return False
    tol = CarControllerParams.GW_RELAY_TOL_DEG
    for history in (self.gw_tx_hist, self.wire_tx_hist, _rh):
      for angle in history:
        if abs(req - angle) <= tol:
          return True
    return False

  def _hand_gap_cap(self, desired: float, wheel: float, v_ego: float, driver_tq: float, lat_active: bool) -> float:
    """Phase 58: keep the request within HAND_GAP_CAP_DEG of the wheel while a hand rests on it (values.py HAND_GAP_*)."""
    P = CarControllerParams
    self.hand_gap_binding = False
    if P.HAND_GAP_CAP_DEG <= 0.0 or not lat_active or v_ego * CV.MS_TO_KPH < P.HAND_GAP_MIN_KPH:
      self.hand_gap_on = False
      self.hand_gap_quiet = 0
      self.hand_gap_cap = None
      return desired
    if driver_tq >= P.HAND_GAP_ON_NM:
      self.hand_gap_on = True
      self.hand_gap_quiet = 0
    elif self.hand_gap_on:
      self.hand_gap_quiet = self.hand_gap_quiet + 1 if driver_tq < P.HAND_GAP_OFF_NM else 0
      if self.hand_gap_quiet >= P.HAND_GAP_OFF_FRAMES:
        self.hand_gap_on = False
    if self.hand_gap_on:
      if self.hand_gap_cap is None:
        self.hand_gap_cap = max(abs(self.apply_angle_last - wheel), P.HAND_GAP_CAP_DEG)
      self.hand_gap_cap = max(P.HAND_GAP_CAP_DEG, self.hand_gap_cap - P.HAND_GAP_DOWN_DPS * DT_CTRL)
    elif self.hand_gap_cap is not None:
      self.hand_gap_cap += P.HAND_GAP_UP_DPS * DT_CTRL
      if self.hand_gap_cap >= P.HAND_GAP_RELEASE_DEG:
        self.hand_gap_cap = None
    if self.hand_gap_cap is None:
      return desired
    out = float(_clip(desired, wheel - self.hand_gap_cap, wheel + self.hand_gap_cap))
    self.hand_gap_binding = out != desired
    return out

  def update(self, CC, CC_SP, CS, now_nanos):
    self._cc_sp = CC_SP
    EsccCarController.update(self, CS)
    LeadDataCarController.update(self, CC_SP)
    MadsCarController.update(self, self.CP, CC, CC_SP, self.frame)
    if self.frame % 5 == 0:
      # On the HDA2-ALT + CCNC angle-control platform we never TX
      # SCC_CONTROL (factory SCC owns longitudinal - see F3 guard below),
      # so the tuning state produced here is only read by
      # new_actuators.accel as a telemetry report. Keeping the 5-frame
      # cadence is intentional - it matches non-CCNC Hyundai cars and
      # avoids branching the call site.
      LongitudinalController.update(self, CC, CS)

    actuators = CC.actuators
    hud_control = CC.hudControl

    # Steering. CCNC angle-control platform skips the torque-control limiter
    # and the MAX_ANGLE / common_fault_avoidance gate — both are torque-path
    # protections (EPS fault avoidance when torque is applied at high angle).
    # Angle-control uses LKAS_ANGLE_ACTIVE + ACIGain, which the panda
    # safety hooks (HYUNDAI_CANFD_ANGLE_STEERING_LIMITS) enforce
    # independently.
    if is_ccnc_angle_platform(self.CP.flags):
      apply_torque = 0
      apply_steer_req = bool(CC.latActive)
      torque_fault = False
    else:
      new_torque = int(round(actuators.torque * self.params.STEER_MAX))
      apply_torque = apply_driver_steer_torque_limits(new_torque, self.apply_torque_last, CS.out.steeringTorque, self.params)

      # >90 degree steering fault prevention
      self.angle_limit_counter, apply_steer_req = common_fault_avoidance(abs(CS.out.steeringAngleDeg) >= MAX_ANGLE, CC.latActive,
                                                                         self.angle_limit_counter, MAX_ANGLE_FRAMES,
                                                                         MAX_ANGLE_CONSECUTIVE_FRAMES)

      if not CC.latActive:
        apply_torque = 0

      # Hold torque with induced temporary fault when cutting the actuation bit
      # FIXME: we don't use this with CAN FD?
      torque_fault = CC.latActive and not apply_steer_req
      self.apply_torque_last = apply_torque

    # accel + longitudinal
    accel = float(_clip(actuators.accel, CarControllerParams.ACCEL_MIN, CarControllerParams.ACCEL_MAX))
    stopping = actuators.longControlState == LongCtrlState.stopping
    set_speed_in_units = hud_control.setSpeed * (CV.MS_TO_KPH if CS.is_metric else CV.MS_TO_MPH)

    can_sends = []

    # *** common hyundai stuff ***

    # tester present - w/ no response (keeps relevant ECU disabled)
    if self.frame % 100 == 0 and not ((self.CP.flags & HyundaiFlags.CANFD_CAMERA_SCC) or self.ESCC.enabled) and \
            self.CP.openpilotLongitudinalControl:
      # for longitudinal control, either radar or ADAS driving ECU
      addr, bus = 0x7d0, self.CAN.ECAN if self.CP.flags & HyundaiFlags.CANFD else 0
      if self.CP.flags & HyundaiFlags.CANFD_LKA_STEER_MSG.value:
        addr, bus = 0x730, self.CAN.ECAN
      can_sends.append(make_tester_present_msg(addr, bus, suppress_response=True))

      # for blinkers
      if self.CP.flags & HyundaiFlags.CANFD_ENABLE_BLINKERS:
        can_sends.append(make_tester_present_msg(0x7b1, self.CAN.ECAN, suppress_response=True))

    # Delay the cancel button send so the brake can disengage factory SCC first.
    # Reset whenever openpilot is no longer requesting cancel.
    self.cancel_counter = self.cancel_counter + 1 if CC.cruiseControl.cancel else 0

    # *** CAN/CAN FD specific ***
    if self.CP.flags & HyundaiFlags.CANFD:
      can_sends.extend(self.create_canfd_msgs(apply_steer_req, apply_torque, set_speed_in_units, accel,
                                              stopping, hud_control, CS, CC))
    else:
      # Hold torque with induced temporary fault when cutting the actuation bit
      # FIXME: we don't use this with CAN FD?
      torque_fault = CC.latActive and not apply_steer_req

      can_sends.extend(self.create_can_msgs(apply_steer_req, apply_torque, torque_fault, set_speed_in_units, accel,
                                            stopping, hud_control, actuators, CS, CC))

    # Intelligent Cruise Button Management
    # R2: On the HDA2-ALT + CCNC angle-control platform the factory SCC
    # owns longitudinal; injecting resume/set buttons from openpilot at
    # MADS-engage time creates a race against the driver's own ACC button
    # press on the same MCU (CANFD_ALT_BUTTONS path). I6N already has
    # ALT_BUTTONS so the current ICBM is a no-op, but gating here makes
    # the safety contract explicit and future-proofs any new CCNC trim.
    if not is_ccnc_angle_platform(self.CP.flags):
      can_sends.extend(IntelligentCruiseButtonManagementInterface.update(self, CS, CC_SP, self.packer, self.frame, self.last_button_frame, self.CAN))

    new_actuators = actuators.as_builder()
    new_actuators.torque = apply_torque / self.params.STEER_MAX
    new_actuators.torqueOutputCan = apply_torque
    # Only report commanded angle for cars on the HDA2-ALT + CCNC angle-
    # control platform. For other cars, preserve the angle set by
    # controlsd's lateral controller.
    if is_ccnc_angle_platform(self.CP.flags):
      # Phase 38: report what the CAR received (the governed wire value), not the internal anchor
      new_actuators.steeringAngleDeg = self.tx_angle_last
    new_actuators.accel = self.tuning.actual_accel

    self.frame += 1
    return new_actuators, can_sends

  def create_can_msgs(self, apply_steer_req, apply_torque, torque_fault, set_speed_in_units, accel, stopping, hud_control, actuators, CS, CC):
    can_sends = []

    # HUD messages
    sys_warning, sys_state, left_lane_warning, right_lane_warning = process_hud_alert(CC.enabled, self.car_fingerprint,
                                                                                      hud_control)

    can_sends.append(hyundaican.create_lkas11(self.packer, self.frame, self.CP, apply_torque, apply_steer_req,
                                              torque_fault, CS.lkas11, sys_warning, sys_state, CC.enabled,
                                              hud_control.leftLaneVisible, hud_control.rightLaneVisible,
                                              left_lane_warning, right_lane_warning,
                                              self.lkas_icon))

    # Button messages
    if not self.CP.openpilotLongitudinalControl:
      if self.cancel_counter > CANCEL_BUTTON_DELAY_FRAMES:
        can_sends.append(hyundaican.create_clu11(self.packer, self.frame, CS.clu11, Buttons.CANCEL, self.CP))
      elif CC.cruiseControl.resume:
        # send resume at a max freq of 10Hz
        if (self.frame - self.last_button_frame) * DT_CTRL > 0.1:
          # send 25 messages at a time to increases the likelihood of resume being accepted
          can_sends.extend([hyundaican.create_clu11(self.packer, self.frame, CS.clu11, Buttons.RES_ACCEL, self.CP)] * 25)
          if (self.frame - self.last_button_frame) * DT_CTRL >= 0.15:
            self.last_button_frame = self.frame

    if self.frame % 2 == 0 and self.CP.openpilotLongitudinalControl:
      # TODO: unclear if this is needed
      jerk = 3.0 if actuators.longControlState == LongCtrlState.pid else 1.0
      use_fca = self.CP.flags & HyundaiFlags.USE_FCA.value
      can_sends.extend(hyundaican.create_acc_commands(self.packer, CC.enabled, accel, jerk, int(self.frame / 2),
                                                      self.lead_data, hud_control, set_speed_in_units, stopping,
                                                      CC.cruiseControl.override, use_fca, self.CP,
                                                      CS.main_cruise_enabled, self.tuning, self.ESCC))

    # 20 Hz LFA MFA message
    if self.frame % 5 == 0 and self.CP.flags & HyundaiFlags.SEND_LFA.value:
      can_sends.append(hyundaican.create_lfahda_mfc(self.packer, CC.enabled, self.lfa_icon))

    # 5 Hz ACC options
    if self.frame % 20 == 0 and self.CP.openpilotLongitudinalControl:
      can_sends.extend(hyundaican.create_acc_opt(self.packer, self.CP, self.ESCC))

    # 2 Hz front radar options
    if self.frame % 50 == 0 and self.CP.openpilotLongitudinalControl and not self.ESCC.enabled:
      can_sends.append(hyundaican.create_frt_radar_opt(self.packer))

    return can_sends

  def _p145_clone(self, kind: str):
    """Phase 145: a copy of this controller to run alongside it on the same inputs. kind 'p138': as the pre-138 rule
    would have it now (the same state with the three values that rule holds, p138_v); 'dry': this state, with the rain
    input forced off from here on. Containers are copied. The CAN packer is NOT only read: packing a message whose
    COUNTER is not given advances packer.counters, so a clone gets its own packer with its own counter dict (taken
    from the controller's again every frame in _p145_step) - what the controller sends keeps its own +1 per send.
    Objects that only carry inputs or constants (CP, CP_SP, the vehicle models, params, the sunnypilot mixin objects;
    _P145_SHARED) are shared - a clone only reads them (test_phase145 checks the shared set against that list)."""
    sh = copy.copy(self)
    for k, v in vars(self).items():
      if isinstance(v, deque):
        setattr(sh, k, deque(v, maxlen=v.maxlen))
      elif isinstance(v, (list, dict, set)):
        setattr(sh, k, copy.copy(v))
    self._p145_own_packer(sh)
    sh.p138_shadow, sh.dry_shadow, sh.p145_kind, sh.p138_diff, sh.p138_cap = None, None, kind, False, None
    for k in _P264_LGL:
      sh.__dict__.pop(k, None)     # (Phase 264: a clone runs without the lift)
    for k in _P319_GGF:
      sh.__dict__.pop(k, None)     # (Phase 319: a clone never runs that step)
    if kind == 'p138':
      sh.fr_episode, sh.mh_armed, sh.fr_restarts = self.p138_v
    return sh

  def _p145_own_packer(self, sh) -> None:
    """Phase 145: the clone packs with its own packer, its counters a copy of the controller's (never the same dict)."""
    if sh.packer is self.packer:
      sh.packer = copy.copy(self.packer)
    cnt = getattr(self.packer, 'counters', None)
    if isinstance(cnt, dict):
      sh.packer.counters = dict(cnt)

  @staticmethod
  def _p145_run(sh, args) -> bool:
    try:
      # the clone gets its own shallow copy of CS with its dicts copied (msg_161 / msg_162: hyundaicanfd.create_ccnc
      # edits them in place; not reached on this car, CANFD_LKA_STEER_MSG without op longitudinal, but never shared)
      cs = copy.copy(args[6])
      for k, v in vars(args[6]).items():
        if isinstance(v, dict):
          setattr(cs, k, dict(v))
      sh.create_canfd_msgs(*args[:6], cs, args[7])
    except Exception:
      return False                 # never let a clone stop the controller (no clone = no cap)
    return True

  def _p145_step(self, args, CC) -> None:
    """Phase 145: start / run / end the clones, before this controller runs this frame.
    p138 (values.py P138_SHADOW): started at the first lateral-on frame after lateral-off frames in which the pre-138
    rule would hold other values (p138_diff); ended when its state equals this controller's, or after
    P138_SHADOW_MAX_FRAMES (at the cap or a failed run on a lateral-off frame its three pre-138 values carry on in
    p138_v, _p138_release). dry (values.py RAIN_DRY_SHADOW): started at the first frame in which rain mode can act
    (rain_active, rain_w >= RAIN_CLIMB_MIN_W, or the 5 s on-debounce completing this frame); ended only while it cannot
    (the same three, negated) and its state equals this controller's apart from the residual weight and what is blended
    by it (_P145_RAIN_W), or RAIN_DRY_TAIL_FRAMES after that - one clone per rain period."""
    P = CarControllerParams
    self.p138_stepped = self.dry_stepped = self.p145_failed = False
    if self.p145_kind is not None:
      return
    lat_on = bool(CC.latActive)
    if not (P.P138_SHADOW and P.FAST_RETURN_ARM_LAT_ONLY):
      self.p138_shadow, self.p138_diff = None, False
    elif self.p138_shadow is None and self.p138_diff and lat_on:
      self.p138_shadow, self.p138_frames = self._p145_clone('p138'), 0
      self.p138_diff, self.p138_v = False, (False, False, 0)
    # rain mode cannot act this frame: flag off, weight below RAIN_CLIMB_MIN_W (dry for Phase 133) and the 5 s on-debounce
    # not completing this frame. The dry clone starts only when this is False and is dropped only while it is True (the
    # weight decays toward 0 but never reaches it, so a start on rain_w > 0 re-made a clone every frame after rain).
    _off = (not self.rain_active and self.rain_w < P.RAIN_CLIMB_MIN_W
            and self.wiper_on_frames < P.RAIN_WIPER_ON_FRAMES - 1)
    if not P.RAIN_DRY_SHADOW or P.RAIN_POSTFILTER:   # Phase 151: nothing internal differs from dry: no dry clone
      self.dry_shadow = None
    elif self.dry_shadow is None and not _off:
      self.dry_shadow, self.dry_tail = self._p145_clone('dry'), 0
    if self.p138_shadow is not None:
      if self._p145_same(self.p138_shadow):
        self.p138_shadow = None      # converged: the pre-138 path is this path from here on
      elif self.p138_frames >= P.P138_SHADOW_MAX_FRAMES:
        self._p138_release(self.p138_shadow, lat_on)    # the time cap
    if self.dry_shadow is not None:
      self.dry_tail = self.dry_tail + 1 if _off else 0
      if _off and (self.dry_tail > P.RAIN_DRY_TAIL_FRAMES or self._p145_same(self.dry_shadow, _P145_RAIN_W)):
        self.dry_shadow = None
    for sh in (self.p138_shadow, self.dry_shadow):
      if sh is not None:
        self._p145_own_packer(sh)
        # what update() set before this call (mixins: MADS, lead data, longitudinal; frame / CarControlSP) - inputs only
        for k in _P138_SYNC:
          if k in self.__dict__:
            sh.__dict__[k] = self.__dict__[k]
    if self.p138_shadow is not None:
      _v0 = (self.p138_shadow.fr_episode, self.p138_shadow.mh_armed, self.p138_shadow.fr_restarts)
      if self._p145_run(self.p138_shadow, args):
        self.p138_frames += 1
        self.p138_stepped = True
      else:
        self.p145_failed, self.p145_failures = True, self.p145_failures + 1
        self.p138_shadow.fr_episode, self.p138_shadow.mh_armed, self.p138_shadow.fr_restarts = _v0
        self._p138_release(self.p138_shadow, lat_on)
    if self.dry_shadow is not None:
      if self._p145_run(self.dry_shadow, args):
        self.dry_stepped = True
      else:
        self.p145_failed, self.p145_failures = True, self.p145_failures + 1
        self.dry_shadow = None

  @property
  def guard_flags(self) -> int:
    """Phase 145 telemetry (GF_*), mirrored by card.py to carStateSP.steerGuardFlags."""
    return ((GF_BOUND if self.p138_bound else 0) | (GF_P138 if self.p138_shadow is not None else 0)
            | (GF_DRY if self.dry_shadow is not None else 0) | (GF_FAILED if self.p145_failed else 0)
            | (GF_HOLD_FREEZE if (self.hcf_bound or self.hcc_bound) else 0)
            | ((GF_RAIN_SLEW if self.rpf_on else 0) | (GF_SLIP_HOLD if self.rpf_hold_bound else 0)
               | (GF_RAIN_GAIN if self.rain_lim_on else 0) if CarControllerParams.RAIN_POSTFILTER else 0))

  @property
  def mdps_zero_flags(self) -> int:
    """Phase 155 review r2 telemetry (MZF_*), mirrored by card.py to carStateSP.mdpsZeroFlags. Phase 162: MZF_HAND also
    where the trend catch-up step lowered the message gain under a hand (cc_lag; never set with its kill). Phase 182:
    MZF_PRETURN while that step moves the bus angle (pto_c), MZF_HAND also where it lowered the message gain (pto_lag: a
    window-bound hand frame and its climb back; with it off the avoidance add's own cut, la_gain_cap). Phase 183: MZF_AVOID
    while the add is on the bus (la_q). Phase 203: MZF_PULL where the pull-away cut lowered the message gain (pac_cut).
    Phase 207: MZF_AFTER while an aftermath cap holds the gain down (acr_low). None is set with its kill."""
    return ((MZF_ACTIVE if self.mzc_active else 0) | (MZF_HAND if (self.mzc_hand or self.mzc_lag or self.cc_lag or self.pto_lag or self.la_gain_cap is not None) else 0)
            | (MZF_PRETURN if self.pto_c else 0) | (MZF_AVOID if self.la_q else 0)
            | (MZF_PULL if getattr(self, 'pac_cut', False) else 0)
            | (MZF_AFTER if getattr(self, 'acr_low', False) else 0))

  def _p138_release(self, sh, lat_on: bool) -> None:
    """Phase 145: drop the p138 clone before it converged (time cap or a failed run). On a lateral-off frame the
    pre-138 rule's three armed values (as the clone held them before this frame) carry on in p138_v / p138_diff, so the
    next re-engage still gets a pre-138 clone; on a lateral-on frame nothing carries on (the cap ends the guard)."""
    self.p138_shadow = None
    if not lat_on:
      self.p138_v = (bool(sh.fr_episode), bool(sh.mh_armed), int(sh.fr_restarts))
      self.p138_diff = self.p138_v != (bool(self.fr_episode), bool(self.mh_armed), int(self.fr_restarts))

  def _p145_same(self, sh, skip=frozenset()) -> bool:
    """Phase 145: the clone's state equals this controller's (every plain value and history), i.e. from here on the
    clone's path is this path. The Phase 104 / 108 registers that a lead / handover start sets afresh (_P138_DORMANT)
    are not compared while both machines are idle (nothing reads them then; fr_restarts is reset by the next press, the
    only way to a new episode)."""
    sh = sh.__dict__
    idle = not (self.fr_episode or self.fr_on or self.fr_hold or self.fr_after or self.mh_armed or self.mh_on)
    for k, v in self.__dict__.items():
      if k in _P145_OWN or k in _P264_LGL or k in _P138_SYNC or k in _P148_HCF or k in _P155_MZC or k in skip or (idle and k in _P138_DORMANT):
        continue
      if k in _P162_CC:
        continue
      if k in _P151_POST and CarControllerParams.RAIN_POSTFILTER:
        continue
      if k in _P172_TXL or k in _P182_PTO:   # Phase 172 / 182: the last bus steps' own state (a clone never runs them)
        continue
      if k in _P183_LA:    # Phase 183: the avoidance add's own state (a clone never runs it)
        continue
      if k in _P201_LA:    # Phase 201: the add's held lead (a clone never runs it)
        continue
      if k in _P184_PCR:   # Phase 184: the climb-back lift's own state (a clone never runs it)
        continue
      if k in _P203_PAC:   # Phase 203: the pull-away cut's own state (a clone never runs it)
        continue
      if k in ('lfr', 'fr_free'):   # Phase 220: the way back after the factory LFA (a clone never runs it), free restarts
        continue
      if k in _P221_AF:    # Phase 221: the state of the step after it (a clone never runs it)
        continue
      if k in _P263_HLG:   # Phase 263: the hand-lane-gap step's own state (a clone never runs it)
        continue
      if k in _P319_GGF:   # Phase 319: the sudden-grab step's own state (a clone never runs it)
        continue
      if k in _P325_LGH:   # Phase 325: the let-go hold's own state (a clone never runs it)
        continue
      if k in _P217_PF:    # Phase 217: the press floor's own state (a clone never runs it)
        continue
      if k in _P207_LOG:   # Phase 207: log only (a clone never writes it)
        continue
      if k in _P213_ZCH:   # Phase 213: the hard-frames-only step's own state (a clone never runs it)
        continue
      if k in _P214_LOG:   # Phase 214: log only (a clone never writes it)
        continue
      if k in _P204_HCC:   # Phase 204: the count-form freeze instance (a clone never runs the freeze)
        continue
      if k in _P205_LOG:   # Phase 205: telemetry only (a clone never writes it)
        continue
      if k in ('gw_relay', 'gw_flags') and any(getattr(self, n, None) is not None if how == 'runs' else getattr(self, n, 0)
                                               for n, how in _SHIFTS_CLONE):
        continue           # Phase 182 / 183 / 325: the relay telemetry of a bus angle with a shift the clone does not know
      w = sh.get(k)
      if isinstance(v, float):
        if not (isinstance(w, float) and (v == w or (v != v and w != w))):
          return False
      elif v is None or isinstance(v, (bool, int, str, tuple)):
        if type(v) is not type(w) or v != w:
          return False
      elif isinstance(v, (deque, list)):
        if not isinstance(w, type(v)) or list(v) != list(w):
          return False
      elif isinstance(v, (dict, set)):
        if v != w:
          return False
    return True

  def _p145_guard(self, gain_tx, wire_tx, hand: bool, wheel: float, gov_can, ws_prev: float, wf_prev: bool,
                  tx_rejected: bool, active: bool):
    """Phase 145 (values.py P138_SHADOW / RAIN_DRY_SHADOW): in a hand frame, the sent wire no further from the wheel
    than any running clone's (moved toward the wheel, never past it, from the angle sent last within the panda's
    window) and the sent gain and gain x |wire - wheel| not above any clone's. After a lowered frame the gain climbs
    back at the 37a rise cap. Returns (gain, wire)."""
    P = CarControllerParams
    self.p138_bound = False
    if gain_tx is None or not active or not (P.P138_SHADOW or P.RAIN_DRY_SHADOW):
      self.p138_cap = None
      return gain_tx, wire_tx
    g0 = gain_tx
    if self.p138_cap is not None:
      gain_tx = min(gain_tx, min(1.0, math.floor((self.p138_cap + P.ACIGAIN_RATE_UP_CAP_V[0]) / 0.004 + 1e-6) * 0.004))
    refs = []
    if hand and math.isfinite(wheel):
      for sh, ok in ((self.p138_shadow, self.p138_stepped), (self.dry_shadow, self.dry_stepped)):
        if sh is not None and ok:
          _act = bool(sh.steer_debug_flags & SF_WIRE_ACTIVE)
          refs.append((float(sh.aci_gain_wire) if _act else 0.0, abs(float(sh.wire_sent_last) - wheel)))
    if refs:
      e_sh = min(e for _, e in refs)
      if abs(wire_tx - wheel) > e_sh + 1e-6 and gov_can is not None:
        # toward the wheel to the clone's distance (rounded toward the wheel), between the wire and the wheel, within
        # what the panda allows from the angle sent last (a rejected echo: the measured angle, as tx_angle_last)
        _d_c, _a_c, _ref_c = gov_can
        _tx_c = int(round(wire_tx * 10.0))
        if wire_tx > wheel:
          _wh_c = math.ceil(wheel * 10.0 - 1e-9)
          _want_c = max(math.floor((wheel + e_sh) * 10.0 + 1e-9), _wh_c)
        else:
          _wh_c = math.floor(wheel * 10.0 + 1e-9)
          _want_c = min(math.ceil((wheel - e_sh) * 10.0 - 1e-9), _wh_c)
        _lo, _hi = min(_tx_c, _wh_c), max(_tx_c, _wh_c)
        _l_c = _ref_c if (not wf_prev or tx_rejected) else int(round(ws_prev * 10.0))
        _ilo, _ihi = max(_lo, _l_c - _d_c, -_a_c), min(_hi, _l_c + _d_c, _a_c)
        if _ilo <= _ihi:
          _c = int(_clip(_want_c, _ilo, _ihi))
          if abs(_c / 10.0 - wheel) < abs(wire_tx - wheel):
            wire_tx = _c / 10.0
            self.p138_bound = True
      e = abs(wire_tx - wheel)
      cap = min((g if (e <= es + 1e-9 or e <= 1e-9) else g * es / e) for g, es in refs)
      cap = math.floor(max(cap, 0.0) / 0.004 + 1e-6) * 0.004
      if gain_tx > cap:
        gain_tx = cap
        self.p138_bound = True
    self.p138_cap = gain_tx if gain_tx < g0 - 1e-6 else None
    return gain_tx, wire_tx

  def _tx_envelope_passive(self, bus_tx: float, active: bool, gov_can, meas: float, v_ego: float, rej: bool,
                           after: bool) -> bool:
    """Phase 172 (values.py TX_ENVELOPE_PASSIVE): the last step on the bus frame, after the zero-offset shift. True: this
    active frame goes out passive (LKAS_ANGLE_ACTIVE=1, gain 0, angle = STEERING_ANGLE_2) because the panda has to drop
    it - the bus angle is outside the widest window around the panda's reference, or the widest envelope, the panda can
    use this frame - in the reject loop: the governor's window around its reference and its envelope do not meet (the
    wheel is outside the envelope by more than the window), or the frame before went out passive here (`after`: the
    loop's last frames, the governor's reference already the wheel now, the panda's the wheel a frame ago). Nothing else
    changes: the next frame reads a rejected echo (create_canfd_msgs), as after the dropped frame the build without this
    phase sent here. State: the panda's reference after the frame sent (txl_ref_c, the angle packed), the wheel
    (txl_meas_c), the lowest recent speed (txl_v_*)."""
    P = CarControllerParams
    if not P.TX_ENVELOPE_PASSIVE or self.p145_kind is not None:
      return False
    m_c = int(round(meas * 10.0))
    self.txl_v_blk, self.txl_v_n = min(self.txl_v_blk, v_ego), self.txl_v_n + 1
    v_lo = min(self.txl_v_blk, self.txl_v_prev)       # the lowest speed of the last V_FRAMES frames or more (two blocks)
    if self.txl_v_n >= P.TX_ENVELOPE_PASSIVE_V_FRAMES:
      self.txl_v_prev, self.txl_v_blk, self.txl_v_n = self.txl_v_blk, 1e3, 0
    # the panda may hold a newer, lower sample while the speed falls (V_MARGIN), and rounds its speed to 1 mm/s
    v_lo -= 0.01 + (P.TX_ENVELOPE_PASSIVE_V_MARGIN if v_ego < self.txl_v_last else 0.0)
    self.txl_v_last = v_ego
    # the panda's reference: the angle packed last frame; after a dropped frame the wheel, sampled between then and now
    if rej or self.txl_ref_c is None:
      lo, hi = (m_c, m_c) if self.txl_meas_c is None else (min(self.txl_meas_c, m_c), max(self.txl_meas_c, m_c))
    else:
      lo = hi = self.txl_ref_c
    self.txl_meas_c = m_c
    out = False
    if active and gov_can is not None and (after or abs(gov_can[2]) - gov_can[0] > gov_can[1]):
      vf = max(v_lo - 1.0, 1.0)   # the panda: its lowest speed sample less 1 m/s
      # (+0.01: the panda truncates a float32 value; never a narrower window or envelope than the panda's. The envelope
      # binds where an output stage keeps the bus near the wheel: the Phase 151 rain slew.)
      d_hi = int(get_max_angle_delta_vm(vf, self.BASELINE_VM, self.params) * 10.0 + 1.01)
      a_hi = int(get_max_angle_vm(vf, self.BASELINE_VM, self.params) * 10.0 + 1.01)
      b_c = int(round(bus_tx * 10.0))
      out = max(lo - b_c, b_c - hi) > d_hi or abs(b_c) > a_hi
    self.txl_ref_c = int(round(bus_tx * 10.0)) if (active and not out) else m_c
    return out

  def _preturn_off_wire(self, CS, gain_tx, bus_tx: float, wheel: float, s2, gov_can, hand: bool, active: bool):
    """Phase 182 (values.py CORNER_PRETURN_OFF_WIRE): the corner pre-turn add (Phase 107a, CarControlSP.cornerAheadAddDeg)
    taken off the bus angle on every frame that is not a hand frame - the last step on the message, after Phase 172.
    controlsd still computes and publishes the add and every state of the chain above is the build's with the switch off,
    so (gain_tx, bus_tx) IS that build's message (with the avoidance add, Phase 183, on it). On a hand frame (EPS flag, driver_pressed, raw |torque| >=
    FAST_RETURN_NM, or no STEERING_ANGLE_2: every strict frame) the build already has the add off the wire (Phase 120),
    and this step sends that message: the build's bus angle where the panda window from the angle really sent last
    reaches it; else the angle of the window nearest to it inside the range between the build's angle and the wheel
    (both frames, never past either: gain x |bus - wheel| <= the build's with the build's gain), and where the window
    does not reach that range either, the nearest angle of the window with the gain lowered by the force ratio (both
    frames; 0 across the wheel). Inside that range the bus angle moves no farther from the wheel than the angle sent
    last by more than the build's own angle moved away from it this frame (no push back against a hand that arrived
    while the bus angle was nearer the wheel than the build's). After a lowered frame the gain climbs back at the 37a
    rise cap (the rain rate in rain), never above the build's. Other frames: the bus angle goes to the build's minus the
    share of the add the build still has on its wire (at most Phase 120's ant_wire_w of it is off there; it comes back over
    ANT_WIRE_RELEASE_FRAMES after a hand), moving per frame no more than the build's own bus angle moved (at least one
    0.1 step) and inside the panda window and envelope from the angle sent last; a Phase 151 slip hold keeps the shift
    from changing toward the held side; the message gain is the build's (or its climb back). Rain mode the same (after
    the Phase 151 output stage: no faster than its bus angle). No add is taken off (the shift goes back to 0 at that
    rate) while the factory-LFA follow band binds, and without STEERING_ANGLE_2 (a hand frame).
    With the avoidance add on the bus (Phase 183, pto_in) the build is the message before both angle steps: a hand frame is
    judged once, here, on the angle really sent (both shifts in it), so two shifts that cancel each other are no cut.
    Passive frames, a Phase 172 passive frame, no governor: the build's message, and the shift restarts from 0; the first
    frame after a passive one or a rejected echo sends the build's angle as well. A governor resync is an ordinary frame
    whose window is the build's own jump.
    The Phase 145 clones do not run it. Returns (gain, bus angle)."""
    P = CarControllerParams
    if not P.CORNER_PRETURN_OFF_WIRE or self.p145_kind is not None:
      return gain_tx, bus_tx          # (nothing written: with the kill the state keeps its __init__ values)
    self.pto_lag = False
    s2_ok = s2 is not None and math.isfinite(s2) and math.isfinite(wheel)
    b_c = int(round(bus_tx * 10.0)) if (active and math.isfinite(bus_tx)) else None
    b_last, self.pto_b_last_c = self.pto_b_last_c, b_c
    # the message before the avoidance add (Phase 183: its bus angle, and whether the add could not get into the hand range)
    b0, b0_c, la_lag = self.pto_in if (self.pto_in is not None and b_c is not None) else (bus_tx, b_c, False)
    b0_last, self.pto_b0_last_c = self.pto_b0_last_c, b0_c
    if b_c is None or gov_can is None or gain_tx is None:
      # passive / no governor: the build's message (after a passive frame the governor's reference is the panda's)
      self.pto_c, self.pto_gain_cap = 0, None
      self.pto_bus_last_c = b_c if (b_c is not None and gain_tx is not None) else None
      if la_lag and gain_tx is not None:
        gain_tx = self._cc_force_gain(gain_tx, b0, bus_tx, wheel, s2, s2_ok, True)
      return gain_tx, bus_tx
    # the panda's reference: the bus angle sent last; after a passive frame or a rejected echo the measured angle, which
    # the governor's own reference already is then (Phase 38-2 / 38-3 mirror; the shift restarts from 0)
    n_prev = None if bool(getattr(CS, "tx_rejected", False)) else self.pto_bus_last_c
    d_c, a_c, ref = gov_can
    if n_prev is not None:
      ref = n_prev
    # The window from the angle really sent last: the governor's, or the build's own move of this frame where that is larger
    # (a governor resync), and the envelope or the build's own angle - so the panda takes every frame here that it takes
    # from the build, and with no shift the message is the build's in every frame, its resync jumps included.
    if b0_last is not None:
      d_c = max(d_c, abs(b0_c - b0_last))
    a_c = max(a_c, abs(b0_c))
    wlo, whi = max(ref - d_c, -a_c), min(ref + d_c, a_c)
    if wlo > whi:                      # (the envelope shrank past the window: as near to the build's angle as the window goes)
      wlo = whi = int(_clip(b_c, ref - d_c, ref + d_c))
    hand = bool(hand) or not s2_ok
    if n_prev is None or b_last is None:
      n_c = b_c                        # the panda's reference is not known to the unit (a passive or blocked frame before
      #                                  this one: the wheel, sampled a frame ago): the build's angle, the shift starts next
    elif hand:
      # toward the build's message; where the avoidance add could not get into its hand range, toward the one without it
      h_c, h_last = (b0_c, b0_last) if la_lag else (b_c, b_last)
      lo, hi = self._cc_hand_range(h_c, wheel, s2, s2_ok)
      slo, shi = max(h_c + lo, wlo), min(h_c + hi, whi)
      n_c = int(_clip(h_c, slo, shi)) if slo <= shi else int(_clip(h_c, wlo, whi))
      if slo <= shi and h_last is not None:
        # ... and no farther from the wheel than the angle sent last by more than the build's own angle moved away from
        # it this frame (both frames): a hand that arrives while the bus angle is nearer the wheel than the build's
        # is not pushed back while the build's angle comes to it (Phase 120 taking the add off at the window rate)
        for wh in ((wheel, s2) if s2_ok else (wheel,)):
          w10 = wh * 10.0
          r = abs(n_prev - w10) + max(abs(h_c - w10) - abs(h_last - w10), 0.0)
          slo, shi = max(slo, math.ceil(w10 - r - 1e-9)), min(shi, math.floor(w10 + r + 1e-9))
        if slo <= shi:
          n_c = int(_clip(h_c, slo, shi))
    else:
      add = float(getattr(self._cc_sp, 'cornerAheadAddDeg', 0.0) or 0.0)
      if not math.isfinite(add) or bool(self.gw_band_prev):
        add = 0.0                    # (the factory-LFA follow band binds the request to the wheel: no shift there)
      k0 = self.pto_c
      # w: the share of the add that is not to be taken off here. Phase 120's weight is 1 on any frame with a hand and goes
      # down over ANT_WIRE_RELEASE_FRAMES, but its shift ends at the wheel and moves at the panda rate: after a one-frame
      # torque spike the wire still carries the add. So no more than the wire really dropped, or than the share this step
      # had left on the bus last frame (the removal goes on from where it is; after a held hand that is all of it).
      w = 0.0
      if P.ANT_WIRE_SHADOW and P.ANT_GAIN_SHADOW and self.ant_wire_w > 0.0 and add != 0.0:
        w = min(self.ant_wire_w, float(_clip(max(self.pto_wire_off / add, 1.0 + k0 / (10.0 * add)), 0.0, 1.0)))
      t_c = b_c - int(round((1.0 - w) * add * 10.0))
      lim = max(abs(b_c - b_last), 1)                      # no larger step than the build's own bus angle (or 0.1)
      n_c = int(_clip(t_c, n_prev - lim, n_prev + lim))
      _sh = int(getattr(self, 'slip_hold', 0) or 0)
      if _sh and ((n_c - b_c) - k0) * _sh > 0:
        n_c = b_c + k0               # Phase 151 slip hold: the shift does not grow toward the held side
      n_c = int(_clip(n_c, wlo, whi))
    gain = gain_tx
    if hand:
      if n_c != b0_c:                  # force not above the message before both angle steps, on the angle really sent
        gain = self._cc_force_gain(gain_tx, b0, n_c / 10.0, wheel, s2, s2_ok, True)
    elif la_lag and abs(n_c / 10.0 - s2) > abs(b0 - s2) + 1e-9:
      # a hand by the avoidance add's own test only (raw 60 - 120 Nm, no strict frame), the add not off yet and the angle
      # farther from the MDPS's own angle than the message before both steps: no more force than the same message without
      # the add, or - where the two shifts cancel - than the message before both
      gain = max(self._cc_force_gain(gain_tx, b0 + (n_c - b_c) / 10.0, n_c / 10.0, wheel, s2, s2_ok, True),
                 gain_tx if n_c == b0_c else self._cc_force_gain(gain_tx, b0, n_c / 10.0, wheel, s2, s2_ok, False))
    if self.pto_gain_cap is not None:   # the climb back after a cut (as the zero-offset shift's)
      # (also while the Phase 148 hold freeze is on: the incoming gain carries the freeze already and is never exceeded -
      # stopping here as well would keep this step's own cut for the whole hold, far below the frozen level)
      up = P.ACIGAIN_RATE_UP_CAP_V[0]
      if getattr(self, 'rain_lim_rate', None) is not None:
        up = min(up, float(self.rain_lim_rate))
      up = max(up, self._post_cut_up())     # (Phase 184: at once from the 3rd frame without a hand)
      gain = min(gain, min(1.0, math.floor((self.pto_gain_cap + up) / 0.004 + 1e-6) * 0.004))
    self.pto_gain_cap = gain if gain < gain_tx - 1e-6 else None
    self.pto_lag = gain < gain_tx - 1e-9
    self.pto_c, self.pto_bus_last_c = n_c - b_c, n_c
    return gain, (bus_tx if n_c == b_c else n_c / 10.0)

  def _avoid_first_off_wire(self, CS, gain_tx, bus_tx: float, wheel: float, s2, gov_can, hand: bool, floor: bool, active: bool):
    """Phase 221 (controlsd LANE_AVOID_FIRST; CarControlSP.laneAvoidFirstPct): while the model avoids, that part of the lane
    share on the bus (la_q, Phase 183) is taken off the bus angle again - the last step on the message, on frames without a
    hand only. Everything before it ran as without it and none of it reads this step's state, so (gain_tx, bus_tx) IS the
    message of the build without the phase on every frame.
    Hand frame (EPS flag, driver_pressed, raw |torque| >= FAST_RETURN_NM, no STEERING_ANGLE_2) and press-floor frame: that
    message; where the panda window from the angle really sent last does not reach its angle, the nearest angle inside the
    range between it and the wheel (both frames, never past either, no farther from the wheel than the angle sent last by
    more than the build's own angle moved away) at its gain; where the window does not reach that range either, the nearest
    angle with the gain lowered by the force ratio (both frames; 0 across the wheel). So gain <= the build's and
    gain x |bus - wheel| <= the build's in both frames, on every such frame, by the last two lines before the return.
    After a lowered frame the gain climbs back at the 37a cap (as the pre-turn removal's), never above the build's.
    Other frames: the angle goes to the build's minus the part, per frame at most 0.1 deg more than the build's own angle
    moved, inside the panda window; the gain is the build's. No part (the shift goes back to 0 at that rate) while a light
    hand holds by the share step's own test (la_quiet 0) and in the factory-LFA follow band. A Phase 151 slip hold keeps the
    shift from changing toward the held side. Passive frame, rejected echo, no governor: the build's message, the shift
    restarts from 0. The Phase 145 clones do not run it. Returns (gain, bus angle)."""
    P = CarControllerParams
    k0 = getattr(self, 'af_c', None)
    ok = bool(active and gov_can is not None and gain_tx is not None and math.isfinite(bus_tx) and not getattr(CS, "tx_rejected", False))
    pct = int(getattr(self._cc_sp, 'laneAvoidFirstPct', 0) or 0)
    off = 0
    if ok and pct > 0 and self.la_quiet > 0 and not bool(self.gw_band_prev):
      off = int(round(min(pct, 100) * self.la_q / 100.0))
    if not ok or (k0 is None and not off):
      if k0 is not None:
        del self.af_c, self.af_b_c, self.af_cap
      return gain_tx, bus_tx
    b_c = int(round(bus_tx * 10.0))
    if k0 is None:                     # the angle sent last frame is not known here: the shift starts next frame
      self.af_c, self.af_b_c, self.af_cap = 0, b_c, None
      return gain_tx, bus_tx
    b_last, cap = self.af_b_c, self.af_cap
    ref = b_last + k0                  # the angle really sent last frame (the panda's reference)
    d_c, a_c = max(gov_can[0], abs(b_c - b_last)), max(gov_can[1], abs(b_c))   # (as the pre-turn removal's window)
    wlo, whi = max(ref - d_c, -a_c), min(ref + d_c, a_c)
    if wlo > whi:
      wlo = whi = int(_clip(b_c, ref - d_c, ref + d_c))
    s2_ok = s2 is not None and math.isfinite(s2) and math.isfinite(wheel)
    hand = bool(hand) or bool(floor) or not s2_ok
    gain = gain_tx
    if hand:
      lo, hi = self._cc_hand_range(b_c, wheel, s2, s2_ok)
      slo, shi = max(b_c + lo, wlo), min(b_c + hi, whi)
      n_c = int(_clip(b_c, slo, shi)) if slo <= shi else int(_clip(b_c, wlo, whi))
      if slo <= shi:
        for wh in ((wheel, s2) if s2_ok else ()):
          w10 = wh * 10.0
          r = abs(ref - w10) + max(abs(b_c - w10) - abs(b_last - w10), 0.0)
          slo, shi = max(slo, math.ceil(w10 - r - 1e-9)), min(shi, math.floor(w10 + r + 1e-9))
        if slo <= shi:
          n_c = int(_clip(b_c, slo, shi))
    else:
      lim = abs(b_c - b_last) + 1
      n_c = int(_clip(b_c - off, ref - lim, ref + lim))
      _sh = int(getattr(self, 'slip_hold', 0) or 0)
      if _sh and ((n_c - b_c) - k0) * _sh > 0:
        n_c = b_c + k0
      n_c = int(_clip(n_c, wlo, whi))
    if cap is not None:                # the climb back after a cut
      up = P.ACIGAIN_RATE_UP_CAP_V[0]
      if getattr(self, 'rain_lim_rate', None) is not None:
        up = min(up, float(self.rain_lim_rate))
      up = max(up, self._post_cut_up())
      gain = min(gain, min(1.0, math.floor((cap + up) / 0.004 + 1e-6) * 0.004))
    if hand and n_c != b_c:            # the bound: gain and gain x |bus - wheel| not above the build's, both frames
      gain = min(gain, self._cc_force_gain(gain_tx, bus_tx, n_c / 10.0, wheel, s2, s2_ok, True))
    self.af_c, self.af_b_c, self.af_cap = n_c - b_c, b_c, (gain if gain < gain_tx - 1e-6 else None)
    if n_c == b_c and not off and self.af_cap is None:
      del self.af_c, self.af_b_c, self.af_cap
    return gain, (bus_tx if n_c == b_c else n_c / 10.0)

  def _hand_lane_gap_wire(self, CS, gain_tx, bus_tx: float, tx_angle: float, wire: float, faded: bool, tq: float, wheel: float,
                          s2, gov_can, grip: bool, blink: bool, floor: bool, active: bool):
    """Phase 263 (values.py HAND_LANE_GAP_ON_WIRE / HAND_LANE_GAP_RELIEF; CarControlSP.handGapCdeg): the hand-lane gap of
    controlsd (Phase 115) on the bus angle itself - the last step on the message. (gain_tx, bus_tx) IS the message of the
    build with both switches off on every frame; the step writes nothing the chain reads.
    tx_angle: the chain's angle without the fade, wire: with it (the Phase 106 step). The shift hlg_c (0.1 deg) moves the
    bus angle from the build's toward the side of tx_angle, never past it, and never gives back the corner pre-turn add
    the fade had off. It is there only while nobody opposes (hlg_tq); else the bus goes back to the build's angle.
    Strict frame (EPS flag, driver_pressed, raw |torque| >= HAND_LANE_GAP_STRICT_NM, no STEERING_ANGLE_2) or press-floor
    frame: gain and gain x |bus - wheel| not above the build's, both angle frames. In a run of up to HAND_LANE_GAP_SHOCK_FRAMES such
    frames without a flag (a road shock) the angle stays and the gain is back on the next frame; otherwise the angle goes
    back to the build's at the panda's rate and the gain climbs at the 37a rise cap. Returns (gain, bus angle)."""
    P = CarControllerParams
    if blink:
      self.hlg_blink = self.frame
    elif self.frame - getattr(self, 'hlg_blink', self.frame) > P.HAND_LANE_GAP_BLINKER_FRAMES:
      del self.hlg_blink
    allow = float(getattr(self._cc_sp, 'handGapCdeg', 0) or 0) / 100.0
    k0 = getattr(self, 'hlg_c', None)
    ok = bool(active and gov_can is not None and gain_tx is not None and math.isfinite(bus_tx) and not getattr(CS, "tx_rejected", False))
    if not ok or (k0 is None and allow <= 0.0):
      if k0 is not None:
        del self.hlg_c, self.hlg_b_c, self.hlg_cap, self.hlg_tq, self.hlg_open, self.hlg_run
      return gain_tx, bus_tx
    b_c = int(round(bus_tx * 10.0))
    # who opposes: the raw torque, each frame limited (a shock of a few frames is no hand), smoothed over about 0.1 s. While
    # it does not push against the request's side the allowed gap opens; a hand that comes back closes it again
    _lim = P.HAND_LANE_GAP_TQ_CLIP
    tq_l = min(max(tq, -_lim), _lim)
    if k0 is None:                     # the angle sent last frame is not known here: the shift starts next frame
      # (the smoothing starts at this frame's torque: the hand that started the gap opposes from the first frame on)
      self.hlg_c, self.hlg_b_c, self.hlg_cap, self.hlg_tq, self.hlg_open, self.hlg_run = 0, b_c, None, tq_l, 0.0, 0
      return gain_tx, bus_tx
    dw = tx_angle - wheel
    side = 1.0 if dw >= 0.0 else -1.0
    self.hlg_tq += (tq_l - self.hlg_tq) * P.HAND_LANE_GAP_TQ_ALPHA
    opposed = -side * self.hlg_tq >= P.HAND_LANE_GAP_RELIEF_NM
    if P.HAND_LANE_GAP_RELIEF:
      if allow <= 0.0 or grip:
        self.hlg_open = 0.0
      elif not opposed:
        self.hlg_open = min(self.hlg_open + P.HAND_LANE_GAP_OPEN_DPS * DT_CTRL, P.HAND_LANE_GAP_OPEN_MAX)
      else:
        self.hlg_open = max(min(self.hlg_open, max(abs(dw) - allow, 0.0)) - P.HAND_LANE_GAP_CLOSE_DPS * DT_CTRL, 0.0)
    s2_ok = s2 is not None and math.isfinite(s2) and math.isfinite(wheel)
    strict = bool(grip or floor or abs(tq) >= P.HAND_LANE_GAP_STRICT_NM or not s2_ok)
    shock = strict and not grip and not floor and s2_ok and self.hlg_run < P.HAND_LANE_GAP_SHOCK_FRAMES
    self.hlg_run = 0 if not strict else (self.hlg_run + 1 if shock else P.HAND_LANE_GAP_SHOCK_FRAMES)
    # how far the fade moved the wire toward the wheel, and how far it should
    off = 0
    if (faded and allow > 0.0 and not opposed and not hasattr(self, 'hlg_blink') and not bool(self.gw_band_prev) and not self.rain_active
        and float(self.rain_w or 0.0) < P.RAIN_CLIMB_MIN_W):
      had = (tx_angle - wire) * side
      want = abs(dw) - allow if P.HAND_LANE_GAP_ON_WIRE else abs(float(self._cc_sp.pressFadeDeg))
      want = max(want - (self.hlg_open if P.HAND_LANE_GAP_RELIEF else 0.0), self.ant_add_deg * side, 0.0)
      off = int(side) * max(int(math.floor((had - want) * 10.0 + 1e-6)), 0)
    d_c, a_c = max(gov_can[0], abs(b_c - self.hlg_b_c)), max(gov_can[1], abs(b_c))   # (as Phase 221's window)
    ref = self.hlg_b_c + k0            # the angle really sent last frame (the panda's reference)
    wlo, whi = max(ref - d_c, -a_c), min(ref + d_c, a_c)
    if wlo > whi:
      wlo = whi = int(_clip(b_c, ref - d_c, ref + d_c))
    n_c = b_c + off
    if strict:                         # a shock: the angle stays inside the range; else back to the build's angle
      n_c = int(_clip(ref, min(b_c, n_c), max(b_c, n_c))) if (shock and k0) else b_c
    n_c = int(_clip(n_c, wlo, whi))
    _sh = int(getattr(self, 'slip_hold', 0) or 0)
    if _sh and not strict and ((n_c - b_c) - k0) * _sh > 0:
      n_c = int(_clip(b_c + k0, wlo, whi))
    gain, cap = gain_tx, self.hlg_cap
    if cap is not None:                # the climb back after the cut of a hand frame
      up = max(P.ACIGAIN_RATE_UP_CAP_V[0], self._post_cut_up())
      gain = cap = min(gain, min(1.0, math.floor((cap + up) / 0.004 + 1e-6) * 0.004))
    if strict and n_c != b_c:          # the bound: gain and gain x |bus - wheel| not above the build's, both frames
      gain = min(gain, self._cc_force_gain(gain_tx, bus_tx, n_c / 10.0, wheel, s2, s2_ok, True))
      if not shock:
        cap = gain
    self.hlg_c, self.hlg_b_c, self.hlg_cap = n_c - b_c, b_c, (cap if cap is not None and cap < gain_tx - 1e-6 else None)
    if allow <= 0.0 and n_c == b_c and self.hlg_cap is None:
      del self.hlg_c, self.hlg_b_c, self.hlg_cap, self.hlg_tq, self.hlg_open, self.hlg_run
    return gain, (bus_tx if n_c == b_c else n_c / 10.0)

  def _grab_gain_fall(self, gain_tx, bus_tx: float, active: bool, yld, tq: float, wheel: float, s2, blink: bool, grip: bool, lamp: int = 0,
                      lat: bool = False):
    """Phase 319 (values.py GRAB_GAIN_FALL): the message gain goes down to the yield target at once when the driver takes the
    wheel against op, without waiting for the EPS flag - the last step on the message, on the gain only. gain_tx IS the
    message of the build with the switch off; everything above ran as with it off and none of it reads this step's state.
    The sent gain is min(gain_tx, cap) on every frame, so neither the gain nor gain x |bus - wheel| is ever above that build.

    Start: raw |torque| >= GRAB_GAIN_FALL_NM and not falling, against op's side in both wheel frames (steeringAngleDeg,
    STEERING_ANGLE_2), GRAB_GAIN_FALL_FRAMES frames in a row (GRAB_GAIN_FALL_FRAMES_CITY below GRAB_GAIN_FALL_CITY_KPH),
    and the torque on that side with at least GRAB_GAIN_FALL_SIDE_NM in the GRAB_GAIN_FALL_SIDE_FRAMES frames before (a road
    shock changes its sign, a hand does not).
    The cap goes from the gain sent last toward the yield target of this frame (the gain block's own curve at the
    hold-compensated torque; yld = its arguments) by GRAB_GAIN_FALL_RATE a frame, not below GRAB_GAIN_FALL_FLOOR, and does
    not rise on such a frame.
    The way back goes by the torque on the side of the hand that set the cap (a road shock changes its side: no hand). The
    let-go is Phase 154's: below HOLD_CLIMB_RELEASE_HARD_NM once, or HOLD_CLIMB_RELEASE_FRAMES frames below
    HOLD_CLIMB_RELEASE_NM or not against op; from there the message is that build's again within HOLD_CLIMB_RETURN_FRAMES.
    While the Phase 148 freeze holds against the torque of the frame there is no let-go. Before it the cap stays while a
    press flag is up or the torque holds at GRAB_GAIN_FALL_NM. With a hand that has eased off below that
    (GRAB_GAIN_FALL_WAIT_RUN grab frames in a row, or the freeze is on) it waits GRAB_GAIN_FALL_WAIT_FRAMES and climbs by
    the 37a rise cap to HOLD_CLIMB_RATCHET_FLOOR x the gain sent before the grab; while the freeze is on to that one's own
    floor (in rain the lower of its two), so no gain rises in a hold beyond what Phase 154 allows. After a shorter knock it
    climbs at once and all the way.
    Not at all with a blinker / lane-change hold / op lane change and GRAB_GAIN_FALL_BLINKER_FRAMES after: a cap that stands
    when one starts is no longer lowered or renewed, and it is handed over (Phase 326, values.py GRAB_GAIN_TURN_HANDOVER;
    with that off it is dropped in that frame and the gain jumps). While the hand still holds GRAB_GAIN_FALL_NM against op it
    stays, as without a blinker, but only as long as the rest of GRAB_GAIN_FALL_BLINKER_FRAMES is enough to climb by the 37a
    rise cap, and not under a torque toward the one side of the blinker (lamp: +1 left, -1 right, 0 none / both): that push
    is what starts op's lane change (desire_helper.py), and against a weaker op it is a lighter one. Otherwise, and for good
    from the first such frame, it climbs by the let-go law above. So it is gone before this step can start again, and from
    there on the message is that build's. A frame of the press floor keeps that step's gain.
    A passive frame or one with gain 0 ends the cap here; while the hand goes on it is kept beside this law (lat: lateral
    control is on; Phase 330, _grab_gain_keep, on the result of every frame).
    The Phase 145 clones do not run it."""
    P, d = CarControllerParams, self.__dict__
    wait = int(P.GRAB_GAIN_FALL_BLINKER_FRAMES) if blink else d.get('ggf_blink', 0) - 1
    if wait >= 0:
      d['ggf_blink'] = wait
    else:
      d.pop('ggf_blink', None)
    floor_on = bool(getattr(self, 'pf_on', False))
    against = active and s2 is not None and tq * (bus_tx - wheel) < 0.0 and tq * (bus_tx - s2) < 0.0   # (False on a non-finite value)
    if wait >= 0 or not active or gain_tx is None or not gain_tx > 0.0:
      cap, ret, left, g = d.get('ggf_cap'), d.get('ggf_ret'), d.get('ggf_turn', int(P.GRAB_GAIN_FALL_BLINKER_FRAMES)), gain_tx
      dead = not active or gain_tx is None or not gain_tx > 0.0
      gone = (cap, d['ggf_hand']) if dead and cap is not None and ret is None else None      # (Phase 330)
      if not P.GRAB_GAIN_TURN_HANDOVER or dead:
        cap = None
      if cap is not None:                                # Phase 326: the cap that stood when the blinker started
        cap, up = max(cap, d.get('ggf_last', cap)), P.ACIGAIN_RATE_UP_CAP_V[0]
        stay = against and tq * d['ggf_hand'] >= P.GRAB_GAIN_FALL_NM and not tq * lamp > 0.0
        if ret is not None or not stay or gain_tx - cap > up * (left - 1):
          ret = ret or 0
          cap += max(up, (gain_tx - cap) / max(1, min(left, P.HOLD_CLIMB_RETURN_FRAMES - 2 - ret)))
          d['ggf_ret'] = ret + 1
        if cap < gain_tx - 1e-9:
          d['ggf_cap'], d['ggf_turn'] = cap, left - 1
          if not floor_on:
            g = min(g, math.floor(cap / 0.004 + 1e-6) * 0.004)
        else:
          cap = None
      for k in _P319_GGF - ({'ggf_blink'} if cap is None else {'ggf_blink', 'ggf_cap', 'ggf_hand', 'ggf_ret', 'ggf_turn'}) - _P330_KEEP:
        d.pop(k, None)
      return self._grab_gain_keep(g, gone, dead, lat, wait >= 0, tq, against, grip, floor_on)
    tqa, cap, last = abs(tq), d.get('ggf_cap'), d.get('ggf_last', gain_tx)
    # the torque run on one side: + / - the frames in a row at GRAB_GAIN_FALL_SIDE_NM or more
    side = d.get('ggf_side', 0)
    if tqa < P.GRAB_GAIN_FALL_SIDE_NM:
      side = 0
    elif tq > 0.0:
      side = min(max(side, 0) + 1, 10 ** 6)
    else:
      side = max(min(side, 0) - 1, -10 ** 6)
    grab = tqa >= P.GRAB_GAIN_FALL_NM and not self.fr_falling and yld is not None and not floor_on and against
    run = min(d.get('ggf_run', 0) + 1, 10 ** 6) if grab else 0
    need = P.GRAB_GAIN_FALL_FRAMES if yld is not None and yld[1] >= P.GRAB_GAIN_FALL_CITY_KPH else P.GRAB_GAIN_FALL_FRAMES_CITY
    h = tq * d.get('ggf_hand', 0.0)                      # the torque on the side of the hand that set the cap
    if grab and run >= need and abs(side) > P.GRAB_GAIN_FALL_SIDE_FRAMES:
      if cap is None:
        d['ggf_floor'] = P.HOLD_CLIMB_RATCHET_FLOOR * last
      ref = last if cap is None else min(cap, last)
      tgt = max(compute_torque_reduction_gain(yld[0], yld[1], True, 1.0, yld[2], rate_dn_floor=2.0, **yld[3]), P.GRAB_GAIN_FALL_FLOOR)
      if tgt < ref:
        cap = max(tgt, ref - P.GRAB_GAIN_FALL_RATE)
      elif cap is None:
        cap = max(ref, P.GRAB_GAIN_FALL_FLOOR)
      d['ggf_hand'] = 1.0 if tq > 0.0 else -1.0
      d.pop('ggf_low', None)
      d.pop('ggf_ret', None)
      if run >= P.GRAB_GAIN_FALL_WAIT_RUN:
        d['ggf_wait'] = int(P.GRAB_GAIN_FALL_WAIT_FRAMES)
    elif cap is not None and not (grab and h > 0.0):
      ret = d.get('ggf_ret')
      held = self.hcf_on and tq * self.hcf_sgn >= P.HOLD_CLIMB_RELEASE_NM   # the Phase 148 freeze holds against this torque
      if ret is None:
        low = 0 if h >= P.HOLD_CLIMB_RELEASE_NM and (against or grip or held) else d.get('ggf_low', 0) + 1
        d['ggf_low'] = low
        if h < P.HOLD_CLIMB_RELEASE_HARD_NM or low >= P.HOLD_CLIMB_RELEASE_FRAMES:
          ret = 0
      if ret is not None and not held:                   # let go: back within HOLD_CLIMB_RETURN_FRAMES (as Phase 150)
        d['ggf_ret'] = ret + 1
        cap += max(P.ACIGAIN_RATE_UP_CAP_V[0], (gain_tx - cap) / max(1, P.HOLD_CLIMB_RETURN_FRAMES - 2 - ret))
      elif grip or (h >= P.GRAB_GAIN_FALL_NM and against):
        pass
      elif d.get('ggf_wait', 0) > 0:
        d['ggf_wait'] -= 1
      elif 'ggf_wait' in d or self.hcf_on:               # an eased hand: up to half of the gain before the grab, or
        half = d['ggf_floor']                            # to the freeze's own floor(s) while one is on
        if self.hcf_on and self.hcf_floor is not None:
          half = self.hcf_floor if self.rpf_hcf_r is None else min(self.hcf_floor, self.rpf_hcf_floor)
        cap = max(cap, min(cap + P.ACIGAIN_RATE_UP_CAP_V[0], half))
      else:
        cap += P.ACIGAIN_RATE_UP_CAP_V[0]
      if cap >= gain_tx:
        cap = None
    g = gain_tx
    if cap is not None and not floor_on:
      g = min(g, math.floor(cap / 0.004 + 1e-6) * 0.004)
    for k, x in (('ggf_side', side), ('ggf_run', run)):
      if x:
        d[k] = x
      else:
        d.pop(k, None)
    if cap is None:
      for k in ('ggf_cap', 'ggf_hand', 'ggf_floor', 'ggf_wait', 'ggf_low', 'ggf_ret'):
        d.pop(k, None)
    else:
      d['ggf_cap'] = cap
    if run or cap is not None:
      d['ggf_last'] = g
    else:
      d.pop('ggf_last', None)
    return self._grab_gain_keep(g, None, False, lat, False, tq, against, grip, floor_on)

  def _grab_gain_keep(self, g, gone, dead: bool, lat: bool, turn: bool, tq: float, against: bool, grip: bool, floor_on: bool):
    """Phase 330 (values.py GRAB_GAIN_PAUSE_KEEP): a cap of Phase 319 is not lost by a pause of op (a passive frame, or one
    with gain 0) under a hand that goes on. g is that step's result, whose own state never sees this one; the result is
    min(g, kept cap), so no frame is above the build with the switch off.

    gone: the cap (and the side of its hand) the step has just ended on such a frame, None else; one that was already on its
    way back is not kept. dead: this is such a frame. On it the cap is only held, for GRAB_GAIN_PAUSE_FRAMES in a row at most.
    The hand is read from the torque on its side, as in the step; op's side counts only on a frame with a gain, because the
    bus angle of a pause lies at the wheel. The let-go is the step's: HOLD_CLIMB_RELEASE_HARD_NM once or
    HOLD_CLIMB_RELEASE_FRAMES frames, no climb while the Phase 148 freeze holds. In a pause it ends the cap, after it the
    gain is g again within HOLD_CLIMB_RETURN_FRAMES. An eased hand gets g back by the 37a rise cap after
    GRAB_GAIN_FALL_WAIT_FRAMES. Lateral control off ends the cap. A blinker / lane-change frame ends it in a pause and right
    after one; a cap that is on the message then climbs back at once by the let-go law (as Phase 326, without its wait). A
    frame of the press floor keeps that step's gain."""
    P, d = CarControllerParams, self.__dict__
    cap, side, idle, ret = d.get('ggf_keep'), d.get('ggf_kside', 0.0), d.get('ggf_idle', 0), d.get('ggf_kret')
    low, wait = d.get('ggf_klow', 0), d.get('ggf_kwait', int(P.GRAB_GAIN_FALL_WAIT_FRAMES))
    if gone is not None and P.GRAB_GAIN_PAUSE_KEEP:
      if cap is None or ret is not None or side != gone[1]:
        (cap, side), ret, low, wait = gone, None, 0, int(P.GRAB_GAIN_FALL_WAIT_FRAMES)
      else:
        cap = min(cap, gone[0])
    if cap is None:
      return g
    h = tq * side
    held = self.hcf_on and tq * self.hcf_sgn >= P.HOLD_CLIMB_RELEASE_NM
    low = 0 if h >= P.HOLD_CLIMB_RELEASE_NM and (dead or against or grip or held) else low + 1
    let_go = not h >= P.HOLD_CLIMB_RELEASE_HARD_NM or low >= P.HOLD_CLIMB_RELEASE_FRAMES     # (a torque that is no number too)
    if not lat or (dead and (turn or let_go or ret is not None or idle >= P.GRAB_GAIN_PAUSE_FRAMES)) or (turn and idle):
      cap = None
    else:
      push = grip or (h >= P.GRAB_GAIN_FALL_NM and (dead or against))
      idle = idle + 1 if dead else 0
      if not dead:
        if ret is None and (let_go or turn):
          ret = 0
        if ret is not None and (turn or not held):
          cap += max(P.ACIGAIN_RATE_UP_CAP_V[0], (g - cap) / max(1, P.HOLD_CLIMB_RETURN_FRAMES - 2 - ret))
          ret += 1
        elif ret is None and not push and wait == 0:
          cap += P.ACIGAIN_RATE_UP_CAP_V[0]
        if cap >= g and (ret is not None or (not push and wait == 0)):
          cap = None
        elif not floor_on:
          g = min(g, math.floor(cap / 0.004 + 1e-6) * 0.004)
      wait = int(P.GRAB_GAIN_FALL_WAIT_FRAMES) if push else max(wait - 1, 0)
    for k, x in (('ggf_keep', cap), ('ggf_kside', side), ('ggf_idle', idle or None), ('ggf_klow', low or None), ('ggf_kwait', wait), ('ggf_kret', ret)):
      if cap is None or x is None:
        d.pop(k, None)
      else:
        d[k] = x
    return g

  def _press_floor_window(self, v_ego: float):
    """Phase 219: the governor's (delta, max, last) in CAN units on a frame the angle latch holds passive - the governor
    block of update() (Phase 38-2 / 75a) runs on lat-effective frames only. The same two limits by the same rules; the
    last angle is not used by _press_floor (it keeps the angle really sent, pf_last_c)."""
    P, AL = CarControllerParams, self.params.ANGLE_LIMITS
    vg = max(v_ego, 1.0)
    d_can = max(int(min(get_max_angle_delta_vm(vg, self.BASELINE_VM, self.params), AL.MAX_ANGLE_RATE) * 10.0) - 1, 1)
    if P.TX_GOVERNOR_MIRROR and v_ego * CV.MS_TO_KPH >= P.TX_GOVERNOR_MIRROR_MIN_KPH:
      d_can = max(d_can, int(min(get_max_angle_delta_vm(max(vg - 1.0, 1.0), self.BASELINE_VM, self.params), AL.MAX_ANGLE_RATE) * 10.0))
    return d_can, max(int(get_max_angle_vm(vg, self.BASELINE_VM, self.params) * 10.0) - 1, 5), None

  def _press_floor(self, CS, lat_on: bool, gain_tx, bus_tx: float, base_act: bool, gate: bool, blink: bool, grip: bool,
                   hb: bool, hand: bool, tqa: float, req: float, wheel: float, s2, gov_can, meas: float, v_kph: float,
                   wire_active):
    """Phase 217 (values.py PRESS_FLOOR; owner's decision of 12-25, an exception to rule 1): a residual authority under a
    press at the factory LFA's lowest sustained level - the last step on the message. (gain_tx, bus_tx, base_act) IS the
    message of the build with the switch off (base_act False: the passive frame, gain 0 at STEERING_ANGLE_2); every
    state of the chain above is untouched. Returns (gain, bus angle, the frame's active bit).

    Context: a press frame (EPS flag, driver_pressed) now or within PRESS_FLOOR_ARM_FRAMES. Raw torque alone opens none.
    Floor: on a press-bound frame (hb: the strict frame of Phase 215 - EPS flag, driver_pressed, raw |torque| from its
    level - and the falling frames of a let-go from 120 Nm, which that predicate leaves out) PRESS_FLOOR_V over the raw
    torque; on any other frame PRESS_FLOOR_RELEASE_V over the frames since the press; past the context 0. The floor the
    step sends moves up by PRESS_FLOOR_RISE a frame at most (from the gain sent last, at most the highest floor) and,
    off a press-bound frame, down by the same; onto a press-bound frame it drops at once. Where the build's own gain is
    at or above it, the build's message goes out.
    Bus angle of a floor frame: between each wheel angle (steeringAngleDeg, STEERING_ANGLE_2) and the request, both
    frames - never across a wheel from the request, and past the request only while it travels back to it at the
    window's rate (the request stepped, or the wheel ran past both). It goes, at the window's rate, to the point of that range nearest the request and no farther from
    either wheel than L: press-bound frame L = min(PRESS_FLOOR_F_PRESS / floor, the lean limit over speed); other
    frames the same with PRESS_FLOOR_F_RELEASE, except that a bus angle already nearer the request stays where it is (a
    wheel that runs away from the request meets the angle it left; the bus does not chase it). The gain is lowered so
    that gain x |bus - wheel| stays inside PRESS_FLOOR_F_PRESS on a press-bound frame, PRESS_FLOOR_F_HOLD on others.
    The bus angle is inside the governor's window and envelope from the angle really sent last (pf_last_c). Where the
    window does not reach that range but it is within PRESS_FLOOR_APPROACH_C steps, the bus angle goes toward it with
    at most the build's gain and force (gain 0 where the build's frame is passive), and the floor starts when the angle
    is there; farther off the build's message goes out.
    Way back: while the angle sent last is not the one the chain believes (pf_base_c), an active frame of the build goes
    out at the angle of the window nearest to the build's, the gain lowered by the force ratio on a hand frame (both
    wheels, 0 across a wheel) and on other frames so that gain x |bus - wheel| is at most the larger of the build's and
    PRESS_FLOOR_F_HOLD - and where that is below the floor while the angle stands between the wheels and the request,
    the floor's gain (at most the build's) inside the frame's allowance; after a lowered frame it rises by the 37a cap a
    frame. On a frame with no hand, inside the context, an angle sent
    last that stands between the wheels and the request, nearer the request than the build's, waits there for the
    build's angle (no step back toward the wheel); past the context it goes to the build's angle.
    Not at all (the build's message, or the way back to it): blinker / lane-change hold / op lane change and
    PRESS_FLOOR_BLINKER_FRAMES after, below PRESS_FLOOR_MIN_KPH, either wheel angle beyond PRESS_FLOOR_MAX_WHEEL_DEG,
    rain, the factory-LFA follow band, a rejected echo, no STEERING_ANGLE_2, no governor, and every frame in which
    lateral is not effective (parking, low-speed grip, scenario gate, reverse, camera faults, VM reject, grant wait; the
    angle latch only with PRESS_FLOOR_LATCH off, Phase 219) or which Phase 172 sends passive. Lateral off clears the state. The Phase 145 clones do not run it."""
    P = CarControllerParams
    big = 10 ** 6
    if not lat_on:
      for k in _P217_PF:
        self.__dict__.pop(k, None)
      return gain_tx, bus_tx, wire_active
    age = 0 if grip else min(getattr(self, 'pf_age', big) + 1, big)
    bl = 0 if blink else min(getattr(self, 'pf_blink', big) + 1, big)
    last_c, chain_c = getattr(self, 'pf_last_c', None), getattr(self, 'pf_base_c', None)
    g_prev, hold, cap = getattr(self, 'pf_gain', 0.0), getattr(self, 'pf_hold', None), getattr(self, 'pf_cap', None)
    m_c = int(round(meas * 10.0))
    base_c = int(round(bus_tx * 10.0)) if (base_act and math.isfinite(bus_tx)) else m_c
    g_b = float(gain_tx) if (base_act and gain_tx is not None) else 0.0
    rej = bool(getattr(CS, "tx_rejected", False))
    ref = None if rej else last_c
    dev = ref is not None and chain_c is not None and ref != chain_c
    s2_ok = s2 is not None and math.isfinite(s2) and math.isfinite(wheel)
    out_g, out_c, out_act, on = gain_tx, None, base_act, False
    self.pf_age, self.pf_blink, self.pf_hold, self.pf_cap = age, bl, None, None
    win = None
    if gov_can is not None and ref is not None:
      d_c, a_c = gov_can[0], gov_can[1]
      if base_act:
        a_c = max(a_c, abs(base_c))
      win = (max(ref - d_c, -a_c), min(ref + d_c, a_c))
    rain = (bool(self.rain_active) or float(self.rain_w or 0.0) >= P.RAIN_CLIMB_MIN_W
            or getattr(self, 'rain_lim_rate', None) is not None)
    elig = bool(gate and win is not None and win[0] <= win[1] and s2_ok and bl > int(P.PRESS_FLOOR_BLINKER_FRAMES)
                and v_kph >= P.PRESS_FLOOR_MIN_KPH and abs(wheel) <= P.PRESS_FLOOR_MAX_WHEEL_DEG
                and abs(s2) <= P.PRESS_FLOOR_MAX_WHEEL_DEG and not rain and not bool(self.gw_band_prev)
                and (gain_tx is not None or not base_act) and math.isfinite(req))
    done, g_w = False, 0.0
    r_c = i_lo = i_hi = None
    if s2_ok and math.isfinite(req):
      w_lo, w_hi = min(wheel, s2) * 10.0, max(wheel, s2) * 10.0
      r_c = int(round(req * 10.0))
      # between each wheel and the request (both frames; a sensor value within 1e-3 count of a count stands on it)
      i_lo = max(min(math.ceil(w_lo - 1e-3), r_c), min(math.ceil(w_hi - 1e-3), r_c))
      i_hi = min(max(math.floor(w_lo + 1e-3), r_c), max(math.floor(w_hi + 1e-3), r_c))
    if elig:
      top = max(max(P.PRESS_FLOOR_V), max(P.PRESS_FLOOR_RELEASE_V))
      ctx = age <= int(P.PRESS_FLOOR_ARM_FRAMES)
      if not ctx:
        f = 0.0
      elif hb:
        f = float(_interp(tqa, P.PRESS_FLOOR_NM_BP, P.PRESS_FLOOR_V))
      else:
        f = float(_interp(age, P.PRESS_FLOOR_RELEASE_FRAMES_BP, P.PRESS_FLOOR_RELEASE_V))
      start = hold if hold is not None else min(g_prev, top)
      if f >= start:
        g_w = min(f, start + P.PRESS_FLOOR_RISE)
      else:
        g_w = f if hb else max(f, start - P.PRESS_FLOOR_RISE)
      g_w = math.floor(g_w / 0.004 + 1e-6) * 0.004
      if not ctx and hold is None and P.PRESS_FLOOR_CONTEXT_ONLY:
        g_w = 0.0     # Phase 219: past the context only a floor that is on the message goes down; none starts from the build's gain
      # (a press-bound frame that follows a floor frame keeps the floor while the build's gain is within the press
      # floor's own range: the build's gain flickers between 0 and about 0.03 under a press, the message does not)
      if g_w > 0.0 and (g_w > g_b + 1e-9 or (hb and hold is not None and g_b <= max(P.PRESS_FLOOR_V) + 1e-9)):
        lean = float(_interp(v_kph, P.PRESS_FLOOR_LEAN_KPH_BP, P.PRESS_FLOOR_LEAN_DEG_V))

        def _set(f_max, deg):
          L = min(f_max / g_w, deg) * 10.0
          return max(i_lo, math.ceil(w_hi - L - 1e-6)), min(i_hi, math.floor(w_lo + L + 1e-6))
        f_cap = P.PRESS_FLOOR_F_PRESS if hb else P.PRESS_FLOOR_F_HOLD
        # where the bus may stand this frame: anywhere between the wheels and the request (the gain below keeps gain x
        # |bus - wheel| inside the frame's allowance while the angle travels to its lean at the window's rate) - and
        # between the request and the angle sent last where that stands past the request, on the request's side of both
        # wheels (the request stepped, or the wheel ran past both: the angle travels back at the window's rate)
        a_lo, a_hi = i_lo, i_hi
        if i_lo <= i_hi and all(abs(ref - w10) <= 1e-3 or ((ref - w10) * (r_c - w10) > 0.0 and abs(r_c - w10) > 1e-3)
                                for w10 in (w_lo, w_hi)):
          if ref > i_hi and r_c == i_hi:
            a_hi = ref
          elif ref < i_lo and r_c == i_lo:
            a_lo = ref
        t_lo, t_hi = _set(P.PRESS_FLOOR_F_PRESS if hb else P.PRESS_FLOOR_F_RELEASE, lean)
        if a_lo <= a_hi and i_lo <= i_hi:
          want = int(_clip(r_c, t_lo, t_hi)) if t_lo <= t_hi else int(_clip(r_c, a_lo, a_hi))
          if not hb and i_lo <= ref <= i_hi and abs(ref - r_c) <= abs(want - r_c):
            want = ref                                                      # already nearer the request: it stays
          n_c = int(_clip(want, win[0], win[1]))
          if a_lo <= n_c <= a_hi:
            gap = max(abs(n_c / 10.0 - wheel), abs(n_c / 10.0 - s2))
            g = g_w if gap * g_w <= f_cap else math.floor(f_cap / gap / 0.004 + 1e-6) * 0.004
            if g > 0.0:
              out_g, out_c, out_act, on, done = g, n_c, True, True, True
              self.pf_hold = g_w
          elif min(abs(n_c - a_lo), abs(n_c - a_hi)) <= int(P.PRESS_FLOOR_APPROACH_C):
            # the window does not reach that range this frame (above 72 km/h it is 0.1-0.2 deg a frame, and the build's
            # angle rides one wheel angle, which may stand across the other from the request) but the range is within
            # PRESS_FLOOR_APPROACH_C steps: the bus angle goes toward it, with no more gain and no more gain x |bus -
            # wheel| than the build's frame (gain 0 where the build's frame is passive or rides the wheel) - the floor
            # starts when the angle is there. Farther off (the wheel running fast) the build's message goes out.
            g = self._cc_force_gain(g_b, bus_tx, n_c / 10.0, wheel, s2, s2_ok, True) if (base_act and g_b > 0.0) else 0.0
            if cap is not None or hold is not None:
              g = min(g, max(min(1.0, math.floor((g_prev + P.ACIGAIN_RATE_UP_CAP_V[0]) / 0.004 + 1e-6) * 0.004), 0.0))
            out_g, out_c, out_act, done = g, n_c, True, True
            self.pf_cap = g if g < g_b - 1e-6 else None
    if not done and base_act and (dev or cap is not None or hold is not None) and win is not None and gain_tx is not None:
      # the way back to the build's message from the angle really sent last
      n_c = int(_clip(base_c, win[0], win[1])) if win[0] <= win[1] else base_c
      if (not hand and elig and age <= int(P.PRESS_FLOOR_ARM_FRAMES) and r_c is not None and i_lo <= ref <= i_hi
          and win[0] <= ref <= win[1] and abs(ref - r_c) < abs(base_c - r_c) and (base_c - ref) * (r_c - ref) <= 0):
        n_c = ref    # no hand, the angle sent last between the wheels and the request and nearer it than the build's: it waits there
      g = g_b
      if n_c != base_c:
        g = self._cc_force_gain(g_b, bus_tx, n_c / 10.0, wheel, s2, s2_ok, bool(hand or not s2_ok))
        if elig and g_w > 0.0 and g < g_b and i_lo <= n_c <= i_hi:
          # ... and not below the floor on the way: the floor's gain (at most the build's) where the angle stands
          # between the wheels and the request, inside the frame's gain x |bus - wheel| allowance
          gap = max(abs(n_c / 10.0 - wheel), abs(n_c / 10.0 - s2))
          f_cap = P.PRESS_FLOOR_F_PRESS if hb else P.PRESS_FLOOR_F_HOLD
          alt = min(g_b, g_w if (hb or hand) else g_b)
          if gap * alt > f_cap:
            alt = math.floor(f_cap / gap / 0.004 + 1e-6) * 0.004
          if alt > g:
            g, self.pf_hold = alt, g_w
      if cap is not None or hold is not None:   # after a lowered frame or a floor frame: up by the 37a cap a frame
        g = min(g, max(min(1.0, math.floor((g_prev + P.ACIGAIN_RATE_UP_CAP_V[0]) / 0.004 + 1e-6) * 0.004), 0.0))
      self.pf_cap = g if g < g_b - 1e-6 else None
      out_g, out_c = g, n_c
    sent_c = out_c if out_c is not None else base_c
    self.pf_last_c, self.pf_base_c, self.pf_on = sent_c, base_c, on
    self.pf_gain = (float(out_g) if out_g is not None else 0.0) if out_act else 0.0
    if out_c is None or (out_c == base_c and base_act):
      return out_g, bus_tx, (True if out_act and not base_act else wire_active)
    return out_g, out_c / 10.0, True

  def _pull_away_cut(self, gain_tx, bus_tx: float, b0: float, req: float, wheel: float, s2, anchored: bool, grip: bool,
                     hand: bool, active: bool, v_ego: float):
    """Phase 203 (values.py PULL_AWAY_CUT): no pull away from the request under a hand - the last step on the message,
    after Phase 182's, on the message gain only. The bus angle and every state of the chain are untouched (it writes
    pac_age, pac_hand, pac_cap and pac_cut, which nothing of the chain reads: pac_cut is the log bit MZF_PULL), so with
    it the gain and gain x |bus - wheel| are never above the message without it, on any frame.
    Armed: the EPS press flag or driver_pressed (grip), or a wheel-outrun passive frame, on this frame or within the last
    PULL_AWAY_CUT_ARM_FRAMES frames. Raw torque alone does not arm it (a road shock with no press in that time: the
    message as is).
    Hand: a hand frame of the chain's own test (hand: the EPS press flag, driver_pressed or raw |torque| >=
    FAST_RETURN_NM - every strict frame) on this frame or within the last PULL_AWAY_CUT_BRIDGE_FRAMES frames (the bridge
    carries the step over the torque zero crossing of a reversal). A hand frame by the raw torque alone is not proof of
    a hand (a freed wheel's column torque can ring at that size): see test (B) in the hold, and the way back below.
    Not in rain: while the rain weight is up (rain_w at RAIN_CLIMB_MIN_W or more) or the Phase 133 limit is on
    (rain_lim_rate), no cut starts - the message is the chain's. On a wet road the gain may rise only by the rain rise
    cap, which is the rate the chain's own gain climbs at: a cap of this step could never catch up with it after a
    let-go (a drive in rain, 49 km/h: 49 frames under the chain's gain with nobody on the wheel and the angle on the
    request's side).
    While armed AND with a hand, on an active frame of a dry road, the gain is 0 where the angle sent (bus_tx) AND the chain's own
    angle before the avoidance add and the pre-turn removal (b0) both stand PULL_AWAY_CUT_DEG_C x 0.1 deg or more from
    the wheel, on the same side, in BOTH angle frames (steeringAngleDeg and STEERING_ANGLE_2, compared as 0.1 deg counts:
    the sensors arrive as count x 0.1, the angles as count / 10.0), and
      (A) the upper request (CarControl's angle, as a 0.1 deg count) is PULL_AWAY_CUT_DEG_C counts or more on the other
          side of the wheel in both frames: the message pulls the wheel away from the request (a stale internal request
          after a fast reversal by the driver), or
      (B) the request is anchored on the wheel (heavy_grip_anchor, its hold included): the target is the wheel itself,
          the distance is only the governor's lag behind a wheel the hand moves faster. Under a press (grip) wherever
          the upper request is; in the hold after it (no press on the frame) not where the upper request is on the bus
          angle's side of the wheel in a frame - a let-go, the freed wheel running away from an angle that pulls it
          toward the request.
    b0 is in both tests so that the two last angle steps alone never start a cut: an avoidance share or a pre-turn removal
    standing beyond the wheel on a chain angle that is not there itself is sent as is. Without STEERING_ANGLE_2 the one
    frame there is decides.
    The way back after such a frame is one rule, with no test of a hand, of the flags or of the side the angle is on:
    the step keeps a cap on the message gain and lets it rise by a limit on what the wheel feels, gain x D, where D is
    the larger of |angle sent - wheel| over the two angle frames in 0.1 deg counts, 1 count at least. Each frame the cap
    rises by the largest step on the 0.004 grid for which that step x D is at most PULL_AWAY_CUT_FORCE_STEP_C (gain x
    counts: what the step itself adds to gain x D in a frame) and which is at most PULL_AWAY_CUT_GAIN_STEP (the chain's
    rate at a let-go handover); never above the chain's gain. One floor under that step, the chain's own rise cap of
    this speed (37a: ACIGAIN_RATE_UP_CAP_V over ACIGAIN_RATE_UP_CAP_SPEEDS_KPH), only where the angle sent pulls toward
    the request: the upper request on the angle's side of the wheel in both angle frames, the angle sent less than
    PULL_AWAY_CUT_DEG_C counts beyond the request, and the frame not one of the geometry of test (A) or (B) - there a
    wheel let go is pulled back as fast as without the step. On every other frame the floor is one 0.004 step (the way
    back always ends): where the cut ended only because the arming or the bridge ran out with the geometry of the test
    still there, where the request is on the wheel or less than PULL_AWAY_CUT_DEG_C across it, where the angle sent
    stands a degree or more beyond the request (the governor heading for a stale internal request), where there is no
    request. (The rise cap as a floor on those frames gave 0.6 - 0.9
    gain x deg a frame with the angle 15 - 19 deg from the wheel away from the request, on a prescribed wheel at 50 and
    60 km/h.) So on a frame of the way back the gain's rise adds PULL_AWAY_CUT_FORCE_STEP_C to gain x D at most - with
    the angle more than 50 deg from the wheel the one grid step, and toward the request what the chain's own rise cap
    gives on that frame - plus what the angle's own motion gives at the gain sent the frame before, which is not above
    the chain's. With the angle sent near the wheel the chain's gain is back within a few frames; with it far from the
    wheel the gain comes back gradually, press or no press, inside the bridge or past it. The cap ends where the gain
    reaches the chain's gain, and on a passive frame (the chain restarts its own gain there). Past the bridge nothing
    is cut any more: only a way back that is still on goes on. Rain beginning while a cap is in force: nothing is cut
    any more, and the way back that is on rises by the rain rise cap at most (the 37a cap blended to the rain table by
    rain_w, no faster than the Phase 133 rate: no frame's rise is above the wet road's own limit) until it reaches the
    chain's gain. Rain ending: the step acts again. A gain that is no number is passed as it is.
    The Phase 145 clones do not run it. Returns the message gain and the bus angle as it was given (bus_tx itself): the
    pair the two steps before it return."""
    P = CarControllerParams
    if not P.PULL_AWAY_CUT or self.p145_kind is not None:
      return gain_tx, bus_tx          # (nothing written: with the kill the controller has no state of this step at all)
    # (frames since the last arming frame / the last hand frame, each held at the first value past its window: a
    # controller that was armed long ago and one that never was carry the same state)
    idle, gone = int(P.PULL_AWAY_CUT_ARM_FRAMES) + 1, int(P.PULL_AWAY_CUT_BRIDGE_FRAMES) + 1
    age = 0 if (grip or self.wheel_outrun_passive) else min(getattr(self, 'pac_age', idle) + 1, idle)
    away = 0 if (grip or hand) else min(getattr(self, 'pac_hand', gone) + 1, gone)
    cap = getattr(self, 'pac_cap', None)
    self.pac_age, self.pac_hand, self.pac_cap, self.pac_cut = age, away, None, False
    nohand = away >= gone             # (no hand frame for more than the bridge)
    # (rain: the rain weight up, or the Phase 133 limit on - the step starts no cut there)
    wet = self.rain_w >= P.RAIN_CLIMB_MIN_W or getattr(self, 'rain_lim_rate', None) is not None
    if (not active or gain_tx is None or not math.isfinite(gain_tx)
        or (cap is None and (wet or nohand or age >= idle))
        or not (math.isfinite(bus_tx) and math.isfinite(b0) and math.isfinite(wheel))):
      return gain_tx, bus_tx          # (a passive frame, or nothing to cut and no way back on: the chain's message)
    gain = gain_tx
    geo = False                       # (the pull-away geometry of this frame: test (A) or (B), whatever the arming and the hand)
    th = int(P.PULL_AWAY_CUT_DEG_C)
    n_c, b_c, w_c = int(round(bus_tx * 10.0)), int(round(b0 * 10.0)), int(round(wheel * 10.0))
    s_c = int(round(s2 * 10.0)) if (s2 is not None and math.isfinite(s2)) else w_c
    r_c = int(round(req * 10.0)) if math.isfinite(req) else None
    d1, d2, e1, e2 = n_c - w_c, n_c - s_c, b_c - w_c, b_c - s_c
    if d1 * d2 > 0 and d1 * e1 > 0 and d2 * e2 > 0 and min(abs(d1), abs(d2), abs(e1), abs(e2)) >= th:
      # both angles th steps or more from the wheel, on one side of it, in both frames
      sd = 1 if d1 > 0 else -1
      if anchored:
        if grip:
          geo = True
        elif r_c is not None:
          # (the hold after a press: not where the request is on the bus angle's side of the wheel)
          geo = sd * (r_c - w_c) <= 0 and sd * (r_c - s_c) <= 0
      elif r_c is not None:
        geo = sd * (w_c - r_c) >= th and sd * (s_c - r_c) >= th
    dist = max(abs(d1), abs(d2), 1)   # (what the wheel feels is gain x this: the farther angle frame, a count at least)
    if geo and age < idle and not nohand and not wet:
      gain = 0.0
    elif cap is not None:
      v_kph = v_ego * CV.MS_TO_KPH
      up = float(_interp(v_kph, P.ACIGAIN_RATE_UP_CAP_SPEEDS_KPH, P.ACIGAIN_RATE_UP_CAP_V))
      if self.rain_w >= P.RAIN_CLIMB_MIN_W:
        up += min(float(self.rain_w), 1.0) * (float(_interp(v_kph, P.ACIGAIN_RATE_UP_CAP_SPEEDS_KPH, P.ACIGAIN_RATE_UP_CAP_RAIN_V)) - up)
      if getattr(self, 'rain_lim_rate', None) is not None:
        up = min(up, float(self.rain_lim_rate))
      up = max(up, 0.004)             # (one grid step a frame at least, whatever the tables say: the way back always ends)
      # (the force step: what the gain's rise adds to gain x dist, the gain itself no faster than PULL_AWAY_CUT_GAIN_STEP
      # a frame. Never slower than the chain's own rise cap where the angle sent pulls toward the request: the upper
      # request on the angle's side of the wheel in both angle frames, the angle not th counts or more beyond the
      # request, and not a frame of the pull-away geometry. On every other frame - the geometry still there after the
      # arming or the bridge ran out, the request on the wheel or across it, the angle beyond the request, no request -
      # the force step alone, one grid step at least. In rain never faster than the rain rise cap)
      toward = (r_c is not None and d1 * (r_c - w_c) > 0 and d2 * (r_c - s_c) > 0 and (n_c - r_c) * (1 if d1 > 0 else -1) < th
                and not geo)
      rise = min(float(P.PULL_AWAY_CUT_GAIN_STEP), float(P.PULL_AWAY_CUT_FORCE_STEP_C) / dist)
      rise = max(up if toward else 0.004, rise)
      if wet:
        rise = min(rise, up)
      gain = min(gain, min(1.0, math.floor((cap + rise) / 0.004 + 1e-6) * 0.004))
    self.pac_cap = gain if gain < gain_tx - 1e-6 else None
    self.pac_cut = gain < gain_tx - 1e-9
    return gain, bus_tx

  def create_canfd_msgs(self, apply_steer_req, apply_torque, set_speed_in_units, accel, stopping, hud_control, CS, CC):
    # Phase 172 (values.py TX_ENVELOPE_PASSIVE): the frame before went out passive in place of a frame the panda had to
    # drop; this frame reads the rejected echo the build without the phase got there (a copy of CS, the car's untouched)
    _rej_in, _txl_prev = bool(getattr(CS, "tx_rejected", False)), self.txl_passive
    if self.txl_passive and self.p145_kind is None:
      CS = copy.copy(CS)
      CS.tx_rejected = True
    self.txl_passive = False
    # Phase 145: the pre-138 clone runs first, on the same inputs (values.py P138_SHADOW)
    self._p145_step((apply_steer_req, apply_torque, set_speed_in_units, accel, stopping, hud_control, CS, CC), CC)
    can_sends = []
    _lg_taper = 0   # Phase 205 (log only): HB_TAPER / HB_TAPER_TAIL of this frame

    _flags = int(self.CP.flags)
    lka_steering = bool(_flags & _F_LKA)
    lka_steering_long = lka_steering and self.CP.openpilotLongitudinalControl
    ccnc_non_hda2 = bool(_flags & _F_CCNC) and not lka_steering

    # CCNC angle-control platform path
    ccnc_lka_alt = is_ccnc_angle_platform(self.CP.flags)
    lkas_alt_cam_msg = getattr(CS, 'lkas_alt_cam_msg', None) if ccnc_lka_alt else None

    # Phase 72 (values.py): solo = openpilot steers alone (factory LFA held off, direct profile, follow band).
    # Phase 89: always on this platform - the profile that ran together with the factory LFA was removed.
    lfa_state = int(getattr(CS, 'lfa_state', -1))
    solo = bool(ccnc_lka_alt)
    self.gw_relay = self._gw_relayed(CS)
    self.gw_follow = False

    # F1 / R4: Camera staleness detection via LKAS_ALT COUNTER: stale after CAM_STALE_FRAMES (25) frames without a
    # COUNTER change; output goes passive once alert_cam_stale_frames >= 30, i.e. ~0.55 s after the last change
    # (Phase 138, audit cc1-3).
    CAM_STALE_FRAMES = 25
    cam_stale = False
    if ccnc_lka_alt and lkas_alt_cam_msg is not None:
      cam_counter = int(lkas_alt_cam_msg.get("COUNTER", -1))
      if cam_counter != self.cam_msg_last_counter:
        self.cam_msg_last_frame = self.frame
        self.cam_msg_last_counter = cam_counter
      if (self.frame - self.cam_msg_last_frame) > CAM_STALE_FRAMES:
        cam_stale = True
    if cam_stale:
      self.alert_cam_stale_frames = min(self.alert_cam_stale_frames + 1, 100)
    else:
      self.alert_cam_stale_frames = max(self.alert_cam_stale_frames - 5, 0)

    # F8 / R1: NaN guards on raw sensor / planner inputs.
    v_ego_safe = float(_clip(CS.out.vEgoRaw, 0.0, 100.0)) if math.isfinite(CS.out.vEgoRaw) else 0.0
    steer_angle_safe = float(CS.out.steeringAngleDeg) if math.isfinite(CS.out.steeringAngleDeg) else 0.0
    steer_torque_safe = float(CS.out.steeringTorque) if math.isfinite(CS.out.steeringTorque) else 0.0
    op_curv_raw = float(CC.actuators.steeringAngleDeg)
    op_curv_safe = op_curv_raw if math.isfinite(op_curv_raw) else steer_angle_safe
    blinker_on = bool(CS.out.leftBlinker or CS.out.rightBlinker)
    # passive-frame angle: the exact sensor panda samples (MDPS.STEERING_ANGLE_2),
    # clipped to the safety window; steeringAngleDeg only if that is unavailable
    _mdps2 = getattr(CS, "mdps_angle_2", None)
    _meas_src = float(_mdps2) if (_mdps2 is not None and math.isfinite(_mdps2)) else steer_angle_safe
    meas_angle_for_panda = float(_clip(_meas_src, -self.params.ANGLE_LIMITS.STEER_ANGLE_MAX, self.params.ANGLE_LIMITS.STEER_ANGLE_MAX))
    _mz_s2 = meas_angle_for_panda if (_mdps2 is not None and math.isfinite(_mdps2)) else None   # Phase 155: SA2
    # Phase 75e: lateral is on but the panda has not granted it (CarControlSP.latGranted, absent = granted) - every
    # active frame would be rejected, so the request waits on the wheel like the other passive states
    self.lat_ungranted = bool(solo and CarControllerParams.LAT_GRANT_GATE and CC.latActive
                              and not getattr(self._cc_sp, 'latGranted', True))
    # Phase 75e: consecutive panda-rejected frames (one reject, e.g. the 38-2 resync frame, is not "nobody receives it")
    self.tx_rej_run = self.tx_rej_run + 1 if bool(getattr(CS, "tx_rejected", False)) else 0

    # Phase 26: hold-compensated driver-torque domain, computed ONCE here and
    # consumed by every latch/grip test below (the ACIGain caller reuses it).
    # Phase 22 established that the torsion-bar reading while op steers is
    # mostly op's OWN holding torque (Phase 31 model: compute_hold_torque —
    # speed-dependent baseline + saturating lat_acc term; parked
    # |tq| p99 = 3 Nm). The yield curve was converted then, but the latches
    # stayed raw-domain and could self-trigger on the hold torque in curves:
    # routes 0x36-0x3d measure hands-off |tq| >= 220 Nm on ~50% of
    # 0.3-1.2 m/s2 frames, and 41% of all pressed frames sit where the hold
    # model predicts >= 300 Nm — i.e. op could read its own effort as driver
    # grip and relinquish control mid-curve (blinker-anchor self-fire: 464
    # candidate episodes; angle-passive geo-entry: 202). driver_tq subtracts
    # the predicted hold so thresholds see the DRIVER's contribution only;
    # straight-line raw equivalences are speed-dependent since Phase 31
    # (comp ~140 at 20 km/h down to ~62 at highway — see values.py).
    # Known blind spot (pre-existing — shared with the raw domain and the EPS
    # pressed flag): a counter-push that cancels the hold torque reads near
    # zero on the torsion bar until it exceeds ~2x the hold level.
    # Phase 26b (review fix): the hold model describes op's OWN torque, which
    # exists only while op actuates. In the passive states (angle-passive /
    # passthrough / parking / faults) STEER_REQ=0 and ACIGain has decayed to
    # zero — the entire bar reading is the driver's, and subtracting the
    # full compensation there under-read a holding driver: the passive-exit
    # tests could release against a 300-370 Nm grip and re-engage op on a
    # wheel the driver was holding (harness measured a ~1.2 Hz STEER_REQ
    # limit cycle at a steady 360 Nm). Gate on the PREVIOUS frame's
    # effective_lat_active; the 4 Nm/frame slew smooths both edges.
    # Phase 31b (review): computation hoisted inside the gate — it was
    # evaluated and discarded on every passive frame.
    # Phase 264: under a lift the latches count on the torque they would see (passive: raw), so they end when they would
    _prev_act = self.prev_eff_lat_active and not self.lgl_on
    if _prev_act:
      lat_acc_est = (v_ego_safe ** 2) * abs(math.tan(math.radians(
        steer_angle_safe / max(self.CP.steerRatio, 1.0)))) / max(self.CP.wheelbase, 1.0)
      # Phase 31 refit (see values.py and compute_hold_torque).
      hold_target = compute_hold_torque(v_ego_safe, lat_acc_est)
      # Phase 34: still-straight crawl override (see values.py CRAWL_STILL_*).
      # Below 3 m/s the fitted model extrapolates B=140, but on the domain
      # where this comp actually applies — traffic-following stop-and-go
      # creep, measured eff-active on 0x51-0x54 — a centred, non-moving
      # wheel reads only p45=28 Nm; the 140 belongs to the dry-friction
      # MOVING/turned states (117-198, well matched). The override value
      # (70, raw pressed equiv 300) sits deliberately above the 28 fit
      # point to absorb the light-resting-hand tail — see values.py for
      # the measured trade table. Gate on measured
      # angle AND rate so the override drops out the moment op (or the
      # driver) starts turning; the gate only lowers comp, so a gripping
      # driver is seen sooner, never later.
      steer_rate_safe = (float(CS.out.steeringRateDeg)
                         if math.isfinite(CS.out.steeringRateDeg) else 0.0)
      # Rate hysteresis (enter <10 / exit >14 deg/s): a single threshold on
      # a 10 deg/s-quantized rate signal measured p50 4.2 toggles/s in-domain
      # with dwells long enough for full 140<->70 comp swings = a new 2-4 Hz
      # authority modulation in the cleaned shake band. See values.py.
      rate_thr = (CarControllerParams.CRAWL_STILL_RATE_EXIT_DPS if self.crawl_still_on
                  else CarControllerParams.CRAWL_STILL_RATE_DPS)
      self.crawl_still_on = (v_ego_safe < CarControllerParams.CRAWL_STILL_SPEED_MS
                             and abs(steer_angle_safe) < CarControllerParams.CRAWL_STILL_ANG_DEG
                             and abs(steer_rate_safe) < rate_thr)
      if self.crawl_still_on:
        hold_target = CarControllerParams.ACIGAIN_CRAWL_STILL_COMP_NM
    else:
      self.crawl_still_on = False
      hold_target = 0.0
    # Slew guard: a single-frame angle/speed sensor spike would otherwise jump
    # hold_comp by up to +142 Nm and mask a real driver input for that window.
    # Real curve entries measure ~1 Nm/frame; 4 Nm/frame passes them cleanly.
    self.hold_comp_last += float(_clip(hold_target - self.hold_comp_last,
                                         -CarControllerParams.ACIGAIN_HOLD_SLEW_NM,
                                          CarControllerParams.ACIGAIN_HOLD_SLEW_NM))
    hold_comp = self.hold_comp_last
    driver_tq = max(0.0, abs(steer_torque_safe) - hold_comp)
    # driver_pressed: hold-compensated equivalent of CS.out.steeringPressed
    # (raw 350 enter / 280 exit hysteresis, 5-frame up/down counter — see
    # carstate.py R4). Phase 31: 230 driver-domain (raw-equivalent shifts
    # with the speed-dependent baseline, e.g. ~303 at 54 km/h / ~370 at
    # 20 km/h comp-on); in a curve the raw requirement rises with the hold
    # estimate instead of the flag self-triggering on op's own effort. The
    # EPS flag itself is left untouched for core override/alert semantics.
    # Phase 31b (review): in comp-OFF frames driver_tq == raw, so the 230
    # threshold degraded to a raw 230/184 test — inside the measured
    # rolling-passive hands-off band (p50 147-233, sustained floor 158),
    # worsening passive self-latch/sticky-release by 20/16 Nm. Use the
    # raw-calibrated 250 (exit 200, the weeks-validated point) whenever the
    # compensation is gated off; 230 applies only where it was fitted.
    pressed_base = (CarControllerParams.DRIVER_PRESSED_NM if _prev_act
                    else CarControllerParams.DRIVER_PRESSED_RAW_NM)
    pressed_thr = pressed_base * (0.8 if self.driver_pressed else 1.0)
    self.driver_pressed_cnt = int(_clip(self.driver_pressed_cnt + (1 if driver_tq > pressed_thr else -1),
                                          0, 2 * CarControllerParams.DRIVER_PRESSED_FRAMES + 1))
    self.driver_pressed = self.driver_pressed_cnt > CarControllerParams.DRIVER_PRESSED_FRAMES
    # Phase 105: a hand on the wheel, for controlsd only (card.py -> carStateSP.handFlags; card.py adds HF_HOD).
    # Output only: nothing in the car controller reads it.
    _press = bool(CS.out.steeringPressed) or self.driver_pressed
    _tq_on = driver_tq >= CarControllerParams.HAND_ON_NM
    self.hand_flags = (HF_HAND if (_press or _tq_on) else 0) | (HF_PRESS if _press else 0) | (HF_TORQUE if _tq_on else 0)
    # Phase 104: let-go detector (values.py FAST_RETURN_*). A press arms one lead; the lead may start after
    # FAST_RETURN_FRAMES let-go frames and any other frame ends it at once. A let-go frame: no EPS flag, no
    # driver_pressed, no blinker, and raw |torque| below FAST_RETURN_NM, or below FAST_RETURN_TOP_NM while FALLING (its
    # EMA at least FAST_RETURN_FALL_NM lower than FAST_RETURN_FALL_FRAMES ago). Rising or steady torque at/above
    # FAST_RETURN_NM is not a let-go.
    fr_grip = bool(CS.out.steeringPressed) or self.driver_pressed
    _fr_ep0, _mh0, _rs0 = self.fr_episode, self.mh_armed, self.fr_restarts   # Phase 145: start-of-frame values
    _tqa = abs(steer_torque_safe)
    self.fr_tq_ema += 0.3 * (_tqa - self.fr_tq_ema)
    self.fr_tq_hist.append(self.fr_tq_ema)
    _slope = self.fr_tq_ema - self.fr_tq_hist[0] if len(self.fr_tq_hist) > CarControllerParams.FAST_RETURN_FALL_FRAMES else 0.0
    # ... and still falling now (raw |torque| 3 frames ago at least 10 Nm higher) for FAST_RETURN_FALL_RUN frames in a
    # row: a press that eases onto a resting hand (a step down, then steady) is not a let-go
    self.fr_tq_raw.append(_tqa)
    _now_falling = len(self.fr_tq_raw) == self.fr_tq_raw.maxlen and _tqa <= self.fr_tq_raw[0] - 10.0
    self.fr_fall_run = self.fr_fall_run + 1 if (_slope <= -CarControllerParams.FAST_RETURN_FALL_NM and _now_falling) else 0
    self.fr_falling = bool(CarControllerParams.FAST_RETURN_NM <= _tqa < CarControllerParams.FAST_RETURN_TOP_NM
                           and self.fr_fall_run >= CarControllerParams.FAST_RETURN_FALL_RUN)
    # Phase 165: the strict hand predicate of this tick, typed out once (EPS flag, driver_pressed, or raw |torque| >=
    # FAST_RETURN_NM - _hand_strict: and not falling). fr_grip, _tqa and fr_falling are final from here on. Locals only.
    _hand_any = fr_grip or _tqa >= CarControllerParams.FAST_RETURN_NM
    # Phase 215 (values.py RAW_PRESS_NM): the raw-torque leg of _hand_strict starts at RAW_PRESS_NM (the flag legs and
    # _hand_any, the let-go detector and the message steps keep FAST_RETURN_NM)
    _hand_strict = fr_grip or (_tqa >= CarControllerParams.RAW_PRESS_NM and not self.fr_falling)
    fr_clean = (CarControllerParams.FAST_RETURN and solo and not fr_grip and not blinker_on
                and (_tqa < CarControllerParams.FAST_RETURN_NM or self.fr_falling))
    if CarControllerParams.LETGO_LIFT and self.p145_kind is None:
      self.lgl_plain = min(self.lgl_plain + 1, 10**6) if fr_clean else 0
    if CarControllerParams.LETGO_LIFT and self.p145_kind is None and (blinker_on or self.lgl_keep):
      # Phase 264: a blinker during a let-go does not cut its running lead / lift (values.py LETGO_LIFT_*)
      self.lgl_keep = bool(blinker_on and solo and not fr_grip and not self.lc_on and bool(CC.latActive)
                           and (_tqa < CarControllerParams.FAST_RETURN_NM or self.fr_falling)
                           and (self.lgl_keep or v_ego_safe * CV.MS_TO_KPH < CarControllerParams.LETGO_LIFT_MAX_KPH)
                           # (a lead that runs, or is due right after the hand, or a latch)
                           and (self.fr_on or self.angle_passive_active or self.low_speed_cam_latched
                                or (self.fr_episode and (self.lgl_keep or self.lgl_calm <= CarControllerParams.LETGO_LIFT_DUE_FRAMES)))
                           # (a request on the other side of straight is another manoeuvre, not this bend)
                           and bool(self.lgl_req)
                           and self.lgl_req[-1] * math.copysign(1.0, steer_angle_safe) > -CarControllerParams.LETGO_LIFT_CROSS_DEG)
      if self.lgl_keep:
        if not self.lgl_go:
          self.lgl_yield, self.lgl_fall = None, 0.0
        # (more gain, or a lead further on, than the build before: its aftermath starts anew after the last such frame)
        self.lgl_win = self.lgl_go = self.ap_after_armed = True
      fr_clean = fr_clean or self.lgl_keep
    # Phase 145: a pre-138 clone runs the pre-138 rule (arming while lateral is off too)
    _arm_lat_only = CarControllerParams.FAST_RETURN_ARM_LAT_ONLY and self.p145_kind != 'p138'
    _fr_on0 = self.fr_on            # (the re-grab block below reads the lead state from before this frame)
    if fr_grip and (CC.latActive or not _arm_lat_only):
      self.fr_episode = bool(CarControllerParams.FAST_RETURN and solo)
      self.fr_restarts = 0
      self.__dict__.pop('fr_free', None)
      self.mh_armed = bool(CarControllerParams.MATCH_HANDOVER and solo)
    self.fr_quiet = min(self.fr_quiet + 1, 10**6) if fr_clean else 0
    if not fr_clean and self.fr_on:
      # re-grab: the lead ends in this frame - the normal gain at once, the wire holds (see fr_hold) or follows the
      # normal request when that pins to the wheel (press anchor / passive). Nothing of the normal state is changed.
      self.fr_on = False
      self.fr_hold = True
      self.fr_after, self.fr_after_gain, self.fr_after_wire = True, 0.0, False
      # torque alone (no flag / driver_pressed / blinker) may start the lead again, FAST_RETURN_RESTARTS times per press
      if not fr_grip and not blinker_on and self.fr_restarts < CarControllerParams.FAST_RETURN_RESTARTS:
        self.fr_episode = True
        self.fr_restarts += 1
      elif not fr_grip and not blinker_on and _tqa < CarControllerParams.FAST_RETURN_RESTART_FREE_NM:
        # Phase 220: the restarts are used up; one more is due if the bus angle then stands far behind (1 = it has been used)
        self.fr_free = getattr(self, 'fr_free', None) or 0
    if _arm_lat_only and not CC.latActive:
      # Phase 145 (values.py P138_SHADOW): the values the pre-138 rule holds after this lateral-off frame (from its own
      # values while they differ from this controller's, else from this controller's at the start of the frame). While
      # lateral is off nothing else reads or writes them, so they are the only state in which pre-138 differs here.
      if CarControllerParams.P138_SHADOW and self.p138_shadow is None:
        _ep, _mh, _rs = self.p138_v if self.p138_diff else (_fr_ep0, _mh0, _rs0)
        if fr_grip:
          _ep, _rs, _mh = bool(CarControllerParams.FAST_RETURN and solo), 0, bool(CarControllerParams.MATCH_HANDOVER and solo)
        if not fr_clean and _fr_on0 and not fr_grip and not blinker_on and _rs < CarControllerParams.FAST_RETURN_RESTARTS:
          _ep, _rs = True, _rs + 1
        self.p138_v = (_ep, _mh, _rs)
      # Phase 138 (audit cc1-1, kill FAST_RETURN_ARM_LAT_ONLY): a press while lateral is off arms nothing: the engage goes through the
      # Phase 75d/73b/92 taper, not a let-go lead
      # (after the re-grab block so its torque-only restart cannot re-arm a lead on a lateral-off frame)
      self.fr_episode = False
      self.mh_armed = False
      self.fr_restarts = 0
      if CarControllerParams.P138_SHADOW and self.p138_shadow is None:
        self.p138_diff = self.p138_v != (False, False, 0)
    fr_target = None    # the request the lead chases (set with the request below)
    fr_ceiling = None   # the hands-off gain level the lead gain rises to (set with the gain below)
    mh_target = None    # Phase 108: the hands-off level the handover gain rises to
    mh_hold0 = False    # Phase 108: the normal path holds the gain at 0 (nobody receives it)
    mh_req = None       # Phase 108: op's request this frame (before the Phase 104 lead smooths its own copy)
    _req264 = None     # Phase 264: the same request
    # Phase 28 (0x41 yank fix, see values.py): override-episode memory used
    # by the release re-anchor. NOTE the arm level (100) is hands-off-
    # reachable by design necessity (hands-off driver_tq p75 = 111). The
    # one-shot needs a recent REAL anchor episode (anchor_recent) and a
    # stored divergence on top of the arm; the arm ALONE does feed the
    # Phase 29 post_grip recovery taper (see the ACIGain call). Measured on
    # 0x58/0x5b (Phase 34 build, hands-off >= 6 m/s): arm>=30 covers 27.6%
    # of hands-off frames, but a counterfactual replay raising the arm level
    # to 150/180 left the "diverged >= 3 deg with gain < 0.5" exposure
    # unchanged (18.3 -> 18.0 -> 18.0%) — that exposure is the yield curve
    # on resting hands (driver_tq 30-140), not the taper, so the level stays.
    self.reanchor_arm = (min(self.reanchor_arm + 1, CarControllerParams.REANCHOR_ARM_CAP_FRAMES)
                         if driver_tq >= CarControllerParams.REANCHOR_ARM_NM
                         else max(self.reanchor_arm - 1, 0))
    self.frames_since_apply_anchor = min(self.frames_since_apply_anchor + 1, 10**6)
    # Phase 36: curve measure — asymmetric EMA of |commanded angle| (plan,
    # not apply_angle_last, so anchors cannot contaminate it). Fast rise so
    # the raise reaches the curve entry (plan ramps 3 -> 8 deg in ~0.3 s),
    # slow fall so the exit stays clean; runs unconditionally.
    _c_in = abs(op_curv_safe)
    _c_tau = (CarControllerParams.ACIGAIN_CURVE_MEAS_TAU_RISE_S if _c_in > self.curve_meas_lp
              else CarControllerParams.ACIGAIN_CURVE_MEAS_TAU_FALL_S)
    _c_step = (DT_CTRL / (_c_tau + DT_CTRL)) * (_c_in - self.curve_meas_lp)
    # rise slew cap: a bound on the ceiling slew for plan steps faster than
    # anything on the corpus (fall is already slower than the gain's rate_dn)
    self.curve_meas_lp += min(_c_step, CarControllerParams.ACIGAIN_CURVE_MEAS_MAX_RISE_DPS * DT_CTRL)
    # G2 review: re-arm EDGE — a fire consumes readiness, and only a genuine
    # re-grip (driver_tq back above the arm level) restores it. A pure
    # refractory let the dump repeat every 20 frames against a slow wheel
    # (10° command sawtooth at 5 Hz in the closed-loop probe); the edge
    # reduces that to one dump per grip while preserving the field event's
    # t=3.01 catch (the driver genuinely re-gripped at t=2.55-2.90).
    if driver_tq >= CarControllerParams.REANCHOR_ARM_NM:
      self.reanchor_ready = True
    self.anchor_recent_frames = max(self.anchor_recent_frames - 1, 0)
    # Phase 33: BSM occupancy hold — radar flags flicker at lane edges, so
    # an occupied report holds for 1 s past the last active frame.
    self.blind_left_hold = (CarControllerParams.BLIND_HOLD_FRAMES if bool(CS.out.leftBlindspot)
                            else max(self.blind_left_hold - 1, 0))
    self.blind_right_hold = (CarControllerParams.BLIND_HOLD_FRAMES if bool(CS.out.rightBlindspot)
                             else max(self.blind_right_hold - 1, 0))
    # Phase 37b: blinker concessions (override thresholds, ceiling, anchor)
    # are withheld when the blinker side is BSM-occupied (see values.py).
    blinker_toward_bsm = ((bool(CS.out.leftBlinker) and self.blind_left_hold > 0)
                          or (bool(CS.out.rightBlinker) and self.blind_right_hold > 0))
    # 37b-2 review: when op's OWN lane change (CC.leftBlinker/rightBlinker =
    # model laneChangeDirection while a change is queued/running) points at
    # the occupied side, withholding the concession would make op HARDER to
    # push aside exactly when the driver needs to stop it (0x5e seg 14: raw
    # -343 Nm against op's ALC). Keep the concession in that case; the ALC
    # abort (desire_helper) covers the early part, the driver the rest.
    # Gated on CarControlSP.lateralLaneChangeActive (model laneChangeStarting):
    # CC.left/rightBlinker are also set while a change is merely QUEUED in
    # preLaneChange — which is exactly where a resting hand + blinker toward
    # the occupied side must keep the withdrawal (review).
    op_lc_active = bool(getattr(self._cc_sp, 'lateralLaneChangeActive', False))
    op_lc_toward_bsm = op_lc_active and ((bool(CC.leftBlinker) and self.blind_left_hold > 0)
                                         or (bool(CC.rightBlinker) and self.blind_right_hold > 0))
    blinker_concession = blinker_on and not (CarControllerParams.BSM_BLINKER_NO_CONCESSION
                                             and blinker_toward_bsm and not op_lc_toward_bsm)
    # Phase 80c: during op's OWN lane change (model laneChangeStarting) the concession is for the driver's push, not for
    # the rest of the manoeuvre: once the driver has let go (no press and driver torque below LC_RELEASE_NM for
    # LC_RELEASE_FRAMES) the normal override thresholds and gain ceiling apply again, so op can finish / settle in the
    # new lane instead of following the wheel at 0.45 (a9 377.3-379.1: transmitted angle = wheel angle for 1.75 s after
    # the release). A press or torque above the level restores the concession at once. Not in preLaneChange (there op
    # still steers for the old lane), not toward a BSM-occupied side (37b-2 keeps the concession there).
    lc_released_raw = (CarControllerParams.LC_RELEASE_FRAMES > 0 and blinker_concession and op_lc_active and not op_lc_toward_bsm
                       and not bool(CS.out.steeringPressed) and driver_tq < CarControllerParams.LC_RELEASE_NM)
    self.lc_release_frames = min(self.lc_release_frames + 1, 10**6) if lc_released_raw else 0
    self.lc_released = lc_released_raw and self.lc_release_frames >= CarControllerParams.LC_RELEASE_FRAMES
    if self.lc_released:
      blinker_concession = False
    self.blinker_concession = blinker_concession
    self._update_rain(CS)
    self._rain_climb_rates(v_ego_safe * CV.MS_TO_KPH)   # Phase 133
    # Phase 30: frames since driver torque was last at/above the fire level —
    # the one-shot dump only makes sense at the release edge.
    self.frames_since_drv_release = (0 if driver_tq >= CarControllerParams.REANCHOR_FIRE_NM
                                     else min(self.frames_since_drv_release + 1, 1000))

    # Driver override factor — the heavy-grip anchor gate and yield blend
    # coefficient (Phase 5a lineage). When the blinker is on, lower
    # thresholds so a light grip during a lane change immediately produces
    # override_factor > 0 and op yields. (Phase 13a: the low-speed
    # passthrough latch no longer keys on this — its low-V full-override
    # point sits inside the column-torque offset; the latch now enters on
    # debounced steeringPressed and releases on a sustained sub-260 Nm.)
    if ccnc_lka_alt:
      if blinker_concession:
        DRIVER_TORQUE_DEADZONE = CarControllerParams.DRIVER_TORQUE_DEADZONE_ANGLE_BLINKER
        override_low_v  = CarControllerParams.DRIVER_TORQUE_FULL_OVERRIDE_LOW_V_BLINKER
        override_high_v = CarControllerParams.DRIVER_TORQUE_FULL_OVERRIDE_HIGH_V_BLINKER
      else:
        DRIVER_TORQUE_DEADZONE = CarControllerParams.DRIVER_TORQUE_DEADZONE_ANGLE
        override_low_v  = CarControllerParams.DRIVER_TORQUE_FULL_OVERRIDE_LOW_V_ANGLE
        override_high_v = CarControllerParams.DRIVER_TORQUE_FULL_OVERRIDE_HIGH_V_ANGLE
    else:
      DRIVER_TORQUE_DEADZONE = CarControllerParams.DRIVER_TORQUE_DEADZONE
      override_low_v  = CarControllerParams.DRIVER_TORQUE_FULL_OVERRIDE_LOW_V
      override_high_v = CarControllerParams.DRIVER_TORQUE_FULL_OVERRIDE_HIGH_V
    full_override_torque = float(_interp(v_ego_safe,
                                           [CarControllerParams.DRIVER_TORQUE_LOW_V_SPEED,
                                            CarControllerParams.DRIVER_TORQUE_HIGH_V_SPEED],
                                           [override_low_v, override_high_v]))
    override_factor = float(_clip((abs(steer_torque_safe) - DRIVER_TORQUE_DEADZONE) /
                                     max(full_override_torque - DRIVER_TORQUE_DEADZONE, 1.0), 0.0, 1.0))

    # The heavy-override anchor (apply_angle_last := wheel for a bump-free resume)
    # fires on REAL heavy grip only — debounced steeringPressed AND override>=0.9 —
    # not the column-torque offset tripping override_factor>=0.9 hands-off at low
    # speed (where full_override_torque is only 180 Nm), which would re-inject the
    # raw wheel's 2-8 Hz into apply_angle_last.
    # Phase 10d (blinker anchor fast-path): steeringPressed on angle-control needs
    # |tq| > STEER_THRESHOLD(350) sustained 5 frames, so during a signaled lane
    # change the driver had to shove past ~350 Nm before the anchor yielded —
    # routes 0x00-0x0b measured per-episode peak |tq| p50 = 519-562 despite the
    # 10b/10c threshold cuts. With the blinker announcing intent, accept a lower
    # UNDEBOUNCED torque floor instead: BLINKER_ANCHOR_TORQUE_NM (220) clears the
    # +90..180 Nm column-torque offset (so hands-off blinker never false-fires,
    # preserving the 10c hands-off authority) yet engages ~130 Nm / ~50 ms earlier
    # than steeringPressed. Non-blinker behaviour unchanged.
    # Kill switch: BLINKER_ANCHOR_TORQUE_NM = 1e9 (pressed-only, pre-10d).
    # Phase 14-2: the single 220 Nm test flapped at 3.84 transitions/s during
    # low-speed blinker waits (routes 0x2e-0x2f) as |tq| wandered across the
    # threshold — the flicker case flagged at 10d's introduction. Make the
    # blinker anchor stateful: fire after 3 sustained frames >= 220, then hold
    # while |tq| >= 180 (40 Nm band) with a 0.3 s minimum hold.
    # Phase 26: driver-torque domain — the raw 220 Nm test sat inside the hold
    # band (hands-off curves cross it 25-50% of the time), so a signaled turn
    # on a curved road could fire the anchor with no driver input at all and
    # stall plan tracking mid-lane-change. 120 driver-domain == raw 220 in a
    # straight (identical behaviour there); in curves only a real hand fires it.
    # Phase 26b review: the fire test is additionally gated on the previous
    # frame's effective_lat_active — the anchor exists to yield to a driver
    # during OP-ACTIVE lane changes, and in comp-off (passive) frames the
    # 120 threshold would otherwise degenerate to a raw test far below the
    # measured rolling-passive bar level (p50 147-233 Nm), self-firing
    # hands-off. The keep/release path is left ungated so an episode that
    # legitimately fired op-active still ends on the driver's let-go.
    blinker_anchor_raw = (blinker_concession and _prev_act
                          and driver_tq >= CarControllerParams.BLINKER_ANCHOR_TORQUE_NM)
    if self.blinker_anchor_on:
      self.blinker_anchor_hold += 1
      keep = blinker_concession and driver_tq >= CarControllerParams.BLINKER_ANCHOR_RELEASE_NM
      # Phase 14-2b: the release was a SINGLE sub-180 frame (vs the 3-frame
      # debounced fire) — asymmetric, so offset-band noise (100-300 Nm,
      # 1-5 Hz) still flapped the anchor at 2-3 transitions/s in sim, the
      # exact flicker 14-2 set out to remove. Release on a sustained let-go
      # instead, same 0.5 s standard as the 13a latches.
      self.blinker_anchor_release = 0 if keep else self.blinker_anchor_release + 1
      if (self.blinker_anchor_release >= CarControllerParams.BLINKER_ANCHOR_RELEASE_FRAMES
          and self.blinker_anchor_hold >= CarControllerParams.BLINKER_ANCHOR_MIN_HOLD_FRAMES):
        self.blinker_anchor_on = False
        self.blinker_anchor_release = 0
    else:
      self.blinker_anchor_fire = self.blinker_anchor_fire + 1 if blinker_anchor_raw else 0
      if self.blinker_anchor_fire >= CarControllerParams.BLINKER_ANCHOR_FIRE_FRAMES:
        self.blinker_anchor_on = True
        self.blinker_anchor_hold = 0
        self.blinker_anchor_fire = 0
        self.blinker_anchor_release = 0
    # Phase 26: driver_pressed (hold-compensated) replaces the raw EPS flag —
    # 41% of raw pressed frames sat where the hold model predicts >= 300 Nm,
    # so hard curves could anchor apply_angle_last to the wheel hands-off.
    # override_factor stays raw-domain deliberately: it is strictly more
    # permissive than driver_pressed, so the compensated term is the binding
    # gate of this AND.
    # Phase 28: CS.out.steeringPressed restored as an anchor OR-arm — the
    # 0x41 seg17 yank happened in the 350-490 raw curve band where the
    # hold-comp cap pushes driver_pressed out of reach while the EPS flag
    # held True the whole time; the flag anchored this exact regime for
    # weeks pre-Phase-26 with no yank. The anchor's consequence (apply :=
    # wheel) is benign, so the Phase 26 self-press concern (hard-curve
    # hands-off tail) costs a wheel-follow there, not a control cut; a
    # driver_tq magnitude arm cannot replace it (hands-off driver_tq p90 =
    # 162.5 — review-measured; the v1 160 arm re-injected wheel noise on
    # 7.5% of hands-off frames and was rejected).
    # Phase 31b (review): driver_pressed now anchors ON ITS OWN. The
    # override_factor>=0.9 AND was justified by "override is strictly more
    # permissive than driver_pressed" — the Phase 31 baseline drop inverted
    # that from ~54 km/h up (pressed raw-equivalent 303.5 at 15 m/s, 292 at
    # >=25 m/s vs the override point 325; margin was -22.6 Nm pre-31,
    # +21.5..+33 after), opening a band where a steady one-hand ~300 Nm
    # correction got deep yield (real_grip floor 0.05) with NO anchor and
    # NO anchor_recent — divergence building unanchored, the 0x41 slam
    # preconditions. NOTE the earlier review claim "the EPS raw-350 arm is
    # the anchor backstop" was WRONG as stated: that arm is co-gated by
    # override>=0.9, so in the gap band neither arm fired — a backstop
    # claim must be checked at ITS OWN gating conditions in the regime
    # where the primary fails. Corrected invariant: driver_pressed anchors
    # unconditionally (hands-off machine false rate 0.00% corpus; newly
    # anchored-alone frames measure 13.5 s / 2.8 h, hands-off 0.005%);
    # the EPS/blinker arms keep the raw override gate.
    heavy_grip_anchor = self.driver_pressed or (
      (override_factor >= 0.9) and (bool(CS.out.steeringPressed) or self.blinker_anchor_on))
    # G3 review: only the PRESSED arms count as grip evidence for the
    # re-anchor memory — a blinker-arm anchor can arise hands-off and, as
    # recency, produced 129 context-free hands-off dumps in corpus replay.
    if heavy_grip_anchor and (self.driver_pressed or bool(CS.out.steeringPressed)):
      self.anchor_recent_frames = CarControllerParams.REANCHOR_RECENT_FRAMES
      # Phase 42c: arm the post-press anchor hold (see values.py ANCHOR_HOLD_*)
      self.anchor_hold_left = CarControllerParams.ANCHOR_HOLD_FRAMES
      self.anchor_hold_low = 0
    elif self.anchor_hold_left > 0:
      self.anchor_hold_low = self.anchor_hold_low + 1 if driver_tq < CarControllerParams.ANCHOR_HOLD_NM else 0
      if self.anchor_hold_low >= CarControllerParams.ANCHOR_HOLD_LOW_FRAMES:
        self.anchor_hold_left = 0               # a real let-go: hand the release to the Phase 28 re-anchor path
      else:
        self.anchor_hold_left -= 1
        heavy_grip_anchor = True                # keep apply on the wheel through the flicker

    # Low-speed camera passthrough latch (kept-feature #11).
    # Phase 13a: the latch used to key on `hands_off` (override_factor <= 0.5),
    # but hands-off |tq| at low speed measures p50=156/p90=284/p99=367 Nm
    # (offset + road load, routes 0x2a-0x2d), so ANY fixed sub-350 torque
    # test flaps — with Phase 11 opening latActive below 20 km/h the latch
    # flapped plan<->wheel at 1.1-2.2 Hz, which was the reported wheel
    # shaking. Redesign: ENTER on the debounced steeringPressed flag (real
    # 350 Nm x 5-frame grip only), RELEASE on a sustained sub-260 Nm let-go.
    # Flap-free by construction.
    # F8/R1 note: use v_ego_safe here (not raw vEgoRaw) — a NaN speed frame
    # fails every comparison and would freeze both latches in whatever state
    # they held; the sanitizer maps it to 0 so they fail toward passive.
    # Phase 26: ENTER keys on the hold-compensated driver_pressed. The
    # release comparison keeps the raw-domain 260 threshold: it only runs
    # while the latch is passive, where 26b gates hold_comp to 0 so
    # driver_tq == raw (rolling-passive hands-off bar p50 147-233 Nm).
    # Phase 31b (review): the EPS flag is restored as an entry OR-arm — the
    # Phase 31 crawl baseline (B=140, unfitted below ~3 m/s) pushed the
    # driver_pressed raw-equivalent to ~370, ABOVE the raw-350 EPS flag this
    # latch was designed to mirror (13a), leaving a 350-370 dead band where
    # EPS says pressed but the shake-fix latch would not enter. EPS-350 is
    # itself hand-validated grip evidence at these speeds.
    # Phase 124 (values.py LOW_SPEED_GRIP_HOLD / _REGRAB_*): (a) while latched, a release frame must also be a let-go
    # frame (raw |torque| < FAST_RETURN_NM or falling, the Phase 104 detector): a hand resting at 120-260 Nm, steady or
    # rising, no longer counts down to a release; (b) for LOW_SPEED_GRIP_REGRAB_FRAMES after a let-go release, raw
    # |torque| >= LOW_SPEED_GRIP_RELEASE_NM not falling for LOW_SPEED_GRIP_REGRAB_ON_FRAMES re-enters the latch (the
    # hand pushing back below the 350 flag). Both only make the latch passive longer.
    lsg_hold = CarControllerParams.LOW_SPEED_GRIP_HOLD and solo
    lsg_regrab = (CarControllerParams.LOW_SPEED_GRIP_REGRAB_FRAMES > 0 and solo and self.lsg_regrab_left > 0
                  and abs(steer_torque_safe) >= CarControllerParams.LOW_SPEED_GRIP_RELEASE_NM and not self.fr_falling)
    self.lsg_regrab_run = self.lsg_regrab_run + 1 if lsg_regrab else 0
    self.lsg_regrab_left = max(0, self.lsg_regrab_left - 1)
    lsg_regrab_enter = self.lsg_regrab_run >= max(1, CarControllerParams.LOW_SPEED_GRIP_REGRAB_ON_FRAMES)
    if v_ego_safe < LOW_SPEED_PASSTHROUGH_ENTER_MS and (self.driver_pressed
                                                        or bool(CS.out.steeringPressed)
                                                        or lsg_regrab_enter):
      if lsg_regrab_enter and not (self.driver_pressed or bool(CS.out.steeringPressed)):
        self.lsg_after_armed = True                    # a re-entry HEAD would not make: the state may differ from here
      self.low_speed_cam_latched = True
      self.lowv_release_frames = 0
      self.lsg_head_release = 0
      self.lsg_regrab_left = 0
      self.lsg_regrab_run = 0
    elif self.low_speed_cam_latched:
      _head_rel = (not self.driver_pressed) and driver_tq < CarControllerParams.LOW_SPEED_GRIP_RELEASE_NM
      self.lsg_head_release = self.lsg_head_release + 1 if _head_rel else 0       # the release count without the hold
      if _head_rel and (not lsg_hold or abs(steer_torque_safe) < CarControllerParams.FAST_RETURN_NM or self.fr_falling):
        self.lowv_release_frames += 1
      else:
        self.lowv_release_frames = 0
      if self.lsg_head_release >= CarControllerParams.LOW_SPEED_GRIP_RELEASE_FRAMES and \
         self.lowv_release_frames < CarControllerParams.LOW_SPEED_GRIP_RELEASE_FRAMES and \
         v_ego_safe <= LOW_SPEED_PASSTHROUGH_EXIT_MS:
        self.lsg_after_armed = True                    # HEAD would have released by now: the hold made a difference
      if v_ego_safe > LOW_SPEED_PASSTHROUGH_EXIT_MS:
        self.low_speed_cam_latched = False
        self.lowv_release_frames = 0
      elif self.lowv_release_frames >= CarControllerParams.LOW_SPEED_GRIP_RELEASE_FRAMES:
        self.low_speed_cam_latched = False
        self.lowv_release_frames = 0
        self.lsg_regrab_left = CarControllerParams.LOW_SPEED_GRIP_REGRAB_FRAMES
    # Phase 124 aftermath window: from the first frame that differs from HEAD's latch until LOW_SPEED_GRIP_AFTER_FRAMES
    # after the latch has ended (see the message-gain cap below)
    if self.lsg_after_armed and not self.low_speed_cam_latched:
      self.lsg_after_armed, self.lsg_after_left = False, CarControllerParams.LOW_SPEED_GRIP_AFTER_FRAMES
    elif self.lsg_after_left > 0 and not self.lsg_after_armed:
      self.lsg_after_left -= 1
    # Speed-zone latch for the scenario gate (same 20/22 km/h hysteresis).
    if v_ego_safe < LOW_SPEED_PASSTHROUGH_ENTER_MS:
      self.in_low_speed_zone = True
    elif v_ego_safe > LOW_SPEED_PASSTHROUGH_EXIT_MS:
      self.in_low_speed_zone = False
    # Traffic-following keeps op engaged in stop-and-go even below the
    # low-speed freeze threshold. lead_visible / lead_distance are
    # populated by LeadDataCarController.update.
    if self.lead_visible and self.lead_distance < TRAFFIC_FOLLOW_NEAR_M:
      self.traffic_following = True
    elif (not self.lead_visible) or self.lead_distance > TRAFFIC_FOLLOW_FAR_M:
      self.traffic_following = False
    # Phase 13a scenario gate: below 20 km/h, steer only in the scenarios the
    # model handles well — traffic crawl (lead in the widened follow window) or
    # gentle lane keeping (|cmd| < 40°). Free low-speed maneuvers (intersection
    # turns / alleys, |cmd| 100°+) stay manual. Asymmetric dwell: 0.3 s to
    # yield, 1.0 s to (re)engage — the gate cannot flap. Note real grip
    # (low_speed_cam_latched) now yields even during traffic-following: with
    # the offset-proof threshold, latched means actual driver intent.
    # Phase 14-3: hysteresis on the gentle-path threshold (was a single 40°
    # boundary — ~10% of residual low-speed flips on 0x2e-0x2f): while steering
    # stays allowed until |cmd| exceeds 45°; once passive, return below 35°.
    gentle_thr = (CarControllerParams.LOW_SPEED_CMD_PASSIVE_DEG if self.low_speed_scen_ok
                  else CarControllerParams.LOW_SPEED_CMD_ACTIVE_DEG)
    # Phase 18 creep gate: below ~10 km/h the model's own command oscillates
    # (near-standstill vision curvature noise, cmd 2-8 Hz RMS 1.2-2.4° on
    # routes 0x36-0x37) and no amount of downstream smoothing removes it —
    # 27% of creep-band steering time measured wheel RMS > 0.15° at ~1 Hz,
    # the felt shake. In the creep zone steer ONLY when following a lead with
    # the blinker off (queue crawl — the one creep scenario where the command
    # is anchored to the lead and measured quiet). Free creep, turn-waiting
    # and blinker creep go manual: nothing there needs op steering. Zone has
    # its own 10/12 km/h hysteresis; the existing dwell debounces transitions.
    # Kill switch: CREEP_GATE_ENTER_MS = 0.0 (zone never arms).
    if v_ego_safe < CarControllerParams.CREEP_GATE_ENTER_MS:
      self.in_creep_zone = True
    elif v_ego_safe > CarControllerParams.CREEP_GATE_EXIT_MS:
      self.in_creep_zone = False
    if self.in_creep_zone:
      scen_raw = self.traffic_following and not blinker_on
    else:
      scen_raw = self.traffic_following or (abs(op_curv_safe) < gentle_thr)
    # Phase 75h: the gate opens because the creep zone was just left (blinker off) -> the short dwell; an opening on
    # the |cmd| path or by a lead keeps the 1.0 s
    if not scen_raw or self.low_speed_scen_ok:
      self.lowv_creep_open = False
    elif solo and self.lowv_creep_prev and not self.in_creep_zone and not blinker_on and self.lowv_scen_dwell == 0:
      self.lowv_creep_open = True
    self.lowv_creep_prev = self.in_creep_zone
    if scen_raw != self.low_speed_scen_ok:
      self.lowv_scen_dwell += 1
      need = (CarControllerParams.LOW_SPEED_SCEN_TO_ACTIVE_FRAMES if scen_raw
              else CarControllerParams.LOW_SPEED_SCEN_TO_PASSIVE_FRAMES)
      if scen_raw and self.lowv_creep_open:
        need = min(need, CarControllerParams.LOW_SPEED_SCEN_CREEP_EXIT_FRAMES)
      if self.lowv_scen_dwell >= need:
        self.low_speed_scen_ok = scen_raw
        self.lowv_scen_dwell = 0
    else:
      self.lowv_scen_dwell = 0
    in_passthrough = self.low_speed_cam_latched or (self.in_low_speed_zone and not self.low_speed_scen_ok)

    # Parking-mode latch (layered on low_speed_cam_latched). A sustained
    # ≤30 km/h window containing a clear parking signature — a ≥270° (≈9 m
    # radius) wheel event OR a reverse-gear event — holds op passive up to
    # ~30 km/h so the driver keeps full manual control through lot ramps /
    # multi-point maneuvers. Reverse is included because it never happens in
    # normal forward road driving and the Ioniq 6 N's large turning circle
    # routinely needs a reverse to clear tight lot turns; arming on it also
    # bridges the slow forward crawl right after R→D (was_in_reverse clears
    # the instant a forward gear is selected). Exits only on a sustained
    # >33 km/h, then re-arms clean so a later low-speed stretch without a
    # parking signature does not re-trip on a stale flag.
    # Phase 14-4 S1b: EV departure coverage. An EV drives off immediately
    # while the device takes ~20-30 s to boot, so by the first control frame
    # the gear is already D and the S1 park-gear signature can never fire for
    # a departure. Proxy: a controller COLD-START observed at low speed is
    # almost always a lot/departure context — decide once, ~0.5 s in (CAN
    # settled). A mid-drive device reboot on a slow road is the only false
    # path and costs one passive stretch until the 33 km/h exit.
    park_v2 = solo and CarControllerParams.PARKING_V2     # Phase 76
    if self.boot_parking_pending and self.frame >= 50:
      self.boot_parking_pending = False
      if v_ego_safe <= PARKING_MODE_ENTER_MS and not park_v2:
        self.parking_signature_seen = True
    # Phase 76: 'no GPS fix yet since start' is a signature until the first fix or the first release
    if bool(getattr(self._cc_sp, 'gpsFixSeen', True)):
      self.parking_gps_sig = False
    if park_v2:
      if v_ego_safe < PARKING_MODE_ENTER_MS:
        self.parking_low_speed_frames = min(self.parking_low_speed_frames + 1, PARKING_MODE_ENTER_SUSTAIN_FRAMES)
        if (abs(steer_angle_safe) >= CarControllerParams.PARKING_V2_WHEEL_DEG
            or CS.out.gearShifter in (structs.CarState.GearShifter.reverse, structs.CarState.GearShifter.park)):
          self.parking_signature_seen = True
      else:
        self.parking_low_speed_frames = 0
        if not self.parking_mode_active:
          self.parking_signature_seen = False       # a signature belongs to its own low-speed stretch
    elif v_ego_safe <= PARKING_MODE_ENTER_MS:
      self.parking_low_speed_frames = min(self.parking_low_speed_frames + 1,
                                          PARKING_MODE_ENTER_SUSTAIN_FRAMES)
      if (abs(steer_angle_safe) >= PARKING_MODE_ENTER_WHEEL_DEG
          or CS.out.gearShifter == structs.CarState.GearShifter.reverse
          # Phase 14-4 S1: park gear = the strongest lot evidence available
          # without scene understanding — every departure starts in P, so the
          # boot-to-first->33km/h window is automatically a parking regime.
          or CS.out.gearShifter == structs.CarState.GearShifter.park
          # Phase 14-4 S2: door / seatbelt activity at standstill (pick-up,
          # drop-off, the moments around parking itself).
          or ((CS.out.doorOpen or CS.out.seatbeltUnlatched) and CS.out.standstill)):
        self.parking_signature_seen = True
        self.road_context = False     # Phase 73a: a real parking signature
    else:
      self.parking_low_speed_frames = 0
    # Phase 14-4 S3': lead-less lot-crawl pattern. A parking-lot drive is
    # crawl <-> short 20-22 km/h aisle spikes; surface streets hold 20-25
    # steadily. Signature: a 10 s window that (a) never exceeds 25 km/h,
    # (b) has no lead within TRAFFIC_FOLLOW_FAR_M (queue crawl excluded), and
    # (c) shows the lot pattern — a dip below 8 km/h or window mean < 12 km/h.
    # False-fire cost is bounded: passive only until the 33 km/h exit.
    lead_near = self.lead_visible and self.lead_distance < TRAFFIC_FOLLOW_FAR_M
    # Phase 45 review: right after a marked-road release a stop at the lot-exit junction (no lead, dip < 8 km/h) must not
    # re-arm the latch while the car is moving on the road — hold the creep window off for CREEP_HOLDOFF_FRAMES
    if self.parking_creep_holdoff > 0:
      self.parking_creep_holdoff -= 1
    # Phase 45 stress test: on a clearly marked road a lead-less stop-and-go is not a lot crawl — with the road release
    # it re-armed every 10 s and flapped the latch (11 toggles in 90 s). Clear lane lines keep the creep window empty;
    # an unknown signal (0.0, old logs) leaves the pre-45 behaviour.
    lane_p_creep = float(getattr(self._cc_sp, 'laneLineProbMin', 0.0) or 0.0)
    road_lanes_clear = math.isfinite(lane_p_creep) and lane_p_creep >= PARKING_RELEASE_LANE_PROB
    # Phase 73a: a stop on the road (first car at a light) is not a lot crawl - no creep arming while road_context
    road_stop = solo and CarControllerParams.ROAD_STOP_NO_PARKING and self.road_context
    if (v_ego_safe < PARKING_CREEP_MAX_MS and not lead_near and self.parking_creep_holdoff == 0 and not road_lanes_clear
        and not road_stop and not park_v2):
      self.creep_frames += 1
      self.creep_min = min(self.creep_min, v_ego_safe)
      self.creep_sum += v_ego_safe
      if (self.creep_frames >= PARKING_CREEP_FRAMES
          and (self.creep_min < PARKING_CREEP_DIP_MS
               or self.creep_sum / self.creep_frames < PARKING_CREEP_MEAN_MS)):
        self.parking_signature_seen = True
    else:
      self.creep_frames = 0
      self.creep_min = float('inf')
      self.creep_sum = 0.0
    # Phase 101a: 'no GPS fix yet' only counts for the first PARKING_V2_GPS_SIG_MAX_M after start
    if math.isfinite(v_ego_safe):
      self.dist_since_start = min(self.dist_since_start + max(v_ego_safe, 0.0) * DT_CTRL, 1e9)
    gps_max_m = CarControllerParams.PARKING_V2_GPS_SIG_MAX_M
    if park_v2 and self.dist_since_start >= gps_max_m:
      self.parking_gps_sig = False
    park_gps_now = park_v2 and self.parking_gps_sig   # level, not latched
    if (self.parking_low_speed_frames >= PARKING_MODE_ENTER_SUSTAIN_FRAMES
        and (self.parking_signature_seen or park_gps_now)):
      if not self.parking_mode_active:
        self.parking_gps_only = not self.parking_signature_seen
        # Phase 103: an engagement just before the latch armed counts as engaging on it
        self.parking_engaged = park_v2 and self.parking_engage_age <= CarControllerParams.PARKING_V2_ENGAGE_PRE_FRAMES
        self.parking_engaged_frames = 0
        self.parking_road_armed = park_v2 and self.road_context     # Phase 116
        self.parking_stale_frames = 0
      self.parking_mode_active = True
    if self.parking_signature_seen:
      self.parking_gps_only = False
    if (park_v2 and self.parking_mode_active and self.parking_gps_only
        and self.dist_since_start >= gps_max_m and not self.parking_signature_seen):
      self.road_context = True
      self.parking_mode_active = False
      self.parking_gps_only = False
      self.parking_road_frames = 0
    # Phase 101b: the driver's engagement while latched opens a short marked-road release window
    engage_now = bool(CS.out.cruiseState.enabled) or bool(getattr(self._cc_sp, 'mads', None) and self._cc_sp.mads.enabled)
    engage_edge = engage_now and not self.parking_engage_prev
    self.parking_engage_age = 0 if engage_edge else min(self.parking_engage_age + 1, 10**9)
    if park_v2 and self.parking_mode_active and engage_edge:
      self.parking_engaged = True
    if park_v2 and self.parking_mode_active and engage_now and not self.parking_engage_prev:
      self.parking_engage_window = CarControllerParams.PARKING_V2_ENGAGE_WINDOW_FRAMES
    elif self.parking_engage_window > 0:
      self.parking_engage_window -= 1
    if not self.parking_mode_active:
      self.parking_engage_window = 0
      self.parking_engaged = False
    self.parking_engage_prev = engage_now
    park_exit_sustain = CarControllerParams.PARKING_V2_EXIT_FRAMES if park_v2 else PARKING_MODE_EXIT_SUSTAIN_FRAMES
    if (v_ego_safe >= CarControllerParams.PARKING_V2_EXIT_MS) if park_v2 else (v_ego_safe > PARKING_MODE_EXIT_MS):
      self.parking_exit_frames = min(self.parking_exit_frames + 1, park_exit_sustain)
      # Phase 81c: on the road for 3 s without a latch - 'no fix yet' is no parking sign any more (a start above 30 km/h
      # kept it live until the first fix, ~190 s offline, and the first 3 s below 30 km/h would then latch).
      if park_v2 and self.parking_exit_frames >= park_exit_sustain and not self.parking_mode_active:
        self.parking_gps_sig = False
    else:
      self.parking_exit_frames = 0
    if self.parking_exit_frames >= park_exit_sustain:
      self.road_context = True        # Phase 73a: above the latch's exit speed for its sustain time = on the road
      # Phase 75c: a signature that never armed the latch is stale here (none can be set above the entry speed)
      if solo and CarControllerParams.PARKING_STALE_SIGNATURE_CLEAR and not self.parking_mode_active:
        self.parking_signature_seen = False
    if self.parking_mode_active and self.parking_exit_frames >= park_exit_sustain:
      self.parking_mode_active = False
      self.parking_signature_seen = False
      self.parking_low_speed_frames = 0
      self.parking_gps_sig = False
    # Phase 45: marked-road release (see PARKING_RELEASE_*)
    lane_p = float(getattr(self._cc_sp, 'laneLineProbMin', 0.0) or 0.0)
    # the wheel near straight and near the request (this release, Phases 103 and 116)
    _wheel_on_req = (math.isfinite(CS.out.steeringAngleDeg) and abs(steer_angle_safe) < PARKING_RELEASE_WHEEL_DEG
                     and math.isfinite(op_curv_raw) and abs(op_curv_raw - steer_angle_safe) < PARKING_RELEASE_CMD_GAP_DEG)
    if (self.parking_mode_active and PARKING_RELEASE_FRAMES > 0 and math.isfinite(lane_p)
        and lane_p >= (CarControllerParams.PARKING_V2_LANE_PROB if park_v2 else PARKING_RELEASE_LANE_PROB)
        and v_ego_safe >= PARKING_RELEASE_MIN_MS
        and _wheel_on_req):
      self.parking_road_frames += 1
    else:
      self.parking_road_frames = 0
    # Phase 103: engaged latch, faint-lane road release
    eng_n = CarControllerParams.PARKING_V2_ENGAGED_FRAMES
    if (self.parking_mode_active and self.parking_engaged and math.isfinite(lane_p)
        and lane_p >= CarControllerParams.PARKING_V2_ENGAGED_LANE_PROB
        and CarControllerParams.PARKING_V2_ENGAGED_MIN_MS <= v_ego_safe <= CarControllerParams.PARKING_V2_EXIT_MS
        and _wheel_on_req):
      self.parking_engaged_frames += 1
    else:
      self.parking_engaged_frames = 0
    if self.parking_engaged_frames >= eng_n:
      self.parking_engaged_frames = 0
      self.parking_road_frames = PARKING_RELEASE_FRAMES      # released below through the marked-road path
    # Phase 116: a road latch whose wheel has been quiet for a long time is released by a straight road-speed drive
    stale_n = CarControllerParams.PARKING_V2_STALE_FRAMES
    if abs(steer_angle_safe) >= CarControllerParams.PARKING_V2_STALE_QUIET_DEG:
      self.parking_quiet_frames = 0
    else:
      self.parking_quiet_frames = min(self.parking_quiet_frames + 1, 10**9)
    if (park_v2 and stale_n > 0 and self.parking_mode_active and self.parking_road_armed
        and v_ego_safe >= CarControllerParams.PARKING_V2_STALE_MIN_MS
        and _wheel_on_req):
      self.parking_stale_frames += 1
    else:
      self.parking_stale_frames = 0
    if (stale_n > 0 and self.parking_stale_frames >= stale_n
        and self.parking_quiet_frames >= CarControllerParams.PARKING_V2_STALE_QUIET_FRAMES):
      self.parking_stale_frames = 0
      self.parking_road_frames = PARKING_RELEASE_FRAMES      # released below through the marked-road path
    road_need = PARKING_RELEASE_FRAMES
    if self.parking_engage_window > 0:
      road_need = min(road_need, CarControllerParams.PARKING_V2_ENGAGE_ROAD_FRAMES)   # Phase 101b
    if PARKING_RELEASE_FRAMES > 0 and self.parking_road_frames >= road_need:
      self.road_context = True        # Phase 73a: the marked-road release counts as well
      self.parking_mode_active = False
      self.parking_signature_seen = False
      self.parking_gps_sig = False
      # parking_low_speed_frames is kept: a tight turn / R / P / door right after the release re-arms at once
      self.parking_road_frames = 0
      # the creep window that may have armed this latch must not re-arm it on the next frame
      self.creep_frames = 0
      self.creep_min = float('inf')
      self.creep_sum = 0.0
      self.parking_creep_holdoff = PARKING_RELEASE_CREEP_HOLDOFF_FRAMES

    # CCNC angle-control: reference sp_smooth_angle EMA, then BASELINE_VM
    # double-limited apply_steer_angle_limits_vm. Mirrors the sunnypilot
    # reference flow.
    if ccnc_lka_alt:
      # Phase 6F2-A pre-frame anchor: the post-frame clamp later in this
      # method sets self.apply_angle_last := wheel AFTER the current frame's
      # apply_angle is already computed below at apply_steer_angle_limits_vm
      # using the stale (op_curv-tracking) apply_angle_last. On heavy-override
      # transition frames the TX'd apply therefore lags wheel by up to one
      # episode of VM drift. ccnc-drivelog 8-route sim on the Phase 6f-2
      # build measured heavy-override |apply - wheel| p95 = 27.0° (target
      # ≪ 5°). Anchoring here ensures the current frame's VM step starts
      # from the wheel, collapsing transition-frame mismatch. The later
      # post-frame clamp still runs, covering the angle_passive_active
      # case which is updated mid-method.
      # Phase 75d: the controller's first frame - the request and the wire reference start at the wheel, not at 0 deg
      # (they were anchored only by a frame with lateral off), and the engage taper starts
      if self.first_ctrl_frame and solo and CarControllerParams.FIRST_FRAME_ANCHOR:
        self.apply_angle_last = float(_clip(steer_angle_safe,
                                              -self.params.ANGLE_LIMITS.STEER_ANGLE_MAX,
                                               self.params.ANGLE_LIMITS.STEER_ANGLE_MAX))
        self.tx_angle_last = meas_angle_for_panda
        self.frames_since_apply_anchor = 0; self.taper_driver = False
      self.first_ctrl_frame = False
      if heavy_grip_anchor:
        self.apply_angle_last = float(_clip(steer_angle_safe,
                                              -self.params.ANGLE_LIMITS.STEER_ANGLE_MAX,
                                               self.params.ANGLE_LIMITS.STEER_ANGLE_MAX))
        self.frames_since_apply_anchor = 0; self.taper_driver = True
      elif (self.reanchor_arm >= CarControllerParams.REANCHOR_ARM_FRAMES
            and self.anchor_recent_frames > 0
            and self.reanchor_ready
            and driver_tq < CarControllerParams.REANCHOR_FIRE_NM
            # Phase 30: only at the release EDGE (torque above the fire level
            # within the last 0.2 s). Without this, a cleanly released op
            # re-approaching the plan builds its OWN 2° of progress and the
            # dump yanked it back to the wheel once per release — the fire
            # exists for divergence stored DURING the grip, which by
            # definition is present at the instant torque collapses.
            and self.frames_since_drv_release <= CarControllerParams.REANCHOR_EDGE_FRAMES
            and abs(self.apply_angle_last - steer_angle_safe) > CarControllerParams.REANCHOR_MIN_DIV_DEG):
        # Phase 28 release re-anchor (see values.py): the driver just let go
        # after an override episode that included a real anchor-grade grip
        # (anchor_recent), and apply carries a stored divergence — dump it
        # to the wheel so ACIGain recovery cannot slam the wheel toward a
        # stale command (0x41 seg17: -0.3° -> +8.8° at 86 km/h). op then
        # re-approaches the plan VM-rate-limited. The fire consumes the
        # re-arm edge (G2) but keeps the episode memory (F1: a disarm left
        # the memory dead at the field event's actual t=3.01 release).
        self.apply_angle_last = float(_clip(steer_angle_safe,
                                              -self.params.ANGLE_LIMITS.STEER_ANGLE_MAX,
                                               self.params.ANGLE_LIMITS.STEER_ANGLE_MAX))
        self.frames_since_apply_anchor = 0; self.taper_driver = False
        self.reanchor_ready = False
      # Phase 30: the Phase 29/29b divergence leash that followed this
      # one-shot was REMOVED. It clamped apply to wheel±2° for 2 s after an
      # anchor episode to stop slow-ease tail re-divergence — but torque
      # cannot distinguish a lightly-resting hand from a fully-released one
      # (hands-off driver_tq p50 40.6 / p75 111), so it equally pinned apply
      # to a FREE, caster-unwinding wheel and abandoned the plan: corpus
      # audit found 36 urgent-regrab windows in the pinned state across 13
      # routes, including a field lane-departure at the Namsan-3 tunnel
      # approach (0x47 seg15: wheel unwound +21°->+8° with apply pinned to
      # it while the plan sat 25-30° away). The class it guarded (rigid
      # slow-ease slam) was model-only, never field-observed, and remains
      # covered by the one-shot dump above (release-instant divergence = 0)
      # plus the post-grip recovery taper (authority restored gently) plus
      # the VM rate limits (the designed comfort bound for the approach).
      # Neither torque-gated variant could fix it (silence-timeout: 50%
      # coverage, arm-budget: 53% — both defeated by hands-off torque noise
      # re-arming the state). Handover latency is the safety-dominant side.
      desired_angle = float(_clip(op_curv_safe, -self.params.ANGLE_LIMITS.STEER_ANGLE_MAX,
                                                   self.params.ANGLE_LIMITS.STEER_ANGLE_MAX))

      # Phase 12b (P2): backlash/hysteresis band on the desired angle. The output
      # follows any move larger than the band with zero lag; micro-reversals
      # inside +/-CMD_HYSTERESIS_DEG (model replan churn, 6.5-7.7 direction
      # flips/10s on 0x10-0x28) are absorbed instead of being sent to the MDPS.
      # When inactive, track the raw desired so engagement starts band-centered.
      # Phase 32: speed-scheduled — the flat 0.15° band is ~3% of the
      # measured low-speed plan churn (0.5° RMS at 0.8-2.5 Hz), so nearly
      # all of it reached TX. 0.5° below 25 km/h absorbs the churn at the
      # SOURCE (complementing the ceiling cut, which reduces transmission);
      # tapers to the legacy 0.15 by 43 km/h so curve tracking above town
      # speed is untouched.
      hyst = float(_interp(v_ego_safe, CarControllerParams.CMD_HYSTERESIS_SPEEDS_MS,
                             CarControllerParams.CMD_HYSTERESIS_V))
      # Phase 100: the plan-window action is bypassed while pressed (drive_helpers), so the replan noise is back;
      # keep the pre-100 high-speed band (0.15) then.
      if bool(CS.out.steeringPressed):
        hyst = max(hyst, CarControllerParams.CMD_HYSTERESIS_DEG)
      if CC.latActive and hyst > 0.0:
        _hyst_prev = self.cmd_hyst
        self.cmd_hyst = float(_clip(self.cmd_hyst, desired_angle - hyst, desired_angle + hyst))
        desired_angle = self.cmd_hyst
        # Phase 162 (values.py CMD_CATCHUP): the trend of the band output, for the bus step after the whole chain. The
        # band state and the request stay exactly as they are (the lead is never added here).
        if CarControllerParams.CMD_CATCHUP and self.p145_kind is None:
          self._cmd_catchup(self.cmd_hyst - _hyst_prev, hyst, v_ego_safe, abs(steer_torque_safe),
                            bool(CS.out.steeringPressed) or self.driver_pressed)
      else:
        self.cmd_hyst = desired_angle
        if CarControllerParams.CMD_CATCHUP and self.p145_kind is None:
          self.cmd_lead, self.cmd_trend_w = 0.0, 0.0
          self.cmd_trend_dir, self.cmd_trend_deg, self.cmd_trend_frames = 0, 0.0, 0

      fr_target = desired_angle   # Phase 104: the lead chases the request (own smoothing, no hand-gap cap: nobody holds it)
      if abs(v_ego_safe) < CarControllerParams.SMOOTHING_ANGLE_MAX_VEGO:
        desired_angle = sp_smooth_angle(v_ego_safe, desired_angle, self.apply_angle_last)

      # Phase 89: the removed request stages (curve trim, stall kick, entry boost, exit lead) each added 0.0 here, which
      # turned a -0.0 request into +0.0; kept so the request and what is logged of it stay bit-identical.
      desired_angle += 0.0
      # Phase 58: hand-on gap cap — a resting hand cannot release more than HAND_GAP_CAP_DEG of stored gap at once.
      desired_angle = self._hand_gap_cap(desired_angle, steer_angle_safe, v_ego_safe, driver_tq, bool(CC.latActive))
      # Phase 72c: the factory LFA is active or releasing -> the ADAS controller does not relay us; stay with the wheel
      # so nothing stored is released as a step when it switches over.
      # Phase 75g: around the MDPS's own angle (the frame it regulates in); when a binding band ends the engage taper
      # is restarted once - never while it binds, the request must keep up with the wheel there
      _band_on = bool(solo and CC.latActive and lfa_state in (2, 3) and CarControllerParams.GW_FOLLOW_BAND_DEG > 0.0)
      if _band_on:
        _band = CarControllerParams.GW_FOLLOW_BAND_DEG
        _ref = meas_angle_for_panda if CarControllerParams.GW_FOLLOW_MDPS_REF else steer_angle_safe
        _bound = float(_clip(desired_angle, _ref - _band, _ref + _band))
        self.gw_follow = _bound != desired_angle
        desired_angle = _bound
      elif (self.gw_band_prev and self.gw_bound_prev and solo and CC.latActive
            and CarControllerParams.GW_FOLLOW_EXIT_TAPER):
        self.frames_since_apply_anchor = 0; self.taper_driver = False
      self.gw_band_prev = _band_on
      self.gw_bound_prev = self.gw_follow

      # Phase 9 (yield-by-authority): op keeps its own clean commanded angle — the
      # driver yield is done entirely on the ACIGain authority axis below, so the
      # measured wheel's 2-8 Hz never enters the command. (The earlier command-side
      # grip-blend, Phase 5a/8b, was removed: it false-fired on the column-torque
      # offset and was the sole input->TX 2-8 Hz amplifier.)
      apply_angle = apply_steer_angle_limits_vm(
        desired_angle, self.apply_angle_last, v_ego_safe,
        steer_angle_safe, CC.latActive, self.params, self.VM,
      )
      if apply_angle is not None and self.CP.carFingerprint != ANGLE_SAFETY_BASELINE_MODEL:
        apply_angle = apply_steer_angle_limits_vm(
          apply_angle, self.apply_angle_last, v_ego_safe,
          steer_angle_safe, CC.latActive, self.params, self.BASELINE_VM,
        )

      if apply_angle is None:
        # VM rate limiter rejected the command (lateral accel limit violated
        # while rate limit can't pull back fast enough). Hold the previous
        # compliant angle (apply_angle_last unchanged) and count frames; after VM_REJECT_FORCE_PASSIVE_FRAMES the
        # wire goes passive and the user sees PR_VM_REJECT (lateralPausedReason 8, Phase 75o/119). The alert_vm_limit_*
        # counters that were read nowhere (Phase 138, audit cc2-5) are gone since Phase 165.
        self.vm_reject_consecutive_frames += 1
      else:
        self.vm_reject_consecutive_frames = 0
        # Phase 10a: extra low-speed angle-rate taper to kill the felt "grab" on
        # override-recovery at <30 km/h (see values.py). The VM limiter already
        # ran; this only tightens the per-frame step further at low speed.
        rate_cap = float(_interp(v_ego_safe,
                                   CarControllerParams.MAX_ANGLE_RATE_LOWSPEED_BP,
                                   CarControllerParams.MAX_ANGLE_RATE_LOWSPEED_V))
        apply_angle = float(_clip(apply_angle, self.apply_angle_last - rate_cap,
                                                 self.apply_angle_last + rate_cap))
        # Phase 37a: inside the recovery window after an anchor (the command
        # chasing the plan from wherever the wheel was left), bound the
        # command's lateral jerk below the panda limit at highway speed so
        # the correction is spread over a longer time (see values.py
        # RECOVERY_JERK_CAP_*). Planned driving never reaches these rates.
        if self.frames_since_apply_anchor <= CarControllerParams.RECOVERY_JERK_CAP_FRAMES:
          _vk = v_ego_safe * CV.MS_TO_KPH
          _jn = float(_interp(_vk, CarControllerParams.RECOVERY_JERK_CAP_SPEEDS_KPH, CarControllerParams.RECOVERY_JERK_CAP_V))
          _jr = float(_interp(_vk, CarControllerParams.RECOVERY_JERK_CAP_SPEEDS_KPH, CarControllerParams.RECOVERY_JERK_CAP_RAIN_V))
          _j = _jn + self._rain_w_int() * (_jr - _jn)   # Phase 151: dry table with RAIN_POSTFILTER
          if _j < self.params.ANGLE_LIMITS.MAX_LATERAL_JERK - 1e-6:
            _vs = max(v_ego_safe, 1.0)
            # same conversion as the VM limiter; take the tighter of the two
            # vehicle models so the taper is delivered in full (the baseline
            # safety VM is the binding one by ~10%)
            _cap = min(math.degrees(self.VM.get_steer_from_curvature(_j / (_vs ** 2), _vs, 0)),
                       math.degrees(self.BASELINE_VM.get_steer_from_curvature(_j / (_vs ** 2), _vs, 0))) * DT_CTRL
            apply_angle = float(_clip(apply_angle, self.apply_angle_last - _cap,
                                                     self.apply_angle_last + _cap))
        # Phase 73b: engage taper - right after the request was anchored to the wheel (a passive state just ended) its
        # rate is capped, so the MDPS - which now follows at once - does not jump to the command
        if solo and self.frames_since_apply_anchor < CarControllerParams.ENGAGE_TAPER_FRAMES:
          _tr = list(CarControllerParams.ENGAGE_TAPER_RATE_DPS)
          if self.taper_driver:      # Phase 77
            _tr[0] = max(_tr[0], min(CarControllerParams.ENGAGE_TAPER_DRIVER_START_DPS, _tr[1]))
          _er = float(_interp(self.frames_since_apply_anchor, [0, CarControllerParams.ENGAGE_TAPER_FRAMES], _tr)) * DT_CTRL
          apply_angle = float(_clip(apply_angle, self.apply_angle_last - _er, self.apply_angle_last + _er))
          self.engage_tail = True
          if apply_angle in (self.apply_angle_last - _er, self.apply_angle_last + _er):
            _lg_taper = HB_TAPER   # (the request stands on the taper's bound)
        elif self.engage_tail:
          # Phase 92: tail of the engage taper - with the request still behind when the 1.5 s end, the cap does not end
          # in one frame (30 deg/s -> none): it keeps rising until the request has caught up once (the cap no longer
          # binds), then it is gone until the next anchor. Not inside the factory-LFA follow band: the request must
          # keep up with the wheel there (Phase 75g). It ends for good on a debounced steeringPressed (a pressing hand
          # meets exactly the rate it would without the tail) and on the first step toward straight on the same side
          # (it only slows a wind-in; an unwind, and whatever follows it, keeps the rate it would have without the tail).
          _tn = self.frames_since_apply_anchor - CarControllerParams.ENGAGE_TAPER_FRAMES
          _er = float(_interp(_tn, [0, max(CarControllerParams.ENGAGE_TAPER_TAIL_FRAMES, 1)],
                                [CarControllerParams.ENGAGE_TAPER_RATE_DPS[1], CarControllerParams.ENGAGE_TAPER_TAIL_END_DPS])) * DT_CTRL
          _unwind = apply_angle * self.apply_angle_last >= 0.0 and abs(apply_angle) < abs(self.apply_angle_last)
          self.engage_tail = bool(solo and not _band_on and not CS.out.steeringPressed and not _unwind
                                  and _tn < CarControllerParams.ENGAGE_TAPER_TAIL_FRAMES
                                  and abs(apply_angle - self.apply_angle_last) > _er)
          if self.engage_tail:
            apply_angle = float(_clip(apply_angle, self.apply_angle_last - _er, self.apply_angle_last + _er))
            _lg_taper = HB_TAPER_TAIL
        self.apply_angle_last = apply_angle

      if not CC.latActive:
        self.apply_angle_last = float(_clip(steer_angle_safe,
                                              -self.params.ANGLE_LIMITS.STEER_ANGLE_MAX,
                                               self.params.ANGLE_LIMITS.STEER_ANGLE_MAX))
        self.frames_since_apply_anchor = 0; self.taper_driver = False

    # MADS-driven LKA_ICON for the LKAS_ALT message:
    # MADS enabled → green icon (2), ACC main available → off-but-visible (0),
    # otherwise None → mirror camera value.
    mads_enabled = bool(getattr(self._cc_sp, 'mads', None) and self._cc_sp.mads.enabled)
    if ccnc_lka_alt:
      if mads_enabled:
        mads_lka_icon = 2
      elif CS.out.cruiseState.available:
        mads_lka_icon = 0
      else:
        mads_lka_icon = None
    else:
      mads_lka_icon = None

    # LFA button pulse (LFA_BUTTON=1 for LFA_SYNC_PULSE_FRAMES toggles the factory LFA once).
    if solo:
      # Phase 72a: no pulse on MADS edges - the factory LFA is held off by its own state (see _lfa_hold_off)
      # Phase 75f: short confirm for a while after cruise was engaged (the car's own switch-on follows that edge), not
      # in the controller's first frames
      _cruise_on = bool(CS.out.cruiseState.enabled)
      if self.cruise_enabled_prev is False and _cruise_on:
        self.lfa_fast_left = CarControllerParams.LFA_HOLD_OFF_FAST_WINDOW_FRAMES
      elif self.lfa_fast_left > 0:
        self.lfa_fast_left -= 1
      self.cruise_enabled_prev = _cruise_on
      lfa_sync_pulse = self._lfa_hold_off(lfa_state, self.lfa_fast_left > 0
                                          and self.frame >= CarControllerParams.LFA_HOLD_OFF_FAST_GUARD_FRAMES)
    else:
      lfa_sync_pulse = False

    if ccnc_lka_alt:
      # Reverse gear latch — used by the LKAS_ALT active gate so op stays
      # passive across a reverse-gear maneuver and through the subsequent
      # forward crawl, unless the driver shifts to a clear forward gear or
      # crosses 10 km/h. Existing safety behaviour, unrelated to vtau.
      gear = CS.out.gearShifter
      if gear == structs.CarState.GearShifter.reverse:
        self.was_in_reverse = True
      elif gear in (structs.CarState.GearShifter.drive,
                    structs.CarState.GearShifter.sport,
                    structs.CarState.GearShifter.eco,
                    structs.CarState.GearShifter.manumatic,
                    structs.CarState.GearShifter.low,
                    structs.CarState.GearShifter.brake):
        self.was_in_reverse = False
      elif self.was_in_reverse and CS.out.vEgo > 10 * CV.KPH_TO_MS:
        self.was_in_reverse = False

    # Effective lat_active for the LKAS_ALT packer. Gates camera-side
    # faults (cam_stale held >= 30 frames, ~0.55 s after the last COUNTER change, or FAULT_LFA; surfaced as
    # PR_CAM_STALE / PR_LFA_FAULT, no card.py alert reads these counters) so we never emit ACTIVE=2 with
    # stale/faulted input (Phase 138, audit cc1-3/cc2-5).
    cam_stale_tripped = bool(self.alert_cam_stale_frames >= 30)
    fault_lfa_bool = bool(getattr(CS, 'fault_lfa', 0))
    # Phase 5e: force STEER_REQ=0 to MDPS after a brief sustained VM
    # rejection so panda receives an explicit "do not steer" rather than
    # a frozen angle held with the active flag.
    vm_reject_persistent = self.vm_reject_consecutive_frames >= VM_REJECT_FORCE_PASSIVE_FRAMES
    # Phase 6d: update the angle-aware passive latch before computing
    # effective_lat_active. Entry needs both the wheel-angle and
    # torque thresholds; exit only the torque threshold so a driver
    # who has lifted their hands releases the wheel back to op
    # irrespective of the current wheel position. The 30-60 Nm grip
    # band holds the previous latch value — implicit hysteresis
    # without a separate frame counter. The latch is also cleared
    # whenever lat_active is False so a re-engage starts clean.
    # Phase 6e-1 adds a 5-frame (50 ms) minimum on entry: a road bump
    # or sensor blip can momentarily satisfy both thresholds, but
    # the exit-only-on-torque rule would then hold STEER_REQ=0 across
    # the driver's entire reactive-grip window even though no genuine
    # driver-active turn occurred. The counter mirrors the Phase 5e
    # vm_reject_consecutive_frames pattern.
    # Phase 14-1: offset-proof redesign. The v1-era thresholds (enter 30/60 Nm,
    # exit <30 Nm) all sit inside the +90..180 Nm column-torque offset band —
    # with Phase 11 opening latActive below 20 km/h this latch became the main
    # residual shake source on 0x2e-0x2f: exit <30 Nm is near-impossible while
    # moving (hands-off |tq| p10=24), locking gentle low-speed stretches 69%
    # passive, while the 30 Nm entry boundary + offset-dominated sign test
    # flapped plan<->wheel around the low-torque tail. Redesign to the 13a
    # standard: entry A keys on debounced steeringPressed, entry B (opposing
    # push) needs 260 Nm sustained 0.3 s so the sign is the driver's, and exit
    # is a sustained let-go (!pressed & <260 Nm for 0.5 s).
    if not bool(CC.latActive):
      self.angle_passive_active = False
      self.angle_passive_enter_frames = 0
      self.intent_disagree_frames = 0
      self.angle_passive_release_frames = 0
    elif self.angle_passive_active:
      # Phase 26/26b: exit runs with op passive, where hold_comp is gated to
      # 0 (driver_tq == raw) — the raw-domain 260 threshold is kept, so exit
      # semantics stay bit-identical to the validated 14-1 design.
      if (not self.driver_pressed) and \
         driver_tq < CarControllerParams.ANGLE_PASSIVE_EXIT_TORQUE_NM:
        self.angle_passive_release_frames += 1
      else:
        self.angle_passive_release_frames = 0
      if self.angle_passive_release_frames >= CarControllerParams.ANGLE_PASSIVE_EXIT_FRAMES:
        self.angle_passive_active = False
        self.angle_passive_enter_frames = 0
        self.intent_disagree_frames = 0
        self.angle_passive_release_frames = 0
    else:
      # Phase 6f-3 OR-arm, 14-1 hardened: the driver pushes >= 260 Nm
      # (clears the offset — the old 30 Nm test made the sign a coin flip)
      # opposite op's apply_angle_last (>= 5° off the wheel) at <= 30 km/h,
      # sustained 0.3 s.
      # Phase 26: magnitude test moves to driver_tq (raw 260 -> 160 driver-
      # domain); the SIGN stays on the raw reading — driver_tq is unsigned,
      # and when it is positive the excess beyond the hold estimate carries
      # the raw signal's sign. The opposing-sign test already protects this
      # arm structurally (op's own hold torque always points toward its own
      # tracking error, never against it). Comp-off note: this arm also
      # evaluates in passive frames (threshold then raw 160) — in parking /
      # passthrough the |apply - wheel| >= 5° gate is structurally unmeetable
      # (apply is wheel-clamped every frame); in fault/reverse passivity a
      # fire is a no-op (op already passive) and clears on the raw <260
      # let-go like any angle-passive episode.
      low_intent_disagree = (
        v_ego_safe <= CarControllerParams.INTENT_DISAGREE_VEGO_MS
        and driver_tq >= CarControllerParams.INTENT_DISAGREE_TQ_MIN_NM
        and abs(self.apply_angle_last - steer_angle_safe) >= CarControllerParams.INTENT_DISAGREE_DELTA_DEG
        and (_sign(steer_torque_safe)
             * _sign(self.apply_angle_last - steer_angle_safe)) < 0
      )
      self.intent_disagree_frames = self.intent_disagree_frames + 1 if low_intent_disagree else 0
      # Phase 26: driver_pressed replaces the raw EPS flag — a >= 40° curve at
      # speed generates enough hold torque to trip raw pressed hands-off
      # (geo-entry self-fire: 202 candidate episodes on 0x36-0x3d), which
      # would drop op passive mid-curve with nobody holding the wheel.
      geo_enter = (abs(steer_angle_safe) >= CarControllerParams.ANGLE_PASSIVE_ENTER_WHEEL_DEG
                   and self.driver_pressed)
      self.angle_passive_enter_frames = min(self.angle_passive_enter_frames + 1,
                                            CarControllerParams.ANGLE_PASSIVE_MIN_ENTER_FRAMES) if geo_enter else 0
      if (self.angle_passive_enter_frames >= CarControllerParams.ANGLE_PASSIVE_MIN_ENTER_FRAMES
          or self.intent_disagree_frames >= CarControllerParams.INTENT_DISAGREE_SUSTAIN_FRAMES):
        self.angle_passive_active = True
        self.angle_passive_release_frames = 0
    # Phase 121 (c6 22:30:36 / 22:32:26, c8 01:45:54; values.py ANGLE_PASSIVE_EARLY_*): the latch holds op passive for
    # >= 0.5 s after a clean let-go, so the wheel free-unwound in the corner and Phase 104 / 108 could not act. While the
    # latch is held, at >= ANGLE_PASSIVE_EARLY_MIN_KPH, after the Phase 104 let-go frames (fr_clean for
    # FAST_RETURN_FRAMES: no EPS flag, no driver_pressed, no blinker, raw < FAST_RETURN_NM or falling) its passivity is
    # lifted when the wheel unwinds AWAY from op's request (moved >= ANGLE_PASSIVE_EARLY_AWAY_DEG from where the hand
    # left it, away from the request) or the hand left it on op's request (Phase 108 band, a real corner). The latch and
    # its 50-frame exit run on unchanged underneath: any frame that is not a let-go puts op passive again in that frame
    # (the HEAD state), so the gain only rises in let-go frames. Unwinding toward the request (self-centring), low speed
    # (junction / parking turns) and every other case keep the 50-frame exit. Kill: ANGLE_PASSIVE_EARLY = False.
    # (Phase 264: a blinker ends this early end as before, the lift below takes over in the same frame: the latch's own torque
    # count stays the build before's)
    if not fr_clean or self.lgl_keep:
      self.ap_wheel0 = steer_angle_safe
    _ap_kph = v_ego_safe * CV.MS_TO_KPH
    if (not (self.angle_passive_active and fr_clean) or _ap_kph < CarControllerParams.ANGLE_PASSIVE_EARLY_MIN_KPH
        or self.vm_reject_consecutive_frames > 0 or self.lgl_keep):
      self.ap_early_out = False     # (below the speed floor, or the request beyond the vehicle-model limit: Phase 5e)
    elif (not self.ap_early_out and CarControllerParams.ANGLE_PASSIVE_EARLY and solo and ccnc_lka_alt
          and self.fr_quiet >= CarControllerParams.FAST_RETURN_FRAMES and fr_target is not None
          and (not CarControllerParams.LETGO_LIFT or self.p145_kind is not None or self.lgl_plain >= CarControllerParams.FAST_RETURN_FRAMES)
          and math.isfinite(steer_angle_safe)):
      _band = float(_interp(_ap_kph, CarControllerParams.MATCH_HANDOVER_SPEEDS_KPH,
                            CarControllerParams.MATCH_HANDOVER_DEG_V))
      _toward = fr_target - self.ap_wheel0          # from where the hand left the wheel toward op's request
      _moved = steer_angle_safe - self.ap_wheel0
      # (not when the hand held the wheel far from the request: the driver steered another path, e.g. kept straight
      # through a turn op planned - b6 860.9 s 9 vs 51 deg, c3 19:09:44 -6 vs -40 deg)
      _away = (_band < abs(_toward) <= CarControllerParams.ANGLE_PASSIVE_EARLY_AWAY_MAX_DEG
               and _moved * math.copysign(1.0, _toward) <= -CarControllerParams.ANGLE_PASSIVE_EARLY_AWAY_DEG)
      _match = (abs(fr_target) >= CarControllerParams.MATCH_HANDOVER_MIN_DEG and abs(_toward) <= _band
                and abs(fr_target - steer_angle_safe) <= 2.0 * _band)
      if _away or _match:
        self.ap_early_out = True
        self.ap_after_armed = True
    # Phase 264: the lift for a let-go beside the request (both latches; it may clear in_passthrough)
    if CarControllerParams.LETGO_LIFT and solo and ccnc_lka_alt and self.p145_kind is None:
      self.lgl_calm = 0 if _hand_strict else min(self.lgl_calm + 1, 10**6)
      if self._letgo_lift(CC, fr_clean, fr_grip, _tqa, blinker_on or op_lc_active, _ap_kph, fr_target, steer_angle_safe,
                          scen_raw):
        in_passthrough = False
      _req264 = fr_target
    # aftermath: the latch ended after an early end -> the window (the state may differ from HEAD's for a while)
    if not bool(CC.latActive):
      # (Phase 264: a lift before the drop keeps the window: the build before may come back with less gain, Phase 145)
      self.ap_after_left = CarControllerParams.LETGO_LIFT_AFTER_FRAMES if self.lgl_win else 0
      self.ap_after_armed, self.ap_after_cap = False, None
    elif self.ap_after_armed and not self.angle_passive_active and not self.lgl_open:
      self.ap_after_armed = False
      self.ap_after_left = CarControllerParams.LETGO_LIFT_AFTER_FRAMES if self.lgl_win else CarControllerParams.ANGLE_PASSIVE_EARLY_AFTER_FRAMES
    elif self.ap_after_left > 0:
      # (Phase 264: the window of a lift ends 0.5 s after the last frame with a hand, a resting one too, or a blinker: until
      # then the build before may still be behind, in its gain or with a let-go lead that is used up here - and not while a
      # force limit still binds: its end would be a step)
      if not (self.lgl_win and self.ap_after_left == 1 and (self.lgl_plain < CarControllerParams.ANGLE_PASSIVE_EXIT_FRAMES
                                                            or self.lgl_force is not None)):
        self.ap_after_left -= 1
    ap_passive = self.angle_passive_active and not self.ap_early_out and not self.lgl_on
    # Phase 140 (audit cc2-1): the VM-reject passive (Phase 5e, PR_VM_REJECT) held apply_angle_last on the old large
    # angle, so the limiter rejected every frame and the passive never ended after a slow hands-off unwind. It anchors
    # to the wheel below; once the wheel is back inside the envelope op resumes through the 73b engage taper. Where that
    # anchor was the only one (HEAD would have stayed passive), hand frames carry gain 0 for as long as HEAD would still
    # be stuck (vmr_head_stuck, cleared only by a HEAD anchor or lat off) and for VM_REJECT_AFTER_FRAMES after HEAD's own
    # anchor / the passive's exit / the last hand frame, then the gain rises at the 37a cap (like Phase 121 / 124).
    # Kill: VM_REJECT_ANCHOR = False.
    _vmr_anchor = bool(CarControllerParams.VM_REJECT_ANCHOR and solo and ccnc_lka_alt and bool(CC.latActive)
                       and vm_reject_persistent)
    if not bool(CC.latActive) or not CarControllerParams.VM_REJECT_ANCHOR:
      self.vmr_after_armed, self.vmr_after_left, self.vmr_after_cap = False, 0, None
      self.vmr_head_stuck = False
    elif self.vmr_prev_persistent and not vm_reject_persistent:
      # the passive ended this frame: from the anchor of the last frame (the limiter ran from it)
      if self.vmr_after_armed and self.vmr_anchor_sole:
        self.vmr_after_left = CarControllerParams.VM_REJECT_AFTER_FRAMES
      self.vmr_after_armed = False
    elif self.vmr_after_left > 0:
      # a hand frame restarts the window: HEAD stays passive (gain 0) for as long as the stuck state lasts, so a hand that
      # stays on the wheel never gets more than that; the window ends VM_REJECT_AFTER_FRAMES after the last hand frame
      _vmr_hand = _hand_strict
      self.vmr_after_left = CarControllerParams.VM_REJECT_AFTER_FRAMES if _vmr_hand else self.vmr_after_left - 1
    self.vmr_prev_persistent = bool(vm_reject_persistent and bool(CC.latActive))
    # Phase 6e-2 + Phase 6f-1: clamp apply_angle_last to the actual
    # wheel position whenever either the angle-passive latch is
    # engaged OR the driver is in heavy-override territory
    # (override_factor >= 0.9, ≈ 200+ Nm grip — well above the B1
    # full-blend point). Both cases share the same root problem:
    # the B1 blend hook sets desired_angle = wheel, but VM rate
    # limiting starts from apply_angle_last which has already
    # advanced on a stale trajectory toward op_curv, so the
    # on-vehicle apply_angle takes many frames to catch up. Drivelog
    # 0000002[23] measured heavy-override frame mismatch p95 = 31° /
    # p99 = 95° / max = 122°, and 69.8% of all STEER_REQ=1
    # sign-mismatch frames (op opposite of wheel) sat in this
    # heavy-override population — predominantly lane-change cases
    # under blinker. Anchoring apply_angle_last to the wheel each
    # such frame turns the next-frame VM step into "wheel ± rate"
    # so apply tracks the wheel within 1-2 frames of the override
    # triggering. Stateless 1-line equivalent of the historical
    # snap_to_wheel state machine (per-frame condition, no latch).
    # When the driver naturally releases (override < 0.9), the
    # clamp lifts and the standard VM rate-limited transition
    # takes over.
    # parking_mode_active is included so apply_angle_last tracks the wheel
    # while op is held passive (CC.latActive may still be True), giving a
    # bump-free resume when the latch releases above 33 km/h.
    # in_passthrough (low-speed grip latch / 13a scenario gate) gets the same
    # treatment for the same reason: op is passive there with CC.latActive
    # still True, so without the anchor apply_angle_last keeps advancing on
    # the plan while the driver turns — the gate then re-engaged with a stale
    # angle tens of degrees off the wheel (sim measured a 40°+ first-frame
    # step at scenario-gate release). Anchored, resume starts at the wheel.
    _head_anchor = bool(ap_passive or heavy_grip_anchor or self.parking_mode_active or in_passthrough or self.lat_ungranted
                        or (solo and CarControllerParams.FAULT_PASSIVE_ANCHOR and ccnc_lka_alt
                            and (cam_stale_tripped or fault_lfa_bool)))
    self.vmr_anchor_sole = bool(_vmr_anchor and not _head_anchor)
    if self.vmr_anchor_sole:
      self.vmr_after_armed = True
      self.vmr_head_stuck = True    # HEAD kept its stale apply_angle_last here and stays stuck until it anchors itself
    elif self.vmr_head_stuck and _head_anchor:
      # HEAD would anchor here and resume through its own 73b taper from gain 0: the window covers that taper
      self.vmr_head_stuck = False
      self.vmr_after_left = CarControllerParams.VM_REJECT_AFTER_FRAMES
    if (ap_passive or heavy_grip_anchor or self.parking_mode_active
        or in_passthrough or self.lat_ungranted   # Phase 75e: waiting for the lateral grant
        # Phase 138 (audit cc2-2): camera-fault passives anchor too (resume through the 73b taper)
        or (solo and CarControllerParams.FAULT_PASSIVE_ANCHOR and ccnc_lka_alt and (cam_stale_tripped or fault_lfa_bool))
        or _vmr_anchor):   # Phase 140 (audit cc2-1)
      self.apply_angle_last = float(_clip(steer_angle_safe,
                                            -self.params.ANGLE_LIMITS.STEER_ANGLE_MAX,
                                             self.params.ANGLE_LIMITS.STEER_ANGLE_MAX))
      self.frames_since_apply_anchor = 0
      # Phase 77: held by the driver's hand only (not parking / low-speed gate / grant wait) -> the faster taper start
      self.taper_driver = bool((ap_passive or heavy_grip_anchor) and not self.parking_mode_active
                               and not in_passthrough and not self.lat_ungranted)
    if ccnc_lka_alt:
      # Phase 6d adds angle_passive_active to the false-reason chain
      # alongside vm_reject_persistent (Phase 5e). STEER_REQ=0 in this
      # state releases the MDPS active hold so the wheel can return on
      # the caster while the driver completes an active turn; ACIGain
      # naturally ramps to zero through the existing rate_dn curve in
      # compute_torque_reduction_gain.
      effective_lat_active = (bool(CC.latActive) and bool(apply_steer_req)
                              and not self.was_in_reverse and not in_passthrough
                              and not cam_stale_tripped and not fault_lfa_bool
                              and not vm_reject_persistent
                              and not ap_passive   # Phase 121: the latch minus its early end
                              and not self.parking_mode_active
                              and not self.lat_ungranted)   # Phase 75e
    else:
      effective_lat_active = bool(apply_steer_req)

    # Phase 27: surface the intentional-passive latches to the driver.
    # card.py mirrors this into carStateSP.lateralControlPaused and the UI
    # shows the MADS paused/override presentation while it is set — op looks
    # engaged on the cluster but is deliberately not tracking the plan here
    # (automation-surprise fix; parking-lot congestion exits measured up to
    # 398 s of silent passivity). Display ONLY: driving the MADS state
    # machine from these latches would drop CC.latActive, which resets the
    # latches themselves — an oscillation by construction. Fault paths
    # (cam_stale / LFA fault / reverse) are excluded: they carry their own
    # alerts. heavy_grip_anchor / blinker anchor are excluded: those are the
    # driver's own hands on the wheel, and flashing the icon during routine
    # overrides would train the driver to ignore it.
    # Phase 26b (review fix): vm_reject_persistent and was_in_reverse are
    # included after all — vm rejection has no alert below 8 m/s and the
    # post-reverse crawl has none at any speed, so both are silent passivity
    # in exactly the regime this flag exists for. cam_stale / LFA fault stay
    # excluded (they raise their own alerts).
    # Phase 75i: camera stale / LFA fault are shown as well (0.1 s in 16.65 h; their own alerts stay as they are)
    self.lat_passive_indicated = bool(CC.latActive) and ccnc_lka_alt and (
      self.parking_mode_active or in_passthrough or ap_passive
      or vm_reject_persistent or self.was_in_reverse
      or (solo and CarControllerParams.PASSIVE_INDICATE_CAM_FAULT and (cam_stale_tripped or fault_lfa_bool)))
    self.prev_eff_lat_active = bool(effective_lat_active)

    # ACIGain (reference 17-line compute_torque_reduction_gain).
    effective_aci_gain = None
    _ggf_yield = None   # Phase 319: the arguments of this frame's yield target
    grip_start_dry = None
    sf = 0   # Phase 46 telemetry (SF_*)
    self.hod_touch_exempt = False   # Phase 51: only the block below may set it (no stale flag without a cam msg)
    _k_req = math.tan(math.radians(op_curv_safe / max(self.CP.steerRatio, 1.0))) / max(self.CP.wheelbase, 1.0)   # the request as a curvature
    if ccnc_lka_alt and lkas_alt_cam_msg is not None:
      steering_error = self.apply_angle_last - steer_angle_safe
      # Phase 9: yield-by-authority reshapes the ACIGain torque curve to drop
      # harder on real grip (absorbing the removed command-blend) and suppresses
      # the error boost so MDPS does not fight the driver's divergence. Gated on
      # the DEBOUNCED steeringPressed flag (not the offset-corrupted torque/
      # override_factor): hands-off therefore stays bit-identical to legacy
      # (full authority + drift recovery), only real grip changes behaviour.
      # Phase 26: real_grip now keys on the hold-compensated driver_pressed —
      # the raw EPS flag self-triggered in hard curves (41% of pressed frames
      # at hold-model >= 300 Nm), silently flipping the yield curve to the
      # grip branch and suppressing the error boost exactly where sustained-
      # curve delivery needs it.
      real_grip = self.driver_pressed
      # Phase 22/31: driver_tq / hold_comp (compute_hold_torque model;
      # parked-car data proved the true sensor offset ~ 0) are now
      # computed once at the top of update() — Phase 26 — and shared with
      # every latch above.
      # Phase 23: the hands-off else-branch used to pass the LEGACY raw-domain
      # literals (350.0 / 0.19), silently overriding every hands-off band
      # change since Phase 21 (the function defaults were dead code on this
      # path) — sub-350 Nm firm grip therefore never got the softened yield.
      # Route through values.py constants in the Phase 22 driver-torque
      # domain, and speed-schedule the FLOORS down at highway speed: during
      # spirited driving the driver already grips past full-yield, so the
      # felt residual force IS the floor — relief goes exactly there while
      # city-speed floors (tracking authority) stay untouched.
      v_kph_aci = v_ego_safe * CV.MS_TO_KPH
      # Phase 266: only the selected pair enters gain_kw (Phase 35a has its own speed tables).
      if real_grip:
        grip_floor = float(_interp(v_kph_aci, CarControllerParams.ACIGAIN_GRIP_FLOOR35_SPEEDS_KPH,
                                   CarControllerParams.ACIGAIN_GRIP_FLOOR35_V))
        grip_full = float(_interp(v_kph_aci, CarControllerParams.ACIGAIN_GRIP_FULL35_SPEEDS_KPH,
                                  CarControllerParams.ACIGAIN_GRIP_FULL35_V))
      else:
        grip_floor = float(_interp(v_kph_aci, CarControllerParams.ACIGAIN_FLOOR_SPEEDS_KPH,
                                   CarControllerParams.ACIGAIN_HANDSOFF_FLOOR_V))
        grip_full = float(_interp(v_kph_aci, CarControllerParams.ACIGAIN_FULL_SPEEDS_KPH,
                                  CarControllerParams.ACIGAIN_HANDSOFF_FULL_V))
      # Phase 43b: driver hard acceleration -> lighter lane-keep authority (see values.py ACCEL_YIELD_*)
      a_ego_safe = float(CS.out.aEgo) if math.isfinite(float(CS.out.aEgo)) else 0.0
      accel_yield = (float(_interp(a_ego_safe, CarControllerParams.ACCEL_YIELD_A_V, CarControllerParams.ACCEL_YIELD_SCALE_V))
                     if (bool(CS.out.gasPressed) and v_kph_aci >= CarControllerParams.ACCEL_YIELD_MIN_KPH) else 1.0)
      # Phase 176: no 43b yield in a hands-off curve (values.py ACCEL_YIELD_CURVE_*): the keep test of this frame. ay_st0 =
      # the gain path's state before this frame, from which the kept path's own copy starts.
      ay_hand, ay_st0 = False, None
      if CarControllerParams.ACCEL_YIELD_CURVE_KEEP:
        _P = CarControllerParams
        _curve = (v_kph_aci >= _P.ACCEL_YIELD_CURVE_MIN_KPH and abs(_k_req) >= _P.ACCEL_YIELD_CURVE_K
                  and v_ego_safe * v_ego_safe * abs(_k_req) >= _P.ACCEL_YIELD_CURVE_ALAT)
        self.ay_curve_hold = _P.ACCEL_YIELD_CURVE_HOLD_FRAMES if _curve else max(self.ay_curve_hold - 1, 0)
        _bl = (blinker_on or bool(CC.leftBlinker) or bool(CC.rightBlinker)
               or bool(getattr(self._cc_sp, 'lateralLaneChangeActive', False)))
        self.ay_bl_age = 0 if _bl else min(self.ay_bl_age + 1, 10**6)
        self.ay_tq_run = self.ay_tq_run + 1 if _tqa >= _P.ACCEL_YIELD_CURVE_NM else 0
        ay_hand = _hand_strict or self.ay_tq_run >= _P.ACCEL_YIELD_CURVE_HAND_FRAMES
        self.ay_hand_age = 0 if ay_hand else min(self.ay_hand_age + 1, 10**6)
        self.ay_keep = (accel_yield < 1.0 and self.ay_curve_hold > 0 and self.ay_hand_age >= _P.ACCEL_YIELD_CURVE_QUIET_FRAMES
                        and self.ay_bl_age >= _P.ACCEL_YIELD_CURVE_BLINKER_FRAMES)
        if self.ay_keep or self.ay_sh is not None:
          ay_st0 = (self.aci_gain_last, self.aci_gain_ref, self.ant_sh_last, self.ant_sh_ref)
      # Verification round (35c): "recently pinned" alone cannot tell a fresh
      # chase from a stale command when an INVISIBLE touch (driver_tq below
      # the arm level) let the arm decay so the one-shot could not fire while
      # the wheel walked away (closed-loop probe: anchor -> 1.2 s invisible
      # touch -> release delivered 73 -> 78 deg/s with the pin alone). A
      # VM-step bound (v1) was inert there — the stale divergence IS apply
      # advancing at the VM rate against a still wheel, which the bound
      # admits. The discriminator that works is the arm itself: while
      # reanchor_arm >= ARM_FRAMES a stale divergence would have been (or
      # will be) dumped by the one-shot, so the chase is fresh; once the arm
      # has decayed we are in the invisible-touch window by definition. Arm
      # decays 1/frame from 100 -> the fast tail survives ~0.7 s after a
      # clean release, longer than the 0.48 s the Hannam recovery needs.
      anchored_recovery = (CarControllerParams.ANCHORED_RECOVERY_FRAMES > 0
                           and self.frames_since_apply_anchor <= CarControllerParams.ANCHORED_RECOVERY_FRAMES
                           and v_kph_aci >= CarControllerParams.ANCHORED_RECOVERY_SPEED_KPH
                           and self.reanchor_arm >= CarControllerParams.REANCHOR_ARM_FRAMES)
      # Phase 33: blindspot-gated large-correction softening. When op is
      # about to close a LARGE error (a swing that moves the car laterally
      # toward one side), and the BSM radar reports that side occupied
      # (debounced 1 s hold), recover at the tapered rate with the boost
      # off — the correction still happens (rate_up floor = reference
      # 0.004, full authority in ~2.4 s; VM limits bound the move) but
      # never as a snap toward an occupied lane. NOTE the gate keys on the
      # SWING DIRECTION only, not predicted lane incursion — a leftward
      # centering correction with a car in the left blindspot is softened
      # the same as a leftward swing into that lane (separating them needs
      # lane position, which this gate does not consume; cost is bounded:
      # slower, never refused). Sign chain review-verified: positive angle
      # = left; error = apply - wheel > 0 pulls the wheel LEFT. Cars
      # without BSM: flags always False -> inert. Error threshold carries
      # 3.0/2.0 hysteresis — review-measured, a gate chattering at the
      # knee realizes only ~13% of the softening (the ungated 10x rate
      # frames dominate the ratchet); engage-and-hold makes it effective.
      if self.blind_caution_on:
        err_gate = abs(steering_error) >= CarControllerParams.BLIND_CORR_ERR_RELEASE_DEG
      else:
        err_gate = abs(steering_error) >= CarControllerParams.BLIND_CORR_ERR_DEG
      blind_caution = (err_gate
                       and ((self.blind_left_hold > 0) if steering_error > 0
                            else (self.blind_right_hold > 0)))
      self.blind_caution_on = blind_caution
      rate_up_cap_dry = float(_interp(v_kph_aci, CarControllerParams.ACIGAIN_RATE_UP_CAP_SPEEDS_KPH,
                                        CarControllerParams.ACIGAIN_RATE_UP_CAP_V))
      rate_up_cap_rain = float(_interp(v_kph_aci, CarControllerParams.ACIGAIN_RATE_UP_CAP_SPEEDS_KPH,
                                         CarControllerParams.ACIGAIN_RATE_UP_CAP_RAIN_V))
      # Phase 37c: yield-curve start by speed (resting hand keeps the assist at speed)
      grip_start_dry = float(_interp(v_kph_aci, CarControllerParams.ACIGAIN_GRIP_START_SPEEDS_KPH,
                                       CarControllerParams.ACIGAIN_GRIP_START_V))
      # Phase 39a: city-speed release recovery (see values.py CITY_RELEASE_*)
      city_release = (v_kph_aci <= CarControllerParams.CITY_RELEASE_SPEED_KPH
                      and driver_tq < CarControllerParams.CITY_RELEASE_HANDS_OFF_NM
                      and not real_grip)
      # Phase 51: a brief light touch (HOD-silencing) is not a grip — debounce the torque-only yield path (values.py)
      grip_start_eff = grip_start_dry + self._rain_w_int() * (CarControllerParams.ACIGAIN_GRIP_START_RAIN_NM - grip_start_dry)
      if driver_tq >= grip_start_eff:
        if self.hod_touch_frames == 0:   # touch onset: exempt only after a quiet refractory (review: no 2 Hz sawing ride)
          self.hod_touch_armed = self.hod_touch_clear_frames >= CarControllerParams.HOD_TOUCH_REFRACTORY_FRAMES
        self.hod_touch_frames += 1; self.hod_touch_clear_frames = 0
      else:
        self.hod_touch_frames = 0; self.hod_touch_clear_frames = min(self.hod_touch_clear_frames + 1, 10**6)
      self.hod_touch_exempt = (CarControllerParams.HOD_TOUCH_DEBOUNCE_FRAMES > 0 and self.hod_touch_armed
                               and 0 < self.hod_touch_frames <= CarControllerParams.HOD_TOUCH_DEBOUNCE_FRAMES
                               and not real_grip and not bool(CS.out.steeringPressed)
                               and driver_tq < CarControllerParams.HOD_TOUCH_MAX_NM)
      driver_tq_yield = 0.0 if self.hod_touch_exempt else driver_tq
      # Phase 29: the recovery/boost tapers apply only with grip evidence
      # (see compute_torque_reduction_gain) — hands-off drift recovery in
      # deficit curves keeps the legacy fast path. Evidence = a recent
      # pressed-anchor episode OR the armed episode memory: the arm term
      # covers the sub-anchor 150-300 Nm release class (sweep: 70°/s
      # delivery at 90 km/h with the anchor-only gate). The arm is NOT a
      # touch guarantee — review-measured, of hands-off arm>=30 frames
      # 49.2% follow a press within 3 s, 31.4% had none for 10+ s, the
      # rest is the F2 identifiability limit (a sustained sub-350 hold
      # and an under-compensated hands-off curve are indistinguishable in
      # torque) — accepted deliberately: the collateral is a sub-second
      # recovery lag on climbing gain only, vs a 70°/s wheel delivery.
      # Phase 33: tapered recovery whenever the pending swing points at an occupied adjacent lane
      _post_grip = (self.anchor_recent_frames > 0 or self.reanchor_arm >= CarControllerParams.REANCHOR_ARM_FRAMES or blind_caution)
      # Phase 107c: corner-ahead firm-up, hands-off only (values.py ANT_FIRM_*)
      _hand = (real_grip or bool(CS.out.steeringPressed) or driver_tq >= grip_start_eff
               or abs(steer_torque_safe) >= CarControllerParams.ANT_FIRM_RAW_NM)
      self.ant_quiet = 0 if _hand else min(self.ant_quiet + 1, 10**6)
      _ca = float(getattr(self._cc_sp, 'cornerAhead', 0.0) or 0.0)
      self.ant_firm = (min(_ca, 1.0) if (CarControllerParams.ANT_FIRM and solo and math.isfinite(_ca) and _ca > 0.0
                                         and effective_lat_active and not _hand and not _post_grip
                                         and self.ant_quiet >= CarControllerParams.ANT_FIRM_QUIET_FRAMES
                                         and not (self.fr_on or self.fr_hold or self.fr_after)
                                         and not (blinker_concession or bool(CS.out.leftBlinker) or bool(CS.out.rightBlinker))
                                         and v_kph_aci >= CarControllerParams.ANT_FIRM_MIN_KPH) else 0.0)
      gain_kw = dict(
        blinker_on=blinker_concession,               # Phase 37b: no ceiling drop toward BSM
        grip_full=grip_full,
        grip_floor=grip_floor,
        ceiling_scale=accel_yield,                   # Phase 43b
        curve_deg=self.curve_meas_lp,                # Phase 36
        # Phase 37a: speed-tapered rise cap, one step tighter in rain; 37c:
        # yield-curve start by speed, pinned back to the city value in rain
        rate_up_cap=(rate_up_cap_dry + self._rain_w_int() * (rate_up_cap_rain - rate_up_cap_dry)),   # (Phase 151: dry)
        grip_start=grip_start_eff,
        anchored_recovery=anchored_recovery,         # Phase 35b
        city_release=city_release,                   # Phase 39a
        lowspeed_raise=solo,                         # Phase 75h
        firm=self.ant_firm,                          # Phase 107c
        # Phase 28: boost held off only in the first ~0.25 s after an anchor
        # frame (the recovery transient) — G1 review: the full 2 s memory
        # suppressed 26.1% of hands-off drift-recovery frames, worse than
        # the rejected v1 arm gate (14.6%); the short window lands at ~7-9%.
        # Phase 33: also held off while a large correction points at an
        # occupied adjacent lane.
        suppress_error_boost=(real_grip or blind_caution or
                              self.anchor_recent_frames > (CarControllerParams.REANCHOR_RECENT_FRAMES -
                                                           CarControllerParams.BOOST_HOLDOFF_FRAMES)),
        post_grip=_post_grip,
      )
      _ggf_yield = (driver_tq, v_kph_aci, steering_error, gain_kw)
      # Phase 35a: fast descent only on grip evidence (see values.py GATE_NM)
      # Phase 43a: a debounced press gets the 42a table; the torque arm keeps the 35a schedule (resting-hand pumping)
      # Phase 44a: the EPS pressed flag (raw >= 350 Nm, 5-frame debounce) also counts as a press — a 350-400 Nm
      # lane-change push sits under the hold-compensated driver_pressed threshold and kept the slow descent
      if real_grip or (CarControllerParams.GRIP_FLOOR_EPS_PRESSED and bool(CS.out.steeringPressed)):
        rate_dn_floor = float(_interp(v_kph_aci, CarControllerParams.ACIGAIN_GRIP_RATE_DN_SPEEDS_KPH,
                                      CarControllerParams.ACIGAIN_GRIP_RATE_DN_FLOOR_V))
      elif driver_tq_yield >= CarControllerParams.ACIGAIN_GRIP_RATE_DN_GATE_NM:
        rate_dn_floor = float(_interp(v_kph_aci, CarControllerParams.ACIGAIN_GRIP_RATE_DN_SPEEDS_KPH,
                                      CarControllerParams.ACIGAIN_GRIP_RATE_DN_TQ_ARM_FLOOR_V))
      else:
        rate_dn_floor = 0.0
      press_fast = CarControllerParams.ACIGAIN_PRESS_RATE_DN > 0.0
      rate_dn_floor_pre = rate_dn_floor   # Phase 107c shadow: the floor before the Phase 97 press descent
      # Phase 98: raw column torque at the EPS-flag level for PRESS_RAW_FRAMES frames starts the Phase 97 descent early
      self.press_raw_cnt = self.press_raw_cnt + 1 if abs(steer_torque_safe) >= CarControllerParams.ACIGAIN_PRESS_RAW_NM else 0
      self.press_raw_early = (press_fast and CarControllerParams.ACIGAIN_PRESS_RAW_FRAMES > 0
                              and self.press_raw_cnt >= CarControllerParams.ACIGAIN_PRESS_RAW_FRAMES)
      prev_gain_ref = self.aci_gain_ref
      if press_fast:   # Phase 97: the reference path without the faster press descent (Phase 85 evidence only)
        self.aci_gain_ref = compute_torque_reduction_gain(driver_tq_yield, v_kph_aci, effective_lat_active, self.aci_gain_ref,
                                                          steering_error, rate_dn_floor=rate_dn_floor, **gain_kw)
        if bool(CS.out.steeringPressed) or self.press_raw_early:   # Phase 97 (+98 raw-torque start, values.py)
          rate_dn_floor = max(rate_dn_floor, CarControllerParams.ACIGAIN_PRESS_RATE_DN)
      # Reuse only a result calculated this frame from exactly the same inputs.
      if press_fast and self.aci_gain_last == prev_gain_ref and rate_dn_floor == rate_dn_floor_pre:
        effective_aci_gain = self.aci_gain_ref
      else:
        effective_aci_gain = compute_torque_reduction_gain(driver_tq_yield, v_kph_aci, effective_lat_active, self.aci_gain_last,
                                                           steering_error, rate_dn_floor=rate_dn_floor, **gain_kw)
      if press_fast and not bool(CS.out.steeringPressed) and not self.press_raw_early and effective_aci_gain < self.aci_gain_ref:
        # Phase 97 release: back to the reference at the unchanged rise cap, never above it, on the 0.004 gain grid
        # (floored, so the one-frame rise stays within the cap)
        effective_aci_gain = min(self.aci_gain_ref, max(effective_aci_gain, math.floor(
          (self.aci_gain_last + gain_kw['rate_up_cap']) / 0.004 + 1e-6) * 0.004))
      # Phase 75e: nobody receives this gain (factory LFA active / a run of rejected frames / lateral not granted):
      # keep the internal ramp at 0 as the wheel-outrun path does, so it restarts under the rate cap when relayed
      _unheard = bool(solo and CarControllerParams.ACI_HOLD_ZERO_UNRELAYED
                      and (lfa_state == 2 or self.lat_ungranted
                           or 0 < CarControllerParams.ACI_HOLD_ZERO_REJECT_FRAMES <= self.tx_rej_run
                           or (CarControllerParams.FAULT_PASSIVE_ANCHOR and (cam_stale_tripped or fault_lfa_bool))))  # Phase 138 (audit cc2-2)
      if _unheard:
        effective_aci_gain = 0.0
        self.aci_gain_ref = 0.0
      _add = float(getattr(self._cc_sp, 'cornerAheadAddDeg', 0.0) or 0.0) if CarControllerParams.ANT_GAIN_SHADOW else 0.0
      self.ant_rate_cap = gain_kw['rate_up_cap']
      self.ant_add_deg = _add if math.isfinite(_add) else 0.0
      # With no preview contribution and matching prior states, the no-preview path is identical.
      ant_active = CarControllerParams.ANT_FIRM or CarControllerParams.ANT_GAIN_SHADOW
      if (ant_active and self.ant_firm == 0.0 and self.ant_add_deg == 0.0
          and self.ant_sh_last == self.aci_gain_last and self.ant_sh_ref == prev_gain_ref):
        self.ant_sh_last = effective_aci_gain
        self.ant_sh_ref = self.aci_gain_ref if press_fast else effective_aci_gain
      elif ant_active:
        # Phase 107c / 107: the same gain path without the firm-up and without the anticipation add (its own Phase 97 reference and last value). Whenever the
        # firm-up is not in use (a hand, a blinker, ...) the gain is never above it - a raised gain does not carry over.
        kw0 = dict(gain_kw, firm=0.0)
        prev_sh_ref = self.ant_sh_ref
        if press_fast:
          self.ant_sh_ref = compute_torque_reduction_gain(driver_tq_yield, v_kph_aci, effective_lat_active, self.ant_sh_ref,
                                                          steering_error - self.ant_add_deg, rate_dn_floor=rate_dn_floor_pre, **kw0)
        # Phase 265: reuse only a result calculated this frame from exactly the same inputs (as the path above).
        if press_fast and self.ant_sh_last == prev_sh_ref and rate_dn_floor == rate_dn_floor_pre:
          sh = self.ant_sh_ref
        else:
          sh = compute_torque_reduction_gain(driver_tq_yield, v_kph_aci, effective_lat_active, self.ant_sh_last,
                                             steering_error - self.ant_add_deg, rate_dn_floor=rate_dn_floor, **kw0)
        if press_fast and not bool(CS.out.steeringPressed) and not self.press_raw_early and sh < self.ant_sh_ref:
          sh = min(self.ant_sh_ref, max(sh, math.floor((self.ant_sh_last + gain_kw['rate_up_cap']) / 0.004 + 1e-6) * 0.004))
        if _unheard:
          sh = 0.0
          self.ant_sh_ref = 0.0
        self.ant_sh_last = sh
        if not press_fast:
          self.ant_sh_ref = sh
        if self.ant_firm <= 0.0 and effective_aci_gain > sh:
          effective_aci_gain = sh
          self.aci_gain_ref = min(self.aci_gain_ref, self.ant_sh_ref)
      self.aci_gain_last = effective_aci_gain
      if not press_fast:
        self.aci_gain_ref = effective_aci_gain
      if ay_st0 is not None:
        # Phase 176: the gain path without the 43b scale (on a keep frame; the 43b scale again once the keep ends, so it
        # comes back down to this path at this path's own rates) on its own four scalars, from this path's state when it
        # starts. Never below this path's; dropped on a hand frame and once it equals this path again.
        if ay_hand:
          self.ay_sh = None
        else:
          _st = ay_st0 if self.ay_sh is None else tuple(max(a, b) for a, b in zip(self.ay_sh, ay_st0, strict=True))
          _st = _aci_gain_path_step(_st, dict(gain_kw, ceiling_scale=(1.0 if self.ay_keep else accel_yield)),
                                    driver_tq_yield, v_kph_aci, effective_lat_active, steering_error, rate_dn_floor_pre,
                                    rate_dn_floor, press_fast, not bool(CS.out.steeringPressed) and not self.press_raw_early,
                                    _unheard, ant_active, self.ant_firm, self.ant_add_deg)
          _now = (self.aci_gain_last, self.aci_gain_ref, self.ant_sh_last, self.ant_sh_ref)
          self.ay_sh = None if (not self.ay_keep and _st == _now) else _st
      if fr_clean and (self.fr_on or self.fr_episode or getattr(self, 'fr_free', None) is not None):   # (Phase 220: the last)
        # Phase 104: the level the normal ramp is heading for this frame (the target itself: from above, one full step)
        fr_ceiling = compute_torque_reduction_gain(driver_tq_yield, v_kph_aci, effective_lat_active, 2.0, steering_error,
                                                   rate_dn_floor=2.0, **dict(gain_kw, firm=0.0))
      if CarControllerParams.MATCH_HANDOVER and fr_clean and (self.mh_on or self.mh_armed):
        # Phase 108: the same level (the hands-off target, no firm-up)
        mh_target = fr_ceiling if fr_ceiling is not None else compute_torque_reduction_gain(
          driver_tq_yield, v_kph_aci, effective_lat_active, 2.0, steering_error, rate_dn_floor=2.0, **dict(gain_kw, firm=0.0))
        mh_req = fr_target
        mh_hold0 = _unheard
      fast_floor = real_grip or (CarControllerParams.GRIP_FLOOR_EPS_PRESSED and bool(CS.out.steeringPressed))
      for on, bit in ((real_grip, SF_DRIVER_PRESSED), (fast_floor, SF_FAST_FLOOR),
                      (not fast_floor and driver_tq_yield >= CarControllerParams.ACIGAIN_GRIP_RATE_DN_GATE_NM, SF_TQ_ARM_FLOOR),
                      (CarControllerParams.ACIGAIN_SHOVE_RATE_DN > 0 and driver_tq >= CarControllerParams.ACIGAIN_SHOVE_NM, SF_SHOVE),
                      (accel_yield < 1.0, SF_ACCEL_YIELD), (blind_caution, SF_BLIND_CAUTION), (city_release, SF_CITY_RELEASE),
                      (anchored_recovery, SF_ANCHORED_RECOVERY),
                      (real_grip or blind_caution or self.anchor_recent_frames > (CarControllerParams.REANCHOR_RECENT_FRAMES -
                                                                                CarControllerParams.BOOST_HOLDOFF_FRAMES), SF_BOOST_SUPPRESSED),
                      (_post_grip, SF_POST_GRIP)):
        if on:
          sf |= bit

    # Phase 38 wire governor (see values.py TX_GOVERNOR): what goes on the bus
    # never exceeds the panda's per-frame VM delta / max angle relative to the
    # last transmitted value; passive frames reset the reference to the
    # measured angle exactly as the panda resets desired_angle_last.
    # Phase 104: fast-return lead (values.py FAST_RETURN_*). Only on a clean let-go, actively steering, no blinker, no
    # factory-LFA band, no rejected echo; it never writes the normal state.
    fr_ok = (fr_clean and ccnc_lka_alt and effective_lat_active and bool(CC.latActive) and (not blinker_on or self.lgl_keep)
             and not self.gw_band_prev and not bool(getattr(CS, "tx_rejected", False))
             and fr_target is not None and fr_ceiling is not None and effective_aci_gain is not None)
    if not fr_ok:
      if self.fr_on:
        self.fr_after, self.fr_after_gain, self.fr_after_wire = True, 0.0, False
      self.fr_hold = self.fr_hold or self.fr_on
      self.fr_on = False
    elif (not self.fr_on and self.fr_quiet >= CarControllerParams.FAST_RETURN_FRAMES
          and ((self.fr_episode and abs(fr_target - self.apply_angle_last) > 0.5)
               # Phase 220: ... or the restarts are used up, the bus angle is held and the request is far ahead of it
               or (getattr(self, 'fr_free', None) is not None and self.fr_hold
                   and abs(fr_target - self.tx_angle_last) >= CarControllerParams.FAST_RETURN_RESTART_FREE_DEG))):
      if not self.fr_episode:
        self.fr_free = 1
      # (a restart keeps the aftermath gain cap: the gain ramps on from where the cap left it, no step up)
      self.fr_on, self.fr_episode, self.fr_hold, self.fr_frames, self.fr_after_wire = True, False, False, 0, False
      # from the last transmitted angle, at the rate the normal request moves this frame (no rate step either)
      self.fr_angle, self.fr_gain = self.tx_angle_last, self.aci_gain_sent
      self.fr_rate = float(_clip((self.apply_angle_last - self.tx_angle_last) / DT_CTRL,
                                 -CarControllerParams.FAST_RETURN_DPS, CarControllerParams.FAST_RETURN_DPS))
      if self.fr_rate * (fr_target - self.tx_angle_last) < 0.0:
        self.fr_rate = 0.0   # never start moving away from the request
    if self.fr_on:
      if abs(v_ego_safe) < CarControllerParams.SMOOTHING_ANGLE_MAX_VEGO:
        fr_target = sp_smooth_angle(v_ego_safe, fr_target, self.fr_angle)
      _e = fr_target - self.fr_angle
      _vs = math.copysign(min(CarControllerParams.FAST_RETURN_DPS,
                              math.sqrt(2.0 * CarControllerParams.FAST_RETURN_DPS2 * abs(_e))), _e)
      _da = CarControllerParams.FAST_RETURN_DPS2 * DT_CTRL
      _rate = self.fr_rate + float(_clip(_vs - self.fr_rate, -_da, _da))
      _new = self.fr_angle + _rate * DT_CTRL
      if (fr_target - _new) * _e < 0.0:
        _new = fr_target
      _new = apply_steer_angle_limits_vm(_new, self.fr_angle, v_ego_safe, steer_angle_safe, True, self.params, self.VM)
      if _new is not None and self.CP.carFingerprint != ANGLE_SAFETY_BASELINE_MODEL:
        _new = apply_steer_angle_limits_vm(_new, self.fr_angle, v_ego_safe, steer_angle_safe, True, self.params, self.BASELINE_VM)
      if _new is None:
        self.fr_on = False
      else:
        _rc = float(_interp(v_ego_safe, CarControllerParams.MAX_ANGLE_RATE_LOWSPEED_BP, CarControllerParams.MAX_ANGLE_RATE_LOWSPEED_V))
        _new = float(_clip(_new, self.fr_angle - _rc, self.fr_angle + _rc))
        _vk = v_ego_safe * CV.MS_TO_KPH
        _j = float(_interp(_vk, CarControllerParams.RECOVERY_JERK_CAP_SPEEDS_KPH, CarControllerParams.RECOVERY_JERK_CAP_V))
        _j += self._rain_w_int() * (float(_interp(_vk, CarControllerParams.RECOVERY_JERK_CAP_SPEEDS_KPH,
                                           CarControllerParams.RECOVERY_JERK_CAP_RAIN_V)) - _j)
        if _j < self.params.ANGLE_LIMITS.MAX_LATERAL_JERK - 1e-6:
          _vs2 = max(v_ego_safe, 1.0)
          _cap = min(math.degrees(self.VM.get_steer_from_curvature(_j / (_vs2 ** 2), _vs2, 0)),
                     math.degrees(self.BASELINE_VM.get_steer_from_curvature(_j / (_vs2 ** 2), _vs2, 0))) * DT_CTRL
          _new = float(_clip(_new, self.fr_angle - _cap, self.fr_angle + _cap))
        self.fr_rate = (_new - self.fr_angle) / DT_CTRL
        self.fr_angle = _new
        _g = math.floor((self.fr_gain + CarControllerParams.FAST_RETURN_GAIN_RATE) / 0.004 + 1e-6) * 0.004
        self.fr_gain = min(_g, fr_ceiling)
        # caught up: the normal request is at least as close to the request as the lead and within 0.5 deg of it (no
        # step), and the normal gain is at least the lead's
        _near = (abs(fr_target - self.apply_angle_last) <= abs(fr_target - self.fr_angle) + 0.05
                 and abs(self.fr_angle - self.apply_angle_last) <= 0.5)
        self.fr_frames += 1
        if _near and self.aci_gain_last >= self.fr_gain - 1e-6 and self.fr_frames > CarControllerParams.FAST_RETURN_FRAMES:
          self.fr_on = False
          # the last few tenths to the normal wire are covered by the aftermath (gain from where it is, 0 under a hand)
          self.fr_after, self.fr_after_gain, self.fr_after_wire = True, self.aci_gain_sent, False
    if self.fr_hold and not self.fr_on:
      # the hold ends when the normal request pins to the wheel (anchor / passive: the driver's position), is at least
      # as far toward the request, or lateral is off; until then the wire stays where the lead left it (no advance)
      if (not effective_lat_active or self.frames_since_apply_anchor == 0 or fr_target is None
          or abs(fr_target - self.apply_angle_last) <= abs(fr_target - self.fr_angle) + 0.05):
        self.fr_hold = False
    fr_want = self.fr_angle if (self.fr_on or self.fr_hold) else self.apply_angle_last
    if self.lgl_go and _req264 is not None and effective_lat_active:
      # Phase 264: the request comes back toward straight faster than the lead / the taper follows: the bus angle does not
      # stay outside it (it would pull the wheel past the request), it returns at LETGO_LIFT_BACK_DPS
      # (a request that has crossed straight: back to straight, no further)
      _s = math.copysign(1.0, fr_want)
      _back = max(_s * _req264, 0.0, _s * self.tx_angle_last - CarControllerParams.LETGO_LIFT_BACK_DPS * DT_CTRL)
      if _s * fr_want > _back:
        fr_want = _s * _back
        if self.fr_on or self.fr_hold:
          self.fr_angle = fr_want
          self.fr_rate = 0.0
      if self.lgl_lead > 0.0 and _req264 * steer_angle_safe > 0.0 and _s * _req264 > 0.0:
        # ... and leads it (this frame's message only: the lead's own state stays)
        self.lgl_aim = _s * max(_s * _req264 - self.lgl_lead, 0.0)
        fr_want = _s * min(_s * fr_want, _s * self.lgl_aim)
    _gov_can = None                 # Phase 106: the governor's (delta, max) in CAN units this frame
    wire_active = effective_lat_active
    # Phase 165: CCNC angle platform only - BASELINE_VM exists only there (__init__), and the governor mirrors that
    # platform's panda angle limits. Other CAN-FD cars raised AttributeError here on their first lateral-active frame.
    if effective_lat_active and CarControllerParams.TX_GOVERNOR and ccnc_lka_alt:
      # Phase 38-2: a rejected echo means the panda's reference is now the
      # measured angle — realign ours before the next frame (exact mirror)
      if bool(getattr(CS, "tx_rejected", False)):
        self.tx_angle_last = meas_angle_for_panda
        self.tx_sat_frames = 0
      _vg = max(v_ego_safe, 1.0)                    # panda fudges its speed DOWN by 1 m/s -> its window is wider than this
      _dmax = min(get_max_angle_delta_vm(_vg, self.BASELINE_VM, self.params), self.params.ANGLE_LIMITS.MAX_ANGLE_RATE)
      _amax = get_max_angle_vm(_vg, self.BASELINE_VM, self.params)
      # integer CAN units (0.1 deg): panda allows int(delta*10)+1 units; stay one unit inside
      _d_can = max(int(_dmax * 10.0) - 1, 1)
      _a_can = max(int(_amax * 10.0) - 1, 5)
      _outrun_margin = CarControllerParams.WHEEL_OUTRUN_MARGIN_CAN
      # Phase 75a: the panda's own allowance is int(delta(v - 1 m/s) * 10) + 1 units; one unit inside that
      if (solo and CarControllerParams.TX_GOVERNOR_MIRROR
          and v_ego_safe * CV.MS_TO_KPH >= CarControllerParams.TX_GOVERNOR_MIRROR_MIN_KPH):
        _dfudge = min(get_max_angle_delta_vm(max(_vg - 1.0, 1.0), self.BASELINE_VM, self.params),
                      self.params.ANGLE_LIMITS.MAX_ANGLE_RATE)
        if int(_dfudge * 10.0) >= _d_can:           # (not where both sit on the one-unit floor, ~140 km/h up)
          _d_can = int(_dfudge * 10.0)
          _outrun_margin = CarControllerParams.WHEEL_OUTRUN_MARGIN_MIRROR_CAN
      # Phase 38-3: is the wheel itself outrunning what an active frame may move per frame?
      # per-CAN-sample step from carstate when available (immune to two samples landing in one frame)
      _meas_can = int(round(meas_angle_for_panda * 10.0))
      _step_cs = getattr(CS, "mdps_angle_2_step_can", None)
      if _step_cs is not None:
        _wheel_step = int(_step_cs)
      else:
        _wheel_step = abs(_meas_can - self.meas_can_prev) if self.meas_can_prev is not None else 0
      if CarControllerParams.WHEEL_OUTRUN_PASSIVE:
        _over = _wheel_step > _d_can + _outrun_margin
        self.wheel_outrun_hot = self.wheel_outrun_hot + 1 if _over else 0
        # Phase 85: the passive frame is for a wheel the DRIVER moves. With full authority and no grip the fast samples
        # are a road impact; going passive there drops the torque in mid-curve and the wheel runs to centre.
        _tq_sign = (0 if abs(steer_torque_safe) < CarControllerParams.WHEEL_OUTRUN_DRIVER_NM
                    else (1 if steer_torque_safe > 0 else -1))
        self.wheel_outrun_tq_run = (self.wheel_outrun_tq_run + _tq_sign if _tq_sign * self.wheel_outrun_tq_run > 0
                                    else _tq_sign)   # an impact alternates within 2-3 samples, a hand does not
        if (self.driver_pressed or bool(CS.out.steeringPressed)
            or self.aci_gain_ref < CarControllerParams.WHEEL_OUTRUN_DRIVER_GAIN   # Phase 97: = aci_gain_last when off
            or abs(self.wheel_outrun_tq_run) >= CarControllerParams.WHEEL_OUTRUN_DRIVER_NM_FRAMES):
          self.wheel_outrun_driver_age = 0
        else:
          self.wheel_outrun_driver_age = min(self.wheel_outrun_driver_age + 1, 10 ** 6)
        _driver = (not CarControllerParams.WHEEL_OUTRUN_NEEDS_DRIVER
                   or self.wheel_outrun_driver_age <= CarControllerParams.WHEEL_OUTRUN_DRIVER_RECENT_FRAMES)
        if self.lgl_on:
          _driver = False   # Phase 264: a free wheel unwinding from a let-go (a hand turning it ends the lift by itself)
        if not self.wheel_outrun_passive:
          if self.wheel_outrun_hot >= CarControllerParams.WHEEL_OUTRUN_ENTRY_FRAMES and _driver:
            self.wheel_outrun_passive = True
            self.wheel_outrun_quiet = 0
            self.wheel_outrun_frames = 0
        else:
          self.wheel_outrun_frames += 1
          self.wheel_outrun_quiet = 0 if _over else self.wheel_outrun_quiet + 1
          if (self.wheel_outrun_quiet >= CarControllerParams.WHEEL_OUTRUN_EXIT_FRAMES
              or self.wheel_outrun_frames >= CarControllerParams.WHEEL_OUTRUN_MAX_FRAMES):
            self.wheel_outrun_passive = False     # quiet, or dwell cap: active from the wheel, re-qualify from zero
            self.wheel_outrun_hot = 0
      else:
        self.wheel_outrun_passive = False
        self.wheel_outrun_hot = 0
      _last_can = int(round(self.tx_angle_last * 10.0))
      _want_can = int(round(fr_want * 10.0))
      _gov_can = (_d_can, _a_can, _last_can)   # Phase 106 wire
      _tx_can = int(_clip(_want_can, _last_can - _d_can, _last_can + _d_can))
      _tx_can = int(_clip(_tx_can, -_a_can, _a_can))
      tx_angle = _tx_can / 10.0
      # Phase 104: the normal path's own wire (same governor on the normal request from its own last value)
      _nl = int(round(self.fr_tx_norm * 10.0))
      fr_tx_norm = int(_clip(int(_clip(int(round(self.apply_angle_last * 10.0)), _nl - _d_can, _nl + _d_can)), -_a_can, _a_can)) / 10.0
      # saturation watchdog: realign with the panda's reference (measured angle)
      if abs(fr_want - tx_angle) > CarControllerParams.TX_GOVERNOR_RESYNC_DEG:
        self.tx_sat_frames += 1
      else:
        self.tx_sat_frames = 0
      if self.tx_sat_frames >= CarControllerParams.TX_GOVERNOR_RESYNC_FRAMES:
        tx_angle = meas_angle_for_panda
        self.tx_sat_frames = 0
        self.mzc_resync = True   # Phase 155: the shift's window starts from STEERING_ANGLE_2 too (a flag only)
      if self.wheel_outrun_passive:
        # passive frame at the measured angle; the panda's reference follows the wheel and so does ours
        wire_active = False
        tx_angle = meas_angle_for_panda
        self.tx_sat_frames = 0
        # review (routes 5+6, 36 exits): the internal ACI gain kept ramping behind a wire gain of 0, so the first
        # active frame after an exit carried up to 0.72 in one step — the very step the 37a RATE_UP_CAP exists to
        # prevent. Keep the internal ramp at the wire value (0) so the exit re-ramps under the cap.
        self.aci_gain_last = 0.0
        self.aci_gain_ref = 0.0
        self.ant_sh_last = self.ant_sh_ref = 0.0   # Phase 107c shadow in step
        self.fr_on = False
    else:
      tx_angle = meas_angle_for_panda if not effective_lat_active else fr_want
      self.tx_sat_frames = 0
      self.wheel_outrun_passive = False
      self.wheel_outrun_quiet = 0
      self.wheel_outrun_hot = 0
      self.wheel_outrun_frames = 0
    self.meas_can_prev = int(round(meas_angle_for_panda * 10.0))
    self.tx_angle_last = tx_angle
    if not (self.fr_on or self.fr_hold or self.fr_after) or not wire_active or not effective_lat_active \
       or not CarControllerParams.TX_GOVERNOR:
      fr_tx_norm = tx_angle     # no lead and no aftermath: the wire is the normal wire
    _gain_norm_frame = effective_aci_gain if effective_aci_gain is not None else 0.0   # Phase 104: before its edits
    # Phase 104: the lead's gain, never below the normal one (a passive / outrun frame sends the normal gain)
    if self.fr_on and wire_active and effective_aci_gain is not None:
      # torque map: the full lead gain below FAST_RETURN_NM, the normal gain at FAST_RETURN_TOP_NM, linear between
      _w = float(_interp(abs(steer_torque_safe), [CarControllerParams.FAST_RETURN_NM, CarControllerParams.FAST_RETURN_TOP_NM],
                         [1.0, 0.0]))
      _cap = math.floor((effective_aci_gain + _w * (self.fr_gain - effective_aci_gain)) / 0.004 + 1e-6) * 0.004
      # ... and never more than the 37a rise cap above the last sent gain (the map must not step the gain up)
      _up = math.floor((self.aci_gain_sent + CarControllerParams.ACIGAIN_RATE_UP_CAP_V[0]) / 0.004 + 1e-6) * 0.004
      effective_aci_gain = max(effective_aci_gain, min(self.fr_gain, _cap, _up))
    if self.fr_after and not bool(CC.latActive):
      self.fr_after = False          # lateral off: nothing to cap
    if self.fr_after:
      # aftermath of a lead: while the wire is off the normal path the gain is 0 in every frame that is not a let-go (a
      # hand: never more authority against it than the normal path); otherwise, and once the wire is back on the normal
      # path, the cap rises at the 37a rise cap (0.04 / frame, no step) and the aftermath ends when it reaches the
      # normal gain. Never above the normal gain.
      if not wire_active or (not self.fr_on and not self.fr_hold and abs(tx_angle - fr_tx_norm) < 0.01):
        self.fr_after_wire = True   # (a passive frame puts the wire on the measured angle, as the normal path does)
      _norm = effective_aci_gain
      _up_after = min(1.0, math.floor((self.fr_after_gain + CarControllerParams.ACIGAIN_RATE_UP_CAP_V[0]) / 0.004 + 1e-6) * 0.004)
      if not fr_clean and not self.fr_after_wire:
        # a hand on the wheel: the force against it (gain x |wire - wheel|) is held at the normal path's, not zeroed
        # (a resting hand after a short press kept the gain at 0 - test_phase44 short-press dip)
        _gap_s = abs(tx_angle - steer_angle_safe) if math.isfinite(steer_angle_safe) else float('inf')
        _gap_n = abs(fr_tx_norm - steer_angle_safe) if math.isfinite(steer_angle_safe) else 0.0
        _match = 0.0
        if _norm is not None and math.isfinite(_gap_s):
          _match = _norm if _gap_s <= 1e-3 else _norm * min(1.0, _gap_n / _gap_s)
          _match = math.floor(max(_match, 0.0) / 0.004 + 1e-6) * 0.004
        self.fr_after_gain = min(_match, _up_after)
      else:
        self.fr_after_gain = _up_after
      if effective_aci_gain is not None:
        effective_aci_gain = min(effective_aci_gain, self.fr_after_gain)
      if _norm is None or (self.fr_after_wire and self.fr_after_gain >= _norm):
        self.fr_after = False
    self.fr_tx_norm = fr_tx_norm
    # Phase 104: once the fast return has held the gain below the normal one, it climbs back at the 37a rise cap
    # whatever ended the aftermath (no one-frame step back up)
    if CarControllerParams.FAST_RETURN and effective_aci_gain is not None:
      if self.fr_gain_cap is not None and not self.fr_on:
        _capped = min(1.0, math.floor((self.fr_gain_cap + CarControllerParams.ACIGAIN_RATE_UP_CAP_V[0]) / 0.004 + 1e-6) * 0.004)
        effective_aci_gain = min(effective_aci_gain, _capped)
      self.fr_gain_cap = effective_aci_gain if (self.fr_after or self.fr_gain_cap is not None) and not self.fr_on else None
      if self.fr_gain_cap is not None and self.fr_gain_cap >= _gain_norm_frame - 1e-6:
        self.fr_gain_cap = None
    # Phase 220 (values.py FAST_RETURN_RESTART_FREE_NM): after a restart beyond the count the bus angle and the gain are
    # not those of the build before; a grip without a flag (raw >= RAW_PRESS_NM, not falling) then gets gain 0 at once and
    # the gain climbs back at the 37a rise cap, so it never meets more than it did
    # - while the lead, its hold or its aftermath still stands; once the message is the normal path's again, nothing is cut
    _frf = getattr(self, 'fr_free', None)
    if _frf is not None:
      if not (self.fr_on or self.fr_hold or self.fr_after) and self.fr_gain_cap is None:
        del self.fr_free
      elif _frf == 1 and _hand_strict and not fr_grip and effective_aci_gain is not None:
        effective_aci_gain = 0.0
        self.fr_gain_cap = 0.0
        if self.fr_after:
          self.fr_after_gain = 0.0
    # Phase 107: in a hand frame the sent gain x gap is not above the shadow gain x the gap without the anticipation add
    # The wire is a slew-limited follower of the request, so its distance from the wire without the add stays within the
    # recent peak |add| (A: held ANT_ADD_HOLD_FRAMES, then down at ANT_ADD_DECAY_DPS): the gap without the add is at least
    # gap - A, and the sent gain is capped to shadow x (gap - A) / gap.
    if CarControllerParams.ANT_GAIN_SHADOW:
      _a = abs(self.ant_add_deg)
      if _a >= self.ant_add_peak:
        self.ant_add_peak, self.ant_add_hold = _a, CarControllerParams.ANT_ADD_HOLD_FRAMES
      elif self.ant_add_hold > 0:
        self.ant_add_hold -= 1
      else:
        self.ant_add_peak = max(self.ant_add_peak - CarControllerParams.ANT_ADD_DECAY_DPS * DT_CTRL, _a)
      _press = bool(CS.out.steeringPressed) or self.driver_pressed
      _hand = _press or abs(steer_torque_safe) >= CarControllerParams.ANT_FIRM_RAW_NM
      # Phase 120: the add comes off the wire instead (Phase 106 path below) where that path can run this frame
      _wire_ok = (CarControllerParams.ANT_WIRE_SHADOW and _gov_can is not None and wire_active and effective_lat_active
                  and CarControllerParams.TX_GOVERNOR and math.isfinite(steer_angle_safe))
      self.ant_hand = _hand and _wire_ok
      if effective_aci_gain is not None:
        _norm = effective_aci_gain
        _cap107 = _norm
        if self.ant_add_peak > 0.0 and _hand:
          _cap = min(self.ant_sh_last, effective_aci_gain)
          _gap = abs(tx_angle - steer_angle_safe); _A = self.ant_add_peak + 0.01
          if _gap > 0.0:
            _cap107 = math.floor(_cap * max(_gap - _A, 0.0) / _gap / 0.004 + 1e-6) * 0.004
          else:
            _cap107 = _cap
          # Phase 107: no wire path - the gain carries the add's share of the gap (Phase 120: the wire carries it)
          effective_aci_gain = min(effective_aci_gain, _cap if _wire_ok else _cap107)
        if self.ant_capped:   # back up from a cap at the 37a rise cap only (never a jump in authority)
          effective_aci_gain = min(effective_aci_gain, math.floor((self.aci_gain_sent + self.ant_rate_cap) / 0.004 + 1e-6) * 0.004)
        if CarControllerParams.ANT_WIRE_SHADOW:
          # Phase 120: the Phase 107 gain chain run alongside (its cap, its own climb back); in a real press (EPS flag,
          # driver_pressed) the sent gain is not above it - the shadow gain only in raw-only (>= ANT_FIRM_RAW_NM) frames
          _g = min(_norm, _cap107)
          if self.ant_g107_capped:
            _g = min(_g, math.floor((self.ant_g107 + self.ant_rate_cap) / 0.004 + 1e-6) * 0.004)
          self.ant_g107_capped = _g < _norm - 1e-9
          self.ant_g107 = _g
          if _press:
            effective_aci_gain = min(effective_aci_gain, _g)
        self.ant_capped = effective_aci_gain < _norm - 1e-9
      else:
        self.ant_capped = False
        self.ant_g107, self.ant_g107_capped = 0.0, False
    else:
      self.ant_hand = False
    self.aci_gain_sent = effective_aci_gain if effective_aci_gain is not None else 0.0
    for on, bit in ((effective_lat_active, SF_EFF_ACTIVE), (wire_active, SF_WIRE_ACTIVE), (in_passthrough, SF_PASSTHROUGH),
                    (self.low_speed_cam_latched, SF_LOWSPEED_LATCH),
                    (self.in_low_speed_zone and not self.low_speed_scen_ok, SF_SCENARIO_BLOCK),
                    (ap_passive, SF_ANGLE_PASSIVE), (self.parking_mode_active, SF_PARKING),
                    (self.parking_road_frames > 0, SF_PARKING_RELEASING), (bool(CS.out.steeringPressed), SF_EPS_PRESSED),
                    (heavy_grip_anchor, SF_HEAVY_GRIP_ANCHOR), (self.anchor_hold_left > 0, SF_ANCHOR_HOLD),
                    (self.blinker_concession, SF_BLINKER_CONCESSION), (vm_reject_persistent, SF_VM_REJECT),
                    (self.was_in_reverse, SF_REVERSE), (cam_stale_tripped or fault_lfa_bool, SF_CAM_FAULT),
                    (self.wheel_outrun_passive, SF_WHEEL_OUTRUN), (bool(getattr(CS, "tx_rejected", False)), SF_TX_REJECTED),
                    (self.tx_sat_frames > 0, SF_TX_SATURATED), (self.hod_touch_exempt, SF_HOD_TOUCH),
                    (self.hand_gap_binding, SF_HAND_GAP)):
      if on:
        sf |= bit
    self.steer_debug_flags = sf
    # Phase 75i: the cause of a passive request while lateral is on (PR_*), for the device
    _pr = PR_NONE
    if bool(CC.latActive) and ccnc_lka_alt and not wire_active:
      for on, code in ((cam_stale_tripped, PR_CAM_STALE), (fault_lfa_bool, PR_LFA_FAULT), (self.was_in_reverse, PR_REVERSE),
                       (self.parking_mode_active, PR_PARKING), (ap_passive, PR_ANGLE),
                       (self.low_speed_cam_latched, PR_LOWSPEED_GRIP), (in_passthrough, PR_SCENARIO),
                       (vm_reject_persistent, PR_VM_REJECT), (self.lat_ungranted, PR_NOT_GRANTED),
                       (self.wheel_outrun_passive, PR_WHEEL_OUTRUN)):
        if on:
          _pr = code
          break
    self.lat_passive_reason = _pr
    # Phase 72 telemetry and the transmitted-angle history for the relay check
    gw = GW_SOLO if solo else 0
    if lfa_state >= 0 and getattr(CS, 'gw_req_valid', False):
      gw |= GW_VALID
    for on, bit in ((lfa_state > 0, GW_LFA_ON), (lfa_state == 2, GW_LFA_ACTIVE), (self.gw_relay, GW_RELAY),
                    (bool(ccnc_lka_alt and lfa_sync_pulse), GW_PULSE), (self.gw_follow, GW_FOLLOW),
                    (self.lfa_hold_give_up > 0, GW_GAVE_UP)):
      if on:
        gw |= bit
    self.gw_flags = gw
    # Phase 106 (values.py PRESS_FADE_WIRE): while the driver presses controlsd sends the request without its lane-term
    # fade (every path above, the gain included, reads that one) and CarControlSP.pressFadeDeg, the fade as an angle.
    # Only the wire moves by it: toward the wheel, never past it and never further from it than the wire above, under
    # the same panda governor from the angle really sent last. Force against the driver (gain x |wire - wheel|) <= without.
    wire_tx = tx_angle
    _ws_prev, _wf_prev = self.wire_sent_last, self.wire_fade_on   # Phase 145: the angle sent last frame
    _fade = float(getattr(self._cc_sp, 'pressFadeDeg', 0.0) or 0.0) if CarControllerParams.PRESS_FADE_WIRE else 0.0
    if not math.isfinite(_fade):
      _fade = 0.0
    # Phase 120 (values.py ANT_WIRE_SHADOW): in a hand frame the anticipation add comes off the wire as well (all of it,
    # this frame), and after the hand it returns over ANT_WIRE_RELEASE_FRAMES; the same path, the same limits.
    if self.ant_hand:
      self.ant_wire_w = 1.0
    else:
      self.ant_wire_w = max(self.ant_wire_w - 1.0 / max(CarControllerParams.ANT_WIRE_RELEASE_FRAMES, 1), 0.0)
    _ant_off = self.ant_wire_w * self.ant_add_deg if CarControllerParams.ANT_WIRE_SHADOW else 0.0
    _ant_ref = None                 # Phase 120: the wire without the add (CAN units, as that wire would be) in a hand frame
    _press_fade = _fade != 0.0
    _fade += _ant_off
    if ((_fade != 0.0 or self.wire_fade_on) and wire_active and effective_lat_active and CarControllerParams.TX_GOVERNOR
        and _gov_can is not None and math.isfinite(steer_angle_safe)):
      _d_c, _a_c, _ref_c = _gov_can
      _tx_c = int(round(tx_angle * 10.0))
      # the wheel in CAN units, rounded toward the normal wire (the wire may reach the wheel, never pass it)
      _wh_c = math.ceil(steer_angle_safe * 10.0 - 1e-9) if _tx_c > steer_angle_safe * 10.0 else math.floor(steer_angle_safe * 10.0 + 1e-9)
      _lo, _hi = min(_tx_c, _wh_c), max(_tx_c, _wh_c)          # between the wire above and the wheel
      _dw = tx_angle - steer_angle_safe
      _sh = float(_clip(_fade, min(0.0, _dw), max(0.0, _dw)))
      if _press_fade and _ant_off != 0.0:   # Phase 120: never less of a shift toward the wheel than the press fade alone
        _sh_p = float(_clip(_fade - _ant_off, min(0.0, _dw), max(0.0, _dw)))
        _sh = _sh if abs(_sh) >= abs(_sh_p) else _sh_p
      _want_c = int(round((tx_angle - _sh) * 10.0))
      if self.ant_hand and _ant_off != 0.0:
        _ant_ref = int(round((tx_angle - _ant_off) * 10.0)) / 10.0
      # the panda's reference: the angle sent last (the normal wire's own reference unless the last frame was shifted;
      # a rejected echo realigns both to the measured angle)
      _l_c = _ref_c if (not self.wire_fade_on or bool(getattr(CS, "tx_rejected", False))) else int(round(self.wire_sent_last * 10.0))
      _wlo, _whi = max(_l_c - _d_c, -_a_c), min(_l_c + _d_c, _a_c)   # what the panda allows from the angle sent last
      _ilo, _ihi = max(_lo, _wlo), min(_hi, _whi)
      if _ilo <= _ihi:
        _c = int(_clip(_want_c, _ilo, _ihi))
      else:                                                      # the interval is out of reach: the nearest allowed angle
        _c = _whi if _whi < _lo else _wlo
      wire_tx = _c / 10.0
    self.wire_fade_on = wire_tx != tx_angle
    self.wire_sent_last = wire_tx
    _hlg_wire = wire_tx             # Phase 263: the wire with the fade, before every step below
    if CarControllerParams.CORNER_PRETURN_OFF_WIRE and self.p145_kind is None:
      self.pto_wire_off = tx_angle - wire_tx     # Phase 182: how much of the add the wire really dropped
    # ... where the governor keeps the shifted wire from reaching the band between the normal wire and the wheel (the
    # wheel swinging past faster than the panda lets the wire follow), the sent gain is lowered so that the force
    # (gain x |wire - wheel|) is not above the normal one. Only on the message: the gain state is untouched.
    # (Phase 120: in a hand frame the reference is the force with the wire without the add, |no-add wire - wheel| -
    # with a press fade as well, the smaller of the two)
    gain_tx = effective_aci_gain
    if (self.wire_fade_on or _ant_ref is not None) and gain_tx is not None and math.isfinite(steer_angle_safe):
      _gs, _gn = abs(wire_tx - steer_angle_safe), abs(tx_angle - steer_angle_safe)
      if _ant_ref is not None:   # (+ the wire's own resolution: no gain step for a tenth of a degree of rounding)
        _ga = abs(_ant_ref - steer_angle_safe) + CarControllerParams.ANT_WIRE_TOL_DEG
        _gn = min(_gn, _ga) if _press_fade else _ga
      if _gs > _gn + 1e-9 or (wire_tx - steer_angle_safe) * (tx_angle - steer_angle_safe) < 0.0:
        gain_tx = math.floor(max(gain_tx * min(1.0, _gn / _gs) if _gs > 1e-9 else 0.0, 0.0) / 0.004 + 1e-6) * 0.004
        if (wire_tx - steer_angle_safe) * (tx_angle - steer_angle_safe) < 0.0:
          gain_tx = 0.0                                           # across the wheel: no force the other way
        elif (_ant_ref is not None and not _press_fade
              and abs(wire_tx - steer_angle_safe) <= abs(tx_angle - steer_angle_safe) + 1e-9):
          # Phase 120: never below the Phase 107 cap (shadow x (gap - A) / gap on the normal wire) - only with the wire
          # in the band between the normal wire and the wheel (same side, not further away), where that force is not
          # above the Phase 107 one either (a governor fallback further out keeps the lowered gain)
          _gap_n = abs(tx_angle - steer_angle_safe)
          if _gap_n > 0.0:
            _h = math.floor(effective_aci_gain * max(_gap_n - self.ant_add_peak - 0.01, 0.0) / _gap_n / 0.004 + 1e-6) * 0.004
            gain_tx = max(gain_tx, min(_h, effective_aci_gain))
    # after such a frame the sent gain climbs back at the 37a rise cap (no step), never above the normal gain
    if gain_tx is not None and self.wire_gain_cap is not None:
      _up = min(1.0, math.floor((self.wire_gain_cap + CarControllerParams.ACIGAIN_RATE_UP_CAP_V[0]) / 0.004 + 1e-6) * 0.004)
      gain_tx = min(gain_tx, _up)
    self.wire_gain_cap = gain_tx if (gain_tx is not None and effective_aci_gain is not None
                                     and gain_tx < effective_aci_gain - 1e-6) else None
    # Phase 108: matched handover (values.py MATCH_HANDOVER_*). Only in let-go frames; on the message gain only.
    if CarControllerParams.MATCH_HANDOVER:
      _mh_ok = (fr_clean and ccnc_lka_alt and effective_lat_active and bool(CC.latActive) and wire_active
                and (not blinker_on or self.lgl_keep)
                and not self.gw_band_prev and not bool(getattr(CS, "tx_rejected", False)) and not mh_hold0
                and mh_target is not None and gain_tx is not None and mh_req is not None
                and math.isfinite(steer_angle_safe)
                and v_ego_safe * CV.MS_TO_KPH >= CarControllerParams.MATCH_HANDOVER_MIN_KPH)
      if not fr_clean:
        self.mh_wheel = steer_angle_safe   # the wheel where the hand holds it (the last hand frame before a let-go)
      if not _mh_ok:
        self.mh_on = False
      elif not self.mh_on and self.mh_armed and self.fr_quiet >= CarControllerParams.FAST_RETURN_FRAMES:
        # decided once, at the let-go (the frame Phase 104 would start its lead): matched now, or not at all
        self.mh_armed = False
        _band = float(_interp(v_ego_safe * CV.MS_TO_KPH, CarControllerParams.MATCH_HANDOVER_SPEEDS_KPH,
                              CarControllerParams.MATCH_HANDOVER_DEG_V))
        # the angle the driver was steering (the wheel in the last hand frame) on op's request; the wheel now within
        # twice that, and the wire on the wheel (no force against it)
        if (abs(mh_req) >= CarControllerParams.MATCH_HANDOVER_MIN_DEG and gain_tx < mh_target - 0.02
            and abs(mh_req - self.mh_wheel) <= _band and abs(mh_req - steer_angle_safe) <= 2.0 * _band
            and abs(wire_tx - steer_angle_safe) <= _band):
          # from the gain on the message last frame (no step)
          self.mh_on, self.mh_gain = True, self.mh_gain_last
      if self.mh_on:
        _rise = min(CarControllerParams.MATCH_HANDOVER_RATE, max(0.004, (mh_target - self.mh_gain) / 3.0))
        # up toward the target easing in; when the target drops (the error boost fading, a light hand) down at the 37a
        # step (0.04 / frame, 4-10x the normal path's hands-off descent), not in one frame
        self.mh_gain = min(math.floor((self.mh_gain + _rise) / 0.004 + 1e-6) * 0.004,
                           max(mh_target, self.mh_gain - CarControllerParams.ACIGAIN_RATE_UP_CAP_V[0]))
        if gain_tx >= self.mh_gain - 1e-6:
          self.mh_on = False          # the normal gain has caught up
        else:
          _w = float(_interp(abs(steer_torque_safe), [CarControllerParams.FAST_RETURN_NM, CarControllerParams.FAST_RETURN_TOP_NM],
                             [1.0, 0.0]))
          _g = min(gain_tx + _w * (self.mh_gain - gain_tx), self.mh_gain_last + CarControllerParams.MATCH_HANDOVER_RATE)
          gain_tx = max(gain_tx, math.floor(_g / 0.004 + 1e-6) * 0.004)   # (never more than RATE above last frame's)
    else:
      self.mh_on = self.mh_armed = False
    self.mh_gain_last = gain_tx if (gain_tx is not None and wire_active) else 0.0
    # Phase 111 / 112: the early-yield and lane-change-hold caps (values.py), on the message gain only
    gain_tx = self._gain_caps(CS, bool(CC.latActive), gain_tx, bool(ccnc_lka_alt and wire_active and effective_lat_active),
                              steer_torque_safe, v_ego_safe * CV.MS_TO_KPH, blinker_on, _k_req)
    _turn_any = bool(blinker_on or CC.leftBlinker or CC.rightBlinker or self.lc_on or op_lc_active)   # (lc_on: as the caps above left it this frame)
    # Phase 121 aftermath (values.py ANGLE_PASSIVE_EARLY_AFTER_FRAMES): after an early end of the angle-passive latch the
    # controller state (gain ramp, Phase 104 lead, wire) is ahead of HEAD's, which only left the latch at the 50-frame
    # exit. From the early end until ANGLE_PASSIVE_EARLY_AFTER_FRAMES after the latch has ended, a hand frame (EPS flag,
    # driver_pressed, raw |torque| >= FAST_RETURN_NM not falling) carries gain 0 on the message (never above HEAD's,
    # whatever HEAD's state), and the gain climbs back at the 37a rise cap (no step). Message gain only.
    _ac_in = gain_tx   # (Phase 207: the gain entering the three aftermath caps)
    gain_tx, self.ap_after_cap = _after_cap_step(gain_tx, self.ap_after_cap, bool(self.ap_after_armed or self.ap_after_left > 0),
                                                 _hand_strict)
    if self.lgl_win:   # Phase 264: the force of a lift, by step and by size (message gain only)
      gain_tx = self._letgo_force(gain_tx, wire_tx - steer_angle_safe, bool(wire_active and effective_lat_active), steer_angle_safe,
                                  int(bool(CS.out.leftBlinker)) - int(bool(CS.out.rightBlinker)))
    # Phase 140 aftermath (audit cc2-1, values.py VM_REJECT_AFTER_FRAMES): while a VM-reject passive in which op anchored
    # where HEAD would not is held, while HEAD would still be stuck in it (vmr_head_stuck: no time limit, cleared only by
    # a HEAD anchor or lat off), and until VM_REJECT_AFTER_FRAMES after that anchor / the last hand frame, a hand frame
    # (EPS flag, driver_pressed, raw |torque| >= FAST_RETURN_NM not falling) carries gain 0 on the message (HEAD's gain in
    # that stuck state), and the gain climbs back at the 37a rise cap. Message gain only (as Phase 121 / 124).
    _vmr_open = bool(self.vmr_after_armed or self.vmr_head_stuck or self.vmr_after_left > 0)
    gain_tx, self.vmr_after_cap = _after_cap_step(gain_tx, self.vmr_after_cap, _vmr_open, _hand_strict)
    # Phase 124 aftermath (values.py LOW_SPEED_GRIP_AFTER_FRAMES): once the grip latch has been held past HEAD's
    # release or re-entered by the re-grab, the gain ramp / Phase 104 lead / wire may differ from HEAD's. From that frame
    # until LOW_SPEED_GRIP_AFTER_FRAMES after the latch has ended, a hand frame (EPS flag, driver_pressed, raw |torque|
    # >= FAST_RETURN_NM not falling) carries gain 0 on the message (never above HEAD's whatever HEAD's state), and the
    # gain climbs back at the 37a rise cap. Message gain only (as Phase 121).
    gain_tx, self.lsg_after_cap = _after_cap_step(gain_tx, self.lsg_after_cap, bool(self.lsg_after_armed or self.lsg_after_left > 0),
                                                  _hand_strict)
    # Phase 207 (log only, values.py AFTERMATH_CUT_LOG): mdps_zero_flags bit 5 while the three caps hold the gain below
    # the gain that entered them. Nothing reads acr_low and no message changes. Kill: False (the attribute is never set).
    if CarControllerParams.AFTERMATH_CUT_LOG and self.p145_kind is None:
      self.acr_low = bool(ccnc_lka_alt and wire_active and effective_lat_active and _ac_in is not None
                          and gain_tx is not None and gain_tx < _ac_in - 1e-9)
    # Phase 133 (report §159, t182): in rain the message gain climbs back no faster than the rain-scaled rate (every
    # overlay climb-back above: Phase 104 / 106 / 108 / 111 / 112 / 114 / 121 / 122 / 124 / 129). Kill: RAIN_CLIMB_SCALE = False.
    # Phase 145 (values.py P138_SHADOW): in a hand frame (EPS flag, driver_pressed, raw |torque| >= FAST_RETURN_NM) not
    # more than the pre-138 clone: wire distance from the wheel, gain, gain x distance. Kill: P138_SHADOW = False.
    # (not gated on TX_GOVERNOR: with that kill the gain caps still apply; only the wire bound needs the governor's window)
    _p138_on = bool(ccnc_lka_alt and wire_active and effective_lat_active)
    gain_tx, _wire_p = self._p145_guard(gain_tx, wire_tx, _hand_any,
                                        steer_angle_safe, _gov_can, _ws_prev, _wf_prev,
                                        bool(getattr(CS, "tx_rejected", False)), _p138_on)
    if _wire_p != wire_tx:
      wire_tx = _wire_p
      self.wire_fade_on = wire_tx != tx_angle   # the panda's reference next frame is this angle (the Phase 106 path)
      self.wire_sent_last = wire_tx
    # Phase 151 (values.py RAIN_POSTFILTER): everything above is the normal (dry) path, rain or not. The rain output stage:
    # the wire slew / slip hold (only slower, never further from the wheel than the normal wire), then the Phase 133 gain
    # limit and the gain-force limit of a panda-window fallback, then the Phase 148 / 150 freeze (all min). The normal
    # chain (wire_sent_last / wire_fade_on) and wire_tx_hist keep the normal wire.
    _wire_norm, _rpf_glim = wire_tx, None
    # the capacitive HOD state (Phase 99): an auxiliary input only - it stretches the Phase 148 freeze onset and, in rain,
    # counts as a hand for the slew's unwind exemption (a hand keeps the slew on: slower only); it never raises authority
    _hod_in = int(getattr(CS, 'hod_state', -1))
    if CarControllerParams.RAIN_POSTFILTER:
      self.hcf_pre = gain_tx if gain_tx is not None else 0.0   # the normal path's gain (Phase 145 compares this)
      _l_norm = 0
      if _gov_can is not None:
        _l_norm = _gov_can[2] if (not _wf_prev or bool(getattr(CS, "tx_rejected", False))) else int(round(_ws_prev * 10.0))
      _gs_dry = grip_start_dry
      if _gs_dry is None:  # no camera message or a different platform
        _gs_dry = float(_interp(v_ego_safe * CV.MS_TO_KPH, CarControllerParams.ACIGAIN_GRIP_START_SPEEDS_KPH,
                                CarControllerParams.ACIGAIN_GRIP_START_V))
      _rpf_hand = bool(_hand_any or 1 <= _hod_in <= 4 or driver_tq >= _gs_dry)
      _hs = getattr(self._cc_sp, 'slipHoldSide', 0)
      try:
        _hs = int(_hs)
      except (TypeError, ValueError):
        _hs = 0
      wire_tx, _rpf_glim = self._rain_wire_filter(wire_tx, gain_tx, steer_angle_safe, _gov_can, _l_norm,
                                                  bool(getattr(CS, "tx_rejected", False)),
                                                  bool(ccnc_lka_alt and wire_active and effective_lat_active),
                                                  v_ego_safe, _hs, _rpf_hand)
    gain_tx = self._rain_climb_limit(gain_tx, bool(ccnc_lka_alt and wire_active))
    if _rpf_glim is not None and gain_tx is not None and gain_tx > _rpf_glim:
      gain_tx = _rpf_glim         # Phase 151: panda-window fallback - force not above the normal one (min, before the freeze)
    # Phase 148 (values.py HOLD_CLIMB_FREEZE): no gain rise while a hand holds against op below the press threshold. The
    # final min, after every other cap, the Phase 145 guard and the Phase 133 rain limit, so every one of them (and their
    # state: p138_cap, rain_lim_last) runs exactly as without it and the message gain is never above it. The Phase 145
    # clones do not run it and their convergence check reads hcf_pre (_P148_HCF). Kill: False. Phase 150
    # (HOLD_CLIMB_SOFT): at most ~20 % below the gain without it and back to it within 0.2 s of the let-go. Phase 152
    # (HOLD_CLIMB_SOFT_FLAT): the level is fixed at the onset (0.8 x the gain sent before it) and never rises while held.
    if not CarControllerParams.RAIN_POSTFILTER:
      self.hcf_pre = gain_tx if gain_tx is not None else 0.0
      _g_in = gain_tx
      gain_tx = self._hold_climb_freeze(gain_tx, bool(ccnc_lka_alt and wire_active and effective_lat_active),
                                        steer_torque_safe, tx_angle - steer_angle_safe, bool(CS.out.steeringPressed),
                                        _hod_in)
      if CarControllerParams.HOLD_CLIMB_COUNTS:   # Phase 204: the count-form instance, from the same inputs
        self._hold_climb_counts(_g_in, bool(ccnc_lka_alt and wire_active and effective_lat_active),
                                steer_torque_safe, tx_angle - steer_angle_safe, bool(CS.out.steeringPressed), _hod_in)
    else:
      # Phase 151: the freeze runs on the normal path exactly as dry (its gain in, the gain it would have sent last frame,
      # no rain rate), so its stateful release never reads the rain-limited gain (design check B2) and the Phase 152 onset
      # level (hcf_flat) is 0.8 x the normal gain it sent the frame before (as dry); its result is one
      # more min on the rain-limited gain: the message gain = min(normal final gain, rain output stages).
      _sv = (self.aci_gain_wire, self.rain_lim_rate)
      self.aci_gain_wire, self.rain_lim_rate = self.hcf_norm_last, None
      _g_norm = self._hold_climb_freeze(self.hcf_pre if gain_tx is not None else None,
                                        bool(ccnc_lka_alt and wire_active and effective_lat_active),
                                        steer_torque_safe, tx_angle - steer_angle_safe, bool(CS.out.steeringPressed),
                                        _hod_in)
      if CarControllerParams.HOLD_CLIMB_COUNTS:   # Phase 204: the count-form instance, from the same inputs (no rain rate)
        self._hold_climb_counts(self.hcf_pre if gain_tx is not None else None,
                                bool(ccnc_lka_alt and wire_active and effective_lat_active),
                                steer_torque_safe, tx_angle - steer_angle_safe, bool(CS.out.steeringPressed), _hod_in)
      self.aci_gain_wire, self.rain_lim_rate = _sv
      self.hcf_norm_last = _g_norm if _g_norm is not None else 0.0
      if gain_tx is not None and _g_norm is not None and _g_norm < gain_tx:
        gain_tx = _g_norm
      gain_tx = self._rain_hold_ratchet(gain_tx, bool(ccnc_lka_alt and wire_active and effective_lat_active))
    self.aci_gain_wire = gain_tx if gain_tx is not None else 0.0
    # Phase 155 (values.py MDPS_ZERO_COMP): the MDPS zero-offset shift, a post-step on the message only (review r1:
    # aci_gain_wire above stays HEAD's, so nothing upstream sees the shift or its gain cut)
    _cc_gain, _cc_resync = gain_tx, self.mzc_resync   # (read before the shift's step lowers / clears them)
    gain_tx, bus_tx = self._mdps_zero_comp(CS, gain_tx, wire_tx, steer_angle_safe, _mz_s2, _gov_can, fr_grip, _tqa,
                                           bool(ccnc_lka_alt and wire_active and effective_lat_active))
    # Phase 162 (values.py CMD_CATCHUP): the trend catch-up step (then only the Phase 176 gain lift and the Phase 172 envelope
    # step). Everything above is the build with
    # the switch off, so a hard hand frame carries at most that build's gain and gain x |bus - wheel|.
    gain_tx, bus_tx = self._cmd_catchup_bus(CS, _cc_gain, wire_tx, gain_tx, bus_tx, steer_angle_safe, _mz_s2, _gov_can,
                                            fr_grip, _tqa, bool(ccnc_lka_alt and wire_active and effective_lat_active),
                                            _cc_resync)
    self.mzc_gain_sent = gain_tx if gain_tx is not None else 0.0
    # Phase 176 (values.py ACCEL_YIELD_CURVE_*): every state above is the build's (the 43b path). On a frame that is not a
    # hand frame, while the kept path is above it, the message carries the kept path's gain - only where nothing above
    # lowered or lifted the gain this frame and no cap / climb-back of the chain is engaged. A hand frame (every strict
    # frame) sends the build's message exactly.
    if CarControllerParams.ACCEL_YIELD_CURVE_KEEP:
      gain_tx = self._ay_lift(gain_tx, bool(ccnc_lka_alt and wire_active and effective_lat_active))
      self.ay_msg_last = gain_tx if (gain_tx is not None and ccnc_lka_alt and wire_active and effective_lat_active) else None
    # Phase 184 (values.py POST_STEP_CUT_RISE): the climb back after either post-step's gain cut, in one place - only on
    # frames with no hand by any test, while a climb-back above is engaged; it reads the chain and writes nothing it
    # reads (ay_msg_last above stays the build's), so every hand frame (every strict frame) sends the build's message.
    if CarControllerParams.POST_STEP_CUT_RISE > 0.0:
      gain_tx = self._post_cut_rise(gain_tx, _cc_gain, bool(ccnc_lka_alt and wire_active and effective_lat_active), fr_grip,
                                    _tqa, _mz_s2 is not None and math.isfinite(_mz_s2) and math.isfinite(steer_angle_safe))
    # Phase 213 (values.py MDPS_ZERO_CUT_HARD_ONLY): the zero-offset step's gain cut only through hard frames - after
    # the Phase 184 lift, the same place and the same contract (it reads the chain and writes nothing the chain reads),
    # so every hard frame (every strict frame) sends the message of the build with the switch off.
    if CarControllerParams.MDPS_ZERO_CUT_HARD_ONLY:
      gain_tx = self._zero_cut_hard_only(gain_tx, _cc_gain, bool(ccnc_lka_alt and wire_active and effective_lat_active),
                                         fr_grip, _tqa,
                                         _mz_s2 is not None and math.isfinite(_mz_s2)
                                         and math.isfinite(steer_angle_safe))
    # Phase 220 (values.py LFA_RETURN_RISE): the way back after the car's own factory LFA - the last lift, on hands-off frames
    if CarControllerParams.LFA_RETURN_RISE > 0.0:
      gain_tx = self._lfa_return_rise(gain_tx, lfa_state, bool(ccnc_lka_alt and wire_active and effective_lat_active
                                                               and not blinker_on), fr_grip, _tqa)
    # Phase 183 (values.py LANE_AVOID_RELEASE_OFF_WIRE): the avoidance release's withheld share on the bus angle - after the
    # lift (its record above stays the build's) and before Phase 172's step. A hand takes the add off; where the panda
    # window cannot take it off in that frame, the last step below lowers the gain by the force ratio.
    _lg_gain, _lg_bus = gain_tx, bus_tx   # Phase 205 (log only): the message entering the two last steps
    _pac_b0 = bus_tx   # (Phase 203: the chain's own bus angle, before the two angle steps below)
    gain_tx, bus_tx = self._lane_avoid_bus(CS, gain_tx, bus_tx, steer_angle_safe, _mz_s2, _gov_can, fr_grip, _tqa,
                                           bool(ccnc_lka_alt and wire_active and effective_lat_active))
    if ccnc_lka_alt and wire_active:
      self.gw_tx_hist.append(float(tx_angle))
      self.wire_tx_hist.append(float(_wire_norm))               # Phase 106: the relay check accepts either history
      if CarControllerParams.RAIN_POSTFILTER and self.p145_kind is None:
        self.rpf_tx_hist.append(float(wire_tx))                 # Phase 151: ... and the angles really sent
    else:
      self.gw_tx_hist.clear()
      self.wire_tx_hist.clear()
      self.rpf_tx_hist.clear()
    # Phase 172 (values.py TX_ENVELOPE_PASSIVE): the last step of the build's bus frame - a frame the panda has to drop at
    # the envelope goes out passive (the packer: LKAS_ANGLE_ACTIVE=1, gain 0, STEERING_ANGLE_2)
    self.txl_passive = self._tx_envelope_passive(bus_tx, bool(ccnc_lka_alt and wire_active and lkas_alt_cam_msg is not None),
                                                 _gov_can, meas_angle_for_panda, v_ego_safe, _rej_in, _txl_prev)
    # Phase 182 (values.py CORNER_PRETURN_OFF_WIRE): the corner pre-turn add off the bus angle on frames that are not hand
    # frames - after every step above (Phase 172's included), which all ran as with the switch off; a hand frame carries
    # that build's message (or, where the panda window cannot reach it in one frame, a lower gain and force).
    gain_tx, bus_tx = self._preturn_off_wire(CS, gain_tx, bus_tx, steer_angle_safe, _mz_s2, _gov_can, _hand_any,
                                             bool(ccnc_lka_alt and wire_active and effective_lat_active
                                                  and lkas_alt_cam_msg is not None and not self.txl_passive))
    # Phase 203 (values.py PULL_AWAY_CUT): the last step, on the message gain only - within PULL_AWAY_CUT_ARM_FRAMES of a
    # press (EPS flag, driver_pressed) or a wheel-outrun passive frame, and with a hand frame (_hand_any) now or within
    # PULL_AWAY_CUT_BRIDGE_FRAMES, the gain is 0 where the chain's own angle and the angle sent stand a degree or more
    # beyond the wheel, a degree or more away from the upper request or with the request anchored on the wheel. After
    # that the gain comes back by steps that add PULL_AWAY_CUT_FORCE_STEP_C to gain x |angle sent - wheel| a frame at
    # most (and PULL_AWAY_CUT_GAIN_STEP to the gain; toward the request never slower than the chain's own rise cap);
    # past the bridge nothing is cut, and in rain no cut starts. Everything above ran as with the switch off; the bus
    # angle comes back as it went in (the pair of the two steps above).
    # Order: this step first, then the Phase 204 cap below (one more min on the same gain; neither reads the other's
    # state, so this step sees exactly the gain it sees with HOLD_CLIMB_COUNTS off), then the Phase 205 record.
    gain_tx, bus_tx = self._pull_away_cut(gain_tx, bus_tx, _pac_b0, op_curv_safe, steer_angle_safe, _mz_s2, heavy_grip_anchor, fr_grip,
                                          _hand_any, bool(ccnc_lka_alt and wire_active and effective_lat_active
                                                          and lkas_alt_cam_msg is not None and not self.txl_passive), v_ego_safe)
    # Phase 204 (values.py HOLD_CLIMB_COUNTS): the cap of the count-form freeze instance, the last min on the message
    # gain - after every step above, which all ran as with the switch off and none of which reads it; the bus angle is
    # not touched. The message gain is min(the gain with the switch off, that cap) on every frame. Kill: False (the cap
    # stays None). Not in a Phase 145 clone (it never runs the freeze; the cap it was copied with is not its own).
    self.hcc_bound = False
    if (CarControllerParams.HOLD_CLIMB_COUNTS and self.hcc_cap is not None and self.p145_kind is None
        and gain_tx is not None and gain_tx > self.hcc_cap + 1e-9):
      gain_tx, self.hcc_bound = self.hcc_cap, True
    # Phase 217 (values.py PRESS_FLOOR; owner's decision of 12-25, an exception to rule 1): the press floor, the last
    # step on the message - after every step above, which all ran as with the switch off and none of which reads it.
    # Within PRESS_FLOOR_ARM_FRAMES of a press, where the message above carries less than the floor (an active frame
    # riding the wheel with gain near 0, or the wheel-outrun passive frame), the frame goes out active with the floor
    # gain and a bus angle that leans from the wheel toward the request by a bounded amount. Not with a blinker / lane
    # change, below PRESS_FLOOR_MIN_KPH, beyond PRESS_FLOOR_MAX_WHEEL_DEG, in rain, or in any lat-inactive frame but the angle latch's (Phase 219).
    _pf_latch = False
    if CarControllerParams.PRESS_FLOOR and self.p145_kind is None:
      # Phase 219 (values.py PRESS_FLOOR_LATCH): also on a frame that is passive because of the angle latch and nothing
      # else. Such a frame that carries the floor is packed as an ordinary lat-active frame (pf_latch below); the latch,
      # its anchors, its exit and the paused indication run on unchanged.
      _pf_latch = bool(CarControllerParams.PRESS_FLOOR_LATCH and solo and ccnc_lka_alt and ap_passive and CC.latActive
                       and apply_steer_req and not self.was_in_reverse and not in_passthrough and not cam_stale_tripped
                       and not fault_lfa_bool and not vm_reject_persistent and not self.parking_mode_active
                       and not self.lat_ungranted and CarControllerParams.TX_GOVERNOR and lkas_alt_cam_msg is not None
                       and not self.lgl_drop)
      gain_tx, bus_tx, wire_active = self._press_floor(
        CS, bool(CC.latActive), gain_tx, bus_tx, bool(wire_active and not self.txl_passive and lkas_alt_cam_msg is not None),
        bool(ccnc_lka_alt and (effective_lat_active or _pf_latch) and lkas_alt_cam_msg is not None and not self.txl_passive
             and self.lgl_yield is None),   # (Phase 264: the floor would hold the wheel out while it unwinds by itself)
        _turn_any, fr_grip, bool(_hand_strict or self.fr_falling), _hand_any, _tqa,
        op_curv_safe if self.lgl_aim is None else self.lgl_aim, steer_angle_safe, _mz_s2,   # (Phase 264: the led bus angle)
        self._press_floor_window(v_ego_safe) if (_pf_latch and _gov_can is None) else _gov_can,
        meas_angle_for_panda, v_ego_safe * CV.MS_TO_KPH, wire_active)
      _pf_latch = bool(_pf_latch and wire_active)
    # Phase 221 (controlsd LANE_AVOID_FIRST): the last step on the message - while the model avoids, the lane share off the
    # bus again on frames without a hand. Everything above ran as without it; a hand frame carries that message or, where
    # the panda window cannot reach it in one frame, a lower gain and force. Nothing is written without a part to take off.
    if self.p145_kind is None and ccnc_lka_alt:
      _af_act = bool(wire_active and not self.txl_passive and lkas_alt_cam_msg is not None)
      gain_tx, bus_tx = self._avoid_first_off_wire(
        CS, gain_tx, bus_tx, steer_angle_safe, _mz_s2, self._press_floor_window(v_ego_safe) if (_pf_latch and _gov_can is None) else _gov_can,
        _hand_any, bool(getattr(self, 'pf_on', False) or getattr(self, 'pf_last_c', None) != getattr(self, 'pf_base_c', None)), _af_act)
      # Phase 263 (values.py HAND_LANE_GAP_ON_WIRE / HAND_LANE_GAP_RELIEF): the last step on the message - what the
      # hand-lane gap (controlsd HAND_LANE_GAP) took off beyond its own meaning goes back on the bus angle. Everything
      # above ran as without it; a strict frame carries at most that message's gain and gain x |bus - wheel|.
      if CarControllerParams.HAND_LANE_GAP_ON_WIRE or CarControllerParams.HAND_LANE_GAP_RELIEF:
        gain_tx, bus_tx = self._hand_lane_gap_wire(
          CS, gain_tx, bus_tx, tx_angle, _hlg_wire, _press_fade, steer_torque_safe, steer_angle_safe, _mz_s2, _gov_can, fr_grip,
          _turn_any, bool(_pf_latch or getattr(self, 'pf_on', False) or getattr(self, 'pf_last_c', None) != getattr(self, 'pf_base_c', None)), _af_act)
      # Phase 325 (values.py LETGO_HOLD_*): the first stage of Phase 264's let-go window, on the finished message - after a
      # let-go in a bend the gain first, the bus angle near the wheel. With the window's own state, speed and blinker age.
      if CarControllerParams.LETGO_HOLD_FIRST and CarControllerParams.LETGO_LIFT:
        gain_tx, bus_tx = self._letgo_hold_first(
          CS, gain_tx, bus_tx, steer_angle_safe, _mz_s2, self._press_floor_window(v_ego_safe) if (_pf_latch and _gov_can is None) else _gov_can,
          _hand_any, _turn_any or bool(_pf_latch or self.rain_active or self.lgl_bl_age <= CarControllerParams.LETGO_LIFT_BLINKER_FRAMES), _ap_kph, _af_act)
      # Phase 319 (values.py GRAB_GAIN_FALL): the last step on the message, on the gain only - a driver who takes the wheel
      # against op meets the yield target within a few frames instead of the slow fall before the EPS flag. Never above the
      # message it gets; a blinker / lane-change frame carries that message, but for the hand-over of a cap that stood when
      # it started (Phase 326). Nothing above reads its state.
      if CarControllerParams.GRAB_GAIN_FALL:
        gain_tx = self._grab_gain_fall(gain_tx, bus_tx, _af_act, _ggf_yield, steer_torque_safe, steer_angle_safe, _mz_s2,
                                       _turn_any, fr_grip,
                                       int(bool(CS.out.leftBlinker or CC.leftBlinker)) - int(bool(CS.out.rightBlinker or CC.rightBlinker)),
                                       bool(CC.latActive))
    # Phase 327 (values.py OUTPUT_CHECK): after the last step, the last look at the two values of an active frame before
    # the log lines below and the packer read them. A value the message cannot carry (not a number, an angle beyond the
    # limit, a gain outside 0..1) sends this frame passive at the wheel angle with gain 0; the device shows the request
    # as paused (PR_OUTPUT). No state of the chain is written. Not in a Phase 145 clone (its own test is below).
    _oc_wire = wire_active and not self.txl_passive
    if (CarControllerParams.OUTPUT_CHECK and self.p145_kind is None and ccnc_lka_alt and lkas_alt_cam_msg is not None and _oc_wire
        and not _output_ok(bus_tx, gain_tx if gain_tx is not None else lkas_alt_cam_msg["ADAS_ACIAnglTqRedcGainVal"],
                           self.params.ANGLE_LIMITS.STEER_ANGLE_MAX)):
      self.oc_faults += 1
      if self.oc_faults == 1:
        carlog.error(f"LKAS_ALT output check: angle {bus_tx!r} gain {gain_tx!r} not sent, passive frame (first; later ones are only counted)")
      _oc_wire, gain_tx, bus_tx = False, 0.0, meas_angle_for_panda
      self.lat_passive_indicated, self.lat_passive_reason = True, PR_OUTPUT
    if self.p145_kind is None:
      # Phase 205 (log only, card.py -> carStateSP): the gain entering the post-steps (the controller's own, after the
      # Phase 107 / 120 ratio, the handover and the freeze), after the zero-offset and catch-up steps, entering the two
      # last steps and in the message (after the Phase 203 cut and the Phase 204 cap above; 0 in a passive frame; the
      # packer's rounding), and why it is held down. Nothing reads either value. The Phase 203 cut has no bit here (none
      # is free): it is MZF_PULL in mdps_zero_flags, on the same frame.
      _lg_sent = 0.0
      if lkas_alt_cam_msg is not None and wire_active and not self.txl_passive:
        _lg_sent = gain_tx if gain_tx is not None else lkas_alt_cam_msg["ADAS_ACIAnglTqRedcGainVal"]
      _lg = 0
      for _lg_i, _lg_v in enumerate((self.aci_gain_wire, self.mzc_gain_sent, _lg_gain, _lg_sent)):
        if _lg_v is not None and _lg_v == _lg_v:
          _lg |= max(0, min(int(math.floor(_lg_v / 0.004 + 0.5)), 250)) << (8 * _lg_i)
      self.gain_log[0] = _lg
      _lg = _lg_taper if (self.frames_since_apply_anchor and wire_active and effective_lat_active) else 0
      if self.ay_msg_last is not None and self.ay_msg_last > self.mzc_gain_sent + 1e-9:
        _lg |= GC_KEEP
      if self.pto_lag:
        _lg |= GC_LAST_LOW | self._last_cut_why(_lg_bus, bus_tx, steer_angle_safe, _mz_s2, _mz_s2 is not None
                                                and math.isfinite(_mz_s2) and math.isfinite(steer_angle_safe))
      if self.la_gain_cap is not None or (self.la_lag and self.pto_lag) or getattr(self, 'af_cap', None) is not None:
        _lg |= GC_SHARE
      if self.wire_gain_cap is not None:
        _lg |= GC_P107
      if self.mzc_gain_cap is not None:
        _lg |= GC_ZERO
      if self.cc_lag:
        _lg |= GC_CATCHUP
      if self.fr_after:
        _lg |= GC_FR_AFTER
      if self.pcr_lifted or getattr(self, 'mzc_hard_lift', False):   # (Phase 213: its lift is a lift too)
        _lg |= GC_LIFT
      if self.hcf_on:
        _lg |= HB_FREEZE_ON
      if self.txl_passive:
        _lg |= GC_ENVELOPE
      if self.hcc_bound:
        _lg |= GC_HOLD_COUNTS
      # Phase 214 (log only, values.py HAND_CONF_LOG; card.py -> carStateSP.handConfidence / handShadowGain / handTorqueEma
      # / handHoldGain): the hand confidence with memory and the two gains its law would send, next to the gain sent
      # (_lg_sent).
      # Nothing reads hand_log and no message changes. Kill: False (the attribute is never set).
      if CarControllerParams.HAND_CONF_LOG:
        if getattr(self, 'hand_log', None) is None:
          self.hand_log = ([0.0, 0.0, 0.0, 0, 0.0, 0, 0, int(CarControllerParams.HAND_CONF_HOLD_AFTER_FRAMES) + 1]
                           + [0.0] * int(CarControllerParams.HAND_CONF_HOLD_BLOCKS))
        _hand_conf_step(self.hand_log, steer_torque_safe, _hand_any, _lg_sent,
                        bool(lkas_alt_cam_msg is not None and wire_active and not self.txl_passive))
      self.gain_log[1] = _lg
    if self.p145_kind is not None and ccnc_lka_alt:
      # Phase 145 clone: its messages are discarded (_p145_run), only its state is read, so it does not pack LKAS_ALT.
      # It still fails as packing would: on a non-finite angle or gain of the frame (the values packed as floats).
      _aa = bool(wire_active)
      if lkas_alt_cam_msg is not None:
        _ang = bus_tx if _aa else meas_angle_for_panda
        _g = (gain_tx if gain_tx is not None else lkas_alt_cam_msg["ADAS_ACIAnglTqRedcGainVal"]) if _aa else 0.0
      else:
        _ang, _g = meas_angle_for_panda, 0.0
      if not (math.isfinite(_ang) and math.isfinite(_g)):
        raise ValueError("non-finite LKAS_ALT value")
    else:
      can_sends.extend(hyundaicanfd.create_steering_messages(self.packer, self.CP, self.CAN, CC.enabled, bool(effective_lat_active or _pf_latch), apply_torque, self.lkas_icon,
                                                           apply_angle=bus_tx, lkas_alt_cam_msg=lkas_alt_cam_msg,
                                                           wire_active=_oc_wire,
                                                           mads_lka_icon=mads_lka_icon,
                                                           effective_aci_gain=gain_tx,
                                                           mads_force_assist=bool(mads_enabled and ccnc_lka_alt),
                                                           cam_invalid=bool(cam_stale_tripped or fault_lfa_bool),
                                                           lfa_sync_pulse=lfa_sync_pulse,
                                                           meas_angle=meas_angle_for_panda))

    # prevent LFA from activating on LKA steering cars by sending "no lane lines detected" to ADAS ECU
    # CCNC cars (including the HDA2-ALT + CCNC angle-control platform):
    # pass through camera's lane lines so ADAS DRV accepts LKAS_ALT
    if self.frame % 5 == 0 and lka_steering and getattr(CS, 'lfa_block_msg', None):
      suppress_lanes = not bool(self.CP.flags & HyundaiFlags.CCNC)
      force_lanes = not suppress_lanes and bool(CC.latActive)
      can_sends.append(hyundaicanfd.create_suppress_lfa(self.packer, self.CAN, CS.lfa_block_msg,
                                                        self.CP.flags & HyundaiFlags.CANFD_LKA_STEER_MSG_ALT,
                                                        suppress_lanes=suppress_lanes,
                                                        override_counter=self.suppress_lfa_counter,
                                                        force_lanes=force_lanes))
      self.suppress_lfa_counter = (self.suppress_lfa_counter + 1) & 0xFF

    # LFA and HDA icons
    # Non-HDA2 CCNC cars get our create_ccnc() frame so we can render
    # HDP / LFA icons consistently with op state.
    # HDA2-ALT + CCNC: leave 0x161/0x162 entirely to the stock publisher
    # to avoid a dual-publisher fault on bus 1.
    if self.frame % 5 == 0 and (not lka_steering or lka_steering_long):
      if ccnc_non_hda2:
        op_driving = bool(ccnc_lka_alt and CC.latActive)
        can_sends.extend(hyundaicanfd.create_ccnc(self.packer, self.CAN, self.CP.openpilotLongitudinalControl, CC.enabled, CC.hudControl, CC.leftBlinker,
                                                  CC.rightBlinker, CS.msg_161, CS.msg_162, CS.msg_1b5, CS.is_metric, CS.out, CS.main_cruise_enabled,
                                                  self.lfa_icon, op_driving=op_driving))
      else:
        can_sends.append(hyundaicanfd.create_lfahda_cluster(self.packer, self.CAN, CC.enabled, self.lfa_icon))

    # blinkers
    if lka_steering and _flags & _F_BLINKERS:
      can_sends.extend(hyundaicanfd.create_spas_messages(self.packer, self.CAN, CC.leftBlinker, CC.rightBlinker))

    # F3: HDA2-ALT + CCNC platform NEVER does openpilot longitudinal —
    # factory SCC handles it. Guard against misconfig that would TX
    # SCC_CONTROL (0x1A0) on E-CAN, colliding with the factory SCC ECU.
    if self.CP.openpilotLongitudinalControl and not ccnc_lka_alt:
      if lka_steering:
        can_sends.extend(hyundaicanfd.create_adrv_messages(self.packer, self.CAN, self.frame))
      elif not ccnc_non_hda2:
        can_sends.extend(hyundaicanfd.create_fca_warning_light(self.packer, self.CAN, self.frame))
      if self.frame % 2 == 0:
        can_sends.append(hyundaicanfd.create_acc_control(self.packer, self.CAN, CC.enabled, self.accel_last, accel, stopping, CC.cruiseControl.override,
                                                         set_speed_in_units, hud_control, self.lead_data, CS.main_cruise_enabled, self.tuning,
                                                         CS.cruise_info if ccnc_non_hda2 else None))
        self.accel_last = accel
    else:
      # button presses
      if (self.frame - self.last_button_frame) * DT_CTRL > 0.25:
        # cruise cancel
        if CC.cruiseControl.cancel:
          # Here we send ACC message to cancel, not buttons. Don't delay
          if self.CP.flags & HyundaiFlags.CANFD_ALT_BUTTONS:
            # F3 (cont.): HDA2-ALT + CCNC must NOT TX SCC_CONTROL (0x1A0)
            # for ACC cancel — factory SCC natively publishes on bus 1.
            if not ccnc_lka_alt:
              can_sends.append(hyundaicanfd.create_acc_cancel(self.packer, self.CP, self.CAN, CS.cruise_info))
              self.last_button_frame = self.frame
          else:
            for _ in range(20):
              can_sends.append(hyundaicanfd.create_buttons(self.packer, self.CP, self.CAN, CS.buttons_counter + 1, Buttons.CANCEL))
            self.last_button_frame = self.frame

        # cruise standstill resume
        elif CC.cruiseControl.resume:
          if self.CP.flags & HyundaiFlags.CANFD_ALT_BUTTONS:
            # TODO: resume for alt button cars
            pass
          else:
            for _ in range(20):
              can_sends.append(hyundaicanfd.create_buttons(self.packer, self.CP, self.CAN, CS.buttons_counter + 1, Buttons.RES_ACCEL))
            self.last_button_frame = self.frame

    return can_sends
