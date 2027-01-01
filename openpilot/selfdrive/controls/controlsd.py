#!/usr/bin/env python3
import math
from functools import lru_cache
from numbers import Number

import numpy as np
from collections import deque

from openpilot.cereal import log
from opendbc.car.structs import car
import openpilot.cereal.messaging as messaging
from openpilot.common.constants import CV
from openpilot.common.params import Params
from openpilot.common.realtime import config_realtime_process, DT_CTRL, Priority, Ratekeeper
from openpilot.common.swaglog import cloudlog

from opendbc.car.car_helpers import interfaces
from opendbc.car.vehicle_model import VehicleModel
from opendbc.car.scalar import interp as _interp
from openpilot.selfdrive.controls.lib.drive_helpers import clip_curvature, MAX_CURVATURE
from openpilot.selfdrive.controls.lib.bsm_guard import BsmLaneGuard, BSM_LANE_GUARD_M, BSM_LANE_GUARD_MIN_PROB
from openpilot.selfdrive.controls.lib.lowconf_rate_cap import LowConfRateCap, LOWCONF_CAP_DPS, LOWCONF_RELEASE_DPS
from openpilot.selfdrive.controls.lib.lane_oneside import LaneOneSideGate
from openpilot.selfdrive.controls.lib.side_room import SideRoom
from openpilot.selfdrive.controls.lib.rain_guard import RainSlipGuard, RAIN_SLIP_YAW_MAX_AGE_S
from openpilot.selfdrive.controls.lib.latcontrol import LatControl
from openpilot.selfdrive.controls.lib.latcontrol_pid import LatControlPID
from openpilot.selfdrive.controls.lib.latcontrol_angle import LatControlAngle, STEER_ANGLE_SATURATION_THRESHOLD
from openpilot.selfdrive.controls.lib.latcontrol_curvature import LatControlCurvature
from openpilot.selfdrive.controls.lib.latcontrol_torque import LatControlTorque
from openpilot.selfdrive.controls.lib.longcontrol import LongControl
from openpilot.selfdrive.controls.lib.drive_helpers import PlanSmoother, PLAN_SMOOTH_HAND_NM   # Phase 323
from openpilot.selfdrive.modeld.modeld import LAT_SMOOTH_SECONDS
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.selfdrive.locationd.helpers import PoseCalibrator, Pose

from openpilot.sunnypilot.selfdrive.controls.controlsd_ext import ControlsExt

State = log.SelfdriveState.OpenpilotState
LaneChangeState = log.LaneChangeState
LaneChangeDirection = log.LaneChangeDirection


def _clip(v, lo, hi):
  """Scalar np.clip (NaN passes through)."""
  return lo if v < lo else (hi if v > hi else v)


# Phase 159. Disable for the original per-frame solve, separate P/F filters and independent hand integral.
LANE_CENTER_COMPACT = True


_LANE_X = tuple(ModelConstants.X_IDXS)


@lru_cache(maxsize=len(_LANE_X))
def _lane_fit_matrix(n: int) -> np.ndarray:
  """Quadratic least squares is linear in y. Solve once for each prefix of the standard model grid."""
  weights = np.polyfit(_LANE_X[:n], np.eye(n), 2)
  weights.setflags(write=False)
  return weights


class _ModelFrame:
  """Lazy, frame-local model geometry. Recompute speed-dependent commands at the control rate."""
  __slots__ = ("ref", "key", "fallback", "smoothed", "n", "_pos", "lane_min", "lane_max", "y_std", "lane_min_p",
               "_bsm", "lane_change_state", "lane_change_dir", "_lanes", "_psi", "_lfit", "turn_desire", "_k_ahead",
               "_inner", "_inner_why", "_width_limit", "_preview")
  _UNSET = object()

  def __init__(self, model_v2, key):
    self.ref = model_v2; self.key = key
    self.fallback = model_v2.action.desiredCurvature
    self.smoothed = False                # Phase 323: fallback is the plan smoother's
    self.n = len(model_v2.position.x)
    self._pos = None
    self._bsm = self._lanes = _ModelFrame._UNSET
    self._psi = _ModelFrame._UNSET   # Phase 78
    self._lfit = _ModelFrame._UNSET  # Phase 82
    self._k_ahead = _ModelFrame._UNSET   # Phase 186
    self._width_limit = None
    self._preview = {}                   # Phase 265: lane_preview results of this model frame by distance
    self._inner = {}                     # Phase 189
    self._inner_why = {}                 # Phase 198 (log only)
    probs = getattr(model_v2, "laneLineProbs", [])
    self.lane_min = min(float(probs[1]), float(probs[2])) if len(probs) >= 4 else 1.0
    self.lane_max = max(float(probs[1]), float(probs[2])) if len(probs) >= 4 else 1.0   # Phase 49
    self.lane_min_p = min(float(probs[1]), float(probs[2])) if len(probs) >= 3 else 0.0
    y_std_list = getattr(model_v2.position, "yStd", [])
    self.y_std = float(y_std_list[5]) if len(y_std_list) > 5 else 0.0
    meta = getattr(model_v2, "meta", None)
    self.lane_change_state = meta.laneChangeState if meta is not None else LaneChangeState.off
    self.lane_change_dir = meta.laneChangeDirection if meta is not None else LaneChangeDirection.none
    ds = getattr(meta, "desireState", None) if meta is not None else None   # Phase 107: turnLeft / turnRight
    try:
      self.turn_desire = max(float(ds[1]), float(ds[2])) if ds is not None and len(ds) >= 3 else 0.0
    except (TypeError, ValueError):
      self.turn_desire = 0.0

  @property
  def position(self):
    if self._pos is None:
      pos = self.ref.position
      self._pos = np.fromiter(pos.x, dtype=np.float64), np.fromiter(pos.y, dtype=np.float64)
    return self._pos

  @property
  def psi_plan(self):
    """Phase 78: plan heading on ModelConstants.T_IDXS; None = missing, short or non-finite."""
    if self._psi is _ModelFrame._UNSET:
      self._psi = None
      try:
        psi = np.fromiter(self.ref.orientation.z, dtype=np.float64)
        if len(psi) == len(_PLAN_T_IDXS) and np.all(np.isfinite(psi)):
          self._psi = psi
      except (AttributeError, TypeError, ValueError):
        pass
    return self._psi

  @property
  def k_ahead(self):
    """Phase 186: the plan's curvature (orientationRate z / velocity) that is largest in size over the next
    LANE_AVOID_WITHHELD_AHEAD_S; None = missing, short or non-finite."""
    if self._k_ahead is _ModelFrame._UNSET:
      self._k_ahead = None
      try:
        wz = np.fromiter(self.ref.orientationRate.z, dtype=np.float64)
        vx = np.fromiter(self.ref.velocity.x, dtype=np.float64)
        if len(wz) == len(vx) == len(_PLAN_T_IDXS):
          k = (wz / np.maximum(vx, 1.0))[_PLAN_T_IDXS <= LANE_AVOID_WITHHELD_AHEAD_S]
          if np.isfinite(k).all():
            self._k_ahead = float(k[int(np.argmax(np.abs(k)))])
      except (AttributeError, TypeError, ValueError):
        pass
    return self._k_ahead

  def lane_preview(self, dist):
    """Phase 73c: (lane-centre y at the car, lane-centre y at dist, plan y at dist, lane width at the car, lane width at
    dist) from the two inner lane lines and the plan position; None = unreadable / non-finite / plan too short."""
    if self._lanes is _ModelFrame._UNSET:
      self._lanes = None
      try:
        lls = getattr(self.ref, "laneLines", [])
        left, right = lls[1], lls[2]
        xl, yl, xr, yr = (np.fromiter(a, dtype=np.float64) for a in (left.x, left.y, right.x, right.y))
        px, py = self.position
        if (len(xl) == len(yl) and len(xr) == len(yr) and len(px) == len(py)
            and all(len(a) >= 5 and np.isfinite(a).all() for a in (xl, yl, xr, yr, px, py))):
          l0, r0 = float(np.interp(0.0, xl, yl)), float(np.interp(0.0, xr, yr))
          self._lanes = xl, yl, xr, yr, px, py, 0.5 * (l0 + r0), r0 - l0
      except (IndexError, AttributeError, TypeError, ValueError):
        self._lanes = None
    if self._lanes is None:
      return None
    pv = self._preview.get(dist)   # Phase 265: the same frame and distance are asked for several times a step
    if pv is not None:
      return pv
    xl, yl, xr, yr, px, py, centre, width = self._lanes
    if not (px[-1] >= dist and xl[-1] >= dist and xr[-1] >= dist):
      return None
    # The two inner lines at the car were already interpolated when loading the frame.
    if dist == 0.0:
      ahead, end_width = centre, width
    else:
      ld, rd = float(np.interp(dist, xl, yl)), float(np.interp(dist, xr, yr))
      ahead, end_width = 0.5 * (ld + rd), rd - ld
    pv = self._preview[dist] = (centre, ahead, float(np.interp(dist, px, py)), width, end_width)
    return pv

  def width_consistent(self, dist):
    """Phase 223. Check all intervening lane knots, once per model frame, after lane_preview.
    Between consecutive knots on the combined grid the width is linear. The caller checks both endpoints.
    A split or pinch that ends before the preview point must not become a new centring reference.
    """
    if self._width_limit is None:
      xl, yl, xr, yr, _, _, _, w0 = self._lanes
      if not ((np.diff(xl) > 0).all() and (np.diff(xr) > 0).all()):
        self._width_limit = 0.0
      else:
        if np.array_equal(xl, xr):
          x, width = xl, yr - yl
        else:
          x = np.union1d(xl, xr)
          width = np.interp(x, xr, yr) - np.interp(x, xl, yl)
        lo = max(LANE_INNER_WIDTH_M[0], w0 * (1.0 - LANE_CENTER_WIDTH_RATIO))
        hi = min(LANE_CENTER_WIDTH_M[1], w0 * (1.0 + LANE_CENTER_WIDTH_RATIO))
        bad = np.flatnonzero((x > 0.0) & ((width < lo) | (width > hi)))
        self._width_limit = float(x[bad[0]]) if bad.size else math.inf
    return dist < self._width_limit

  def inner_short(self, side, v):
    """Phase 189: (how far the car stands outside of the lane centre (m), [how much the planned distance car side - inner
    line falls short of the wanted one at LANE_INNER_T_S (m, + = too close)]) for a curve to the right (side 1) or left
    (-1), at the speed v of the first call in this model frame; None = lines / plan unreadable or too short, a lane width
    out of LANE_INNER_WIDTH_M or one that opens or closes, a plan that leaves the lane over the inner line."""
    if side not in self._inner:
      self._inner[side] = None
      why = LIS_UNUSABLE                   # Phase 198: why there is none (log only)
      if self._lanes is _ModelFrame._UNSET:
        self.lane_preview(0.0)
      if self._lanes is not None:
        xl, yl, xr, yr, px, py = self._lanes[:6]
        x = np.array((0.0, *LANE_INNER_T_S)) * v
        if min(xl[-1], xr[-1], px[-1]) >= x[-1]:
          left, right = np.interp(x, xl, yl) + LANE_CENTER_BIAS_M, np.interp(x, xr, yr) + LANE_CENTER_BIAS_M
          width = right - left
          why = LIS_WIDTH
          if (LANE_INNER_WIDTH_M[0] <= width.min() and width.max() <= LANE_INNER_WIDTH_M[1]
              and np.abs(width / width[0] - 1.0).max() <= LANE_CENTER_WIDTH_RATIO):
            inner = right if side > 0 else -left
            room = inner[1:] - side * np.interp(x[1:], px, py) - LANE_INNER_HALF_WIDTH_M
            wanted = np.minimum(LANE_INNER_MARGIN_M, 0.5 * width[1:] - LANE_INNER_HALF_WIDTH_M)      # never past the centre
            why = LIS_LEAVES
            if room.min() >= -LANE_INNER_LEAVES_M:
              self._inner[side] = float(inner[0] - 0.5 * width[0]), (wanted - room).tolist()
              why = 0
      self._inner_why[side] = why
    return self._inner[side]

  def lane_fit(self, xf):
    """Phase 82: (lane-centre y at the car, heading, curvature) of a quadratic through the lane centre (two inner lines)
    over 0..xf m; None = unreadable / fewer than 3 points."""
    if self._lanes is _ModelFrame._UNSET:
      self.lane_preview(0.0)               # normally already read by the preview at speed
    if self._lanes is None:
      return None
    key = int(round(xf))
    if self._lfit is _ModelFrame._UNSET:
      self._lfit = {}
    if key not in self._lfit:
      xl, yl, xr, yr = self._lanes[:4]
      m = xl <= key + 1e-6
      x = xl[m]
      out = None
      if len(x) >= 3 and xr[-1] >= x[-1]:
        try:
          y = 0.5 * (yl[m] + np.interp(x, xr, yr))
          if LANE_CENTER_COMPACT and tuple(x) == _LANE_X[:len(x)]:
            c = _lane_fit_matrix(len(x)) @ y
          else:
            c = np.polyfit(x, y, 2)
          if np.all(np.isfinite(c)):
            out = (float(c[2]), float(c[1]), float(2.0 * c[0]))
        except (np.linalg.LinAlgError, ValueError):
          out = None
      self._lfit[key] = out
    return self._lfit[key]

  @property
  def bsm_lane(self):
    """Phase 37b BSM guard inputs (y_left, y_right, p_left, p_right); None = unreadable -> guard reset."""
    if self._bsm is _ModelFrame._UNSET:
      self._bsm = None
      try:
        lls = getattr(self.ref, "laneLines", [])
        probs = getattr(self.ref, "laneLineProbs", [])
        if len(lls) >= 3 and len(probs) >= 3 and len(lls[1].y) > 0 and len(lls[2].y) > 0:
          self._bsm = (float(lls[1].y[0]), float(lls[2].y[0]), float(probs[1]), float(probs[2]))
      except (IndexError, TypeError, ValueError):
        self._bsm = None
    return self._bsm


ACTUATOR_FIELDS = tuple(car.CarControl.Actuators.schema.fields.keys())


_PLAN_T_IDXS = np.array(ModelConstants.T_IDXS, dtype=np.float64)
# Phase 64b: the lateral delay the model is told while lagd has not published one (CP.steerActuatorDelay 0.1 + 0.2), and
# how often _update_model_lat_delay re-reads the LagdToggle / LagdValueCache params.
LOOKAHEAD_DELAY_BASE_S = 0.3
LOOKAHEAD_DELAY_PARAM_FRAMES = 300    # LagdToggle / LagdValueCache re-read every 3 s (modeld: every 3 s)

# i6n Phase 72 (report §96-97): DIRECT lateral path. With the factory LFA held off the vehicle's ADAS controller relays
# our request and the MDPS follows it in 180 ms at 0.95 (request -> yaw 0.32 s). The command is the model's action
# itself - the model already plans for the lateral delay lagd publishes - and only the guards about the MODEL stay
# (non-finite hold, confidence blend, lane-dropout hold, low-confidence rate cap, departure hold, BSM guard, turn-exit
# handling) plus clip_curvature.
# Phase 89: this is the only path. The lead layers fitted to the factory LFA steering on its own schedule (6h-1
# smoothing with matched lead, 6f-5 / 6h-2 cubic lead, 55b / 55c plan lead, 60 / 64b / 68 / 69a delay match, 7c entry
# assist, latcontrol 7a trim) and the profile switch that selected them were removed.
# Phase 46: controlsState.steerFlags — which lateral guards acted on this frame's command, so drive-log judgments of
# Phase 39/41/41-2/7c/37b no longer have to re-derive them from inputs (report §26 "observability" gap). Telemetry
# only: nothing reads these bits back. Cost: a few int ORs per 100 Hz frame and one UInt16 in controlsState.
STEER_FLAG_LOWCONF_GATE = 1 << 0      # Phase 41 low-confidence gate on (lane_min < LOWCONF_LANE_MIN, hands off)
STEER_FLAG_LOWCONF_CAPPED = 1 << 1    # Phase 41 rate cap actually held the command back
STEER_FLAG_LOWCONF_RELEASE = 1 << 2   # Phase 41 release ramp running (gate just dropped)
STEER_FLAG_LOOKAHEAD_CAP = 1 << 3     # (logs before Phase 89 only) Phase 41-2 lookahead t_ahead clipped by its cap
STEER_FLAG_CONF_BLEND = 1 << 4        # Phase 6g confidence blend toward the previous command (confidence < 1)
STEER_FLAG_LANE_DROPOUT = 1 << 5      # Phase 39 dropout hold
STEER_FLAG_DEPARTURE_HOLD = 1 << 6    # lane-departure guard held the command
STEER_FLAG_BSM_HOLD = 1 << 7          # Phase 37b BSM lane guard held the command
STEER_FLAG_ENTRY_ASSIST = 1 << 8      # (logs before Phase 89 only) Phase 7c geometry entry assist added curvature
STEER_FLAG_LOOKAHEAD_ORIENT = 1 << 9  # (logs before Phase 89 only) Phase 55b lead from the plan yaw-rate change
STEER_FLAG_LOOKAHEAD_BUDGET = 1 << 10 # (logs before Phase 89 only) Phase 55b orient lead clipped by the jerk budget
STEER_FLAG_DIRECT = 1 << 11           # Phase 72 direct path in use while lateral is active (Phase 89: always)
STEER_FLAG_ENTRY_LEAD = 1 << 13       # Phase 78 entry lead is adding curvature
STEER_FLAG_LANE_CENTER = 1 << 12      # Phase 73c lane-centre term is adding curvature
STEER_FLAG_LANE_FIT = 1 << 14         # Phase 82 lane-fit part is adding curvature
STEER_FLAG_LANE_AVOID = 1 << 15       # Phase 83 lane terms (partly) released for an avoidance

# i6n Phase 73c (report §101, first solo drive a1): LANE-CENTRE term on the direct path. Steering alone, the model keeps
# the car parallel to the lane but hardly pulls it to the middle: its action fits  K = 0.77 k_lane + 0.048 psi +
# 0.55e-3 e  (psi = lane heading relative to the car, e = lane centre relative to the car in m) - a lateral "spring" of
# 0.24 1/s^2 at 76 km/h (period 13 s) with no integral action. A curvature bias of 0.05e-3 (road crown, model bias)
# therefore parks the car 10-25 cm off centre: a1 sat 19 cm LEFT of the centre by the factory camera (the factory LFA:
# +0.4 cm), 12-27 cm by the model's own lines with the plan staying parallel out to 60 m, and ran 10-30 cm to the inside
# of curves (factory 0-8 cm). The model's lane lines themselves agree with the factory camera to 3.4 cm (r 0.94).
#   proportional: the plan is steered through the lane centre at the preview distance L = v * LANE_CENTER_T_S -
#     LANE_CENTER_WEIGHT * 2 (centre(L) - plan(L)) / L^2 - which acts before the car has left the centre (the plan
#     cutting inside at a corner entry is corrected as it is made); capped at LANE_CENTER_ACC / v^2, low-passed.
#   integral: LANE_CENTER_KI x the lane-centre error at the car, on near-straight road only (|action| below
#     LANE_CENTER_I_MAX_K; held in curves), capped at LANE_CENTER_I_CAP - removes what a steady bias leaves.
# Loop simulation with the fitted model law, the measured delay (0.32 s) and 0.05e-3 of bias: steady error 17.6 cm ->
# 1-2 cm, <= 3 swings, robust to +0.2 s of delay and to half the model's own gains; the inside error in a curve 22 ->
# 7 / 12 / 15 cm at 50 / 76 / 100 km/h. Used only with both inner lines confident (LANE_CENTER_PROB), a plausible lane
# width at the car and at L that does not open or close (split / merge), no blinker / lane change / driver press /
# dropout hold, from LANE_CENTER_SPEED_MS up. Otherwise the proportional part fades with its low-pass and the integral
# decays (LANE_CENTER_I_BLEED_S). LANE_CENTER_BIAS_M: the model's lane centre sits 3.4 cm to the right of the factory
# camera's at CameraOffset 0 (report §99). Kill: LANE_CENTER_WEIGHT = 0.0 (and LANE_CENTER_KI = 0.0).
LANE_CENTER_WEIGHT = 0.5
LANE_CENTER_T_S = 2.0
LANE_CENTER_L_M = (12.0, 80.0)
LANE_CENTER_ACC = 0.4
LANE_CENTER_TAU_S = 0.3
LANE_CENTER_KI = 0.06e-3       # Phase 77 (was 0.03e-3)
LANE_CENTER_I_CAP = 0.45e-3    # Phase 77 (was 0.15e-3): 0.30e-3. Phase 155: cap of the OUTPUT I_free + I_b (below)
LANE_CENTER_I_MAX_K = 1.0e-3
LANE_CENTER_I_BLEED_S = 20.0
LANE_CENTER_PROB = [0.5, 0.8]
LANE_CENTER_SPEED_MS = [30.0 / 3.6, 45.0 / 3.6]
LANE_CENTER_WIDTH_M = (2.5, 4.6)
LANE_CENTER_WIDTH_RATIO = 0.25
LANE_CHECK_INTERIOR = True   # Phase 223: inner clearance minimum inside the preview, existing fade on rejection
CURVE_ONSET_INTERP = False  # Phase 226: held after hand-frame regressions on paired toll replays (report §248)
LANE_CENTER_BIAS_M = -0.034
# Phase 332 (lib/side_room.py): this place moves up to 0.10 m away from a vehicle in the next lane that is being passed.
# Meanwhile and for SIDE_ROOM_LEARN_S after it the integral and the usual spot learn nothing. Kill: False.
SIDE_ROOM = True
SIDE_ROOM_LEARN_S = 3.0
SIDE_ROOM_HAND_S = 0.5           # without a hand for this long
# Phase 151 (report §185, t209): rain lane-centre fade. In rain mode (carStateSP.rainWeight, the car controller's rain_w)
# the lane-centre weight is no higher than a SMOOTHED confidence of the inner lines: q = interp(lane_min_p,
# LANE_CENTER_PROB_RAIN, [0, 1]), falling with LANE_CENTER_RAIN_FALL_TAU_S, rising at most LANE_CENTER_RAIN_RISE_PER_S
# (so a flickering line in rain does not switch the terms on and off), blended by the rain weight:
#   w = w_dry + rw (min(w_dry, s x speed weight) - w_dry); the integral's contribution is scaled by the same rain fade
#   (1 + rw (min(1, s) - 1)) - only ever LOWER lane-centre terms (the model plan stays in charge as they fade).
# A stale / missing carStateSP ramps the weight out at LANE_CENTER_RAIN_RISE_PER_S (no instant jump). Dry (rw below
# 1e-3) is bit-identical. SHIPPED OFF (design gate 6c, report §185): in the roadsim lane-loss-in-a-curve set (50-120 km/h,
# loss 1 / 3 s, every ENSEMBLE model) the slower return of the lane terms after the lines come back adds up to +5.9 cm
# of excursion (gate +2 cm) and +28 % command step (gate +10 %); a faster rise (1 - 5 / s) still fails (+3.2 - 4.5 cm).
# On the logs the lane terms at partial confidence in rain WERE worse (model vs factory-camera lane centre p90 17 vs 8 cm
# at lane_min 0.6-0.85 vs >= 0.9), so the item stays in the code, tested, for a later retune. On: True.
LANE_CENTER_RAIN_FADE = False
LANE_CENTER_PROB_RAIN = [0.6, 0.9]
LANE_CENTER_RAIN_FALL_TAU_S = 0.5
LANE_CENTER_RAIN_RISE_PER_S = 0.5
# Phase 151: slip / understeer guard (selfdrive/controls/lib/rain_guard.py; yaw = liveLocationKalman
# angularVelocityCalibrated z, the calibration's source; fresh within RAIN_SLIP_YAW_MAX_AGE_S) -> CarControlSP.slipHoldSide.
# The car controller holds the wire's outward motion on that side only in rain mode. Kill: RAIN_SLIP_GUARD = False (or
# rain_guard.RAIN_SLIP_RATIO = 0.0).
RAIN_SLIP_GUARD = True
# Phase 155 (report §191, t216; owner 12-17): the lane-centre integral and the MDPS zero offset b. On route e5 (b +0.99
# deg) the wheels sat ~1 deg right of op's request (the MDPS closes on its own angle STEERING_ANGLE_2 = SAS + b); the
# integral needed 0.34-0.39e-3 against its 0.30e-3 cap, charged over tens of seconds at KI 0.06e-3 from 30-45 km/h and
# reset at every lateral-off (all of them stops), so 20-60 s after each engagement the car sat ~+17 cm right. The
# carcontroller now shifts the wire by the learned offset (opendbc values.py MDPS_ZERO_COMP); here:
#   - caps: the learned integral keeps HEAD's LANE_CENTER_I_CAP_FREE (0.30e-3); its output is capped at
#     LANE_CENTER_I_CAP (0.45e-3), which does not bind while the integral stays within 0.30e-3.
#   - hand reference (review r1): a shadow integral (_lcb_ih) runs HEAD's rule on the same inputs (+-LANE_CENTER_I_CAP_FREE,
#     reset at every lateral-off); while a hand is on (EPS flag or driver_pressed, carStateSP.handFlags HAND_ON, or raw
#     |steeringTorque| >= LANE_CENTER_I_HAND_NM; HOD is not used) the term outputs the shadow exactly, and it blends back
#     over LANE_CENTER_I_HAND_BLEND_S after the hand.
# Phase 170 (D2) removed the parts that were switched off: the widened free range (LANE_CENTER_I_CAP_WIDEN, off since
# Phase 156), the b feed-forward I_b (LANE_CENTER_I_FF_B, off since review r1), the transfer (LANE_CENTER_I_TRANSFER, off
# since Phase 156), the hold across a short lateral-off gap or a stop (LANE_CENTER_I_HOLD / _STOP, off since review r2),
# and the hand reference's switch LANE_CENTER_I_HAND_HEAD (its kill was inert with those off; the reference stays as it
# shipped). Kill of the output cap: LANE_CENTER_I_CAP = 0.30e-3 (HEAD's value; no effect while the integral stays within
# LANE_CENTER_I_CAP_FREE).
LANE_CENTER_I_CAP_FREE = 0.30e-3
LANE_CENTER_I_HAND_NM = 60.0
LANE_CENTER_I_HAND_BLEND_S = 1.5
# Phase 77 (route a7, report 107): the first drive with the term sat +5 cm right of the target on straights and still
# cut curves 15 cm inside. On straights the term was pushing -0.12e-3 on average (road crown + the model's own
# preference) with its integral at the 0.15e-3 cap and 25 s slow -> KI and the cap doubled. In curves the integral
# is frozen and the proportional part only sees the plan 2 s ahead, which the model keeps inside -> a second
# proportional part on the car's own offset from the target, by speed (none at 45 km/h, where the plan part is already
# as stiff as the model: the loop simulation overshoots there). Simulation at 60 / 80 / 110 km/h: curve cut
# 15.5 / 22.4 / 27.5 -> 10.4 / 11.7 / 13.9 cm, straight error after 20 s 8.5-10.7 -> 4.4-5.1 cm, step overshoot
# <= 22 % (not reproduced later - see Phase 79 below). Kill: LANE_CENTER_KE all zero (and the two values above back to
# 0.03e-3 / 0.15e-3).
# Phase 78 (report 108-109): ENTRY LEAD - where a curve is building up the wheel starts ENTRY_LEAD_S earlier. The
# model's action is its plan read at the told delay; the same plan read ENTRY_LEAD_S later is what the action will be
# then. The difference is added only while it makes the action larger on the side it is already going to (entry, not
# exit, not a straight: weight 0 below ENTRY_LEAD_K[0] of future curvature), capped at ENTRY_LEAD_CAP (about 0.5 deg of
# wheel at 60 km/h). It is washed out with ENTRY_LEAD_WASHOUT_S: only the START of the build-up is brought forward and
# the extra is then taken out again even if the curve keeps building (replay of 24 entries: without the washout the term
# sat at its cap for ~3 s and moved the car ~20 cm to the inside for 20-50 ms of lead). Not during lane changes, blinker,
# driver press, lane dropout or below ENTRY_LEAD_MIN_MS. Kill: ENTRY_LEAD_S = 0.0.
ENTRY_LEAD_S = 0.10
ENTRY_LEAD_CAP = 0.15e-3
ENTRY_LEAD_K = [0.15e-3, 0.4e-3]
ENTRY_LEAD_WASHOUT_S = 0.6
ENTRY_LEAD_MIN_MS = 30.0 / 3.6
ENTRY_LEAD_TAU_S = 0.05
ENTRY_LEAD_FRAME_S = 0.075     # modeld: frame delay + half a model interval on top of the told delay
# Phase 107: CORNER ANTICIPATION (hands-off confidence). The driver should feel op take the coming corner / straight
# before it arrives. Once per model frame the plan's own curvature profile kp(tau) = d psi / d tau / v over the next
# ANT_HORIZON_S is read (tau = plan time from the car).
#   107a PRE-TURN (replaces the Phase 78 entry lead): K_up = the largest |kp| ahead, t_s = when kp has covered
#        ANT_START_FRAC of its way from now to K_up, at least ANT_START_MIN_K (the curve starts at the car). From ANT_ENTRY_T_S[0] to [1] s before
#        t_s a smoothstep weight w rises 0 -> 1 and w * ANT_ENTRY_GAIN * K_up (capped at
#        ANT_ENTRY_CAP_DEG of wheel) is added. It hands over as the action takes its share of K_up: x (1 - smoothstep
#        over ANT_ENTRY_FADE of action / K_up) - the command stays monotone (it rises at >= 1 - 1.5 G / 0.5 of the
#        action's rate), so no step, no dip and no hesitate-then-catch-up; in a steady curve (action = K_up) it is 0.
#   107b PRE-UNWIND: in a curve (|action| above ANT_EXIT_K) t_e = when kp has fallen ANT_EXIT_DROP (at least
#        ANT_START_MIN_K) below its own peak so far ahead - the unwinding starts at the car; from ANT_EXIT_T_S[0]
#        to [1] s before t_e the request gives back up to ANT_EXIT_GAIN of itself (ANT_EXIT_CAP_DEG at most). As the
#        action unwinds the give-back shrinks with it.
#   107c FIRM-UP: CarControlSP.cornerAhead (0..1) = the pre-turn weight while the pre-turn is in charge, held
#        ANT_FIRM_HOLD_S; the car controller (values.py ANT_FIRM_*) raises the hands-off ACI gain toward its own
#        error-boost ceiling with it.
#   107d JERK SHAPING: the add goes through two first-order stages of ANT_TAU_S (S-shaped onset / offset, no 20 Hz
#        steps); off = one stage of ENTRY_LEAD_TAU_S.
# Only hands-off (no press, and ANT_PRESS_HOLDOFF_S after one), lines visible (ANT_LANE_PROB), no blinker / lane change /
# dropout (usable context), no turn desire (junction / lane turn), ANT_V_MS. Outside that the add fades through the
# stages and cornerAhead is 0. Kill: ANT_PRETURN / ANT_UNWIND / ANT_FIRM / ANT_JERK = False (all False = Phase 104).
ANT_PRETURN = True       # 107a ON (owner decision 12-01; was OFF (t154 follow-up): open-loop CarController replay b0-b6 vs HEAD still has 2454 strict
                         # frames with more gain (70 pressed): the changed request moves controlsd / CarController states
                         # (guards, hysteresis band, hold-compensated press detection) beyond the add itself. On: True.
ANT_UNWIND = False       # 107b SHIPPED OFF (t154): in the calibrated sim the exit is not late at HEAD (it leaves the curve from
                         # the inside); 15 % pre-unwind moved the exit's outward peak 0.3-2.4 -> 4.6-7.3 cm at 60-100 km/h
                         # (8 % / [1.2, 0.6] s: +0.6-1.9 cm). On: True.
ANT_FIRM = True          # 107c (controlsd side: publishes cornerAhead)
ANT_JERK = True          # 107d
ANT_HORIZON_S = 2.5
ANT_START_FRAC = 0.1
ANT_START_MIN_K = 0.1e-3
ANT_ENTRY_GAIN = 0.25
ANT_ENTRY_T_S = [1.4, 0.6]
ANT_ENTRY_K = [0.4e-3, 0.7e-3]
ANT_ENTRY_CAP_DEG = 1.0
ANT_ENTRY_FADE = [0.0, 0.5]
ANT_EXIT_GAIN = 0.15
ANT_EXIT_T_S = [1.6, 0.8]
ANT_EXIT_K = [0.5e-3, 1.0e-3]
ANT_EXIT_DROP = 0.15
ANT_EXIT_CAP_DEG = 1.0
ANT_V_MS = [30.0 / 3.6, 35.0 / 3.6, 125.0 / 3.6, 130.0 / 3.6]
ANT_LANE_PROB = [0.4, 0.6]
ANT_PRESS_HOLDOFF_S = 1.0
ANT_TURN_DESIRE = 0.3    # model desireState turnLeft / turnRight above this: junction / lane turn
ANT_TAU_S = 0.12
ANT_FIRM_HOLD_S = 1.0
_ANT_TAU = np.arange(0.0, ANT_HORIZON_S + 1e-9, 0.05)
_ANT_BEFORE = np.maximum(_ANT_TAU - 0.05, 0.0)
_ANT_AFTER = _ANT_TAU + 0.05
_ANT_DT = 0.05 + np.minimum(_ANT_TAU, 0.05)


# Phases 228–229. Keep the learning, corner firmness and driver takeover paths unchanged.
LANE_OPENING_DAMP = True
CURVE_CONFIRMED_TIMING = True
LANE_TAPER_DAMP = True  # Phase 233, only within the Phase 230 quiet envelope
# Phase 331: 228, 229 and 233 rest in rain mode. The rain weight falls with 10 s and reaches 0 only when it underflows,
# about 17 minutes after the mode ended: they rested all that time on a dry road. Below RAIN_LANE_DRY_W it is dry, where the
# car controller ends its own rain steps too (RAIN_CLIMB_MIN_W, the same value; about 70 s). False = only an exact 0 is dry.
RAIN_TAIL_DRY = True
RAIN_LANE_DRY_W = 1e-3


def _taper_input(raw, other, near, ahead, width_delta):
  """Limit the preview term when the near center and preview correction disagree in a taper."""
  if not (.05 < abs(near) < .20 and abs(ahead) > .05 and near * ahead < 0. and abs(width_delta) >= .10):
    return raw
  total = raw + other
  if raw * total <= 0.:
    return raw
  # One moving edge can displace the center by half the width change. Never reverse either input or sum.
  ambiguous = abs(raw / ahead) * min(.5 * abs(width_delta), abs(ahead - near))
  return raw - math.copysign(.5 * min(abs(raw), abs(total), ambiguous), raw)


def _update_preview_quiet(state, cs, torque, hand):
  quiet = not hand and getattr(cs, "canValid", False) and abs(torque) < LANE_CENTER_I_HAND_NM
  limit = int(ANT_PRESS_HOLDOFF_S / DT_CTRL)
  state._preview_quiet = min(getattr(state, "_preview_quiet", 0) + 1, limit) if quiet else 0


def _rain_weight_up(w):
  """Phase 331: rain, for the steps of _quiet_preview (228, 229, 233). NaN counts as rain, as before."""
  return not w < RAIN_LANE_DRY_W if RAIN_TAIL_DRY else bool(w)


def _quiet_preview(state, cs, v):
  if getattr(state, "_preview_quiet", 0) < int(ANT_PRESS_HOLDOFF_S / DT_CTRL):
    return False
  hands = getattr(state, "_hand_quiet_tq", getattr(state, "_hand_quiet", 0))   # (Phase 263: without the touch sensor)
  return (12.5 <= v < 100.0 / 3.6 and hands >= int(ANT_PRESS_HOLDOFF_S / DT_CTRL)
          and getattr(cs, "canValid", False) and not cs.steeringPressed
          and abs(float(getattr(cs, "steeringTorque", math.inf))) < LANE_CENTER_I_HAND_NM
          and not _rain_weight_up(getattr(state, "_rain_w_lane", 0.0)))


def _opening_side(state, mf, usable):
  """Compare consecutive 20 Hz samples only. Sign is positive for a right edge moving out."""
  if not usable:
    state._opening_prev = None
    return 0
  prev = getattr(state, "_opening_prev", None)
  if prev is not None and prev[0] is mf:
    return prev[3]
  stamp = getattr(mf.ref, "timestampEof", 0)
  edges = mf.bsm_lane
  if not stamp or edges is None or not 2.5 <= edges[1] - edges[0] <= 4.6:
    state._opening_prev = None
    return 0
  center, width = (edges[0] + edges[1]) * 0.5, edges[1] - edges[0]
  side = 0
  if (prev is not None and 25_000_000 <= stamp - prev[4] <= 75_000_000
      and 0.5 < mf.lane_min_p < 0.8 and abs(center) < 0.30):
    dc, dw = center - prev[1], width - prev[2]
    if dw >= 0.20 and abs(dc) >= 0.10 and abs(abs(dc) - 0.5 * dw) <= 0.05:
      side = 1 if dc > 0. else -1
  state._opening_prev = (mf, center, width, side, stamp)
  return side


# Phase 240. Modify only the confirmed part of an existing entry, never the firmness signal.
CURVE_PROGRESSIVE_ENTRY = False


def _progressive_entry(shape, v, kp, peak):
  """Trim early lead for gradual bends. Measure the largest half-second change over the whole plan."""
  speed = v * 3.6
  if not (60. / 3.6 < v < 90. / 3.6 and 0. < shape < 1. and peak >= .001):
    return shape
  span = 10  # 0.5 s on _ANT_TAU
  change = float(np.max(np.abs(kp[span:] - kp[:-span])))
  if not change < .38 * peak:
    return shape
  speed_weight = min((speed - 60.) / 15., (90. - speed) / 15.)
  gradual = min((.38 - change / peak) / .13, 1.)
  return shape * (1. - .6 * speed_weight * gradual * (1. - shape))


def _confirmed_shape(mf, v, kp, sign, peak):
  """Refine a rising plan only on a near straight with a matching lane bend ahead."""
  if not (mf.lane_min_p >= 0.8 and peak >= .001 and abs(kp[0]) < .0004):
    return None
  dist = v * LANE_CENTER_T_S
  pv = mf.lane_preview(dist)
  if pv is None:
    return None
  center, far, plan, width, end = pv
  if not (abs(center) < .3 and 2.5 <= width <= 4.6 and 2.5 <= end <= 4.6 and abs(width - end) < .2
          and abs(plan - far) < .45 and mf.width_consistent(dist)):
    return None
  near_fit = mf.lane_fit(max(15., v))
  far_fit = mf.lane_fit(dist)
  if (near_fit is None or far_fit is None or abs(near_fit[2]) >= .0005
      or sign * far_fit[2] <= ANT_START_MIN_K or sign * (far_fit[2] - near_fit[2]) <= ANT_START_MIN_K):
    return None
  entry = _curve_entry(kp, refine=True)
  if entry is None:
    return None
  return _progressive_entry(entry[2], v, kp, peak) if CURVE_PROGRESSIVE_ENTRY else entry[2]


def _curve_entry(kp, refine=False):
  """Peak and onset depend only on the current plan. Keep the action fade and speed weighting at 100 Hz."""
  j = int(np.argmax(np.abs(kp)))
  peak = float(kp[j])
  sign = 1.0 if peak > 0.0 else -1.0
  wk = _interp(abs(peak), ANT_ENTRY_K, (0.0, 1.0))
  start = float(kp[0]) * sign
  if wk <= 0.0 or abs(peak) <= start:
    return None
  threshold = start + max(ANT_START_FRAC * (abs(peak) - start), ANT_START_MIN_K)
  if (CURVE_ONSET_INTERP or refine) and threshold > abs(peak):
    return None  # argmax of an all-false mask is zero, not a curve at the car
  i = int(np.argmax(kp[:j + 1] * sign >= threshold))
  t = float(_ANT_TAU[i])
  if (CURVE_ONSET_INTERP or refine) and i > 0:
    lo, hi = float(kp[i - 1]) * sign, float(kp[i]) * sign
    t = float(_ANT_TAU[i - 1]) + (t - float(_ANT_TAU[i - 1])) * (threshold - lo) / (hi - lo)
    if refine:
      # Wait for a full 50 ms of planned curvature above threshold. Only trim an existing lead.
      if i >= j or kp[i + 1] * sign < threshold:
        return None
      t += float(_ANT_TAU[1])
  x = _clip((ANT_ENTRY_T_S[0] - t) / (ANT_ENTRY_T_S[0] - ANT_ENTRY_T_S[1]), 0.0, 1.0)
  return sign, abs(peak), x * x * (3.0 - 2.0 * x) * wk
# Phase 79 (report 110): the offset part is trimmed before its first drive. A closed-loop simulation fitted to both solo
# drives (10 model variants) could not reproduce the "<= 22 %" above: the Phase 77 schedule [0, 0.5e-3, 0.8e-3] @
# 45 / 60 / 80 km/h overshoots a 20 cm step by 21 / 24 / 27 % at 65 / 75 / 85 km/h (59-90 % with a weak heading gain)
# and leaves a worst-variant delay margin of 0.27 / 0.19 / 0.12 / 0.04 s at 65 / 75 / 85 / 100 km/h, for 1-2 cm of
# scatter the data cannot resolve. Flat 0.3e-3 from 60 km/h, fading to 0.15e-3 at 110: overshoot 14 / 12 / 11 %, worst
# margin 0.33 / 0.27 / 0.22 / 0.13 s, about half of the simulated scatter gain kept. The integral (straight offset) is
# untouched. Kill: LANE_CENTER_KE = [0.0, 0.0, 0.0, 0.0]. Phase 77 values: speeds 45 / 60 / 80 / 110, [0, 0.5e-3,
# 0.8e-3, 0.8e-3].
# Phase 82 (report 114): LANE FIT - the offset part above is replaced by a fit to the lane itself. A quadratic through
# the lane centre over the next LANE_FIT_RANGE_S gives the car's offset, the lane's heading and the lane's curvature;
# the curvature that would put the car on the centre over 0.5-1.5 x v * LANE_FIT_T_S ahead is
#   1.432 e / L^2 + 1.653 psi / L + k_lane        (least squares of e + psi x + k x^2 / 2 against dk x^2 / 2)
# and LANE_FIT_GAIN of its difference to the model action is added (>= 45 km/h; Phase 88: 40, same weight / cap / low-pass as the
# other parts, own target LANE_CENTER_BIAS_M). The heading is corrected for the camera sitting LANE_FIT_ARM_M ahead of
# the rear axle (in a steady curve the lane heading at the camera is arm x curvature: measured median 1.6-2.0 m; without
# the correction the heading part pushes 0.2-0.5e-3 to the INSIDE and cancels the rest). The lane curvature is read
# near the car on purpose: fitted 1.5 s ahead (as upstream's Blendful does) the simulation turned in early (peak
# inside 18 -> 26 cm at 65 km/h) and swung out at the exit (5 -> 20 cm).
# Simulation with the measured fit noise, 0.5 s of lead and +-1 m of arm error, 7 model variants x both bias signs,
# R 400 m at 65 km/h, against Phase 79: steady inside 10.4 -> 6.5 cm (4.0-9.0 over the arm error), peak inside at the
# entry 17.5 -> 12.6, exit swing 4.9 -> 4.8, S-curve swing 30 -> 21, 20 cm step overshoot 14 -> 13 %, worst delay
# margin 0.50 -> 0.44 s (0.37 -> 0.40 at 85, 0.29 -> 0.35 at 100 km/h), straight scatter 8.4 -> 6.7 cm, wheel activity
# unchanged. On the logs (a1 / a7 / a8 / a9) the term changes 0.018e-3 per 0.5 s on straights (current additions
# 0.034e-3, model action 0.115e-3). Kill: LANE_FIT_GAIN = 0.0 and LANE_CENTER_KE back to [0, 0.3e-3, 0.3e-3, 0.15e-3].
# Phase 83 (report 115): AVOIDANCE RELEASE - when the model deliberately plans away from where it usually drives in the
# lane (works, a parked car in the lane, a cyclist) the lane terms must not pull it back. 'usual' = slow average
# (LANE_AVOID_USUAL_S) of plan - lane centre at the preview distance; the plan's distance from it, less an allowance for
# curves (LANE_AVOID_CURVE x |action| L^2 / 2: the plan cuts curves by itself), takes the weight of all three parts from
# 1 at LANE_AVOID_DEV_M[0] to 0 at [1] - at once on the way down, LANE_AVOID_RECOVER_S back up - and holds the integral.
# While released the average learns half as fast, so a long diversion is taken over slowly; LANE_AVOID_RESET_S without a
# usable lane forgets it; after that the first LANE_AVOID_WARMUP_S only average (one frame is no 'usual'). 60 routes,
# 8.1 h hands-off with both lines: fully released 0.45 % of the time (3.4 episodes of >= 0.5 s per hour, 40 % of them with
# the driver's hand on the wheel against 7 % overall). Real controlsd replayed on a7 / a8 / a9: mean weight 0.978-0.987,
# fully released 0-0.4 %, curve correction of Phase 82 3-9 % smaller. Kill: LANE_AVOID_RELEASE = False.
LANE_AVOID_RELEASE = True
LANE_AVOID_DEV_M = [0.20, 0.45]
LANE_AVOID_CURVE = 0.25
LANE_AVOID_USUAL_S = 10.0
LANE_AVOID_RECOVER_S = 1.5
LANE_AVOID_RESET_S = 5.0
LANE_AVOID_WARMUP_S = 3.0
# Phase 183 (report 213): the release stays as it is for the request; what it withholds is published for the car
# controller (CarControlSP.laneAvoidWithheldDeg, wheel degrees, steeringAngleDeg sign): the P / own-offset / fit parts
# computed again with the release weight at 1, minus the parts sent, through the parts' own low-pass (LANE_CENTER_TAU_S;
# by linearity = the shadow filters' output minus the real ones, one scalar). The integral is not in it (the release only
# holds its learning). The car adds it to the bus angle on frames without a hand (values.py
# LANE_AVOID_RELEASE_OFF_WIRE). Nothing of the request changes. Kill: LANE_AVOID_WITHHELD = False (field 0).
LANE_AVOID_WITHHELD = True
# Phase 186 (report 217): the withheld share is published only in a curve and only while it points to the OUTSIDE of it
# (the plan cutting a corner to the inside is what Phase 183 was built for). Hands off, a plan that leaves the lane centre
# on a straight or toward the outside (works, a truck) is not pulled back any more. K = the larger in size of the plan's
# curvature over the next LANE_AVOID_WITHHELD_AHEAD_S (orientationRate z / velocity) and the curvature the car drives now
# (self.curvature, the measured one); weight g = |K| from LANE_AVOID_WITHHELD_K[0] (0) to [1] (1), followed with
# LANE_AVOID_WITHHELD_TAU_S (up, down; so a curve that ends under a large share lets it fade, no step); published = g x
# share, and 0 at once (g starts again from 0) while |K| is above K[0] and the share points to the inside of K's side, with
# a blinker, in a lane change, without a readable plan and with every reset of the share itself. 0 <= g <= 1: never larger
# than the share of Phase 183 and never of the other sign. Nothing else reads it: the request and every other state are
# unchanged. Kill: LANE_AVOID_WITHHELD_CURVE = False (the share as Phase 183).
LANE_AVOID_WITHHELD_CURVE = True
LANE_AVOID_WITHHELD_AHEAD_S = 3.0
LANE_AVOID_WITHHELD_K = [5e-4, 1e-3]
LANE_AVOID_WITHHELD_TAU_S = [0.1, 0.3]
# (after a cut of a share that was on - g above WAIT_G - the same side stays off until WAIT_S after the last frame that would
# cut it: in an S of two bends of about the same size noise picks the larger one, and the share would switch on and off)
LANE_AVOID_WITHHELD_WAIT_S = 0.5
LANE_AVOID_WITHHELD_WAIT_G = 0.1
# Phase 191 (report 222): where the lane reads wider than this at the car (a merge lane that has joined, a lane that opens)
# the withheld share pulled the hands-off car toward the new lane centre, up to the 3 deg cap - the pull the release holds
# back for exactly that reason. The share is gated off there as by a blinker, and comes back only below WIDTH_M - HYST_M.
# 1000: Phase 186.
LANE_AVOID_WITHHELD_WIDTH_M = 4.0
LANE_AVOID_WITHHELD_WIDTH_HYST_M = 0.3
# Phase 189 (report 220): INNER MARGIN SHARE - in curves the model plans a line inside of the lane centre and the lane terms
# hold only part of it back (most of the hands-off entries left closer than 0.30 m to the inner line, report 218; below 45
# km/h they fade out as well). Where the plan's distance car side - inner line LANE_INNER_T_S ahead falls short of the
# wanted LANE_INNER_MARGIN_M (never more than what a car in the lane centre has: it does not aim past the centre), an
# outward curvature GAIN x 2 x shortfall / (v t)^2 is published with the withheld share above and takes its way: Phase 186's
# gate with its own state (only in a curve, only toward its outside, no blinker / lane change; the withheld share itself
# stays what it was), CarControlSP.laneAvoidWithheldDeg, and in the car only frames without a hand, at most 3 deg, not in
# rain. It takes off at most the inside turning of the request itself: the wheel turns less into the curve, never beyond
# straight to the outside. Read 1.5 s ahead and more on purpose: the car follows 0.33 s later and an acceleration needs time
# to become a distance; what comes later than that only moves the car out after the curve. What the share of the last
# LANE_INNER_DELAY_S will still do counts as margin already won (damping). The shortfall is averaged over
# LANE_INNER_AVG_FRAMES model frames and the share has a backlash of its own while it grows (LANE_INNER_HYST_DEG; a falling
# share is followed at once): it is added behind the request's, and the plan's 20 Hz jitter came through (the play of the car
# side with the sum of both: values.py LANE_AVOID_OFF_WIRE_PLAY). Not with a plan that leaves the lane over the inner line
# (LANE_INNER_LEAVES_M: an opening lane, no corner cut), not with either lane line below LANE_CENTER_PROB (from Phase 210:
# below LANE_WEAK_PROB, see there), not outside of
# LANE_INNER_SPEED_MS (in fast curves the outer margin at the exit is the one that runs short), not with a vehicle in the
# blind spot on the outer side, less (LANE_INNER_OUT_M) and then nothing where the car already stands outside of the lane
# centre. The request and every other state are unchanged. Kill: LANE_INNER_SHARE = False.
LANE_INNER_SHARE = True
LANE_INNER_T_S = (1.5, 1.875, 2.25, 2.625, 3.0)
LANE_INNER_MARGIN_M = 0.50
LANE_INNER_HALF_WIDTH_M = 0.94
LANE_INNER_WIDTH_M = (2.2, 4.6)      # (from 2.2 m: the model reads some lanes narrower than they are, their centre right, report 218)
LANE_INNER_GAIN = 0.8
LANE_INNER_DELAY_S = 0.33
LANE_INNER_OUT_M = [-0.10, 0.15]     # full .. none: the car this far outside of the lane centre (a steep band swings)
LANE_INNER_SPEED_MS = [30.0 / 3.6, 35.0 / 3.6, 75.0 / 3.6, 85.0 / 3.6]      # none, full, full, none
LANE_INNER_TAU_S = [0.3, 0.2]        # up, down
LANE_INNER_AVG_FRAMES = 3
LANE_INNER_HYST_DEG = 0.15
LANE_INNER_LEAVES_M = 0.10           # a plan whose car side is this far beyond the inner line leaves the lane: no corner cut
# Phase 210 (report 235): THE INNER MARGIN SHARE ON WEAK LINES - where a lane widens before a bend the model's lane-line
# probabilities fall to 0.45-0.65 while its plan runs toward the inner line of the bend; the inner margin share above
# carried the weight of LANE_CENTER_PROB (0 at 0.5, full at 0.8) on the weaker of the two lines and was off on those
# frames. Its lane-line weight is now the lower schedule LANE_WEAK_PROB (0 at 0.3, full at 0.5) on the same weaker line:
# both lines must read 0.3 or more (the outer line gives the lane width, the lane centre and where the car stands in it,
# so a share with an outer line that is gone is not kept). Nothing else of the share changes: one evaluation, its own
# states, gates and limits - only with a planned margin to the inner line under LANE_INNER_MARGIN_M, at most
# LANE_CENTER_ACC outward, never beyond straight, not with a plan that leaves the lane over the inner line, not where
# the car stands outside of the lane centre, blind-spot weight, only in a curve and toward its outside, in the car only
# frames without a hand. A line that moves out or is misread on the outside can raise the wanted margin to
# LANE_INNER_MARGIN_M at most and never makes a shortfall by itself. Two other forms were measured and are not carried
# (report 235): the lane-centre parts evaluated again at a lower weight (they lean on the mean of both lines and pull
# toward a lane opening on the outside), and counting a plan that leaves the lane over the inner line as a shortfall
# (it holds the car off a plan that is right when the lines are wrong). The request and every other state are
# unchanged. Log: CarControlSP.laneShareWeakDeg = the published inner share times (weak weight - normal weight) / weak
# weight of this control frame; the share follows its target through LANE_INNER_TAU_S, so right after the weights
# change it is this frame's fraction of a share that still carries the earlier weight. Kill: LANE_WEAK_SHARE = False.
LANE_WEAK_SHARE = True
LANE_WEAK_PROB = [0.3, 0.5]
# i6n Phase 198 (review of Phase 190, 4.3 / 4.4 / 5.2): two items around the lane share.
# (1) Neither part of the lane share (the withheld share of Phases 183 / 186, the inner share of Phase 189) is published
# toward a side with a vehicle in its blind spot, nor for HOLD_S after the last such frame (a flag that flickers; a
# vehicle that leaves the zone forward is still alongside); then it comes back over RISE_S. The hold is a state of each
# SIDE, counted on every frame from the two flags alone, whatever the share does (lateral off, a blinker, a non-finite
# model action, a share at 0 or pointing the other way): a part takes the weight of the side its published value
# points to, so one that has turned to the free side is published whole, and one that turns to a side flagged within
# HOLD_S is not. Every state of Phases 183 / 186 / 189 runs as without it (taken through Phase 186's 'usable' a blind
# spot let that gate's S-bend wait run out, and the share came on earlier than without the blind spot; the inner
# share's request and its account of what it published still read the parts unweighted, the cautious side), so each
# published part is that of the build without the gate times a weight in 0..1: never larger, never of the other sign;
# the car controller takes it off the bus at its own rate. Only the side a part points to counts: with a vehicle on
# both sides the share is off as well, and the bus follows the model plan there, as the build without the share does.
# (Phase 189's share had this condition on its target only, behind LANE_INNER_TAU_S, so the sum still pointed to the
# occupied side for up to 0.9 s.) A held share (non-finite model action) is set to 0 while its side's weight is below 1.
# Kill: LANE_AVOID_WITHHELD_BSM = False.
LANE_AVOID_WITHHELD_BSM = True
LANE_AVOID_WITHHELD_BSM_HOLD_S = 1.0
LANE_AVOID_WITHHELD_BSM_RISE_S = 0.3
# Phase 221 (report 246, owner's decision of 12-25: the model's avoidance goes first): both parts of the lane share come off
# the bus angle with one weight w that goes to 0 while the plan's move to the inside of the curve is too large for the curve
# it is in. The plan cuts every corner to the inside, and by more the sharper the corner is: an ordinary cut is a part of
# the arc of the curve, and at the entry of a bend it is there before the wheel turns, so the move is measured against the
# curvature AHEAD (the K of Phase 186: the larger of the plan's over the next 3 s and the measured one), not against the
# action's of this moment as the release of Phase 83 does (which lets go in ordinary bend entries as well, by design).
#   x = (plan - lane centre at the preview distance, + = inside) - (the usual spot, where that is inside)
#       - LANE_AVOID_FIRST_CURVE x |K| L^2 / 2
# w follows 1 at LANE_AVOID_FIRST_DEV_M[0] .. 0 at [1], over LANE_AVOID_FIRST_FADE_S[0] on the way down (full scale) and
# [1] on the way back. The usual spot is the one of the last frame at w = 1 (a young average takes over a move within 2-3 s,
# and the share would come back during it); without a known one the lane centre is it. 1 again (at the slow rate) without
# a curve, lines or a plan to read, with a blinker or in a lane change; 1 at once with lateral off. The published shares,
# their gates and every state behind them stay those of the build without it; w goes beside them
# (CarControlSP.laneAvoidFirstPct = 100 x (1 - w)), and the last step on the car's message takes that part of the share off
# the bus, on frames without a hand only (carcontroller _avoid_first_off_wire): how the car yields to a hand depends on the
# share that was on the bus the frame before, so a share faded here changed the gain a hand meets. The request is unchanged,
# and no hand signal is read here. What it cannot see: a small move (or one
# in a sharp bend) around something is as large as an ordinary cut and keeps its share. Kill: LANE_AVOID_FIRST = False.
LANE_AVOID_FIRST = True
LANE_AVOID_FIRST_DEV_M = [0.10, 0.25]
LANE_AVOID_FIRST_CURVE = 0.25
LANE_AVOID_FIRST_FADE_S = [0.3, 1.5]
# (2) Log only: the two parts of CarControlSP.laneAvoidWithheldDeg after their gates (laneShareWithheldDeg,
# laneShareInnerDeg) and why the inner share is 0 or reduced this frame (laneShareInnerFlags):
LIS_UNUSABLE = 1 << 0     # blinker / lane change / press / dropout, no plan curvature, lines or plan unreadable or too short,
#                           non-finite model action
LIS_NO_CURVE = 1 << 1     # |K| not above LANE_AVOID_WITHHELD_K[0]
LIS_SPEED    = 1 << 2     # the speed weight is below 1 (LANE_INNER_SPEED_MS)
LIS_PROB     = 1 << 3     # the lane-line weight is below 1 (LANE_CENTER_PROB; Phase 210: LANE_WEAK_PROB)
LIS_BSM      = 1 << 4     # a vehicle in the blind spot on the outer side, or item (1)'s weight on the published part below 1
LIS_WIDTH    = 1 << 5     # lane width out of LANE_INNER_WIDTH_M, or opening / closing
LIS_LEAVES   = 1 << 6     # the plan leaves the lane over the inner line (LANE_INNER_LEAVES_M)
LIS_OUT      = 1 << 7     # the car stands outside of the lane centre (LANE_INNER_OUT_M): less or none
LIS_REQ      = 1 << 8     # limited by the request (never beyond straight)
LIS_ENOUGH   = 1 << 9     # the planned inner margin is not short (with what the share of the last DELAY_S still wins)
LIS_WEIGHT   = 1 << 10    # Phase 186's weight on the published part is below LIS_WEIGHT_BELOW (curve weight, or 0: inside / waiting)
LIS_CAP      = 1 << 11    # at the lateral acceleration it may ask for (LANE_CENTER_ACC)
LIS_HYST     = 1 << 12    # a share is wanted and still inside its backlash (LANE_INNER_HYST_DEG): nothing published yet
LIS_WEIGHT_BELOW = 0.99   # (the weight only approaches 1: LIS_WEIGHT below this)
# Phase 205 (log only: nothing reads them; _log_step below). Three more bits in CarControlSP.laneShareInnerFlags, which
# are not reasons of the inner share (the route extractor gives them their own columns), and CarControlSP.pitchChange1s:
#   LLF_LATCAP: lateral is on and the lateral-acceleration limit of clip_curvature (MAX_LATERAL_ACCEL_NO_ROLL with the
#     roll term) holds the request under the demand this frame (not its jerk step, not MAX_CURVATURE).
#   LLF_OPEN_LEFT / LLF_OPEN_RIGHT: the lane opens to that side - the lane width at the car (the model's two inner lines
#     at x = 0) is more than LANE_OPEN_LOG_M above the narrowest of the last LANE_OPEN_LOG_S of model frames, that side's
#     line moved out more than the other, and the other line read LANE_OPEN_LOG_PROB or more on that narrowest frame (where
#     the opening began; asked of every frame since, the first road drive's own case - 2.9 to 4.1 m in a second, the
#     staying line falling from 0.94 to 0.75 meanwhile - sets no bit, and the whole drive has one episode instead of ten).
#   pitchChange1s: the car's pitch (calibrated pose, as carControl.orientationNED[1]) now minus PITCH_LOG_S ago, in
#     PITCH_LOG_UNIT_DEG, sampled every PITCH_LOG_EVERY control steps; 0 until a second of samples is there.
LLF_LATCAP     = 1 << 13
LLF_OPEN_LEFT  = 1 << 14
LLF_OPEN_RIGHT = 1 << 15
# Phase 209 (log only): LANE_OPEN_LOG_M 0.5 -> 0.4, the growth lane_opening_scan.py asks for. With 0.5 the bit was set
#   in 171 of the 326 hands-free openings that scan finds in 83 drives (52 %), with 0.4 in 260 (80 %); the bit is on
#   24 s instead of 13 s per hour of steering. The road case it is lowered for: a lane that widened 0.9 m over 2.5 s
#   and never 0.5 m within one second set no bit. Kill: LANE_OPEN_LOG_M = 0.5 (the bits of the build before).
LANE_OPEN_LOG_M = 0.4
LANE_OPEN_LOG_S = 1.0
LANE_OPEN_LOG_PROB = 0.8
LANE_OPEN_LOG_FRAMES = 21   # LANE_OPEN_LOG_S of model frames (20 Hz) and the one before
PITCH_LOG_S = 1.0
PITCH_LOG_EVERY = 5
PITCH_LOG_UNIT_DEG = 0.05
# Phase 84 (report 116, consistency audit): the Phase 80b / 82 / 83 states are cleared wherever the older lane-term states
# already were - lateral off cleared _lc_p/_lc_i/_lc_e but left the fit part (0.1e-3 on the first frame after 5 s off),
# the usual spot of the road before (lane terms at a quarter for seconds) and the 1 s blend exemption; a lane change
# kept or forgot the usual spot of the OLD lane depending on whether it lasted more or less than LANE_AVOID_RESET_S
# (logged lane changes: 5.0-7.9 s, half within 0.6 s of the limit) - now always forgotten, i.e. 3 s of warm-up in the
# new lane. A non-finite lane probability no longer wipes every lane-term state in one frame (weight 0 instead).
# Kill: LANE_STATE_RESET = False.
LANE_STATE_RESET = True
# Phase 88 (report 119 item 5): the lane fit comes in over 40-55 km/h instead of 45-60 - below 60 km/h the car still
# cut 11 cm to the inside of curves (45-60 km/h, 161 s) against 3.5 cm at 60-80 where the fit is fully on. Real
# controlsd replayed on b0 / b2 / b6 / aa / ac, steady hands-off curves of 45-60 km/h (137 s, 41 curves): the fit
# part's outward curvature goes from 2.7 to 4.6 % of the curve's (5.3 % at 60-80), outward in 98 % of the changed
# seconds; 35-45 km/h 0.0 -> 1.2 %; nothing changes from 60 km/h up. Fit state per frame p99 x 1.15, max equal,
# bit-14 edges + 4 %, steps of the final command identical. Simulation (R 400 / 200 / 125 m, 45 / 50 / 55 km/h):
# steady inside cut -2.1 / -1.8 / -1.6 cm (about a fifth), entry peak and S-curve swing smaller, 20 cm step overshoot
# + 0.5-1.3 points, delay margin 0.68 / 0.61 / 0.55 s (0.53 at 60 km/h), wheel activity + 2-5 %. 35-50 km/h was tried
# and rejected: twice the effect, but fit state steps p99 x 1.33 / max x 1.4 and wheel activity + 8.5 % at 50 km/h.
# Kill: LANE_FIT_SPEED_MS = [45.0 / 3.6, 60.0 / 3.6].
LANE_FIT_GAIN = 0.35
LANE_FIT_SPEED_MS = [40.0 / 3.6, 55.0 / 3.6]   # Phase 88 (was 45-60 km/h)
LANE_FIT_T_S = 1.5
LANE_FIT_RANGE_S = 1.0
LANE_FIT_RANGE_M = (15.0, 45.0)
LANE_FIT_ARM_M = 1.8
LANE_CENTER_KE_SPEED_MS = [45.0 / 3.6, 60.0 / 3.6, 80.0 / 3.6, 110.0 / 3.6]
LANE_CENTER_KE = [0.0, 0.0, 0.0, 0.0]      # 1/m per m of offset. Phase 79: [0, 0.3e-3, 0.3e-3, 0.15e-3]; off since Phase 82

# Phase 75 (report §103), controls side:
# 75j  While the model action is non-finite the held command (MODEL_NONFINITE_*) already contains the lane-centre
#      term; adding it again every frame made the command run away (14 x in 0.3 s). The add is skipped, the two states
#      are kept as they are. Kill: LANE_CENTER_NONFINITE_GUARD = False.
# 75n  Minimum steer speed with hysteresis: lateral goes off LAT_MIN_SPEED_HYST_MS below CP.minSteerSpeed (4 km/h) and
#      comes back above it (5 km/h) - it flapped for 0.1-2.2 s around 5.0 km/h. Kill: LAT_MIN_SPEED_HYST_MS = 0.0.
LANE_CENTER_NONFINITE_GUARD = True
# Phase 138 (audit ctl-2): while the model is non-finite the ANT firm-up is dropped and the published add follows the
# held command's ramp; lateral-off clears the non-finite frame count so a re-engage holds MODEL_NONFINITE_HOLD_S first.
# Gain is the same or lower (firm 0 re-enables the shadow cap). Kill: MODEL_NONFINITE_STATE_RESET = False (= HEAD).
MODEL_NONFINITE_STATE_RESET = True
# Phase 163: the recursive curvature state stays finite. One frame of NaN in carState.vEgo or vehicleParameters.roll (or,
# with lateral off, in the wheel angle the state follows) made clip_curvature return NaN (max(NaN, MIN_SPEED) is NaN), the
# next frame clipped around that NaN, and desired_curvature stayed NaN for the rest of the drive: the actuator finite-guard
# sent 0 deg every frame with latActive True. An infinite roll gave the finite limit instead (+-MAX_CURVATURE: 0.2 1/m on
# that frame, then 0.5-0.7 s back from the lateral-acceleration limit). On a frame whose result, speed or roll is not finite
# the last state now stays in place, held MODEL_NONFINITE_HOLD_S and then bled to 0 at MODEL_NONFINITE_RAMP_END_S (the model
# action's rule, with its own frame count; the first finite frame and lateral-off clear it). Today's publishers cannot send
# these values, and on finite inputs nothing is changed or written. Not covered: an infinite vEgo still raises in the angle
# controller's vehicle model, as before. Kill: CURVATURE_STATE_FINITE_GUARD = False (= Phase 161).
CURVATURE_STATE_FINITE_GUARD = True
# Phase 327: two inputs that today's publishers cannot send and the Phase 163 guard does not cover.
# VEHICLE_PARAMS_LAST_FINITE: a NaN / inf in vehicleParameters.stiffnessFactor, steerRatio or angleOffsetDeg made the angle
#   request NaN, and the actuator finite-guard then sent 0 deg with latActive True for as long as the value stayed bad (the
#   car straightens in a bend, no alert). Each of the three now keeps its last finite value on such a frame, so the request
#   goes on with the vehicle parameters of the frame before. With finite values the message is used as it is, nothing else
#   is computed from it. Kill: False (= the build before).
# LAT_OFF_INFINITE_SPEED: carState.vEgo = +-inf with lateral on raised ZeroDivisionError in the angle controller's
#   vehicle model and ended controlsd (noted under Phase 163). latActive is now False on such a frame: the car controller
#   sends its passive frame. A NaN speed stays with the Phase 163 rule. Kill: False (= the build before).
VEHICLE_PARAMS_LAST_FINITE = True
LAT_OFF_INFINITE_SPEED = True
# Phase 130 (report §152, t173 lens r2_lineswap gate F; c7 12-05 00:49:12-21): FACTORY-CAMERA ONE-SIDED MISMATCH FLAG.
# The model's left inner line migrated 0.4-1.2 m outward while the factory camera's (FR_CMR_03_50ms,
# carStateSP.fcamLane*) right line agreed with the model's within 0.06 m; the lane-centre terms steered to the wrong
# centre and the car drifted 0.4 m left until the driver pressed (-391 Nm at 00:49:21.3). lib/lane_oneside.py latches
# when on one side the model line lies > 0.4 m OUTSIDE the factory line while the other side agrees within 0.15 m for
# 0.3 s (its docstring has the hold / release rules). Published every frame: controlsState.laneOneSide and
# laneOneSideErrLeftM / RightM (model - factory line at the car, NaN = not comparable). Logs (t174, the flag replayed on
# the 26 route extracts): with op steering above 40 km/h outside lane changes (298 op-min) 15 episodes / 27 s on 8
# routes (c7 3, b6 5, ba 2, b0 / b2 / b4 / bb / c5 1; the other 90k flagged frames are op off, slow or around lane
# changes). c7 00:49:13.55-21.16 is flagged (the press came at 21.3; 00:49:23.97 / 33.42 again, the same stretch) and
# 1.93e-3 s of the 2.31e-3 s lane term it would remove there pointed away from the factory centre; b6 T2025.0 (2.6 s, 67
# km/h) and T6041.4 (1.4 s, 50 km/h) are the counter-cases: 1.27e-3 s removed, all of it toward the factory centre.
# LANE_ONESIDE_GATE (SHIPPED OFF: log only, steering bit-identical): True multiplies the lane-centre terms
# (_lane_center: proportional, integral, own-offset and fit parts; the anticipation / entry-lead parts are the plan's
# and stay) by the flag's weight - 0 at once while latched, back to 1 over 1.5 s - and holds the lane-centre learning
# states while latched (the model's lines are the wrong ones). Removes authority only. Kill: LANE_ONESIDE_LOG = False
# (no flag computed, fields False / NaN); LANE_ONESIDE_GATE = False (shipped).
# Phase 148 (report §179 5.2 / §180): log cleanup - the flag is not computed and controlsState.laneOneSide* are not written
# (unused since 12-07; the route extractor reads the factory lines from the raw 0x1B5, fcam_l / fcam_r). card.py no longer
# writes carStateSP.fcamLane* either (card.py FCAM_LANES_LOG). To bring Phase 130 back set both True (the gate needs both).
LANE_ONESIDE_LOG = False
LANE_ONESIDE_GATE = False
# Phase 105 (report 140): no learning while a hand is on the wheel. Of the lateral states only two LEARN from where the
# car is: the lane-centre integral (_lc_i, Phase 77) and the Phase 83 'usual spot' average (_lc_usual). Both ran on with a
# hand resting below the EPS press threshold and learnt the driver's push as road bias / as the usual spot (b0-b6
# replay: integral moved up to 0.11 deg of wheel per hand-on episode, usual spot up to 0.24 m), which the integral then
# steered against after the let-go. While a hand is on - the EPS flag, or the car controller's hand flags
# (carStateSP.handFlags HAND_ON / HAND_PRESS: driver_pressed, or hold-compensated driver torque >= HAND_ON_NM; HAND_HOD:
# the car's capacitive HOD 1-4 while valid and fresh) - and for LEARN_FREEZE_QUIET_S after it, both are held exactly
# (no update, no bleed); the usual spot is not started from a hand-held position either. The proportional lane parts,
# the entry lead and the avoidance weight are not learners and run as before. HOD only ever stops learning here; it
# never gates or scales steering. A missing / stale carStateSP reads as no hand (only the EPS flag then holds).
# Kill: LEARN_FREEZE_HANDS = False (HOD part alone: LEARN_FREEZE_HOD = False).
LEARN_FREEZE_HANDS = True
LEARN_FREEZE_QUIET_S = 0.3
LEARN_FREEZE_HOD = True     # HOD 1-4 counts as a hand (learning only). Kill of that part: False
# Phase 263: the 1 s without a hand that the lane-opening / curve-entry / taper terms (Phases 228-233) wait for counts a press
# and column torque only. It took the learning freeze's count, so the touch sensor (HOD) had a say in the request by a
# detour; no steering path reads it now. Kill: False (the count of the learning freeze, as before).
PREVIEW_QUIET_NO_HOD = True
HAND_ON = 1        # carStateSP.handFlags bits (opendbc hyundai carcontroller.py HF_*; HAND_HOD set by card.py)
HAND_PRESS = 2
HAND_HOD = 4
# Phase 106 (report 140): while the driver presses the request keeps only the model's curvature. Our additive lane terms
# (lane centre P / integral / own-offset, lane fit, entry lead) fade out over PRESS_FADE_OUT_S when a press starts (EPS
# flag or carStateSP.handFlags HAND_PRESS = driver_pressed) and back in over PRESS_FADE_IN_S after it (smoothstep, so the
# Phase 104 fast return chases a request without a step). An overlay: every controlsd state runs as without the phase,
# and the faded part is taken off only up to the wheel's curvature (toward the wheel, never past it). The request
# without the fade stays actuators.steeringAngleDeg - every gain path of the car controller reads it as before - and the
# difference goes out as CarControlSP.pressFadeDeg, which the car controller applies to its WIRE only (again only toward
# the wheel): the authority is exactly the one without the phase and the force against the driver (gain x |wire - wheel|)
# can only be smaller. Kill: PRESS_MODEL_ONLY = False.
PRESS_MODEL_ONLY = True
PRESS_FADE_OUT_S = 0.3
PRESS_FADE_IN_S = 0.4
# Phase 90: tight-curve trim. The command is MODEL_K_TRIM less curvature than the model asks
# above MODEL_K_TRIM_K[1] (radius < 90 m), fading in from MODEL_K_TRIM_K[0] (125 m). No lane lines. Kill: MODEL_K_TRIM = 0.0.
MODEL_K_TRIM = 0.07
MODEL_K_TRIM_K = [8e-3, 11e-3]   # 1/m
MODEL_K_TRIM_V_MS = [20.0 / 3.6, 30.0 / 3.6]   # no trim below 20 km/h, full above 30 (junction turns are not cut inside). Kill: [-2.0, -1.0]
LAT_MIN_SPEED_HYST_MS = 1.0 / 3.6

# Phase 6g-1: floor on the model-confidence damping below. The damping blends the
# command toward the PREVIOUS (straighter) curvature when lane/position confidence
# drops, which on corner entry right after an intersection (low lane confidence as
# lines reconnect) froze op near-straight and the car ran wide to the outside line
# (ccnc-drivelog 0x40 seg9 ~10 min, left line 0.53 m; seg5 right line 0.77 m w/ driver
# takeover). Floor confidence so a low-confidence transition can still pull at most
# (1 - CONF_FLOOR) toward the stale command. Kill switch: CONF_FLOOR = 0.0 (pre-6g-1).
LAT_CONF_FLOOR = 0.5
# Phase 6g-2: taper the floor to 0 at a TRUE lane dropout. ccnc-drivelog 0x42 seg4
# (KST 07:25:24, S-curve reversal) showed the flat floor letting a low-confidence
# _lookahead_curvature spike (~0.024 1/m) through while lane probs collapsed to
# 0.07: op over-commanded desiredCurvature 2.6x and swung the wheel to -35° until
# the driver grabbed (-1166 Nm). Below CONF_FLOOR_LANE_LO the floor is removed so
# confidence falls toward 0 and the command freezes (pre-6g-1 behaviour = spike
# blocked); the reconnection band [LO, HI] keeps the floor that fixed seg9/seg5.
CONF_FLOOR_LANE_LO = 0.20
CONF_FLOOR_LANE_HI = 0.30
# Phase 39: lane-DROPOUT latch. 6g-2 only truly freezes at lane_min <= 0.05
# (conf_l = interp(lane_min, [0.05, 0.30])); a real dropout sits at 0.08-0.23
# and is HALF-PASSED at 0.15-0.7 per 100 Hz frame, i.e. the plan goes through
# within ~0.1 s. i6nv3 route 00000004 seg 8 (09-06, 55-67 km/h): both lines
# at p50 0.13 for 7 s, the model plan swung to -11.8e-3 1/m (wheel +29 deg),
# op followed (controlsState -10.0e-3) and the car crossed the line until the
# driver grabbed at -674 Nm. Latch: enter below LANE_LO, exit after
# DROPOUT_EXIT_S above LANE_HI; while latched the plan is ignored and the
# command DECAYS toward the measured vehicle curvature (tau DROPOUT_TAU_S) —
# "hold what the road/driver has" instead of freezing a stale command for the
# whole blackout (offline replay: peak -11.1e-3 -> -5.3e-3 with a plain freeze,
# lower still with the decay). Kill: LANE_DROPOUT_LATCH = False.
# Phase 39-2 (i6nv3 route 00000005, 09-07 commute, 38 min): the 39 latch fired 74 times
# (175 s latched): 39 below 25 km/h (intersection turns / unmarked lanes, where the
# lines leave the camera view and the plan is RIGHT), 33 with a blinker or an ALC in
# progress (crossing a line drops the probs by design), 41 ran into the 3 s cap and
# re-latched every 6 s on unmarked roads, and in real corners the decay-to-straight
# pulled op out of the curve (seg 8: cmd -9.1e-3 decayed to -1.2e-3 while the road
# was -14e-3 — the driver steered through at 664 Nm). Rework:
#   * HOLD the pre-dropout command instead of decaying it to straight (a corner is
#     kept, a straight stays straight; the decay had no basis in the road);
#   * enter only after ENTRY_S continuous frames below ENTRY_LM (single-frame dips
#     at 0.13-0.19 were most of the 74), and only above MIN_SPEED;
#   * never during / right after a lane change or with a blinker on;
#   * after any release, re-arm only once the lines are back (LANE_HI for REARM_S) —
#     an unmarked road gets ONE hold, then the 6g blend follows the model as before.
LANE_DROPOUT_LATCH = True
LANE_DROPOUT_ENTRY_LM = 0.15      # entry threshold (the 6g blend floor still tapers from LANE_LO)
LANE_DROPOUT_ENTRY_S = 0.3        # continuous frames below ENTRY_LM before latching
LANE_DROPOUT_MIN_SPEED = 40.0 / 3.6
LANE_DROPOUT_EXIT_S = 0.5         # continuous frames above LANE_HI to release
LANE_DROPOUT_MAX_S = 3.0          # hand back to the 6g blend after this long
LANE_DROPOUT_REARM_S = 1.0        # lines back above LANE_HI this long before a new latch may start
LANE_DROPOUT_LC_HOLDOFF_S = 1.0   # no latch this long after a lane change ends
CONF_BLEND_LC_EXEMPT = True       # Phase 80b: no low-confidence blend during op's own lane change. Kill: False
CONF_BLEND_LC_AFTER_S = 1.0       # ... and this long after it
# Phase 49 (i6nv3 routes 3d-42, 10-07..10-12, CD210, report §39/§40): the latch fired 39 times / 64 s in 1.9 h of
# lateral control ("Lane Lines Lost" repeating). 12 had the OTHER inner line clear at 0.71-0.98 — every one the
# curb/wall-side right line weak in the rightmost lane (Namsan tunnel 1: right 0.14-0.19, left 0.97, four alerts in one
# minute) — with hold = plan = road, i.e. an alert and nothing else; 17 were < 60 km/h intersection turns where the
# lines leave the camera, the driver was already turning (16 grabs) and the hold kept the pre-turn command against a
# plan that was right (10 of 17). Replayed on the six routes (39/39 logged latches reproduced) -> 10 latches / 7.8 s
# (probes/dropout_sim.py "P49"):
#   * both inner lines must be weak: the stronger one also below LANE_DROPOUT_MAX_LM (one clear line anchors the plan;
#     the Phase 41 rate cap still covers the weak-line side at lane_min < 0.3, hands off), and a running hold ends
#     once the stronger line is back above CONF_FLOOR_LANE_HI for EXIT_S (LANE_DROPOUT_EXIT_ON_ONE_LINE);
#   * no latch while the driver holds the wheel (carState.steeringPressed): a press restarts the 0.3 s entry debounce
#     (a hold needs 0.3 s hands-off with both lines gone — letting go mid-turn must not snap to a stale command), and
#     a press ends a running hold (one hold per blackout, as for a lane change). While the driver holds, the car
#     controller's grip yield already drops op's authority to <= 0.2 in ~0.17 s (Phase 42/44a), so the hold mostly
#     fought a driver who was turning.
# Trade-off: the original Phase 39 case (route 04 seg 8, both lines 0.14/0.09, hands resting on the wheel) is no longer
# held; it is left to the grip yield and the Phase 41 6 deg/s cap. Kill (pre-49 behaviour): LANE_DROPOUT_MAX_LM = 1.01,
# LANE_DROPOUT_HANDS_OFF = False, LANE_DROPOUT_EXIT_ON_ONE_LINE = False.
LANE_DROPOUT_MAX_LM = CONF_FLOOR_LANE_HI   # the stronger inner line must be below this too
LANE_DROPOUT_HANDS_OFF = True
LANE_DROPOUT_EXIT_ON_ONE_LINE = True
# Phase 56 (report §56/§57): turn exits. Both op-caused line crossings on the 55b drives (4a t455 / t2990, 0.6 m over
# the right line) came straight out of an intersection right turn while accelerating through 40 km/h: the new road's
# lines read 0.0-0.3, so the dropout latch held the command of 0.3 s earlier — a turn still unwinding (+6.1 / +8.1e-3
# vs the model's +4 -> +0.2) — and once the lines returned the Phase 41 6 deg/s cap let it go slowly (command 3e-3
# right of the model for 1.4-1.9 s). The driver's counter-torque (100-470) stayed under the 350 EPS press threshold.
# Phase 46+ logs: 14 of 46 dropout holds were such stale-turn holds (3 of 5 on 55b). Turn-exit window = the CAR's
# curvature (wheel angle) peaked >= TURN_EXIT_K within TURN_EXIT_S and the model action is now <= 1/TURN_EXIT_RATIO
# of that peak: 7.5 % of active frames >= 30 km/h; it would have blocked 17 of the 46 holds, both crossings among them.
# (a) no dropout latch in that window; (b) in that window a command moving toward straight is not rate-capped by
# Phase 41 (treated like a declared manoeuvre); (c) a held dropout ends when the driver turns against it with
# >= LANE_DROPOUT_COUNTER_TQ (angle = -curvature: opposing torque has the SAME sign as the held curvature);
# (d) in that window a command moving toward straight is not frozen by the 6g low-confidence blend either (replay of
# 4a t451-458 through the real state_control: without (d) the blend kept the command 1-2e-3 above the unwinding model
# for 1 s).
# Kill: TURN_EXIT_K = 1e9 (a, b), LANE_DROPOUT_COUNTER_TQ = 1e9 (c).
TURN_EXIT_K = 8e-3                    # 1/m (radius 125 m): intersection / tight-turn scale
TURN_EXIT_S = 5.0
TURN_EXIT_RATIO = 2.0
LANE_DROPOUT_COUNTER_TQ = 200.0       # carState.steeringTorque units (EPS press threshold 350)
TURN_EXIT_SOFT_EXEMPT = True          # (b) Phase 41 cap and (d) 6g blend exemption while unwinding; False = (a)+(c) only
# Phase 94: (b) starts only when the action is down to half the peak. Until then the Phase 41 cap (30 deg/s in a curve)
# holds the turn the model has already taken back and lets it go at the ISO limit the moment (b) opens - b6 14:07 (right
# bend, 36 km/h, inner line weak, tyre on the line): 10.8 deg of wheel more than the logged model output, then 14.4 deg in 0.1 s.
# In and just after a tight turn (the car's curvature >= TURN_EXIT_K within TURN_EXIT_S) the cap unwinds at
# TURN_UNWIND_DPS once it has held an unwind back for LOWCONF_UNWIND_AFTER_S (lowconf_rate_cap.py): 10.8 -> 4.4 deg and
# 14.4 -> 9.2 deg there (open-loop replay; against the request the cap follows in the replay 11.3 -> 6.2 deg). Toward straight on the same side only: a request across zero, a dip shorter
# than the wait, and every turn-in are capped as before; a press starts the wait over (b4 11:51: 0.19 s hands-off
# between two presses, the driver then wanted MORE turn - unchanged). Below TURN_UNWIND_MAX_MS only (both events are
# at 36-38 km/h): the rule never runs on a frame at 45 km/h or above. A command it left less wound can still differ
# for up to about 1 s after the gate, so 80 km/h is out of reach of that up to about 9 m/s^2 of acceleration out of
# the bend (synthetic sweep, report 133); at 10-14 m/s^2 up to 2.6 deg less wound (toward straight) at 80-97 km/h.
# One case where the command is MORE wound than without the rule: a lane-departure hold (after the cap) that blocked
# the unwind. Without the rule the cap's own state runs on at 30 deg/s behind the hold and the command jumps to it on
# release; with the rule the cap goes on from the command that was sent and leaves at TURN_UNWIND_DPS, so for up to
# 0.3 s it is the more wound of the two (away from the flagged line, smaller 0.1 s change).
# Kill: TURN_UNWIND_DPS = 0.0.
TURN_UNWIND_DPS = 60.0
TURN_UNWIND_MAX_MS = 45.0 / 3.6
# Phase 57 (report §59, routes 50-52): in a CURVE the model's plan is right even when the lane lines read low — on the
# Namsan road (lines 0.1-0.5) the Phase 41 6 deg/s cap and the 6g blend held the command 1.5-4 s behind the model on
# the second corner of S-bends (4a-like late response, then a jump when the lines returned). All Phase 46+ logs: when
# the cap / blend acted with |action| >= 2e-3 the model action was closer to the car's path 0.6 s later in 56-63 % of
# frames (median error 2.5-3.0 vs 3.5-4.8e-3) and the driver grabbed 2-4x more often, mostly WITH the model's turn.
# The cap and the blend were made for merges / splits on near-straight road (|action| small), so they fade out with
# |action|: cap rate 6 -> 30 deg/s and confidence floor -> 1 over LOWCONF_CURVE_K. Kill: LOWCONF_CURVE_K = [1e9, 1e9].
LOWCONF_CURVE_K = [1.5e-3, 3.0e-3]   # 1/m: |model action| at which the low-confidence restraints start / have faded out
# Phase 93: a dropout hold keeps the model from winding IN on a road without lines; it has no reason to keep the car
# turning when the model itself has asked for less for a while. b6 06:14 (junction, 43 km/h): the hold froze -5.39e-3
# at the peak of a left jog for 1.55 s while the request unwound to -1.3e-3, and the driver steered back. Once the
# request has stayed below the held value for LANE_DROPOUT_UNWIND_S the hold follows it, limited to between straight
# and the held value (never more curvature than was held, never the other side) and moving no faster than
# LOWCONF_RELEASE_DPS in either direction; a shorter dip stays frozen (b5 35:29: a 0.8 s dip and back in a ramp).
# A single frame in which the request is not lower (or the model is not finite) ends the unwind: the hold goes back
# to the held value at LOWCONF_RELEASE_DPS and the wait starts over.
# Only in a hold that has stayed below LANE_DROPOUT_UNWIND_MAX_MS: from the frame the speed first reaches it the hold
# goes back to the held value at LOWCONF_RELEASE_DPS and is the plain freeze for the rest of that hold (holds start at
# 40 km/h). Not a structural speed limit: a command left less wound is carried on by the stages after the hold.
# SHIPPED OFF (0.0): open decisions in CHANGELOG Phase 93. On: LANE_DROPOUT_UNWIND_MAX_MS = 60.0 / 3.6. Kill: 0.0.
LANE_DROPOUT_UNWIND_MAX_MS = 0.0
LANE_DROPOUT_UNWIND_S = 1.0
# Phase 220 (report §245; drives of 12-25): in a bend the freeze left the car wide - two of the four holds stayed 37-47e-4
# 1/m short of a plan that was right (49 km/h, a junction without paint: 0.095 held, 0.142 asked per 10 m; the car ran to the
# centre line and the driver pulled 1101 Nm). A hold that starts IN a bend (|held curvature| >= LANE_DROPOUT_CURVE_K, the
# level at which Phase 57 trusts the plan with weak lines) follows a plan that winds further in on the same side, at most to
# LANE_DROPOUT_CURVE_MAX x the held value and at LOWCONF_RELEASE_DPS; when the plan asks for less it goes back to the held
# value and stays there. On a straight the freeze is unchanged (route of 09-06: the plan swung away from a straight).
# Kill: LANE_DROPOUT_CURVE_K = 1e9.
LANE_DROPOUT_CURVE_K = 3.0e-3
LANE_DROPOUT_CURVE_MIN = 1.1       # the plan must ask for this much more than is held (its jitter is not a tighter bend)
LANE_DROPOUT_CURVE_MAX = 2.0
# Phase 115 (report 145, c0 07:53:57): a hand held against op while the lane lines fade. In a 45 km/h left curve the
# driver steered the car right (press, wheel -25 deg); the model's plan follows the car, and when the press eased off it
# swung back to the lane (request -25 -> +22 deg, lines 0.06-0.5) while the driver kept holding -200..-320 Nm (under the
# 350 press threshold) for 2.5 s: gain 0.1 <-> 0.8 against the hand, the wire 6 deg from the wheel (Phase 58 cap), a
# Lane Lines Lost alert and a cruise cancel. Nothing in the lane-loss chain is built for it: the 6g blend and the Phase 41
# cap trust the plan in a curve (Phase 57), the dropout latch is off in a turn exit (56a) and a counter-torque ends a hold
# at once (56c, which then hands over to the same plan), and Phase 111 yields on ACC straights only. Logs b0-c3: 166
# such episodes (lane < 0.5 in a curve, the request moving >= 5 deg away from the wheel within 1 s against an opposing
# hand of >= 120 Nm), 84 % the model plan itself.
# While the lines are faded (lane_min < HAND_LANE_GAP_LM now or within HAND_LANE_GAP_LM_HOLD_S) and a hand holds the wheel
# AGAINST op's side of it in the hand band (the car controller's HAND_ON flag - hold-compensated torque - with the raw
# torque >= HAND_LANE_GAP_TQ opposing the request's side of the wheel, no press; started at >= HAND_LANE_GAP_MIN_MS), the
# request may move toward the wheel freely but away from it only HAND_LANE_GAP_AWAY_DPS faster than the gap it had, and
# the allowed gap narrows at HAND_LANE_GAP_DOWN_DPS down to HAND_LANE_GAP_MIN_DEG. Once the hand has stayed under
# HAND_LANE_GAP_OFF_TQ for HAND_LANE_GAP_QUIET_S, the lines are back, a press starts (the press yield's) or the speed falls
# below MIN_MS - HYST_MS, the allowed gap widens at HAND_LANE_GAP_UP_DPS until it no longer binds.
# Wire only, as Phase 106: actuators and every controlsd state keep the request; the part beyond the allowed gap goes out
# in CarControlSP.pressFadeDeg (the larger of the two overlays), which the car controller applies to its wire only, toward
# the wheel, never past it, with the gain lowered where the governor cannot follow - gain and gain x |wire - wheel| never
# above HEAD. HOD never counts. Replay b0-b6 + c0: 0 frames with more gain or more force (strict or not); c0 fight
# (1251.5-1255.5) force mean 1.92 -> 0.08, peak 6.66 -> 1.20 gain-deg. The closed-loop sim has no driver: C1-C6 identical.
# Kill: HAND_LANE_GAP = False.
HAND_LANE_GAP = True
HAND_LANE_GAP_LM = 0.5
HAND_LANE_GAP_LM_HOLD_S = 1.0
HAND_LANE_GAP_TQ = 120.0          # raw |carState.steeringTorque| (driver press threshold 350 untouched)
HAND_LANE_GAP_OFF_TQ = 80.0
HAND_LANE_GAP_QUIET_S = 0.3
HAND_LANE_GAP_MIN_DEG = 2.0
HAND_LANE_GAP_AWAY_DPS = 0.0
HAND_LANE_GAP_DOWN_DPS = 10.0
HAND_LANE_GAP_UP_DPS = 10.0
HAND_LANE_GAP_RELEASE_DEG = 30.0
HAND_LANE_GAP_MIN_MS = 30.0 / 3.6    # starts at or above (junction turns by hand stay the press yield's / Phase 106's)
HAND_LANE_GAP_PRESS = False          # a press (EPS flag / driver_pressed) neither starts it nor keeps it
HAND_LANE_GAP_HYST_MS = 5.0 / 3.6    # and it ends below MIN_MS - HYST_MS
# Phase 263: the allowed gap itself also goes to the car controller (CarControlSP.handGapCdeg), which keeps the angle it really
# sends at that gap and opens it while nobody opposes (values.py HAND_LANE_GAP_ON_WIRE / HAND_LANE_GAP_RELIEF). Everything here
# and pressFadeDeg are unchanged. Kill: False (field 0 - the car controller's message is the build before).
HAND_LANE_GAP_SEND = True

# Non-finite model action handling. A NaN/inf model_v2.action.desiredCurvature
# reaches the recursive state below: self.desired_curvature (via np.clip in
# clip_curvature) latches NaN PERMANENTLY, and the actuator finite-guard then
# zeroes curvature/steeringAngleDeg every frame — one glitch frame = a silent,
# unrecoverable 0-deg steering command for the rest of the drive.
# A short PURE HOLD of the last command rides out a transient glitch with no
# jerk. It must be BOUNDED, though: nothing downstream (selfdrived only checks
# frameDropPerc/posenetOK, never the value) faults on a model that keeps
# emitting non-finite actions, so an unbounded hold would keep the car turning
# on a stale curvature indefinitely with no alert. After the hold window the
# target is ramped to straight ("bleed, not hold").
# Kill switch: RAMP_END_S = HOLD_S = large -> pure hold.
MODEL_NONFINITE_HOLD_S = 0.20      # pure hold (identical to the last command)
MODEL_NONFINITE_RAMP_END_S = 2.20  # ramp factor reaches 0 here; it multiplies the previous output every frame, so the
                                   # command is at 0.76 / 0.09 / 0.00 of the held value 0.3 / 0.5 / 0.7 s into the gap

# Phase 323 (PLAN_SMOOTH): the action of a model frame is the plan smoother's (drive_helpers.PlanSmoother, next to the
# plan window whose result the model hands over: the selection of the plan's points over successive frames, inside a
# tube of tyre clearance). One step per model frame where the frame is taken, so every reader of the action sees the
# same value. Kill: PLAN_SMOOTH = False (the action is the model's, no state is made).
PLAN_SMOOTH = True


# ---- Phase 155 (LANE_CENTER_I_*): module functions (the tests drive _lane_center with a bare namespace as self)
def _lcb_bias(self, integ: float) -> float:
  """Phase 155: the integral's output = clip(integ, LANE_CENTER_I_CAP) (integ itself while within the cap); under a hand
  the hand reference _lcb_ih (HEAD's integral) exactly, blended back over LANE_CENTER_I_HAND_BLEND_S after it."""
  out = integ if abs(integ) <= LANE_CENTER_I_CAP else float(_clip(integ, -LANE_CENTER_I_CAP, LANE_CENTER_I_CAP))
  ih = float(getattr(self, "_lcb_ih", 0.0))
  wq = min(getattr(self, "_lcb_hq", 10 ** 6) * DT_CTRL / LANE_CENTER_I_HAND_BLEND_S, 1.0)
  if wq < 1.0 and math.isfinite(ih):
    out = ih + wq * (out - ih) if wq > 0.0 else ih
  return out


def _step_lane_integral(integ, frozen, w_i, k_action, e0, seen, wa):
  """One update for either the learned integral or the hand reference."""
  if frozen:
    return integ
  if w_i > 0.0:
    if abs(k_action) < LANE_CENTER_I_MAX_K and LANE_CENTER_KI > 0.0:
      integ = float(_clip(integ + LANE_CENTER_KI * w_i * e0 * DT_CTRL, -LANE_CENTER_I_CAP_FREE, LANE_CENTER_I_CAP_FREE))
  elif not seen or wa >= 0.5:
    integ *= max(1.0 - DT_CTRL / LANE_CENTER_I_BLEED_S, 0.0)
  return integ


def _update_lane_integrals(self, integ, frozen, w_i, k_action, e0, seen, wa):
  """Share an update only when the hand and free states and release conditions agree."""
  updated = _step_lane_integral(integ, frozen, w_i, k_action, e0, seen, wa)
  ih = float(getattr(self, "_lcb_ih", 0.0))
  if LANE_CENTER_COMPACT and ih == integ and (not seen or wa == self._lc_wa):
    ih = updated
  else:
    ih = _step_lane_integral(ih, frozen, w_i, k_action, e0, seen, self._lc_wa)
  # A frozen non-finite reference is ignored by _lcb_bias until learning resumes.
  self._lcb_ih = ih if frozen or math.isfinite(ih) else 0.0
  return updated


def _usual_known(self):
  """the usual spot of Phase 83 has its warm-up behind it, so the term gives way to an avoiding plan"""
  return getattr(self, "_lc_usual", None) is not None and getattr(self, "_lc_usual_n", 0) * DT_CTRL >= LANE_AVOID_WARMUP_S


def _lane_raw_parts(mf, v, w, cd_, pd, dist, e0, k_action, cap, bias):
  """The capped lane-term parts before their low-pass (Phase 73c P, Phase 77 own offset, Phase 82 fit) at weight w.
  Phase 183 evaluates them a second time at the release weight 1."""
  raw_e = 0.0; raw_f = 0.0
  raw = float(_clip(LANE_CENTER_WEIGHT * w * 2.0 * ((cd_ + bias) - pd) / dist ** 2, -cap, cap))
  if not LANE_CENTER_COMPACT or any(LANE_CENTER_KE):   # Phase 77: disabled since Phase 82
    ke = float(_interp(v, LANE_CENTER_KE_SPEED_MS, LANE_CENTER_KE))
    raw_e = float(_clip(ke * w * e0, -cap - raw, cap - raw)) if ke > 0.0 else 0.0
  wf = w * float(_interp(v, LANE_FIT_SPEED_MS, [0.0, 1.0])) if LANE_FIT_GAIN > 0.0 else 0.0
  if wf > 0.0 and math.isfinite(k_action):                              # Phase 82: fit to the lane near the car
    ft = mf.lane_fit(float(_clip(v * LANE_FIT_RANGE_S, LANE_FIT_RANGE_M[0], LANE_FIT_RANGE_M[1])))
    if ft is not None:
      _, psi_l, k_l = ft
      lf = max(v * LANE_FIT_T_S, 10.0)
      fit = 1.432 * e0 / lf ** 2 + 1.653 * (psi_l - LANE_FIT_ARM_M * k_l) / lf + k_l
      raw_f = float(_clip(LANE_FIT_GAIN * wf * (fit - k_action), -cap - raw - raw_e, cap - raw - raw_e))
  return raw, raw_e, raw_f


def _lane_filters(self, raw, raw_e, raw_f):
  """Filter the capped P + F command together. Keep F for diagnostics and separate Phase 84 resets."""
  primary = getattr(self, "_lc_p", 0.0)
  pe = getattr(self, "_lc_e", 0.0)
  pf = getattr(self, "_lc_f", 0.0)
  alpha = DT_CTRL / (LANE_CENTER_TAU_S + DT_CTRL)
  if LANE_CENTER_COMPACT:
    primary += pf
    raw += raw_f
  primary += alpha * (raw - primary)
  if pe or raw_e or not LANE_CENTER_COMPACT:
    pe += alpha * (raw_e - pe)
  pf += alpha * (raw_f - pf)
  return primary, pe, pf


def _lane_rain_fade(self, lane_prob):
  """When enabled, track confidence even in the dry so rain entry has a warm estimate."""
  if LANE_CENTER_COMPACT and not LANE_CENTER_RAIN_FADE:
    return 0.0, 1.0
  rs = getattr(self, "_lc_rs", 1.0)
  q = float(_interp(lane_prob, LANE_CENTER_PROB_RAIN, [0.0, 1.0])) if math.isfinite(lane_prob) else 0.0
  rs = rs + DT_CTRL / (LANE_CENTER_RAIN_FALL_TAU_S + DT_CTRL) * (q - rs) if q < rs else min(q, rs + LANE_CENTER_RAIN_RISE_PER_S * DT_CTRL)
  self._lc_rs = rs
  rw = min(float(getattr(self, "_rain_w_lane", 0.0)), 1.0)
  return (rw if LANE_CENTER_RAIN_FADE and rw >= 1e-3 else 0.0), rs


def _lane_open_side(h) -> int:
  """Phase 205 (log only): LLF_OPEN_LEFT / LLF_OPEN_RIGHT / 0 from the last model frames' (y left, y right, p left,
  p right) at the car, newest last (y + = right)."""
  yl, yr = h[-1][0], h[-1][1]
  j, w0 = 0, math.inf
  for i, x in enumerate(h):
    if x[1] - x[0] < w0:
      j, w0 = i, x[1] - x[0]
  if not (yr - yl) - w0 > LANE_OPEN_LOG_M:
    return 0
  left = (h[j][0] - yl) > (yr - h[j][1])      # the line that moved out more since the narrowest frame
  if not h[j][3 if left else 2] >= LANE_OPEN_LOG_PROB:   # the other line, where the opening began
    return 0
  return LLF_OPEN_LEFT if left else LLF_OPEN_RIGHT


class _LogState:
  """Phase 205 (log only): the log step's own state, in one object (no plain attribute of Controls is added): the last
  model frame's key, the lane lines of the last second, the lane-open bits, the published bits, the step count, the pitch
  samples of the last second and the published pitch change."""
  __slots__ = ("key", "lane", "open", "bits", "n", "ph", "pitch")

  def __init__(self):
    self.key, self.open, self.bits, self.n, self.pitch = None, 0, 0, 0, 0
    self.lane = deque(maxlen=LANE_OPEN_LOG_FRAMES)
    self.ph = deque(maxlen=int(round(PITCH_LOG_S / (PITCH_LOG_EVERY * DT_CTRL))) + 1)


def _log_step(self, mf, lat_cap: bool) -> None:
  """Phase 205 (log only): the bits and the pitch change controlsd_ext publishes (_lg.bits, _lg.pitch). Reads the model
  frame's cached lane lines and the calibrated pose; writes only its own state, which nothing else reads."""
  lg = getattr(self, "_lg", None)
  if lg is None:
    lg = self._lg = _LogState()
  if mf.key != lg.key:                        # a new model frame
    lg.key = mf.key
    ln = mf.bsm_lane
    if ln is None or not (math.isfinite(ln[0]) and math.isfinite(ln[1])):
      lg.lane.clear()
      lg.open = 0
    else:
      lg.lane.append(ln)
      lg.open = _lane_open_side(lg.lane)
  lg.bits = (LLF_LATCAP if lat_cap else 0) | lg.open
  lg.n += 1
  if lg.n % PITCH_LOG_EVERY == 1:
    pose = getattr(self, "calibrated_pose", None)
    x = float(pose.orientation.xyz[1]) if pose is not None else math.nan
    if not math.isfinite(x):
      lg.ph.clear()
      lg.pitch = 0
    else:
      lg.ph.append(x)
      d = math.degrees(x - lg.ph[0]) / PITCH_LOG_UNIT_DEG if len(lg.ph) == lg.ph.maxlen else 0.0
      lg.pitch = int(_clip(round(d), -127, 127))


class _HeldParams:
  """Phase 327: vehicleParameters with the three values of _vehicle_params_finite replaced; the rest is the message's."""
  __slots__ = ("_m", "stiffnessFactor", "steerRatio", "angleOffsetDeg")

  def __init__(self, m, x, sr, ao):
    self._m, self.stiffnessFactor, self.steerRatio, self.angleOffsetDeg = m, x, sr, ao

  def __getattr__(self, name):
    return getattr(self._m, name)


class _LastParams:
  """Phase 327: the last finite three (an object, so that the control object's plain state stays the build before's)"""
  __slots__ = ("v",)


def _vehicle_params_finite(self, lp):
  """Phase 327 (VEHICLE_PARAMS_LAST_FINITE): the message itself while its stiffnessFactor, steerRatio and angleOffsetDeg
  are finite; else the same message with each non-finite one of the three at its last finite value (before any: 1.0, the
  car's steer ratio, 0 deg). The frames are counted, the first one is logged."""
  last = getattr(self, "_lp_last", None)
  v = (lp.stiffnessFactor, lp.steerRatio, lp.angleOffsetDeg)
  if math.isfinite(v[0]) and math.isfinite(v[1]) and math.isfinite(v[2]):
    if last is None:
      last = self._lp_last = _LastParams()
    last.v = v
    return lp
  n = self.lp_nonfinite_frames = getattr(self, "lp_nonfinite_frames", 0) + 1
  if n == 1:
    cloudlog.error(f"vehicleParameters not finite {v}: the last finite values stay in use")
  old = last.v if last is not None else (1.0, float(self.CP.steerRatio), 0.0)
  return _HeldParams(lp, *(a if math.isfinite(a) else b for a, b in zip(v, old, strict=True)))


def _lcb_hand_update(self, hand: bool) -> None:
  """Phase 155 review r1: frames since a hand (the hand reference; no HOD)."""
  self._lcb_hq = 0 if hand else min(getattr(self, "_lcb_hq", 10 ** 6) + 1, 10 ** 6)



def _lane_share_reset(self, kind, x=1.0):
  """The states of the lane share at "hold" (a non-finite model action: the published fields follow the ramp x, and
  are 0 toward an occupied side), "off" (lateral off) and "fault" (a non-finite lane filter: the withheld share's
  low-pass; x = the one-side weight). Lateral off leaves the side counters, the frozen usual spot and the inner
  share's side alone; the hold keeps every state behind the published fields."""
  if kind == "hold":
    self._lc_wh_deg = float(getattr(self, '_lc_wh_deg', 0.0)) * x
    self._lc_wh_part = float(getattr(self, '_lc_wh_part', 0.0)) * x   # Phase 198: its parts as well (log only)
    self._lc_wh_inner = float(getattr(self, '_lc_wh_inner', 0.0)) * x
    if LANE_WEAK_SHARE:   # Phase 210 (log only)
      self._lc_wh_weak = float(getattr(self, '_lc_wh_weak', 0.0)) * x
    self._lc_wh_why = LIS_UNUSABLE if LANE_INNER_SHARE else 0   # (no model to read: the last frame's reasons are not this one's)
    # Phase 198: nor is the held share published toward a blind spot that is occupied or was within the hold
    if LANE_AVOID_WITHHELD_BSM and self._lc_wh_deg != 0.0 and self._lane_bsm_weight(self._lc_wh_deg) < 1.0:
      self._lc_wh_deg = self._lc_wh_part = self._lc_wh_inner = 0.0
      if LANE_WEAK_SHARE:
        self._lc_wh_weak = 0.0
  elif kind == "off":
    self._lc_wh = self._lc_wh_out = self._lc_wh_deg = 0.0   # Phase 183
    self._lc_wh_part = self._lc_wh_inner = 0.0; self._lc_wh_why = 0   # Phase 198 (log only)
    if LANE_AVOID_WITHHELD_CURVE:
      self._lc_wh_g = self._lc_wh_cut = 0.0   # Phase 186
      self._lc_wh_wide = False   # Phase 191
    if LANE_AVOID_FIRST:
      self._lc_wh_af = 1.0   # Phase 221
    if LANE_INNER_SHARE:   # Phase 189
      self._lc_whn = self._lc_whn_y = self._lc_whn_g = self._lc_whn_cut = 0.0
      self._lc_whn_past, self._lc_whn_d = None, []
      if LANE_WEAK_SHARE:   # Phase 210 (log only)
        self._lc_whn_wf = self._lc_wh_weak = 0.0
  else:   # "fault"
    self._lc_wh = 0.0
    self._lc_wh_out = x * 0.0 if x < 1.0 else 0.0


class Controls(ControlsExt):
  _kstate_nonfinite_frames = 0   # Phase 163: consecutive frames of a non-finite clip_curvature (on the object from the first)

  def __init__(self) -> None:
    self.params = Params()
    cloudlog.info("controlsd is waiting for CarParams")
    self.CP = messaging.log_from_bytes(self.params.get("CarParams", block=True), car.CarParams)
    cloudlog.info("controlsd got CarParams")

    # Initialize sunnypilot controlsd extension and base model state
    ControlsExt.__init__(self, self.CP, self.params)
    self._lc_p = 0.0   # Phase 73c lane-centre term: low-passed proportional part
    self._lc_i = 0.0   #                             integral part
    self._lc_e = 0.0   # Phase 77: low-passed proportional part on the car's own offset
    self._lat_speed_ok = False   # Phase 75n: above the minimum steer speed on the last frame
    self._hand_quiet = 10 ** 6   # Phase 105: frames since a hand was last on the wheel
    self._learn_frozen = False   # Phase 105: learning states held this frame
    self._press_g = 1.0          # Phase 106: lane-term weight (1 = in full, 0 = faded out while pressed)
    self._press_x = 0.0          # Phase 106: the lane-term part faded out this frame (curvature)
    self.press_fade_deg = 0.0    # Phase 106: request minus faded request (deg) -> CarControlSP.pressFadeDeg

    self.CI = interfaces[self.CP.carFingerprint](self.CP, self.CP_SP)

    self.sm = messaging.SubMaster(['lateralDelay', 'vehicleParameters', 'lateralTorqueParameters', 'modelV2', 'selfdriveState',
                                   'extrinsicsCalibration', 'deviceMotion', 'longitudinalPlan', 'lateralManeuverPlan', 'carState', 'carOutput',
                                   'driverMonitoringState', 'onroadEvents', 'driverAssistance'] + self.sm_services_ext,
                                  poll='selfdriveState')
    self.pm = messaging.PubMaster(['carControl', 'controlsState'] + self.pm_services_ext)

    self.steer_limited_by_safety = False
    self.curvature = 0.0
    self.bsm_guard = BsmLaneGuard(DT_CTRL)   # Phase 37b
    self.lane_dropout = False                # Phase 39
    self.lane_dropout_clear_frames = 0
    self.lane_dropout_frames = 0
    self.lane_dropout_low_frames = 0         # 39-2: consecutive frames below ENTRY_LM
    self.lane_dropout_armed = True           # 39-2: cleared on release, set back after REARM_S above LANE_HI
    self.lane_dropout_rearm_frames = 0
    self.lane_dropout_lc_holdoff = 0         # 39-2: frames left after a lane change / blinker
    self.lane_dropout_hold_k = 0.0           # 39-2: the command held while latched
    self.lane_dropout_out = 0.0              # Phase 93: the hold's output (= hold_k unless unwinding)
    self.lane_dropout_unwind_frames = 0      # Phase 93: consecutive frames the request was below the held value
    self.lane_dropout_v_max = 0.0            # Phase 93: highest speed seen in this hold
    self.lane_dropout_k_hist = deque(maxlen=int(LANE_DROPOUT_ENTRY_S / DT_CTRL) + 1)   # 39-2: commands of the last ENTRY_S
    self._turn_peak_buf = deque(maxlen=int(TURN_EXIT_S / 0.1))   # Phase 56: per-0.1 s max |model action|
    self._turn_peak_cur = 0.0
    self._turn_peak_n = 0
    self._turn_recent = False   # Phase 94: the car turned >= TURN_EXIT_K within TURN_EXIT_S
    self._mf = None                          # _ModelFrame cache (see class)
    if PLAN_SMOOTH:
      self._plan_smoother = PlanSmoother()     # Phase 323
    self.desired_curvature = 0.0
    self._model_nonfinite_frames = 0  # consecutive non-finite model actions
    self.lowconf_cap = LowConfRateCap(DT_CTRL)   # Phase 41: low-lane-confidence steering-rate cap
    self._hlg_cap = None        # Phase 115: allowed |request - wheel| (curvature), None = not binding
    self._hlg_on = False        # Phase 115: a hand is held against op with the lines faded
    self._hlg_low = 10 ** 6     # Phase 115: frames since lane_min was below HAND_LANE_GAP_LM
    self._hlg_quiet = 0         # Phase 115: frames with the hand under HAND_LANE_GAP_OFF_TQ
    self.steer_flags = 0                         # Phase 46: STEER_FLAG_* of the last frame
    self.lane_oneside = LaneOneSideGate(DT_CTRL)  # Phase 130: factory-camera one-sided mismatch flag (log only as shipped)

    self.rain_slip = RainSlipGuard(DT_CTRL)   # Phase 151: slip / understeer guard -> CarControlSP.slipHoldSide
    self.slip_hold_side = 0
    self._rain_w_lane = 0.0                   # Phase 151: carStateSP.rainWeight for the lane fade (ramped out when stale)
    self._lc_rs = 1.0                         # Phase 151: smoothed rain lane confidence

    self.pose_calibrator = PoseCalibrator()
    self.calibrated_pose: Pose | None = None

    self.LoC = LongControl(self.CP, self.CP_SP)
    self.VM = VehicleModel(self.CP)
    self.LaC: LatControl
    if self.CP.steerControlType == car.CarParams.SteerControlType.angle:
      self.LaC = LatControlAngle(self.CP, self.CP_SP, self.CI, DT_CTRL)
    elif self.CP.steerControlType == car.CarParams.SteerControlType.curvature:
      self.LaC = LatControlCurvature(self.CP, self.CP_SP, self.CI, DT_CTRL)
    elif self.CP.lateralTuning.which() == 'pid':
      self.LaC = LatControlPID(self.CP, self.CP_SP, self.CI, DT_CTRL)
    elif self.CP.lateralTuning.which() == 'torque':
      self.LaC = LatControlTorque(self.CP, self.CP_SP, self.CI, DT_CTRL)

    self.LaC = ControlsExt.initialize_lateral_control(self, self.LaC, self.CI, DT_CTRL)

  def update(self):
    self.sm.update(15)
    if self.sm.updated["extrinsicsCalibration"]:
      self.pose_calibrator.feed_extrinsics_calibration(self.sm['extrinsicsCalibration'])
    if self.sm.updated["deviceMotion"]:
      device_motion = Pose.from_device_motion(self.sm['deviceMotion'])
      self.calibrated_pose = self.pose_calibrator.build_calibrated_pose(device_motion)

  def _model_frame(self, model_v2):
    key = (id(model_v2), self.sm.logMonoTime.get('modelV2', 0))
    mf = self._mf
    if mf is None or mf.key != key or mf.ref is not model_v2:
      mf = self._mf = _ModelFrame(model_v2, key)
    return mf

  def _turn_exit_update(self, k_car, k_action):
    """Phase 56: True while unwinding from a turn the CAR actually made — its curvature (from the wheel angle) peaked
    >= TURN_EXIT_K within the last TURN_EXIT_S and the model action is now <= 1/TURN_EXIT_RATIO of that peak. The car's
    curvature, not the action, so a model spike during a dropout (held, the car does not turn) never counts as a turn.
    Peak kept as per-0.1 s maxima (cheap at 100 Hz)."""
    c = abs(float(k_car)) if math.isfinite(k_car) else 0.0
    a = abs(float(k_action)) if math.isfinite(k_action) else 0.0
    self._turn_peak_cur = max(self._turn_peak_cur, c)
    self._turn_peak_n += 1
    if self._turn_peak_n >= int(round(0.1 / DT_CTRL)):
      self._turn_peak_buf.append(self._turn_peak_cur)
      self._turn_peak_cur = 0.0
      self._turn_peak_n = 0
    peak = max(max(self._turn_peak_buf, default=0.0), self._turn_peak_cur)
    self._turn_recent = peak >= TURN_EXIT_K
    return peak >= TURN_EXIT_K and peak >= TURN_EXIT_RATIO * a

  def _update_model_lat_delay(self):
    """Phase 64b: the lateral delay modeld is using (sunnypilot get_lat_delay: lagd's value with LagdToggle on, else the
    cached fixed value). The toggle / cache params are re-read every LOOKAHEAD_DELAY_PARAM_FRAMES."""
    n = getattr(self, "_lat_delay_param_n", 0)
    if n % LOOKAHEAD_DELAY_PARAM_FRAMES == 0:
      try:
        self._lagd_toggle = self.params.get_bool("LagdToggle")
        self._lagd_value_cache = float(self.params.get("LagdValueCache", return_default=True))
      except Exception:  # noqa: BLE001 - a param read must never take controls down; keep the last values
        pass
    self._lat_delay_param_n = n + 1
    if getattr(self, "_lagd_toggle", True):
      d = float(self.sm["lateralDelay"].lateralDelay)
    else:
      d = getattr(self, "_lagd_value_cache", LOOKAHEAD_DELAY_BASE_S)
    self._model_lat_delay = d if math.isfinite(d) and d > 0.0 else LOOKAHEAD_DELAY_BASE_S

  def _lane_center(self, mf, CS, k_action, usable_ctx):
    """Phase 73c: curvature added on the direct path to bring the plan (and the car) to the lane centre."""
    v = max(float(CS.vEgo), 1.0)
    integ = getattr(self, "_lc_i", 0.0)
    w = 0.0; raw = 0.0; e0 = 0.0; raw_e = 0.0
    raw_f = 0.0
    w_pre = 0.0; wh_in = 0.0   # Phase 183
    usual = getattr(self, "_lc_usual", None); wa = getattr(self, "_lc_wa", 1.0); seen = False; w_i = 0.0
    n_us = getattr(self, "_lc_usual_n", 0)
    rw, rs = _lane_rain_fade(self, mf.lane_min_p)
    frozen = LEARN_FREEZE_HANDS and getattr(self, "_learn_frozen", False)   # Phase 105
    os_gate = getattr(self, "lane_oneside", None) if (LANE_ONESIDE_GATE and LANE_ONESIDE_LOG) else None   # Phase 130
    os_g = os_gate.weight if os_gate is not None else 1.0                    # (1.0 as shipped: the gate is off)
    frozen = frozen or (os_gate is not None and os_gate.latched)             # the model's lines are the wrong ones
    bias = LANE_CENTER_BIAS_M
    sr = getattr(self, "_side_room", None) if SIDE_ROOM else None   # Phase 332
    if sr is not None:
      bias += sr.s
      frozen = frozen or (sr.since < SIDE_ROOM_LEARN_S and _usual_known(self))
    opening = 0
    if LANE_OPENING_DAMP:
      opening = _opening_side(self, mf, usable_ctx and _quiet_preview(self, CS, v) and abs(k_action) < .001)
    if usable_ctx and LANE_CENTER_WEIGHT > 0.0 and math.isfinite(v):
      dist = float(_clip(v * LANE_CENTER_T_S, LANE_CENTER_L_M[0], LANE_CENTER_L_M[1]))
      pv = mf.lane_preview(dist)
      if pv is not None:
        c0, cd_, pd, w0, wd = pv
        if (LANE_CENTER_WIDTH_M[0] <= w0 <= LANE_CENTER_WIDTH_M[1] and LANE_CENTER_WIDTH_M[0] <= wd <= LANE_CENTER_WIDTH_M[1]
            and abs(wd / w0 - 1.0) <= LANE_CENTER_WIDTH_RATIO
            and (not LANE_CHECK_INTERIOR or mf.width_consistent(dist))):
          speed_weight = float(_interp(v, LANE_CENTER_SPEED_MS, [0.0, 1.0]))
          w = float(_interp(mf.lane_min_p, LANE_CENTER_PROB, [0.0, 1.0])) * speed_weight
          if rw:                                          # Phase 151: never above the smoothed rain confidence
            w = w + rw * (min(w, rs * speed_weight) - w)
          if LANE_STATE_RESET and not math.isfinite(w):
            w = 0.0
          if LANE_AVOID_RELEASE and w > 0.0 and math.isfinite(k_action):          # Phase 83
            off = pd - cd_
            if usual is None and not frozen:   # Phase 105: never started from a hand-held position
              usual = off; n_us = 0
            # the usual spot is a plain average for the first LANE_AVOID_WARMUP_S (one frame is no 'usual'); no release yet
            warm = usual is not None and n_us * DT_CTRL >= LANE_AVOID_WARMUP_S
            dev = abs(off - usual) - LANE_AVOID_CURVE * abs(k_action) * dist ** 2 / 2.0 if usual is not None else 0.0
            wa_t = float(_interp(dev, LANE_AVOID_DEV_M, [1.0, 0.0])) if warm else 1.0
            wa = wa_t if wa_t < wa else wa + DT_CTRL / (LANE_AVOID_RECOVER_S + DT_CTRL) * (wa_t - wa)
            if not frozen:                     # Phase 105: held while a hand is on
              a_us = DT_CTRL / (LANE_AVOID_USUAL_S * (1.0 if wa >= 1.0 - 1e-6 else 2.0) + DT_CTRL)
              usual += max(a_us, 1.0 / (n_us + 1.0)) * (off - usual)
              n_us = min(n_us + 1, 10 ** 6)
            seen = True
            w_pre = w                                                             # (Phase 183: the weight at 1)
            w *= wa
            w_i = w if wa >= 0.5 else 0.0                                          # mostly released: the integral is held
          else:
            w_i = w
          cap = LANE_CENTER_ACC / v ** 2
          e0 = c0 + bias
          raw, raw_e, raw_f = _lane_raw_parts(mf, v, w, cd_, pd, dist, e0, k_action, cap, bias)
          if LANE_AVOID_WITHHELD and w < w_pre:                                  # Phase 183: the release's share
            r1, re1, rf1 = _lane_raw_parts(mf, v, w_pre, cd_, pd, dist, e0, k_action, cap, bias)
            wh_in = (r1 + re1 + rf1) - (raw + raw_e + raw_f)
          if (LANE_TAPER_DAMP and not opening and raw and .5 < mf.lane_min_p < .8
              and abs(k_action) < .001 and _quiet_preview(self, CS, v)):
            raw = _taper_input(raw, raw_e + raw_f, e0, cd_ + bias - pd, wd - w0)
    wa_i = wa   # the learned integral uses the raw release weight, the hand reference uses the recovered one
    # Phase 83 bookkeeping: no usable lane for LANE_AVOID_RESET_S forgets the usual spot (another road)
    gap = 0 if seen else getattr(self, "_lc_avoid_gap", 0) + 1
    if gap * DT_CTRL >= LANE_AVOID_RESET_S:
      usual = None
    if not seen:
      wa += DT_CTRL / (LANE_AVOID_RECOVER_S + DT_CTRL) * (1.0 - wa)
    if usual is not None and not math.isfinite(usual) or not math.isfinite(wa):
      usual = None; wa = 1.0
    self._lc_usual, self._lc_wa, self._lc_avoid_gap, self._lc_usual_n = usual, wa, gap, n_us
    integ = _update_lane_integrals(self, integ, frozen, w_i, k_action, e0, seen, wa_i)
    if opening * (raw + raw_e + raw_f) > 0.0:
      raw *= .5
      raw_e *= .5
      raw_f *= .5
    primary, pe, pf = _lane_filters(self, raw, raw_e, raw_f)
    filters_ok = math.isfinite(primary) and math.isfinite(pe) and math.isfinite(pf)
    if not filters_ok:
      self._lcb_ih = 0.0
    if not filters_ok or not math.isfinite(integ):
      primary = integ = pe = pf = 0.0
    if LANE_AVOID_WITHHELD:   # Phase 183: the parts' low-pass on the withheld share (reset with them)
      wh = getattr(self, "_lc_wh", 0.0)
      wh += DT_CTRL / (LANE_CENTER_TAU_S + DT_CTRL) * (wh_in - wh)
      self._lc_wh = wh
      self._lc_wh_out = os_g * wh if os_g < 1.0 else wh
      if not filters_ok or not math.isfinite(integ) or not math.isfinite(wh):
        _lane_share_reset(self, "fault", os_g)
    self._lc_p = primary - pf if LANE_CENTER_COMPACT else primary
    self._lc_i, self._lc_e, self._lc_f = integ, pe, pf
    integ = _lcb_bias(self, integ)
    if rw:
      integ = integ * (1.0 + rw * (min(1.0, rs) - 1.0))   # Phase 151 (R11a): the integral's output fades too (state kept)
    correction = primary + integ + pe if LANE_CENTER_COMPACT else primary + integ + pe + pf
    return os_g * correction if os_g < 1.0 else correction

  def _side_room_step(self, mf, CS, usable):
    """Phase 332: one control step of the shift of the lane-centre place beside a vehicle in the next lane. usable: lane
    terms usable (no blinker, lane change, press, lane dropout); a hand by torque, rain or a missing list end it as well. Not
    before the usual spot is known: without it the term would not give way to a plan that moves aside (Phase 83)."""
    sr = getattr(self, "_side_room", None)
    if sr is None:
      sr = self._side_room = SideRoom()
    flags, left, right = self.get_side_vehicles(self.sm)
    v, kp = float(CS.vEgo), mf.k_ahead
    hands = getattr(self, "_hand_quiet_tq", getattr(self, "_hand_quiet", 0)) * DT_CTRL < SIDE_ROOM_HAND_S
    usable = bool(usable and _usual_known(self) and kp is not None and not hands and not _rain_weight_up(getattr(self, "_rain_w_lane", 0.0)))
    kn = float(self.curvature)

    def lane_at(x):
      pv = mf.lane_preview(x)
      return None if pv is None else (pv[1], min(pv[3], pv[4]))
    sr.step(DT_CTRL, flags, left, right,
            bool(CS.leftBlindspot), bool(CS.rightBlindspot), v, max(abs(kn), abs(kp)) if kp is not None else math.inf, lane_at, usable)

  def _lane_inner_share(self, mf, CS, k_req, usable):
    """Phase 189: the outward curvature (+ = right) that joins the withheld share where the planned inner margin is short
    (see LANE_INNER_SHARE); k_req = what the hands-off bus would carry without it (action + lane terms + withheld share);
    usable False = blinker / lane change / press / dropout: 0 at once."""
    v, kn, kp = max(float(CS.vEgo), 1.0), float(self.curvature), mf.k_ahead if usable else None      # curvature + = right
    past = getattr(self, "_lc_whn_past", None)                # the share as published over the last LANE_INNER_DELAY_S
    if past is None or kp is None or not math.isfinite(v + kn + k_req + self._lc_whn + self._lc_whn_y + sum(past)):
      if past is None or self._lc_whn != 0.0 or self._lc_whn_y != 0.0 or any(past) or not math.isfinite(sum(past)):
        n = int(round(LANE_INNER_DELAY_S / DT_CTRL))      # (not rebuilt on every frame of a press / blinker / lane change)
        self._lc_whn_past = deque([0.0] * n, maxlen=n)
      self._lc_whn_d = []
      self._lc_whn_y = self._lc_whn = 0.0; self._lc_whn_side = 0
      self._lc_wh_why = LIS_UNUSABLE
      if LANE_WEAK_SHARE:
        self._lc_whn_wf = 0.0
      return 0.0
    past.append(self._lc_whn * (getattr(self, "_lc_whn_g", 1.0) if LANE_AVOID_WITHHELD_CURVE else 1.0))
    k = kp if abs(kp) > abs(kn) else kn
    side = 1 if k > 0.0 else -1
    x, y = 0.0, self._lc_whn_y
    w, why = 0.0, 0                                                      # (why: Phase 198, log only)
    wf = 0.0                                                             # (Phase 210, log only)
    if not abs(k) > LANE_AVOID_WITHHELD_K[0]:
      why = LIS_NO_CURVE
    elif CS.leftBlindspot if side > 0 else CS.rightBlindspot:
      why = LIS_BSM
    else:
      w_p, w_v = float(_interp(mf.lane_min_p, LANE_CENTER_PROB, [0.0, 1.0])), float(_interp(v, LANE_INNER_SPEED_MS, [0.0, 1.0, 1.0, 0.0]))
      if LANE_WEAK_SHARE:                                                # Phase 210: the lower schedule on the weaker line
        w_k = float(_interp(mf.lane_min_p, LANE_WEAK_PROB, [0.0, 1.0]))
        if w_k > w_p:                                                    # (never with a NaN: both come from the same value)
          wf = (w_k - w_p) / w_k                                         # (the part of the weight this rule gives)
          w_p = w_k
      w = w_p * w_v
      why = (0 if w_p >= 1.0 else LIS_PROB) | (0 if w_v >= 1.0 else LIS_SPEED)
    short = mf.inner_short(side, v) if w > 0.0 else None
    if short is None and w > 0.0:
      why |= mf._inner_why.get(side, LIS_UNUSABLE)
    if short is None or side != self._lc_whn_side:
      self._lc_whn_d = []
    self._lc_whn_side = side
    if short is not None:
      if not self._lc_whn_d or self._lc_whn_d[-1] is not short[1]:       # a new model frame: the average of the last ones
        self._lc_whn_d = (self._lc_whn_d + [short[1]])[-LANE_INNER_AVG_FRAMES:]
      won = max(-side * sum(past) * DT_CTRL, 0.0) * v * v                # m per s ahead, from the share of the last DELAY_S
      a = max(2.0 * (sum(d) / len(d) - won * t) / (t * t) for t, *d in zip(LANE_INNER_T_S, *self._lc_whn_d, strict=True))
      w_out = float(_interp(short[0], LANE_INNER_OUT_M, [1.0, 0.0]))
      why |= (0 if a > 0.0 else LIS_ENOUGH) | (0 if w_out >= 1.0 else LIS_OUT)
      a *= LANE_INNER_GAIN * w * w_out
      why |= LIS_CAP if a > LANE_CENTER_ACC else 0
      x = -side * float(_clip(a, 0.0, LANE_CENTER_ACC)) / v ** 2
    y += DT_CTRL / (LANE_INNER_TAU_S[0 if abs(x) > abs(y) and x * y >= 0.0 else 1] + DT_CTRL) * (x - y)
    kpd = abs(float(self.VM.calc_curvature(math.radians(1.0), v, 0.0)))  # curvature per wheel degree
    if not math.isfinite(y) or (x == 0.0 and abs(y) < 0.05 * kpd):       # (below half a step of the bus: over)
      y = 0.0
    y_lo, y_hi = -max(k_req, 0.0), max(-k_req, 0.0)                      # less turning to the inside, never beyond straight
    self._lc_wh_why = why | (0 if y_lo <= y <= y_hi else LIS_REQ)
    self._lc_whn_y = y = float(_clip(y, y_lo, y_hi))
    z = y - math.copysign(min(LANE_INNER_HYST_DEG * kpd, abs(y)), y)     # backlash while it grows; a falling share is followed at once
    self._lc_whn = float(_clip(_clip(self._lc_whn, min(y, z), max(y, z)), y_lo, y_hi))
    if y != 0.0 and self._lc_whn == 0.0:
      self._lc_wh_why |= LIS_HYST                                        # (Phase 198, log only)
    if LANE_WEAK_SHARE:
      self._lc_whn_wf = wf                                               # (Phase 210, log only)
    return self._lc_whn

  def _lane_bsm_sides(self, CS):
    """Phase 198: frames since the last frame with a vehicle in the left / in the right blind spot (0 on such a frame;
    counted up to the first frame past the hold and the rise, where it starts). Run on every frame, whatever the share
    and the lateral state are."""
    cap = int(round((LANE_AVOID_WITHHELD_BSM_HOLD_S + LANE_AVOID_WITHHELD_BSM_RISE_S) / DT_CTRL)) + 1
    self._lc_wh_bsl = 0 if CS.leftBlindspot else min(getattr(self, "_lc_wh_bsl", cap) + 1, cap)
    self._lc_wh_bsr = 0 if CS.rightBlindspot else min(getattr(self, "_lc_wh_bsr", cap) + 1, cap)

  def _lane_bsm_weight(self, deg):
    """Phase 198: the weight (0..1) of a published part of the lane share (wheel degrees, + = left) against the blind
    spot on the side it points to: 0 on a frame with a vehicle there and for LANE_AVOID_WITHHELD_BSM_HOLD_S after the
    last one, then linear to 1 over LANE_AVOID_WITHHELD_BSM_RISE_S (one frame at least)."""
    n = self._lc_wh_bsl if deg > 0.0 else self._lc_wh_bsr
    if n > int(round((LANE_AVOID_WITHHELD_BSM_HOLD_S + LANE_AVOID_WITHHELD_BSM_RISE_S) / DT_CTRL)):
      return 1.0
    return float(_clip((n * DT_CTRL - LANE_AVOID_WITHHELD_BSM_HOLD_S) / max(LANE_AVOID_WITHHELD_BSM_RISE_S, DT_CTRL), 0.0, 1.0))

  def _lane_avoid_first(self, mf, CS, usable):
    """Phase 221: one control step of the weight w (0..1, _lc_wh_af) of the lane share on the bus against a plan that moves to the
    inside of the curve by more than the curve explains (see LANE_AVOID_FIRST); usable False = blinker / lane change."""
    target, kp, kn = 1.0, mf.k_ahead if usable else None, float(self.curvature)      # curvature + = right
    w = getattr(self, "_lc_wh_af", 1.0)
    if w >= 1.0:                                                         # (the usual spot from before the move: it learns the move)
      self._lc_wh_afu = getattr(self, "_lc_usual", None) or 0.0
    if kp is not None and math.isfinite(kn) and math.isfinite(float(CS.vEgo)) and mf.lane_min_p > LANE_WEAK_PROB[0]:
      k = kp if abs(kp) > abs(kn) else kn
      dist = float(_clip(max(float(CS.vEgo), 1.0) * LANE_CENTER_T_S, LANE_CENTER_L_M[0], LANE_CENTER_L_M[1]))
      pv = mf.lane_preview(dist) if abs(k) > LANE_AVOID_WITHHELD_K[0] else None
      if pv is not None and all(LANE_INNER_WIDTH_M[0] <= wd <= LANE_INNER_WIDTH_M[1] for wd in pv[3:]):
        side = 1.0 if k > 0.0 else -1.0
        x = side * (pv[2] - pv[1]) - max(side * self._lc_wh_afu, 0.0) - LANE_AVOID_FIRST_CURVE * abs(k) * dist ** 2 / 2.0
        if math.isfinite(x):
          target = float(_interp(x, LANE_AVOID_FIRST_DEV_M, [1.0, 0.0]))
    self._lc_wh_af = max(w - DT_CTRL / LANE_AVOID_FIRST_FADE_S[0], target) if target < w else min(w + DT_CTRL / LANE_AVOID_FIRST_FADE_S[1], target)

  def _lane_share_deg(self, mf, CS, whk, usable, st="_lc_wh"):
    """A share (curvature) as published: wheel degrees, Phase 186: only in a curve, only toward its outside."""
    wd = (math.degrees(float(self.VM.get_steer_from_curvature(-whk, max(float(CS.vEgo), 1.0), 0.0)))
          if (whk != 0.0 and math.isfinite(whk) and math.isfinite(float(CS.vEgo))) else 0.0)
    wd = wd if math.isfinite(wd) else 0.0
    return self._lane_withheld_curve(mf, wd, usable, st) if LANE_AVOID_WITHHELD_CURVE else wd

  def _lane_withheld_curve(self, mf, wd, usable, st="_lc_wh"):
    """Phase 186: the published share wd (wheel degrees, + = left) weighted down to 0 outside curves, and 0 at once while
    it points to the inside of a curve (see LANE_AVOID_WITHHELD_CURVE); usable False = blinker / lane change. st: name of
    the share's own weight and wait (Phase 189 sends its share through here as well: _lc_whn)."""
    kp, kn = mf.k_ahead if usable and wd != 0.0 else None, float(self.curvature)      # curvature + = right
    k = 0.0 if kp is None else (kp if abs(kp) > abs(kn) else kn)
    g = getattr(self, st + "_g", 0.0)
    cut = getattr(self, st + "_cut", 0.0)      # seconds left to wait after a cut, with the sign of the share that was cut
    cut = math.copysign(max(abs(cut) - DT_CTRL, 0.0), cut)
    inside = kp is not None and math.isfinite(kn) and wd * k < 0.0 and abs(k) > LANE_AVOID_WITHHELD_K[0]
    if inside and (g > LANE_AVOID_WITHHELD_WAIT_G or cut * wd > 0.0):
      cut = math.copysign(LANE_AVOID_WITHHELD_WAIT_S, wd)
    setattr(self, st + "_cut", cut)
    if kp is None or not math.isfinite(kn) or inside or cut * wd > 0.0:
      setattr(self, st + "_g", 0.0)
      return 0.0
    gt = float(_interp(abs(k), LANE_AVOID_WITHHELD_K, [0.0, 1.0]))      # (0 where |k| is too small to have a side)
    g += DT_CTRL / (LANE_AVOID_WITHHELD_TAU_S[0 if gt > g else 1] + DT_CTRL) * (gt - g)
    g = float(_clip(g, 0.0, 1.0)) if math.isfinite(g) else 0.0
    setattr(self, st + "_g", g)
    return g * wd

  def _lane_share(self, mf, CS, k_act, lc_add, lc_ok, free):
    """One control step of the lane share on the bus (CarControlSP.laneAvoidWithheldDeg, wheel degrees + = left; never in
    the request): the withheld share (Phases 183 / 186 / 191) and the inner margin share (Phases 189 / 210), each through
    the curve gate and the weight of the side it points to (Phase 198), and the weight of the model's avoidance beside
    them (Phase 221). Order: withheld gate, side weight, avoidance step, inner raw (it reads the withheld part's gate
    weight of this frame), inner gate, side weight, sum. k_act: the model action, lc_add: the lane terms of the request,
    lc_ok: lane context usable, free: no lane change and no blinker."""
    whk = float(getattr(self, "_lc_wh_out", 0.0))
    wide = False
    if LANE_AVOID_WITHHELD_WIDTH_M < 100.0:   # Phase 191: not in a lane that reads wider than this at the car
      wide = getattr(self, "_lc_wh_wide", False)
      lanes = mf.lane_preview(0.0)
      if lanes is not None:   # (back on only HYST_M below it: a width that hovers at the limit switched the share on and off)
        wide = not lanes[3] <= LANE_AVOID_WITHHELD_WIDTH_M - (LANE_AVOID_WITHHELD_WIDTH_HYST_M if wide else 0.0)
      self._lc_wh_wide = wide
    self._lc_wh_deg = self._lane_share_deg(mf, CS, whk, free and not wide)
    # Phase 198: not toward a side with a vehicle in its blind spot (wheel degrees + = left), nor within the hold
    # after one - the side's weight on what is published, behind Phase 186's gate, which runs as without it
    if LANE_AVOID_WITHHELD_BSM and self._lc_wh_deg != 0.0:
      bg = self._lane_bsm_weight(self._lc_wh_deg)
      if bg < 1.0:
        self._lc_wh_deg = self._lc_wh_deg * bg if bg > 0.0 else 0.0
    if LANE_AVOID_FIRST:   # Phase 221: the model's avoidance goes first (a weight beside the shares, for the car controller)
      self._lane_avoid_first(mf, CS, free)
    self._lc_wh_part, self._lc_wh_inner, self._lc_wh_why = self._lc_wh_deg, 0.0, 0   # Phase 198: the parts (log only)
    if LANE_INNER_SHARE:   # Phase 189: a share of its own beside it
      whg = whk * getattr(self, "_lc_wh_g", 0.0) if LANE_AVOID_WITHHELD_CURVE else whk
      whn = self._lane_inner_share(mf, CS, k_act + lc_add + whg, lc_ok)
      inner = self._lane_share_deg(mf, CS, whn, free, "_lc_whn")
      if LANE_AVOID_WITHHELD_CURVE and whn != 0.0 and getattr(self, "_lc_whn_g", 0.0) < LIS_WEIGHT_BELOW:
        self._lc_wh_why |= LIS_WEIGHT
      # Phase 198: this part leaves in the same way (its own condition only moves its target to 0, behind LANE_INNER_TAU_S)
      if LANE_AVOID_WITHHELD_BSM and inner != 0.0:
        bn = self._lane_bsm_weight(inner)
        if bn < 1.0:
          inner = inner * bn if bn > 0.0 else 0.0
          self._lc_wh_why |= LIS_BSM
      self._lc_wh_deg += inner
      self._lc_wh_inner = inner   # (Phase 198, log only: the sum is not built from it)
      if LANE_WEAK_SHARE:         # Phase 210 (log only): its part by the weak-line weight of this frame
        self._lc_wh_weak = inner * getattr(self, "_lc_whn_wf", 0.0)

  def _lane_oneside_update(self, model_v2):
    """Phase 130: one 100 Hz step of the factory-camera one-sided mismatch flag (model inner lines at the car against
    carStateSP.fcamLane*)."""
    if not LANE_ONESIDE_LOG:
      return
    if not hasattr(self, "lane_oneside"):   # (instances built without __init__, e.g. test harnesses)
      self.lane_oneside = LaneOneSideGate(DT_CTRL)
    nan = float('nan')
    try:
      lls = model_v2.laneLines; pb = model_v2.laneLineProbs; sd = model_v2.laneLineStds
      yl, yr = float(lls[1].y[0]), float(lls[2].y[0])
      pl, pr, sl, sr = float(pb[1]), float(pb[2]), float(sd[1]), float(sd[2])
    except (IndexError, AttributeError, TypeError, ValueError):
      yl = yr = pl = pr = sl = sr = nan
    fl, fr, ql, qr = self.get_fcam_lines(self.sm)
    self.lane_oneside.update(yl, yr, pl, pr, sl, sr, fl, fr, ql, qr)

  def _entry_lead(self, mf, CS, k_action, usable_ctx):
    """Phase 78: curvature that starts the wheel ENTRY_LEAD_S earlier while a curve builds up (see ENTRY_LEAD_*)."""
    v = float(CS.vEgo); raw = 0.0
    el = getattr(self, "_entry_lead_lp", 0.0)
    if usable_ctx and ENTRY_LEAD_S > 0.0 and math.isfinite(v) and v >= ENTRY_LEAD_MIN_MS and math.isfinite(k_action):
      psi = mf.psi_plan
      if psi is not None:
        t1 = max(float(getattr(self, "_model_lat_delay", LOOKAHEAD_DELAY_BASE_S)), 0.05) + ENTRY_LEAD_FRAME_S
        t2 = t1 + ENTRY_LEAD_S
        d = (2.0 / v) * (float(np.interp(t2, _PLAN_T_IDXS, psi)) / t2 - float(np.interp(t1, _PLAN_T_IDXS, psi)) / t1)
        kf = k_action + d
        if math.isfinite(d) and d * kf > 0.0 and abs(kf) > abs(k_action):     # growing, toward the side it is going to
          raw = float(_clip(float(_interp(abs(kf), ENTRY_LEAD_K, [0.0, 1.0])) * d, -ENTRY_LEAD_CAP, ENTRY_LEAD_CAP))
    wo = getattr(self, "_entry_lead_wo", 0.0)
    wo += DT_CTRL / (ENTRY_LEAD_WASHOUT_S + DT_CTRL) * (raw - wo)
    pulse = raw - wo
    if pulse * raw <= 0.0:          # never the other way: when the lead ends the pulse is simply over
      pulse = 0.0
    el += DT_CTRL / (ENTRY_LEAD_TAU_S + DT_CTRL) * (pulse - el)
    if not (math.isfinite(el) and math.isfinite(wo)):
      el = wo = 0.0
    self._entry_lead_lp, self._entry_lead_wo = el, wo
    return el

  def _ant_profile(self, mf, v):
    """Phase 107: the plan's curvature kp(tau) on _ANT_TAU (once per model frame); None = no usable plan."""
    key = (mf.key, id(mf))
    if getattr(self, "_ant_pkey", None) != key:
      kp = None
      psi = mf.psi_plan
      if psi is not None:
        a = np.interp(_ANT_AFTER, _PLAN_T_IDXS, psi)
        b = np.interp(_ANT_BEFORE, _PLAN_T_IDXS, psi)
        kp = (a - b) / (_ANT_DT * max(v, 1.0))
        if not np.isfinite(kp).all():
          kp = None
      self._ant_pkey, self._ant_kp = key, kp
      self._ant_entry = _curve_entry(kp) if kp is not None and ANT_PRETURN else None
    return self._ant_kp

  def _anticipate(self, mf, CS, k_action, usable_ctx):
    """Phase 107: pre-turn / pre-unwind curvature and the cornerAhead firm-up weight (see ANT_*)."""
    v = float(CS.vEgo); raw = 0.0; firm_t = 0.0
    hold = getattr(self, "_ant_hold", 0)
    hold = int(ANT_PRESS_HOLDOFF_S / DT_CTRL) if bool(getattr(CS, "steeringPressed", False)) else max(hold - 1, 0)
    self._ant_hold = hold
    ok = (usable_ctx and hold == 0 and math.isfinite(v) and math.isfinite(k_action)
          and ANT_V_MS[0] <= v <= ANT_V_MS[3] and mf.turn_desire < ANT_TURN_DESIRE)
    kp = self._ant_profile(mf, v) if ok else None
    if kp is not None:
      w = float(_interp(v, ANT_V_MS, [0.0, 1.0, 1.0, 0.0])) * float(_interp(mf.lane_min_p, ANT_LANE_PROB, [0.0, 1.0]))
      if ANT_PRETURN and w > 0.0 and self._ant_entry is not None:
        sg, peak, shape = self._ant_entry
        y = _clip((k_action * sg / peak - ANT_ENTRY_FADE[0]) / (ANT_ENTRY_FADE[1] - ANT_ENTRY_FADE[0]), 0.0, 1.0)
        firm_t = shape * w * (1.0 - y * y * (3.0 - 2.0 * y))
        kpd = abs(float(self.VM.calc_curvature(math.radians(1.0), max(v, 1.0), 0.0)))
        lead = firm_t
        if (CURVE_CONFIRMED_TIMING and not CURVE_ONSET_INTERP and 0.0 < firm_t and 0.0 < shape < 1.0
            and abs(k_action) < .0004 and _quiet_preview(self, CS, v)):
          refined = _confirmed_shape(mf, v, kp, sg, peak)
          if refined is not None:
            lead = min(firm_t, refined * w * (1.0 - y * y * (3.0 - 2.0 * y)))
        raw = sg * min(lead * ANT_ENTRY_GAIN * peak, ANT_ENTRY_CAP_DEG * kpd)
      if ANT_UNWIND and w > 0.0 and abs(k_action) > 0.0:                         # 107b
        sg = 1.0 if k_action > 0.0 else -1.0
        wk = float(_interp(abs(k_action), ANT_EXIT_K, [0.0, 1.0]))
        rel = kp * sg; peak = np.maximum.accumulate(rel)
        below = rel <= peak - np.maximum(ANT_EXIT_DROP * peak, ANT_START_MIN_K)
        if wk > 0.0 and bool(np.any(below)):
          t_e = float(_ANT_TAU[int(np.argmax(below))])
          x = float(_clip((ANT_EXIT_T_S[0] - t_e) / (ANT_EXIT_T_S[0] - ANT_EXIT_T_S[1]), 0.0, 1.0))
          wt = x * x * (3.0 - 2.0 * x) * wk * w
          kpd = abs(float(self.VM.calc_curvature(math.radians(1.0), max(v, 1.0), 0.0)))
          raw -= sg * min(wt * ANT_EXIT_GAIN * abs(k_action), ANT_EXIT_CAP_DEG * kpd)
    if ANT_JERK:
      a = DT_CTRL / (ANT_TAU_S + DT_CTRL)
      l1 = getattr(self, "_ant_lp1", 0.0); l2 = getattr(self, "_ant_lp2", 0.0)
      l1 += a * (raw - l1); l2 += a * (l1 - l2)
    else:
      l1 = 0.0; l2 = getattr(self, "_ant_lp2", 0.0)
      l2 += DT_CTRL / (ENTRY_LEAD_TAU_S + DT_CTRL) * (raw - l2)
    if not (math.isfinite(l1) and math.isfinite(l2)):
      l1 = l2 = 0.0
    self._ant_lp1, self._ant_lp2 = l1, l2
    # Phase 107: the add in wheel degrees (steeringAngleDeg convention) for the car controller's head-equivalent gain path
    ad = math.degrees(float(self.VM.get_steer_from_curvature(-l2, max(v, 1.0), 0.0))) if (l2 != 0.0 and math.isfinite(v)) else 0.0
    self._ant_add_deg = ad if math.isfinite(ad) else 0.0
    firm = getattr(self, "_ant_firm", 0.0)
    firm = 0.0 if not (ok and ANT_FIRM) else max(min(firm_t, 1.0), firm - DT_CTRL / ANT_FIRM_HOLD_S, 0.0)
    self._ant_firm = firm
    return l2

  def _plan_smooth(self, mf, CS, turn):
    """Phase 323: once per model frame the action the frame hands on (mf.fallback) becomes the plan smoother's. A frame
    that cannot be read, and one with a blinker or a lane change (turn), leaves the action as it is and clears the
    smoother's memory."""
    mf.smoothed = True
    ps = getattr(self, "_plan_smoother", None)
    if ps is None:
      ps = self._plan_smoother = PlanSmoother()
    try:
      k = float(mf.fallback)
      tq = float(CS.steeringTorque)
      hand = bool(CS.steeringPressed) or not math.isfinite(tq) or abs(tq) >= PLAN_SMOOTH_HAND_NM
      lines = None
      if mf.lane_preview(0.0) is not None:
        probs = mf.ref.laneLineProbs
        lines = (*mf._lanes[:6], probs[1], probs[2])
      # what the control put on top of the last frame's action (lane terms, limits), for the count of the car's place;
      # nothing on the first frame and after a frame whose action could not be used (no last action is kept then)
      last = getattr(self, "_plan_smooth_last", None)
      added = float(self.desired_curvature) - last if last is not None else 0.0
      mf.fallback = ps.step(k, np.fromiter(mf.ref.orientationRate.z, dtype=np.float64), np.fromiter(mf.ref.velocity.x, dtype=np.float64),
                            _PLAN_T_IDXS, float(CS.vEgo), hand, turn, lines, added)
      self._plan_smooth_last = float(mf.fallback) if math.isfinite(mf.fallback) else None
    except (AttributeError, IndexError, TypeError, ValueError):
      self._plan_smooth_reset()

  def _plan_smooth_reset(self):
    ps = getattr(self, "_plan_smoother", None)
    if ps is not None:
      ps.reset()
    self._plan_smooth_last = None

  def _lookahead_curvature(self, model_v2):
    """The model's action for this frame (Phase 72 direct path; the look-ahead lead layers were removed in Phase 89),
    with the non-finite hold."""
    mf = self._model_frame(model_v2)
    fallback = mf.fallback

    # Non-finite model action: hold the last command briefly, then ramp to
    # straight (see MODEL_NONFINITE_* above). Nothing non-finite may reach the
    # recursive state in state_control().
    if not math.isfinite(fallback):
      self._model_nonfinite_frames += 1
      ramp = _clip((MODEL_NONFINITE_RAMP_END_S - self._model_nonfinite_frames * DT_CTRL) /
                   (MODEL_NONFINITE_RAMP_END_S - MODEL_NONFINITE_HOLD_S), 0.0, 1.0)
      return self.desired_curvature * float(ramp)
    self._model_nonfinite_frames = 0
    return fallback

  def _hand_lane_gap_reset(self):
    self._hlg_cap = None; self._hlg_on = False; self._hlg_quiet = 0
    return 0.0

  def _hand_lane_gap(self, CS, lane_min, hand, pressed_now):
    """Phase 115: while the lane lines are faded and a hand holds the wheel against op's side of it, the request (on the
    wire) may move toward the wheel freely and away from it at most HAND_LANE_GAP_AWAY_DPS faster than the gap it had;
    the allowed gap narrows to HAND_LANE_GAP_MIN_DEG and widens again at HAND_LANE_GAP_UP_DPS once the hand is gone.
    Returns the part of self.desired_curvature beyond the allowed gap (curvature, the request's side of the wheel's
    self.curvature, 0.0 when not binding) for the wire-only overlay; the request itself and every state are untouched."""
    k = self.desired_curvature
    if not HAND_LANE_GAP or not math.isfinite(k) or not math.isfinite(self.curvature):
      return self._hand_lane_gap_reset()
    if not hasattr(self, "_hlg_low"):   # (instances built without __init__, e.g. test harnesses)
      self._hlg_cap, self._hlg_on, self._hlg_low, self._hlg_quiet = None, False, 10 ** 6, 0
    self._hlg_low = 0 if lane_min < HAND_LANE_GAP_LM else min(self._hlg_low + 1, 10 ** 6)
    faded = self._hlg_low <= int(HAND_LANE_GAP_LM_HOLD_S / DT_CTRL)
    d = k - self.curvature                           # the request's side of the wheel (curvature; angle = -curvature)
    tq = float(CS.steeringTorque)
    # the hand band (under the press threshold) only; a press ends it (the allowed gap then widens at UP_DPS)
    against = (HAND_LANE_GAP_PRESS or not pressed_now) and bool(hand & HAND_ON) and abs(tq) >= HAND_LANE_GAP_TQ and tq * d > 0.0
    if self._hlg_on:
      self._hlg_quiet = self._hlg_quiet + 1 if (abs(tq) < HAND_LANE_GAP_OFF_TQ and not pressed_now) else 0
      if (not faded or self._hlg_quiet >= int(HAND_LANE_GAP_QUIET_S / DT_CTRL) or (pressed_now and not HAND_LANE_GAP_PRESS)
          or CS.vEgo < HAND_LANE_GAP_MIN_MS - HAND_LANE_GAP_HYST_MS):
        self._hlg_on = False                         # (a press is the press yield's: the allowed gap widens again)
    elif faded and against and CS.vEgo >= HAND_LANE_GAP_MIN_MS:
      self._hlg_on = True; self._hlg_quiet = 0
    # Keep the activity and release timers above live, even when no gap needs converting.
    if not self._hlg_on and self._hlg_cap is None:
      return 0.0
    kpd = abs(float(self.VM.calc_curvature(math.radians(1.0), max(float(CS.vEgo), 1.0), 0.0)))   # curvature per deg
    if self._hlg_on:
      g_min = HAND_LANE_GAP_MIN_DEG * kpd
      if self._hlg_cap is None:
        self._hlg_cap = max(abs(d), g_min)
      cap = min(max(abs(d), g_min), self._hlg_cap + HAND_LANE_GAP_AWAY_DPS * kpd * DT_CTRL)   # in freely, out slowly
      self._hlg_cap = max(g_min, cap - HAND_LANE_GAP_DOWN_DPS * kpd * DT_CTRL)
    elif self._hlg_cap is not None:
      self._hlg_cap += HAND_LANE_GAP_UP_DPS * kpd * DT_CTRL
      if self._hlg_cap >= HAND_LANE_GAP_RELEASE_DEG * kpd or abs(d) <= self._hlg_cap:
        self._hlg_cap = None
    if self._hlg_cap is None or abs(d) <= self._hlg_cap:
      return 0.0
    return d - math.copysign(self._hlg_cap, d)

  def _hand_gap_allowed(self, CS):
    """Phase 263 (HAND_LANE_GAP_SEND): the gap Phase 115 allows right now (self._hlg_cap) in wheel
    degrees; 0.0 where it cannot be read. Read-only."""
    kpd = abs(float(self.VM.calc_curvature(math.radians(1.0), max(float(CS.vEgo), 1.0), 0.0)))
    deg = self._hlg_cap / kpd if kpd > 0.0 else 0.0
    return deg if math.isfinite(deg) else 0.0

  def _rain_weight_update(self):
    """Phase 151: the car controller's rain weight (carStateSP.rainWeight) for the lane fade; a stale / missing / bad
    message ramps it out at LANE_CENTER_RAIN_RISE_PER_S instead of dropping it to 0 at once (R11c)."""
    rw = None
    sm = getattr(self, 'sm', None)
    try:
      if sm.alive.get('carStateSP', False) and sm.seen.get('carStateSP', False):
        rw = float(sm['carStateSP'].rainWeight)
    except Exception:  # noqa: BLE001 - a missing field / stand-in reads as stale
      rw = None
    if rw is not None and math.isfinite(rw):
      self._rain_w_lane = min(max(rw, 0.0), 1.0)
    else:
      self._rain_w_lane = max(float(getattr(self, '_rain_w_lane', 0.0)) - LANE_CENTER_RAIN_RISE_PER_S * DT_CTRL, 0.0)

  def _slip_yaw(self):
    """Phase 151: (yaw rate rad/s, ok) from liveLocationKalman angularVelocityCalibrated z - valid, alive and at most
    RAIN_SLIP_YAW_MAX_AGE_S old (R10)."""
    sm = getattr(self, 'sm', None)
    try:
      if not (sm.alive.get('liveLocationKalman', False) and sm.seen.get('liveLocationKalman', False)):
        return math.nan, False
      if (sm.frame - sm.recv_frame['liveLocationKalman']) * DT_CTRL > RAIN_SLIP_YAW_MAX_AGE_S + 1e-9:
        return math.nan, False
      av = sm['liveLocationKalman'].angularVelocityCalibrated
      vals = list(av.value)
      if len(vals) < 3 or not av.valid:
        return math.nan, False
      return float(vals[2]), math.isfinite(vals[2])
    except Exception:  # noqa: BLE001 - no yaw: the guard stays off
      return math.nan, False

  def _slip_guard_step(self, CS, CC, mf, pressed_now):
    """Phase 151: one step of the slip guard (computed always; published as CarControlSP.slipHoldSide)."""
    if not RAIN_SLIP_GUARD:
      self.slip_hold_side = 0
      return
    guard = getattr(self, 'rain_slip', None)
    if guard is None:
      guard = self.rain_slip = RainSlipGuard(DT_CTRL)
    yaw, ok = self._slip_yaw()
    self.slip_hold_side = int(guard.update(float(CS.vEgo), float(self.curvature), yaw, ok, float(self.desired_curvature),
                                                    bool(pressed_now), mf.lane_change_state != LaneChangeState.off,
                                                    bool(CC.latActive)))

  def state_control(self):
    CS = self.sm['carState']

    # Update VehicleModel
    lp = self.sm['vehicleParameters']
    if VEHICLE_PARAMS_LAST_FINITE:   # Phase 327
      lp = _vehicle_params_finite(self, lp)
    x = max(lp.stiffnessFactor, 0.1)
    sr = max(lp.steerRatio, 0.1)
    self.VM.update_params(x, sr)

    steer_angle_without_offset = math.radians(CS.steeringAngleDeg - lp.angleOffsetDeg)
    self.curvature = -self.VM.calc_curvature(steer_angle_without_offset, CS.vEgo, lp.roll)

    # R2: self.lat_delay was referenced in the torque branch below but never
    # assigned (latent AttributeError on torque-tuned cars; angle cars like the
    # Ioniq 6 N never took that branch). Assign it once here and reuse downstream.
    self.lat_delay = self.sm["lateralDelay"].lateralDelay + LAT_SMOOTH_SECONDS
    self._update_model_lat_delay()   # Phase 64b
    self._rain_weight_update()       # Phase 151

    # Update Torque Params
    if self.CP.lateralTuning.which() == 'torque':
      torque_params = self.sm['lateralTorqueParameters']
      if self.sm.all_checks(['lateralTorqueParameters']) and torque_params.useParams:
        self.LaC.update_torque_parameters(torque_params.latAccelFactorFiltered, torque_params.latAccelOffsetFiltered,
                                           torque_params.frictionCoefficientFiltered)

        self.LaC.extension.update_limits()

      self.LaC.extension.update_model_v2(self.sm['modelV2'])

      self.LaC.extension.update_lateral_lag(self.lat_delay)

    long_plan = self.sm['longitudinalPlan']
    model_v2 = self.sm['modelV2']
    mf = self._model_frame(model_v2)    # per-model-frame derived values (see _ModelFrame)
    # no lane change and no blinker, for every reader of this control step
    lane_free = mf.lane_change_state == LaneChangeState.off and not (CS.leftBlinker or CS.rightBlinker)
    if PLAN_SMOOTH and not mf.smoothed:
      self._plan_smooth(mf, CS, not lane_free)           # Phase 323 (before every reader of the action)
    turn_exit = self._turn_exit_update(self.curvature, mf.fallback)   # Phase 56
    self._lane_oneside_update(model_v2)   # Phase 130 (log only as shipped)

    CC = car.CarControl.new_message()
    CC.enabled = self.sm['selfdriveState'].enabled

    # Check which actuators can be enabled
    min_steer_speed = max(self.CP.minSteerSpeed, 0.3)
    if getattr(self, "_lat_speed_ok", False):   # Phase 75n: was above the minimum -> stays on down to the lower edge
      min_steer_speed = max(min_steer_speed - LAT_MIN_SPEED_HYST_MS, 0.3)
    standstill = abs(CS.vEgo) <= min_steer_speed or CS.standstill
    self._lat_speed_ok = not standstill

    # Get which state to use for active lateral control
    _lat_active = self.get_lat_active(self.sm)
    self._lat_active_raw = _lat_active   # Phase 138 (audit ctl-1): publish reuses it (get_lat_active ticks the blinker timer)

    CC.latActive = _lat_active and not CS.steerFaultTemporary and not CS.steerFaultPermanent and \
                   (not standstill or self.CP.steerAtStandstill) and \
                   not (LAT_OFF_INFINITE_SPEED and math.isinf(CS.vEgo))   # Phase 327
    CC.longActive = CC.enabled and not any(e.overrideLongitudinal for e in self.sm['onroadEvents']) and \
                    (self.CP.openpilotLongitudinalControl or not self.CP_SP.pcmCruiseSpeed)

    if hasattr(self.LaC, "request_paused"):
      self.LaC.request_paused = self.get_request_paused(self.sm)   # Phase 75k

    actuators = CC.actuators
    actuators.longControlState = self.LoC.long_control_state

    # Enable blinkers while lane changing
    if mf.lane_change_state != LaneChangeState.off:
      CC.leftBlinker = mf.lane_change_dir == LaneChangeDirection.left
      CC.rightBlinker = mf.lane_change_dir == LaneChangeDirection.right

    if not CC.latActive:
      self.LaC.reset()
      if MODEL_NONFINITE_STATE_RESET:
        self._model_nonfinite_frames = 0   # Phase 138 (audit ctl-2): a re-engage on a non-finite model holds 0.2 s first
      if self._kstate_nonfinite_frames:
        self._kstate_nonfinite_frames = 0   # Phase 163: the same for a non-finite curvature state
      self.bsm_guard.reset()   # Phase 37b: guard hold counter
      if PLAN_SMOOTH:
        self._plan_smooth_reset()   # Phase 323: the next model frame starts without memory
      self.lowconf_cap.reset()   # Phase 41
      self.lane_dropout = False   # Phase 39
      self.lane_dropout_clear_frames = 0
      self.lane_dropout_frames = 0
      self.lane_dropout_low_frames = 0
      self.lane_dropout_k_hist.clear()      # 39-2 review: a stale command must never become the hold value
      self.lane_dropout_lc_holdoff = 0
      if LANE_STATE_RESET:
        self._conf_blend_lc_frames = 0   # Phase 84
      # lane_dropout_armed is deliberately NOT reset: a one-frame steer fault must not grant a second hold
    if not CC.longActive:
      self.LoC.reset()

    # accel PID loop
    pid_accel_limits = self.CI.get_pid_accel_limits(self.CP, self.CP_SP, CS.vEgo, CS.vCruise * CV.KPH_TO_MS)
    actuators.accel = float(self.LoC.update(CC.longActive, CS, long_plan.aTarget, long_plan.shouldStop, pid_accel_limits))

    # Steering PID loop and lateral MPC
    # Reset desired curvature to current to avoid violating the limits on engage
    new_desired_curvature = self._lookahead_curvature(model_v2) if CC.latActive else self.curvature
    steer_flags = 0   # Phase 46

    # Phase 105 / 106 / 115: a hand on the wheel (EPS flag, or the car controller's hand flags of its last step)
    hand = int(self.get_hand_flags(self.sm)) if (LEARN_FREEZE_HANDS or PRESS_MODEL_ONLY or HAND_LANE_GAP) else 0
    pressed_now = bool(CS.steeringPressed) or bool(hand & HAND_PRESS)
    hand_now = pressed_now or bool(hand & HAND_ON) or (LEARN_FREEZE_HOD and bool(hand & HAND_HOD))
    self._hand_quiet = 0 if hand_now else min(getattr(self, "_hand_quiet", 10 ** 6) + 1, 10 ** 6)
    self._learn_frozen = LEARN_FREEZE_HANDS and self._hand_quiet < int(round(LEARN_FREEZE_QUIET_S / DT_CTRL))
    _tq_cs = float(getattr(CS, "steeringTorque", 0.0))   # Phase 155 review r1: the hand reference (no HOD)
    if LANE_OPENING_DAMP or CURVE_CONFIRMED_TIMING or LANE_TAPER_DAMP:
      if PREVIEW_QUIET_NO_HOD:   # Phase 263: the wait of Phases 228-233 by torque and press only; learning keeps hand_now
        hand_now = pressed_now or bool(hand & HAND_ON)
        self._hand_quiet_tq = 0 if hand_now else min(getattr(self, "_hand_quiet_tq", 10 ** 6) + 1, 10 ** 6)
      _update_preview_quiet(self, CS, _tq_cs, hand_now)
    _lcb_hand_update(self, pressed_now or bool(hand & HAND_ON)
                     or (math.isfinite(_tq_cs) and abs(_tq_cs) >= LANE_CENTER_I_HAND_NM))

    if LANE_AVOID_WITHHELD and LANE_AVOID_WITHHELD_BSM:
      self._lane_bsm_sides(CS)   # Phase 198: the blind-spot hold of each side (every frame)
    # Phase 73c: lane-centre term
    if CC.latActive:
      # Phase 90 (not on the held command: it would compound)
      if MODEL_K_TRIM > 0.0 and self._model_nonfinite_frames == 0 and math.isfinite(new_desired_curvature):
        new_desired_curvature *= 1.0 - (float(_interp(abs(new_desired_curvature), MODEL_K_TRIM_K, [0.0, MODEL_K_TRIM]))
                                        * float(_interp(CS.vEgo, MODEL_K_TRIM_V_MS, [0.0, 1.0])))
      lc_ok = lane_free and not CS.steeringPressed and not self.lane_dropout
      if LANE_STATE_RESET and mf.lane_change_state != LaneChangeState.off:
        self._lc_usual = None   # Phase 84: the new lane has its own usual spot
      if LANE_CENTER_NONFINITE_GUARD and self._model_nonfinite_frames > 0:
        lc_add = 0.0   # Phase 75j: the held command already contains the term; states kept as they are
        if MODEL_NONFINITE_STATE_RESET:
          # Phase 138 (audit ctl-2): no firm-up while the command decays; the published add follows the same ramp
          self._ant_firm = 0.0
          _nf_ramp = _clip((MODEL_NONFINITE_RAMP_END_S - self._model_nonfinite_frames * DT_CTRL) /
                           (MODEL_NONFINITE_RAMP_END_S - MODEL_NONFINITE_HOLD_S), 0.0, 1.0)
          self._ant_add_deg = float(getattr(self, '_ant_add_deg', 0.0)) * float(_nf_ramp)
          if LANE_AVOID_WITHHELD:   # Phase 183: the withheld share follows the same ramp
            _lane_share_reset(self, "hold", float(_nf_ramp))
      else:
        k_act = new_desired_curvature
        if SIDE_ROOM:
          self._side_room_step(mf, CS, lc_ok)   # Phase 332
        lc_add = self._lane_center(mf, CS, k_act, lc_ok)
        if LANE_AVOID_WITHHELD:   # Phase 183: the lane share in wheel degrees (as the Phase 107 add)
          self._lane_share(mf, CS, k_act, lc_add, lc_ok, lane_free)
        el_add = 0.0 if ANT_PRETURN else self._entry_lead(mf, CS, k_act, lc_ok)   # Phase 78 (107a replaces it)
        if ANT_PRETURN or ANT_UNWIND or ANT_FIRM:
          el_add += self._anticipate(mf, CS, k_act, lc_ok)       # Phase 107
        if abs(el_add) > 2e-5:
          steer_flags |= STEER_FLAG_ENTRY_LEAD
        lc_add += el_add
        if abs(getattr(self, "_lc_f", 0.0)) > 2e-5:
          steer_flags |= STEER_FLAG_LANE_FIT
        if lc_ok and getattr(self, "_lc_wa", 1.0) < 0.99:
          steer_flags |= STEER_FLAG_LANE_AVOID
      new_desired_curvature = new_desired_curvature + lc_add
      if abs(lc_add) > 2e-5:
        steer_flags |= STEER_FLAG_LANE_CENTER
      # Phase 106: the part of the lane terms faded out while pressed (taken off the output below, an overlay)
      g = getattr(self, "_press_g", 1.0)
      if PRESS_MODEL_ONLY:
        g = max(g - DT_CTRL / PRESS_FADE_OUT_S, 0.0) if pressed_now else min(g + DT_CTRL / PRESS_FADE_IN_S, 1.0)
      else:
        g = 1.0
      self._press_g = g
      self._press_x = (1.0 - g * g * (3.0 - 2.0 * g)) * lc_add if (g < 1.0 and math.isfinite(lc_add)) else 0.0
    else:
      if SIDE_ROOM:
        self._side_room = None   # Phase 332
      self._press_g = 1.0
      self._press_x = 0.0
      if LANE_OPENING_DAMP:
        self._opening_prev = None
      self._lc_p = 0.0
      self._lc_i = 0.0
      self._lcb_ih = 0.0   # Phase 155 review r1: HEAD's integral resets here
      self._lc_e = 0.0
      if LANE_STATE_RESET:   # Phase 84
        self._lc_f = 0.0
        self._lc_usual = None; self._lc_wa = 1.0; self._lc_usual_n = 0; self._lc_avoid_gap = 0
      self._entry_lead_lp = 0.0
      self._entry_lead_wo = 0.0
      self._ant_lp1 = self._ant_lp2 = self._ant_firm = self._ant_add_deg = 0.0   # Phase 107
      if LANE_AVOID_WITHHELD:
        _lane_share_reset(self, "off")

    # Model uncertainty damping: when the model is unsure about lane position
    # (e.g. lead car occluding lane lines, ambiguous lane split), blend toward
    # previous curvature to suppress jittery steering commands.
    #
    # CCNC drivelog (route 0x05, 26% blinker, 70 osc/min during MADS) showed
    # yStd[5] p99=0.071 (max 0.10) — the legacy yStd>0.3 gate was effectively
    # dead code on this trim. Two-signal trigger: a much lower yStd threshold
    # AND laneLineProbs MIN < 0.5 (left/right inner-lane confidence). When
    # either fires, scale confidence proportionally and blend with previous.
    if CC.latActive and self.CP.steerControlType == car.CarParams.SteerControlType.angle:
      y_std = mf.y_std
      lane_min = mf.lane_min
      conf_y = float(_interp(y_std,    [0.05, 0.30], [1.0, 0.0]))
      conf_l = float(_interp(lane_min, [0.05, 0.30], [0.0, 1.0]))
      # Phase 6g-1/6g-2: floor the damping so a low-confidence corner-entry
      # transition cannot freeze op near-straight (it ran the car wide to the
      # outside line) — but TAPER the floor to 0 at a true dropout so a spiking
      # low-confidence command is frozen out instead of half-passed (6g-2).
      floor_eff = LAT_CONF_FLOOR * float(_clip(
        (lane_min - CONF_FLOOR_LANE_LO) / (CONF_FLOOR_LANE_HI - CONF_FLOOR_LANE_LO), 0.0, 1.0))
      curve_w = float(_interp(abs(mf.fallback), LOWCONF_CURVE_K, [0.0, 1.0]))   # Phase 57: in a curve trust the plan
      confidence = max(min(conf_y, conf_l), floor_eff, curve_w)
      # Phase 39 / 39-2: dropout latch (see constants)
      if LANE_DROPOUT_LATCH:
        if not lane_free:
          self.lane_dropout_lc_holdoff = int(LANE_DROPOUT_LC_HOLDOFF_S / DT_CTRL)
        else:
          self.lane_dropout_lc_holdoff = max(self.lane_dropout_lc_holdoff - 1, 0)
        hands_on = LANE_DROPOUT_HANDS_OFF and bool(CS.steeringPressed)                     # Phase 49
        # Phase 56c: the driver turning against the held command (opposing torque has the held curvature's sign)
        counter = self.lane_dropout and self.lane_dropout_hold_k * float(CS.steeringTorque) > 0.0 and \
          abs(float(CS.steeringTorque)) >= LANE_DROPOUT_COUNTER_TQ
        both_weak = lane_min < LANE_DROPOUT_ENTRY_LM and mf.lane_max < LANE_DROPOUT_MAX_LM   # Phase 49
        self.lane_dropout_low_frames = self.lane_dropout_low_frames + 1 if (both_weak and not hands_on) else 0
        if not self.lane_dropout:
          self.lane_dropout_k_hist.append(float(self.desired_curvature))
        if not self.lane_dropout_armed:
          self.lane_dropout_rearm_frames = self.lane_dropout_rearm_frames + 1 if lane_min > CONF_FLOOR_LANE_HI else 0
          if self.lane_dropout_rearm_frames >= int(LANE_DROPOUT_REARM_S / DT_CTRL):
            self.lane_dropout_armed = True
        if self.lane_dropout and (self.lane_dropout_lc_holdoff > 0 or CS.vEgo < LANE_DROPOUT_MIN_SPEED or hands_on or counter):
          self.lane_dropout = False                   # a lane change / slowing down / a driver press ends the hold at once
          self.lane_dropout_armed = False; self.lane_dropout_rearm_frames = 0
          self.lane_dropout_k_hist.clear()
        if (not self.lane_dropout and self.lane_dropout_armed and self.lane_dropout_lc_holdoff == 0 and not hands_on
            and not turn_exit and CS.vEgo >= LANE_DROPOUT_MIN_SPEED
            and self.lane_dropout_low_frames >= int(LANE_DROPOUT_ENTRY_S / DT_CTRL)):
          self.lane_dropout = True
          self.lane_dropout_clear_frames = 0
          self.lane_dropout_frames = 0
          # hold what op was doing BEFORE the blackout (ENTRY_S ago), not what the blend let through meanwhile
          self.lane_dropout_hold_k = float(self.lane_dropout_k_hist[0]) if len(self.lane_dropout_k_hist) else float(self.desired_curvature)
          self.lane_dropout_out = self.lane_dropout_hold_k
          self.lane_dropout_unwind_frames = 0
          self.lane_dropout_v_max = 0.0
        elif self.lane_dropout:
          lines_back = (mf.lane_max if LANE_DROPOUT_EXIT_ON_ONE_LINE else lane_min) > CONF_FLOOR_LANE_HI   # Phase 49
          self.lane_dropout_clear_frames = self.lane_dropout_clear_frames + 1 if lines_back else 0
          if self.lane_dropout_clear_frames >= int(LANE_DROPOUT_EXIT_S / DT_CTRL):
            self.lane_dropout = False                 # lines are back: the blend takes over (armed stays True)
            self.lane_dropout_k_hist.clear()          # the next hold value must be from AFTER this release
        if self.lane_dropout:
          self.lane_dropout_frames += 1
          if self.lane_dropout_frames > int(LANE_DROPOUT_MAX_S / DT_CTRL):
            self.lane_dropout = False                 # max duration: back to the 6g blend, no re-latch until the lines return
            self.lane_dropout_armed = False; self.lane_dropout_rearm_frames = 0
            self.lane_dropout_k_hist.clear()
      # Phase 80b: op's own lane change (model laneChangeStarting) and CONF_BLEND_LC_AFTER_S after it are not blended:
      # the lane lines vanish by design there, and the blend held the turn-in while the model was already unwinding
      # (a9 503.4-504.1: +18e-4 held, model +11.6 -> -12.8e-4). Not on a bare blinker / preLaneChange.
      if CONF_BLEND_LC_EXEMPT and mf.lane_change_state == LaneChangeState.laneChangeStarting:
        self._conf_blend_lc_frames = int(CONF_BLEND_LC_AFTER_S / DT_CTRL)
      else:
        self._conf_blend_lc_frames = max(getattr(self, "_conf_blend_lc_frames", 0) - 1, 0)
      conf_blend_lc = CONF_BLEND_LC_EXEMPT and self._conf_blend_lc_frames > 0
      if self.lane_dropout:
        hold_k = self.lane_dropout_hold_k
        # Phase 93: unwind with a request that has stayed lower, at a bounded rate
        self.lane_dropout_v_max = max(self.lane_dropout_v_max, float(CS.vEgo))
        lower = (self.lane_dropout_v_max < LANE_DROPOUT_UNWIND_MAX_MS and self._model_nonfinite_frames == 0
                 and (abs(new_desired_curvature) < abs(hold_k) or new_desired_curvature * hold_k < 0.0))
        self.lane_dropout_unwind_frames = self.lane_dropout_unwind_frames + 1 if lower else 0
        target = hold_k
        if self.lane_dropout_unwind_frames > int(LANE_DROPOUT_UNWIND_S / DT_CTRL):
          target = float(_clip(new_desired_curvature, min(hold_k, 0.0), max(hold_k, 0.0)))
        elif (abs(hold_k) >= LANE_DROPOUT_CURVE_K and self._model_nonfinite_frames == 0
              and new_desired_curvature * hold_k > 0.0 and abs(new_desired_curvature) > LANE_DROPOUT_CURVE_MIN * abs(hold_k)):   # Phase 220
          target = float(math.copysign(min(abs(new_desired_curvature), LANE_DROPOUT_CURVE_MAX * abs(hold_k)), hold_k))
        if self.lane_dropout_out != target:
          step = LOWCONF_RELEASE_DPS * abs(float(self.VM.calc_curvature(math.radians(1.0), max(float(CS.vEgo), 1.0), 0.0))) * DT_CTRL
          self.lane_dropout_out = float(_clip(target, self.lane_dropout_out - step, self.lane_dropout_out + step))
        new_desired_curvature = self.lane_dropout_out
      elif confidence < 1.0 and not conf_blend_lc and not (TURN_EXIT_SOFT_EXEMPT and turn_exit and abs(new_desired_curvature) < abs(self.desired_curvature)):
        # (Phase 56d: unwinding out of a turn is not frozen by the low-confidence blend — it only ever moves toward straight)
        new_desired_curvature = confidence * new_desired_curvature + (1.0 - confidence) * self.desired_curvature
        steer_flags |= STEER_FLAG_CONF_BLEND
      if self.lane_dropout:
        steer_flags |= STEER_FLAG_LANE_DROPOUT
      # Phase 41: while the weaker inner lane line is below LOWCONF_LANE_MIN (merge / split / vanishing line) and the
      # driver is not holding the wheel, the command may change no faster than LOWCONF_CAP_DPS of steer angle per
      # second — a plan re-centring on an uncertain lane becomes a slow drift the driver can veto, not a snatch
      # (report §23: 14 of 21 driver-fought swings sat in this band; nothing in the logs tells them from legitimate
      # ones, so this is a rate policy, not a gate). Applied after the blend / dropout hold and before the departure
      # and BSM guards (those only ever hold, so they cannot re-introduce a step). See lowconf_rate_cap.py.
      if LOWCONF_CAP_DPS > 0.0:
        blinker_or_lc = not lane_free
        # Phase 56b: unwinding out of a turn is a manoeuvre, not a re-centring snatch — no cap toward straight
        unwinding = TURN_EXIT_SOFT_EXEMPT and turn_exit and abs(new_desired_curvature) < abs(self.desired_curvature)
        k_per_deg = abs(float(self.VM.calc_curvature(math.radians(1.0), max(float(CS.vEgo), 1.0), 0.0)))
        release_left_before = self.lowconf_cap.release_left   # the ramp decrements inside update(): read it first
        cap_dps = LOWCONF_CAP_DPS + (LOWCONF_RELEASE_DPS - LOWCONF_CAP_DPS) * curve_w   # Phase 57: 6 -> 30 deg/s in a curve
        unwind_dps = TURN_UNWIND_DPS if (self._turn_recent and CS.vEgo < TURN_UNWIND_MAX_MS) else 0.0   # Phase 94
        new_desired_curvature = self.lowconf_cap.update(new_desired_curvature, self.desired_curvature, lane_min,
                                                        bool(CS.steeringPressed), blinker_or_lc or unwinding, float(CS.vEgo), k_per_deg,
                                                        cap_dps=cap_dps, unwind_dps=unwind_dps)
        if self.lowconf_cap.active:
          steer_flags |= STEER_FLAG_LOWCONF_GATE
        elif release_left_before > 0 and not (CS.steeringPressed or blinker_or_lc or unwinding):   # a press / blinker cancels the ramp
          steer_flags |= STEER_FLAG_LOWCONF_RELEASE
        if self.lowconf_cap.capped:
          steer_flags |= STEER_FLAG_LOWCONF_CAPPED

      # Lane-departure protection: when blinker is OFF, do not let op steer
      # FURTHER into a lane line flagged as departing. The input is
      # driverAssistance.{left,right}LaneDeparture, published by plannerd from
      # ldw.py (op-active predictor: sustained monotonic approach < 0.7 m) —
      # NOT the camera ECU (comment corrected, Phase 37b). With blinker on,
      # the driver intends a lane change so the gate is relaxed.
      blinker_on = bool(CS.leftBlinker or CS.rightBlinker)
      if not blinker_on and self.sm.valid['driverAssistance']:
        da = self.sm['driverAssistance']
        # left line departure → block further negative-curvature (=more left) commands
        # right line departure → block further positive-curvature (=more right) commands
        if (da.leftLaneDeparture and new_desired_curvature < self.desired_curvature) or \
           (da.rightLaneDeparture and new_desired_curvature > self.desired_curvature):
          new_desired_curvature = self.desired_curvature
          steer_flags |= STEER_FLAG_DEPARTURE_HOLD
      # Phase 37b: BSM lane guard — radar-occupied side + lane line close on
      # that side + no blinker toward it -> hold curvature (see bsm_guard.py).
      # Called EVERY active frame (no BSM short-circuit) so the hold-timeout
      # counter resets on the first unblocked frame — review: a short-circuit
      # latched an exhausted counter across the BSM-off gap and silently
      # left the next episode unguarded.
      if BSM_LANE_GUARD_M > 0.0:
        if mf.bsm_lane is not None:      # (lane-line inputs read once per model frame; unreadable -> reset, as before)
          _yl, _yr, _pl, _pr = mf.bsm_lane
          new_desired_curvature, _bsm_held = self.bsm_guard.update(
            new_desired_curvature, self.desired_curvature,
            bool(CS.leftBlindspot), bool(CS.rightBlindspot),
            bool(CS.leftBlinker), bool(CS.rightBlinker),
            _yl, _yr, _pl, _pr,
            BSM_LANE_GUARD_M, BSM_LANE_GUARD_MIN_PROB)
          if _bsm_held:
            steer_flags |= STEER_FLAG_BSM_HOLD
        else:
          self.bsm_guard.reset()
    if CC.latActive:
      steer_flags |= STEER_FLAG_DIRECT   # Phase 72
    self.steer_flags = steer_flags   # Phase 46: published in controlsState.steerFlags

    _k_prev = self.desired_curvature
    self.desired_curvature, curvature_limited = clip_curvature(CS.vEgo, _k_prev, new_desired_curvature, lp.roll)
    if CURVATURE_STATE_FINITE_GUARD:   # Phase 163: nothing non-finite may reach or stay in the recursive state
      if not (math.isfinite(self.desired_curvature) and math.isfinite(CS.vEgo) and math.isfinite(lp.roll)):
        self._kstate_nonfinite_frames += 1
        _ks_ramp = _clip((MODEL_NONFINITE_RAMP_END_S - self._kstate_nonfinite_frames * DT_CTRL) /
                         (MODEL_NONFINITE_RAMP_END_S - MODEL_NONFINITE_HOLD_S), 0.0, 1.0)
        self.desired_curvature = _k_prev * float(_ks_ramp) if math.isfinite(_k_prev) else 0.0
      elif self._kstate_nonfinite_frames:
        self._kstate_nonfinite_frames = 0
    lat_delay = self.lat_delay  # R2: assigned once above

    actuators.curvature = self.desired_curvature
    steer, lateral_output, lac_log = self.LaC.update(CC.latActive, CS, self.VM, lp,
                                                     self.steer_limited_by_safety, self.desired_curvature,
                                                     self.calibrated_pose, curvature_limited, lat_delay)
    # Phase 106: the faded request, toward the wheel's curvature only and never past it, as an angle offset for the
    # car controller's wire (actuators keep the request without the fade)
    self.press_fade_deg = 0.0
    x = getattr(self, "_press_x", 0.0) if CC.latActive else 0.0
    # Phase 115: with the lines faded and a hand held against op, the part of the request beyond the allowed gap to the
    # wheel goes out the same way (wire only, toward the wheel; the larger of the two overlays)
    x115 = self._hand_lane_gap(CS, mf.lane_min, hand, pressed_now) if (
      CC.latActive and self.CP.steerControlType == car.CarParams.SteerControlType.angle) else self._hand_lane_gap_reset()
    if (x != 0.0 or x115 != 0.0) and math.isfinite(self.curvature) and math.isfinite(self.desired_curvature):
      d_w = self.desired_curvature - self.curvature                    # the request's side of the wheel
      x = float(_clip(x, min(0.0, d_w), max(0.0, d_w)))
      if abs(x115) > abs(x):
        x = float(_clip(x115, min(0.0, d_w), max(0.0, d_w)))
      fade = math.degrees(self.VM.get_steer_from_curvature(-x, CS.vEgo, 0.0))   # base - faded angle (angle = -curvature)
      self.press_fade_deg = fade if math.isfinite(fade) else 0.0
    if HAND_LANE_GAP_SEND:   # Phase 263: the allowed gap itself, wheel deg (0: none, or Phase 106's press fade is in it)
      gap = self._hand_gap_allowed(CS) if (self._hlg_cap is not None and getattr(self, "_press_x", 0.0) == 0.0) else 0.0
      if gap > 0.0:
        self.hand_gap_deg = gap
      else:
        self.__dict__.pop("hand_gap_deg", None)   # (the attribute exists only while there is a gap)
    self._slip_guard_step(CS, CC, mf, pressed_now)   # Phase 151 (on the request, before the actuator conversion)
    # Phase 205 (log only): is the request on the lateral-acceleration limit, does the lane open, the pitch change
    try:
      _log_step(self, mf, bool(CC.latActive and curvature_limited and abs(self.desired_curvature) < MAX_CURVATURE
                               and not self._kstate_nonfinite_frames))
    except Exception:  # noqa: BLE001 - Phase 327: log only, never takes the control step down
      self._log_fault("log step")
    actuators.torque = float(steer)
    if self.CP.steerControlType == car.CarParams.SteerControlType.curvature:
      actuators.curvature = float(lateral_output)
    else:
      actuators.steeringAngleDeg = float(lateral_output)
    # Ensure no NaNs/Infs
    for p in ACTUATOR_FIELDS:
      attr = getattr(actuators, p)
      if not isinstance(attr, Number):
        continue

      if not math.isfinite(attr):
        cloudlog.error(f"actuators.{p} not finite {actuators.to_dict()}")
        setattr(actuators, p, 0.0)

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
    CC.cruiseControl.cancel = CS.cruiseState.enabled and (not CC.enabled or not self.CP.pcmCruise)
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

    if getattr(self, '_lat_active_raw', False):   # Phase 138 (audit ctl-1): one get_lat_active per frame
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
    cs.laneDropout = bool(self.lane_dropout)   # Phase 39
    cs.steerCmdGapDeg = float(CC.actuators.steeringAngleDeg - CS.steeringAngleDeg) if self.CP.steerControlType == car.CarParams.SteerControlType.angle else 0.0
    cs.steerFlags = int(self.steer_flags)   # Phase 46
    _os = getattr(self, "lane_oneside", None)   # Phase 130
    if LANE_ONESIDE_LOG and _os is not None:
      cs.laneOneSide = bool(_os.latched)
      cs.laneOneSideErrLeftM, cs.laneOneSideErrRightM = float(_os.err_l), float(_os.err_r)
    # (Phase 148: with LANE_ONESIDE_LOG off nothing is written - the fields keep the schema defaults False / 0 / 0)
    cs.longControlState = self.LoC.long_control_state
    cs.upAccelCmd = float(self.LoC.pid.p)
    cs.uiAccelCmd = float(self.LoC.pid.i)
    cs.ufAccelCmd = float(self.LoC.pid.f)
    cs.forceDecel = bool(self.sm['driverMonitoringState'].noResponseForceDecel or
                         (self.sm['selfdriveState'].state == State.softDisabling))
    # i6nv2: predictedLatAccelRatio is an i6n ControlsState extension absent from the
    # 04-10 base cereal schema. Publishing it would AttributeError-crash controlsd on
    # engage, so it is not published; curveSpeedAdvisory (its only consumer) is likewise
    # disabled in selfdrived. Phase 170: the ratio itself is no longer computed (off since Phase 161).

    # trigger the car's stock driver monitoring escalation
    CC.driverMonitoringEscalation = cs.forceDecel

    lat_tuning = self.CP.lateralTuning.which()
    if self.CP.steerControlType == car.CarParams.SteerControlType.angle:
      cs.lateralControlState.angleState = lac_log
    elif self.CP.steerControlType == car.CarParams.SteerControlType.curvature:
      cs.lateralControlState.curvatureState = lac_log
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

  def run(self):
    rk = Ratekeeper(100, print_delay_threshold=None)
    while True:
      self.update()
      CC, lac_log = self.state_control()
      self.publish(CC, lac_log)
      try:
        self.get_params_sp(self.sm)
      except Exception:  # noqa: BLE001 - Phase 327: a param read must never take controls down
        self._log_fault("param refresh", params=True)
      self.run_ext(self.sm, self.pm)
      rk.monitor_time()


def main():
  config_realtime_process(4, Priority.CTRL_HIGH)
  controls = Controls()
  controls.run()


if __name__ == "__main__":
  main()
