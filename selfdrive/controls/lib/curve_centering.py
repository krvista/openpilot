import os
import math
import numpy as np

from cereal import log
from openpilot.common.realtime import DT_CTRL
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.modeld.constants import ModelConstants

LaneChangeState = log.LaneChangeState

# The driving model plans a line inside of curves and holds it: WK2 drivelog routes 3a-4d (3.1 h
# active above 54 km/h), lane-centre offset of the planned path 1 s ahead vs model lateral accel:
#   0.3-0.6 m/s^2: 0.10 m inside, 0.6-1.0: 0.17 m, 1.0-1.5: 0.21-0.32 m (>0.3 m 47-64% of the time).
# Curvature tracking was 1.00 (actual / desired), so this is the plan, not the controller. On straights
# the car was centred (mean -0.03 m), and a car on the inside (BSM) did not move the line (0.19 m with
# and without). This nudges the desired curvature outward while the planned path is inside of the lane
# centre in a curve; it never steers inward and is gated off on straights, lane changes and blinkers.
# Routes 51-5b (1df7448, on): inside offset 0.20 -> 0.12 m at 0.6-1.0 m/s^2 and 0.29 -> 0.12 m at 1.0-1.5,
# time > 0.3 m inside 26-48% -> 2-4%, > 0.3 m outside 0.3% of curve time; tracking error unchanged (0.074).
#
# CameraOffset moves the model frame: its lane centre sits CameraOffset m left of the road's, so the car holds
# that line left of centre on straights. That is where the driver drives by hand (routes 3a-69, 73 min manual
# over 34 routes: 0.08 m left of the model's centre, the same in every lane width and lane position, while
# openpilot centred the car and the driver held +12 of left torque against it on 19 of 20 routes). In curves
# the driver keeps that line on right-hand curves (0.05-0.08 m left of centre, never inside; openpilot sat
# 0.06-0.14 m inside and was pushed outward) and cuts left-hand curves 0.11-0.18 m inside, about where
# 23cf66e already drove them (0.08-0.14 m, driver torque neutral). Measured against the shifted centre both
# come out as the inside allowance shrunk by the shift, so DEADBAND follows CameraOffset; the margin kept to
# a car alongside stays in the road frame.
#
# DEADBAND 0.08 m minus CameraOffset -> a fixed 0.01 m in the model frame. Tying the allowance to CameraOffset meant
# that moving the straight-road line also moved the curve line: with CameraOffset 0.07 the allowance was 0.01 m
# (2d37b43), and after the owner set 0.00 for straights it grew to 0.08 m (5928801, b6-b9). Hands off, the car then
# sat further inside (0.3-0.8 m/s^2 +0.047 -> +0.090 m, 0.8+ +0.112 -> +0.163 m), the outward correction in sharp
# curves fell (median 0.069 -> 0.047 m/s^2) and the driver pressed outward far more often there (18% -> 39% of the
# time, outward torque +17 -> +44; b6/b9 were mostly city roads). The 0.01 m that 2d37b43 drove with is now fixed,
# so CameraOffset only moves the straight-road line. The model plans the inside line itself (plan 0.6 s ahead
# +0.08 m / +0.13 m inside on 5928801), which is what this corrects.
#
# GAIN 1.2 -> 2.0. Routes 7e-87 (77a1df4, CameraOffset 0.07) put straights on the driver's line (-0.084 m vs
# -0.091 by hand) but right-hand curves stopped short of it: inside +0.003 / +0.049 / +0.107 m at 0.5-0.8 /
# 0.8-1.2 / 1.2+ m/s^2 against the driver's -0.066 / -0.051 / +0.050, pressed 24-30% with 10-25 units of
# outward torque. The correction was on 72-86% of that time and neither cap bound (0-1%): the proportional
# gain left that much error while the plan kept pulling inside. A->B and B->G moved the car ~1 m per m/s^2
# of correction (0.4-1.8), so closing 0.07-0.10 m needs roughly double; 2.0 is pure pursuit over the 1 s
# lookahead. Left-hand curves (0.13-0.17 m inside vs the driver's 0.10-0.21, pressed 5-9%) get a little more
# outward push from it too.
LOOKAHEAD_T = 1.0           # s, point on the model plan whose lane-centre offset is corrected
MIN_SPEED = 12.             # m/s
CURVE_BP = [0.25, 0.6]      # m/s^2 |model lateral accel| -> fade in
DEADBAND = 0.01             # m inside of the model frame's lane centre left alone, whatever CameraOffset (was 0.08 - CameraOffset)
BSM_MARGIN = 0.10           # m outward of the road's centre to aim for while a car is alongside on the inside
GAIN = 2.0                  # (m/s^2)/m of lateral accel per metre inside (pure pursuit over 1 s), was 1.2
MAX_LAT_ACCEL = 0.4         # m/s^2
MAX_FRACTION = 0.5          # of the model's own lateral accel
MIN_LANE_PROB = 0.7
LANE_WIDTH = (2.7, 4.3)     # m
TAU = 0.5                   # s, smoothing of the correction
# Yield to the driver. All 35 WK2 routes (81-a4, 6.6 h lateral): in 125 curve presses where the driver steered
# inward the correction kept pushing outward (median 0.09, p75 0.26 m/s^2) and after release took the car from
# 0.20 to 0.05 m inside within 2.5 s; curve_more_entry was the most common firm override (57 of 262 without a
# blinker). While the driver presses against it the correction fades out (YIELD_TAU) and comes back over
# YIELD_RAMP after release. Replayed on those routes: outward push during inward presses 0.109 -> 0.025 m/s^2,
# hands-off curve centering 0.073 -> 0.070, outward presses (correction ~0, same direction) untouched.
YIELD_TAU = 0.3             # s
YIELD_RAMP = 2.0            # s, 0 -> 1 after release
# Keep the driver's line for the rest of the curve. With the 0.01 m allowance (695de15) the ramp back after an inward
# press pushed the car out of the line the driver had just chosen. After an inward press that openpilot's torque
# worked against, the allowance grows by the inside offset the car was released at, until the curve ends (straight
# or the other direction for CURVE_END_S). Corrections still come back beyond that line, and hands-off curves are
# untouched. Steering out of the curve clears the line at once, and the correction is back with the next model frame.
# c4cb803 kept up to 0.30 m after any inward press: in b8_2 the driver and openpilot steered the same way and the car
# then stayed inside. Replay of b4-b9 (229 segments, tools/wk2_eval), 695de15 / c4cb803 / this:
#   more than 0.30 m inside in curves             2.35 / 2.80 / 2.38 % of the time
#   inward presses, torque back after release     42.2 / 39.7 / 40.8 CAN*s in 3 s, per press
# Outward presses as 695de15. b9_7 is not changed by any of them. Holding off curve exit lead as well was tried and
# dropped: outward presses +1.6% torque against the driver.
DRIVER_LINE_MAX = 0.10      # m, largest allowance taken from the driver
DRIVER_LINE_MIN_TORQUE = 0.02  # openpilot torque (of full scale) that counts as working against the driver
CURVE_END_S = 0.5           # s
PARAM = "CurveLaneCentering"


TOGGLE_DIR = "wk2_toggles"  # next to the params directory: /data/params/wk2_toggles/<key>


def toggle_path(params, key: str) -> str:
  # Params.clearAll (manager start, onroad and offroad transitions) deletes every file in the params directory
  # that the prebuilt params library does not know, so a switch written there is gone by the next drive.
  params_dir = os.path.dirname(os.path.normpath(params.get_param_path(key)))
  return os.path.join(os.path.dirname(params_dir), TOGGLE_DIR, key)


def read_enabled(params, key: str = PARAM) -> bool:
  # Release branches run the prebuilt params library, which does not know keys added to params_keys.h
  # after it was built: Params.get_bool(PARAM) raised UnknownKeyName at controlsd start, so nothing
  # sent LKAS commands and the car showed its lane-sense fault. Read a plain file instead, from TOGGLE_DIR
  # (survives clearAll; e.g. echo 0 > /data/params/wk2_toggles/CurveLaneCentering), else the params
  # directory as before; missing or unreadable means on.
  for path in (toggle_path(params, key), params.get_param_path(key)):
    try:
      with open(path) as f:
        return f.read().strip() not in ("0", "false", "False")
    except Exception:
      continue
  return True


def read_camera_offset(params) -> float:
  """CameraOffset (m, + shifts the model frame left) as modeld applies it; unreadable or out of range means none
  (modeld's CameraOffsetHelper.load_offset resets old centimetre values outside +/-0.35 m to 0, 2026.002.004)."""
  try:
    offset = float(params.get("CameraOffset"))
  except Exception:
    return 0.0
  return offset if math.isfinite(offset) and abs(offset) <= 0.35 + 1e-6 else 0.0


class CurveCentering:
  def __init__(self, enabled: bool = True, camera_offset: float = 0.0):
    self.enabled = enabled
    self.camera_offset = float(camera_offset)
    self.adaptive_shift = 0.0  # modeld's learned shift on top of CameraOffset (pure frame shift, no preference)
    self.lat_accel = 0.0     # filtered outward correction, signed like curvature * v^2
    self.target = 0.0
    self.inside = 0.0        # last measured inside offset of the plan (m, model frame), for logging/tests
    self.direction = 0.0     # curve direction of the last target, + = right
    self.gate = 1.0          # 1 = full correction, faded while the driver steers against it
    self.alpha = DT_CTRL / (TAU + DT_CTRL)
    self.yield_alpha = DT_CTRL / (YIELD_TAU + DT_CTRL)
    self.car_inside = 0.0    # inside offset of the car itself (m, model frame), from the last valid model
    self.driver_direction = 0.0  # curve whose line the driver set (+ = right), 0 = none
    self.driver_line = 0.0   # extra allowance in that curve (m, CameraOffset frame)
    self.driver_pressing = False
    self.driver_conflict = False  # openpilot's torque worked against the driver during this press
    self.press_line = 0.0
    self.curve_end_frames = 0
    self.snap_back = False

  def reset(self):
    self.lat_accel = 0.0
    self.target = 0.0
    self.direction = 0.0
    self.gate = 1.0
    self.snap_back = False
    self._clear_driver_line()

  def _clear_driver_line(self):
    self.driver_direction = 0.0
    self.driver_line = 0.0
    self.driver_pressing = False
    self.driver_conflict = False
    self.curve_end_frames = 0

  def _driver_opposes(self, CS) -> bool:
    # steeringTorque has the opposite sign of curvature: the driver steers right (+ curvature) with - torque
    if not CS.steeringPressed:
      return False
    torque = CS.steeringTorque
    return torque * self.lat_accel > 0. or torque * self.target > 0. or torque * self.direction < 0.

  def set_camera_offset(self, camera_offset: float):
    self.camera_offset = float(camera_offset)

  def set_adaptive_shift(self, shift: float):
    self.adaptive_shift = float(shift)

  def _target(self, model, CS) -> float:
    v = CS.vEgo
    self.direction = 0.0
    if v < MIN_SPEED or CS.leftBlinker or CS.rightBlinker or model.meta.laneChangeState != LaneChangeState.off:
      return 0.0

    probs = model.laneLineProbs
    if len(probs) < 4 or len(model.laneLines) < 4 or not all(MIN_LANE_PROB <= p <= 1. for p in (probs[1], probs[2])):
      return 0.0
    left, right = model.laneLines[1], model.laneLines[2]
    if min(len(left.x), len(left.y), len(right.x), len(right.y), len(model.position.x), len(model.position.y)) < 2:
      return 0.0
    width = right.y[0] - left.y[0]
    if not LANE_WIDTH[0] < width < LANE_WIDTH[1]:
      return 0.0

    model_lat_accel = model.action.desiredCurvature * v ** 2
    if not math.isfinite(model_lat_accel):
      return 0.0
    curve = np.interp(abs(model_lat_accel), CURVE_BP, [0., 1.])
    if curve <= 0.:
      return 0.0
    direction = 1. if model_lat_accel > 0 else -1.  # + = right, as curvature and model y

    # lane-centre offset of the planned path at the lookahead point (+ = right of centre)
    px = np.interp(LOOKAHEAD_T, ModelConstants.T_IDXS, model.position.x)
    py = np.interp(LOOKAHEAD_T, ModelConstants.T_IDXS, model.position.y)
    centre = (np.interp(px, left.x, left.y) + np.interp(px, right.x, right.y)) / 2.
    # A single NaN entering the low-pass filter would persist on every later frame.
    if not all(map(math.isfinite, (px, py, centre))):
      return 0.0
    self.direction = direction
    plan_inside = (py - centre) * direction
    # Only correct once the car is inside too. On curve entry the plan point is already inside while the
    # car is still centred, and correcting it delayed turn-in: routes 51-5b (1df7448) fell short of the
    # model's lateral accel by 0.23 m/s^2 on entry vs 0.15 without centering (43-4d).
    now_inside = -(left.y[0] + right.y[0]) / 2. * direction
    self.car_inside = float(now_inside)
    self.inside = float(min(plan_inside, now_inside))

    bsm_inside = CS.rightBlindspot if direction > 0 else CS.leftBlindspot
    bsm_outside = CS.leftBlindspot if direction > 0 else CS.rightBlindspot
    if bsm_outside:
      # never push toward a car alongside on the outside (cars on both sides: leave the model's line):
      # routes 51-5b pushed outward 52% of that time (mean 0.07 m/s^2), against the model keeping its
      # distance from that car
      return 0.0
    # The allowance is set in the CameraOffset frame, so CameraOffset moves the straight-road line only (header).
    # modeld's learned shift (sunnypilot/modeld_v2/camera_offset_helper.py) only moves the frame: convert it back.
    # The margin to a car alongside stays in the road frame.
    deadband = DEADBAND + direction * self.adaptive_shift
    if self.driver_direction == direction:
      deadband += self.driver_line
    bsm_margin = BSM_MARGIN - direction * (self.camera_offset + self.adaptive_shift)
    err = self.inside + bsm_margin if bsm_inside else self.inside - deadband
    if err <= 0.:
      return 0.0
    outward = min(GAIN * err * curve, MAX_LAT_ACCEL, MAX_FRACTION * abs(model_lat_accel))
    return -direction * outward

  def update(self, lat_active: bool, model, model_updated: bool, CS, op_torque: float = 0.) -> float:
    """Returns the curvature (1/m) to add to the model's desired curvature.
    op_torque: last torque sent to the car (carOutput, -1..1, + = left as steeringTorque)."""
    if not self.enabled or not lat_active or not math.isfinite(CS.vEgo):
      self.reset()
      return 0.0
    if model_updated:
      try:
        self.target = self._target(model, CS)
      except Exception:
        # an aid on top of the model's curvature must never take controlsd down
        cloudlog.exception("curve centering failed")
        self.target = 0.0
    if self.snap_back and model_updated:
      self.snap_back = False
      if self.target * self.lat_accel >= 0. and abs(self.target) > abs(self.lat_accel):
        self.lat_accel = self.target
    self.lat_accel += self.alpha * (self.target - self.lat_accel)
    if self.driver_direction and CS.steeringPressed and CS.steeringTorque * self.driver_direction > 0.:
      # the driver steering out of that curve: their latest input wins, the line is gone (real-controller
      # replay: keeping it raised the torque against later outward presses on 19 of 40 events), and the
      # correction comes back with the next model frame instead of over TAU, as it already was without the line
      self.snap_back = self.driver_line > 0.
      self._clear_driver_line()
    if self._driver_opposes(CS):
      self.gate -= self.yield_alpha * self.gate
      if self.direction:
        if self.driver_direction != self.direction:
          self.driver_line = 0.0
        self.driver_direction = self.direction
        if not self.driver_pressing:
          self.driver_conflict = False
        self.driver_pressing = True
        if abs(op_torque) > DRIVER_LINE_MIN_TORQUE and op_torque * CS.steeringTorque < 0.:
          self.driver_conflict = True
        self.curve_end_frames = 0
        # the car's inside offset while the driver holds it, in the CameraOffset frame
        self.press_line = self.car_inside - DEADBAND - self.direction * self.adaptive_shift
    else:
      if self.driver_pressing and self.driver_conflict:
        # released after steering against openpilot: the last position the driver held in this curve is their line
        self.driver_line = float(np.clip(max(self.driver_line, self.press_line), 0., DRIVER_LINE_MAX))
      self.driver_pressing = False
      if self.driver_direction:
        self.curve_end_frames = self.curve_end_frames + 1 if self.direction != self.driver_direction else 0
        if self.curve_end_frames >= round(CURVE_END_S / DT_CTRL):
          self._clear_driver_line()
      self.gate = min(1.0, self.gate + DT_CTRL / YIELD_RAMP)
    return self.gate * self.lat_accel / max(CS.vEgo, MIN_SPEED) ** 2
