import math
from collections import deque

import numpy as np

from cereal import log
from openpilot.common.realtime import DT_CTRL
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.modeld.constants import ModelConstants

LaneChangeState = log.LaneChangeState

# Straights (WK2). The driving model hardly steers back to the lane centre: 15250 s of hands-off straights, 15 routes: it
# asks for 0.16 m/s^2 per metre off the centre, the same at 0.05 and at 0.4 m, and the steering's friction (about 50 of 261
# torque units) lets only part of a request that small through. Excursions past 0.15 m (17% of that time on dd-e6) are
# the car really moving, mostly for 1-3 s, so the learned image shift (AdaptiveOffset, seconds) cannot catch them.
# This adds a small position and sideways-speed feedback to the requested curvature. CurveCentering takes over in curves.
#
# Closed-loop replay with the real controller, the CAN limits and a friction plant fitted to the logs
# (tools/WK2_STEERING.md E.19): time past 0.15 m -19..-20% on design and holdout routes, sideways movement at 0.08-0.5 Hz
# +1..+2%, curves and torque against the driver unchanged. Higher gains centre better but the friction turns them into a
# weave: KP 0.3 / KD 1.0 halved the time past 0.15 m with twice the sideways acceleration.
KP = 0.10                # (m/s^2)/m
KD = 0.34                # (m/s^2)/(m/s)
DEADBAND = 0.015         # m/s^2 of KP * offset + KD * speed left alone: 0.15 m at rest, less while drifting away
MAX_LAT_ACCEL = 0.05     # m/s^2
SLEW = 0.02              # m/s^2 per model frame
MIN_SPEED = 12.          # m/s
FADE_BP = [0.25, 0.6]    # m/s^2 |model lateral accel|: 1 -> 0, as curve centering fades in
MIN_LANE_PROB = 0.7
LANE_WIDTH = (2.5, 4.3)  # m
JUMP = 0.5               # m between model frames: another pair of lines, start over
PRESS_HOLD = 10.         # s after a press: nothing against its direction, as AdaptiveOffset
PARAM = "StraightCentering"

# Observer: lane offset and sideways speed from the lines at the car, their heading and the measured lateral accel.
# Steady Kalman gains at 20 m/s for noise of 0.08 m, 0.006 rad and 0.1 m/s^2.
GAIN_Y = (0.0632, 0.0246)   # offset per offset / speed innovation
GAIN_V = (0.0552, 0.0700)   # speed per offset / speed innovation
LATENCY = 0.1            # s, camera to here
DT_MODEL = 0.05          # s
LINE_IDXS = (0, 4, 6, 8, 10)  # 0-19 m, the points the replay was fitted on
_X = np.array([ModelConstants.X_IDXS[i] for i in LINE_IDXS])
LINE_FIT = np.linalg.pinv(np.column_stack([np.ones(len(_X)), _X, _X ** 2 / 2.]))  # -> offset, slope, curvature


class StraightCentering:
  def __init__(self, enabled: bool = True):
    self.enabled = enabled
    self.shift = 0.0         # modeld's shift in the image (m, + = left) ...
    self.edge = 0.0          # ... and the part of it that is a target: away from a near right road edge
    self.accels: deque[float] = deque(maxlen=round(LATENCY / DT_CTRL) + 1)
    self.press_dir = 0       # + = left, as steeringTorque
    self.press_age = math.inf
    self.lat_accel = 0.0     # correction, signed like curvature * v^2 (+ = right)
    self._clear()

  def _clear(self):
    self.last_offset = None
    self.y = self.vy = 0.0          # m and m/s right of the target, at the last picture ...
    self.y_now = self.vy_now = 0.0  # ... and now

  def reset(self):
    self._clear()
    self.accels.clear()
    self.lat_accel = 0.0

  def set_shift(self, shift: float, edge: float = 0.0):
    self.shift, self.edge = float(shift), float(edge)

  def _observe(self, model, v: float) -> bool:
    probs, lines = model.laneLineProbs, model.laneLines
    if len(probs) < 4 or len(lines) < 4 or not all(MIN_LANE_PROB <= p <= 1. for p in (probs[1], probs[2])):
      return False
    left, right = lines[1].y, lines[2].y
    if min(len(left), len(right)) <= LINE_IDXS[-1] or not LANE_WIDTH[0] < right[0] - left[0] < LANE_WIDTH[1]:
      return False
    centre = np.array([(left[i] + right[i]) / 2. for i in LINE_IDXS])
    offset = -float(centre[0]) - self.shift + self.edge
    _, slope, road = (float(c) for c in LINE_FIT @ centre)
    if not all(map(math.isfinite, (offset, slope, road))):
      return False
    speed = -slope * v
    road_accel = road * v ** 2
    if self.last_offset is None or abs(offset - self.last_offset) > JUMP:
      self.y, self.vy = offset, speed
    else:
      y = self.y + DT_MODEL * self.vy
      vy = self.vy + DT_MODEL * float(np.clip(self.accels[0] - road_accel, -1., 1.))
      self.y = y + GAIN_Y[0] * (offset - y) + GAIN_Y[1] * (speed - vy)
      self.vy = vy + GAIN_V[0] * (offset - y) + GAIN_V[1] * (speed - vy)
    self.last_offset = offset
    # where the car is now, LATENCY after the picture
    self.y_now = self.y + LATENCY * self.vy
    self.vy_now = self.vy + float(np.clip(sum(self.accels) * DT_CTRL - road_accel * LATENCY, -0.15, 0.15))
    return True

  def _target(self, model, CS) -> float:
    v = CS.vEgo
    if (v < MIN_SPEED or CS.leftBlinker or CS.rightBlinker or model.meta.laneChangeState != LaneChangeState.off
        or not self._observe(model, v)):
      self._clear()
      return 0.0
    if CS.steeringPressed:
      return 0.0
    fade = float(np.interp(abs(model.action.desiredCurvature) * v ** 2, FADE_BP, [1., 0.]))
    error = KP * self.y_now + KD * self.vy_now
    target = -math.copysign(min(max(abs(error) - DEADBAND, 0.), MAX_LAT_ACCEL), error) * fade
    if (target > 0. and CS.rightBlindspot) or (target < 0. and CS.leftBlindspot):
      return 0.0  # not toward a car alongside
    if self.press_age < PRESS_HOLD and target * self.press_dir > 0.:
      return 0.0  # not against the side the driver just steered to
    return target if math.isfinite(target) else 0.0

  def update(self, lat_active: bool, model, model_updated: bool, CS, curvature: float) -> float:
    """Returns the curvature (1/m) to add to the model's. curvature: measured, + = right."""
    if not self.enabled:
      return 0.0
    v = CS.vEgo
    if not math.isfinite(v) or not math.isfinite(curvature):
      self.reset()
      return 0.0
    self.press_age += DT_CTRL
    if CS.steeringPressed and not (CS.leftBlinker or CS.rightBlinker) and CS.steeringTorque != 0.:
      self.press_dir = 1 if CS.steeringTorque > 0. else -1
      self.press_age = 0.
    if not lat_active:
      self.reset()
      return 0.0
    self.accels.append(curvature * v ** 2)
    if model_updated:
      try:
        target = self._target(model, CS)
      except Exception:
        # an aid on top of the model's curvature must never take controlsd down
        cloudlog.exception("straight centering failed")
        self._clear()
        target = 0.0
      self.lat_accel += float(np.clip(target - self.lat_accel, -SLEW, SLEW))
    return self.lat_accel / max(v, MIN_SPEED) ** 2
