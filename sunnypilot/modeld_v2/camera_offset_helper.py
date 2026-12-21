"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import json
import math
import os
from concurrent.futures import ThreadPoolExecutor

import numpy as np

from cereal import log
from openpilot.common.swaglog import cloudlog
from openpilot.common.utils import atomic_write
from openpilot.common.transformations.camera import DEVICE_CAMERAS

MAX_CAMERA_OFFSET = 0.35  # m, the settings' range

# Adaptive offset (WK2 fork). The model keeps a line of its own relative to the lane lines it sees, and on open-road
# straights that line is the lane centre (WK2 drivelog a2-b3, hands off: car 0.04 m left to 0.03 m right of the
# model-frame centre). In some tunnels it keeps the car to the right every time: 0.25-0.29 m right with 1.28-1.30 m to
# the right line on the same northbound tunnel in a4 and a8 (two builds), 0.21 m / 1.19 m in another (b3).
# CameraOffset shears the camera image, so the model plans that whole scene, its own line included, shifted; adding a
# learned part to CameraOffset therefore moves the plan itself, instead of a controls-side correction the model steers
# back against (replay of that: 0.25 -> 0.22 m in the a4 tunnel).
# The lane lines the model outputs are in the shifted frame: the car's model-frame offset stays at the model's own bias
# whatever shift is applied. The road-frame offset from the line CameraOffset asks for is that minus the learned shift
# actually in the image (applied), and that is what is learned: integrated while it stays outside the deadband, until
# it is back near zero (hysteresis), so the car ends on the CameraOffset line instead of a deadband short of it, and
# it does not matter how much of the shift the model carries into its plan.
# Learned only on straights with lateral active, hands off and clean lane lines; the learned value is held through
# curves, blinkers and lane line dropouts and dropped after a lane change or with lateral off. In curves the applied
# shift fades out (CURVE_FADE_BP, curve centering's range): curves drive exactly as before (curve centering places the
# car there and only ever pushes outward, so a held straight-line shift would leave the car outside on one hand of
# curve), and the shift comes back after the curve without relearning. Replay of 47aaed7/f829f23 (time > 0.15 m off the
# CameraOffset line): tunnels 36 -> 8% / 16 -> 11%, open roads 25 -> 16% / 17 -> 13%, curves +1-3 points (d2ed7f5:
# tunnels 17 -> 18%, open roads 18 -> 14%).
# Curve centering gets the shift actually applied (ADAPT_SHM_PATH). Never grows toward a car alongside (BSM) and
# backs off from it.
ADAPT_TAU = 2.0           # s, filter of the road-frame offset
ADAPT_DEADBAND = 0.10     # m: learning starts beyond this ...
ADAPT_RELEASE = 0.03      # m: ... and stops once back within this
ADAPT_TI = 2.0            # s, integral time, on the error predicted once the shift already applied has played out
ADAPT_CAR_TAU = 2.5       # s, the car following a shift of the plan (predictor; CameraOffsetHelper's ~2.4 s is in applied);
                          # on the slow side: a faster car undershoots a little, a slower one than assumed would overshoot
ADAPT_MAX = 0.28          # m, most the learned part may add (tunnels: 0.25-0.29 m; with CameraOffset 0.07 exactly the 0.35
                          # total). b5 37.37N tunnel: 0.25 held for the whole tunnel; replay 0.28: car 0.07 -> 0.04 m right
ADAPT_DECAY_TAU = 3.0     # s, back to zero after a lane change or with lateral off
ADAPT_BSM_TAU = 1.0       # s, backing off a shift toward a car alongside
ADAPT_MIN_SPEED = 12.     # m/s
ADAPT_MAX_LAT_ACCEL = 0.25  # m/s^2 |model lateral accel|: straights only (curve centering's range starts here)
CURVE_FADE_BP = [0.25, 0.6]  # m/s^2 |model lateral accel|: applied shift 1 -> 0, as curve centering fades in
ADAPT_MIN_LANE_PROB = 0.7
ADAPT_LANE_WIDTH = (2.5, 4.3)  # m. Learned down to 2.5 m (was 2.7): in narrow lanes the model keeps the car 0.1-0.2 m
                               # right as well, and a value held from a wide stretch (gated) fit them badly. Replay of all
                               # builds, lanes < 2.9 m, time < 0.20 m to a line: tunnels 13.8 -> 11.5%, open roads 16.5 ->
                               # 16.0% (2d37b43: 14.7 -> 10.7% / 17.0 -> 16.2%), curves unchanged. Clamping the applied shift
                               # by lane width instead made narrow lanes worse (the held shift was cancelling the model's bias)
ADAPT_JUMP = 0.5          # m change of the raw offset between model frames: lane lines re-associated, start over
ADAPT_PARAM = "AdaptiveCameraOffset"
ADAPT_SHM_PATH = "/dev/shm/wk2_adaptive_camera_offset"  # applied learned shift (m), for controlsd's curve centering
DT_MODEL = 0.05           # s


def read_adaptive_enabled(params) -> bool:
  """wk2_toggles file like the other WK2 switches (the prebuilt params library does not know new keys); missing = on.
  modeld re-reads it every 60 frames together with CameraOffset."""
  try:
    params_dir = os.path.dirname(os.path.normpath(params.get_param_path(ADAPT_PARAM)))
    with open(os.path.join(os.path.dirname(params_dir), "wk2_toggles", ADAPT_PARAM)) as f:
      return f.read().strip() not in ("0", "false", "False")
  except Exception:
    return True


def write_adaptive_shift(shift: float, path: str = ADAPT_SHM_PATH) -> bool:
  try:
    tmp = path + ".tmp"
    with open(tmp, "w") as f:
      f.write(f"{shift:.4f}")
    os.replace(tmp, path)
    return True
  except Exception:
    return False


def read_adaptive_shift(path: str = ADAPT_SHM_PATH) -> float:
  """Learned shift modeld applies on top of CameraOffset (m, + = left); missing/unreadable/out of range = 0."""
  try:
    with open(path) as f:
      shift = float(f.read().strip())
  except Exception:
    return 0.0
  return shift if np.isfinite(shift) and abs(shift) <= ADAPT_MAX + 1e-6 else 0.0


STATE_PATH = "/data/wk2_adaptive_camera_offset.json"
SETTLE_ERROR = 0.05  # m, small residual after the predictor has stopped integrating
SETTLE_FRAMES = round(1. / DT_MODEL)


def adaptive_state_path(fingerprint: str, demo: bool) -> str | None:
  from openpilot.system.hardware import PC
  if PC or demo or fingerprint != "JEEP_GRAND_CHEROKEE_2019" or "REPLAY" in os.environ or "SIMULATION" in os.environ:
    return None
  return STATE_PATH


def save_offset(path: str, base: float, shift: float) -> bool:
  try:
    with atomic_write(path, overwrite=True) as f:
      json.dump({"version": 1, "base": base, "shift": shift}, f, allow_nan=False)
      f.flush()
      os.fsync(f.fileno())
    return True
  except (OSError, ValueError):
    cloudlog.exception("Could not save WK2 camera offset")
    return False


class OffsetMemory:
  """Keep a settled adaptive shift separate from the user's CameraOffset."""
  def __init__(self, path: str, base: float):
    self.path = path
    self.base = base
    self.saved = None
    self.pending = None
    self.stable = 0
    self.writer = ThreadPoolExecutor(max_workers=1)
    self.write = None
    try:
      with open(path) as f:
        state = json.load(f)
      shift = state["shift"]
      if (state["version"] == 1 and state["base"] == base and type(shift) in (float, int)
          and abs(shift) <= ADAPT_MAX and abs(base + shift) <= MAX_CAMERA_OFFSET + 1e-6):
        self.saved = shift
        self.pending = shift if shift else None
    except (OSError, ValueError, TypeError, KeyError, OverflowError):
      pass

  def interrupt(self):
    self.stable = 0

  def restore(self, raw: float) -> float | None:
    if self.pending is None:
      return None
    shift, self.pending = self.pending, None
    # Start on the first usable frame. A large disagreement (e.g. a tunnel
    # correction on an open road) calls for a fresh estimate instead.
    if abs(raw - shift) > ADAPT_DEADBAND and (raw * shift <= 0 or abs(raw) < abs(shift)):
      return None
    return shift

  def observe(self, shift: float, settled: bool):
    self.stable = self.stable + 1 if settled else 0
    if self.write is not None and self.write.done():
      if not self.write.result():
        self.saved = None  # retry after another stable window
      self.write = None
    if self.stable < SETTLE_FRAMES or self.write is not None:
      return
    self.stable = 0
    if self.saved is not None and abs(self.saved - shift) < 0.005:
      return
    # Flash writes and fsync must not block the model loop.
    self.write = self.writer.submit(save_offset, self.path, self.base, shift)
    self.saved = shift


class AdaptiveOffset:
  def __init__(self, enabled: bool = True, state_path: str | None = None, camera_offset: float = 0.):
    self.enabled = enabled
    self.bias = 0.0       # filtered road-frame offset right of the CameraOffset line (m)
    self.offset = 0.0     # learned CameraOffset addition (m, + = shift left, as CameraOffset)
    self.learning = False
    self.last_raw = None
    self.seen1 = 0.0      # applied shift through the car's response ...
    self.seen = 0.0       # ... and the bias filter: the part of the shift the bias already shows
    self.car_alpha = DT_MODEL / (ADAPT_CAR_TAU + DT_MODEL)
    self.alpha = DT_MODEL / (ADAPT_TAU + DT_MODEL)
    self.decay = DT_MODEL / (ADAPT_DECAY_TAU + DT_MODEL)
    self.bsm_decay = DT_MODEL / (ADAPT_BSM_TAU + DT_MODEL)
    self.log_count = 0
    self.written = None
    self.camera_offset = camera_offset
    self.memory = OffsetMemory(state_path, camera_offset) if state_path else None

  def set_base(self, base: float):
    if base != self.camera_offset:
      self.camera_offset = base
      self.reset()
      self.offset = self.seen = self.seen1 = 0.
      if self.memory:
        self.memory.interrupt()
        self.memory.base = base
        self.memory.saved = self.memory.pending = None

  def publish(self, applied: float) -> None:
    """Share the shift actually in the image with controlsd's curve centering (only when it changed)."""
    if (self.written is None or abs(applied - self.written) > 0.002) and write_adaptive_shift(applied):
      self.written = applied

  def reset(self):
    self.bias = 0.0
    self.learning = False
    self.last_raw = None

  def _measure(self, model, CS):
    if CS.vEgo < ADAPT_MIN_SPEED or CS.leftBlinker or CS.rightBlinker or CS.steeringPressed:
      return None
    probs = model.laneLineProbs
    if len(probs) < 4 or len(model.laneLines) < 4 or min(probs[1], probs[2]) < ADAPT_MIN_LANE_PROB:
      return None
    left, right = model.laneLines[1], model.laneLines[2]
    if min(len(left.y), len(right.y)) < 1:
      return None
    if not all(map(math.isfinite, (CS.vEgo, probs[1], probs[2], left.y[0], right.y[0], model.action.desiredCurvature))):
      return None
    if not ADAPT_LANE_WIDTH[0] < right.y[0] - left.y[0] < ADAPT_LANE_WIDTH[1]:
      return None
    if abs(model.action.desiredCurvature) * CS.vEgo ** 2 > ADAPT_MAX_LAT_ACCEL:
      return None
    return -(left.y[0] + right.y[0]) / 2.

  def update(self, model, CS, lat_active: bool, applied: float = 0.0, valid: bool = True) -> float:
    """Call once per model output. applied: the learned shift actually in the image the model just saw
    (CameraOffsetHelper.actual_camera_offset - camera_offset). Returns the shift to add to CameraOffset now (m, + = left):
    the learned value, faded out in curves."""
    if not self.enabled:
      if self.memory:
        self.memory.interrupt()
      self.reset()
      self.offset = 0.0
      return 0.0
    try:
      lane_change = model.meta.laneChangeState != log.LaneChangeState.off
      gated = False
      if self.memory and (not valid or not lat_active or lane_change or CS.leftBlindspot or CS.rightBlindspot):
        self.memory.interrupt()
      if not lat_active or lane_change:
        # another lane, or the driver steering: back to the plain CameraOffset
        self.reset()
        self.offset -= self.decay * self.offset
      else:
        raw = self._measure(model, CS) if valid or self.memory is None else None
        if self.memory and self.memory.pending is not None and (CS.leftBlindspot or CS.rightBlindspot):
          raw = None  # do not build an old-road bias while waiting for a clear lane
        if raw is None:
          if self.memory:
            self.memory.interrupt()
          self.last_raw = None  # curves, blinkers, lane line dropouts: hold what was learned
          self.learning = False  # and start over from the deadband afterwards
          gated = True
        else:
          if self.last_raw is not None and abs(raw - self.last_raw) > ADAPT_JUMP:
            if self.memory:
              self.memory.interrupt()
            self.bias = 0.0  # lane lines re-associated: the filtered value belongs to another pair
            self.learning = False
          remember = self.memory is not None and not CS.leftBlindspot and not CS.rightBlindspot
          restored = self.memory.restore(raw) if remember else None
          if restored is not None:
            self.offset = restored
            self.bias = restored  # initialize the predictor consistently with the restored target
            self.learning = False
          self.last_raw = raw
          self.bias += self.alpha * ((raw - applied) - self.bias)
          # error left once the learned shift has been applied and the car has followed it (Smith predictor):
          # without it the ~6 s of lag in the loop overshoots
          predicted = self.bias - (self.offset - self.seen)
          if abs(self.bias) > ADAPT_DEADBAND:
            self.learning = True
          elif abs(predicted) < ADAPT_RELEASE:
            self.learning = False
          if self.learning and restored is None:
            # car right (+) of the CameraOffset line -> shift left (+)
            step = predicted * DT_MODEL / ADAPT_TI
            if (step > 0. and CS.leftBlindspot) or (step < 0. and CS.rightBlindspot):
              step = 0.0
            lo = max(-ADAPT_MAX, -MAX_CAMERA_OFFSET - self.camera_offset)
            hi = min(ADAPT_MAX, MAX_CAMERA_OFFSET - self.camera_offset)
            self.offset = float(np.clip(self.offset + step, min(lo, 0.), max(hi, 0.)))
          if remember:
            settled = (not self.learning and abs(self.bias) <= SETTLE_ERROR and abs(self.offset - applied) < 0.01
                       and abs(raw - applied) <= ADAPT_DEADBAND)
            self.memory.observe(self.offset, settled)
      if (self.offset > 0. and CS.leftBlindspot) or (self.offset < 0. and CS.rightBlindspot):
        self.offset -= self.bsm_decay * self.offset  # a car alongside on the side of the shift
      seen_before = self.seen
      self.seen1 += self.car_alpha * (applied - self.seen1)
      self.seen += self.alpha * (self.seen1 - self.seen)
      if gated:
        # nothing measured: the error the bias would show moves with what the car follows of the shift (it fades
        # out in curves), so the prediction stays right at the exit instead of unlearning part of the shift
        self.bias -= self.seen - seen_before
    except Exception:
      if self.memory:
        self.memory.interrupt()
      cloudlog.exception("adaptive camera offset failed")
    try:
      curve_fade = float(np.interp(abs(model.action.desiredCurvature) * CS.vEgo ** 2, CURVE_FADE_BP, [1., 0.]))
    except Exception:
      curve_fade = 1.0
    self.log_count += 1
    if self.log_count >= 100 and abs(self.offset) > 0.01:  # every 5 s while in use, for drive logs
      self.log_count = 0
      cloudlog.event("adaptive_camera_offset", offset=round(self.offset, 3), applied=round(applied, 3), bias=round(self.bias, 3))
    return self.offset * curve_fade


class CameraOffsetHelper:
  def __init__(self):
    self.camera_offset = 0.0
    self.adaptive_offset = 0.0  # AdaptiveOffset's learned part, on top of the CameraOffset param
    self.actual_camera_offset = 0.0
    self.actual_base_offset = 0.0  # the CameraOffset part of actual_camera_offset, same smoothing

  def applied_adaptive(self) -> float:
    """The learned shift actually in the image now (the smoothed total minus the smoothed CameraOffset part)."""
    return self.actual_camera_offset - self.actual_base_offset

  @staticmethod
  def apply_camera_offset(model_transform, intrinsics, height, offset_param):
    cy = intrinsics[1, 2]
    shear = np.eye(3, dtype=np.float32)
    shear[0, 1] = offset_param / height
    shear[0, 2] = -offset_param / height * cy
    model_transform = (shear @ model_transform).astype(np.float32)
    return model_transform

  def set_offset(self, offset):
    self.camera_offset = offset

  def load_offset(self, params):
    offset = params.get("CameraOffset")
    if offset is None or not np.isfinite(offset) or abs(offset) > MAX_CAMERA_OFFSET + 1e-6:  # older sunnypilot stored whole centimeters
      offset = 0.0
      params.put("CameraOffset", offset)
    self.set_offset(offset)

  def update(self, model_transform_main, model_transform_extra, sm, main_wide_camera):
    target = float(np.clip(self.camera_offset + self.adaptive_offset, -MAX_CAMERA_OFFSET, MAX_CAMERA_OFFSET))
    self.actual_camera_offset = (0.9 * self.actual_camera_offset) + (0.1 * target)
    base = float(np.clip(self.camera_offset, -MAX_CAMERA_OFFSET, MAX_CAMERA_OFFSET))
    self.actual_base_offset = (0.9 * self.actual_base_offset) + (0.1 * base)
    dc = DEVICE_CAMERAS[(str(sm['deviceState'].deviceType), str(sm['roadCameraState'].sensor))]
    height = sm["liveCalibration"].height[0] if sm['liveCalibration'].height else 1.22

    intrinsics_main = dc.ecam.intrinsics if main_wide_camera else dc.fcam.intrinsics
    model_transform_main = self.apply_camera_offset(model_transform_main, intrinsics_main, height, self.actual_camera_offset)

    intrinsics_extra = dc.ecam.intrinsics
    model_transform_extra = self.apply_camera_offset(model_transform_extra, intrinsics_extra, height, self.actual_camera_offset)
    return model_transform_main, model_transform_extra
