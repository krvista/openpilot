"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import json
import math
import os
import tempfile
from collections import deque
from concurrent.futures import ThreadPoolExecutor

import numpy as np

from cereal import log
from openpilot.common.swaglog import cloudlog
from openpilot.common.wk2_trace import SteeringTrace
from openpilot.common.transformations.camera import DEVICE_CAMERAS
from openpilot.common.transformations.model import get_warp_matrix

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
ADAPT_PAST_DEADBAND = 0.05  # m: starts already here when the shift itself put the car past the line (a tunnel ending with
                          # the shift held: d3, 0.28 m applied, 0.15 m past for 10 s)
ADAPT_PRESS_HOLD = 10.    # s after a press: no learning against it. Beside a near guardrail or bank the driver holds the
                          # car left; between presses that was learned as a bias and pushed back (d2, d4: 0.14-0.21 m)
ADAPT_PRESS_TAU = 1.0     # s, letting go of a shift while the driver presses against it (d9: a tunnel's 0.23 m to the right
                          # held after its exit, pressed against for 12 s while every press only stopped the unlearning)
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
# Near right road edge (guardrail, bank, wall): keep a little left, as the driver does. Below 65 km/h on straights with
# the edge 0.5-1.2 m beyond the right line the driver's own line is 0.12-0.24 m left of the centre in six of seven routes
# (c0 cc d0 d2 d6 d9; c8 0.00), 0.04 m with the edge far; openpilot's 0.02 m. The smallest of those is used. No driver's
# line is known above 18 m/s (openpilot steers there). It is a target, not an error: the learned shift does not see it.
EDGE_SHIFT = 0.12         # m, + = left
EDGE_GAP_BP = [1.0, 1.4]  # m from the right lane line to the road edge: full shift -> none
EDGE_SPEED_BP = [18., 21.]  # m/s: full shift -> none
EDGE_LEFT_GAP = 1.2       # m from the left lane line to the left road edge: none when that is near as well
EDGE_LEFT_MARGIN = 0.40   # m between the car's side and the left lane line: the shift aims no closer and lets go (BSM's
                          # rate) while the car is. 0.30 on the aim alone: below 0.30 m in 16 of 51 places, now 13,
                          # 10 without the shift
EDGE_HALF_WIDTH = 0.97    # m, half the car
EDGE_MAX_STD = 0.5        # m, model's own uncertainty of the right road edge
EDGE_TAU = 2.0            # s
APPLY_TAU = 2.4           # s, CameraOffsetHelper's filter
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


def write_adaptive_shift(shift: float, path: str = ADAPT_SHM_PATH, edge: float = 0.0) -> bool:
  try:
    tmp = path + ".tmp"
    with open(tmp, "w") as f:
      f.write(f"{shift:.4f} {edge:.4f}")
    os.replace(tmp, path)
    return True
  except Exception:
    return False


def read_adaptive_shifts(path: str = ADAPT_SHM_PATH) -> tuple[float, float]:
  """(shift modeld applies on top of CameraOffset, the part of it that is the road edge target), m, + = left;
  missing/unreadable/out of range = 0."""
  try:
    with open(path) as f:
      shift, edge = (float(x) for x in f.read().split())
  except Exception:
    return 0.0, 0.0
  if not (math.isfinite(shift) and abs(shift) <= ADAPT_MAX + 1e-6):
    return 0.0, 0.0
  return shift, edge if 0. <= edge <= EDGE_SHIFT + 1e-6 else 0.0


def read_adaptive_shift(path: str = ADAPT_SHM_PATH) -> float:
  return read_adaptive_shifts(path)[0]


STATE_PATH = "/data/wk2_adaptive_camera_offset.json"
STATE_VERSION = 2    # 1: learned with the shear centred on the image centre instead of the horizon, not comparable
SETTLE_ERROR = 0.05  # m, small residual after the predictor has stopped integrating
SETTLE_FRAMES = round(1. / DT_MODEL)
MEMORY_MAX_TORQUE = 40.  # WK2 column units, same driver-input exclusion as torqued
MAX_STATE_BYTES = 512


def adaptive_state_path(fingerprint: str, demo: bool) -> str | None:
  from openpilot.system.hardware import PC
  if PC or demo or fingerprint != "JEEP_GRAND_CHEROKEE_2019" or "REPLAY" in os.environ or "SIMULATION" in os.environ:
    return None
  return STATE_PATH


def save_offset(path: str, base: float, shift: float) -> bool:
  try:
    # Keep the last good file if the flash fills up. Remove the staging file
    # even if flush/fsync fails, before the next attempt.
    with tempfile.TemporaryDirectory(dir=os.path.dirname(path)) as directory:
      tmp = os.path.join(directory, "offset.json")
      with open(tmp, "w") as f:
        json.dump({"version": STATE_VERSION, "base": base, "shift": shift}, f, allow_nan=False)
        f.flush()
        os.fsync(f.fileno())
      os.replace(tmp, path)
    # Flush the directory entry as well as the data before reporting success.
    parent = os.open(os.path.dirname(path) or ".", os.O_RDONLY | os.O_DIRECTORY)
    try:
      os.fsync(parent)
    finally:
      os.close(parent)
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
    self.confirming: list[float] | None = None
    self.restore_status = "none"
    self.errors: deque[float] = deque(maxlen=SETTLE_FRAMES)
    self.writer = ThreadPoolExecutor(max_workers=1)
    self.write = None
    self.inflight = None
    try:
      with open(path, "rb") as f:
        data = f.read(MAX_STATE_BYTES + 1)
      if len(data) > MAX_STATE_BYTES:
        return
      state = json.loads(data)
      shift = state["shift"]
      if (type(state["version"]) is int and state["version"] == STATE_VERSION
          and type(state["base"]) in (float, int) and state["base"] == base
          and type(shift) in (float, int) and abs(shift) <= ADAPT_MAX
          and abs(base + shift) <= MAX_CAMERA_OFFSET + 1e-6):
        self.saved = shift
        self.pending = shift if shift else None
        if self.pending is not None:
          self.restore_status = "pending"
    except (OSError, ValueError, TypeError, KeyError, OverflowError):
      pass

  def restore(self, raw: float) -> float | None:
    if self.confirming is not None:
      # Start immediately, then check the next second of clean observations.
      # One coincidental match must not pin a small wrong shift below the deadband.
      self.confirming.append(raw)
      if len(self.confirming) >= SETTLE_FRAMES:
        mean = sum(self.confirming) / len(self.confirming)
        self.confirming = None
        if mean * self.saved <= 0 or abs(self.saved) > abs(mean) + ADAPT_RELEASE:
          self.restore_status = "mismatch"
          return 0.
        self.restore_status = "confirmed"
      return None
    if self.pending is None:
      return None
    shift, self.pending = self.pending, None
    # A wrong-way restoration within the learning deadband can persist for
    # the entire straight. Require agreement even for a small saved shift.
    if raw * shift <= 0 or abs(raw - shift) > ADAPT_DEADBAND or abs(shift) > abs(raw) + ADAPT_RELEASE:
      self.restore_status = "rejected"
      return None
    self.restore_status = "checking"
    self.confirming = []
    return shift

  def observe(self, shift: float, settled: bool, residual: float = 0.):
    if settled and self.confirming is None and math.isfinite(residual):
      self.errors.append(abs(residual))
    else:
      self.errors.clear()
    if self.write is not None and self.write.done():
      result, self.write = self.write, None
      try:
        if result.result() and self.inflight[0] == self.base:
          self.saved = self.inflight[1]
      except Exception:
        cloudlog.exception("WK2 offset writer failed")
      self.inflight = None
    # The slow bias filter can still be near zero after a lane reassociation
    # or alternating errors. Check the same second of raw residuals without
    # adding another wait once the estimate really is stable.
    if self.write is not None or len(self.errors) < SETTLE_FRAMES or math.fsum(self.errors) > SETTLE_FRAMES * SETTLE_ERROR:
      return
    self.errors.clear()
    if self.saved is not None and abs(self.saved - shift) < 0.005:
      return
    # Flash writes and fsync must not block the model loop.
    self.write = self.writer.submit(save_offset, self.path, self.base, shift)
    self.inflight = (self.base, shift)


class AdaptiveOffset:
  def __init__(self, enabled: bool = True, state_path: str | None = None, camera_offset: float = 0.):
    self.enabled = enabled
    self.bias = 0.0       # filtered road-frame offset right of the CameraOffset line (m)
    self.offset = 0.0     # learned CameraOffset addition (m, + = shift left, as CameraOffset)
    self.learning = False
    self.last_raw = None
    self.reassociated = False
    self.press_dir = 0    # last driver press, + = left ...
    self.press_age = math.inf  # ... and the time since (s)
    self.seen1 = 0.0      # applied shift through the car's response ...
    self.seen = 0.0       # ... and the bias filter: the part of the shift the bias already shows
    self.edge = 0.0       # shift away from a near right road edge (m, + = left), on top of the learned one ...
    self.edge_close = False  # the car is nearer to the left line than EDGE_LEFT_MARGIN
    self.edge_applied = 0.0  # ... as it is in the image ...
    self.edge_seen = 0.0  # ... and as the car follows it
    self.press_decay = DT_MODEL / (ADAPT_PRESS_TAU + DT_MODEL)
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
      self.edge = self.edge_applied = self.edge_seen = 0.
      if self.memory:
        self.memory.base = base
        self.memory.saved = self.memory.pending = None
        self.memory.restore_status = "base_changed"

  def publish(self, applied: float) -> None:
    """Share the shift actually in the image with controlsd's centering (only when it changed)."""
    now = (applied, max(self.edge_applied, 0.))
    if (self.written is None or max(abs(a - b) for a, b in zip(now, self.written, strict=True)) > 0.002) and \
       write_adaptive_shift(applied, edge=now[1]):
      self.written = now

  def _interrupt_memory(self):
    if self.memory:
      self.memory.errors.clear()
      if self.memory.confirming is not None:
        # A seed backed by only a few observations must not persist through
        # a dropout, an override or a lane change. The image still fades out.
        self.memory.confirming = None
        self.memory.restore_status = "interrupted"
        self.offset = self.bias = 0.
        self.learning = False

  def reset(self):
    self._interrupt_memory()
    self.bias = 0.0
    self.learning = False
    self.last_raw = None

  def _measure(self, model, CS):
    if CS.vEgo < ADAPT_MIN_SPEED or CS.leftBlinker or CS.rightBlinker or CS.steeringPressed:
      return None
    probs = model.laneLineProbs
    if len(probs) < 4 or len(model.laneLines) < 4 or not all(ADAPT_MIN_LANE_PROB <= p <= 1. for p in (probs[1], probs[2])):
      return None
    left, right = model.laneLines[1], model.laneLines[2]
    if min(len(left.y), len(right.y)) < 1:
      return None
    if not all(map(math.isfinite, (CS.vEgo, left.y[0], right.y[0], model.action.desiredCurvature))):
      return None
    if not ADAPT_LANE_WIDTH[0] < right.y[0] - left.y[0] < ADAPT_LANE_WIDTH[1]:
      return None
    if abs(model.action.desiredCurvature) * CS.vEgo ** 2 > ADAPT_MAX_LAT_ACCEL:
      return None
    return -(left.y[0] + right.y[0]) / 2.

  def _edge_target(self, raw: float | None, applied: float, model, CS) -> float:
    """Shift asked for by a near right road edge (m, + = left). raw: _measure's result, None = nothing to go by."""
    if CS.steeringPressed and self.press_age == 0. and self.press_dir > 0 and not CS.leftBlindspot:
      return self.edge  # pressed the same way: nothing is measured, keep it for the release
    if raw is None or CS.leftBlindspot or (self.press_age < ADAPT_PRESS_HOLD and self.press_dir < 0):
      return 0.
    edges, stds = getattr(model, "roadEdges", ()), getattr(model, "roadEdgeStds", ())
    if len(edges) < 2 or len(stds) < 2 or min(len(edges[0].y), len(edges[1].y)) < 1 or not 0. <= stds[1] < EDGE_MAX_STD:
      return 0.
    left, right = model.laneLines[1].y[0], model.laneLines[2].y[0]
    left_gap, right_gap = left - edges[0].y[0], edges[1].y[0] - right
    if not (math.isfinite(left_gap) and math.isfinite(right_gap)) or left_gap < EDGE_LEFT_GAP:
      return 0.
    room = (right - left) / 2. - EDGE_HALF_WIDTH - EDGE_LEFT_MARGIN
    self.edge_close = room + raw - applied < 0.
    if self.edge_close:
      return 0.
    shift = EDGE_SHIFT * float(np.interp(right_gap, EDGE_GAP_BP, [1., 0.])) * float(np.interp(CS.vEgo, EDGE_SPEED_BP, [1., 0.]))
    # a car that is left of the line without it needs that much less (bias: position with this shift taken out)
    return max(min(shift, room) + min(self.bias, 0.), 0.)

  def _limits(self) -> tuple[float, float]:
    lo = max(-ADAPT_MAX, -MAX_CAMERA_OFFSET - self.camera_offset)
    hi = min(ADAPT_MAX, MAX_CAMERA_OFFSET - self.camera_offset)
    return min(lo, 0.), max(hi, 0.)

  def update(self, model, CS, lat_active: bool, applied: float = 0.0, valid: bool = True) -> float:
    """Call once per model output. applied: the learned shift actually in the image the model just saw
    (CameraOffsetHelper.actual_camera_offset - camera_offset). Returns the shift to add to CameraOffset now (m, + = left):
    the learned value and the one away from a near road edge, faded out in curves."""
    self.reassociated = False
    if not self.enabled:
      self.reset()
      self.offset = self.seen = self.seen1 = 0.0
      self.edge = self.edge_applied = self.edge_seen = 0.0
      return 0.0
    if not math.isfinite(applied):
      self._interrupt_memory()
      return 0.0
    raw = None
    learned = applied - self.edge_applied  # the learned part of what is in the image
    try:
      self.press_age += DT_MODEL
      if CS.steeringPressed and not (CS.leftBlinker or CS.rightBlinker) and CS.steeringTorque != 0.:
        self.press_dir = 1 if CS.steeringTorque > 0. else -1
        self.press_age = 0.
        if self.offset * self.press_dir < 0.:
          self.offset -= self.press_decay * self.offset
      lane_change = model.meta.laneChangeState != log.LaneChangeState.off
      gated = False
      remember = (self.memory is not None and valid and lat_active and not lane_change and
                  not CS.leftBlindspot and not CS.rightBlindspot and abs(CS.steeringTorque) <= MEMORY_MAX_TORQUE)
      if not lat_active or lane_change:
        # another lane, or the driver steering: back to the plain CameraOffset
        self.reset()
        self.offset -= self.decay * self.offset
      else:
        raw = self._measure(model, CS) if valid or self.memory is None else None
        if self.memory and self.memory.pending is not None and not remember:
          raw = None  # keep the one-time seed pending during driver input or a blind spot
        if not remember or raw is None:
          self._interrupt_memory()
        if raw is None:
          self.last_raw = None  # curves, blinkers, lane line dropouts: hold what was learned
          self.learning = False  # and start over from the deadband afterwards
          gated = True
        else:
          if self.last_raw is not None and abs(raw - self.last_raw) > ADAPT_JUMP:
            self.reassociated = True
            self._interrupt_memory()
            self.bias = 0.0  # lane lines re-associated: the filtered value belongs to another pair
            self.learning = False
          restored = self.memory.restore(raw) if remember else None
          if restored is not None:
            self.offset = restored
            self.bias = restored  # initialize the predictor consistently with the restored target
            self.learning = False
          self.last_raw = raw
          self.bias += self.alpha * ((raw - applied + self.edge_seen) - self.bias)
          # error left once the learned shift has been applied and the car has followed it (Smith predictor):
          # without it the ~6 s of lag in the loop overshoots
          predicted = self.bias - (self.offset - self.seen)
          if abs(self.bias) > (ADAPT_PAST_DEADBAND if self.bias * self.offset < 0. else ADAPT_DEADBAND):
            self.learning = True
          elif abs(predicted) < ADAPT_RELEASE:
            self.learning = False
          if self.learning and restored is None:
            # car right (+) of the CameraOffset line -> shift left (+)
            step = predicted * DT_MODEL / ADAPT_TI
            if (step > 0. and CS.leftBlindspot) or (step < 0. and CS.rightBlindspot):
              step = 0.0
            if self.press_age < ADAPT_PRESS_HOLD and step * self.press_dir < 0. and self.offset * self.press_dir <= 0.:
              step = 0.0  # unlearning a shift the driver pressed toward stays possible
            self.offset = float(np.clip(self.offset + step, *self._limits()))
          if remember:
            settled = (not self.learning and abs(self.bias) <= SETTLE_ERROR and abs(self.offset - learned) < 0.01
                       and abs(raw - applied + self.edge_seen) <= ADAPT_DEADBAND)
            self.memory.observe(self.offset, settled, raw - applied + self.edge_seen)
      if (self.offset > 0. and CS.leftBlindspot) or (self.offset < 0. and CS.rightBlindspot):
        self.offset -= self.bsm_decay * self.offset  # a car alongside on the side of the shift
      seen_before = self.seen
      self.seen1 += self.car_alpha * (learned - self.seen1)
      self.seen += self.alpha * (self.seen1 - self.seen)
      if gated:
        # nothing measured: the error the bias would show moves with what the car follows of the shift (it fades
        # out in curves), so the prediction stays right at the exit instead of unlearning part of the shift
        self.bias -= self.seen - seen_before
    except Exception:
      self._interrupt_memory()
      cloudlog.exception("adaptive camera offset failed")
    try:
      accel = abs(model.action.desiredCurvature) * CS.vEgo ** 2
      curve_fade = float(np.interp(accel, CURVE_FADE_BP, [1., 0.])) if math.isfinite(accel) else 0.
    except Exception:
      curve_fade = 0.0
    edge = 0.0
    self.edge_close = False
    try:
      target = self._edge_target(raw, applied, model, CS)
      fast = CS.leftBlindspot or self.edge_close or (self.press_age < ADAPT_PRESS_HOLD and self.press_dir < 0)
      self.edge += (self.bsm_decay if fast else DT_MODEL / (EDGE_TAU + DT_MODEL)) * (target - self.edge)
      edge = float(np.clip(self.offset + self.edge, *self._limits())) - self.offset
    except Exception:
      self.edge = 0.0
      cloudlog.exception("road edge offset failed")
    self.edge_applied += DT_MODEL / (APPLY_TAU + DT_MODEL) * (edge * curve_fade - self.edge_applied)
    self.edge_seen += self.car_alpha * (self.edge_applied - self.edge_seen)
    self.log_count += 1
    if self.log_count >= 100 and abs(self.offset) > 0.01:  # every 5 s while in use, for drive logs
      self.log_count = 0
      cloudlog.event("adaptive_camera_offset", offset=round(self.offset, 3), applied=round(applied, 3), bias=round(self.bias, 3),
                     edge=round(self.edge, 3))
    return (self.offset + edge) * curve_fade


class CameraOffsetHelper:
  def __init__(self):
    self.camera_offset = 0.0
    self.adaptive_offset = 0.0  # AdaptiveOffset's learned part, on top of the CameraOffset param
    self.actual_camera_offset = 0.0
    self.trace = SteeringTrace("wk2_offset", "modelFrame valid enabled base appliedBase raw learned target applied learning " +
                               "settledFrames restore reassociated saved edge")
    self.actual_base_offset = 0.0  # the CameraOffset part of actual_camera_offset, same smoothing

  def applied_adaptive(self) -> float:
    """The learned shift actually in the image now (the smoothed total minus the smoothed CameraOffset part)."""
    return self.actual_camera_offset - self.actual_base_offset

  @staticmethod
  def get_v_horizon(intrinsics, rpy_calib):
    """Image row of the horizon (upstream sunnypilot #2016)."""
    cy = intrinsics[1, 2]
    if len(rpy_calib) == 3 and np.isfinite(rpy_calib).all():
      return float(cy - intrinsics[1, 1] * np.tan(rpy_calib[1]))
    return float(cy)

  @staticmethod
  def apply_camera_offset(model_transform, height, offset_param, v_horizon):
    # A sideways move of the camera shifts the ground by an amount that is zero at the horizon. Centred on the image
    # centre instead, the shift shrinks with distance on a pitched device and turns around: on the WK2 (2.2 deg)
    # 0.25 m left was 0.19 m at 8 m, 0.08 m at 25 m and 0.17 m to the RIGHT at 60 m.
    shear = np.eye(3, dtype=np.float32)
    shear[0, 1] = offset_param / height
    shear[0, 2] = -offset_param / height * v_horizon
    model_transform = (shear @ model_transform).astype(np.float32)
    return model_transform

  def set_offset(self, offset):
    self.camera_offset = offset

  def load_offset(self, params):
    offset = params.get("CameraOffset")
    if offset is None:
      # A missing param can be transient during sunnylink restore. Don't
      # enqueue a write that could overwrite the user's incoming value.
      offset = 0.0
    elif not math.isfinite(offset) or abs(offset) > MAX_CAMERA_OFFSET + 1e-6:  # older sunnypilot stored whole centimeters
      offset = 0.0
      params.put("CameraOffset", offset)
    self.set_offset(offset)

  def refresh_settings(self, params, adaptive: AdaptiveOffset):
    self.load_offset(params)
    adaptive.enabled = read_adaptive_enabled(params)
    if not adaptive.enabled or self.camera_offset != adaptive.camera_offset:
      # A calibration update can run before the next model prediction.
      # Never combine the previous adaptive target with a new user setting.
      self.adaptive_offset = 0.
    adaptive.set_base(self.camera_offset)

  def update_adaptive(self, adaptive: AdaptiveOffset, msg, sm):
    # modeld polls the 100 Hz car services at 20 Hz, so check freshness
    # and validity rather than their nominal frequency.
    services = ['carState', 'carControl', 'liveCalibration']
    valid = (msg.valid and sm.all_alive(services) and sm.all_valid(services) and sm['carState'].canValid
             and sm['liveCalibration'].calStatus == log.LiveCalibrationData.Status.calibrated)
    applied = self.applied_adaptive()
    self.adaptive_offset = adaptive.update(msg.modelV2, sm['carState'], sm['carControl'].latActive, applied, valid=valid)
    adaptive.publish(applied)  # controlsd must see the shift in this image, not the next target
    mem = adaptive.memory
    active = sm['carControl'].latActive
    if mem and (active or self.trace.rows):
      self.trace.add(msg.modelV2.frameId, valid, adaptive.enabled, round(self.camera_offset, 4), round(self.actual_base_offset, 4),
                     None if adaptive.last_raw is None else round(adaptive.last_raw, 4), round(adaptive.offset, 4),
                     round(self.adaptive_offset, 4), round(applied, 4), adaptive.learning, len(mem.errors), mem.restore_status,
                     adaptive.reassociated, mem.saved, round(adaptive.edge, 4), flush=not active)

  def build_transforms(self, sm, main_wide_camera: bool):
    # Keep both cameras on the same calibration. A malformed rotation must
    # neither advance the offset filter nor produce a valid model message.
    rpy = np.array(sm["liveCalibration"].rpyCalib, dtype=np.float32)
    if rpy.shape != (3,) or not np.isfinite(rpy).all():
      return None
    dc = DEVICE_CAMERAS[(str(sm['deviceState'].deviceType), str(sm['roadCameraState'].sensor))]
    main = get_warp_matrix(rpy, dc.ecam.intrinsics if main_wide_camera else dc.fcam.intrinsics, False).astype(np.float32)
    extra = get_warp_matrix(rpy, dc.ecam.intrinsics, True).astype(np.float32)
    return self.update(main, extra, sm, main_wide_camera)

  def update(self, model_transform_main, model_transform_extra, sm, main_wide_camera):
    shift = self.adaptive_offset if math.isfinite(self.adaptive_offset) else 0.
    target = float(np.clip(self.camera_offset + shift, -MAX_CAMERA_OFFSET, MAX_CAMERA_OFFSET))
    self.actual_camera_offset = (0.9 * self.actual_camera_offset) + (0.1 * target)
    base = float(np.clip(self.camera_offset, -MAX_CAMERA_OFFSET, MAX_CAMERA_OFFSET))
    self.actual_base_offset = (0.9 * self.actual_base_offset) + (0.1 * base)
    dc = DEVICE_CAMERAS[(str(sm['deviceState'].deviceType), str(sm['roadCameraState'].sensor))]
    height = sm["liveCalibration"].height[0] if sm['liveCalibration'].height else 1.22
    if not math.isfinite(height) or height <= 0.:
      height = 1.22
    rpy_calib = sm["liveCalibration"].rpyCalib

    intrinsics_main = dc.ecam.intrinsics if main_wide_camera else dc.fcam.intrinsics
    model_transform_main = self.apply_camera_offset(model_transform_main, height, self.actual_camera_offset,
                                                    self.get_v_horizon(intrinsics_main, rpy_calib))

    intrinsics_extra = dc.ecam.intrinsics
    model_transform_extra = self.apply_camera_offset(model_transform_extra, height, self.actual_camera_offset,
                                                     self.get_v_horizon(intrinsics_extra, rpy_calib))
    return model_transform_main, model_transform_extra
