"""WK2-only steering assistance. All counters run on the 100 Hz controls clock."""
import math
from types import SimpleNamespace

from openpilot.common.realtime import DT_CTRL

WK2 = "JEEP_GRAND_CHEROKEE_2019"
STEER_MAX = 261  # Chrysler CAN units


class BrakeReentry:
  """A braking dropout must not become a fresh entry while torque is winding down."""
  def __init__(self):
    self.waiting = False
    self.ready_frames = 0

  def blocked(self, lsr, speed: float, accel: float, applied: float, floor: float) -> bool:
    # After falling below the hold floor with zero torque, the existing
    # entry/hold speed gap protects a normal acceleration from low speed.
    if not lsr.enabled or speed > lsr.min_steer_speed or (speed <= lsr.hold_floor() and abs(applied) < 1.e-3):
      self.waiting = False
    elif not lsr.lat_active_prev and abs(applied) >= 1.e-3 and accel < -0.3:
      # Also cover a delayed carOutput sample on the falling edge.
      self.waiting = True
    elif lsr.lat_active_prev and speed <= floor and floor > lsr.hold_floor() and accel < 0.:
      self.waiting = True

    # Require a clean wind-down and 200 ms of stable entry conditions. The normal
    # speed, fault, driver and engagement gates still decide whether to engage.
    # No deceleration condition: waiting for the braking to ease left the car without assist for up to 1.5 s
    # (b9 replay, 4.2 s in total), often braking into a curve. Re-entry while still braking is kept safe by the
    # braking floor, which follows the applied torque and ends lateral early enough for the wind-down.
    ready = abs(applied) < 1.e-3 and speed > lsr.entry_floor()
    self.ready_frames = self.ready_frames + 1 if self.waiting and ready else 0
    if self.ready_frames >= round(0.2 / DT_CTRL):
      self.waiting = False
      self.ready_frames = 0
    return self.waiting


def valid_steering_target(sm) -> bool:
  """Check the selected request before it can enter the jerk limiter or PID history."""
  plan = sm['lateralManeuverPlan'] if sm.valid['lateralManeuverPlan'] else sm['modelV2'].action
  return math.isfinite(plan.desiredCurvature)


class FiniteParams:
  """liveParameters with the last finite value in place of a NaN or Inf. One bad sample would otherwise stay in the
  PID integrator and the curvature limiter: zero torque while steering shows as active, until lateral is next off."""
  def __init__(self, steer_ratio: float):
    self.last = {"stiffnessFactor": 1., "steerRatio": steer_ratio, "angleOffsetDeg": 0., "roll": 0.}

  def update(self, lp):
    now = {k: getattr(lp, k) for k in self.last}
    bad = [k for k, v in now.items() if not math.isfinite(v)]
    self.last.update({k: v for k, v in now.items() if k not in bad})
    return SimpleNamespace(**self.last) if bad else lp


def steering_delay(live: float, configured: float, use_live: bool, actuator_delay: float) -> float:
  """Validate lagd and honor the fixed setting at either update rate."""
  if use_live and 0.15 <= live <= 1.:
    return live
  if 0. < configured <= 1.:
    return configured
  return actuator_delay if 0. < actuator_delay <= 1. else 0.2


def low_speed_curve(speed: float, model) -> bool:
  # A narrower envelope than the general override. No extra trim in sharp
  # turns, at highway speed, on uncertain lane lines or on a straight.
  if not (47.6 / 3.6 < speed < 17.5 and 0.15 <= abs(model.action.desiredCurvature) * speed**2 < 0.8):
    return False
  lines, probs = model.laneLines, model.laneLineProbs
  if len(lines) < 4 or len(probs) < 4 or not (0.7 <= probs[1] <= 1. and 0.7 <= probs[2] <= 1.):
    return False
  # Use the same plausible lane width as the WK2 offset estimator.
  left, right = lines[1].y, lines[2].y
  return len(left) > 0 and len(right) > 0 and 2.5 < right[0] - left[0] < 4.3


class DriverYield:
  """Limit only the component opposing sustained driver input, before CAN limits."""
  def __init__(self):
    self.direction = 0
    self.frames = 0
    self.scale = 1.
    self.press_frames = 0
    self.anchor = 0.
    self.trim = 0.

  def update(self, active: bool, pressed: bool, driver: float, motor: float, applied: float, request: float,
             limit_growth: bool = False) -> float:
    direction = 1 if request > 0. else -1
    if not active or direction != self.direction or request == 0. or (pressed and driver * direction > 0):
      self.direction = direction
      self.frames = 0
      self.scale = 1.
      self.press_frames = 0
      self.trim = 0.
    if not active or not request:
      return request

    confirmed = pressed and motor * direction > 0 and applied * direction > 100 / STEER_MAX
    opposing = confirmed and driver * direction <= -170
    # A falling motor torque is expected once we yield. Preserve hysteresis until
    # the driver relaxes, but never compound the reduction against applied torque.
    threshold = round(0.5 / DT_CTRL)
    holding = self.frames >= threshold and pressed and driver * direction < -100
    self.frames = min(threshold, self.frames + 1) if opposing or holding else 0
    if self.frames >= threshold:
      self.scale = max(0.9, self.scale - 0.2 * DT_CTRL)
    else:
      self.scale = min(1., self.scale + 0.5 * DT_CTRL)
    # In a gentle low-speed bend cushion only *growth* against the driver's
    # hand. Latch the lower of request and applied once, before any trim.
    # The existing sustained yield has priority and the two never stack.
    if limit_growth and confirmed and driver * direction <= -140:
      if self.press_frames < round(0.30 / DT_CTRL):
        self.press_frames += 1
        self.anchor = min(abs(request), abs(applied))
      else:
        growth = max(0., abs(request) - self.anchor)
        self.trim = min(0.04 * abs(request), 0.5 * growth, self.trim + 0.2 * DT_CTRL)
    else:
      self.press_frames = 0
      self.trim = 0.
    return direction * min(abs(request) * self.scale, abs(request) - self.trim)


class SteeringReserve:
  """One quiet advisory per sustained high-output, under-tracking turn."""
  def __init__(self):
    self.frames = 0
    self.cooldown = 0
    self.direction = 0
    self.preview = False
    self.preview_cooldown = 0
    self.clear_frames = 0
    self.severe_frames = 0

  def update(self, active: bool, applied: float, desired: float, actual: float, *, preview_allowed: bool = False) -> bool:
    self.cooldown = max(0, self.cooldown - 1)
    # Positive steering torque corresponds to negative controlsState curvature.
    # Compare response in the requested turn direction. Opposite curvature
    # is not evidence that the car is following the turn. Do not combine
    # unrelated halves of an S turn into one sustained event.
    direction = 1 if desired > 0. else -1
    shortfall = abs(desired) - direction * actual
    low = (active and all(map(math.isfinite, (applied, desired, actual))) and abs(applied) >= 0.95
           and applied * desired < 0 and abs(desired) > 1.0 and shortfall > 0.2)
    if self.direction != direction:
      self.frames = self.clear_frames = self.severe_frames = 0
      self.preview = False
    self.direction = direction
    self.frames = self.frames + 1 if low else 0

    # Only fill the quiet interval before the regular warning. A short-lived
    # preview must never start or extend the regular warning's cooldown.
    self.preview_cooldown = max(0, self.preview_cooldown - 1)
    severe = low and abs(applied) >= 0.99 and abs(desired) > 1.5 and shortfall > 0.5
    self.clear_frames = self.clear_frames + 1 if low and preview_allowed and abs(applied) <= 1. else 0
    self.severe_frames = self.severe_frames + 1 if severe else 0
    normal_frames = round(0.4 / DT_CTRL)
    if not self.clear_frames or self.frames >= normal_frames or self.cooldown:
      self.preview = False
    elif (self.frames == round(0.25 / DT_CTRL) and self.clear_frames == self.frames and
          self.severe_frames >= round(0.15 / DT_CTRL) and not self.preview_cooldown):
      self.preview = True
      self.preview_cooldown = round(10. / DT_CTRL)

    if self.frames == normal_frames and not self.cooldown:
      self.cooldown = round(10. / DT_CTRL)
      return True
    return False
