"""WK2-only steering assistance. All counters run on the 100 Hz controls clock."""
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


class DriverYield:
  """Limit only the component opposing sustained driver input, before CAN limits."""
  def __init__(self):
    self.direction = 0
    self.frames = 0
    self.scale = 1.

  def update(self, active: bool, pressed: bool, driver: float, motor: float, applied: float, request: float) -> float:
    direction = 1 if request > 0. else -1
    if not active or direction != self.direction or request == 0. or (pressed and driver * direction > 0):
      self.direction = direction
      self.frames = 0
      self.scale = 1.
    if not active or not request:
      return request

    opposing = pressed and driver * direction <= -170 and motor * direction > 0 and applied * direction > 100 / STEER_MAX
    # A falling motor torque is expected once we yield. Preserve hysteresis until
    # the driver relaxes, but never compound the reduction against applied torque.
    threshold = round(0.5 / DT_CTRL)
    holding = self.frames >= threshold and pressed and driver * direction < -100
    self.frames = min(threshold, self.frames + 1) if opposing or holding else 0
    if self.frames >= threshold:
      self.scale = max(0.9, self.scale - 0.2 * DT_CTRL)
    else:
      self.scale = min(1., self.scale + 0.5 * DT_CTRL)
    return request * self.scale


class SteeringReserve:
  """One quiet advisory per sustained high-output, under-tracking turn."""
  def __init__(self):
    self.frames = 0
    self.cooldown = 0

  def update(self, active: bool, applied: float, desired: float, actual: float) -> bool:
    self.cooldown = max(0, self.cooldown - 1)
    # Positive steering torque corresponds to negative controlsState curvature.
    low = active and abs(applied) >= 0.95 and applied * desired < 0 and abs(desired) > 1.0 and abs(desired) - abs(actual) > 0.2
    self.frames = self.frames + 1 if low else 0
    if self.frames == round(0.4 / DT_CTRL) and not self.cooldown:
      self.cooldown = round(10. / DT_CTRL)
      return True
    return False
