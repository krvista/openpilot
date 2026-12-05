import numpy as np
from abc import abstractmethod, ABC
from openpilot.selfdrive.locationd.helpers import Pose

# Hand torque above which the integrator holds, below the brand's steeringPressed threshold (brand torque units).
# Chrysler (WK2 drivelog 5f-69): resting hands read 20-50, steeringPressed only trips at 120, and in between the
# integrator wound against the driver (hand torque leads it by 1-2 s, corr 0.49; +4 units per 4.5 s hold) and the car
# swung 5-7 cm the other way on release. 40 is the level torqued already treats as the driver steering.
DRIVER_TORQUE_INTEGRATOR_HOLD = {'chrysler': 40.}

# Error-term (P) blend around a driver override, shared by the torque controllers and NNLC.
RELEASE_BLEND_SECONDS = 0.4  # ramp the error term back in after the driver lets go of the wheel
# Brands whose error term also yields while the wheel is pressed, ramping out over PRESS_BLEND_SECONDS.
# Chrysler (WK2 drivelog 5f-7c, 23cf66e): during presses of 0.5 s or more the integrator held, but P alone raised
# the torque opposing the driver by 0.11-0.12 of full scale within 0.5 s (to 0.27-0.35 on average, > 0.8 at the end
# of 9% of curve presses), and 50-72% of all saturated-command time was op at full torque into a curve against a
# driver steering out of it. The feedforward keeps the model's curve; only the correction against the driver yields.
PRESS_YIELD_BRANDS = ('chrysler',)
PRESS_BLEND_SECONDS = 0.3
# How far the weight goes down while pressed. WK2 (owner's call): the EPS is weak (261 max), so a press takes only
# 10% off and the correction comes back over the release ramp. With yield to 0 (aa4fd98) opposing torque 1 s into
# a curve press had fallen 0.30 -> 0.07 of full scale; most of that is expected back.
PRESS_YIELD_FLOOR = {'chrysler': 0.9}
# Below steeringPressed the error term can yield in proportion to hand torque: brand -> (start, full, largest
# reduction at full), brand torque units. Only falling hand torque lets the weight rise (at the release rate), so
# authority never grows while the hand pushes or holds.
# WK2: none (owner's call). Replay 8f-9b of a 60-120 band: P against the hand 11.9 -> 8.3 units at 100% off,
# 11.9 -> 11.2 at 20% off; with ACC off the hand rests at |drv| 48-55 (median), press onsets 35/min vs 4/min with ACC.
HAND_YIELD: dict[str, tuple[float, float, float]] = {}
HAND_TORQUE_TAU = 0.05     # s, low-pass on |steeringTorque| for the hand weight


class LatControl(ABC):
  def __init__(self, CP, CP_SP, CI, dt):
    self.dt = dt
    self.sat_limit = CP.steerLimitTimer
    self.sat_time = 0.
    self.sat_check_min_speed = 10.
    self.driver_torque_hold = DRIVER_TORQUE_INTEGRATOR_HOLD.get(CP.brand, float('inf'))
    self.press_yield = CP.brand in PRESS_YIELD_BRANDS
    self.press_floor = PRESS_YIELD_FLOOR.get(CP.brand, 0.)
    self.hand_yield = HAND_YIELD.get(CP.brand)
    self.hand_torque = 0.  # low-passed |steeringTorque|
    self.release_blend = 1.0  # multiplies the error term; 1 = full correction
    self.steering_pressed_prev = False

    # we define the steer torque scale as [-1.0...1.0]
    self.steer_max = 1.0

  @abstractmethod
  def update(self, active: bool, CS, VM, params, steer_limited_by_safety: bool, desired_curvature: float, calibrated_pose: Pose,
             curvature_limited: bool, lat_delay: float):
    pass

  def reset(self):
    self.sat_time = 0.

  def update_release_blend(self, CS) -> float:
    """Error-term weight around a driver override. Feedforward and the logged error are untouched.

    Release: while the driver holds the wheel the P term fights them, and on release the controller would snap to
    full correction at once (WK2 drivelog: requested-torque step within 300 ms of release p50 0.16, p90 0.52 of
    full scale), so the weight ramps back to 1 over RELEASE_BLEND_SECONDS.
    Press (PRESS_YIELD_BRANDS): the weight ramps down at 1/PRESS_BLEND_SECONDS per second while pressed, to the brand's
    PRESS_YIELD_FLOOR (0 if none), and the release
    ramp starts from wherever it got to. Other brands keep full correction while pressed and restart from 0 on release.
    Hand (HAND_YIELD brands): below steeringPressed the weight's target falls linearly from 1 to 1 - depth across the
    brand's hand-torque band; it moves toward that target at the press rate going down and the release rate going up.
    """
    pressed = bool(CS.steeringPressed)
    target = 1.
    if self.hand_yield is not None:
      self.hand_torque += self.dt / (HAND_TORQUE_TAU + self.dt) * (abs(CS.steeringTorque) - self.hand_torque)
      h0, h1, depth = self.hand_yield
      target = 1. - depth * float(np.clip((self.hand_torque - h0) / (h1 - h0), 0., 1.))
    if pressed:
      self.release_blend = max(self.release_blend - self.dt / PRESS_BLEND_SECONDS, self.press_floor) if self.press_yield else 1.
    elif self.steering_pressed_prev and not self.press_yield:
      self.release_blend = 0.
    elif self.release_blend > target:
      self.release_blend = max(self.release_blend - self.dt / PRESS_BLEND_SECONDS, target)
    else:
      self.release_blend = min(self.release_blend + self.dt / RELEASE_BLEND_SECONDS, target)
    self.steering_pressed_prev = pressed
    return self.release_blend

  def error_ff_blend(self) -> float:
    """Weight for the tracking-error part of the friction feedforward. It is a correction against the error like P,
    so on PRESS_YIELD_BRANDS it yields with the error term. Other brands keep it at full weight as before.
    WK2 drivelog 8f-94 (1af62ef, NNLC): with P fully yielded the NN's error input still pushed against the driver in
    95-97% of pressed frames, 0.134 of full scale on average (~35 units), ~90% of op's remaining opposing torque."""
    return self.release_blend if self.press_yield else 1.

  def driver_steering(self, CS) -> bool:
    """Hand torque the integrator should not learn against, even while it is below steeringPressed."""
    return abs(CS.steeringTorque) > self.driver_torque_hold

  def _check_saturation(self, saturated, CS, steer_limited_by_safety, curvature_limited):
    # Saturated only if control output is not being limited by car torque/angle rate limits
    if (saturated or curvature_limited) and CS.vEgo > self.sat_check_min_speed and not steer_limited_by_safety and not CS.steeringPressed:
      self.sat_time += self.dt
    else:
      self.sat_time -= self.dt
    self.sat_time = np.clip(self.sat_time, 0.0, self.sat_limit)
    return self.sat_time > (self.sat_limit - 1e-3)
