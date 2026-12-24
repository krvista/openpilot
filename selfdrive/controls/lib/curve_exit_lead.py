import math
import numpy as np

from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.lib.drive_helpers import get_curvature_from_plan
from openpilot.selfdrive.modeld.constants import ModelConstants

# Unwind a little earlier on curve exits. The model's curvature already looks lat_delay + 1.5 frames
# ahead (0.355 s; callers add any model look-ahead modeld uses, sunnypilot/livedelay/helpers.py),
# which matches the WK2 yaw response on average (best-fit 0.34-0.36 s on entry,
# exit and steady, routes 51-5b), but on exits the car still ends up closer to the inside: routes
# 43-4d (no centering) sat 0.32 m inside on exits vs 0.20 m mid-curve, and the target curvature on
# exits stayed 0.07-0.10 m/s^2 above the lane-line road curvature. While the plan is unwinding, take
# the curvature EXIT_LEAD_T further along the plan; entries, steady curves and straights are untouched
# and the result never goes past straight.
# 0.1 -> 0.2 s. Look-ahead experiments (closed loop on 48 curvy f829f23/47aaed7 segments with the plan rebuilt at
# other action times, plus the builds with and without the model look-ahead): the model look-ahead (modeld action_t)
# adds 12-19% high-frequency torque for 0.1-0.2 s and the build that had it at 66-80 km/h weaved most in curves (car
# lat accel 0.15-0.6 Hz 0.25 vs 0.08-0.15 m/s^2) through the model's own loop; an entry lead pushes the car further
# inside (it already sits 0.05-0.09 m inside on turn-in); this exit lead lowers the inside offset on exits and
# through curves at no cost in exit weave (0.1 -> 0.2 s: exits 0.051 -> 0.047 m, curves 0.072 -> 0.066 m, torque
# 0.4-3 Hz +0.5%; 0.3/0.4 s keep going, 0.044/0.042 m). Real unwinding is slower than that sim (car lat accel
# trails the request by 0.24 s on exits in the logs vs 0.06 s simulated), so the lead counts for more on the road;
# kept moderate because the 8-unit torque wind-down (4232f50) speeds up unwinding as well.
EXIT_LEAD_T = 0.2           # s
MIN_SPEED = 12.             # m/s
CURVE_BP = [0.2, 0.5]       # m/s^2 |desired lateral accel| -> fade in
MAX_MISMATCH = 0.15         # m/s^2: the plan must reproduce the model's curvature, else leave it alone
MAX_REDUCTION = 0.25        # m/s^2 (replay of 51-5b: exits mean 0.06, p90 0.13, max 0.49 unclipped)
PARAM = "CurveExitLead"


class CurveExitLead:
  def __init__(self, enabled: bool = True):
    self.enabled = enabled

  def update(self, model, v_ego: float, desired_curvature: float, lat_delay: float) -> float:
    if not self.enabled or v_ego < MIN_SPEED or not all(map(math.isfinite, (v_ego, lat_delay, desired_curvature))):
      return desired_curvature
    curve = np.interp(abs(desired_curvature) * v_ego ** 2, CURVE_BP, [0., 1.])
    if curve <= 0.:
      return desired_curvature
    yaws, yaw_rates = model.orientation.z, model.orientationRate.z
    if len(yaws) != len(ModelConstants.T_IDXS) or len(yaw_rates) < 1:
      return desired_curvature

    # same action time as modeld's plan-to-curvature (lat_delay + frame delay + half a frame)
    action_t = lat_delay + 1.5 * DT_MDL
    now = get_curvature_from_plan(yaws, yaw_rates, ModelConstants.T_IDXS, v_ego, action_t)
    if not math.isfinite(now) or abs(now - desired_curvature) * v_ego ** 2 > MAX_MISMATCH:
      return desired_curvature
    ahead = get_curvature_from_plan(yaws, yaw_rates, ModelConstants.T_IDXS, v_ego, action_t + EXIT_LEAD_T)

    if not math.isfinite(ahead):
      return desired_curvature

    # only toward straight: keep the sign of the current request, never more than it
    direction = 1. if desired_curvature > 0 else -1.
    unwound = direction * max(0., min(abs(desired_curvature), direction * ahead))
    reduction = min(curve * abs(desired_curvature - unwound), MAX_REDUCTION / v_ego ** 2)
    return float(desired_curvature - direction * reduction)
