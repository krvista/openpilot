import numpy as np
from opendbc.car.scalar import clip
from openpilot.common.constants import ACCELERATION_DUE_TO_GRAVITY
from openpilot.common.realtime import DT_CTRL, DT_MDL

MIN_SPEED = 1.0
CONTROL_N = 17
CAR_ROTATION_RADIUS = 0.0
# This is a turn radius smaller than most cars can achieve
MAX_CURVATURE = 0.2
MIN_STABLE_DELAY = 0.3

# EU guidelines
MAX_LATERAL_JERK = 5.0  # m/s^3
MAX_LATERAL_ACCEL_NO_ROLL = 3.0  # m/s^2


def should_stop(v_ego: float, a_target: float) -> bool:
  return bool(v_ego < 0.3 and a_target < 0.1)

def clip_scalar(val, lo, hi):
  # Preserve NumPy promotion and invalid-bound behavior for unusual inputs.
  if type(val) is float and type(lo) is float and type(hi) is float and lo <= hi:
    return clip(val, lo, hi)
  return np.clip(val, lo, hi)

def clamp(val, min_val, max_val):
  clamped_val = float(clip_scalar(val, min_val, max_val))
  return clamped_val, clamped_val != val

def smooth_value(val, prev_val, tau, dt=DT_MDL):
  alpha = 1 - np.exp(-dt/tau) if tau > 0 else 1
  return alpha * val + (1 - alpha) * prev_val

def clip_curvature(v_ego, prev_curvature, new_curvature, roll) -> tuple[float, bool]:
  # This function respects ISO lateral jerk and acceleration limits + a max curvature
  v_ego = max(v_ego, MIN_SPEED)
  speed_sq = v_ego ** 2
  step = MAX_LATERAL_JERK / speed_sq * DT_CTRL
  new_curvature = clip_scalar(new_curvature, prev_curvature - step, prev_curvature + step)

  roll_compensation = roll * ACCELERATION_DUE_TO_GRAVITY
  max_lat_accel = MAX_LATERAL_ACCEL_NO_ROLL + roll_compensation
  min_lat_accel = -MAX_LATERAL_ACCEL_NO_ROLL + roll_compensation
  new_curvature, limited_accel = clamp(new_curvature, min_lat_accel / speed_sq, max_lat_accel / speed_sq)
  new_curvature, limited_max_curv = clamp(new_curvature, -MAX_CURVATURE, MAX_CURVATURE)
  return float(new_curvature), limited_accel or limited_max_curv


def get_accel_from_plan(speeds, accels, t_idxs, action_t=DT_MDL):
  if len(speeds) == len(t_idxs):
    v_now = speeds[0]
    a_now = accels[0]
    if action_t < MIN_STABLE_DELAY:
      v_target = v_now + (action_t / MIN_STABLE_DELAY) * (np.interp(MIN_STABLE_DELAY, t_idxs, speeds) - v_now)
    else:
      v_target = np.interp(action_t, t_idxs, speeds)
    a_target = 2 * (v_target - v_now) / (action_t) - a_now
  else:
    a_target = 0.0
  return a_target

def curv_from_psis(psi_target, psi_rate, vego, action_t):
  vego = np.clip(vego, MIN_SPEED, np.inf)
  curv_from_psi = psi_target / (vego * action_t)
  return 2*curv_from_psi - psi_rate / vego

def get_curvature_from_plan(yaws, yaw_rates, t_idxs, vego, action_t):
  if action_t < MIN_STABLE_DELAY:
    psi_target = (action_t / MIN_STABLE_DELAY) * np.interp(MIN_STABLE_DELAY, t_idxs, yaws)
  else:
    psi_target = np.interp(action_t, t_idxs, yaws)
  psi_rate = yaw_rates[0]
  return curv_from_psis(psi_target, psi_rate, vego, action_t)

# i6n Phase 100 (report §136): plan-window action. About 80 % of the 1-5 Hz content of the desired angle is replan noise
# (each new model frame moves the single point at action_t). Above PLAN_WIN_SPEEDS_MS the action is blended to the mean
# of the same formula at action_t + 5 points over +/-PLAN_WIN_HALF_S (stateless, ~0 phase at 0.1-0.2 Hz, -24 % 1-5 Hz),
# which lets the command band narrow to 0.10 deg there (values.py CMD_HYSTERESIS_*). Bypassed while steeringPressed.
# Kill: PLAN_WIN_HALF_S = 0.0.
PLAN_WIN_HALF_S = 0.3
PLAN_WIN_SPEEDS_MS = (19.44, 22.22)   # 70 -> 80 km/h ramp
PLAN_WIN_MIN_T = 0.05

def get_curvature_from_plan_win(yaws, yaw_rates, t_idxs, vego, action_t, pressed=False):
  k0 = get_curvature_from_plan(yaws, yaw_rates, t_idxs, vego, action_t)
  if PLAN_WIN_HALF_S <= 0.0 or pressed:
    return k0
  w = float(np.interp(vego, PLAN_WIN_SPEEDS_MS, (0.0, 1.0)))
  if w <= 0.0:
    return k0
  ts = np.maximum(action_t + np.linspace(-PLAN_WIN_HALF_S, PLAN_WIN_HALF_S, 5), PLAN_WIN_MIN_T)
  kw = float(np.mean([curv_from_psis(np.interp(t, t_idxs, yaws), yaw_rates[0], vego, t) for t in ts]))
  if not np.isfinite(kw):
    return k0
  return k0 + w * (kw - k0)

# i6n Phase 206 (log only: nothing reads the result but the two modeld's fill_plan_log, which writes it to
# modelDataV2SP). Does the wheel turn on time at a corner entry? The action is the plan's curvature at action_t (the
# lateral delay the model is told + the frame delay + half a model interval, on the plan's clock, which starts at the
# camera frame), so that the wheel's lag is paid in advance; the plan was not in the route archive and the lead that is
# left could only be inferred. plan_curvature_log gives the formula above (get_curvature_from_plan_win, the one the
# action comes from, on the same plan, speed and press flag) at action_t - PLAN_LOG_DT_S, action_t and action_t +
# PLAN_LOG_DT_S (never under PLAN_LOG_MIN_T_S) in PLAN_LOG_UNIT 1/m, and action_t in ms; (0, 0, 0, 0) = a plan that is
# missing, short or not a number.
PLAN_LOG_DT_S = 0.1
PLAN_LOG_MIN_T_S = 0.05
PLAN_LOG_UNIT = 1e-5
PLAN_LOG_MAX = 32767

def plan_curvature_log(yaws, yaw_rates, t_idxs, vego, action_t, pressed=False) -> tuple[int, int, int, int]:
  try:
    if not (len(yaws) == len(yaw_rates) == len(t_idxs)) or not (np.isfinite(vego) and np.isfinite(action_t) and action_t > 0.0):
      return 0, 0, 0, 0
    ks = [float(get_curvature_from_plan_win(yaws, yaw_rates, t_idxs, vego, max(action_t + d, PLAN_LOG_MIN_T_S), pressed))
          for d in (-PLAN_LOG_DT_S, 0.0, PLAN_LOG_DT_S)]
    if not np.all(np.isfinite(ks)):
      return 0, 0, 0, 0
    kb, k0, ka = (int(min(max(round(k / PLAN_LOG_UNIT), -PLAN_LOG_MAX), PLAN_LOG_MAX)) for k in ks)
    return kb, k0, ka, int(min(max(round(action_t * 1000.0), 1), 65535))
  except Exception:  # noqa: BLE001 - a log value must never take modeld down
    return 0, 0, 0, 0
