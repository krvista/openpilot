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

def plan_speed_weight(vego, speeds):
  """0 -> 1 over the speed ramp `speeds`: the share of a plan selection (window, smoother) in the action"""
  return float(np.interp(vego, speeds, (0.0, 1.0)))

def get_curvature_from_plan_win(yaws, yaw_rates, t_idxs, vego, action_t, pressed=False):
  k0 = get_curvature_from_plan(yaws, yaw_rates, t_idxs, vego, action_t)
  if PLAN_WIN_HALF_S <= 0.0 or pressed:
    return k0
  w = plan_speed_weight(vego, PLAN_WIN_SPEEDS_MS)
  if w <= 0.0:
    return k0
  ts = np.maximum(action_t + np.linspace(-PLAN_WIN_HALF_S, PLAN_WIN_HALF_S, 5), PLAN_WIN_MIN_T)
  kw = float(np.mean([curv_from_psis(np.interp(t, t_idxs, yaws), yaw_rates[0], vego, t) for t in ts]))
  if not np.isfinite(kw):
    return k0
  return k0 + w * (kw - k0)

# i6n Phase 323: the plan action in time. The window above takes the mean of the action formula over neighbouring plan
# points of ONE model frame; about three quarters of the wheel reversals beyond the need in compound and S-bends come
# from the action changing between frames (the bend is planned again while it is driven, 0.2-1 Hz). PlanSmoother is the
# same selection over successive frames: a low-pass of the action (PLAN_SMOOTH_TAU_S) read the same time further along
# the plan, so what the plan already holds is not delayed. Two things go round the low-pass and are not delayed either:
# the plan's own change over that time, and the model's answer to what the control itself did to the car's place (lane
# terms, limits and the smoother's own part since the last reset, counted with PLAN_SMOOTH_MODEL_*) - without it a push
# of the lane terms, e.g. on a false line, moved the car further than with the unsmoothed action.
# The low-pass may take the car beside the path of the unsmoothed action only inside a tube: the count e (m, + right)
# may grow on a side as far as the unsmoothed path has tyre clearance to that side's lane line above
# PLAN_SMOOTH_FLOOR_M (lines of this frame, at the car and along the plan), at most PLAN_SMOOTH_MAX_M; beyond it the
# change is taken back. No bend side is used, so the change-over of an S is no special case.
# - A tyre within PLAN_SMOOTH_TIGHT_M of a line: the weight and the allowed offset go to 0 (PLAN_SMOOTH_TIGHT_DOWN per
#   second), the take-back stays on; open again slowly after PLAN_SMOOTH_TIGHT_HOLD frames.
# - A weak or unreadable line: the weight goes to 0 the same way and the allowed offset shrinks to what is in use.
# - A line reading that jumps (PLAN_SMOOTH_JUMP_M at the car within one frame): the reading before the jump is kept
#   for up to PLAN_SMOOTH_JUMP_FRAMES and the allowed offset does not grow meanwhile. Both lines jumping the same way
#   with the lane width kept is the car that moved (a push from the side): nothing is held.
# - Like the window it is bypassed under a hand (press, raw torque; PLAN_SMOOTH_HAND_FRAMES after) and below its speed
#   ramp, where the memory is cleared and only an offset that is left is still taken back.
# - A blinker, a lane change, lateral control off, and an action, plan or speed that is missing, of the wrong length or
#   not a number: the action is handed on untouched and no memory is left.
# One step per model frame; the caller owns the kill switch.
PLAN_SMOOTH_TAU_S = 0.2
PLAN_SMOOTH_ACTION_S = 0.42                    # the plan time the action stands for
PLAN_SMOOTH_SPEEDS_KPH = (40.0, 50.0)          # weight 0 -> 1
PLAN_SMOOTH_FLOOR_M = 0.40                     # 0.30 m of free tyre clearance + the lane reading error
PLAN_SMOOTH_MAX_M = 0.15
PLAN_SMOOTH_BAND_M = 0.015                     # the change fades over this distance beyond the allowed offset
PLAN_SMOOTH_RETURN = 3.0                       # m/s2 per m beyond it
PLAN_SMOOTH_RETURN_CAP = 0.5                   # m/s2
PLAN_SMOOTH_PREDICT_S = 0.6                    # the offset is looked at this far ahead (offset + rate x time)
PLAN_SMOOTH_CREDIT_MPS = (0.05, 0.5)           # the allowed offset grows / shrinks at most this fast
PLAN_SMOOTH_PREVIEW_S = (0.0, 0.5, 1.0, 1.5, 2.0, 2.5)   # clearance at the car and along the plan
PLAN_SMOOTH_HALF_M = 0.94                      # camera to the outer tyre face
PLAN_SMOOTH_LINE_PROB = 0.5
PLAN_SMOOTH_TIGHT_M = (0.30, 0.45)             # weight 0 -> 1 by the smaller clearance
PLAN_SMOOTH_TIGHT_UP = 0.3                     # per second
PLAN_SMOOTH_TIGHT_DOWN = 2.0
PLAN_SMOOTH_TIGHT_HOLD = 40                    # model frames
PLAN_SMOOTH_HAND_NM = 60.0
PLAN_SMOOTH_HAND_FRAMES = 10                   # model frames
PLAN_SMOOTH_MODEL_S = 0.36                     # the model's answer to an offset: m/s2 per m ...
PLAN_SMOOTH_MODEL_C = ((30.0, 45.0, 75.0, 105.0, 130.0), (0.070, 0.062, 0.052, 0.043, 0.038))   # ... and 1/m per rad of heading
PLAN_SMOOTH_ANSWER = 1.0                       # share of the model's answer to the control's own additions that goes round the low-pass
PLAN_SMOOTH_JUMP_M = 0.08                      # a line reading at the car that moves this far in one frame is held ...
PLAN_SMOOTH_JUMP_FRAMES = 40                   # ... for at most this many model frames (0 = taken at once)
PLAN_SMOOTH_DONE_M = 0.001                     # below the active speed: an offset count under this (m, m/s) is dropped


class PlanSmoother:
  __slots__ = ("e", "de", "te", "tde", "ys", "hold", "credit", "gate", "gate_hold", "room", "seen", "at", "unsure")

  def __init__(self):
    self.reset()

  def reset(self):
    """no memory at all: the next frame starts closed"""
    self.e = self.de = 0.0
    self.te = self.tde = 0.0
    self.close()

  def close(self):
    """the low-pass, the allowed offset and the line memory are cleared; the count of the offset is kept, so what is
    left of it is still taken back"""
    self.ys = None
    self.hold = 0
    self.credit = [0.0, 0.0]
    self.gate = 0.0
    self.gate_hold = 0
    self.room = 0.0
    self.seen = [None, None]
    self.at = [None, None]
    self.unsure = [0, 0]

  @staticmethod
  def clearance(lines, v):
    """per side (left, right): (tyre clearance in m to the lane line at the car, the smallest of that and the plan's
    along PLAN_SMOOTH_PREVIEW_S, line strong); None when the frame cannot be read.
    lines = (x left, y left, x right, y right, plan x, plan y, prob left, prob right)"""
    if lines is None:
      return None
    try:
      xl, yl, xr, yr, px, py, pl, pr = lines
      xs = np.minimum(np.array(PLAN_SMOOTH_PREVIEW_S) * v, min(xl[-1], xr[-1], px[-1]))
      y = np.interp(xs, px, py)
      y = y - y[0]
      cl = y - np.interp(xs, xl, yl) - PLAN_SMOOTH_HALF_M
      cr = np.interp(xs, xr, yr) - y - PLAN_SMOOTH_HALF_M
      out = ((float(cl[0]), float(np.min(cl)), float(pl) >= PLAN_SMOOTH_LINE_PROB),
             (float(cr[0]), float(np.min(cr)), float(pr) >= PLAN_SMOOTH_LINE_PROB))
    except (IndexError, TypeError, ValueError):
      return None
    if not (np.isfinite(out[0][0]) and np.isfinite(out[0][1]) and np.isfinite(out[1][0]) and np.isfinite(out[1][1])
            and np.isfinite(pl) and np.isfinite(pr)):
      return None
    return out

  def _read(self, lines, v):
    """the clearance the tube works with, left / right; None = not known. One line reading that moves by more than
    PLAN_SMOOTH_JUMP_M at the car within one frame is no movement of the car or the road: the reading before it is
    kept for up to PLAN_SMOOTH_JUMP_FRAMES, then the new one is taken. Both readings moving that far the same way, the
    lane as wide as before, is the car being moved: they are taken at once. A weak line is unknown at once."""
    cs = self.clearance(lines, v)
    out = [None, None]
    moved = False
    if cs is not None and cs[0][2] and cs[1][2] and self.at[0] is not None and self.at[1] is not None:
      dl, dr = cs[0][0] - self.at[0], cs[1][0] - self.at[1]
      moved = min(abs(dl), abs(dr)) > PLAN_SMOOTH_JUMP_M and abs(dl + dr) <= PLAN_SMOOTH_JUMP_M
    for i in (0, 1):
      at, low, strong = cs[i] if cs is not None else (None, None, False)
      jump = strong and not moved and self.at[i] is not None and abs(at - self.at[i]) > PLAN_SMOOTH_JUMP_M
      if jump and self.unsure[i] < PLAN_SMOOTH_JUMP_FRAMES:
        self.unsure[i] += 1
        out[i] = self.seen[i]
      elif strong:
        self.unsure[i] = 0
        self.at[i], self.seen[i] = at, low
        out[i] = low
      else:
        self.unsure[i] = 0
        self.at[i] = self.seen[i] = None
    return out

  def step(self, k, yaw_rates, speeds, t_idxs, vego, hand, turn, lines, added=0.0):
    """the action of this model frame (1/m) from the frame's action k and its plan. k, with no memory left, when the
    action, the plan or the speed is missing, short or not a number, and with a blinker or a lane change (turn).
    added (1/m): what the control put on top of the last frame's action (lane terms, limits)."""
    try:
      wz = np.asarray(yaw_rates, dtype=np.float64)
      vx = np.asarray(speeds, dtype=np.float64)
      ok = (wz.ndim == 1 and len(wz) == len(vx) == len(t_idxs) and bool(np.all(np.isfinite(wz))) and bool(np.all(np.isfinite(vx)))
            and bool(np.isfinite(k)) and bool(np.isfinite(vego)) and bool(np.isfinite(added)))
    except (TypeError, ValueError):
      ok = False
    if not ok or turn:
      self.reset()
      return k
    dt = DT_MDL
    v = max(float(vego), 5.0)
    v2 = v * v
    w = plan_speed_weight(v * 3.6, PLAN_SMOOTH_SPEEDS_KPH)
    turn_c = float(np.interp(v * 3.6, *PLAN_SMOOTH_MODEL_C)) * v       # the model's answer per m/s of sideways speed
    if w <= 0.0:
      # below the active speed: closed, and nothing is kept but the count of an offset that is still being taken back
      self.close()
      self.te = self.tde = 0.0
      if abs(self.e) < PLAN_SMOOTH_DONE_M and abs(self.de) < PLAN_SMOOTH_DONE_M:
        self.e = self.de = 0.0
        return k
      d = 0.0
    else:
      kp = wz / np.maximum(vx, 5.0)
      t0 = PLAN_SMOOTH_ACTION_S
      # the model's answer to what the control itself did to the car's place (its own additions since the last reset)
      # is not news of the plan: it goes round the low-pass, so the smoother does not delay it
      ans = PLAN_SMOOTH_ANSWER * -(PLAN_SMOOTH_MODEL_S * self.te + turn_c * self.tde) / v2
      kl = k - ans + float(np.interp(t0 + PLAN_SMOOTH_TAU_S, t_idxs, kp) - np.interp(t0, t_idxs, kp))
      self.ys = kl if self.ys is None else self.ys + (1.0 - np.exp(-dt / PLAN_SMOOTH_TAU_S)) * (kl - self.ys)
      d = w * (self.ys + ans - k) * v2          # m/s2, + right
      cl, cr = self._read(lines, v)
      self.hold = PLAN_SMOOTH_HAND_FRAMES if hand else max(self.hold - 1, 0)
      # the allowed offset to each side: the clearance of the unsmoothed path (the car is e further right) above the
      # floor; it does not grow on a reading that is being held
      for i, room in enumerate((None if cl is None else cl - self.e, None if cr is None else cr + self.e)):
        if room is None:
          tgt = min(self.credit[i], max(self.e if i else -self.e, 0.0))   # unknown: no more than what is in use now
        else:
          tgt = min(max(room - PLAN_SMOOTH_FLOOR_M, 0.0), PLAN_SMOOTH_MAX_M)
        if self.unsure[i]:
          tgt = min(tgt, self.credit[i])
        self.credit[i] += min(max(tgt - self.credit[i], -PLAN_SMOOTH_CREDIT_MPS[1] * dt), PLAN_SMOOTH_CREDIT_MPS[0] * dt)
      # tight lane or unknown line: the tube closes
      known = [x for x in (cl, cr) if x is not None]
      tight = min(max((min(known) - PLAN_SMOOTH_TIGHT_M[0]) / (PLAN_SMOOTH_TIGHT_M[1] - PLAN_SMOOTH_TIGHT_M[0]), 0.0), 1.0) if known else 1.0
      tgt = tight if len(known) == 2 else 0.0
      self.gate_hold = PLAN_SMOOTH_TIGHT_HOLD if tgt < 1.0 else max(self.gate_hold - 1, 0)
      if tgt < self.gate:
        self.gate = max(tgt, self.gate - PLAN_SMOOTH_TIGHT_DOWN * dt)
      elif not self.gate_hold:
        self.gate = min(tgt, self.gate + PLAN_SMOOTH_TIGHT_UP * dt)
      # the allowed offset closes with the weight where a tyre is measured near a line (the offset is then taken back);
      # with an unknown line the smoothing stops and the offset in use dies out by the model's own answer
      if tight < self.room:
        self.room = max(tight, self.room - PLAN_SMOOTH_TIGHT_DOWN * dt)
      else:
        self.room = max(self.room, self.gate)
    lim = [x * self.room for x in self.credit]
    p = self.e + PLAN_SMOOTH_PREDICT_S * self.de
    over_l, over_r = -p - lim[0], p - lim[1]
    over, sg = (over_r, 1.0) if over_r > over_l else (over_l, -1.0)
    if sg * d >= 0.0:
      d *= 1.0 - min(max(over / PLAN_SMOOTH_BAND_M, 0.0), 1.0)
    d = d * self.gate - (sg * min(PLAN_SMOOTH_RETURN * over, PLAN_SMOOTH_RETURN_CAP) if over > 0.0 else 0.0)
    if hand:
      d = 0.0
    elif self.hold:
      d *= 1.0 - self.hold / float(PLAN_SMOOTH_HAND_FRAMES)
    self.de += dt * (d - PLAN_SMOOTH_MODEL_S * self.e - turn_c * self.de)
    self.e += dt * self.de
    if w > 0.0:
      self.tde += dt * (d + added * v2 - PLAN_SMOOTH_MODEL_S * self.te - turn_c * self.tde)
      self.te += dt * self.tde
    out = k + d / v2
    if not (np.isfinite(out) and np.isfinite(self.e) and np.isfinite(self.de) and np.isfinite(self.te) and np.isfinite(self.tde)):
      self.reset()
      return k
    return float(out)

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
