"""i6n Phase 151 (report §185, t209): slip / understeer guard for rain mode.

The car turns less than its wheel angle says: the yaw-rate curvature (yaw / v) falls well below the wheel-angle
curvature (vehicle model, live steer ratio / offset / roll) while the lateral demand is real. Computed always (rain or
not, so dry false positives show in the logs) and published as CarControlSP.slipHoldSide; the car controller acts on it
only in rain mode (opendbc hyundai values.py RAIN_SLIP_HOLD): the sent wire does not move further out on the held side.
Nothing else reads it - no alert, no hands-off warning, no change to the request.

Rule (constants below; calibration report §185, 72 routes 93..e4, 11.5 h dry / 1.75 h rain lateral-active):
  k_yaw_s = box mean over RAIN_SLIP_SMOOTH_S of yaw_rate / v
  k_ang_s = box mean over RAIN_SLIP_SMOOTH_S of the wheel-angle curvature RAIN_SLIP_ANG_LAG_S earlier (yaw lags ~0.1 s)
  k_req_d = the request RAIN_SLIP_REQ_LAG_S earlier (the request leads the car by ~1 s)
  ref = min(|k_ang_s|, |k_req_d|) with the same sign (else nothing counts); ratio = k_yaw_s * sgn / ref,
  deficit = v^2 (ref - k_yaw_s * sgn)
  trigger: for RAIN_SLIP_PERSIST_S in a row v >= RAIN_SLIP_MIN_KPH, v^2 |k_ang_s| and v^2 ref >= RAIN_SLIP_MIN_ACC,
           ratio < RAIN_SLIP_RATIO, deficit >= RAIN_SLIP_MIN_DEFICIT, no press, no lane change, yaw valid and fresh
  release: ratio >= RAIN_SLIP_RELEASE_RATIO for RAIN_SLIP_RELEASE_S, v^2 |k_ang_s| < RAIN_SLIP_RELEASE_ACC, a press, a lane
           change, yaw invalid / stale, v < RAIN_SLIP_MIN_KPH, or RAIN_SLIP_MAX_HOLD_S held (design check B4)
  re-arm: after a release, only once ratio >= RAIN_SLIP_RELEASE_RATIO has held RAIN_SLIP_REARM_S (or no demand)
  engage: 0 until lateral has been active RAIN_SLIP_ENGAGE_S and the request buffer holds lateral-active data; every
          buffer is reset while lateral is inactive (B4)
Output: the held side in the steeringAngleDeg sign (controlsd's curvature has the opposite sign): +1 / -1, 0 = none.
Kill: RAIN_SLIP_RATIO = 0.0 (never triggers).
"""
import math
from collections import deque

RAIN_SLIP_RATIO = 0.70
RAIN_SLIP_RELEASE_RATIO = 0.85
RAIN_SLIP_RELEASE_S = 0.3
RAIN_SLIP_MIN_ACC = 1.0          # m/s^2, both v^2 |k_ang| and v^2 ref
RAIN_SLIP_RELEASE_ACC = 0.7
RAIN_SLIP_MIN_DEFICIT = 0.4      # m/s^2
RAIN_SLIP_PERSIST_S = 0.5
RAIN_SLIP_MIN_KPH = 30.0
RAIN_SLIP_SMOOTH_S = 0.3
RAIN_SLIP_ANG_LAG_S = 0.1
RAIN_SLIP_REQ_LAG_S = 1.0
RAIN_SLIP_MAX_HOLD_S = 1.5       # B4: a hold never lasts longer (sustained understeer / a false trigger)
RAIN_SLIP_REARM_S = 1.0          # B4: ratio back >= RAIN_SLIP_RELEASE_RATIO this long before a new trigger
RAIN_SLIP_ENGAGE_S = 1.0         # B4: lateral active this long (and the buffers filled) before any output
RAIN_SLIP_YAW_MAX_AGE_S = 0.075  # R10: the yaw message (20 Hz) no older than this (1.5 periods)


class _Box:
  """causal box mean over n samples; any non-finite sample in the window makes it invalid"""
  def __init__(self, n):
    self.n = max(int(n), 1)
    self.q = deque()
    self.s = 0.0
    self.bad = 0

  def push(self, x):
    ok = math.isfinite(x)
    self.q.append(x if ok else None)
    if ok:
      self.s += x
    else:
      self.bad += 1
    if len(self.q) > self.n:
      y = self.q.popleft()
      if y is None:
        self.bad -= 1
      else:
        self.s -= y

  def value(self):
    if len(self.q) < self.n or self.bad > 0:
      return math.nan
    return self.s / self.n


class RainSlipGuard:
  def __init__(self, dt=0.01):
    self.dt = dt
    self.reset()

  def reset(self):
    dt = self.dt
    self.ky = _Box(round(RAIN_SLIP_SMOOTH_S / dt))
    self.ka = _Box(round(RAIN_SLIP_SMOOTH_S / dt))
    self.ka_lag = deque(maxlen=max(int(round(RAIN_SLIP_ANG_LAG_S / dt)), 1) + 1)
    self.kr_lag = deque(maxlen=max(int(round(RAIN_SLIP_REQ_LAG_S / dt)), 1) + 1)
    self.engaged = 0
    self.run = 0            # frames the trigger condition has held
    self.on = False
    self.side = 0
    self.on_frames = 0
    self.rel = 0            # frames ratio >= release ratio while on
    self.armed = True
    self.rearm = 0          # frames ratio >= release ratio (or no demand) while not armed
    self.ratio = math.nan   # telemetry
    self.deficit = math.nan
    self.triggers = 0

  def update(self, v, k_ang, yaw_rate, yaw_ok, k_req, pressed, lane_change, lat_active) -> int:
    """v m/s, k_ang = controlsd curvature from the wheel angle (1/m), yaw_rate rad/s (calibrated z, same sign as k_ang),
    yaw_ok = the yaw source valid and fresh, k_req = the request (1/m). Returns the held side (wheel-angle sign) or 0."""
    if not lat_active:
      if self.engaged or self.on:
        self.reset()
      return 0
    self.engaged = min(self.engaged + 1, 10 ** 6)
    v = float(v) if math.isfinite(v) else 0.0
    yaw_ok = bool(yaw_ok) and math.isfinite(yaw_rate) and v > 1.0
    self.ky.push(yaw_rate / v if yaw_ok else math.nan)
    self.ka_lag.append(float(k_ang) if math.isfinite(k_ang) else math.nan)
    self.ka.push(self.ka_lag[0])
    self.kr_lag.append(float(k_req) if math.isfinite(k_req) else math.nan)
    kys, kas = self.ky.value(), self.ka.value()
    krd = self.kr_lag[0] if len(self.kr_lag) == self.kr_lag.maxlen else math.nan
    ready = (RAIN_SLIP_RATIO > 0.0 and self.engaged * self.dt >= RAIN_SLIP_ENGAGE_S
             and len(self.kr_lag) == self.kr_lag.maxlen)
    valid = yaw_ok and math.isfinite(kys) and math.isfinite(kas) and math.isfinite(krd)
    v2 = v * v
    demand = v2 * abs(kas) if math.isfinite(kas) else 0.0
    ratio = deficit = math.nan
    ref = 0.0
    if valid and kas != 0.0:
      sgn = 1.0 if kas > 0.0 else -1.0
      if krd * sgn > 0.0:
        ref = min(abs(kas), abs(krd))
        if ref > 1e-9:
          ratio = kys * sgn / ref
          deficit = v2 * (ref - kys * sgn)
    self.ratio, self.deficit = ratio, deficit
    blocked = pressed or lane_change or not valid or v * 3.6 < RAIN_SLIP_MIN_KPH or not ready
    # re-arm after a release: the yaw back with the wheel (or no real demand) for RAIN_SLIP_REARM_S
    if not self.armed and not self.on:
      good = (math.isfinite(ratio) and ratio >= RAIN_SLIP_RELEASE_RATIO) or demand < RAIN_SLIP_RELEASE_ACC
      self.rearm = self.rearm + 1 if (good and valid) else 0
      if self.rearm * self.dt >= RAIN_SLIP_REARM_S - 1e-9:
        self.armed, self.rearm = True, 0
    if self.on:
      self.on_frames += 1
      self.rel = self.rel + 1 if (math.isfinite(ratio) and ratio >= RAIN_SLIP_RELEASE_RATIO) else 0
      if (blocked or demand < RAIN_SLIP_RELEASE_ACC or self.rel * self.dt >= RAIN_SLIP_RELEASE_S - 1e-9
          or self.on_frames * self.dt >= RAIN_SLIP_MAX_HOLD_S - 1e-9):
        self.on, self.side, self.on_frames, self.rel = False, 0, 0, 0
        self.armed, self.rearm, self.run = False, 0, 0
      return self.side
    cond = (not blocked and self.armed and math.isfinite(ratio) and demand >= RAIN_SLIP_MIN_ACC
            and v2 * ref >= RAIN_SLIP_MIN_ACC and ratio < RAIN_SLIP_RATIO and deficit >= RAIN_SLIP_MIN_DEFICIT)
    self.run = self.run + 1 if cond else 0
    if self.run * self.dt >= RAIN_SLIP_PERSIST_S - 1e-9:
      self.on, self.on_frames, self.rel, self.run = True, 0, 0, 0
      self.side = -1 if kas > 0.0 else 1        # wheel-angle sign: controlsd's curvature has the opposite sign
      self.triggers += 1
    return self.side
