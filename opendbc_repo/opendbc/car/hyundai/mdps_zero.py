"""Phase 131: per-ignition MDPS zero offset b = median(STEERING_ANGLE_2 - steeringAngleDeg + twist x torque) on near-straight,
still, hands-off frames - MdpsZeroOffset, LOG ONLY (see CarControllerParams.MDPS_ZERO_* in values.py for the design record).
Phase 155: MdpsZeroFast, the fast per-ignition estimate the wire compensation uses (values.py MDPS_ZERO_FAST_* /
MDPS_ZERO_COMP_*); both live in the CarState instance only and never read or write a stored value."""
import math

from opendbc.car.hyundai.values import CarControllerParams as P


class MdpsZeroOffset:
  def __init__(self):
    self.nbins = int(round(2.0 * P.MDPS_ZERO_RANGE_DEG / P.MDPS_ZERO_BIN_DEG)) + 1
    self.hist = [0] * self.nbins
    self.n = 0
    self.b = 0.0
    self.valid = False
    self._quiet = 0          # frames since the driver last held / pressed the wheel
    self._since = 0          # samples since the median was last computed

  def sample_ok(self, v_ego, angle, rate, tq, pressed, hod, a_ego):
    """True when this frame may be learned from (updates the hands-quiet counter)."""
    held = bool(pressed) or not math.isfinite(tq) or abs(tq) > P.MDPS_ZERO_MAX_TQ or (1 <= hod <= 4)
    self._quiet = 0 if held else min(self._quiet + 1, 10 ** 6)
    return (self._quiet >= P.MDPS_ZERO_QUIET_FRAMES and math.isfinite(v_ego) and v_ego >= P.MDPS_ZERO_MIN_MS
            and math.isfinite(angle) and abs(angle) <= P.MDPS_ZERO_MAX_ANGLE_DEG
            and math.isfinite(rate) and abs(rate) <= P.MDPS_ZERO_MAX_RATE_DPS
            and math.isfinite(a_ego) and abs(a_ego) <= P.MDPS_ZERO_MAX_ACCEL)

  def update(self, mdps_angle, angle, rate, tq, pressed, hod, v_ego, a_ego):
    """One 100 Hz frame. Returns (b deg, n samples, valid)."""
    if not P.MDPS_ZERO_LEARN:
      return 0.0, 0, False
    if self.sample_ok(v_ego, angle, rate, tq, pressed, hod, a_ego) and math.isfinite(mdps_angle):
      x = mdps_angle - angle + P.MDPS_ZERO_TWIST_DEG_PER_NM * tq
      if abs(x) <= P.MDPS_ZERO_RANGE_DEG:
        i = int(math.floor((x + P.MDPS_ZERO_RANGE_DEG) / P.MDPS_ZERO_BIN_DEG + 0.5))
        self.hist[min(max(i, 0), self.nbins - 1)] += 1
        self.n += 1
        self._since += 1
        if self._since >= P.MDPS_ZERO_UPDATE_FRAMES or self.n == 1:
          self._since = 0
          self.b = self.median()
          self.valid = self.n >= P.MDPS_ZERO_MIN_N
    return self.b, self.n, self.valid

  def median(self):
    """Grouped median of the histogram (bin i covers [c_i - w/2, c_i + w/2), c_i = -RANGE + i w)."""
    if self.n == 0:
      return 0.0
    half = 0.5 * self.n; cum = 0
    w = P.MDPS_ZERO_BIN_DEG
    for i, f in enumerate(self.hist):
      if f and cum + f >= half:
        lo = -P.MDPS_ZERO_RANGE_DEG + i * w - 0.5 * w
        return lo + (half - cum) / f * w
      cum += f
    return 0.0


def _grouped_median(hist, n, lo_edge, w):
  """Grouped median of a histogram whose bin i covers [lo_edge + i w, lo_edge + (i + 1) w) (interpolated in the bin)."""
  if n <= 0:
    return 0.0
  half = 0.5 * n
  cum = 0
  for i, f in enumerate(hist):
    if f and cum + f >= half:
      return lo_edge + i * w + (half - cum) / f * w
    cum += f
  return 0.0


class MdpsZeroFast:
  """Phase 155 (report §191): the fast per-ignition MDPS zero offset used by the wire compensation (values.py
  MDPS_ZERO_FAST_* / MDPS_ZERO_COMP_*). Per CarState instance, i.e. per ignition: it starts at target 0 and never reads
  or writes a stored value. update() returns (target c deg, estimate b_hat deg, confidence blocks nb)."""

  def __init__(self):
    w = P.MDPS_ZERO_FAST_BIN_DEG
    self.nbins = int(round(2.0 * P.MDPS_ZERO_RANGE_DEG / w)) + 1
    self.lo_edge = -P.MDPS_ZERO_RANGE_DEG - 0.5 * w        # bin i is centred on -RANGE + i w
    self.hist = [0] * self.nbins
    self.hist_act = [0] * self.nbins
    self.n = 0                 # accepted samples (all frames)
    self.n_act = 0             # accepted samples on MDPS-active frames (A1)
    self.b_all = 0.0
    self.b_act = 0.0
    self.nb = 0                # 1-s blocks with >= MDPS_ZERO_FAST_BLOCK_MIN accepted samples
    self.target = 0.0
    self.b_hat = 0.0
    self._quiet = 0
    self._frame = 0
    self._block = 0
    self._block_n = 0
    self._since = 0
    self._since_act = 0

  def margin(self, nb: int) -> float:
    """Half the pooled p95 error at nb blocks (floored at the last table entry), monotone."""
    xs, ys = P.MDPS_ZERO_FAST_MARGIN_BLOCKS, P.MDPS_ZERO_FAST_MARGIN_DEG
    if nb <= xs[0]:
      return ys[0]
    for i in range(1, len(xs)):
      if nb <= xs[i]:
        return ys[i - 1] + (ys[i] - ys[i - 1]) * (nb - xs[i - 1]) / (xs[i] - xs[i - 1])
    return ys[-1]

  def sample(self, mdps_angle, angle, rate, tq, pressed, hod, v_ego, a_ego, mdps_tq, steer_ratio, wheelbase):
    """The corrected sample y of this frame, or None when the frame is not learned from (updates the quiet counter)."""
    held = bool(pressed) or not math.isfinite(tq) or abs(tq) > P.MDPS_ZERO_FAST_MAX_TQ
    self._quiet = 0 if held else min(self._quiet + 1, 10 ** 6)
    if self._quiet < P.MDPS_ZERO_FAST_QUIET_FRAMES:
      return None
    if P.MDPS_ZERO_FAST_HOD_GRIP_GATE and 3 <= hod <= 4:
      return None
    if not all(math.isfinite(x) for x in (mdps_angle, angle, rate, v_ego, a_ego, mdps_tq)):
      return None
    if (v_ego * 3.6 < P.MDPS_ZERO_FAST_MIN_KPH or abs(a_ego) > P.MDPS_ZERO_MAX_ACCEL
        or abs(rate) > P.MDPS_ZERO_FAST_MAX_RATE_DPS or abs(angle) > P.MDPS_ZERO_FAST_MAX_ANGLE_DEG):
      return None
    ay = v_ego ** 2 * math.tan(math.radians(angle) / max(steer_ratio, 1.0)) / max(wheelbase, 1.0)
    if abs(ay) > P.MDPS_ZERO_FAST_MAX_LAT_ACCEL:
      return None
    y = (mdps_angle - angle + P.MDPS_ZERO_TWIST_DEG_PER_NM * tq - P.MDPS_ZERO_FAST_MOTOR_DEG_PER_NM * mdps_tq
         + P.MDPS_ZERO_FAST_OFFSET_DEG)
    return y if abs(y) <= P.MDPS_ZERO_RANGE_DEG else None

  def update(self, mdps_angle, angle, rate, tq, pressed, hod, v_ego, a_ego, mdps_tq, mdps_active,
             steer_ratio, wheelbase):
    """One 100 Hz frame (mdps_active: 0xEA LKA_ANGLE_ACTIVE == 2, the MDPS follows the wire)."""
    if not P.MDPS_ZERO_FAST_LEARN:
      return 0.0, 0.0, 0
    blk = self._frame // P.MDPS_ZERO_FAST_BLOCK_FRAMES
    self._frame += 1
    if blk != self._block:
      self._block, self._block_n = blk, 0
    y = self.sample(mdps_angle, angle, rate, tq, pressed, hod, v_ego, a_ego, mdps_tq, steer_ratio, wheelbase)
    if y is None:
      return self.target, self.b_hat, self.nb
    w = P.MDPS_ZERO_FAST_BIN_DEG
    i = min(max(int(math.floor((y - self.lo_edge) / w)), 0), self.nbins - 1)
    self.hist[i] += 1
    self.n += 1
    self._since += 1
    self._block_n += 1
    if self._block_n == P.MDPS_ZERO_FAST_BLOCK_MIN:
      self.nb += 1
    changed = False
    if self._since >= P.MDPS_ZERO_FAST_UPDATE_SAMPLES or self.n == 1:
      self._since = 0
      self.b_all = _grouped_median(self.hist, self.n, self.lo_edge, w)
      changed = True
    if P.MDPS_ZERO_FAST_ACT and mdps_active:
      self.hist_act[i] += 1
      self.n_act += 1
      self._since_act += 1
      if self._since_act >= P.MDPS_ZERO_FAST_UPDATE_SAMPLES or self.n_act == 1:
        self._since_act = 0
        self.b_act = _grouped_median(self.hist_act, self.n_act, self.lo_edge, w)
        changed = True
    if changed:
      self._recompute()
    return self.target, self.b_hat, self.nb

  def _recompute(self) -> None:
    b = self.b_all
    shrunk = math.copysign(max(abs(b) - self.margin(self.nb), 0.0), b) if self.nb >= P.MDPS_ZERO_FAST_MIN_BLOCKS else 0.0
    wa = 0.0
    if P.MDPS_ZERO_FAST_ACT:
      n0, n1 = P.MDPS_ZERO_FAST_ACT_W_N
      wa = min(max((self.n_act - n0) / max(n1 - n0, 1), 0.0), 1.0)
    c = wa * self.b_act + (1.0 - wa) * shrunk
    lim = P.MDPS_ZERO_COMP_MAX_DEG
    self.target = min(max(c, -lim), lim)
    self.b_hat = wa * self.b_act + (1.0 - wa) * b
