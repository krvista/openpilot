"""Phase 131: per-ignition MDPS zero offset b = median(STEERING_ANGLE_2 - steeringAngleDeg + twist x torque) on near-straight,
still, hands-off frames. LOG ONLY (see CarControllerParams.MDPS_ZERO_* in values.py for the design record)."""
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
