"""Phase 130: factory-camera one-sided mismatch flag (report §152, t173 lens r2_lineswap gate F).

Route c7 12-05 00:49:12-21: the model's LEFT inner line migrated outward (std 0.34-0.84, model lane 3.5-4.4 m wide) while
the factory camera (FR_CMR_03_50ms 0x1B5, ECAN) kept the lane at 3.0-3.2 m and its RIGHT line agreed with the model's
within 0.06 m. The lane-centre terms followed the wrong centre (-0.13..-0.28e-3 to the left against the plan's
+0.1..+0.3e-3), the car drifted 0.4 m left and the driver pressed (-391 Nm at 00:49:21.3). 1.54e-3 s of the 1.81e-3 s
lane-term integral of that episode came after the moment this flag latches.

Flag: both factory lines usable (quality >= FCAM_Q_MIN, FCAM_ABS_M[0] < |y| < FCAM_ABS_M[1]: 1.99 is the camera's clip),
both model inner lines >= MODEL_P_MIN, and on ONE side the model line lies more than BAD_M OUTSIDE the factory line
(left: model y < factory y - BAD_M; right: model y > factory y + BAD_M, i.e. the model lane is the wider one) while on the
other side the two agree within GOOD_M - for ON_S without a break. Once latched it holds while the factory camera cannot
judge (a clipped / weak line) as long as the model lane stays HOLD_WIDEN_M wider than its own clean width (3 s average of
frames with both lines >= REF_P and std < REF_STD); it ends when the two cameras agree on both sides again or the model
lane is back to its clean width. Signs as the model: y + = right.

LOG ONLY with the shipped values: controlsState.laneOneSide / laneOneSideErrLeftM / laneOneSideErrRightM. The weight
(1 -> 0 at once while latched, back over RELEASE_S) multiplies the lane-centre terms only when controlsd's
LANE_ONESIDE_GATE is True (shipped False). Caveats: rare (15 episodes / 27 s with op steering above 40 km/h in 298
op-min over 26 routes), and the factory camera is both trigger and judge - route b6 has two episodes (T2025.0, T6041.4)
where the flag would remove a term that pointed toward the factory centre.
"""
import math

DT = 0.01
FCAM_Q_MIN = 2
FCAM_ABS_M = (0.3, 1.99)
MODEL_P_MIN = 0.5
BAD_M = 0.4
GOOD_M = 0.15
ON_S = 0.3
HOLD_WIDEN_M = 0.25
RELEASE_S = 1.5
REF_P = 0.8
REF_STD = 0.15
REF_TAU_S = 3.0


def fcam_usable(fl, fr, ql, qr):
  return (ql >= FCAM_Q_MIN and qr >= FCAM_Q_MIN and math.isfinite(fl) and math.isfinite(fr)
          and FCAM_ABS_M[0] < abs(fl) < FCAM_ABS_M[1] and FCAM_ABS_M[0] < abs(fr) < FCAM_ABS_M[1])


class LaneOneSideGate:
  """update() once per 100 Hz frame; .latched (the flag), .err_l / .err_r (model - factory line, m; nan = not usable),
  .weight (1 = lane terms in full)."""

  def __init__(self, dt=DT):
    self.dt = dt
    self.reset()

  def reset(self):
    self.latched = False
    self.cnt = 0
    self.wref = None
    self.weight = 1.0
    self.err_l = float('nan')
    self.err_r = float('nan')

  def update(self, yl, yr, pl, pr, sl, sr, fl, fr, ql, qr):
    """yl / yr model inner lines at the car (m, + right), pl / pr their probabilities, sl / sr their stds; fl / fr the
    factory lines (m, same sign), ql / qr their qualities (-1 = unknown / stale). Returns the weight."""
    model_ok = all(math.isfinite(x) for x in (yl, yr, pl, pr, sl, sr))
    if not model_ok:
      self.cnt = 0; self.latched = False; self.err_l = self.err_r = float('nan')
      self.weight += self.dt / (RELEASE_S + self.dt) * (1.0 - self.weight)
      return self.weight
    pmin = min(pl, pr); w0 = yr - yl
    if pmin > REF_P and max(sl, sr) < REF_STD and not self.latched:
      self.wref = w0 if self.wref is None else self.wref + self.dt / (REF_TAU_S + self.dt) * (w0 - self.wref)
    fok = fcam_usable(fl, fr, ql, qr)
    hit = False
    if fok:
      self.err_l, self.err_r = yl - fl, yr - fr
      if pmin >= MODEL_P_MIN:
        el, er = self.err_l, self.err_r
        hit = (el < -BAD_M and abs(er) < GOOD_M) or (er > BAD_M and abs(el) < GOOD_M)   # outward only: model lane wider
    else:
      self.err_l = self.err_r = float('nan')
    self.cnt = self.cnt + 1 if hit else 0
    if self.cnt * self.dt >= ON_S - 1e-9:
      self.latched = True
    if self.latched and not hit:
      if fok and pmin >= MODEL_P_MIN and abs(self.err_l) < GOOD_M and abs(self.err_r) < GOOD_M:
        self.latched = False
      elif self.wref is None or w0 - self.wref < HOLD_WIDEN_M:
        self.latched = False
    if self.latched:
      self.weight = 0.0
    else:
      self.weight += self.dt / (RELEASE_S + self.dt) * (1.0 - self.weight)
    return self.weight
