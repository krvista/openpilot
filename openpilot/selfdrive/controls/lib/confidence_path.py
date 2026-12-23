"""Confidence-weighted geometry for an opt-in offline Controls instance.

Lateral coordinates in metres and curvature in 1/m are positive to the right.
All inputs come from a single model frame. No CAN, params or actuator access.
"""
from dataclasses import dataclass
import math

import numpy as np


@dataclass(frozen=True)
class TargetPath:
  x: tuple[float, ...]
  model_y: tuple[float, ...]
  target_y: tuple[float, ...]
  lane_weight: float

  def curvature_delta(self) -> float:
    # Small change about the model's planned arc, dy = dk * x^2 / 2.
    # Minimise squared curvature residual at equally spaced preview points.
    return math.fsum(2.0 * (y - m) / (x * x) for x, m, y in zip(self.x, self.model_y, self.target_y, strict=True)) / len(self.x)


def _quality(error: float, good: float, reject: float) -> float:
  return min(1.0, max(0.0, (reject - error) / (reject - good)))


class ConfidencePath:
  """Frame-local fit. The original Controls instance owns filtering and resets."""

  def __init__(self, lane_limit: float = 0.85, *, use_action: bool = False):
    if not 0.0 <= lane_limit <= 1.0:
      raise ValueError("invalid lane weight")
    self.use_action = use_action
    self.lane_limit = lane_limit
    self.last: TargetPath | None = None
    self._frame = None
    self._samples = None
    self._bias = None

  @staticmethod
  def _sample(frame, distance, bias):
    # Also allow standalone use before Controls has populated its geometry cache.
    if frame.lane_preview(distance) is None:
      return None
    xl, yl, xr, yr, xp, yp, _, width = frame._lanes
    try:
      probs = frame.ref.laneLineProbs
      stds = frame.ref.laneLineStds
      if any(not (0.0 <= float(probs[i]) <= 1.0 and 0.0 <= float(stds[i]) < 0.20) for i in (1, 2)):
        return None
      sigma = max(float(stds[1]), float(stds[2]))
    except (AttributeError, IndexError, TypeError, ValueError):
      return None
    if not 2.5 <= width <= 4.6:
      return None
    x = np.linspace(distance * 0.5, distance, 5)
    if any(a[0] > x[0] or a[-1] < distance or not np.all(a[1:] > a[:-1]) for a in (xl, xr, xp)):
      return None
    left = np.interp(x, xl, yl)
    right = np.interp(x, xr, yr)
    widths = right - left
    spread = float(np.max(np.abs(widths / width - 1.0)))
    if not (np.min(widths) >= 2.5 and np.max(widths) <= 4.6 and spread < 0.25):
      return None
    model = np.interp(x, xp, yp)
    diff = (left + right) * 0.5 + bias - model
    # Conflicting paths can be intentional, e.g. a fork or a vehicle to pass.
    quality = (_quality(sigma, 0.10, 0.20) * _quality(spread, 0.06, 0.25)
               * _quality(float(np.max(np.abs(diff))), 0.30, 0.85))
    return tuple(x.tolist()), tuple(model.tolist()), tuple(diff.tolist()), quality

  def plan(self, frame, distance: float, weight: float, bias: float, *,
           action: float = 0.0, local_fit: tuple[float, float, float] | None = None,
           local_weight: float = 0.0, arm: float = 0.0) -> TargetPath | None:
    """Hold preview distance at first eligible speed per frame, recompute authority per tick.

    Normal and unreleased evaluations share geometry for Phase 183.
    """
    if not math.isfinite(distance) or distance < 10.0 or not math.isfinite(bias):
      return None
    if frame is not self._frame or bias != self._bias:
      self._bias = bias
      self._frame = frame
      self._samples = self._sample(frame, distance, bias)
    if self._samples is None or not 0.0 <= weight <= 1.0:
      return None
    x, model, diff, quality = self._samples
    # weight already accounts for both lane probabilities, speed and avoidance.
    q = self.lane_limit * quality * weight
    if self.use_action:
      if local_fit is None or not all(math.isfinite(a) for a in (*local_fit, action, arm)) or not 0.0 <= local_weight <= 1.0:
        return None
      # The direct model action can differ from its predicted positions.
      # At the near end use the commanded arc and lane tangent at the axle.
      # At the far end retain the predictions, changing both references together.
      offset, heading, curvature = local_fit
      arc = tuple(0.5 * action * d * d for d in x)
      lane = tuple(offset + bias + (heading - arm * curvature) * d + 0.5 * curvature * d * d for d in x)
      mix = tuple(local_weight * (x[-1] - d) / (x[-1] - x[0]) for d in x)
      model = tuple(m + a * (k - m) for m, a, k in zip(model, mix, arc, strict=True))
      diff = tuple(e + a * (y - k - e) for e, a, y, k in zip(diff, mix, lane, arc, strict=True))
    return TargetPath(x, model, tuple(m + q * d for m, d in zip(model, diff, strict=True)), q)
