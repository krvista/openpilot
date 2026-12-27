"""Offline side-specific geometry screen. No curb inference and no runtime steering changes."""
from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class Boundary:
  # Distances from the lane centre to the near edge of paint and the nearest curb face, in metres.
  paint: float
  kind: str = 'unknown'
  face: float | None = None

  def __post_init__(self):
    if self.kind not in ('unknown', 'clear', 'curb') or not np.isfinite(self.paint) or self.paint <= 0:
      raise ValueError('invalid boundary')
    if self.kind == 'curb':
      if self.face is None or not np.isfinite(self.face) or self.face <= 0:
        raise ValueError('missing curb face')
    elif self.face is not None:
      raise ValueError('contradictory curb evidence')


def paired_extents(base, trial, half_width, front, rear, reserve):
  """Support of a rectangular envelope toward each side on a fixed-width simulated road."""
  dims = np.array([half_width, front, rear, reserve])
  if not np.isfinite(dims).all() or min(dims[:3]) <= 0 or reserve < 0:
    raise ValueError('invalid envelope')
  t = base['t']
  if (t.ndim != 1 or len(t) < 2 or any(x[k].shape != t.shape or not np.isfinite(x[k]).all()
                                      for x in (base, trial) for k in ('e', 'psi', 'k_road', 't'))
      or not np.allclose(np.diff(t), .01, rtol=0, atol=1e-9)
      or any(not np.array_equal(base[k], trial[k]) for k in ('k_road', 't'))):
    raise ValueError('invalid or unmatched road samples')
  # Shared Taylor remainder bound for signed distance within a smooth, non-overlapping road tube.
  # With |curvature| <= k, the Hessian norm is bounded by k/(1-k*d) up to distance d.
  k = np.max(abs(base['k_road']))
  radius = np.hypot(half_width, max(front, rear))
  d = radius + max(np.max(abs(x['e'])) for x in (base, trial))
  if k*d >= 1.:
    raise ValueError('invalid curvature domain')
  allowance = reserve + .5*k*radius**2/(1.-k*d)

  def extent(x, side):
    heading = side*np.sin(x['psi'])
    return side*x['e'] + half_width*abs(np.cos(x['psi'])) + np.maximum(front*heading, -rear*heading) + allowance

  return {side: (extent(base, side), extent(trial, side)) for side in (-1, 1)}


def check_side(boundary, base, trial):
  """Positive remaining margin is required. Compare each tick before taking extrema."""
  if (base.ndim != 1 or not len(base) or trial.shape != base.shape or not np.isfinite([base, trial]).all()):
    raise ValueError('invalid footprints')
  loss = max(0., float(np.max(trial-base)))
  closest = boundary.paint if boundary.face is None else min(boundary.paint, boundary.face)
  old, new = closest - float(base.max()), closest - float(trial.max())
  # A nanometre is numerical tolerance, never credit toward a physical margin.
  ok = min(old, new) > 1e-9 and (boundary.kind == 'clear' or (boundary.kind == 'curb' and loss <= 1e-9))
  return {'base_mm': old*1000, 'trial_mm': new*1000, 'loss_mm': loss*1000, 'geometry_ok': int(ok)}


def check_road(extents, left, right):
  """Physical sides stay fixed even when an S bend reverses. Unknown evidence cannot clear a run."""
  if extents[-1][0].shape != extents[1][0].shape:
    raise ValueError('unpaired sides')
  a = check_side(left, *extents[-1])
  b = check_side(right, *extents[1])
  return a['geometry_ok'] and b['geometry_ok']
