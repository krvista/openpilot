"""Offline NV12 resampling for paired road-camera replay.

Supply the model's original packed gather indices and its unrounded image
homography, separately for each camera. The pose is relative to the log.
There is no connection to the vehicle or to live inference.
"""
from __future__ import annotations

import numpy as np


def _matrix(value):
  a = np.asarray(value, dtype=np.float64)
  if a.shape != (3, 3) or not np.isfinite(a).all():
    raise ValueError("expected a finite 3x3 matrix")
  return a


def _weights(t):
  # Catmull-Rom weights on four consecutive samples, including the endpoints.
  return (-0.5*t*(1-t)**2, 1-2.5*t*t+1.5*t*t*t, 0.5*t+2*t*t-1.5*t*t*t, -0.5*t*t*(1-t))


def _sample(frame, base, dx, dy, width, height, step, offset, kernel):
  origin = base - offset
  x, y = origin % width // step, origin // width
  ix, iy = np.floor(dx).astype(np.int32), np.floor(dy).astype(np.int32)
  a, b = (dx-ix).astype(np.float32), (dy-iy).astype(np.float32)
  support = (-1, 0, 1, 2) if kernel == "cubic" else (0, 1)
  xs = [np.clip(x+ix+j, 0, width//step-1)*step for j in support]
  ys = [np.clip(y+iy+j, 0, height//step-1)*width+offset for j in support]

  def read(channel):
    if kernel == "cubic":
      wx, wy = _weights(a), _weights(b)
      value = sum(w * sum(q * frame[col+row+channel] for col, q in zip(xs, wx)) for row, w in zip(ys, wy))
      value = np.clip(value, 0, 255)
    else:
      left = frame[ys[0]+xs[0]+channel].astype(np.float32)
      lower = frame[ys[1]+xs[0]+channel].astype(np.float32)
      left += (frame[ys[0]+xs[1]+channel]-left)*a
      lower += (frame[ys[1]+xs[1]+channel]-lower)*a
      value = left+(lower-left)*b
    return np.rint(value).astype(np.uint8)

  return [read(k) for k in range(step)]


class CameraSampler:
  """Warp a flat NV12 buffer into four luma and two chroma planes.

  grid is the model's (6, rows, cols) gather table of byte offsets.
  crop maps unpacked model pixels into unrounded source luma coordinates.
  camera maps device-frame directions to homogeneous source pixels.
  Both crop and camera must correspond to the frame being replayed.
  """

  def __init__(self, width, height, grid, crop, camera):
    if min(width, height) < 2 or width % 2 or height % 2:
      raise ValueError("NV12 needs positive even dimensions")
    self.width, self.height = width, height
    self.camera = _matrix(camera).copy()
    self.inverse = np.linalg.inv(self.camera)
    grid = np.asarray(grid)
    if grid.ndim != 3 or grid.shape[0] != 6 or not grid.size or grid.dtype.kind not in "iu":
      raise ValueError("invalid gather table")
    n = width*height
    if np.any(grid[:4] >= n) or np.any(grid < 0) or np.any(grid[4:] < n) or np.any(grid[4:] >= n+n//2):
      raise ValueError("index outside the correct NV12 plane")
    if np.any(grid[4] % 2) or not np.array_equal(grid[5], grid[4]+1):
      raise ValueError("expected interleaved U,V offsets")
    self.grid = grid.astype(np.intp)
    _, rows, cols = grid.shape
    y, x = np.mgrid[:2*rows, :2*cols]
    u, v, w = [a*x+b*y+c for a, b, c in _matrix(crop)]
    if np.any(np.abs(w) < 1e-9):
      raise ValueError("singular crop")
    u, v = u/w, v/w

    def pack(q):
      return np.stack((q[::2, ::2], q[1::2, ::2], q[::2, 1::2], q[1::2, 1::2])).astype(np.float32)

    self.planes = ((self.grid[:4], 1, 0, pack(u), pack(v)),
                   (self.grid[4], 2, n, u[::2, ::2].astype(np.float32), v[::2, ::2].astype(np.float32)))

  def render(self, frame, rotation, translation, height_m, kernel="linear"):
    """Apply the camera motion from virtual view to recorded view.

    rotation and translation use device axes (forward, right, down).
    Include the camera lever arm in translation. Ground is flat. Distant
    rays above the horizon use rotation only. No disocclusion is modeled.
    """
    if kernel not in ("linear", "cubic"):
      raise ValueError("choose linear or cubic")
    frame = np.asarray(frame)
    if frame.dtype != np.uint8 or frame.ndim != 1 or frame.size != self.width*self.height*3//2:
      raise ValueError("expected one flat uint8 NV12 frame")
    r = _matrix(rotation)
    t = np.asarray(translation, dtype=np.float64)
    if t.shape != (3,) or not np.isfinite(t).all() or not np.isfinite(height_m) or height_m <= max(0., t[2]):
      raise ValueError("invalid pose or camera height")
    if not np.allclose(r.T @ r, np.eye(3), atol=1e-5) or np.linalg.det(r) <= 0:
      raise ValueError("invalid rotation")
    if not np.any(t) and np.array_equal(r, np.eye(3)):
      return frame[self.grid]

    rays = r @ self.inverse
    sky = self.camera @ rays
    ground = sky+np.outer(self.camera @ t, rays[2])/(height_m-t[2])
    out = np.empty_like(self.grid, dtype=np.uint8)
    for base, step, offset, x, y in self.planes:
      above = rays[2, 0]*x + rays[2, 1]*y + rays[2, 2] <= 0

      # Compute a displacement at the physical ray, without rounding the
      # two projections independently. Add it to the *recorded* gather.
      def shift(m, x=x, y=y):
        u, v, w = [a*x+b*y+c for a, b, c in m-np.eye(3)]
        if np.any(np.abs(1+w) < 1e-8):
          raise ValueError("singular projection")
        return (u-x*w)/(1+w), (v-y*w)/(1+w)

      dx, dy = shift(ground)
      if np.any(above):
        ax, ay = shift(sky)
        np.copyto(dx, ax, where=above)
        np.copyto(dy, ay, where=above)
      if not np.isfinite(dx).all() or not np.isfinite(dy).all() or max(np.max(np.abs(dx)), np.max(np.abs(dy))) > 1e6:
        raise ValueError("invalid projected displacement")
      channels = _sample(frame, base, dx/step, dy/step, self.width, self.height, step, offset, kernel)
      if step == 1:
        out[:4] = channels[0]
      else:
        out[4:] = channels
    return out
