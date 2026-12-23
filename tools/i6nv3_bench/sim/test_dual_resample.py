"""Run with: python -m unittest discover -s tools/i6nv3_bench/sim -p test_dual_resample.py"""
import unittest

import numpy as np

if __package__:
  from .dual_resample import CameraSampler
else:
  from dual_resample import CameraSampler


def grid(width, height):
  y = np.arange(width*height).reshape(height, width)
  u = width*height + y[:height//2, ::2]
  return np.stack((y[::2, ::2], y[1::2, ::2], y[::2, 1::2], y[1::2, 1::2], u, u+1))


def measure():
  """Known subpixel translation, sampled at a fixed point in the light field."""
  height, width = 72, 136
  y, x = np.mgrid[:height, :width]
  table = grid(width, height)[:, 2:-2, 2:-2]
  cam = CameraSampler(width, height, table, [[1., 0., 4.], [0., 1., 4.], [0., 0., 1.]], np.eye(3))
  results = {kernel: [] for kernel in ("nearest", "linear", "cubic")}
  for frequency in (0.03, 0.12, 0.24, 0.36):
    def light(x, y, f=frequency):
      return 126 + 60*np.sin(2*np.pi*f*(0.8*x+0.6*y)+0.71) + 32*np.cos(2*np.pi*f*(0.9*y-0.3*x)+0.13)

    frame = np.zeros(width*height*3//2, dtype=np.uint8)
    frame[:width*height] = np.rint(light(x, y)).ravel()
    sx, sy = table[:4] % width, table[:4] // width
    for amplitude in (0.01, 0.1, 0.45, 0.75):
      errors = {name: [] for name in results}
      for t in np.linspace(0, 4*np.pi, 61):
        dx, dy = amplitude*np.sin(t), amplitude*np.cos(t)
        ideal = light(sx+dx, sy+dy)
        near = np.rint(sx+dx).astype(int) + width*np.rint(sy+dy).astype(int)
        errors["nearest"].append(frame[near]-ideal)
        for name in ("linear", "cubic"):
          output = cam.render(frame, np.eye(3), [dx, dy, 0.], 1., name)
          errors[name].append(output[:4]-ideal)
      for name, e in errors.items():
        results[name].append([np.mean(np.square(e)), np.mean(np.diff(e, axis=0)**2)])
  return {name: np.sqrt(np.mean(values, axis=0)) for name, values in results.items()}


class TestCameraSampler(unittest.TestCase):
  def setUp(self):
    self.w, self.h = 16, 12
    self.grid = grid(self.w, self.h)
    self.frame = np.arange(288).astype(np.uint8)
    self.eye = np.eye(3)
    self.cam = CameraSampler(self.w, self.h, self.grid, self.eye, self.eye)

  def test_identity(self):
    for k in ("linear", "cubic"):
      result = self.cam.render(self.frame, self.eye, [0, 0, 0], 1.3, k)
      np.testing.assert_array_equal(result, self.frame[self.grid])

  def test_edges_and_chroma(self):
    for k in ("linear", "cubic"):
      for step in (2, -2):
        result = self.cam.render(self.frame, self.eye, [step, 0., 0.], 1., k)
        for ch in range(6):
          p = self.grid[ch]
          width = self.w
          col = np.clip(p % width + step, 0, width-1)
          if ch >= 4:
            col = (col // 2)*2 + (ch-4)
          np.testing.assert_array_equal(result[ch], self.frame[p//width*width+col])

  def test_half_pixel(self):
    frame = self.frame.copy()
    frame[:192] = np.tile(8*np.arange(16), 12)
    for k in ("linear", "cubic"):
      out = self.cam.render(frame, self.eye, [0.5, 0., 0.], 1., k)
      np.testing.assert_array_equal(out[:4, :, 1:-1], frame[self.grid[:4, :, 1:-1]]+4)

  def test_horizon(self):
    # z is proportional to row-5, so translation cannot affect rows 0..5.
    cam = CameraSampler(16, 12, self.grid, self.eye, np.linalg.inv([[1., 0., 0.], [0., 1., 0.], [0., 1., -5.]]))
    reference = self.frame[self.grid]
    for kernel in ("linear", "cubic"):
      out = cam.render(self.frame, self.eye, [1., 0., 0.], 1., kernel)
      np.testing.assert_array_equal(out[:, :3], reference[:, :3])
      self.assertTrue(np.any(out[:4, 3:] != reference[:4, 3:]))

  def test_invalid_data(self):
    with self.assertRaises(ValueError):
      self.cam.render(self.frame[:-1], self.eye, [0, 0, 0], 1.)
    with self.assertRaises(ValueError):
      self.cam.render(self.frame, self.eye, [np.nan, 0, 0], 1.)
    with self.assertRaises(ValueError):
      self.cam.render(self.frame, self.eye, [0, 0, 1], 1.)
    with self.assertRaises(ValueError):
      self.cam.render(self.frame, -self.eye, [0, 0, 0], 1.)
    with self.assertRaises(ValueError):
      CameraSampler(16, 12, self.grid[::-1], self.eye, self.eye)

  def test_known_translation(self):
    results = measure()
    print("RMS of intensity and inter-frame change errors", results)
    self.assertTrue(np.all(results["linear"] < results["nearest"]))
    self.assertTrue(np.all(results["cubic"] < results["linear"]))


if __name__ == "__main__":
  unittest.main()
