import tempfile
import unittest
from pathlib import Path
import numpy as np

if __package__:
  from .eps_onset import evaluate as onset
  from .eps_history import examples, evaluate, predict
  from .eps_response import evaluate as contrast
else:
  from eps_onset import evaluate as onset
  from eps_history import examples, evaluate, predict
  from eps_response import evaluate as contrast


def synthetic(seed):
  rng = np.random.default_rng(seed)
  n = 450
  ones = np.ones(n)
  zeros = np.zeros(n)
  u = .15 * rng.standard_normal(n)
  md = .1 * rng.standard_normal(n)
  return dict(T=np.arange(n)*.01, v=100*ones, k_meas=zeros, tx_step_active=2*ones,
              tx_step_angle=u, tx_step_gain=.95*ones, mdps_ang_hold=md, tq_s=zeros,
              tq_eps=np.roll(u-md, 15), rate=zeros, pressed=zeros, lcs=zeros, lb=zeros, rb=zeros)


class TestEpsHistory(unittest.TestCase):
  def test_no_lookahead(self):
    with tempfile.TemporaryDirectory() as folder:
      p = Path(folder) / 'route.npz'
      data = synthetic(1)
      np.savez(p, **data)
      x, y, t = examples(p, 10, causal=True)
      # First forecast is at tick 20, before the injected change at tick 21.
      self.assertEqual(t[0], .2)
      data['pressed'][21:] = 1.
      data['tq_eps'][21:] = 10.
      np.savez(p, **data)
      after, target, _ = examples(p, 10, causal=True)
      np.testing.assert_array_equal(x[0], after[0])
      self.assertEqual(target[0], 10.)
      self.assertNotEqual(y[0], target[0])
      self.assertEqual(len(after), 1)

  def test_segment_gap(self):
    with tempfile.TemporaryDirectory() as folder:
      p = Path(folder) / 'route.npz'
      data = synthetic(7)
      data['T'][200:] += 60.
      np.savez(p, **data)
      _, _, t = examples(p, 14)
      self.assertFalse(np.any((t >= 1.86) & (t < 62.2)))

  def test_history_recovers_delay(self):
    with tempfile.TemporaryDirectory() as folder:
      paths = [Path(folder) / f'route{i}.npz' for i in range(3)]
      for i, p in enumerate(paths):
        np.savez(p, **synthetic(i))
      rows = list(evaluate(paths[:2], paths[2:]))
      self.assertEqual(len(rows), 18)
      for r in rows:
        if r['ticks'] == 10:
          self.assertLess(r['angle'], .1 * r['snapshot'])
      self.assertEqual(len(list(contrast(paths[:2]))), 12)

  def test_one_crossing_counted_once(self):
    with tempfile.TemporaryDirectory() as folder:
      paths = [Path(folder) / f'sample{i}.npz' for i in range(3)]
      for i, p in enumerate(paths):
        data = synthetic(i)
        if i == 2:
          data['tq_s'][260:270] = 90.
        np.savez(p, **data)
      rows = list(onset(paths[:2], paths[2:]))
      test = [r for r in rows if r['train'] == 'pooled' and r['group'] == 'threshold']
      self.assertEqual(len(test), 3)
      for r in test:
        self.assertEqual(r['crossings'], 1)
        self.assertEqual(r['n'], r['ticks'])

  def test_constant_columns(self):
    x = np.ones((200, 35))
    np.testing.assert_allclose(predict(x, np.full(200, 2.), x, 29), 2.)


if __name__ == '__main__':
  unittest.main()
