import unittest
import numpy as np

if __package__:
  from .phase_response import MODES, detect, estimate, replay
else:
  from phase_response import MODES, detect, estimate, replay


def sample(n=200):
  t = (np.arange(n) - 199) / 100
  command = .2 * np.cos(2 * np.pi * .7 * (t - .21))
  return dict(command=command, mdps=command.copy(), curvature=np.zeros(n), valid=np.ones(n),
              wire=np.full(n, .4), wheel=command.copy(), gain=np.ones(n), eligible=np.ones(n))


class TestResponse(unittest.TestCase):
  def test_phase(self):
    d = sample()
    def signal():
      return detect(*(d[k] for k in ('command', 'mdps', 'curvature', 'valid')))
    np.testing.assert_allclose(signal(), [.2, .04], atol=1e-12)
    d['mdps'] *= -1
    self.assertIsNone(signal())
    d['mdps'][:] = 0
    self.assertIsNone(signal())
    d['mdps'] = np.cos(.9 * 2 * np.pi * np.arange(200) / 100)
    self.assertIsNone(signal())

  def test_missing_and_curves(self):
    for key, value in [('valid', 0), ('curvature', np.nan), ('command', np.nan),
                       ('wheel', np.nan), ('wire', np.inf), ('eligible', 0), ('gain', .84)]:
      d = sample()
      d[key][-1] = value
      self.assertEqual(replay(d, 'energy'), [])
    for key, value in [('curvature', .001), ('valid', 0)]:
      d = sample()
      d[key][:25] = value
      self.assertFalse(replay(d, 'lite'))

  def test_boundaries(self):
    d = sample()
    self.assertEqual(replay(d, 'lite')[0][:2], (199, .012))
    d['wire'][-2] -= .1
    self.assertFalse(replay(d, 'lite'))
    self.assertEqual(estimate('alternating', (.1, .04), .3, .3, 0., 0., -.001, .001), 0.)
    self.assertEqual(estimate('energy', (.1, .001), .3, .3, 0., 0., 0., 0.), .004)
    self.assertEqual(estimate('neutrality', (.1, .04), .3, .3, 0., 0., 0., 0.), .004)
    self.assertEqual(estimate('lite', (.1, .04), .3, .3, 0., 0., 0., .024), 0.)
    self.assertEqual(estimate('lite', (.1, .04), .3, .3, 0., .4, 0., 0.), 0.)

  def test_history_and_direction(self):
    for mode in MODES:
      d = sample(1000)
      d['wire'] = .4 * np.sign(d['command'])
      result = replay(d, mode)
      self.assertGreater(len(result), 1)
      prefix = {key: x[:400] for key, x in d.items()}
      self.assertEqual([r for r in result if r[0] < 400], replay(prefix, mode))
      for key in ('command', 'mdps', 'wheel', 'wire'):
        d[key] *= -1
      np.testing.assert_allclose(replay(d, mode), [(i, r, -s, t) for i, r, s, t in result])
      self.assertTrue(all(j[0] - i[0] >= 20 for i, j in zip(result, result[1:])))
      for _, r, s, t in result:
        self.assertIn(r, (.004, .008, .012))
        self.assertLess(abs(s), .00201 if mode == 'neutrality' else .00601)
        self.assertLessEqual(t, .025)

  def test_format(self):
    d = sample()
    d['valid'] = np.zeros(10)
    with self.assertRaises(ValueError):
      replay(d, 'lite')
    with self.assertRaises(ValueError):
      replay(sample(), 'unknown')
    self.assertFalse(replay(sample(199), 'lite'))


if __name__ == '__main__':
  unittest.main()
