import unittest

from tools.i6nv3_bench.phase246_release import audit


def samples():
  return [dict(log_s=i / 100, torque_raw=0, pressed=0, handFlags=0, blink=0,
               active=1, gain=.2 if i else 0.) for i in range(12)]


class TestRelease(unittest.TestCase):
  def test_continuity(self):
    rows = samples()
    rows[-1]['active'] = 0
    self.assertEqual(audit(rows, 0), dict(first_positive_ms=10, sustained_ms=10,
                                         drops_below_20=1, peak_gain_step=.2, stop='end'))

  def test_interruptions(self):
    for key, value, reason in [('torque_raw', -180, 'effort'), ('torque_raw', 180, 'effort'),
                               ('pressed', 1, 'effort'), ('handFlags', 2, 'effort'),
                               ('blink', 1, 'indicator'), ('log_s', .15, 'gap')]:
      rows = samples()
      rows[9][key] = value
      result = audit(rows, 0)
      self.assertIsNone(result['sustained_ms'])
      self.assertEqual(result['stop'], reason)

  def test_contact_and_noise(self):
    rows = samples()
    rows[3].update(handFlags=4, torque_raw=179)
    self.assertEqual(audit(rows, 0)['sustained_ms'], 10)
    rows[4]['gain'] = float('nan')
    with self.assertRaises(ValueError):
      audit(rows, 0)
