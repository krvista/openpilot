import numpy as np
import pytest
from scipy.signal import lfilter

from phase_tests.test_phase178 import _load

rf = _load("response_fit", "response_fit.py")


def _data():
  n = 2800
  z = np.zeros(n)
  tx = np.random.default_rng(165).normal(size=n)
  p = np.exp(-10 / 70)
  y = .95 * lfilter([1 - p], [1., -p], np.r_[z[:14], tx[:-14]])
  return dict(T=np.arange(n)/100, tx_step_active=z+2, tx_step_gain=z+1, tx_step_angle=tx,
              mdps_ang2_hold=y, mdps_ang2_age=z, ang=y.copy(), hod=z, pressed=z, tq_s=z, v=z+60, lb=z, rb=z)


def test_recovers_known_delay_and_does_not_fit_test_suffix():
  d = _data()
  first = rf.evaluate(d, 14)["mdps"]
  assert first["lag_ticks"] == 14 and first["tau_ms"] == 70 and first["scale"] == pytest.approx(.95)
  assert first["test_rmse_deg"] < 1e-10
  d["mdps_ang2_hold"][1400:] *= 1.5
  second = rf.evaluate(d, 14)["mdps"]
  for k in ("lag_ticks", "tau_ms", "scale", "train_rmse_deg"):
    assert first[k] == second[k]
  assert second["test_rmse_deg"] > .01


def test_block_gaps_stale_sensor_and_hands():
  d = _data()
  d["T"][200:] += 1
  d["mdps_ang2_age"][400] = 30
  d["hod"][600] = 1
  d["tx_step_active"][800] = 1
  ok = rf._history(rf._eligible(d))
  for i in (200, 400, 600, 800):
    assert i-1 in ok and not np.any((ok >= i) & (ok < i+55)) and i+55 in ok


def test_fail_closed_for_empty_or_constant_training_input():
  d = _data()
  with pytest.raises(ValueError, match="eligible"):
    rf.evaluate(d, .01)
  d["tx_step_angle"][:] = 0
  with pytest.raises(ValueError, match="excitation"):
    rf.evaluate(d, 14)
