import numpy as np
import pytest

from tools.i6nv3_bench.phase243_authority import authority


def run(torque, pressed=False, driver=False, bus=1., gain=.5, lane=False):
  def trace(value):
    return np.array([value, value])
  a = {'bus': trace(1.), 'gain': trace(.5), 'bus_on': trace(True), 'driver_pressed': trace(False)}
  b = {**a, 'bus': np.array([1., bus]), 'gain': np.array([.5, gain]), 'driver_pressed': np.array([False, driver])}
  return authority(np.array([0., torque]), np.array([False, pressed]), np.array([[0., 0.], [0., .1]]), trace(lane), a, b)


@pytest.mark.parametrize('torque', [-180, 180, 220])
def test_lower_gain_can_still_increase_opposition(torque):
  row = run(torque, bus=2., gain=.4)
  assert row['strict180'] == row['strict180_proxy_up'] == row['onset180_proxy_up'] == 1
  assert row['strict180_gain_up'] == row['trial_no_drop'] == 0
  assert row['base_no_drop'] == 1


def test_unchanged_gain_is_not_yield():
  row = run(180)
  assert row['strict180_gain_up'] == 0
  assert row['trial_no_drop'] == 1


@pytest.mark.parametrize('torque,band', [(0, '0_60'), (-60, '60_120'), (120, '120_180'), (-179, '120_180')])
def test_light_band_is_separate(torque, band):
  row = run(torque, gain=.6, lane=True)
  assert row['strict180'] == 0
  assert row['proxy_up_'+band] == row['indicator_or_lc_changed'] == 1


def test_press_overrides_raw_and_missing_fails():
  assert run(70, pressed=True, gain=.6)['strict180_gain_up'] == 1
  assert run(70, driver=True, gain=.6)['strict180_gain_up'] == 1
  with pytest.raises(ValueError):
    run(np.nan)
