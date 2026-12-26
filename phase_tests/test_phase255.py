from types import SimpleNamespace as NS

import numpy as np
import pytest

from tools.i6nv3_bench.phase252_return import continuity, unwind
from tools.i6nv3_bench.phase255_state import ANGLE, PEAK, TREND, Trace, compare, guarded_add, preserve_peak, restore


@pytest.mark.parametrize('flag', ['pressed', 'blinker', 'blinker_right', 'positive', 'negative'])
def test_only_prior_filter_memory_restored(flag):
  cc = NS(**dict.fromkeys(ANGLE + TREND + PEAK, 1.), wire_sent_last=5., tx_angle_last=6., aci_gain_sent=.5)
  inputs = {'tq': 0, 'pressed': False, 'blinker': False, 'blinker_right': False}
  trace = Trace()
  trace(inputs, cc)
  cc.cmd_hyst = cc.apply_angle_last = 2.
  restore(cc, trace[0][1], inputs, ANGLE + TREND)
  assert cc.cmd_hyst == cc.apply_angle_last == 2.
  if flag in ('positive', 'negative'):
    inputs['tq'] = 60 if flag == 'positive' else -180
  else:
    inputs[flag] = True
  assert trace[0][0] != inputs
  restore(cc, trace[0][1], inputs, TREND)
  assert cc.cmd_hyst == 1. and cc.apply_angle_last == 2.
  restore(cc, trace[0][1], inputs, ANGLE)
  assert cc.apply_angle_last == 1.
  assert (cc.wire_sent_last, cc.tx_angle_last, cc.aci_gain_sent) == (5., 6., .5)


def test_second_sensor_and_invalid_replay():
  a = {'bus_on': np.ones(2), 'bus': np.ones(2), 'gain': np.ones(2)}
  wheel = np.array([[2., 2.], [0., 0.]])
  changed, up = compare(a, [(1, 1.1, 1), (0, 3., 1)], wheel)
  assert changed.all() and up.tolist() == [True, False]
  with pytest.raises(ValueError):
    compare(a, [(1, np.nan, 1), (0, 3., 1)], wheel)


@pytest.mark.parametrize('mode', ['rapid', 'easing', 'centered'])
def test_early_release_guard(mode):
  limits = NS(ANGLE_PASSIVE_EARLY_MIN_KPH=30.)
  run = unwind(lambda *unused: limits.ANGLE_PASSIVE_EARLY_MIN_KPH, limits, mode != 'centered', mode == 'easing', mode == 'centered')
  state = NS(p145_kind=None, angle_passive_active=True, driver_pressed=False, lc_on=False, fr_quiet=30,
             rain_active=False, rain_w=0., parking_mode_active=False, low_speed_cam_latched=False)
  cs = NS(out=NS(vEgoRaw=8., steeringAngleDeg=-3., steeringRateDeg=10., steeringTorque=100.,
                 canValid=True, leftBlinker=False, rightBlinker=False, steeringPressed=False))
  cc = NS(latActive=True, leftBlinker=False, rightBlinker=False, actuators=NS(steeringAngleDeg=-20.))
  args = (state, True, 0., 0., 0., False, None, cs, cc)
  assert run(*args) == 30.
  cs.out.steeringTorque = 70.
  assert run(*args) == (25. if mode == 'easing' else 30.)
  cs.out.steeringTorque = 0.
  assert [run(*args) for _ in range(3)][-1] == 25.
  state.low_speed_cam_latched = True
  assert run(*args) == 30.
  state.low_speed_cam_latched = False
  cc.rightBlinker = True
  assert all(run(*args) == 30. for _ in range(5))
  cc.rightBlinker = False
  cs.out.steeringTorque = -180.
  assert run(*args) == 30.
  assert limits.ANGLE_PASSIVE_EARLY_MIN_KPH == 30.


def test_compact_converges_and_does_not_activate():
  state = NS(rain_active=False, rain_w=0., parking_mode_active=False, low_speed_cam_latched=False,
             pf_on=False, driver_pressed=False)
  cs = NS(out=NS(canValid=True, steeringPressed=False, steeringTorque=0.))
  run = continuity(lambda state, car, lat, gain, bus, *rest: (gain, bus, rest[-1]), short=True)

  def step(gain, active=True):
    return run(state, cs, True, gain, 12., True, True, False, False, False, False, 0., 15., 10., 10., None, 10., 25., active)

  assert step(.1, False) == (.1, 12., False)
  gains = [step(n/100)[0] for n in range(2, 27, 2)]
  assert gains[0] == .02 and gains[-2:] == [.24, .26]
  assert max(np.diff(gains)) <= .028001
  assert gains[7] >= .2
  cs.out.steeringPressed = True
  assert step(.1) == (.1, 12., True)


def test_peak_floor_never_lowers_peak_or_shortens_equal_hold():
  cc = NS(ant_add_peak=.4, ant_add_hold=10, ant_add_deg=-.2)
  for peak, hold in [(.3, 20), (.4, 5), (.4, 11), (.5, 8)]:
    preserve_peak(cc, {'ant_add_peak': peak, 'ant_add_hold': hold})
    assert cc.ant_add_peak == max(.4, peak)
    assert cc.ant_add_hold == (8 if peak == .5 else 11 if hold == 11 else 10)
    assert cc.ant_add_deg == -.2
  x = {'corner_ahead_add_deg': -.3, 'cmd': 2}
  y = {'corner_ahead_add_deg': .4, 'cmd': 3}
  assert guarded_add(x, y) == {'corner_ahead_add_deg': .4, 'cmd': 2}
  assert guarded_add(y, x) is y
