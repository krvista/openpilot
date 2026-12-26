from types import SimpleNamespace as NS

import numpy as np
import pytest

from tools.i6nv3_bench.phase251_blend import isolated
from tools.i6nv3_bench.phase251_review import review
from tools.i6nv3_bench.phase252_return import unwind


def test_jerk_requires_accuracy_and_timing():
  d = {p+k: np.full(100, val) for k in ('rms_cm', 'peak_cm', 'entry_ms', 'reverse_ms', 'jerk_peak')
       for p, val in [('base_', 1.), ('trial_', .9)]}
  d['trial_jerk_peak'][:] = 1.005
  assert review(d, True)['paired_ok']
  for field in ('rms_cm', 'entry_ms', 'reverse_ms'):
    d['trial_'+field][:] = 1.
    assert not review(d, True)['paired_ok']
    d['trial_'+field][:] = .9
  d['trial_jerk_peak'][:6] = 1.06
  assert not review(d, True)['jerk_ok']
  d['trial_jerk_peak'][:] = 1.
  d['trial_jerk_peak'][0] = 1.11
  assert not review(d, True)['jerk_ok']
  d['base_jerk_peak'][0] = 0
  with pytest.raises(ValueError):
    review(d, True)


@pytest.mark.parametrize('fault', ['leftBlinker', 'rightBlinker', 'steeringPressed', 'canValid', 'torque', 'lane', 'rain', 'context'])
def test_isolated_filter_does_not_replace_baseline(fault):
  class Controls:
    _ant_lp1 = _ant_lp2 = _rain_w_lane = 0.
    _preview_quiet = _hand_quiet = 100

    def _anticipate(self, mf, cs, k, usable):
      self._ant_lp1 += cd.ANT_ENTRY_GAIN
      self._ant_lp2 += cd.ANT_TAU_S
      self._ant_add_deg = self._ant_lp1
      return self._ant_lp2

  cd = NS(Controls=Controls, ANT_ENTRY_GAIN=.25, ANT_TAU_S=.12)
  trial = isolated(cd)
  ctrl = Controls()
  cs = NS(vEgo=25., steeringPressed=False, steeringTorque=0., leftBlinker=False, rightBlinker=False, canValid=True)
  mf = NS(lane_min_p=.95, turn_desire=0.)
  for _ in range(20):
    trial(ctrl, mf, cs, 0., True)
  assert ctrl._ant_lp1 == 5. and ctrl._ant_lp2 == pytest.approx(2.4)
  assert ctrl._ant_add_deg == pytest.approx(4.6)
  if fault == 'torque':
    cs.steeringTorque = -60.
  elif fault == 'lane':
    mf.lane_min_p = .5
  elif fault == 'rain':
    ctrl._rain_w_lane = .2
  else:
    setattr(cs, fault, fault != 'canValid')
  assert trial(ctrl, mf, cs, 0., fault != 'context') == pytest.approx(2.52)
  assert ctrl._trial251 is None and ctrl._ant_add_deg == 5.25
  assert (cd.ANT_ENTRY_GAIN, cd.ANT_TAU_S) == (.25, .12)


@pytest.mark.parametrize('side', [-1, 1])
def test_unwind_stops_at_input(side):
  limits = NS(ANGLE_PASSIVE_EARLY_MIN_KPH=30.)
  run = unwind(lambda *unused: limits.ANGLE_PASSIVE_EARLY_MIN_KPH, limits)
  state = NS(p145_kind=None, angle_passive_active=True, driver_pressed=False, lc_on=False,
             rain_active=False, rain_w=0., parking_mode_active=False, low_speed_cam_latched=False)
  cs = NS(out=NS(vEgoRaw=7.5, steeringAngleDeg=side*15, steeringRateDeg=-side*10, steeringTorque=0.,
                 canValid=True, leftBlinker=False, rightBlinker=False, steeringPressed=False))
  cc = NS(latActive=True, leftBlinker=False, rightBlinker=False, actuators=NS(steeringAngleDeg=side*20))
  args = (state, True, 0., 0., 0., False, None, cs, cc)
  assert [run(*args) for _ in range(5)] == [30.]*4 + [25.]
  assert limits.ANGLE_PASSIVE_EARLY_MIN_KPH == 30.
  cs.out.steeringTorque = 180*side
  assert run(*args) == 30.
  cs.out.steeringTorque = 0.
  cc.leftBlinker = True
  assert all(run(*args) == 30. for _ in range(10))


def test_contact_quiet_and_taper():
  from tools.i6nv3_bench.phase251_blend import eligible
  state = NS()
  cs = NS(vEgo=25., canValid=True, steeringPressed=False, steeringTorque=20.)
  mf = NS(lane_min_p=.9, turn_desire=0.)

  def ready():
    return eligible(state, cs, mf, True, 60, contact=True, taper=True)
  assert not any(ready() for _ in range(49))
  assert ready()
  cs.steeringTorque = 180.
  assert not ready()
  cs.steeringTorque = 0.
  assert not ready()


def test_ramp_requires_both_sensors_and_no_intervention():
  from tools.i6nv3_bench.phase252_return import continuity
  state = NS(rain_active=False, rain_w=0., parking_mode_active=False, low_speed_cam_latched=False,
             pf_on=False, driver_pressed=False)
  cs = NS(out=NS(canValid=True, steeringPressed=False, steeringTorque=0.))
  run = continuity(lambda state, car, lat, gain, bus, *rest: (gain, bus, rest[-1]))

  def step(gain, s2=10., blink=False):
    return run(state, cs, True, gain, 12., True, True, blink, False, False, False, 0., 15., 10., s2, None, 10., 25., True)

  assert step(.08) == (.08, 12., True)
  assert step(.10)[0] == pytest.approx(.108)
  assert step(.12, 12.5)[0] == .12
  assert step(.14)[0] == .14
  assert step(.16, blink=True)[0] == .16
  assert step(.18)[0] == .18
  cs.out.steeringTorque = -180.
  assert step(.20)[0] == .20
