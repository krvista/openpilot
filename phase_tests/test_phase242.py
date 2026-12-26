from types import SimpleNamespace as NS

import numpy as np
import pytest

from tools.i6nv3_bench.phase242_return import eligible, guarded, recovery


def car():
  return NS(vEgoRaw=28/3.6, steeringTorque=0., steeringAngleDeg=-12., steeringPressed=False, leftBlinker=False, rightBlinker=False)


@pytest.mark.parametrize('field,value', [('vEgoRaw', 20/3.6), ('vEgoRaw', 30/3.6), ('steeringTorque', -60.),
                                         ('steeringAngleDeg', 10.), ('leftBlinker', True), ('rightBlinker', True),
                                         ('steeringPressed', True), ('steeringTorque', np.nan)])
def test_release_exclusions(field, value):
  out = car()
  assert eligible(out, -13., False)
  assert not eligible(out, -13., True)
  assert not eligible(out, -22., False)
  setattr(out, field, value)
  assert not eligible(out, -13., False)


def test_guard_restores_threshold_and_restarts_after_blinker():
  p = NS(ANGLE_PASSIVE_EARLY_MIN_KPH=30.)
  step = guarded(lambda *a: p.ANGLE_PASSIVE_EARLY_MIN_KPH, p)
  ctrl = NS(p145_kind=None, driver_pressed=False, lc_on=False, rain_active=False, rain_w=0., parking_mode_active=False,
            low_speed_cam_latched=False, angle_passive_active=True)
  cc = NS(latActive=True, leftBlinker=False, rightBlinker=False, actuators=NS(steeringAngleDeg=-13.))
  args = (ctrl, True, 0, 0, 0, False, None, NS(out=car()), cc)
  assert [step(*args) for _ in range(4)] == [30., 30., 30., 25.]
  assert p.ANGLE_PASSIVE_EARLY_MIN_KPH == 30.
  cc.leftBlinker = True
  assert step(*args) == 30.
  cc.leftBlinker = False
  assert step(*args) == 30.


def test_recovery_requires_continuous_output():
  t = np.arange(60)/100.
  active = np.ones(len(t), dtype=bool)
  g = np.full_like(t, .21)
  g[9:40] = 0.
  active[41] = False
  assert recovery(t, active, g, 0.) == 420
  assert recovery(t + (t >= .51)*.1, active, g, 0.) == -1
