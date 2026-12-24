from openpilot.sunnypilot.livedelay.helpers import get_lat_delay


class FakeParams:
  def __init__(self, toggle, cache):
    self.toggle, self.cache = toggle, cache

  def get_bool(self, key):
    assert key == "LagdToggle"
    return self.toggle

  def get(self, key, return_default=False):
    assert key == "LagdValueCache"
    return self.cache


def test_live_learning_on_uses_lagd():
  assert get_lat_delay(FakeParams(True, 0.30), 0.27) == 0.27


def test_live_learning_on_before_first_lagd_message_uses_cache():
  assert get_lat_delay(FakeParams(True, 0.30), 0.0) == 0.30


def test_live_learning_off_uses_fixed_delay():
  # LagdToggle caches steerActuatorDelay + software delay when off; the learned value must not leak through
  assert get_lat_delay(FakeParams(False, 0.30), 0.27) == 0.30


def test_wk2_plan_and_tracking_delay_respect_toggle_and_freshness():
  from types import SimpleNamespace
  from openpilot.selfdrive.controls.lib.wk2_steering import WK2
  from openpilot.sunnypilot.selfdrive.controls.controlsd_ext import ControlsExt

  class Services(dict):
    valid = True
    alive = True

    def all_valid(self, keys):
      return self.valid

    def all_alive(self, keys):
      return self.alive

  controls = ControlsExt.__new__(ControlsExt)
  controls.CP = SimpleNamespace(carFingerprint=WK2, steerActuatorDelay=0.2, lateralTuning=SimpleNamespace(which=lambda: 'torque'))
  controls.blinker_pause_lateral = SimpleNamespace(get_params=lambda: None)
  sm = Services(liveDelay=SimpleNamespace(lateralDelay=0.34))
  for enabled in (False, True):
    controls._param_update_time = -1.e9
    controls.params = FakeParams(enabled, 0.28)
    sm['liveDelay'].lateralDelay = 0.34
    sm.valid = sm.alive = True
    controls.get_params_sp(sm)
    assert controls.lat_delay == (0.34 if enabled else 0.28)
    sm['liveDelay'].lateralDelay = 0.35
    assert controls.wk2_delay(sm, controls.lat_delay) == (0.35 if enabled else 0.28)
    for sm.valid, sm.alive in [(False, True), (True, False)]:
      assert controls.wk2_delay(sm, controls.lat_delay) == controls.lat_delay
      controls._param_update_time = -1.e9
      controls.get_params_sp(sm)
      assert controls.lat_delay == 0.28
