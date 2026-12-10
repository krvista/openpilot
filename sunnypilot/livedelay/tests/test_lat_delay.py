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
