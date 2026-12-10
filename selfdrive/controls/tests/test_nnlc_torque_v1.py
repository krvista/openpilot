from types import SimpleNamespace

from openpilot.sunnypilot.selfdrive.controls import controlsd_ext
from openpilot.sunnypilot.selfdrive.controls.controlsd_ext import ControlsExt


class FakeParams:
  def __init__(self, **kw):
    self.kw = kw

  def get_bool(self, key):
    return bool(self.kw.get(key, False))

  def get(self, key):
    return self.kw.get(key)


def make_ext(fingerprint, **params):
  ext = object.__new__(ControlsExt)
  ext.CP = SimpleNamespace(carFingerprint=fingerprint, lateralTuning=SimpleNamespace(which=lambda: 'torque'))
  ext.CP_SP = None
  ext.params = FakeParams(**params)
  return ext


class FakeV0:
  def __init__(self, *args):
    pass


def selected(ext, monkeypatch):
  monkeypatch.setattr(controlsd_ext, 'LatControlTorqueV0', FakeV0)
  lac = object()
  out = ext.initialize_lateral_control(lac, None, 0.01)
  return 'v1' if out is lac else 'v0'


def test_wk2_nnlc_runs_on_v1(monkeypatch):
  ext = make_ext('JEEP_GRAND_CHEROKEE_2019', NeuralNetworkLateralControl=True, EnforceTorqueControl=False, TorqueControlTune=0.0)
  assert selected(ext, monkeypatch) == 'v1'


def test_wk2_without_nnlc_unchanged(monkeypatch):
  assert selected(make_ext('JEEP_GRAND_CHEROKEE_2019', EnforceTorqueControl=False), monkeypatch) == 'v0'
  assert selected(make_ext('JEEP_GRAND_CHEROKEE_2019', EnforceTorqueControl=True, TorqueControlTune=0.0), monkeypatch) == 'v0'
  assert selected(make_ext('JEEP_GRAND_CHEROKEE_2019', EnforceTorqueControl=True, TorqueControlTune=1.0), monkeypatch) == 'v1'


def test_other_cars_unchanged(monkeypatch):
  assert selected(make_ext('JEEP_GRAND_CHEROKEE', NeuralNetworkLateralControl=True, EnforceTorqueControl=False), monkeypatch) == 'v0'
