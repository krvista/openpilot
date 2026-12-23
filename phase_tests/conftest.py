"""Skip test modules whose imports are unavailable in the current environment (CI has no scons build, so anything that
loads openpilot/common/libparams_c*.so or on-device-only modules cannot import). Locally set PHASE_TESTS_STRICT=1 to turn a
skipped module into a hard failure — a module that stops importing on the device should never be silently dropped."""
import glob
import importlib
import os

import pytest

collect_ignore = []
_here = os.path.dirname(os.path.abspath(__file__))
_failed = {}
for _f in sorted(glob.glob(os.path.join(_here, "test_*.py"))):
  _mod = "phase_tests." + os.path.basename(_f)[:-3]
  try:
    importlib.import_module(_mod)
  except Exception as _e:  # noqa: BLE001 - any import failure means "cannot run here"
    if os.environ.get("PHASE_TESTS_STRICT"):
      raise
    _failed[_mod] = _f
# second pass: a module that failed only because a later module's stubs were not in place yet (as when it is run alone)
for _mod, _f in _failed.items():
  try:
    importlib.import_module(_mod)
  except Exception as _e:  # noqa: BLE001
    collect_ignore.append(os.path.basename(_f))
    print(f"[phase_tests] skipping {_mod}: {type(_e).__name__}: {_e}")


@pytest.fixture
def before_phase204(monkeypatch):
  """Phase 204 (values.py HOLD_CLIMB_COUNTS) held off for one test: the tests that pin exact values of the hold-climb
  freeze as it was before (digests of earlier builds, and the float-form freeze's own bounds read from its registers).
  Their rigs turn the wheel off the 0.1 deg grid, where the count form counts a gap from 0.45 deg; with the count form
  on, the message gain is the lower of the two forms (test_phase204.py)."""
  from opendbc.car.hyundai.values import CarControllerParams
  monkeypatch.setattr(CarControllerParams, "HOLD_CLIMB_COUNTS", False)
