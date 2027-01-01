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


@pytest.fixture
def before_phase207(monkeypatch):
  """Phase 207 (values.py AFTERMATH_CUT_LOG, log only) held off for one test: the tests that pin a digest of an earlier
  build over mdps_zero_flags or every attribute of the controller. With the switch on, mdps_zero_flags carries bit 5
  while an aftermath cap (Phase 121 / 140 / 124) holds the gain down and the controller has the attribute acr_low; no
  message differs (test_phase207.py)."""
  from opendbc.car.hyundai.values import CarControllerParams
  monkeypatch.setattr(CarControllerParams, "AFTERMATH_CUT_LOG", False)


@pytest.fixture
def _before_phase213(monkeypatch):
  """Phase 213 (values.py MDPS_ZERO_CUT_HARD_ONLY) held off for one test. Three kinds of tests ask for it: (a) the
  tests that pin the Phase 155 review rule 'every frame from a raw torque of 60 Nm, strict or not, never meets more
  gain x |bus - wheel| than the wire without the zero-offset shift' on frames that are not strict; (b) the digests of
  builds that kept that rule, and the digests and sets over every attribute of the controller (with the switch on it
  has the step's own mzc_hard_lim and mzc_hard_lift; in most of those drives the step never changes a message); (c)
  the one test that pins the lift bit of the gain record to the Phase 184 lift alone (test_phase213.py runs its
  statements with the step on). The owner's decision of 12-24 replaced the Phase 155 rule below
  MDPS_ZERO_CUT_HARD_NM (115 Nm) on frames with no press flag: with a light hand on the wheel the car is to hold
  more, not less, so the shift's gain cut no longer reaches the message there (the message gain is the controller's
  own while the panda window takes the shift off the bus, at most |shift| / 0.1 deg frames). Rule 1 on strict frames
  (EPS flag, driver_pressed, raw torque >= FAST_RETURN_NM) is not replaced: every one of them sends the message of the
  build with the switch off, and that is pinned with the switch on in test_phase213.py (the strict frames of the same
  fuzzed drives included). No assertion of a test that asks for this fixture is changed."""
  from opendbc.car.hyundai.values import CarControllerParams
  monkeypatch.setattr(CarControllerParams, "MDPS_ZERO_CUT_HARD_ONLY", False)


@pytest.fixture
def before_phase214(monkeypatch):
  """Phase 214 (values.py HAND_CONF_LOG, log only) held off for one test: the tests that pin a digest of an earlier
  build over every attribute of the controller. With the switch on the controller has the attribute hand_log (the hand
  confidence's registers and record); no message and no other attribute differs (test_phase214.py)."""
  from opendbc.car.hyundai.values import CarControllerParams
  monkeypatch.setattr(CarControllerParams, "HAND_CONF_LOG", False)


@pytest.fixture
def before_phase215(monkeypatch):
  """Phase 215 (values.py RAW_PRESS_NM) held off for one test: the tests whose rig holds a raw torque of 120 Nm up to
  that level with no press flag (a 130 / 150 Nm hand, a 140 Nm pulse) and asserts the rule of the builds before - such a
  frame is a strict frame: gain 0 in the three aftermath windows, the lane-change hold's strict cap. With the level as
  shipped these frames are not strict frames; the flag frames and the frames at or above the level are, as before
  (test_phase215.py)."""
  from opendbc.car.hyundai.values import CarControllerParams
  monkeypatch.setattr(CarControllerParams, "RAW_PRESS_NM", 120.0)


@pytest.fixture
def before_phase217(monkeypatch):
  """Phase 217 (values.py PRESS_FLOOR) held off for one test. The owner's decision of 12-25 ("like the factory LFA, do
  not take it all the way to 0; keep a similar level") is an explicit exception to rule 1: under a press, and for 2 s
  after it, a frame that carried less than the floor goes out active with the floor gain (0.032 up to 400 Nm, 0.012
  from 500 Nm; 0.056 rising to 0.104 after the press) and a bus angle that leans from the wheel toward the request.
  Three kinds of tests ask for this fixture: (a) the tests that pin the replaced rule on their own drives - 'a strict
  frame never carries more gain or gain x |bus - wheel| than the build before', 'gain 0 under a press', 'the bus angle
  rides the wheel under a press', 'a wheel-outrun frame is passive'; (b) the digests of earlier builds over messages
  or over every attribute of the controller (with the switch on it has the step's own pf_* registers); (c) tests that
  read the message gain as the chain's own gain on frames after a press. No assertion of a test that asks for it is
  changed; the bound that replaces the rule on press-bound frames is pinned with the switch on in test_phase217.py
  (fuzzed drives, and a mirror over drives of the earlier rule-1 tests)."""
  from opendbc.car.hyundai.values import CarControllerParams
  monkeypatch.setattr(CarControllerParams, "PRESS_FLOOR", False)


@pytest.fixture
def before_phase218(monkeypatch):
  """Phase 218 (values.py PRESS_FLOOR_NM_BP / PRESS_FLOOR_V) held off for one test: the press floor's table as Phase 217
  shipped it (0.012 from 500 Nm up, never 0). Asked for by the Phase 217 tests that pin that table on their own drives;
  no assertion of a test that asks for it is changed. The table of this build is pinned in test_phase218.py."""
  from opendbc.car.hyundai.values import CarControllerParams
  monkeypatch.setattr(CarControllerParams, "PRESS_FLOOR_NM_BP", [400.0, 500.0])
  monkeypatch.setattr(CarControllerParams, "PRESS_FLOOR_V", [0.032, 0.012])


@pytest.fixture
def before_phase219(monkeypatch):
  """Phase 219 (values.py PRESS_FLOOR_LATCH / PRESS_FLOOR_CONTEXT_ONLY) held off for one test: the press floor as Phase
  218 shipped it - today's passive frame in the angle latch, and the floor's way down also from the build's own gain.
  Asked for by tests that pin 'an angle-latch frame is a passive frame' on their own drives; no assertion of a test
  that asks for it is changed. The new frames are pinned in test_phase219.py."""
  from opendbc.car.hyundai.values import CarControllerParams
  monkeypatch.setattr(CarControllerParams, "PRESS_FLOOR_LATCH", False)
  monkeypatch.setattr(CarControllerParams, "PRESS_FLOOR_CONTEXT_ONLY", False)


@pytest.fixture
def before_phase220(monkeypatch):
  """Phase 220 held off for one test, every part of it: the hands-on detection's longer freeze onset
  (HOLD_CLIMB_FRAMES_HOD0 30), no lead after the two restarts (FAST_RETURN_RESTART_FREE_NM 0), the
  slow way back after the car's own factory LFA (LFA_RETURN_RISE 0), the plain dropout freeze also in a bend
  (LANE_DROPOUT_CURVE_K) and the silent prompt (LANE_DROPOUT_TAKEOVER). Asked for by tests that pin those values, texts
  or messages; no assertion of a test that asks for it is changed. The new behaviour is pinned in test_phase220.py."""
  import sys
  from opendbc.car.hyundai.values import CarControllerParams
  monkeypatch.setattr(CarControllerParams, "HOLD_CLIMB_FRAMES_HOD0", 30)
  monkeypatch.setattr(CarControllerParams, "FAST_RETURN_RESTART_FREE_NM", 0.0)
  monkeypatch.setattr(CarControllerParams, "LFA_RETURN_RISE", 0.0)
  for mod, name, val in (("openpilot.selfdrive.controls.controlsd", "LANE_DROPOUT_CURVE_K", 1e9),
                         ("openpilot.selfdrive.selfdrived.events", "LANE_DROPOUT_TAKEOVER", False)):
    if mod in sys.modules:
      monkeypatch.setattr(sys.modules[mod], name, val)


@pytest.fixture
def before_phase223(monkeypatch):
  """Replay historical command digests with their original width and 50 ms curve-entry rules."""
  from openpilot.selfdrive.controls import controlsd as cd
  monkeypatch.setattr(cd, "LANE_CHECK_INTERIOR", False)
  monkeypatch.setattr(cd, "CURVE_ONSET_INTERP", False)
  monkeypatch.setattr(cd, "LANE_OPENING_DAMP", False)
  monkeypatch.setattr(cd, "CURVE_CONFIRMED_TIMING", False)
  monkeypatch.setattr(cd, "LANE_TAPER_DAMP", False)


@pytest.fixture
def before_phase263(monkeypatch):
  """Phase 263 held off for one test: the hand-lane gap on the wire as Phase 115 shipped it (values.py
  HAND_LANE_GAP_ON_WIRE, HAND_LANE_GAP_RELIEF; controlsd HAND_LANE_GAP_SEND) and the wait of Phases 228-233 on the learning
  freeze's hand count (PREVIEW_QUIET_NO_HOD). Asked for by digests of earlier builds over every attribute of the controller
  (with the switches on it has the step's own hlg_* registers, one of them on a blinker frame); no assertion of a test that
  asks for it is changed. The new behaviour is pinned in test_phase263.py."""
  import sys
  from opendbc.car.hyundai.values import CarControllerParams
  monkeypatch.setattr(CarControllerParams, "HAND_LANE_GAP_ON_WIRE", False)
  monkeypatch.setattr(CarControllerParams, "HAND_LANE_GAP_RELIEF", False)
  cd = sys.modules.get("openpilot.selfdrive.controls.controlsd")
  if cd is not None:
    monkeypatch.setattr(cd, "HAND_LANE_GAP_SEND", False)
    monkeypatch.setattr(cd, "PREVIEW_QUIET_NO_HOD", False)


@pytest.fixture
def before_phase264(monkeypatch):
  """Phase 264 (values.py LETGO_LIFT) held off for one test: the angle latch and the low-speed grip latch keep op passive
  for their full 0.5 s after a clean let-go. Asked for by tests whose compared window runs past a let-go on their own
  drives; no assertion of a test that asks for it is changed. The new frames are pinned in test_phase264.py."""
  from opendbc.car.hyundai.values import CarControllerParams
  monkeypatch.setattr(CarControllerParams, "LETGO_LIFT", False)


@pytest.fixture
def before_phase319(monkeypatch):
  """Phase 319 (values.py GRAB_GAIN_FALL) held off for one test: the message gain falls at a sudden grab only as fast as the
  gain path does. Asked for by tests that compare the message with an earlier build or read the chain's gain from it; no
  assertion of a test that asks for it is changed. The new behaviour is pinned in test_phase319.py."""
  from opendbc.car.hyundai.values import CarControllerParams
  monkeypatch.setattr(CarControllerParams, "GRAB_GAIN_FALL", False)


@pytest.fixture
def before_phase325(monkeypatch):
  """Phase 325 (values.py LETGO_HOLD_FIRST) held off for one test: after a let-go in a bend the gain of the message rises only
  as the gain path and Phase 264's force limit let it. Asked for by tests that compare the message with an earlier build or
  read the chain's gain from it; no assertion of a test that asks for it is changed. The new frames are pinned in
  test_phase325.py."""
  from opendbc.car.hyundai.values import CarControllerParams
  monkeypatch.setattr(CarControllerParams, "LETGO_HOLD_FIRST", False)


@pytest.fixture
def before_phase330(monkeypatch):
  """Phase 330 (values.py GRAB_GAIN_PAUSE_KEEP) held off for one test: a passive frame or one with gain 0 ends the cap of Phase
  319. Asked for by digests of the message of an earlier build; no assertion of a test that asks for it is changed. The new
  frames are pinned in test_phase330.py."""
  from opendbc.car.hyundai.values import CarControllerParams
  monkeypatch.setattr(CarControllerParams, "GRAB_GAIN_PAUSE_KEEP", False)


@pytest.fixture
def before_phase323(monkeypatch):
  """Phase 323 held off for one test: the model's action reaches the control step as the model gave it (controlsd
  PLAN_SMOOTH). Asked for by digests of earlier builds and by frame-exact scenes of earlier phases on synthetic model
  frames, where the plan smoother moves the action by a few frames; no assertion of a test that asks for it is
  changed. The new behaviour is pinned in test_phase323.py."""
  from openpilot.selfdrive.controls import controlsd as cd
  monkeypatch.setattr(cd, "PLAN_SMOOTH", False)


@pytest.fixture
def before_phase332(monkeypatch):
  """Phase 332 held off for one test (controlsd SIDE_ROOM): digests of earlier builds hold every plain state, and the shift
  beside a vehicle being passed is one more. The new behaviour is pinned in test_phase332.py."""
  from openpilot.selfdrive.controls import controlsd as cd
  monkeypatch.setattr(cd, "SIDE_ROOM", False)
