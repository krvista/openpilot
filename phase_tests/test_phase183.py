"""Phase 183 (report 213): the Phase 83 avoidance release off the wire, car side.

controlsd keeps the release in its request and publishes the share of the lane terms it withholds
(CarControlSP.laneAvoidWithheldDeg: the lane terms with the release weight at 1 minus the lane terms sent, wheel degrees);
the car controller adds it to the bus angle as its last post-step before Phase 172's, only on frames without a hand
(values.py LANE_AVOID_RELEASE_OFF_WIRE). A hand frame puts the add into the hand range at once (toward the wheel in both
angle frames, never past) or lowers the gain by the force ratio where the panda window cannot; a held hand takes all of
it off. Pinned here: the request is untouched; the published share is the shadow lane terms minus the real ones; the car
step on a hands-off frame, a hand, the panda window, the gates, the kill (bit-identical) and the strict-frame rule
(seeded fuzz against the build with the switch off: gain and gain x |bus - wheel| never above it, both angle frames)."""
import hashlib
import importlib.util
import inspect
import math
import os
import random
import sys
import types

import numpy as np
import pytest

import openpilot.selfdrive.controls.controlsd as cd
import opendbc.car.hyundai.carcontroller as ccmod
from opendbc.car.hyundai.values import CarControllerParams as P
from phase_tests.harness import Sim
from phase_tests.test_phase73 import model, term
from phase_tests.test_phase75 import panda   # noqa: F401 - the temp-dir build of the panda safety code

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
BENCH = os.path.join(ROOT, "tools", "i6nv3_bench")
KPH = 1 / 3.6
V = 70 * KPH


def _load(name, *rel):
  if BENCH not in sys.path:
    sys.path.insert(0, BENCH)
  spec = importlib.util.spec_from_file_location(name, os.path.join(BENCH, *rel))
  m = importlib.util.module_from_spec(spec)
  spec.loader.exec_module(m)
  return m


@pytest.fixture
def _before_phase201():
  """the amounts pinned by the tests that ask for this fixture are those of the build before Phase 201 (the limit on how
  far the avoidance add leads the wheel, which keeps part of it off the bus while the wheel stands, as it does in these
  rigs; a gain cut such a test waits for no longer comes): held off for those tests only, every other test of the file
  runs as shipped; its own tests are in test_phase201.py"""
  saved = P.POST_STEP_BEYOND_LIMIT
  P.POST_STEP_BEYOND_LIMIT = False
  yield
  P.POST_STEP_BEYOND_LIMIT = saved


@pytest.fixture
def _before_phase201_env(request):
  """_before_phase201 for the envelope cases of the panda oracle (a share on a wheel that hangs behind: the amount on the bus is pinned);
  the other cases of the test run as shipped"""
  if request.node.callspec.params["case"].startswith("env"):
    request.getfixturevalue("_before_phase201")


@pytest.fixture
def _before_phase203():
  """the tests marked with it compare the builds with and without the avoidance add frame by frame on strict frames. Phase 203
  (within 2 s of a press the message gain goes to 0 while the chain's angle and the angle sent stand a degree or more beyond
  the wheel) reads the angle sent, which is not the same angle in the two builds: the build without the add can be at 0 on a
  frame where the build with it keeps its own gain. Each is at most its own message without Phase 203, which is what these
  tests compare: held off on them, its own tests are in test_phase203.py"""
  saved = P.PULL_AWAY_CUT
  P.PULL_AWAY_CUT = False
  yield
  P.PULL_AWAY_CUT = saved


@pytest.fixture
def sw():
  names = ("LANE_AVOID_RELEASE", "LANE_AVOID_WITHHELD", "LANE_AVOID_WITHHELD_CURVE", "LANE_INNER_SHARE", "LANE_CENTER_KI", "LANE_FIT_GAIN")
  saved = {k: getattr(cd, k) for k in names}
  psaved = {k: getattr(P, k) for k in dir(P) if k.startswith("LANE_AVOID_")}
  cd.LANE_AVOID_RELEASE = True
  cd.LANE_AVOID_WITHHELD = True
  cd.LANE_AVOID_WITHHELD_CURVE = False   # (Phase 186 weights the published share in curves: test_phase186.py)
  cd.LANE_INNER_SHARE = False            # (Phase 189 adds a share of its own: test_phase189.py)
  P.LANE_AVOID_RELEASE_OFF_WIRE = True
  P.LANE_AVOID_OFF_WIRE_PLAY = 0           # (Phase 190: the play on request + share and the limit against the wheel, which
  P.LANE_AVOID_OFF_WIRE_AHEAD = 1000       # stands still in these tests: test_phase190.py)
  P.LANE_AVOID_OFF_WIRE_FALL_FRAMES, P.LANE_AVOID_OFF_WIRE_KEEP_WITH_HAND = 1, False   # (Phase 191: test_phase191.py)
  yield
  for k, v in saved.items():
    setattr(cd, k, v)
  for k, v in psaved.items():
    setattr(P, k, v)


# ---- shipped values ---------------------------------------------------------------------------------------------------

def test_shipped_values():
  assert cd.LANE_AVOID_RELEASE is True and cd.LANE_AVOID_WITHHELD is True   # the request keeps the release
  assert P.LANE_AVOID_RELEASE_OFF_WIRE is True
  assert P.LANE_AVOID_OFF_WIRE_MAX_DEG == 3.0
  assert (P.LANE_AVOID_OFF_WIRE_HARD_NM, P.LANE_AVOID_OFF_WIRE_SOFT_NM, P.LANE_AVOID_OFF_WIRE_LIGHT_NM) == (115.0, 90.0, 60.0)
  assert (P.LANE_AVOID_OFF_WIRE_SOFT_FRAMES, P.LANE_AVOID_OFF_WIRE_LIGHT_FRAMES) == (3, 5)
  assert (P.LANE_AVOID_OFF_WIRE_QUIET_FRAMES, P.LANE_AVOID_OFF_WIRE_FADE_IN_FRAMES) == (30, 50)
  assert P.LANE_AVOID_OFF_WIRE_HARD_NM < P.FAST_RETURN_NM == 120.0   # every strict raw frame is a hard frame
  # the press thresholds are untouched (owner rule 2)
  assert P.ACIGAIN_PRESS_RAW_NM == 350.0 and P.FAST_RETURN_TOP_NM == 280.0
  assert ccmod._P183_LA == frozenset(('la_q', 'la_bus_last_c', 'la_w', 'la_quiet', 'la_light_run', 'la_soft_run',
                                      'la_gain_cap', 'la_active', 'la_lag', 'la_why'))   # (la_why: Phase 198, log only)


# ---- controlsd: the request is untouched, the published share is the shadow terms minus the real ones -----------------

def _dodge_run(n_settle=600, n_dodge=200, n_back=300):
  """settle on the lane centre, the plan 60 cm aside for 2 s, then back; per frame (correction, P+e+fit, withheld)"""
  s = types.SimpleNamespace()
  rows = []
  for m, n in ((model(), n_settle), (model(plan_shift=-0.60), n_dodge), (model(), n_back)):
    for _ in range(n):
      out, s = term(m, v=V, n=1, s=s)
      rows.append((out, s._lc_p + s._lc_f + s._lc_e, s._lc_i, float(getattr(s, "_lc_wh_out", 0.0)), s._lc_wa))
  return np.array(rows), s


def test_request_and_existing_states_are_untouched(sw):
  on, s_on = _dodge_run()
  cd.LANE_AVOID_WITHHELD = False
  off, s_off = _dodge_run()
  assert np.array_equal(on[:, :3], off[:, :3]) and np.array_equal(on[:, 4], off[:, 4])   # correction, parts, integral, wa
  assert not hasattr(s_off, "_lc_wh") and not np.any(off[:, 3])
  st_on = {k: v for k, v in vars(s_on).items() if not k.startswith("_lc_wh")}
  assert st_on.keys() == vars(s_off).keys()
  for k, v in st_on.items():
    assert v == getattr(s_off, k) or (v != v and getattr(s_off, k) != getattr(s_off, k)), k
  assert np.abs(on[:, 3]).max() > 20e-6 and np.any(on[:, 4] < 0.05)     # the release acted and a share was withheld


def test_withheld_share_is_the_parts_without_the_release_minus_the_parts_sent(sw):
  cd.LANE_CENTER_KI = 0.0   # (the integral is held, not removed, by the release: it is not part of the share)
  on, _ = _dodge_run()
  cd.LANE_AVOID_RELEASE = False
  nor, _ = _dodge_run()
  diff = nor[:, 1] - on[:, 1]
  assert np.abs(diff).max() > 20e-6
  assert on[:, 3] == pytest.approx(diff, abs=1e-12)                     # the shadow filters' output minus the real ones
  assert np.all(on[:600, 3] == 0.0)                                     # nothing before the release
  assert abs(on[-1, 3]) < 0.05 * np.abs(on[:, 3]).max()                 # and it fades with the recovery


def test_withheld_share_follows_the_lane_term_resets(sw):
  _, s = _dodge_run(n_back=0)
  assert abs(s._lc_wh) > 1e-6
  s._lc_p = float("nan")                                                # non-finite filters reset every part
  term(model(plan_shift=-0.60), v=V, n=1, s=s)
  assert s._lc_wh == 0.0 and s._lc_wh_out == 0.0
  _, s = _dodge_run(n_back=0)
  term(model(plan_shift=-0.60), v=V, n=100, s=s, usable=False)          # no usable lane: decays with the parts' low-pass
  assert abs(s._lc_wh) < 1e-3 * 20e-6 + 1e-9 or abs(s._lc_wh) < 0.05 * abs(_dodge_run(n_back=0)[1]._lc_wh)


# ---- controlsd: the published field through state_control ---------------------------------------------------------------

def _chain(n, fault_from=None, lat_off=None, py=None, withheld=True):
  e = _load("e184_p183", "probes", "qa", "e184_solo_identity.py")
  ch = _load("replay_chain_p183", "replay_chain.py")
  s, cdm, log = e.mk_controls(real_vm=True)
  saved = cdm.LANE_AVOID_WITHHELD
  cdm.LANE_AVOID_WITHHELD = withheld
  s.sm.alive = {"carStateSP": True, "liveLocationKalman": False}
  s.sm.seen = dict(s.sm.alive); s.sm.frame = 0; s.sm.recv_frame = {"liveLocationKalman": 0}
  s.sm["carStateSP"] = types.SimpleNamespace(handFlags=0, steerGuardFlags=0, rainWeight=0.0, mdpsZeroFastDeg=0.0,
                                             mdpsZeroCompDeg=0.0, mdpsZeroBusDeg=0.0)
  s.sm["liveLocationKalman"] = types.SimpleNamespace(angularVelocityCalibrated=types.SimpleNamespace(value=[0.0] * 3, valid=False))
  rows = []
  try:
    for k in range(n):
      lat = not (lat_off is not None and lat_off[0] <= k < lat_off[1])
      st = dict(k=0.0, dk=0.0, e=0.0, psi=0.0, py=py(k) if py else 0.0, kl_ratio=1.0, width=3.5, wgrow=0.0, xscale=1.0,
                act_off=0.0, fault="nan" if (fault_from is not None and k >= fault_from) else None, fidx=3, lcs=0, lcd=0,
                pl=0.95, pr=0.95, ystd=0.01)
      if k % 5 == 0:
        s.sm["modelV2"] = e.synth_model(None, log, st, 20.0); s.sm.logMonoTime["modelV2"] = k
      cs = s.sm["carState"]
      cs.vEgo = 20.0; cs.steeringAngleDeg = 0.0; cs.steeringPressed = False; cs.steeringTorque = 0.0
      s.get_lat_active = (lambda sm, aa=lat: aa)
      s.sm.frame = k
      CC, _ = cdm.Controls.state_control(s)
      rows.append((float(CC.actuators.steeringAngleDeg), ch.ccsp_withheld(s), bytes(CC.to_bytes())))
  finally:
    cdm.LANE_AVOID_WITHHELD = saved
  return rows


def _dodge_py(k):
  return -0.6 if 500 <= k < 700 else 0.0


def test_state_control_publishes_the_share_and_the_request_is_unchanged(sw):
  on = _chain(900, py=_dodge_py)
  off = _chain(900, py=_dodge_py, withheld=False)
  assert [r[2] for r in on] == [r[2] for r in off]                     # CarControl bytes identical every frame
  wh = np.array([r[1] for r in on])
  assert np.abs(wh).max() > 0.2 and np.all(wh[:500] == 0.0) and not np.any([r[1] for r in off])
  cd.LANE_AVOID_RELEASE = False                                          # the request-side removal (report 211)
  nor = _chain(900, py=_dodge_py)
  d = np.array([b[0] - a[0] for a, b in zip(on, nor)])
  j = np.flatnonzero(np.abs(wh) > 0.5 * np.abs(wh).max())
  assert len(j) > 30 and np.all(np.sign(wh[j]) == np.sign(d[j]))        # same direction as the request without the release
  assert 0.6 < float(np.median(wh[j] / d[j])) < 1.4                     # and about its size (the integral is not in it)


def test_state_control_share_resets_with_lateral_off_and_follows_the_nonfinite_ramp(sw):
  r = _chain(800, py=_dodge_py, lat_off=(600, 620))
  wh = np.array([x[1] for x in r])
  assert abs(wh[599]) > 0.1 and np.all(wh[600:620] == 0.0)
  r = _chain(700, py=_dodge_py, fault_from=600)
  wh = np.array([x[1] for x in r])
  ramp = (cd.MODEL_NONFINITE_RAMP_END_S - np.arange(1, 101) * 0.01) / (cd.MODEL_NONFINITE_RAMP_END_S - cd.MODEL_NONFINITE_HOLD_S)
  assert abs(wh[599]) > 0.1
  assert wh[600:700] == pytest.approx(wh[599] * np.cumprod(np.clip(ramp, 0.0, 1.0)), rel=1e-6, abs=1e-9)


def test_plumbing():
  src = open(os.path.join(ROOT, "openpilot", "cereal", "custom.capnp")).read()
  assert "laneAvoidWithheldDeg @14 :Float32;" in src and "slipHoldSide @13 :Int8;" in src
  ext = open(os.path.join(ROOT, "openpilot", "sunnypilot", "selfdrive", "controls", "controlsd_ext.py")).read()
  assert "CC_SP.laneAvoidWithheldDeg = min(max(wh, -5.0), 5.0) if math.isfinite(wh) else 0.0" in ext
  from opendbc.car import structs
  assert structs.CarControlSP().laneAvoidWithheldDeg == 0.0
  # card.py's capnp -> dataclass conversion carries it to the car controller (and an old message reads 0)
  from openpilot.cereal import custom
  from openpilot.selfdrive.car.helpers import convert_carControlSP
  m = custom.CarControlSP.new_message(laneAvoidWithheldDeg=1.25, cornerAheadAddDeg=0.5)
  assert convert_carControlSP(m.as_reader()).laneAvoidWithheldDeg == 1.25
  assert convert_carControlSP(custom.CarControlSP.new_message().as_reader()).laneAvoidWithheldDeg == 0.0
  ch = _load("replay_chain_p183b", "replay_chain.py")
  f = ch.ccsp_withheld
  assert f(types.SimpleNamespace()) == 0.0 and f(types.SimpleNamespace(_lc_wh_deg=-9.0)) == -5.0
  assert f(types.SimpleNamespace(_lc_wh_deg=math.nan)) == 0.0 and f(types.SimpleNamespace(_lc_wh_deg=1.25)) == 1.25
  assert 'x["lane_avoid_withheld_deg"] = wh' in inspect.getsource(ch.run)
  assert "lane_avoid_withheld_deg" in inspect.signature(Sim.step).parameters


# ---- car controller ---------------------------------------------------------------------------------------------------

def _run(on, n, inp, rec=None):
  """one Sim per configuration; inp(k) -> step kwargs (+ 'add'); returns per frame (act, bus, gain, la_q, wheel, s2)"""
  saved = P.LANE_AVOID_RELEASE_OFF_WIRE
  P.LANE_AVOID_RELEASE_OFF_WIRE = on
  s = Sim()
  if rec is not None:
    orig = s.cc._lane_avoid_bus
    def wrap(CS, gain_tx, bus_tx, wheel, s2, gov_can, grip, tqa, active):
      rec.append((gov_can, active, s.cc.la_bus_last_c))
      return orig(CS, gain_tx, bus_tx, wheel, s2, gov_can, grip, tqa, active)
    s.cc._lane_avoid_bus = wrap
  rows = []
  try:
    for k in range(n):
      x = dict(inp(k))
      add = x.pop("add", None)
      s.step(lane_avoid_withheld_deg=add, cruise_enabled=True, lane_prob_min=1.0, **x)
      m = s.lkas_alt()
      w, s2 = x.get("wheel", 0.0), x.get("mdps_angle_2", x.get("wheel", 0.0))
      rows.append((m["LKAS_ANGLE_ACTIVE"] == 2, m["ADAS_StrAnglReqVal"], m["ADAS_ACIAnglTqRedcGainVal"], s.cc.la_q, w, s2,
                   bool(s.cc.driver_pressed), bool(getattr(s.cc, "fr_falling", False)), bool(s.cc.steer_debug_flags & ccmod.SF_EPS_PRESSED)))
  finally:
    P.LANE_AVOID_RELEASE_OFF_WIRE = saved
  return rows, s


def _steady(add=1.2, v=20.0, hand=None, n=400, **kw):
  def inp(k):
    tq = hand(k) if hand else 0.0
    return dict(v=v, tq=tq, wheel=2.0, cmd=2.0, add=add, **kw)
  return inp


@pytest.mark.usefixtures("_before_phase201")
def test_hands_off_the_add_is_on_the_bus(sw):
  base, _ = _run(False, 400, _steady())
  on, s = _run(True, 400, _steady())
  assert all(a[1] == b[1] and a[2] == b[2] for a, b in zip(base, on[:1]))
  assert on[-1][1] == pytest.approx(base[-1][1] + 1.2) and on[-1][2] == base[-1][2] and on[-1][3] == 12
  # fades in after the quiet time: never a jump, at most the panda window per frame
  q = [r[3] for r in on]
  assert q[P.LANE_AVOID_OFF_WIRE_QUIET_FRAMES - 1] == 0 and max(abs(a - b) for a, b in zip(q[1:], q[:-1])) <= 1
  neg, _ = _run(True, 400, _steady(add=-0.8))
  assert neg[-1][1] == pytest.approx(base[-1][1] - 0.8)
  big, _ = _run(True, 400, _steady(add=7.0))
  assert big[-1][1] == pytest.approx(base[-1][1] + P.LANE_AVOID_OFF_WIRE_MAX_DEG)   # capped
  nan, _ = _run(True, 400, _steady(add=float("nan")))
  assert [r[:3] for r in nan] == [r[:3] for r in base]


@pytest.mark.usefixtures("_before_phase201")
def test_kill_is_bit_identical(sw):
  def inp(k):
    return dict(v=22.0, tq=(200.0 if 250 <= k < 300 else 30.0 * math.sin(k / 7.0)), wheel=1.5 + 0.5 * math.sin(k / 40.0),
                cmd=1.5 + 0.6 * math.sin(k / 40.0), add=1.5 * math.sin(k / 60.0), lat_active=not 500 <= k < 520,
                blinker=600 <= k < 650)
  def digest(on, feed):
    saved = P.LANE_AVOID_RELEASE_OFF_WIRE
    P.LANE_AVOID_RELEASE_OFF_WIRE = on
    s = Sim(); h = hashlib.sha256(); states = []
    try:
      for k in range(800):
        x = dict(inp(k)); add = x.pop("add")
        msgs = s.step(lane_avoid_withheld_deg=add if feed else None, cruise_enabled=True, lane_prob_min=1.0, **x)
        h.update(repr(msgs).encode())
        states.append({a: v for a, v in vars(s.cc).items() if a not in ccmod._P183_LA and a not in ('_cc_sp', 'pto_in')
                       and (v is None or isinstance(v, (bool, int, float, str, tuple)))})
    finally:
      P.LANE_AVOID_RELEASE_OFF_WIRE = saved
    return h.hexdigest(), states
  ref = digest(False, False)
  assert digest(False, True) == ref                                      # the kill ignores the fed share
  assert digest(True, False) == ref                                      # no share fed: the step does nothing
  assert digest(True, True)[0] != ref[0]                                 # (the share does reach the message)


def test_the_window_only_holds_the_add_back(sw):
  # a window narrower than the build's own motion (d = 0: the incoming bus leaves it every frame it moves, as a first
  # active frame after a passive one can): with no share the incoming message goes out as it is - the window never puts
  # an add on; with a share the add never goes beyond it nor the other way
  def inp(k):
    w = 2.0 + 0.5 * math.sin(k / 30.0)
    return dict(v=25.0, tq=0.0, wheel=w, cmd=w + 0.4 * math.sin(k / 9.0), lat_active=not 200 <= k < 220,
                add=0.0 if k < 400 else 1.0)
  def narrow(s):
    orig = s.cc._lane_avoid_bus
    def wrap(CS, gain_tx, bus_tx, wheel, s2, gov_can, grip, tqa, active):
      return orig(CS, gain_tx, bus_tx, wheel, s2, (0, gov_can[1], gov_can[2]) if gov_can else gov_can, grip, tqa, active)
    s.cc._lane_avoid_bus = wrap
  base, _ = _run(False, 700, inp)
  saved = P.LANE_AVOID_RELEASE_OFF_WIRE
  P.LANE_AVOID_RELEASE_OFF_WIRE = True
  s = Sim(); narrow(s); rows = []
  try:
    for k in range(700):
      x = dict(inp(k)); add = x.pop("add")
      s.step(lane_avoid_withheld_deg=add, cruise_enabled=True, lane_prob_min=1.0, **x)
      m = s.lkas_alt(); rows.append((m["LKAS_ANGLE_ACTIVE"] == 2, m["ADAS_StrAnglReqVal"], m["ADAS_ACIAnglTqRedcGainVal"], s.cc.la_q))
  finally:
    P.LANE_AVOID_RELEASE_OFF_WIRE = saved
  assert [r[:3] for r in rows[:400]] == [r[:3] for r in base[:400]]
  assert sum(abs(base[k][1] - base[k - 1][1]) > 0.05 for k in range(1, 400) if base[k][0]) > 50   # (it did move)
  q = [r[3] for r in rows]
  assert all(0 <= x <= 10 for x in q[400:]) and max(q[400:]) > 0


@pytest.mark.usefixtures("_before_phase201")
def test_hard_hand_frame_puts_the_add_into_the_hand_range_or_cuts_the_gain(sw):
  # wheel 2.5, request 2.0, add +1.2: the add carries the bus past the wheel - a hand takes it off (gain cut while the
  # window holds part of it on the far side of the wheel)
  inp = _steady(hand=lambda k: 200.0 if k >= 350 else 0.0)
  def inp2(k):
    x = inp(k); x["wheel"] = 2.5 if k >= 350 else 2.0
    return x
  base, _ = _run(False, 420, inp2)
  on, s = _run(True, 420, inp2)
  assert on[349][3] == 12
  for k in range(350, 420):
    (_, bb, gb, *_), (_, bo, go, q, w, s2, *_) = base[k], on[k]
    assert go <= gb + 1e-9
    for wh in (w, s2):
      assert go * abs(bo - wh) <= gb * abs(bb - wh) + 1e-9
  assert on[350][2] < base[350][2]                                       # the window could not clear it: gain cut
  for k in range(351, 420):                                              # and it climbs back at the 37a rise cap at most
    assert on[k][2] <= on[k - 1][2] + P.ACIGAIN_RATE_UP_CAP_V[0] + 1e-9
  # (Phase 190: the part that stands toward the wheel goes over the fade, not at once)
  n = P.LANE_AVOID_OFF_WIRE_FADE_OUT_FRAMES + 5 if P.LANE_AVOID_OFF_WIRE_GENTLE else 10
  assert any(r[3] == 0 for r in on[350:350 + n]) and on[419][1] == base[419][1]
  # the add toward the wheel stays on a single hard frame (no held hand): wheel beyond the bus with the add
  spike = _steady(hand=lambda k: 130.0 if k == 350 else 0.0)
  def inp3(k):
    x = spike(k); x["wheel"] = 4.0
    return x
  b3, _ = _run(False, 360, inp3)
  o3, _ = _run(True, 360, inp3)
  assert o3[350][3] == 12 and o3[350][2] == b3[350][2]                   # toward the wheel: kept, gain untouched
  assert all(r[3] == 12 for r in o3[350:360])                            # one hard frame is not a held hand
  # ... and away from the wheel it moves into the hand range in that frame (no gain cut where the window allows it)
  slow = _steady(add=-0.3, v=8.0, hand=lambda k: 130.0 if k == 350 else 0.0)   # (the request 1.6 deg on the bus here)
  b4, _ = _run(False, 360, slow)
  o4, _ = _run(True, 360, slow)
  assert b4[350][1] < o4[350][4] and o4[349][3] == -3                    # wheel beyond the bus, the add away from it
  assert o4[350][3] == 0 and o4[350][1:3] == b4[350][1:3]
  assert o4[359][3] == -3                                                # and back the next frames (not a held hand)


@pytest.mark.usefixtures("_before_phase201")
def test_held_hand_takes_it_off_and_it_comes_back_after_the_quiet_time(sw):
  on, _ = _run(True, 700, _steady(hand=lambda k: 70.0 if 300 <= k < 400 else 0.0))
  q = [r[3] for r in on]
  assert q[299] == 12 and q[303] == 12                                   # 60-90 Nm counts after LIGHT_FRAMES in a row
  assert q[320] == 0 and all(x == 0 for x in q[320:400 + P.LANE_AVOID_OFF_WIRE_QUIET_FRAMES])
  assert q[699] == 12 and max(abs(a - b) for a, b in zip(q[1:], q[:-1])) <= 3
  soft, _ = _run(True, 500, _steady(hand=lambda k: 95.0 if 300 <= k < 302 else 0.0))
  assert all(r[3] == 12 for r in soft[290:320])                          # two frames at 95 Nm: no held hand
  press, _ = _run(True, 500, _steady(hand=lambda k: 0.0, pressed=None))
  assert press[-1][3] == 12


@pytest.mark.usefixtures("_before_phase201")
def test_gates_take_it_off(sw):
  for kw in (dict(blinker=True), dict(blinker_right=True)):
    def inp(k, kw=kw):
      x = _steady()(k)
      if k >= 300:
        x.update(kw)
      return x
    on, _ = _run(True, 400, inp)
    assert on[299][3] == 12 and on[399][3] == 0
  on, _ = _run(True, 500, lambda k: dict(_steady()(k), lat_active=not 300 <= k < 310))
  assert on[299][3] == 12 and on[305][0] is False and on[310][3] == 0 and on[499][3] == 12   # passive: restarts from 0


def test_panda_window_from_the_angle_really_sent(sw):
  rng = random.Random(1830)
  def inp(k):
    t = k * 0.01
    return dict(v=12.0 + 15.0 * (0.5 + 0.5 * math.sin(t / 3.0)), tq=0.0, wheel=4.0 * math.sin(t / 1.1),
                cmd=4.0 * math.sin(t / 1.1) + (3.0 if (k // 150) % 2 else -3.0), add=2.5 * math.sin(t / 0.7) + rng.uniform(-0.3, 0.3))
  rec = []
  on, _ = _run(True, 2000, inp, rec=rec)
  n_add = 0
  for k in range(1, 2000):
    gov, act, last = rec[k]
    if not act or gov is None or last is None:
      continue
    d_c, a_c, _ = gov
    c = int(round(on[k][1] * 10.0))
    assert abs(c - last) <= d_c and abs(c) <= a_c                        # within the window of the angle sent last
    n_add += on[k][3] != 0
  assert n_add > 500


@pytest.mark.parametrize("v_kph,sign", [(90, 1.0), (120, -1.0), (140, 1.0)])
def test_at_the_envelope_the_window_shrinks_the_add_and_never_drops_it_at_once(sw, v_kph, sign):
  # the request 2.5 deg inside the lateral-acceleration envelope, an add of 3 deg pointing out: the add stops at the
  # envelope; when the request then steps 2 deg further out the window holds neither last frame's add nor the asked one
  # - the add shrinks as far as the window needs (the bus stays where it was), it does not drop to 0 in one frame (a jump
  # back by the whole add, beyond the panda's rate window)
  from opendbc.car.lateral import get_max_angle_vm
  probe = Sim()
  v = v_kph / 3.6
  env = max(int(get_max_angle_vm(v, probe.cc.BASELINE_VM, probe.cc.params) * 10.0) - 1, 5) / 10.0
  def inp(k):
    c = sign * (env - 2.5 if k < 500 else env - 0.5)
    return dict(v=v, tq=0.0, wheel=c, cmd=c, add=sign * 3.0)
  rec = []
  on, _ = _run(True, 900, inp, rec=rec)
  n_held = 0
  for k in range(1, 900):
    gov, act, last = rec[k]
    if not act or gov is None or last is None:
      continue
    d_c, a_c, _ = gov
    c = int(round(on[k][1] * 10.0))
    assert abs(c - last) <= d_c and abs(c) <= a_c, (k, c, last, d_c, a_c)   # within the window of the angle sent last
    n_held += on[k][3] * on[k - 1][3] > 0 and abs(on[k][3]) < abs(on[k - 1][3])
  assert sign * on[499][3] > 0 and n_held > 0                            # the add was on and was shrunk, not dropped


def test_a_single_strict_raw_frame_is_a_hard_frame(sw):
  # a step grab whose first frame is 121 Nm (strict: raw >= 120 rising) with no EPS flag and no held hand before it, the
  # add pointing away from the wheel: that frame already carries no more gain and gain x |bus - wheel| than the kill
  for tq in (116.0, 121.0, 125.0):
    def inp(k, tq=tq):
      x = _steady(add=-0.6, v=8.0)(k)
      x["tq"] = tq if k >= 350 else 0.0
      x["wheel"] = 2.5
      return x
    base, _ = _run(False, 352, inp)
    on, _ = _run(True, 352, inp)
    assert on[349][3] < 0                                                # the add was on, away from the wheel
    (_, bb, gb, *_), (_, bo, go, q, w, s2, *_) = base[350], on[350]
    assert go <= gb + 1e-9 and (go, bo) != (gb, bb) or q == 0, (tq, q)
    for wh in (w, s2):
      assert go * abs(bo - wh) <= gb * abs(bb - wh) + 1e-9, (tq, go, bo, gb, bb)


@pytest.mark.usefixtures("_before_phase201")
def test_rain_mode_takes_it_off(sw):
  # the Phase 151 rain output stages keep their own slew / slip-hold contracts: in rain mode the add comes off (at the
  # panda rate) and stays off (rain mode: 5 s after the lever goes to LOW)
  def inp(k):
    x = _steady(n=1300)(k)
    if k >= 300:
      x.update(wiper=True, wiper_mode=2)
    return x
  on, s = _run(True, 1300, inp)
  assert on[299][3] == 12 and on[799][3] >= 10 and s.cc.rain_active and all(r[3] == 0 for r in on[900:])


@pytest.mark.usefixtures("_before_phase201")
def test_rejected_echo_restarts_from_the_measured_angle(sw):
  on, s = _run(True, 400, lambda k: dict(_steady()(k), tx_rejected=k == 300, mdps_angle_2=2.0))
  # the window is taken around STEERING_ANGLE_2 (2.0 = the incoming bus here), not around the angle sent last (3.2): the
  # add can come off in that frame, and it fades back in from 0
  assert on[299][3] == 12 and on[300][3] == 0 and s.cc.la_w == 1.0 and on[399][3] == 12
  assert on[301][3] <= on[300][3] + 1


@pytest.mark.usefixtures("_before_phase201")
def test_relay_check_and_bus_shift_telemetry_include_the_add(sw):
  on, s = _run(True, 300, _steady())
  assert s.cc.la_q == 12 and s.cc.mdps_zero_bus_deg() == pytest.approx((s.cc.mzc_bus_c + s.cc.cc_q + 12) / 10.0)
  src = inspect.getsource(ccmod.CarController._gw_relayed)
  assert "la_q" in ccmod._SHIFTS_RELAY[0] and "req -= sum(first) / 10.0" in src   # (from the one table of bus shifts)


def test_post_step_order_and_clone():
  src = inspect.getsource(ccmod.CarController.create_canfd_msgs)
  i_cc, i_ay = src.index("self._cmd_catchup_bus("), src.index("self.ay_msg_last = gain_tx")
  i_la, i_tx = src.index("self._lane_avoid_bus("), src.index("self._tx_envelope_passive(")
  assert i_cc < i_ay < i_la < i_tx
  assert "if k in _P183_LA:" in inspect.getsource(ccmod.CarController._p145_same)
  assert "self.p145_kind is not None" in inspect.getsource(ccmod.CarController._lane_avoid_bus)


# ---- the strict-frame rule: seeded fuzz against the build with the switch off ------------------------------------------

def _fuzz_inputs(seed, n):
  rng = np.random.RandomState(seed)
  v = np.clip(18.0 + np.cumsum(rng.normal(0, 0.05, n)), 9.0, 33.0)
  cmd = np.cumsum(rng.normal(0, 0.06, n)); cmd -= np.convolve(cmd, np.ones(400) / 400, mode="same")
  add = np.zeros(n); k = 0
  while k < n:
    L = rng.randint(50, 600)
    if rng.rand() < 0.6:
      a = rng.uniform(-2.8, 2.8)
      add[k:k + L] = a * np.sin(np.linspace(0, np.pi, min(L, n - k)))
    k += L
  tq = rng.normal(0, 15, n)
  for _ in range(n // 300):                     # grabs: most of them a step (no light / soft frames before the hard one)
    s0 = rng.randint(0, n - 10); dur = rng.randint(1, 200); pk = rng.uniform(60, 450) * rng.choice([-1, 1])
    ramp = 1 if rng.rand() < 0.7 else rng.randint(2, 20)
    for t in range(s0, min(n, s0 + dur)):
      tq[t] += pk * min(1.0, (t - s0 + 1) / ramp, (s0 + dur - t) / ramp)
  eps = np.zeros(n, bool)                       # the EPS flag on its own (no torque before it)
  for _ in range(n // 300):
    s0 = rng.randint(0, n - 20); eps[s0:s0 + rng.randint(1, 15)] = True
  wheel = np.zeros(n); w = 0.0
  for i in range(n):
    w += 0.15 * (cmd[i] + add[i] * 0.5 - w) + 0.004 * tq[i] * 0.1
    wheel[i] = w
  s2 = wheel + rng.normal(0, 0.05, n) + 0.3 * np.sin(np.arange(n) / 500.0)
  rej = rng.rand(n) < 0.002
  blk = np.zeros(n, bool)
  for _ in range(3):
    s0 = rng.randint(0, n - 300); blk[s0:s0 + rng.randint(50, 300)] = True
  lat = np.ones(n, bool); s0 = rng.randint(0, n - 100); lat[s0:s0 + 30] = False
  return [dict(v=float(v[i]), tq=float(tq[i]), wheel=float(wheel[i]), cmd=float(cmd[i]), add=float(add[i]),
               mdps_angle_2=float(s2[i]), tx_rejected=bool(rej[i]), blinker=bool(blk[i]), lat_active=bool(lat[i]),
               **({"pressed": True} if eps[i] else {}))
          for i in range(n)]


@pytest.mark.usefixtures("_before_phase203")
@pytest.mark.parametrize("seed", [183, 1830, 18300])
def test_strict_frames_never_above_the_build_without_the_switch(sw, seed):
  X = _fuzz_inputs(seed, 9000)
  base, _ = _run(False, len(X), lambda k: X[k])
  on, _ = _run(True, len(X), lambda k: X[k])
  n_strict = n_strict_add = n_add = n_diff = 0
  for k, (b, o) in enumerate(zip(base, on)):
    ab, bb, gb = b[0], b[1], b[2] if b[0] else 0.0
    ao, bo, go = o[0], o[1], o[2] if o[0] else 0.0
    tqa = abs(X[k]["tq"])
    strict = o[8] or b[6] or o[6] or (tqa >= P.FAST_RETURN_NM and not (b[7] and o[7]))
    n_add += o[3] != 0
    n_diff += (bo, go) != (bb, gb)
    if not strict:
      continue
    n_strict += 1
    n_strict_add += on[k - 1][3] != 0
    assert go <= gb + 1e-9, (k, go, gb)
    for wh in (o[4], o[5]):
      fo = go * abs(bo - wh) if ao else 0.0
      fb = gb * abs(bb - wh) if ab else 0.0
      assert fo <= fb + 1e-9, (k, fo, fb)
  assert n_add > 1000 and n_diff > 1000 and n_strict > 1000 and n_strict_add > 40   # (the rule is exercised)


# ---- the panda oracle with the add fed: every frame passive or accepted, strict frames not above the kill --------------

def _oracle_wh(seed, n):
  """a withheld share as controlsd may send it: episodes of either sign up to past the 3 deg cap, smooth or stepped"""
  rng = np.random.default_rng(18300 + seed)
  wh = np.zeros(n)
  k = int(rng.integers(0, 200))
  while k < n:
    L = int(rng.integers(50, 2000))
    if rng.random() < 0.6:
      t = np.linspace(0.0, 1.0, min(L, n - k))
      a = float(rng.uniform(-3.5, 3.5))
      wh[k:k + L] = a * (np.sin(np.pi * t) if rng.random() < 0.5 else np.minimum(1.0, 5.0 * t))
    k += L + int(rng.integers(0, 300))
  return wh


def _oracle_envelope(v_kph, sign, kind):
  """the request 2.5 deg inside the lateral-acceleration envelope with an add of 3 deg pointing out, then the request
  steps out / the speed rises (the envelope shrinks) / the request ramps past it"""
  ti = _invariants()
  n = 1500
  env = ti.envelope_can(Sim().cc, v_kph * ti.KPH) / 10.0
  sc = ti.quiet(n, v_kph, cmd=sign * (env - 2.5), wheel=sign * (env - 2.5))
  sc["wh"] = np.zeros(n)
  sc["wh"][200:] = sign * 3.0
  if kind == "step":
    sc["cmd"][700:] = sign * (env - 0.5)
  elif kind == "speed":
    sc["v"] = np.linspace(v_kph, v_kph + 25.0, n) * ti.KPH
  else:
    sc["cmd"] = sign * np.clip(np.linspace(env - 4.0, env + 1.0, n), 0.0, None)
  return sc


def _invariants():
  import phase_tests.test_invariants as ti
  return ti


@pytest.mark.usefixtures("_before_phase203")
@pytest.mark.parametrize("pre_turn", [False, True], ids=["alone", "shipped"])
@pytest.mark.usefixtures("_before_phase201_env")
@pytest.mark.parametrize("case", ["gen45", "gen47", "gen49", "gen51", "env90step", "env120speed", "env140ramp"])
def test_panda_contract_and_strict_frames_with_the_add(panda, case, pre_turn):   # noqa: F811
  """alone: the pre-turn removal (Phase 182) held off, so this step cuts by itself; shipped: with it (the last step cuts)
  against the build without both"""
  ti = _invariants()
  on = dict(CORNER_PRETURN_OFF_WIRE=pre_turn)
  kill = dict(CORNER_PRETURN_OFF_WIRE=False, LANE_AVOID_RELEASE_OFF_WIRE=False)
  if case.startswith("gen"):
    sc = ti.gen(int(case[3:]))
    sc["wh"] = _oracle_wh(int(case[3:]), sc["n"])
  else:
    v_kph = int("".join(ch for ch in case if ch.isdigit()))
    sc = _oracle_envelope(v_kph, 1.0 if case != "env120speed" else -1.0, case[3 + len(str(v_kph)):])
  with ti.cfg(**on):
    o = ti.run(sc, panda)                                                # closed loop, every frame to the panda
  bad = [(int(k), o["cls"][k]) for k in np.flatnonzero(~o["ok"]) if o["cls"][k] not in ti.REJECT_ALLOWED]
  assert not bad, (case, bad[:5])
  with ti.cfg(**kill):
    ko = ti.run(sc, panda)
  assert int((~o["ok"]).sum()) <= int((~ko["ok"]).sum()), case        # no frame the panda drops that the kill sends
  with ti.cfg(**on):
    s = ti.run(sc, wheel=o["wheel"])                                     # open loop on the same wheel: this vs the kill
  with ti.cfg(**kill):
    k = ti.run(sc, wheel=o["wheel"])
  st = s["strict"] | k["strict"]
  both = s["act"] & k["act"] & st
  assert not (both & (s["gain"] > k["gain"] + 1e-9)).any(), case
  for ref in ("wheel", "s2"):
    f = s["gain"] * np.abs(s["des"] - s[ref]) - k["gain"] * np.abs(k["des"] - s[ref])
    assert not (both & (f > 1e-9)).any(), (case, ref, float(np.max(np.where(both, f, 0.0))))
  assert not (s["act"] & ~k["act"] & st).any(), case
  assert int(((s["des"] != k["des"]) & s["act"]).sum()) > 50, case      # (the add was on the bus)
