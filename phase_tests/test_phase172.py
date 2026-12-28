"""Phase 172 (values.py TX_ENVELOPE_PASSIVE): the reject loop at the lateral-acceleration envelope.

With the panda's reference on the wheel (after a dropped frame, a passive frame or an engagement) and the wheel outside
op's envelope by more than the per-frame window, no active frame meets both limits: the governor clips to the window,
then to the envelope, and the panda drops the frame and resets its reference to the wheel - every active frame dropped
until the wheel is back inside. Phase 172 sends such a frame passive (the Phase 38-3 frame: LKAS_ANGLE_ACTIVE=1, gain 0,
angle = STEERING_ANGLE_2) and lets the controller read the next frame as after a dropped frame.

  rig      : harness.Sim + the temp-dir panda build of test_phase75 (fixture `panda`; nothing is written into the tree).
             A frame the panda drops comes back as CarState.tx_rejected on the next frame, as on the car.
  pairs    : every scenario runs twice on the same inputs, with the kill (TX_ENVELOPE_PASSIVE = False: the build without
             the phase) and with the phase. Per frame: the LKAS_ALT signals, the panda's verdict, the controller state
             (every plain value and history except the phase's own, _P172_TXL) and the strict-frame flag.
  contract : with the phase every frame is accepted; a frame differs from the kill's only where the kill's frame was
             dropped, and then only in the three angle fields of a passive frame; the controller state is the kill's on
             every frame (the phase changes what is sent, nothing the controller computes).
Scenarios: the wheel outside the envelope at an engagement (reproA), held outside with a hand under the press threshold
and one event that puts the panda's reference on the wheel (reproB: a dropped frame, a one-frame lateral blip), a press
onset (reproC) inside and outside the envelope, rain (the Phase 151 output stage), the MDPS zero-offset shift with a
learned offset of either sign, a press during the loop, the window boundary at 60-120 km/h, the 38-2 resync frame (a
frame the panda drops outside this case: unchanged), a re-engage with a hand (the Phase 145 clone), and the method on its
own for the reference after a dropped frame, the speed history, the margins and the kill; and the kill's digest on the
loop scenarios: with this phase off it is the build without this phase, with the Phase 162 switch off too it is the road
build d2e16f2463."""
import hashlib
import zlib
from collections import deque

import numpy as np
import pytest

from phase_tests.harness import Sim, PRESS_DEBOUNCE_FRAMES
from phase_tests.test_phase75 import panda   # noqa: F401 - the temp-dir build of the panda safety code
from opendbc.car.lateral import get_max_angle_delta_vm, get_max_angle_vm
from opendbc.car.hyundai import carcontroller as ccmod
from opendbc.car.hyundai.values import CarControllerParams as P

KPH = 1 / 3.6
ANGLE_FIELDS = ("LKAS_ANGLE_ACTIVE", "ADAS_StrAnglReqVal", "ADAS_ACIAnglTqRedcGainVal")


# left out of the state digest: this phase's own state, Phase 162's (the step: its own tests pin it) and the state
# Phase 170 removed (constant at the shipped switches), so the digests compare across builds with and without them
P170_REMOVED = ("lfa_handoff", "lfa_handoff_tries", "lfa_handoff_done", "wiper_stale_frames", "parking_cruise_frames")
_STATE_SKIP = (frozenset(ccmod._P172_TXL) | frozenset(getattr(ccmod, "_P162_CC", ())) | frozenset(P170_REMOVED)
               | frozenset(getattr(ccmod, "_P182_PTO", ()))    # (Phase 182: the step after this one, its own state)
               | frozenset(getattr(ccmod, "_P205_LOG", ()))    # (Phase 205: log only, written and never read - test_phase205)
               | frozenset(getattr(ccmod, "_P204_HCC", ()))    # (Phase 204: the count-form freeze instance's own state - test_phase204)
               | frozenset(getattr(ccmod, "_P214_LOG", ())))   # (Phase 214: log only, written and never read - test_phase214)
_STATE_SKIP_PREFIX = ("ay_", "la_", "pcr_")   # Phase 176 / 183 / 184 (later in the same build; held off in the digest tests)


@pytest.fixture
def _before_phase203():
  """the two digests (test_kill_digest_is_the_build_without_the_phase, test_both_kills_are_the_road_build) and the frame by frame
  comparison of controller state with the kill in test_reproC_press_onset are those of the build before Phase 203 (within 2 s
  of a press the message gain goes to 0 while the bus angle stands a degree or more beyond the wheel, and the step keeps
  four values of its own on the controller, which follow the message of each build): held off on these tests, its own
  tests are in test_phase203.py"""
  saved = P.PULL_AWAY_CUT
  P.PULL_AWAY_CUT = False
  yield
  P.PULL_AWAY_CUT = saved


def _state(cc):
  """the controller's plain values and histories, without the state named in _STATE_SKIP (CRC of their repr)"""
  out = []
  for k, x in cc.__dict__.items():
    if k in _STATE_SKIP or k.startswith(_STATE_SKIP_PREFIX):
      continue
    if x is None or isinstance(x, (bool, int, float, str, tuple)):
      out.append((k, x))
    elif isinstance(x, (list, deque)):
      out.append((k, tuple(x)))
    elif isinstance(x, dict):
      out.append((k, repr(x)))
    elif isinstance(x, (set, frozenset)):
      out.append((k, tuple(sorted(map(repr, x)))))
  return zlib.crc32(repr(out).encode())


def scene(n, v_kph, wheel, cmd, tq=0.0):
  """constant speed, request, wheel (SAS frame) and column torque, lateral on, no rain, no offset"""
  return dict(n=n, v=np.full(n, v_kph * KPH), wheel=np.full(n, float(wheel)), cmd=np.full(n, float(cmd)),
              tq=np.full(n, float(tq)), lat=np.ones(n, bool), rej=np.zeros(n, bool), b=0.0, c=None, wm=0, follow=0)


def run(pnd, sc, on=True, state=True):
  """the scenario through the real controller and the real panda (rejects fed back). follow > 0: closed loop, the wheel
  is the accepted bus angle `follow` frames earlier (test_phase75); else the scenario's wheel."""
  keep = P.TX_ENVELOPE_PASSIVE
  P.TX_ENVELOPE_PASSIVE = on
  try:
    init, rx, tx = pnd
    s = Sim()
    cc = s.cc
    init()
    n, b, c, wm, lag = sc["n"], sc["b"], sc["c"], sc["wm"], sc["follow"]
    o = dict(msg=[], ok=np.zeros(n, bool), strict=np.zeros(n, bool), st=[], txl=np.zeros(n, bool), s2=np.zeros(n),
             wheel=np.zeros(n), cc=cc)
    rej = False
    hist = deque([float(sc["wheel"][0])] * (lag + 1), maxlen=lag + 1) if lag else None
    for k in range(n):
      w = hist[0] if lag else float(sc["wheel"][k])
      v, tq = float(sc["v"][k]), float(sc["tq"][k])
      s2 = w + b
      rx(v, s2)
      s.step(v=v, tq=tq, wheel=w, cmd=float(sc["cmd"][k]), mdps_angle_2=s2, lat_active=bool(sc["lat"][k]),
             cruise_enabled=True, lane_prob_min=1.0, wiper=wm > 0, wiper_mode=wm, lfa_state=0,
             tx_rejected=rej or bool(sc["rej"][k]), mdps_zero_fast=None if c is None else (c, c, 30))
      m = dict(s.lkas_alt())
      ok = tx(m)
      rej = not ok
      o["msg"].append(m)
      o["ok"][k], o["s2"][k], o["wheel"][k], o["txl"][k] = ok, s2, w, cc.txl_passive
      o["strict"][k] = (s._press_frames >= PRESS_DEBOUNCE_FRAMES or bool(cc.driver_pressed)
                        or (abs(tq) >= 120.0 and not cc.fr_falling))
      if state:
        o["st"].append(_state(cc))
      if lag:
        hist.append(m["ADAS_StrAnglReqVal"] if (ok and m["LKAS_ANGLE_ACTIVE"] == 2) else hist[-1])
  finally:
    P.TX_ENVELOPE_PASSIVE = keep
  return o


def _gain(o):
  return np.array([m["ADAS_ACIAnglTqRedcGainVal"] if m["LKAS_ANGLE_ACTIVE"] == 2 else 0.0 for m in o["msg"]])


def _bus(o):
  return np.array([m["ADAS_StrAnglReqVal"] for m in o["msg"]])


def pair(pnd, sc):
  """(kill run, phase run, frames that differ) after the per-frame contract between the two"""
  kill, on = run(pnd, sc, on=False), run(pnd, sc, on=True)
  diff = [k for k in range(sc["n"]) if on["msg"][k] != kill["msg"][k]]
  for k in diff:
    m, mk = on["msg"][k], kill["msg"][k]
    assert not kill["ok"][k], ("a frame the panda accepts changed", k)
    assert m["LKAS_ANGLE_ACTIVE"] == 1 and mk["LKAS_ANGLE_ACTIVE"] == 2 and m["ADAS_ACIAnglTqRedcGainVal"] == 0.0, k
    assert abs(m["ADAS_StrAnglReqVal"] - on["s2"][k]) < 1e-9, k   # (the packer's passive angle: STEERING_ANGLE_2)
    assert {f: x for f, x in m.items() if f not in ANGLE_FIELDS} == {f: x for f, x in mk.items() if f not in ANGLE_FIELDS}, k
  assert np.flatnonzero(on["txl"]).tolist() == diff
  # the controller computes what the kill computes, every frame (the next frame reads a dropped frame's echo)
  bad = [k for k in range(sc["n"]) if on["st"][k] != kill["st"][k]]
  assert not bad, ("controller state differs from the kill's", bad[:5])
  # strict frames: never more message gain, nor gain x |bus - wheel| in either angle frame, than the kill's frame -
  # counting a frame the panda dropped as what it carried (the honest comparison is to nothing: the car got no frame;
  # the passive frame carries gain 0 and so is not above either)
  g, gk = _gain(on), _gain(kill)
  st = on["strict"]
  assert not (st & (g > gk + 1e-9)).any()
  for ref in (on["wheel"], on["s2"]):
    assert not (st & (g * np.abs(_bus(on) - ref) > gk * np.abs(_bus(kill) - ref) + 1e-9)).any()
  return kill, on, diff


def _engage_outside(v_kph, wheel, cmd, n=500, n_off=200):
  sc = scene(n, v_kph, wheel, cmd)
  sc["lat"][:n_off] = False
  return sc


def _held_outside(trig, wheel_out=27.0, v_kph=80.0, tq=200.0, hold=800):
  """the driver holds the wheel outside op's envelope (80 km/h: 22.8 deg) with a hand under the press threshold while
  op stays active with the request inside; `trig` puts the panda's reference on the wheel (test_invariants reproB)"""
  n = 1800 + hold
  sc = scene(n, v_kph, 15.0, 15.0)
  w = sc["wheel"]
  w[600:800] = np.linspace(15.0, wheel_out, 200)
  w[800:800 + hold] = wheel_out
  w[800 + hold:1000 + hold] = np.linspace(wheel_out, 15.0, 200)
  sc["tq"][600:1000 + hold] = tq
  if trig == "rej":
    sc["rej"][1000] = True
  elif trig == "blip":
    sc["lat"][1000] = False
  return sc


def _loop(pnd, sc, min_drops):
  kill, on, diff = pair(pnd, sc)
  drops = np.flatnonzero(~kill["ok"])
  assert len(drops) >= min_drops, len(drops)          # the kill shows the loop (the scenario still reaches it)
  assert on["ok"].all(), np.flatnonzero(~on["ok"])[:10]    # the panda never has to drop a frame
  assert diff == drops.tolist()                       # every dropped frame of the kill is a loop frame, and goes passive
  return kill, on


@pytest.mark.usefixtures("before_phase217")   # (Phase 217, later: the press floor held off - the rule this test pins: under a press no more gain, force or bus motion than the build before)
@pytest.mark.parametrize("v_kph,wheel,cmd", [(100, 20.0, 10.0), (100, 20.0, 20.0), (100, 17.0, 17.0), (60, 45.0, 45.0)])
def test_reproA_engage_with_the_wheel_outside(panda, v_kph, wheel, cmd):   # noqa: F811
  kill, on = _loop(panda, _engage_outside(v_kph, wheel, cmd), 1)


@pytest.mark.usefixtures("before_phase319")   # (Phase 319, later: reads the message gain as the chain's last gain)
@pytest.mark.parametrize("trig,wheel_out,v_kph,drops", [("rej", 27.0, 80.0, 200), ("blip", 27.0, 80.0, 4),
                                                        ("rej", 42.0, 60.0, 200), ("rej", 24.5, 80.0, 200)])
@pytest.mark.usefixtures("before_phase217")   # (Phase 217, later: the press floor held off - the rule this test pins: under a press no more gain, force or bus motion than the build before)
def test_reproB_held_outside(panda, trig, wheel_out, v_kph, drops):   # noqa: F811
  # (the blip: lateral off for a frame; the kill drops 4 frames, then its own passive state takes over)
  sc = _held_outside(trig, wheel_out, v_kph, hold=400)
  kill, on = _loop(panda, sc, drops)
  # afterwards the kill's own frames (back inside, the gain climbs from 0: Phase 75e), frame for frame
  last = int(np.flatnonzero(on["txl"])[-1])
  nxt = last + 1 + int(np.argmax([m["LKAS_ANGLE_ACTIVE"] == 2 for m in on["msg"][last + 1:]]))
  assert on["msg"][last + 1:] == kill["msg"][last + 1:] and on["msg"][nxt]["ADAS_ACIAnglTqRedcGainVal"] <= 0.04


@pytest.mark.usefixtures("before_phase319")   # (Phase 319, later: reads the message gain as the chain's last gain)
@pytest.mark.usefixtures("before_phase217")   # (Phase 217, later: the press floor held off - the rule this test pins: under a press no more gain, force or bus motion than the build before)
def test_reproB_in_rain(panda):   # noqa: F811
  # the Phase 151 rain output stage (slew, gain limit) between the governor and the bus: the same loop, the same fix
  sc = _held_outside("rej", hold=400)
  sc["wm"] = 2
  kill, on = _loop(panda, sc, 200)
  assert on["cc"].rain_active


@pytest.mark.usefixtures("before_phase319")   # (Phase 319, later: reads the message gain as the chain's last gain)
@pytest.mark.usefixtures("before_phase217")   # (Phase 217, later: the press floor held off - the rule this test pins: under a press no more gain, force or bus motion than the build before)
@pytest.mark.parametrize("b", [1.0, -0.6])
def test_reproB_with_the_zero_offset_shift(panda, b):   # noqa: F811
  # STEERING_ANGLE_2 = SAS + b and the learned offset fed: the panda's reference and envelope are on the shifted angle
  sc = _held_outside("rej", hold=400)
  sc["b"], sc["c"] = b, b
  kill, on = _loop(panda, sc, 200)
  shifted = sum(abs(m["ADAS_StrAnglReqVal"] - w) > 0.05 for m, w in zip(kill["msg"][300:600], kill["wheel"][300:600]))
  assert shifted > 100   # (the bus carries the shift before the loop: the scenario reaches the shift)


@pytest.mark.usefixtures("before_phase319")   # (Phase 319, later: reads the message gain as the chain's last gain)
@pytest.mark.usefixtures("before_phase217")   # (Phase 217, later: the press floor held off - the rule this test pins: under a press no more gain, force or bus motion than the build before)
def test_a_press_during_the_loop(panda):   # noqa: F811
  # a press (EPS flag, driver_pressed) in the middle of the loop and a hand ramp at its end: strict frames in the loop
  # carry nothing (passive), and nothing changes outside it
  sc = _held_outside("rej", hold=400)
  sc["tq"][1050:1150] = 450.0
  sc["tq"][1150:1250] = np.linspace(450.0, 150.0, 100)
  kill, on = _loop(panda, sc, 50)
  assert (on["strict"] & on["txl"]).sum() > 40


@pytest.mark.usefixtures("before_phase319")   # (Phase 319, later: reads the message gain as the chain's last gain)
@pytest.mark.usefixtures("before_phase217")   # (Phase 217, later: the press floor held off - the rule this test pins: under a press no more gain, force or bus motion than the build before)
@pytest.mark.usefixtures("_before_phase203")
@pytest.mark.parametrize("top,outside", [(500.0, False), (360.0, False), (500.0, True), (200.0, True)])
def test_reproC_press_onset(panda, top, outside):   # noqa: F811
  # a torque step at 100 km/h with the wire 2 deg from the wheel (inside: nothing changes, frame for frame); with the
  # wheel outside the envelope, an engagement under the hand: the loop frames go passive, strict frames among them
  n = 900
  sc = scene(n, 100.0, 18.0 if outside else 2.0, 16.0 if outside else 4.0)
  sc["tq"][600:800] = -top
  if outside:
    sc["lat"][:610] = False
  kill, on, diff = pair(panda, sc)
  assert on["ok"].all()
  if outside:
    assert diff and (on["strict"][diff]).any()
  else:
    assert not diff and kill["ok"].all()


@pytest.mark.usefixtures("before_phase217")   # (Phase 217, later: the press floor held off - the rule this test pins: under a press no more gain, force or bus motion than the build before)
@pytest.mark.parametrize("v_kph", [60.0, 80.0, 100.0, 120.0])
def test_the_window_boundary(panda, v_kph):   # noqa: F811
  # the wheel held 0.1 deg apart around the governor's envelope plus the window (engaging there): the kill drops the
  # frames beyond the panda's window, the phase sends exactly those passive - never a frame the panda accepts
  cc = Sim().cc
  v = v_kph * KPH
  a_c = int(get_max_angle_vm(v, cc.BASELINE_VM, cc.params) * 10.0) - 1
  d_c = int(get_max_angle_delta_vm(v - 1.0, cc.BASELINE_VM, cc.params) * 10.0)
  changed = accepted_outside = 0
  for u in range(a_c + d_c - 1, a_c + d_c + 5):
    sc = _engage_outside(v_kph, u / 10.0, 0.0, n=320)
    kill, on, diff = pair(panda, sc)
    assert on["ok"].all(), (v_kph, u)
    changed += len(diff)
    accepted_outside += int(kill["ok"][200:].all() and u > a_c + d_c)
  assert changed > 0 and accepted_outside >= 1, (changed, accepted_outside)   # (both sides of the panda's window)


def test_outside_the_case_nothing_changes_not_even_a_dropped_frame(panda):   # noqa: F811
  # the 38-2 saturation resync (test_phase75): the panda drops its frame by design, inside the envelope - unchanged
  n = 800
  sc = scene(n, 100.0, 10.0, 0.0)
  sc["cmd"] = np.clip(10.0 - 16.0 * np.maximum(np.arange(n) - 400, 0) * 0.01, -10.0, 10.0)
  sc["follow"] = 3
  kill, on, diff = pair(panda, sc)
  assert not diff and 1 <= int((~kill["ok"]).sum()) <= 3 and not on["txl"].any()


def test_reengage_with_a_hand_the_clone_converges_as_before(panda):   # noqa: F811
  # the Phase 145 pre-138 clone never runs the last bus step; its convergence check skips the step's state (_P172_TXL)
  n = 1200
  sc = scene(n, 90.0, 1.0, 3.0)
  sc["tq"][200:900] = 300.0
  sc["lat"][400:600] = False
  sc["tq"][900:1000] = np.linspace(300.0, 0.0, 100)
  kill, on, diff = pair(panda, sc)
  assert not diff and on["cc"].p138_frames > 0


def test_kill_does_nothing():
  # the kill: the step returns before anything (its state stays as built) and never sends a frame passive
  s = Sim()
  cc = s.cc
  init = {k: getattr(cc, k) for k in ccmod._P172_TXL}
  keep = P.TX_ENVELOPE_PASSIVE
  P.TX_ENVELOPE_PASSIVE = False
  try:
    for k in range(400):
      s.step(v=80.0 * KPH, wheel=27.0 if k > 200 else 15.0, cmd=15.0, tq=200.0, lfa_state=0, tx_rejected=k > 200)
      assert {a: getattr(cc, a) for a in ccmod._P172_TXL} == init and s.lkas_alt()["LKAS_ANGLE_ACTIVE"] == 2
  finally:
    P.TX_ENVELOPE_PASSIVE = keep
  assert P.TX_ENVELOPE_PASSIVE is True


# The kill on the scenarios where the step acts (the loop held with a hand, dry / rain / zero-offset shift, and an
# engagement with the wheel outside), with the real panda: the LKAS_ALT signals, the panda's verdict and the controller
# state (every plain value but _STATE_SKIP) frame for frame. KILL_DIGEST: recorded with this same function on the build
# this phase ships in without this phase (Phase 162 in; the switch patched in as absent) - the switch-off run of this
# build gives the same. ROAD_DIGEST: recorded on the road build d2e16f2463 - this build with this switch and the Phase
# 162 switch off gives the same.
KILL_DIGEST = "3ede6483cd1d332a63d19c770136b3986de65dcea415cdf50d909e140574a96a"
ROAD_DIGEST = "f46cf09e1e155d9341fec1fab67c7c4d5e318570691eee1e6006dc48b216d940"


def _kill_digest(pnd):
  rain, shift = _held_outside("rej", hold=400), _held_outside("rej", hold=400)
  rain["wm"] = 2
  shift["b"], shift["c"] = 1.0, 1.0
  h = hashlib.sha256()
  for sc in (_held_outside("rej", hold=400), rain, shift, _engage_outside(100, 20.0, 10.0)):
    o = run(pnd, sc, on=False)
    assert (~o["ok"]).sum() >= 4          # (the loop is there: the kill drops its frames)
    for k in range(sc["n"]):
      h.update(repr((sorted(o["msg"][k].items()), bool(o["ok"][k]), int(o["st"][k]))).encode())
  return h.hexdigest()


@pytest.mark.usefixtures("before_phase319")   # (Phase 319, later: digests of an earlier build over drives with sudden grabs)
@pytest.mark.usefixtures("before_phase264")   # (Phase 264, later: digests of earlier builds over drives with a let-go below 60 km/h)
@pytest.mark.usefixtures("before_phase217")   # (Phase 217, later: the press floor held off - a digest / exact compare with an earlier build)
@pytest.mark.usefixtures("_before_phase213")   # (Phase 213, later: the digest covers every attribute of the controller; the step adds two)
@pytest.mark.usefixtures("_before_phase203")
@pytest.mark.usefixtures("before_phase204")   # Phase 204 (later): the count-form freeze cap, the last min on the message gain
@pytest.mark.usefixtures("before_phase207")   # (Phase 207, later: its log bit in mdps_zero_flags and the attribute behind it held off)
def test_kill_digest_is_the_build_without_the_phase(panda, monkeypatch):   # noqa: F811
  monkeypatch.setattr(P, "ACCEL_YIELD_CURVE_KEEP", False)   # Phase 176 (later in the same build)
  monkeypatch.setattr(P, "LANE_AVOID_RELEASE_OFF_WIRE", False)   # Phase 183 (later in the same build)
  monkeypatch.setattr(P, "POST_STEP_CUT_RISE", 0.0)         # Phase 184 (later): the climb back after a post-step's cut
  assert _kill_digest(panda) == KILL_DIGEST


@pytest.mark.usefixtures("before_phase319")   # (Phase 319, later: digests of an earlier build over drives with sudden grabs)
@pytest.mark.usefixtures("before_phase264")   # (Phase 264, later: digests of earlier builds over drives with a let-go below 60 km/h)
@pytest.mark.usefixtures("before_phase217")   # (Phase 217, later: the press floor held off - a digest / exact compare with an earlier build)
@pytest.mark.usefixtures("_before_phase213")   # (Phase 213, later: the digest covers every attribute of the controller; the step adds two)
@pytest.mark.usefixtures("_before_phase203")
@pytest.mark.usefixtures("before_phase204")   # Phase 204 (later; its own kill test pins it against the build before it)
@pytest.mark.usefixtures("before_phase207")   # (Phase 207, later: its log bit in mdps_zero_flags and the attribute behind it held off)
def test_both_kills_are_the_road_build(panda, monkeypatch):   # noqa: F811
  monkeypatch.setattr(P, "CMD_CATCHUP", False)
  monkeypatch.setattr(P, "ACCEL_YIELD_CURVE_KEEP", False)   # Phase 176's own kill test pins it against the road build
  monkeypatch.setattr(P, "LANE_AVOID_RELEASE_OFF_WIRE", False)   # Phase 183 (its own kill test pins it)
  monkeypatch.setattr(P, "POST_STEP_CUT_RISE", 0.0)         # Phase 184 (later; its own kill test pins it against 6629c4257b)
  assert _kill_digest(panda) == ROAD_DIGEST


# ---- the step on its own ---------------------------------------------------------------------------------------------

def _gov(cc, v):
  """the governor's (window, envelope) in CAN units at speed v (the Phase 75a mirror, from 50 km/h)"""
  return (int(get_max_angle_delta_vm(v - 1.0, cc.BASELINE_VM, cc.params) * 10.0),
          int(get_max_angle_vm(v, cc.BASELINE_VM, cc.params) * 10.0) - 1)


def _d_hi(cc, v, falling=False):
  """the step's window at a speed history at v (falling: the speed fell since the frame before)"""
  vf = max(v - 1.0 - 0.01 - (P.TX_ENVELOPE_PASSIVE_V_MARGIN if falling else 0.0), 1.0)
  return int(get_max_angle_delta_vm(vf, cc.BASELINE_VM, cc.params) * 10.0 + 1.01)


def _d_panda(cc, v):
  """the panda's window at a constant speed v (float32, as lateral.h computes it)"""
  return int(np.float32(get_max_angle_delta_vm(max(v - 1.0, 1.0), cc.BASELINE_VM, cc.params)) * np.float32(10.0) + np.float32(1.0))


def _fresh(v, n=20):
  cc = Sim().cc
  for _ in range(n):   # a speed history at v (passive frames)
    cc._tx_envelope_passive(0.0, False, None, 0.0, v, False, False)
  return cc


def _step(cc, bus_c, ref_c, gov, meas_c, v, rej=False, after=False):
  """one active frame: the bus angle bus_c, the panda's reference ref_c (the angle packed last frame), the wheel meas_c"""
  cc.txl_ref_c = ref_c
  return cc._tx_envelope_passive(bus_c / 10.0, True, gov, meas_c / 10.0, v, rej, after)


def test_step_reference_after_a_dropped_frame():
  v = 80.0 * KPH
  cc = _fresh(v)
  d_c, a_c = _gov(cc, v)
  gov = (d_c, a_c, 270)
  # the last frame went out active at the envelope edge and was dropped: the panda's reference is the wheel now
  cc.txl_meas_c = 270
  assert _step(cc, a_c, a_c, gov, 270, v, rej=True)
  # ... sampled between the last frame and this one: a wheel then within the window of this bus angle may be it - not
  # certain, the frame goes out as it is
  cc.txl_meas_c = a_c + _d_hi(cc, v)
  assert not _step(cc, a_c, a_c, gov, 270, v, rej=True)
  # not dropped: the reference is the angle packed last frame
  assert not _step(cc, a_c, a_c, gov, 270, v)
  assert cc.txl_ref_c == a_c and cc.txl_meas_c == 270


def test_step_case_tail_and_envelope():
  v = 80.0 * KPH
  cc = _fresh(v)
  d_c, a_c = _gov(cc, v)
  far = a_c + d_c + 30
  # the governor's window around its reference meets its envelope: not the loop, whatever the panda's reference
  assert not _step(cc, a_c, far, (d_c, a_c, a_c + d_c), a_c + d_c, v)
  assert _step(cc, a_c, far, (d_c, a_c, a_c + d_c + 1), a_c + d_c + 1, v)
  # the frame after one sent passive here (the loop's last frames, the wheel coming back): the panda's reference is that
  # passive frame's angle, the governor's already this frame's wheel
  assert _step(cc, a_c, far, (d_c, a_c, a_c + d_c), a_c + d_c, v, after=True)
  assert not _step(cc, a_c, a_c + 1, (d_c, a_c, a_c + d_c), a_c + d_c, v, after=True)
  # the envelope: a bus angle within the window of the reference but outside the widest envelope (the rain slew)
  a_hi = int(get_max_angle_vm(v - 1.0 - 0.01, cc.BASELINE_VM, cc.params) * 10.0 + 1.01)
  assert _step(cc, a_hi + 1, a_hi + 2, (d_c, a_c, a_hi + 2), a_hi + 2, v)
  assert not _step(cc, a_hi, a_hi + 2, (d_c, a_c, a_hi + 2), a_hi + 2, v)
  # a passive frame is never touched, and puts the reference on the wheel (the angle it carries)
  assert not cc._tx_envelope_passive(a_c / 10.0, False, (d_c, a_c, 300), 30.0, v, False, True) and cc.txl_ref_c == 300


def test_step_speed_history_and_margins():
  v = 80.0 * KPH
  cc = _fresh(v)
  d_c, a_c = _gov(cc, v)
  d = _d_hi(cc, v)
  gov = (d_c, a_c, a_c + 40)
  # the bus angle d_hi (d_hi + 1) from the panda's reference: not certain (certain)
  assert not _step(cc, a_c, a_c + d, gov, a_c + 40, v) and _step(cc, a_c, a_c + d + 1, gov, a_c + 40, v)
  # a lower speed within the last V_FRAMES frames widens the panda's window (its speed is the lowest of its 6 samples)
  cc = _fresh(v)
  cc._tx_envelope_passive(0.0, False, None, 0.0, v - 8.0, False, False)
  for _ in range(P.TX_ENVELOPE_PASSIVE_V_FRAMES - 2):
    cc._tx_envelope_passive(0.0, False, None, 0.0, v, False, False)
  d_lo = _d_hi(cc, v - 8.0)
  assert d_lo > d + 1
  assert not _step(cc, a_c, a_c + d_lo, gov, a_c + 40, v) and _step(cc, a_c, a_c + d_lo + 1, gov, a_c + 40, v)
  for _ in range(2 * P.TX_ENVELOPE_PASSIVE_V_FRAMES):   # ... and only that long
    cc._tx_envelope_passive(0.0, False, None, 0.0, v, False, False)
  assert _step(cc, a_c, a_c + d + 1, gov, a_c + 40, v)
  # at a constant speed the panda's own window: the bus angle at its window + 1 from its reference goes passive
  for kph in (60.0, 80.0, 100.0, 120.0):
    vv = kph * KPH
    c2 = _fresh(vv)
    dc2, ac2 = _gov(c2, vv)
    d_p = _d_panda(c2, vv)
    assert not _step(c2, ac2, ac2 + d_p, (dc2, ac2, ac2 + dc2 + 40), ac2 + dc2 + 40, vv), kph
    assert _step(c2, ac2, ac2 + d_p + 1, (dc2, ac2, ac2 + dc2 + 40), ac2 + dc2 + 40, vv), kph
  # the margin while the speed falls (the panda may hold a newer, lower sample) and the truncation slack: where either
  # gives the window one unit more than the panda's at that speed, a frame at the panda's window + 1 stays as it is
  hits = {"margin": 0, "slack": 0}
  for kph in np.arange(40.0, 140.0, 0.01):
    vv = float(kph) * KPH
    if min(hits.values()) >= 1:
      break
    d_p = _d_panda(cc, vv)
    raw = get_max_angle_delta_vm(vv - 1.01, cc.BASELINE_VM, cc.params) * 10.0 + 1.0
    kind = ("slack" if int(raw) == d_p and int(raw + 0.01) > d_p else
            "margin" if _d_hi(cc, vv) == d_p and _d_hi(cc, vv, True) > d_p else None)
    if kind is None or hits[kind] >= 1:
      continue
    c2 = _fresh(vv + 1e-3)
    dc2, ac2 = _gov(c2, vv)
    v_in = vv if kind == "margin" else vv + 1e-3       # (falling: this frame's speed below the frame before's)
    assert not _step(c2, ac2, ac2 + d_p + 1, (dc2, ac2, ac2 + dc2 + 40), ac2 + dc2 + 40, v_in), (kind, kph)
    hits[kind] += 1
  assert hits["margin"] >= 1 and hits["slack"] >= 1, hits


def test_step_kill_and_clones():
  v = 80.0 * KPH
  cc = _fresh(v)
  d_c, a_c = _gov(cc, v)
  before = {k: getattr(cc, k) for k in ccmod._P172_TXL}
  keep = P.TX_ENVELOPE_PASSIVE
  P.TX_ENVELOPE_PASSIVE = False
  try:
    assert not cc._tx_envelope_passive(a_c / 10.0, True, (d_c, a_c, 300), 30.0, v, True, True)
  finally:
    P.TX_ENVELOPE_PASSIVE = keep
  cc.p145_kind = "p138"
  assert not cc._tx_envelope_passive(a_c / 10.0, True, (d_c, a_c, 300), 30.0, v, True, True)
  assert {k: getattr(cc, k) for k in ccmod._P172_TXL} == before
