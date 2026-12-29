"""Phase 205: log-only telemetry, so the next drives answer from the log what took an offline replay to find.

carStateSP (card.py from the car controller's gain_log): the message gain at four places of the chain
(entering the post-steps, after the zero-offset and catch-up steps, entering the two last steps, sent) and which law
holds it down (GC_*), with the hand-back states the other flag words lack (HB_*). The gain sent is the one in the
message, so after the count-form freeze's cap (Phase 204, the last min after the two last steps): a fall from the third
place to the fourth is the last step's (GC_LAST_LOW) or that cap's (GC_HOLD_COUNTS, bit 15) - or, with Phase 203, the
pull-away cut's, which runs between the last step and that cap: the cause word has no free bit, its bit is MZF_PULL
(carStateSP.mdpsZeroFlags bit 4), on the same frame.
carControlSP (controlsd_ext from controlsd's _log_step): bits 13-15 of laneShareInnerFlags (the request on the
lateral-acceleration limit, the lane opens left / right) and pitchChange1s.
Pinned: each stage against a tap on the chain's own calls and against the message in harness drives, each cut between
two stages has its bit, the last step's reason against _cc_force_gain itself, the bits on constructed cases, the lane and
pitch values against an independent computation, the schema (old messages read 0) and both publishers, the extractor's
and the sidecar's columns from a log - and that nothing reads any of it: the message, every other state of the car
controller and the request are the same with the values scrambled or not computed.
The factory camera's lines stay out of carStateSP (card.py FCAM_LANES_LOG): they are in the log as the raw 0x1B5."""
import inspect
import math
import os
import re
import types
from collections import deque

import numpy as np
import pytest

import openpilot.selfdrive.controls.controlsd as cd
import opendbc.car.hyundai.carcontroller as ccmod
from opendbc.car.hyundai.values import CarControllerParams as P
from phase_tests.harness import Sim
from phase_tests.test_phase183 import _load
from phase_tests.test_phase75_extract import T0, ev, rx

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
V = 20.0
NAN = math.nan
CUTS = ccmod.GC_LAST_ACROSS | ccmod.GC_LAST_COUNT | ccmod.GC_LAST_RATIO


def _q(g):
  """a gain as the packer rounds it to the 0.004 grid (0-250)"""
  return 0 if g is None or g != g else max(0, min(int(math.floor(g / 0.004 + 0.5)), 250))


def _stages(cc):
  return tuple((cc.gain_log[0] >> (8 * i)) & 0xFF for i in range(4))


@pytest.fixture
def tap(monkeypatch):
  """the gains the chain's own calls receive and return, recorded per step of the controller itself (not of a clone)"""
  rec = {}
  C = ccmod.CarController
  f_zero, f_catch, f_share, f_last = C._mdps_zero_comp, C._cmd_catchup_bus, C._lane_avoid_bus, C._preturn_off_wire

  def zero(self, CS, gain_tx, *a, **k):
    if self.p145_kind is None:
      rec["own"] = gain_tx
    return f_zero(self, CS, gain_tx, *a, **k)

  def catch(self, *a, **k):
    out = f_catch(self, *a, **k)
    if self.p145_kind is None:
      rec["shift"] = out[0]
    return out

  def share(self, CS, gain_tx, bus_tx, *a, **k):
    if self.p145_kind is None:
      rec["last"], rec["bus_in"] = gain_tx, bus_tx
    return f_share(self, CS, gain_tx, bus_tx, *a, **k)

  def last(self, CS, gain_tx, *a, **k):
    out = f_last(self, CS, gain_tx, *a, **k)
    if self.p145_kind is None:
      rec["last_in"], rec["last_out"], rec["bus_out"] = gain_tx, out[0], out[1]
    return out
  for name, f in (("_mdps_zero_comp", zero), ("_cmd_catchup_bus", catch), ("_lane_avoid_bus", share), ("_preturn_off_wire", last)):
    monkeypatch.setattr(C, name, f)
  return rec


def _inputs(k, seed):
  """one frame of a drive with every kind of hand: shocks of 1-3 frames, held hands below the press, presses, a blinker,
  lateral off, a lane share and a pre-turn add that come and go, a wheel that lags the command, two wheel sensors apart"""
  r = np.random.default_rng(seed * 100003 + k // 50)
  kind = r.integers(0, 10)
  ph = k % 50
  tq = 8.0 * math.sin(k / 7.0)
  if kind == 1 and ph < 1 + seed % 3:
    tq = (130.0 + 40.0 * (seed % 5)) * (1 if (k // 50) % 2 else -1)        # a shock
  elif kind == 2 and ph < 40:
    tq = 100.0 * (1 if (k // 50) % 2 else -1)                              # a held hand
  elif kind == 3 and ph < 30:
    tq = 420.0 * (1 if (k // 50) % 2 else -1)                              # a press
  cmd = 6.0 * math.sin(k / 180.0 + seed) + 1.5 * math.sin(k / 23.0)
  wheel = 6.0 * math.sin((k - 18) / 180.0 + seed) + 1.5 * math.sin((k - 18) / 23.0) + (0.02 * tq if abs(tq) > 90 else 0.0)
  wheel = round(wheel * 10.0) / 10.0
  return dict(v=V if seed % 2 else 12.0, tq=tq, wheel=float(np.float32(wheel)), cmd=cmd, cruise_enabled=True, lane_prob_min=1.0,
              mdps_angle_2=round((wheel + 0.2) * 10.0) * 0.1, mdps_zero_fast=0.3,
              lane_avoid_withheld_deg=1.2 * math.sin(k / 90.0), corner_ahead_add_deg=(1.0 if (k // 400) % 2 else 0.0) * math.sin(k / 60.0),
              corner_ahead=0.5 if (k // 400) % 2 else 0.0, blinker=kind == 4 and ph < 20, lat_active=not (kind == 5 and ph < 25))


def _drive(seed, n=4000, after=None):
  s = Sim()
  rows = []
  for k in range(n):
    s.step(**_inputs(k, seed))
    rows.append((repr(s.lkas_alt()), *s.cc.gain_log))
    if after is not None:
      after(s, k)
  return s, rows


SEEDS = (1, 2, 3, 4)


@pytest.fixture
def _before_phase203():
  """the test marked with it pins the gain sent as the last step's output or the count-form cap, frame by frame: the build
  before Phase 203 (the pull-away cut, a step on the message gain between the last step and that cap: within 2 s of a
  press and with a hand the gain goes to 0 while the chain's angle and the angle sent stand a degree or more beyond the
  wheel - these drives press the wheel). Held off on that test; the same drives with it are in
  test_with_the_pull_away_cut_a_fall_to_the_gain_sent_has_a_bit below, its own tests in test_phase203.py"""
  saved = P.PULL_AWAY_CUT
  P.PULL_AWAY_CUT = False
  yield
  P.PULL_AWAY_CUT = saved


@pytest.mark.usefixtures("before_phase325")   # (Phase 325, later: reads the message gain as the chain's last gain)
@pytest.mark.usefixtures("before_phase217")   # (Phase 217, later: the press floor held off - the gain record's 'sent' read as the chain's last gain)
@pytest.mark.usefixtures("_before_phase213")   # (Phase 213, later: its lift carries GC_LIFT too; test_phase213 runs these statements with it on)
@pytest.mark.usefixtures("_before_phase203")
# (Phase 264, later: with its let-goes the last drive no longer reaches the zero-offset cut that n_cut asks for; the others run with it)
@pytest.mark.usefixtures("before_phase319")   # (Phase 319, later: reads the message gain as the chain's last gain)
@pytest.mark.parametrize("seed", SEEDS)
def test_the_stages_are_the_gains_of_the_chain_and_every_cut_has_its_bit(tap, seed, request):
  if seed == SEEDS[-1]:
    request.getfixturevalue("before_phase264")
  s = Sim()
  seen = 0
  n_cut = {"zero": 0, "last": 0, "lift": 0, "p107": 0, "counts": 0}
  for k in range(4000):
    tap.clear()
    s.step(**_inputs(k, seed))
    cc, m = s.cc, s.lkas_alt()
    own, shift, last, sent = _stages(cc)
    why = cc.gain_log[1]
    # the four places, from the calls themselves and from the message
    assert (own, shift, last) == (_q(tap["own"]), _q(tap["shift"]), _q(tap["last"])), k
    act = m["LKAS_ANGLE_ACTIVE"] == 2
    assert sent == (_q(m["ADAS_ACIAnglTqRedcGainVal"]) if act else 0), k
    # Phase 204: the count-form freeze's cap is the last min, after the last step - where it binds (bit 15) the gain sent
    # is that cap and stands under the last step's output, else the gain sent is the last step's output
    held = bool(why & ccmod.GC_HOLD_COUNTS)
    assert held == bool(cc.hcc_bound) and (not held or P.HOLD_CLIMB_COUNTS), k
    if held:
      assert tap["last_out"] > cc.hcc_cap + 1e-9 and sent == (_q(cc.hcc_cap) if act else 0), k
      n_cut["counts"] += 1
    else:
      assert sent == (_q(tap["last_out"]) if act else 0), k
      assert cc.hcc_cap is None or tap["last_out"] is None or tap["last_out"] <= cc.hcc_cap + 1e-9, k
    if act and sent < last:                                      # a fall to the gain sent: the last step's or the cap's
      assert why & (ccmod.GC_LAST_LOW | ccmod.GC_HOLD_COUNTS), k
    assert tap["last_in"] == tap["last"]                         # (the share step leaves the gain to the last step)
    # every change between two places has its bit, and no cut bit without one
    if shift < own:
      assert why & (ccmod.GC_ZERO | ccmod.GC_CATCHUP), k
      n_cut["zero"] += 1
    if not (cc.mzc_gain_cap is not None or cc.cc_lag):
      assert shift == own and not why & (ccmod.GC_ZERO | ccmod.GC_CATCHUP), k
    # ... each of the two steps by itself, and the lane share's bit both ways
    assert bool(why & ccmod.GC_ZERO) == (cc.mzc_gain_cap is not None) and bool(why & ccmod.GC_CATCHUP) == bool(cc.cc_lag), k
    assert bool(why & ccmod.GC_SHARE) == (cc.la_gain_cap is not None or bool(cc.la_lag and cc.pto_lag)), k
    if last > shift:
      assert why & (ccmod.GC_LIFT | ccmod.GC_KEEP), k
      n_cut["lift"] += 1
    assert last >= shift, k
    low = tap["last_out"] is not None and tap["last"] is not None and tap["last_out"] < tap["last"] - 1e-9
    assert bool(why & ccmod.GC_LAST_LOW) == low, k
    if low:
      n_cut["last"] += 1
      # the reason is what the force rule itself says of the angle sent against the message before both steps
      s2 = round((_inputs(k, seed)["wheel"] + 0.2) * 10.0) * 0.1
      g = ccmod.CarController._cc_force_gain(1.0, tap["bus_in"], tap["bus_out"], _inputs(k, seed)["wheel"], s2, True, True)
      assert bool(why & CUTS) == (g < 1.0), k
      assert g == 0.0 or not why & (ccmod.GC_LAST_ACROSS | ccmod.GC_LAST_COUNT), k
    else:
      assert not why & CUTS, k
    if why & ccmod.GC_SHARE:
      assert low or cc.la_gain_cap is not None, k
    assert bool(why & ccmod.GC_P107) == (cc.wire_gain_cap is not None), k
    n_cut["p107"] += bool(why & ccmod.GC_P107)
    assert bool(why & ccmod.GC_FR_AFTER) == bool(cc.fr_after) and bool(why & ccmod.HB_FREEZE_ON) == bool(cc.hcf_on), k
    assert bool(why & ccmod.GC_ENVELOPE) == bool(cc.txl_passive) and bool(why & ccmod.GC_LIFT) == bool(cc.pcr_lifted), k
    assert 0 <= why < 1 << 16
    seen |= why
  # the drives reach the laws they are meant to show
  assert n_cut["zero"] > 0 and n_cut["p107"] > 0 and seen & ccmod.GC_FR_AFTER, (n_cut, bin(seen))


@pytest.fixture
def tap_pull(monkeypatch, tap):
  """tap, and what the Phase 203 step (the pull-away cut, after the last step and before the count-form cap) returns"""
  C = ccmod.CarController
  f_pull = C._pull_away_cut

  def pull(self, gain_tx, *a, **k):
    out = f_pull(self, gain_tx, *a, **k)
    if self.p145_kind is None:
      tap["pull_in"], tap["pull_out"] = gain_tx, out[0]
    return out
  monkeypatch.setattr(C, "_pull_away_cut", pull)
  return tap


def _sent_with_the_pull_away_cut(cc, m, tap, k):
  """one frame with Phase 203 on: the gain sent is min(the pull-away cut's output, the count-form cap); a fall from the
  place before the two last steps to the gain sent is the last step's (GC_LAST_LOW), the cap's (GC_HOLD_COUNTS) or the
  pull-away cut's (MZF_PULL in mdps_zero_flags), and each of the three bits says what its own step did. Returns (the
  pull-away cut lowered the gain, the cap bound)."""
  own, shift, last, sent = _stages(cc)
  why = cc.gain_log[1]
  act = m["LKAS_ANGLE_ACTIVE"] == 2
  assert sent == (_q(m["ADAS_ACIAnglTqRedcGainVal"]) if act else 0), k
  assert tap["pull_in"] == tap["last_out"], k                    # (the step gets the last step's gain)
  g_in, g = tap["pull_in"], tap["pull_out"]
  pull = bool(cc.mdps_zero_flags & ccmod.MZF_PULL)
  assert pull == bool(cc.pac_cut) == (g is not None and g_in is not None and g < g_in - 1e-9), k
  assert g is None or g_in is None or g <= g_in, k               # (it only lowers)
  held = bool(why & ccmod.GC_HOLD_COUNTS)
  assert held == bool(cc.hcc_bound) and held == (cc.hcc_cap is not None and g is not None and g > cc.hcc_cap + 1e-9), k
  # the cap is the last min: the gain sent is the cap where it binds, else the pull-away cut's output
  assert sent == ((_q(cc.hcc_cap) if held else _q(g)) if act else 0), k
  if act and sent < last:
    assert why & (ccmod.GC_LAST_LOW | ccmod.GC_HOLD_COUNTS) or pull, k
  if act and sent < _q(g_in):                                    # under the last step's output: one of the two steps after it
    assert held or pull, k
  if not act:
    assert sent == 0, k
  return pull, held


@pytest.mark.usefixtures("before_phase325")   # (Phase 325, later: reads the message gain as the chain's last gain)
@pytest.mark.usefixtures("before_phase217")   # (Phase 217, later: the press floor held off - the gain record's 'sent' read as the chain's last gain)
@pytest.mark.parametrize("seed", SEEDS)
def test_with_the_pull_away_cut_a_fall_to_the_gain_sent_has_a_bit(tap_pull, seed):
  """the drives of the test above with Phase 203 as shipped: the three places before the two last steps and their bits
  are untouched (the step runs after them and writes only its own state), the gain sent is never above the build without
  it, and it is lower exactly on the frames with MZF_PULL where the count-form cap does not already hold it there"""
  assert P.PULL_AWAY_CUT is True
  tap = tap_pull
  saved = P.PULL_AWAY_CUT
  P.PULL_AWAY_CUT = False
  try:
    ref = []
    s = Sim()
    for k in range(4000):
      s.step(**_inputs(k, seed))
      ref.append((_stages(s.cc), s.cc.gain_log[1], s.cc.mdps_zero_flags, s.lkas_alt()["LKAS_ANGLE_ACTIVE"]))
      assert not s.cc.mdps_zero_flags & ccmod.MZF_PULL and not hasattr(s.cc, "pac_cut")
  finally:
    P.PULL_AWAY_CUT = saved
  s = Sim()
  n = dict(pull=0, lower=0, pull_only_bit=0)
  for k in range(4000):
    tap.clear()
    s.step(**_inputs(k, seed))
    cc, m = s.cc, s.lkas_alt()
    pull, held = _sent_with_the_pull_away_cut(cc, m, tap, k)
    st, why = _stages(cc), cc.gain_log[1]
    r_st, r_why, r_mzf, r_act = ref[k]
    # everything before the step is the build without it: the first three places, every cause bit but the cap's, the
    # other MZF_* bits and whether the frame is active
    assert st[:3] == r_st[:3] and (why & ~ccmod.GC_HOLD_COUNTS) == (r_why & ~ccmod.GC_HOLD_COUNTS), k
    assert cc.mdps_zero_flags & ~ccmod.MZF_PULL == r_mzf and m["LKAS_ANGLE_ACTIVE"] == r_act, k
    assert st[3] <= r_st[3], k
    if st[3] < r_st[3]:
      assert pull, k                                             # lower than without the step: its bit is set
      n["lower"] += 1
      if not why & (ccmod.GC_LAST_LOW | ccmod.GC_HOLD_COUNTS) and st[3] < st[2]:
        n["pull_only_bit"] += 1                                  # (a fall to the gain sent that only MZF_PULL explains)
    if not pull:
      assert st[3] == r_st[3] and why == r_why, k
    n["pull"] += pull
  assert n["pull"] >= n["lower"] > 0 and n["pull_only_bit"] > 0, n


@pytest.mark.usefixtures("before_phase319")   # (Phase 319, later: reads the message gain as the chain's last gain)
def test_where_the_pull_away_cut_and_the_count_form_cap_both_lower_the_gain_both_bits_are_set(watch, monkeypatch):
  """the order is the pull-away cut, then the count-form cap (the last min). Phase 204's own hold scene (a hand 5 counts
  from the wire for 1 s: the cap binds from the tenth frame) with a stand-in for the Phase 203 step that lowers the gain
  it gets by a fixed share on every frame and sets the step's flag as the step does (the real step does not act in that
  scene: nothing is pressed): share 0.9 leaves the gain above the cap - the gain sent is the cap, both bits; share 0 puts
  it under the cap - the gain sent is the stand-in's, MZF_PULL alone, and the cap does not bind"""
  import phase_tests.test_phase204 as t204
  C = ccmod.CarController
  hold = [('free', 150, 1, 0, 0.0, 0), ('hold', 100, 1, 5, 220.0, 0), ('free', 60, 1, 0, 0.0, 0)]
  seen = {}
  for share in (1.0, 0.9, 0.0):
    out = []

    def stand_in(self, gain_tx, bus_tx, *a, _share=share, _out=out, **k):
      g = gain_tx
      if self.p145_kind is None and gain_tx is not None and _share < 1.0:
        g = math.floor(gain_tx * _share / 0.004 + 1e-6) * 0.004
      self.pac_cut = g is not None and gain_tx is not None and g < gain_tx - 1e-9
      if self.p145_kind is None:
        _out.append((gain_tx, g))
      return g, bus_tx
    monkeypatch.setattr(C, "_pull_away_cut", stand_in)
    watch.clear()
    s, inp = t204.drive(hold, True, wheel0=-42, cmd_c=-37)
    assert len(watch) == len(inp) == len(out) == 310
    rows = []
    for k, (r, (g_in, g)) in enumerate(zip(watch, out)):
      own, shift, last, sent = r.st
      held = bool(r.why & ccmod.GC_HOLD_COUNTS)
      pull = g is not None and g_in is not None and g < g_in - 1e-9
      assert held == r.hcc == (r.cap is not None and g is not None and g > r.cap + 1e-9), (share, k)
      assert sent == ((_q(r.cap) if held else _q(g)) if r.act else 0) and sent == (_q(r.gain) if r.act else 0), (share, k)
      if r.act and sent < last:
        assert held or pull or r.why & ccmod.GC_LAST_LOW, (share, k)
      rows.append((r.act, sent, held, pull, r.cap is not None))
    seen[share] = rows
  ref, both, under = seen[1.0], seen[0.9], seen[0.0]
  bound = [k for k, r in enumerate(ref) if r[2]]
  assert len(bound) > 100 and not any(r[3] for r in ref)
  # share 0.9: on the frames the cap binds without the stand-in it still binds (0.9 of the gain is above it) - the gain
  # sent is the same cap, and both bits stand; share 0: the gain sent is 0, the cap is there and does not bind
  n_both = sum(1 for k in bound if both[k][2] and both[k][3])
  assert n_both > 80 and all(both[k][1] == ref[k][1] for k in bound if both[k][2])
  assert all(r[1] <= q[1] for r, q in zip(both, ref)) and all(r[1] <= q[1] for r, q in zip(under, ref))
  assert not any(r[2] for r in under) and all(under[k][3] and under[k][4] and under[k][1] == 0 for k in bound)


def test_the_drives_reach_a_cut_of_the_last_step():
  got = 0
  for seed in SEEDS:
    s = Sim()
    for k in range(4000):
      s.step(**_inputs(k, seed))
      got |= s.cc.gain_log[1]
  assert got & ccmod.GC_LAST_LOW and got & CUTS, bin(got)
  # ... and the lane share's cut, the zero-offset step's and the catch-up step's (each bit by itself)
  assert got & ccmod.GC_SHARE and got & ccmod.GC_ZERO and got & ccmod.GC_CATCHUP, bin(got)


# ------------------------------------------------------------------ states the mixed drives above do not reach
# In those drives the gain never rises between two places (no Phase 176 / 184 lift), Phase 172 never sends a passive
# frame and the taper's tail never binds. Each case below is the scenario of the phase's own test file, run through its
# own runner with every controller step watched, and asserts first that the state was reached.
BITS = (("GC_LAST_ACROSS", "last step: across a wheel sensor"), ("GC_LAST_COUNT", "last step: on a sensor's count"),
        ("GC_LAST_RATIO", "last step: force ratio"), ("GC_SHARE", "lane share"), ("GC_P107", "Phase 107 / 120 ratio"),
        ("GC_ZERO", "zero-offset step"), ("GC_CATCHUP", "catch-up step"), ("GC_FR_AFTER", "fast-return aftermath"),
        ("GC_LIFT", "Phase 184 lift"), ("GC_LAST_LOW", "last step holds"), ("HB_FREEZE_ON", "freeze on"), ("HB_TAPER", "engage taper"),
        ("HB_TAPER_TAIL", "taper tail"), ("GC_ENVELOPE", "Phase 172 passive"), ("GC_KEEP", "Phase 176 lift"),
        ("GC_HOLD_COUNTS", "count-form freeze"))
SCHEMA_BITS = ("bit 0 the last step cut it with the angle across a wheel sensor's value", "1 on a sensor's own count", "2 by the force ratio",
               "3 the lane share's cut", "4 the Phase 107 / 120 ratio", "5 the zero-offset step", "6 the catch-up step", "7 fast-return aftermath",
               "8 the Phase 184 lift raised it", "9 the last step holds it down", "10 the hold-climb freeze is on", "11 engage taper", "12 its tail",
               "13 a Phase 172 passive frame", "14 the Phase 176 lift raised it", "15 the count-form freeze's cap lowered it")


def test_the_cause_bits_by_number_in_the_car_the_schema_and_the_table_tool():
  # one number per bit in three places: the car controller's constants, the schema's comment (what a reader of a log
  # goes by) and the names first_drive_checks prints. A bit moved in one of them fails here.
  for b, (name, _) in enumerate(BITS):
    assert getattr(ccmod, name) == 1 << b, name
  assert {k for k in vars(ccmod) if k.startswith(("GC_", "HB_"))} == {name for name, _ in BITS}
  fdc = _load("first_drive_checks_p205bits", "first_drive_checks.py")
  assert fdc.GC_NAMES == tuple(label for _, label in BITS)
  assert fdc.gc_names(sum(1 << b for b in range(16))) == [label for _, label in BITS]
  assert len(BITS) == 16 and ccmod.GC_HOLD_COUNTS == 1 << 15 == fdc.GC_HOLD_COUNTS     # the word is full
  with open(os.path.join(ROOT, "openpilot", "cereal", "custom.capnp"), encoding="utf-8") as fh:
    text = re.sub(r"\n\s*#\s*", " ", fh.read())
  at = [text.index(x) for x in SCHEMA_BITS]
  assert at == sorted(at)


@pytest.fixture
def watch(monkeypatch, tap):
  """every step of every harness Sim, so another test file's own scenario runner can be used as it is: per step the
  four places, the bits, what the chain's calls saw (tap) and the controller states the bits stand for"""
  rows = []
  step = Sim.step

  def f(self, *a, **k):
    tap.clear()
    out = step(self, *a, **k)
    cc, m = self.cc, self.lkas_alt()
    rows.append(types.SimpleNamespace(
      st=_stages(cc), why=cc.gain_log[1], tap=dict(tap), act=m["LKAS_ANGLE_ACTIVE"] == 2, gain=m["ADAS_ACIAnglTqRedcGainVal"],
      pcr=bool(cc.pcr_lifted), txl=bool(cc.txl_passive), ay=bool(cc.ay_lifted), tail=bool(cc.engage_tail), since=cc.frames_since_apply_anchor,
      keep=cc.ay_msg_last is not None and cc.ay_msg_last > cc.mzc_gain_sent + 1e-9, zero=cc.mzc_gain_cap is not None, catch=bool(cc.cc_lag),
      hcc=bool(cc.hcc_bound), cap=cc.hcc_cap, hcf=bool(cc.hcf_on), hcc_on=bool(cc.hcc_st[1]), gf=int(cc.guard_flags)))
    return out
  monkeypatch.setattr(Sim, "step", f)
  return rows


def _places_are_the_taps(r, k):
  own, shift, last, sent = r.st
  assert (own, shift, last) == (_q(r.tap["own"]), _q(r.tap["shift"]), _q(r.tap["last"])), k
  # (Phase 204: where the count-form freeze's cap binds, the gain sent is that cap - under the last step's output)
  assert bool(r.why & ccmod.GC_HOLD_COUNTS) == r.hcc and (not r.hcc or r.tap["last_out"] > r.cap + 1e-9), k
  assert sent == (_q(r.gain) if r.act else 0) and sent == (_q(r.cap if r.hcc else r.tap["last_out"]) if r.act else 0), k
  return own, shift, last, sent


@pytest.mark.usefixtures("before_phase325")   # (Phase 325, later: reads the message gain as the chain's last gain)
def test_the_phase176_lift_is_the_place_before_the_last_steps_and_has_its_own_bit(watch):
  import phase_tests.test_phase176 as t176
  t176.run(t176.scenario(), on=True)                             # hard throttle in a hands-off curve: the message keeps the gain
  assert len(watch) == 900
  n = 0
  for k, r in enumerate(watch):
    own, shift, last, sent = _places_are_the_taps(r, k)
    assert bool(r.why & ccmod.GC_KEEP) == r.keep == r.ay and not r.why & ccmod.GC_LIFT and not r.pcr, k
    assert (last > shift) == r.ay and last >= shift, k            # the lift is between the shift and the two last steps
    n += last > shift
  assert n > 300 and not any(r.why & ccmod.GC_KEEP for r in watch[:300])   # from the throttle on, not before
  watch.clear()
  t176.run(t176.scenario(), on=False)                            # Phase 176 off: no lift, no bit, the two places equal
  assert len(watch) == 900 and all(r.st[2] == r.st[1] and not r.why & (ccmod.GC_KEEP | ccmod.GC_LIFT) for r in watch)


def test_the_phase184_lift_has_its_bit_and_not_the_other_lifts(watch):
  import phase_tests.test_phase184 as t184
  t184.run(t184.spike(), 0.8, POST_STEP_CUT_RISE=1.0)            # a one-frame road shock cuts the gain; the lift brings it back
  lifted = [k for k, r in enumerate(watch) if r.pcr]
  assert len(watch) == 900 and lifted and lifted[0] == 403
  for k, r in enumerate(watch):
    own, shift, last, sent = _places_are_the_taps(r, k)
    assert bool(r.why & ccmod.GC_LIFT) == r.pcr == (last > shift) and not r.why & ccmod.GC_KEEP and not r.keep, k
    assert bool(r.why & ccmod.GC_ZERO) == r.zero and bool(r.why & ccmod.GC_CATCHUP) == r.catch, k
    assert (shift < own) <= (r.zero or r.catch), k
  zero, catch = [k for k, r in enumerate(watch) if r.zero], [k for k, r in enumerate(watch) if r.catch]
  assert zero and catch and zero != catch                        # the shock's cut: both steps, not on the same frames
  watch.clear()
  t184.run(t184.spike(), 0.8, POST_STEP_CUT_RISE=0.0)            # Phase 184 off: the same cut, no lift and no bit
  assert any(r.zero for r in watch) and all(r.st[2] == r.st[1] and not r.why & (ccmod.GC_KEEP | ccmod.GC_LIFT) for r in watch)


def test_a_phase172_passive_frame_has_its_bit_and_sends_nothing(watch, monkeypatch):
  def engage_outside():
    s = Sim()                                                    # engage at 100 km/h with the wheel at 20 deg and the request at 10
    for k in range(500):
      s.step(v=100.0 / 3.6, tq=0.0, wheel=20.0, cmd=10.0, mdps_angle_2=20.0, lat_active=k >= 200, cruise_enabled=True, lane_prob_min=1.0, lfa_state=0)
  engage_outside()
  passive = [k for k, r in enumerate(watch) if r.txl]
  assert passive and passive[0] == 200 and len(passive) < 50
  for k, r in enumerate(watch):
    _places_are_the_taps(r, k)
    assert bool(r.why & ccmod.GC_ENVELOPE) == r.txl, k
    if r.txl:
      assert r.st[3] == 0 and not r.act, k                        # nothing sent
  watch.clear()
  monkeypatch.setattr(P, "TX_ENVELOPE_PASSIVE", False)
  engage_outside()
  assert len(watch) == 500 and not any(r.txl or r.why & ccmod.GC_ENVELOPE for r in watch)


def test_the_taper_tail_bit_is_not_the_taper_bit(watch):
  import phase_tests.test_phase92 as t92
  t92.engage(27.0, -60.0)                                        # engage 60 deg from the wheel: the taper, then its tail
  taper = [r for r in watch if r.why & ccmod.HB_TAPER]
  tail = [r for r in watch if r.why & ccmod.HB_TAPER_TAIL]
  assert len(taper) > 50 and len(tail) > 20
  assert not any(r.why & ccmod.HB_TAPER and r.why & ccmod.HB_TAPER_TAIL for r in watch)
  assert all(0 < r.since < P.ENGAGE_TAPER_FRAMES for r in taper)
  assert all(r.since >= P.ENGAGE_TAPER_FRAMES and r.tail for r in tail)
  watch.clear()
  keep = P.ENGAGE_TAPER_TAIL_FRAMES
  try:
    P.ENGAGE_TAPER_TAIL_FRAMES = 0                               # the tail switched off: the taper's bit only
    t92.engage(27.0, -60.0)
  finally:
    P.ENGAGE_TAPER_TAIL_FRAMES = keep
  assert sum(bool(r.why & ccmod.HB_TAPER) for r in watch) == len(taper) and not any(r.why & ccmod.HB_TAPER_TAIL for r in watch)


def _count_cap_rows(off, on):
  """two watched drives on the same inputs, HOLD_CLIMB_COUNTS off and on: the three places before the cap and every
  other bit are those of the switch off; the gain sent is never above it and is lower exactly where bit 15 stands, and
  there it is the count-form cap. Returns how often the cap bound with the float form off / on and how often the float
  form was on without it."""
  n = dict(only=0, both=0, float=0)
  assert len(off) == len(on) > 0
  for k, (a, b) in enumerate(zip(off, on)):
    own, shift, last, sent = _places_are_the_taps(b, k)
    _places_are_the_taps(a, k)
    bit = bool(b.why & ccmod.GC_HOLD_COUNTS)
    assert not a.why & ccmod.GC_HOLD_COUNTS and not a.hcc and a.cap is None, k        # the switch off: never
    assert a.st[:3] == b.st[:3] and a.why == b.why & ~ccmod.GC_HOLD_COUNTS and a.act == b.act and a.hcf == b.hcf, k
    assert bit == b.hcc == (b.gain < a.gain - 1e-9) and b.gain <= a.gain + 1e-9, k
    if bit:
      assert b.gain == b.cap and sent == (_q(b.cap) if b.act else 0) and sent <= a.st[3], k
      assert b.gf & ccmod.GF_HOLD_FREEZE, k                       # steerGuardFlags' bit covers both forms of the freeze
    else:
      assert sent == a.st[3] and b.gf == a.gf, k
    if b.act and sent < last:                                    # a fall to the gain sent has a bit: the last step's or the cap's
      assert b.why & (ccmod.GC_LAST_LOW | ccmod.GC_HOLD_COUNTS), k
    n["only" if not b.hcf else "both"] += bit
    n["float"] += b.hcf and not bit
  return n


@pytest.mark.usefixtures("before_phase325")   # (Phase 325, later: reads the message gain as the chain's last gain)
@pytest.mark.usefixtures("before_phase319")   # (Phase 319, later: reads the message gain as the chain's last gain)
def test_the_count_form_freeze_cap_is_the_gain_sent_and_has_its_own_bit(watch):
  import phase_tests.test_phase204 as t204
  # Phase 204's own scenes through its own runner: a hand holds the wheel exactly 5 counts from the wire for 1 s. On a
  # wheel value that reads short of its count (-4.2) the float form of the freeze misses the hold and the count form
  # holds it: the cap is the gain sent, under the place before it, with bit 15 and without the freeze-on bit (hcf_on is
  # the float form's). On a value that reads long both forms start on the same frame: no bit 15.
  hold = [('free', 150, 1, 0, 0.0, 0), ('hold', 100, 1, 5, 220.0, 0), ('free', 60, 1, 0, 0.0, 0)]
  got = {}
  for base in (0, 2):
    watch.clear()
    _, inp = t204.drive(hold, False, wheel0=-42 - base, cmd_c=-37 - base)
    t204.drive(hold, True, feed=inp)
    assert len(watch) == 2 * len(inp) == 620
    got[base] = _count_cap_rows(watch[:310], watch[310:])
    if base == 0:
      bound = [k for k, r in enumerate(watch[310:]) if r.why & ccmod.GC_HOLD_COUNTS]
      held = [k for k, r in enumerate(watch[310:]) if r.hcc_on]
      # from the tenth frame of the hold (the count form's onset) to the end of the climb back after the let-go
      assert bound[0] == held[0] == 150 + P.HOLD_CLIMB_FRAMES - 1 and held[-1] == 249 < bound[-1] < 270
      assert bound == list(range(bound[0], bound[-1] + 1))
      assert all(r.st[3] < r.st[2] == r.st[1] == r.st[0] and not r.why & ccmod.GC_LAST_LOW for r in watch[310:][bound[0]:bound[-1] + 1])
  assert got[0] == dict(only=102, both=0, float=0) and got[2]["only"] == got[2]["both"] == 0 and got[2]["float"] > 80
  # ... and its drives with releases and re-grabs: the cap binds with the float form off and with it on (the count form
  # started earlier, at a lower level), and the float form holds frames where the cap does not bind
  watch.clear()
  _, _, inp = t204.both(0)
  assert len(watch) == 2 * len(inp)
  n = _count_cap_rows(watch[:len(inp)], watch[len(inp):])
  assert n["only"] > 100 and n["both"] > 100 and n["float"] > 10, n
  # the kill: the cap is never there and the bit never set (the fixture of the older tests)
  watch.clear()
  with t204.cfg(HOLD_CLIMB_COUNTS=False):
    s = Sim()
    for wc, t, c in inp[:700]:
      s.step(v=60.0 * t204.KPH, tq=t, wheel=wc * 0.1, cmd=c / 10.0, lat_active=True, cruise_enabled=True, lane_prob_min=1.0)
  assert len(watch) == 700 and not any(r.why & ccmod.GC_HOLD_COUNTS or r.hcc or r.cap is not None for r in watch)
  assert any(r.why & ccmod.HB_FREEZE_ON for r in watch)


def test_reason_of_the_last_step_on_the_logged_values(monkeypatch):
  why = ccmod.CarController._last_cut_why
  f = ccmod.CarController._cc_force_gain
  # the road case of the first drive: the message before both steps at -2.6, the angle sent -2.4 on STEERING_ANGLE_2's own
  # count (count x 0.1 as a double), the column sensor at -1.3 (a float32)
  ref, ang, wheel, s2 = -2.6, -2.4, float(np.float32(-1.3)), -24 * 0.1
  assert s2 != ang and abs(s2 - ang) < 1e-12
  monkeypatch.setattr(P, "POST_STEP_ON_WHEEL", False)
  assert why(ref, ang, wheel, s2, True) == ccmod.GC_LAST_COUNT and f(0.816, ref, ang, wheel, s2, True, True) == 0.0
  monkeypatch.setattr(P, "POST_STEP_ON_WHEEL", True)
  assert why(ref, ang, wheel, s2, True) == 0 and f(0.816, ref, ang, wheel, s2, True, True) == 0.816
  # one step across STEERING_ANGLE_2 (the share beyond the wheel, the window one step short) and, in the column sensor's
  # frame, farther on the same side: one bit per sensor
  assert why(-14.4, -14.7, -14.1, -14.6, True) == ccmod.GC_LAST_ACROSS | ccmod.GC_LAST_RATIO
  assert why(-14.4, -14.7, -14.6, -14.6, True) == ccmod.GC_LAST_ACROSS
  assert f(1.0, -14.4, -14.7, -14.1, -14.6, True, True) == 0.0
  # farther from both sensors on the same side: the ratio
  assert why(-14.4, -14.7, -14.0, -14.1, True) == ccmod.GC_LAST_RATIO
  assert 0.0 < f(1.0, -14.4, -14.7, -14.0, -14.1, True, True) < 1.0
  # nearer both: nothing; no STEERING_ANGLE_2: the gain is 0
  assert why(-14.7, -14.4, -14.0, -14.1, True) == 0 and why(1.0, 1.0, 0.0, None, False) == ccmod.GC_LAST_ACROSS


@pytest.mark.parametrize("on_wheel", [True, False])
def test_reason_of_the_last_step_is_the_force_rules(monkeypatch, on_wheel):
  monkeypatch.setattr(P, "POST_STEP_ON_WHEEL", on_wheel)
  why = ccmod.CarController._last_cut_why
  f = ccmod.CarController._cc_force_gain
  r = np.random.default_rng(205)
  n = [0, 0, 0, 0]
  for _ in range(20000):
    c = r.integers(-60, 61, 4)
    ref, ang = c[0] / 10.0, c[1] / 10.0
    wheel, s2 = float(np.float32(c[2] * 0.1)), int(c[3]) * 0.1
    w, g = why(ref, ang, wheel, s2, True), f(1.0, ref, ang, wheel, s2, True, True)
    assert (w != 0) == (g < 1.0), (ref, ang, wheel, s2)
    if w & (ccmod.GC_LAST_ACROSS | ccmod.GC_LAST_COUNT):         # the side test: 0 (the ratio alone gives 0 only from a
      assert g == 0.0, (ref, ang, wheel, s2)                     # message that stood on a sensor's value itself)
    elif g == 0.0:
      assert min(abs(ref - wheel), abs(ref - s2)) < 1e-6, (ref, ang, wheel, s2)
    if w & ccmod.GC_LAST_COUNT:
      assert c[1] in (c[2], c[3])                                # the angle sent has a sensor's count
    for i, b in enumerate((ccmod.GC_LAST_ACROSS, ccmod.GC_LAST_COUNT, ccmod.GC_LAST_RATIO)):
      n[i] += bool(w & b)
    n[3] += w == 0
  assert n[0] > 1000 and n[2] > 1000 and n[3] > 1000
  assert (n[1] == 0) if on_wheel else (n[1] > 20)                # with the tolerance an angle on a count is not across


def test_engage_taper_bits():
  R = P.ENGAGE_TAPER_RATE_DPS
  s = Sim()
  for _ in range(300):
    s.step(v=V, wheel=0.0, cmd=0.0, lat_active=False, cruise_enabled=True, lane_prob_min=1.0)
    assert not s.cc.gain_log[1] & (ccmod.HB_TAPER | ccmod.HB_TAPER_TAIL)                 # lateral off: none
  last, bits = s.cc.apply_angle_last, []
  for k in range(400):
    s.step(v=V, wheel=0.0, cmd=20.0, cruise_enabled=True, lane_prob_min=1.0)          # engage with the request far away
    step = s.cc.apply_angle_last - last
    last = s.cc.apply_angle_last
    b = s.cc.gain_log[1] & (ccmod.HB_TAPER | ccmod.HB_TAPER_TAIL)
    bits.append(b)
    if b == ccmod.HB_TAPER:                                                           # the request moves at the taper's rate
      n = s.cc.frames_since_apply_anchor
      assert 0 < n < P.ENGAGE_TAPER_FRAMES
      assert step == pytest.approx((R[0] + (R[1] - R[0]) * n / P.ENGAGE_TAPER_FRAMES) * 0.01, abs=1e-9), k
  assert bits.count(ccmod.HB_TAPER) > 50 and ccmod.HB_TAPER | ccmod.HB_TAPER_TAIL not in bits
  # a request that has arrived and stands on the wheel: the taper has nothing to hold
  s = Sim()
  for k in range(400):
    s.step(v=V, wheel=1.0, cmd=1.0, cruise_enabled=True, lane_prob_min=1.0)
    assert not s.cc.gain_log[1] & (ccmod.HB_TAPER | ccmod.HB_TAPER_TAIL) or k < 100
  # a pressing hand anchors the request on the wheel: no taper bit on those frames
  for k in range(40):
    s.step(v=V, wheel=1.0, cmd=9.0, tq=450.0, cruise_enabled=True, lane_prob_min=1.0)
    if s.cc.frames_since_apply_anchor == 0:
      assert not s.cc.gain_log[1] & (ccmod.HB_TAPER | ccmod.HB_TAPER_TAIL)
  assert s.cc.frames_since_apply_anchor == 0


def test_hold_freeze_bit():
  # a hand that holds against op below the press threshold: the bit follows the freeze itself (hcf_on), and steerGuardFlags'
  # own bit (the freeze lowers the gain) need not be set with it
  s = Sim()
  for _ in range(400):
    s.step(v=V, wheel=5.0, cmd=5.0, cruise_enabled=True, lane_prob_min=1.0)
  on = bound = 0
  for k in range(260):
    s.step(v=V, wheel=3.0, cmd=5.0, tq=-200.0 if k < 200 else 0.0, cruise_enabled=True, lane_prob_min=1.0)
    assert bool(s.cc.gain_log[1] & ccmod.HB_FREEZE_ON) == bool(s.cc.hcf_on), k
    on += bool(s.cc.hcf_on); bound += bool(s.cc.guard_flags & ccmod.GF_HOLD_FREEZE)
  assert on > 150 and not s.cc.hcf_on and bound <= on


def test_passive_frames_and_a_fresh_controller():
  s = Sim()
  assert s.cc.gain_log == [0, 0]
  for _ in range(50):
    s.step(v=V, wheel=2.0, cmd=2.0, lat_active=False, cruise_enabled=True, lane_prob_min=1.0)
    assert _stages(s.cc)[3] == 0 and s.lkas_alt()["LKAS_ANGLE_ACTIVE"] != 2          # passive: nothing sent
  for _ in range(400):
    s.step(v=V, wheel=2.0, cmd=2.0, cruise_enabled=True, lane_prob_min=1.0)
  own, shift, last, sent = _stages(s.cc)
  assert own == shift == last == sent == _q(s.tx_gain()) > 0 and s.cc.gain_log[1] & ~(ccmod.HB_TAPER | ccmod.HB_TAPER_TAIL) == 0


@pytest.mark.parametrize("seed", SEEDS[:2])
def test_nothing_reads_the_car_values(seed):
  # the same drive with the two values scrambled after every step: every message and every other state equal
  def state(s):
    return {a: v for a, v in vars(s.cc).items() if a not in ccmod._P205_LOG
            and (v is None or isinstance(v, (bool, int, float, str, tuple, list, deque)))}

  def scramble(s, k):
    s.cc.gain_log[0], s.cc.gain_log[1] = 0xFFFFFFFF - k, 0xFFFF
  a, ra = _drive(seed, 2500)
  b, rb = _drive(seed, 2500, after=scramble)
  assert [r[0] for r in ra] == [r[0] for r in rb]
  assert repr(state(a)) == repr(state(b)) and len(state(a)) > 200
  assert any(r[1] for r in ra) and any(r[2] for r in ra)


def test_source_nothing_reads_them():
  src = inspect.getsource(ccmod)
  for ln in src.splitlines():
    code = ln.split("#")[0]
    if "gain_log" in code:                                       # written, never read: the three assignments and the set
      assert re.match(r"\s*self\.gain_log(\[[01]\])? = ", code) or code.startswith("_P205_LOG = "), ln
  assert ccmod._P205_LOG == frozenset(("gain_log",)) and src.count("self.gain_log") == 3
  # one list and no plain value: the state digests of the earlier phases' tests do not see it
  assert isinstance(Sim().cc.gain_log, list)
  assert "if k in _P205_LOG:" in inspect.getsource(ccmod.CarController._p145_same)     # not compared with a clone
  # the step's locals: written anywhere, read only inside the block that ends with the two assignments
  body = inspect.getsource(ccmod.CarController.create_canfd_msgs)
  blk = body[body.index("    if self.p145_kind is None:\n      # Phase 205"):body.index("      self.gain_log[1] = _lg\n")]
  rest = body.replace(blk, "")
  for ln in rest.splitlines():
    code = ln.split("#")[0]
    if "_lg" in code:
      assert re.match(r"\s*_lg_(taper|gain, _lg_bus) = ", code) or code.strip() == "self.gain_log[1] = _lg", ln
  assert "_last_cut_why" not in rest and src.count("_last_cut_why(") == 2             # its definition and the one call
  # controlsd: the log step's states are read by it alone; the publisher reads two of them
  csrc = inspect.getsource(cd)
  step = inspect.getsource(cd._log_step)
  rest = csrc.replace(step, "").replace(inspect.getsource(cd._LogState), "")
  assert "_lg" not in rest and "_LogState" not in rest and "_lane_open_side" not in rest.replace("def _lane_open_side", "")
  assert rest.count("_log_step(") == 1 and "LLF_" not in rest.replace(inspect.getsource(cd._lane_open_side), "").split("PITCH_LOG_UNIT_DEG = 0.05")[1]
  ext = open(os.path.join(ROOT, "openpilot", "sunnypilot", "selfdrive", "controls", "controlsd_ext.py")).read()
  assert ext.count("getattr(self, '_lg', None)") == 1 and ext.count("getattr(_lg, ") == 2 and ext.count("_lg") == 4
  card = open(os.path.join(ROOT, "openpilot", "selfdrive", "car", "card.py")).read()
  assert "\nFCAM_LANES_LOG = False\n" in card                                         # the factory lines: not logged twice


# ---- controlsd -----------------------------------------------------------------------------------------------------------

def _mf(key, yl, yr, pl=0.95, pr=0.95):
  return types.SimpleNamespace(key=key, bsm_lane=None if yl is None else (yl, yr, pl, pr))


def _open_ref(rows):
  """the definition, written out: rows = the model frames so far (yl, yr, pl, pr), None = unreadable"""
  win = []
  for x in reversed(rows[-cd.LANE_OPEN_LOG_FRAMES:]):
    if x is None:
      break
    win.insert(0, x)
  if not win:
    return 0
  w = [x[1] - x[0] for x in win]
  j = int(np.argmin(w))
  if not w[-1] - w[j] > cd.LANE_OPEN_LOG_M:
    return 0
  left = (win[j][0] - win[-1][0]) > (win[-1][1] - win[j][1])
  if win[j][3 if left else 2] < cd.LANE_OPEN_LOG_PROB:          # the other line, where the opening began
    return 0
  return cd.LLF_OPEN_LEFT if left else cd.LLF_OPEN_RIGHT


def test_lane_opens_constructed(monkeypatch):
  assert (cd.LLF_LATCAP, cd.LLF_OPEN_LEFT, cd.LLF_OPEN_RIGHT) == (1 << 13, 1 << 14, 1 << 15)
  assert (cd.LANE_OPEN_LOG_S, cd.LANE_OPEN_LOG_PROB, cd.LANE_OPEN_LOG_FRAMES) == (1.0, 0.8, 21)
  monkeypatch.setattr(cd, "LANE_OPEN_LOG_M", 0.5)   # Phase 209 ships 0.4 (test_phase209.py); the cases below are built on 0.5, its kill value

  def run(frames, per=5):
    s = types.SimpleNamespace()
    out = []
    for i, f in enumerate(frames):
      for _ in range(per):
        cd._log_step(s, _mf(i, *f), False)
        out.append(s._lg.bits)
    return out
  steady = [(-1.6, 1.6)] * 30
  assert not any(run(steady))
  # the right line leaves (2.96 -> 4.1 m in 1 s, its probability falling), the left line stays: the lane opens to the right
  right = steady + [(-1.6, 1.3 + 0.06 * i, 0.9, 0.9 - 0.025 * i) for i in range(1, 21)] + [(-1.6, 2.5, 0.9, 0.4)] * 30
  out = run(right)
  assert set(out) == {0, cd.LLF_OPEN_RIGHT}
  on = [k for k, b in enumerate(out) if b]
  # (2.96 m at the start of the ramp: more than 0.5 m wider from its 10th model frame on, until the last frame narrower
  # than 3.6 m is more than 1 s old: 22 model frames)
  assert on[0] == (30 + 9) * 5 and len(on) == 22 * 5 and on[-1] - on[0] == len(on) - 1
  left = [(-x[1], -x[0], *x[2:][::-1]) for x in right]
  assert [b for b in run(left) if b] == [cd.LLF_OPEN_LEFT] * len(on)
  # the staying line unsure where the opening begins: none; unsure only later (the road case: 0.94 falling to 0.75
  # while the lane opens): the bit is set
  unsure = [(-1.6, 1.6, 0.7, 0.9)] * 30 + [(-1.6, 1.6 + 0.06 * i, 0.7, 0.9) for i in range(1, 21)]
  assert not any(run(unsure))
  later = steady + [(-1.6, 1.6 + 0.06 * i, 0.94 - 0.02 * i, 0.9 - 0.025 * i) for i in range(1, 21)]
  assert set(run(later)) == {0, cd.LLF_OPEN_RIGHT}
  # slowly (0.4 m per second): none. A lane that narrows: none
  assert not any(run(steady + [(-1.6, 1.6 + 0.02 * i) for i in range(1, 60)]))
  assert not any(run(steady + [(-1.6, 1.6 - 0.05 * i) for i in range(1, 20)]))
  # unreadable lines forget the second before
  gap = steady + [(-1.6, 2.0)] * 2 + [(None, None)] + [(-1.6, 2.4)] * 25
  assert not any(run(gap))
  assert not any(run(steady + [(-1.6, NAN)] + [(-1.6, 2.4)] * 25))
  # the same model frame seen five times counts once
  s = types.SimpleNamespace()
  for _ in range(200):
    cd._log_step(s, _mf(7, -1.6, 1.6), False)
  assert len(s._lg.lane) == 1


def test_lane_opens_against_the_definition():
  r = np.random.default_rng(11)
  s = types.SimpleNamespace()
  rows, n = [], {0: 0, cd.LLF_OPEN_LEFT: 0, cd.LLF_OPEN_RIGHT: 0}
  yl, yr, ep = -1.6, 1.6, [0, 0]
  for i in range(6000):
    for side in (0, 1):                                          # now and then a line runs out for a while, or comes back in
      if ep[side] == 0 and r.random() < 0.02:
        ep[side] = int(r.integers(5, 25)) * (1 if r.random() < 0.7 else -1)
    yl += 0.02 * float(r.normal()) - 0.07 * np.sign(ep[0])
    yr += 0.02 * float(r.normal()) + 0.07 * np.sign(ep[1])
    ep = [x - int(np.sign(x)) for x in ep]
    yl, yr = min(yl, -1.0), max(yr, 1.0)
    if r.random() < 0.02:
      yl, yr = -1.6, 1.6
    row = None if r.random() < 0.004 else (yl, yr, 0.95 if r.random() < 0.9 else 0.5, 0.95 if r.random() < 0.9 else 0.5)
    rows.append(row)
    cd._log_step(s, _mf(i, *(row if row is not None else (None, None))), bool(i % 2))
    want = _open_ref(rows)
    assert s._lg.bits == want | (cd.LLF_LATCAP if i % 2 else 0), i
    n[want] += 1
  assert min(n.values()) > 60, n


def test_pitch_change_against_the_definition():
  assert (cd.PITCH_LOG_S, cd.PITCH_LOG_EVERY, cd.PITCH_LOG_UNIT_DEG) == (1.0, 5, 0.05)
  r = np.random.default_rng(3)
  n = 3000
  p = np.radians(1.5 * np.sin(np.arange(n) / 70.0) + np.cumsum(r.normal(0.0, 0.01, n)))
  p[1500:1600] += math.radians(9.0)                              # a step beyond the range
  s = types.SimpleNamespace(calibrated_pose=None)
  out = []
  for k in range(n):
    if k >= 100:
      s.calibrated_pose = types.SimpleNamespace(orientation=types.SimpleNamespace(xyz=np.array([0.0, p[k], 0.0])))
    cd._log_step(s, _mf(k // 5, -1.6, 1.6), False)
    out.append(s._lg.pitch)
  assert not any(out[:200])                                      # no pose, then less than a second of it: 0
  seen = set()
  for k in range(200, n):
    k5 = k - k % 5                                               # the last sample
    want = int(np.clip(round(math.degrees(p[k5] - p[k5 - 100]) / 0.05), -127, 127))
    assert out[k] == want and isinstance(out[k], int), k
    seen.add(want)
  assert 127 in seen and -127 in seen and len(seen) > 40
  # a pose that is not a number forgets the second before
  s.calibrated_pose = types.SimpleNamespace(orientation=types.SimpleNamespace(xyz=np.array([0.0, NAN, 0.0])))
  for k in range(5):
    cd._log_step(s, _mf(0, -1.6, 1.6), False)
  assert s._lg.pitch == 0 and len(s._lg.ph) == 0


def _controls(n, st, log_step=True, monkeypatch=None, v=V):
  """the real state_control on synthetic model frames (as phase_tests/test_phase198.py _chain); st(k): the model state's
  changes. Returns per frame (CarControl bytes, bits, pitch, desired curvature, the published four fields)."""
  e = _load("e184_p205", "probes", "qa", "e184_solo_identity.py")
  ch = _load("replay_chain_p205", "replay_chain.py")
  s, cdm, log = e.mk_controls(real_vm=True)
  assert cdm is cd
  if not log_step:
    monkeypatch.setattr(cd, "_log_step", lambda *a, **k: None)
  s.sm.alive = {"carStateSP": True, "liveLocationKalman": False}
  s.sm.seen = dict(s.sm.alive); s.sm.frame = 0; s.sm.recv_frame = {"liveLocationKalman": 0}
  s.sm["carStateSP"] = types.SimpleNamespace(handFlags=0, steerGuardFlags=0, rainWeight=0.0, mdpsZeroFastDeg=0.0,
                                             mdpsZeroCompDeg=0.0, mdpsZeroBusDeg=0.0)
  s.sm["liveLocationKalman"] = types.SimpleNamespace(angularVelocityCalibrated=types.SimpleNamespace(value=[0.0] * 3, valid=False))
  rows = []
  for k in range(n):
    m = dict(k=0.0, dk=0.0, e=0.0, psi=0.0, py=0.0, kl_ratio=1.0, width=3.5, wgrow=0.0, xscale=1.0, act_off=0.0,
             fault=None, fidx=3, lcs=0, lcd=0, pl=0.95, pr=0.95, ystd=0.01, lat=True)
    m.update(st(k))
    lat = bool(m.pop("lat"))
    if k % 5 == 0:
      s.sm["modelV2"] = e.synth_model(None, log, m, v); s.sm.logMonoTime["modelV2"] = k
    cs = s.sm["carState"]
    cs.vEgo = v; cs.steeringPressed = False; cs.steeringTorque = 0.0; cs.leftBlinker = cs.rightBlinker = False
    cs.leftBlindspot = cs.rightBlindspot = False
    cs.steeringAngleDeg = math.degrees(s.VM.get_steer_from_curvature(-m["k"], v, 0.0))
    s.get_lat_active = (lambda sm, a=lat: a)
    s.sm.frame = k
    CC, _ = cd.Controls.state_control(s)
    rows.append((bytes(CC.to_bytes()), *ch.ccsp_log(s), float(s.desired_curvature), ch.ccsp_fields(s), ch.ccsp_withheld(s),
                 ch.ccsp_share(s)))
  return rows, s


def _bend(k_top):
  return lambda k: dict(k=k_top * min(max((k - 300) / 400.0, 0.0), 1.0) * (1.0 if k < 1400 else max(1.0 - (k - 1400) / 300.0, 0.0)),
                        lat=k < 1900)


@pytest.mark.parametrize("sg", [1, -1])
def test_the_lateral_acceleration_bit(sg):
  from openpilot.selfdrive.controls.lib.drive_helpers import MAX_LATERAL_ACCEL_NO_ROLL
  # the model asks for 3.6 m/s2 at 20 m/s: the request stops at 3.0 (no roll) and the bit says so on exactly those frames
  rows, s = _controls(2000, _bend(sg * 3.6 / V ** 2))
  cap = MAX_LATERAL_ACCEL_NO_ROLL / V ** 2
  bit = np.array([bool(r[1] & cd.LLF_LATCAP) for r in rows])
  kd = np.array([r[3] for r in rows])
  at = np.abs(np.abs(kd) - cap) < 1e-12
  assert 400 < bit.sum() < 1200 and np.array_equal(bit, at)
  assert (np.sign(kd[bit]) == np.sign(kd[bit][0])).all()
  # 2.4 m/s2: never; and never with lateral off
  rows, s = _controls(2000, _bend(sg * 2.4 / V ** 2))
  assert not any(r[1] & cd.LLF_LATCAP for r in rows)
  rows, s = _controls(900, lambda k: dict(k=sg * 3.6 / V ** 2, lat=False))
  assert not any(r[1] & cd.LLF_LATCAP for r in rows)


def test_the_log_step_changes_no_request(monkeypatch):
  st = lambda k: dict(_bend(3.6 / V ** 2)(k), width=3.0 + (1.2 if 800 <= k < 1100 else 0.0), e=0.2 * math.sin(k / 150.0))  # noqa: E731
  a, sa = _controls(2000, st)
  b, sb = _controls(2000, st, log_step=False, monkeypatch=monkeypatch)
  assert [(r[0], r[3], r[4], r[5], r[6]) for r in a] == [(r[0], r[3], r[4], r[5], r[6]) for r in b]
  assert any(r[1] for r in a) and not any(r[1] or r[2] for r in b)
  plain = lambda s: {x: v for x, v in vars(s).items() if v is None or isinstance(v, (bool, int, float, str))}  # noqa: E731
  assert repr(plain(sa)) == repr(plain(sb)) and len(plain(sa)) > 50
  # the log step keeps its state in one object: Controls gets that one attribute and no plain one
  assert set(vars(sa)) - set(vars(sb)) == {"_lg"} and isinstance(sa._lg, cd._LogState) and not hasattr(sa._lg, "__dict__")


# ---- schema, publishers ----------------------------------------------------------------------------------------------------

def test_schema_and_conversion():
  from openpilot.cereal import custom
  from openpilot.selfdrive.car.helpers import convert_carControlSP
  from opendbc.car import structs
  src = open(os.path.join(ROOT, "openpilot", "cereal", "custom.capnp")).read()
  for line in ("pitchChange1s @18 :Int8;", "gainStageOwn @27 :UInt8;", "gainStageShift @28 :UInt8;", "gainStageLast @29 :UInt8;",
               "gainStageSent @30 :UInt8;", "gainCauseFlags @31 :UInt16;", "laneShareInnerFlags @17 :UInt16;",
               "laneShareBusFlags @26 :UInt8;"):
    assert line in src
  for lo, hi in ((-127, 0xE000 | 0x1FFF), (127, 0x8000), (0, 0)):
    m = custom.CarControlSP.new_message(laneAvoidWithheldDeg=1.25, laneShareInnerFlags=hi, pitchChange1s=lo)
    d = convert_carControlSP(m.as_reader())
    assert (d.laneAvoidWithheldDeg, d.laneShareInnerFlags, d.pitchChange1s) == (1.25, hi, lo)
  assert structs.CarControlSP().pitchChange1s == 0
  top = max(v for k, v in vars(ccmod).items() if k.startswith(("GC_", "HB_")))
  assert top == 1 << 15                                          # (fits the UInt16: Phase 204 took its last bit)
  sp = custom.CarStateSP.new_message(gainStageOwn=250, gainStageShift=194, gainStageLast=204, gainStageSent=0, gainCauseFlags=2 * top - 1)
  assert (sp.gainStageOwn, sp.gainStageShift, sp.gainStageLast, sp.gainStageSent, sp.gainCauseFlags) == (250, 194, 204, 0, 0xFFFF)
  # a message of the build before reads 0 in all of them (and its fields next to them keep their values)
  old = custom.CarStateSP.new_message(mdpsZeroBusDeg=0.5, laneShareBusFlags=0x7F).as_reader()
  assert (old.gainStageOwn, old.gainStageShift, old.gainStageLast, old.gainStageSent, old.gainCauseFlags) == (0, 0, 0, 0, 0)
  assert old.laneShareBusFlags == 0x7F
  assert custom.CarControlSP.new_message(laneShareInnerFlags=0x1FFF).as_reader().pitchChange1s == 0
  # the cost on the wire: 6 bytes in carStateSP (one word of its data section at most), 1 in carControlSP
  n_sp, n_cc = len(custom.CarStateSP.new_message().to_bytes()), len(custom.CarControlSP.new_message().to_bytes())
  assert len(sp.to_bytes()) == n_sp and len(m.to_bytes()) == n_cc
  bits = [v for k, v in sorted(vars(ccmod).items()) if k.startswith(("GC_", "HB_"))]
  assert len(bits) == 16 and sum(bits) == 0xFFFF                 # 16 different bits


def test_the_publishers_run():
  import openpilot.sunnypilot.selfdrive.controls.controlsd_ext as cx
  from openpilot.cereal import custom
  from phase_tests.test_phase75b import ext_sm, ps

  def pub(**a):
    ext = types.SimpleNamespace(get_lead_data=cx.ControlsExt.get_lead_data, get_lat_granted=cx.ControlsExt.get_lat_granted, **a)
    m = cx.ControlsExt.state_control_ext(ext, ext_sm([ps(True)]))
    return m.laneShareInnerFlags, m.pitchChange1s
  lg = lambda **a: types.SimpleNamespace(**a)  # noqa: E731
  assert pub() == (0, 0) and pub(_lg=None) == (0, 0) and pub(_lg=cd._LogState()) == (0, 0)
  assert pub(_lc_wh_why=0x17FF, _lg=lg(bits=cd.LLF_LATCAP | cd.LLF_OPEN_RIGHT, pitch=-37)) == (0x17FF | 0xA000, -37)
  assert pub(_lc_wh_why=0, _lg=lg(bits=0xFFFF, pitch=500)) == (0xE000, 127)          # only its three bits; the range
  assert pub(_lg=lg(bits=None, pitch=None)) == (0, 0) and pub(_lg=lg(pitch=NAN)) == (0, 0) and pub(_lg=lg(pitch=-10 ** 9)) == (0, -127)
  ch = _load("replay_chain_p205b", "replay_chain.py")
  assert ch.ccsp_log(types.SimpleNamespace(_lg=lg(bits=0xFFFF, pitch=-500))) == (0xE000, -127)
  assert ch.ccsp_log(types.SimpleNamespace()) == (0, 0)
  # card.state_update's own lines on a car
  src = open(os.path.join(ROOT, "openpilot", "selfdrive", "car", "card.py")).read().splitlines()
  i0 = next(i for i, ln in enumerate(src) if ln.strip().startswith("_gl = getattr(self.CI.CC, 'gain_log', None) or (0, 0)"))
  lines = [ln.strip() for ln in src[i0:i0 + 5]]
  assert lines[4].startswith("CS_SP.gainCauseFlags = ") and all("_gl" in ln or "_gs" in ln for ln in lines)

  def card(cc):
    sp = custom.CarStateSP.new_message()
    env = {"CS_SP": sp, "self": types.SimpleNamespace(CI=types.SimpleNamespace(CC=cc))}
    for ln in lines:
      exec(ln, env)
    return sp.gainStageOwn, sp.gainStageShift, sp.gainStageLast, sp.gainStageSent, sp.gainCauseFlags
  assert card(None) == card(types.SimpleNamespace()) == card(types.SimpleNamespace(gain_log=None)) == (0, 0, 0, 0, 0)
  assert card(types.SimpleNamespace(gain_log=[None, None])) == (0, 0, 0, 0, 0)
  assert card(types.SimpleNamespace(gain_log=[250 | 194 << 8 | 204 << 16 | 51 << 24, 0x1FFFF])) == (250, 194, 204, 51, 0xFFFF)
  s = Sim()
  for k in range(600):
    s.step(**_inputs(k, 1))
    assert card(s.cc) == (*_stages(s.cc), s.cc.gain_log[1])
  rc = _load("replay_cc_p205", "replay_cc.py")
  g = rc.gain_stages(np.array([250 | 194 << 8 | 204 << 16 | 51 << 24], np.uint32))
  assert [round(float(x[0]), 3) for x in g] == [1.0, 0.776, 0.816, 0.204]


# ---- the v24 columns from a log ----------------------------------------------------------------------------------------------

V24_SP = ("sp_gain_own", "sp_gain_shift", "sp_gain_last", "sp_gain_sent", "sp_gain_why")
V24_CC = ("cc_lat_cap", "cc_lane_open", "cc_pitch_d1s")


def _log(n=400, field=True):
  """carState at t (jittered), carStateSP 0.5 ms later, carControlSP 4 ms later; distinct values in the new fields and in
  the fields next to them"""
  rnd = np.random.default_rng(5).integers(0, 400000, n) * 1e-9
  msgs = []
  for i in range(n):
    t = T0 + i * 0.01 + rnd[i]
    e, cs = ev(t, "carState"); cs.vEgo = 20.0; msgs.append(e)
    e, sp = ev(t + 0.0005, "carStateSP")
    sp.mdpsZeroFlags = i % 256; sp.laneShareBusFlags = (i * 7) % 128; sp.laneShareBusDeg = 0.1 * (i % 41 - 20)
    if field:
      sp.gainStageOwn = i % 251; sp.gainStageShift = (i * 3) % 251; sp.gainStageLast = (i * 5) % 251; sp.gainStageSent = (i * 7) % 251
      sp.gainCauseFlags = (i * 331) % 65536
    msgs.append(e)
    e, c = ev(t + 0.004, "carControlSP")
    c.laneAvoidWithheldDeg = 0.01 * i - 1.0; c.laneShareInnerDeg = 0.02 * i - 3.0
    c.laneShareInnerFlags = ((i * 11) % 8192) | ((((i // 3) % 2) << 13) | (((i // 7) % 3) << 14) if field else 0)
    if field:
      c.pitchChange1s = i % 255 - 127
    msgs.append(e)
  return msgs


def test_v24_columns_through_the_extractor_and_the_sidecar():
  n = 400
  f32 = lambda x: np.array(x, np.float32).astype(float)  # noqa: E731
  i = np.arange(n - 1)
  msgs = _log(n)
  r = rx.extract(msgs)
  assert int(r["version"]) == rx.VERSION == 31 and "v24 " in rx.__doc__.splitlines()[0]   # (Phase 206: v25; Phase 210: v26; Phase 212: v27; Phase 214: v28)
  # row k holds the last message before its carState: the one of frame k - 1, itself, not interpolated
  want = dict(sp_gain_own=(i % 251) * 0.004, sp_gain_shift=((i * 3) % 251) * 0.004, sp_gain_last=((i * 5) % 251) * 0.004,
              sp_gain_sent=((i * 7) % 251) * 0.004, sp_gain_why=(i * 331) % 65536, cc_lat_cap=(i // 3) % 2 == 1,
              cc_lane_open=(i // 7) % 3, cc_pitch_d1s=(i % 255 - 127) * 0.05)
  for k, x in want.items():
    assert r[k].shape == (n,) and r[k][0] == 0, k
    assert np.allclose(r[k][1:], x, rtol=0, atol=1e-12) if r[k].dtype == np.float64 else np.array_equal(r[k][1:], x), k
  assert r["sp_gain_why"].dtype == np.int64 and r["cc_lane_open"].dtype == np.int64 and r["cc_lat_cap"].dtype == bool
  # the reasons of the inner share keep their 13 bits and the columns next to them their places
  assert np.array_equal(r["cc_share_why"][1:], (i * 11) % 8192) and np.array_equal(r["sp_share_flags"][1:], (i * 7) % 128)
  assert np.array_equal(r["mz_flags"][1:], i % 256) and np.array_equal(r["cc_avoid_wh"][1:], f32(0.01 * i - 1.0))
  assert np.array_equal(r["cc_share_in"][1:], f32(0.02 * i - 3.0)) and np.array_equal(r["sp_share_bus"][1:], f32(0.1 * (i % 41 - 20)))
  # a log of a build without the fields: 0 in all eight, every other column as it was
  old = rx.extract(_log(n, field=False))
  assert not any(old[k].any() for k in V24_SP + V24_CC)
  assert all(np.array_equal(old[k], r[k]) for k in ("T", "cc_avoid_wh", "cc_share_why", "cc_share_in", "mz_flags", "sp_share_flags", "sp_share_bus"))
  # the helpers on plain objects
  assert rx.gain_fields(types.SimpleNamespace()) == (0.0, 0.0, 0.0, 0.0, 0) and rx.log_fields(types.SimpleNamespace()) == (0, 0, 0.0)
  assert rx.log_fields(types.SimpleNamespace(laneShareInnerFlags=0xBFFF, pitchChange1s=-20)) == (1, 2, -1.0)
  assert rx.share_fields(types.SimpleNamespace(laneShareInnerFlags=0xFFFF))[2] == 0x1FFF
  # the sidecar makes the same three carControlSP columns, of a window and of the whole
  sc = _load("ccsp_sidecar_p205", "ccsp_sidecar.py")
  assert sc.LOG_COLS == V24_CC
  for seg in ([msgs[3 * 100:3 * 300]], [msgs]):
    s = sc.sidecar(r["T"], seg)
    ok = s["cc_ok"]
    assert ok.sum() > 190 and s["cc_lane_open"].dtype == np.int64 and s["cc_lat_cap"].dtype == bool
    for k in sc.COLS + sc.SHARE_COLS + sc.LOG_COLS:
      assert np.array_equal(s[k][ok], r[k][ok]) and not s[k][~ok].any(), k
    assert all(s[k][ok].any() for k in sc.LOG_COLS)


def test_the_car_to_the_archive_end_to_end():
  # a harness drive written as card.py writes it (carStateSP of step k after the step of k - 1) reads back from the archive
  # on the row the checker compares (two rows after the step), value for value
  from openpilot.cereal import custom
  s = Sim()
  n = 900
  rnd = np.random.default_rng(9).integers(0, 400000, n) * 1e-9
  msgs, truth = [], []
  for i in range(n):
    t = T0 + i * 0.01 + rnd[i]
    e, cs = ev(t, "carState"); cs.vEgo = V; msgs.append(e)
    e, sp = ev(t + 0.0005, "carStateSP")
    gs = int(s.cc.gain_log[0])
    sp.gainStageOwn, sp.gainStageShift, sp.gainStageLast, sp.gainStageSent = gs & 0xFF, (gs >> 8) & 0xFF, (gs >> 16) & 0xFF, (gs >> 24) & 0xFF
    sp.gainCauseFlags = int(s.cc.gain_log[1]) & 0xFFFF
    msgs.append(e)
    s.step(**_inputs(i, 2))
    m = s.lkas_alt()
    truth.append((_q(m["ADAS_ACIAnglTqRedcGainVal"]) if m["LKAS_ANGLE_ACTIVE"] == 2 else 0, s.cc.gain_log[1]))
  assert isinstance(custom.CarStateSP.new_message().gainStageOwn, int)
  r = rx.extract(msgs)
  sent = np.array([x[0] for x in truth]) * 0.004
  why = np.array([x[1] for x in truth])
  assert np.allclose(r["sp_gain_sent"][2:], sent[:-2], rtol=0, atol=1e-12) and np.array_equal(r["sp_gain_why"][2:], why[:-2])
  assert (r["sp_gain_own"] >= r["sp_gain_shift"] - 1e-12).all() and r["sp_gain_sent"].max() > 0.3 and why.any()
