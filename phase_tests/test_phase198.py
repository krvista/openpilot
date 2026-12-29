"""Phase 198 (review of Phase 190, sections 4.3 / 4.4 / 5.2): two items around the lane share.

(1) LANE_AVOID_WITHHELD_BSM: neither part of the lane share is published toward a side with a vehicle in its blind spot,
    nor for HOLD_S after the last such frame; back over RISE_S. The hold is each side's, counted on every frame from the
    flags alone. Pinned: 0 on those frames for both parts, also when the flag came while the part was 0, pointed away,
    or lateral was off; a part that has turned to the free side is published whole; never larger than without the gate
    and never of the other sign (S-bends, flags that flicker), every state of Phases 183 / 186 / 189 as without it, both
    sides occupied = off as well, the held share of a non-finite model, RISE_S = 0, the request and every other state
    untouched, the kill, and on the car the bus angle moves no faster.
(2) Log only: the two parts of CarControlSP.laneAvoidWithheldDeg and the inner share's reasons, the lane share and the
    pre-turn removal on the bus on their own and the car controller's reasons. Pinned: the parts add up to the published
    sum, each reason bit, the schema (old messages read 0), the conversion to the car, the publishers run on real
    builders, the extractor's and the sidecar's columns from a log, the checker's table - and that nothing of it reaches
    the request or the message.
Not changed: how the inner lane-line probabilities are read (a value that is not a number keeps the policy of the build
before, on either side), pinned by the three expressions and by the digests.
The gate off, and the gate on without a blind-spot flag = the controlsd.py of 4f251b0c68 (BASE_DIGEST)."""
import hashlib
import inspect
import math
import os
import types

import numpy as np
import pytest

import openpilot.selfdrive.controls.controlsd as cd
import opendbc.car.hyundai.carcontroller as ccmod
from opendbc.car.hyundai.values import CarControllerParams as P
from phase_tests.harness import Sim
from phase_tests.test_phase183 import _load
from phase_tests.test_phase189 import VM, _frame
from phase_tests.test_phase75_extract import T0, ev, rx

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
NAN, INF = math.nan, math.inf
V = 20.0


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
def sw():
  names = ("LANE_AVOID_WITHHELD_BSM", "LANE_INNER_SHARE", "LANE_AVOID_WITHHELD_CURVE", "LANE_AVOID_WITHHELD",
           "LANE_AVOID_WITHHELD_BSM_HOLD_S", "LANE_AVOID_WITHHELD_BSM_RISE_S")
  saved = {k: getattr(cd, k) for k in names}
  yield cd
  for k, v in saved.items():
    setattr(cd, k, v)


def _hold_rise():
  """the hold and the rise of the blind-spot weight, frames"""
  return (int(round(getattr(cd, n) / cd.DT_CTRL)) for n in ("LANE_AVOID_WITHHELD_BSM_HOLD_S", "LANE_AVOID_WITHHELD_BSM_RISE_S"))


def test_shipped_values():
  assert cd.LANE_AVOID_WITHHELD_BSM is True
  assert (cd.LANE_AVOID_WITHHELD_BSM_HOLD_S, cd.LANE_AVOID_WITHHELD_BSM_RISE_S) == (1.0, 0.3) and tuple(_hold_rise()) == (100, 30)
  assert [cd.LIS_UNUSABLE, cd.LIS_NO_CURVE, cd.LIS_SPEED, cd.LIS_PROB, cd.LIS_BSM, cd.LIS_WIDTH, cd.LIS_LEAVES, cd.LIS_OUT,
          cd.LIS_REQ, cd.LIS_ENOUGH, cd.LIS_WEIGHT, cd.LIS_CAP, cd.LIS_HYST] == [1 << i for i in range(13)]   # (a UInt16 on the wire)
  assert [ccmod.LSB_HELD, ccmod.LSB_HARD, ccmod.LSB_GATED, ccmod.LSB_WHEEL, ccmod.LSB_WINDOW, ccmod.LSB_FADE,
          ccmod.LSB_RATE] == [1 << i for i in range(7)]


# ---- lane-line probabilities: not changed -------------------------------------------------------------------------------

def _probs(pl, pr, n=4):
  m = types.SimpleNamespace(action=types.SimpleNamespace(desiredCurvature=0.0), laneLineProbs=[0.5, pl, pr, 0.5][:n],
                            position=types.SimpleNamespace(x=[], yStd=[]))
  return cd._ModelFrame(m, 0)


def test_lane_probabilities_are_read_as_before():
  # usable values, a NaN on the left / on the right / on both, inf, out of 0..1: the three expressions of the build before
  # (Python's min / max keep the first argument where one is NaN; that policy stays)
  for pl, pr in ((0.7, 0.9), (0.9, 0.7), (0.0, 1.0), (NAN, 0.9), (0.9, NAN), (NAN, NAN), (INF, 0.9), (0.9, INF), (-INF, 0.5),
                 (-0.01, 0.5), (0.5, 1.01), (2.0, 2.0)):
    a, b = float(np.float32(pl)), float(np.float32(pr))
    for n in (4, 3, 2):
      mf = _probs(np.float32(pl), np.float32(pr), n=n)
      want = (min(a, b) if n >= 4 else 1.0, max(a, b) if n >= 4 else 1.0, min(a, b) if n >= 3 else 0.0)
      assert repr((mf.lane_min, mf.lane_max, mf.lane_min_p)) == repr(want), (pl, pr, n)
  mf = _probs(0.9, NAN)
  assert (mf.lane_min, mf.lane_max, mf.lane_min_p) == (0.9, 0.9, 0.9)      # the right-hand NaN: the left value, as before
  mf = _probs(NAN, 0.9)
  assert math.isnan(mf.lane_min) and math.isnan(mf.lane_max) and math.isnan(mf.lane_min_p)
  init = inspect.getsource(cd._ModelFrame.__init__)
  for line in ("self.lane_min = min(float(probs[1]), float(probs[2])) if len(probs) >= 4 else 1.0",
               "self.lane_max = max(float(probs[1]), float(probs[2])) if len(probs) >= 4 else 1.0",
               "self.lane_min_p = min(float(probs[1]), float(probs[2])) if len(probs) >= 3 else 0.0"):
    assert line in init
  assert [init.count(x) for x in ("self.lane_min =", "self.lane_max =", "self.lane_min_p =")] == [1, 1, 1]


def _inner(mf, n=300, v=V, usable=True, k_req=None, s=None, **cs):
  s = s if s is not None else types.SimpleNamespace(VM=VM)
  c = types.SimpleNamespace(**{"vEgo": v, "leftBlindspot": False, "rightBlindspot": False, **cs})
  out = []
  for _ in range(n):
    s.curvature = mf.fallback
    out.append(cd.Controls._lane_inner_share(s, mf, c, mf.fallback if k_req is None else k_req, usable))
  return np.array(out), s


# ---- through state_control ---------------------------------------------------------------------------------------------

# the share's states of the build before (the new ones are the sides' counters _lc_wh_bsl / _lc_wh_bsr and the log copies)
WH_STATES = ("_lc_wh", "_lc_wh_out", "_lc_wh_g", "_lc_wh_cut", "_lc_wh_wide", "_lc_wh_deg", "_lc_whn", "_lc_whn_y", "_lc_whn_g",
             "_lc_whn_cut", "_lc_whn_side")


def _p186(r):
  """the states of Phases 183 / 186 / 189 per frame, all but the published sum"""
  return repr([x[:5] + x[6:] for x in r["lcw"]])


def _chain(n, st, cs_fn=None, car=None, width=3.5, e0=0.0, lat=None):
  """the real state_control on synthetic model frames (st(k): the model state's changes), car = a Sim driven with it,
  lat(k) = lateral active (default: always).
  Returns dict(raw = CarControl bytes, wh = published sum, part / inner / why = its parts and reasons, sf = steerFlags,
  states = the other plain states, lcw = WH_STATES, bus = (bus angle, gain, la_q, la_why) per frame, s)."""
  e = _load("e184_p198", "probes", "qa", "e184_solo_identity.py")
  ch = _load("replay_chain_p198", "replay_chain.py")
  s, cdm, log = e.mk_controls(real_vm=True)
  assert cdm is cd
  s.sm.alive = {"carStateSP": True, "liveLocationKalman": False}
  s.sm.seen = dict(s.sm.alive); s.sm.frame = 0; s.sm.recv_frame = {"liveLocationKalman": 0}
  s.sm["carStateSP"] = types.SimpleNamespace(handFlags=0, steerGuardFlags=0, rainWeight=0.0, mdpsZeroFastDeg=0.0,
                                             mdpsZeroCompDeg=0.0, mdpsZeroBusDeg=0.0)
  s.sm["liveLocationKalman"] = types.SimpleNamespace(angularVelocityCalibrated=types.SimpleNamespace(value=[0.0] * 3, valid=False))
  o = dict(raw=[], wh=[], part=[], inner=[], why=[], sf=[], states=[], lcw=[], bus=[], s=s)
  for k in range(n):
    m = dict(k=0.0, dk=0.0, e=e0, psi=0.0, py=0.0, kl_ratio=1.0, width=width, wgrow=0.0, xscale=1.0, act_off=0.0,
             fault=None, fidx=3, lcs=0, lcd=0, pl=0.95, pr=0.95, ystd=0.01)
    m.update(st(k))
    if k % 5 == 0:
      s.sm["modelV2"] = e.synth_model(None, log, m, V); s.sm.logMonoTime["modelV2"] = k
    cs = s.sm["carState"]
    cs.vEgo = V; cs.steeringPressed = False; cs.steeringTorque = 0.0; cs.leftBlinker = cs.rightBlinker = False
    cs.leftBlindspot = cs.rightBlindspot = False
    cs.steeringAngleDeg = math.degrees(s.VM.get_steer_from_curvature(-m["k"], V, 0.0))
    for a, b in (cs_fn(k) if cs_fn else {}).items():
      setattr(cs, a, b)
    s.get_lat_active = (lambda sm, a=bool(lat(k)) if lat else True: a)
    s.sm.frame = k
    CC, _ = cd.Controls.state_control(s)
    o["raw"].append(bytes(CC.to_bytes())); o["wh"].append(ch.ccsp_withheld(s)); o["sf"].append(int(s.steer_flags))
    p, i, w = ch.ccsp_share(s)
    o["part"].append(p); o["inner"].append(i); o["why"].append(w)
    o["states"].append({a: v for a, v in vars(s).items() if not a.startswith(("_lc_wh", "_ant_pkey"))
                        and (v is None or isinstance(v, (bool, int, float, str, tuple)))})
    o["lcw"].append(tuple(getattr(s, a, None) for a in WH_STATES))
    if car is not None:
      car.step(v=V, tq=cs.steeringTorque, wheel=cs.steeringAngleDeg, cmd=float(CC.actuators.steeringAngleDeg),
               cruise_enabled=True, lane_prob_min=1.0, lane_avoid_withheld_deg=o["wh"][-1], bs_l=bool(cs.leftBlindspot),
               bs_r=bool(cs.rightBlindspot))
      r = car.lkas_alt(); o["bus"].append((r["ADAS_StrAnglReqVal"], r["ADAS_ACIAnglTqRedcGainVal"], car.cc.la_q, car.cc.la_why))
  for k in ("wh", "part", "inner", "why", "sf"):
    o[k] = np.array(o[k])
  return o


def _same_request(a, b):
  assert a["raw"] == b["raw"]                                             # CarControl bytes, every frame
  assert all(repr(x) == repr(y) for x, y in zip(a["states"], b["states"], strict=True))   # and every other plain state


def _dodge(k_road, side, k0=500, k1=900):
  """the plan 0.95 m to one side (+ = right) of the lane centre from k0 to k1 on a road of curvature k_road: the release
  acts and withholds lane terms"""
  return lambda k: dict(k=k_road, py=side * 0.95 if k0 <= k < k1 else 0.0)


def _both(sg, k0=500, k1=900):
  """a 3.4 m lane, the plan 0.8 m to the inside of a curve: the release withholds lane terms and the inner margin is short"""
  return lambda k: dict(k=sg * 2e-3, py=sg * 0.8 if k0 <= k < k1 else 0.0)


def _bad_line(sg, side, x, k0=650):
  return lambda k: dict(k=sg * 2.5e-3, py=sg * 0.95 if k >= 500 else 0.0, **({side: x} if k >= k0 else {}))


@pytest.mark.parametrize("pl, pr, ystd, k1", [(NAN, NAN, NAN, 10 ** 9), (NAN, NAN, 0.01, 10 ** 9), (NAN, 0.95, 0.01, 10 ** 9),
                                              (0.95, INF, 0.01, 10 ** 9), (NAN, NAN, NAN, 600)])
def test_a_model_that_is_gone_bleeds_to_straight_as_before(pl, pr, ystd, k1):
  # the action non-finite as well (the whole model output, not the lines): the hold / ramp of MODEL_NONFINITE_*, with the
  # probabilities read as before - no dropout hold of the stale request
  def gone(k):
    return dict(k=2e-3, **(dict(fault="nan", pl=pl, pr=pr, ystd=ystd) if 500 <= k < k1 else {}))
  a = _chain(1000, gone)
  assert not (a["sf"] & cd.STEER_FLAG_LANE_DROPOUT)[500:min(k1, 1000)].any()
  k = np.array([x["desired_curvature"] for x in a["states"]])
  assert abs(k[499]) > 1.5e-3 and k[519] == k[499] and abs(k[549]) < 0.1 * abs(k[499])   # held 0.2 s, at 0.09 after 0.5 s
  if k1 > 1000:
    assert abs(k[570]) < 1e-5 and k[-1] == 0.0                            # and straight from 0.7 s on


# ---- (1) blind spot and the lane share ----------------------------------------------------------------------------------

def _bsm(side, k0, k1):
  name = "leftBlindspot" if side < 0 else "rightBlindspot"
  return lambda k: {name: k0 <= k < k1}


@pytest.mark.parametrize("sg", [1, -1])
def test_no_withheld_share_toward_an_occupied_blind_spot(sw, sg):
  sw.LANE_INNER_SHARE = False                                             # the withheld share alone
  cut = _dodge(sg * 2.5e-3, sg)                                           # corner cut to the inside: the share points outward
  base = _chain(1000, cut)
  assert np.all(base["wh"][600:880] * sg > 0.3)                           # wheel deg, + = left: outward of a right curve
  out = _chain(1000, cut, cs_fn=_bsm(-sg, 650, 700))                      # the outer blind spot for 0.5 s
  _same_request(out, base)
  hold, rise = _hold_rise()
  assert np.array_equal(out["wh"][:650], base["wh"][:650]) and not out["wh"][650:700 + hold].any()   # and HOLD_S after the flag
  back, ref = out["wh"][700 + hold:900], base["wh"][700 + hold:900]
  assert np.all(back * sg >= 0.0) and np.all(np.abs(back) <= np.abs(ref))
  assert np.abs(np.diff(out["wh"][700:900])).max() < 1.5 / rise * np.abs(ref).max()   # back over RISE_S: no jump
  assert np.array_equal(back[rise + 1:], ref[rise + 1:])                  # then the share without the gate, to the bit
  assert _p186(out) == _p186(base)                                        # Phase 186's weight and wait: as without the blind spot
  ins = _chain(1000, cut, cs_fn=_bsm(sg, 650, 700))                       # the inner blind spot: not the side it points to
  _same_request(ins, base)
  assert np.array_equal(ins["wh"], base["wh"])
  sw.LANE_AVOID_WITHHELD_BSM = False                                      # the kill
  kill = _chain(1000, cut, cs_fn=_bsm(-sg, 650, 700))
  _same_request(kill, base)
  assert np.array_equal(kill["wh"], base["wh"])


def test_without_the_curve_gate_the_share_is_zero_there_as_well(sw):
  sw.LANE_INNER_SHARE = sw.LANE_AVOID_WITHHELD_CURVE = False              # Phase 183 alone
  cut = _dodge(2.5e-3, 1)
  base, out = _chain(900, cut), _chain(900, cut, cs_fn=_bsm(-1, 650, 700))
  _same_request(out, base)
  hold, rise = _hold_rise()
  n = 700 + hold + rise + 1
  assert not out["wh"][650:700 + hold].any() and np.array_equal(np.delete(out["wh"], range(650, n)), np.delete(base["wh"], range(650, n)))
  assert np.all(out["wh"][650:n] >= 0.0) and np.all(out["wh"][650:n] <= base["wh"][650:n])
  assert np.all(base["wh"][650:700] > 0.3) and out["wh"][n - 1] > 0.3


def _s_bend(sg, b0=640, b1=780):
  """the plan 0.95 m to one side of an S of three bends: the share keeps its direction, outward of the first and the last
  bend, inward of the middle one (Phase 186: 0 there, and the same side waits LANE_AVOID_WITHHELD_WAIT_S after it)"""
  return lambda k: dict(k=sg * (-2.5e-3 if b0 <= k < b1 else 2.5e-3), py=sg * 0.95 if k >= 500 else 0.0)


def _flicker(sg, k0, k1, on, period):
  name = "leftBlindspot" if sg > 0 else "rightBlindspot"                  # the outer side of the first bend
  return lambda k: {name: k0 <= k < k1 and (k - k0) % period < on}


def _side_hold(on, off, cs_fn, toward=True):
  """gate on against gate off under the flags of cs_fn: nothing toward a side flagged within HOLD_S (wheel degrees + =
  left), a part toward a side that has been free for HOLD_S + RISE_S is the gate-off part to the bit. toward: the
  gate-off run does publish 0.05 deg or more toward a side inside its hold (the case is not empty)."""
  hold, rise = _hold_rise()
  n = len(on["wh"]); ar = np.arange(n); hit = 0
  for sgn, name in ((1, "leftBlindspot"), (-1, "rightBlindspot")):
    flag = np.array([bool(cs_fn(k).get(name)) for k in range(n)])
    since = ar - np.maximum.accumulate(np.where(flag, ar, -10 ** 6))      # frames since the side's last flag frame
    for col in ("part", "inner", "wh"):
      assert not (on[col][since <= hold] * sgn > 0.0).any(), col
    for col in ("part", "inner"):
      free = (since > hold + rise) & (off[col] * sgn > 0.0)
      assert np.array_equal(on[col][free], off[col][free]), col
    hit += int(((off["wh"] * sgn >= 0.05) & (since > 0) & (since <= hold)).sum())
  assert hit > 10 or not toward
  return hit


@pytest.mark.parametrize("sg", [1, -1])
def test_a_blind_spot_never_adds_to_the_withheld_share(sw, sg):
  # a blind spot on the share's side while it points to the inside of the middle bend (0 there with and without the gate) must
  # not let Phase 186's wait run out: after the bend has changed side the share is never larger than without the gate
  sw.LANE_INNER_SHARE = False
  hold, _ = _hold_rise()
  for b0, b1 in ((660, 770), (660, 720), (700, 790), (600, 650), (790, 800)):
    sw.LANE_AVOID_WITHHELD_BSM = True
    out = _chain(1000, _s_bend(sg), cs_fn=_bsm(-sg, b0, b1))
    sw.LANE_AVOID_WITHHELD_BSM = False
    base = _chain(1000, _s_bend(sg), cs_fn=_bsm(-sg, b0, b1))
    _same_request(out, base)
    assert not base["wh"][650:780].any() and np.abs(base["wh"][850:900]).min() > 0.25  # cut in the middle bend, back in the last
    assert np.all(out["wh"] * base["wh"] >= 0.0) and np.all(np.abs(out["wh"]) <= np.abs(base["wh"]))
    assert not out["wh"][b0:b1 + hold].any() and _p186(out) == _p186(base)


@pytest.mark.parametrize("b0", [690, 600])
@pytest.mark.parametrize("sg", [1, -1])
def test_the_blind_spot_gate_only_takes_off(sw, sg, b0):
  # an S: the share is on, the bend changes side for 1 s (the share points to its inside: Phase 186 cuts it and keeps that
  # side off until WAIT_S after the last such frame), a vehicle on the share's side over the change. Phase 186's weight
  # and wait run as without the vehicle, so no frame carries more than with the gate off
  sw.LANE_INNER_SHARE = False
  bend = lambda k: dict(k=sg * (-2.5e-3 if 700 <= k < 800 else 2.5e-3), py=sg * 0.95 if 500 <= k < 950 else 0.0)  # noqa: E731
  on = _chain(1000, bend, cs_fn=_bsm(-sg, b0, 790))
  sw.LANE_AVOID_WITHHELD_BSM = False
  off = _chain(1000, bend, cs_fn=_bsm(-sg, b0, 790))
  _same_request(on, off)
  hold, rise = _hold_rise()
  wait = int(round(cd.LANE_AVOID_WITHHELD_WAIT_S / cd.DT_CTRL))
  assert np.all(off["wh"][600:700] * sg > 0.3) and not off["wh"][700:799 + wait].any() and np.all(off["wh"][870:940] * sg > 0.2)
  assert np.all(np.abs(on["wh"]) <= np.abs(off["wh"])) and np.all(on["wh"] * off["wh"] >= 0.0)
  assert not on["wh"][b0:790 + hold].any() and np.array_equal(on["wh"][790 + hold + rise:], off["wh"][790 + hold + rise:])
  assert _p186(on) == _p186(off)


@pytest.mark.parametrize("sg", [1, -1])
def test_the_withheld_part_is_never_larger_and_never_of_the_other_sign(sw, sg):
  # the property of the weight (0..1 behind Phase 186's gate), with the inner share running beside it: S-bends, flags that
  # flicker on either side and on both, a bend without one
  roads = (_s_bend(sg), _s_bend(sg, 700, 760), _both(sg, 500, 1000), _dodge(sg * 2.5e-3, sg, 500, 1000))
  flags = (_flicker(sg, 560, 950, 30, 80), _flicker(-sg, 560, 950, 30, 80), _flicker(sg, 600, 900, 3, 7), _flicker(sg, 620, 800, 60, 200),
           lambda k: dict(leftBlindspot=(k // 40) % 3 == 0 and 560 <= k < 900, rightBlindspot=(k // 55) % 2 == 0 and 560 <= k < 900))
  larger = 0
  for road in roads:
    for cs_fn in flags:
      sw.LANE_AVOID_WITHHELD_BSM = True
      on = _chain(1000, road, cs_fn=cs_fn, width=3.4)
      sw.LANE_AVOID_WITHHELD_BSM = False
      off = _chain(1000, road, cs_fn=cs_fn, width=3.4)
      _same_request(on, off)
      assert np.all(on["part"] * off["part"] >= 0.0) and np.all(np.abs(on["part"]) <= np.abs(off["part"]))
      assert np.all(on["inner"] * off["inner"] >= 0.0) and np.all(np.abs(on["inner"]) <= np.abs(off["inner"]))   # the inner part as well
      same = off["part"] * off["inner"] >= 0.0                            # (both parts one way: the sum as well)
      assert np.all(np.abs(on["wh"][same]) <= np.abs(off["wh"][same])) and np.all(on["wh"][same] * off["wh"][same] >= 0.0)
      assert _p186(on) == _p186(off)                                      # every state of Phases 183 / 186 / 189: as without the gate
      larger += int((np.abs(off["part"]) > np.abs(on["part"])).sum())
      _side_hold(on, off, cs_fn, toward=False)                            # the hold is the side's, whatever the parts did meanwhile
      for name, sign in (("leftBlindspot", 1), ("rightBlindspot", -1)):   # nothing toward an occupied side (wheel deg + = left)
        occ = np.array([bool(cs_fn(k).get(name)) for k in range(1000)])
        assert not (on["part"][occ] * sign > 0.0).any() and not (on["inner"][occ] * sign > 0.0).any()
  assert larger > 1000                                                    # (the gate did act)


def _s2(sg, turn=750):
  """an S of two bends with the plan 0.8 m to the inside of each: both parts point outward of the bend the car is in"""
  kk = lambda k: sg * (2e-3 if k < turn else -2e-3)  # noqa: E731
  return lambda k: dict(k=kk(k), py=math.copysign(0.8, kk(k)) if k >= 500 else 0.0)


def _pair(sw, n, road, cs_fn, **kw):
  """the same drive with the gate on and off: the request and every state of Phases 183 / 186 / 189 equal"""
  sw.LANE_AVOID_WITHHELD_BSM = True
  on = _chain(n, road, cs_fn=cs_fn, **kw)
  sw.LANE_AVOID_WITHHELD_BSM = False
  off = _chain(n, road, cs_fn=cs_fn, **kw)
  sw.LANE_AVOID_WITHHELD_BSM = True
  _same_request(on, off)
  assert _p186(on) == _p186(off)
  for col in ("part", "inner"):
    assert np.all(np.abs(on[col]) <= np.abs(off[col])) and np.all(on[col] * off[col] >= 0.0), col
  return on, off


@pytest.mark.parametrize("sg", [1, -1])
def test_a_part_that_turns_to_the_free_side_is_published_whole(sw, sg):
  # ONE vehicle, in the blind spot on the outside of the first bend, all the way: in the second bend both parts point
  # away from it and are those of the build without the gate (the hold is the side's, not the part's)
  flag = _bsm(-sg, 600, 1100)
  on, off = _pair(sw, 1100, _s2(sg), flag, width=3.4)
  for col in ("part", "inner"):
    toward = off[col] * sg > 0.0                                          # wheel deg + = left: outward of the first bend
    assert np.array_equal(on[col][:600], off[col][:600]) and not on[col][600:][toward[600:]].any()
    assert np.array_equal(on[col][~toward], off[col][~toward])            # away from the vehicle: whole, to the bit
  assert (off["inner"][750:] * sg < -0.3).sum() > 100 and (off["wh"][600:750] * sg > 0.3).sum() > 100   # (both happen)
  assert np.array_equal(on["wh"][750:][off["wh"][750:] * sg < 0.0], off["wh"][750:][off["wh"][750:] * sg < 0.0])
  _side_hold(on, off, flag, toward=False)


@pytest.mark.parametrize("sg", [1, -1])
@pytest.mark.parametrize("case", ["straight", "blinker", "lateral off", "pointing away"])
def test_a_flag_seen_while_the_part_was_not_there_holds_as_well(sw, sg, case):
  # the flag while the share is 0 (a straight before the bend, a blinker, lateral off) or points to the other side; then
  # the share turns toward that side inside HOLD_S: nothing until the hold is over
  kw, road = {}, _dodge(sg * 2.5e-3, sg, 500, 1000)
  if case == "straight":
    road = lambda k: dict(k=sg * 2.5e-3 if k >= 600 else 0.0, py=sg * 0.95 if k >= 600 else 0.0)  # noqa: E731
    flag = _bsm(-sg, 520, 640)
  elif case == "blinker":
    flag = lambda k: dict(_bsm(-sg, 650, 670)(k), leftBlinker=640 <= k < 680)  # noqa: E731
  elif case == "lateral off":                                             # (the inner share is back soonest after it)
    road, flag, kw = _both(sg, 500, 1000), _bsm(-sg, 665, 680), dict(lat=lambda k: not 640 <= k < 680, width=3.4)
  else:
    road, flag, kw = _s2(sg), _bsm(sg, 700, 745), dict(width=3.4)         # on the side the parts turn to at 750
  on, off = _pair(sw, 1000, road, flag, **kw)
  _side_hold(on, off, flag)
  last = max(k for k in range(1000) if any(v for a, v in flag(k).items() if "Blindspot" in a))
  hold, rise = _hold_rise()
  assert np.array_equal(on["wh"][last + hold + rise + 1:], off["wh"][last + hold + rise + 1:]) and np.abs(off["wh"][-50:]).max() > 0.05


@pytest.mark.parametrize("sg", [1, -1])
@pytest.mark.parametrize("gap", [2, 12])
def test_a_flag_that_ends_just_before_the_share_starts(sw, sg, gap):
  sw.LANE_INNER_SHARE = False
  road = _dodge(sg * 2.5e-3, sg)
  k1 = int(np.flatnonzero(_chain(700, road)["wh"])[0])                    # the first frame with a withheld share
  flag = _bsm(-sg, k1 - 60, k1 - gap)
  on, off = _pair(sw, 1000, road, flag)
  hold, rise = _hold_rise()
  assert _side_hold(on, off, flag) > 30 and not on["wh"][:k1 - gap + hold].any()
  assert np.array_equal(on["wh"][k1 - gap + hold + rise:], off["wh"][k1 - gap + hold + rise:])


def test_no_rise_time_is_back_at_once_after_the_hold(sw):
  sw.LANE_INNER_SHARE = False
  cut = _dodge(2.5e-3, 1)
  base = _chain(900, cut)
  sw.LANE_AVOID_WITHHELD_BSM_RISE_S = 0.0                                 # (no division by it)
  out = _chain(900, cut, cs_fn=_bsm(-1, 650, 700))
  assert tuple(_hold_rise()) == (100, 0) and np.all(base["wh"][650:800] > 0.3)
  assert not out["wh"][650:800].any() and np.array_equal(np.delete(out["wh"], range(650, 800)), np.delete(base["wh"], range(650, 800)))
  sw.LANE_AVOID_WITHHELD_BSM_HOLD_S = 0.0                                 # and no hold either: the flag frames alone
  out = _chain(900, cut, cs_fn=_bsm(-1, 650, 700))
  assert not out["wh"][650:700].any() and np.array_equal(np.delete(out["wh"], range(650, 700)), np.delete(base["wh"], range(650, 700)))


@pytest.mark.usefixtures("_before_phase201")
@pytest.mark.parametrize("sg", [1, -1])
def test_a_flickering_flag_does_not_pump_the_share(sw, sg):
  sw.LANE_INNER_SHARE = False
  cut = _dodge(sg * 2.5e-3, sg)
  out = _chain(1000, cut, cs_fn=_flicker(sg, 650, 850, 30, 80), car=Sim())   # 0.3 s on, 0.5 s off
  hold, _ = _hold_rise()
  assert not out["wh"][650:840 + min(hold, 50)].any()                     # (the last flag frame: 839)
  q = np.array([x[2] for x in out["bus"]])[640:900] * sg
  assert q[0] >= 2 and np.all(np.diff(q) <= 0) and not q[30:].any()       # the share on the bus leaves once and stays off


def test_the_inner_share_reads_the_request_as_without_the_gate(sw, monkeypatch):
  # (the cautious side: its limit still counts the withheld share, so every state of Phase 189 is that of the build without the gate)
  seen, real = [], cd.Controls._lane_inner_share
  monkeypatch.setattr(cd.Controls, "_lane_inner_share", lambda s, mf, CS, k_req, ok: (seen.append(k_req), real(s, mf, CS, k_req, ok))[1])
  res = {}
  for gate in (True, False):
    sw.LANE_AVOID_WITHHELD_BSM = gate
    seen.clear()
    res[gate] = (list(seen) if _chain(800, _both(1), cs_fn=_bsm(-1, 650, 700), width=3.4) is None else list(seen))
  assert res[True] == res[False] and len(res[True]) == 800


@pytest.mark.parametrize("sg", [1, -1])
def test_the_sum_is_zero_toward_an_occupied_blind_spot(sw, sg):
  # both parts: the inner share's own condition only moves its target to 0, behind LANE_INNER_TAU_S - published, it leaves
  # at once as the withheld part does, and both stay off for HOLD_S after the flag
  road = _both(sg, 500, 1100)
  base, out = _chain(1100, road, width=3.4), _chain(1100, road, cs_fn=_bsm(-sg, 650, 800), width=3.4)
  _same_request(out, base)
  hold, rise = _hold_rise()
  assert np.abs(base["part"][650:800]).min() > 0.3 and np.abs(base["inner"][650:800]).min() > 0.3
  assert not out["wh"][650:800 + hold].any() and not out["part"][650:800 + hold].any() and not out["inner"][650:800 + hold].any()
  assert np.all(out["why"][651:800] & cd.LIS_BSM) and not (out["why"][:650] & cd.LIS_BSM).any()   # its own condition
  assert not (out["why"][800 + hold + rise + 1:] & cd.LIS_BSM).any() and not (base["why"] & cd.LIS_BSM).any()
  back = out["wh"][800:1100]                                              # and back from 0 without a jump
  assert np.all(back * sg >= 0.0) and np.all(np.abs(out["part"]) <= np.abs(base["part"]))
  assert np.abs(np.diff(back)).max() < 1.5 / rise * np.abs(base["wh"][800:1100]).max() and abs(back[-1]) > 0.5
  ins = _chain(1100, road, cs_fn=_bsm(sg, 650, 800), width=3.4)           # the inner blind spot: not the side it points to
  _same_request(ins, base)
  assert np.array_equal(ins["wh"], base["wh"])
  sw.LANE_AVOID_WITHHELD_BSM = False                                      # the kill: the inner share's own 0.2 s alone
  kill = _chain(1100, road, cs_fn=_bsm(-sg, 650, 800), width=3.4)
  _same_request(kill, base)
  assert np.array_equal(kill["part"], base["part"]) and np.abs(kill["inner"][650:670]).min() > 0.1 and not kill["inner"][760:800].any()
  # against it the gate only takes off, and after HOLD_S + RISE_S both parts are its own to the bit (every state is)
  assert np.all(np.abs(out["inner"]) <= np.abs(kill["inner"])) and np.all(np.abs(out["wh"]) <= np.abs(kill["wh"]))
  assert np.array_equal(out["wh"][800 + hold + rise:], kill["wh"][800 + hold + rise:]) and _p186(out) == _p186(kill)
  assert np.abs(kill["wh"][800:800 + hold]).max() > 0.5                   # (where it was back at once)
  w = slice(800, 800 + hold + rise - 1)                                   # the side's weight on a published part: the bit
  assert np.all(out["why"][w][kill["inner"][w] != 0.0] & cd.LIS_BSM) and (kill["inner"][w] != 0.0).sum() > 50


def test_the_inner_share_without_the_curve_gate(sw):
  sw.LANE_AVOID_WITHHELD_CURVE = False
  base, out = _chain(1000, _both(1), width=3.4), _chain(1000, _both(1), cs_fn=_bsm(-1, 650, 700), width=3.4)
  _same_request(out, base)
  assert np.abs(base["inner"][650:700]).min() > 0.3 and not out["wh"][650:700 + next(_hold_rise())].any()


@pytest.mark.parametrize("sg", [1, -1])
def test_with_a_vehicle_on_both_sides_the_share_is_off_as_well(sw, sg):
  # only the side a part points to counts: between two vehicles the bus follows the model plan, as the build without the share
  two = lambda k: dict(leftBlindspot=650 <= k < 750, rightBlindspot=650 <= k < 750)  # noqa: E731
  out, one = _chain(1000, _both(sg), cs_fn=two, width=3.4), _chain(1000, _both(sg), cs_fn=_bsm(-sg, 650, 750), width=3.4)
  assert not out["wh"][650:750 + next(_hold_rise())].any()
  assert out["raw"] == one["raw"] and np.array_equal(out["wh"], one["wh"])   # (as with the outer one alone)
  sw.LANE_AVOID_WITHHELD = False                                          # the build without the share: the same CarControl
  assert _chain(1000, _both(sg), cs_fn=two, width=3.4)["raw"] == out["raw"]
  sw.LANE_AVOID_WITHHELD, sw.LANE_AVOID_WITHHELD_BSM = True, False
  kill = _chain(1000, _both(sg), cs_fn=two, width=3.4)
  _same_request(out, kill)
  assert np.abs(kill["part"][650:750]).min() > 0.3                        # (without the gate it stayed)


def _nf(sg):
  """_both with a non-finite model action from frame 1000 to 1249: the share is held 0.2 s and bled off, not computed"""
  return lambda k: dict(_both(sg, 500, 1400)(k), fault="nan" if 1000 <= k < 1250 else None)


@pytest.mark.parametrize("sg", [1, -1])
def test_no_held_share_toward_an_occupied_blind_spot(sw, sg):
  ref, out = _chain(1400, _nf(sg), width=3.4), _chain(1400, _nf(sg), width=3.4, cs_fn=_bsm(-sg, 1010, 1260))
  _same_request(out, ref)
  hold, rise = _hold_rise()
  assert np.all(ref["wh"][1000:1020] * sg > 0.3)                          # held for 0.2 s
  assert np.array_equal(out["wh"][:1010], ref["wh"][:1010]) and not out["wh"][1010:1260 + hold].any()
  assert not out["part"][1010:1260 + hold].any() and not out["inner"][1010:1260 + hold].any()
  assert abs(out["wh"][-1]) > 0.3                                         # (and back afterwards)
  ins = _chain(1400, _nf(sg), width=3.4, cs_fn=_bsm(sg, 1010, 1260))      # the other side: as without one
  _same_request(ins, ref)
  assert np.array_equal(ins["wh"][:1250], ref["wh"][:1250])
  sw.LANE_AVOID_WITHHELD_BSM = False                                      # the kill
  kill = _chain(1400, _nf(sg), width=3.4, cs_fn=_bsm(-sg, 1010, 1260))
  _same_request(kill, ref)
  assert np.array_equal(kill["wh"][:1250], ref["wh"][:1250])


def test_a_flag_during_the_held_share_takes_it_off(sw):
  # the flag on one frame of the non-finite period: the held share is 0 from there (the ramp scales what is left); the
  # hold is the side's, long over when the model is back at 1250
  ref = _chain(1400, _nf(1), width=3.4)
  out = _chain(1400, _nf(1), width=3.4, cs_fn=_bsm(-1, 1010, 1011))
  _same_request(out, ref)
  assert np.array_equal(out["wh"][:1010], ref["wh"][:1010]) and np.abs(ref["wh"][1010:1020]).min() > 0.3
  assert not out["wh"][1010:1250].any() and np.array_equal(out["wh"][1250:], ref["wh"][1250:]) and abs(out["wh"][-1]) > 0.3
  hold, rise = _hold_rise()
  late = _chain(1400, _nf(1), width=3.4, cs_fn=_bsm(-1, 1200, 1240))      # late in it: the hold runs on after the model is back
  assert not late["wh"][1200:1240 + hold].any() and np.array_equal(late["wh"][1240 + hold + rise:], ref["wh"][1240 + hold + rise:])
  assert np.abs(ref["wh"][1300:1240 + hold]).max() > 0.05


def test_reasons_without_a_model(sw):
  r = _chain(1260, _nf(1), width=3.4)
  assert not r["why"][999] & cd.LIS_UNUSABLE and np.all(r["why"][1000:1250] == cd.LIS_UNUSABLE)
  assert not r["why"][1255] & cd.LIS_UNUSABLE                             # the feed is back: this frame's reasons again
  assert np.abs(r["part"][1000:1020]).min() > 0.05 and np.abs(r["inner"][1000:1020]).min() > 0.3   # the parts follow the ramp
  assert np.array_equal(r["part"][1000:1020], np.full(20, r["part"][999]))
  assert np.abs(r["part"][1100:1250]).max() < 1e-6 and np.abs(r["inner"][1100:1250]).max() < 1e-6
  assert r["part"][1000:1250] + r["inner"][1000:1250] == pytest.approx(r["wh"][1000:1250], abs=1e-12)
  sw.LANE_INNER_SHARE = False
  assert not _chain(1260, _nf(1), width=3.4)["why"].any()


def test_lateral_off_clears_the_parts_and_not_the_hold(sw):
  flag = _bsm(-1, 690, 700)
  lat = lambda k: not 700 <= k < 710  # noqa: E731
  off = _chain(705, _both(1), cs_fn=flag, width=3.4, lat=lambda k: k < 700)
  assert not off["part"][700:].any() and not off["inner"][700:].any() and not off["why"][700:].any() and off["why"][699] != 0
  hold, rise = _hold_rise()
  ref = _chain(900, _both(1), width=3.4, lat=lat)
  assert np.abs(ref["part"][650:690]).min() > 0.3 and not ref["wh"][700:710].any() and np.abs(ref["wh"][800:]).min() > 0.3
  out = _chain(900, _both(1), cs_fn=flag, width=3.4, lat=lat)             # the side's hold runs on through lateral off
  assert not out["wh"][690:700 + hold].any() and np.array_equal(out["wh"][700 + hold + rise:], ref["wh"][700 + hold + rise:])
  during = _chain(900, _both(1), cs_fn=_bsm(-1, 702, 708), width=3.4, lat=lat)   # a flag only while lateral is off counts as well
  assert not during["wh"][700:708 + hold].any() and np.array_equal(during["wh"][708 + hold + rise:], ref["wh"][708 + hold + rise:])
  assert np.array_equal(during["wh"][:700], ref["wh"][:700])


@pytest.mark.usefixtures("_before_phase201")
@pytest.mark.parametrize("sg", [1, -1])
def test_on_the_car_the_share_leaves_and_returns_without_a_jump(sw, sg):
  sw.LANE_INNER_SHARE = False
  cut = _dodge(sg * 2.5e-3, sg)
  a, b = Sim(), Sim()
  base, out = _chain(1000, cut, car=a), _chain(1000, cut, cs_fn=_bsm(-sg, 650, 700), car=b)
  hold, rise = _hold_rise()
  qa, qb = np.array([x[2] for x in base["bus"]]), np.array([x[2] for x in out["bus"]])
  assert np.array_equal(qa[:650], qb[:650]) and qa[650] * sg >= 2          # (the wheel of this rig stays on the road's curve: AHEAD)
  assert np.abs(np.diff(qb)).max() <= 1                                   # 0.1 deg per frame at most, off and on
  assert not qb[650 + 3 * abs(int(qb[649])) + 5:700 + hold].any()         # off the bus at the slow rate (one step in three frames)
  assert np.all(qb[650:900] * sg >= 0) and np.all(np.abs(qb[650:900]) <= np.abs(qa[650:900]))
  assert qb[700 + hold + rise:880].any() and np.array_equal(qb[860:880], qa[860:880])   # back after HOLD_S + RISE_S
  bus_a, bus_b = np.array([x[0] for x in base["bus"]]), np.array([x[0] for x in out["bus"]])
  assert np.abs(np.diff(bus_b)).max() <= np.abs(np.diff(bus_a)).max() + 1e-9


# ---- the gate off, and the gate on without a blind-spot flag: the build before -----------------------------------------

# CarControl bytes, the published share, steerFlags, the share's states and every other plain state of the drives below,
# written by the controlsd.py of 4f251b0c68 (the same file as 1fe0e2b6c4's; it has no such switch)
BASE_DIGEST = {"gate off": "6bddb997d328adfbcb6fdbac", "no flag": "469fe04c0e9a6bfabbc63859"}
RUNS_BSM = ((1000, _both(1), dict(cs_fn=_bsm(-1, 650, 800), width=3.4)), (1000, _both(-1), dict(cs_fn=_bsm(1, 650, 800), width=3.4)),
            (1000, _both(1), dict(cs_fn=lambda k: dict(leftBlindspot=650 <= k < 750, rightBlindspot=650 <= k < 750), width=3.4)),
            (1000, _s_bend(1), dict(cs_fn=_bsm(-1, 660, 770))), (1000, _dodge(-2.5e-3, -1), dict(cs_fn=_flicker(-1, 650, 850, 30, 80))),
            (1300, _nf(1), dict(cs_fn=_bsm(-1, 1010, 1260), width=3.4)))
RUNS_PROB = ((900, _bad_line(1, "pl", NAN), {}), (900, _bad_line(1, "pr", NAN), {}), (900, _bad_line(-1, "pr", 1.5), {}),
             (900, _bad_line(-1, "pl", INF), {}),
             (1000, lambda k: dict(k=2e-3, **(dict(fault="nan", pl=NAN, pr=NAN, ystd=NAN) if k >= 500 else {})), {}),
             (1000, lambda k: dict(k=8e-4 if k < 400 else -8e-4, **(dict(pr=NAN) if k >= 300 else {})), {}))
RUNS_NO_FLAG = tuple((n, st, {a: v for a, v in kw.items() if a != "cs_fn"}) for n, st, kw in RUNS_BSM) + RUNS_PROB


def _digest(runs):
  h = hashlib.sha256()
  for n, st, kw in runs:
    r = _chain(n, st, **kw)
    h.update(b"".join(r["raw"])); h.update(r["wh"].tobytes()); h.update(r["sf"].tobytes())
    h.update(repr(r["lcw"]).encode()); h.update(repr(r["states"]).encode())
  return h.hexdigest()[:24]


def test_kill_is_the_build_before(sw, before_phase223, before_phase323):
  assert _digest(RUNS_NO_FLAG) == BASE_DIGEST["no flag"]                  # the gate on, no blind-spot flag ever set
  shipped = _digest(RUNS_BSM + RUNS_PROB)
  sw.LANE_AVOID_WITHHELD_BSM = False                                      # the gate off: every drive, with and without a flag
  assert _digest(RUNS_BSM + RUNS_PROB) == BASE_DIGEST["gate off"] != shipped


# ---- (2) telemetry -----------------------------------------------------------------------------------------------------

@pytest.mark.parametrize("sg", [1, -1])
def test_the_parts_add_up_to_the_published_share(sw, sg):
  cut = _both(sg)
  for cs_fn in (None, _bsm(-sg, 650, 700), lambda k: dict(leftBlinker=700 <= k < 720)):
    r = _chain(1000, cut, cs_fn=cs_fn, width=3.4)
    assert np.array_equal(r["part"] + r["inner"], r["wh"])
    assert np.abs(r["part"]).max() > 0.3 and np.abs(r["inner"]).max() > 0.05
    assert np.all(r["part"] * sg >= 0.0) and np.all(r["inner"] * sg >= 0.0)
  sw.LANE_INNER_SHARE = False
  off = _chain(1000, cut, width=3.4)
  assert np.array_equal(off["part"], off["wh"]) and not off["inner"].any() and not off["why"].any()
  sw.LANE_AVOID_WITHHELD = False
  none = _chain(600, cut)
  assert not none["wh"].any() and not none["part"].any() and not none["inner"].any()


@pytest.fixture
def _before_phase210():
  """the test that asks for this fixture pins the inner margin share's lane-line weight at probabilities of 0.5 to 0.8
  (0 at 0.5, the LIS_PROB reason below 0.8): the build before Phase 210 (LANE_WEAK_SHARE: the weight is LANE_WEAK_PROB,
  full from 0.5). Held off for that test only, every other test of the file runs as shipped; the weight as shipped is
  pinned in test_phase210.py"""
  saved = cd.LANE_WEAK_SHARE
  cd.LANE_WEAK_SHARE = False
  yield
  cd.LANE_WEAK_SHARE = saved


@pytest.mark.usefixtures("_before_phase210")
def test_reasons_of_the_inner_share():
  why = lambda mf, **k: _inner(mf, **k)[1]._lc_wh_why  # noqa: E731
  # (the car 15 cm inside of the centre: full weight)
  fr = lambda inside=0.3, k=3e-3, **kw: _frame(k, inside, **{"off": -0.15 if k > 0 else 0.15, **kw})  # noqa: E731
  assert why(fr()) == 0 and _inner(fr())[0][-1] < 0.0                     # a share at full weight: no reason
  assert why(fr(), usable=False) == cd.LIS_UNUSABLE
  assert why(fr(k=3e-4)) == cd.LIS_NO_CURVE
  assert why(fr(), leftBlindspot=True) == cd.LIS_BSM and why(fr(), rightBlindspot=True) == 0
  assert why(fr(k=-3e-3), rightBlindspot=True) == cd.LIS_BSM and why(fr(k=-3e-3), leftBlindspot=True) == 0
  assert why(fr(v=9.0), v=9.0) & cd.LIS_SPEED and why(fr(v=8.0), v=8.0) == cd.LIS_SPEED
  assert why(fr(v=22.0), v=22.0) & cd.LIS_SPEED
  assert why(fr(prob=0.5)) & cd.LIS_PROB and why(fr(prob=0.0)) == cd.LIS_PROB
  assert why(fr(width=2.15)) == cd.LIS_WIDTH and why(fr(grow=0.6)) == cd.LIS_WIDTH
  assert why(fr(0.46 + 0.11)) == cd.LIS_LEAVES
  assert why(fr(xscale=0.3)) == cd.LIS_UNUSABLE                           # lines and plan end before 3 s
  assert why(fr(off=0.0)) == cd.LIS_OUT and why(fr(off=0.2)) == cd.LIS_OUT   # in the centre: less; 20 cm outside: none
  assert _inner(fr(off=0.2))[0][-1] == 0.0 and abs(_inner(fr(off=0.0))[0][-1]) < abs(_inner(fr())[0][-1])
  assert why(fr(-0.2)) == cd.LIS_ENOUGH
  assert why(fr(0.45), k_req=1e-5) == cd.LIS_REQ | cd.LIS_HYST            # more than the request turns to the inside (the rest: below the backlash)
  assert why(fr(), k_req=-1e-3) & cd.LIS_REQ                              # a request to the outside: nothing to take off
  assert why(fr(0.85, width=3.4), n=2) == cd.LIS_CAP | cd.LIS_HYST        # 59 cm short: more than LANE_CENTER_ACC
  assert why(fr(0.5, width=3.4), n=2) == cd.LIS_HYST and why(fr(0.5, width=3.4)) == 0   # starting: inside the backlash, then none
  y, s = _inner(fr(0.02))                                                 # a shortfall that never leaves the backlash: 0, and said so
  assert not y.any() and s._lc_whn_y != 0.0 and s._lc_wh_why == cd.LIS_HYST


def test_the_weight_bit_and_the_reasons_through_state_control(sw):
  r = _chain(1000, _both(1), width=3.4, cs_fn=lambda k: dict(leftBlinker=700 <= k < 720))
  assert np.all(r["why"][700:720] & cd.LIS_UNUSABLE) and not r["inner"][700:720].any()
  on = np.flatnonzero(np.abs(r["inner"]) > 0.05)
  assert len(on) and not (r["why"][on] & (cd.LIS_UNUSABLE | cd.LIS_NO_CURVE | cd.LIS_BSM)).any()
  # Phase 186's weight on the inner part: the bit while it climbs (first published, and from 0 again after the blinker), none at 1
  first, again = np.flatnonzero(r["inner"][:700] != 0.0)[0], 720 + np.flatnonzero(r["inner"][720:] != 0.0)[0]
  assert r["why"][first] & cd.LIS_WEIGHT and r["why"][again] & cd.LIS_WEIGHT
  assert not (r["why"][680:700] & cd.LIS_WEIGHT).any() and np.abs(r["inner"][680:700]).min() > 0.05
  straight = _chain(300, lambda k: dict(k=0.0))
  assert np.all(straight["why"][50:] == cd.LIS_NO_CURVE) and not straight["wh"].any()


def test_the_weight_bit_is_set_while_the_weight_climbs_only(sw):
  r = _chain(1000, _both(1), width=3.4)
  on = np.flatnonzero(r["inner"] != 0.0)
  assert (r["why"][on[:20]] & cd.LIS_WEIGHT).all()                        # Phase 186's weight comes up from 0 (0.1 s)
  assert np.abs(r["inner"][on[0] + 100:900]).min() > 0.3 and not (r["why"][on[0] + 100:900] & cd.LIS_WEIGHT).any()


@pytest.mark.parametrize("sg", [1, -1])
def test_the_parts_follow_the_sum_through_its_resets(sw, sg):
  r = _chain(900, _both(sg), width=3.4, lat=lambda k: not 700 <= k < 720)   # lateral off: the sum, its parts and the reasons
  assert np.abs(r["part"][690:700]).min() > 0.3 and np.abs(r["inner"][690:700]).min() > 0.3 and r["why"][699]
  assert not (r["wh"][700:720].any() or r["part"][700:720].any() or r["inner"][700:720].any() or r["why"][700:720].any())
  nf = _chain(900, lambda k: dict(_both(sg)(k), fault="nan" if 700 <= k < 760 else None), width=3.4)   # a model that is not a number:
  assert abs(nf["wh"][759]) < 0.02 * abs(nf["wh"][699])                   # the held command's ramp, the parts on it
  assert nf["part"] + nf["inner"] == pytest.approx(nf["wh"], abs=1e-9)
  assert np.all(nf["part"] * sg >= 0.0) and np.all(nf["inner"] * sg >= 0.0)


def test_schema_and_conversion():
  from openpilot.cereal import custom
  from openpilot.selfdrive.car.helpers import convert_carControlSP
  from opendbc.car import structs
  src = open(os.path.join(ROOT, "openpilot", "cereal", "custom.capnp")).read()
  for line in ("laneShareWithheldDeg @15 :Float32;", "laneShareInnerDeg @16 :Float32;", "laneShareInnerFlags @17 :UInt16;",
               "laneShareBusDeg @24 :Float32;", "preturnOffBusDeg @25 :Float32;", "laneShareBusFlags @26 :UInt8;"):
    assert line in src
  top = cd.LIS_HYST | 0x7FF                                               # (bit 12 fits the UInt16)
  m = custom.CarControlSP.new_message(laneAvoidWithheldDeg=1.25, laneShareWithheldDeg=1.0, laneShareInnerDeg=0.25, laneShareInnerFlags=top)
  d = convert_carControlSP(m.as_reader())
  assert (d.laneAvoidWithheldDeg, d.laneShareWithheldDeg, d.laneShareInnerDeg, d.laneShareInnerFlags) == (1.25, 1.0, 0.25, top)
  d = convert_carControlSP(custom.CarControlSP.new_message().as_reader())
  assert (d.laneShareWithheldDeg, d.laneShareInnerDeg, d.laneShareInnerFlags) == (0.0, 0.0, 0)
  assert structs.CarControlSP().laneShareInnerFlags == 0
  sp = custom.CarStateSP.new_message(laneShareBusDeg=-0.7, preturnOffBusDeg=0.3, laneShareBusFlags=0x7F)
  assert (round(sp.laneShareBusDeg, 6), round(sp.preturnOffBusDeg, 6), sp.laneShareBusFlags) == (-0.7, 0.3, 0x7F)
  # a message of the build before (the fields at their defaults are not on the wire in packed form; unpacked: one word each)
  old_cc, old_sp = custom.CarControlSP.new_message(laneAvoidWithheldDeg=1.25), custom.CarStateSP.new_message(mdpsZeroBusDeg=0.5)
  n_cc, n_sp = len(old_cc.to_bytes()), len(old_sp.to_bytes())
  assert len(m.to_bytes()) == n_cc and len(sp.to_bytes()) == n_sp         # (unpacked: the size is the schema's, whatever the values)
  for new, n in ((custom.CarControlSP.new_message(laneAvoidWithheldDeg=1.25), n_cc), (custom.CarStateSP.new_message(mdpsZeroBusDeg=0.5), n_sp)):
    assert len(new.to_bytes_packed()) < n


def test_controlsd_ext_and_card_mirror_the_fields():
  ext = open(os.path.join(ROOT, "openpilot", "sunnypilot", "selfdrive", "controls", "controlsd_ext.py")).read()
  for line in ("('laneShareWithheldDeg', '_lc_wh_part'), ('laneShareInnerDeg', '_lc_wh_inner')",
               "CC_SP.laneShareInnerFlags = int(getattr(self, '_lc_wh_why', 0) or 0) & 0xFFFF"):
    assert line in ext
  card = open(os.path.join(ROOT, "openpilot", "selfdrive", "car", "card.py")).read()
  for line in ("CS_SP.laneShareBusDeg = int(getattr(self.CI.CC, 'la_q', 0) or 0) / 10.0",
               "CS_SP.preturnOffBusDeg = int(getattr(self.CI.CC, 'pto_c', 0) or 0) / 10.0",
               "CS_SP.laneShareBusFlags = int(getattr(self.CI.CC, 'la_why', 0) or 0) & 0xFF"):
    assert line in card
  ch = _load("replay_chain_p198b", "replay_chain.py")
  s = types.SimpleNamespace(_lc_wh_part=7.0, _lc_wh_inner=NAN, _lc_wh_why=0x1FFFF)
  assert ch.ccsp_share(s) == (5.0, 0.0, 0xFFFF) and ch.ccsp_share(types.SimpleNamespace()) == (0.0, 0.0, 0)
  # nothing reads them: not the car controller (but for the flag it writes), not controlsd beyond writing
  cc_src = inspect.getsource(ccmod)
  assert "laneShare" not in cc_src.replace("carStateSP.laneShareBusFlags", "")
  assert "'la_why'" in cc_src and "la_why" in ccmod._P183_LA             # (not compared with the clone, as the add's other state)
  sc_src = inspect.getsource(cd.Controls.state_control)
  assert "self._lc_wh_deg += inner" in sc_src and "+= self._lc_wh_inner" not in sc_src   # the sum is not built from the logged copy
  cd_src = inspect.getsource(cd)
  for name in ("_lc_wh_part", "_lc_wh_inner", "_lc_wh_why"):               # controlsd only writes them (and ramps them on their own)
    for ln in cd_src.splitlines():
      code = ln.split("#")[0]
      if name in code and "self." + name + " =" not in code and "self." + name + " |=" not in code:
        assert "= " in code and code.strip().startswith("self._lc_wh_part") or "getattr(self, '" + name + "'" in code, ln


def test_the_publishers_run():
  # the real state_control_ext on a stand-in (as phase_tests/test_phase75b.py) and card.state_update's own lines on the car
  import openpilot.sunnypilot.selfdrive.controls.controlsd_ext as cx
  from openpilot.cereal import custom
  from phase_tests.test_phase75b import ext_sm, ps

  def pub(**a):
    ext = types.SimpleNamespace(get_lead_data=cx.ControlsExt.get_lead_data, get_lat_granted=cx.ControlsExt.get_lat_granted, **a)
    m = cx.ControlsExt.state_control_ext(ext, ext_sm([ps(True)]))
    pub.sum = m.laneAvoidWithheldDeg
    return m.laneShareWithheldDeg, m.laneShareInnerDeg, m.laneShareInnerFlags
  assert pub() == (0.0, 0.0, 0)
  assert pub(_lc_wh_deg=8.0, _lc_wh_part=4.0, _lc_wh_inner=4.0) == (4.0, 4.0, 0) and pub.sum == 5.0   # each limited to 5 deg on its own
  assert pub(_lc_wh_part=1.0, _lc_wh_inner=-0.25, _lc_wh_why=0x17FF) == (1.0, -0.25, 0x17FF)
  assert pub(_lc_wh_part=NAN, _lc_wh_inner=math.inf, _lc_wh_why=None) == (0.0, 0.0, 0)
  assert pub(_lc_wh_part=np.float64(9.0), _lc_wh_inner=-9.0, _lc_wh_why=0x1FFFF) == (5.0, -5.0, 0xFFFF)
  lines = [ln.strip() for ln in open(os.path.join(ROOT, "openpilot", "selfdrive", "car", "card.py")).read().splitlines()
           if ln.strip().startswith(("CS_SP.laneShareBusDeg", "CS_SP.preturnOffBusDeg", "CS_SP.laneShareBusFlags"))]
  assert len(lines) == 3

  def card(cc):
    sp = custom.CarStateSP.new_message()
    for ln in lines:
      exec(ln, {"CS_SP": sp, "self": types.SimpleNamespace(CI=types.SimpleNamespace(CC=cc))})
    return round(sp.laneShareBusDeg, 6), round(sp.preturnOffBusDeg, 6), sp.laneShareBusFlags
  assert card(None) == card(types.SimpleNamespace()) == card(types.SimpleNamespace(la_q=None, pto_c=None, la_why=None)) == (0.0, 0.0, 0)
  assert card(types.SimpleNamespace(la_q=-7, pto_c=3, la_why=0x1FF)) == (-0.7, 0.3, 0xFF)
  s = Sim()
  for _ in range(300):
    s.step(v=V, tq=0.0, wheel=4.0, cmd=5.0, cruise_enabled=True, lane_prob_min=1.0, lane_avoid_withheld_deg=-1.0)
  assert card(s.cc) == (s.cc.la_q / 10.0, s.cc.pto_c / 10.0, s.cc.la_why) and s.cc.la_q in (-10, -9)


def _car(sim, n, add, tq=0.0, wheel=4.0, cmd=5.0, **k):
  rows = []
  for _ in range(n):
    sim.step(v=V, tq=tq, wheel=wheel, cmd=cmd, cruise_enabled=True, lane_prob_min=1.0, lane_avoid_withheld_deg=add, **k)
    rows.append((sim.cc.la_q, sim.cc.la_why))
  return rows


@pytest.mark.usefixtures("_before_phase201")
def test_reasons_of_the_car():
  s = Sim()
  rows = _car(s, 200, 0.0)
  assert all(r == (0, 0) for r in rows[100:])                             # nothing requested, nothing on the bus: no reason
  rows = _car(s, 300, -1.0)                                               # the request at 5 deg, the wheel at 4: the add toward the wheel
  q, w = rows[0]
  assert w & ccmod.LSB_RATE or w & ccmod.LSB_FADE                         # coming on: the step limit / the weight
  assert rows[-1][0] in (-10, -9) and rows[-1][1] & ~ccmod.LSB_RATE == 0  # all of it (but for the play): no other reason
  rows = _car(s, 60, -1.0, tq=100.0)                                      # a held hand (90 Nm x 3 frames)
  assert all(r[1] & ccmod.LSB_HELD for r in rows[3:]) and any(r[1] & ccmod.LSB_FADE for r in rows) and rows[-1][0] == 0
  assert not any(r[1] & ccmod.LSB_HARD for r in rows)
  rows = _car(s, 5, -1.0, tq=130.0)
  assert all(r[1] & ccmod.LSB_HARD for r in rows)                         # a hard hand frame
  rows = _car(s, 20, -1.0)                                                # the quiet time after the hand: weight 0, no hand
  assert all(r == (0, ccmod.LSB_FADE) for r in rows[2:])
  _car(s, 300, -1.0)
  rows = _car(s, 30, -1.0, blinker=True)
  assert all(r[1] & ccmod.LSB_GATED for r in rows) and abs(rows[-1][0]) < 10
  s = Sim()
  _car(s, 200, 0.0)
  rows = _car(s, 200, 3.0, wheel=5.0)                                     # beyond the wheel without a hand: AHEAD steps at most
  assert 0 < rows[-1][0] <= P.LANE_AVOID_OFF_WIRE_AHEAD and rows[-1][1] & ccmod.LSB_WHEEL
  s = Sim()
  rows = _car(s, 50, -1.0, lat_active=False)
  assert all(r == (0, 0) for r in rows)                                   # passive: none


@pytest.mark.usefixtures("_before_phase201")
def test_reasons_of_the_car_window_echo_and_passive():
  s = Sim()
  _car(s, 200, 0.0)
  rows = _car(s, 10, -1.0, cmd=2.0)                       # the command falls at the window's rate, the add points the same way
  assert all(r[0] == 0 and r[1] & ccmod.LSB_WINDOW for r in rows)
  assert not any(r[1] & ccmod.LSB_WINDOW for r in _car(Sim(), 300, -1.0))   # (a steady request: never)
  s = Sim()
  _car(s, 200, 0.0); _car(s, 300, -1.0)
  rows = _car(s, 6, -1.0, tx_rejected=True)               # a rejected echo: weight 0, a gate and not a fade
  assert all(r == (0, ccmod.LSB_GATED) for r in rows)
  _car(s, 300, -1.0)
  rows = _car(s, 6, -1.0, blinker=True)
  assert all(r[1] & ccmod.LSB_GATED and not r[1] & ccmod.LSB_FADE for r in rows) and s.cc.la_why
  rows = _car(s, 3, -1.0, lat_active=False)               # passive after a frame with a reason: none
  assert all(r == (0, 0) for r in rows)


def test_the_flag_changes_no_message():
  # the same drive with the reasons written and with the writing taken out: every message and la_q equal
  def run(strip):
    s = Sim()
    out = []
    for k in range(700):
      tq = 100.0 if 300 <= k < 340 else 130.0 if 500 <= k < 505 else 0.0
      s.step(v=V, tq=tq, wheel=5.0 + 0.5 * math.sin(k / 30.0), cmd=5.0, cruise_enabled=True, lane_prob_min=1.0,
             lane_avoid_withheld_deg=-1.5 * math.sin(k / 80.0), blinker=600 <= k < 620)
      if strip:
        s.cc.la_why = 0
      out.append((repr(s.lkas_alt()), s.cc.la_q, s.cc.la_gain_cap))
    return out
  assert run(False) == run(True)


def test_extractor_columns_are_optional():
  rxm = _load("route_extract_p198", "route_extract.py")
  assert rxm.VERSION == 31 and "v23 " in rxm.__doc__.splitlines()[0]   # (Phase 205: v24; Phase 206: v25; Phase 210: v26; Phase 212: v27; Phase 214: v28)
  old = types.SimpleNamespace(pressFadeDeg=-1.0, cornerAhead=0.5, cornerAheadAddDeg=0.75, slipHoldSide=-1)
  assert rxm.share_fields(old) == (0.0, 0.0, 0) and rxm.ccsp_fields(old) == (-1.0, 0.5, 0.75, -1, 0.0)
  new = types.SimpleNamespace(laneShareWithheldDeg=0.5, laneShareInnerDeg=-0.25, laneShareInnerFlags=17)
  assert rxm.share_fields(new) == (0.5, -0.25, 17)
  sc = _load("ccsp_sidecar_p198", "ccsp_sidecar.py")
  assert sc.COLS == ("cc_fade", "cc_corner", "cc_corner_add", "cc_slip", "cc_avoid_wh")
  assert sc.SHARE_COLS == ("cc_share_wh", "cc_share_in", "cc_share_why")


def test_checker_table(capsys):
  fd = _load("first_drive_checks_p198", "first_drive_checks.py")
  assert len(fd.LIS_NAMES) == 13 and len(fd.LSB_NAMES) == 7 and fd.LIS_NO_CURVE == cd.LIS_NO_CURVE and fd.LIS_UNUSABLE == cd.LIS_UNUSABLE
  assert fd.LIS_NAMES[cd.LIS_HYST.bit_length() - 1] == "inside the backlash" and fd.LIS_NAMES[cd.LIS_BSM.bit_length() - 1] == "blind spot"
  n = 1000
  d = dict(T=np.arange(n) / 100.0, tx_step_active=np.full(n, 2.0), lat=np.ones(n), cc_avoid_wh=np.zeros(n))
  assert fd.share_parts(d) == dict(has_field=False)                       # an archive without the columns
  zero = dict(d, **{k: np.zeros(n) for k in ("cc_share_wh", "cc_share_in", "cc_share_why", "sp_share_bus", "sp_pto_bus", "sp_share_flags")})
  assert fd.share_parts(zero) == dict(has_field=False)                    # a log of a build without the fields: all 0
  d.update(cc_share_wh=np.zeros(n), cc_share_in=np.zeros(n), cc_share_why=np.full(n, cd.LIS_NO_CURVE),
           sp_share_bus=np.zeros(n), sp_pto_bus=np.zeros(n), sp_share_flags=np.zeros(n, np.int64))
  d["cc_share_wh"][200:600] = 0.6; d["cc_share_in"][400:600] = 0.4; d["cc_avoid_wh"] = d["cc_share_wh"] + d["cc_share_in"]
  d["cc_share_why"][200:600] = 0; d["cc_share_why"][200:400] = cd.LIS_ENOUGH
  bus = np.zeros(n); bus[200:500] = 0.6; bus[500:600] = 0.5                # all of it for 3 s, then held by a hand, then 0.5 of 1.0
  bus[300:400] = 0.0
  fl = np.zeros(n, np.int64); fl[300:400] = ccmod.LSB_HELD; fl[400:600] = ccmod.LSB_WHEEL
  d["sp_share_bus"][2:] = bus[:-2]; d["sp_share_flags"][2:] = fl[:-2]      # (carStateSP: the step of row k - 2)
  d["sp_pto_bus"][700:750] = -0.2
  h = fd.share_parts(d)
  assert h["has_field"] and h["s"] == 4.0 and h["bus_s"] == 3.0 and h["pto_s"] == 0.5
  assert h["parts"]["withheld (183 / 186)"] == (4.0, pytest.approx(0.6)) and h["parts"]["inner margin (189)"] == (2.0, pytest.approx(0.4))
  assert h["parts"]["sum"] == (4.0, pytest.approx(0.8))
  assert h["ratio"] == pytest.approx((1.0 * 0.6 + 1.0 * 0.6 + 1.0 * 0.5) / (2.0 * 0.6 + 2.0 * 1.0)) and h["short_s"] == 3.0
  assert h["lost"]["held hand"] == 1.0 and h["lost"]["limited by the wheel"] == 2.0 and h["no_reason_s"] == 0.0
  assert h["lost_deg_s"]["held hand"] == pytest.approx(0.6) and h["lost_deg_s"]["limited by the wheel"] == pytest.approx(0.4 + 0.5)
  assert h["inner_s"] == 4.0 and h["inner"]["margin not short"] == 2.0 and h["inner"]["not in a curve"] == 0.0
  assert h["unusable_s"] == 0.0
  fd.print_share_parts(h); fd.print_share_parts(dict(has_field=False)); fd.print_share_parts(None)
  # rows with controlsd's 'unusable' bit are no curve rows: it is set before the curve is judged (a hand on a straight road)
  d["cc_share_why"][0:100] = cd.LIS_UNUSABLE; d["cc_share_why"][100:150] = cd.LIS_UNUSABLE | cd.LIS_PROB
  h = fd.share_parts(d)
  assert h["unusable_s"] == 1.5 and h["inner_s"] == 4.0 and h["inner"]["unusable"] == 0.0 and h["inner"]["margin not short"] == 2.0
  # a blind spot: the parts that point to the occupied side (+ = left), from its third row on
  assert not h["has_bs"]
  d.update(bsl=np.zeros(n), bsr=np.zeros(n)); d["bsl"][250:300] = 1; d["bsr"][300:350] = 1; d["bsl"][420:440] = 1
  h = fd.share_parts(d)
  assert h["has_bs"] and h["bs_s"] == 1.2 and (h["bs_wh_rows"], h["bs_in_rows"]) == (48 + 18, 18)
  d["cc_share_wh"][250:300] = 0.0; d["cc_share_wh"][420:440] = 0.0; d["cc_share_in"][420:440] = 0.0   # as Phase 198 publishes them ...
  d["cc_share_wh"][250:252] = 0.6                                         # (... seen one step later, and one more for a late step)
  h = fd.share_parts(d)
  assert (h["bs_wh_rows"], h["bs_in_rows"]) == (0, 0)
  capsys.readouterr()
  fd.print_share_parts(h)
  out = capsys.readouterr().out
  assert "unusable for 1.5 s" in out and "withheld 0 rows" in out and "inner margin 0 rows" in out
  # the pre-turn removal alone is a log with the fields
  assert fd.share_parts(dict(zero, sp_pto_bus=d["sp_pto_bus"]))["has_field"] and fd.share_parts(zero) == dict(has_field=False)


# ---- the six v23 columns from a log -------------------------------------------------------------------------------------

SHARE6 = ("cc_share_wh", "cc_share_in", "cc_share_why", "sp_share_bus", "sp_pto_bus", "sp_share_flags")


def _share_log(n=400, field=True, follow=None):
  """carState at t (jittered, as a real log), carStateSP 0.5 ms later (as card: the state after the step before),
  carControlSP 4 ms later; distinct values in the six fields and in the fields next to them. follow: the published share
  per frame, carried whole by the car (card applies carControlSP k - 1 in step k)."""
  rnd = np.random.default_rng(5).integers(0, 400000, n) * 1e-9
  msgs = []
  for i in range(n):
    t = T0 + i * 0.01 + rnd[i]
    e, cs = ev(t, "carState"); cs.vEgo = 20.0; msgs.append(e)
    e, sp = ev(t + 0.0005, "carStateSP")
    sp.mdpsZeroFlags = i % 256; sp.steerGuardFlags = (i * 3) % 256; sp.handFlags = (i * 5) % 256
    if field and follow is None:
      sp.laneShareBusDeg = 0.1 * (i % 41 - 20); sp.preturnOffBusDeg = -0.1 * (i % 13 - 6); sp.laneShareBusFlags = (i * 7) % 128
    elif field and i >= 2:
      sp.laneShareBusDeg = round(min(max(float(follow[i - 2]), -3.0), 3.0) * 10.0) / 10.0
    msgs.append(e)
    e, c = ev(t + 0.004, "carControlSP")
    c.cornerAheadAddDeg = 0.25; c.slipHoldSide = -1
    c.laneAvoidWithheldDeg = 0.01 * i - 1.0 if follow is None else float(follow[i])
    if field and follow is None:
      c.laneShareWithheldDeg = 0.005 * i - 0.5; c.laneShareInnerDeg = 0.02 * i - 3.0; c.laneShareInnerFlags = (i * 11) % 4096
    elif field:
      c.laneShareWithheldDeg = float(follow[i]); c.laneShareInnerFlags = cd.LIS_ENOUGH
    msgs.append(e)
  return msgs


def test_v23_columns_through_the_extractor_and_the_sidecar():
  n = 400
  f32 = lambda x: np.array(x, np.float32).astype(float)  # noqa: E731
  i = np.arange(n - 1)
  msgs = _share_log(n)
  r = rx.extract(msgs)
  assert int(r["version"]) == rx.VERSION == 31   # (Phase 205: v24; Phase 206: v25; Phase 210: v26; Phase 212: v27; Phase 214: v28)
  # row k holds the last message before its carState: the one of frame k - 1, itself (float32), not interpolated
  want = dict(cc_share_wh=f32(0.005 * i - 0.5), cc_share_in=f32(0.02 * i - 3.0), cc_share_why=(i * 11) % 4096,
              sp_share_bus=f32(0.1 * (i % 41 - 20)), sp_pto_bus=f32(-0.1 * (i % 13 - 6)), sp_share_flags=(i * 7) % 128)
  for k, x in want.items():
    assert r[k].shape == (n,) and r[k][0] == 0 and np.array_equal(r[k][1:], x), k
    assert r[k].dtype == (np.int64 if k in ("cc_share_why", "sp_share_flags") else np.float64), k
  # the columns next to them keep their places
  assert np.array_equal(r["hand_flags"][1:], (i * 5) % 256) and np.array_equal(r["sp_guard"][1:], (i * 3) % 256)
  assert np.array_equal(r["mz_flags"][1:], i % 256) and np.array_equal(r["cc_avoid_wh"][1:], f32(0.01 * i - 1.0))
  assert (r["cc_corner_add"][1:] == 0.25).all() and (r["cc_slip"][1:] == -1).all()
  # a log of a build without the fields: 0 in all six, every other column as it was
  old = rx.extract(_share_log(n, field=False))
  assert not any(old[k].any() for k in SHARE6)
  assert all(np.array_equal(old[k], r[k]) for k in ("T", "cc_avoid_wh", "mz_flags", "hand_flags", "sp_guard", "cc_slip"))
  # the sidecar makes the same three carControlSP columns, of a window and of the whole
  sc = _load("ccsp_sidecar_p198e", "ccsp_sidecar.py")
  for seg in ([msgs[3 * 100:3 * 300]], [msgs[3 * 250:3 * 350], msgs[3 * 50:3 * 150]], [msgs]):
    s = sc.sidecar(r["T"], seg)
    ok = s["cc_ok"]
    assert ok.sum() > 90 and s["cc_share_why"].dtype == np.int64
    for k in sc.COLS + sc.SHARE_COLS:
      assert np.array_equal(s[k][ok], r[k][ok]) and not s[k][~ok].any(), k
    assert all(s[k][ok].any() for k in sc.SHARE_COLS)


def test_v23_rows_are_the_ones_the_checker_compares():
  # a car that carries the published share whole: the check reads all of it on the bus, on the row of the step that used it
  fd = _load("first_drive_checks_p198e", "first_drive_checks.py")
  n = 1200
  wh = np.round(25.0 * np.sin(np.arange(n) / 60.0)) / 10.0
  wh[:100] = 0.0
  r = rx.extract(_share_log(n, follow=wh))
  d = {k: r[k] for k in fd.P182_COLS if k in r}
  d.update(tx_step_active=np.full(n, 2.0), lat=np.ones(n))
  h = fd.share_parts(d)
  assert h["has_field"] and h["s"] > 9.0 and h["ratio"] == pytest.approx(1.0) and h["short_s"] == 0.0 and h["no_reason_s"] == 0.0
  for sh in (-1, 1):   # (a column one row off shows)
    assert fd.share_parts(dict(d, sp_share_bus=np.roll(d["sp_share_bus"], sh)))["short_s"] > 1.0
