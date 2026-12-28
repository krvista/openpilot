"""Phase 167: standing invariants of the real CarController, with the real panda safety code as the oracle of every
LKAS_ALT (0x110) frame. Tests only - no product code.

  rig      : harness.Sim + the temp-dir panda build of test_phase75 (fixture `panda`; nothing is written into the tree).
             A frame the panda drops comes back as CarState.tx_rejected on the next frame, as on the car.
  gen()    : seeded physical scenarios (speed profile, a moving request, hands of every level, lateral off / blips,
             blinkers and lane changes, wiper lever, slip hold, lane probability, lead, MDPS zero offset with a learned
             value, HOD label, the press fade and the anticipation add controlsd sends). No non-finite inputs and no
             made-up rejects: those have their own directed tests (test_phase167, test_phase75).
  closed   : the wheel follows the bus angle weighted by the message gain - only on frames the panda accepted - plus
             the driver's motion, and centres itself where op has no authority (caster).

  contract : every frame is passive or accepted by the panda; a dropped frame belongs to a class of REJECT_ALLOWED.
             The seeded scenarios never ask for more than the lateral-acceleration envelope, so one directed run takes
             the request far beyond it: the bus angle stops on the mirrored envelope, every frame accepted.
  reject loop (never seen on a drive; ROUTE8_REPORT 204): with the wheel outside the lateral-acceleration envelope by
             more than the rate window the governor has no frame the panda accepts. Phase 172 (TX_ENVELOPE_PASSIVE)
             sends such a frame passive: reproA / reproB accept every frame; with its kill the loop is as it was
             (test_reject_loop_with_the_kill). test_phase172 holds the frame-by-frame contract against the kill.
  strict   : frames with the EPS press flag, driver_pressed, or raw |torque| >= 120 Nm rising or steady. On them the
             shipped message gain and gain x |bus angle - wheel| (SAS frame and STEERING_ANGLE_2 frame) are not above
             the same scenario run with one feature at its kill value (KILLS). A kill of KILL_LIVE has to change
             frames of its scenarios (a run compared with itself says nothing).
  ceiling  : the shipped configuration with no feature held off: once the raw torque has been above the press level
             for PRESS_SETTLED frames (no blinker / lane change), the message gain is at most press_ceiling(v), a table
             from the yield and press-floor constants (Phase 327; the strict rule above is relative and runs with the
             three newest message steps off).
  rain     : rain gain above dry only on frames where the dry run is under the zero-offset shift's lag cut, by at most
             RAIN_OVER_DRY_MAX; never with MDPS_ZERO_COMP = False. The same runs are the shift against its kill where
             a hand meets a learned offset (the force cut of a hand frame the panda window cannot clear). The dry
             reference is the dry path without the Phase 162 step (a dry-only step on the bus angle: the rain run is
             the same with and without it; the dry run with it is at or below the dry run without it).
  leak     : after LEAK_OFF_FRAMES of lateral-off the controller equals a fresh one except LEAK_ALLOWED.

Default: 5 seeds x 2400 frames against the panda, the kills on one of them (about 20 s on an idle machine).
PHASE_TESTS_INVARIANTS_LONG=1: 16 seeds, every kill on every seed, 8 rain / 8 leak / 4 re-engage seeds (minutes)."""
import collections
import contextlib
import math
import os

import numpy as np
import pytest

from phase_tests.harness import Sim, PRESS_DEBOUNCE_FRAMES
from phase_tests.test_phase75 import panda   # noqa: F401 - the temp-dir build of the panda safety code
from opendbc.car.lateral import get_max_angle_vm
from opendbc.car.hyundai import carcontroller as ccmod
from opendbc.car.hyundai.values import CarControllerParams as P

KPH = 1 / 3.6
LONG = bool(os.environ.get("PHASE_TESTS_INVARIANTS_LONG"))
SEEDS = tuple(range(16)) if LONG else (1, 4, 8, 9, 14)   # default: city, rain, rain, city, highway
N = 2400
KILL_SEEDS = SEEDS if LONG else (8,)                     # (seed 8 alone differs under five of the seven kills)
WARM = 200                         # frames before the scenario: the panda's lateral permission, the first-frame anchor

# reject classes a physical scenario may show (anything else fails the contract):
#   resync   : the 1 s saturation watchdog's one realigning frame (Phase 38-2; test_phase75 pins it)
# ('envelope', the wheel outside op's lateral-acceleration envelope - the reject loop below - went with Phase 172)
REJECT_ALLOWED = ("resync",)

# one feature at its kill value; on strict frames the shipped build is not above it. The first four were measured on
# 25,533 strict frames before this test existed; the last three were listed then and never run (now: 0 violations on
# 10,951 strict frames of 16 seeds each; VM_REJECT_ANCHOR changes no frame of a physical scenario).
# Not in the list: ANT_WIRE_SHADOW. Phase 120 takes the anticipation add off the WIRE where its kill (the Phase 107
# cap) takes it off the GAIN, down to 0 once the add exceeds the gap - so on raw-hand frames of these scenarios (adds of
# up to 2 deg with either sign, harsher than logged drives) the shipped gain and gain x gap are above that kill (2,882
# and 5,694 of the same 10,951 frames). Whether that is acceptable is not decided here; the contract Phase 120 was
# accepted against is the no-add shadow: test_phase120 and test_phase167 (the twin controller).
KILLS = {
  "MDPS_ZERO_COMP": dict(MDPS_ZERO_COMP=False),
  "HOLD_CLIMB_FREEZE": dict(HOLD_CLIMB_FREEZE=False),
  "EARLY_YIELD": dict(EARLY_YIELD=False),
  "CURVE_YIELD": dict(CURVE_YIELD=False),
  "RAIN_SLIP_HOLD": dict(RAIN_SLIP_HOLD=False),
  "RAIN_HOLD_RATCHET": dict(RAIN_HOLD_RATCHET=False),
  "VM_REJECT_ANCHOR": dict(VM_REJECT_ANCHOR=False),
  "CMD_CATCHUP": dict(CMD_CATCHUP=False),            # Phase 162 (the trend catch-up step on the bus angle)
  "CORNER_PRETURN_OFF_WIRE": dict(CORNER_PRETURN_OFF_WIRE=False),   # Phase 182 (the pre-turn add off the bus angle)
}
FORCE_TOL = 0.004 * 0.05 + 1e-6    # one gain step x half a CAN unit of the bus angle (deg x gain)
RAIN_OVER_DRY_MAX = 0.06           # measured 0.052 (the normal press floor against the lag-cut dry gain)

PRESS_SETTLED = 30                 # frames of raw torque above the press level before the absolute ceiling is asked
LEAK_OFF_FRAMES = 7000             # 70 s
LEAK_EPS = 1e-12
# what a lateral-off period does not bring back to a fresh controller's value. A new name here is a decision, not a fix.
LEAK_ALLOWED = frozenset({
  # latches that are meant to outlive lateral-off (the next engagement reads them on purpose)
  "anchor_hold_low", "hod_touch_armed", "reanchor_ready", "blinker_anchor_hold", "lfa_hold_tries", "road_context",
  "p138_v", "p138_diff", "p138_frames", "lc_turn_age", "lc_edge_kph",
  # registers of the last fast-return / handover / anchor episode: written at the start of the next one before any read
  "ap_wheel0", "mh_wheel", "mh_gain", "fr_after_gain", "fr_after_wire", "fr_angle", "fr_frames", "fr_gain", "fr_rate",
  # frames-since counters: far past every threshold that reads them after 70 s, or saturated in the fresh controller
  "ant_quiet", "fr_quiet", "mzc_quiet", "hod_touch_clear_frames", "parking_engage_age",
  "ay_bl_age", "ay_hand_age",   # Phase 176: read against 100 / 50 frames
  "lgl_bl_age", "lgl_calm", "lgl_plain",   # Phase 264: read against 25 / 10 / 50 frames
  # NOT aged / cleared while lateral is off (they only count on governed frames; the torque run is read before it is
  # written): after 70 s they still say 'the driver just moved the wheel', which can only make the first wheel-outrun
  # passive frame come sooner (less authority, never more)
  "wheel_outrun_driver_age", "wheel_outrun_tq_run",
})
# inputs, counters and objects that are not controller state
LEAK_SKIP = frozenset({"frame", "packer", "_cc_sp", "CP", "CP_SP", "CAN", "VM", "BASELINE_VM", "params", "cam_msg_last_frame",
                       "cam_msg_last_counter", "last_button_frame", "suppress_lfa_counter", "lead_data", "tuning",
                       "car_config", "ESCC", "lead_visible", "lead_distance"})

_X = [None]


class _XCC(ccmod.CarController):
  """the real controller; CarState extras (mdps_zero_fast, hod_state) set from the scenario"""
  def create_canfd_msgs(self, *a, **kw):
    if _X[0] is not None:
      for o in a:
        if hasattr(o, "lkas_alt_cam_msg"):
          for k, v in _X[0].items():
            setattr(o, k, v)
    return super().create_canfd_msgs(*a, **kw)


@contextlib.contextmanager
def cfg(**kw):
  keep = {k: getattr(P, k) for k in kw}
  for k, v in kw.items():
    setattr(P, k, v)
  try:
    yield
  finally:
    for k, v in keep.items():
      setattr(P, k, v)


def quiet(n, v_kph=80.0, cmd=0.0, wheel=None):
  """a scenario with nothing happening: constant speed and request, hands off, lateral on"""
  z = lambda dt=float: np.zeros(n, dt)   # noqa: E731
  sc = dict(v=np.full(n, v_kph * KPH), tq=z(), cmd=np.full(n, float(cmd)), lat=np.ones(n, bool), lp=np.ones(n), wm=z(int),
            hold=z(int), bl=z(bool), br=z(bool), cbl=z(bool), cbr=z(bool), lc=z(bool), lead=np.full(n, -1.0),
            cruise=np.ones(n, bool), hod=np.full(n, -1), b=z(), c=z(), c_on=z(bool), kick=z(), fade=z(), add=z(),
            wheel_ol=np.full(n, float(cmd if wheel is None else wheel)), rej=z(bool), n=n, profile="quiet")
  return sc


def gen(seed, n=N, profile="mix"):
  """exogenous inputs per frame. profile: mix / highway / city / rain"""
  rng = np.random.default_rng(seed)
  sc = quiet(n)
  if profile == "mix":
    profile = str(rng.choice(["highway", "city", "rain", "highway"]))
  sc["profile"] = profile
  rnd_v = {"highway": lambda: rng.uniform(70, 130), "city": lambda: rng.uniform(25, 70), "rain": lambda: rng.uniform(40, 110)}[profile]
  v, k, cur = np.zeros(n), 0, rnd_v() * KPH
  while k < n:                                           # speed: holds, drifts, slow-downs
    ln = int(rng.integers(100, 900))
    kind = int(rng.integers(0, 8))
    tgt = cur if kind <= 3 else (max(8.0, cur + rng.uniform(-12, 12)) if kind == 4 else (cur * 0.7 if kind == 5 else rnd_v() * KPH))
    acc = rng.uniform(0.5, 4.0) * 0.01
    for j in range(k, min(n, k + ln)):
      cur += float(np.clip(tgt - cur, -acc, acc))
      v[j] = cur
    k += ln
  sc["v"] = np.maximum(v, 8.0)
  i = np.arange(n)
  amp = np.interp(sc["v"], [5, 15, 30, 40], [40.0, 12.0, 4.0, 2.0])
  cmd = amp * (0.6 * np.sin(i / rng.uniform(60, 400) + rng.uniform(0, 6)) + 0.3 * np.sign(np.sin(i / rng.uniform(150, 600))))
  cmd += rng.uniform(-1, 1) * amp * 0.3
  k = 0
  while k < n:                                           # steps in the request (model jumps)
    k += int(rng.integers(200, 1500))
    if k < n:
      cmd[k:] += rng.normal(0, 0.4) * amp[min(k, n - 1)]
  sc["cmd"] = cmd
  wol, lag = np.zeros(n), rng.uniform(0.02, 0.08)
  for j in range(1, n):
    wol[j] = wol[j - 1] + lag * (cmd[j - 1] - wol[j - 1])
  sc["wheel_ol"] = wol
  b = float(rng.choice([0.0, 0.0, rng.uniform(-1.6, 1.6)]))   # MDPS zero offset and what the fast learner has of it
  sc["b"][:] = b
  sc["c_on"][int(rng.integers(0, n // 3)):] = rng.random() < 0.8
  sc["c"] = np.clip(b + np.cumsum(rng.normal(0, 0.004, n)) + rng.normal(0, 0.1), -3.0, 3.0)
  if profile == "rain" or rng.random() < 0.25:
    a0 = int(rng.integers(0, n // 2))
    sc["wm"][a0:int(rng.integers(a0 + 200, n + 1))] = int(rng.choice([1, 2, 3]))
  for _ in range(int(rng.integers(1, 4))):               # the anticipation add (a corner ahead), fed as controlsd sends it
    a0 = int(rng.integers(0, n))
    sc["add"][a0:a0 + int(rng.integers(100, 500))] = rng.uniform(-2.0, 2.0)
  k = int(rng.integers(50, 300))
  while k < n:
    e = min(n, k + int(rng.integers(20, 300)))
    kind = int(rng.integers(0, 20))
    sg = float(rng.choice([-1, 1]))
    if kind in (0, 1, 2):                                # resting hand / hold below the press
      sc["tq"][k:e] = sg * float(rng.choice([45, 65, 80, 100, 119, 121, 130, 150, 160, 200, 250, 280, 300, 340, 349]))
      sc["hod"][k:e] = int(rng.choice([-1, 0, 2, 3]))
    elif kind in (3, 4):                                 # press (with the fade controlsd sends while pressed)
      sc["tq"][k:e] = sg * float(rng.choice([351, 360, 400, 500, 800]))
      sc["kick"][k:e] = sg * rng.uniform(0.0, 0.05)
      sc["fade"][k:e] = rng.uniform(-2.0, 2.0)
    elif kind == 5:                                      # tap / spike (1-6 frames)
      sc["tq"][k:k + int(rng.integers(1, 7))] = sg * float(rng.choice([70, 140, 300, 420, 700]))
    elif kind == 6:                                      # ramp up then release ramp
      top, h = float(rng.choice([150, 250, 380, 500])), max(2, (e - k) // 2)
      sc["tq"][k:k + h] = sg * np.linspace(0, top, h)[:len(sc["tq"][k:k + h])]
      sc["tq"][k + h:e] = sg * np.linspace(top, 0, max(e - k - h, 1))[:len(sc["tq"][k + h:e])]
    elif kind == 7:                                      # oscillating hand
      sc["tq"][k:e] = float(rng.choice([100, 200, 360])) * np.sin(np.arange(e - k) / rng.uniform(2, 30))
    elif kind == 8:                                      # lateral off
      sc["lat"][k:e] = False
    elif kind == 9:                                      # short lateral blip off (1-10 frames)
      sc["lat"][k:k + int(rng.integers(1, 10))] = False
    elif kind == 10:                                     # blinker (+ lane change, + a hand)
      side = rng.random() < 0.5
      sc["bl" if side else "br"][k:e] = True
      if rng.random() < 0.6:
        sc["lc"][k + 20:e] = True
        sc["cbl" if side else "cbr"][k:e] = True
      if rng.random() < 0.5:
        sc["tq"][k + 10:e] = (1 if side else -1) * float(rng.choice([160, 230, 300, 400]))
    elif kind == 11:                                     # slip hold
      sc["hold"][k:e] = int(sg)
    elif kind == 12:                                     # lane probability low
      sc["lp"][k:e] = rng.uniform(0, 0.7)
    elif kind == 13:                                     # lead
      sc["lead"][k:e] = rng.uniform(2, 60)
    elif kind == 14:                                     # wiper lever change
      sc["wm"][k:] = int(rng.choice([0, 1, 2, 3]))
    elif kind == 15:                                     # cruise (SCC) off -> MADS only
      sc["cruise"][k:e] = False
    elif kind == 16:                                     # the driver turns the wheel (a hand that moves it)
      sc["kick"][k:e] = sg * rng.uniform(0.02, 0.25)
      sc["tq"][k:e] = sg * float(rng.choice([200, 400, 600]))
      sc["fade"][k:e] = rng.uniform(-2.0, 2.0) * (abs(sc["tq"][k]) > 350)
    elif kind == 17:                                     # the learned offset jumps / drifts
      sc["c"][k:] += rng.normal(0, 0.3)
    elif kind == 18:                                     # torque noise (hands-off road noise)
      sc["tq"][k:e] += rng.normal(0, float(rng.choice([10, 30, 60])), e - k)
    k = e + int(rng.integers(0, 120))
  sc["c"] = np.clip(sc["c"], -3.0, 3.0)
  return sc


def envelope_can(cc, v):
  """the governor's lateral-acceleration envelope (CAN units), as carcontroller computes it"""
  return max(int(get_max_angle_vm(max(v, 1.0), cc.BASELINE_VM, cc.params) * 10.0) - 1, 5)


def run(sc, pnd=None, wheel=None, state=False):
  """the scenario through the real controller. pnd: the panda fixture (every frame checked, rejects fed back).
  wheel None: closed loop (see the module text); else the given SAS-frame wheel per frame (open loop). Returns per-frame
  arrays: act, des (bus angle, deg), gain (message gain, 0 on passive frames), ok, wheel, s2, strict, mzf, cls (reject
  class or '') and, with state, the controller's __dict__ per frame."""
  n = sc["n"]
  L = {k: (x.tolist() if isinstance(x, np.ndarray) else x) for k, x in sc.items()}   # plain lists: faster per frame
  wl = None if wheel is None else np.asarray(wheel, float).tolist()
  s = Sim()
  s.cc.__class__ = _XCC
  cc = s.cc
  if pnd is not None:
    pnd[0]()
  act_, des_, gain_, ok_, wheel_, s2_, strict_, mzf_ = ([None] * n for _ in range(8))
  o = dict(cls=[""] * n, st=[], cc=cc)
  w = float(L["wheel_ol"][0]) if wl is None else wl[0]
  rej = False
  try:
    for k in range(-WARM, n):
      j = max(k, 0)
      warm = k < 0
      if wl is not None:
        w = wl[j]
      b, v, tq = L["b"][j], L["v"][j], (0.0 if warm else L["tq"][j])
      s2 = w + b
      if pnd is not None:
        pnd[1](v, s2)
      cc._cc_sp.slipHoldSide = 0 if warm else L["hold"][j]
      cc._cc_sp.pressFadeDeg = 0.0 if warm else L["fade"][j]
      cc._cc_sp.cornerAheadAddDeg = 0.0 if warm else L["add"][j]
      if "wh" in L:   # Phase 183: the avoidance release's withheld share, where a scenario carries one (test_phase183)
        cc._cc_sp.laneAvoidWithheldDeg = 0.0 if warm else L["wh"][j]
      _X[0] = x = {"hod_state": -1 if warm else L["hod"][j]}
      if L["c_on"][j] and not warm:
        x["mdps_zero_fast"] = (L["c"][j], L["c"][j], 30)
      sat = cc.tx_sat_frames
      wm, lead = L["wm"][j], L["lead"][j]
      s.step(v=v, tq=tq, wheel=w, cmd=L["cmd"][j], mdps_angle_2=s2, lat_active=warm or L["lat"][j],
             cruise_enabled=L["cruise"][j], lane_prob_min=L["lp"][j], wiper=wm > 0, wiper_mode=wm,
             tx_rejected=rej or (not warm and L["rej"][j]), blinker=L["bl"][j], blinker_right=L["br"][j],
             cc_blinker_left=L["cbl"][j], cc_blinker_right=L["cbr"][j], cc_lc_active=L["lc"][j],
             lead_dist=None if lead < 0 else lead, lfa_state=0)
      m = s.lkas_alt()
      act = m["LKAS_ANGLE_ACTIVE"] == 2
      des, gain = float(m["ADAS_StrAnglReqVal"]), float(m["ADAS_ACIAnglTqRedcGainVal"]) if act else 0.0
      ok = True if pnd is None else pnd[2](m)
      rej = not ok
      if k >= 0:
        act_[k], des_[k], gain_[k], ok_[k], wheel_[k], s2_[k] = act, des, gain, ok, w, s2
        strict_[k] = (s._press_frames >= PRESS_DEBOUNCE_FRAMES or bool(cc.driver_pressed)
                      or (abs(tq) >= 120.0 and not cc.fr_falling))
        mzf_[k] = int(cc.mdps_zero_flags)
        if not ok:
          o["cls"][k] = ("envelope" if abs(int(round(s2 * 10.0))) > envelope_can(cc, v)
                         else "resync" if sat + 1 >= P.TX_GOVERNOR_RESYNC_FRAMES else "other")
        if state:
          o["st"].append(dict(cc.__dict__))
      if wl is None:
        # closed loop: the MDPS follows the bus angle by the message gain - a dropped frame moves nothing -, the driver
        # adds his own motion, and without authority the wheel runs back toward straight
        g = gain if (act and ok) else 0.0
        w += 0.07 * g * ((des - b) - w) + (0.0 if warm else L["kick"][j]) - 0.01 * (1.0 - g) * w
        w = min(max(w, -400.0), 400.0)
  finally:
    _X[0] = None
  o.update(act=np.array(act_, bool), des=np.array(des_, float), gain=np.array(gain_, float), ok=np.array(ok_, bool),
           wheel=np.array(wheel_, float), s2=np.array(s2_, float), strict=np.array(strict_, bool), mzf=np.array(mzf_, int))
  return o


@pytest.fixture(scope="module")
def base(panda):   # noqa: F811
  """the default scenarios, closed loop against the panda, once per module"""
  return {seed: (sc, run(sc, panda)) for seed, sc in ((seed, gen(seed)) for seed in SEEDS)}


def test_contract_every_frame_passive_or_accepted(base):
  frames = act = rejected = 0
  for seed, (sc, o) in base.items():
    bad = [(k, o["cls"][k]) for k in np.flatnonzero(~o["ok"]) if o["cls"][k] not in REJECT_ALLOWED]
    assert not bad, (seed, sc["profile"], bad[:5])
    # a dropped frame is an active one (a passive frame carries the measured angle: always accepted)
    assert o["act"][~o["ok"]].all(), seed
    frames += sc["n"]; act += int(o["act"].sum()); rejected += int((~o["ok"]).sum())
  assert act > 0.5 * frames and rejected <= 0.002 * frames, (frames, act, rejected)


def test_contract_scenarios_reach_the_hand_paths(base):
  # the generator is only worth its time while it reaches the strict frames, the rain stage, the shift and passive frames
  strict = sum(int((o["strict"] & o["act"]).sum()) for _, o in base.values())
  shift = sum(int((o["mzf"] != 0).sum()) for _, o in base.values())
  passive = sum(int((~o["act"]).sum()) for _, o in base.values())
  rain = sum(int((sc["wm"] > 0).sum()) for sc, _ in base.values())
  fed = sum(int(((sc["fade"] != 0.0) & o["act"]).sum()) for sc, o in base.values())
  assert strict > 1000 and shift > 1000 and passive > 100 and rain > 1000 and fed > 200, (strict, shift, passive, rain, fed)


@pytest.mark.parametrize("v_kph,sign", [(60, 1.0), (110, -1.0)])
def test_contract_at_the_envelope(panda, v_kph, sign):   # noqa: F811
  """the request far beyond the lateral-acceleration envelope, hands off, the wheel following (closed loop): the bus
  angle runs up to the governor's envelope, stays on it and comes back, every frame accepted. (The seeded scenarios
  above never ask for that much: without this the envelope half of the contract is not exercised.)"""
  n = 1000
  sc = quiet(n, v_kph, 0.0)
  env = envelope_can(Sim().cc, v_kph * KPH) / 10.0
  ramp = np.clip(np.arange(n) - 100, 0, 350) / 350.0 - np.clip(np.arange(n) - 750, 0, 200) / 200.0
  sc["cmd"] = sign * 1.6 * env * ramp
  o = run(sc, panda)
  assert o["ok"].all() and o["act"].all(), (int((~o["ok"]).sum()), sorted(set(o["cls"])))
  on_edge = np.abs(np.abs(o["des"]) - env) < 1e-9
  assert on_edge.sum() > 200 and (np.abs(o["des"]) <= env + 1e-9).all(), (int(on_edge.sum()), float(np.abs(o["des"]).max()), env)
  assert np.abs(o["wheel"]).max() > 0.9 * env and abs(o["wheel"][-1]) < 0.2 * env   # the wheel went there and came back


def _outside(v_kph, wheel, cmd, n_off=200, n=500, tq=0.0):
  sc = quiet(n, v_kph, cmd, wheel)
  sc["lat"][:n_off] = False
  sc["tq"][:] = tq
  return sc


@pytest.mark.parametrize("v_kph,wheel,cmd", [(100, 20.0, 10.0), (60, 45.0, 45.0)])
def test_reproA_engage_with_the_wheel_outside_the_envelope(panda, v_kph, wheel, cmd):   # noqa: F811
  sc = _outside(v_kph, wheel, cmd)
  o = run(sc, panda, wheel=sc["wheel_ol"])
  assert o["ok"].all(), int((~o["ok"]).sum())


def _held_outside(trig, tq=200.0, wheel_out=27.0, v_kph=80.0, hold=800):
  """the driver holds the wheel outside op's envelope (80 km/h: 23.0 deg) with a hand under the press threshold while
  op stays active with the request inside; `trig` is the one event that sets the governor's reference on the wheel"""
  n = 1800 + hold
  sc = quiet(n, v_kph, 15.0)
  w = np.full(n, 15.0)
  w[600:800] = np.linspace(15.0, wheel_out, 200); w[800:800 + hold] = wheel_out
  w[800 + hold:1000 + hold] = np.linspace(wheel_out, 15.0, 200)
  sc["wheel_ol"] = w
  sc["tq"][600:1000 + hold] = tq
  if trig == "rej":
    sc["rej"][1000] = True
  elif trig == "blip":
    sc["lat"][1000] = False
  return sc


@pytest.mark.parametrize("trig", ["rej", "blip"])
def test_reproB_reject_loop_while_the_wheel_is_held_outside(panda, trig):   # noqa: F811
  sc = _held_outside(trig, hold=200)
  o = run(sc, panda, wheel=sc["wheel_ol"])
  assert o["ok"].all(), int((~o["ok"]).sum())


def test_reject_loop_with_the_kill(panda):   # noqa: F811
  """the loop Phase 172 removes, in numbers, with its kill (TX_ENVELOPE_PASSIVE = False, the build before it): it lasts
  while the wheel is outside, every dropped frame is of the 'envelope' class, Phase 75e holds the gain at 0 from the
  third dropped frame in a row, and op is back within a second of the wheel coming back inside (no step: the gain climbs
  from 0). With the phase: no frame dropped, the frames after the loop the same."""
  sc = _held_outside("rej")
  with cfg(TX_ENVELOPE_PASSIVE=False):
    o = run(sc, panda, wheel=sc["wheel_ol"])
  bad = np.flatnonzero(~o["ok"])
  assert len(bad) == 665 and all(o["cls"][k] == "envelope" for k in bad)   # (665: as measured when the gap was found)
  assert int((o["gain"][bad] > 0.0).sum()) <= 2
  assert bad[0] == 1000 and bad[-1] < 1700 and o["ok"][1700:].all() and o["act"][1800:].all()
  after = o["gain"][bad[-1] + 1:bad[-1] + 40]
  assert after[0] <= 0.03 and (np.diff(after) <= 0.03 + 1e-9).all()
  on = run(sc, panda, wheel=sc["wheel_ol"])
  assert on["ok"].all() and not on["act"][bad].any() and not on["gain"][bad].any()
  rest = np.r_[0:bad[0], bad[-1] + 1:sc["n"]]
  assert np.array_equal(on["des"][rest], o["des"][rest]) and np.array_equal(on["gain"][rest], o["gain"][rest])
  # inside the envelope the same event costs one dropped frame (the realigned reference), not a loop, with or without
  sc = _held_outside("rej", wheel_out=22.0)
  for kill in (False, True):
    with cfg(TX_ENVELOPE_PASSIVE=not kill):
      assert int((~run(sc, panda, wheel=sc["wheel_ol"])["ok"]).sum()) <= 1


@pytest.fixture(scope="module")
def shipped(base):
  """the shipped build again, open loop on the wheel of the closed-loop run and without the reject feedback: a kill run
  on the same wheel differs from it by the kill only"""
  return {seed: run(base[seed][0], wheel=base[seed][1]["wheel"]) for seed in KILL_SEEDS}


def _strict_not_above(s, k, tag):
  """the strict-frame rule between a shipped run and a kill run on the same wheel: where both are active the shipped
  message gain and gain x |bus angle - wheel| (SAS frame and STEERING_ANGLE_2 frame) are not above the kill's, and no
  strict frame has the shipped build active with the killed one passive. Returns the number of frames compared."""
  both = s["act"] & k["act"] & s["strict"]
  dg = np.where(both, s["gain"] - k["gain"], 0.0)
  assert not (dg > 1e-9).any(), (tag, int(np.argmax(dg)), float(dg.max()))
  for ref in ("wheel", "s2"):
    f = np.where(both, s["gain"] * np.abs(s["des"] - s[ref]) - k["gain"] * np.abs(k["des"] - s[ref]), 0.0)
    assert not (f > FORCE_TOL).any(), (tag, ref, int(np.argmax(f)), float(f.max()))
  assert not (s["act"] & ~k["act"] & s["strict"]).any(), tag
  return int(both.sum())


# kills that change frames of the scenarios below, i.e. where the differential is a statement and not a run compared
# with itself (checked). VM_REJECT_ANCHOR is not among them: no physical scenario reaches the VM-reject passive (it has
# its own directed test, test_phase140), so its row only says the kill adds nothing on these scenarios.
KILL_LIVE = ("MDPS_ZERO_COMP", "HOLD_CLIMB_FREEZE", "EARLY_YIELD", "CURVE_YIELD", "RAIN_SLIP_HOLD", "RAIN_HOLD_RATCHET",
             "CMD_CATCHUP", "CORNER_PRETURN_OFF_WIRE")


def _slip_hold_scene(sign):
  """rain, a steady hand under the press threshold holding the wheel, the request moving out on the side controlsd
  holds (slipHoldSide): the rain stage keeps the wire from moving out there - the kill lets it move"""
  n = 900
  sc = quiet(n, 80.0, 0.0)
  sc["wm"][:] = 2
  sc["cmd"] = sign * 6.0 * np.clip(np.arange(n) - 300, 0, 200) / 200.0
  sc["hold"][250:700] = int(sign)
  sc["tq"][250:700] = -sign * 200.0
  return sc


def _changed(s, k):
  return int(((s["act"] != k["act"]) | (s["gain"] != k["gain"]) | (s["des"] != k["des"])).sum())


@pytest.fixture
def _before_phase203():
  """test_strict_frames_not_above_the_kill compares the shipped build with a build that has one feature killed. Phase 203 (the
  last step on the message: within 2 s of a press the gain goes to 0 while the chain's angle and the angle sent stand a
  degree or more beyond the wheel) follows the bus angle the steps before it sent, like Phase 182's cut: a run with another
  feature killed and Phase 203 on is no reference, it can be at 0 on a frame where the shipped build keeps its own gain.
  The kill runs are made with Phase 203 off; the shipped run, with it or without, is at most its own message without it.
  The step's own differential, on every frame, is in test_phase203.py"""
  saved = P.PULL_AWAY_CUT
  P.PULL_AWAY_CUT = False
  yield
  P.PULL_AWAY_CUT = saved


@pytest.mark.usefixtures("before_phase319")   # (Phase 319, later: compares two chains; the cap starts at the gain sent, so it differs too)
@pytest.mark.usefixtures("before_phase217")   # (Phase 217, later: the press floor held off - a digest / exact compare with an earlier build)
@pytest.mark.usefixtures("_before_phase203")
@pytest.mark.parametrize("name", list(KILLS))
def test_strict_frames_not_above_the_kill(base, shipped, name):
  both_n = changed = 0
  # (Phase 162's step is dry-only and the default kill seed is a rain scenario: the highway and city seeds as well; for
  # Phase 182 too, whose adds the rain seed hardly carries)
  seeds = tuple(dict.fromkeys(KILL_SEEDS + (14, 9))) if name in ("CMD_CATCHUP", "CORNER_PRETURN_OFF_WIRE") else KILL_SEEDS
  for seed in seeds:
    sc = base[seed][0]
    s = shipped[seed] if seed in shipped else run(sc, wheel=base[seed][1]["wheel"])
    if name == "CORNER_PRETURN_OFF_WIRE":
      with cfg(**KILLS[name]):
        k = run(sc, wheel=s["wheel"])
      both_n += _strict_not_above(s, k, (name, seed))
      changed += _changed(s, k)
      continue
    # Phase 182 is the last step on the message and its hand-onset gain cut follows the bus angle the steps before it
    # sent: a run with another feature killed and Phase 182 on is no reference. Each feature's own differential runs
    # with Phase 182 off on both sides, and the shipped build is compared with that kill run too (the strict-frame
    # rule against the build without both).
    with cfg(CORNER_PRETURN_OFF_WIRE=False):
      s0 = run(sc, wheel=s["wheel"])
      with cfg(**KILLS[name]):
        k = run(sc, wheel=s["wheel"])
    both_n += _strict_not_above(s0, k, (name, seed))
    _strict_not_above(s, k, (name, "shipped", seed))
    changed += _changed(s0, k)
  if name == "RAIN_SLIP_HOLD":   # (the seeded scenarios hardly hold a slip side under a hand: a directed one, both sides)
    for sign in (1, -1):
      sc = _slip_hold_scene(sign)
      s = run(sc, wheel=sc["wheel_ol"])
      with cfg(**KILLS[name]):
        k = run(sc, wheel=sc["wheel_ol"])
      both_n += _strict_not_above(s, k, (name, "hold", sign))
      changed += _changed(s, k)
  assert both_n > 300, (name, both_n)
  assert changed > 0 or name not in KILL_LIVE, f"{name}: the kill changes no frame here any more - pick scenarios that reach it"


def _reengage_with_hand(seed):
  """lateral off with a hand that armed the pre-138 values, on again with the hand still there: the P138 clone runs"""
  rng = np.random.default_rng(seed)
  n = 1200
  sc = quiet(n, float(rng.choice([60.0, 90.0])), 3.0)
  sc["wheel_ol"][:] = 1.0
  tq = float(rng.choice([-1, 1])) * float(rng.choice([200.0, 300.0, 400.0]))
  sc["tq"][200:900] = tq
  sc["lat"][400:600] = False
  sc["tq"][900:1000] = np.linspace(tq, 0.0, 100)
  return sc


def press_ceiling(v):
  """Phase 327: the most the message gain may be once a press has stood PRESS_SETTLED frames, by speed (m/s): the highest
  level any rule leaves under a pressed wheel - the hands-off yield floor of that speed, or the press floor's highest
  value - plus one gain step. From the constants, not from a run."""
  return max(float(np.interp(v / KPH, P.ACIGAIN_FLOOR_SPEEDS_KPH, P.ACIGAIN_HANDSOFF_FLOOR_V)),
             max(P.PRESS_FLOOR_RELEASE_V), max(P.PRESS_FLOOR_V)) + 0.004 + 1e-9


def _press_settled(sc):
  """frames whose raw torque has been above the press level for PRESS_SETTLED frames, no blinker or lane change on them
  or in the PRESS_FLOOR_BLINKER_FRAMES before (those frames carry their own message: the subject of Phase 326)"""
  hard, turn = np.abs(sc["tq"]) > P.ACIGAIN_PRESS_RAW_NM, sc["bl"] | sc["br"] | sc["cbl"] | sc["cbr"] | sc["lc"]
  n, m, run_p, since = sc["n"], np.zeros(sc["n"], bool), 0, 10 ** 6
  for k in range(n):
    run_p = run_p + 1 if hard[k] else 0
    since = 0 if turn[k] else since + 1
    m[k] = run_p >= PRESS_SETTLED and since > P.PRESS_FLOOR_BLINKER_FRAMES
  return m


def test_absolute_gain_ceiling_under_a_standing_press(base):
  """Phase 327. The strict-frame rule above compares two builds and holds the three newest steps off; this one is an
  absolute bound on the shipped configuration, with no fixture: under a press that has stood PRESS_SETTLED frames the
  message gain is at most press_ceiling(v). Not here: gain x |bus - wheel| (no constant bounds the gap a driver can
  open), and the frame-to-frame rule with blinker frames (Phase 326)."""
  assert (P.PRESS_FLOOR, P.GRAB_GAIN_FALL, P.PULL_AWAY_CUT) == (True, True, True)      # the shipped switches, none held off
  frames = 0
  for seed, (sc, o) in base.items():
    m = _press_settled(sc) & o["act"]
    over = np.flatnonzero(m & (o["gain"] > np.array([press_ceiling(v) for v in sc["v"]])))
    assert not len(over), (seed, sc["profile"], [(int(k), float(o["gain"][k]), float(sc["v"][k] / KPH), float(sc["tq"][k])) for k in over[:5]])
    frames += int(m.sum())
  assert frames >= 300
  # directed: a press that starts on a steady bend and stays, on op's side and against it, the wheel pulled a degree away
  for v_kph in (35.0, 70.0, 110.0):
    for tq in (360.0, 800.0):
      for side in (-1.0, 1.0):
        sc = quiet(450, v_kph, 2.0)
        sc["tq"][150:] = side * tq
        w = np.full(450, 2.0)
        w[150:190] = np.linspace(2.0, 2.0 + side, 40)
        w[190:] = 2.0 + side
        o = run(sc, wheel=w)
        m = _press_settled(sc)
        assert m.sum() == 300 - PRESS_SETTLED + 1 and o["gain"][m].max() <= press_ceiling(v_kph * KPH), (v_kph, tq, side, o["gain"][m].max())
        assert o["gain"][:150].min() > press_ceiling(v_kph * KPH)                      # (hands-off it steers above the bound)


def test_p138_shadow_kill_on_a_reengage_with_a_hand():
  ran = 0
  for seed in range(2 if not LONG else 4):
    sc = _reengage_with_hand(seed)
    s = run(sc, wheel=sc["wheel_ol"])
    ran += int(s["cc"].p138_frames)
    with cfg(P138_SHADOW=False):
      k = run(sc, wheel=sc["wheel_ol"])
    both = s["act"] & k["act"] & s["strict"]
    assert not (both & (s["gain"] > k["gain"] + 1e-9)).any(), seed
    f = np.where(both, s["gain"] * np.abs(s["des"] - s["wheel"]) - k["gain"] * np.abs(k["des"] - s["wheel"]), 0.0)
    assert not (f > FORCE_TOL).any(), (seed, float(f.max()))
  assert ran > 0, "the scenario no longer starts the P138 clone"


def _rain_pair(sc):
  dry = dict(sc, wm=np.zeros(sc["n"], int))
  r = run(sc, wheel=sc["wheel_ol"])
  d = run(dry, wheel=sc["wheel_ol"])
  both = r["act"] & d["act"] & r["strict"]
  return r, d, both


def _lag_hand(seed):
  """rain, a learned zero offset and steady hands under the press threshold: the dry run sits under the shift's lag cut"""
  sc = gen(seed, n=2000, profile="rain")
  sc["wm"][:] = 2
  sc["c_on"][:] = True
  sc["b"][:] = 1.2
  sc["c"][:] = 1.2
  return sc


RAIN_SEEDS = (4,) if not LONG else tuple(range(8))


def test_rain_above_dry_only_under_the_dry_lag_cut():
  # (seed 4 on the tree this was written on: rain above dry on 3 strict frames, by 0.024, all under the dry lag flag)
  both_n = flag_n = kill_n = 0
  for seed in RAIN_SEEDS:
    sc = _lag_hand(seed)
    # Phase 162: the trend catch-up step is a dry-only step on the bus angle (its own gain cut can be deep: a dry run
    # with it is no reference for the rain stage). The rain path never carries it - in rain mode the run is the same
    # with and without it - and the comparison below is against the dry path without it. Phase 182 (the pre-turn add
    # off the bus angle after every stage, rain or not; its hand-onset gain cut) is left out of the pair as well: its
    # own rule (strict frames at or below the run without it) is checked on the rain run and the dry run below.
    with cfg(CORNER_PRETURN_OFF_WIRE=False):
      r_on = run(sc, wheel=sc["wheel_ol"])
    r182 = run(sc, wheel=sc["wheel_ol"])
    with cfg(CMD_CATCHUP=False, CORNER_PRETURN_OFF_WIRE=False):
      r, d, both = _rain_pair(sc)
      # (rain mode is on from the 5 s wiper debounce: the runs are compared from frame 600)
      assert all(np.array_equal(r_on[key][600:], r[key][600:]) for key in ("act", "des", "gain")), seed
      over = both & (r["gain"] > d["gain"] + 1e-9)
      flag = (d["mzf"] & ccmod.MZF_HAND) != 0
      # rain above dry: only where the dry run carries the shift's hand / lag flag, and by a bounded amount
      assert not (over & ~flag).any(), seed
      assert not over.any() or float((r["gain"] - d["gain"])[over].max()) <= RAIN_OVER_DRY_MAX, seed
      with cfg(MDPS_ZERO_COMP=False):
        r0, d0, both0 = _rain_pair(sc)
      assert not (both0 & (r0["gain"] > d0["gain"] + 1e-9)).any(), seed
      # the same four runs are the shift against its kill where a hand meets a learned offset (the lag cut the seeded
      # scenarios of the kill differential above hardly reach): each run at or below its own no-shift build
      kill_n += _strict_not_above(r, r0, ("rain", seed)) + _strict_not_above(d, d0, ("dry", seed))
    # ... and the dry run WITH the steps is at or below the dry run without them on strict frames (their own rule), and
    # the rain run with Phase 182 at or below the rain run without it (Phase 162 never acts in rain mode)
    kill_n += _strict_not_above(run(dict(sc, wm=np.zeros(sc["n"], int)), wheel=sc["wheel_ol"]), d, ("dry step", seed))
    kill_n += _strict_not_above(r182, r_on, ("rain 182", seed))
    both_n += int(both.sum()); flag_n += int((both & flag).sum())
  # (totals, not per seed: single seeds of the long mode have under 100 strict frames)
  assert both_n > 300 and flag_n > 5 and kill_n > 600, (both_n, flag_n, kill_n)


def _snap(cc):
  d = {}
  for k, v in cc.__dict__.items():
    if k in LEAK_SKIP:
      continue
    if v is None or isinstance(v, (bool, int, float, str, tuple)):
      d[k] = v
    elif isinstance(v, collections.deque):
      d[k] = tuple(v)
    elif isinstance(v, list):
      d[k] = tuple(map(repr, v))
  return d


def _same(a, b):
  """equal, both NaN, or floats (also inside a history) within LEAK_EPS - a filter decayed to 1e-60 is 0"""
  if isinstance(a, tuple) and isinstance(b, tuple) and len(a) == len(b):
    return all(_same(x, y) for x, y in zip(a, b, strict=True))
  if isinstance(a, float) and isinstance(b, float) and not isinstance(a, bool):
    return a == b or (math.isnan(a) and math.isnan(b)) or abs(a - b) <= LEAK_EPS
  return type(a) is type(b) and a == b


def leak_pair(seed, n_hist=2000):
  """A = [a busy history][LEAK_OFF_FRAMES lateral off], B = [the same speeds, nothing happening][the same lateral off]
  on a fresh controller. Returns the two controllers' state at the end."""
  h = gen(1000 + seed, n=n_hist, profile=("highway", "city")[seed % 2])
  h["wm"][:] = 0; h["b"][:] = 0.0; h["c_on"][:] = False        # (rain and the zero offset have their own slow states)
  off = quiet(LEAK_OFF_FRAMES, float(h["v"][-1]) / KPH, 0.0, 0.0)
  off["lat"][:] = False
  a = quiet(0)
  for key in a:
    if isinstance(a[key], np.ndarray):
      a[key] = np.concatenate([h[key], off[key]])
  a["n"] = n_hist + LEAK_OFF_FRAMES
  a["wheel_ol"][n_hist:n_hist + 200] = np.linspace(float(h["wheel_ol"][-1]), 0.0, 200)
  b = quiet(a["n"])
  b["v"], b["lat"] = a["v"].copy(), np.r_[np.ones(n_hist, bool), np.zeros(LEAK_OFF_FRAMES, bool)]
  return _snap(run(a, wheel=a["wheel_ol"])["cc"]), _snap(run(b, wheel=b["wheel_ol"])["cc"])


@pytest.mark.parametrize("seed", [0] if not LONG else list(range(8)))
def test_lateral_off_leaves_nothing_behind(seed):
  sa, sb = leak_pair(seed)
  # (Phase 264: registers with their fresh value on the class, on the instance only once written)
  own = {k: getattr(ccmod.CarController, k) for k in ccmod._P264_LGL}
  sa, sb = {**own, **sa}, {**own, **sb}
  diff = sorted(k for k in set(sa) | set(sb) if k not in sa or k not in sb or not _same(sa[k], sb[k]))
  assert not [k for k in diff if k not in LEAK_ALLOWED], {k: (sa.get(k), sb.get(k)) for k in diff if k not in LEAK_ALLOWED}
  assert diff, "the history left nothing at all: the scenario no longer exercises the latches"
