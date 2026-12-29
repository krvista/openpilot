"""Phase 170 (report §202): dormant code and kill sub-switches removed, bit-identical.

Removed (each switched off or never shipped, or a sub-switch whose family keeps its main kill):
  LFA_HANDOFF (+ _ON_KPH / _OFF_KPH / _MAX_TRIES / _RESERVE, _lfa_handoff_on, lfa_handoff*)   Phase 96, off since route bb
  RAIN_LATCH (+ _HOLD_FRAMES, wiper_stale_frames, carstate wiper_mist_pulse)                    Phase 143, off since Phase 145
  CURVE_YIELD_CY160 (+ CURVE_YIELD_NM_CY160)                                                    Phase 144 fallback, never shipped
  LC_HOLD_TURN_GATE, LC_HOLD_TIMEOUT_RAMP (and the Phase 112 path without gate and Phase 122)  family kill: LC_HOLD = False
Part 2 (parking and rain here; controlsd in test_phase155 / 161):
  PARKING_V2_GPS_SIGNATURE, _GPS_CLEAR_ON_ROAD, _CRUISE_FRAMES (+ parking_cruise_frames), the kill values 0 of
  _GPS_SIG_MAX_M / _ENGAGE_ROAD_FRAMES / _ENGAGED_FRAMES                                      kills: PARKING_V2, _STALE_FRAMES
  RAIN_WIPER_MODE, RAIN_SLIP_HOLD_ROUND_IN, RAIN_FB_CLIMB, the RAIN_SLEW_JERK = 0.0 branch     main kill: RAIN_WIPER_ON_FRAMES

The scenarios below drive exactly the code these touched (the factory-LFA hold-off at low speed and at standstill, rain
mode on / off / stale with and without the lever field, lane-change holds and junction turns, curve pushes). Their
per-frame digests of every message the controller packs and the state that leaves it equal the base build d2e16f2463
(BASE, made by running digest() on that tree), at the shipped switches and with each remaining kill of the touched
families."""
import hashlib
import math

import pytest

from phase_tests.harness import Sim
from phase_tests.test_phase72 import FactoryLfa
from opendbc.car.hyundai import carcontroller as ccmod
from opendbc.car.hyundai.values import CarControllerParams as P

KPH = 1 / 3.6
STATE = ("steer_debug_flags", "guard_flags", "hand_flags", "gw_flags", "lat_passive_reason", "lat_passive_indicated",
         "tx_angle_last", "rain_w", "rain_active", "lc_on", "lc_cap", "ey_cap", "lfa_hold_wait", "lfa_hold_tries")

REMOVED_PARAMS = ("LFA_HANDOFF", "LFA_HANDOFF_ON_KPH", "LFA_HANDOFF_OFF_KPH", "LFA_HANDOFF_MAX_TRIES", "LFA_HANDOFF_RESERVE",
                  "RAIN_LATCH", "RAIN_LATCH_HOLD_FRAMES", "CURVE_YIELD_CY160", "CURVE_YIELD_NM_CY160", "LC_HOLD_TURN_GATE",
                  "LC_HOLD_TIMEOUT_RAMP")
REMOVED_STATE = ("lfa_handoff", "lfa_handoff_tries", "lfa_handoff_done", "wiper_stale_frames")

# digest() on the base build d2e16f2463 (main tree), per configuration (None = shipped)
BASE = {
  None: {
    "_lfa": "e726c2c3c6916a8bf48af0bbc72592571439def3977973f36a21c48457a554b5",
    "_rain": "d3db83fcc725f17afbf122800a492a4ecceac83c56d00df05b650229ed95cb81",
    "_lc": "c1f0d55c46589a91d4d4beb621ed504f01547edc2c164d51b0f6892abb7c0aad",
    "_curve": "4a8aeb21bc418b87f1acc09820f494c01ec95bd4273e55d40367fa2ecf4d75e0",
  },
  "LC_HOLD": {
    "_lfa": "e726c2c3c6916a8bf48af0bbc72592571439def3977973f36a21c48457a554b5",
    "_rain": "d3db83fcc725f17afbf122800a492a4ecceac83c56d00df05b650229ed95cb81",
    "_lc": "8f34f83d4325cb0367d029e1274232f9be2374202750aec50d116ad07ab9e824",
    "_curve": "4a8aeb21bc418b87f1acc09820f494c01ec95bd4273e55d40367fa2ecf4d75e0",
  },
  "CURVE_YIELD": {
    "_lfa": "e726c2c3c6916a8bf48af0bbc72592571439def3977973f36a21c48457a554b5",
    "_rain": "1d220a7392e583f820d5cbbfdcbcdd0a3a636b060b7d61e9478c05fc828acaeb",
    "_lc": "c1f0d55c46589a91d4d4beb621ed504f01547edc2c164d51b0f6892abb7c0aad",
    "_curve": "889fe1f380fac7a8e08894687dbed839ad966629ab6408f33ef7c251f7734be3",
  },
  "EARLY_YIELD": {
    "_lfa": "e726c2c3c6916a8bf48af0bbc72592571439def3977973f36a21c48457a554b5",
    "_rain": "73e9b369250baf103087dc5c08e0785b33b546562f67d2f254cd4f9099189475",
    "_lc": "b11911994b859d3b478e886887f11d1c8fc2e5f2d1353ef9b442432258ddc512",
    "_curve": "889fe1f380fac7a8e08894687dbed839ad966629ab6408f33ef7c251f7734be3",
  },
  "RAIN_WIPER_ON_FRAMES": {
    "_lfa": "e726c2c3c6916a8bf48af0bbc72592571439def3977973f36a21c48457a554b5",
    "_rain": "8b5cd7012aebf86bfae7fa36f9d1eb5c4f001d112056d65e6ed95ddc53a0f357",
    "_lc": "c1f0d55c46589a91d4d4beb621ed504f01547edc2c164d51b0f6892abb7c0aad",
    "_curve": "4a8aeb21bc418b87f1acc09820f494c01ec95bd4273e55d40367fa2ecf4d75e0",
  },
  "LC_HOLD_RETURN_S": {
    "_lfa": "e726c2c3c6916a8bf48af0bbc72592571439def3977973f36a21c48457a554b5",
    "_rain": "d3db83fcc725f17afbf122800a492a4ecceac83c56d00df05b650229ed95cb81",
    "_lc": "e79f7f1d41d4ac896c425d54e802a67b55b9d1f6ea88c811a8d24ce4cdc609d3",
    "_curve": "4a8aeb21bc418b87f1acc09820f494c01ec95bd4273e55d40367fa2ecf4d75e0",
  },
  "LC_HOLD_GAP_DEBOUNCE_FRAMES": {
    "_lfa": "e726c2c3c6916a8bf48af0bbc72592571439def3977973f36a21c48457a554b5",
    "_rain": "d3db83fcc725f17afbf122800a492a4ecceac83c56d00df05b650229ed95cb81",
    "_lc": "bd89016a5a48ba0a581edb9491e8cb05d58615cbd34ef26cdcf02c49537f8ee8",
    "_curve": "4a8aeb21bc418b87f1acc09820f494c01ec95bd4273e55d40367fa2ecf4d75e0",
  },
  "LC_HOLD_SOFT_ARM_NM": {
    "_lfa": "e726c2c3c6916a8bf48af0bbc72592571439def3977973f36a21c48457a554b5",
    "_rain": "d3db83fcc725f17afbf122800a492a4ecceac83c56d00df05b650229ed95cb81",
    "_lc": "b959adbd046bbd7c46bc9f5b24db832d54bddae4bb36e22ed2ef0a354b864d83",
    "_curve": "4a8aeb21bc418b87f1acc09820f494c01ec95bd4273e55d40367fa2ecf4d75e0",
  },
}
KILLS = {"RAIN_POSTFILTER": False, "RAIN_HOLD_RATCHET": False, "RAIN_SLIP_HOLD": False, "RAIN_CLIMB_SCALE": False,
         "RAIN_DRY_SHADOW": False, "LC_HOLD": False, "CURVE_YIELD": False, "EARLY_YIELD": False, "RAIN_WIPER_ON_FRAMES": 10**9,
         "LC_HOLD_RETURN_S": 0.0, "LC_HOLD_GAP_DEBOUNCE_FRAMES": 0, "LC_HOLD_SOFT_ARM_NM": 0.0,
         "PARKING_V2": False, "PARKING_V2_STALE_FRAMES": 0}
# part 2: the parking family (PARKING_V2_GPS_SIGNATURE, _GPS_CLEAR_ON_ROAD, _CRUISE_FRAMES and the kill values 0 of
# _GPS_SIG_MAX_M / _ENGAGE_ROAD_FRAMES / _ENGAGED_FRAMES removed): digest() of _park on the base build, per configuration
PARK_BASE = {
  None: "002dbe4dec6b890a02ecadf9f9cd0aa0a895d9581d43500a3d59b931772e980f",
  "PARKING_V2": "b58064de847e36cfa84ad466583f78c5247848748a9beb47c7cc8a5bb2e64824",
  "PARKING_V2_STALE_FRAMES": "c1514bcec3aa3a71085aea316b118f8db66e15cacb4ce0aaa19c1fc82d50a7a0",
}
# _rain2 on the base build: the rain family's sub-switches RAIN_WIPER_MODE / _SLIP_HOLD_ROUND_IN / _FB_CLIMB and the
# RAIN_SLEW_JERK = 0.0 branch removed; its remaining kills
RAIN2_BASE = {
  None: "eb5c1b8502b826df1db046b480a77c0c8eb7650776302ff8248ec60d639bbf4c",
  "RAIN_WIPER_ON_FRAMES": "ba376849e842b0928ab54a34aa20f724f55da77433ecccd3794c9e4bed67d515",
  "RAIN_POSTFILTER": "765a844eb64c198984e6b8a20a2810a381830bb1226f28962fb4c58d3d182189",
  "RAIN_HOLD_RATCHET": "52551dbf85178760c0eae0a38448fbb13e9c90bb35e3fb80f40bb5f4b297b610",
  "RAIN_SLIP_HOLD": "263c9d5c02d117812a1e7b015e86628f07b28e24f09e19dee40489cd4e42a607",
  "RAIN_CLIMB_SCALE": "698183c4df2152d80e85e9ae236c57e169e8630499e3ae307c4ce1d898c27471",
  "RAIN_DRY_SHADOW": "eb5c1b8502b826df1db046b480a77c0c8eb7650776302ff8248ec60d639bbf4c",
}
PARK_STATE = ("parking_mode_active", "parking_signature_seen", "parking_gps_sig", "parking_gps_only", "parking_engaged",
              "parking_engage_window", "parking_engaged_frames", "parking_road_frames", "parking_stale_frames",
              "parking_road_armed", "road_context", "parking_exit_frames", "dist_since_start")


@pytest.fixture
def _before_phase203():
  """the digests of test_rain_output_stage_identical_to_the_base_build are those of the build before Phase 203 (within 2 s of a
  press the message gain goes to 0 while the bus angle stands a degree or more beyond the wheel - the drives of the digests
  have such frames): held off on that test, its own tests are in test_phase203.py"""
  saved = P.PULL_AWAY_CUT
  P.PULL_AWAY_CUT = False
  yield
  P.PULL_AWAY_CUT = saved


def _frame(h, sim, extra=()):
  for name, bus, sig in sim.last_msgs:
    h.update(f"{name}|{bus}|".encode() + repr(sorted(sig.items())).encode())
  cc = sim.cc
  h.update(repr([getattr(cc, k, None) for k in STATE] + list(extra)).encode())


def _lfa(h):
  # the 72a hold-off below 20 km/h and at standstill (where Phase 96 would have switched the factory LFA on), MADS on
  # and off, with a press and with FAULT_LFA
  for mads in (True, False):
    sim, car = Sim(), FactoryLfa(state=2)
    sim.cc._cc_sp.mads.enabled = mads
    sp = [10.0] * 700 + [0.0] * 700 + [3.0] * 300 + [25.0] * 600 + [35.0] * 600 + [12.0] * 900
    for i, k in enumerate(sp):
      sim.step(v=k * KPH, lfa_state=car.state, pressed=(1500 <= i < 1600), fault_lfa=int(2600 <= i < 2700),
               standstill=(k == 0.0))
      _frame(h, sim, (car.state,))
      car.step(int(sim.lkas_alt()["LFA_BUTTON"]))


def _rain(h):
  # rain mode on (5 s), off (60 s debounce), stale, with and without the lever field (in LOW, mode 2, bit 0 reads 0: only
  # the Phase 147 lever input sees it), a hand on and off
  for mode in (None, 2):
    sim = Sim()
    for i in range(9000):
      on = 200 <= i < 1500 or 8000 <= i < 8600
      stale = 4000 <= i < 4300
      tq = 180.0 * math.sin(i / 40.0) if (i // 500) % 3 == 0 else 0.0
      sim.step(v=60 * KPH, tq=tq, wheel=2.0 * math.sin(i / 90.0), cmd=3.0 * math.sin(i / 70.0), wiper=on and mode is None,
               wiper_mode=(mode if on else 0) if mode is not None else None, wiper_stale=stale, cruise_enabled=True,
               lfa_state=0)
      _frame(h, sim)


def _lc(h):
  # lane changes (press and soft push toward the blinker), a blinker gap, a 6 s timeout, junction turns, a blinker on
  # below 30 km/h, a big wheel before the arm
  def scen(kind, i):
    v, tq, wheel, bl, br = 80.0, 0.0, 0.0, False, False
    if kind == "change":
      tq = 420.0 if 300 <= i < 340 else (150.0 if 340 <= i < 700 else 0.0)
      bl = 330 <= i < 610 or 640 <= i < 900
    elif kind == "soft":
      tq = 230.0 if 300 <= i < 500 else 0.0
      bl = 280 <= i < 700
    elif kind == "timeout":
      tq = 420.0 if 300 <= i < 340 else 80.0
      bl = 310 <= i < 1300
    elif kind == "turn":
      v = 22.0 if i < 600 else 40.0
      tq = 420.0 if 300 <= i < 340 else 0.0
      wheel = 120.0 * math.sin(math.pi * min(max(i - 320, 0), 300) / 300.0)
      br = 280 <= i < 650
    elif kind == "slow":                # the blinker comes on at 25 km/h, the push follows at 40 km/h
      v = 25.0 if i < 320 else 40.0
      tq = 420.0 if 330 <= i < 370 else 0.0
      bl = 290 <= i < 600
    elif kind == "wheel":
      wheel = 45.0 if 100 <= i < 250 else 0.0
      tq = 420.0 if 300 <= i < 340 else 0.0
      bl = 290 <= i < 600
    return v, tq, wheel, bl, br
  for kind in ("change", "soft", "timeout", "turn", "slow", "wheel"):
    sim = Sim()
    for i in range(1600):
      v, tq, wheel, bl, br = scen(kind, i)
      sim.step(v=v * KPH, tq=tq, wheel=wheel, cmd=0.0, cruise_enabled=True, lfa_state=0, blinker=bl, blinker_right=br,
               pressed=tq >= 300.0)
      _frame(h, sim)


def _curve(h):
  # pushes out of and into op's curve (Phase 144 curve yield), ACC and MADS-only
  for cmd, sgn, cru in ((8.0, -1.0, True), (8.0, 1.0, True), (-8.0, 1.0, False), (6.0, -1.0, False)):
    sim = Sim()
    sim.cc._cc_sp.mads.enabled = not cru
    for i in range(1200):
      a = 0.0 if i < 300 else min(320.0, (i - 300) * 1.5) if i < 800 else 0.0
      sim.step(v=60 * KPH, tq=sgn * a, wheel=cmd * 0.9, cmd=cmd, cruise_enabled=cru, lfa_state=0)
      _frame(h, sim)


def _park(h):
  # the parking latch at the shipped switches: cold start without a GPS fix (released after 300 m), a start above
  # 30 km/h without a fix (the sign is spent after 3 s), departures from P with cruise / MADS engaged (the 0.3 s window
  # on a marked road, the faint-lane release of an engaged latch), cruise held on a straight wheel in a car park (no
  # release: the Phase 76 rule is gone), a stale road latch after a long stop (Phase 116) and a reverse / big-wheel latch
  def run(steps, sim=None):
    sim = sim if sim is not None else Sim()
    for n, kw in steps:
      kw = dict(kw)
      mads = kw.pop("mads", None)
      kw.setdefault("cmd", kw.get("wheel", 0.0))
      for _ in range(n):
        if mads is not None:
          sim.cc._cc_sp.mads.enabled = mads
        sim.step(**kw)
        _frame(h, sim, [getattr(sim.cc, k, None) for k in PARK_STATE])
    return sim
  K = KPH
  run([(6000, dict(v=20 * K, gps_fix_seen=False)), (600, dict(v=10 * K, gps_fix_seen=False))])
  run([(320, dict(v=50 * K, gps_fix_seen=False)), (600, dict(v=12 * K, gps_fix_seen=False)),
       (320, dict(v=12 * K, wheel=305.0, gps_fix_seen=False))])
  run([(200, dict(v=50 * K, gps_fix_seen=False)), (320, dict(v=12 * K, gps_fix_seen=False))])
  park = [(400, dict(v=0.0, gear='park')), (200, dict(v=18 * K))]
  run(park + [(150, dict(v=19 * K, cruise_enabled=True)), (10, dict(v=19 * K)), (40, dict(v=19 * K, lane_prob_min=0.7))])
  run(park + [(5, dict(v=19 * K, mads=True)), (40, dict(v=19 * K, mads=True, lane_prob_min=0.7))])
  run(park + [(5, dict(v=19 * K, cruise_enabled=True)), (1000, dict(v=19 * K, cruise_enabled=True)),
              (320, dict(v=19 * K, cruise_enabled=True, lane_prob_min=0.7))])
  run(park + [(20, dict(v=4 * K, cruise_enabled=True)), (2000, dict(v=4 * K)), (200, dict(v=18 * K, lane_prob_min=0.35))])
  run([(20, dict(v=12 * K, cruise_enabled=True)), (320, dict(v=12 * K, wheel=305.0)),
       (150, dict(v=18 * K, lane_prob_min=0.35))])
  run([(100, dict(v=40 * K)), (320, dict(v=12 * K, wheel=305.0)), (400, dict(v=18 * K, cruise_enabled=True)),
       (320, dict(v=35 * K, cruise_enabled=True))])
  run([(1500, dict(v=45 * K, mads=True)), (400, dict(v=2 * K, wheel=-330.0, mads=True)),
       (6100, dict(v=0.0, wheel=4.0, mads=True)), (400, dict(v=25 * K, lane_prob_min=0.2, mads=True))])
  run([(300, dict(v=3 * K, gear='reverse')), (300, dict(v=8 * K)), (400, dict(v=22 * K, lane_prob_min=0.6))])


def _rain2(h):
  # part 2: the rain output stage in rain mode from the LOW lever position (the lever field), at 80 and 40 km/h: wire
  # swings and steps (the jerk slew and the panda-window fallback with its gain climb-back), slip holds on either side
  # with and without a hand (the inward rounding), hands holding against op (the hold ratchet), rejected frames
  for v_kph, rej in ((80.0, False), (40.0, True)):
    sim = Sim()
    wheel = 0.0
    for i in range(7000):
      cmd = 6.0 * math.sin(i / 60.0) + (9.0 if (i // 700) % 2 else -9.0) * (i >= 1400)
      hand = (i // 450) % 4 == 1
      tq = (200.0 if cmd < wheel else -200.0) if hand else 0.0
      side = 1 if 2600 <= i < 3300 else (-1 if 4500 <= i < 5000 else 0)
      wheel += 0.08 * (cmd - wheel) if not hand else 0.0
      sim.step(v=v_kph * KPH, tq=tq, wheel=wheel, cmd=cmd, wiper_mode=2, cruise_enabled=True, lfa_state=0,
               slip_hold_side=side, tx_rejected=rej and i % 97 == 0)
      cc = sim.cc
      _frame(h, sim, [cc.rpf_sent, cc.rpf_gcap, cc.slip_hold, cc.rpf_on, cc.rpf_fb, cc.rpf_hold_bound])


FNS = (_lfa, _rain, _lc, _curve, _park, _rain2)


def digest(kill=None, fns=FNS):
  # pinned against the road build d2e16f2463 (BASE, RAIN2_BASE): the switches of Phases 162, 172 and 176, which ship in the
  # same build and change messages in these scenarios, are held off (each is pinned by its own tests)
  keep = {k: getattr(P, k) for k in tuple(KILLS) + ("CMD_CATCHUP", "TX_ENVELOPE_PASSIVE", "ACCEL_YIELD_CURVE_KEEP")}
  P.CMD_CATCHUP, P.TX_ENVELOPE_PASSIVE, P.ACCEL_YIELD_CURVE_KEEP = False, False, False
  if kill is not None:
    setattr(P, kill, KILLS[kill])
  try:
    out = {}
    for fn in fns:
      h = hashlib.sha256()
      fn(h)
      out[fn.__name__] = h.hexdigest()
    return out
  finally:
    for k, v in keep.items():
      setattr(P, k, v)


def test_removed_names_are_gone():
  for k in REMOVED_PARAMS:
    assert not hasattr(P, k), k
  cc = Sim().cc
  for k in REMOVED_STATE:
    assert not hasattr(cc, k), k
  assert not hasattr(ccmod.CarController, "_lfa_handoff_on")


def test_remaining_kills_and_values():
  # the family kills that stay (STEERING_RULES section 9), at their shipped positions
  assert P.LC_HOLD is True and P.CURVE_YIELD is True and P.EARLY_YIELD is True and P.RAIN_WIPER_ON_FRAMES == 500
  assert P.LC_HOLD_RETURN_S == 0.8 and P.LC_HOLD_GAP_DEBOUNCE_FRAMES == 50 and P.LC_HOLD_FLOOR_FRAC == 0.0
  assert P.LC_HOLD_SOFT_ARM_NM == 150.0 and P.CURVE_YIELD_NM == [130.0, 400.0] and P.CURVE_YIELD_ONSET_FRAMES == 8
  assert P.RAIN_POSTFILTER is True and P.LFA_HOLD_OFF_CONFIRM_FRAMES == 30


@pytest.mark.usefixtures("before_phase319")   # (Phase 319, later: digests of an earlier build over drives with sudden grabs)
@pytest.mark.usefixtures("before_phase215")   # (Phase 215, later: the raw-torque leg of the strict frame held at 120 Nm, the rule this test pins)
@pytest.mark.usefixtures("before_phase204")   # (Phase 204, later: the count-form freeze cap held off)
@pytest.mark.usefixtures("before_phase264")   # (Phase 264, later: digests of earlier builds over drives with a let-go under a blinker)
@pytest.mark.parametrize("kill", [k for k in (None, *KILLS) if k in BASE])
def test_identical_to_the_base_build(kill):
  assert digest(kill, (_lfa, _rain, _lc, _curve)) == BASE[kill]


@pytest.mark.usefixtures("before_phase325")   # (Phase 325, later: digests of an earlier build over drives with let-gos)
@pytest.mark.usefixtures("before_phase319")   # (Phase 319, later: digests of an earlier build over drives with sudden grabs)
@pytest.mark.usefixtures("before_phase217")   # (Phase 217, later: the press floor held off - a digest / exact compare with an earlier build)
@pytest.mark.usefixtures("_before_phase203")
@pytest.mark.parametrize("kill", list(RAIN2_BASE))
def test_rain_output_stage_identical_to_the_base_build(kill):
  assert digest(kill, (_rain2,))["_rain2"] == RAIN2_BASE[kill]


@pytest.mark.parametrize("kill", list(PARK_BASE))
def test_parking_identical_to_the_base_build(kill):
  assert digest(kill, (_park,))["_park"] == PARK_BASE[kill]


def test_rain_sub_switches_are_gone():
  # part 2: the wiper lever field's kill (bit 0 only), the slip-hold inward rounding's and the fallback climb-back's kills
  for k in ("RAIN_WIPER_MODE", "RAIN_SLIP_HOLD_ROUND_IN", "RAIN_FB_CLIMB"):
    assert not hasattr(P, k), k
  assert P.RAIN_WIPER_ON_FRAMES == 500 and P.RAIN_POSTFILTER is True and P.RAIN_HOLD_RATCHET is True   # kills that stay
  assert P.RAIN_SLIP_HOLD is True and P.RAIN_CLIMB_SCALE is True and P.RAIN_DRY_SHADOW is True and P.RAIN_SLEW_JERK == 2.0


def test_parking_sub_switches_are_gone():
  for k in ("PARKING_V2_GPS_SIGNATURE", "PARKING_V2_GPS_CLEAR_ON_ROAD", "PARKING_V2_CRUISE_FRAMES"):
    assert not hasattr(P, k), k
  assert not hasattr(Sim().cc, "parking_cruise_frames")
  assert P.PARKING_V2 is True and P.PARKING_V2_STALE_FRAMES == 300   # the two kills that stay (STEERING_RULES section 9)
  assert (P.PARKING_V2_GPS_SIG_MAX_M, P.PARKING_V2_ENGAGE_ROAD_FRAMES, P.PARKING_V2_ENGAGED_FRAMES) == (300.0, 30, 100)


def test_slew_off_value_in_the_rule_book():
  # part 2 removed the RAIN_SLEW_JERK = 0.0 branch: 0.0 now blends the jerk down to 0 at rain_w 1, so the sent angle
  # cannot move away from the wheel at all in heavy rain. The rule book must name 10.0 (the blend never falls below
  # RAIN_SLEW_OFF_JERK) as the slew's off value everywhere, also in its section 6 advice.
  import os
  import re
  root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
  with open(os.path.join(root, "tools/i6nv3_bench/STEERING_RULES.md"), encoding="utf-8") as f:
    rules = f.read()
  assert not re.search(r"`RAIN_SLEW_JERK\s*=\s*0(\.0*)?`", rules)
  sec6, sec9 = rules[rules.index("## 6."):rules.index("## 7.")], rules[rules.index("## 9."):rules.index("## 10.")]
  assert "`RAIN_SLEW_JERK = 10.0`" in sec6 and "`RAIN_SLEW_JERK = 10.0`" in sec9
  assert P.ANGLE_LIMITS.MAX_LATERAL_JERK >= P.RAIN_SLEW_OFF_JERK   # 10.0 (>= the dry jerk) blends to >= the off level
  cc = Sim().cc
  cc.rain_w = 1.0
  cc.rpf_sent, cc.rpf_diff, cc.rpf_f = 0.0, True, None
  keep = P.RAIN_SLEW_JERK
  try:
    for sj, want in ((10.0, 3.0), (0.0, 0.0)):   # off: the normal wire at once; 0.0: no motion away from the wheel
      P.RAIN_SLEW_JERK = sj
      cc.rpf_sent, cc.rpf_diff, cc.rpf_f = 0.0, True, None
      out, _ = cc._rain_wire_filter(3.0, 0.8, 0.0, (20, 5000, 0), 0, False, True, 100 / 3.6, 0, False)
      assert out == want, sj
    P.RAIN_SLEW_JERK = keep                        # shipped 2.0: the slew also acts in light rain (blend 3.11 at rain_w 0.3)
    cc.rain_w = 0.3
    cc.rpf_sent, cc.rpf_diff, cc.rpf_f = 0.0, True, None
    out, _ = cc._rain_wire_filter(3.0, 0.8, 0.0, (20, 5000, 0), 0, False, True, 100 / 3.6, 0, False)
    assert 0.0 < out < 1.0
  finally:
    P.RAIN_SLEW_JERK = keep
