"""Phase 155 (12-17, t216, report §191): MDPS zero-offset wire compensation (1) and the lane-centre integral (2).

Route e5 (b +0.99 deg) sat ~1 deg of wheel right of op's request: the MDPS closes on its own angle STEERING_ANGLE_2 =
SAS + b. SIGN: b = STEERING_ANGLE_2 - steeringAngleDeg + twist x torque, and the bus angle = the normal wire + c with
c ~ +b (+ = left), so that the MDPS-frame angle equals op's SAS-frame request (the brief's 'wire - b' is reversed for
this definition of b).

(1) opendbc hyundai mdps_zero.py MdpsZeroFast (per CarState instance = per ignition; never carried over) ->
    CarState.mdps_zero_fast -> carcontroller._mdps_zero_comp (the last step before the message). Hands off: 0.1-deg
    steps toward c. Under a hand only the part of the shift that moves the bus toward the wheel in both frames (SAS and
    STEERING_ANGLE_2) is kept; strict frames at once (gain lowered by the force ratio when the panda window lags).
    Passive frames send STEERING_ANGLE_2 exactly. Kill: MDPS_ZERO_COMP = False (= Phase 153 bit for bit).
(2) controlsd: I_out = clip(I_free + I_b, LANE_CENTER_I_CAP 0.45e-3), I_free capped at HEAD's 0.30e-3, I_b = Kd(v) x
    (mdpsZeroFastDeg - mdpsZeroCompDeg) (0 while the wire applies c), transfer of I_free when the corrected b moves (never
    past 0), hold across short high-speed lateral-off gaps. Kills: LANE_CENTER_I_CAP = LANE_CENTER_I_CAP_FREE = 0.30e-3,
    LANE_CENTER_I_FF_B / _TRANSFER / _HOLD = False."""
import hashlib
import math
import types

import numpy as np
import pytest

from phase_tests.harness import Sim
from phase_tests.harness_noncontrol import FakeParams  # noqa: F401 (stub install side effect)
from phase_tests.test_phase148 import KPH, _trace, cfg, src
from opendbc.car.hyundai import carcontroller as ccmod
from opendbc.car.hyundai.values import CarControllerParams as P
import openpilot.selfdrive.controls.controlsd as cd

# sha256 of test_phase148._trace() on the main tree h2 2502518b4 (Phase 153 default)
P153_DIGEST = "5a2218b926f4fb205b701522634994113916d32078b84ff63d227fdefdc48542"
# sha256 of _trace_mz() below on h2 2502518b4 (HEAD ignores CS.mdps_zero_fast; STEERING_ANGLE_2 = wheel + b as input)
P153_MZ_DIGEST = "2514d53650e094ef2e813a636ae2e3125a5ba75fb0190979b34b7973025e4ea7"
P156_MZ_DIGEST = "d0f7bb55c665923acad02c115d3456b4c74fc72cc51b8464159c57d2c6549dbe"   # shipped on, PREFADE 60, Phase 154 kills

_MZ = [None]


class _MzCC(ccmod.CarController):
  """the real controller; CarState.mdps_zero_fast (the fast learner's output) set from the scenario"""
  def create_canfd_msgs(self, *a, **kw):
    for x in a:
      if hasattr(x, "lkas_alt_cam_msg") and _MZ[0] is not None:
        x.mdps_zero_fast = _MZ[0]
    return super().create_canfd_msgs(*a, **kw)


def run(sc, c=0.6, b=0.6, on=True):
  """per frame (active, bus angle, message gain, guard flags, shift (CAN units)); STEERING_ANGLE_2 = wheel + b
  (on: values.py MDPS_ZERO_COMP for this run - shipped False since review r1, the tests drive the switched-on path)"""
  with cfg(MDPS_ZERO_COMP=on):
    return _run(sc, c, b)


def _run(sc, c, b):
  s = Sim()
  s.cc.__class__ = _MzCC
  out = []
  try:
    for k in range(len(sc['tq'])):
      cc_ = sc['c'][k] if 'c' in sc else c
      _MZ[0] = (float(cc_), float(cc_), 30)
      w = float(sc['wheel'][k])
      s.step(v=sc['v'] * KPH, tq=float(sc['tq'][k]), wheel=w, cmd=float(sc['cmd'][k]), mdps_angle_2=w + b,
             lat_active=bool(sc['lat'][k]), cruise_enabled=True, lane_prob_min=1.0,
             tx_rejected=bool(sc['rej'][k]) if 'rej' in sc else False)
      m = s.lkas_alt()
      out.append((int(m['LKAS_ANGLE_ACTIVE']), float(m['ADAS_StrAnglReqVal']), float(m['ADAS_ACIAnglTqRedcGainVal']),
                  int(getattr(s.cc, 'mdps_zero_flags', 0)), int(getattr(s.cc, 'mzc_bus_c', 0)),
                  int(getattr(s.cc, 'guard_flags', 0))))
  finally:
    _MZ[0] = None
  return out


def sc_(n=900, v_kph=60.0, cmd=2.0, wheel=2.0, tq=0.0, start=10 ** 6, length=0, ramp=0, lat=None):
  t = np.zeros(n)
  t[start:start + length] = tq
  if ramp:
    t[start + length:start + length + ramp] = np.linspace(tq, 0.0, ramp)
  la = np.ones(n, bool) if lat is None else lat
  return dict(v=v_kph, cmd=np.full(n, cmd), wheel=np.full(n, wheel), tq=t, lat=la)


def fuzz(seed, n=3000, b=0.8):
  rng = np.random.default_rng(seed)
  tq = np.zeros(n)
  k = 0
  while k < n:
    ln = int(rng.integers(20, 300))
    if int(rng.integers(0, 4)) in (1, 2):
      tq[k:k + ln] = rng.choice([-1, 1]) * rng.choice([40, 70, 100, 130, 200, 300, 400])
    k += ln + int(rng.integers(0, 200))
  i = np.arange(n)
  lat = np.ones(n, bool)
  lat[int(n * 0.4):int(n * 0.45)] = False
  return dict(v=float(rng.uniform(25, 110)), tq=tq, lat=lat, cmd=4.0 * np.sin(i / rng.uniform(80, 300)) + rng.uniform(-2, 2),
              wheel=3.0 * np.sin(i / rng.uniform(90, 300)), c=np.clip(np.cumsum(rng.normal(0, 0.02, n)) + b, -1.6, 1.6),
              rej=rng.random(n) < 0.002)


def _trace_mz():
  h = hashlib.sha256()
  for sc, b in ((sc_(), 0.6), (sc_(tq=-300.0, start=300, length=200, ramp=30), 0.6), (sc_(cmd=-3.0, wheel=-1.0), -0.5),
                (fuzz(1), 0.8), (fuzz(2, b=-0.6), -0.6), (fuzz(3, b=1.2), 1.2)):
    for r in run(sc, b=b, on=P.MDPS_ZERO_COMP):   # (the switch as it stands)
      h.update(b"%d,%.4f,%.4f;" % r[:3])
  return h.hexdigest()


def pair(sc, b=0.6, c=None):
  """(comp rows, kill rows) of the same scenario"""
  c = b if c is None else c
  ref = run(sc, c=c, b=b, on=False)
  return run(sc, c=c, b=b), ref


# ====================================================================== constants / kill switches
def test_constants():
  assert P.MDPS_ZERO_COMP is True                      # Phase 156: shipped on (owner 12-18; review r1 had it off)
  assert P.MDPS_ZERO_FAST_LEARN is True and P.MDPS_ZERO_FAST_ACT is True
  assert P.MDPS_ZERO_COMP_MAX_DEG == 1.5 and P.MDPS_ZERO_COMP_HAND_NM == P.HAND_ON_NM == 60.0
  assert (P.MDPS_ZERO_COMP_HYST_DEG, P.MDPS_ZERO_COMP_STEP_FRAMES, P.MDPS_ZERO_COMP_DOWN_DEG) == (0.07, 10, 0.1)
  assert P.MDPS_ZERO_COMP_HYST_OUT_DEG == 0.10
  assert P.MDPS_ZERO_COMP_PREFADE_NM == 60.0           # Phase 156 (review r1 default 35)
  assert P.MDPS_ZERO_FAST_ACT_W_N == (100, 600) and P.MDPS_ZERO_FAST_MIN_BLOCKS == 5
  assert P.ACIGAIN_PRESS_RAW_NM == 350.0 and P.FAST_RETURN_TOP_NM == 280.0   # press thresholds unchanged
  assert cd.LANE_CENTER_I_CAP == 0.45e-3 and cd.LANE_CENTER_I_CAP_FREE == 0.30e-3 and cd.LANE_CENTER_KI == 0.06e-3
  assert not cd.LANE_CENTER_I_FF_B                     # review r1: shipped off (see controlsd.py)
  assert not cd.LANE_CENTER_I_TRANSFER and not cd.LANE_CENTER_I_HOLD and not cd.LANE_CENTER_I_HOLD_STOP   # review r2: off
  assert not cd.LANE_CENTER_I_CAP_WIDEN and cd.LANE_CENTER_I_HAND_HEAD   # Phase 156: off (controlsd = HEAD)
  assert (cd.LANE_CENTER_I_HAND_NM, cd.LANE_CENTER_I_HAND_BLEND_S) == (60.0, 1.5)
  assert (cd.LANE_CENTER_I_HOLD_GAP_S, cd.LANE_CENTER_I_HOLD_MIN_KPH) == (10.0, 30.0)


def test_kill_is_head(monkeypatch):
  monkeypatch.setattr(P, "CMD_CATCHUP", False)   # Phase 162 (later): one 0.1-deg step on the bus angle on a confirmed trend
  # (integrated with Phase 154: its digests are of Phase 153, so they are checked with the Phase 154 kills; Phase 154's
  # own tests check its digest). Phase 156: shipped ON; the kill MDPS_ZERO_COMP = False = Phase 153 / 154.
  from phase_tests.test_phase153 import P153_KILL
  with cfg(**P153_KILL):
    with cfg(MDPS_ZERO_COMP=False):
      assert _trace() == P153_DIGEST                 # kill: = Phase 153
      assert _trace_mz() == P153_MZ_DIGEST           # kill, offset fed + STEERING_ANGLE_2 offset: = HEAD
    assert _trace() == P153_DIGEST                   # shipped (on), no learned offset fed: identical
    with cfg(MDPS_ZERO_COMP_HAND_DEBOUNCE=0):        # (Phase 158 kill; test_phase158 checks the shipped digest)
      assert _trace_mz() == P156_MZ_DIGEST           # shipped (on): the switch acts
  with cfg(MDPS_ZERO_COMP=False):
    off = _trace_mz()
  assert _trace_mz() != off                          # with Phase 154 too: the switch acts


# ====================================================================== sign and hands-off behaviour
@pytest.mark.parametrize("b", [0.6, -0.5, 1.0])
def test_sign_bus_is_wire_plus_b(b):
  """b > 0 (STEERING_ANGLE_2 left of the SAS) -> the bus goes left of the wire by b, on the 0.1 grid"""
  new, ref = pair(sc_(), b=b)
  assert new[-1][0] == ref[-1][0] == 2
  assert new[-1][1] - ref[-1][1] == pytest.approx(round(b * 10) / 10, abs=1e-6)
  assert new[-1][4] == round(b * 10)
  # steps: one 0.1 step per MDPS_ZERO_COMP_STEP_FRAMES, never faster
  k = np.array([r[4] for r in new])
  ch = np.flatnonzero(np.diff(k))
  assert (np.abs(np.diff(k)) <= 1).all() and (np.diff(ch) >= P.MDPS_ZERO_COMP_STEP_FRAMES).all()
  # the MDPS-frame angle the wire asks for = bus - b equals op's SAS-frame request within the grid
  assert abs((new[-1][1] - b) - ref[-1][1]) <= 0.05 + 1e-6


def test_small_target_hysteresis_and_clip():
  for c in (0.06, 0.09):                               # |c| < MDPS_ZERO_COMP_HYST_OUT_DEG (0.1): no step away from 0
    new, ref = pair(sc_(), b=0.0, c=c)
    assert all(r[4] == 0 for r in new) and [r[:3] for r in new] == [r[:3] for r in ref]
  new, _ = pair(sc_(), b=0.0, c=0.1)
  assert new[-1][4] == 1
  n = 900
  sc = sc_(n=n)
  sc['c'] = np.r_[np.full(300, 0.25), np.full(n - 300, 0.12)]   # 0.25 -> 2 steps; 0.12: back to 1 (0.08 >= 0.07)
  new, _ = pair(sc, b=0.0)
  assert new[299][4] == 2 and new[-1][4] == 1
  sc['c'] = np.r_[np.full(300, 0.25), np.full(n - 300, 0.15)]   # 0.15: stays at 2 (0.05 < 0.07), no chatter
  new, _ = pair(sc, b=0.0)
  assert new[-1][4] == 2
  new, _ = pair(sc_(), b=0.0, c=3.0)                   # clipped to MDPS_ZERO_COMP_MAX_DEG
  assert max(abs(r[4]) for r in new) == 15


def test_passive_frames_send_steering_angle_2_exactly():
  lat = np.ones(900, bool)
  lat[500:700] = False
  new, ref = pair(sc_(lat=lat, cmd=2.0, wheel=1.3), b=0.7)
  for k in range(505, 700):
    assert new[k][0] != 2 and new[k][1] == pytest.approx(ref[k][1], abs=1e-6) == pytest.approx(1.3 + 0.7, abs=0.051)
  # review r2: no shift is kept through the passive gap (telemetry reads 0); the engagement ramps it in again from 0,
  # 0.1 deg per step, and the first active frame steps from the bus angle sent last (STEERING_ANGLE_2)
  assert new[499][4] == 7 and all(new[k][4] == 0 for k in range(500, 700)) and new[700][4] in (0, 1)
  assert all(abs(new[k + 1][4] - new[k][4]) <= 1 for k in range(700, 899)) and new[-1][4] == 7
  assert abs(new[700][1] - new[699][1]) <= abs(ref[700][1] - ref[699][1]) + 0.1 + 1e-6


# ====================================================================== hands (strict-frame principle)
LAG = []


def _gap_ok(new, ref, wheel, s2, k):
  """gain and gain x gap never above the wire without the shift in both frames; |bus - wheel| too, except in a
  governor-lag frame (the panda window could not take the shift off in one frame: MZF_HAND set, gain lowered)"""
  bus, wire = new[k][1], ref[k][1]
  force = (new[k][2] <= ref[k][2] + 1e-9
           and new[k][2] * abs(bus - wheel) <= ref[k][2] * abs(wire - wheel) + 1e-6
           and new[k][2] * abs(bus - s2) <= ref[k][2] * abs(wire - s2) + 1e-6)
  gap = abs(bus - wheel) <= abs(wire - wheel) + 1e-6 and abs(bus - s2) <= abs(wire - s2) + 1e-6
  if force and not gap and new[k][3] & ccmod.MZF_HAND and new[k][2] < ref[k][2] - 1e-9:
    LAG.append(k)
    return True
  return force and gap


@pytest.mark.parametrize("b,cmd,wheel,tq", [(0.8, 3.0, 1.0, -300.0), (0.8, 1.0, 3.0, 300.0), (-0.6, 2.0, 0.0, -260.0),
                                            (1.2, -2.0, 0.5, 400.0), (0.8, 3.0, 2.95, -300.0)])
def test_strict_frames_never_more_than_head(b, cmd, wheel, tq):
  """a strict hand (raw >= FAST_RETURN_NM steady / EPS flag): |bus - wheel| (SAS and STEERING_ANGLE_2), gain and
  gain x gap never above the wire without the shift, from the first strict frame"""
  sc = sc_(cmd=cmd, wheel=wheel, tq=tq, start=400, length=300, ramp=40)
  new, ref = pair(sc, b=b)
  assert new[399][4] == round(b * 10)                  # fully applied before the hand
  LAG.clear()
  for k in range(400, 700):
    assert _gap_ok(new, ref, wheel, wheel + b, k), k
  assert len(LAG) <= 2 and all(k <= 401 for k in LAG)                 # the lag frames are the first ones only


def test_prefade_band_fades_at_0p1_per_frame_and_returns_hands_off():
  with cfg(MDPS_ZERO_COMP_PREFADE_NM=35.0):                           # the 35 option (Phase 156 ships 60: no band)
    sc = sc_(cmd=3.0, wheel=1.0, tq=-45.0, start=400, length=200)       # 35-60 Nm: a light touch, the pre-fade band
    new, ref = pair(sc, b=0.8)
    k = np.array([r[4] for r in new])
    assert k[399] == 8
    assert (np.abs(np.diff(k[400:600])) <= 1).all()                     # <= 0.1 deg per frame
    assert k[420] == 0                                                   # bus = wire + 0.8 moves AWAY from the wheel: off
    assert (k[600:600 + P.MDPS_ZERO_COMP_QUIET_FRAMES - 1] == 0).all()   # quiet frames before the return
    assert k[-1] == 8                                                    # back hands-off at 1 deg/s
    new, ref = pair(sc, b=-0.8)                                          # bus = wire - 0.8 moves TOWARD it: kept
    assert all(r[4] == -8 for r in new[399:600])


@pytest.mark.parametrize("b,cmd,wheel,tq", [(1.0, 3.0, 1.0, -80.0), (1.0, 3.0, 1.0, 80.0), (-1.0, -2.0, 0.5, 100.0),
                                            (1.5, 0.5, 0.0, -70.0), (0.8, 3.0, 2.95, -90.0)])
def test_hand_frames_60_120_never_more_force_than_without(b, cmd, wheel, tq):
  """review r1 blocker: a resting hand (60-120 Nm, not strict) with the shift 1 deg AWAY from the wheel - from the
  first hand frame, gain and gain x |bus - wheel| (SAS and STEERING_ANGLE_2) never above the wire without the shift
  (Phase 158: from the first COUNTED raw frame; here with its kill, the Phase 156 rule - test_phase158 has the debounce)"""
  sc = sc_(cmd=cmd, wheel=wheel, tq=tq, start=400, length=300)
  with cfg(MDPS_ZERO_COMP_HAND_DEBOUNCE=0):
    new, ref = pair(sc, b=b)
  assert new[399][4] == round(b * 10)
  LAG.clear()
  for k in range(400, 700):
    assert _gap_ok(new, ref, wheel, wheel + b, k), k
  assert all(k <= 404 for k in LAG)                                    # governor lag (gain cut): the first frames only


@pytest.mark.parametrize("seed", [1, 2, 3, 4])
def test_fuzz_strict_frames(seed):
  sc = fuzz(seed, b=[0.8, -0.6, 1.2, 0.3][seed - 1])
  b = [0.8, -0.6, 1.2, 0.3][seed - 1]
  ref = run(sc, b=b, on=False)
  with cfg(MDPS_ZERO_COMP_HAND_DEBOUNCE=0):   # Phase 158 kill: every raw frame is a hand (test_phase158: shipped fuzz)
    new = run(sc, b=b)
  tq = sc['tq']
  for k in range(1, len(tq)):
    if new[k][0] != 2 or ref[k][0] != 2:
      continue
    hand = abs(tq[k]) >= 60   # (review r1: every hand frame, not only strict ones)
    if hand:
      assert _gap_ok(new, ref, sc['wheel'][k], sc['wheel'][k] + b, k), k
    # the shift never GROWS faster than 0.1 deg per frame (it may drop at once: a hand, or the panda window after an
    # engagement / rejected echo / governor resync - review r1: the controller runs in HEAD's frame)
    assert abs(new[k][4]) - abs(new[k - 1][4]) <= 1, k


def test_clones_do_not_run_it_and_flags():
  cc = Sim().cc
  cc.p145_kind = 'p138'
  cc.mzc_bus_c = 5
  assert cc._mdps_zero_comp(types.SimpleNamespace(mdps_zero_fast=(1.0, 1.0, 9)), 0.9, 2.0, 1.0, 1.5, (20, 900, 20),
                            False, 0.0, True) == (0.9, 2.0)
  new, _ = pair(sc_(), b=0.6)
  assert new[-1][3] & ccmod.MZF_ACTIVE and not new[-1][3] & ccmod.MZF_HAND
  # review r2: the shift's bits live in carStateSP.mdpsZeroFlags, never in steerGuardFlags (Phase 151 uses bits 5-7)
  assert ccmod.MZF_ACTIVE == 1 and ccmod.MZF_HAND == 2 and '_P155_MZC' in dir(ccmod)
  assert not hasattr(ccmod, 'GF_MZC_ACTIVE') and not hasattr(ccmod, 'GF_MZC_HAND')
  assert all(r[5] & 0xE0 == 0 for r in new)


def test_relay_check_in_the_bus_frame():
  s = Sim()
  s.cc.gw_tx_hist.extend([2.0]); s.cc.mzc_bus_c = 7
  cs = types.SimpleNamespace(gw_req_valid=True, gw_req_lvl2=2, gw_req_angle=2.7)
  assert s.cc._gw_relayed(cs)
  s.cc.mzc_bus_c = 0
  assert not s.cc._gw_relayed(cs)


# ====================================================================== learner (per ignition)
def MdpsZeroFast():
  from opendbc.car.hyundai.mdps_zero import MdpsZeroFast as M   # (lazy: the HEAD digest run imports this module)
  return M()


def feed(est, b, n, active=False, tq=0.0, v=20.0, noise=0.12, seed=0, hod=0):
  rng = np.random.default_rng(seed)
  out = None
  for _ in range(n):
    a = float(rng.normal(0, 2))
    out = est.update(a + b - 0.004 * tq + float(rng.normal(0, noise)), a, 0.5, tq, False, hod, v, 0.1, 0.0, active,
                     14.96, 2.965)
  return out


def test_learner_starts_at_zero_every_ignition_and_never_reads_storage():
  e1, e2 = MdpsZeroFast(), MdpsZeroFast()
  assert feed(e1, 0.9, 3000)[0] > 0.6
  assert e2.target == 0.0 and e2.n == 0 and e2.update(1.0, 0.0, 0.0, 0.0, False, 0, 20.0, 0.0, 0.0, True, 15.0, 3.0)[0] == 0.0
  s = src("opendbc_repo/opendbc/car/hyundai/mdps_zero.py")
  assert "openpilot.common.params" not in s and "Params(" not in s and "open(" not in s
  cs = src("opendbc_repo/opendbc/car/hyundai/carstate.py")
  assert "self.mdps_zero_fast_est = MdpsZeroFast()" in cs and "self.mdps_zero_fast = (0.0, 0.0, 0)" in cs


def test_learner_sign_margin_and_active_takeover():
  e = MdpsZeroFast()
  c, bh, nb = feed(e, 0.9, 399)
  assert (c, nb) == (0.0, 4)                                       # nothing below MDPS_ZERO_FAST_MIN_BLOCKS
  c, bh, nb = feed(e, 0.9, 600)
  assert nb >= 5 and 0.9 - 0.14 <= c <= 0.9 - 0.04 and bh == pytest.approx(0.9, abs=0.04)   # shrunk by the margin
  c, *_ = feed(e, 0.9, 700, active=True)
  assert c == pytest.approx(0.9, abs=0.04)                          # A1: the active histogram takes over, unshrunk
  e = MdpsZeroFast()
  assert feed(e, -0.5, 3000)[0] < -0.35                               # negative b -> negative c
  e = MdpsZeroFast()
  assert feed(e, 0.03, 3000)[0] == 0.0                                # b ~ 0: exactly 0 (margin), no chatter


def test_learner_gates():
  e = MdpsZeroFast()
  assert feed(e, 0.9, 2000, v=15.0 / 3.6)[2] == 0                        # below 20 km/h
  e = MdpsZeroFast()
  assert feed(e, 0.9, 2000, tq=150.0)[2] == 0                       # a hand above MDPS_ZERO_FAST_MAX_TQ
  e = MdpsZeroFast()
  assert feed(e, 0.9, 2000, hod=3)[2] == 0                          # HOD grip: learning gate only
  e = MdpsZeroFast()
  assert feed(e, 0.9, 2000, tq=100.0)[0] > 0.6                      # hands up to 120 Nm with the twist term
  with cfg(MDPS_ZERO_FAST_LEARN=False):
    e = MdpsZeroFast()
    assert feed(e, 0.9, 2000) == (0.0, 0.0, 0)


# ====================================================================== card / capnp
def test_card_publishes_every_frame():
  from openpilot.cereal import custom
  m = custom.CarStateSP.new_message()
  m.mdpsZeroFastDeg, m.mdpsZeroCompDeg, m.mdpsZeroCompBlocks = 0.5, 0.5, 30
  assert m.mdpsZeroCompBlocks == 30
  s = src("openpilot/selfdrive/car/card.py")
  assert "CS_SP.mdpsZeroCompDeg = _fc if (_on is not None and _on()) else 0.0" in s
  assert "CS_SP.mdpsZeroBusDeg = " in s
  m.mdpsZeroBusDeg = 0.3
  assert m.mdpsZeroBusDeg == pytest.approx(0.3)
  # review r2: ordinals follow Phase 151's wiperMode @18 (identical copy), the flags in their own field
  o = {x.name: x.ordinal.explicit for x in custom.CarStateSP.schema.node.struct.fields}
  assert (o['wiperMode'], o['mdpsZeroFastDeg'], o['mdpsZeroCompDeg'], o['mdpsZeroCompBlocks'], o['mdpsZeroBusDeg'],
          o['mdpsZeroFlags']) == (18, 19, 20, 21, 22, 23)
  m.mdpsZeroFlags = 3
  assert m.mdpsZeroFlags == 3 and m.wiperMode == -1
  assert "_mzf = int(getattr(self.CI.CC, 'mdps_zero_flags', 0))" in s and "CS_SP.mdpsZeroFlags = _mzf & 0xFF" in s
  cc = Sim().cc
  with cfg(MDPS_ZERO_COMP=False):
    assert not cc.mdps_zero_comp_on() and cc.mdps_zero_bus_deg() == 0.0   # kill: mdpsZeroCompDeg = Bus = 0
  with cfg(MDPS_ZERO_COMP=True):
    assert cc.mdps_zero_comp_on()
    cc.mzc_bus_c = 7
    assert cc.mdps_zero_bus_deg() == pytest.approx(0.7)


def test_passive_frame_clears_the_shift():
  """review r2: a passive frame leaves no stale shift (mdps_zero_bus_deg / carStateSP.mdpsZeroBusDeg read 0)"""
  cc = Sim().cc
  with cfg(MDPS_ZERO_COMP=True):
    cc.mzc_bus_c = 7
    g, w = cc._mdps_zero_comp(types.SimpleNamespace(mdps_zero_fast=(0.7, 0.7, 30)), 0.9, 2.0, 1.0, 1.7, (20, 900, 20),
                              False, 0.0, False)
    assert (g, w) == (0.9, 2.0) and cc.mzc_bus_c == 0 and cc.mdps_zero_bus_deg() == 0.0 and cc.mdps_zero_flags == 0


def test_extractor_v17_fields():
  from phase_tests.test_phase75_extract import rx, ev, T0
  msgs = []
  for i in range(200):
    t = T0 + i * 0.01
    e, cs = ev(t, "carState"); cs.vEgo = 20.0; msgs.append(e)
    e, sp = ev(t + 0.002, "carStateSP")
    if i >= 100:
      sp.mdpsZeroFastDeg, sp.mdpsZeroCompDeg, sp.mdpsZeroCompBlocks = 0.6, 0.6, 12
      sp.mdpsZeroBusDeg, sp.mdpsZeroFlags = 0.5, 1
    msgs.append(e)
  r = rx.extract(msgs)
  assert rx.VERSION >= 17 and int(r["version"]) == rx.VERSION   # (Phase 166: v18)
  assert r["mz_fast"][50] == 0.0 and r["mz_fast"][150] == pytest.approx(0.6) and r["mz_comp"][150] == pytest.approx(0.6)
  assert r["mz_nb"][150] == 12 and r["mz_nb"].dtype == np.int64
  assert r["mz_bus"][50] == 0.0 and r["mz_bus"][150] == pytest.approx(0.5) and r["mz_flags"][150] == 1


# ====================================================================== controlsd (2)
class _SMz(dict):
  def __init__(self, b, c, k=None):
    super().__init__(carStateSP=types.SimpleNamespace(mdpsZeroFastDeg=b, mdpsZeroCompDeg=c,
                                                      mdpsZeroBusDeg=c if k is None else k))
    self.alive = {'carStateSP': True}
    self.seen = {'carStateSP': True}


def ctl(b=0.0, c=0.0, k=None):
  from opendbc.car.vehicle_model import VehicleModel
  from phase_tests.harness import make_cp
  return types.SimpleNamespace(VM=VehicleModel(make_cp()), sm=_SMz(b, c, k))


def test_feed_forward_sign_and_no_double_correction(monkeypatch):
  monkeypatch.setattr(cd, "LANE_CENTER_I_FF_B", True)               # (shipped off since review r1)
  s = ctl(b=0.8, c=0.0)
  kd = cd._lcb_kd(s, 20.0)
  assert 0.3e-3 < kd < 0.5e-3
  assert cd._lcb_bias(s, 0.0, 20.0) == pytest.approx(kd * 0.8)      # b > 0 -> + (left) curvature
  assert cd._lcb_bias(ctl(b=-0.5), 0.0, 20.0) == pytest.approx(-kd * 0.5)
  s = ctl(b=0.8, c=0.8)                                              # the wire applies it: I_b = 0, integ itself
  assert cd._lcb_bias(s, 0.123e-3, 20.0) == 0.123e-3
  assert cd._lcb_bias(ctl(b=1.5), 0.3e-3, 20.0) == pytest.approx(cd.LANE_CENTER_I_CAP)   # output cap 0.45e-3
  assert cd._lcb_bias(types.SimpleNamespace(), 0.1e-3, 20.0) == 0.1e-3   # no VM / no carStateSP: as HEAD


def test_free_range_widens_opposite_to_the_b_correction(monkeypatch):
  monkeypatch.setattr(cd, "LANE_CENTER_I_CAP_WIDEN", True)           # (Phase 156: shipped off)
  assert cd._lcb_free_bounds(ctl(), 20.0) == (-0.30e-3, 0.30e-3)       # no b: HEAD's range
  s = ctl(b=-0.5, c=-0.5)
  kd = cd._lcb_kd(s, 20.0)
  lo, hi = cd._lcb_free_bounds(s, 20.0)
  assert lo == -0.30e-3 and hi == pytest.approx(min(0.45e-3, 0.30e-3 + 0.5 * kd))
  assert hi + (-0.5 * kd) <= 0.30e-3 + 1e-12                          # total on the widened side <= HEAD's cap
  lo, hi = cd._lcb_free_bounds(ctl(b=1.5, c=1.5), 20.0)
  assert (lo, hi) == (-0.45e-3, 0.30e-3)
  # review r1: the widening follows the shift actually on the bus, not the target (ramping in / faded under a hand)
  assert cd._lcb_free_bounds(ctl(b=-0.5, c=-0.5, k=0.0), 20.0) == (-0.30e-3, 0.30e-3)
  lo, hi = cd._lcb_free_bounds(ctl(b=-0.5, c=-0.5, k=-0.2), 20.0)
  assert hi == pytest.approx(0.30e-3 + 0.2 * kd)
  monkeypatch.setattr(cd, "LANE_CENTER_I_CAP_WIDEN", False)
  assert cd._lcb_free_bounds(s, 20.0) == (-0.30e-3, 0.30e-3)


def test_hand_output_is_heads_integral_and_blends_back(monkeypatch):
  """review r1 major: in hand frames the integral's output equals HEAD's integral on the same inputs (the widened
  range / transfer / I_b act only hands-off); after the hand it blends back over LANE_CENTER_I_HAND_BLEND_S"""
  from phase_tests.test_phase73 import model, term
  monkeypatch.setattr(cd, "LANE_CENTER_I_CAP_WIDEN", True)           # (Phase 156: shipped off)
  monkeypatch.setattr(cd, "LANE_CENTER_I_TRANSFER", True)
  base = ctl(b=-0.9, c=-0.9, k=-0.9)
  s = types.SimpleNamespace(VM=base.VM, sm=base.sm)
  ref = types.SimpleNamespace()                                      # HEAD: no carStateSP
  for _ in range(40):
    term(model(centre=0.5), s=s, n=500); term(model(centre=0.5), s=ref, n=500)
  assert ref._lc_i == pytest.approx(0.30e-3) and s._lc_i > 0.31e-3   # widened hands-off (b < 0: opposite side)
  assert s._lcb_ih == ref._lc_i                                      # the shadow is HEAD's integral exactly
  out_free, _ = term(model(centre=0.5), s=s, n=1)
  out_h, _ = term(model(centre=0.5), s=ref, n=1)
  assert out_free > out_h
  cd._lcb_hand_update(s, True)
  out_n, _ = term(model(centre=0.5), s=s, n=1)
  out_h, _ = term(model(centre=0.5), s=ref, n=1)
  assert out_n == out_h                                              # hand: HEAD's output, bit for bit
  outs = []
  for i in range(200):
    cd._lcb_hand_update(s, False)
    outs.append(term(model(centre=0.5), s=s, n=1)[0])
  assert all(b >= a - 1e-12 for a, b in zip(outs, outs[1:]))         # back monotonically ...
  assert outs[148] < outs[-1] and outs[150] == outs[-1]              # ... over 1.5 s


def test_transfer_never_past_zero():
  s = ctl(b=0.0)
  assert cd._lcb_transfer(s, None, 0.25e-3, 20.0) == 0.25e-3        # first frame: reference only
  s.sm = _SMz(0.4, 0.4)
  kd = cd._lcb_kd(s, 20.0)
  assert cd._lcb_transfer(s, None, 0.25e-3, 20.0) == pytest.approx(0.25e-3 - 0.4 * kd)
  s.sm = _SMz(1.0, 1.0)
  assert cd._lcb_transfer(s, None, 0.05e-3, 20.0) == 0.0             # never past 0
  s.sm = _SMz(1.4, 1.4)
  assert cd._lcb_transfer(s, None, 0.0, 20.0) == 0.0                 # a fresh integral absorbed nothing


def _cs(v_kph, blink=False, yaw=0.0):
  return types.SimpleNamespace(vEgo=v_kph / 3.6, leftBlinker=blink, rightBlinker=False, yawRate=yaw)


def _mf():
  return types.SimpleNamespace(lane_change_state=cd.LaneChangeState.off)


@pytest.mark.parametrize("frames,v,blink,kept", [(500, 60.0, False, True), (1100, 60.0, False, False),
                                                 (500, 20.0, False, False), (500, 60.0, True, False)])
def test_hold_short_gaps(frames, v, blink, kept, monkeypatch):
  monkeypatch.setattr(cd, "LANE_CENTER_I_HOLD", True)                 # the switched-on path (shipped off since review r2)
  s = types.SimpleNamespace(_lc_i=0.2e-3)
  for _ in range(frames):
    cd._lcb_hold_off(s, _cs(v, blink), _mf())
    s._lc_i = 0.0                                                    # HEAD clears it every lateral-off frame
  cd._lcb_hold_on(s)
  assert s._lc_i == (0.2e-3 if kept else 0.0)


def test_hold_shipped_off_is_head():
  """review r2: shipped config - a qualifying short gap restores nothing (HEAD: 0 after every lateral-off), so the
  hands-off integral and the hand shadow _lcb_ih stay equal and no hand onset can step the output"""
  s = types.SimpleNamespace(_lc_i=0.3e-3, _lcb_ih=0.3e-3)
  for _ in range(300):
    cd._lcb_hold_off(s, _cs(60.0), _mf())
    s._lc_i = 0.0
    s._lcb_ih = 0.0
  cd._lcb_hold_on(s)
  assert s._lc_i == 0.0 == s._lcb_ih


def test_hold_stop_option(monkeypatch):
  s = types.SimpleNamespace(_lc_i=0.15e-3)
  for _ in range(6000):
    cd._lcb_hold_off(s, _cs(0.0), _mf())
    s._lc_i = 0.0
  cd._lcb_hold_on(s)
  assert s._lc_i == 0.0                                              # off by default
  monkeypatch.setattr(cd, "LANE_CENTER_I_HOLD_STOP", True)
  s = types.SimpleNamespace(_lc_i=0.15e-3)
  for _ in range(6000):
    cd._lcb_hold_off(s, _cs(0.0), _mf())
    s._lc_i = 0.0
  cd._lcb_hold_on(s)
  assert s._lc_i == 0.0                                              # review r3: not without LANE_CENTER_I_HOLD
  monkeypatch.setattr(cd, "LANE_CENTER_I_HOLD", True)
  s = types.SimpleNamespace(_lc_i=0.15e-3)
  for _ in range(6000):
    cd._lcb_hold_off(s, _cs(0.0), _mf())
    s._lc_i = 0.0
  cd._lcb_hold_on(s)
  assert s._lc_i == 0.15e-3
  s = types.SimpleNamespace(_lc_i=0.15e-3)
  for _ in range(6000):
    cd._lcb_hold_off(s, _cs(10.0, yaw=0.2), _mf())                  # 69 deg of heading: another road
    s._lc_i = 0.0
  cd._lcb_hold_on(s)
  assert s._lc_i == 0.0


def test_lane_center_kill_is_head(monkeypatch):
  """with the controlsd kills the lane-centre term is HEAD's exactly, whatever carStateSP says"""
  from phase_tests.test_phase73 import model, term
  base = ctl(b=0.9, c=0.0)
  outs = {}
  monkeypatch.setattr(cd, "LANE_CENTER_I_FF_B", True)               # the switched-on path (shipped off since review r1)
  for name, kill in (("new", False), ("kill", True)):
    if kill:
      for k, v in (("LANE_CENTER_I_CAP", 0.30e-3), ("LANE_CENTER_I_FF_B", False), ("LANE_CENTER_I_TRANSFER", False),
                   ("LANE_CENTER_I_HOLD", False), ("LANE_CENTER_I_CAP_WIDEN", False)):   # (HAND_HEAD stays on: inert)
        monkeypatch.setattr(cd, k, v)
    s = types.SimpleNamespace(VM=base.VM, sm=base.sm)
    seq = [term(model(centre=0.3), s=s, n=400)[0] for _ in range(3)]
    s2 = types.SimpleNamespace()
    ref = [term(model(centre=0.3), s=s2, n=400)[0] for _ in range(3)]
    outs[name] = (seq, ref)
  seq, ref = outs["kill"]
  assert seq == ref                                                  # bit-identical to no carStateSP at all
  seq, ref = outs["new"]
  assert seq[-1] > ref[-1]                                           # I_b adds left curvature for b > 0


def test_shipped_controlsd_is_head_whatever_the_learner_says():
  """review r1: shipped (wire compensation and b feed-forward off) the lane-centre term is HEAD's bit for bit, with any
  learned b on carStateSP (WIDEN / TRANSFER inert: nothing corrects b outside the integral)"""
  from phase_tests.test_phase73 import model, term
  for b, c, k in ((0.9, 0.0, 0.0), (0.9, 0.9, 0.9), (-0.6, -0.6, -0.3), (1.2, 1.2, 0.0)):   # off / Phase 156 on (target, bus)
    base = ctl(b=b, c=c, k=k)                                        # what card.py publishes
    s = types.SimpleNamespace(VM=base.VM, sm=base.sm)
    seq = [term(model(centre=0.3), s=s, n=400)[0] for _ in range(4)]
    s2 = types.SimpleNamespace()
    ref = [term(model(centre=0.3), s=s2, n=400)[0] for _ in range(4)]
    assert seq == ref, (b, c, k)


# ====================================================================== docs
def test_docs():
  c = src("CHANGELOG.md")
  assert c.index("* Phase 155 (12-17, t216, 보고서 §191)") < c.index("* Phase 153 (")
  entry = c[c.index("* Phase 155 ("):c.index("* Phase 153 (")]
  assert "MDPS_ZERO_COMP" in entry and "LANE_CENTER_I_CAP" in entry and "+b" in entry
  rules = src("tools/i6nv3_bench/STEERING_RULES.md")
  sec9 = rules[rules.index("## 9."):rules.index("## 10.")]
  assert "`MDPS_ZERO_COMP = False`" in sec9 and "`LANE_CENTER_I_FF_B = False`" in sec9
  assert "| 155 |" in rules
  v = src("opendbc_repo/opendbc/car/hyundai/values.py")
  assert "c ~ +b" in v
  assert math.isfinite(cd.LANE_CENTER_I_CAP)


def test_governor_killed_shift_moves_one_step_per_frame(monkeypatch):
  """review r2 (low): with TX_GOVERNOR killed there is no window; the shift still moves at most 0.1 deg per frame,
  also when a strict hand takes it off (no 1.5 deg step)"""
  monkeypatch.setattr(P, "TX_GOVERNOR", False, raising=False)
  sc = sc_(cmd=3.0, wheel=1.0, tq=-300.0, start=400, length=200)
  new, _ = pair(sc, b=1.5)
  k = np.array([r[4] for r in new])
  assert k[399] == 15
  assert (np.abs(np.diff(k)) <= 1).all()
