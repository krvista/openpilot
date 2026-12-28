"""Phase 148 (12-17, t204, report §180): report §179 section 8 items 1, 3, 4, 5, 6.

  hold   HOLD_CLIMB_FREEZE: a hand holding 150-349 Nm against op (below the press threshold, no EPS flag) for 0.1 s
         (0.3 s while the capacitive HOD reads 0) stops every rise of the message gain (the cap = the gain sent the frame
         before); after 0.5 s the cap falls at 0.008 / frame to 0.3; raw |torque| < 120 Nm ends it and the cap climbs
         back at the 37a rise cap. A cap on the message gain before the Phase 145 guards and the Phase 133 rain limit (the
         final min): never more authority. Kill: HOLD_CLIMB_FREEZE = False (= HEAD c7161cc04 bit for bit; the digest
         below was made by running _trace() on the main tree at c7161cc04).
  logs   route_extract v16 (CCNC button frames 0x1AA, cruise_avail falling-edge rows), carstate cruise-available
         falling-edge log line (CRUISE_AVAIL_DROP_LOG), tools/i6nv3_bench/seg_check.py (segment continuity).
  alert  selfdrived LANE_DROPOUT_HAND_HOLD_S 1.0 -> 2.0 s (display only).
  clean  Phase 130 fields not written (card FCAM_LANES_LOG, controlsd LANE_ONESIDE_LOG), Phase 131 mdpsZeroOffset* only
         on change (card MDPS_ZERO_LOG_ON_CHANGE), encoderd 200 ms wait removed, manager process list only on change
         (RUNNING_LOG_ON_CHANGE).
  Phase 150 (t208): the default is now HOLD_CLIMB_SOFT = True (at most ~20 % lower, back within 0.2 s; test_phase150).
  This file checks the Phase 148 freeze as the HOLD_CLIMB_SOFT = False path, which still equals Phase 148 bit for bit
  (P148_DIGEST below was made by running _trace() on the main tree at 1de5d8498, Phase 148 default)."""
import contextlib
import hashlib
import inspect
import importlib.util
import os
import types

import numpy as np
import pytest

from phase_tests.harness import Sim
from opendbc.car.hyundai import carcontroller as ccmod
from opendbc.car.hyundai.values import CarControllerParams as P

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
KPH = 1 / 3.6
# sha256 of _trace() on HEAD c7161cc04 (main tree, Phase 147)
HEAD_DIGEST = "066044e2440a6d07f58752e041a7302ec938a8acbb1afdfc76d4528feb6dce6d"
# sha256 of _trace() on 1de5d8498 (main tree, Phase 148 default = HOLD_CLIMB_SOFT False here)
P148_DIGEST = "9cc56cfd15cdcac76d34936357ba28882f83de78f72baf37fa6d50810b238eda"
_SOFT_DEFAULT = P.HOLD_CLIMB_SOFT


@pytest.fixture(autouse=True)
def _phase148_path(monkeypatch):
  """Phase 150: every test here runs the Phase 148 freeze (HOLD_CLIMB_SOFT = False)"""
  monkeypatch.setattr(P, "HOLD_CLIMB_SOFT", False)


def src(rel):
  with open(os.path.join(ROOT, rel), encoding="utf-8") as f:
    return f.read()


@contextlib.contextmanager
def cfg(**kw):
  keep = {k: getattr(P, k, None) for k in kw}
  for k, v in kw.items():
    setattr(P, k, v)
  try:
    yield
  finally:
    for k, v in keep.items():
      setattr(P, k, v)


def hold_sc(n=900, v_kph=30.0, cmd=6.0, wheel=0.0, tq=-220.0, start=200, length=300, ramp=0):
  """op steers to `cmd`, the wheel stays at `wheel`; from `start` a hand holds `tq` (negative = against a positive
  command) for `length` frames, then lets go (ramp frames down to 0)"""
  t = np.zeros(n)
  t[start:start + length] = tq
  if ramp:
    t[start + length:start + length + ramp] = np.linspace(tq, 0.0, ramp)
  return dict(v=v_kph, cmd=np.full(n, cmd), wheel=np.full(n, wheel), tq=t, lat=np.ones(n, bool), hod=np.full(n, -1))


def fuzz(seed, n=3000):
  rng = np.random.default_rng(seed)
  tq = np.zeros(n)
  k = 0
  while k < n:
    ln = int(rng.integers(30, 400))
    kind = int(rng.integers(0, 5))
    if kind in (1, 2, 3):
      tq[k:k + ln] = rng.choice([-1, 1]) * rng.choice([100, 130, 155, 200, 260, 330, 380, 500])
    k += ln + int(rng.integers(0, 200))
  i = np.arange(n)
  lat = np.ones(n, bool)
  lat[int(n * 0.45):int(n * 0.5)] = False
  return dict(v=float(rng.choice([12, 25, 40, 70])), tq=tq, lat=lat,
              cmd=5.0 * np.sin(i / rng.uniform(60, 250)) + rng.uniform(-3, 3),
              wheel=2.5 * np.sin(i / rng.uniform(90, 300)), hod=rng.choice([-1, 0, 3], size=n))


_HOD = [-1]


class _HodCC(ccmod.CarController):
  """the real controller; CarState.hod_state (the capacitive HOD, carstate Phase 99) set from the scenario"""
  def create_canfd_msgs(self, *a, **kw):
    for x in a:
      if hasattr(x, "lkas_alt_cam_msg"):
        x.hod_state = _HOD[0]
    return super().create_canfd_msgs(*a, **kw)


def run(sc):
  """per frame (active, angle, gain, guard flags, freeze bound)"""
  s = Sim()
  s.cc.__class__ = _HodCC
  out = []
  for k in range(len(sc['tq'])):
    _HOD[0] = int(sc['hod'][k])
    s.step(v=sc['v'] * KPH, tq=float(sc['tq'][k]), wheel=float(sc['wheel'][k]), cmd=float(sc['cmd'][k]),
           lat_active=bool(sc['lat'][k]), cruise_enabled=True, lane_prob_min=1.0)
    m = s.lkas_alt()
    out.append((int(m['LKAS_ANGLE_ACTIVE']), float(m['ADAS_StrAnglReqVal']), float(m['ADAS_ACIAnglTqRedcGainVal']),
                int(getattr(s.cc, 'guard_flags', 0)), bool(getattr(s.cc, 'hcf_bound', False))))
  return out


def _trace():
  h = hashlib.sha256()
  for sc in (hold_sc(), hold_sc(tq=-300.0, length=600, ramp=40), hold_sc(cmd=-4.0, tq=180.0, v_kph=55.0),
             hold_sc(tq=220.0), fuzz(1), fuzz(2), fuzz(3)):
    for r in run(sc):
      h.update(b"%d,%.4f,%.4f;" % r[:3])
  return h.hexdigest()


def gains(rows):
  return np.array([r[2] if r[0] == 2 else 0.0 for r in rows])


# ====================================================================== constants / kill switch
@pytest.mark.usefixtures("before_phase220")
def test_constants():
  assert P.HOLD_CLIMB_FREEZE is True
  assert (P.HOLD_CLIMB_NM, P.HOLD_CLIMB_RELEASE_NM, P.HOLD_CLIMB_FRAMES, P.HOLD_CLIMB_FRAMES_HOD0) == (150.0, 120.0, 10, 30)
  assert (P.HOLD_CLIMB_DECAY_FRAMES, P.HOLD_CLIMB_DECAY_RATE, P.HOLD_CLIMB_FLOOR, P.HOLD_CLIMB_MIN_DEG) == (50, 0.008, 0.3, 0.5)
  # press thresholds unchanged (350 Nm x 5 frames EPS flag, 280 Nm release level)
  assert P.ACIGAIN_PRESS_RAW_NM == 350.0 and P.FAST_RETURN_TOP_NM == 280.0 and P.FAST_RETURN_NM == 120.0
  assert ccmod.GF_HOLD_FREEZE == 1 << 4


@pytest.fixture
def _before_phase203():
  """the digests in the tests marked with it are of the build before Phase 203 (the last step on the message: within 2 s of a
  press and with a hand on the wheel the message gain goes to 0 while the chain's angle and the angle sent stand a degree or
  more beyond the wheel, away from the request or with the request anchored on the wheel; the drives of these digests press
  the wheel): held off on these tests, its own tests are in test_phase203.py"""
  saved = P.PULL_AWAY_CUT
  P.PULL_AWAY_CUT = False
  yield
  P.PULL_AWAY_CUT = saved


@pytest.mark.usefixtures("before_phase319")   # (Phase 319, later: reads the message gain as the chain's last gain)
@pytest.mark.usefixtures("before_phase264")   # (Phase 264, later: the drives of this test let go below 60 km/h)
@pytest.mark.usefixtures("_before_phase203")
@pytest.mark.usefixtures("before_phase204")   # the float-form freeze alone (Phase 204 held off)
def test_soft_off_is_phase148_bit_for_bit(monkeypatch):
  monkeypatch.setattr(P, "CMD_CATCHUP", False)   # Phase 162 (later): one 0.1-deg step on the bus angle on a confirmed trend
  assert _SOFT_DEFAULT is True                     # Phase 150 default (test_phase150)
  assert _trace() == P148_DIGEST                   # HOLD_CLIMB_SOFT = False (this file's fixture) = Phase 148 exactly


@pytest.mark.usefixtures("before_phase319")   # (Phase 319, later: digests of an earlier build over drives with sudden grabs)
@pytest.mark.usefixtures("before_phase264")   # (Phase 264, later: the drives of this test let go below 60 km/h)
@pytest.mark.usefixtures("_before_phase203")
def test_kill_switch_is_head_bit_for_bit(monkeypatch):
  monkeypatch.setattr(P, "CMD_CATCHUP", False)   # Phase 162 (later): one 0.1-deg step on the bus angle on a confirmed trend
  with cfg(HOLD_CLIMB_FREEZE=False):
    assert _trace() == HEAD_DIGEST
  assert _trace() != HEAD_DIGEST   # the switch acts in the digest scenarios


# ====================================================================== behaviour
@pytest.mark.usefixtures("before_phase319")   # (Phase 319, later: reads the message gain as the chain's last gain)
def test_gain_never_rises_during_an_opposing_hold_then_decays_to_the_floor():
  sc = hold_sc()
  with cfg(HOLD_CLIMB_FREEZE=False):
    ref = run(sc)
  new = run(sc)
  g, gr = gains(new), gains(ref)
  on = 200 + P.HOLD_CLIMB_FRAMES
  assert (g <= gr + 1e-9).all()                                       # never more
  assert (np.diff(g[on:500]) <= 1e-9).all()                           # no rise while held
  k = on + P.HOLD_CLIMB_DECAY_FRAMES
  assert g[k + 20] < g[k] - 0.1 or g[k] <= P.HOLD_CLIMB_FLOOR + 1e-9       # the decay acts after 0.5 s
  assert g[495] == pytest.approx(min(P.HOLD_CLIMB_FLOOR, gr[495]), abs=1e-9)   # ... down to the floor (never raised to it)
  assert (g[:on] == gr[:on]).all()                                    # before the onset: identical
  assert any(r[4] for r in new[on:500]) and any(r[3] & ccmod.GF_HOLD_FREEZE for r in new[on:500])


def test_release_below_120_climbs_back_then_identical():
  sc = hold_sc(tq=-250.0, length=300)
  with cfg(HOLD_CLIMB_FREEZE=False):
    ref = run(sc)
  new = run(sc)
  g, gr = gains(new), gains(ref)
  rel = 500
  assert (g <= gr + 1e-9).all()
  # after the release the cap rises at the 37a rise cap (0.04 / frame) until the gain is under it, then all identical
  d = np.flatnonzero(np.abs(g[rel:] - gr[rel:]) > 1e-9)
  assert len(d) == 0 or d[-1] < 30
  assert all(r == q for r, q in zip(new[rel + 30:], ref[rel + 30:]))   # every output after that (angle, gain, flags)
  assert (np.diff(g[rel:rel + 30]) <= 0.04 + 1e-6).all()


@pytest.mark.usefixtures("before_phase319")   # (Phase 319, later: reads the message gain as the chain's last gain)
@pytest.mark.usefixtures("before_phase264")   # (Phase 264, later: the drives of this test let go below 60 km/h)
@pytest.mark.usefixtures("_before_phase203")
def test_release_ramp_switch(monkeypatch):
  """HOLD_CLIMB_RELEASE_RAMP (owner decision, §180 1): True = the climb-back after a let-go (hands-off frames below
  HEAD for a short tail, no gain step); False = the cap is dropped on the let-go frame (hands-off frames = HEAD)"""
  monkeypatch.setattr(P, "CMD_CATCHUP", False)   # Phase 162 (later): one 0.1-deg step on the bus angle on a confirmed trend
  assert P.HOLD_CLIMB_RELEASE_RAMP is True
  sc = hold_sc(tq=-160.0, length=300)   # HEAD holds 1.0 through this hold, the freeze 0.3
  with cfg(HOLD_CLIMB_FREEZE=False):
    ref = run(sc)
  ramp = run(sc)
  with cfg(HOLD_CLIMB_RELEASE_RAMP=False):
    inst = run(sc)
  g, gr, gi = gains(ramp), gains(ref), gains(inst)
  rel = 500
  assert (gi <= gr + 1e-9).all()
  assert (gi[:rel] == g[:rel]).all()                                 # the same freeze while held
  tail = np.flatnonzero(g[rel:] < gr[rel:] - 1e-9)
  assert 0 < len(tail) and tail[-1] < 30                             # ramp: a short tail below HEAD after the let-go
  assert (np.diff(g[rel - 1:rel + 30]) <= 0.04 + 1e-6).all()          # ... without a step
  assert gi[rel] - gi[rel - 1] > 0.5                                 # instant: the step HEAD's gain makes on the let-go frame
  assert all(r == q for r, q in zip(inst[rel:], ref[rel:]))          # instant: every output from the let-go frame = HEAD
  with cfg(HOLD_CLIMB_RELEASE_RAMP=False, HOLD_CLIMB_FREEZE=False):
    assert _trace() == HEAD_DIGEST                                   # the kill still wins


def test_release_ramp_in_rain_within_the_rain_rate():
  """after the let-go the cap climbs at the 37a rise cap, in rain no faster than the Phase 133 rate of the frame (the
  freeze runs after that limit; test_phase133 test_rain_rise_within_the_rain_cap checks the whole message gain)"""
  cc = Sim().cc
  for rate, step in ((None, 0.04), (0.012, 0.012), (0.0189, 0.02), (0.06, 0.04)):
    cc.hcf_on, cc.hcf_cap, cc.hcf_run, cc.hcf_frames = False, 0.2, 0, 0
    cc.rain_lim_rate = rate
    g = cc._hold_climb_freeze(0.9, True, 10.0, 3.0, False, -1)
    assert g == pytest.approx(0.2 + step, abs=1e-9) and cc.hcf_bound


def test_angles_untouched():
  for sc in (hold_sc(), fuzz(4)):
    with cfg(HOLD_CLIMB_FREEZE=False):
      ref = run(sc)
    new = run(sc)
    assert [r[:2] for r in new] == [r[:2] for r in ref]


def test_no_freeze_when_the_hand_helps_or_is_light_or_pressing():
  for sc in (hold_sc(tq=220.0),                 # pushes WITH op's command
             hold_sc(tq=-140.0),                # below 150 Nm
             hold_sc(cmd=0.2, tq=-220.0)):      # op 0.2 deg from the wheel: no direction to oppose
    with cfg(HOLD_CLIMB_FREEZE=False):
      ref = run(sc)
    assert run(sc) == ref
  # the EPS flag (> 350 Nm for 5 frames) never counts toward the onset
  sc = hold_sc(tq=-400.0, length=300)
  new = run(sc)
  assert not any(r[4] for r in new[200:500])


@pytest.mark.usefixtures("before_phase319")   # (Phase 319, later: reads the message gain as the chain's last gain)
def test_hod_zero_stretches_the_onset_only():
  sc = hold_sc()
  sc0 = dict(sc, hod=np.zeros(len(sc['tq']), int))
  r1, r0 = run(sc), run(sc0)
  b1 = next(i for i, r in enumerate(r1) if r[4] or (i > 200 and r[2] < r1[i - 1][2] - 1e-9))
  first_bound = [i for i, r in enumerate(r0) if r[4]]
  # with HOD 0 nothing binds before 0.3 s of the hold
  assert not first_bound or first_bound[0] >= 200 + P.HOLD_CLIMB_FRAMES_HOD0 - 1
  assert b1 >= 200 + P.HOLD_CLIMB_FRAMES - 1
  # HOD alone never starts a freeze (a touch with no torque)
  sc_t = dict(hold_sc(tq=0.0), hod=np.full(900, 4))
  with cfg(HOLD_CLIMB_FREEZE=False):
    ref = run(sc_t)
  assert run(sc_t) == ref


@pytest.mark.parametrize("seed", range(6))
def test_fuzz_only_lowers_and_only_around_hands(seed):
  sc = fuzz(seed + 10)
  with cfg(HOLD_CLIMB_FREEZE=False):
    ref = run(sc)
  new = run(sc)
  g, gr = gains(new), gains(ref)
  assert (g <= gr + 1e-9).all()
  assert [r[:2] for r in new] == [r[:2] for r in ref]
  # a lowered frame is a hand frame (raw >= 120 Nm) or within 1 s after one (the 37a climb-back)
  hand = np.abs(sc['tq']) >= P.HOLD_CLIMB_RELEASE_NM
  last = -10**6
  for k in range(len(g)):
    if hand[k]:
      last = k
    if g[k] < gr[k] - 1e-9:
      assert k - last <= 100, k


def test_lateral_off_resets():
  sc = hold_sc(length=600)
  sc['lat'][400:420] = False
  run(sc)   # no exception
  s = Sim()
  s.cc.hcf_on, s.cc.hcf_cap, s.cc.hcf_run = True, 0.3, 50
  s.step(v=30 * KPH, tq=-200.0, cmd=6.0, lat_active=False)
  assert (s.cc.hcf_on, s.cc.hcf_cap, s.cc.hcf_run) == (False, None, 0)


def test_composes_as_the_final_min():
  """the freeze is the last limit on the message gain: after the other caps, the Phase 145 guard and the Phase 133 rain
  limit (whose state then runs exactly as without it), right before the gain is stored and sent"""
  s = src("opendbc_repo/opendbc/car/hyundai/carcontroller.py")
  i_caps = s.index("gain_tx = self._gain_caps(CS, bool(CC.latActive)")
  i_p145 = s.index("gain_tx, _wire_p = self._p145_guard(")
  i_rain = s.index("gain_tx = self._rain_climb_limit(gain_tx")
  i_hold = s.index("gain_tx = self._hold_climb_freeze(")
  i_store = s.index("self.aci_gain_wire = gain_tx if gain_tx is not None else 0.0")
  i_send = s.index("effective_aci_gain=gain_tx,")
  assert i_caps < i_p145 < i_rain < i_hold < i_store < i_send
  # nothing between the freeze and the message changes the gain (Phase 151, later: with RAIN_POSTFILTER the freeze runs
  # on the normal path's gain and its result is one more min - 'gain_tx = _g_norm' - before the store; review round 2:
  # then the rain hold ratchet on the real output, also only a min - _rain_hold_ratchet)
  # Phase 176 (later): the accel-yield lift after the store is the fourth; it is refused while the freeze holds (hcf_cap /
  # hcf_on are in its block list), so the freeze stays the last limit wherever it is engaged
  # Phase 184 (later): the climb-back lift after the post-steps is the fifth; its target is _cc_gain, the gain stored
  # right after the freeze, so it never lifts the message above what the freeze let through (and it is refused while
  # the freeze holds: hcf_on)
  # Phase 213 (later): the hard-frames-only step right after that lift is the sixth; its ceiling is _cc_gain as well
  # and it passes the message on as it is while the freeze holds (hcf_on)
  # Phase 220 (later): the way back after the car's own factory LFA is the seventh; it passes the message on as it is while
  # the freeze holds (hcf_on)
  # Phase 319 (later): the sudden-grab step, the last one, is the eighth; one more min on the message
  assert "'hcf_on'" in s[s.index("def _lfa_return_rise("):s.index("def _zero_cut_hard_only(")]
  assert s[i_hold:i_send].count("gain_tx =") == 8 and "gain_tx = _g_norm" in s[i_hold:i_store]
  i_pcr = s.index("gain_tx = self._post_cut_rise(gain_tx, _cc_gain,")
  assert i_store < s.index("_cc_gain, _cc_resync = gain_tx, self.mzc_resync") < i_pcr < i_send
  pcr = s[s.index("def _post_cut_rise("):s.index("def _gw_relayed(")]
  assert "'hcf_on'" in pcr
  i_zch = s.index("gain_tx = self._zero_cut_hard_only(gain_tx, _cc_gain,")
  assert i_pcr < i_zch < i_send
  assert "'hcf_on'" in s[s.index("def _zero_cut_hard_only("):s.index("def _post_cut_up(")]
  assert "gain_tx = self._rain_hold_ratchet(gain_tx," in s[i_hold:i_store]
  i_lift = s.index("gain_tx = self._ay_lift(")
  assert s.index("self.mzc_gain_sent = gain_tx") < i_lift < i_send
  lift = s[s.index("def _ay_lift("):s.index("def _ey_step(")]
  assert "'hcf_cap'" in lift and "'hcf_on'" in lift


def test_clones_run_without_the_freeze():
  """a Phase 145 clone is the path without the freeze (its gain feeds the Phase 145 cap), and the convergence check
  compares the gain before the freeze, not the freeze's own state"""
  s = src("opendbc_repo/opendbc/car/hyundai/carcontroller.py")
  i = s.index("  def _hold_climb_freeze(")
  assert "if not P.HOLD_CLIMB_FREEZE or self.p145_kind is not None:\n      return gain_tx" in s[i:i + 2500]
  assert ccmod._P148_HCF == frozenset(('hcf_run', 'hcf_on', 'hcf_frames', 'hcf_cap', 'hcf_bound', 'aci_gain_wire', 'rain_lim_rate',
                                       'hcf_ret', 'hcf_flat',    # (Phase 150: hcf_ret; Phase 152: hcf_flat)
                                       'hcf_low', 'hcf_floor', 'hcf_since', 'hcf_rg', 'hcf_sgn', 'hcf_regrab'))   # (Phase 154)
  assert 'hcf_pre' not in ccmod._P148_HCF   # compared in place of aci_gain_wire (= it with the kill)
  assert "k in _P148_HCF" in s[s.index("  def _p145_same("):s.index("  def _p145_guard(")]
  cc = Sim().cc
  cc.p145_kind = 'p138'
  cc.hcf_on, cc.hcf_cap = True, 0.1
  assert cc._hold_climb_freeze(0.8, True, -300.0, 5.0, False, -1) == 0.8 and not cc.hcf_bound


def test_never_above_the_gain_without_it_with_the_guards_bound():
  """Phase 145 / 133 state is untouched: frame by frame the message gain is min(the gain without the freeze, cap), in
  both release modes, also around releases where the Phase 145 guard had bound the gain (the a9 / b2 replay cases)"""
  for seed in (11, 12, 13, 14):
    sc = fuzz(seed)
    with cfg(HOLD_CLIMB_FREEZE=False):
      ref = run(sc)
    for ramp in (True, False):
      with cfg(HOLD_CLIMB_RELEASE_RAMP=ramp):
        new = run(sc)
      g, gr = gains(new), gains(ref)
      assert (g <= gr + 1e-9).all()
      assert all(r[1] == q[1] and r[0] == q[0] for r, q in zip(new, ref))                    # angle, active
      assert all((r[3] & ~ccmod.GF_HOLD_FREEZE) == (q[3] & ~ccmod.GF_HOLD_FREEZE) for r, q in zip(new, ref))   # p145 flags


# ====================================================================== selfdrived: lane-dropout prompt hold
def test_lane_dropout_hold_two_seconds():
  import openpilot.selfdrive.selfdrived.selfdrived as sd
  assert sd.LANE_DROPOUT_HAND_HOLD_S == 2.0 and sd.LANE_DROPOUT_HAND_NM == 120.0 and sd.LANE_DROPOUT_HAND_SUPPRESS
  h = sd.LaneDropoutHand()
  out = [h.update(p, t) for p, t in [(True, 400.0)] * 3 + [(False, 0.0)] * 300]
  assert all(out[:3 + 199]) and not any(out[3 + 201:])


# ====================================================================== log cleanup
def test_phase130_fields_not_written():
  import openpilot.selfdrive.controls.controlsd as cd
  assert cd.LANE_ONESIDE_LOG is False and cd.LANE_ONESIDE_GATE is False
  card = src("openpilot/selfdrive/car/card.py")
  assert "FCAM_LANES_LOG = False" in card and "    if FCAM_LANES_LOG:\n      _fl, _fr, _ql, _qr" in card
  ctl = src("openpilot/selfdrive/controls/controlsd.py")
  assert "cs.laneOneSideErrLeftM = cs.laneOneSideErrRightM = float('nan')" not in ctl
  # the ECAN parse stays (the gate option needs it); the extractor reads the raw 0x1B5
  assert P.FCAM_LINES_PARSE is True
  assert "fcam_l=res(self.fcam, 1" in src("tools/i6nv3_bench/route_extract.py")


def _card_block():
  """the Phase 131 write block of card.py, runnable on a stand-in"""
  card = src("openpilot/selfdrive/car/card.py")
  i = card.index("    _b, _n, _ok = getattr(self.CI.CS, 'mdps_zero'")
  j = card.index("\n", card.index("CS_SP.mdpsZeroOffsetValid = bool(_ok)", i)) + 1   # (Phase 327: the block is in _state_log)
  body = "\n".join(line[4:] for line in card[i:j].splitlines())
  return compile(body, "card_phase131", "exec")


def test_phase131_written_only_on_change():
  import openpilot.selfdrive.car.card as card_mod
  assert card_mod.MDPS_ZERO_LOG_ON_CHANGE is True
  code = _card_block()
  self = types.SimpleNamespace(_mz_logged=None, CI=types.SimpleNamespace(CS=types.SimpleNamespace()))
  seq = [(0.0, 0, False), (0.0, 50, False), (0.12, 600, True), (0.12, 900, True), (0.13, 1200, True), (0.13, 1300, True)]
  written = []
  for v in seq:
    self.CI.CS.mdps_zero = v
    CS_SP = types.SimpleNamespace(mdpsZeroOffsetDeg=0.0, mdpsZeroOffsetN=0, mdpsZeroOffsetValid=False)
    exec(code, {"MDPS_ZERO_LOG_ON_CHANGE": True, "MDPS_ZERO_LOG_REFRESH_FRAMES": 1000, "self": self, "CS_SP": CS_SP})   # noqa: S102
    written.append((CS_SP.mdpsZeroOffsetDeg, CS_SP.mdpsZeroOffsetN, CS_SP.mdpsZeroOffsetValid))
  assert written == [(0.0, 0, False), (0.0, 0, False), (0.12, 600, True), (0.0, 0, False), (0.13, 1200, True), (0.0, 0, False)]
  # and again every MDPS_ZERO_LOG_REFRESH_FRAMES (each segment carries the value)
  assert card_mod.MDPS_ZERO_LOG_REFRESH_FRAMES == 1000
  w = []
  for k in range(2500):
    self.CI.CS.mdps_zero = (0.13, 1300 + k, True)
    CS_SP = types.SimpleNamespace(mdpsZeroOffsetDeg=0.0, mdpsZeroOffsetN=0, mdpsZeroOffsetValid=False)
    exec(code, {"MDPS_ZERO_LOG_ON_CHANGE": True, "MDPS_ZERO_LOG_REFRESH_FRAMES": 1000, "self": self, "CS_SP": CS_SP})   # noqa: S102
    if CS_SP.mdpsZeroOffsetValid:
      w.append(k)
  assert w == [998, 1998]   # 1000 frames after the last change above (written at its 5th frame), then every 1000
  # the learning itself is untouched (carstate / mdps_zero.py not changed by this phase)
  assert "MDPS_ZERO_LEARN = True" in src("opendbc_repo/opendbc/car/hyundai/values.py")


def test_extractor_holds_the_last_written_offset_and_nan_for_unwritten_oneside():
  from phase_tests.test_phase75_extract import rx, ev, T0
  ex = rx.Extractor(); msgs = []
  vals = {0: (0.0, 0, False), 10: (0.2, 700, True), 20: (0.0, 0, False), 30: (0.25, 900, True)}
  cur = (0.0, 0, False)
  for i in range(40):
    t = T0 + i * 0.01
    e, _ = ev(t, "carState"); msgs.append(e)
    e, x = ev(t, "carStateSP")
    v = vals.get(i, (0.0, 0, False))
    x.mdpsZeroOffsetDeg, x.mdpsZeroOffsetN, x.mdpsZeroOffsetValid = v
    msgs.append(e)
    e, c = ev(t, "controlsState"); msgs.append(e)
    if i >= 35:
      c.laneOneSide, c.laneOneSideErrLeftM = True, -0.5
    cur = v if v != (0.0, 0, False) else cur
  for m in msgs:
    ex.feed(m)
  d = ex.result()
  assert d["mdps_b"][5] == 0.0 and d["mdps_b"][15] == pytest.approx(0.2) and d["mdps_b"][25] == pytest.approx(0.2)
  assert d["mdps_b"][35] == pytest.approx(0.25) and d["mdps_b_ok"][25] and int(d["mdps_b_n"][25]) == 700
  assert np.isnan(d["os_el"][10]) and not d["os_flag"][10] and d["os_flag"][37] and d["os_el"][37] == pytest.approx(-0.5)


def test_encoderd_wait_removed():
  s = src("openpilot/system/loggerd/encoderd.cc")
  assert "ENCODERD_SUB_WAIT_MS" not in s and "sleep_for(200" not in s


def test_manager_process_list_only_on_change():
  import openpilot.system.manager.manager as mgr
  assert mgr.RUNNING_LOG_ON_CHANGE is True
  s = src("openpilot/system/manager/manager.py")
  i = s.index("if not RUNNING_LOG_ON_CHANGE or running != running_prev:")
  assert s.index("print(running)") > i and s.index("cloudlog.debug(running)") > i
  assert "running_prev = running" in s and "running_prev = None" in s


def test_kept_items():
  # the 2 s durable flush (Phase 141 log-1) and steerGuardFlags stay
  assert "DurableSyncer" in src("openpilot/system/loggerd/loggerd.cc")
  assert "CS_SP.steerGuardFlags = int(getattr(self.CI.CC, 'guard_flags', 0)) & 0xFF" in src("openpilot/selfdrive/car/card.py")


# ====================================================================== cruise-main blip: logs
class _CP:
  def __init__(self, acc_enable, frames):
    self.vl = {"TCS": {"ACCEnable": 0, "ACC_REQ": 0, "DriverBraking": 1}, "SCC_CONTROL": {"MainMode_ACC": acc_enable, "ACCMode": 0},
               "CRUISE_BUTTONS_ALT": dict(frames[-1]) if frames else {}}
    self.vl_all = {"CRUISE_BUTTONS_ALT": {k: [f[k] for f in frames] for k in (frames[0] if frames else {})}}


def test_cruise_available_falling_edge_logged_once_and_log_only(monkeypatch):
  from opendbc.car.hyundai import carstate as csm
  lines = []
  monkeypatch.setattr(csm.carlog, "warning", lambda s: lines.append(s))
  cs = csm.CarState.__new__(csm.CarState)
  cs.cruise_btns_msg_canfd = "CRUISE_BUTTONS_ALT"
  from collections import deque
  cs.main_buttons, cs.cruise_buttons = deque([0] * 8, maxlen=8), deque([0] * 8, maxlen=8)
  cs.cruise_avail_prev, cs.cruise_avail_off_frames, cs.cruise_avail_log_age, cs.cruise_avail_log_skipped = None, 0, 10**6, 0
  cs.cruise_avail_drop_logged = False
  fr = [dict(COUNTER=5, CRUISE_BUTTONS=0, ADAPTIVE_CRUISE_MAIN_BTN=1, NORMAL_CRUISE_MAIN_BTN=0, LDA_BTN=0)]

  class _Boom:   # reading it would mean a skipped edge was formatted
    @property
    def vl(self):
      raise AssertionError("formatted a skipped edge")
  seq = [True] * 5 + [False] * 30 + [True] * 3 + [False, True] * 20 + [False] * 2 + [True] * 30
  for k, a in enumerate(seq):
    c = _CP(1 if a else 0, fr) if k < 38 else _Boom()
    cs._cruise_avail_log(c, c, a)
  fell = [x for x in lines if "fell" in x]
  back = [x for x in lines if "back after" in x]
  assert len(fell) == 1 and "MainMode_ACC=0" in fell[0] and "DriverBraking=1" in fell[0] and "ADAPTIVE_CRUISE_MAIN_BTN=1" in fell[0] and "COUNTER=5" in fell[0]
  # a 'back' line only for the logged fall: a chattering available writes nothing more within the gap
  assert len(back) == 1 and "back after 30 frames" in back[0]
  assert cs.cruise_avail_log_skipped == 21   # the later falls came within CRUISE_AVAIL_DROP_LOG_GAP_FRAMES
  # after the gap: the next fall and its return are logged again, with the skipped count
  for a in [False] * 3 + [True]:
    c = _CP(1 if a else 0, fr)
    cs._cruise_avail_log(c, c, a)
  assert len(lines) == 4 and "(skipped 21)" in lines[2] and "back after 3 frames" in lines[3]
  src_cs = src("opendbc_repo/opendbc/car/hyundai/carstate.py")
  # after the MADS update (the final available) and the op-long override
  i_log = src_cs.index("      self._cruise_avail_log(cp_cam if self.CP.flags & HyundaiFlags.CANFD_CAMERA_SCC else cp, cp,")
  assert src_cs.index("MadsCarState.update_mads_canfd(self, ret, can_parsers)") < i_log
  # log only: nothing in the method writes ret / a CarState field
  i = src_cs.index("  def _cruise_avail_log(")
  body = src_cs[i:src_cs.index("\n  @staticmethod", i)]
  assert "ret." not in body and "main_cruise_enabled" not in body


def test_extractor_button_frames_and_avail_drop():
  from phase_tests.test_phase75_extract import rx, ev, can_frames, T0
  assert rx.VERSION >= 16   # (Phase 155: v17)

  def btn(cb=0, main=0, lda=0, normal=0, ctr=0):
    d = bytearray(16); d[2] = ctr; d[4] = (cb << 4) | (main << 2) | (lda << 7) | (ctr & 3); d[5] = normal << 1 | 0x60
    d[6] = ctr // 7   # running values as on the car (byte 4 bits 0-1, byte 6)
    return bytes(d)
  ex = rx.Extractor(); msgs = []
  for i in range(200):
    t = T0 + i * 0.01
    e, c = ev(t, "carState"); msgs.append(e)
    c.cruiseState.available = not (100 <= i < 150)
    e, cn = ev(t, "can", 1)
    main = 1 if 95 <= i < 99 else 0
    cb = 4 if 160 <= i < 165 else 0
    can_frames(cn, [(0x1AA, btn(cb=cb, main=main, ctr=i % 256), 1)])
    msgs.append(e)
  for m in msgs:
    ex.feed(m)
  d = ex.result()
  b = d["buttons"]
  assert [(int(x[1]), bool(x[2])) for x in b] == [(8, True), (8, False), (5, True), (5, False)]
  assert b[0][0] == pytest.approx(0.95, abs=1e-6) and b[2][0] == pytest.approx(1.60, abs=1e-6)
  assert d["btn_raw"].shape == (5, 12)                     # first frame + 4 button changes (counters ignored)
  ad = d["avail_drop"]
  assert ad.shape == (1, 12) and ad[0][0] == pytest.approx(1.0, abs=1e-6) and ad[0][10] == -1.0
  assert ad[0][1] == pytest.approx(0.99, abs=1e-6) and ad[0][3] == 0 and ad[0][9] == 1.0   # main released at 0.99, pressed in the second before
  # without 0x1AA / 0x10B frames the carState events are kept as before (test_phase75_extract)


def test_extractor_10b_pulses():
  """0x10B byte 10: bit 3 pulse before the main drop (e0 / e4 blips), bit 0 before ACC engages"""
  from phase_tests.test_phase75_extract import rx, ev, can_frames, T0
  ex = rx.Extractor(); msgs = []
  for i in range(300):
    t = T0 + i * 0.01
    e, c = ev(t, "carState"); msgs.append(e)
    c.cruiseState.available = not (100 <= i < 200)
    if i == 120:   # a carState event of a type the 0x1AA frames would supply: kept (no 0x1AA frames in this log)
      be = c.init("buttonEvents", 1); be[0].type = "mainCruise"; be[0].pressed = True
    b = bytearray(16); b[2] = i % 256; b[11] = 0x20 if i % 2 else 0x00
    b[10] = 0x08 if (92 <= i < 100 or 192 <= i < 200) else (0x01 if 250 <= i < 255 else 0x00)
    e, cn = ev(t, "can", 1); can_frames(cn, [(0x10B, bytes(b), 1)]); msgs.append(e)
  for m in msgs:
    ex.feed(m)
  d = ex.result()
  assert d["btn_10b"].shape == (7, 4)                       # first frame + 6 byte-10 changes (byte 11 ignored)
  # the 0x10B pulses are not written to buttons (physical button unconfirmed); carState's own events stay
  assert [(round(float(x[0]), 2), int(x[1]), bool(x[2])) for x in d["buttons"]] == [(1.2, 8, True)]
  # the candidate mapping stays available on request, from btn_10b
  assert [(int(x[1]), bool(x[2])) for x in rx.b10b_events(d["btn_10b"])] == [(8, True), (8, False), (8, True), (8, False),
                                                                             (9, True), (9, False)]
  assert "b10b_events" not in inspect.getsource(rx.Extractor._buttons)
  ad = d["avail_drop"]
  assert ad.shape == (1, 12) and ad[0][10] == pytest.approx(0.92, abs=1e-6) and ad[0][11] == 8


# ====================================================================== segment continuity checker
def _seg_check():
  spec = importlib.util.spec_from_file_location("seg_check", os.path.join(ROOT, "tools/i6nv3_bench/seg_check.py"))
  m = importlib.util.module_from_spec(spec); spec.loader.exec_module(m)
  return m


def test_seg_check_finds_the_holes():
  sc = _seg_check()
  names = [f"drivelog/5494f8f29b7fd585_000000e3--2a9b9cea4d--{i}--rlog.zst" for i in range(37) if i != 12]
  names += [f"drivelog/5494f8f29b7fd585_000000db--5fd9c0b6f8--{i}--rlog.zst" for i in range(58) if i not in (6, 7)]
  names += [f"drivelog/5494f8f29b7fd585_000000e4--0123456789--{i}--rlog.zst" for i in range(5)] + ["README.md", "video_x.hevc"]
  r = sc.check(names)
  assert r["000000e3--2a9b9cea4d"] == dict(n=36, max=36, missing=[12])
  assert r["000000db--5fd9c0b6f8"]["missing"] == [6, 7] and r["000000e4--0123456789"]["missing"] == []
  assert sc.ranges([3, 4, 5, 9]) == "3-5,9" and sc.ranges([]) == ""
  # a pruned list fills the hole
  assert sc.check(names, pruned=["5494f8f29b7fd585_000000e3--2a9b9cea4d--12--rlog.zst"])["000000e3--2a9b9cea4d"]["missing"] == []
  assert "--name-only" in src("tools/i6nv3_bench/seg_check.py")   # blobless: no blob is fetched
