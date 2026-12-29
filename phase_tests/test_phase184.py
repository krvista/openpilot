"""Phase 184 (report §214): the climb back after a gain cut of either post-step - the MDPS zero-offset shift's (Phase
156, mzc_gain_cap) and the trend catch-up step's (Phase 162, cc_gain_cap) - in one place (carcontroller._post_cut_rise,
values.py POST_STEP_CUT_RISE).

Phase 177 (report §209) made the shift's own climb faster, but the Phase 162 step re-applied its own 0.04 / frame climb to
any gain below the controller's, so in the integrated build it changed nothing. Now both steps and both climbs run
exactly as in the base build (their state is the base's in every frame), and one step after them lifts the message gain
toward the gain the two steps received, at most POST_STEP_CUT_RISE per frame, only on a frame with no hand by any test
of the chain (no EPS flag, no driver_pressed, raw |torque| < 60 Nm, STEERING_ANGLE_2 present), from the
POST_STEP_CUT_QUIET_FRAMES-th (3) such frame in a row, while one of the two climbs is engaged, with no hold freeze and no
rain. Every hand frame - so every strict frame - carries the base build's
message exactly. Kill: POST_STEP_CUT_RISE = 0.0 = the road build 6629c4257b exactly (BASE_DIGEST below was made by
running _trace() on 6629c4257b)."""
import contextlib
import hashlib
import os

import numpy as np
import pytest

from phase_tests.harness import PRESS_DEBOUNCE_FRAMES, PRESS_THRESHOLD_NM, Sim
from opendbc.car.hyundai import carcontroller as ccmod
from opendbc.car.hyundai.values import CarControllerParams as P

KPH = 1 / 3.6
ROOT = os.path.normpath(os.path.join(os.path.dirname(__file__), ".."))
# sha256 of _trace() on the road build 6629c4257b (it has no POST_STEP_CUT_RISE): the kill reproduces it
BASE_DIGEST = "058597d34444e1ae9a19ecf9445f68d40830c728e45527c25ee69532ec024f02"
# sha256 of _trace() with the shipped switches (POST_STEP_CUT_RISE 1.0, POST_STEP_CUT_QUIET_FRAMES 3)
P184_DIGEST = "8b0a8658383f40104febc6972deadd78999ad4b009fe3513b7507b3438f78d67"
KILL = dict(POST_STEP_CUT_RISE=0.0)
Q = 3   # values.py POST_STEP_CUT_QUIET_FRAMES (shipped): the lift acts from the 3rd frame without a hand


@pytest.fixture
def _before_phase203():
  """the digest of test_kill_is_the_road_build and the frame by frame comparison of the fuzz test with the base build are those
  of the build before Phase 203 (within 2 s of a press the message gain goes to 0 while the chain's angle and the angle
  sent stand a degree or more beyond the wheel; the angle sent is not the same in the two builds the fuzz test compares, so
  the base build can be at 0 where the other keeps its own gain): held off on these tests, its own tests are in
  test_phase203.py"""
  saved = P.PULL_AWAY_CUT
  P.PULL_AWAY_CUT = False
  yield
  P.PULL_AWAY_CUT = saved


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


def src(rel):
  with open(os.path.join(ROOT, rel), encoding="utf-8") as f:
    return f.read()


def run(sc, b, **kw):
  """per frame (active, bus angle, message gain, shift (CAN units), strict, hand by any test, lifted, rain mode);
  STEERING_ANGLE_2 = wheel + b, the learned offset c (sc['c'] or b) fed. strict = EPS flag, driver_pressed or raw >=
  FAST_RETURN_NM not falling; hand = strict, or raw >= 60 Nm. sc may carry pressed (EPS flag; else the carstate
  debounce), blinker, wiper, lat, rej."""
  n = len(sc['tq'])
  out = []
  with cfg(**kw):
    s = Sim()
    run_ = 0
    for k in range(n):
      tq = float(sc['tq'][k])
      run_ = run_ + 1 if abs(tq) > PRESS_THRESHOLD_NM else 0
      eps = bool(sc['pressed'][k]) if 'pressed' in sc else run_ >= PRESS_DEBOUNCE_FRAMES
      c = float(sc['c'][k]) if 'c' in sc else float(b)
      w = float(sc['wheel'][k])
      wip = bool(sc['wiper'][k]) if 'wiper' in sc else False
      s.step(v=sc['v'] * KPH, tq=tq, wheel=w, cmd=float(sc['cmd'][k]), mdps_angle_2=w + b,
             lat_active=bool(sc['lat'][k]) if 'lat' in sc else True, cruise_enabled=True, lane_prob_min=1.0,
             pressed=eps, blinker=bool(sc['blinker'][k]) if 'blinker' in sc else False, wiper=wip,
             wiper_mode=(2 if wip else None), tx_rejected=bool(sc['rej'][k]) if 'rej' in sc else False,
             mdps_zero_fast=(c, c, 30))
      m, cc = s.lkas_alt(), s.cc
      tqa = abs(tq)
      strict = eps or bool(cc.driver_pressed) or (tqa >= P.FAST_RETURN_NM and not cc.fr_falling)
      out.append((int(m['LKAS_ANGLE_ACTIVE']), float(m['ADAS_StrAnglReqVal']), float(m['ADAS_ACIAnglTqRedcGainVal']),
                  int(cc.mzc_bus_c), bool(strict), bool(strict or tqa >= 60.0), bool(getattr(cc, 'pcr_lifted', False)),
                  bool(cc.rain_active or cc.rain_w >= P.RAIN_CLIMB_MIN_W or cc.rain_lim_rate is not None)))
  return out


def spike(n=900, at=400, tq=-300.0, length=1, v=60.0, cmd=3.0, wheel=1.0):
  t = np.zeros(n)
  t[at:at + length] = tq
  return dict(v=v, tq=t, cmd=np.full(n, cmd), wheel=np.full(n, wheel))


def fuzz(seed, n=3000):
  """spikes (1-5 frames 120-400 Nm, the cut) followed by: a 0 -> 400 Nm hand 0-3 frames later, slow 115-125 Nm
  crossings, a falling 270 -> 125 Nm tail then a rise, EPS flag pulses, lateral off / on (a hand at re-engagement), a
  blinker stretch with a re-press, a 60-119 Nm hand that the debounce counts, then 200 Nm; a drifting learned offset,
  rare rejected echoes; even seeds in rain (wiper on)"""
  rng = np.random.default_rng(seed)
  tq, pr, bl, lat = np.zeros(n), np.zeros(n, bool), np.zeros(n, bool), np.ones(n, bool)
  k = 60
  while k < n - 80:
    f, sg, ln = int(rng.integers(0, 7)), float(rng.choice([-1, 1])), int(rng.integers(1, 6))
    tq[k:k + ln] = sg * rng.uniform(120, 400, ln)
    j = k + ln
    if f == 0:
      g = int(rng.integers(0, 4))
      tq[j:j + g] = sg * rng.uniform(0, 50, g)
      tq[j + g:j + g + int(rng.integers(1, 40))] = sg * 400.0
    elif f == 1:
      L = int(rng.integers(20, 60))
      tq[j:j + L] = sg * (115 + 5 * np.sin(np.arange(L) / rng.uniform(1.5, 4.0)))
    elif f == 2:
      L, R = int(rng.integers(5, 25)), int(rng.integers(1, 15))
      tq[j:j + L] = sg * np.linspace(270, 125, L)
      tq[j + L:j + L + R] = sg * np.linspace(130, 260, R)
    elif f == 3:
      g, q = int(rng.integers(0, 4)), int(rng.integers(1, 4))
      pr[j + g:j + g + q] = True
      tq[j + g:j + g + q] = sg * rng.uniform(0, 100, q)
    elif f == 4:
      g, L = int(rng.integers(1, 6)), int(rng.integers(1, 20))
      lat[j + g:j + g + L] = False
      if rng.random() < 0.5:
        tq[j + g + L:j + g + L + 3] = sg * 300.0
    elif f == 5:
      L, g = int(rng.integers(10, 80)), int(rng.integers(1, 10))
      bl[j - 5:j + L] = True
      tq[j + g:j + g + int(rng.integers(1, 20))] = sg * rng.uniform(120, 350)
    else:
      L = int(rng.integers(3, 12))
      tq[j:j + L] = sg * rng.uniform(60, 119)
      tq[j + L:j + L + 5] = sg * 200.0
    k += int(rng.integers(80, 300))          # (room for the shift to build up again: the cut needs one on the bus)
  i = np.arange(n)
  b = float(rng.choice([0.6, -0.6, 1.0, -1.0, 1.4, -1.4]))
  # the EPS flag: the pulses above, or the carstate debounce (5 frames > PRESS_THRESHOLD_NM)
  above = np.abs(tq) > PRESS_THRESHOLD_NM
  for k2 in range(PRESS_DEBOUNCE_FRAMES - 1, n):
    pr[k2] |= bool(above[k2 - PRESS_DEBOUNCE_FRAMES + 1:k2 + 1].all())
  sc = dict(v=float(rng.uniform(25, 110)), tq=tq, lat=lat, pressed=pr, blinker=bl, wiper=np.full(n, seed % 2 == 0),
            cmd=4.0 * np.sin(i / rng.uniform(60, 250)) + rng.uniform(-2, 2), wheel=3.0 * np.sin(i / rng.uniform(80, 280)),
            c=np.clip(np.cumsum(rng.normal(0, 0.01, n)) + b, -1.6, 1.6), rej=rng.random(n) < 0.001)
  return sc, b


def trend(n=1200, v=80.0, at=700, tq=-200.0, length=3, rev=3.0):
  """Phase 162's corner ramp (the step on the bus, test_phase162.ramp) and a short hard hand in a frame in which the
  request drops by `rev` deg (the wire slews back inside the panda window while the step has to come off: the step's
  own cut, Phase 162 test_window_blocked_hard_frame_lowers_the_gain_and_climbs_back)"""
  cmd = np.full(n, 2.0)
  for k in range(300, n):
    cmd[k] = cmd[k - 1] + (0.015 if k < 900 else 0.0)
  cmd[at:] -= rev
  wheel = np.empty(n)
  wheel[0] = 2.0
  for k in range(1, n):
    wheel[k] = wheel[k - 1] + 0.1 * (cmd[k - 1] - wheel[k - 1])
  t = np.zeros(n)
  t[at:at + length] = tq
  return dict(v=v, cmd=cmd, wheel=wheel, tq=t, lat=np.arange(n) >= 40)


def _trace():
  """sha256 of the messages (active, bus angle, gain) of the scripted scenarios and fuzz seeds above, as the switches
  stand (the only input that is not the road build's: the scenario runner)"""
  h = hashlib.sha256()
  scs = [(spike(), 0.8), (spike(tq=300.0, cmd=-3.0, wheel=-1.0), -0.6), (spike(length=5), 1.2),
         (trend(), 0.6), (trend(tq=200.0, length=2), 0.0), (trend(length=40), 0.0)]
  scs += [fuzz(sd, 2500) for sd in (1, 2, 3)]
  for sc, b in scs:
    for r in run(sc, b):
      h.update(b"%d,%.4f,%.4f;" % r[:3])
  return h.hexdigest()


# ====================================================================== constants, kill, clones
def test_constants():
  assert P.POST_STEP_CUT_RISE == 1.0 and P.ACIGAIN_RATE_UP_CAP_V[0] == 0.04
  assert P.MDPS_ZERO_COMP is True and P.CMD_CATCHUP is True and P.MDPS_ZERO_COMP_HAND_DEBOUNCE == 5
  assert P.MDPS_ZERO_COMP_HAND_NM == P.MDPS_ZERO_COMP_PREFADE_NM == 60.0 and P.FAST_RETURN_NM == 120.0
  assert P.CMD_CATCHUP_SOFT_NM == 90.0 and P.CMD_CATCHUP_HARD_NM == 115.0
  # the press thresholds are untouched (350 / 280 / 5)
  assert P.ACIGAIN_PRESS_RAW_NM == 350.0 and P.FAST_RETURN_TOP_NM == 280.0 and P.DRIVER_PRESSED_FRAMES == 5
  assert P.POST_STEP_CUT_QUIET_FRAMES == Q == 3
  assert ccmod._P184_PCR == frozenset(('pcr_last', 'pcr_lifted', 'pcr_quiet'))


@pytest.mark.usefixtures("before_phase325")   # (Phase 325, later: digests of an earlier build over drives with let-gos)
@pytest.mark.usefixtures("before_phase319")   # (Phase 319, later: digests of an earlier build over drives with sudden grabs)
@pytest.mark.usefixtures("_before_phase203")
def test_kill_is_the_road_build():
  with cfg(**KILL):
    assert _trace() == BASE_DIGEST
  assert _trace() == P184_DIGEST
  assert P184_DIGEST != BASE_DIGEST


def test_kill_never_calls_the_step(monkeypatch):
  called = []
  monkeypatch.setattr(ccmod.CarController, '_post_cut_rise', lambda self, g, *a: called.append(1) or g)
  with cfg(**KILL):
    run(spike(), 0.8)
  assert not called
  run(spike(n=420), 0.8)
  assert len(called) == 420


def test_clones_skip_the_state_and_do_not_run_it():
  cc = Sim().cc
  assert all(k in vars(cc) for k in ccmod._P184_PCR)
  cc.p145_kind = 'p138'
  cc.mzc_gain_cap, cc.pcr_last = 0.5, 0.7
  assert cc._post_cut_rise(0.5, 1.0, True, False, 0.0, True) == 0.5 and cc.pcr_last == 0.7
  # the convergence check skips this state: two controllers that differ only there are the same
  a, b = Sim().cc, Sim().cc
  a.pcr_last, a.pcr_lifted, a.pcr_quiet = 0.3, True, 7
  assert a._p145_same(b)
  a.mzc_bus_c = 3
  assert a._p145_same(b)                 # (the shift's own state is skipped too, as before)
  a.aci_gain_last = 0.123
  assert not a._p145_same(b)


def test_e184_digest_leaves_the_state_out():
  assert '"pcr_"' in src("tools/i6nv3_bench/probes/qa/e184_solo_identity.py")


# ====================================================================== the climb after a cut
@pytest.mark.parametrize("rise", [0.1, 1.0])
def test_spike_returns_fast(rise):
  """a 1-frame 300 Nm road spike (strict) cuts the gain as before; from the 3rd frame after it without a hand the gain
  climbs at `rise` toward the gain without the post-steps, the bus angle and the shift untouched"""
  sc = spike()
  base = run(sc, 0.8, **KILL)
  new = run(sc, 0.8, POST_STEP_CUT_RISE=rise)
  off = run(sc, 0.8, MDPS_ZERO_COMP=False, CMD_CATCHUP=False, **KILL)
  assert new[400] == base[400] and base[400][2] < off[400][2] - 0.2          # the cut itself is the base's
  assert base[401][2] < off[401][2] - 0.2                                   # base: still climbing at 0.04 / frame
  assert new[401] == base[401] and new[402] == base[402]                    # the first two quiet frames: the base's
  assert new[403][6] and new[403][2] > base[403][2]
  assert all(new[k][2] - new[k - 1][2] <= rise + 1e-9 for k in range(401, 440))
  if rise == 1.0:
    assert new[403][2] == off[403][2]                                       # back at once
  lim = 0.6 if rise == 1.0 else 0.75                                       # (the deficit against the gain without the steps)
  assert sum(off[k][2] - new[k][2] for k in range(400, 440)) < lim * sum(off[k][2] - base[k][2] for k in range(400, 440))
  for k in range(len(new)):
    assert base[k][2] - 1e-9 <= new[k][2] <= off[k][2] + 1e-9, k
    assert new[k][:2] + new[k][3:6] == base[k][:2] + base[k][3:6], k      # bus angle, shift, strict / hand: the base's
    assert new[k][6] == (new[k][2] > base[k][2]), k


@pytest.mark.parametrize("b", [0.0, 0.6])
def test_phase162_cut_returns_fast_too(b):
  """the trend catch-up step's own cut (a 3-frame hard hand while the request turns back, Phase 162): the base climbs
  back from the cut at 0.04 / frame, the message returns to the gain without the post-steps on the 3rd frame without
  a hand; hand frames carry the base's message; with the hand held for 40 frames the climb ends under the hand"""
  sc = trend()
  base = run(sc, b, **KILL)
  new = run(sc, b)
  nop = run(sc, b, MDPS_ZERO_COMP=False, CMD_CATCHUP=False, **KILL)
  assert base[701][2] < 0.1 < nop[701][2] - 0.5 and base[703][2] < nop[703][2] - 0.5   # the cut, and the slow climb
  lifted = [k for k in range(len(new)) if new[k][6]]
  assert lifted and min(lifted) == 705 and new[705][2] == nop[705][2]
  for k in range(len(new)):
    if new[k][5]:
      assert new[k] == base[k], k
    assert new[k][:2] == base[k][:2] and base[k][2] - 1e-9 <= new[k][2] <= nop[k][2] + 1e-9, k
  sc = trend(length=40)
  assert run(sc, b) == run(sc, b, **KILL)


@pytest.mark.parametrize("gap", [0, 1, 2, 3, 5, 12])
def test_strict_repress_carries_the_base_message(gap):
  """a spike, `gap` frames without a hand (from the 3rd the fast climb), then a strict re-press: every strict frame - and
  every hand frame - carries exactly the base's message; a re-press within two frames sees no lift at all"""
  n = 900
  tq = np.zeros(n)
  tq[400] = -300.0
  tq[401 + gap:401 + gap + 25] = -260.0
  sc = dict(spike(n=n), tq=tq)
  base = run(sc, 0.8, **KILL)
  new = run(sc, 0.8)
  st = [k for k in range(n) if new[k][4]]
  assert len(st) >= 20 and all(base[k][4] for k in st)
  for k in range(n):
    if new[k][5]:
      assert new[k][:6] == base[k][:6], k
  if gap >= Q:
    assert any(new[k][2] > base[k][2] + 0.05 for k in range(401, 401 + gap))   # the climb in between is faster
  else:
    assert new[:401 + gap + 25] == base[:401 + gap + 25]


@pytest.mark.parametrize("hold_nm", [60.0, 80.0, 119.0])
@pytest.mark.parametrize("hold", [4, 5])
def test_held_or_pending_hand_frames_are_the_base(hold_nm, hold):
  """after the spike the raw torque stays at `hold_nm` for `hold` frames (4: pending for the shift's debounce; 5: the 5th
  counted; at 90 Nm and more also a Phase 162 soft hand): no lift on any of them; the lift starts on the 3rd frame
  below 60 Nm"""
  n = 900
  tq = np.zeros(n)
  tq[400] = -300.0
  tq[401:401 + hold] = -hold_nm
  sc = dict(spike(n=n), tq=tq)
  base = run(sc, 0.8, **KILL)
  new = run(sc, 0.8)
  e = 401 + hold
  assert all(new[k] == base[k] for k in range(e + Q - 1))
  assert base[e + Q - 1][2] < 0.98 and new[e + Q - 1][6] and new[e + Q - 1][2] > base[e + Q - 1][2]


@pytest.mark.parametrize("pattern", [(70.0, 30.0), (130.0, 0.0), (65.0, 55.0, 55.0)])
def test_a_hand_that_comes_and_goes_keeps_the_base_climb(pattern):
  """after the spike a hand that comes and goes (raw torque around 60 Nm, frame by frame, or a 130 Nm hand every other
  frame): never two frames in a row without a hand, so no lift - the message is the base's climb, not a gain that flips
  between it and the full gain. Once the hand stays away for 3 frames the lift acts."""
  n = 900
  tq = np.zeros(n)
  tq[400] = -300.0
  for i in range(24):
    tq[401 + i] = -pattern[i % len(pattern)]
  sc = dict(spike(n=n), tq=tq)
  base = run(sc, 0.8, **KILL)
  new = run(sc, 0.8)
  assert new[:425] == base[:425]
  assert any(base[k][2] < 0.95 for k in range(401, 425))                    # (the base is still climbing in there)
  with cfg(POST_STEP_CUT_QUIET_FRAMES=1):                                     # (the lift on every quiet frame flips)
    q1 = run(sc, 0.8)
  assert any(q1[k][6] for k in range(401, 425))


def test_the_step_gets_the_chain_hand_inputs(monkeypatch):
  """the call site hands the step the hand inputs the chain's own tests use: grip = the EPS flag or driver_pressed, tqa =
  raw |torque|. After a hard press (600 Nm for 11 frames) driver_pressed - the hold-compensated latch with its counter -
  stays on for a few frames in which raw torque is already 0 and the EPS flag is off: strict frames by the owner's rule
  that only driver_pressed marks. The fuzz and the scenarios above would pass with driver_pressed left out of grip (after
  such a press the gain path's own press yield keeps the gain low, so nothing is lifted there), so the wiring is pinned
  here."""
  seen = []
  orig = ccmod.CarController._post_cut_rise

  def spy(self, gain_tx, g_free, active, grip, tqa, s2_ok):
    seen.append((bool(grip), bool(self.driver_pressed), float(tqa)))
    return orig(self, gain_tx, g_free, active, grip, tqa, s2_ok)

  monkeypatch.setattr(ccmod.CarController, '_post_cut_rise', spy)
  n = 600
  tq = np.zeros(n)
  tq[400] = -300.0
  tq[401:412] = -600.0
  run(dict(spike(n=n), tq=tq), 0.8)
  assert len(seen) == n
  assert all(g or not dp for g, dp, _ in seen)                              # driver_pressed is a hand for the step
  assert sum(dp and t < 60.0 for _, dp, t in seen) >= Q                     # (the latch's tail: raw torque already 0)
  assert all(t == pytest.approx(abs(tq[k])) for k, (_, _, t) in enumerate(seen))   # raw torque, not a compensated one


@pytest.mark.usefixtures("_before_phase203")
@pytest.mark.parametrize("seed", [1, 2, 3, 4, 5, 6])
def test_fuzz_hand_frames_carry_the_base_message(seed):
  """fuzz with spikes and presses (odd seeds dry, even seeds rain): every hand frame (so every strict frame) carries the
  base's message; on strict frames the gain and gain x |bus - wheel| (SAS and STEERING_ANGLE_2) are not above the base
  nor the comp-off build; every frame: the bus angle and shift are the base's, the gain between the base's and the gain
  without both post-steps"""
  sc, b = fuzz(seed)
  new = run(sc, b)
  base = run(sc, b, **KILL)
  off = run(sc, b, MDPS_ZERO_COMP=False, **KILL)
  nop = run(sc, b, MDPS_ZERO_COMP=False, CMD_CATCHUP=False, **KILL)
  nst = lifted = 0
  for k in range(len(new)):
    N, B = new[k], base[k]
    assert N[4] == B[4] and N[5] == B[5], k                                 # the same strict / hand frames
    assert N[:2] == B[:2] and N[3] == B[3], k                               # activity, bus angle, shift
    if N[5]:
      assert N == B, k
    lifted += N[6]
    if N[0] != 2:
      continue
    assert B[2] - 1e-9 <= N[2], k
    if nop[k][0] == 2:
      assert N[2] <= nop[k][2] + 1e-9, k
    if N[4]:
      nst += 1
      wh = float(sc['wheel'][k])
      for ref in (B, off[k]):
        gr = ref[2] if ref[0] == 2 else 0.0
        assert N[2] <= gr + 1e-9, (k, ref)
        for W in (wh, wh + b):
          assert N[2] * abs(N[1] - W) <= gr * abs(ref[1] - W) + 1e-6 if ref[0] == 2 else N[2] == 0.0, (k, W)
  assert nst > 100
  assert not any(r[6] and r[7] for r in new)                                # rain mode: never
  if seed % 2:
    assert lifted >= 2                                                       # dry: the lift acted


# ====================================================================== the step itself
def _cc():
  cc = Sim().cc
  cc.hcf_on, cc.rain_active, cc.rain_w, cc.rain_lim_rate = False, False, 0.0, None
  cc.pcr_quiet = 10                       # (no hand for a while: the quiet count is past POST_STEP_CUT_QUIET_FRAMES)
  return cc


@pytest.mark.parametrize("rise", [0.1, 0.5, 1.0])
def test_unit_rules(rise):
  """_post_cut_rise(gain_tx, g_free, active, grip, tqa, s2_ok): which frames are lifted and by how much"""
  with cfg(POST_STEP_CUT_RISE=rise):
    cc = _cc()
    cc.mzc_gain_cap, cc.pcr_last = 0.6, 0.6
    g = cc._post_cut_rise(0.64, 1.0, True, False, 0.0, True)
    assert abs(g - (1.0 if rise >= 1.0 else min(1.0, 0.6 + rise))) < 1e-9 and cc.pcr_lifted and cc.pcr_last == g
    for cap in ('mzc_gain_cap', 'cc_gain_cap'):                            # either climb-back engaged
      cc = _cc()
      setattr(cc, cap, 0.5)
      cc.pcr_last = 0.5
      assert cc._post_cut_rise(0.54, 0.9, True, False, 0.0, True) > 0.54
    # no lift: a hand by any test, no STEERING_ANGLE_2, no climb engaged, nothing to climb to (or below), hold freeze, rain
    # (125 / 279.9 Nm: a falling tail that is not strict - fr_falling - is still a hand by the shift's own test)
    for args, setup in (((True, 0.0, True), None), ((False, 60.0, True), None), ((False, 59.9, False), None),
                        ((False, 125.0, True), None), ((False, 279.9, True), None),
                        ((False, 0.0, True), 'idle'), ((False, 0.0, True), 'hcf'), ((False, 0.0, True), 'rain'),
                        ((False, 0.0, True), 'rain_w'), ((False, 0.0, True), 'rain_rate'), ((False, 0.0, True), 'top'),
                        ((False, 0.0, True), 'below')):
      cc = _cc()
      cc.mzc_gain_cap, cc.pcr_last = 0.5, 0.5
      g_free = 1.0
      if setup == 'idle':
        cc.mzc_gain_cap = cc.cc_gain_cap = None
      elif setup == 'hcf':
        cc.hcf_on = True
      elif setup == 'rain':
        cc.rain_active = True
      elif setup == 'rain_w':
        cc.rain_w = P.RAIN_CLIMB_MIN_W
      elif setup == 'rain_rate':
        cc.rain_lim_rate = 0.02
      elif setup == 'top':
        g_free = 0.54
      elif setup == 'below':                # (never lowers: the base's gain above the gain the steps received)
        g_free = 0.5
      assert cc._post_cut_rise(0.54, g_free, True, *args) == 0.54 and not cc.pcr_lifted, (args, setup)
      assert cc.pcr_last == 0.54
    cc = _cc()
    cc.mzc_gain_cap, cc.pcr_last = 0.5, 0.5
    assert cc._post_cut_rise(0.54, 1.0, True, False, 59.9, True) > 0.54    # just below the hand line
    # a passive frame (or no gain) clears the climb's reference and the quiet count; the lift waits Q quiet frames again
    cc = _cc()
    cc.mzc_gain_cap, cc.pcr_last = 0.5, 0.9
    assert cc._post_cut_rise(0.54, 1.0, False, False, 0.0, True) == 0.54 and cc.pcr_last is None and cc.pcr_quiet == 0
    cc.pcr_quiet = 10
    assert cc._post_cut_rise(None, 1.0, True, False, 0.0, True) is None and cc.pcr_last is None and cc.pcr_quiet == 0
    seq = [cc._post_cut_rise(0.54, 1.0, True, False, 0.0, True) for _ in range(Q)]
    assert seq[:-1] == [0.54] * (Q - 1) and seq[-1] == pytest.approx(min(1.0, 0.54 + rise))


def test_quiet_count():
  """the count of frames in a row without a hand by any test: a hand (EPS flag / driver_pressed, raw >= 60 Nm, no
  STEERING_ANGLE_2) restarts it; the lift needs POST_STEP_CUT_QUIET_FRAMES of them; 1 = from the first quiet frame"""
  for q in (1, 2, 3, 5):
    with cfg(POST_STEP_CUT_QUIET_FRAMES=q):
      for hand in ((True, 0.0, True), (False, 60.0, True), (False, 0.0, False), (False, float('nan'), True)):
        cc = _cc()
        cc.mzc_gain_cap = 0.5
        assert cc._post_cut_rise(0.54, 1.0, True, *hand) == 0.54 and cc.pcr_quiet == 0
        out = [cc._post_cut_rise(0.54, 1.0, True, False, 10.0, True) for _ in range(q + 1)]
        assert out == [0.54] * (q - 1) + [1.0, 1.0], (q, hand, out)
        assert cc.pcr_quiet == q + 1


def test_rate_climbs_from_the_message_sent_last():
  with cfg(POST_STEP_CUT_RISE=0.1):
    cc = _cc()
    cc.mzc_gain_cap, cc.pcr_last = 0.4, 0.4
    seq = [cc._post_cut_rise(g, 1.0, True, False, 0.0, True) for g in (0.44, 0.48, 0.52, 0.56)]
    assert seq == pytest.approx([0.5, 0.6, 0.7, 0.8])
    # a hand frame in between sends the base's gain; the climb restarts from it after Q quiet frames
    assert cc._post_cut_rise(0.6, 1.0, True, False, 200.0, True) == 0.6
    assert cc._post_cut_rise(0.64, 1.0, True, False, 0.0, True) == pytest.approx(0.64)
    assert cc._post_cut_rise(0.68, 1.0, True, False, 0.0, True) == pytest.approx(0.68)
    assert cc._post_cut_rise(0.62, 1.0, True, False, 0.0, True) == pytest.approx(0.78)
    # never below the base's gain, never above the free gain
    assert cc._post_cut_rise(0.9, 0.95, True, False, 0.0, True) == pytest.approx(0.9)    # (0.78 + 0.1 < the base's)
    assert cc._post_cut_rise(0.9, 0.95, True, False, 0.0, True) == pytest.approx(0.95)   # (0.9 + 0.1 > the free gain)


def test_placement_after_the_chain_and_before_the_envelope_step():
  s = src("opendbc_repo/opendbc/car/hyundai/carcontroller.py")
  i_cc = s.index("gain_tx, bus_tx = self._cmd_catchup_bus(")
  i_sent = s.index("self.mzc_gain_sent = gain_tx")
  i_ay = s.index("self.ay_msg_last = gain_tx if")
  i_pcr = s.index("gain_tx = self._post_cut_rise(")
  i_env = s.index("self.txl_passive = self._tx_envelope_passive(")
  assert i_cc < i_sent < i_ay < i_pcr < i_env
  assert "if CarControllerParams.POST_STEP_CUT_RISE > 0.0:" in s[i_ay:i_pcr]


def test_docs():
  c = src("CHANGELOG.md")
  assert c.index("* Phase 184 (") < c.index("* Phase 179 (") < c.index("* Phase 177 (")
  rules = src("tools/i6nv3_bench/STEERING_RULES.md")
  assert "POST_STEP_CUT_RISE" in rules and "Phase 184" in rules
  rep = src("tools/i6nv3_bench/ROUTE8_REPORT.md")
  assert "## §214 " in rep and "Phase 184" in rep
