"""Phase 154 (12-17, t215, report §190): the Phase 153 hold-climb freeze with a debounced release, a ratchet floor and an
immediate re-grab (owner 12-17: items 1 and 3 of report §188; the 0.2 s return is kept).

  (1) HOLD_CLIMB_RELEASE_FRAMES (15) / HOLD_CLIMB_RELEASE_HARD_NM (80): the freeze ends only when raw |torque| <
      HOLD_CLIMB_RELEASE_NM (120) for 15 frames in a row, or < 80 Nm on one frame; otherwise it stays on (e8: the
      release fired on one frame below 120 Nm with the hand still there, then the 0.2 s return jumped the gain 0 -> 0.9).
  (3) HOLD_CLIMB_RATCHET_FLOOR (0.5): the ratchet never takes the cap below 0.5 x the gain sent the frame before the
      onset (the message gain = min(gain without the freeze, cap) still follows a lower gain; the cap never rises while
      on). HOLD_CLIMB_REGRAB_FRAMES (100): an opposing hold during the climb-back or within 1 s after the release
      re-enters the freeze on that frame from the current cap, with the level and floor of the hold before.
  Only with HOLD_CLIMB_SOFT_FLAT and HOLD_CLIMB_RATCHET (Phase 153). Kill: RELEASE_FRAMES = 1 and RELEASE_HARD_NM = 0,
  RATCHET_FLOOR = 0, REGRAB_FRAMES = 0; all four = Phase 153 bit for bit (test_phase153 P153_DIGEST, made on the main
  tree 2502518b4); HOLD_CLIMB_RATCHET = False = Phase 152 as before."""
import numpy as np
import pytest

from phase_tests.harness import Sim
from phase_tests.test_phase148 import (HEAD_DIGEST, P148_DIGEST, KPH, _HOD, _HodCC, _trace, cfg, fuzz, hold_sc, src)
from phase_tests.test_phase150 import P150_DIGEST
from phase_tests.test_phase152 import P152_DIGEST, fl, gains
from phase_tests.test_phase153 import P153_DIGEST, P153_KILL
from opendbc.car.hyundai import carcontroller as ccmod
from opendbc.car.hyundai.values import CarControllerParams as P

GRID = 0.004
RF = 15


def run(sc, rain_w=None):
  """per frame (active, angle, gain, guard flags, bound, freeze on, cap, flat, floor)"""
  s = Sim()
  s.cc.__class__ = _HodCC
  out = []
  for k in range(len(sc['tq'])):
    _HOD[0] = int(sc['hod'][k])
    if rain_w is not None:
      s.cc.rain_w = rain_w
    s.step(v=sc['v'] * KPH, tq=float(sc['tq'][k]), wheel=float(sc['wheel'][k]), cmd=float(sc['cmd'][k]),
           lat_active=bool(sc['lat'][k]), cruise_enabled=True, lane_prob_min=1.0)
    m = s.lkas_alt()
    out.append((int(m['LKAS_ANGLE_ACTIVE']), float(m['ADAS_StrAnglReqVal']), float(m['ADAS_ACIAnglTqRedcGainVal']),
                int(getattr(s.cc, 'guard_flags', 0)), bool(s.cc.hcf_bound), bool(s.cc.hcf_on), s.cc.hcf_cap,
                s.cc.hcf_flat, s.cc.hcf_floor))
  return out


def on_of(rows):
  return np.array([r[5] for r in rows])


def releases(rows):
  on = on_of(rows)
  return np.flatnonzero(on[:-1] & ~on[1:]) + 1


def check_on(rows, g, gr):
  """while on: the cap never rises and is never below the floor (unless it started below it), the message gain =
  min(gain without it, cap) and never rises except back up to at most the floor after the gain without it went below
  the floor; the floor <= the level; not on: no level / floor"""
  for k, r in enumerate(rows):
    if not r[5]:
      assert r[7] is None and r[8] is None
      continue
    assert r[7] is not None and r[8] is not None and r[8] <= r[7] + 1e-9
    if r[0] == 2:
      assert g[k] == pytest.approx(min(gr[k], r[6]), abs=1e-9)
    if k and rows[k - 1][5]:
      assert r[6] <= rows[k - 1][6] + 1e-9
      assert r[6] >= min(r[8], rows[k - 1][6]) - 1e-9                 # the ratchet stops at the floor
      # the message gain rises only back up toward the floor after the gain without it went below it (min(gain, cap))
      assert g[k] <= g[k - 1] + 1e-9 or (g[k] <= r[8] + 1e-9 and gr[k - 1] < r[8] - 1e-9), k
      assert (r[7], r[8]) == (rows[k - 1][7], rows[k - 1][8])
    elif k:
      # the onset / re-grab frame: no rise either, except (a re-grab) back up toward the floor as above
      assert g[k] <= g[k - 1] + 1e-9 or (g[k] <= r[8] + 1e-9 and gr[k - 1] < r[8] - 1e-9), k


def step(cc, g, tq, err=3.0):
  o = cc._hold_climb_freeze(g, True, float(tq), err, False, -1)
  cc.aci_gain_wire = o
  return o


def onset(cc, g=1.0):
  cc.aci_gain_wire = g
  cc.hcf_run = P.HOLD_CLIMB_FRAMES - 1
  return step(cc, g, -250.0)


# ====================================================================== constants / kill switches
@pytest.mark.usefixtures("before_phase220")
def test_constants():
  assert (P.HOLD_CLIMB_RELEASE_FRAMES, P.HOLD_CLIMB_RELEASE_HARD_NM) == (RF, 80.0)
  assert (P.HOLD_CLIMB_RATCHET_FLOOR, P.HOLD_CLIMB_REGRAB_FRAMES) == (0.5, 100)
  assert P.HOLD_CLIMB_RATCHET is True and P.HOLD_CLIMB_SOFT_FLAT is True and P.HOLD_CLIMB_SOFT is True
  assert P.HOLD_CLIMB_FREEZE is True and P.HOLD_CLIMB_RELEASE_RAMP is True
  assert (P.HOLD_CLIMB_SCALE, P.HOLD_CLIMB_DROP_RATE, P.HOLD_CLIMB_RETURN_FRAMES) == (0.8, 0.02, 20)   # 0.2 s return kept
  assert (P.HOLD_CLIMB_NM, P.HOLD_CLIMB_RELEASE_NM, P.HOLD_CLIMB_FRAMES, P.HOLD_CLIMB_FRAMES_HOD0) == (150.0, 120.0, 10, 30)
  assert P.ACIGAIN_PRESS_RAW_NM == 350.0 and P.FAST_RETURN_TOP_NM == 280.0
  assert {'hcf_low', 'hcf_floor', 'hcf_since', 'hcf_rg', 'hcf_sgn'} <= ccmod._P148_HCF
  cc = Sim().cc
  assert (cc.hcf_low, cc.hcf_floor, cc.hcf_since, cc.hcf_rg, cc.hcf_sgn) == (0, None, 0, None, 0.0)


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


@pytest.mark.usefixtures("before_phase350")   # (Phase 350, later: digests of an earlier build over drives with sudden grabs)
@pytest.mark.usefixtures("before_phase264")   # (Phase 264, later: digests of earlier builds over drives with a let-go below 60 km/h)
@pytest.mark.usefixtures("_before_phase203")
@pytest.mark.usefixtures("before_phase204")   # the float-form freeze alone (Phase 204 held off)
def test_kill_switches(monkeypatch):
  monkeypatch.setattr(P, "CMD_CATCHUP", False)   # Phase 162 (later): one 0.1-deg step on the bus angle on a confirmed trend
  with cfg(**P153_KILL):
    assert _trace() == P153_DIGEST                   # all four = Phase 153
  with cfg(HOLD_CLIMB_RATCHET=False):
    assert _trace() == P152_DIGEST                   # Phase 152 (Phase 154 acts on the ratchet only)
  with cfg(HOLD_CLIMB_SOFT_FLAT=False):
    assert _trace() == P150_DIGEST
  with cfg(HOLD_CLIMB_SOFT=False):
    assert _trace() == P148_DIGEST
  with cfg(HOLD_CLIMB_FREEZE=False):
    assert _trace() == HEAD_DIGEST
  new = _trace()
  assert new not in (HEAD_DIGEST, P148_DIGEST, P150_DIGEST, P152_DIGEST, P153_DIGEST)
  # each switch alone acts in the digest scenarios
  for kv in (dict(HOLD_CLIMB_RELEASE_HARD_NM=0.0), dict(HOLD_CLIMB_RATCHET_FLOOR=0.0)):
    with cfg(**kv):
      assert _trace() != new


# ====================================================================== unit: (1) release debounce
def test_release_debounce_unit():
  cc = Sim().cc
  onset(cc)
  for _ in range(20):
    step(cc, 1.0, -250.0)
  # a hand still there below 120 Nm (>= 80): stays on for RF - 1 frames, the counter restarts when it comes back
  for k in range(RF - 1):
    step(cc, 1.0, -110.0)
    assert cc.hcf_on and cc.hcf_low == k + 1
  step(cc, 1.0, -130.0)
  assert cc.hcf_on and cc.hcf_low == 0
  out = [step(cc, 1.0, -100.0) for _ in range(RF)]
  assert not cc.hcf_on and cc.hcf_cap is not None                      # released on the RF-th frame in a row
  assert all(o == pytest.approx(0.8, abs=1e-9) for o in out[:-1])      # frozen until then (the level)
  assert out[-1] > 0.8                                                 # the 0.2 s climb-back starts on the release frame
  # below 80 Nm: one frame
  cc = Sim().cc
  onset(cc)
  for _ in range(20):
    step(cc, 1.0, -250.0)
  step(cc, 1.0, -79.0)
  assert not cc.hcf_on
  # Phase 153 (kill): one frame below 120 Nm
  with cfg(HOLD_CLIMB_RELEASE_FRAMES=1, HOLD_CLIMB_RELEASE_HARD_NM=0.0):
    cc = Sim().cc
    onset(cc)
    step(cc, 1.0, -250.0)
    step(cc, 1.0, -119.0)
    assert not cc.hcf_on


def test_release_counts_only_while_on_and_resets():
  cc = Sim().cc
  for _ in range(30):
    step(cc, 1.0, -100.0)
  assert cc.hcf_low == 0 and not cc.hcf_on
  onset(cc)
  for _ in range(5):
    step(cc, 1.0, -100.0)
  assert cc.hcf_low == 5
  cc._hold_climb_freeze(1.0, False, -100.0, 3.0, False, -1)           # lateral off: everything cleared
  assert (cc.hcf_on, cc.hcf_low, cc.hcf_floor, cc.hcf_since, cc.hcf_rg, cc.hcf_cap, cc.hcf_sgn) == (False, 0, None, 0, None, None, 0.0)


# ====================================================================== unit: (3) floor
def test_ratchet_floor_unit():
  def drive(**kw):
    with cfg(**kw):
      cc = Sim().cc
      seq = [onset(cc)]
      gs = [1.0] * 4 + [0.0] * 5 + [0.3] * 5 + [1.0] * 20 + [0.6] * 5 + [1.0] * 10
      for g in gs:
        seq.append(step(cc, g, -250.0))
      return cc, seq
  cc, seq = drive()
  assert cc.hcf_on and cc.hcf_flat == pytest.approx(0.8) and cc.hcf_floor == pytest.approx(0.5)
  assert seq[:5] == pytest.approx([0.98, 0.96, 0.94, 0.92, 0.9], abs=1e-9)
  assert all(x == 0.0 for x in seq[5:10])                              # follows a 0 gain without the freeze ...
  assert all(x == pytest.approx(0.3, abs=1e-9) for x in seq[10:15])
  assert all(x == pytest.approx(0.5, abs=1e-9) for x in seq[15:])      # ... but the cap stays at the floor (Phase 153: 0)
  assert cc.hcf_cap == pytest.approx(0.5, abs=1e-9)
  assert all(b <= a + 1e-9 for a, b in zip(seq[15:], seq[16:]))
  cc0, s153 = drive(HOLD_CLIMB_RATCHET_FLOOR=0.0)
  assert all(x == 0.0 for x in s153[5:]) and cc0.hcf_cap == 0.0      # Phase 153: pinned at 0
  # the floor is the grid floor of 0.5 x the gain sent the frame before the onset
  cc = Sim().cc
  onset(cc, 0.638)
  assert cc.hcf_floor == pytest.approx(fl(0.5 * 0.638), abs=1e-9) and cc.hcf_flat == pytest.approx(fl(0.8 * 0.638), abs=1e-9)


def test_floor_never_raises_a_cap_below_it():
  """an onset during a climb-back whose cap is below the new floor keeps that cap (never rises while on)"""
  cc = Sim().cc
  cc.hcf_cap, cc.aci_gain_wire = 0.1, 1.0
  cc.hcf_run = P.HOLD_CLIMB_FRAMES - 1
  out = [step(cc, 1.0, -250.0) for _ in range(10)]
  assert cc.hcf_on and all(o == pytest.approx(0.1, abs=1e-9) for o in out) and cc.hcf_cap == pytest.approx(0.1)


# ====================================================================== unit: (3) re-grab
def test_regrab_unit():
  cc = Sim().cc
  onset(cc)
  for g in [1.0] * 5 + [0.0] * 3 + [1.0] * 10:
    step(cc, g, -250.0)
  assert cc.hcf_cap == pytest.approx(0.5) and (cc.hcf_flat, cc.hcf_floor) == (pytest.approx(0.8), pytest.approx(0.5))
  rel = [step(cc, 1.0, 0.0) for _ in range(3)]                         # let go (< 80 Nm: one frame)
  assert not cc.hcf_on and cc.hcf_flat is None and cc.hcf_floor is None
  assert cc.hcf_rg == (pytest.approx(0.8), pytest.approx(0.5), -1.0)
  assert rel[0] > 0.5 and rel[2] > rel[1] > rel[0]
  o = step(cc, 1.0, -200.0)                                            # the hand is back during the climb-back
  assert cc.hcf_on and o == pytest.approx(rel[2], abs=1e-9)            # frozen on this frame from the current cap
  assert (cc.hcf_flat, cc.hcf_floor) == (pytest.approx(0.8), pytest.approx(0.5))   # not reset
  assert cc.hcf_rg is None
  more = [step(cc, 1.0, -200.0) for _ in range(10)]
  assert all(m <= o + 1e-9 for m in more) and more[-1] == pytest.approx(min(rel[2], 0.8), abs=1e-9)
  # after the climb-back, within REGRAB_FRAMES: from the gain sent last frame, the same level / floor
  for _ in range(40):
    step(cc, 1.0, 0.0)
  assert cc.hcf_cap is None and cc.hcf_rg is not None
  o = step(cc, 1.0, -200.0)
  assert cc.hcf_on and o == pytest.approx(0.98) and (cc.hcf_flat, cc.hcf_floor) == (pytest.approx(0.8), pytest.approx(0.5))
  # beyond the window: the normal onset (HOLD_CLIMB_FRAMES), a new level from the gain sent before it
  step(cc, 0.5, 0.0)
  for _ in range(P.HOLD_CLIMB_REGRAB_FRAMES + 1):
    step(cc, 0.5, 0.0)
  assert cc.hcf_rg is None and cc.hcf_cap is None
  for k in range(P.HOLD_CLIMB_FRAMES - 1):
    step(cc, 0.5, -200.0)
    assert not cc.hcf_on
  step(cc, 0.5, -200.0)
  assert cc.hcf_on and cc.hcf_flat == pytest.approx(0.4) and cc.hcf_floor == pytest.approx(0.248)


def test_regrab_cap_not_below_the_floor():
  """a re-grab during the climb-back takes the cap down to the gain sent last frame, but (like the ratchet) not below the
  floor: a momentary low gain without the freeze in the climb-back does not pin the re-grabbed cap under it"""
  cc = Sim().cc
  onset(cc)
  for _ in range(10):
    step(cc, 1.0, -250.0)
  assert cc.hcf_cap == pytest.approx(0.8) and cc.hcf_floor == pytest.approx(0.5)
  step(cc, 1.0, 0.0)                                                   # let go (< 80 Nm: one frame)
  step(cc, 1.0, 0.0)
  climb = cc.hcf_cap
  assert climb > 0.8
  step(cc, 0.0, 0.0)                                                   # the gain without the freeze 0 for a frame
  assert cc.aci_gain_wire == 0.0
  o = step(cc, 0.0, -250.0)                                            # the hand is back: re-grab
  assert cc.hcf_on and o == 0.0 and cc.hcf_cap == pytest.approx(0.5)  # the cap at the floor, not 0
  more = [step(cc, 1.0, -250.0) for _ in range(5)]
  assert more == [pytest.approx(0.5)] * 5                              # back up to the floor only, never higher
  with cfg(HOLD_CLIMB_RATCHET_FLOOR=0.0):                              # no floor: the cap = the gain sent last frame
    cc = Sim().cc
    onset(cc)
    for g, t in [(1.0, -250.0)] * 10 + [(1.0, 0.0)] * 2 + [(0.0, 0.0), (0.0, -250.0)]:
      step(cc, g, t)
    assert cc.hcf_on and cc.hcf_cap == 0.0


def test_regrab_off_and_same_side_only():
  with cfg(HOLD_CLIMB_REGRAB_FRAMES=0):
    cc = Sim().cc
    onset(cc)
    step(cc, 1.0, -250.0)
    step(cc, 1.0, 0.0)
    assert cc.hcf_rg is None
    step(cc, 1.0, -250.0)
    assert not cc.hcf_on                                               # Phase 153: the 0.1 s onset again
  cc = Sim().cc
  onset(cc)
  step(cc, 1.0, -250.0)
  step(cc, 1.0, 0.0)
  step(cc, 1.0, 250.0)                                                 # not against op (with op): no re-grab
  step(cc, 1.0, 250.0, err=-3.0)                                       # against op but the other way: no re-grab
  assert not cc.hcf_on and cc.hcf_rg is not None
  step(cc, 1.0, -250.0, err=0.2)                                       # no direction to oppose: no re-grab
  with cfg():
    o = cc._hold_climb_freeze(1.0, True, -250.0, 3.0, True, -1)       # an EPS press flag: no re-grab
  assert not cc.hcf_on and o <= 1.0


# ====================================================================== behaviour (controller)
def dip_sc(dip_nm=100.0, dip=8, v_kph=30.0):
  """a 3 s hold with a short dip below 120 Nm (the hand still there), then a let-go"""
  sc = hold_sc(tq=-160.0, length=300, v_kph=v_kph)   # (the gain without the freeze stays 1.0 through this hold)
  sc['tq'][320:320 + dip] = -dip_nm
  return sc


@pytest.mark.parametrize("dip_nm,dip,stays", [(100.0, 8, True), (110.0, RF - 1, True), (100.0, 30, False), (60.0, 2, False)])
def test_short_dip_keeps_the_freeze(dip_nm, dip, stays):
  sc = dip_sc(dip_nm, dip)
  with cfg(HOLD_CLIMB_FREEZE=False):
    ref = run(sc)
  with cfg(**P153_KILL):
    p153 = run(sc)
  new = run(sc)
  g, gr, g153 = gains(new), gains(ref), gains(p153)
  assert (g <= gr + 1e-9).all()
  check_on(new, g, gr)
  assert len(releases(p153)) == 2                                      # Phase 153: released on the dip
  rel = releases(new)
  if stays:
    assert len(rel) == 1 and rel[0] >= 500 and on_of(new)[210:500].all()
    # no jump under the hand: Phase 153 climbed back during the dip
    assert g[320:320 + dip + 20].max() <= g[319] + 1e-9 and g153[320:320 + dip + 20].max() > g153[319] + 1e-9
  else:
    first, back = rel[0], 320 + dip
    assert first == 320 + (RF - 1 if dip_nm >= P.HOLD_CLIMB_RELEASE_HARD_NM else 0)
    assert len(rel) == 2 and not on_of(new)[first:back].any()
    # the hand is back (>= 150 Nm against op) within the re-grab window: frozen on that frame, the same level / floor
    assert on_of(new)[back] and (new[back][7], new[back][8]) == (new[first - 1][7], new[first - 1][8])
    assert g[back] <= g[back - 1] + 1e-9


@pytest.mark.usefixtures("before_phase350")   # (Phase 350, later: reads the message gain as the chain's last gain)
@pytest.mark.parametrize("tq,v", [(-220.0, 30.0), (-160.0, 30.0), (-300.0, 55.0)])
def test_onset_then_never_rises_and_floor(tq, v):
  sc = hold_sc(tq=tq, v_kph=v)
  with cfg(HOLD_CLIMB_FREEZE=False):
    ref = run(sc)
  with cfg(**P153_KILL):
    p153 = run(sc)
  new = run(sc)
  g, gr, g153 = gains(new), gains(ref), gains(p153)
  assert (g <= gr + 1e-9).all()
  check_on(new, g, gr)
  on = next(i for i, r in enumerate(new) if r[5])
  assert on == next(i for i, r in enumerate(p153) if r[5])
  assert (g[:on] == gr[:on]).all()
  assert new[on][7] == pytest.approx(fl(P.HOLD_CLIMB_SCALE * g[on - 1]), abs=1e-9)
  assert new[on][8] == pytest.approx(fl(P.HOLD_CLIMB_RATCHET_FLOOR * g[on - 1]), abs=1e-9)
  rel = releases(new)[0]
  assert all(new[k][4] == (g[k] < gr[k] - 1e-9) for k in range(on, rel))
  assert all(bool(new[k][3] & ccmod.GF_HOLD_FREEZE) == new[k][4] for k in range(on, rel))
  assert (g[:rel] >= g153[:rel] - 1e-9).all()                         # while held never below Phase 153


@pytest.mark.parametrize("ramp,rain", [(0, None), (40, None), (0, 1.0)])
def test_back_within_0p2_s_after_the_release_then_identical(ramp, rain):
  for sc in (hold_sc(tq=-250.0, length=300, ramp=ramp), hold_sc(tq=-200.0, length=500, ramp=ramp, v_kph=55.0)):
    with cfg(HOLD_CLIMB_FREEZE=False):
      ref = run(sc, rain_w=rain)
    new = run(sc, rain_w=rain)
    g, gr = gains(new), gains(ref)
    assert (g <= gr + 1e-9).all()
    check_on(new, g, gr)
    rel = releases(new)
    assert len(rel) == 1
    r0 = rel[0]
    low = np.flatnonzero(g[r0:] < gr[r0:] - 1e-9)
    assert len(low) == 0 or low[-1] < P.HOLD_CLIMB_RETURN_FRAMES
    assert all(a[:4] == b[:4] for a, b in zip(new[r0 + P.HOLD_CLIMB_RETURN_FRAMES:], ref[r0 + P.HOLD_CLIMB_RETURN_FRAMES:]))
    assert new[r0 + P.HOLD_CLIMB_RETURN_FRAMES][6] is None


@pytest.mark.usefixtures("before_phase350")   # (Phase 350, later: a grab's cap comes off after the freeze ends; the freeze alone here)
@pytest.mark.usefixtures("before_phase204")   # the float-form freeze alone (Phase 204 held off)
@pytest.mark.parametrize("seed", range(8))
def test_fuzz(seed):
  sc = fuzz(seed + 30)
  with cfg(HOLD_CLIMB_FREEZE=False):
    ref = run(sc)
  new = run(sc)
  g, gr = gains(new), gains(ref)
  assert (g <= gr + 1e-9).all()
  check_on(new, g, gr)
  assert [r[:2] for r in new] == [r[:2] for r in ref]
  assert all((a[3] & ~ccmod.GF_HOLD_FREEZE) == (b[3] & ~ccmod.GF_HOLD_FREEZE) for a, b in zip(new, ref))
  on = on_of(new)
  last_on = -10**6
  for k in range(len(g)):
    if on[k]:
      last_on = k
    if g[k] < gr[k] - 1e-9:
      assert on[k] or k - last_on <= P.HOLD_CLIMB_RETURN_FRAMES, k
    if not on[k] and k - last_on > P.HOLD_CLIMB_RETURN_FRAMES:
      assert new[k][6] is None and new[k][:4] == ref[k][:4]
  # every release: raw |torque| below 120 for RF frames in a row or below 80 on the release frame (or lateral off)
  tq = np.abs(sc['tq'])
  for r0 in releases(new):
    if sc['lat'][r0] and new[r0][0] == 2:
      assert tq[r0] < P.HOLD_CLIMB_RELEASE_HARD_NM or (tq[r0 - RF + 1:r0 + 1] < P.HOLD_CLIMB_RELEASE_NM).all(), r0


def test_lateral_off_resets_and_clones_do_not_run_it():
  s = Sim()
  s.cc.hcf_on, s.cc.hcf_cap, s.cc.hcf_run, s.cc.hcf_flat, s.cc.hcf_floor, s.cc.hcf_low = True, 0.1, 50, 0.3, 0.2, 4
  s.cc.hcf_rg, s.cc.hcf_since, s.cc.hcf_sgn = (0.3, 0.2, -1.0), 7, -1.0
  s.step(v=30 * KPH, tq=-200.0, cmd=6.0, lat_active=False)
  assert (s.cc.hcf_on, s.cc.hcf_cap, s.cc.hcf_run, s.cc.hcf_flat) == (False, None, 0, None)
  assert (s.cc.hcf_floor, s.cc.hcf_low, s.cc.hcf_rg, s.cc.hcf_since, s.cc.hcf_sgn) == (None, 0, None, 0, 0.0)
  cc = Sim().cc
  cc.p145_kind = 'p138'
  cc.hcf_on, cc.hcf_cap, cc.hcf_flat, cc.hcf_floor = True, 0.1, 0.3, 0.2
  assert cc._hold_climb_freeze(0.8, True, -300.0, 5.0, False, -1) == 0.8 and not cc.hcf_bound


def test_docs():
  c = src("CHANGELOG.md")
  assert c.index("* Phase 154 (12-17, t215, 보고서 §190)") < c.index("* Phase 153 (")
  entry = c[c.index("* Phase 154 ("):c.index("* Phase 153 (")]
  for k in ("HOLD_CLIMB_RELEASE_FRAMES", "HOLD_CLIMB_RELEASE_HARD_NM", "HOLD_CLIMB_RATCHET_FLOOR", "HOLD_CLIMB_REGRAB_FRAMES", "0.2 초"):
    assert k in entry
  rules = src("tools/i6nv3_bench/STEERING_RULES.md")
  sec9 = rules[rules.index("## 9."):rules.index("## 10.")]
  assert "`HOLD_CLIMB_RATCHET_FLOOR = 0`" in sec9 and "`HOLD_CLIMB_REGRAB_FRAMES = 0`" in sec9
  assert "`HOLD_CLIMB_RELEASE_FRAMES = 1`" in sec9
  assert "| 148, 150, 152, 153, 154 |" in rules


# ====================================================================== Phase 151 rain hold ratchet with Phase 154 (merge)
def rstep(cc, g, tq, err=3.0):
  o = cc._hold_climb_freeze(g, True, float(tq), err, False, -1)
  o = cc._rain_hold_ratchet(o, True)
  cc.aci_gain_wire = o
  return o


def ronset(cc, g=1.0):
  cc.rain_w = 1.0
  cc.aci_gain_wire = g
  cc.hcf_run = P.HOLD_CLIMB_FRAMES - 1
  return rstep(cc, g, -250.0)


def test_rain_hold_ratchet_floor_and_debounce():
  """in rain the output-stage ratchet keeps Phase 154's floor (0.5 x the gain sent before the onset) and stays on through
  a short dip (the normal freeze's debounced hcf_on)"""
  cc = Sim().cc
  ronset(cc)
  assert cc.rpf_hcf_r is not None and cc.rpf_hcf_floor == pytest.approx(0.5)
  seq = [rstep(cc, g, -250.0) for g in [1.0] * 10 + [0.0] * 5 + [1.0] * 10]
  assert all(x == 0.0 for x in seq[10:15])                             # follows a 0 gain ...
  assert all(x == pytest.approx(0.5, abs=1e-9) for x in seq[15:])      # ... back up to the floor only
  assert all(b <= a + 1e-9 for a, b in zip(seq[15:], seq[16:]))
  dip = [rstep(cc, 1.0, -100.0) for _ in range(8)]                     # 100 Nm for 8 frames: no release
  assert cc.hcf_on and cc.rpf_hcf_r == pytest.approx(0.5) and all(x == pytest.approx(0.5) for x in dip)
  with cfg(HOLD_CLIMB_RATCHET_FLOOR=0.0):
    cc = Sim().cc
    ronset(cc)
    seq = [rstep(cc, g, -250.0) for g in [1.0] * 10 + [0.0] * 5 + [1.0] * 10]
    assert all(x == 0.0 for x in seq[10:]) and cc.rpf_hcf_floor == 0.0   # Phase 153 rain ratchet: pinned at 0


def test_rain_hold_ratchet_regrab_keeps_level_and_floor():
  cc = Sim().cc
  ronset(cc)
  for _ in range(10):
    rstep(cc, 1.0, -250.0)
  assert cc.rpf_hcf_r == pytest.approx(0.8) and cc.rpf_hcf_flat == pytest.approx(0.8)
  rel = [rstep(cc, 1.0, 0.0) for _ in range(2)]                        # let go (< 80 Nm)
  assert not cc.hcf_on and cc.rpf_hcf_rg == (pytest.approx(0.8), pytest.approx(0.5))
  assert rel[1] > rel[0] > 0.8
  o = rstep(cc, 1.0, -250.0)                                           # re-grab during the climb-back
  assert cc.hcf_on and cc.hcf_regrab and rel[1] - P.HOLD_CLIMB_DROP_RATE - 1e-9 <= o <= rel[1] + 1e-9   # from the current cap
  assert (cc.rpf_hcf_flat, cc.rpf_hcf_floor) == (pytest.approx(0.8), pytest.approx(0.5)) and cc.rpf_hcf_rg is None
  more = [rstep(cc, 1.0, -250.0) for _ in range(15)]
  assert all(b <= a + 1e-9 for a, b in zip([o] + more, more)) and more[-1] == pytest.approx(0.8)
  # a fresh onset (not a re-grab) sets a new level from the gain sent before it
  cc = Sim().cc
  ronset(cc, 0.5)
  assert not cc.hcf_regrab and cc.rpf_hcf_flat == pytest.approx(0.4) and cc.rpf_hcf_floor == pytest.approx(0.248)
