"""Phase 152 (12-17, t210, report §186): the Phase 150 hold-climb freeze with a fixed level (owner: 'at onset lower to
80 % and keep it fixed while holding').

  HOLD_CLIMB_SOFT_FLAT (default True), same onset / release as Phase 148 / 150: at the onset the level
  floor(HOLD_CLIMB_SCALE (0.8) x the gain sent the frame before it) is stored once (hcf_flat); while on the cap moves
  down at HOLD_CLIMB_DROP_RATE (0.02) / frame to it and never rises; the message gain = min(gain without the freeze,
  cap) (it follows that gain down, and back up only to the cap). Release as Phase 150: back to the gain without the
  freeze within HOLD_CLIMB_RETURN_FRAMES (20 = 0.2 s) after the release frame, max(0.04, gap / frames left) per frame,
  also in rain, without the 0.8 x gain floor (no step on the let-go frame), then the cap is dropped. Kill:
  HOLD_CLIMB_SOFT_FLAT = False (= Phase 150, test_phase150 P150_DIGEST), HOLD_CLIMB_SOFT = False (= Phase 148),
  HOLD_CLIMB_FREEZE = False (= Phase 147)."""
import numpy as np
import pytest

from phase_tests.harness import Sim
from phase_tests.test_phase148 import (HEAD_DIGEST, P148_DIGEST, KPH, _HOD, _HodCC, _trace, cfg, fuzz, hold_sc, src)
from phase_tests.test_phase150 import P150_DIGEST
from opendbc.car.hyundai import carcontroller as ccmod
from opendbc.car.hyundai.values import CarControllerParams as P

GRID = 0.004
# sha256 of test_phase148._trace() on d23890085 (main tree, Phase 152 default = HOLD_CLIMB_RATCHET False here)
P152_DIGEST = "81839fd13f684f5a56306be6be5729ba6b889d3de8c12a773394454407befb3e"


@pytest.fixture(autouse=True)
def _phase152_path(monkeypatch):
  """Phase 153: every test here runs the Phase 152 cap (HOLD_CLIMB_RATCHET = False: back up to the fixed level)"""
  monkeypatch.setattr(P, "HOLD_CLIMB_RATCHET", False)


def fl(x):
  return np.floor(x / GRID + 1e-6) * GRID


def run(sc, rain_w=None):
  """per frame (active, angle, gain, guard flags, bound, freeze on, cap, flat)"""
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
                int(getattr(s.cc, 'guard_flags', 0)), bool(s.cc.hcf_bound), bool(s.cc.hcf_on), s.cc.hcf_cap, s.cc.hcf_flat))
  return out


def gains(rows):
  return np.array([r[2] if r[0] == 2 else 0.0 for r in rows])


def releases(rows):
  on = np.array([r[5] for r in rows])
  return np.flatnonzero(on[:-1] & ~on[1:]) + 1


def check_on_frames(rows):
  """while on: the level is the one stored at the onset and the cap never rises (down at most 0.02 / frame)"""
  for k in range(1, len(rows)):
    if rows[k][5]:
      assert rows[k][7] is not None and rows[k][6] is not None
      if rows[k - 1][5]:
        assert rows[k][7] == rows[k - 1][7]                             # fixed while held
        assert rows[k][6] <= rows[k - 1][6] + 1e-9                     # never rises
        assert rows[k][6] >= rows[k - 1][6] - P.HOLD_CLIMB_DROP_RATE - GRID - 1e-9
      assert rows[k][6] >= rows[k][7] - 1e-9
    else:
      assert rows[k][7] is None


# ====================================================================== constants / kill switches
@pytest.mark.usefixtures("before_phase220")
def test_constants():
  assert P.HOLD_CLIMB_SOFT_FLAT is True
  assert P.HOLD_CLIMB_FREEZE is True and P.HOLD_CLIMB_SOFT is True and P.HOLD_CLIMB_RELEASE_RAMP is True
  assert (P.HOLD_CLIMB_SCALE, P.HOLD_CLIMB_DROP_RATE, P.HOLD_CLIMB_RETURN_FRAMES) == (0.8, 0.02, 20)
  assert (P.HOLD_CLIMB_NM, P.HOLD_CLIMB_RELEASE_NM, P.HOLD_CLIMB_FRAMES, P.HOLD_CLIMB_FRAMES_HOD0) == (150.0, 120.0, 10, 30)
  assert P.ACIGAIN_PRESS_RAW_NM == 350.0 and P.FAST_RETURN_TOP_NM == 280.0
  assert 'hcf_flat' in ccmod._P148_HCF and 'hcf_ret' in ccmod._P148_HCF
  assert Sim().cc.hcf_flat is None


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
  with cfg(HOLD_CLIMB_SOFT_FLAT=False):
    assert _trace() == P150_DIGEST                   # Phase 150
  with cfg(HOLD_CLIMB_SOFT=False):
    assert _trace() == P148_DIGEST                   # Phase 148 (the flat switch is not read there)
  with cfg(HOLD_CLIMB_FREEZE=False):
    assert _trace() == HEAD_DIGEST                   # Phase 147
  assert _trace() not in (HEAD_DIGEST, P148_DIGEST, P150_DIGEST)
  assert _trace() == P152_DIGEST                     # HOLD_CLIMB_RATCHET = False (this file's fixture) = Phase 152


# ====================================================================== behaviour
@pytest.mark.usefixtures("before_phase350")   # (Phase 350, later: reads the message gain as the chain's last gain)
@pytest.mark.parametrize("tq,v", [(-220.0, 30.0), (-160.0, 30.0), (-300.0, 55.0)])
def test_onset_to_80_percent_then_fixed(tq, v):
  sc = hold_sc(tq=tq, v_kph=v)
  with cfg(HOLD_CLIMB_FREEZE=False):
    ref = run(sc)
  new = run(sc)
  g, gr = gains(new), gains(ref)
  assert (g <= gr + 1e-9).all()
  check_on_frames(new)
  on = next(i for i, r in enumerate(new) if r[5])
  assert on >= 200 + P.HOLD_CLIMB_FRAMES - 1
  assert (g[:on] == gr[:on]).all()
  flat = new[on][7]
  assert flat == pytest.approx(fl(P.HOLD_CLIMB_SCALE * g[on - 1]), abs=1e-9)   # 0.8 x the gain sent before the onset
  # down at 0.02 / frame to the level (0.1 s from a steady gain), then the message gain = min(gain without it, level)
  rel = releases(new)[0]
  assert all(g[k] == pytest.approx(min(gr[k], new[k][6]), abs=1e-9) for k in range(on, rel))
  if np.ptp(gr[on - 1:on + 11]) == 0.0:
    assert (np.diff(g[on - 1:on + 10]) >= -P.HOLD_CLIMB_DROP_RATE - 1e-9).all()
    assert g[on + 9] == pytest.approx(flat, abs=1e-9)
  end = on + int(np.ceil((g[on - 1] - flat) / P.HOLD_CLIMB_DROP_RATE)) + 1
  assert all(new[k][6] == pytest.approx(flat, abs=1e-9) for k in range(end, rel))   # reached it within 0.1 s, kept
  assert g[end:rel].max() <= flat + 1e-9                               # never above the level while held
  # bound (and flagged) exactly where it lowered the gain; with a steady gain it does (at 55 km/h / 300 Nm the gain
  # without it falls faster than the cap, so it may never bind there)
  assert all(new[k][4] == (g[k] < gr[k] - 1e-9) for k in range(on, rel))
  assert all(bool(new[k][3] & ccmod.GF_HOLD_FREEZE) == new[k][4] for k in range(on, rel))
  assert any(r[4] for r in new[on:rel]) or tq == -300.0


def test_no_rise_while_the_gain_without_it_climbs():
  """Phase 150 let the gain climb with 0.8 x the gain without it; the flat level does not (fuzz 6: a 1.8 s hold while
  the gain without the freeze climbs from about 0.2 to 0.8)"""
  sc = fuzz(6)
  with cfg(HOLD_CLIMB_FREEZE=False):
    ref = run(sc)
  with cfg(HOLD_CLIMB_SOFT_FLAT=False):
    p150 = run(sc)
  new = run(sc)
  g, gr, g150 = gains(new), gains(ref), gains(p150)
  assert (g <= gr + 1e-9).all()
  check_on_frames(new)
  on = np.array([r[5] for r in new])
  runs, k = [], 0
  while k < len(on):
    if on[k]:
      s0 = k
      while k + 1 < len(on) and on[k + 1]:
        k += 1
      runs.append((s0, k))
    k += 1
  for s0, s1 in runs:
    assert g[s0:s1 + 1].max() <= g[s0 - 1] + 1e-9                      # never above the gain sent before the onset
    assert (g[s0:s1 + 1] <= np.array([r[6] for r in new[s0:s1 + 1]]) + 1e-9).all()
  big = [(s0, s1) for s0, s1 in runs if gr[s0:s1 + 1].max() - gr[s0] > 0.5]
  assert big
  for s0, s1 in big:
    assert g150[s0:s1 + 1].max() - g150[s0] > 0.3                      # Phase 150 rose with it
    assert g[s0:s1 + 1].max() <= max(g[s0], new[s0][7]) + 1e-9        # Phase 152: not above the level


@pytest.mark.parametrize("ramp,rain", [(0, None), (40, None), (0, 1.0)])
def test_back_within_0p2_s_then_identical(ramp, rain):
  for sc in (hold_sc(tq=-250.0, length=300, ramp=ramp), hold_sc(tq=-200.0, length=500, ramp=ramp, v_kph=55.0)):
    with cfg(HOLD_CLIMB_FREEZE=False):
      ref = run(sc, rain_w=rain)
    new = run(sc, rain_w=rain)
    g, gr = gains(new), gains(ref)
    assert (g <= gr + 1e-9).all()
    rel = releases(new)
    assert len(rel) == 1
    r0 = rel[0]
    low = np.flatnonzero(g[r0:] < gr[r0:] - 1e-9)
    assert len(low) == 0 or low[-1] < P.HOLD_CLIMB_RETURN_FRAMES
    assert all(a[:4] == b[:4] for a, b in zip(new[r0 + P.HOLD_CLIMB_RETURN_FRAMES:], ref[r0 + P.HOLD_CLIMB_RETURN_FRAMES:]))
    assert new[r0 + P.HOLD_CLIMB_RETURN_FRAMES][6] is None


def test_release_unit_every_gap_no_step():
  """from any cap and gap (also a gain that keeps rising, any rain rate): back within the return frames, each frame up
  by max(0.04, gap / frames left) on the grid (no jump to 0.8 x the gain on the let-go frame), the cap gone after it"""
  for cap0, g0, rise, rate in ((0.2, 0.9, 0.0, None), (0.5, 0.62, 0.0, 0.004), (0.3, 0.4, 0.03, 0.012), (0.8, 1.0, 0.0, None),
                               (0.1, 0.1, 0.0, None), (0.2, 0.25, 0.04, 0.004), (0.0, 1.0, 0.0, 0.004), (0.24, 1.0, 0.0, None)):
    cc = Sim().cc
    cc.hcf_on, cc.hcf_cap, cc.hcf_run, cc.hcf_frames, cc.hcf_ret, cc.hcf_flat = True, cap0, 50, 80, 0, cap0
    out, prev = [], cap0
    for k in range(40):
      cc.rain_lim_rate = rate
      g = min(1.0, g0 + rise * k)
      o = cc._hold_climb_freeze(g, True, 10.0, 3.0, False, -1)     # 10 Nm: released
      assert cc.hcf_flat is None
      out.append((o, g))
      assert o <= g + 1e-9
      left = max(1, P.HOLD_CLIMB_RETURN_FRAMES - 2 - k)
      if o < g - 1e-9:
        assert o - prev <= max(P.ACIGAIN_RATE_UP_CAP_V[0], (g - prev) / left) + GRID + 1e-9, (cap0, g0, k)
      prev = o
    reach = next(k for k, (o, g) in enumerate(out) if o >= g - 1e-9)
    assert reach <= P.HOLD_CLIMB_RETURN_FRAMES, (cap0, g0, rise, rate, reach)
    assert cc.hcf_cap is None and all(o == g for o, g in out[reach:])
  # the let-go frame from a level far below 0.8 x the gain: one step, not up to 0.8 x the gain
  cc = Sim().cc
  cc.hcf_on, cc.hcf_cap, cc.hcf_run, cc.hcf_frames, cc.hcf_ret, cc.hcf_flat = True, 0.24, 50, 80, 0, 0.24
  assert cc._hold_climb_freeze(1.0, True, 10.0, 3.0, False, -1) == pytest.approx(0.284, abs=1e-9)   # ceil(0.24 + 0.76 / 18)
  with cfg(HOLD_CLIMB_SOFT_FLAT=False):                                 # Phase 150: the floor 0.8 x the gain
    cc = Sim().cc
    cc.hcf_on, cc.hcf_cap, cc.hcf_run, cc.hcf_frames, cc.hcf_ret = True, 0.24, 50, 80, 0
    assert cc._hold_climb_freeze(1.0, True, 10.0, 3.0, False, -1) == pytest.approx(0.8, abs=1e-9)


def test_drop_and_fixed_unit():
  """while on: from the gain sent before the onset down at 0.02 / frame to 0.8 x it, then fixed: a falling gain goes
  through (min), a rising one stops at the level"""
  cc = Sim().cc
  cc.aci_gain_wire = 1.0
  cc.hcf_run = P.HOLD_CLIMB_FRAMES - 1
  seq = []
  for k in range(60):
    g = 1.0 if k < 20 else (0.6 if k < 30 else 1.0)
    seq.append(cc._hold_climb_freeze(g, True, -250.0, 3.0, False, -1))
    cc.aci_gain_wire = seq[-1]
  assert cc.hcf_on and cc.hcf_flat == pytest.approx(0.8, abs=1e-9)
  assert seq[0] == pytest.approx(0.98, abs=1e-9) and seq[9] == pytest.approx(0.8, abs=1e-9)   # 0.1 s to -20 %
  assert seq[15] == pytest.approx(0.8, abs=1e-9)
  assert all(x == pytest.approx(0.6, abs=1e-9) for x in seq[20:30])   # a lower gain goes through
  assert all(x == pytest.approx(0.8, abs=1e-9) for x in seq[30:60])   # back up only to the level (Phase 150: 0.8 x g)
  assert cc.hcf_cap == pytest.approx(0.8, abs=1e-9)
  # a re-onset during the climb-back stores a new level from the gain sent last frame
  for _ in range(3):
    o = cc._hold_climb_freeze(1.0, True, 10.0, 3.0, False, -1)
    cc.aci_gain_wire = o
  assert not cc.hcf_on and cc.hcf_flat is None and cc.hcf_cap is not None
  for _ in range(P.HOLD_CLIMB_FRAMES):
    o = cc._hold_climb_freeze(1.0, True, -250.0, 3.0, False, -1)
    cc.aci_gain_wire = o
  assert cc.hcf_on and cc.hcf_flat <= cc.hcf_cap + 1e-9


def test_angles_untouched_and_no_freeze_without_an_opposing_hold():
  for sc in (hold_sc(), fuzz(6), fuzz(4)):
    with cfg(HOLD_CLIMB_FREEZE=False):
      ref = run(sc)
    assert [r[:2] for r in run(sc)] == [r[:2] for r in ref]
  for sc in (hold_sc(tq=220.0), hold_sc(tq=-140.0), hold_sc(cmd=0.2, tq=-220.0)):
    with cfg(HOLD_CLIMB_FREEZE=False):
      ref = run(sc)
    assert [r[:4] for r in run(sc)] == [r[:4] for r in ref]


@pytest.mark.usefixtures("before_phase204")   # the float-form freeze alone (Phase 204 held off)
@pytest.mark.parametrize("seed", range(6))
def test_fuzz(seed):
  sc = fuzz(seed + 30)
  with cfg(HOLD_CLIMB_FREEZE=False):
    ref = run(sc)
  with cfg(HOLD_CLIMB_SOFT_FLAT=False):
    p150 = run(sc)
  new = run(sc)
  g, gr = gains(new), gains(ref)
  assert (g <= gr + 1e-9).all()
  check_on_frames(new)
  assert [r[:2] for r in new] == [r[:2] for r in ref]
  assert all((a[3] & ~ccmod.GF_HOLD_FREEZE) == (b[3] & ~ccmod.GF_HOLD_FREEZE) for a, b in zip(new, ref))
  assert [r[5] for r in new] == [r[5] for r in p150]                  # the same onsets / releases as Phase 150
  on = np.array([r[5] for r in new])
  last_on = -10**6
  for k in range(len(g)):
    if on[k]:
      last_on = k
    if g[k] < gr[k] - 1e-9:
      assert on[k] or k - last_on <= P.HOLD_CLIMB_RETURN_FRAMES, k
    if not on[k] and k - last_on > P.HOLD_CLIMB_RETURN_FRAMES:
      assert new[k][6] is None


def test_lateral_off_resets():
  s = Sim()
  s.cc.hcf_on, s.cc.hcf_cap, s.cc.hcf_run, s.cc.hcf_flat = True, 0.3, 50, 0.3
  s.step(v=30 * KPH, tq=-200.0, cmd=6.0, lat_active=False)
  assert (s.cc.hcf_on, s.cc.hcf_cap, s.cc.hcf_run, s.cc.hcf_flat) == (False, None, 0, None)


def test_clones_still_do_not_run_it():
  cc = Sim().cc
  cc.p145_kind = 'p138'
  cc.hcf_on, cc.hcf_cap, cc.hcf_flat = True, 0.1, 0.1
  assert cc._hold_climb_freeze(0.8, True, -300.0, 5.0, False, -1) == 0.8 and not cc.hcf_bound


def test_docs():
  c = src("CHANGELOG.md")
  assert c.index("* Phase 152 (12-17, t210, 보고서 §186)") < c.index("* Phase 150 (")
  entry = c[c.index("* Phase 152 ("):c.index("* Phase 150 (")]
  assert "HOLD_CLIMB_SOFT_FLAT" in entry and "80 %" in entry and "0.2 초" in entry
  rules = src("tools/i6nv3_bench/STEERING_RULES.md")
  assert "`HOLD_CLIMB_SOFT_FLAT = False`" in rules[rules.index("## 9."):rules.index("## 10.")]
  assert "| 148, 150, 152, 153, 154 |" in rules    # (Phase 153, 154 added to the hold row)
