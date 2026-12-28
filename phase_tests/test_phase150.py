"""Phase 150 (12-17, t208, report §184): the Phase 148 hold-climb freeze softened (owner: 'the reduction is too strong -
only about 20 %, so the driver feels it easing, and back to the original level within 0.2 s after letting go').

  HOLD_CLIMB_SOFT (default True), same onset / release as Phase 148 (raw >= 150 Nm against op for 0.1 s, 0.3 s with
  HOD 0; release < 120 Nm): while on, the message gain = min(gain without the freeze, cap), the cap moving from the gain
  sent before the onset at HOLD_CLIMB_DROP_RATE (0.02) / frame toward HOLD_CLIMB_SCALE (0.8) x the gain without it,
  then tracking it; on release the cap climbs back to the gain without it within HOLD_CLIMB_RETURN_FRAMES (20 = 0.2 s)
  after the release frame (also in rain) and is dropped. Never above the gain without it, never more than 20 % + one
  0.004 grid step below it. Kill: HOLD_CLIMB_SOFT = False (= Phase 148, test_phase148 P148_DIGEST), HOLD_CLIMB_FREEZE =
  False (= Phase 147, HEAD_DIGEST)."""
import numpy as np
import pytest

from phase_tests.harness import Sim
from phase_tests.test_phase148 import (HEAD_DIGEST, P148_DIGEST, KPH, _HOD, _HodCC, _trace, cfg, fuzz, hold_sc, src)
from opendbc.car.hyundai import carcontroller as ccmod
from opendbc.car.hyundai.values import CarControllerParams as P

GRID = 0.004
# sha256 of test_phase148._trace() on d3586803b (main tree, Phase 150 default = HOLD_CLIMB_SOFT_FLAT False here)
P150_DIGEST = "7b0bdcccaa8e56bd6c248041a2892bf901ca3f66c465d60a95ccb7db12977f90"


@pytest.fixture(autouse=True)
def _phase150_path(monkeypatch):
  """Phase 152: every test here runs the Phase 150 cap (HOLD_CLIMB_SOFT_FLAT = False: it tracks 0.8 x the gain)"""
  monkeypatch.setattr(P, "HOLD_CLIMB_SOFT_FLAT", False)


def run(sc, rain_w=None):
  """per frame (active, angle, gain, guard flags, bound, freeze on); rain_w: the rain weight held at that value"""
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
                int(getattr(s.cc, 'guard_flags', 0)), bool(s.cc.hcf_bound), bool(s.cc.hcf_on)))
  return out


def gains(rows):
  return np.array([r[2] if r[0] == 2 else 0.0 for r in rows])


def releases(rows):
  on = np.array([r[5] for r in rows])
  return np.flatnonzero(on[:-1] & ~on[1:]) + 1


def check_bounds(g, gr):
  assert (g <= gr + 1e-9).all()                                       # never more authority
  assert (g >= np.floor(P.HOLD_CLIMB_SCALE * gr / GRID + 1e-6) * GRID - 1e-9).all()   # never more than ~20 % less


# ====================================================================== constants / kill switches
@pytest.mark.usefixtures("before_phase220")
def test_constants():
  assert P.HOLD_CLIMB_FREEZE is True and P.HOLD_CLIMB_SOFT is True and P.HOLD_CLIMB_RELEASE_RAMP is True
  assert (P.HOLD_CLIMB_SCALE, P.HOLD_CLIMB_DROP_RATE, P.HOLD_CLIMB_RETURN_FRAMES) == (0.8, 0.02, 20)
  # onset / release / press thresholds unchanged
  assert (P.HOLD_CLIMB_NM, P.HOLD_CLIMB_RELEASE_NM, P.HOLD_CLIMB_FRAMES, P.HOLD_CLIMB_FRAMES_HOD0) == (150.0, 120.0, 10, 30)
  assert P.ACIGAIN_PRESS_RAW_NM == 350.0 and P.FAST_RETURN_TOP_NM == 280.0
  assert 'hcf_ret' in ccmod._P148_HCF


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


@pytest.mark.usefixtures("before_phase319")   # (Phase 319, later: digests of an earlier build over drives with sudden grabs)
@pytest.mark.usefixtures("before_phase264")   # (Phase 264, later: digests of earlier builds over drives with a let-go below 60 km/h)
@pytest.mark.usefixtures("_before_phase203")
@pytest.mark.usefixtures("before_phase204")   # the float-form freeze alone (Phase 204 held off)
def test_kill_switches(monkeypatch):
  monkeypatch.setattr(P, "CMD_CATCHUP", False)   # Phase 162 (later): one 0.1-deg step on the bus angle on a confirmed trend
  with cfg(HOLD_CLIMB_FREEZE=False):
    assert _trace() == HEAD_DIGEST                   # Phase 147
  with cfg(HOLD_CLIMB_SOFT=False):
    assert _trace() == P148_DIGEST                   # Phase 148
  d = _trace()
  assert d not in (HEAD_DIGEST, P148_DIGEST)
  assert d == P150_DIGEST                            # HOLD_CLIMB_SOFT_FLAT = False (this file's fixture) = Phase 150


# ====================================================================== behaviour
@pytest.mark.usefixtures("before_phase319")   # (Phase 319, later: reads the message gain as the chain's last gain)
@pytest.mark.parametrize("tq,v", [(-220.0, 30.0), (-160.0, 30.0), (-300.0, 55.0)])
def test_hold_lowers_about_20_percent_quickly(tq, v):
  sc = hold_sc(tq=tq, v_kph=v)
  with cfg(HOLD_CLIMB_FREEZE=False):
    ref = run(sc)
  new = run(sc)
  g, gr = gains(new), gains(ref)
  check_bounds(g, gr)
  on = next(i for i, r in enumerate(new) if r[5])
  assert on >= 200 + P.HOLD_CLIMB_FRAMES - 1
  assert (g[:on] == gr[:on]).all()                                    # before the onset: identical
  # with a steady gain the gain is down to 0.8 x the gain without it within 0.1 s of the onset, in steps of 0.02
  tgt = np.floor(P.HOLD_CLIMB_SCALE * gr / GRID + 1e-6) * GRID
  if np.ptp(gr[on - 1:on + 11]) == 0.0:
    assert g[on + 9] == pytest.approx(tgt[on + 9], abs=1e-9)
    assert (np.diff(g[on - 1:on + 10]) >= -P.HOLD_CLIMB_DROP_RATE - 1e-9).all()
  # ... and tracks it while held (where the gain without it fell faster than 0.02 / frame the cap catches up: until
  # then the gain is the gain without it, i.e. less than 20 % lower); a steady stretch of 0.5 s is tracked exactly
  steady = [k for k in range(on + 50, 500) if np.ptp(gr[k - 50:k + 1]) == 0.0]
  assert len(steady) > 0 or tq == -300.0
  assert all(g[k] == pytest.approx(min(gr[k], tgt[k]), abs=1e-9) for k in steady)
  assert any(r[4] for r in new[on:500]) and any(r[3] & ccmod.GF_HOLD_FREEZE for r in new[on:500])


@pytest.mark.usefixtures("before_phase319")   # (Phase 319, later: compares two chains; the message as shipped in test_phase319.py)
@pytest.mark.parametrize("ramp", [0, 40])
def test_back_within_0p2_s_then_identical(ramp):
  sc = hold_sc(tq=-250.0, length=300, ramp=ramp)
  with cfg(HOLD_CLIMB_FREEZE=False):
    ref = run(sc)
  new = run(sc)
  g, gr = gains(new), gains(ref)
  check_bounds(g, gr)
  rel = releases(new)
  assert len(rel) == 1
  r0 = rel[0]
  low = np.flatnonzero(g[r0:] < gr[r0:] - 1e-9)
  assert len(low) == 0 or low[-1] < P.HOLD_CLIMB_RETURN_FRAMES       # back to the gain without it within 0.2 s
  assert all(a[:4] == b[:4] for a, b in zip(new[r0 + P.HOLD_CLIMB_RETURN_FRAMES:], ref[r0 + P.HOLD_CLIMB_RETURN_FRAMES:]))
  assert (np.diff(g[r0 - 1:r0 + P.HOLD_CLIMB_RETURN_FRAMES]) <= 0.25 * max(gr[r0 - 1:r0 + 20].max(), 0.1) + 1e-9).all()


def test_back_within_0p2_s_in_rain():
  """the climb-back is not slowed by the Phase 133 rain rate (the step is at most ~20 %): 0.2 s also in full rain"""
  sc = hold_sc(tq=-250.0, length=300)
  with cfg(HOLD_CLIMB_FREEZE=False):
    ref = run(sc, rain_w=1.0)
  new = run(sc, rain_w=1.0)
  g, gr = gains(new), gains(ref)
  check_bounds(g, gr)
  r0 = releases(new)[0]
  low = np.flatnonzero(g[r0:] < gr[r0:] - 1e-9)
  assert len(low) == 0 or low[-1] < P.HOLD_CLIMB_RETURN_FRAMES
  assert all(a[:4] == b[:4] for a, b in zip(new[r0 + 20:], ref[r0 + 20:]))


def test_release_unit_every_gap_within_the_return_frames():
  """the climb-back reaches the gain without it within HOLD_CLIMB_RETURN_FRAMES after the release frame for any gap and
  any rain rate (also a gain that keeps rising), and the cap is gone after it"""
  for cap0, g0, rise, rate in ((0.2, 0.9, 0.0, None), (0.5, 0.62, 0.0, 0.004), (0.3, 0.4, 0.03, 0.012), (0.8, 1.0, 0.0, None),
                               (0.1, 0.1, 0.0, None), (0.2, 0.25, 0.04, 0.004)):
    cc = Sim().cc
    cc.hcf_on, cc.hcf_cap, cc.hcf_run, cc.hcf_frames, cc.hcf_ret = True, cap0, 50, 80, 0
    out = []
    for k in range(40):
      cc.rain_lim_rate = rate
      g = min(1.0, g0 + rise * k)
      o = cc._hold_climb_freeze(g, True, 10.0, 3.0, False, -1)     # 10 Nm: released
      out.append((o, g))
      assert o <= g + 1e-9
    reach = next(k for k, (o, g) in enumerate(out) if o >= g - 1e-9)
    assert reach <= P.HOLD_CLIMB_RETURN_FRAMES, (cap0, g0, rise, rate, reach)
    assert cc.hcf_cap is None and all(o == g for o, g in out[reach:])


def test_drop_rate_and_tracking_unit():
  """while on: from the gain sent before the onset down at 0.02 / frame to 0.8 x the gain, then follows it (up too)"""
  cc = Sim().cc
  cc.aci_gain_wire = 1.0
  cc.hcf_run = P.HOLD_CLIMB_FRAMES - 1
  seq = []
  for k in range(50):
    g = 1.0 if k < 20 else 0.6
    seq.append(cc._hold_climb_freeze(g, True, -250.0, 3.0, False, -1))
    cc.aci_gain_wire = seq[-1]
  assert cc.hcf_on
  assert seq[0] == pytest.approx(0.98, abs=1e-9) and seq[9] == pytest.approx(0.8, abs=1e-9)   # 0.1 s to -20 %
  assert seq[15] == pytest.approx(0.8, abs=1e-9)
  assert seq[20] == pytest.approx(0.6, abs=1e-9)                      # the gain fell below the cap: min(g, cap)
  assert np.allclose(np.diff(seq[29:36]), -0.02, atol=1e-9)           # the cap keeps moving at 0.02 / frame ...
  assert seq[49] == pytest.approx(0.48, abs=1e-9)                     # ... to 0.8 x 0.6, then tracks it
  for k in range(10):                                                 # the gain rises again: the cap follows it up
    o = cc._hold_climb_freeze(0.9, True, -250.0, 3.0, False, -1)
  assert o == pytest.approx(0.72, abs=1e-9)


def test_angles_untouched_and_no_freeze_without_an_opposing_hold():
  for sc in (hold_sc(), fuzz(4)):
    with cfg(HOLD_CLIMB_FREEZE=False):
      ref = run(sc)
    new = run(sc)
    assert [r[:2] for r in new] == [r[:2] for r in ref]
  for sc in (hold_sc(tq=220.0), hold_sc(tq=-140.0), hold_sc(cmd=0.2, tq=-220.0)):
    with cfg(HOLD_CLIMB_FREEZE=False):
      ref = run(sc)
    assert [r[:4] for r in run(sc)] == [r[:4] for r in ref]


@pytest.mark.usefixtures("before_phase319")   # (Phase 319, later: compares two chains; its cap waits for the freeze, so it differs too)
@pytest.mark.usefixtures("before_phase217")   # (Phase 217, later: the press floor held off - the rule this test pins: under a press no more gain, force or bus motion than the build before)
@pytest.mark.usefixtures("before_phase204")   # the float-form freeze alone (Phase 204 held off)
@pytest.mark.parametrize("seed", range(6))
def test_fuzz_bounds_and_return(seed):
  sc = fuzz(seed + 30)
  with cfg(HOLD_CLIMB_FREEZE=False):
    ref = run(sc)
  new = run(sc)
  g, gr = gains(new), gains(ref)
  check_bounds(g, gr)
  assert [r[:2] for r in new] == [r[:2] for r in ref]
  assert all((a[3] & ~ccmod.GF_HOLD_FREEZE) == (b[3] & ~ccmod.GF_HOLD_FREEZE) for a, b in zip(new, ref))
  # a lowered frame is a freeze frame or within the return frames after a release
  on = np.array([r[5] for r in new])
  last_on = -10**6
  for k in range(len(g)):
    if on[k]:
      last_on = k
    if g[k] < gr[k] - 1e-9:
      assert on[k] or k - last_on <= P.HOLD_CLIMB_RETURN_FRAMES, k


def test_clones_still_do_not_run_it():
  s = src("opendbc_repo/opendbc/car/hyundai/carcontroller.py")
  i = s.index("  def _hold_climb_freeze(")
  j = s.index("    if P.HOLD_CLIMB_SOFT:\n      return self._hold_climb_soft(", i)
  assert s.index("if not P.HOLD_CLIMB_FREEZE or self.p145_kind is not None:\n      return gain_tx", i) < j
  cc = Sim().cc
  cc.p145_kind = 'p138'
  cc.hcf_on, cc.hcf_cap = True, 0.1
  assert cc._hold_climb_freeze(0.8, True, -300.0, 5.0, False, -1) == 0.8 and not cc.hcf_bound


def test_docs():
  c = src("CHANGELOG.md")
  assert c.index("* Phase 150 (12-17, t208, 보고서 §184)") < c.index("* Phase 148 (")
  entry = c[c.index("* Phase 150 ("):c.index("* Phase 148 (")]
  assert "HOLD_CLIMB_SOFT" in entry and "0.2 초" in entry and "20 %" in entry
  rules = src("tools/i6nv3_bench/STEERING_RULES.md")
  assert "`HOLD_CLIMB_SOFT = False`" in rules[rules.index("## 9."):rules.index("## 10.")]
  assert "| 148, 150, 152, 153, 154 |" in rules   # (Phase 152, 153, 154 added to the hold row)
