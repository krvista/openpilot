"""Phase 153 (12-17, t211, report §187): the Phase 152 hold-climb freeze with a ratchet (owner: 'when it goes lower,
that becomes the new cap').

  HOLD_CLIMB_RATCHET (default True, with HOLD_CLIMB_SOFT_FLAT): the onset level floor(0.8 x the gain sent the frame
  before the onset) and the 0.02 / frame drop to it as Phase 152; in addition, every frame while the freeze is on the cap
  follows the gain without the freeze down: cap = min(cap, floor(gain this frame)), so the message gain never rises
  while the freeze is on (Phase 152 let it come back up to the level after a dip). Release unchanged: back to the gain
  without the freeze within HOLD_CLIMB_RETURN_FRAMES (20 = 0.2 s) after the release frame, max(0.04, gap / frames left)
  per frame, also in rain. Kill: HOLD_CLIMB_RATCHET = False (= Phase 152, test_phase152 P152_DIGEST); the other kill
  switches as before (HOLD_CLIMB_SOFT_FLAT = False = Phase 150, HOLD_CLIMB_SOFT = False = Phase 148,
  HOLD_CLIMB_FREEZE = False = Phase 147)."""
import numpy as np
import pytest

from phase_tests.harness import Sim
from phase_tests.test_phase148 import (HEAD_DIGEST, P148_DIGEST, KPH, _trace, cfg, fuzz, hold_sc, src)
from phase_tests.test_phase150 import P150_DIGEST
from phase_tests.test_phase152 import P152_DIGEST, fl, gains, releases, run
from opendbc.car.hyundai import carcontroller as ccmod
from opendbc.car.hyundai.values import CarControllerParams as P

GRID = 0.004
# Phase 154: its four kill values (= Phase 153 exactly; the digest made on the main tree 2502518b4)
P153_KILL = dict(HOLD_CLIMB_RELEASE_FRAMES=1, HOLD_CLIMB_RELEASE_HARD_NM=0.0, HOLD_CLIMB_RATCHET_FLOOR=0.0,
                 HOLD_CLIMB_REGRAB_FRAMES=0)
P153_DIGEST = "5a2218b926f4fb205b701522634994113916d32078b84ff63d227fdefdc48542"


@pytest.fixture(autouse=True)
def _phase153_path(monkeypatch):
  """Phase 154: every test here runs the Phase 153 freeze (one-frame release, no ratchet floor, no re-grab)"""
  for k, v in P153_KILL.items():
    monkeypatch.setattr(P, k, v)


def on_runs(rows):
  on = np.array([r[5] for r in rows])
  out, k = [], 0
  while k < len(on):
    if on[k]:
      s0 = k
      while k + 1 < len(on) and on[k + 1]:
        k += 1
      out.append((s0, k))
    k += 1
  return out


def check_ratchet(rows, g, gr):
  """while on: the level is fixed, the cap never rises and is at most floor(gain without the freeze); the message gain
  = min(gain without it, cap) and never rises (from the gain sent the frame before the onset on)"""
  for s0, s1 in on_runs(rows):
    flat = rows[s0][7]
    assert flat is not None
    if s0 > 0:
      assert g[s0] <= g[s0 - 1] + 1e-9
    for k in range(s0, s1 + 1):
      cap = rows[k][6]
      assert rows[k][7] == flat
      assert cap <= fl(gr[k]) + 1e-9 or rows[k][0] != 2
      assert g[k] == pytest.approx(min(gr[k], cap), abs=1e-9) or rows[k][0] != 2
      if k > s0:
        assert cap <= rows[k - 1][6] + 1e-9
        assert g[k] <= g[k - 1] + 1e-9, k
  for k, r in enumerate(rows):
    if not r[5]:
      assert r[7] is None


# ====================================================================== constants / kill switches
@pytest.mark.usefixtures("before_phase220")
def test_constants():
  assert P.HOLD_CLIMB_RATCHET is True and P.HOLD_CLIMB_SOFT_FLAT is True
  assert P.HOLD_CLIMB_FREEZE is True and P.HOLD_CLIMB_SOFT is True and P.HOLD_CLIMB_RELEASE_RAMP is True
  assert (P.HOLD_CLIMB_SCALE, P.HOLD_CLIMB_DROP_RATE, P.HOLD_CLIMB_RETURN_FRAMES) == (0.8, 0.02, 20)
  assert (P.HOLD_CLIMB_NM, P.HOLD_CLIMB_RELEASE_NM, P.HOLD_CLIMB_FRAMES, P.HOLD_CLIMB_FRAMES_HOD0) == (150.0, 120.0, 10, 30)
  assert P.ACIGAIN_PRESS_RAW_NM == 350.0 and P.FAST_RETURN_TOP_NM == 280.0


@pytest.fixture
def _before_phase203():
  """the tests marked with it pin the build before Phase 203: digests and exact message gains of drives that press the
  wheel, and frame by frame comparisons of two builds under a hand. Phase 203 (the last step on the message: within 2 s of a
  press and with a hand on the wheel the message gain goes to 0 while the chain's angle and the angle sent stand a degree or
  more beyond the wheel, away from the request or with the request anchored on the wheel) only lowers the message gain, and
  it reads the angle sent, which is not the same angle in two builds: the one can be at 0 on a frame where the other keeps
  its own gain, each at most its own message without Phase 203. Held off on these tests, its own tests are in
  test_phase203.py"""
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
  with cfg(HOLD_CLIMB_RATCHET=False):
    assert _trace() == P152_DIGEST                   # Phase 152
  with cfg(HOLD_CLIMB_SOFT_FLAT=False):
    assert _trace() == P150_DIGEST                   # Phase 150 (the ratchet is not read there)
  with cfg(HOLD_CLIMB_SOFT=False):
    assert _trace() == P148_DIGEST                   # Phase 148
  with cfg(HOLD_CLIMB_FREEZE=False):
    assert _trace() == HEAD_DIGEST                   # Phase 147
  assert _trace() not in (HEAD_DIGEST, P148_DIGEST, P150_DIGEST, P152_DIGEST)
  assert _trace() == P153_DIGEST                     # the Phase 154 kill values (this file's fixture) = Phase 153


# ====================================================================== unit
def test_ratchet_unit():
  """from the gain sent before the onset down at 0.02 / frame to 0.8 x it; a lower gain becomes the new cap (also during
  the drop), and the message gain does not come back up while held (Phase 152: back up to the level)"""
  def drive(ratchet):
    with cfg(HOLD_CLIMB_RATCHET=ratchet):
      cc = Sim().cc
      cc.aci_gain_wire = 1.0
      cc.hcf_run = P.HOLD_CLIMB_FRAMES - 1
      seq = []
      for k in range(60):
        g = 0.9 if k == 3 else (1.0 if k < 20 else (0.6 if k < 30 else (0.7 if k < 40 else 1.0)))
        seq.append(cc._hold_climb_freeze(g, True, -250.0, 3.0, False, -1))
        cc.aci_gain_wire = seq[-1]
      return cc, seq
  cc, seq = drive(True)
  assert cc.hcf_on and cc.hcf_flat == pytest.approx(0.8, abs=1e-9)
  assert seq[:4] == pytest.approx([0.98, 0.96, 0.94, 0.9], abs=1e-9)   # the dip to 0.9 is the new cap during the drop
  assert seq[4] == pytest.approx(0.88, abs=1e-9) and seq[9] == pytest.approx(0.8, abs=1e-9)
  assert seq[19] == pytest.approx(0.8, abs=1e-9)
  assert all(x == pytest.approx(0.6, abs=1e-9) for x in seq[20:60])   # the 0.6 dip stays the cap
  assert cc.hcf_cap == pytest.approx(0.6, abs=1e-9)
  assert all(b <= a + 1e-9 for a, b in zip(seq, seq[1:]))
  _, s152 = drive(False)
  assert s152[3] == pytest.approx(0.9, abs=1e-9) and s152[9] == pytest.approx(0.8, abs=1e-9)
  assert all(x == pytest.approx(0.6, abs=1e-9) for x in s152[20:30])   # Phase 152: back up to the level after a dip
  assert all(x == pytest.approx(0.7, abs=1e-9) for x in s152[30:40]) and s152[45] == pytest.approx(0.8, abs=1e-9)
  # release from the ratchet cap: up within the return frames, then the gain without it and no cap
  out = []
  for _ in range(P.HOLD_CLIMB_RETURN_FRAMES + 3):
    out.append(cc._hold_climb_freeze(1.0, True, 10.0, 3.0, False, -1))
    cc.aci_gain_wire = out[-1]
  assert not cc.hcf_on and cc.hcf_flat is None and cc.hcf_cap is None
  reach = next(k for k, o in enumerate(out) if o >= 1.0 - 1e-9)
  assert reach <= P.HOLD_CLIMB_RETURN_FRAMES
  assert out[0] == pytest.approx(0.64, abs=1e-9)                       # max(0.04, 0.4 / 18) on the let-go frame


def test_cap_never_below_a_grid_floor_of_the_gain():
  """the ratchet is floor(gain) on the 0.004 grid: an on-grid gain is kept exactly, never one step below"""
  cc = Sim().cc
  cc.aci_gain_wire = 0.5
  cc.hcf_run = P.HOLD_CLIMB_FRAMES - 1
  out = []
  for g in (0.5,) * 6 + (0.396, 0.396, 0.452, 0.5):
    out.append(cc._hold_climb_freeze(g, True, -250.0, 3.0, False, -1))
    cc.aci_gain_wire = out[-1]
  assert cc.hcf_flat == pytest.approx(0.4, abs=1e-9)
  assert out[5] == pytest.approx(0.4, abs=1e-9) and out[6] == pytest.approx(0.396, abs=1e-9)
  assert cc.hcf_cap == pytest.approx(0.396, abs=1e-9) and out[-1] == pytest.approx(0.396, abs=1e-9)


# ====================================================================== behaviour (controller)
@pytest.mark.usefixtures("before_phase350")   # (Phase 350, later: reads the message gain as the chain's last gain)
@pytest.mark.parametrize("tq,v", [(-220.0, 30.0), (-160.0, 30.0), (-300.0, 55.0)])
def test_onset_then_never_rises(tq, v):
  sc = hold_sc(tq=tq, v_kph=v)
  with cfg(HOLD_CLIMB_FREEZE=False):
    ref = run(sc)
  with cfg(HOLD_CLIMB_RATCHET=False):
    p152 = run(sc)
  new = run(sc)
  g, gr, g152 = gains(new), gains(ref), gains(p152)
  assert (g <= gr + 1e-9).all() and (g <= g152 + 1e-9).all()
  check_ratchet(new, g, gr)
  on = next(i for i, r in enumerate(new) if r[5])
  assert on == next(i for i, r in enumerate(p152) if r[5])
  assert (g[:on] == gr[:on]).all()
  assert new[on][7] == pytest.approx(fl(P.HOLD_CLIMB_SCALE * g[on - 1]), abs=1e-9)
  rel = releases(new)[0]
  assert all(new[k][4] == (g[k] < gr[k] - 1e-9) for k in range(on, rel))
  assert all(bool(new[k][3] & ccmod.GF_HOLD_FREEZE) == new[k][4] for k in range(on, rel))


@pytest.mark.usefixtures("before_phase350")   # (Phase 350, later: reads the message gain as the chain's last gain)
def test_dip_and_return_no_longer_rises():
  """fuzz 6 (a 1.8 s hold while the gain without the freeze moves a lot): Phase 152 rose back to the level after the
  gain without it dipped below it; the ratchet does not"""
  sc = fuzz(6)
  with cfg(HOLD_CLIMB_FREEZE=False):
    ref = run(sc)
  with cfg(HOLD_CLIMB_RATCHET=False):
    p152 = run(sc)
  new = run(sc)
  g, gr, g152 = gains(new), gains(ref), gains(p152)
  assert (g <= gr + 1e-9).all() and (g <= g152 + 1e-9).all()
  check_ratchet(new, g, gr)
  assert [r[5] for r in new] == [r[5] for r in p152]
  rose152 = sum(int((np.diff(g152[s0:s1 + 1]) > 1e-9).sum()) for s0, s1 in on_runs(p152))
  assert rose152 > 0                                                   # Phase 152 rose while held here
  assert sum(int((np.diff(g[s0:s1 + 1]) > 1e-9).sum()) for s0, s1 in on_runs(new)) == 0


@pytest.mark.usefixtures("before_phase350")   # (Phase 350, later: digests of an earlier build over drives with sudden grabs)
@pytest.mark.parametrize("ramp,rain", [(0, None), (40, None), (0, 1.0)])
def test_back_within_0p2_s_then_identical(ramp, rain):
  for sc in (hold_sc(tq=-250.0, length=300, ramp=ramp), hold_sc(tq=-200.0, length=500, ramp=ramp, v_kph=55.0)):
    with cfg(HOLD_CLIMB_FREEZE=False):
      ref = run(sc, rain_w=rain)
    new = run(sc, rain_w=rain)
    g, gr = gains(new), gains(ref)
    assert (g <= gr + 1e-9).all()
    check_ratchet(new, g, gr)
    rel = releases(new)
    assert len(rel) == 1
    r0 = rel[0]
    low = np.flatnonzero(g[r0:] < gr[r0:] - 1e-9)
    assert len(low) == 0 or low[-1] < P.HOLD_CLIMB_RETURN_FRAMES
    assert all(a[:4] == b[:4] for a, b in zip(new[r0 + P.HOLD_CLIMB_RETURN_FRAMES:], ref[r0 + P.HOLD_CLIMB_RETURN_FRAMES:]))
    assert new[r0 + P.HOLD_CLIMB_RETURN_FRAMES][6] is None


@pytest.mark.usefixtures("before_phase350")   # (Phase 350, later: reads the message gain as the chain's last gain)
@pytest.mark.usefixtures("_before_phase203")
@pytest.mark.usefixtures("before_phase204")   # the float-form freeze alone (Phase 204 held off)
@pytest.mark.parametrize("seed", range(8))
def test_fuzz(seed):
  sc = fuzz(seed + 30)
  with cfg(HOLD_CLIMB_FREEZE=False):
    ref = run(sc)
  with cfg(HOLD_CLIMB_RATCHET=False):
    p152 = run(sc)
  new = run(sc)
  g, gr, g152 = gains(new), gains(ref), gains(p152)
  assert (g <= gr + 1e-9).all()
  check_ratchet(new, g, gr)
  assert [r[:2] for r in new] == [r[:2] for r in ref]
  assert all((a[3] & ~ccmod.GF_HOLD_FREEZE) == (b[3] & ~ccmod.GF_HOLD_FREEZE) for a, b in zip(new, ref))
  assert [r[5] for r in new] == [r[5] for r in p152]                  # the same onsets / releases as Phase 152
  assert [r[7] for r in new] == [r[7] for r in p152]                  # the same levels
  on = np.array([r[5] for r in new])
  last_on = -10**6
  for k in range(len(g)):
    if on[k]:
      last_on = k
      assert g[k] <= g152[k] + 1e-9                                   # while on never above Phase 152
    if g[k] < gr[k] - 1e-9:
      assert on[k] or k - last_on <= P.HOLD_CLIMB_RETURN_FRAMES, k
    if not on[k] and k - last_on > P.HOLD_CLIMB_RETURN_FRAMES:
      assert new[k][6] is None and new[k][:4] == ref[k][:4]


def test_lateral_off_resets_and_clones_do_not_run_it():
  s = Sim()
  s.cc.hcf_on, s.cc.hcf_cap, s.cc.hcf_run, s.cc.hcf_flat = True, 0.1, 50, 0.3
  s.step(v=30 * KPH, tq=-200.0, cmd=6.0, lat_active=False)
  assert (s.cc.hcf_on, s.cc.hcf_cap, s.cc.hcf_run, s.cc.hcf_flat) == (False, None, 0, None)
  cc = Sim().cc
  cc.p145_kind = 'p138'
  cc.hcf_on, cc.hcf_cap, cc.hcf_flat = True, 0.1, 0.3
  assert cc._hold_climb_freeze(0.8, True, -300.0, 5.0, False, -1) == 0.8 and not cc.hcf_bound


def test_docs():
  c = src("CHANGELOG.md")
  assert c.index("* Phase 153 (12-17, t211, 보고서 §187)") < c.index("* Phase 152 (")
  entry = c[c.index("* Phase 153 ("):c.index("* Phase 152 (")]
  assert "HOLD_CLIMB_RATCHET" in entry and "0.2 초" in entry
  rules = src("tools/i6nv3_bench/STEERING_RULES.md")
  assert "`HOLD_CLIMB_RATCHET = False`" in rules[rules.index("## 9."):rules.index("## 10.")]
  assert "| 148, 150, 152, 153, 154 |" in rules    # (Phase 154 added to the hold row)
