"""Phase 156 (owner 12-18, report §193): the Phase 155 MDPS zero-offset wire compensation shipped ON (PREFADE 60, the
verified effect), with controlsd's integral widening / transfer off so controlsd stays exactly the previous build."""
import os

import pytest

from phase_tests.harness import Sim
from phase_tests.test_phase148 import _trace, cfg
from phase_tests.test_phase153 import P153_DIGEST, P153_KILL
from phase_tests.test_phase155 import P153_MZ_DIGEST, P156_MZ_DIGEST, _trace_mz, sc_, pair
from opendbc.car.hyundai.values import CarControllerParams as P
import openpilot.selfdrive.controls.controlsd as cd

ROOT = os.path.normpath(os.path.join(os.path.dirname(__file__), ".."))


@pytest.fixture
def _before_phase203():
  """the digest and the frame by frame comparisons with another build in the tests marked with it are those of the build before
  Phase 203 (within 2 s of a press the message gain goes to 0 while the chain's angle and the angle sent stand a degree or
  more beyond the wheel; the angle is not the same in the two builds such a test compares, so the one can be at 0 where the
  other keeps its own gain - each is at most its own message without Phase 203): held off on these tests, its own tests are
  in test_phase203.py"""
  saved = P.PULL_AWAY_CUT
  P.PULL_AWAY_CUT = False
  yield
  P.PULL_AWAY_CUT = saved


def src(rel):
  with open(os.path.join(ROOT, rel), encoding="utf-8") as f:
    return f.read()


def test_constants():
  assert P.MDPS_ZERO_COMP is True and P.MDPS_ZERO_COMP_PREFADE_NM == 60.0 == P.MDPS_ZERO_COMP_HAND_NM
  assert P.MDPS_ZERO_FAST_LEARN is True and P.MDPS_ZERO_COMP_MAX_DEG == 1.5
  for name in ("LANE_CENTER_I_CAP_WIDEN", "LANE_CENTER_I_TRANSFER", "LANE_CENTER_I_FF_B", "LANE_CENTER_I_HOLD",
               "LANE_CENTER_I_HOLD_STOP"):   # off with the wire compensation on, removed in Phase 170 (controlsd = HEAD)
    assert not hasattr(cd, name), name
  assert P.ACIGAIN_PRESS_RAW_NM == 350.0 and P.FAST_RETURN_TOP_NM == 280.0   # press thresholds unchanged


@pytest.mark.usefixtures("before_phase319")   # (Phase 319, later: digests of an earlier build over drives with sudden grabs)
@pytest.mark.usefixtures("before_phase264")   # (Phase 264, later: digests of earlier builds over drives with a let-go below 60 km/h)
@pytest.mark.usefixtures("before_phase217")   # (Phase 217, later: the press floor held off - a digest / exact compare with an earlier build)
@pytest.mark.usefixtures("_before_phase213")   # (Phase 213, later: the digest is of a build whose 60 Nm hand frames carry the cut)
@pytest.mark.usefixtures("_before_phase203")
@pytest.mark.usefixtures("before_phase204")   # (Phase 204, later: the count-form freeze cap held off)
def test_kill_switch(monkeypatch):
  monkeypatch.setattr(P, "CMD_CATCHUP", False)   # Phase 162 (later): one 0.1-deg step on the bus angle on a confirmed trend
  with cfg(**P153_KILL):
    with cfg(MDPS_ZERO_COMP=False):
      assert _trace_mz() == P153_MZ_DIGEST         # the kill = the previous build exactly
    with cfg(MDPS_ZERO_COMP_HAND_DEBOUNCE=0):      # Phase 158 kill = this build
      assert _trace_mz() == P156_MZ_DIGEST
    assert _trace() == P153_DIGEST                 # no learned offset fed: the switch is inert


def test_no_prefade_band_at_60():
  """35-60 Nm (a light touch) keeps the shift at 60: no pre-fade band, the shift comes off only at the hand line"""
  sc = sc_(cmd=3.0, wheel=1.0, tq=-45.0, start=400, length=200)
  new, _ = pair(sc, b=0.8)
  k = [r[4] for r in new]
  assert k[399] == 8 and all(x == 8 for x in k[400:600])
  sc = sc_(cmd=3.0, wheel=1.0, tq=-80.0, start=400, length=200)    # 80 Nm: the hand line, off at once (moves away)
  with cfg(MDPS_ZERO_COMP_HAND_DEBOUNCE=0):                         # (Phase 158: after the debounce; its kill here)
    new, _ = pair(sc, b=0.8)
  assert new[400][4] < 8
  new, _ = pair(sc, b=0.8)
  n = P.MDPS_ZERO_COMP_HAND_DEBOUNCE
  assert new[400 + n - 2][4] == 8 and new[400 + n - 1][4] < 8


def test_shipped_card_publishes_the_applied_offset():
  cc = Sim().cc
  assert cc.mdps_zero_comp_on()


def test_docs():
  c = src("CHANGELOG.md")
  assert c.index("* Phase 156 (") < c.index("* 통합 빌드 Phase 151·154·155")
  rules = src("tools/i6nv3_bench/STEERING_RULES.md")
  assert "Phase 156 부터 켜짐" in rules
  assert "## §193" in src("tools/i6nv3_bench/ROUTE8_REPORT.md")


def _rain_hold_run(c, b, hold_from=600, n=1400, on=True):
  """rain (lever LOW), hands off, op holds 2 deg; a Phase 151 slip hold on the + side from hold_from; learned offset c"""
  import phase_tests.test_phase155 as t
  from phase_tests.test_phase148 import KPH
  out = []
  with cfg(MDPS_ZERO_COMP=on):
    s = Sim()
    s.cc.__class__ = t._MzCC
    t._MZ[0] = (float(c), float(c), 30)
    try:
      for k in range(n):
        t._MZ[0] = (float(c), float(c), 30) if k >= 520 else (0.0, 0.0, 30)   # (rain mode is on from ~5 s)
        s.cc._cc_sp.slipHoldSide = 1 if k >= hold_from else 0
        s.step(v=60.0 * KPH, tq=0.0, wheel=2.0, cmd=2.0, mdps_angle_2=2.0 + b, lat_active=True,
               cruise_enabled=True, lane_prob_min=1.0, wiper=True, wiper_mode=2)
        m = s.lkas_alt()
        out.append((float(m['ADAS_StrAnglReqVal']), int(s.cc.mzc_bus_c), int(s.cc.slip_hold)))
    finally:
      t._MZ[0] = None
  return out


@pytest.mark.parametrize("c,b", [(1.0, 0.5), (1.5, 0.5), (0.5, 0.5)])
def test_slip_hold_shift_never_moves_out_on_the_held_side(c, b):
  """review (Phase 156): during a Phase 151 slip hold the shift never moves the bus further out on the held side - the
  bus is never above the angle sent the frame before (the hold's contract), with the shift as with the wire"""
  r = _rain_hold_run(c, b, hold_from=40)      # the hold (rain from ~5 s) starts before the offset is learned (520)
  held = [k for k in range(len(r)) if r[k][2] == 1]
  assert len(held) > 800 and held[0] < 520
  for k in held[1:]:
    assert r[k][0] <= r[k - 1][0] + 1e-6, k
  assert max(x[1] for x in r[held[0]:]) == r[held[0]][1]   # the shift stopped where it was
  r2 = _rain_hold_run(c, b, hold_from=10 ** 6)             # no hold: the shift ramps in to c
  assert r2[-1][1] == round(c * 10)


@pytest.mark.usefixtures("_before_phase203")
@pytest.mark.parametrize("seed", [5, 11, 14, 17])
def test_rain_resync_stays_in_the_panda_window(seed):
  """review (Phase 156): a governor resync in rain (the Phase 151 slew keeps the wire near what was sent) - the shift's
  window stays on the bus angle sent last, so every bus step is inside the panda window, the shift within
  MDPS_ZERO_COMP_MAX_DEG, and in hand frames gain / force (both wheel frames) never above comp off"""
  import numpy as np
  import phase_tests.test_phase155 as t
  from phase_tests.test_phase151 import scen
  from phase_tests.test_phase148 import KPH
  from opendbc.car.lateral import get_max_angle_delta_vm
  rng = np.random.default_rng(1000 + seed)
  sc = scen(seed, n=2500)
  b = float(rng.choice([0.6, 1.0, -0.8, 1.4, -1.2]))
  rej = rng.random(2500) < 0.003

  def run(on):
    out = []
    with cfg(MDPS_ZERO_COMP=on):
      s = Sim()
      s.cc.__class__ = t._MzCC
      t._MZ[0] = (b, b, 30)
      try:
        for k in range(len(sc['lat'])):
          w = int(sc['wm'][k]); wh = float(sc['wheel'][k])
          s.step(v=sc['v'] * KPH, tq=float(sc['tq'][k]), wheel=wh, cmd=float(sc['cmd'][k]), mdps_angle_2=wh + b,
                 lat_active=bool(sc['lat'][k]), cruise_enabled=True, lane_prob_min=1.0, wiper=w > 0, wiper_mode=w,
                 tx_rejected=bool(rej[k]))
          m = s.lkas_alt(); cc = s.cc
          out.append((int(m['LKAS_ANGLE_ACTIVE']), float(m['ADAS_StrAnglReqVal']), float(m['ADAS_ACIAnglTqRedcGainVal']),
                      bool(cc.driver_pressed), bool(cc.fr_falling), int(cc.mzc_bus_c)))
      finally:
        t._MZ[0] = None
    return out, s.cc
  on, cc = run(True)
  off, _ = run(False)
  vg = max(sc['v'] * KPH - 1.0, 1.0)
  dlim = int(min(get_max_angle_delta_vm(vg, cc.BASELINE_VM, cc.params), cc.params.ANGLE_LIMITS.MAX_ANGLE_RATE) * 10) + 1
  lim = round(P.MDPS_ZERO_COMP_MAX_DEG * 10)
  run_ = 0
  for k in range(1, len(on)):
    a, bus, g, pr, ff, kc = on[k]
    run_ = run_ + 1 if abs(float(sc['tq'][k])) >= 60 else 0   # Phase 158: the raw hand counts from the N-th frame
    a0, wire, g0 = off[k][:3]
    assert a == a0, k
    assert abs(kc) <= lim, k
    if a == 2 and on[k - 1][0] == 2 and not rej[k]:
      assert abs(round(bus * 10) - round(on[k - 1][1] * 10)) <= dlim, k
    tq = abs(float(sc['tq'][k])); wh = float(sc['wheel'][k])
    if a == 2 and a0 == 2 and (pr or (tq >= 120 and not ff) or (tq >= 60 and run_ >= P.MDPS_ZERO_COMP_HAND_DEBOUNCE)):
      for W in (wh, wh + b):
        assert g <= g0 + 1e-9 and g * abs(bus - W) <= g0 * abs(wire - W) + 1e-6, (k, W)
