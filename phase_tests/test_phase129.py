"""Phase 129 (t173 hands lens + verify; report t174): the Phase 111 early-yield cap in MADS-only too (lateral on, cruise
off), values.py EARLY_YIELD_MADS*. Same machine as Phase 111; in MADS-only the start is EARLY_YIELD_MADS_NM[0] (110 Nm,
the MADS hands-off straight p99 107) instead of 80. A min on the message gain only: never above the gain with the switch
off, the wire never changes, ACC frames are Phase 111's exactly, and the kill switch is HEAD (617b62e81) exactly."""
import hashlib
import math

import numpy as np
import pytest

from phase_tests.harness import make_cp
from phase_tests.test_phase111 import drive, ramp
from opendbc.car.hyundai.values import CarControllerParams as P

# sha256 of scenario_trace() run on HEAD 617b62e81 (before Phase 129; the switch absent there, the setattr a no-op)
HEAD_DIGEST = "1a25a4e9fc769d5ddd713778568d3e86cdb8f4eac0a1cbcac8d1846dd6b4a980"


def run(mads, **kw):
  keep = P.EARLY_YIELD_MADS
  P.EARLY_YIELD_MADS = mads
  try:
    return drive(True, **kw)
  finally:
    P.EARLY_YIELD_MADS = keep


def scenario_trace():
  h = hashlib.sha256()
  for kw in (dict(tq=ramp(0, 250, 300, 600), cruise=False), dict(tq=ramp(0, 330, 300, 400), v_kph=50.0, cruise=False),
             dict(tq=lambda i: 150 + 40 * math.sin(i / 7), cruise=False), dict(tq=ramp(0, 160, 300, 400), v_kph=100.0, cruise=False),
             dict(tq=ramp(0, 250, 300, 600)), dict(tq=ramp(0, 200, 300, 400), v_kph=40.0, cmd=8.0, cruise=False),
             dict(tq=ramp(0, 400, 300, 350), blinker=lambda i: 320 < i < 600, cruise=False)):
    for r in drive(True, **kw):
      h.update(b"%d,%.4f,%.4f;" % (r['act'], r['tx'], r['g']))
  rng = np.random.default_rng(5)
  lv = [float(x) for x in rng.choice([0, 0, 90, 130, 180, 260, 420], 40) * rng.choice([-1, 1], 40)]
  for r in drive(True, n=6000, tq=lambda i: lv[i // 150] + 20 * math.sin(i / 3), v_kph=60.0, cruise=False):
    h.update(b"%d,%.4f,%.4f;" % (r['act'], r['tx'], r['g']))
  return h.hexdigest()


def test_shipped():
  assert P.EARLY_YIELD_MADS is True
  assert P.EARLY_YIELD_MADS_NM == [110.0, 400.0] and P.EARLY_YIELD_MADS_MIN_KPH == 30.0
  # Phase 111 (ACC) and the press thresholds are not touched
  assert P.EARLY_YIELD_NM == [80.0, 400.0] and P.EARLY_YIELD_GAIN == [1.0, 0.2] and P.EARLY_YIELD_MIN_KPH == 30.0
  assert P(make_cp()).STEER_THRESHOLD == 350 and P.ACIGAIN_PRESS_RAW_NM == 350.0 and P.FAST_RETURN_TOP_NM == 280.0


@pytest.mark.usefixtures("before_phase325")   # (Phase 325, later: digests of an earlier build over drives with let-gos)
def test_kill_switch_identical_to_head(monkeypatch):
  monkeypatch.setattr(P, "EARLY_YIELD_MADS", False)
  assert scenario_trace() == HEAD_DIGEST


@pytest.mark.parametrize("kw", [dict(tq=ramp(0, 250, 300, 600)), dict(tq=ramp(0, 330, 300, 400), v_kph=50.0),
                                dict(tq=lambda i: 150 + 40 * math.sin(i / 7)), dict(tq=ramp(0, 160, 300, 400), v_kph=100.0),
                                dict(tq=lambda i: 420.0 if 300 <= i < 360 else (140.0 if i >= 360 else 0.0))])
def test_mads_never_more(kw):
  on, off = run(True, cruise=False, **kw), run(False, cruise=False, **kw)
  assert [r['tx'] for r in on] == [r['tx'] for r in off]            # the wire never changes
  assert all(a['g'] <= b['g'] + 1e-9 for a, b in zip(on, off))     # never more gain than HEAD


@pytest.mark.parametrize("v_kph,nm", [(60.0, 200.0), (80.0, 200.0), (100.0, 160.0)])
def test_mads_straight_hand_yields(v_kph, nm):
  tq = lambda i: nm if 300 <= i < 700 else 0.0                      # a sub-flag hand on a MADS straight
  on, off = run(True, cruise=False, v_kph=v_kph, tq=tq), run(False, cruise=False, v_kph=v_kph, tq=tq)
  g_on, g_off = np.array([r['g'] for r in on]), np.array([r['g'] for r in off])
  ey_on, ey_off = np.array([r['eym'] for r in on]), np.array([r['eym'] for r in off])
  tgt = float(np.interp(nm, P.EARLY_YIELD_MADS_NM, P.EARLY_YIELD_GAIN))
  assert (ey_off == 1.0).all()                                      # HEAD: no cap in MADS-only
  assert abs(ey_on[650:700] - tgt).max() <= 0.005                    # the cap settles at the stock-like target
  assert (g_off[300:700] - g_on[300:700]).max() >= 0.03              # and bites before the normal path gets there
  assert all(a <= b + 1e-9 for a, b in zip(g_on, g_off))
  assert np.array_equal(g_on[:300], g_off[:300])
  assert g_on[-1] == g_off[-1]                                      # hand gone: back to HEAD


def test_mads_ramp_cap_acts():
  on = run(True, cruise=False, tq=ramp(0, 160, 300, 400), v_kph=100.0)
  off = run(False, cruise=False, tq=ramp(0, 160, 300, 400), v_kph=100.0)
  assert min(a["g"] - b["g"] for a, b in zip(on, off)) < -0.03


@pytest.mark.parametrize("nm", [60.0, 95.0, 107.0])
def test_mads_hands_off_band_untouched(nm):
  """A MADS hands-off column reads up to ~107 Nm on straights: below the MADS start nothing changes (the 80 Nm ACC start
  would lower the gain here)."""
  rng = np.random.default_rng(int(nm))
  noise = rng.normal(0, 4, 1500)
  tq = lambda i: float(np.clip(nm + noise[i], -nm - 3, nm + 3)) * (1 if (i // 200) % 2 else -1)
  on, off = run(True, cruise=False, n=1500, tq=tq), run(False, cruise=False, n=1500, tq=tq)
  assert [(r['tx'], r['g']) for r in on] == [(r['tx'], r['g']) for r in off]


@pytest.mark.parametrize("kw", [dict(v_kph=25.0), dict(cmd=6.0), dict(blinker=lambda i: True)])
def test_mads_outside_the_gate_unchanged(kw):
  on, off = run(True, cruise=False, tq=ramp(0, 250, 300, 600), **kw), run(False, cruise=False, tq=ramp(0, 250, 300, 600), **kw)
  assert [(r['tx'], r['g']) for r in on] == [(r['tx'], r['g']) for r in off]


@pytest.mark.parametrize("kw", [dict(tq=ramp(0, 250, 300, 600)), dict(tq=lambda i: 150 + 40 * math.sin(i / 7)),
                                dict(tq=ramp(0, 100, 300, 400))])
def test_acc_unchanged(kw):
  on, off = run(True, cruise=True, **kw), run(False, cruise=True, **kw)
  assert [(r['tx'], r['g']) for r in on] == [(r['tx'], r['g']) for r in off]


def test_mads_start_is_its_own():
  """At 100 Nm the ACC cap acts (start 80), the MADS-only one does not (start 110)."""
  tq = lambda i: 100.0 if i >= 300 else 0.0
  acc = run(True, cruise=True, tq=tq)
  m_on, m_off = run(True, cruise=False, tq=tq), run(False, cruise=False, tq=tq)
  assert min(r['ey'] for r in acc) < 0.97
  assert all(r['eym'] == 1.0 and r['ey'] == 1.0 for r in m_on)
  assert [(r['tx'], r['g']) for r in m_on] == [(r['tx'], r['g']) for r in m_off]


def test_trace_bites():
  assert scenario_trace() != HEAD_DIGEST                            # the switch acts somewhere in the digest scenarios


def test_mads_to_acc_handover_is_phase111():
  """A MADS-only straight under a 200 Nm hand, then ACC engages with the hand still on: from the first ACC frame the
  gain is exactly Phase 111's (the MADS-only cap applies in MADS-only frames only)."""
  keep = {k: getattr(P, k) for k in ('EARLY_YIELD_MADS',)}
  from phase_tests.harness import Sim
  res = {}
  try:
    for mads in (True, False):
      P.EARLY_YIELD_MADS = mads
      s = Sim(); w = 0.0; g = []
      for i in range(1200):
        tq = 200.0 if 300 <= i < 1000 else 0.0
        s.step(v=80.0 / 3.6, tq=tq, wheel=w, cmd=0.0, cruise_enabled=i >= 600, lfa_state=0)
        m = s.lkas_alt()
        w += 0.2 * (m['ADAS_StrAnglReqVal'] - w)
        g.append((m['ADAS_StrAnglReqVal'], m['ADAS_ACIAnglTqRedcGainVal'], s.cc.eym[0]))
      res[mads] = g
  finally:
    for k, v in keep.items():
      setattr(P, k, v)
  assert min(x[2] for x in res[True][300:600]) < 0.8                  # the MADS-only cap was down at the handover
  assert all(a[1] <= b[1] + 1e-9 for a, b in zip(res[True], res[False]))
  assert [x[:2] for x in res[True][600:]] == [x[:2] for x in res[False][600:]]
