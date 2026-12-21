"""Phase 144 (t193 / t196): curve-side early yield (values.py CURVE_YIELD*). A third copy of the Phase 111 machine
(_ey_step), ACC and MADS, in op's curves only (|k_req| in CURVE_YIELD_K), fed only by raw torque pushing OUT of op's
requested curve (k_req = tan(angle / SR) / L is LEFT+ like the torque, so outward is tq * k_req < 0), and only once the
push has stayed at or above the start for CURVE_YIELD_ONSET_FRAMES frames (t196: hands-off outward spikes in curves are
<= 5 frames). A min on the message gain only: never above the gain with the switch off, the wire never changes, and the
kill switch is HEAD (e3462613a, code-identical to 99f53a655) exactly. Also: the calibrated roadsim (roadsim_cal) that is
the evaluation standard for delay / gain changes at >= 100 km/h reproduces its stored HEAD margins."""
import hashlib
import json
import math
import os
import sys

import numpy as np
import pytest

from phase_tests.harness import make_cp
from phase_tests.test_phase111 import drive, ramp
from opendbc.car.hyundai.values import CarControllerParams as P

# sha256 of scenario_trace() run on HEAD e3462613a (before Phase 144; the switch absent there, the setattr a no-op)
HEAD_DIGEST = "1273086bfbff0f963aba9f76b7abbdd12c46e892b3f58bcae85de40ad9ff3d55"


def run(cy, onset=None, cy160=None, **kw):
  keep = {k: getattr(P, k) for k in ('CURVE_YIELD', 'CURVE_YIELD_ONSET_FRAMES', 'CURVE_YIELD_CY160')}
  P.CURVE_YIELD = cy
  if onset is not None:
    P.CURVE_YIELD_ONSET_FRAMES = onset
  if cy160 is not None:
    P.CURVE_YIELD_CY160 = cy160
  try:
    return drive(True, **kw)
  finally:
    for k, v in keep.items():
      setattr(P, k, v)


# cmd = op's angle (deg, left+): +8 deg is a left curve inside CURVE_YIELD_K; out of it = negative (rightward) torque
SCEN = [dict(tq=ramp(0, -250, 300, 600), cmd=8.0), dict(tq=ramp(0, 250, 300, 600), cmd=8.0),
        dict(tq=ramp(0, 300, 300, 400), cmd=-8.0, cruise=False), dict(tq=lambda i: -150 - 60 * math.sin(i / 7), cmd=6.0),
        dict(tq=lambda i: 160 * math.sin(i / 9), cmd=-6.0, cruise=False), dict(tq=ramp(0, -330, 300, 400), cmd=8.0, v_kph=50.0),
        dict(tq=lambda i: -420.0 if 300 <= i < 360 else (-150.0 if i >= 360 else 0.0), cmd=8.0),
        dict(tq=ramp(0, -400, 300, 350), cmd=8.0, blinker=lambda i: 320 < i < 600), dict(tq=ramp(0, -250, 300, 600)),
        dict(tq=ramp(0, -250, 300, 600), cmd=8.0, v_kph=25.0), dict(tq=ramp(0, -250, 300, 600), cmd=30.0)]


def scenario_trace():
  h = hashlib.sha256()
  for kw in SCEN:
    for r in drive(True, **kw):
      h.update(b"%d,%.4f,%.4f;" % (r['act'], r['tx'], r['g']))
  rng = np.random.default_rng(7)
  lv = [float(x) for x in rng.choice([0, 0, 90, 140, 180, 260, 420], 40) * rng.choice([-1, 1], 40)]
  cm = [float(x) for x in rng.choice([0.0, 3.0, 6.0, 9.0, 20.0], 40) * rng.choice([-1, 1], 40)]
  for cru in (True, False):
    for r in drive(True, n=6000, tq=lambda i: lv[i // 150] + 20 * math.sin(i / 3), cmd=lambda i: cm[i // 150], v_kph=60.0,
                   cruise=cru):
      h.update(b"%d,%.4f,%.4f;" % (r['act'], r['tx'], r['g']))
  return h.hexdigest()


def test_shipped():
  assert P.CURVE_YIELD is True
  assert P.CURVE_YIELD_NM == [130.0, 400.0] and P.CURVE_YIELD_K == [0.8e-3, 4e-3] and P.CURVE_YIELD_MIN_KPH == 30.0
  assert P.CURVE_YIELD_ONSET_FRAMES == 8 and P.CURVE_YIELD_CY160 is False and P.CURVE_YIELD_NM_CY160 == [160.0, 400.0]
  assert P.EARLY_YIELD_NM == [80.0, 400.0] and P.EARLY_YIELD_MADS_NM == [110.0, 400.0] and P.EARLY_YIELD_GAIN == [1.0, 0.2]
  assert P(make_cp()).STEER_THRESHOLD == 350 and P.ACIGAIN_PRESS_RAW_NM == 350.0 and P.FAST_RETURN_TOP_NM == 280.0


def test_kill_switch_identical_to_head(monkeypatch):
  monkeypatch.setattr(P, "CMD_CATCHUP", False)   # Phase 162 (later): one 0.1-deg step on the bus angle on a confirmed trend
  monkeypatch.setattr(P, "CURVE_YIELD", False)
  monkeypatch.setattr(P, "HOLD_CLIMB_FREEZE", False)  # Phase 148 (later): no gain rise while a hand holds against op
  assert scenario_trace() == HEAD_DIGEST


def test_trace_bites():
  assert scenario_trace() != HEAD_DIGEST


@pytest.mark.parametrize("kw", SCEN)
def test_never_more_and_wire_unchanged(kw):
  on, off = run(True, **kw), run(False, **kw)
  assert [r['tx'] for r in on] == [r['tx'] for r in off]
  assert all(a['g'] <= b['g'] + 1e-9 for a, b in zip(on, off))


@pytest.mark.parametrize("cruise", [True, False])
@pytest.mark.parametrize("cmd,nm", [(8.0, -250.0), (-8.0, 250.0), (5.0, -200.0)])
def test_outward_push_yields(cruise, cmd, nm):
  tq = lambda i: nm if 300 <= i < 700 else 0.0
  on, off = run(True, cmd=cmd, tq=tq, cruise=cruise), run(False, cmd=cmd, tq=tq, cruise=cruise)
  g_on, g_off = np.array([r['g'] for r in on]), np.array([r['g'] for r in off])
  assert (g_off[300:700] - g_on[300:700]).max() >= 0.03
  assert (g_on <= g_off + 1e-9).all() and np.array_equal(g_on[:300], g_off[:300]) and g_on[-1] == g_off[-1]


@pytest.mark.parametrize("cruise", [True, False])
@pytest.mark.parametrize("kw", [dict(cmd=8.0, tq=lambda i: 250.0 if i >= 300 else 0.0),     # into the curve
                                dict(cmd=-8.0, tq=lambda i: -250.0 if i >= 300 else 0.0),
                                dict(cmd=8.0, tq=lambda i: -120.0 if i >= 300 else 0.0),    # below the start
                                dict(cmd=8.0, v_kph=25.0, tq=lambda i: -250.0 if i >= 300 else 0.0),
                                dict(cmd=30.0, tq=lambda i: -250.0 if i >= 300 else 0.0),   # beyond CURVE_YIELD_K
                                dict(cmd=8.0, blinker=lambda i: True, tq=lambda i: -250.0 if i >= 300 else 0.0)])
def test_outside_the_gate_unchanged(cruise, kw):
  on, off = run(True, cruise=cruise, **kw), run(False, cruise=cruise, **kw)
  assert [(r['tx'], r['g']) for r in on] == [(r['tx'], r['g']) for r in off]


@pytest.mark.parametrize("cruise", [True, False])
def test_straight_unchanged(cruise):
  tq = ramp(0, -250, 300, 600)
  on, off = run(True, cmd=0.0, tq=tq, cruise=cruise), run(False, cmd=0.0, tq=tq, cruise=cruise)
  assert [(r['tx'], r['g']) for r in on] == [(r['tx'], r['g']) for r in off]


# ---------------------------------------------------------------------------------------------------- t196: onset gate
def _spikes(nm, length, every=60):
  return lambda i: nm if (i >= 300 and (i - 300) % every < length) else 0.0


@pytest.mark.parametrize("cruise", [True, False])
@pytest.mark.parametrize("length,every", [(1, 60), (3, 60), (5, 60), (7, 60), (5, 25), (3, 10)])
def test_short_outward_spikes_leave_the_gain_alone(cruise, length, every):
  # hands-off curves: outward torque spikes of <= 5 frames (all HOD routes); 7 still below the 8-frame onset
  tq = _spikes(-300.0, length, every)
  on, off = run(True, cmd=8.0, tq=tq, cruise=cruise, n=1500), run(False, cmd=8.0, tq=tq, cruise=cruise, n=1500)
  assert [(r['tx'], r['g']) for r in on] == [(r['tx'], r['g']) for r in off]


def test_onset_zero_is_the_t193_prototype_and_dips_on_spikes():
  tq = _spikes(-300.0, 5, every=25)   # bursty outward spikes (a1 / a8 / c0 hands-off curves)
  on, off = run(True, onset=0, cmd=8.0, tq=tq, n=1500), run(False, cmd=8.0, tq=tq, n=1500)
  g_on, g_off = np.array([r['g'] for r in on]), np.array([r['g'] for r in off])
  assert (g_off - g_on).max() > 0.0 and (g_on <= g_off + 1e-9).all()


@pytest.mark.parametrize("cruise", [True, False])
def test_held_push_yields_after_the_onset(cruise):
  tq = lambda i: -250.0 if 300 <= i < 700 else 0.0
  on, off = run(True, cmd=8.0, tq=tq, cruise=cruise), run(False, cmd=8.0, tq=tq, cruise=cruise)
  p0 = run(True, onset=0, cmd=8.0, tq=tq, cruise=cruise)
  g_on, g_off, g_p0 = (np.array([r['g'] for r in x]) for x in (on, off, p0))
  assert np.array_equal(g_on[:300 + P.CURVE_YIELD_ONSET_FRAMES - 1], g_off[:300 + P.CURVE_YIELD_ONSET_FRAMES - 1])
  assert (g_off[300:700] - g_on[300:700]).max() >= 0.03 and (g_on <= g_off + 1e-9).all()
  # the same depth as the prototype once the push is held (only the onset is later)
  assert abs(g_on[650] - g_p0[650]) <= 0.02


@pytest.mark.parametrize("nm,lower", [(-150.0, False), (-250.0, True)])
def test_cy160_fallback_switch(nm, lower):
  tq = lambda i: nm if 300 <= i < 700 else 0.0
  on, off = run(True, cy160=True, cmd=8.0, tq=tq), run(False, cmd=8.0, tq=tq)
  g_on, g_off = np.array([r['g'] for r in on]), np.array([r['g'] for r in off])
  assert (g_on <= g_off + 1e-9).all() and [r['tx'] for r in on] == [r['tx'] for r in off]
  assert ((g_off - g_on).max() >= 0.03) == lower


# ---------------------------------------------------------------------------------- evaluation standard: roadsim_cal
SIM = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "tools", "i6nv3_bench", "roadsim_cal")


def test_roadsim_cal_reproduces_stored_head_margins():
  sys.path.insert(0, SIM)
  try:
    import cal
    import roadsim_cal as rs
  finally:
    sys.path.remove(SIM)
  assert len(rs.HEAD_FROM_SOURCE) == len(rs.HEAD_NAMES)       # this tree's controlsd.py, relative path
  stored = json.load(open(os.path.join(SIM, "margins_CAL_G1_CAL_G097_CAL_HI_G1_CAL_SMALL_G1.json")))
  for pre, ens, v in (("CAL_HI_G1", "nominal", 100), ("CAL_SMALL_G1", "lagged", 120)):
    m = rs.margins(v, P=rs.params(**cal.PRESETS[pre]), ens=ens)
    assert [m["gain_margin"], m["delay_margin_s"]] == stored[f"straight|{pre}|{ens}|{v}|None"]


def test_docs():
  root = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
  rules = open(os.path.join(root, "tools/i6nv3_bench/STEERING_RULES.md"), encoding="utf-8").read()
  assert "CURVE_YIELD = False" in rules and "CURVE_YIELD_CY160 = True" in rules and "Phase 144" in rules
  assert "CAL_HI_G1" in rules and "CAL_SMALL_G1" in rules and "roadsim_cal" in rules
  assert "Phase 144" in open(os.path.join(root, "CHANGELOG.md"), encoding="utf-8").read()
  assert "Kill: CURVE_YIELD = False" in open(os.path.join(root, "opendbc_repo/opendbc/car/hyundai/values.py"), encoding="utf-8").read()
