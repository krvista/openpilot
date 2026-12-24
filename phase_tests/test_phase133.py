"""Phase 133 (report §159, t181 / t182; rain routes cc 12-07 07:44, cd 12-07 19:59 KST): RAIN-SCALED CLIMB-BACKS.

With rain_w >= RAIN_CLIMB_MIN_W the message gain rises per frame no faster than climb_cap = 0.04 + rain_w x (interp(v, [60, 100],
ACIGAIN_RATE_UP_CAP_RAIN_V) - 0.04) (Phase 104 / 106 / 111 / 112 / 114 / 121 / 122 / 124 / 129 climb-backs), the Phase
104 lead rate toward min(0.02, the rain table) in a lead frame and MATCH_HANDOVER_RATE_RAIN (0.06) in a Phase 108
handover frame, never below the normal path's own rain-blended 37a cap. A final min() on the message gain: never above
HEAD's gain, no controller state reads it back (the wire and every phase machine run as HEAD). Descents pass. The step
is rounded to the 0.004 grid as the normal path's. Dry (rain_w < RAIN_CLIMB_MIN_W) is bit-identical to HEAD e02ea2c45; kill (RAIN_CLIMB_SCALE = False) is HEAD in rain too.
Kill: RAIN_CLIMB_SCALE = False."""
import hashlib
import math

import numpy as _np
import pytest

from phase_tests.harness import Sim
from opendbc.car.hyundai.values import CarControllerParams as P

KPH = 1 / 3.6
# HEAD e02ea2c45, the scenarios below, every frame (wire angle, message gain): dry, and rain (wiper on)
HEAD_DIGEST_DRY = "9cf1fec79304b39eca605b825d6e30a1dbcd587074217e3accd3adcabf4a8ac4"
HEAD_DIGEST_RAIN = "f75ace3b8dcc16fe2adab7700a5d7b167feac555cf13913b2a7829d038d48453"
WARM = 2000          # wiper on from frame 0: rain active at 5 s, rain_w ~0.99 by 20 s (the dry runs drive the same)


def _ramp(i, a, b, va, vb):
  return va + (vb - va) * min(max((i - a) / max(b - a, 1), 0.0), 1.0)


def letgo_off_request(i):
  """64 km/h, request 6 deg: a 450 Nm press holds the wheel at 0 for 1 s, then a clean let-go with the wheel left there
  (Phase 104 lead, its aftermath and climb back, the Phase 111 release)."""
  j = i - WARM
  tq = 450.0 if 0 <= j < 100 else 0.0
  return {"v": 64.0, "cmd": 6.0 if j >= -300 else 0.0, "wheel": 0.0, "tq": tq, "blinker": False}


def letgo_on_request(i):
  """70 km/h in a corner: the hand steers the wheel onto op's request (8 deg) under a 400 Nm press, then lets go there
  (Phase 108 matched handover)."""
  j = i - WARM
  tq = 400.0 if 0 <= j < 120 else 0.0
  return {"v": 70.0, "cmd": 8.0, "wheel": _ramp(j, -200, 0, 2.0, 8.0) if j < 300 else 8.0, "tq": tq, "blinker": False}


def heavy_hand(i):
  """cd 20:15:00 shape: 64 km/h, a hand of 220-350 Nm (no EPS flag) against a 4 deg request, then 100 Nm, then gone."""
  j = i - WARM
  if 0 <= j < 150:
    tq = 220.0 + 130.0 * (0.5 + 0.5 * math.sin(j / 9.0))
  elif 150 <= j < 300:
    tq = 100.0
  else:
    tq = 0.0
  return {"v": 64.0, "cmd": 4.0, "wheel": 0.5 if j < 300 else _ramp(j, 300, 500, 0.5, 4.0), "tq": tq, "blinker": False,
          "pressed": False}


def lane_change(i):
  """80 km/h: push 420 Nm, hand guides at 150 Nm, blinker on (Phase 112 / 114 / 122 hold and its return)."""
  j = i - WARM
  tq = 420.0 if 0 <= j < 40 else (150.0 if 40 <= j < 400 else 0.0)
  return {"v": 80.0, "cmd": 0.0, "wheel": _ramp(j, 0, 400, 0.0, 4.0) if 0 <= j < 400 else 0.0, "tq": tq,
          "blinker": 30 <= j < 310}


def fast_highway(i):
  """100 km/h: a short press and a let-go off the request (the rain table at its 0.008 end)."""
  j = i - WARM
  return {"v": 100.0, "cmd": 3.0, "wheel": 0.0, "tq": 420.0 if 0 <= j < 60 else 0.0, "blinker": False}


SCEN = (letgo_off_request, letgo_on_request, heavy_hand, lane_change, fast_highway)


def run(scen, rain, on=None, n=WARM + 900):
  """Open loop through the real CarController. on None leaves RAIN_CLIMB_SCALE as it is (HEAD has none)."""
  keep = getattr(P, 'RAIN_CLIMB_SCALE', None)
  if on is not None and keep is not None:
    P.RAIN_CLIMB_SCALE = on
  try:
    s = Sim()
    out = []
    for i in range(n):
      x = scen(i)
      s.step(v=x['v'] * KPH, tq=x['tq'], wheel=x['wheel'], cmd=x['cmd'], cruise_enabled=True, lfa_state=0,
             blinker=x['blinker'], pressed=x.get('pressed', x['tq'] >= 300.0), wiper=rain)
      m = s.lkas_alt()
      cc = s.cc
      strict = (x.get('pressed', x['tq'] >= 300.0) or bool(cc.driver_pressed)
                or (x['tq'] >= 120.0 and not bool(getattr(cc, 'fr_falling', False))))
      out.append({"tx": m['ADAS_StrAnglReqVal'], "g": m['ADAS_ACIAnglTqRedcGainVal'], "strict": strict,
                  "st": (cc.aci_gain_sent, cc.aci_gain_last, cc.fr_on, cc.fr_after, cc.fr_gain, cc.ey_cap, cc.lc_cap, cc.mh_on),
                  "rw": getattr(cc, 'rain_w', 0.0), "cap": getattr(cc, 'climb_cap', 0.04), "mh": bool(getattr(cc, 'mh_on', False)),
                  "wheel": x['wheel'], "v": x['v'],
                  "hc": getattr(cc, 'hcf_cap', None) is not None, "hon": bool(getattr(cc, 'hcf_on', False))})
    return out
  finally:
    if keep is not None:
      P.RAIN_CLIMB_SCALE = keep


def digest(rain, on=None):
  h = hashlib.sha256()
  for sc in SCEN:
    for r in run(sc, rain, on):
      h.update(f"{r['tx']:.6f} {r['g']:.6f}|".encode())
  return h.hexdigest()


def test_shipped_values():
  assert P.RAIN_CLIMB_SCALE is True and P.MATCH_HANDOVER_RATE_RAIN == 0.06 and P.RAIN_CLIMB_MIN_W == 1e-3
  assert P.ACIGAIN_RATE_UP_CAP_V == [0.04, 0.012] and P.ACIGAIN_RATE_UP_CAP_RAIN_V == [0.02, 0.008]
  assert P.ACIGAIN_RATE_UP_CAP_SPEEDS_KPH == [60.0, 100.0]
  assert P.FAST_RETURN_GAIN_RATE == 0.02 and P.MATCH_HANDOVER_RATE == 0.12 and P.EARLY_YIELD_RATE_FAST == 0.04
  assert P.ACIGAIN_PRESS_RAW_NM == 350.0 and P.FAST_RETURN_TOP_NM == 280.0          # 350 / 280 unchanged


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


@pytest.mark.usefixtures("before_phase217")   # (Phase 217, later: the press floor held off - a digest / exact compare with an earlier build)
@pytest.mark.usefixtures("before_phase215")   # (Phase 215, later: the raw-torque leg of the strict frame held at 120 Nm, the rule of the build this test pins)
@pytest.mark.usefixtures("_before_phase203")
def test_dry_bit_identical_to_head(monkeypatch):
  monkeypatch.setattr(P, "CMD_CATCHUP", False)   # Phase 162 (later): one 0.1-deg step on the bus angle on a confirmed trend
  monkeypatch.setattr(P, "HOLD_CLIMB_FREEZE", False)  # Phase 148 (later): no gain rise while a hand holds against op
  assert digest(False) == HEAD_DIGEST_DRY


@pytest.mark.usefixtures("before_phase215")   # (Phase 215, later: the raw-torque leg of the strict frame held at 120 Nm, the rule of the build this test pins)
@pytest.mark.usefixtures("_before_phase203")
def test_kill_switch_identical_to_head_in_rain(monkeypatch):
  monkeypatch.setattr(P, "CMD_CATCHUP", False)   # Phase 162 (later): one 0.1-deg step on the bus angle on a confirmed trend
  monkeypatch.setattr(P, "HOLD_CLIMB_FREEZE", False)  # Phase 148 (later): no gain rise while a hand holds against op
  monkeypatch.setattr(P, "RAIN_POSTFILTER", False)    # Phase 151 (later): the internal rain tables (the HEAD it was made on)
  assert digest(True, on=False) == HEAD_DIGEST_RAIN


def test_rates_formula():
  s = Sim()
  cc = s.cc
  for w, v, cap, fr, mh in ((0.0, 80.0, 0.04, 0.02, 0.12), (1.0, 40.0, 0.02, 0.02, 0.06), (1.0, 60.0, 0.02, 0.02, 0.06),
                            (1.0, 80.0, 0.014, 0.014, 0.06), (1.0, 100.0, 0.008, 0.008, 0.06), (1.0, 130.0, 0.008, 0.008, 0.06),
                            (0.5, 100.0, 0.024, 0.014, 0.09)):
    cc.rain_w = w
    cc._rain_climb_rates(v)
    assert cc.climb_cap == pytest.approx(cap) and cc.fr_gain_rate == pytest.approx(fr) and cc.mh_rate == pytest.approx(mh)
  cc.rain_w = 0.0
  cc._rain_climb_rates(100.0)
  assert (cc.climb_cap, cc.fr_gain_rate, cc.mh_rate) == (P.ACIGAIN_RATE_UP_CAP_V[0], P.FAST_RETURN_GAIN_RATE, P.MATCH_HANDOVER_RATE)
  cc.rain_w = 1.0
  cc._rain_climb_rates(float('nan'))
  assert cc.climb_cap == P.ACIGAIN_RATE_UP_CAP_V[0]


def test_kill_switch_rates(monkeypatch):
  monkeypatch.setattr(P, "RAIN_CLIMB_SCALE", False)
  cc = Sim().cc
  cc.rain_w = 1.0
  cc._rain_climb_rates(100.0)
  assert (cc.climb_cap, cc.fr_gain_rate, cc.mh_rate) == (0.04, 0.02, 0.12)


@pytest.mark.usefixtures("before_phase215")   # (Phase 215, later: the raw-torque leg of the strict frame held at 120 Nm, the rule of the build this test pins)
@pytest.mark.parametrize("postfilter", [True, False])
@pytest.mark.parametrize("scen", SCEN, ids=lambda f: f.__name__)
def test_rain_rise_within_the_rain_cap(scen, postfilter, monkeypatch):
  monkeypatch.setattr(P, "RAIN_POSTFILTER", postfilter)   # Phase 151 (later): the limit is the rain gain filter either way
  # in full rain every frame's message-gain rise is within this frame's climb cap (+ one 0.004 grid step); a Phase 108
  # handover frame within MATCH_HANDOVER_RATE_RAIN
  on, off = run(scen, True), run(scen, True, on=False)
  assert on[WARM - 1]['rw'] > 0.98
  hi_off = 0
  for a, b, oa, ob in zip(on[WARM - 1:], on[WARM:], off[WARM - 1:], off[WARM:], strict=False):
    lim = (P.MATCH_HANDOVER_RATE_RAIN if b['mh'] else b['cap']) + 0.004 + 1e-6
    if P.HOLD_CLIMB_SOFT and a['hc'] and not b['hon']:
      # Phase 150 (later): the 0.2 s climb-back after a let-go from the hold-climb freeze (at most ~20 % below the gain
      # without it) is not slowed by the rain rate; test_phase150 checks it stays within 0.2 s and never above
      lim += (1.0 - P.HOLD_CLIMB_SCALE) * b['g'] + 0.004
      if P.HOLD_CLIMB_SOFT_FLAT:   # Phase 152 (later): from the fixed level, max(0.04, gap / 18) per frame (test_phase152)
        lim = max(lim, max(P.ACIGAIN_RATE_UP_CAP_V[0], 1.0 / (P.HOLD_CLIMB_RETURN_FRAMES - 2)) + 0.004 + 1e-6)
    assert b['g'] - a['g'] <= lim, (scen.__name__, a, b)
    hi_off += (ob['g'] - oa['g']) > lim
  if scen in (letgo_on_request, heavy_hand, lane_change, fast_highway) and not postfilter:
    assert hi_off > 0          # HEAD did climb above it here (with the Phase 151 post-filter the internal ramp is dry)


@pytest.mark.parametrize("scen", SCEN, ids=lambda f: f.__name__)
def test_never_more_gain_in_rain(scen):
  on, off = run(scen, True), run(scen, True, on=False)
  for a, b in zip(on, off, strict=True):
    assert a['tx'] == b['tx']                               # the wire is untouched
    assert a['st'] == b['st']                               # no controller state reads the limit back
    assert a['g'] <= b['g'] + 1e-9                          # only ever a slower rise
    if a['strict']:
      assert a['g'] * abs(a['tx'] - a['wheel']) <= b['g'] * abs(b['tx'] - b['wheel']) + 1e-9


@pytest.mark.parametrize("scen,j0", [(letgo_on_request, 120), (heavy_hand, 150)], ids=["letgo_on_request", "heavy_hand"])
def test_slower_return_after_letgo_in_rain(scen, j0):
  # after the hand lets go the gain comes back slower in rain (frames to 90 % of the level the dry-rate run reaches)
  on, off = run(scen, True), run(scen, True, on=False)
  top = max(r['g'] for r in off[WARM + j0:])

  def t09(o):
    return next((k for k in range(WARM + j0, len(o)) if o[k]['g'] >= 0.9 * top - 1e-9), len(o))
  assert t09(on) > t09(off)


def test_limit_is_min_only():
  cc = Sim().cc
  cc.rain_w, cc.climb_cap, cc.climb_floor, cc.fr_gain_rate, cc.mh_rate = 1.0, 0.02, 0.0189, 0.02, 0.06
  cc.mh_on = cc.fr_on = False
  cc.rain_lim_last = 0.2
  assert cc._rain_climb_limit(0.9, True) == pytest.approx(0.22) and cc.rain_lim_on
  assert cc._rain_climb_limit(0.1, True) == 0.1 and not cc.rain_lim_on        # a descent passes
  cc.mh_on = True
  assert cc._rain_climb_limit(0.9, True) == pytest.approx(0.16)              # Phase 108: 0.06 / frame
  cc.mh_on, cc.fr_on, cc.fr_gain_rate = False, True, 0.008
  assert cc._rain_climb_limit(0.9, True) == pytest.approx(0.18)              # lead: never below the normal path's cap
  assert cc._rain_climb_limit(0.9, False) == 0.9 and cc.rain_lim_last == 0.0   # passive wire: as is, re-ramp from 0
  assert cc._rain_climb_limit(None, True) is None
  cc.rain_w = 0.0
  cc.rain_lim_last = 0.0
  assert cc._rain_climb_limit(1.0, True) == 1.0                               # dry: as is


def test_decay_tail_counts_as_dry():
  # rain_w decays with tau 10 s and never reaches 0 exactly (it sticks at a subnormal): below RAIN_CLIMB_MIN_W the rates
  # are the dry constants and the limit passes the gain as is
  cc = Sim().cc
  w = 1.0
  for _ in range(200000):
    w += (0.01 / 10.01) * (0.0 - w)
  assert 0.0 < w < P.RAIN_CLIMB_MIN_W
  for rw in (w, 1e-6, 1e-4, 0.999e-3):
    cc.rain_w = rw
    cc._rain_climb_rates(40.0)
    assert (cc.climb_cap, cc.fr_gain_rate, cc.mh_rate, cc.climb_floor) == (0.04, 0.02, 0.12, 0.04)
    cc.mh_on = cc.fr_on = False
    cc.rain_lim_last = 0.2
    assert cc._rain_climb_limit(0.9, True) == 0.9 and not cc.rain_lim_on


def test_grid_step_keeps_a_rate_just_under_a_step():
  # a rate just under a 0.004 grid step keeps that step (rounded as the normal path rounds its own step)
  cc = Sim().cc
  cc.mh_on = cc.fr_on = False
  for rw in (2e-3, 0.01, 0.05, 0.09):
    cc.rain_w = rw
    cc._rain_climb_rates(40.0)
    assert cc.climb_cap < 0.04
    cc.rain_lim_last = 0.3
    assert cc._rain_climb_limit(0.9, True) == pytest.approx(0.34)


@pytest.mark.parametrize("v", [20.0, 50.0, 60.0, 70.0, 80.0, 90.0, 100.0, 120.0])
def test_never_below_the_normal_path_step_at_partial_rain(v):
  # at any rain_w (its ramp up and down) the limit's step is never smaller than the normal path's own largest step
  # (its 37a cap blended by rain_w, applied and rounded to the 0.004 grid as in _compute_aci_gain)
  cc = Sim().cc
  cc.mh_on = cc.fr_on = False
  dry = float(_np.interp(v, P.ACIGAIN_RATE_UP_CAP_SPEEDS_KPH, P.ACIGAIN_RATE_UP_CAP_V))
  rain = float(_np.interp(v, P.ACIGAIN_RATE_UP_CAP_SPEEDS_KPH, P.ACIGAIN_RATE_UP_CAP_RAIN_V))
  for k in range(0, 1001):
    rw = k / 1000.0
    cc.rain_w = rw
    cc._rain_climb_rates(v)
    cap = dry + rw * (rain - dry)
    for fr in (False, True):
      cc.fr_on = fr
      for last in (0.0, 0.124, 0.5, 0.876):
        normal = round((last + min(cap, 1.0 - last)) / 0.004) * 0.004
        cc.rain_lim_last = last
        assert cc._rain_climb_limit(1.0, True) >= normal - 1e-9, (v, rw, fr, last)
