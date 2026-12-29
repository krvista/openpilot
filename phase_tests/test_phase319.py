"""Phase 319 (values.py GRAB_GAIN_FALL, report 255): at a sudden grab against op the message gain goes to the yield target
at once instead of waiting for the EPS flag. Pinned here: the kill; the chain above does not see the step; on fuzzed drives the
bus angle is the build's and the gain is on no frame above it; blinker and lane-change frames (and 25 after) carry the build's
message but for the hand-over of a cap that stood when one started (Phase 326, test_phase326.py; with its switch off the cap
is dropped in that frame); road shocks; a hand on op's side; the press floor; the way back by the
rules of Phase 150 / 154 (within 0.2 s of a let-go; half of the gain for a hand that only eases off); the Phase 145 clones; the closed loop of wheel and hand at 15-45 km/h; the bench tool and the documents."""
import hashlib
import inspect
import os
import re

import numpy as np
import pytest

from phase_tests import test_phase217 as t217
from phase_tests.harness import Sim, ccmod
from tools.i6nv3_bench import phase319_grab as tool

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
P = ccmod.CarControllerParams
TELEMETRY = ("gain_log", "hand_log")          # written after the message
# sha256 of _digest() on the build before (no GRAB_GAIN_FALL there)
HEAD_DIGEST = "0790edc43f5a4511eeb9266867fe4d9dded35121841ae8c97365c3eaa84b7675"


def _run(rows, on, probe=None):
  """per frame act, bus, gain, press flag, cap (nan = none), press floor on"""
  keep, P.GRAB_GAIN_FALL = getattr(P, 'GRAB_GAIN_FALL', False), on
  try:
    s, out, press = Sim(), [], 0
    for x in rows:
      press = press + 1 if abs(x['tq']) > 350.0 else 0
      wip = bool(x.get('wiper', False))
      s.step(v=x['v'] / 3.6, tq=x['tq'], wheel=x['wheel'], cmd=x['cmd'], mdps_angle_2=x['wheel'] + x.get('b', 0.0),
             lat_active=x.get('lat', True), cruise_enabled=True, lane_prob_min=0.3, pressed=press >= 5, wiper=wip,
             wiper_mode=(2 if wip else None), tx_rejected=bool(x.get('rej', False)), blinker=bool(x.get('blinker', False)),
             cc_blinker_left=bool(x.get('cc_blinker', False)), cc_lc_active=bool(x.get('lc', False)),
             blinker_right=bool(x.get('blinker_r', False)), cc_blinker_right=bool(x.get('cc_blinker_r', False)))
      m = s.lkas_alt()
      act = int(m['LKAS_ANGLE_ACTIVE']) == 2
      out.append((act, float(m['ADAS_StrAnglReqVal']), float(m['ADAS_ACIAnglTqRedcGainVal']) if act else 0.0,
                  press >= 5 or bool(s.cc.driver_pressed), getattr(s.cc, 'ggf_cap', np.nan), bool(getattr(s.cc, 'pf_on', False))))
      if probe is not None:
        probe(s)
    return np.array(out, float), s
  finally:
    P.GRAB_GAIN_FALL = keep


def _pair(rows):
  """with the step and without: what holds on every drive is asserted here"""
  seen = set()
  kept = []
  a, sa = _run(rows, True, lambda s: kept.append(hasattr(s.cc, 'ggf_keep')))
  b, sb = _run(rows, False, lambda s: seen.update(k for k in vars(s.cc) if k.startswith('ggf_')))
  assert not seen                                                              # the kill leaves no attribute at all
  assert np.array_equal(a[:, :2], b[:, :2]) and np.array_equal(a[:, 3], b[:, 3])
  assert np.all(a[:, 2] <= b[:, 2] + 1e-9)                                     # so gain x |bus - wheel| is not above it either
  z = np.isnan(a[:, 4])
  own = z & ~np.array(kept)                                                    # (Phase 330, later: a cap kept over a pause of op)
  assert np.array_equal(a[own, 2], b[own, 2])
  turn = np.array([bool(x.get('blinker') or x.get('cc_blinker') or x.get('lc')) for x in rows])
  wait = np.convolve(turn, np.ones(P.GRAB_GAIN_FALL_BLINKER_FRAMES + 1))[:len(rows)] > 0
  for k in np.flatnonzero(wait & ~z):                                          # Phase 326: only a cap that stood at the start,
    s = k - int(np.argmin(wait[:k + 1][::-1]))                                 # s = the last frame before this stretch of them
    assert P.GRAB_GAIN_TURN_HANDOVER and k - s < P.GRAB_GAIN_FALL_BLINKER_FRAMES and not z[s:k + 1].any()
  assert np.array_equal(a[a[:, 5] > 0, 2], b[a[:, 5] > 0, 2])                  # the press floor's frames are its own
  cut = a[:, 2] < b[:, 2] - 1e-9
  assert np.all(a[cut, 2] >= P.GRAB_GAIN_FALL_FLOOR - 1e-9)
  ka, kb = ({k: repr(v) for k, v in vars(s.cc).items() if k not in ccmod._P319_GGF and k not in TELEMETRY
             and isinstance(v, (bool, int, float, str, tuple, list, type(None)))} for s in (sa, sb))
  assert ka == kb                                                              # nothing before the step reads it
  return a, b, cut


def _grab(tq, n=260, at=150, v=70.0, wheel=-4.0, cmd=-6.0, **kw):
  """a wheel 2 deg beside the request; tq(k) = raw torque k frames after the grab (positive = against op here)"""
  return [dict(v=v, tq=float(tq(k - at)) if k >= at else 0.0, wheel=wheel, cmd=cmd, b=0.1,
               **{c: f(k - at) for c, f in kw.items()}) for k in range(n)]


def _push(peak=300.0, rise=6, stop=10 ** 6):
  return lambda k: peak * min(1.0, (k + 1) / rise) if k < stop else 0.0


def _digest():
  h = hashlib.sha256()
  for seed in range(4):
    a, s = _run(t217.fuzz(seed, n=1500), False)
    h.update(np.round(a[:, :4], 4).tobytes())
    h.update(repr(sorted((k, repr(v)) for k, v in vars(s.cc).items() if isinstance(v, (bool, int, float, str, tuple, list, type(None))))).encode())
  return h.hexdigest()


def test_shipped_values():
  assert P.GRAB_GAIN_FALL is True
  assert (P.GRAB_GAIN_FALL_NM, P.GRAB_GAIN_FALL_FRAMES, P.GRAB_GAIN_FALL_SIDE_NM, P.GRAB_GAIN_FALL_SIDE_FRAMES) == (180.0, 2, 60.0, 4)
  assert (P.GRAB_GAIN_FALL_RATE, P.GRAB_GAIN_FALL_FLOOR, P.GRAB_GAIN_FALL_BLINKER_FRAMES) == (0.10, 0.08, 25)
  assert (P.GRAB_GAIN_FALL_FRAMES_CITY, P.GRAB_GAIN_FALL_CITY_KPH) == (4, 60.0)
  assert (P.GRAB_GAIN_FALL_WAIT_RUN, P.GRAB_GAIN_FALL_WAIT_FRAMES) == (6, 10)
  # what it does not touch
  assert P.RAW_PRESS_NM == 180.0 and P.ACIGAIN_PRESS_RAW_NM == 350.0 and P.ACIGAIN_GRIP_RATE_DN_TQ_ARM_FLOOR_V == [0.0, 0.03]


def test_the_kill_is_the_build_before():
  assert _digest() == HEAD_DIGEST


def test_the_step_is_the_last_one_reads_no_touch_sensor_and_not_in_a_clone():
  src = inspect.getsource(ccmod.CarController.create_canfd_msgs)
  assert src.count("self._grab_gain_fall(") == 1
  at = [src.index(x) for x in ("self._press_floor(", "self._hand_lane_gap_wire(", "self._grab_gain_fall(", "# Phase 205 (log only, card.py", "create_steering_messages(")]
  assert at == sorted(at)
  code = inspect.getsource(ccmod.CarController._grab_gain_fall)
  assert not re.search(r"hod|touch", code.split('"""')[2], re.I)


# ---- what it does -------------------------------------------------------------------------------------------------------------------

@pytest.mark.parametrize("v", [35.0, 70.0, 105.0])
def test_a_grab_meets_the_yield_target_before_the_flag(v):
  a, b, cut = _pair(_grab(_push(330.0), v=v))
  s = 150 + 3                                                                  # raw 180 from the fourth frame on
  first = int(np.flatnonzero(cut)[0]) - s
  assert (2 if v < 60.0 else 1) <= first <= 4
  assert not a[150:, 3].any() or np.flatnonzero(a[150:, 3])[0] > 10            # no press flag in the frames looked at
  assert np.all(np.diff(a[s:s + 12, 2]) >= -P.GRAB_GAIN_FALL_RATE - 0.0041)
  assert a[s + 8:s + 12, 2].mean() < 0.75 * b[s + 8:s + 12, 2].mean()
  gap = np.abs(a[:, 1] + 4.0)
  assert (a[s:s + 30, 2] * gap[s:s + 30]).sum() < 0.8 * (b[s:s + 30, 2] * gap[s:s + 30]).sum()


@pytest.mark.parametrize("seed,kw", [(s, {}) for s in range(12)] + [(20, dict(rain=True)), (21, dict(big=True)), (22, dict(v=105.0)), (23, dict(v=35.0)),
                                                                    (24, dict(v=48.0, blink=0.4)), (25, dict(v=92.0, blink=0.4))])
def test_no_frame_is_above_the_build(seed, kw):
  rows = t217.fuzz(seed, **kw)
  g = np.random.RandomState(700 + seed)
  for k in g.randint(200, len(rows) - 80, 5):                                  # requests stepping away, echoes rejected, lateral drops, op's own lane change
    q, m = g.choice(['far', 'rej', 'lat', 'lc', 'cc_blinker']), int(g.randint(1, 70))
    for x in rows[k:k + m]:
      if q == 'far':
        x['cmd'] = x['wheel'] - np.sign(x['tq'] or 1.0) * 4.0
      elif q == 'lat':
        x['lat'] = False
      else:
        x[q] = True
  _pair(rows)


def test_the_fuzzed_drives_reach_the_step():
  n = b_ = 0
  for seed in range(8):
    rows = t217.fuzz(seed, blink=0.3)
    a, b, cut = _pair(rows)
    n += int(cut.sum())
    turn = np.array([bool(x['blinker']) for x in rows])
    b_ += int((cut[:-1] & turn[1:] & ~turn[:-1]).sum())                         # a blinker starts over a cap
  assert n > 300 and b_ > 0


@pytest.mark.parametrize("key", ['blinker', 'cc_blinker', 'lc'])
@pytest.mark.parametrize("start", [6, 8, 20])
def test_a_blinker_over_a_standing_cap_without_phase_326_gives_the_build_at_once(key, start, monkeypatch):
  monkeypatch.setattr(P, 'GRAB_GAIN_TURN_HANDOVER', False)
  rows = _grab(_push(300.0), **{key: lambda k: start <= k < start + 30})
  a, b, cut = _pair(rows)
  t = 150 + start
  assert cut[t - 1] and not cut[t:t + 30 + P.GRAB_GAIN_FALL_BLINKER_FRAMES].any()
  assert np.array_equal(a[t:t + 55, :3], b[t:t + 55, :3])


# ---- what is not a grab -------------------------------------------------------------------------------------------------------------

@pytest.mark.parametrize("h", [1, 2, 3, 4])
@pytest.mark.parametrize("sign", [-1.0, 1.0])
def test_a_road_shock_does_not_lower_the_hold(h, sign):
  """knocks of 430 that change sign every h frames, and one knock of h frames alone, in a bend at 80 km/h"""
  for tq in (lambda k: sign * 430.0 * (-1) ** (k // h) if k < 6 * h else 0.0, lambda k: sign * 340.0 if k < h else 0.0):
    a, b, cut = _pair(_grab(tq, v=80.0, wheel=-12.0, cmd=-14.0))
    assert not cut.any() and np.array_equal(a[:, :3], b[:, :3])


@pytest.mark.parametrize("v", [20.0, 30.0, 45.0, 59.0])
def test_the_bumps_of_a_resting_hand_do_not_pump_the_gain_in_the_city(v):
  """the case of Phase 43a: a light hand with 30 ms bumps of 200 above op's own effort, twice a second"""
  rows = _grab(lambda k: 290.0 if k % 50 < 3 else 120.0, n=550, v=v)
  a, b, cut = _pair(rows)
  assert not cut.any()


def test_a_long_knock_gets_the_gain_back_without_a_wait():
  a, b, cut = _pair(_grab(lambda k: 300.0 if k < 5 else 0.0, v=80.0, wheel=-12.0, cmd=-14.0))
  assert 0 < cut.sum() <= 14 and (b[:, 2] - a[:, 2]).max() <= 0.41
  # ... also where op's own effort in the bend reads above 120 before and after it
  a, b, cut = _pair([dict(x, tq=x['tq'] or 140.0) for x in _grab(lambda k: 300.0 if k < 5 else 0.0, v=80.0, wheel=-12.0, cmd=-14.0)])
  assert 0 < cut.sum() <= 14


def test_a_hand_on_ops_side_or_between_the_two_wheel_angles():
  assert not _pair(_grab(lambda k: -_push(300.0)(k)))[2].any()
  assert not _pair([dict(x, b=-3.0) for x in _grab(_push(300.0))])[2].any()    # against in one wheel frame only


# raw torque of a rough bend at 37 km/h with no hand on the wheel (drive c8): peaks of 465 / 347 / 365 with swings to -139 between
SHOCK = [-80, -128, -165, -190, -190, -196, -123, -8, -8, 254, 362, 441, 465, 437, 331, 218, 159, 122, 92, 66, 25, -18, -60, -87, -74, -8,
         54, 99, 133, 146, 118, 73, 10, -58, -93, -102, -76, -16, 56, 121, 158, 129, 37, -64, -139, -154, -123, -44, 75, 230, 323, 347, 305,
         208, 80, -42, -123, -114, -39, 201, 201, 319, 365, 334, 273, 180, 75, -36, -88, -65, -29, -7, -7, -5, -7, 3, 58, 58, 116, 123, 114,
         92, 92, 77, 71, 65, 72, 72, 88, 99, 108, 111, 106, 79, 52, 37, 35, 42, 42, 65, 61, 34]


def test_a_recorded_shock_that_swings_over_does_not_keep_the_cap():
  """the torque on the other side is no hand: 27 lowered frames and at most 0.30 (88 and 0.61 when it kept the cap)"""
  a, b, cut = _pair(_grab(lambda k: SHOCK[k] if k < len(SHOCK) else 0.0, n=420, v=37.0, wheel=-50.0, cmd=-51.5))
  assert 0 < cut.sum() <= 30 and (b[:, 2] - a[:, 2]).max() <= 0.31


def _runs(m):
  z = np.flatnonzero(np.diff(np.r_[0, m.astype(int), 0]))
  return zip(z[::2], z[1::2])


@pytest.mark.parametrize("v", [35.0, 63.0, 90.0, 110.0])
@pytest.mark.parametrize("peak,held", [(300.0, 15), (300.0, 40), (340.0, 15), (400.0, 60)])
def test_the_way_back_takes_at_most_0p2_s(v, peak, held):
  """Phase 150 on the message as shipped: HOLD_CLIMB_RETURN_FRAMES after the let-go it is the build's"""
  rows = _grab(_push(peak, stop=held), n=360, v=v, wheel=-12.0, cmd=-13.0)
  a, b, cut = _pair(rows)
  end = 150 + held
  assert cut[150:end].any() and not cut[end + P.HOLD_CLIMB_RETURN_FRAMES:].any()
  up = np.diff(a[:, 2]) - np.maximum(np.diff(b[:, 2]), 0.0)
  assert up.max() <= 1.0 / (P.HOLD_CLIMB_RETURN_FRAMES - 2) + 0.0041                     # no step: the gap over the frames left
  _, s = _run(rows, True)
  assert not [k for k in ccmod._P319_GGF if hasattr(s.cc, k)]


def test_lateral_off_leaves_nothing():
  _, s = _run(_grab(_push(300.0), n=240) + [dict(x, lat=False) for x in _grab(lambda k: 0.0, n=30)], True)
  assert not [k for k in ccmod._P319_GGF if hasattr(s.cc, k)]


def test_let_go_just_below_120_as_phase_154():
  """100 on the hand's side: let go after HOLD_CLIMB_RELEASE_FRAMES frames, back within 0.2 s of that"""
  a, b, cut = _pair(_grab(lambda k: 320.0 if k < 15 else 100.0, n=420, v=63.0, wheel=-12.0, cmd=-13.0))
  k = 165 + P.HOLD_CLIMB_RELEASE_FRAMES
  assert cut[k - 2] and np.all(np.diff(a[165:k - 1, 2]) <= P.ACIGAIN_RATE_UP_CAP_V[0] + 1e-9)
  assert not cut[k + P.HOLD_CLIMB_RETURN_FRAMES:].any()


@pytest.mark.parametrize("v", [35.0, 63.0, 90.0, 110.0])
@pytest.mark.parametrize("rest", [125.0, 150.0, 175.0])
def test_a_hand_that_eases_off_keeps_half_of_the_gain(v, rest):
  """Phase 154 on the message as shipped: a hold below the press flag is not held under 0.5 x the gain before it"""
  a, b, cut = _pair(_grab(lambda k: 320.0 if k < 15 else rest, n=700, v=v, wheel=-12.0, cmd=-13.0))
  half = P.HOLD_CLIMB_RATCHET_FLOOR * b[149, 2]
  k = 165 + P.GRAB_GAIN_FALL_WAIT_FRAMES
  assert a[k - 1, 2] < half - 0.1 and np.all(np.diff(a[165:k - 1, 2]) <= 1e-9)           # it waits: no climb into the easing hand
  assert np.all(np.diff(a[165:, 2]) <= P.ACIGAIN_RATE_UP_CAP_V[0] + 1e-9)
  g = a[k + 12:, 2]
  assert np.all(g >= np.minimum(half, b[k + 12:, 2]) - 0.0041) and np.all(np.diff(g) <= 1e-9)


@pytest.mark.parametrize("rest", [125.0, 175.0])
def test_a_hand_that_goes_over_to_ops_side_lets_the_cap_go(rest):
  a, b, cut = _pair(_grab(lambda k: 320.0 if k < 15 else -rest, n=420, v=63.0, wheel=-12.0, cmd=-13.0))
  assert cut[164] and not cut[165 + P.HOLD_CLIMB_RETURN_FRAMES:].any()


def test_a_light_torque_on_the_fuzzed_drives_is_not_held_below_half():
  """no press flag, raw 80-179 against op for a while: under half of the build's message only on the way there"""
  worst = 0
  for seed in range(10):
    rows = t217.fuzz(seed)
    a, b, cut = _pair(rows)
    t = np.abs([x['tq'] for x in rows])
    low = cut & (t < P.GRAB_GAIN_FALL_NM) & (a[:, 3] == 0) & (a[:, 2] < 0.5 * b[:, 2] - 0.0041)
    worst = max([worst] + [int(j - i) for i, j in _runs(low)])
  assert worst <= P.GRAB_GAIN_FALL_WAIT_FRAMES + 12


# ---- the clones ---------------------------------------------------------------------------------------------------------------------

def test_the_clones_do_not_run_or_see_it():
  _, s = _run(_grab(_push(300.0), n=170), True)
  cc = s.cc
  assert hasattr(cc, 'ggf_cap') and set(k for k in vars(cc) if k.startswith('ggf_')) <= ccmod._P319_GGF
  sh = cc._p145_clone('p138')
  assert not [k for k in vars(sh) if k.startswith('ggf_')] and cc._p145_same(sh)
  src = inspect.getsource(ccmod.CarController._grab_gain_fall)
  src += inspect.getsource(ccmod.CarController._grab_gain_keep)                 # (Phase 330, later: a pause of op, test_phase330.py)
  assert set(re.findall(r"ggf_[a-z]+", src)) == ccmod._P319_GGF


# ---- the closed loop, the tool, the documents -------------------------------------------------------------------------------------------

def test_closed_loop_the_wheel_and_the_gain_do_not_hunt_more(monkeypatch):
  tot = {}
  for on in (False, True):
    monkeypatch.setattr(P, 'GRAB_GAIN_FALL', on)
    for kind in ('rest', 'grab', 'shock'):
      r = [tool.loop(q, kind)[300:] for q in range(20)]
      tot[on, kind] = (sum(tool.turns(x[:, 1], .2) for x in r), sum(tool.turns(x[:, 0], .3) for x in r),
                       np.mean([np.abs(x[:, 0] - x[:, 2]).max() for x in r]))
  both = {(on, i): tot[on, 'rest'][i] + tot[on, 'grab'][i] for on in (False, True) for i in (0, 1)}
  assert both[True, 0] <= both[False, 0] and both[True, 1] <= 1.05 * both[False, 1]
  assert abs(tot[True, 'shock'][2] - tot[False, 'shock'][2]) < 0.1


def test_the_bench_tool():
  n = 1000
  d = dict(tq_s=np.zeros(n), ang=np.zeros(n), v=np.full(n, 60.0), pressed=np.zeros(n, bool), lb=np.zeros(n, bool), rb=np.zeros(n, bool), lcs=np.zeros(n),
           hand_flags=np.zeros(n, int), hod=np.full(n, 1), tx_step_active=np.full(n, 2), tx_step_gain=np.full(n, 0.5), tx_step_angle=np.full(n, 2.0),
           mdps_ang2_hold=np.full(n, 0.5))
  d['tq_s'][300:330] = -250.0
  d['tq_s'][700:703] = -250.0                                                  # a knock: no grab
  r, = tool.grabs(d)
  assert (r['k'], r['peak'], r['flag'], r['hand']) == (300, 1.0, None, True) and r['effort'] == pytest.approx(0.30)
  d['rb'][320:] = True
  assert tool.grabs(d) == []
  assert tool.turns(np.array([0, 1, 0, 0.05, 1.0]), 0.5) == 3


def test_docs():
  rd = lambda p: open(os.path.join(ROOT, p), encoding="utf-8").read()  # noqa: E731
  assert "`GRAB_GAIN_FALL = False`" in rd("tools/i6nv3_bench/STEERING_RULES.md")
  assert "Phase 319" in rd("CHANGELOG.md")[:2500]
  assert "§255 Phase 319" in rd("tools/i6nv3_bench/ROUTE8_REPORT.md")
  assert "phase319_grab.py" in rd("tools/i6nv3_bench/README.md")
