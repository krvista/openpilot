"""Phase 215 (report §240; owner's decision of 12-24): the raw-torque leg of the strict frame starts at RAW_PRESS_NM
(values.py), not at 120 Nm.

A strict frame is a frame in which the driver is pressing: the EPS press flag, driver_pressed, or raw |torque| at or above
a level with no flag (and not falling). In a strict frame the three aftermath caps (Phase 121 / 140 / 124) take the
message gain to 0 and the lane-change hold caps it at the ungated machine's cap (Phase 114). The third leg was 120 Nm: a
hand resting on the wheel, and a road pulse with nobody on it, are such frames. The level is now RAW_PRESS_NM. The two
flag legs, their thresholds (350 / 280 Nm, 5 frames; driver_pressed 230 / 250 Nm, 5 frames), the let-go detector of the
fast return (FAST_RETURN_NM), the message steps (zero offset, catch-up, lane share, pre-turn, pull-away) and the hold-climb
freeze keep their levels. Kill: RAW_PRESS_NM = 120.0 = the build before exactly (the digests below were made on it).

Comparison margin (owner's decision of 12-24): small differences are regarded as none - a frame counts as "more" only
beyond +0.08 gain or +0.20 gain x |bus - wheel|. 72 parts (1,081,986 frames, 76,505 flag frames) against the 120 Nm
rule: 4 flag frames with any excess (at most +0.056 gain, +0.14 gain x deg), 0 beyond the margin. The rigs below hold
the exact form on their own drives (no flag frame with more at all).

The rigs are those of test_phase207.py (the three windows, opened by writing the window counter) and test_phase114.py
(lane changes and junction turns with the blinker)."""
import contextlib
import hashlib
import os
import re

import numpy as np
import pytest

from phase_tests.harness import PRESS_DEBOUNCE_FRAMES, PRESS_THRESHOLD_NM, Sim
from phase_tests import test_phase114 as t114
from phase_tests import test_phase207 as t207
from opendbc.car.hyundai.values import CarControllerParams as P

KPH = 1 / 3.6
ROOT = os.path.normpath(os.path.join(os.path.dirname(__file__), ".."))
KILL = dict(RAW_PRESS_NM=120.0)
X = 180.0
AT = t207.AT
# sha256 of lc_trace() on the build before (no RAW_PRESS_NM): the kill reproduces it
LC_BASE_DIGEST = "b3c2a21f1c1c7c530ee93e54c701ac9062da46fd86f9256dcace03a35a6eaab9"


@contextlib.contextmanager
def cfg(**kw):
  keep = {k: getattr(P, k) for k in kw}
  for k, v in kw.items():
    setattr(P, k, v)
  try:
    yield
  finally:
    for k, v in keep.items():
      setattr(P, k, v)


def run(sc, **kw):
  """test_phase207.run with driver_pressed and the EPS flag of each frame: dict act, bus, g, msgs, caps, eps, dp"""
  tq = sc['tq']
  out = []
  with cfg(**kw):
    s = Sim()
    run_ = 0
    for k in range(len(tq)):
      t = float(tq[k])
      run_ = run_ + 1 if abs(t) > PRESS_THRESHOLD_NM else 0
      eps = bool(sc['pressed'][k]) if 'pressed' in sc else run_ >= PRESS_DEBOUNCE_FRAMES
      w = float(sc['wheel'][k]) if 'wheel' in sc else 1.0
      wip = bool(sc['wiper'][k]) if 'wiper' in sc else False
      if k in sc.get('open', {}):
        setattr(s.cc, sc['open'][k], 300)
      s.step(v=sc.get('v', 40.0) * KPH, tq=t, wheel=w, cmd=float(sc['cmd'][k]) if 'cmd' in sc else 3.0,
             mdps_angle_2=w + sc.get('b', 0.0), lat_active=True, cruise_enabled=True, lane_prob_min=1.0, pressed=eps,
             wiper=wip, wiper_mode=(2 if wip else None), mdps_zero_fast=(0.0, 0.0, 30))
      m, cc = s.lkas_alt(), s.cc
      out.append(dict(act=int(m['LKAS_ANGLE_ACTIVE']), bus=float(m['ADAS_StrAnglReqVal']),
                      g=float(m['ADAS_ACIAnglTqRedcGainVal']), msgs=repr(s.last_msgs),
                      caps=tuple(getattr(cc, c) for c in t207.CAPS), eps=eps, dp=bool(cc.driver_pressed), tq=abs(t)))
  return out


def lc_run(scen, n=1500, **kw):
  """test_phase114's drives as shipped (Phase 122 and the early yield on): per frame bus, g, flag, driver_pressed, torque"""
  out = []
  with cfg(**kw):
    s = Sim()
    for i in range(n):
      x = scen(i)
      eps = x['tq'] >= 300.0
      s.step(v=x['v'] * KPH, tq=x['tq'], wheel=x['wheel'], cmd=0.0, cruise_enabled=True, lfa_state=0, blinker=x['blinker'],
             pressed=eps)
      m = s.lkas_alt()
      out.append(dict(act=int(m['LKAS_ANGLE_ACTIVE']), bus=float(m['ADAS_StrAnglReqVal']),
                      g=float(m['ADAS_ACIAnglTqRedcGainVal']), msgs=repr(s.last_msgs), eps=eps, dp=bool(s.cc.driver_pressed),
                      tq=abs(x['tq']), tg=float(s.cc.lc_tg_cap)))
  return out


def lc_trace():
  h = hashlib.sha256()
  for sc in t114.SCEN:
    for r in lc_run(sc, **KILL):
      h.update(b"%d,%.4f,%.4f;" % (r['act'], r['bus'], r['g']))
  return h.hexdigest()


def heavy(sc, level):
  """the drive with every raw torque of 120 Nm up to `level` lifted to `level` + 5 (no frame is left between the old
  level and the new one)"""
  t = np.array(sc['tq'], float)
  m = (np.abs(t) >= 110.0) & (np.abs(t) < level + 5.0)
  t[m] = np.where(t[m] < 0, -(level + 5.0), level + 5.0)
  return dict(sc, tq=t)


def guided(scen, nm):
  """a test_phase114 drive with its 150 Nm guiding hand at nm"""
  def f(i):
    x = scen(i)
    return dict(x, tq=nm if x['tq'] == 150.0 else x['tq'])
  return f


def test_shipped_values():
  assert P.RAW_PRESS_NM == X
  assert P.FAST_RETURN_NM == 120.0 and P.FAST_RETURN_TOP_NM == 280.0 and P.LC_HOLD_TURN_STRICT_NM == 120.0
  assert P.FAST_RETURN_NM <= P.RAW_PRESS_NM < P.FAST_RETURN_TOP_NM
  # the flag legs: the EPS flag (350 Nm, 5 frames; release 280) and driver_pressed
  assert PRESS_THRESHOLD_NM == 350.0 and PRESS_DEBOUNCE_FRAMES == 5 and P.ACIGAIN_PRESS_RAW_NM == 350.0
  assert P.DRIVER_PRESSED_NM == 230.0 and P.DRIVER_PRESSED_RAW_NM == 250.0 and P.DRIVER_PRESSED_FRAMES == 5
  # the levels that are not the strict frame's stay
  assert P.CMD_CATCHUP_HARD_NM == 115.0 and P.LANE_AVOID_OFF_WIRE_HARD_NM == 115.0 and P.ANT_FIRM_RAW_NM == 120.0
  assert P.HOLD_CLIMB_NM == 150.0 and P.HOLD_CLIMB_RELEASE_NM == 120.0


@pytest.mark.usefixtures("before_phase325")   # (Phase 325, later: digests of an earlier build over drives with let-gos)
@pytest.mark.usefixtures("before_phase217")   # (Phase 217, later: the press floor held off - a digest / exact compare with an earlier build)
def test_kill_is_the_build_before():
  with cfg(**KILL):
    assert t207._trace() == t207.BASE_DIGEST      # the three windows, single pulses and four fuzz drives
  assert lc_trace() == LC_BASE_DIGEST             # the lane-change hold's strict cap


def test_one_constant_two_reads_and_no_new_state():
  def src(rel):
    with open(os.path.join(ROOT, rel), encoding="utf-8") as f:
      return f.read()
  cc = src("opendbc_repo/opendbc/car/hyundai/carcontroller.py")
  reads = [ln for ln in cc.split("\n") if "RAW_PRESS_NM" in ln and not ln.lstrip().startswith("#")]
  assert len(reads) == 2
  assert sum("_hand_strict = fr_grip or (_tqa >= CarControllerParams.RAW_PRESS_NM and not self.fr_falling)" in ln for ln in reads) == 1
  assert sum("strict = press or (a >= max(P.LC_HOLD_TURN_STRICT_NM, P.RAW_PRESS_NM)" in ln for ln in reads) == 1
  for ln in reads:
    assert "hod" not in ln.lower() and "self." not in ln.split("=", 1)[0]      # no hands-on signal, no controller state written
  assert "_hand_any = fr_grip or _tqa >= CarControllerParams.FAST_RETURN_NM" in cc   # the other hand tests keep their level
  assert "and (_tqa < CarControllerParams.FAST_RETURN_NM or self.fr_falling))" in cc  # the let-go detector too
  for rel in ("opendbc_repo/opendbc/car/hyundai/carstate.py", "opendbc_repo/opendbc/car/hyundai/hyundaicanfd.py",
              "openpilot/selfdrive/controls/controlsd.py", "openpilot/selfdrive/car/card.py"):
    assert "RAW_PRESS_NM" not in src(rel), rel
  a, b = run(t207.pulse("ap_after_left")), run(t207.pulse("ap_after_left"), **KILL)
  with cfg(**KILL):
    s0 = Sim()
  assert set(Sim().cc.__dict__) == set(s0.cc.__dict__) and len(a) == len(b)


@pytest.mark.parametrize("win", t207.WINDOWS)
def test_a_pulse_below_the_level_no_longer_cuts(win):
  i = t207.WINDOWS.index(win)
  on, off = run(t207.pulse(win)), run(t207.pulse(win), **KILL)       # one frame of 140 Nm, nobody on the wheel
  assert off[AT - 1]['g'] == 1.0 and off[AT]['g'] == 0.0 and off[AT]['caps'][i] is not None    # before: the cut
  assert all(r['caps'] == (None, None, None) for r in on)            # now: no cap of the three engages
  assert all(a['g'] >= b['g'] - 1e-9 for a, b in zip(on, off))
  assert not any(r['eps'] or r['dp'] for r in on)
  quiet = run(dict(t207.pulse(win), tq=np.zeros(len(on))))
  assert [r['caps'] for r in on] == [r['caps'] for r in quiet]
  # a hand resting just below the level through the whole window: none of the three caps
  rest = dict(t207.pulse(win), tq=np.r_[np.zeros(AT), np.full(200, -(X - 1.0))])
  assert all(r['caps'] == (None, None, None) for r in run(rest))
  assert any(r['caps'][i] is not None for r in run(rest, **KILL))


@pytest.mark.parametrize("win", t207.WINDOWS)
@pytest.mark.parametrize("nm", (X, X + 60.0, 279.0))
def test_at_and_above_the_level_the_cut_is_the_one_before(win, nm):
  i = t207.WINDOWS.index(win)
  on, off = run(t207.pulse(win, tq=-nm)), run(t207.pulse(win, tq=-nm), **KILL)
  assert [r['msgs'] for r in on] == [r['msgs'] for r in off]
  assert on[AT]['g'] == 0.0 and on[AT]['caps'][i] is not None


@pytest.mark.usefixtures("before_phase217")   # (Phase 217, later: the press floor held off - the rule this test pins: under a press no more gain, force or bus motion than the build before)
@pytest.mark.parametrize("win", t207.WINDOWS)
def test_flag_legs_cut_as_before(win):
  i = t207.WINDOWS.index(win)
  # the EPS flag with little torque on the wheel
  sc = t207.pulse(win, tq=0.0)
  sc['pressed'] = np.zeros(len(sc['tq']), bool)
  sc['pressed'][AT:AT + 3] = True
  sc['tq'][AT:AT + 3] = 40.0
  on, off = run(sc), run(sc, **KILL)
  assert [r['msgs'] for r in on] == [r['msgs'] for r in off]
  assert all(on[k]['g'] == 0.0 and on[k]['caps'][i] == 0.0 for k in range(AT, AT + 3))
  # driver_pressed without the EPS flag (450 Nm held, the flag input kept off)
  sc = t207.pulse(win, tq=-450.0, length=12)
  sc['pressed'] = np.zeros(len(sc['tq']), bool)
  on, off = run(sc), run(sc, **KILL)
  assert [r['msgs'] for r in on] == [r['msgs'] for r in off]
  assert any(r['dp'] for r in on) and not any(r['eps'] for r in on)
  assert all(r['g'] == 0.0 for r in on[AT:AT + 12])


@pytest.mark.parametrize("seed", range(8))
def test_fuzz_without_torque_between_the_levels_is_the_build_before(seed):
  # windows of the three kinds with pulses, ramps, steps, resting hands and flags; every torque of 120 Nm up to the
  # level lifted above it: flag frames, frames at or above the level and frames below 120 Nm are what they were
  sc = heavy(t207.fuzz(seed), X)
  on, off = run(sc), run(sc, **KILL)
  for k, (a, b) in enumerate(zip(on, off)):
    assert a['msgs'] == b['msgs'], (seed, k)
    assert a['caps'] == b['caps'], (seed, k)


@pytest.mark.usefixtures("before_phase217")   # (Phase 217, later: the press floor held off - the rule this test pins: under a press no more gain, force or bus motion than the build before)
@pytest.mark.parametrize("seed", range(8))
def test_fuzz_flag_frames_never_get_more(seed):
  sc = t207.fuzz(seed)
  on, off = run(sc), run(sc, **KILL)
  more = 0
  for k, (a, b) in enumerate(zip(on, off)):
    assert a['bus'] == b['bus'] and a['act'] == b['act'], (seed, k)          # the message gain only
    assert a['g'] >= b['g'] - 1e-9, (seed, k)                                # the level only gives gain back
    if a['eps'] or a['dp'] or b['dp'] or a['tq'] >= X:
      assert a['g'] <= b['g'] + 1e-9, (seed, k)                              # ... never in a flag frame or at the level
      if any(c is not None for c in b['caps']) and b['caps'] != a['caps']:
        assert all(x is None or x >= y - 1e-9 for x, y in zip(a['caps'], b['caps']) if y is not None)
    more += a['g'] > b['g'] + 1e-9
  assert more > 5                                                            # (the drives do hold torque between the levels)


def test_lane_change_hold_flag_frames_and_the_hand_between_the_levels():
  for scen in t114.SCEN:
    on, off = lc_run(scen), lc_run(scen, **KILL)
    assert [(r['bus'], r['act']) for r in on] == [(r['bus'], r['act']) for r in off]
    for k, (a, b) in enumerate(zip(on, off)):
      assert a['g'] >= b['g'] - 1e-9, (scen.__name__, k)
      if a['eps'] or a['dp'] or b['dp']:
        assert a['g'] <= b['g'] + 1e-9, (scen.__name__, k)                   # press frames: never above the build before
    # the guiding hand at or above the level: the build before, frame for frame
    hv = guided(scen, X + 20.0)
    assert [r['msgs'] for r in lc_run(hv)] == [r['msgs'] for r in lc_run(hv, **KILL)]
  # the junction turn: the hand guides at 150 Nm after the push; the strict cap no longer follows the ungated machine
  on, off = lc_run(t114.junction_turn), lc_run(t114.junction_turn, **KILL)
  k = [i for i in range(len(on)) if on[i]['tq'] == 150.0] or [i for i in range(len(on)) if 120.0 <= on[i]['tq'] < X]
  if k:
    assert all(on[i]['tg'] >= off[i]['tg'] - 1e-9 for i in k)


def test_documents():
  def src(rel):
    with open(os.path.join(ROOT, rel), encoding="utf-8") as f:
      return f.read()
  rules, log, rep = src("tools/i6nv3_bench/STEERING_RULES.md"), src("CHANGELOG.md"), src("tools/i6nv3_bench/ROUTE8_REPORT.md")
  assert "`RAW_PRESS_NM = 120.0`" in rules and "Phase 215" in rules
  assert "Phase 215" in log and "RAW_PRESS_NM" in log
  assert "## §240 " in rep and "RAW_PRESS_NM" in rep
  # the comparison margin (owner, 12-24) and the 72-part ledger are stated in the rules and the report
  assert "+0.08" in rules and "+0.20" in rules and "비교의 여유 (소유자 결정 12-24)" in rules
  assert "76,505" in rep and "+0.056" in rep and "+0.08" in rep and "+0.20" in rep
  assert "+0.08" in log and "76,505" in log
  assert re.search(r"RAW_PRESS_NM\s+= %.1f" % X, src("opendbc_repo/opendbc/car/hyundai/values.py"))
