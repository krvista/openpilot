"""Phase 162 (report §199): trend catch-up - one 0.1-deg step on the bus angle on a confirmed trend of the band output.

The Phase 12b / 32 / 100 band (values.py CMD_HYSTERESIS_V) is a backlash around the LAST SENT value, not a dead zone at
the steering centre: on a monotonic move the sent angle follows the request one band width behind, on straights and in
corners alike. Phase 162 leaves the band state and the whole controller chain as they are, reads the band output's own
motion (0.3 deg one way, for 0.3 s, outside the centre region, 45 km/h and above, no hand) and puts one grid step on the
bus angle in the trend direction as the last post-step on the message (carcontroller._cmd_catchup / _cmd_catchup_bus).
Everything before that step is the build with the switch off, so a hard hand frame (EPS flag, driver_pressed, raw
|torque| >= CMD_CATCHUP_HARD_NM) carries at most that build's gain and gain x |bus - wheel|.
Kill: CMD_CATCHUP = False (messages and controller state of the build before, frame for frame)."""
import hashlib
import types

import numpy as np
import pytest

import phase_tests.test_invariants as inv
from phase_tests.harness import Sim
from phase_tests.test_phase75 import panda   # noqa: F401 - the temp-dir build of the panda safety code
from phase_tests.test_phase148 import KPH, cfg, src
from phase_tests.test_phase155 import fuzz as fuzz155
from opendbc.car.hyundai import carcontroller as ccmod
from opendbc.car.hyundai.values import CarControllerParams as P
from opendbc.car.lateral import get_max_angle_delta_vm

# the state Phase 162 adds (left out of the kill digest: it does not exist in the build before)
NEW = ('cmd_lead', 'cmd_trend_dir', 'cmd_trend_deg', 'cmd_trend_frames', 'cmd_lead_quiet', 'cmd_trend_w',
       'cc_qw', 'cc_wire_last_c', 'cc_q', 'cc_bus_last_c', 'cc_gain_cap', 'cc_hold', 'cc_active', 'cc_lag')
# state Phase 170 removed (constant at the shipped switches): left out so the digest compares across that removal
P170_REMOVED = ("lfa_handoff", "lfa_handoff_tries", "lfa_handoff_done", "wiper_stale_frames", "parking_cruise_frames")
# sha256 of _kill_trace() on the build this phase ships in, without this phase (Phase 172 in): the same value as the
# switch-off run of this build. With Phase 172's switch off too, the build is the road build d2e16f2463
# (test_phase172.test_both_kills_are_the_road_build).
KILL_DIGEST = "8631881ef2aa3e4505b670c52e4bd52a9d25e83b19523599ce4ec477f327bb58"
STRICT_NM = 120.0   # values.py FAST_RETURN_NM
PRE = 40            # lateral-off frames at the start of a scripted scenario


# ====================================================================== scenarios and the runner
def ramp(v_kph=80.0, n=900, start=300, end=700, base=2.0, rate=1.5, lag=0.1):
  """a corner entry: the request holds `base` deg, ramps at `rate` deg/s from frame `start` to `end`, then holds; the
  wheel follows the request with a first-order lag (the same wheel in every run: open loop). Lateral comes on at frame
  PRE, as on the road: while it is off the band follows the request, so the engagement itself is no move of the band."""
  cmd = np.full(n, base)
  for k in range(start, n):
    cmd[k] = cmd[k - 1] + (rate * 0.01 if k < end else 0.0)
  wheel = np.empty(n)
  wheel[0] = base
  for k in range(1, n):
    wheel[k] = wheel[k - 1] + lag * (cmd[k - 1] - wheel[k - 1])
  return dict(v=v_kph, cmd=cmd, wheel=wheel, tq=np.zeros(n), lat=np.arange(n) >= PRE)


def hand(sc, at, tq=0.0, length=80, flag=False, wheel='lag', rev=False):
  """a hand arrives at frame `at`: raw torque steps to `tq` within that frame (or the EPS flag alone is forced);
  wheel 'hold' = it stops where it is, 'push' = the hand takes it 0.5 deg past the request; rev = the request drops by
  3 deg in the arrival frame (the wire then slews back while the step has to come off)"""
  sc = {k: (v.copy() if isinstance(v, np.ndarray) else v) for k, v in sc.items()}
  n = len(sc['tq'])
  b = min(at + length, n)
  sc['tq'][at:b] = tq
  if flag:
    sc['pressed'] = np.zeros(n, bool)
    sc['pressed'][at:b] = True
  if rev:
    sc['cmd'][at:] -= 3.0
  if wheel == 'hold':
    sc['wheel'][at:] = sc['wheel'][at]
  elif wheel == 'push':
    for k in range(at, n):
      sc['wheel'][k] = sc['wheel'][k - 1] + 0.2 * (sc['cmd'][k] + 0.5 - sc['wheel'][k - 1])
  return sc


def run(sc, on=True, b=0.0, c=None, state=None):
  """per frame (active, bus angle, message gain, step q, driver_pressed, fr_falling, lag flag, zero-offset shift);
  STEERING_ANGLE_2 = wheel + b, c = the learned MDPS zero offset fed (None: not fed). The switch is set for this run only."""
  rows = []
  with cfg(CMD_CATCHUP=on):
    s = Sim()
    for k in range(len(sc['cmd'])):
      w = float(sc['wheel'][k])
      kw = dict(v=sc['v'] * KPH, tq=float(sc['tq'][k]), wheel=w, cmd=float(sc['cmd'][k]), mdps_angle_2=w + b,
                lat_active=bool(sc['lat'][k]), cruise_enabled=True, lane_prob_min=1.0)
      for name in ('pressed', 'blinker', 'wiper', 'lfa_state', 'tx_rejected'):
        if name in sc:
          kw[name] = sc[name][k].item() if hasattr(sc[name][k], 'item') else sc[name][k]
      if 'wiper' in sc:
        kw['wiper_mode'] = int(bool(sc['wiper'][k]))
      if c is not None:
        cc_ = float(sc['c'][k]) if 'c' in sc else float(c)
        kw['mdps_zero_fast'] = (cc_, cc_, 30)
      s.step(**kw)
      m, cc = s.lkas_alt(), s.cc
      rows.append((int(m['LKAS_ANGLE_ACTIVE']), float(m['ADAS_StrAnglReqVal']), float(m['ADAS_ACIAnglTqRedcGainVal']),
                   int(getattr(cc, 'cc_q', 0)), bool(cc.driver_pressed), bool(cc.fr_falling), bool(getattr(cc, 'cc_lag', False)),
                   int(cc.mzc_bus_c)))
      if state is not None:
        state(k, s)
  return rows


def both(sc, b=0.0, c=None):
  return run(sc, True, b, c), run(sc, False, b, c)


def msgs(rows):
  return [r[:3] for r in rows]


def check(new, kill, sc, b=0.0):
  """Every frame: the same activity and zero-offset shift, |step| <= one grid step, the gain never above the kill
  run's, no wire step (without the zero-offset shift the bus never moves more in one frame than the wire does, or 0.1
  deg) and the panda's own window. Strict frames
  (EPS flag, driver_pressed in either run, raw |torque| >= 120 Nm not falling): gain and gain x |bus - wheel| not above
  the kill run's, in both angle frames (steeringAngleDeg and STEERING_ANGLE_2). Returns (strict frames, frames with a
  step, hard frames the window could not clear)."""
  cc = Sim().cc
  vg = max(sc['v'] * KPH - 1.0, 1.0)
  dlim = int(min(get_max_angle_delta_vm(vg, cc.BASELINE_VM, cc.params), cc.params.ANGLE_LIMITS.MAX_ANGLE_RATE) * 10) + 1
  rej = sc.get('tx_rejected')
  n_strict = n_q = n_lag = 0
  for k in range(len(new)):
    a, bus, g, q, dp, ff, lag, kz = new[k]
    a0, bus0, g0, _, dp0, ff0, _, kz0 = kill[k]
    assert a == a0 and kz == kz0, k
    if a != 2:
      assert (bus, g) == (bus0, g0) and q == 0, k                         # passive frames: the kill run's message
      continue
    d = round((bus - bus0) * 10)
    assert abs(d) <= 1 and d == q, (k, d, q)
    assert g <= g0 + 1e-9, (k, g, g0)
    n_q += d != 0
    n_lag += lag
    if k and new[k - 1][0] == 2 and not (rej is not None and rej[k]):
      st, st0 = abs(round(bus * 10) - round(new[k - 1][1] * 10)), abs(round(bus0 * 10) - round(kill[k - 1][1] * 10))
      if kz == 0 and new[k - 1][7] == 0:
        assert st <= max(st0, 1), (k, st, st0)                             # no wire step
      assert st <= max(dlim, st0), (k, st, dlim)                           # the panda window
    tq, wh = abs(float(sc['tq'][k])), float(sc['wheel'][k])
    pressed = bool(sc['pressed'][k]) if 'pressed' in sc else False
    eps = pressed or (k >= 4 and all(abs(float(sc['tq'][j])) > 350.0 for j in range(k - 4, k + 1)))
    if eps or dp or dp0 or (tq >= STRICT_NM and not (ff and ff0)):
      n_strict += 1
      for W in (wh, wh + b):
        assert g * abs(bus - W) <= g0 * abs(bus0 - W) + 1e-6, (k, W, g, bus, g0, bus0)
  return n_strict, n_q, n_lag


def _reversals(x):
  d = np.sign(np.diff(np.round(np.asarray(x) * 10)))
  d = d[d != 0]
  return int((d[1:] != d[:-1]).sum())


# ====================================================================== 1. constants
def test_constants():
  assert P.CMD_CATCHUP is True
  assert (P.CMD_CATCHUP_D0_DEG, P.CMD_CATCHUP_MIN_FRAMES, P.CMD_CATCHUP_KAPPA) == (0.3, 30, 1.0)
  assert (P.CMD_CATCHUP_UP_DPS, P.CMD_CATCHUP_DOWN_DPS) == (1.0, 2.0)
  assert P.CMD_CATCHUP_SPEEDS_MS == (12.5, 14.0) and P.CMD_CATCHUP_CENTRE_ALAT == (0.15, 0.35)
  assert (P.CMD_CATCHUP_SOFT_NM, P.CMD_CATCHUP_HARD_NM, P.CMD_CATCHUP_QUIET_FRAMES) == (90.0, 115.0, 30)
  assert P.CMD_CATCHUP_Q_ON_DEG == 0.05
  # every strict frame (raw >= FAST_RETURN_NM) is a hard frame of the step, whatever the rising / steady test says
  assert P.CMD_CATCHUP_HARD_NM < P.FAST_RETURN_NM == STRICT_NM and P.CMD_CATCHUP_SOFT_NM <= P.CMD_CATCHUP_HARD_NM
  v = src("opendbc_repo/opendbc/car/hyundai/values.py")
  assert "assert CarControllerParams.CMD_CATCHUP_HARD_NM < CarControllerParams.FAST_RETURN_NM" in v
  assert "assert CarControllerParams.CMD_CATCHUP_SOFT_NM <= CarControllerParams.CMD_CATCHUP_HARD_NM" in v
  # the band and the press thresholds are not touched
  assert list(P.CMD_HYSTERESIS_V) == [0.50, 0.15, 0.15, 0.10] and list(P.CMD_HYSTERESIS_SPEEDS_MS) == [7.0, 12.0, 19.44, 22.22]
  assert P.ACIGAIN_PRESS_RAW_NM == 350.0 and P.FAST_RETURN_TOP_NM == 280.0 and P.DRIVER_PRESSED_FRAMES == 5
  assert set(NEW) == set(ccmod._P162_CC)


# ====================================================================== 2. kill switch
def _kill_scenarios():
  rng = np.random.default_rng(162)
  n = 1500
  straight = dict(v=100.0, cmd=np.cumsum(rng.normal(0, 0.01, n)).clip(-0.4, 0.4), wheel=np.zeros(n), tq=np.zeros(n),
                  lat=np.ones(n, bool))
  lat = np.arange(900) >= PRE
  lat[500:560] = False
  return [(ramp(), 0.0, None), (ramp(v_kph=100.0, rate=-2.0, base=-1.5), 0.3, 0.3), (straight, 0.0, None),
          (hand(ramp(), 520, tq=300.0), 0.0, None), (hand(ramp(), 600, flag=True, wheel='hold', rev=True), -0.5, -0.5),
          (dict(ramp(), lat=lat), 0.0, None), (fuzz155(1), 0.8, 0.8), (fuzz155(7, b=-0.6), -0.6, -0.6)]


def _kill_trace():
  """sha256 over every message and every plain controller attribute (the Phase 162 ones and the state Phase 170 removed
  left out) per frame, with the switch off. Runs on a build without this phase as it is (the switch does not exist
  there)."""
  h = hashlib.sha256()

  def state(k, s):
    for m in s.last_msgs:
      h.update(repr((m[0], m[1], sorted(m[2].items()))).encode())
    h.update(repr(sorted((a, v) for a, v in vars(s.cc).items()
                         if a not in NEW and a not in P170_REMOVED and not a.startswith(('ay_', 'la_', 'pcr_', 'pto_'))
                         and a not in getattr(ccmod, '_P204_HCC', ())   # (Phase 204, later: its own four names)
                         and (v is None or isinstance(v, (bool, int, float, str)))
                         )).encode())
  for sc, b, c in _kill_scenarios():
    run(sc, on=False, b=b, c=c, state=state)
  return h.hexdigest()


@pytest.fixture
def _before_phase203():
  """the digest of test_kill_is_the_build_before and the strict-frame comparison of test_fuzz_strict_frames (the builds with and
  without the trend catch-up step) are those of the build before Phase 203 (within 2 s of a press the message gain goes to 0
  while the chain's angle and the angle sent stand a degree or more beyond the wheel; the angle is not the same in the two
  builds of the fuzz test, so the build without the step can be at 0 where the other keeps its own gain): held off on
  these tests, its own tests are in test_phase203.py"""
  saved = P.PULL_AWAY_CUT
  P.PULL_AWAY_CUT = False
  yield
  P.PULL_AWAY_CUT = saved


@pytest.mark.usefixtures("before_phase350")   # (Phase 350, later: digests of an earlier build over drives with sudden grabs)
@pytest.mark.usefixtures("before_phase264")   # (Phase 264, later: a digest over every attribute of an earlier build)
@pytest.mark.usefixtures("before_phase217")   # (Phase 217, later: the press floor held off - a digest / exact compare with an earlier build)
@pytest.mark.usefixtures("_before_phase203")
@pytest.mark.usefixtures("before_phase204")   # (Phase 204, later: the count-form freeze cap held off)
@pytest.mark.usefixtures("_before_phase213")   # (Phase 213, later: the digest is of a build whose 60 Nm hand frames carry the cut)
@pytest.mark.usefixtures("before_phase207")   # (Phase 207, later: its log bit in mdps_zero_flags and the attribute behind it held off)
def test_kill_is_the_build_before(monkeypatch):
  monkeypatch.setattr(P, "ACCEL_YIELD_CURVE_KEEP", False)   # Phase 176 (later in the same build; its state ay_* left out)
  monkeypatch.setattr(P, "LANE_AVOID_RELEASE_OFF_WIRE", False)   # Phase 183 (later in the same build; its state la_* left out)
  monkeypatch.setattr(P, "POST_STEP_CUT_RISE", 0.0)         # Phase 184 (later; its state pcr_* left out)
  monkeypatch.setattr(P, "CORNER_PRETURN_OFF_WIRE", False)  # Phase 182 (later in the same build; its state pto_* left out)
  assert _kill_trace() == KILL_DIGEST
  # ... and the scenarios of that digest do use the step when it is on
  assert sum(sum(r[3] != 0 for r in run(sc, True, b, c)) for sc, b, c in _kill_scenarios()[:2]) > 300


def test_kill_never_runs_the_trend_and_leaves_the_new_state_alone(monkeypatch):
  """with the switch off the trend function is never entered and every attribute Phase 162 adds keeps the value
  __init__ gave it, on the controller and on its Phase 145 clones, in every frame of the kill scenarios (the kill digest
  leaves those attributes out, so it cannot see this)"""
  calls = []
  real = ccmod.CarController._cmd_catchup
  monkeypatch.setattr(ccmod.CarController, "_cmd_catchup", lambda self, *a, **k: (calls.append(1), real(self, *a, **k))[1])
  init = {a: getattr(Sim().cc, a) for a in NEW}
  frames = [0]

  def state(k, s):
    frames[0] += 1
    for c in (s.cc, s.cc.p138_shadow):
      if c is not None:
        assert {a: getattr(c, a) for a in NEW} == init, k
  for sc, b, c in _kill_scenarios():
    run(sc, on=False, b=b, c=c, state=state)
  assert not calls and frames[0] > 8000
  run(_kill_scenarios()[0][0], on=True)
  assert len(calls) > 800                                                  # (the same scenario with the switch on does call it)


def _stepped(last=21, k=0):
  """a controller whose last frame sent `last` (CAN units) with the step +1 on it (and a zero-offset shift k)"""
  cc = Sim().cc
  cc.cc_qw, cc.cc_wire_last_c, cc.cc_q, cc.cc_bus_last_c = 1, last - k, 1, last
  return cc


def test_kill_and_clone_return_the_message_untouched():
  """the bus step itself: with the switch off, or in a Phase 145 clone, the inputs come back and no state is written,
  even with a lead and a step left in the state"""
  cs = types.SimpleNamespace(out=types.SimpleNamespace(leftBlinker=False, rightBlinker=False), tx_rejected=False)
  for kind, on in ((None, False), ('p138', True), ('dry', True)):
    cc = _stepped()
    cc.p145_kind, cc.cmd_lead = kind, 0.1
    with cfg(CMD_CATCHUP=on):
      assert cc._cmd_catchup_bus(cs, 0.5, 2.0, 0.5, 2.0, 1.0, 1.0, (20, 900, 20), True, 300.0, True, False) == (0.5, 2.0)
    assert (cc.cmd_lead, cc.cc_q, cc.cc_bus_last_c, cc.cc_active, cc.cc_lag, cc.cc_gain_cap) == (0.1, 1, 21, False, False, None)
    assert (cc.cc_qw, cc.cc_wire_last_c) == (1, 21)
  cc = _stepped()                                                         # (the same call with the switch on does act)
  cc.cmd_lead = 0.1
  assert cc._cmd_catchup_bus(cs, 0.5, 2.0, 0.5, 2.0, 1.0, 1.0, (20, 900, 20), True, 300.0, True, False) == (0.5, 2.0)
  assert (cc.cmd_lead, cc.cc_q, cc.cc_bus_last_c, cc.cc_qw, cc.cc_wire_last_c) == (0.0, 0, 20, 0, 20)


# ====================================================================== 3. corner response
@pytest.mark.parametrize("v_kph,rate", [(80.0, 1.5), (100.0, 1.5), (80.0, -1.5), (60.0, 3.0)])
def test_corner_ramp_is_one_grid_step_nearer_the_request(v_kph, rate):
  sc = ramp(v_kph=v_kph, rate=rate, base=2.0 if rate > 0 else -2.0)
  new, kill = both(sc)
  n_strict, n_q, n_lag = check(new, kill, sc)
  assert n_strict == 0 and n_lag == 0
  bus, bus0, cmd = np.array([r[1] for r in new]), np.array([r[1] for r in kill]), sc['cmd']
  moving = int(np.flatnonzero(np.abs(np.diff(bus0)) > 0.05)[0]) + 1         # the band output starts moving
  assert 300 <= moving <= 320
  q = np.round((bus - bus0) * 10) * np.sign(rate)
  assert (q[:moving + 30] == 0).all()                                      # not before 0.3 s of trend
  on = int(np.flatnonzero(q)[0])
  assert on - moving <= 50                                                 # at most 0.5 s after it started moving
  assert (q[on:] == 1).all()                                               # ... until the ramp ends, and on the hold after it
  assert (np.abs(bus - cmd) <= np.abs(bus0 - cmd) + 1e-6).all()            # never further from the request
  assert np.abs(bus0[on:] - cmd[on:]).mean() - np.abs(bus[on:] - cmd[on:]).mean() > 0.06
  assert [r[2] for r in new] == [r[2] for r in kill]                       # the message gain is the kill run's


def test_reversal_takes_the_step_off_within_75_ms():
  """the request turns back: the band output turns, and the step leaves the bus within 75 ms of that, before the
  wire's own first step back (no waiting here: the quiet removal only waits while the band output still points the
  step's way). The turn costs no reversal the kill run does not have."""
  sc = ramp()
  sc['cmd'][760:] = sc['cmd'][759] - 0.015 * np.arange(1, 141)             # the request turns back at 1.5 deg/s
  for k in range(1, 900):
    sc['wheel'][k] = sc['wheel'][k - 1] + 0.1 * (sc['cmd'][k - 1] - sc['wheel'][k - 1])
  new, kill = both(sc)
  check(new, kill, sc)
  bus0 = np.array([r[1] for r in kill])
  back = 760 + int(np.flatnonzero(np.diff(bus0[760:]) < -0.05)[0]) + 1      # the kill run's wire makes its first step back
  q = np.array([r[3] for r in new])
  assert (q[700:766] == 1).all()                                           # the band still absorbs the turn: the step stays
  off = 760 + int(np.flatnonzero(q[760:] == 0)[0])
  assert back - 8 <= off <= back and (q[off:back + 30] == 0).all()         # off within 75 ms of the band output turning
  assert (q[back + 60:] == -1).any()                                       # and the new trend gets its own step later
  bus = np.array([r[1] for r in new])
  assert _reversals(bus[650:back + 40]) == _reversals(bus0[650:back + 40]) == 1
  with cfg(CMD_CATCHUP_HOLD_FRAMES=0):                                     # the wait plays no part here
    assert msgs(run(sc)) == msgs(new)


# ====================================================================== 4. mid-corner absorption
@pytest.mark.parametrize("v_kph,hz,amp", [(60.0, 1.0, 0.2), (80.0, 1.0, 0.2), (60.0, 2.0, 0.5), (80.0, 2.0, 0.5)])
def test_mid_corner_swings_are_absorbed_as_before(v_kph, hz, amp):
  """a held 3 deg corner with a plan swing on it. 1 Hz +-0.2 deg: the band output moves less than CMD_CATCHUP_D0_DEG per
  half swing. 2 Hz +-0.5 deg: it moves 0.7-0.8 deg per half swing but turns every 0.25 s (< CMD_CATCHUP_MIN_FRAMES).
  Neither is a trend: the messages are the kill run's, so the sent-angle reversals are too."""
  n = 1500
  t = np.arange(n) * 0.01
  cmd = 3.0 + np.where(t >= 3.0, amp * np.sin(2 * np.pi * hz * (t - 3.0)), 0.0)
  sc = dict(v=v_kph, cmd=cmd, wheel=np.full(n, 3.0), tq=np.zeros(n), lat=np.arange(n) >= PRE)
  new, kill = both(sc)
  assert msgs(new) == msgs(kill)
  assert _reversals([r[1] for r in new]) == _reversals([r[1] for r in kill]) > 10


@pytest.mark.parametrize("v_kph,hz,amp,share,lag_ms", [(60.0, 1.0, 0.5, (0.35, 0.45), (5, 12)), (60.0, 1.0, 0.75, (0.35, 0.45), (2, 7)),
                                                       (80.0, 1.0, 0.5, (0.35, 0.45), (3, 8)), (80.0, 0.5, 0.4, (0.65, 0.80), (-22, -12))])
def test_slower_or_wider_swings_are_trends_and_what_that_costs(v_kph, hz, amp, share, lag_ms):
  """NOT absorbed: a swing whose half period is longer than CMD_CATCHUP_MIN_FRAMES and whose band output travels more
  than CMD_CATCHUP_D0_DEG per half swing is a confirmed trend at the end of every half swing, so the step goes on
  there and comes off when the wire turns. Pinned, hands off, held 3 deg corner: the step is on the bus for 35-45 % of
  the frames at 1 Hz (65-80 % at 0.5 Hz); the sent swing grows by exactly one grid step each side, up to the request's
  own swing and never beyond its peaks; no reversal is added; at 1 Hz the sent fundamental is 2-12 ms LATER than the
  kill run's (the step sits on the peaks), at 0.5 Hz 12-22 ms earlier."""
  n = 2300
  t = np.arange(n) * 0.01
  cmd = 3.0 + np.where(t >= 3.0, amp * np.sin(2 * np.pi * hz * (t - 3.0)), 0.0)
  sc = dict(v=v_kph, cmd=cmd, wheel=np.full(n, 3.0), tq=np.zeros(n), lat=np.arange(n) >= PRE)
  new, kill = both(sc)
  check(new, kill, sc)
  per = int(round(100 / hz))
  sl = slice(500, 500 + ((n - 500) // per) * per)
  bus, bus0, q = np.array([r[1] for r in new])[sl], np.array([r[1] for r in kill])[sl], np.array([r[3] for r in new])[sl]
  assert share[0] < (q != 0).mean() < share[1]
  assert np.ptp(bus) == pytest.approx(np.ptp(bus0) + 0.2) and np.ptp(bus) <= np.ptp(cmd[sl]) + 1e-6
  assert bus.max() <= cmd[sl].max() + 1e-6 and bus.min() >= cmd[sl].min() - 1e-6
  assert _reversals(bus) == _reversals(bus0)
  k = np.arange(len(bus)) * 0.01
  ph = [np.angle(np.mean((x - x.mean()) * np.exp(-2j * np.pi * hz * k))) for x in (bus0, bus)]
  later = (ph[0] - ph[1]) / (2 * np.pi * hz) * 1000.0                      # ms the new run's fundamental is behind the kill run's
  assert lag_ms[0] <= later <= lag_ms[1], later


# ====================================================================== 4b. quiet removal
def test_quiet_removal_waits_for_the_wire():
  """a step that should come off (the lead is gone: soft hand, the band output turned, ...) outside the centre region,
  the bus stage called directly, hands off, wheel below the wire"""
  gov = (20, 900, 100)
  N = P.CMD_CATCHUP_HOLD_FRAMES
  assert N == 30

  def start(w=1.0):
    cc = _stepped(101)                                                     # sent last: wire 10.0 + the step
    _trend(cc, lead=0.0)
    cc.cmd_trend_w = w
    return cc

  def call(cc, wire, grip=False, tq=0.0, cs=None):
    return cc._cmd_catchup_bus(cs or _cs(), 0.5, wire, 0.5, wire, 9.0, 9.0, gov, grip, tq, True, False)
  # the wire stands still: the step waits, at most N frames, then comes off (the bus moves one step back)
  cc = start()
  for k in range(N):
    assert call(cc, 10.0) == (0.5, 10.1) and cc.cc_hold == k + 1
  assert call(cc, 10.0) == (0.5, 10.0) and (cc.cc_q, cc.cc_qw, cc.cc_hold) == (0, 0, 0)
  # the wire moves one step on in the step's direction: absorbed - the bus stays where it was
  cc = start()
  call(cc, 10.0)
  assert call(cc, 10.1) == (0.5, 10.1) and (cc.cc_q, cc.cc_qw, cc.cc_hold) == (0, 0, 0)
  # the wire turns: the step stays for that frame (no wire step) and comes off in the next frame the wire stands still
  cc = start()
  assert call(cc, 9.9) == (0.5, 10.0) and (cc.cc_q, cc.cc_hold) == (1, N)
  assert call(cc, 9.9) == (0.5, 9.9) and (cc.cc_q, cc.cc_hold) == (0, 0)
  # the lead comes back while it waits: the step simply stays and the wait is over
  cc = start()
  call(cc, 10.0)
  cc.cmd_lead = 0.1
  assert call(cc, 10.0) == (0.5, 10.1) and (cc.cc_q, cc.cc_hold) == (1, 0)
  # no wait: a hard hand (off in that frame), a gate, the centre region or its fade (weight below 1), the limit at 0,
  # and a band output that has itself turned (the request is coming back)
  for kw, w, n, d in ((dict(tq=P.CMD_CATCHUP_HARD_NM), 1.0, N, 1), (dict(grip=True), 1.0, N, 1), (dict(cs=_cs(left=True)), 1.0, N, 1),
                      ({}, 0.99, N, 1), ({}, 0.0, N, 1), ({}, 1.0, 0, 1), ({}, 1.0, N, -1)):
    cc = start(w)
    cc.cmd_trend_dir = d
    with cfg(CMD_CATCHUP_HOLD_FRAMES=n):
      assert call(cc, 10.0, **kw) == (0.5, 10.0) and (cc.cc_q, cc.cc_hold) == (0, 0), (kw, w, n, d)
  # a soft hand (raw 90-115 Nm) does wait: it is not a hard frame
  cc = start()
  assert call(cc, 10.0, tq=P.CMD_CATCHUP_HARD_NM - 1.0) == (0.5, 10.1) and cc.cc_hold == 1


def test_soft_hand_in_mid_trend_takes_the_step_off_without_a_step_back():
  """raw 100 Nm arrives in the middle of the corner ramp: the lead goes to 0, and the step leaves the bus in the frame
  the wire makes its next step up the ramp - the bus angle never moves back. Without the wait (limit 0) it steps back
  once against the ramp. Then a hard hand during a wait: off in that frame."""
  sc = hand(ramp(), 520, tq=100.0, length=100)
  new, kill = both(sc)
  check(new, kill, sc)
  bus, q = np.round(np.array([r[1] for r in new]) * 10), np.array([r[3] for r in new])
  assert q[519] == 1 and (q[535:620] == 0).all()
  assert (np.diff(bus[480:700]) >= 0).all()
  with cfg(CMD_CATCHUP_HOLD_FRAMES=0):
    old = run(sc)
  assert (np.diff(np.round(np.array([r[1] for r in old]) * 10)[480:700]) < 0).sum() == 1
  # on the hold after the ramp the wire stands still: a soft hand at 760 leaves the step waiting, 250 Nm at 770 takes it
  # off in that frame (the wheel is held below the wire)
  sc = hand(hand(ramp(), 760, tq=100.0, length=10), 770, tq=250.0, length=60, wheel='hold')
  sc['wheel'][770:] = sc['cmd'][770] - 1.0
  new, kill = both(sc)
  check(new, kill, sc)
  q = [r[3] for r in new]
  assert q[759] == 1 and all(x == 1 for x in q[760:770]) and q[770] == 0


# ====================================================================== 5. straights
@pytest.mark.parametrize("v_kph", [60.0, 100.0, 120.0])
def test_straight_wander_is_identical(v_kph):
  """60 s of request wander inside 0.15 m/s2 (the centre region): every message is the kill run's"""
  cc = Sim().cc
  v = v_kph * KPH
  lim = abs(float(np.degrees(cc.VM.get_steer_from_curvature(0.14 / v ** 2, v, 0.0))))
  rng = np.random.default_rng(int(v_kph))
  n = 6000
  t = np.arange(n) * 0.01
  cmd = lim * np.sin(2 * np.pi * t / 23.0) * 0.6 + lim * 0.35 * np.sin(2 * np.pi * t / 3.1) + rng.normal(0, 0.02 * lim, n)
  cmd = np.clip(cmd, -lim, lim)
  assert np.ptp(cmd) > 4 * 0.15 or v_kph > 60.0
  sc = dict(v=v_kph, cmd=cmd, wheel=np.zeros(n), tq=np.zeros(n), lat=np.arange(n) >= PRE)
  new, kill = both(sc)
  assert msgs(new) == msgs(kill) and not any(r[3] for r in new)


# ====================================================================== 6. hands (strict frames)
@pytest.mark.usefixtures("before_phase217")   # (Phase 217, later: the press floor held off - a digest / exact compare with an earlier build)
@pytest.mark.parametrize("v_kph,b,c", [(80.0, 0.0, None), (100.0, 0.6, 0.6), (60.0, -0.4, -0.4)])
def test_hand_arrivals_never_more_than_the_kill_run(v_kph, b, c):
  """a hand arrives at frames all along the corner ramp: raw torque 0 -> 130 / 250 / 400 Nm within one frame, or the EPS
  flag alone; the wheel keeps following, stops, or is pushed past the request; the request carries on or drops (the
  wire slews back). In every strict frame gain and gain x |bus - wheel| are at most the kill run's in both angle frames
  (with and without a learned zero offset on the bus)."""
  base = ramp(v_kph=v_kph, n=560, start=150, end=450)
  kinds = [dict(tq=130.0), dict(tq=250.0), dict(tq=400.0), dict(flag=True), dict(tq=-130.0), dict(tq=-400.0)]
  wheels, tot = ['lag', 'hold', 'push'], np.zeros(3, int)
  off_same_frame = 0
  for i, at in enumerate(range(140, 500, 7)):
    kw = dict(kinds[i % len(kinds)], wheel=wheels[(i // 2) % 3], rev=(i % 5 == 3))
    sc = hand(base, at, length=60, **kw)
    sc = {k: (v[:at + 62] if isinstance(v, np.ndarray) else v) for k, v in sc.items()}
    new, kill = both(sc, b=b, c=c)
    tot += check(new, kill, sc, b=b)
    if new[at - 1][3] != 0 and kw.get('wheel') == 'hold' and not kw['rev'] and b == 0.0:
      # the step pointed away from the wheel (it lags the ramp): off in the arrival frame, no gain cut needed
      assert new[at][3] == 0 and not new[at][6], at
      off_same_frame += 1
  assert tot[0] > 1500 and tot[1] > 1500 and tot[2] > 0 and (off_same_frame >= 3 or b != 0.0), (tot, off_same_frame)


def test_window_blocked_hard_frame_lowers_the_gain_and_climbs_back():
  """the step is +1 and the wire moves 0.3 deg the other way in a hard frame: taking the step off would add to that
  move, so it stays for the frame and the gain goes down by the force ratio; then it comes off and the gain climbs back
  at the 37a rise cap, never above the incoming gain"""
  cs = types.SimpleNamespace(out=types.SimpleNamespace(leftBlinker=False, rightBlinker=False), tx_rejected=False)
  gov = (20, 900, 100)
  cc = _stepped(101)                                                       # sent last: 10.0 + the step
  cc.cmd_lead = 0.1
  g, bus = cc._cmd_catchup_bus(cs, 0.5, 9.7, 0.5, 9.7, 9.0, 9.0, gov, True, 0.0, True, False)
  assert (cc.cc_q, cc.cc_lag, cc.cmd_lead) == (1, True, 0.0) and bus == pytest.approx(9.8)
  assert g == pytest.approx(0.436) and g * abs(bus - 9.0) <= 0.5 * abs(9.7 - 9.0) + 1e-9
  g, bus = cc._cmd_catchup_bus(cs, 0.5, 9.7, 0.5, 9.7, 9.0, 9.0, gov, True, 0.0, True, False)
  assert (cc.cc_q, cc.cc_lag) == (0, True) and bus == 9.7 and g == pytest.approx(0.476)    # 0.436 + 0.04, still flagged
  g, bus = cc._cmd_catchup_bus(cs, 0.5, 9.7, 0.5, 9.7, 9.0, 9.0, gov, True, 0.0, True, False)
  assert (g, bus) == (0.5, 9.7) and cc.cc_gain_cap is None and not cc.cc_lag
  # a step TOWARD the wheel (not past it, in both angle frames) may stay under the hand: less force than without it
  assert _stepped(101)._cmd_catchup_bus(cs, 0.5, 10.0, 0.5, 10.0, 10.5, 10.3, gov, True, 0.0, True, False) == (0.5, 10.1)
  assert _stepped(101)._cmd_catchup_bus(cs, 0.5, 10.0, 0.5, 10.0, 10.5, 10.05, gov, True, 0.0, True, False) == (0.5, 10.0)   # past SA2: off
  # raw torque: hard from CMD_CATCHUP_HARD_NM (below the strict line), free below it
  for tq, q in ((P.CMD_CATCHUP_HARD_NM, 0), (P.CMD_CATCHUP_HARD_NM - 1.0, 1)):
    cc = _stepped(101)
    cc.cmd_lead = 0.1
    cc._cmd_catchup_bus(cs, 0.5, 10.0, 0.5, 10.0, 9.0, 9.0, gov, False, tq, True, False)
    assert cc.cc_q == q
  # a first active frame whose wire is two units from STEERING_ANGLE_2 with a one-unit window: no step is made up
  cc = Sim().cc
  assert cc._cmd_catchup_bus(cs, 0.5, 10.0, 0.5, 10.0, 10.2, 10.2, (1, 900, 100), False, 0.0, True, False) == (0.5, 10.0)
  assert (cc.cc_q, cc.cc_qw) == (0, 0)
  # never more than one grid step, whatever the lead
  cc = Sim().cc
  cc.cmd_lead = 5.0
  for _ in range(5):
    assert cc._cmd_catchup_bus(cs, 0.5, 10.0, 0.5, 10.0, 9.0, 9.0, gov, False, 0.0, True, False)[1] <= 10.1
  assert cc.cc_q == 1


def test_step_and_zero_offset_shift_together():
  """a zero-offset shift of +0.3 deg on the bus (bus_tx = wire + 0.3; the wheel 0.35 deg above the wire). The step
  toward the wheel fits the wire frame but would carry the shifted bus past the wheel: a hard hand, and a resting hand
  the shift counts (raw >= MDPS_ZERO_COMP_HAND_NM for MDPS_ZERO_COMP_HAND_DEBOUNCE frames), take it off the bus; hands
  off, and on a raw frame the shift has not counted yet, it stays. The gain is never above the incoming one."""
  cs = types.SimpleNamespace(out=types.SimpleNamespace(leftBlinker=False, rightBlinker=False), tx_rejected=False)
  gov = (20, 900, 100)
  n = P.MDPS_ZERO_COMP_HAND_DEBOUNCE
  for grip, tq, run_, q in ((True, 0.0, 0, 0), (False, P.MDPS_ZERO_COMP_HAND_NM, n, 0), (False, P.MDPS_ZERO_COMP_HAND_NM, n - 1, 1),
                            (False, P.MDPS_ZERO_COMP_HAND_NM - 1.0, n, 1)):
    cc = _stepped(104, k=3)
    cc.cmd_lead, cc.mzc_tq_run = 0.1, run_
    g, bus = cc._cmd_catchup_bus(cs, 0.5, 10.0, 0.5, 10.3, 10.35, 10.35, gov, grip, tq, True, False)
    assert (cc.cc_q, cc.cc_qw) == (q, 1) and bus == pytest.approx(10.3 + 0.1 * q) and g <= 0.5
    if q == 0:
      assert g * abs(bus - 10.35) <= 0.5 * abs(10.1 - 10.35) + 1e-9         # not above the build without the shift
      assert g * abs(bus - 10.35) <= 0.5 * abs(10.3 - 10.35) + 1e-9         # not above the build without the step
    else:
      assert g == 0.5                                                       # no hand for either: nothing lowered
  # the shift is being taken off by a counted resting hand at the window's edge (gain already lowered by it) and the
  # step points away from the wheel: it cannot come off the bus this frame, so the force is held to the wire frame's
  for run_, cut in ((n, True), (n - 1, False)):
    cc = Sim().cc
    cc.cc_qw, cc.cc_q, cc.cc_wire_last_c, cc.cc_bus_last_c, cc.mzc_tq_run = -1, -1, 102, 98, run_
    g, bus = cc._cmd_catchup_bus(cs, 0.5, 10.3, 0.46, 10.1, 11.3, 11.3, (2, 900, 100), False, 80.0, True, False)
    assert cc.cc_qw == 0 and cc.cc_q == -1 and bus == pytest.approx(10.0)    # the window (2 units) is used up by the shift
    assert (g < 0.46 and g * abs(bus - 11.3) <= 0.5 * abs(10.3 - 11.3) + 1e-9 and cc.cc_lag) if cut else (g == 0.46 and not cc.cc_lag)


@pytest.mark.usefixtures("before_phase217")   # (Phase 217, later: the press floor held off - the rule this test pins: under a press no more gain, force or bus motion than the build before)
@pytest.mark.usefixtures("_before_phase203")
@pytest.mark.parametrize("group", range(8))
def test_fuzz_strict_frames(group):
  """40 seeds of the Phase 155 fuzz (speed 25-110 km/h, sine request, independent wheel, torque blocks 40-400 Nm,
  lateral off window, rejected echoes, a drifting learned zero offset): the checks of check() in every frame"""
  tot = np.zeros(3, int)
  for seed in range(group * 5 + 1, group * 5 + 6):
    b = [0.8, -0.6, 1.2, 0.3, 0.0][seed % 5]
    sc = fuzz155(seed, b=b)
    sc['tx_rejected'] = sc.pop('rej')
    new, kill = both(sc, b=b, c=b)
    tot += check(new, kill, sc, b=b)
  assert tot[0] > 1000, tot


@pytest.mark.parametrize("seed", [10, 3, 6, 17])
def test_no_lead_no_change(seed, monkeypatch):
  """with the trend detector silenced (the lead never moves) the bus stage is handed no step to put on: every message
  is the kill run's - also on first active frames whose wire is outside the governor's window from STEERING_ANGLE_2,
  under hands, with a zero-offset shift being taken off, after rejected echoes (the window and the guards only ever
  hold a step back or lower the gain for one; they never make one)"""
  monkeypatch.setattr(ccmod.CarController, "_cmd_catchup", lambda self, *a, **k: None)
  b = [0.8, -0.6, 1.2, 0.3, 0.0][seed % 5]
  sc = fuzz155(seed, b=b)
  sc['tx_rejected'] = sc.pop('rej')
  new, kill = both(sc, b=b, c=b)
  assert msgs(new) == msgs(kill) and not any(r[3] for r in new)


def test_fuzz_uses_the_step():
  tot = np.zeros(3, int)
  for seed in (2, 3, 4, 11, 13):
    b = [0.8, -0.6, 1.2, 0.3, 0.0][seed % 5]
    sc = fuzz155(seed, b=b)
    sc['tx_rejected'] = sc.pop('rej')
    tot += check(*both(sc, b=b, c=b), sc, b=b)
  assert tot[1] > 200, tot


# ====================================================================== 8. low speed
@pytest.mark.parametrize("v_kph", [20.0, 35.0, 44.0])
def test_low_speed_is_identical(v_kph):
  sc = ramp(v_kph=v_kph, base=4.0, rate=3.0)
  new, kill = both(sc)
  assert msgs(new) == msgs(kill) and not any(r[3] for r in new)


def test_speed_and_centre_weights():
  cc = Sim().cc
  for v, a, w in ((12.4, 1.0, 0.0), (13.25, 1.0, 0.5), (14.0, 1.0, 1.0), (25.0, 0.15, 0.0), (25.0, 0.25, 0.5), (25.0, 0.4, 1.0)):
    cc.cmd_hyst = float(np.degrees(cc.VM.get_steer_from_curvature(a / v ** 2, v, 0.0)))
    cc.cmd_lead, cc.cmd_trend_dir, cc.cmd_trend_deg, cc.cmd_trend_frames, cc.cmd_lead_quiet = 0.0, 1, 0.5, 100, 30
    for _ in range(40):
      cc._cmd_catchup(0.0, 0.10, v, 0.0, False)
    assert cc.cmd_lead == pytest.approx(0.10 * w, abs=2e-3), (v, a)


# ====================================================================== 9. no step
def _q_window(sc, a=300, b=900, **kw):
  new, kill = both(sc, **kw)
  return new, kill, sum(r[3] != 0 for r in new[a:b])


def test_blinker_rain_follow_band_and_reengage_carry_no_step():
  ref = ramp()
  assert _q_window(ref)[2] > 400                                           # the plain ramp has it
  n = len(ref['tq'])
  # blinker: on from before the ramp to its end
  bl = np.zeros(n, bool)
  bl[250:] = True
  new, kill, nq = _q_window(dict(ref, blinker=bl))
  assert nq == 0 and msgs(new) == msgs(kill)
  # a blinker that comes on in mid-ramp takes the step off (one grid step per frame, no hand needed)
  bl = np.zeros(n, bool)
  bl[500:] = True
  new, kill, _ = _q_window(dict(ref, blinker=bl))
  assert new[499][3] == 1 and all(r[3] == 0 for r in new[503:])
  # rain mode (wiper on for more than the 5 s on-debounce before the ramp)
  long = ramp(n=1500, start=900, end=1300)
  wet = dict(long, wiper=np.ones(1500, bool))
  new, kill, nq = _q_window(wet, a=700, b=1500)
  assert nq == 0 and msgs(new[700:]) == msgs(kill[700:])
  assert _q_window(long, a=900, b=1500)[2] > 400
  # the factory-LFA follow band (the factory LFA active)
  new, kill, nq = _q_window(dict(ref, lfa_state=np.full(n, 2)))
  assert nq == 0 and msgs(new) == msgs(kill)
  # lateral off in mid-ramp and re-engage: passive frames and the first active ones carry the kill run's message, and
  # the step comes back only after a new confirmed trend
  lat = np.arange(n) >= PRE
  lat[500:560] = False
  new, kill, _ = _q_window(dict(ref, lat=lat))
  assert new[499][3] == 1 and msgs(new[500:590]) == msgs(kill[500:590])
  assert any(r[3] == 1 for r in new[590:700])
  check(new, kill, dict(ref, lat=lat))
  # a rejected echo: the step restarts from 0
  rej = np.zeros(n, bool)
  rej[520] = True
  sc = dict(ref, tx_rejected=rej)
  new, kill, _ = _q_window(sc)
  assert new[519][3] == 1 and new[520][3] == 0
  check(new, kill, sc)


def _cs(**kw):
  out = types.SimpleNamespace(leftBlinker=kw.pop('left', False), rightBlinker=kw.pop('right', False))
  return types.SimpleNamespace(out=out, tx_rejected=kw.pop('rejected', False))


def _trend(cc, lead=0.1):
  """a confirmed trend to the right with its lead (the state _cmd_catchup leaves in a corner)"""
  cc.cmd_lead, cc.cmd_trend_dir, cc.cmd_trend_deg, cc.cmd_trend_frames, cc.cmd_trend_w = lead, 1, 0.8, 80, 1.0


@pytest.mark.parametrize("gate", ["left", "right", "lc_on", "rain_active", "rain_w", "gw_band", "no_s2", "rejected", "resync"])
def test_every_gate_restarts_the_trend_and_takes_the_step_off(gate):
  """each documented gate on its own (the bus stage called directly, hands off, the wire standing still): the lead and
  the trend restart from 0 and the step comes off in that frame - a blinker on either side, the Phase 112 lane-change
  hold (which outlives the blinker), rain mode (the wiper state or its weight), the factory-LFA follow band, no
  STEERING_ANGLE_2, a rejected echo, a governor resync. Without a gate the same call keeps the step."""
  gov = (20, 900, 100)
  cc = _stepped(101)
  _trend(cc)
  assert cc._cmd_catchup_bus(_cs(), 0.5, 10.0, 0.5, 10.0, 9.0, 9.0, gov, False, 0.0, True, False) == (0.5, 10.1)
  assert (cc.cmd_lead, cc.cmd_trend_dir, cc.cc_q) == (0.1, 1, 1)
  cc = _stepped(101)
  _trend(cc)
  kw, s2, resync = {}, 9.0, False
  if gate in ("left", "right", "rejected"):
    kw[gate] = True
  elif gate == "lc_on":
    cc.lc_on = True
  elif gate == "rain_active":
    cc.rain_active = True
  elif gate == "rain_w":
    cc.rain_w = float(P.RAIN_CLIMB_MIN_W)
  elif gate == "gw_band":
    cc.gw_band_prev = True
  elif gate == "no_s2":
    s2 = None
  else:
    resync = True
  g, bus = cc._cmd_catchup_bus(_cs(**kw), 0.5, 10.0, 0.5, 10.0, 9.0, s2, gov, False, 0.0, True, resync)
  assert (cc.cmd_lead, cc.cmd_trend_dir, cc.cmd_trend_deg, cc.cmd_trend_frames) == (0.0, 0, 0.0, 0)
  assert (cc.cc_q, cc.cc_qw, bus) == (0, 0, 10.0) and g <= 0.5


def test_governor_resync_reaches_the_step_through_the_whole_controller():
  """the governor's resync flag reaches the step although the zero-offset shift, which runs first, clears it (it is
  read before that call): raised in mid-ramp, as the saturation watchdog does, the step is off and the trend restarted
  in that frame - with the zero-offset shift on and off"""
  ref = ramp()
  for zero in (True, False):
    seen = []
    with cfg(MDPS_ZERO_COMP=zero):
      s = Sim()
      for k in range(700):
        if k == 520:
          s.cc.mzc_resync = True
        w = float(ref['wheel'][k])
        s.step(v=ref['v'] * KPH, tq=0.0, wheel=w, cmd=float(ref['cmd'][k]), mdps_angle_2=w, lat_active=bool(ref['lat'][k]),
               cruise_enabled=True, lane_prob_min=1.0)
        seen.append((s.cc.cc_q, s.cc.cmd_trend_frames, s.cc.mzc_resync))
    assert seen[519][0] == 1 and seen[520][0] == 0 and not seen[520][2], zero
    assert seen[520][1] == 0 and seen[521][1] == 1                         # the trend restarted in that frame


def test_slip_hold_keeps_the_step_from_moving_out_on_the_held_side():
  """Phase 151 slip hold (rain mode only; rain mode itself asks for no step): a step that would come off toward the
  held side stays while the hold is on, one that comes off away from it comes off"""
  gov = (20, 900, 100)
  for side, q in ((1, -1), (-1, 0), (0, 0)):
    cc = Sim().cc
    cc.cc_qw, cc.cc_wire_last_c, cc.cc_q, cc.cc_bus_last_c = -1, 99, -1, 99
    cc.rain_w, cc.slip_hold = 1.0, side
    g, bus = cc._cmd_catchup_bus(_cs(), 0.5, 10.0, 0.5, 10.0, 9.0, 9.0, gov, False, 0.0, True, False)
    assert (cc.cc_q, cc.cc_qw) == (q, q) and bus == pytest.approx(10.0 + 0.1 * q) and g == 0.5, side


def test_passive_frame_clears_the_lead_and_the_step():
  cc = _stepped(101)
  _trend(cc)
  cc.cc_gain_cap, cc.cc_hold = 0.4, 7
  assert cc._cmd_catchup_bus(_cs(), 0.5, 10.0, 0.5, 10.0, 9.0, 9.0, (20, 900, 100), False, 0.0, False, False) == (0.5, 10.0)
  assert (cc.cmd_lead, cc.cc_q, cc.cc_qw, cc.cc_wire_last_c, cc.cc_bus_last_c, cc.cc_gain_cap, cc.cc_hold) == (0.0, 0, 0, None, None, None, 0)


def test_lateral_off_clears_the_trend_state():
  """lateral off in mid-ramp: the trend, its weight, the lead, the step and the wait are all back at their start values
  in every lateral-off frame (nothing of the corner before is left for the next engagement)"""
  ref = ramp()
  lat = np.arange(len(ref['tq'])) >= PRE
  lat[500:560] = False
  seen = []
  run(dict(ref, lat=lat), state=lambda k, s: seen.append((s.cc.cmd_trend_w, s.cc.cmd_trend_dir, s.cc.cmd_trend_deg, s.cc.cmd_trend_frames,
                                                            s.cc.cmd_lead, s.cc.cc_q, s.cc.cc_qw, s.cc.cc_hold)))
  assert seen[499][0] == 1.0 and seen[499][1] == 1 and seen[499][5] == 1
  assert all(x == (0.0, 0, 0.0, 0, 0.0, 0, 0, 0) for x in seen[500:560])


def test_two_stage_bus_function_branches():
  """the branches of the two-stage bus function that only show with a zero-offset shift or outside the governor's
  window, one directed call each"""
  gov = (20, 900, 100)
  n = P.MDPS_ZERO_COMP_HAND_DEBOUNCE
  # (a) a hard hand the shift has NOT counted (raw 117 Nm: hard from 115, strict / counted only from 120 or after the
  # debounce): the step fits the wire frame (toward the wheel) but would carry the shifted bus past the wheel -> off
  # the bus in that frame by the bus-frame hand range, nothing lowered
  cc = _stepped(104, k=3)
  _trend(cc)
  cc.mzc_tq_run = 0
  assert n > 1 and P.CMD_CATCHUP_HARD_NM <= 117.0 < P.FAST_RETURN_NM
  g, bus = cc._cmd_catchup_bus(_cs(), 0.5, 10.0, 0.5, 10.3, 10.35, 10.35, gov, False, 117.0, True, False)
  assert (cc.cc_q, cc.cc_qw, g) == (0, 1, 0.5) and bus == pytest.approx(10.3) and not cc.cc_lag
  # (b) a hard frame in which the wire moves 0.3 deg against the step: the wire frame cannot take it off (no wire
  # step) and cuts its gain; the bus, with a shift on it, can - the message still carries the wire frame's lower gain
  cc = _stepped(104, k=3)
  _trend(cc)
  g, bus = cc._cmd_catchup_bus(_cs(), 0.5, 9.7, 0.5, 10.0, 9.0, 9.0, gov, True, 0.0, True, False)
  assert (cc.cc_qw, cc.cc_q) == (1, 0) and bus == pytest.approx(10.0)
  # wire frame: 0.5 x 0.7 / 0.8 -> 0.436 at wire + step = 9.8; the bus (10.0) is 1.0 from the wheel: 0.436 x 0.8 / 1.0
  assert g == pytest.approx(0.348) and cc.cc_lag and g * abs(bus - 9.0) <= 0.5 * abs(9.7 - 9.0) + 1e-9
  # (c) a first active frame whose wire is three units from STEERING_ANGLE_2 with a one-unit governor window and a lead
  # toward it: one step would still be outside the window -> none, in the wire frame too
  cc = Sim().cc
  _trend(cc)
  assert cc._cmd_catchup_bus(_cs(), 0.5, 10.0, 0.5, 10.0, 10.3, 10.3, (1, 900, 100), False, 0.0, True, False) == (0.5, 10.0)
  assert (cc.cc_q, cc.cc_qw) == (0, 0)


def test_message_gain_handed_to_the_post_steps_is_on_the_grid():
  """the force-ratio cut compares gain x gap with the incoming message's; that is exact as long as the incoming gain is
  on the message's 0.004 grid (the packer rounds). Checked on every active frame of a corner with hands and of two fuzz runs."""
  seen = []

  def state(k, s):
    if s.lkas_alt()['LKAS_ANGLE_ACTIVE'] == 2:
      seen.append(float(s.cc.aci_gain_wire))
  run(hand(ramp(), 520, tq=250.0, wheel='hold'), state=state)
  for seed in (2, 11):
    sc = fuzz155(seed, b=0.8)
    sc['tx_rejected'] = sc.pop('rej')
    run(sc, b=0.8, c=0.8, state=state)
  g = np.array(seen) / 0.004
  assert len(g) > 3000 and np.abs(g - np.round(g)).max() < 1e-6 and len(np.unique(np.round(g))) > 20


def test_soft_hand_glides_the_step_off_and_waits_for_quiet():
  sc = hand(ramp(), 520, tq=100.0, length=100)                             # 90-115 Nm: not hard, not strict
  new, kill = both(sc)
  q = [r[3] for r in new]
  assert q[519] == 1 and q[520] == 1 and all(x == 0 for x in q[526:620 + P.CMD_CATCHUP_QUIET_FRAMES])
  assert any(x == 1 for x in q[620 + P.CMD_CATCHUP_QUIET_FRAMES:700])
  check(new, kill, sc)


# ====================================================================== 3.4 readers of the bus shift
def test_relay_check_and_telemetry_see_the_whole_shift():
  s = Sim()
  s.cc.gw_tx_hist.extend([2.0])
  cs = types.SimpleNamespace(gw_req_valid=True, gw_req_lvl2=2, gw_req_angle=3.4)
  s.cc.mzc_bus_c, s.cc.cc_q = 8, 1                                         # the gateway relays wire + 0.8 + 0.1
  assert not s.cc._gw_relayed(types.SimpleNamespace(gw_req_valid=True, gw_req_lvl2=2, gw_req_angle=3.5))
  assert s.cc._gw_relayed(cs)
  s.cc.mzc_bus_c, s.cc.cc_q = 8, 0
  assert s.cc._gw_relayed(types.SimpleNamespace(gw_req_valid=True, gw_req_lvl2=2, gw_req_angle=3.3))
  s.cc.mzc_bus_c, s.cc.cc_q = 8, -1
  assert s.cc.mdps_zero_bus_deg() == pytest.approx(0.7)
  with cfg(MDPS_ZERO_COMP=False):
    assert s.cc.mdps_zero_bus_deg() == pytest.approx(-0.1)
  s.cc.cc_q = 0
  assert s.cc.mdps_zero_bus_deg() == 0.8
  # the histories and the governor's own last angle keep the unshifted wire
  new = []
  s = Sim()
  sc = ramp()
  for k in range(700):
    s.step(v=80 * KPH, wheel=float(sc['wheel'][k]), cmd=float(sc['cmd'][k]), cruise_enabled=True, lane_prob_min=1.0)
    new.append((s.cc.cc_q, s.tx_angle(), s.cc.tx_angle_last, s.cc.wire_sent_last, s.cc.gw_tx_hist[-1], s.cc.wire_tx_hist[-1]))
  on = [r for r in new if r[0] == 1]
  assert len(on) > 200
  for q, bus, tx, ws, h1, h2 in on:
    assert bus == pytest.approx(tx + 0.1) and tx == ws == h1 == h2


# ====================================================================== 7. the panda itself
@pytest.mark.parametrize("seed,profile", [(14, "highway"), (6, "highway"), (7, "highway"), (9, "city")])
def test_panda_accepts_every_frame_with_the_step(panda, seed, profile):   # noqa: F811
  """the real panda safety code decides (test_invariants' closed-loop scenarios: curves, hands, lateral off, a
  learned zero offset, rejected echoes): no frame with the step on the bus is refused, and none for a reason the
  scenarios do not already allow"""
  sc = inv.gen(seed, profile=profile)
  o = inv.run(sc, panda, state=True)
  q = np.array([st['cc_q'] for st in o['st']])
  bad = [(k, o['cls'][k]) for k in np.flatnonzero(~o['ok']) if o['cls'][k] not in inv.REJECT_ALLOWED]
  assert not bad, bad[:5]
  assert not (~o['ok'] & (q != 0)).any()
  assert (q != 0).sum() > 300, int((q != 0).sum())
  assert set(np.unique(q)) <= {-1, 0, 1}


# ====================================================================== 10. Phase 145 clones
def _clone_run(on):
  """the Phase 145 incident (a press with lateral off, re-engage) at 80 km/h with a corner ramp after the engage"""
  n = 1700
  lat = np.arange(n) >= 1000
  tq = np.zeros(n)
  tq[500:600] = 500.0
  tq[1300:1340] = 140.0
  cmd = np.where(lat, 2.0 + 0.015 * np.clip(np.arange(n) - 1050, 0, 400), 0.0)
  h = hashlib.sha256()
  seen = []

  def state(k, s):
    sh = s.cc.p138_shadow
    seen.append((sh is not None, None if sh is None else sh.cmd_trend_frames, s.cc.cmd_trend_frames, s.cc.cc_q))
    if sh is not None:
      h.update(repr(sorted((a, v) for a, v in vars(sh).items()
                           if a not in NEW and (v is None or isinstance(v, (bool, int, float, str))))).encode())
  rows = run(dict(v=80.0, cmd=cmd, wheel=np.where(lat, 2.0, 0.0) * np.ones(n), tq=tq, lat=lat), on=on, state=state)
  return rows, seen, h.hexdigest()


def test_clones_do_not_run_it_and_converge_as_before():
  new, seen, dig = _clone_run(True)
  kill, seen0, dig0 = _clone_run(False)
  life, life0 = [x[0] for x in seen], [x[0] for x in seen0]
  assert life == life0 and 10 < sum(life) < 700                            # the same clone, started and dropped as before
  assert dig == dig0                                                       # its state frame for frame
  frames = {x[1] for x in seen if x[0]}
  assert len(frames) == 1                                                  # the clone's copy of the trend state never moves
  assert any(x[0] and x[3] != 0 for x in seen)                             # ... while the controller's step is on
  assert set(ccmod._P162_CC).isdisjoint(ccmod._P138_SYNC)                  # not synced into a clone


# ====================================================================== docs
def test_docs():
  c = src("CHANGELOG.md")
  assert "Phase 162" in c and "CMD_CATCHUP" in c and "test_phase162" in c
  assert c.index("* Phase 162 (") < c.index("* Phase 168 (")
  r = src("tools/i6nv3_bench/STEERING_RULES.md")
  assert "CMD_CATCHUP" in r and "Phase 162" in r
  rep = src("tools/i6nv3_bench/ROUTE8_REPORT.md")
  assert "## §199 " in rep and rep.index("## §199 ") < rep.index("## §200 ")
  a = src("tools/i6nv3_bench/ARCHITECTURE.md")
  assert "_cmd_catchup_bus" in a and a.index("_mdps_zero_comp") < a.rindex("_cmd_catchup_bus")
