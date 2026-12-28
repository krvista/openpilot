"""Phase 182 (report §212): the corner pre-turn add (Phase 107a, CarControlSP.cornerAheadAddDeg) off the bus angle on
every frame that is not a hand frame (values.py CORNER_PRETURN_OFF_WIRE).

Owner 12-22: the pre-turn was there for reassurance; lane following at its own timing is the reference, so removing the
pre-turn's lead is not 'late'. Report 211 removed it in controlsd (the request) and the hand-frame ledger failed: the
car's Phase 107 / 120 hand-frame cap runs only while an add has been published. Here controlsd is unchanged (it still
computes and publishes the add) and so is every state of the car controller's chain: the last post-step, after Phase
172, takes (1 - ant_wire_w) x add - the share of the add the build still has on its wire - off the bus angle on frames
that are not hand frames, at no larger step than the build's own bus angle moved (or 0.1 deg), inside the panda window
and envelope from the angle really sent last. A hand frame (EPS flag, driver_pressed, raw |torque| >= FAST_RETURN_NM,
no STEERING_ANGLE_2 - every strict frame) carries the build's message, which already has the add off (Phase 120); where
the window cannot reach the build's angle in one frame: the nearest angle between it and the wheel, else the nearest
angle with the gain lowered by the force ratio (climbing back at the 37a rise cap). Kill: CORNER_PRETURN_OFF_WIRE =
False (= 6629c4257b: KILL_DIGEST below was recorded by running _trace() on that build)."""
import contextlib
import hashlib
import math
import types

import numpy as np
import pytest

import phase_tests.test_invariants as inv
from phase_tests.harness import Sim, PRESS_DEBOUNCE_FRAMES
from phase_tests.test_phase75 import panda   # noqa: F401 - the temp-dir build of the panda safety code
from opendbc.car.hyundai import carcontroller as ccmod
from opendbc.car.hyundai.values import CarControllerParams as P
from opendbc.car.lateral import get_max_angle_delta_vm, get_max_angle_vm

KPH = 1 / 3.6
NEW = ('pto_c', 'pto_bus_last_c', 'pto_b_last_c', 'pto_b0_last_c', 'pto_gain_cap', 'pto_lag', 'pto_in', 'pto_wire_off')
# sha256 of _trace() on 6629c4257b (the road build of 12-22 morning, which has no CORNER_PRETURN_OFF_WIRE)
KILL_DIGEST = "ef3f52c193db5c28cfd7e1d17813578b93f8dfe4d95b3fff9fac915cbe5b8cad"
STRICT_NM = 120.0   # values.py FAST_RETURN_NM


@pytest.fixture
def _before_phase203():
  """the digest of test_kill_is_the_road_build is that of the build before Phase 203 (within 2 s of a press the message gain goes
  to 0 while the bus angle stands a degree or more beyond the wheel, away from the request or with the request anchored on
  the wheel - the drives of the digest have such frames): held off on that test, its own tests are in test_phase203.py"""
  saved = P.PULL_AWAY_CUT
  P.PULL_AWAY_CUT = False
  yield
  P.PULL_AWAY_CUT = saved


@contextlib.contextmanager
def cfg(**kw):
  keep = {k: getattr(P, k, None) for k in kw}
  for k, v in kw.items():
    setattr(P, k, v)
  try:
    yield
  finally:
    for k, v in keep.items():
      setattr(P, k, v)


def src(rel):
  import os
  root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
  with open(os.path.join(root, rel), encoding="utf-8") as f:
    return f.read()


# ====================================================================== scenarios and the runner
def entry(v_kph=70.0, n=700, sign=1.0, add_pk=1.0, k_deg=6.0, t0=200, lead=120, hand=None, b=0.0, lag=0.06, rain=False):
  """a corner entry as controlsd sends it: the request ramps to k_deg (sign: + left) from t0, the pre-turn add rises to
  add_pk over the `lead` frames before t0 and fades over 0.6 s into the curve (the request carries the add, as
  actuators.steeringAngleDeg does); the wheel follows the request with the add (first order, the build's car) unless a
  hand holds it. hand = (start, end, torque Nm, 'hold' | 'turn' | 'follow')."""
  i = np.arange(n)
  base = sign * k_deg * np.clip((i - t0) / 150.0, 0.0, 1.0)
  add = sign * add_pk * np.where(i < t0, np.clip((i - (t0 - lead)) / lead, 0.0, 1.0), np.clip(1.0 - (i - t0) / 60.0, 0.0, 1.0))
  tq = np.random.default_rng(int(v_kph) + int(10 * k_deg)).uniform(-15.0, 15.0, n)
  w = np.zeros(n)
  for k in range(1, n):
    w[k] = w[k - 1] + lag * (base[k - 1] + add[k - 1] - w[k - 1])
  if hand is not None:
    a, e, t, how = hand
    tq[a:e] = t
    if how == 'hold':
      w[a:e] = w[a]
    elif how == 'straight':                  # the driver holds the wheel straight (well behind op's request)
      w[a:e] = 0.0
    elif how == 'turn':                      # the driver turns in past the request
      w[a:e] = w[a] + sign * 0.02 * np.arange(e - a)
    for k in range(e, n):
      w[k] = w[k - 1] + lag * (base[k - 1] + add[k - 1] - w[k - 1])
  return {'v': np.full(n, float(v_kph)), 'cmd': base, 'add': add, 'tq': tq, 'wheel': w, 'b': float(b), 'lat': np.ones(n, bool),
          'rej': np.zeros(n, bool), 'wm': np.full(n, 2 if rain else 0), 'n': n}


def run(sc, on=True, state=None, patch=None):
  """the scenario through the real controller, open loop (the wheel as given). Rows per frame: (active, bus angle,
  message gain, strict, wheel, STEERING_ANGLE_2, hand (EPS flag, driver_pressed, raw >= FAST_RETURN_NM), pto_c,
  pto_lag, mdps_zero_flags, governor window (CAN), envelope (CAN))"""
  s = Sim()
  if patch is not None:
    patch(s.cc)
  rows = []
  with cfg(CORNER_PRETURN_OFF_WIRE=on):
    for k in range(sc['n']):
      w, v = float(sc['wheel'][k]), float(sc['v'][k]) * KPH
      s2 = w + sc['b']
      a = float(sc['add'][k])
      wm = int(sc['wm'][k])
      s.step(v=v, tq=float(sc['tq'][k]), wheel=w, cmd=float(sc['cmd'][k]) + a, mdps_angle_2=s2, lat_active=bool(sc['lat'][k]),
             corner_ahead_add_deg=a, tx_rejected=bool(sc['rej'][k]), wiper=wm > 0, wiper_mode=wm, lfa_state=0,
             mdps_zero_fast=(sc['b'], sc['b'], 30) if sc['b'] else None)
      cc = s.cc
      m = s.lkas_alt()
      act = m['LKAS_ANGLE_ACTIVE'] == 2
      vg = max(v, 1.0)
      d = int(min(get_max_angle_delta_vm(vg, cc.BASELINE_VM, cc.params), cc.params.ANGLE_LIMITS.MAX_ANGLE_RATE) * 10.0) + 1
      e = int(get_max_angle_vm(vg, cc.BASELINE_VM, cc.params) * 10.0) + 1
      strict = (s._press_frames >= PRESS_DEBOUNCE_FRAMES or bool(cc.driver_pressed)
                or (abs(float(sc['tq'][k])) >= STRICT_NM and not cc.fr_falling))
      hand = (s._press_frames >= PRESS_DEBOUNCE_FRAMES or bool(cc.driver_pressed) or abs(float(sc['tq'][k])) >= STRICT_NM)
      rows.append((act, float(m['ADAS_StrAnglReqVal']), float(m['ADAS_ACIAnglTqRedcGainVal']) if act else 0.0, strict, w, s2,
                   hand, int(getattr(cc, 'pto_c', 0)), bool(getattr(cc, 'pto_lag', False)), int(cc.mdps_zero_flags), d, e))
      if state is not None:
        state(k, s)
  return rows


ONSET_FRAMES = 40   # a hand frame may differ from the build only this long after a hand arrived with the add off the bus


def not_above(new, kill, sc, tag=""):
  """every strict frame: gain and gain x |bus - wheel| (SAS frame and STEERING_ANGLE_2 frame) not above the kill run,
  and a strict frame whose message is not the build's lies in the first ONSET_FRAMES of a hand that arrived while the
  bus angle carried a shift (the window-bound frames and the gain's climb back after them).
  Returns (strict frames, identical strict frames)."""
  n = same = 0
  start = None                     # the first frame of the current hand episode, if it began with a shift on the bus
  for k, (r, r0) in enumerate(zip(new, kill, strict=True)):
    assert r[3] == r0[3] and r[0] == r0[0], (tag, k)
    if r[6] and not (k and new[k - 1][6]):
      start = k if (k and new[k - 1][7] != 0) else None
    if not r[3]:
      continue
    n += 1
    g, g0 = r[2], r0[2]
    assert g <= g0 + 1e-9, (tag, k, g, g0)
    for W in (r[4], r[5]):
      assert g * abs(r[1] - W) <= g0 * abs(r0[1] - W) + 1e-6, (tag, k, W, g, r[1], g0, r0[1])
    if (r[1], r[2]) == (r0[1], r0[2]):
      same += 1
    else:
      assert r[6] and start is not None and k - start < ONSET_FRAMES, (tag, k, start)
  return n, same


def ends_on_grid(x):
  return int(round(x * 10.0))


# ====================================================================== 1. constants
def test_constants():
  assert P.CORNER_PRETURN_OFF_WIRE is True
  # the chain it leaves as it is: the Phase 107 / 120 hand-frame cap keyed on the add, and the press thresholds
  assert P.ANT_GAIN_SHADOW is True and P.ANT_WIRE_SHADOW is True and P.ANT_WIRE_RELEASE_FRAMES == 50
  assert P.ACIGAIN_PRESS_RAW_NM == 350.0 and P.FAST_RETURN_TOP_NM == 280.0 and P.FAST_RETURN_NM == STRICT_NM
  assert P.DRIVER_PRESSED_FRAMES == 5 and P.ANT_FIRM_RAW_NM == STRICT_NM
  assert set(NEW) == set(ccmod._P182_PTO)
  assert ccmod.MZF_PRETURN == 1 << 2 and len({ccmod.MZF_ACTIVE, ccmod.MZF_HAND, ccmod.MZF_PRETURN}) == 3
  # controlsd is not touched: the pre-turn is computed and published as before, no removal switch there
  import openpilot.selfdrive.controls.controlsd as cd
  assert cd.ANT_PRETURN is True and not hasattr(cd, "CORNER_PRETURN_REMOVED")
  c = src("openpilot/selfdrive/controls/controlsd.py")
  e = src("openpilot/sunnypilot/selfdrive/controls/controlsd_ext.py")
  assert "CORNER_PRETURN_OFF_WIRE" not in c + e and "self._ant_add_deg = ad" in c and "_ant_add_deg" in e


# ====================================================================== 2. kill switch
def _kill_scenarios():
  rng = np.random.default_rng(182)
  out = [entry(60.0), entry(100.0, sign=-1.0, b=0.4), entry(80.0, hand=(150, 330, 400.0, 'hold')),
         entry(90.0, sign=-1.0, hand=(160, 260, 135.0, 'turn'), b=-0.5), entry(70.0, rain=True)]
  sc = entry(70.0, hand=(170, 240, 125.0, 'follow'))
  sc['rej'][[205, 206, 400]] = True
  sc['lat'][450:470] = False
  out.append(sc)
  g = inv.gen(7, n=1500)
  out.append({'v': g['v'] / KPH, 'cmd': g['cmd'], 'add': g['add'], 'tq': g['tq'], 'wheel': g['wheel_ol'], 'b': 0.0,
              'lat': g['lat'], 'rej': np.zeros(1500, bool), 'wm': g['wm'], 'n': 1500})
  out.append(dict(out[0], add=rng.uniform(-1.0, 1.0) * np.ones(out[0]['n'])))
  return out


def _trace():
  """sha256 over every message and every plain controller attribute (Phase 182's own left out) per frame, with the
  switch off. Runs on a build without this phase as it is (the switch does not exist there)."""
  h = hashlib.sha256()

  def state(k, s):
    for m in s.last_msgs:
      h.update(repr((m[0], m[1], sorted(m[2].items()))).encode())
    h.update(repr(sorted((a, v) for a, v in vars(s.cc).items()
                         if a not in NEW and not a.startswith(('la_', 'pcr_'))   # (Phase 183 / 184: later in this build)
                         and a not in getattr(ccmod, '_P204_HCC', ())             # (Phase 204, later: its own four names)
                         and (v is None or isinstance(v, (bool, int, float, str))))).encode())
  with cfg(LANE_AVOID_RELEASE_OFF_WIRE=False, POST_STEP_CUT_RISE=0.0):             # Phase 183 / 184 held off
    for sc in _kill_scenarios():
      run(sc, on=False, state=state)
  return h.hexdigest()


@pytest.mark.usefixtures("before_phase350")   # (Phase 350, later: digests of an earlier build over drives with sudden grabs)
@pytest.mark.usefixtures("before_phase264")   # (Phase 264, later: a digest over every attribute of an earlier build)
@pytest.mark.usefixtures("before_phase217")   # (Phase 217, later: the press floor held off - a digest / exact compare with an earlier build)
@pytest.mark.usefixtures("before_phase215")   # (Phase 215, later: the raw-torque leg of the strict frame held at 120 Nm, the rule of the build this test pins)
@pytest.mark.usefixtures("_before_phase203")
@pytest.mark.usefixtures("before_phase204")   # (Phase 204, later: the count-form freeze cap held off)
@pytest.mark.usefixtures("_before_phase213")   # (Phase 213, later: the digest covers every attribute of the controller; the step adds two)
@pytest.mark.usefixtures("before_phase207")   # (Phase 207, later: its log bit in mdps_zero_flags and the attribute behind it held off)
def test_kill_is_the_road_build():
  assert _trace() == KILL_DIGEST
  # ... and the scenarios of that digest do use the shift when it is on
  assert sum(r[7] != 0 for r in run(_kill_scenarios()[0], True)) > 100


def test_kill_and_clone_return_the_message_untouched():
  cs = types.SimpleNamespace(tx_rejected=False)
  for kind, on in ((None, False), ('p138', True), ('dry', True)):
    cc = Sim().cc
    cc.p145_kind = kind
    cc._cc_sp.cornerAheadAddDeg = 1.0
    cc.pto_c, cc.pto_bus_last_c, cc.pto_b_last_c, cc.pto_gain_cap, cc.pto_lag = -3, 40, 43, 0.3, True
    with cfg(CORNER_PRETURN_OFF_WIRE=on):
      assert cc._preturn_off_wire(cs, 0.5, 4.3, 2.0, 2.0, (3, 900, 43), False, True) == (0.5, 4.3)
    assert (cc.pto_c, cc.pto_bus_last_c, cc.pto_b_last_c, cc.pto_gain_cap, cc.pto_lag) == (-3, 40, 43, 0.3, True)
  cc = Sim().cc                                                     # (the same call with the switch on does act)
  cc._cc_sp.cornerAheadAddDeg = 1.0
  cc.pto_c, cc.pto_bus_last_c, cc.pto_b_last_c = -3, 40, 43
  g, bus = cc._preturn_off_wire(cs, 0.5, 4.3, 2.0, 2.0, (3, 900, 43), False, True)
  assert g == 0.5 and ends_on_grid(bus) == 39 and cc.pto_c == -4                # (one 0.1 step: the build stood still)


def test_kill_never_writes_the_new_state():
  init = {a: getattr(Sim().cc, a) for a in NEW}

  def state(k, s):
    assert {a: getattr(s.cc, a) for a in NEW} == init, k
  for sc in _kill_scenarios()[:4]:
    run(sc, on=False, state=state)


# ====================================================================== 3. the chain is the build's
@pytest.mark.usefixtures("before_phase350")   # (Phase 350, later: reads the message gain as the chain's last gain)
@pytest.mark.usefixtures("before_phase217")   # (Phase 217, later: the press floor held off - the controller's whole state against a build without the floor's registers)
@pytest.mark.parametrize("i", range(len(_kill_scenarios())))
def test_every_chain_state_is_the_builds_every_frame(i):
  """the switch on against the switch off on the same inputs: every plain attribute but Phase 182's own is equal in
  every frame, and a frame without a shift sends the same message"""
  sc = _kill_scenarios()[i]
  off = []
  run(sc, on=False, state=lambda k, s: off.append(({a: v for a, v in vars(s.cc).items() if a not in NEW
                                                    and (v is None or isinstance(v, (bool, int, float, str)))},
                                                   [repr(m) for m in s.last_msgs])))
  shifted = [0]

  def state(k, s):
    st = {a: v for a, v in vars(s.cc).items() if a not in NEW and (v is None or isinstance(v, (bool, int, float, str)))}
    assert st == off[k][0], (k, [a for a in st if st[a] != off[k][0].get(a)])
    if s.cc.pto_c == 0 and not s.cc.pto_lag:
      assert [repr(m) for m in s.last_msgs] == off[k][1], k
    shifted[0] += s.cc.pto_c != 0
  run(sc, on=True, state=state)
  assert shifted[0] > 0 or not np.any(sc['add'])


# ====================================================================== 4. hands-off corner entry
@pytest.mark.parametrize("v_kph,sign", [(50.0, 1.0), (70.0, -1.0), (90.0, 1.0), (110.0, -1.0)])
def test_hands_off_entry_sends_the_request_without_the_add(v_kph, sign):
  sc = entry(v_kph, sign=sign)
  new, kill = run(sc, True), run(sc, False)
  d = np.array([ends_on_grid(r[1]) - ends_on_grid(r0[1]) for r, r0 in zip(new, kill, strict=True)])
  want = -np.round(sc['add'] * 10.0).astype(int)
  assert all(r[2] == r0[2] for r, r0 in zip(new, kill, strict=True))          # the message gain is the build's
  assert np.abs(d - want).max() <= 1                                         # the add off (0.1 deg of rounding)
  assert (np.abs(d) >= 9).sum() > 20                                         # ... the whole 1 deg at the peak
  assert all(r[7] == x for r, x in zip(new, d, strict=True))                 # telemetry: pto_c is the difference
  assert all(bool(r[9] & ccmod.MZF_PRETURN) == (r[7] != 0) for r in new)
  # straight before the add and well after it: identical
  assert all(r == r0 for r, r0 in zip(new[:200 - 120], kill[:200 - 120], strict=True))
  assert all(r[1:3] == r0[1:3] for r, r0 in zip(new[-150:], kill[-150:], strict=True))


def test_onset_is_the_lane_following_own():
  """the sent angle without the add starts turning where the request without the add does (not later): the first
  frame 0.25 deg into the curve is the request's own, and the shape after it is the build's minus the add"""
  sc = entry(70.0, add_pk=1.0)
  new, kill = run(sc, True), run(sc, False)
  bus = np.array([r[1] for r in new])
  plain = run(dict(sc, add=np.zeros(sc['n'])), False)                       # the build with no pre-turn at all
  bp = np.array([r[1] for r in plain])
  k_new, k_plain = int(np.argmax(np.abs(bus) >= 0.25)), int(np.argmax(np.abs(bp) >= 0.25))
  assert abs(k_new - k_plain) <= 3, (k_new, k_plain)
  k_kill = int(np.argmax(np.abs(np.array([r[1] for r in kill])) >= 0.25))
  assert k_kill < k_new - 50                                                 # (the pre-turn's lead, now gone)


# ====================================================================== 5. hands: the build's message, never more
HANDS = [(v, sign, hand, b) for v in (45.0, 70.0, 100.0) for sign in (1.0, -1.0)
         for hand in ((150, 300, 400.0, 'hold'), (150, 300, 400.0, 'turn'), (170, 260, 130.0, 'hold'), (170, 260, 125.0, 'turn'),
                      (190, 230, 160.0, 'follow'), (230, 420, 500.0, 'turn'))
         for b in (0.0, 0.6, -0.6)]


@pytest.mark.usefixtures("before_phase217")   # (Phase 217, later: the press floor held off - the rule this test pins: under a press no more gain, force or bus motion than the build before)
@pytest.mark.parametrize("v_kph,sign,hand,b", HANDS[::3] + HANDS[1::7])
def test_hand_arrivals_never_above_the_build(v_kph, sign, hand, b):
  sc = entry(v_kph, sign=sign, hand=(hand[0], hand[1], sign * hand[2], hand[3]), b=b)
  new, kill = run(sc, True), run(sc, False)
  n, same = not_above(new, kill, sc, (v_kph, sign, hand, b))
  assert n > 20 and same >= n - ONSET_FRAMES


@pytest.mark.usefixtures("before_phase217")   # (Phase 217, later: the press floor held off - the rule this test pins: under a press no more gain, force or bus motion than the build before)
def test_strict_frames_are_mostly_the_builds_message():
  tot = same = lowered = 0
  for v_kph, sign, hand, b in HANDS:
    sc = entry(v_kph, sign=sign, hand=(hand[0], hand[1], sign * hand[2], hand[3]), b=b)
    new, kill = run(sc, True), run(sc, False)
    n, s = not_above(new, kill, sc)
    tot, same = tot + n, same + s
    lowered += sum(r[3] and r[2] < r0[2] for r, r0 in zip(new, kill, strict=True))
  assert tot > 12000 and same >= 0.88 * tot, (tot, same, lowered)   # measured 11,884 of 13,050 (91.1 %)


@pytest.mark.usefixtures("before_phase217")   # (Phase 217, later: the press floor held off - the rule this test pins: under a press no more gain, force or bus motion than the build before)
@pytest.mark.parametrize("i", range(0, len(HANDS), 9))
def test_no_push_back_against_a_hand(i):
  """on a hand frame the bus angle never moves away from the wheel (either frame) by more than the build's own bus
  angle does in that frame"""
  v_kph, sign, hand, b = HANDS[i]
  sc = entry(v_kph, sign=sign, hand=(hand[0], hand[1], sign * hand[2], hand[3]), b=b)
  new, kill = run(sc, True), run(sc, False)
  n = 0
  for k in range(1, sc['n']):
    r, p, r0, p0 = new[k], new[k - 1], kill[k], kill[k - 1]
    if not (r[6] and r[0] and p[0] and r0[0] and p0[0]):
      continue
    n += 1
    for W in (r[4], r[5]):
      away = abs(r[1] - W) - abs(p[1] - W)
      assert away <= max(abs(r0[1] - W) - abs(p0[1] - W), 0.0) + 1e-6, (k, W, r[1], p[1], r0[1], p0[1])
  assert n > 20


def test_window_bound_hand_frame_lowers_the_gain_and_climbs_back():
  """100 km/h (window 0.1 deg / frame), 1 deg of add off the bus, then the driver turns in past the wire: the build
  keeps the add on its wire there (Phase 120 moves the wire toward the wheel only), the window cannot reach it in one
  frame - the gain is lowered by the force ratio, then climbs back at the 37a rise cap, never above the build"""
  sc = entry(100.0, hand=(195, 300, 400.0, 'turn'), lead=150)
  new, kill = run(sc, True), run(sc, False)
  not_above(new, kill, sc)
  lag = [k for k, r in enumerate(new) if r[8]]
  assert lag, "no window-bound hand frame here any more"
  k0 = lag[0]
  assert new[k0][3] and new[k0][2] < kill[k0][2]
  up = P.ACIGAIN_RATE_UP_CAP_V[0]
  for k in range(k0 + 1, len(new)):
    if new[k - 1][8] and new[k][0]:
      assert new[k][2] <= new[k - 1][2] + up + 1e-9 and new[k][2] <= kill[k][2] + 1e-9, k
  assert not new[-1][8] and new[-1][2] == kill[-1][2]


def test_climb_back_rate_after_a_cut():
  """after a lowered frame the gain climbs back at the 37a rise cap - also while the Phase 148 hold freeze is on: the
  build's gain carries the freeze -, no faster than the rain rate in rain, never above the build's gain"""
  cs = types.SimpleNamespace(tx_rejected=False)
  up = P.ACIGAIN_RATE_UP_CAP_V[0]
  for hcf, rain, want in ((False, None, 0.3 + up), (True, None, 0.3 + up), (False, 0.008, 0.308), (True, 0.008, 0.308),
                          (False, None, 0.32)):
    cc = Sim().cc
    cc._cc_sp.cornerAheadAddDeg = 0.0
    cc.pto_c, cc.pto_bus_last_c, cc.pto_b_last_c, cc.pto_gain_cap = 0, 43, 43, 0.3
    cc.hcf_on, cc.rain_lim_rate = hcf, rain
    g_build = 0.32 if want == 0.32 else 0.9
    with cfg(CORNER_PRETURN_OFF_WIRE=True):
      g, bus = cc._preturn_off_wire(cs, g_build, 4.3, 2.0, 2.0, (3, 900, 43), False, True)
    assert ends_on_grid(bus) == 43 and abs(g - min(want, g_build)) < 1e-9, (hcf, rain, g, want)
    assert (cc.pto_gain_cap is not None) == (g < g_build - 1e-6) and cc.pto_lag == (g < g_build - 1e-9)


# ====================================================================== 6. the panda window and the wire step
@pytest.mark.parametrize("i", range(8))
def test_window_envelope_and_no_larger_step(i):
  scs = _kill_scenarios()[:6] + [entry(120.0, sign=-1.0, add_pk=2.0, hand=(150, 260, 300.0, 'turn')),
                                 entry(40.0, add_pk=2.0, k_deg=30.0, hand=(150, 260, 130.0, 'hold'))]
  sc = scs[i]
  new, kill = run(sc, True), run(sc, False)
  for k in range(1, sc['n']):
    r, p, r0, p0 = new[k], new[k - 1], kill[k], kill[k - 1]
    if not (r[0] and p[0]) or sc['rej'][k]:
      continue
    st, st0 = abs(ends_on_grid(r[1]) - ends_on_grid(p[1])), abs(ends_on_grid(r0[1]) - ends_on_grid(p0[1]))
    assert st <= max(r[10], st0), (k, st, r[10], st0)                       # the panda's window (or the build's own jump)
    assert abs(ends_on_grid(r[1])) <= max(r[11], abs(ends_on_grid(r0[1]))), k   # the envelope
    if not r[6] and r[7] != 0 or (not r[6] and p[7] != 0):
      assert st <= max(st0, 1), (k, st, st0)                                 # no larger step than the build's own


@pytest.mark.parametrize("seed,profile", [(0, "mix"), (1, "mix"), (2, "mix"), (12, "mix")])   # highway, city, highway, rain
def test_panda_accepts_every_frame(panda, seed, profile):   # noqa: F811
  """the real panda safety code decides (test_invariants' closed-loop scenarios: curves, hands of every level, adds of
  up to 2 deg either way, lateral off, a learned zero offset, rejected echoes)"""
  sc = inv.gen(seed, profile=profile)
  o = inv.run(sc, panda, state=True)
  pto = np.array([st['pto_c'] for st in o['st']])
  bad = [(k, o['cls'][k]) for k in np.flatnonzero(~o['ok']) if o['cls'][k] not in inv.REJECT_ALLOWED]
  assert not bad, bad[:5]
  assert not (~o['ok'] & (pto != 0)).any()
  assert (pto != 0).sum() > 100, int((pto != 0).sum())


# ====================================================================== 7. after the hand, gates, echoes
def test_after_the_hand_the_add_stays_off():
  """a hand that holds the wheel straight, behind op's request: the build takes what it can of the add off its wire for
  the hand (Phase 120: toward the wheel, never past it) and puts it back over ANT_WIRE_RELEASE_FRAMES; this bus angle
  never carries more of the add than the build's, and once that ramp is done it is the normal wire without the add,
  while the build's is back on the pre-turn"""
  sc = entry(60.0, hand=(150, 190, 400.0, 'straight'), t0=330, lead=260)
  rows = []
  run(sc, True, state=lambda k, s: rows.append((s.lkas_alt()['ADAS_StrAnglReqVal'], s.cc.tx_angle_last, s.cc.ant_wire_w,
                                                 s.cc.pto_c)))
  kill = run(sc, False)
  ws = [r[2] for r in rows]
  assert ws[189] == 1.0 and 0.0 < ws[200] < 1.0 and ws[245] == 0.0            # (the build's release ramp is there)
  noadd = [ends_on_grid(rows[k][1] - sc['add'][k]) for k in range(len(rows))]
  d_new = [ends_on_grid(rows[k][0]) - noadd[k] for k in range(len(rows))]     # + = toward the pre-turn (add > 0 here)
  d_kill = [ends_on_grid(kill[k][1]) - noadd[k] for k in range(len(rows))]
  for k in range(191, 330):
    assert d_new[k] <= d_kill[k], k
    if k >= 245:
      assert abs(d_new[k]) <= 2, k                                            # (+ the 162 step / rounding)
  assert max(d_kill[245:330]) >= 5 and all(rows[k][3] <= 0 for k in range(191, 330))


def test_after_a_hand_the_build_could_not_take_it_off_the_shift_comes_in_at_the_release_rate():
  """a hand that follows op (the wheel where the wire with the add is): the build cannot move its wire toward the wheel,
  so the add stays on it; after the hand the shift grows no faster than the build's release ramp ((1 - w) x add)"""
  sc = entry(60.0, hand=(150, 190, 400.0, 'follow'), t0=330, lead=260)
  rows = []
  run(sc, True, state=lambda k, s: rows.append((s.cc.ant_wire_w, s.cc.pto_c, bool(s.cc.ant_hand))))
  assert all(rows[k][1] == 0 for k in range(150, 191))                        # (the hand frames: the build's message)
  for k in range(191, 330):
    w, c, _ = rows[k]
    assert abs(c) <= round((1.0 - w) * abs(sc['add'][k]) * 10.0) + 1, (k, w, c)
  for k in range(250, 330):                                                   # all of it off once the ramp is done
    assert abs(rows[k][1] + round(sc['add'][k] * 10.0)) <= 1, k


def test_gates_take_the_shift_off_at_the_build_step():
  cs = types.SimpleNamespace(tx_rejected=False)
  for gate in ('gw_band_prev', 'nan', 'rain_active', 'rain_w'):
    cc = Sim().cc
    cc._cc_sp.cornerAheadAddDeg = 1.0 if gate != 'nan' else float('nan')
    cc.pto_c, cc.pto_bus_last_c, cc.pto_b_last_c = -6, 37, 43
    if gate == 'rain_w':
      cc.rain_w = 1.0
    elif gate != 'nan':
      setattr(cc, gate, True)
    g, bus = cc._preturn_off_wire(cs, 0.5, 4.3, 2.0, 2.0, (3, 900, 43), False, True)
    if gate.startswith('rain'):                                               # rain mode is no gate: the add comes off
      assert g == 0.5 and ends_on_grid(bus) == 36 and cc.pto_c == -7, gate    # (one more step toward 1 deg)
    else:
      assert g == 0.5 and ends_on_grid(bus) == 38 and cc.pto_c == -5, gate   # back by one step (the build stood still)


def test_rain_mode_takes_the_add_off_too():
  """the shipped rain output stage (wiper on, rain mode from the 5 s debounce) runs first; the add comes off its bus
  angle the same way, never faster than that bus angle moves (or 0.1 deg), and hand frames stay at or below the build"""
  sc = entry(70.0, n=1400, t0=900, lead=300, rain=True, hand=(1100, 1200, 300.0, 'hold'))
  flags = []
  new = run(sc, True, state=lambda k, s: flags.append(bool(s.cc.rain_active)))
  kill = run(sc, False)
  assert all(flags[700:])                                                     # rain mode before the pre-turn starts
  d = [ends_on_grid(r[1]) - ends_on_grid(r0[1]) for r, r0 in zip(new, kill, strict=True)]
  assert min(d[700:1000]) <= -8                                               # the add off (up to 1 deg)
  for k in range(701, 1100):
    st, st0 = abs(ends_on_grid(new[k][1]) - ends_on_grid(new[k - 1][1])), abs(ends_on_grid(kill[k][1]) - ends_on_grid(kill[k - 1][1]))
    assert st <= max(st0, 1), k
  not_above(new, kill, sc)


def test_echo_resync_passive_and_no_governor():
  def mk():
    cc = Sim().cc
    cc._cc_sp.cornerAheadAddDeg = 1.0
    cc.pto_c, cc.pto_bus_last_c, cc.pto_b_last_c = -6, 37, 43
    return cc
  ok = types.SimpleNamespace(tx_rejected=False)
  rej = types.SimpleNamespace(tx_rejected=True)
  for ref in (41, 47):                                              # rejected echo: the build's angle (the panda holds a
    cc = mk()                                                       # wheel sample of the frame before), the shift from 0
    g, bus = cc._preturn_off_wire(rej, 0.5, 4.3, 4.0, 4.0, (3, 900, ref), False, True)
    assert (g, ends_on_grid(bus), cc.pto_c, cc.pto_bus_last_c) == (0.5, 43, 0, 43)
    g, bus = cc._preturn_off_wire(ok, 0.5, 4.3, 4.0, 4.0, (3, 900, 43), False, True)   # ... one step the frame after
    assert (g, ends_on_grid(bus), cc.pto_c, cc.pto_bus_last_c) == (0.5, 42, -1, 42)
  cc = mk()                                                         # ... a hand there: the build's message
  assert cc._preturn_off_wire(rej, 0.5, 4.3, 4.0, 4.0, (3, 900, 43), True, True) == (0.5, 4.3) and cc.pto_c == 0
  for last in (28, 38, 43):                                         # the build's own move of the frame (a governor resync
    cc = mk()                                                       # jumps) is the window where it is larger than the
    cc.pto_b_last_c = cc.pto_b0_last_c = last                       # governor's: never a larger step than the build's
    g, bus = cc._preturn_off_wire(ok, 0.5, 4.3, 4.0, 4.0, (3, 900, 43), False, True)
    assert g == 0.5 and abs(cc.pto_bus_last_c - 37) <= max(3, 43 - last) and ends_on_grid(bus) == cc.pto_bus_last_c == 43 + cc.pto_c, last
  cc = mk()                                                         # ... and with no shift the message is the build's, a
  cc._cc_sp.cornerAheadAddDeg = 0.0                                 # jump of any size included
  cc.pto_c, cc.pto_bus_last_c, cc.pto_b_last_c, cc.pto_b0_last_c = 0, 43, 43, 43
  for hand in (False, True):
    assert cc._preturn_off_wire(ok, 0.5, 9.0, 4.0, 4.0, (3, 900, 43), hand, True) == (0.5, 9.0) and cc.pto_c == 0
    assert cc._preturn_off_wire(ok, 0.5, 4.3, 4.0, 4.0, (3, 900, 43), hand, True) == (0.5, 4.3) and cc.pto_c == 0
  cc = mk()                                                         # passive: nothing kept (the governor's reference next)
  assert cc._preturn_off_wire(ok, 0.5, 4.3, 4.0, 3.96, (3, 900, 43), False, False) == (0.5, 4.3)
  assert (cc.pto_c, cc.pto_bus_last_c, cc.pto_b_last_c, cc.pto_gain_cap) == (0, None, None, None)
  cc = mk()                                                         # passive, then the first active frame: the window is
  cc._preturn_off_wire(ok, 0.5, 4.3, 4.0, 5.0, (3, 900, 43), False, False)   # the governor's reference (the
  g, bus = cc._preturn_off_wire(ok, 0.5, 5.0, 4.0, 5.0, (3, 900, 50), False, True)   # measured angle it holds
  assert (g, ends_on_grid(bus), cc.pto_c, cc.pto_bus_last_c) == (0.5, 50, 0, 50)      # after a passive frame): the
  g, bus = cc._preturn_off_wire(ok, 0.5, 5.0, 4.0, 5.0, (3, 900, 50), False, True)   # build's angle, then the shift
  assert (g, ends_on_grid(bus), cc.pto_c, cc.pto_bus_last_c) == (0.5, 49, -1, 49)
  cc = mk()                                                         # no governor: the build's message
  assert cc._preturn_off_wire(ok, 0.5, 4.3, 4.0, 4.0, None, False, True) == (0.5, 4.3)
  assert (cc.pto_c, cc.pto_bus_last_c) == (0, 43)
  cc = mk()                                                         # the angle sent last beyond the envelope by more than
  cc.pto_bus_last_c = 60                                            # the window: as near to the build's angle as it goes
  assert cc._preturn_off_wire(ok, 0.5, 4.3, 4.0, 4.0, (3, 30, 43), False, True) == (0.5, 5.7) and cc.pto_c == 14
  cc = mk()                                                         # no STEERING_ANGLE_2, the window reaches the build's
  cc.pto_bus_last_c = 41                                            # angle: a hand frame, the build's message
  assert cc._preturn_off_wire(ok, 0.5, 4.3, 4.0, None, (3, 900, 43), False, True) == (0.5, 4.3)
  cc = mk()                                                         # no STEERING_ANGLE_2: a hand (the build's angle)
  assert cc._preturn_off_wire(ok, 0.5, 4.3, 4.0, None, (3, 900, 43), False, True) == (0.0, 4.0)
  assert cc.pto_c == -3 and cc.pto_lag is True                      # (the window from 3.7 reaches 4.0 at most: gain 0)


def test_hand_frame_branches():
  ok = types.SimpleNamespace(tx_rejected=False)
  # no shift on the bus: exactly the build's message
  cc = Sim().cc
  cc.pto_c, cc.pto_bus_last_c, cc.pto_b_last_c = 0, 43, 43
  assert cc._preturn_off_wire(ok, 0.6, 4.3, 2.0, 2.0, (3, 900, 43), True, True) == (0.6, 4.3)
  # a shift toward the wheel (the build's angle 0.2 farther from it) and the build's angle not moving away: the bus
  # stays where it is (no push back against the hand; the build's angle comes to it), full gain
  cc.pto_c, cc.pto_bus_last_c, cc.pto_b_last_c = -2, 41, 43
  g, bus = cc._preturn_off_wire(ok, 0.6, 4.3, 2.0, 2.0, (3, 900, 43), True, True)
  assert (g, ends_on_grid(bus), cc.pto_c, cc.pto_lag) == (0.6, 41, -2, False)
  # the build's angle moved 0.2 away from the wheel this frame: the bus may move as far, and there it is the build's
  cc.pto_c, cc.pto_bus_last_c, cc.pto_b_last_c = -2, 41, 41
  assert cc._preturn_off_wire(ok, 0.6, 4.3, 2.0, 2.0, (3, 900, 43), True, True) == (0.6, 4.3)
  # the build's angle comes toward the wheel past the bus angle: the build's message again
  cc.pto_c, cc.pto_bus_last_c, cc.pto_b_last_c = -2, 41, 43
  assert cc._preturn_off_wire(ok, 0.6, 4.0, 2.0, 2.0, (3, 900, 43), True, True) == (0.6, 4.0)
  # the window does not reach the build's angle, the bus angle across the wheel from it: the nearest angle between the
  # build's and the wheel (toward the wheel - no push back), full gain
  cc.pto_c, cc.pto_bus_last_c, cc.pto_b_last_c = -26, 17, 43
  g, bus = cc._preturn_off_wire(ok, 0.6, 4.3, 2.0, 2.0, (3, 900, 43), True, True)
  assert (g, ends_on_grid(bus), cc.pto_lag) == (0.6, 20, False)
  # the wheel beyond the build's angle (the driver turns in), the window cannot reach the range: force ratio
  cc = Sim().cc
  cc.pto_c, cc.pto_bus_last_c, cc.pto_b_last_c = -10, 33, 43
  g, bus = cc._preturn_off_wire(ok, 0.6, 4.3, 5.3, 5.3, (1, 900, 43), True, True)
  assert ends_on_grid(bus) == 34 and cc.pto_lag and g == math.floor(0.6 * 1.0 / 1.9 / 0.004 + 1e-6) * 0.004
  cap = g
  g, bus = cc._preturn_off_wire(ok, 0.6, 4.3, 5.3, 5.3, (1, 900, 43), True, True)   # climbs back at the 37a cap
  assert ends_on_grid(bus) == 35 and g <= cap + P.ACIGAIN_RATE_UP_CAP_V[0] + 1e-9 and g <= 0.6
  # after a lowered frame the build's message is reachable again: its bus angle, the gain only cap + the 37a rise step
  cc = Sim().cc
  cc.pto_c, cc.pto_bus_last_c, cc.pto_b_last_c, cc.pto_gain_cap = 0, 43, 43, 0.2
  g, bus = cc._preturn_off_wire(ok, 0.6, 4.3, 2.0, 2.0, (3, 900, 43), True, True)
  up = math.floor((0.2 + P.ACIGAIN_RATE_UP_CAP_V[0]) / 0.004 + 1e-6) * 0.004
  assert ends_on_grid(bus) == 43 and g == up < 0.6 and cc.pto_lag and cc.pto_gain_cap == up
  g, bus = cc._preturn_off_wire(ok, 0.6, 4.3, 2.0, 2.0, (3, 900, 43), False, True)   # (a hands-off frame too)
  assert g == math.floor((up + P.ACIGAIN_RATE_UP_CAP_V[0]) / 0.004 + 1e-6) * 0.004 < 0.6
  # across the wheel in the window: gain 0
  cc = Sim().cc
  cc.pto_c, cc.pto_bus_last_c, cc.pto_b_last_c = -10, 33, 43
  g, bus = cc._preturn_off_wire(ok, 0.6, 4.3, 3.6, 3.6, (1, 900, 43), True, True)
  assert ends_on_grid(bus) == 34 and g == 0.0


def test_slip_hold_keeps_the_shift_from_growing_toward_the_held_side():
  ok = types.SimpleNamespace(tx_rejected=False)
  for side, grows in ((-1, False), (1, True)):
    cc = Sim().cc
    cc._cc_sp.cornerAheadAddDeg = 1.0
    cc.pto_c, cc.pto_bus_last_c, cc.pto_b_last_c = -4, 39, 43
    cc.slip_hold = side
    g, bus = cc._preturn_off_wire(ok, 0.5, 4.3, 4.0, 4.0, (3, 900, 43), False, True)
    assert (cc.pto_c == -5) == grows and (cc.pto_c == -4) != grows, side


# ====================================================================== 8. telemetry
def test_relay_check_and_telemetry_see_the_shift():
  sc = entry(70.0)
  rows = []

  def state(k, s):
    rows.append((s.cc.mdps_zero_bus_deg(), s.cc.pto_c, s.cc.mdps_zero_flags, s.lkas_alt()['ADAS_StrAnglReqVal'],
                 s.cc.wire_sent_last))
  run(sc, True, state=state)
  on = [r for r in rows if r[1] != 0]
  assert len(on) > 50
  for bd, _, f, bus, wire in on:
    assert bd == pytest.approx((ends_on_grid(bus) - ends_on_grid(wire)) / 10.0) and f & ccmod.MZF_PRETURN
  # the relay check: the gateway relays the bus angle really sent; with the shift taken back it is the build's history
  cc = Sim().cc
  cc.gw_tx_hist.extend([4.0, 4.1])
  cc.wire_tx_hist.extend([4.0, 4.1])
  cc.pto_c = -10
  CS = types.SimpleNamespace(gw_req_valid=True, gw_req_lvl2=2, gw_req_angle=3.1)
  assert cc._gw_relayed(CS)
  cc.pto_c = 0
  assert not cc._gw_relayed(CS)


# ====================================================================== 9. Phase 145 clones
def test_clones_never_run_it_and_skip_its_state():
  assert set(NEW).isdisjoint(ccmod._P138_SYNC)
  sh = Sim().cc
  cc = Sim().cc
  cc.pto_c, cc.pto_bus_last_c = -5, 30
  assert cc._p145_same(sh)                                           # its state is not compared


# ====================================================================== docs
def test_docs():
  c = src("CHANGELOG.md")
  assert "Phase 182" in c and "CORNER_PRETURN_OFF_WIRE" in c and "test_phase182" in c
  assert c.index("* Phase 182 (") < c.index("* Phase 176 (")
  r = src("tools/i6nv3_bench/STEERING_RULES.md")
  assert "CORNER_PRETURN_OFF_WIRE" in r and "Phase 182" in r
  rep = src("tools/i6nv3_bench/ROUTE8_REPORT.md")
  assert "## §212 " in rep and rep.index("## §211 ") < rep.index("## §212 ")
  v = src("opendbc_repo/opendbc/car/hyundai/values.py")
  assert "Kill: CORNER_PRETURN_OFF_WIRE = False (= 6629c4257b)" in v
