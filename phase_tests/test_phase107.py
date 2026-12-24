"""Phase 107: corner anticipation, hands-off (controlsd ANT_*, values.py ANT_FIRM_*, CarControlSP.cornerAhead).
  107a pre-turn: the wheel starts toward a coming curve ~0.5 s before the action does, at most ANT_ENTRY_GAIN of the
       coming curvature / ANT_ENTRY_CAP_DEG, handed over to the action without a step or a dip (replaces Phase 78);
  107b pre-unwind: the wheel starts giving a curve back before the action does, at most ANT_EXIT_GAIN of the request;
  107c firm-up: while a pre-turn builds, the hands-off ACI gain is raised toward its own error-boost ceiling - never
       with a hand on the wheel, never above that ceiling, never faster than the 37a rise cap;
  107d jerk shaping of both.
Exclusions: press (+ hold-off), blinker / lane change / dropout (usable context), turn desire, weak lines, speed band,
lateral off. Kill switches restore Phase 104 bit for bit."""
import math
import types

import numpy as np
import pytest

from phase_tests.harness import Sim
from phase_tests.harness_noncontrol import FakeParams  # noqa: F401 (stub install side effect)
from phase_tests import test_noncontrol_controlsd_state as H
import openpilot.selfdrive.controls.controlsd as cd
from openpilot.selfdrive.modeld.constants import ModelConstants
from opendbc.car.hyundai.values import CarControllerParams as P
import opendbc.car.hyundai.carcontroller as ccmod

KPH = 1 / 3.6
DT = 0.01
TI = np.array(ModelConstants.T_IDXS, dtype=np.float64)
DEG_PER = ([40, 60, 80, 100], [2.85, 3.12, 3.45, 3.74])
NAMES = [n for n in dir(cd) if n.startswith("ANT_")]
SHIPPED = {k: getattr(cd, k) for k in NAMES}


class VM:
  def update_params(self, x, sr):
    pass

  def get_steer_from_curvature(self, curv, v, roll):
    return math.radians(curv * 1e3 * float(np.interp(v * 3.6, *DEG_PER)))

  def calc_curvature(self, a, v, r):
    return math.degrees(a) / float(np.interp(v * 3.6, *DEG_PER)) * 1e-3


@pytest.fixture(autouse=True)
def keep():
  saved = {k: getattr(cd, k) for k in NAMES}
  firm = P.ANT_FIRM
  cd.ANT_PRETURN = True          # the behaviour under test (shipped ON since the owner decision 12-01, see test_shipped_values_and_schema)
  yield
  for k, v in saved.items():
    setattr(cd, k, v)
  P.ANT_FIRM = firm


def plan(v, kroad, t, delay=0.3, desire=None, prob=1.0):
  """model frame at time t whose plan follows the road curvature kroad(time); modeld's action for it"""
  tt = np.linspace(0, 10, 2001); kk = kroad(t + tt)
  psi = np.concatenate(([0.0], np.cumsum(0.5 * (kk[1:] + kk[:-1]) * np.diff(tt)))) * v
  meta = types.SimpleNamespace(laneChangeState=0, laneChangeDirection=0)
  if desire is not None:
    meta.desireState = desire
  m = types.SimpleNamespace(orientation=types.SimpleNamespace(z=np.interp(TI, tt, psi).tolist()),
                            action=types.SimpleNamespace(desiredCurvature=0.0), position=types.SimpleNamespace(x=[0.0] * 33),
                            laneLineProbs=[prob] * 4, meta=meta)
  mf = cd._ModelFrame(m, int(round(t * 100)))
  t1 = delay + cd.ENTRY_LEAD_FRAME_S
  return mf, 2.0 * float(np.interp(t1, TI, mf.psi_plan)) / (v * t1) - float(kroad(t))


def curve(K=1.4e-3, t0=5.0, ramp=2.5, hold=6.0):
  return lambda t: K * np.clip((t - t0) / ramp, 0, 1) * np.clip((t0 + 2 * ramp + hold - t) / ramp, 0, 1)


def drive(v_kph=80.0, kroad=None, T=20.0, usable=lambda t: True, pressed=lambda t: False, **kw):
  """controlsd._anticipate over a synthetic drive: rows (t, road, action, add, cornerAhead)"""
  v = v_kph * KPH; kroad = kroad or curve()
  s = types.SimpleNamespace(_model_lat_delay=0.3, VM=VM())
  s._ant_profile = lambda mf, vv: cd.Controls._ant_profile(s, mf, vv)
  rows = []; mf = act = None
  for i in range(int(T / DT)):
    t = i * DT
    if i % 5 == 0:
      mf, act = plan(v, kroad, t, **kw)
    a = cd.Controls._anticipate(s, mf, types.SimpleNamespace(vEgo=v, steeringPressed=pressed(t)), act, usable(t))
    rows.append((t, float(kroad(t)), act, a, s._ant_firm))
  return np.array(rows)


def cross(t, x, thr):
  i = np.flatnonzero(x >= thr)
  return t[i[0]] if len(i) else None


# ------------------------------------------------------------------ shipped values / kill identity
def custom_ord(name):
  from openpilot.cereal import custom
  return custom.CarControlSP.schema.fields[name].proto.ordinal.explicit


def test_shipped_values_and_schema():
  assert SHIPPED['ANT_PRETURN'] and SHIPPED['ANT_FIRM'] and SHIPPED['ANT_JERK'] and P.ANT_FIRM       # 107a ON (owner decision, report 140)
  assert not SHIPPED['ANT_UNWIND']                                                           # 107b shipped OFF (exit drifts out in the sim)
  assert cd.ANT_ENTRY_GAIN == 0.25 and cd.ANT_ENTRY_CAP_DEG == 1.0 and cd.ANT_EXIT_GAIN == 0.15 and cd.ANT_EXIT_CAP_DEG == 1.0
  assert cd.ANT_V_MS[0] == pytest.approx(30 * KPH) and cd.ANT_V_MS[3] == pytest.approx(130 * KPH)
  assert P.ACIGAIN_PRESS_RAW_NM == 350.0 and P.FAST_RETURN_TOP_NM == 280.0          # press thresholds untouched
  assert P.ANT_GAIN_SHADOW and custom_ord("cornerAheadAddDeg") == 11
  from openpilot.cereal import custom
  assert custom.CarControlSP.schema.fields["cornerAhead"].proto.ordinal.explicit == 10
  assert cd.STEER_FLAG_ENTRY_LEAD == 1 << 13                                          # no new telemetry bit


def ctl_run(s, n=900):
  """state_control over a curve the plan builds up and unwinds (orientation from the road), 75 km/h"""
  cs = s.sm['carState']; cs.vEgo = 21.0; s.VM = VM(); out = []
  kroad = curve(1.5e-3, t0=2.0, ramp=2.0, hold=2.0)
  for i in range(n):
    if i % 5 == 0:
      mf_m, act = plan(21.0, kroad, i * DT)
      m = H.mk_model(fallback=act)
      m.orientation = mf_m.ref.orientation
      s.sm['modelV2'] = m; s.sm.logMonoTime['modelV2'] = i
    CC, _ = cd.Controls.state_control(s)
    out.append((float(CC.actuators.curvature), int(s.steer_flags), float(getattr(s, '_ant_firm', 0.0))))
  return out


def test_kill_switches_restore_phase_104():
  for k in ("ANT_PRETURN", "ANT_UNWIND", "ANT_FIRM"):
    setattr(cd, k, False)
  called = []
  orig = cd.Controls._anticipate
  cd.Controls._anticipate = lambda *a: called.append(1) or 0.0
  try:
    off = ctl_run(H.mk_controls())
  finally:
    cd.Controls._anticipate = orig
  assert not called and all(f == 0.0 for _, _, f in off)                      # never reached, no cornerAhead
  for k in ("ANT_PRETURN", "ANT_UNWIND", "ANT_FIRM"):
    setattr(cd, k, True)
  on = ctl_run(H.mk_controls())
  cd.ANT_UNWIND = False
  shipped = ctl_run(H.mk_controls())
  assert max(abs(a[0] - b[0]) for a, b in zip(shipped, off)) > 1e-5
  assert max(abs(a[0] - b[0]) for a, b in zip(on, off)) > 1e-5                # and ON does act on this drive
  assert any(f > 0.5 for _, _, f in on)


def test_car_controller_kill_and_zero_corner_are_bit_identical():
  def run(firm_switch, ca):
    P.ANT_FIRM = firm_switch
    s = Sim(); s.cc._cc_sp.cornerAhead = ca; w = 0.0; out = []
    for i in range(600):
      cmd = 3.0 * math.sin(i * 0.01)
      s.step(v=22.0, cmd=cmd, wheel=w, tq=10.0)
      m = s.lkas_alt(); w += 0.3 * (m['ADAS_StrAnglReqVal'] - w)
      out.append((m['ADAS_StrAnglReqVal'], m['ADAS_ACIAnglTqRedcGainVal'], s.cc.steer_debug_flags))
    return out
  ref = run(False, 0.0)
  assert run(True, 0.0) == ref and run(False, 1.0) == ref


# ------------------------------------------------------------------ 107a pre-turn
@pytest.mark.parametrize("v_kph,K", [(60.0, 2.0e-3), (80.0, 1.4e-3), (100.0, 1.0e-3)])
def test_pre_turn_leads_the_action_and_hands_over_without_step_or_dip(v_kph, K):
  r = drive(v_kph, curve(K))
  t, road, act, add = r[:, 0] - 5.0, r[:, 1], r[:, 2], r[:, 3]
  dpk = float(np.interp(v_kph, *DEG_PER)) * 1e3
  thr = 0.25 / dpk                                                                # 0.25 deg of wheel: felt motion
  t_cmd, t_act = cross(t, act + add, thr), cross(t, act, thr)
  assert t_act - t_cmd >= 0.4                                                     # >= 0.4 s earlier than the action alone
  assert -1.2 <= t_cmd <= -0.4                                                    # 0.4-1.2 s before the road curve starts
  assert np.abs(add).max() * dpk <= cd.ANT_ENTRY_CAP_DEG + 1e-6                    # cap
  assert np.abs(add).max() <= cd.ANT_ENTRY_GAIN * K + 1e-9                         # <= 25 % of the coming curvature
  ent = (t > -1.5) & (t < 3.0); c = (act + add)[ent]; a = act[ent]
  dip = lambda x: (np.maximum.accumulate(x) - x).max()                            # noqa: E731
  assert dip(c) <= dip(a) + 1e-7 # no dip of its own (the action formula has one)
  h = c[(t[ent] > -0.2) & (t[ent] < 1.0)]; w = h[:len(h) // 5 * 5].reshape(-1, 5).mean(1)
  assert np.diff(w).min() > 0.0                                                   # 20 Hz mean still rising through the hand-over
  assert (np.maximum.accumulate(h) - h).max() * dpk < 0.08                        # within a model frame < 0.08 deg back (band 0.10-0.15)
  assert abs(add[(t > 3.0) & (t < 6.5)]).max() < 0.01e-3                           # steady curve: the action alone


def test_pre_turn_is_mirror_symmetric():
  a = drive(80.0, curve(1.4e-3))[:, 3]; b = drive(80.0, curve(-1.4e-3))[:, 3]
  assert np.allclose(a, -b, atol=1e-12)


def test_straight_and_steady_curve_get_nothing():
  assert np.abs(drive(80.0, lambda t: 0.0 * t)[:, 3]).max() == 0.0
  assert np.abs(drive(80.0, lambda t: 0.3e-3 + 0.0 * t)[:, 3]).max() == 0.0     # gentle bend below ANT_ENTRY_K
  r = drive(80.0, lambda t: 1.4e-3 + 0.0 * t)
  assert np.abs(r[200:, 3]).max() < 1e-9 and r[:, 4].max() == 0.0


# ------------------------------------------------------------------ 107b pre-unwind
@pytest.mark.parametrize("v_kph,K", [(60.0, 2.0e-3), (80.0, 1.4e-3)])
def test_pre_unwind_starts_early_and_gives_back_at_most_its_share(v_kph, K):
  cd.ANT_UNWIND = True
  r = drive(v_kph, curve(K), T=18.0)
  t, act, add = r[:, 0] - (5.0 + 2.5 + 6.0), r[:, 2], r[:, 3]      # 0 = the road starts to unwind
  dpk = float(np.interp(v_kph, *DEG_PER)) * 1e3
  ex = t > -3.0
  thr = 0.25 / dpk
  t_cmd = cross(t[ex], (K - (act + add))[ex], thr); t_act = cross(t[ex], (K - act)[ex], thr)
  assert t_act - t_cmd >= 0.3                                                       # unwinding starts earlier
  assert -1.2 <= t_cmd <= -0.3
  give = -add[ex]
  assert give.max() <= cd.ANT_EXIT_GAIN * np.abs(act[ex]).max() + 1e-9 and give.max() * dpk <= cd.ANT_EXIT_CAP_DEG + 1e-6
  assert np.all(add[ex] <= 1e-12)                                                   # only ever toward straight
  assert abs(add[t > 3.0]).max() < 0.01e-3


def test_unwind_kill_switch():
  cd.ANT_UNWIND = False
  r = drive(80.0, curve(1.4e-3), T=18.0)
  assert r[r[:, 0] > 12.0, 3].min() >= -1e-12


# ------------------------------------------------------------------ 107d jerk
def jerk(x):
  return np.abs(np.diff(x * 1e3 * 3.45, 3)).max() / DT ** 3                          # deg/s^3 at 80 km/h


def test_jerk_shaping_bounds_the_add():
  r = drive(80.0, curve(1.4e-3, ramp=0.8), T=18.0)                                  # a short, sharp entry
  j_on = jerk(r[:, 3])
  cd.ANT_JERK = False
  j_off = jerk(drive(80.0, curve(1.4e-3, ramp=0.8), T=18.0)[:, 3])
  j_act = jerk(r[:, 2])
  assert j_on < 0.2 * j_off and j_on < 0.05 * j_act                                  # two 0.12 s stages vs one 0.05 s; vs the 20 Hz action


# ------------------------------------------------------------------ exclusions / no authority under press
def test_press_stops_it_and_holds_off():
  r = drive(80.0, curve(1.4e-3), pressed=lambda t: 3.8 <= t < 4.2)
  t, add, firm = r[:, 0], r[:, 3], r[:, 4]
  assert firm[(t >= 3.8) & (t < 5.18)].max() == 0.0                                # press + 1 s hold-off: no firm-up
  base = drive(80.0, curve(1.4e-3))
  m = (t >= 4.3) & (t < 5.2)
  assert np.all(np.abs(add[m]) <= np.abs(base[m, 3]) + 1e-12)                       # never more pre-turn than without the press
  assert abs(add[(t >= 5.0) & (t < 5.2)]).max() < 0.05 * abs(base[:, 3]).max()     # faded under the hold-off


@pytest.mark.parametrize("case", ["unusable", "turn_desire", "weak_lines", "slow", "fast"])
def test_exclusions(case):
  kw = dict(v_kph=80.0)
  if case == "unusable":
    kw["usable"] = lambda t: False                    # blinker / lane change / dropout / press: controlsd's lc_ok
  elif case == "turn_desire":
    kw["desire"] = [0.0, 0.9, 0.0, 0.0, 0.0, 0.0, 0.0]
  elif case == "weak_lines":
    kw["prob"] = 0.3
  elif case == "slow":
    kw["v_kph"] = 28.0
  else:
    kw["v_kph"] = 132.0
  r = drive(kroad=curve(1.4e-3), **kw)
  assert np.abs(r[:, 3]).max() == 0.0 and r[:, 4].max() == 0.0


def test_lateral_off_resets_and_publishes_zero():
  s = H.mk_controls(); s._ant_lp1 = s._ant_lp2 = 1e-3; s._ant_firm = 1.0
  s.get_lat_active = lambda sm: False
  cd.Controls.state_control(s)
  assert s._ant_lp1 == s._ant_lp2 == s._ant_firm == 0.0
  from openpilot.sunnypilot.selfdrive.controls import controlsd_ext as X
  src = open(X.__file__).read()
  assert "CC_SP.cornerAhead = min(max(ca, 0.0), 1.0) if math.isfinite(ca) else 0.0" in src


# ------------------------------------------------------------------ 107c firm-up (car controller)
def firm_run(ca, n=400, v_kph=80.0, tq=lambda i: 10.0, blinker=lambda i: False, cmd=lambda i: 0.0, pressed=None):
  s = Sim(); w = 0.0; rows = []
  for i in range(n):
    s.cc._cc_sp.cornerAhead = ca(i) if callable(ca) else ca
    kw = {} if pressed is None else dict(pressed=pressed(i))
    s.step(v=v_kph * KPH, cmd=cmd(i), wheel=w, tq=tq(i), blinker=blinker(i), **kw)
    m = s.lkas_alt(); w += 0.3 * (m['ADAS_StrAnglReqVal'] - w)
    rows.append((m['ADAS_ACIAnglTqRedcGainVal'], float(s.cc.aci_gain_last), float(s.cc.ant_firm), bool(s.cc.driver_pressed)))
  return np.array(rows, dtype=float)


def test_firm_up_raises_the_hands_off_gain_within_its_own_ceiling_and_rate():
  head = firm_run(0.0); firm = firm_run(lambda i: 1.0 if i >= 200 else 0.0)
  assert np.array_equal(head[:200], firm[:200])
  assert firm[200:, 0].max() > head[200:, 0].max() + 0.04                           # firmer before the corner
  assert firm[:, 0].max() <= 1.0 + 1e-9
  ceil = min(1.0, 2.0 * float(np.interp(80.0, [0, 20, 40, 120], [0.18, 0.30, 0.75, 0.95])))
  assert firm[:, 1].max() <= ceil + 0.004                                           # the hands-off error-boost ceiling
  assert np.diff(firm[:, 1]).max() <= float(np.interp(80.0, P.ACIGAIN_RATE_UP_CAP_SPEEDS_KPH, P.ACIGAIN_RATE_UP_CAP_V)) + 1e-9


@pytest.mark.parametrize("hand", ["eps_press", "resting_hand", "after_press", "blinker"])
def test_firm_up_never_with_a_hand_or_blinker(hand):
  kw = {}
  if hand == "eps_press":
    kw["tq"] = lambda i: 450.0 if 150 <= i < 300 else 10.0
  elif hand == "resting_hand":
    kw["tq"] = lambda i: 160.0 if i >= 150 else 10.0         # a resting hand: above the yield start, below the EPS press
  elif hand == "after_press":
    kw["tq"] = lambda i: 450.0 if 100 <= i < 150 else 10.0   # within ANT_FIRM_QUIET_FRAMES of the press
    kw["n"] = 240
  else:
    kw["blinker"] = lambda i: i >= 150
  head = firm_run(0.0, **kw); firm = firm_run(1.0, **kw)
  m = slice(150, None)
  assert firm[m, 2].max() == 0.0                                                     # firm-up not in use
  assert np.all(firm[m, 0] <= head[m, 0] + 1e-9)                                    # never more authority than without it


def test_firm_up_off_during_driver_pressed_and_fast_return_aftermath():
  kw = dict(tq=lambda i: 600.0 if 100 <= i < 250 else 10.0, n=500)
  firm = firm_run(1.0, **kw); head = firm_run(0.0, **kw)
  drv = firm[:, 3] > 0
  assert drv.any() and firm[drv, 2].max() == 0.0
  assert np.all(firm[100:350, 0] <= head[100:350, 0] + 1e-9)                         # press and its 1 s aftermath


def test_gain_function_firm_never_exceeds_full_boost():
  for v in (40.0, 60.0, 80.0, 100.0, 120.0):
    for err in (0.0, 0.3, 1.0, 5.0):
      boost = ccmod.compute_torque_reduction_gain(0.0, v, True, 2.0, 50.0, rate_dn_floor=2.0)       # target: full error boost
      g = ccmod.compute_torque_reduction_gain(0.0, v, True, 2.0, err, rate_dn_floor=2.0, firm=1.0)
      assert g <= boost + 1e-9
      g0 = ccmod.compute_torque_reduction_gain(0.0, v, False, 0.5, err, firm=1.0)
      assert g0 <= 0.5                                                                # lateral off: no rise


# ------------------------------------------------------------------ head-equivalent gain under a hand (add removed)
def add_run(add, n=500, shadow=True, wheel=None, t_end=200):
  """the request carries `add` deg of anticipation (pulse from 1 s, fading over 0.3 s after t_end), a press from frame
  190; the wheel either follows the wire hands-off or replays `wheel` (as the open-loop replay: same wheel for both)"""
  keep = P.ANT_GAIN_SHADOW, P.ANT_WIRE_SHADOW
  P.ANT_GAIN_SHADOW = shadow
  P.ANT_WIRE_SHADOW = False      # Phase 107's own gain cap (Phase 120 moves it to the wire: test_phase120.py)
  try:
    s = Sim(); w = 0.0; rows = []
    for i in range(n):
      a = add * (1.0 if 100 <= i < t_end else max(0.0, 1.0 - (i - t_end) / 30.0) if i >= t_end else 0.0)
      s.cc._cc_sp.cornerAheadAddDeg = a
      tq = 450.0 if 190 <= i < 300 else 10.0
      if wheel is not None:
        w = wheel[i]
      s.step(v=22.0, cmd=2.0 + a, wheel=w, tq=tq)
      m = s.lkas_alt(); tx = m['ADAS_StrAnglReqVal']; g = m['ADAS_ACIAnglTqRedcGainVal']
      rows.append((tx, g, w, tq >= 120 or s.cc.driver_pressed))
      if wheel is None and tq < 120:
        w += 0.05 * (tx - w)
    return np.array(rows, dtype=float)
  finally:
    P.ANT_GAIN_SHADOW, P.ANT_WIRE_SHADOW = keep


@pytest.mark.usefixtures("before_phase217")   # (Phase 217, later: the press floor held off - the rule this test pins: under a press no more gain, force or bus motion than the build before)
def test_no_gain_from_the_add_carries_into_a_press():
  head = add_run(0.0)
  for add in (1.0, -1.0):
    c = add_run(add, wheel=head[:, 2])
    hand = c[:, 3] > 0
    assert np.all(c[hand, 1] <= head[hand, 1] + 1e-9)
    assert np.all(c[hand, 1] * np.abs(c[hand, 0] - c[hand, 2]) <= head[hand, 1] * np.abs(head[hand, 0] - head[hand, 2]) + 1e-6)
    assert np.diff(c[:, 1]).max() <= 0.04 + 1e-9                                    # back from a cap under the 37a rise cap


def test_gain_shadow_kill_and_zero_add_are_identical():
  ref = add_run(0.0, shadow=False)
  assert np.array_equal(add_run(0.0, shadow=True), ref)
