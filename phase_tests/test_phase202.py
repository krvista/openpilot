"""Phase 202: an angle that stands ON a wheel sensor's value is not across that wheel (values.py POST_STEP_ON_WHEEL).

On a hand frame the avoidance add (Phase 183) and the pre-turn removal (Phase 182) put the angle sent into the range
between the build's angle and the wheel, and where the window cannot get it there they lower the gain with
_cc_force_gain - to 0 when the angle is on the other side of the wheel than the build's. The range ends exactly on a
sensor's value, and that side test compared the floats as they arrive: both sensors are CAN count x 0.1, the angle sent is
count / 10.0. For a third of the counts these are not the same float, and an angle on the wheel - no force at all in that
sensor's frame - was read as across it: gain 0 and 25 frames of climb back, on the road with and without a hand.

Pinned here: the shipped values; the two gain drops of drive f4 (12-22) with their logged numbers; how often the two
float forms differ; the function's contract by brute force over every count within +-300 deg, with the sensors as the
CAN parser gives them, as carState carries steeringAngleDeg (a float32) and in the angle's own form (never more force
than the build's message in either frame, 0 with the angle a whole step across a wheel, and otherwise the gain that
count arithmetic gives); the scope (the catch-up step's calls
keep the old test unless POST_STEP_ON_WHEEL_CATCHUP is on); on drives through the whole controller with a following
wheel, road shocks and hands at 30 - 120 km/h: the angle sent is never changed, the gain is never above the gain entering
the two steps and never above 0 with the angle a step across a sensor, and every frame that differs had the angle on a
sensor's value and the gain at 0; the kill, with Phase 201 on and off."""
import ast
import hashlib
import inspect
import math
import random
import textwrap

import numpy as np
import pytest

import opendbc.car.hyundai.carcontroller as ccmod
from opendbc.car.hyundai.values import CarControllerParams as P
from phase_tests import test_phase201 as p201
from phase_tests.harness import Sim

KPH = 1 / 3.6
C = ccmod.CarController
STEP_STATE = ("la_", "pto_")      # the state of the two steps (the tolerance has none of its own)
SWITCHES = ("POST_STEP_ON_WHEEL", "POST_STEP_ON_WHEEL_CATCHUP", "POST_STEP_ON_WHEEL_DEG", "POST_STEP_BEYOND_LIMIT")


@pytest.fixture(autouse=True)
def _restore():
  saved = {k: getattr(P, k) for k in SWITCHES}
  yield
  for k, v in saved.items():
    setattr(P, k, v)


@pytest.fixture
def _before_phase203():
  """the two digests of test_kill_is_the_build_before (message and controller state with the switch off, with Phase 201
  on and off) are those of the build before Phase 203 (within 2 s of a press the message gain goes to 0 while the bus
  angle stands a degree or more beyond the wheel, and the step keeps four values of its own on the controller): held off
  on that test, its own tests are in test_phase203.py"""
  saved = P.PULL_AWAY_CUT
  P.PULL_AWAY_CUT = False
  yield
  P.PULL_AWAY_CUT = saved


def _set(on=True, catchup=False, limit=True):
  P.POST_STEP_ON_WHEEL, P.POST_STEP_ON_WHEEL_CATCHUP, P.POST_STEP_BEYOND_LIMIT = on, catchup, limit


def test_shipped_values():
  assert P.POST_STEP_ON_WHEEL is True and P.POST_STEP_ON_WHEEL_CATCHUP is False and P.POST_STEP_ON_WHEEL_DEG == 1e-4
  assert P.POST_STEP_BEYOND_LIMIT is True and P.CORNER_PRETURN_OFF_WIRE and P.LANE_AVOID_RELEASE_OFF_WIRE and P.CMD_CATCHUP
  # the hand tests and the press thresholds are not this phase's
  assert (P.LANE_AVOID_OFF_WIRE_HARD_NM, P.FAST_RETURN_NM, P.ACIGAIN_PRESS_RAW_NM, P.FAST_RETURN_TOP_NM) == (115.0, 120.0, 350.0, 280.0)


# ====================================================================== the float forms of one 0.1 deg count
def _f(c, form):
  """a sensor count as the controller gets it: 'x' = count x 0.1 (the CAN parser: STEERING_ANGLE_2), 'f' = the same as
  a float32 (steeringAngleDeg, which carState carries as one), 'd' = count / 10.0 (the form of the angle sent)"""
  return c * 0.1 if form == "x" else (float(np.float32(c * 0.1)) if form == "f" else c / 10.0)


def test_the_two_float_forms_of_a_count():
  K = range(-3000, 3001)
  ne = [k for k in K if k * 0.1 != k / 10.0]
  assert len(ne) == 2026 and all(abs(k * 0.1) > abs(k / 10.0) for k in ne)            # a third, always the larger float
  assert max(abs(k * 0.1 - k / 10.0) for k in K) < 1e-13
  ne32 = [k for k in K if _f(k, "f") != k / 10.0]
  assert len(ne32) == 4800 and max(abs(_f(k, "f") - k / 10.0) for k in K) < 1.3e-5
  # the tolerance: above a float32's rounding over the signals' whole range (16 bit x 0.1 deg), 1000 times below a step
  assert max(abs(_f(k, "f") - k / 10.0) for k in range(-32767, 32768)) < P.POST_STEP_ON_WHEEL_DEG <= 0.1 / 1000 + 1e-18
  # what the side test made of an angle exactly on the sensor's count, the build's angle one step farther from 0
  _set(on=False)
  across = sum(C._cc_force_gain(1.0, (k + (1 if k > 0 else -1)) / 10.0, k / 10.0, k * 0.1, k * 0.1, True, True) == 0.0 for k in K)
  near = sum(C._cc_force_gain(1.0, (k - (1 if k > 0 else -1)) / 10.0, k / 10.0, k * 0.1, k * 0.1, True, True) == 0.0 for k in K if k)
  assert (across, near) == (2026, 0)
  _set(on=True)
  assert not any(C._cc_force_gain(1.0, (k + s) / 10.0, k / 10.0, k * 0.1, k * 0.1, True, True) != 1.0 for k in K for s in (1, -1))


# ====================================================================== the two gain drops of drive f4, logged numbers
# the calls of the last step as the replay of the drive made them: (the build's gain, the build's angle, the angle sent,
# steeringAngleDeg, STEERING_ANGLE_2)
F4_666 = (0.8160000000000001, -2.6, -2.4, -1.2999999523162842, -2.4000000000000004)     # 77 km/h, a road shock, no hand
F4_844 = (0.108, 5.0, 4.8, 2.5999999046325684, 4.800000000000001)                        # 65 km/h, a hand


def test_f4_666_65_the_angle_on_steering_angle_2_keeps_the_gain():
  g, ref, ang, wheel, s2 = F4_666
  assert ang != s2 and abs(ang - s2) < 1e-15 and s2 == -24 * 0.1
  _set(on=False)
  assert C._cc_force_gain(g, ref, ang, wheel, s2, True, True) == 0.0                  # as driven
  assert C._cc_force_gain(g, ref, ang, wheel, -24 / 10.0, True, True) == g            # (the same count in the angle's form)
  _set(on=True)
  assert C._cc_force_gain(g, ref, ang, wheel, s2, True, True) == g
  # through both steps from the state of the frame before (test_phase201's record of the drive): the angles as logged
  # with the switch on and off, the limit on and off; the gain 0 as logged, and the build's with the switch on
  st, fr = p201.F4_666
  for limit in (False, True):
    _set(on=False, limit=limit)
    off = p201._steps(st, fr, limit)
    _set(on=True, limit=limit)
    on = p201._steps(st, fr, limit)
    assert [r[0] for r in off] == [r[0] for r in on] == [-25, -24] and [r[2:] for r in off] == [r[2:] for r in on]
    assert off[0][1] == on[0][1] == 0.776 and off[1][1] == 0.0 and on[1][1] == fr[1][6] == g


def test_f4_844_03_the_same_with_a_hand_on_the_wheel():
  g, ref, ang, wheel, s2 = F4_844
  assert ang != s2 and abs(ang - s2) < 1e-15 and s2 == 48 * 0.1
  _set(on=False)
  assert C._cc_force_gain(g, ref, ang, wheel, s2, True, True) == 0.0                  # as driven
  _set(on=True)
  assert C._cc_force_gain(g, ref, ang, wheel, s2, True, True) == g                    # the build's gain, no more


# ====================================================================== the contract, every count within +-300 deg
def _exact(g, ref, ang, w, s, side):
  """the gain in count arithmetic: 0 across a wheel (side), else the largest on the 0.004 grid with
  gain x |ang - wheel| <= g x |ref - wheel| in both frames"""
  num, den = 1, 1
  for x in (w, s):
    gn, gs = abs(ref - x), abs(ang - x)
    if side and (ang - x) * (ref - x) < 0:
      return 0.0
    if gs > gn and gn * den < num * gs:
      num, den = gn, gs
  return g if num >= den else math.floor(g * (num / den) / 0.004 + 1e-6) * 0.004


@pytest.mark.parametrize("forms", ["xx", "fx", "dd", "dx", "xd"])
def test_contract_over_the_grid(forms):
  """ang on every count, the build's angle 1 or 3 steps to either side, STEERING_ANGLE_2 within 2 steps of the angle,
  steeringAngleDeg 0 .. 2 deg from it; forms: the float form of (steeringAngleDeg, STEERING_ANGLE_2)"""
  g, tol = 0.816, P.POST_STEP_ON_WHEEL_DEG
  fw, fs = forms
  n = kept = restored = lower = 0
  for k in range(-3000, 3001):
    ang = k / 10.0
    for ds in (-2, -1, 0, 1, 2):
      s_c = k + ds
      s2 = _f(s_c, fs)
      for dw in (-20, -7, -1, 0, 1, 7, 20):
        w_c = s_c + dw
        wheel = _f(w_c, fw)
        for dr in (-3, -1, 1, 3):
          ref = (k + dr) / 10.0
          P.POST_STEP_ON_WHEEL = True
          out = C._cc_force_gain(g, ref, ang, wheel, s2, True, True)
          want = _exact(g, k + dr, k, w_c, s_c, True)
          n += 1
          # never more force than the build's message in either frame, in the floats the function was given (the slack
          # is the function's own, as before: 1e-9 deg in the comparison, 1e-6 of a 0.004 step in the floor) - and a
          # force the other way than the build's only within the tolerance
          for wh in (wheel, s2):
            assert out * abs(ang - wh) <= g * abs(ref - wh) + 1e-9 * g + 4e-9 * abs(ang - wh) + 1e-12, (forms, k, ds, dw, dr, out)
            assert out == 0.0 or (ang - wh) * (ref - wh) >= 0.0 or abs(ang - wh) <= tol, (forms, k, ds, dw, dr, out)
          # a whole step across a wheel: 0. Else the gain of count arithmetic - with a float32 sensor at most one
          # 0.004 step below it (its rounding in the force ratio), never above
          if want == 0.0:
            assert out == 0.0, (forms, k, ds, dw, dr, out)
          elif fw == "f":
            assert want - 0.004 - 1e-12 <= out <= want + 1e-12, (forms, k, ds, dw, dr, out, want)
            lower += out < want - 1e-12
          else:
            assert out == want, (forms, k, ds, dw, dr, out, want)
          kept += out > 0.0
          if abs(dr) == 1 and dw in (-1, 0, 1, 7):
            # the switch off: the same or 0 - and 0 only with the angle on a sensor's count
            P.POST_STEP_ON_WHEEL = False
            old = C._cc_force_gain(g, ref, ang, wheel, s2, True, True)
            assert old == out or (old == 0.0 and (k == s_c or k == w_c)), (forms, k, ds, dw, dr, old, out)
            restored += old != out
  assert n == 6001 * 5 * 7 * 4 and kept > n // 10
  # the angle's own float form on both sensors: the test never misread, the tolerance changes nothing
  assert (restored == 0) is (forms == "dd"), (forms, restored)
  assert lower == 0 or fw == "f"


def test_contract_without_the_side_test_and_without_a_sensor():
  # side False (the calls that only bound the force): the tolerance is not read at all
  for on in (False, True):
    P.POST_STEP_ON_WHEEL = on
    assert C._cc_force_gain(0.816, -2.6, -2.4, -1.2999999523162842, -2.4000000000000004, True, False) == 0.816
    assert C._cc_force_gain(0.8, 1.0, 1.4, 1.2, 1.2000000000000002, True, False) == 0.8
    assert C._cc_force_gain(0.8, 1.0, 1.6, 1.2, 1.2000000000000002, True, False) == pytest.approx(0.4)
    assert C._cc_force_gain(0.8, 1.0, 1.4, 1.2, None, False, True) == 0.0            # no STEERING_ANGLE_2: 0, as before
  # an angle really across by the smallest amount a sensor can show (one count, less a float32's rounding) is across
  P.POST_STEP_ON_WHEEL = True
  for c in (-2999, -24, -1, 1, 13, 48, 2999):
    for side in (1, -1):
      for f in "xfd":
        assert C._cc_force_gain(1.0, (c + side) / 10.0, (c - side) / 10.0, _f(c, f), _f(c, f), True, True) == 0.0
  # the tolerance is the constant: wider, and a wheel 0.05 deg across counts as on it; 0 is the old test
  assert C._cc_force_gain(1.0, 1.0, 1.25, 1.2, 1.2, True, True) == 0.0
  P.POST_STEP_ON_WHEEL_DEG = 0.06
  assert C._cc_force_gain(1.0, 1.0, 1.25, 1.2, 1.2, True, True) == 1.0
  P.POST_STEP_ON_WHEEL_DEG = 0.0
  assert C._cc_force_gain(*F4_666[:5], True, True) == 0.0


def test_off_the_grid_only_the_side_test_has_the_tolerance():
  # no sensor gives these values (both are on the 0.1 deg grid): they tell the form of the rule. The angle 5e-5 deg
  # across both sensors, the build's 1e-5 deg short of them: the side test lets it pass and the force bound still
  # judges the frame - the ratio of the two distances (the old test: 0; a rule that skipped the frame: the whole gain)
  a = (1.0, 1.2 + 1e-5, 1.2 - 5e-5, 1.2, 1.2, True, True)
  _set(on=True)
  assert C._cc_force_gain(*a) == 0.2
  # the width: half the tolerance across is on the wheel, twice the tolerance across is across
  assert C._cc_force_gain(1.0, 1.0, 1.2 + 0.5 * P.POST_STEP_ON_WHEEL_DEG, 1.2, 1.2, True, True) == 1.0
  assert C._cc_force_gain(1.0, 1.0, 1.2 + 2.0 * P.POST_STEP_ON_WHEEL_DEG, 1.2, 1.2, True, True) == 0.0
  _set(on=False)
  assert C._cc_force_gain(*a) == 0.0


# ====================================================================== the scope
def _calls(fn):
  """the _cc_force_gain calls in a method's source: the number of arguments of each (positional and keyword)"""
  tree = ast.parse(textwrap.dedent(inspect.getsource(fn)))
  return [len(c.args) + len(c.keywords) for c in ast.walk(tree)
          if isinstance(c, ast.Call) and isinstance(c.func, ast.Attribute) and c.func.attr == "_cc_force_gain"]


def test_scope_the_catchup_step_keeps_the_old_test():
  # the three calls of the trend catch-up step (Phase 162) say so; the five of the two angle steps do not
  assert _calls(C._cmd_catchup_bus) == [8, 8, 8] and _calls(C._lane_avoid_bus) == [7] and _calls(C._preturn_off_wire) == [7, 7, 7, 7]
  g, ref, ang, wheel, s2 = F4_666
  _set(on=True, catchup=False)
  assert C._cc_force_gain(g, ref, ang, wheel, s2, True, True, True) == 0.0            # a catch-up call: as before
  assert C._cc_force_gain(g, ref, ang, wheel, s2, True, True) == g
  _set(on=True, catchup=True)
  assert C._cc_force_gain(g, ref, ang, wheel, s2, True, True, True) == g              # with its switch: the same rule
  _set(on=False, catchup=True)                                                         # the kill is the whole phase
  assert C._cc_force_gain(g, ref, ang, wheel, s2, True, True, True) == 0.0 == C._cc_force_gain(g, ref, ang, wheel, s2, True, True)
  # every count: a catch-up call with its switch off is the call with the phase off
  for k in range(-3000, 3001, 7):
    for dr in (-1, 1):
      a = (k * 0.1, (k + 5) * 0.1), (float(np.float32(k * 0.1)), k * 0.1), ((k - 3) * 0.1, k * 0.1)
      for wheel, s2 in a:
        _set(on=False)
        old = C._cc_force_gain(0.5, (k + dr) / 10.0, k / 10.0, wheel, s2, True, True)
        _set(on=True, catchup=False)
        assert C._cc_force_gain(0.5, (k + dr) / 10.0, k / 10.0, wheel, s2, True, True, True) == old
        _set(on=True, catchup=True)
        with_flag = C._cc_force_gain(0.5, (k + dr) / 10.0, k / 10.0, wheel, s2, True, True, True)
        assert with_flag == C._cc_force_gain(0.5, (k + dr) / 10.0, k / 10.0, wheel, s2, True, True)


# ====================================================================== drives through the whole controller
@pytest.mark.parametrize("limit", [True, False])
def test_drive_the_catchup_step_keeps_its_cut_until_its_switch(monkeypatch, limit):
  """the trend catch-up step (Phase 162) on a drive at 105 km/h (a window of one 0.1 deg step): a hand of 180 Nm that
  turns the wheel finds its step still on the bus, the angle exactly on the STEERING_ANGLE_2 count, the build's angle
  one step farther. As shipped that call keeps the old test - gain 0, as with the phase off and as in the comparison
  build; with POST_STEP_ON_WHEEL_CATCHUP the frame keeps the gain the force bound gives. Neither switch moves an angle.
  With the Phase 201 limit as shipped and without it (the drive that does not depend on that phase)."""
  fg = C.__dict__["_cc_force_gain"].__func__
  seen = []

  def fg_(gain, ref, ang, wheel, s2, s2_ok, side, catchup=False):
    r = fg(gain, ref, ang, wheel, s2, s2_ok, side, catchup)
    if catchup and side:
      seen.append(((gain, ref, ang, wheel, s2, s2_ok, side), r))
    return r

  monkeypatch.setattr(C, "_cc_force_gain", staticmethod(fg_))
  out, cut = {}, []
  for name, on, cu in (("off", False, False), ("on", True, False), ("cu", True, True)):
    _set(on=on, catchup=cu, limit=limit)
    del seen[:]
    out[name] = _drive(12, 3800, 105.0, "x", True)[0]
    if name == "on":
      # the calls of the step that gave 0 where the same call with the tolerance keeps a gain
      cut = [a for a, r in seen if r == 0.0 and fg(*a) > 0.0]
  off, on, cu = out["off"], out["on"], out["cu"]
  assert [x[:2] for x in off] == [x[:2] for x in on] == [x[:2] for x in cu]             # the same angle on every frame
  assert cut and all(min(abs(a[2] - a[3]), abs(a[2] - a[4])) <= P.POST_STEP_ON_WHEEL_DEG for a in cut), cut
  first = next(k for k in range(len(on)) if on[k] != cu[k])
  assert on[:first] == cu[:first] and off[first][2] == 0.0 == on[first][2] and cu[first][2] > 0.0
  assert all(x[2] >= y[2] - 1e-12 for x, y in zip(cu, on))


@pytest.fixture
def rec(monkeypatch):
  """every controller records what the two steps got and gave this frame (t202), and - same state, same inputs - what they
  give with the switch the other way (the clones of Phase 145 do not run the steps)"""
  la, pt = C._lane_avoid_bus, C._preturn_off_wire

  def la_(self, CS, gain_tx, bus_tx, wheel, s2, gov_can, grip, tqa, active):
    if self.p145_kind is None:
      self.t202 = dict(b0=bus_tx, g0=gain_tx, gov=gov_can, wheel=wheel, s2=s2, la=(CS, gain_tx, bus_tx, wheel, s2, gov_can, grip, tqa, active),
                       st={k: v for k, v in vars(self).items() if k.startswith(STEP_STATE)})
    return la(self, CS, gain_tx, bus_tx, wheel, s2, gov_can, grip, tqa, active)

  def pt_(self, CS, gain_tx, bus_tx, wheel, s2, gov_can, hand, active):
    r = pt(self, CS, gain_tx, bus_tx, wheel, s2, gov_can, hand, active)
    if self.p145_kind is None:
      t, on = self.t202, P.POST_STEP_ON_WHEEL
      t.update(hand=bool(hand) or s2 is None, act=bool(active), g=r[0], n=r[1])
      after = {k: v for k, v in vars(self).items() if k.startswith(STEP_STATE)}
      for sw in (not on, on):        # the other way, then this way again: the second proves that the state was put back whole
        vars(self).update(t['st'])
        P.POST_STEP_ON_WHEEL = sw
        g1, b1 = la(self, *t['la'])
        t['other' if sw != on else 'again'] = pt(self, CS, g1, b1, wheel, s2, gov_can, hand, active)
      assert t['again'] == r and {k: v for k, v in vars(self).items() if k.startswith(STEP_STATE)} == after
    return r

  monkeypatch.setattr(C, "_lane_avoid_bus", la_)
  monkeypatch.setattr(C, "_preturn_off_wire", pt_)
  yield


def _drive(seed, n, v_kph, form="x", rough=False):
  """a drive with a wheel that follows the bus angle (4 frames of delay, a first-order lag) and two sensors that differ by a
  constant and, while the wheel moves, by its speed (up to 1.5 deg): steeringAngleDeg as carState carries it (a float32),
  STEERING_ANGLE_2 in the float form given (_f: 'x' as in the car); the request moves between curves, the pre-turn add and
  the share come and go. Events: a road
  shock (1 - 3 frames of 125 - 400 Nm; rough: the wheel jumps up to 0.5 deg with it), a hand that ramps up or grabs at once
  and holds or turns the wheel, a wheel that does not follow for a while. The wheel never reads the gain, so it is the
  same wheel for either switch. Returns (per frame (active, bus 0.1 deg, gain), the records of the fixture rec, the Sim)."""
  rng = random.Random(seed)
  s = Sim(); msgs = []; rows = []
  base = corner = share = w = diff = 0.0
  base_t = corner_t = share_t = 0.0
  bias = rng.uniform(-0.3, 0.3)
  past = [0.0] * 4
  ev, left, t, amp, ln, sg = "none", 0, 0, 0.0, 1, 1.0
  for k in range(n):
    if left <= 0:
      left, t = rng.randint(60, 220), 0
      ev = rng.choice(["none", "shock", "shock", "shock", "shock", "ramp", "step", "step", "turn", "stand"])
      base_t = rng.choice([0.0, 2.0, -2.0, 6.0, -6.0])
      corner_t = rng.choice([0.0, 0.0, 1.0, -1.0, 0.5, -0.5])
      share_t = rng.choice([0.0, 0.8, -0.8, 1.6, -1.6, 3.0, -3.0])
      sg, amp, ln = rng.choice([1.0, -1.0]), rng.uniform(125.0, 400.0), rng.randint(1, 3)
    left -= 1; t += 1
    base += max(min(base_t - base, 0.03), -0.03)
    corner += max(min(corner_t - corner, 0.01), -0.01)
    share += max(min(share_t - share, 0.1), -0.1)
    tq, held, w0 = rng.uniform(-30.0, 30.0), False, w
    if ev == "shock" and 30 <= t < 30 + ln:
      tq = sg * amp
      if rough and t == 30:
        w += rng.choice([1.0, -1.0]) * 0.1 * rng.randint(0, 5)
    elif ev == "ramp" and t >= 30:
      tq, held = sg * min(15.0 * (t - 30), 300.0), True
    elif ev == "step" and t >= 30:
      tq, held = sg * 200.0, True
    elif ev == "turn" and t >= 30:
      tq, held = sg * 180.0, True
      w += sg * 0.03
    if not held and ev != "stand":
      w += max(min(0.01 / 0.07 * (past[0] - w), 0.08), -0.08)
    diff += 0.3 * (max(min(12.0 * (w - w0), 1.2), -1.2) - diff)
    wheel, s2 = _f(int(round(w * 10.0)), "x"), _f(int(round((w + bias + diff) * 10.0)), form)
    s.step(v=v_kph * KPH, tq=tq, wheel=wheel, mdps_angle_2=s2, cmd=base + corner, corner_ahead_add_deg=corner,
           lane_avoid_withheld_deg=share, cruise_enabled=True, lane_prob_min=1.0, lfa_state=0)
    m = s.lkas_alt(); act = m["LKAS_ANGLE_ACTIVE"] == 2
    past.append(float(m["ADAS_StrAnglReqVal"]) if act else w); past.pop(0)
    msgs.append((act, int(round(float(m["ADAS_StrAnglReqVal"]) * 10.0)), float(m["ADAS_ACIAnglTqRedcGainVal"]) if act else 0.0))
    if hasattr(s.cc, "t202"):
      rows.append(dict(s.cc.t202, k=k, tq=tq, ev=ev))
  return msgs, rows, s


def _across(n, b0, r):
  """the angle sent (0.1 deg) a whole step or more on the other side of a sensor than the build's angle"""
  return any((n - x) * (b0 - x) < 0 for x in (int(round(r['wheel'] * 10.0)), int(round(r['s2'] * 10.0))))


def _look(rows):
  """the counts of a drive made with the switch on, the rules asserted on every frame"""
  c = dict(frames=0, hand=0, on_sensor=0, kept=0, across=0, shock_kept=0)
  for r in rows:
    if not r.get('act') or r['gov'] is None or r['g0'] is None:
      continue
    n, b0 = int(round(r['n'] * 10.0)), int(round(r['b0'] * 10.0))
    g_off, n_off = r['other'][0], int(round(r['other'][1] * 10.0))
    c['frames'] += 1
    # the angle sent is the same angle; the gain is never below the one without the switch, never above the gain
    # entering the two steps
    assert n == n_off, (r['k'], n, n_off)
    assert g_off - 1e-12 <= r['g'] <= r['g0'] + 1e-12, (r['k'], g_off, r['g'], r['g0'])
    on_sensor = n != b0 and (n == int(round(r['wheel'] * 10.0)) or n == int(round(r['s2'] * 10.0)))
    if r['hand']:
      c['hand'] += 1; c['on_sensor'] += on_sensor
      if _across(n, b0, r):         # a whole step across a wheel: 0, as before
        c['across'] += 1
        assert r['g'] == 0.0 == g_off, (r['k'], r['g'], g_off)
    if r['g'] != g_off:
      # the frames the switch changes: the angle exactly on a sensor's count, not across the other, the gain was 0
      assert on_sensor and g_off == 0.0 and not _across(n, b0, r), (r['k'], r)
      c['kept'] += 1; c['shock_kept'] += r['ev'] == "shock"
  return c


def test_drives_the_angle_is_untouched_and_only_frames_on_a_sensor_keep_their_gain(rec):
  _set(on=True)
  tot = dict()
  for v in (30.0, 60.0, 90.0, 120.0):
    for seed in (1981, 1983):
      for a, b in _look(_drive(seed, 4000, v, "x", True)[1]).items():
        tot[a] = tot.get(a, 0) + b
  # (the frames the switch changes are few: a hand frame whose angle the window or the range's end holds exactly on
  # STEERING_ANGLE_2 while the build's angle is the one farther from 0)
  assert tot['frames'] > 30000 and tot['hand'] > 4000 and tot['on_sensor'] > 100 and tot['kept'] >= 3, tot


def test_drives_with_steering_angle_2_in_the_angles_own_float_form_nothing_changes(rec):
  # STEERING_ANGLE_2 as count / 10.0: the old test read these right, and on the same drives the switch changes no frame
  _set(on=True)
  tot = dict()
  for v in (30.0, 60.0, 120.0):
    for a, b in _look(_drive(1981, 4000, v, "d", True)[1]).items():
      tot[a] = tot.get(a, 0) + b
  assert tot['hand'] > 2000 and tot['on_sensor'] > 40 and tot['kept'] == 0, tot


@pytest.mark.parametrize("v", [30.0, 60.0, 120.0])
def test_drives_on_and_off_the_same_angle_on_every_frame_and_fewer_cuts(v):
  # two whole drives on the same wheel: the bus angle is the same on every frame (so certainly up to the first frame the
  # gain differs), the gain with the switch is never the lower one, and it falls to 0 from above less often
  out = {}
  for on in (False, True):
    _set(on=on)
    out[on] = _drive(1981, 4000, v, "x", True)[0]
  off, on = out[False], out[True]
  assert [(a, b) for a, b, _ in off] == [(a, b) for a, b, _ in on]
  first = next(k for k in range(len(on)) if on[k][2] != off[k][2])
  assert off[first][2] == 0.0 and on[first][2] > 0.0 and off[:first] == on[:first]
  assert all(x[2] >= y[2] - 1e-12 for x, y in zip(on, off))
  drops = lambda m: sum(1 for a, b in zip(m[:-1], m[1:]) if a[0] and b[0] and a[2] > 0.0 and b[2] == 0.0)
  assert drops(on) < drops(off), (drops(on), drops(off))


# ====================================================================== the kill
# message and controller state of four drives with the switch off.
# Phase 201 on: written by this tree with _cc_force_gain and its calls in the trend catch-up step as in 49635d9d2f
# (Phase 201 as it stands: the limit on the avoidance add alone, at least one step, held lead).
# Phase 201 off: written by 49635d9d2f's car code.
KILL_DIGEST_201_ON = "22a4fd993c85be13d0156aec"
KILL_DIGEST_201_OFF = "10efc58334769b4e48e761c9"


def _digest(on, limit):
  h = hashlib.sha256()
  for seed, v, rough in ((1981, 30.0, True), (1981, 60.0, True), (23, 95.0, False), (1981, 120.0, True)):
    P.POST_STEP_ON_WHEEL, P.POST_STEP_ON_WHEEL_CATCHUP, P.POST_STEP_BEYOND_LIMIT = on, False, limit
    msgs, _, sim = _drive(seed, 2500, v, "x", rough)
    h.update(repr(msgs).encode())
    # (Phase 204, later in the same build: the count-form freeze instance's own four names are not part of the digest)
    h.update(repr(sorted((k, v) for k, v in vars(sim.cc).items()
                         if isinstance(v, (bool, int, float, str, tuple, type(None))) and k not in getattr(ccmod, '_P204_HCC', ()))).encode())
  return h.hexdigest()[:24]


@pytest.mark.usefixtures("before_phase319")   # (Phase 319, later: digests of an earlier build over drives with sudden grabs)
@pytest.mark.usefixtures("before_phase264")   # (Phase 264, later: digests of earlier builds over drives with a let-go below 60 km/h)
@pytest.mark.usefixtures("before_phase217")   # (Phase 217, later: the press floor held off - a digest / exact compare with an earlier build)
@pytest.mark.usefixtures("_before_phase213")   # (Phase 213, later: the digest covers every attribute of the controller; the step adds two)
@pytest.mark.usefixtures("_before_phase203")
@pytest.mark.usefixtures("before_phase204")   # (Phase 204, later: the count-form freeze cap held off)
@pytest.mark.usefixtures("before_phase207")   # (Phase 207, later: its log bit in mdps_zero_flags and the attribute behind it held off)
def test_kill_is_the_build_before():
  assert _digest(False, True) == KILL_DIGEST_201_ON
  assert _digest(False, False) == KILL_DIGEST_201_OFF
  assert _digest(True, True) not in (KILL_DIGEST_201_ON, KILL_DIGEST_201_OFF)
  assert _digest(True, False) not in (KILL_DIGEST_201_ON, KILL_DIGEST_201_OFF)


def test_kill_with_the_catchup_switch_alone_is_the_kill():
  # POST_STEP_ON_WHEEL off: the catch-up switch reads nothing
  _set(on=False, catchup=True)
  a = _drive(31, 1500, 75.0, "x", True)[0]
  _set(on=False, catchup=False)
  assert a == _drive(31, 1500, 75.0, "x", True)[0]


def test_no_state_of_its_own():
  _set(on=True)
  on = _drive(32, 300, 60.0)[2]
  _set(on=False)
  assert set(vars(_drive(32, 300, 60.0)[2].cc)) == set(vars(on.cc))
