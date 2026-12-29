"""Phase 330 (values.py GRAB_GAIN_PAUSE_KEEP, report 266): the cap of Phase 319 is not lost by a pause of op (a passive frame or
one with gain 0) under a hand that goes on. Pinned here: the kill; on fuzzed drives with pauses no frame above the build with
the switch off, the bus angle and every other state its own; the gain does not climb over the cap after a pause; the let-go in
the pause and after it (back within 0.2 s); the longest pause; lateral off; a blinker in, right after and long after the
pause; the press floor; a hand that goes over, eases off or is no number; the clones; the documents."""
import inspect
import math
import os
import re

import numpy as np
import pytest

from phase_tests import test_phase217 as t217
from phase_tests import test_phase319 as t319
from phase_tests.harness import Sim, ccmod

ROOT = t319.ROOT
P = ccmod.CarControllerParams
UP, BACK, LONG = P.ACIGAIN_RATE_UP_CAP_V[0], P.HOLD_CLIMB_RETURN_FRAMES, P.GRAB_GAIN_PAUSE_FRAMES
STATE = (bool, int, float, str, tuple, list, type(None))
STEP = ccmod.CarController._grab_gain_fall


# ---- on the real chain: pauses put in front of the step ---------------------------------------------------------------------------------

def _run(rows, on, pauses, monkeypatch, ramp=0.04):
  """pauses: {frame: 'zero' | 'passive'}; after one the gain comes back by ramp a frame, as the chain's own does"""
  n, top = [-1], [9.0]

  def f(self, gain_tx, bus_tx, active, *a, **k):
    if self.p145_kind is None:
      n[0] += 1
      kind = pauses.get(n[0])
      if kind:
        gain_tx, active, top[0] = 0.0, active and kind != 'passive', 0.0
      elif gain_tx is not None:
        top[0] = min(top[0] + ramp, 9.0)
        gain_tx = min(gain_tx, top[0])
    return STEP(self, gain_tx, bus_tx, active, *a, **k)
  with monkeypatch.context() as m:
    m.setattr(ccmod.CarController, '_grab_gain_fall', f)
    m.setattr(P, 'GRAB_GAIN_PAUSE_KEEP', on)
    keep = []
    out, s = t319._run(rows, True, lambda s: keep.append(getattr(s.cc, 'ggf_keep', np.nan)))
  return out, s, np.array(keep)


def _sets(rows, pauses, monkeypatch, ramp=0.04):
  a, sa, keep = _run(rows, True, pauses, monkeypatch, ramp)
  b, sb, none = _run(rows, False, pauses, monkeypatch, ramp)
  assert np.isnan(none).all()                                                  # the kill leaves nothing behind
  assert np.array_equal(a[:, [0, 1, 3, 5]], b[:, [0, 1, 3, 5]]) and np.array_equal(a[:, 4], b[:, 4], equal_nan=True)
  assert np.all(a[:, 2] <= b[:, 2] + 1e-9)                                     # so neither the gain nor gain x |bus - wheel| is above
  assert np.array_equal(a[a[:, 5] > 0, 2], b[a[:, 5] > 0, 2])
  ka, kb = ({k: repr(v) for k, v in vars(s.cc).items() if isinstance(v, STATE) and k not in t319.TELEMETRY and k not in ccmod._P330_KEEP}
            for s in (sa, sb))
  assert ka == kb
  return a, b, keep


def _hand(tq=lambda k: 300.0, n=280, v=35.0, **kw):
  """against op from frame 150"""
  return t319._grab(tq, n=n, v=v, **kw)


@pytest.mark.parametrize("kind", ['zero', 'passive'])
@pytest.mark.parametrize("length", [1, 2, 6, 20, LONG])
@pytest.mark.parametrize("v", [20.0, 35.0, 55.0, 90.0])
def test_the_gain_does_not_climb_over_the_cap_after_a_pause(kind, length, v, monkeypatch):
  at, end = 180, 180 + length
  # (without it a new cap of the step itself comes only after its own frames against op)
  a, b, keep = _sets(_hand(lambda k: 300.0 if k < 30 else 200.0, v=v), {k: kind for k in range(at, end)}, monkeypatch, 0.08)
  cap = a[at - 1, 4]
  assert cap == cap and a[at - 1, 2] <= cap + 1e-9 and not np.isnan(keep[at:end]).any()
  assert a[end:end + 40, 2].max() <= cap + 1e-9
  assert v > 50.0 or b[end:end + 40, 2].max() > cap + 0.02                     # what it was before


@pytest.mark.parametrize("seed,kw", [(s, dict()) for s in range(10)] + [(s, dict(blink=0.4)) for s in range(10, 18)] +
                         [(20, dict(rain=True)), (21, dict(big=True)), (22, dict(v=105.0)), (23, dict(v=35.0))])
def test_fuzzed_drives(seed, kw, monkeypatch):
  rows, g = t217.fuzz(seed, **kw), np.random.RandomState(700 + seed)
  base = t319._run(rows, True)[0]
  caps, pauses = np.flatnonzero(~np.isnan(base[:-60, 4])), {}
  for k in g.choice(caps, 25) if len(caps) else ():
    pauses.update({int(k) + i: g.choice(['zero', 'passive']) for i in range(int(g.choice([1, 1, 2, 5, 15, 40])))})
  _sets(rows, pauses, monkeypatch)


def test_the_fuzzed_drives_reach_it(monkeypatch):
  n = 0
  for seed in range(4):
    rows, g = t217.fuzz(seed), np.random.RandomState(seed)
    caps = np.flatnonzero(~np.isnan(t319._run(rows, True)[0][:-60, 4]))
    a, b, _ = _sets(rows, {int(k): 'zero' for k in g.choice(caps, 30)}, monkeypatch)
    n += int((a[:, 2] < b[:, 2] - 1e-9).sum())
  assert n > 40


# ---- the step on its own ------------------------------------------------------------------------------------------------------------------

class Step:
  """a cap of 0.12 (hand to the left, op to the right) stands; go() = one frame, gives the gain"""
  def __init__(self):
    self.cc = Sim().cc
    self.cc.fr_falling, self.cc.hcf_on = False, False
    self.cc.ggf_cap, self.cc.ggf_hand, self.cc.ggf_floor, self.cc.ggf_last = 0.12, 1.0, 0.45, 0.12

  def go(self, gain=0.6, tq=200.0, active=True, blink=False, grip=False, lamp=0, lat=True, bus=-6.0):
    # (yld None: the step itself starts no new cap, so what is seen is the kept one)
    return self.cc._grab_gain_fall(gain, bus, active, None, tq, -4.0, -3.9, blink, grip, lamp, lat)

  def pause(self, n=1, **kw):
    for _ in range(n):
      self.go(**dict(dict(gain=0.0, bus=-4.0), **kw))
    return self


def _back(s, tq, n=60, **kw):
  """frames until the gain is the message's"""
  g = [s.go(tq=tq, **kw) for _ in range(n)]
  return next((i for i, x in enumerate(g) if x == 0.6), n), np.diff([0.12] + g).max()


@pytest.fixture(autouse=True)
def _shipped():
  assert P.GRAB_GAIN_FALL and P.GRAB_GAIN_PAUSE_KEEP is True and LONG == 25


def test_it_holds_while_the_hand_pushes_and_the_kill_does_not(monkeypatch):
  s = Step().pause(3)
  assert [s.go() for _ in range(200)] == [pytest.approx(0.12)] * 200
  monkeypatch.setattr(P, 'GRAB_GAIN_PAUSE_KEEP', False)
  s = Step().pause(3)
  assert s.go() == 0.6 and not [k for k in vars(s.cc) if k in ccmod._P330_KEEP]


@pytest.mark.parametrize("tq", [79.0, 0.0, -200.0, math.nan])
def test_a_let_go_in_the_pause_ends_it(tq):
  s = Step().pause(2)
  s.go(gain=0.0, tq=tq)
  s.pause(2)
  assert s.go() == 0.6


@pytest.mark.parametrize("n,gone", [(P.HOLD_CLIMB_RELEASE_FRAMES - 1, False), (P.HOLD_CLIMB_RELEASE_FRAMES, True)])
def test_a_light_torque_in_the_pause_is_the_steps_let_go(n, gone):
  s = Step().pause(n, tq=100.0)
  assert (s.go() == 0.6) is gone


@pytest.mark.parametrize("tq", [79.0, 0.0, -200.0])
def test_back_within_0p2_s_of_a_let_go(tq):
  s = Step().pause(2)
  s.go()
  n, up = _back(s, tq)
  assert n <= BACK - 1 and up <= 1.0 / (BACK - 2) + 0.0041


@pytest.mark.parametrize("n,kept", [(LONG, True), (LONG + 1, False), (400, False)])
def test_a_long_pause_ends_it(n, kept):
  s = Step().pause(n)
  assert (s.go() < 0.2) is kept


@pytest.mark.parametrize("kw", [dict(lat=False), dict(blink=True), dict(active=False, lat=False)])
def test_lateral_off_or_a_blinker_in_the_pause_ends_it(kw):
  s = Step().pause(1).pause(1, **kw)
  assert not [k for k in vars(s.cc) if k in ccmod._P330_KEEP]
  assert s.go() == 0.6


def test_lateral_off_after_the_pause_ends_it():
  s = Step().pause(1)
  s.go()
  s.go(gain=0.0, active=False, lat=False)
  assert s.go() == 0.6


def test_a_blinker_right_after_the_pause_has_the_message():
  assert Step().pause(2).go(blink=True) == 0.6


def test_a_blinker_on_a_kept_cap_hands_it_over():
  s = Step().pause(2)
  s.go()
  n, up = _back(s, 200.0, blink=True)
  assert 0 < n <= BACK - 1 and up <= UP + 0.0041


def test_a_press_floor_frame_keeps_its_gain():
  s = Step().pause(2)
  s.cc.pf_on = True
  assert [s.go() for _ in range(5)] == [0.6] * 5
  s.cc.pf_on = False
  assert s.go() == pytest.approx(0.12)


def test_an_eased_hand_gets_it_back_by_the_rise_cap():
  s = Step().pause(2)
  g = [s.go(tq=150.0) for _ in range(40)]
  w = P.GRAB_GAIN_FALL_WAIT_FRAMES
  assert g[w - 2] == pytest.approx(0.12) and g[-1] == 0.6 and np.diff(g).max() <= UP + 0.0041


def test_no_climb_after_a_let_go_while_the_freeze_holds():
  """(the Phase 148 freeze stands against a hand that has gone over: as in the step, the way back waits for it)"""
  s = Step().pause(2)
  s.cc.hcf_on, s.cc.hcf_sgn = True, -1.0
  assert [s.go(tq=-200.0) for _ in range(30)] == [pytest.approx(0.12)] * 30
  s.cc.hcf_on = False
  assert _back(s, -200.0)[0] <= BACK - 1


def test_a_cap_on_its_way_back_is_not_kept():
  s = Step()
  s.go(tq=0.0)
  s.pause(1)
  assert s.go() == 0.6


def test_two_pauses_keep_the_lower_cap():
  s = Step().pause(1)
  s.go()
  s.cc.ggf_cap, s.cc.ggf_hand, s.cc.ggf_floor = 0.2, 1.0, 0.3
  s.pause(1)
  assert s.go() == pytest.approx(0.12)


# ---- the lists, the call, the documents ---------------------------------------------------------------------------------------------------

def test_the_clones_do_not_run_or_see_it():
  cc = Step().pause(2).cc
  have = {k for k in vars(cc) if k in ccmod._P330_KEEP}
  assert {'ggf_keep', 'ggf_kside', 'ggf_idle', 'ggf_kwait'} <= have and ccmod._P330_KEEP < ccmod._P319_GGF
  sh = cc._p145_clone('p138')
  assert not [k for k in vars(sh) if k.startswith('ggf_')] and cc._p145_same(sh)
  src = inspect.getsource(ccmod.CarController._grab_gain_keep)
  assert set(re.findall(r"ggf_[a-z]+", src)) == ccmod._P330_KEEP
  assert not re.search(r"hod|touch", src.split('"""')[2], re.I)


def test_the_call_gives_lateral_control():
  src = inspect.getsource(ccmod.CarController.create_canfd_msgs)
  at = src.index("self._grab_gain_fall(")
  assert "bool(CC.latActive))" in src[at:src.index("# Phase 327", at)]


def test_docs():
  rd = lambda p: open(os.path.join(ROOT, p), encoding="utf-8").read()  # noqa: E731
  assert "`GRAB_GAIN_PAUSE_KEEP = False`" in rd("tools/i6nv3_bench/STEERING_RULES.md")
  assert "Phase 330" in rd("CHANGELOG.md")[:2500]
  assert "§266 Phase 330" in rd("tools/i6nv3_bench/ROUTE8_REPORT.md")
