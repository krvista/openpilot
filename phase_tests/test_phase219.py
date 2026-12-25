"""Phase 219 (report §244; owner's decision of 12-25): the press floor of Phase 217 / 218 also on frames that are passive
because of the angle latch alone (PRESS_FLOOR_LATCH), and no floor without a press (PRESS_FLOOR_CONTEXT_ONLY).

The latch (a hand at a wheel of 40 deg or more, until 0.5 s after the hand) kept the wheel free on the way back into the
bend: 38 % / 16 % of the press frames within 40 deg on the first two drives with the floor. The bounds of Phase 217 hold
on these frames as on every other one: gain <= max(the build's, 0.032) and gain x |bus - wheel| <= max(the build's, 0.15)
on a press-bound frame. The frame that carries the floor is packed as an ordinary lat-active frame; the latch, its exit
and the paused indication run on unchanged. Kills: both switches False = the build before."""
import os
import re

import pytest

from phase_tests import test_phase217 as t
from opendbc.car.hyundai import carcontroller as ccmod
from opendbc.car.hyundai.values import CarControllerParams as P

OFF = dict(PRESS_FLOOR_LATCH=False, PRESS_FLOOR_CONTEXT_ONLY=False)
ROOT = os.path.normpath(os.path.join(os.path.dirname(__file__), ".."))


def latch_drive(v=45.0, nm=480.0, cmd=15.0, back=100, top=55.0, low=20.0, after=300, **kw):
  """a hand turns the wheel to `top` deg (the latch closes), brings it back to `low`, and lets go there"""
  x = [dict(v=v, tq=0.0, wheel=cmd, cmd=cmd, **kw)] * 400
  hard = max(nm, 650.0)      # (driver_pressed at 40 deg needs more than the hold torque of the bend)
  x += [dict(v=v, tq=hard, wheel=round(cmd + (top - cmd) * k / 100, 1), cmd=cmd, **kw) for k in range(100)]
  x += [dict(v=v, tq=hard, wheel=top, cmd=cmd, **kw)] * 40
  x += [dict(v=v, tq=nm, wheel=round(top + (low - top) * k / back, 1), cmd=cmd, **kw) for k in range(back)]
  x += [dict(v=v, tq=nm, wheel=low, cmd=cmd, **kw)] * 100
  x += [dict(v=v, tq=0.0, wheel=low, cmd=cmd, **kw)] * after
  return x


def both(rows):
  return t.run(rows)[0], t.run(rows, **OFF)[0]


def test_shipped_values():
  assert P.PRESS_FLOOR_LATCH is True and P.PRESS_FLOOR_CONTEXT_ONLY is True
  assert P.ANGLE_PASSIVE_ENTER_WHEEL_DEG == 40.0 and P.ANGLE_PASSIVE_EXIT_FRAMES == 50 and P.ANGLE_PASSIVE_EXIT_TORQUE_NM == 260.0


def test_the_floor_acts_in_the_latch():
  rows = latch_drive()
  on, off = both(rows)
  held = [k for k in range(640, 740) if off[k]['pr'] == ccmod.PR_ANGLE]      # the wheel held still at 20 deg, latched
  assert len(held) == 100 and not any(off[k]['act'] for k in held)
  tail = held[20:]
  assert all(on[k]['act'] and on[k]['fl'] and 0.0 < on[k]['g'] <= t.FLOOR + 1e-9 for k in tail)
  # it leans from the wheel (20) toward the request (15), and not past either
  assert all(15.0 - 1e-6 <= on[k]['bus'] < 20.0 for k in tail)
  # the latch itself, its reason and its exit frame are the build's
  assert [r['pr'] for r in on] == [r['pr'] for r in off]
  # after the let-go, latch still closed: the release floor
  rel = [k for k in range(745, 800) if off[k]['pr'] == ccmod.PR_ANGLE]
  assert len(rel) > 20 and all(on[k]['act'] and on[k]['g'] > t.FLOOR for k in rel[10:])


def test_bounds_in_the_latch():
  for v, nm, cmd, low in ((35.0, 440.0, 10.0, 25.0), (45.0, 460.0, 15.0, 20.0), (60.0, 520.0, 12.0, 18.0), (45.0, 480.0, -8.0, 30.0), (50.0, 480.0, 38.0, 22.0)):
    rows = latch_drive(v=v, nm=nm, cmd=cmd, low=low)
    on, _ = both(rows)
    base = t.run(rows, **t.KILL)[0]
    assert not t.bound_violations(rows, on, base), (v, nm, cmd, low)
    assert any(a['fl'] and a['pr'] == ccmod.PR_ANGLE for a in on)


@pytest.mark.parametrize("seed", range(20, 32))
def test_bounds_on_fuzzed_drives(seed):
  rows = t.fuzz(seed, big=True)
  on = t.run(rows)[0]
  base = t.run(rows, **t.KILL)[0]
  assert not t.bound_violations(rows, on, base)


def test_an_ordinary_active_frame():
  """no field combination that is new to the car: apart from angle, gain, counter and checksum the frame in the latch is
  the frame of the same car state while op is active"""
  from phase_tests.harness import Sim
  keep = {}
  s, press = Sim(), 0
  for k, x in enumerate(latch_drive()):
    press = press + 1 if abs(x['tq']) > 350 else 0
    s.step(v=x['v'] * t.KPH, tq=x['tq'], wheel=x['wheel'], cmd=x['cmd'], mdps_angle_2=x['wheel'], lat_active=True, cruise_enabled=True,
           lane_prob_min=1.0, pressed=press >= 5, mdps_zero_fast=(0.0, 0.0, 30))
    if k in (390, 720):
      m = s.lkas_alt()
      keep[k] = {f: m[f] for f in m if f not in ("ADAS_StrAnglReqVal", "ADAS_ACIAnglTqRedcGainVal", "CHECKSUM", "COUNTER")}
      assert int(m["LKAS_ANGLE_ACTIVE"]) == 2
  assert s.cc.angle_passive_active is False and keep[390] == keep[720]


@pytest.mark.parametrize("kw", [dict(v=25.0), dict(blinker=True), dict(low=45.0), dict(nm=800.0, after=0)])
def test_where_it_does_not_act(kw):
  # below 30 km/h, with a blinker, beyond 40 deg, from 700 Nm: the build's passive latch frame
  on, off = both(latch_drive(**kw))
  for k in range(400, 740):
    if off[k]['pr'] == ccmod.PR_ANGLE:
      assert on[k]['g'] == 0.0 and not on[k]['fl']


def test_every_other_lat_inactive_reason_stays_passive():
  for seed in (61, 62, 63):
    rows = t.fuzz(seed, big=True)
    on = t.run(rows)[0]
    for a in on:
      if a['act']:
        assert a['pr'] in (ccmod.PR_NONE, ccmod.PR_WHEEL_OUTRUN, ccmod.PR_ANGLE)


def test_no_floor_without_a_press():
  """a 120-179 Nm hand with no press before it: no frame is a floor frame, also where the build's gain is cut"""
  for seed in range(4):
    rows = [dict(x, tq=max(-170.0, min(170.0, x['tq'])), pressed=False) for x in t.fuzz(200 + seed, big=False)]
    on, base = t.run(rows)[0], t.run(rows, **t.KILL)[0]
    assert not any(r['fl'] for r in on)
    assert all(a['msgs'] == b['msgs'] for a, b in zip(on, base))


def test_window_is_the_governors():
  """_press_floor_window gives the limits the governor block of update() uses"""
  s = t.run([dict(v=50.0, tq=0.0, wheel=5.0, cmd=5.0)] * 20)[1]
  src = open(os.path.join(ROOT, "opendbc_repo/opendbc/car/hyundai/carcontroller.py"), encoding="utf-8").read()
  assert "_gov_can = (_d_can, _a_can, _last_can)" in src
  last = None
  for kph in range(30, 131, 5):
    d, a, _ = s.cc._press_floor_window(kph / 3.6)
    assert d >= 1 and a >= 5
    assert last is None or d <= last[0] and a <= last[1]
    last = (d, a)


def test_docs():
  rd = lambda p: open(os.path.join(ROOT, p), encoding="utf-8").read()
  assert "Phase 219" in rd("CHANGELOG.md")[:2500]
  assert "`PRESS_FLOOR_LATCH`" in rd("tools/i6nv3_bench/STEERING_RULES.md")
  rep = rd("tools/i6nv3_bench/ROUTE8_REPORT.md")
  assert re.search(r"^## §244 ", rep, re.M) and "PRESS_FLOOR_LATCH" in rep.split("## §244 ")[1]
