"""Phase 218 (report §243; owner's decision of 12-25): like the factory, the press floor goes on down to 0 with the raw
torque - 0.012 at 500 Nm, 0 from 700 Nm (Phase 217 kept 0.012 from 500 Nm up). Where the floor is 0 the step sends the
build's own message. Two constants (values.py PRESS_FLOOR_NM_BP, PRESS_FLOOR_V); kill = the table of Phase 217 = the
build before; no code of the step changed. The bounds of Phase 217 on press-bound frames stay as they are."""
import os
import re

import pytest

from phase_tests import test_phase217 as t
from opendbc.car.hyundai.values import CarControllerParams as P

KILL = dict(PRESS_FLOOR_NM_BP=[400.0, 500.0], PRESS_FLOOR_V=[0.032, 0.012])
ROOT = os.path.normpath(os.path.join(os.path.dirname(__file__), ".."))


def held(nm, v=60.0, n=300):
  return [dict(v=v, tq=0.0, wheel=8.0, cmd=8.0)] * 300 + [dict(v=v, tq=nm, wheel=10.0, cmd=8.0)] * n


def test_shipped_values():
  assert P.PRESS_FLOOR is True
  assert P.PRESS_FLOOR_NM_BP == [400.0, 500.0, 700.0] and P.PRESS_FLOOR_V == [0.032, 0.012, 0.0]
  assert max(P.PRESS_FLOOR_V) == t.FLOOR and min(P.PRESS_FLOOR_V) == 0.0


def test_level_by_torque():
  # the gain's 0.004 grid under the line 0.012 at 500 Nm -> 0 at 700 Nm; up to 500 Nm as before
  for nm, lev in ((450.0, 0.020), (500.0, 0.012), (560.0, 0.008), (620.0, 0.004)):
    on, off = t.pair(held(nm))
    tail = on[450:]
    assert all(r['act'] and abs(r['g'] - lev) < 1e-9 for r in tail), (nm, sorted({r['g'] for r in tail}))


@pytest.mark.parametrize("nm", [650.0, 700.0, 800.0, 1000.0])
def test_hard_press_is_the_build_before_phase217(nm):
  # floor 0: the message under the press is the one of the build with no press floor at all
  rows = held(nm)
  on = t.run(rows)[0]
  base = t.run(rows, PRESS_FLOOR=False)[0]
  assert len(on) == len(base) == len(rows) and all(a['msgs'] == b['msgs'] for a, b in zip(on[330:], base[330:]))


def test_up_to_500_nm_is_the_table_of_phase217():
  for nm in (360.0, 400.0, 450.0, 500.0):
    rows = held(nm, v=70.0, n=200) + [dict(v=70.0, tq=0.0, wheel=10.0, cmd=8.0)] * 200
    on = t.run(rows)[0]
    old = t.run(rows, **KILL)[0]
    assert all(a['msgs'] == b['msgs'] for a, b in zip(on, old)), nm


def test_after_a_hard_press_the_release_floor_comes_within_the_rise():
  rows = held(800.0, v=70.0, n=200) + [dict(v=70.0, tq=0.0, wheel=10.0, cmd=8.0)] * 200
  on, off = t.pair(rows)
  rel = on[500:]
  g = [r['g'] if r['act'] else 0.0 for r in rel]
  assert all(x >= 0.056 - 1e-9 for x in g[6:100]) and g[60] >= 0.104 - 1e-9
  assert all(g[i + 1] >= g[i] - 1e-9 for i in range(60))


@pytest.mark.usefixtures("before_phase350")   # (Phase 350, later: reads the message gain as the chain's last gain)
@pytest.mark.parametrize("seed", range(20, 30))
def test_bounds_of_phase217_hold(seed):
  rows = t.fuzz(seed, big=bool(seed % 2))
  on, off = t.pair(rows)
  assert not t.bound_violations(rows, on, off)


@pytest.mark.parametrize("seed", range(20, 26))
def test_never_more_than_the_table_of_phase217_on_press_bound_frames(seed):
  rows = t.fuzz(seed, big=True)
  on = t.run(rows)[0]
  old = t.run(rows, **KILL)[0]
  base = t.run(rows, PRESS_FLOOR=False)[0]
  for a, b, c, x in zip(on, old, base, rows):
    if abs(x['tq']) >= 500.0 and a['act']:
      assert a['g'] <= max(b['g'] if b['act'] else 0.0, c['g'] if c['act'] else 0.0) + 1e-9


def test_docs():
  rd = lambda p: open(os.path.join(ROOT, p), encoding="utf-8").read()
  ch = rd("CHANGELOG.md")
  assert "Phase 218" in ch[:2500]
  rules = rd("tools/i6nv3_bench/STEERING_RULES.md")
  assert "Phase 218" in rules and "700 Nm" in rules
  rep = rd("tools/i6nv3_bench/ROUTE8_REPORT.md")
  assert re.search(r"^## §243 ", rep, re.M) and "PRESS_FLOOR_V" in rep.split("## §243 ")[1]
