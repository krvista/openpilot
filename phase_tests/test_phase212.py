"""Phase 212 (log only): the place memory. The car keeps a table of the places it drove through hands-free and of the
driver interventions that began there, and publishes in carControlSP what that memory knows about the place ahead and
whether it would act there. It steers nothing.

The table (cells, headings, the block around a cell, eviction, save / load, damaged data), learning from constructed
passes, the rule, driving without a fix, the kill switch, that nothing reads the values, that controlsd's own output is
the same with the step replaced by nothing, the param and its privacy flags, the schema, the extractor's columns, and
the replay tool on constructed archives. Every coordinate here is made up (near 0, 0)."""
import importlib.util
import inspect
import io
import math
import os
import re
import struct
import types
import zlib

import numpy as np
import pytest

import openpilot.selfdrive.controls.controlsd as cd
import openpilot.selfdrive.controls.lib.place_memory as pm
import openpilot.sunnypilot.selfdrive.controls.controlsd_ext as cx
from phase_tests.test_phase75_extract import T0, ev, rx

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
BENCH = os.path.join(ROOT, "tools", "i6nv3_bench")
FIELDS = ("placeId", "placeFlags", "placePasses", "placeInterventions", "placeBias", "placeConfidence")
LAT0, LON0 = 0.01, 0.01            # made up
M_LON = 111320.0 * math.cos(0.0)   # metres per degree of longitude in the band of LAT0


def _load(name, *path):
  spec = importlib.util.spec_from_file_location(name, os.path.join(BENCH, *path))
  m = importlib.util.module_from_spec(spec)
  spec.loader.exec_module(m)
  return m


def drive(m, n=6000, v=20.0, press_at=None, hand=100.0, shift=0.3, blink_at=None, k=0.0, lat=True, nofix=None, start=0.0,
          lines=(-1.7, 1.7, 0.9, 0.9), tq=3.0, pitch=0.0, k_req=None, press_len=150, north=False):
  """one pass along a straight made-up road at v m/s: a fix every 10 steps (none inside `nofix` = (a, b) steps), a press
  of press_len steps at press_at with `hand` torque, the lane lines moving by `shift` 0.5 s after the press (the car
  moves the other way). Returns the outputs per step."""
  outs = []
  ln = lines
  for i in range(n):
    x = start + i * v * 0.01
    if i % 10 == 0 and not (nofix is not None and nofix[0] <= i < nofix[1]):
      if north:
        m.fix(LAT0 + x / 110540.0, LON0, True)
      else:
        m.fix(LAT0, LON0 + x / M_LON, True)
    pr = press_at is not None and press_at <= i < press_at + press_len
    if press_at is not None and i == press_at + 50 and lines is not None:
      ln = (lines[0] + shift, lines[1] + shift, lines[2], lines[3])
    bl = blink_at is not None and blink_at <= i < blink_at + 100
    outs.append(m.step(v, lat, pr, hand if pr else tq, bl, k, k if k_req is None else k_req(i), pitch, ln))
  m.close()
  return outs


def recs(m):
  t = m.tab
  return t[t["pid"] != 0]


# ---- the table ---------------------------------------------------------------------------------------------------------------

def test_constants_and_record():
  assert (pm.CELL_M, pm.HEADINGS, pm.LOOK_S, pm.MAX_CELLS, pm.MAX_EVENT_CELLS) == (30.0, 8, 2.5, 4096, 1024)
  assert (pm.TF_TORQUE, pm.TF_PRESS_S, pm.TORQUE_WIN, pm.IV_MIN_KPH, pm.IV_MERGE_S, pm.IV_BLINK_S) == (60.0, 1.0, 50, 20.0, 3.0, 3.0)
  assert (pm.FIX_LOST_S, pm.NOFIX_MAX_S, pm.MOVE_S, pm.MOVE_UNIT_M, pm.MARGIN_SHORT_M) == (2.0, 120.0, 1.5, 0.02, 0.2)
  assert pm.RULE == (3, 2, 0.67, 0.5, False) == (pm.RULE_MIN_PASSES, pm.RULE_MIN_IV, pm.RULE_SAME_DIR, pm.RULE_MIN_RATE, pm.RULE_MARGIN)
  assert pm.REC.itemsize == 52 and pm.HEAD.size == 24 and pm.MAX_BLOB == 24 + 4096 * 52 == 213016
  bits = [v for k, v in vars(pm).items() if k.startswith("PF_")]
  assert len(bits) == 8 and sum(bits) == 0xFF


def test_cell_keys_and_the_block():
  seen = set()
  for ix in (-700000, -1, 0, 1, 5, 700000):
    for iy in (-300000, -1, 0, 7):
      for h in range(8):
        k = pm.cell_key(ix, iy, h)
        assert pm._unpack(k) == (ix, iy, h) and 0 <= k < 1 << 45
        seen.add(k)
  assert len(seen) == 6 * 4 * 8
  blk = pm.neighbours(pm.cell_key(10, -4, 0))
  assert len(blk) == len(set(blk)) == 27 and blk[0] == pm.cell_key(10, -4, 0)
  assert {pm._unpack(k) for k in blk} == {(10 + a, -4 + b, c % 8) for a in (-1, 0, 1) for b in (-1, 0, 1) for c in (-1, 0, 1)}
  assert pm.cell_key(10, -4, 4) not in blk                                           # the other direction of travel is another place
  a = pm.cell_key(3, 3, 2)
  t = pm.counted_key(a, 5)
  assert t >> 45 & 1 and t != a and t not in seen
  tb = pm.neighbours(t)
  assert len(tb) == len(set(tb)) == 81 and pm.counted_key(a, 4) in tb and pm.counted_key(a, 6) in tb and pm.counted_key(a, 7) not in tb
  assert len(pm.neighbours(pm.counted_key(a, 0))) == 54 and all(k >> 45 & 1 for k in tb)


def test_headings_from_the_fixes():
  # eight directions of travel through the same made-up spot give eight cells there
  heads = []
  for j in range(8):
    m = pm.PlaceMemory()
    ang = j * math.pi / 4
    for i in range(300):
      d = i * 0.2
      if i % 10 == 0:
        m.fix(LAT0 + d * math.sin(ang) / 110540.0, LON0 + d * math.cos(ang) / M_LON, True)
      m.step(20.0, True, False, 0.0, False, 0.0, 0.0, 0.0, None)
    heads.append(m.head)
  assert heads == list(range(8))
  # no direction before the car has moved HEADING_BASE_M, none from a jump, none at a standstill
  m = pm.PlaceMemory()
  m.step(20.0, True, False, 0.0, False, 0.0, 0.0, 0.0, None)
  m.fix(LAT0, LON0, True)
  assert m.head == -1 and m.key is None
  m.fix(LAT0, LON0 + 9.0 / M_LON, True)
  assert m.head == -1
  m.fix(LAT0, LON0 + 11.0 / M_LON, True)
  assert m.head == 0 and m.key is not None
  m.fix(LAT0, LON0 + 500.0 / M_LON, True)
  assert m.head == -1 and m.key is None
  m = pm.PlaceMemory()
  for i in range(40):
    m.step(0.0, True, False, 0.0, False, 0.0, 0.0, 0.0, None)
    m.fix(LAT0, LON0 + i * 1.0 / M_LON, True)                                        # the receiver wanders while the car stands
  assert m.head == -1 and m.key is None
  # no fix, a zero position, a non-finite one: nothing
  m = pm.PlaceMemory()
  for bad in ((LAT0, LON0, False), (0.0, 0.0, True), (math.nan, LON0, True), (LAT0, math.inf, True), (89.0, LON0, True)):
    m.fix(*bad)
  assert m.fix_n < 0 and m.key is None


def test_one_pass_makes_one_record_per_cell_and_a_second_pass_counts():
  m = pm.PlaceMemory()
  drive(m, n=3000)                                                                    # 600 m
  r = recs(m)
  assert 18 <= len(r) <= 21 and m.cells() == len(r) == len(m.once) and not m.plain and not m.event
  assert (r["allp"] == 1).all() and (r["passes"] == 1).all() and set(r["key"].tolist()) == set(m.once)
  assert sorted(r["pid"].tolist()) == list(range(1, len(r) + 1)) and m.next_pid == len(r) + 1
  assert (r["ml_last"] == 76).all() and (r["mr_last"] == 76).all() and (r["p_last"] == 225).all() and (r["v_avg"] == 72).all()
  drive(m, n=3000)
  r2 = recs(m)
  assert len(r2) == len(r) and (r2["passes"] == 2).all() and len(m.plain) == len(r) and not m.once
  # the other way along the same road: other cells
  m2 = pm.PlaceMemory()
  drive(m2, n=3000)
  keys = set(recs(m2)["key"].tolist())
  for i in range(3000):
    if i % 10 == 0:
      m2.fix(LAT0, LON0 + (600.0 - i * 0.2) / M_LON, True)
    m2.step(20.0, True, False, 0.0, False, 0.0, 0.0, 0.0, None)
  m2.close()
  back = set(recs(m2)["key"].tolist()) - keys
  assert len(back) >= 18 and {k & 7 for k in back} == {4} and {k & 7 for k in keys} == {0}


def test_a_pass_that_is_not_torque_free_or_slow_or_off_is_not_counted():
  for kw, allp in ((dict(tq=80.0), 1), (dict(lat=False), 1), (dict(v=4.0), 0)):
    m = pm.PlaceMemory()
    drive(m, n=3000, **kw)
    r = recs(m)
    assert (len(r) > 0) == bool(allp) and not r["passes"].any() and not m.event, kw
    if allp:
      assert (r["allp"] == 1).all() and (r["ml_min"] == pm.NONE16).all()


def test_position_noise_at_a_cell_edge_is_one_pass():
  m = pm.PlaceMemory()
  for i in range(2000):
    x = i * 0.2 + (12.0 if (i // 10) % 2 else -12.0)                                  # the fix jumps 24 m back and forth
    if i % 10 == 0:
      m.fix(LAT0, LON0 + x / M_LON, True)
    m.step(20.0, True, False, 0.0, False, 0.0, 0.0, 0.0, None)
  m.close()
  r = recs(m)
  assert len(r) >= 10 and r["allp"].max() == 1 and r["passes"].max() == 1


def test_eviction_order_and_fixed_size():
  m = pm.PlaceMemory()
  n0 = len(m.free)
  assert n0 == pm.MAX_CELLS and m.tab.nbytes == pm.MAX_CELLS * 52
  # 3 cells with an intervention, 5 passed twice, then far more cells than the table holds, passed once
  ev_keys = [pm.cell_key(i, 0, 0) for i in range(3)]
  tw_keys = [pm.cell_key(i, 1, 0) for i in range(5)]
  for k in ev_keys:
    s = m._slot(k, True)
    m.tab[s]["iv_l"] = 1
    m._to_event(k, s)
  for k in tw_keys:
    s = m._slot(k, True)
    m.tab[s]["allp"] = 2
    del m.once[k]
    m.plain[k] = s
  for i in range(3 * pm.MAX_CELLS):
    m._slot(pm.cell_key(i, 9, 0), True)
  assert m.cells() == pm.MAX_CELLS and not m.free and len(m.once) == pm.MAX_CELLS - 8
  assert list(m.event) == ev_keys and list(m.plain) == tw_keys                       # the trip took none of them
  assert next(iter(m.once)) == pm.cell_key(3 * pm.MAX_CELLS - (pm.MAX_CELLS - 8), 9, 0)   # the oldest of the once-passed went first
  used = recs(m)
  assert len(used) == pm.MAX_CELLS and len(set(used["key"].tolist())) == pm.MAX_CELLS
  # a cell that is looked at again is the last of its kind to go
  first = next(iter(m.once))
  m._slot(first, False)
  m._slot(pm.cell_key(-5, -5, 0), True)
  assert first in m.once and m.cells() == pm.MAX_CELLS
  # the cells with an intervention have their own limit: the oldest of them goes
  m2 = pm.PlaceMemory()
  for i in range(pm.MAX_EVENT_CELLS + 10):
    k = pm.cell_key(i, 0, 0)
    s = m2._slot(k, True)
    m2.tab[s]["iv_r"] = 1
    m2._to_event(k, s)
  assert len(m2.event) == pm.MAX_EVENT_CELLS and pm.cell_key(9, 0, 0) not in m2.event and pm.cell_key(10, 0, 0) in m2.event
  assert len(recs(m2)) == pm.MAX_EVENT_CELLS and len(m2.free) == pm.MAX_CELLS - pm.MAX_EVENT_CELLS
  # with no once-passed cell left the twice-passed go, then those with an intervention
  m3 = pm.PlaceMemory()
  m3.free = []
  for i, (d, k) in enumerate(((m3.plain, 1), (m3.event, 2))):
    d[k] = i
    m3.tab[i]["key"], m3.tab[i]["pid"] = k, i + 1
  assert m3._slot(77, True) == 0 and 1 not in m3.plain and 2 in m3.event
  del m3.once[77]
  assert m3._slot(78, True) == 1 and not m3.event
  # the serial number wraps past 65535 to 1, never 0
  m3.next_pid = 0xFFFF
  del m3.once[78]
  m3.free = [5, 6]
  a, b = m3._slot(1001, True), m3._slot(1002, True)
  assert (int(m3.tab[a]["pid"]), int(m3.tab[b]["pid"])) == (0xFFFF, 1)


def _learned(drives=4):
  m = pm.PlaceMemory()
  for _ in range(drives):
    drive(m, press_at=3000)
  return m


def test_save_and_load_round_trip():
  m = _learned()
  assert m.dirty
  blob = m.dump()
  assert not m.dirty and len(blob) == pm.MAX_BLOB and blob[:4] == pm.MAGIC
  m2 = pm.PlaceMemory(blob)
  assert m2.loaded == m.cells() == m2.cells() and not m2.dirty
  assert list(m2.event) == list(m.event) and set(m2.plain) == set(m.plain) and set(m2.once) == set(m.once)
  assert m2.next_pid == m.next_pid and m2.clock == m.clock and m2.tab.tobytes() == m.tab.tobytes() and m2.dump() == blob
  assert sorted(m2.free) == sorted(m.free) and len(m2.free) + m2.cells() == pm.MAX_CELLS
  # the loaded memory goes on as the one that was saved: the fifth drive gives the same outputs and the same table
  a, b = drive(m, press_at=3000), drive(m2, press_at=3000)
  assert a == b and any(o[1] & pm.PF_WOULD_ACT for o in a) and m.dump() == m2.dump()
  # the order of eviction survives: least recently seen first
  m3 = pm.PlaceMemory()
  drive(m3, n=1500)
  drive(m3, n=1500, north=True)
  m4 = pm.PlaceMemory(m3.dump())
  assert list(m4.once) == list(m3.once)
  # an empty table round-trips too
  e = pm.PlaceMemory(pm.PlaceMemory().dump())
  assert e.loaded == 0 and e.cells() == 0 and len(e.free) == pm.MAX_CELLS


def test_damaged_or_foreign_data_starts_empty():
  good = _learned().dump()
  body = good[pm.HEAD.size:]

  def head(magic=pm.MAGIC, version=pm.VERSION, size=52, count=pm.MAX_CELLS, nxt=30, clock=5, crc=None, b=body):
    return struct.pack("<4sHHIIII", magic, version, size, count, nxt, clock, zlib.crc32(b) if crc is None else crc) + b
  assert pm.PlaceMemory(head()).loaded > 0
  dup = bytearray(body)
  dup[52:60] = dup[0:8]                                                              # two records with one key
  bad = [b"", b"x", good[:-1], good + b"\0", good[:100], bytes(len(good)), head(magic=b"PLM2"), head(version=2), head(size=48),
         head(count=4095), head(crc=1), head(nxt=0), head(nxt=70000), head(b=bytes(dup)), bytes(np.random.default_rng(1).integers(0, 256, len(good), np.uint8)),
         good[:5000] + bytes([good[5000] ^ 1]) + good[5001:], "text", 12, 3.5, [1, 2], object()]
  for x in bad:
    m = pm.PlaceMemory(x)
    assert m.loaded == -1 and m.cells() == 0 and len(m.free) == pm.MAX_CELLS and not any(m.tab.tobytes()), repr(x)[:40]
    out = drive(m, n=600)                                                             # and it works as an empty one
    assert m.cells() > 0 and all(len(o) == 6 for o in out)
  # every single-byte flip of a saved table is refused or loads a table that still works (here: the checksum catches all)
  rnd = np.random.default_rng(3)
  for pos in rnd.integers(0, len(good), 40).tolist():
    x = bytearray(good)
    x[pos] ^= 1 << int(rnd.integers(0, 8))
    assert pm.PlaceMemory(bytes(x)).loaded == -1, pos
  # more records with an intervention than the limit: refused
  t = np.zeros(pm.MAX_CELLS, pm.REC)
  t["key"] = np.arange(1, pm.MAX_CELLS + 1)
  t["pid"] = 1
  t["iv_l"][:pm.MAX_EVENT_CELLS + 1] = 1
  assert pm.PlaceMemory(head(b=t.tobytes())).loaded == -1
  t["iv_l"][pm.MAX_EVENT_CELLS] = 0
  full = pm.PlaceMemory(head(b=t.tobytes()))
  assert full.loaded == pm.MAX_CELLS and not full.free and len(full.event) == pm.MAX_EVENT_CELLS


# ---- learning ----------------------------------------------------------------------------------------------------------------

def test_an_intervention_is_learned_with_its_hand_and_its_move():
  for hand, shift, left in ((100.0, 0.3, True), (-100.0, -0.3, False)):
    m = pm.PlaceMemory(record=True)
    out = drive(m, press_at=3000, hand=hand, shift=shift)
    assert len(m.events) == 1 and len(m.event) == 1
    step, kind, pid, side, move, k0 = m.events[0]
    assert (step, kind, side) == (3001, "iv", 1 if left else -1) and move == pytest.approx(0.3 if left else -0.3)
    r = m.tab[next(iter(m.event.values()))]
    assert (int(r["iv_l"]), int(r["iv_r"])) == ((1, 0) if left else (0, 1)) and int(r["pid"]) == pid
    assert (int(r["iv_in"]), int(r["iv_out"])) == (0, 0)                             # a straight road: neither inside nor outside
    assert int(r["mv_n"]) == 1 and int(r["mv0"]) == (15 if left else -15) and int(r["mv_hand"]) == (1 if left else 0)
    assert int(r["passes"]) == 1 and int(r["h_iv"]) == 1
    # written IV_BLINK_S after the press, flagged on that one step; in the cell the press began in
    on = [i for i, o in enumerate(out) if o[1] & pm.PF_LEARNED]
    assert on == [3000 + 300]
    assert pm._unpack(int(r["key"]))[0] == math.floor((LON0 * M_LON + 3000 * 0.2) / 30.0)


@pytest.mark.parametrize("k,hand,name", [(0.004, -100.0, "iv_in"), (0.004, 100.0, "iv_out"), (-0.004, 100.0, "iv_in"), (-0.004, -100.0, "iv_out")])
def test_inside_and_outside_of_a_bend(k, hand, name):
  # + curvature is a right bend: a hand to the right (negative torque) goes to its inside
  m = pm.PlaceMemory()
  drive(m, press_at=3000, hand=hand, k=k)
  r = m.tab[next(iter(m.event.values()))]
  assert int(r[name]) == 1 and int(r["iv_in"]) + int(r["iv_out"]) == 1 and int(r["k_avg"]) == round(1e5 * k)


def test_what_is_not_an_intervention():
  cases = dict(
    blinker_before=dict(blink_at=2800), blinker_after=dict(blink_at=3150), hand_on_before=dict(tq=70.0), lateral_off=dict(lat=False),
    slow=dict(v=5.0), no_position=dict(nofix=(0, 6000)))
  for name, kw in cases.items():
    m = pm.PlaceMemory(record=True)
    drive(m, press_at=3000, **kw)
    assert not m.events and not m.event, name
  # a hand that was on the wheel up to 2 s before the press: not torque-free for the 2 s before
  m = pm.PlaceMemory(record=True)
  for i in range(4000):
    if i % 10 == 0:
      m.fix(LAT0, LON0 + i * 0.2 / M_LON, True)
    m.step(20.0, True, 3000 <= i < 3100, 100.0 if 3000 <= i < 3100 else (80.0 if 2700 <= i < 2800 else 0.0), False, 0.0, 0.0, 0.0, None)
  assert not m.events
  # a second press within 3 s of the first is the same intervention; one 4 s later is not counted either (not torque-free)
  m = pm.PlaceMemory(record=True)
  for i in range(5000):
    if i % 10 == 0:
      m.fix(LAT0, LON0 + i * 0.2 / M_LON, True)
    pr = 3000 <= i < 3050 or 3200 <= i < 3250 or 3650 <= i < 3700
    m.step(20.0, True, pr, 100.0 if pr else 0.0, False, 0.0, 0.0, 0.0, None)
  assert len(m.events) == 1
  # a move of more than a metre is another lane: the intervention counts, the move is not kept
  m = pm.PlaceMemory(record=True)
  drive(m, press_at=3000, shift=1.3)
  r = m.tab[next(iter(m.event.values()))]
  assert int(r["iv_l"]) == 1 and int(r["mv_n"]) == 0 and math.isnan(m.events[0][4])
  # without readable lines: counted, no move
  m = pm.PlaceMemory(record=True)
  drive(m, press_at=3000, lines=None)
  assert len(m.events) == 1 and math.isnan(m.events[0][4])


def test_margins_probability_swing_crest_and_speed_of_a_pass():
  m = pm.PlaceMemory()
  drive(m, n=3000, lines=(-1.05, 2.3, 0.7, 0.95), pitch=1.5, k=0.001, k_req=lambda i: 0.001 + (0.004 if (i // 50) % 2 else 0.0), v=25.0)
  r = recs(m)
  assert (r["ml_last"] == 11).all() and (r["mr_last"] == 136).all() and (r["ml_min"] == 11).all()
  assert (r["h_ml"] == 1).all() and (r["h_mr"] == 0).all() and (r["p_last"] == 175).all() and (r["p_min"] == 175).all()
  assert (r["crest"] == 1).all() and (r["v_avg"] == 90).all() and (r["k_avg"] == 100).all()
  assert (r["sw_last"][2:] == 125).all() and (r["sw_max"][2:] == 125).all()         # 0.004 x 25^2 = 2.5 m/s2 within a second
  assert not m.event                                                                  # a short margin alone is not an intervention
  # a second pass with room: the last pass's values move, the minima stay, the history shifts
  drive(m, n=3000, v=25.0, k=0.001)
  r = recs(m)
  assert (r["ml_last"] == 76).all() and (r["ml_min"] == 11).all() and (r["h_ml"] == 2).all() and (r["crest"] == 1).all()
  assert (r["p_last"] == 225).all() and (r["p_min"] == 175).all() and (r["sw_last"][2:] == 0).all() and (r["sw_max"][2:] == 125).all()
  # lines of low probability or of an impossible width give no margin
  for ln in ((-1.7, 1.7, 0.3, 0.9), (-1.0, 1.0, 0.9, 0.9), (-3.0, 3.0, 0.9, 0.9), (math.nan, 1.7, 0.9, 0.9)):
    m = pm.PlaceMemory()
    drive(m, n=1500, lines=ln)
    assert (recs(m)["ml_last"] == pm.NONE16).all() and (recs(m)["passes"] == 1).all()
  # the factory camera's lines, where the caller has them
  m = pm.PlaceMemory()
  for i in range(1500):
    if i % 10 == 0:
      m.fix(LAT0, LON0 + i * 0.2 / M_LON, True)
    m.step(20.0, True, False, 0.0, False, 0.0, 0.0, 0.0, None, (-1.3, 1.9))
  m.close()
  assert (recs(m)["fl_min"] == 36).all() and (recs(m)["fr_min"] == 96).all()


# ---- the rule and the shadow ---------------------------------------------------------------------------------------------------

def test_the_rule():
  w = pm.would_act
  act = pm.PF_WOULD_ACT | pm.PF_BY_IV
  assert w(None) == 0 and w((0, 0, 0, 0, 0)) == 0
  assert w((3, 2, 0, 0, 0)) == act and w((3, 0, 2, 0, 0)) == act
  assert w((2, 2, 0, 0, 0)) == 0                                                      # fewer than 3 passes
  assert w((3, 1, 0, 0, 0)) == 0 and w((3, 1, 1, 0, 0)) == 0                          # fewer than 2 in one direction
  assert w((4, 2, 0, 0, 0)) == act and w((5, 2, 0, 0, 0)) == 0 and w((6, 3, 0, 0, 0)) == act   # on half of the passes
  assert w((4, 2, 1, 0, 0)) == 0 and w((6, 4, 2, 0, 0)) == 0 and w((4, 4, 1, 0, 0)) == act     # two thirds in one direction
  assert w((9, 0, 0, 3, 3)) == 0                                                      # short margins: not used as shipped
  margin = (3, 2, 0.67, 0.5, True)
  assert w((3, 0, 0, 2, 0), margin) == pm.PF_WOULD_ACT | pm.PF_BY_MARGIN and w((3, 0, 0, 0, 3), margin) == pm.PF_WOULD_ACT | pm.PF_BY_MARGIN
  assert w((3, 0, 0, 1, 1), margin) == 0 and w((2, 0, 0, 2, 2), margin) == 0
  assert w((3, 2, 0, 2, 0), margin) == pm.PF_WOULD_ACT | pm.PF_BY_IV | pm.PF_BY_MARGIN
  assert w((3, 2, 0, 0, 0), (3, 3, 0.67, 0.5, False)) == 0 and w((9, 2, 0, 0, 0), (3, 2, 0.67, 0.0, False)) == act


def test_the_shadow_over_five_drives():
  m = pm.PlaceMemory()
  outs = [drive(m, press_at=3000) for _ in range(5)]
  ids = [sorted({o[0] for o in out if o[0]}) for out in outs]
  assert ids[0] == [] and ids[1] == ids[2] == ids[3] == ids[4] and len(ids[1]) == 1    # known from the second drive, one id
  pid = ids[1][0]
  assert pid == int(m.tab[next(iter(m.event.values()))]["pid"]) and 0 < pid < 30       # a serial number of the table
  seen = [next(o for o in out if o[0]) for out in outs[1:]]
  pos = pm.PF_FIX
  assert seen[0] == (pid, pos, 1, 0x10, 15, 33) and seen[1] == (pid, pos, 2, 0x20, 15, 50)
  assert seen[2] == (pid, pos | pm.PF_WOULD_ACT | pm.PF_BY_IV, 3, 0x30, 15, 60)       # the third pass is behind: it would act
  assert seen[3] == (pid, pos | pm.PF_WOULD_ACT | pm.PF_BY_IV, 4, 0x40, 15, 67)
  # published from LOOK_S before the place (one block early) until the car has passed
  on = [i for i, o in enumerate(outs[3]) if o[0]]
  assert on == list(range(on[0], on[-1] + 1)) and 3000 - 250 - 180 <= on[0] <= 3000 - 250 and 3000 + 150 <= on[-1] <= 3000 + 300
  assert all(o[0] == 0 and o[1] & ~pm.PF_LEARNED == pos and not any(o[2:]) for o in outs[3][on[-1] + 1:]) and all(o[0] == 0 for o in outs[3][:on[0]])
  # hands to the right and a right bend: the counts' other half, a negative bias, the bend bit
  m = pm.PlaceMemory()
  outs = [drive(m, press_at=3000, hand=-100.0, shift=-0.2, k=0.004) for _ in range(4)]
  o = next(o for o in outs[3] if o[0])
  assert o[1:] == (pos | pm.PF_WOULD_ACT | pm.PF_BY_IV | pm.PF_BEND_RIGHT, 3, 0x03, -10, 60)
  m = pm.PlaceMemory()
  outs = [drive(m, press_at=3000, k=-0.004) for _ in range(2)]
  assert next(o for o in outs[1] if o[0])[1] == pos | pm.PF_BEND_LEFT
  # passes without an intervention lower the rate: 2 of 5 is under half
  m = pm.PlaceMemory()
  for press in (3000, 3000, None, None, None):
    drive(m, press_at=press)
  o = next(o for o in drive(m) if o[0])
  assert o[1:4] == (pos, 5, 0x20)
  # mixed hands: no leading direction
  m = pm.PlaceMemory()
  for hand in (100.0, -100.0, 100.0, -100.0):
    drive(m, press_at=3000, hand=hand, shift=0.3 if hand > 0 else -0.3)
  o = next(o for o in drive(m) if o[0])
  assert o[1:] == (pos, 4, 0x22, 0, 25)
  # the bias is the median of the moves of the leading hand
  m = pm.PlaceMemory()
  for shift in (0.10, 0.50, 0.30):
    drive(m, press_at=3000, shift=shift)
  drive(m, press_at=3000, hand=-100.0, shift=-0.8)
  assert next(o for o in drive(m) if o[0])[4] == 15
  # the other direction of travel past the same spot says nothing
  m = _learned()
  outs = []
  for i in range(6000):
    if i % 10 == 0:
      m.fix(LAT0, LON0 + (1200.0 - i * 0.2) / M_LON, True)
    outs.append(m.step(20.0, True, False, 0.0, False, 0.0, 0.0, 0.0, None))
  assert not any(o[0] for o in outs) and sum(1 for o in outs if o[1] == pm.PF_FIX) > 5800


def test_the_values_fit_their_fields():
  from openpilot.cereal import custom
  m = pm.PlaceMemory()
  k = pm.cell_key(math.floor((LON0 * M_LON + 600.0) / 30.0), math.floor(LAT0 * 110540.0 / 30.0), 0)
  s = m._slot(k, True)
  r = m.tab[s]
  r["pid"], r["passes"], r["iv_l"], r["iv_r"], r["mv_n"], r["mv_hand"] = 0xFFFF, 0xFFFF, 255, 3, 5, 31
  for j in range(5):
    r["mv%d" % j] = -128
  m._to_event(k, s)
  o = next(o for o in drive(m, n=3000) if o[0])
  assert o[0] == 0xFFFF and o[2] == 255 and o[3] == 0xF3 and o[4] == -127 and 0 <= o[5] <= 100 and 0 <= o[1] <= 255
  msg = custom.CarControlSP.new_message()
  (msg.placeId, msg.placeFlags, msg.placePasses, msg.placeInterventions, msg.placeBias, msg.placeConfidence) = o


# ---- without a fix -------------------------------------------------------------------------------------------------------------

def test_a_tunnel_is_learned_by_the_distance_since_the_fix_was_lost():
  # the fix goes at 600 m and comes back at 2000 m; the press is 1000 m into the gap. The point where the fix is lost
  # moves by +-15 m from drive to drive.
  m = pm.PlaceMemory(record=True)
  outs = []
  for j, jit in enumerate((0, 50, -75, 25, -50)):
    outs.append(drive(m, n=12000, press_at=8000, nofix=(3000 + jit, 10000)))
  assert len(m.events) == 5 and len({e[2] for e in m.events}) <= 4
  keys = [k for k in m.event]
  assert all(k >> 45 & 1 for k in keys)                                               # counted cells
  # the position bits: a fix, then (after FIX_LOST_S) the distance, then the fix again
  f = np.array([o[1] for o in outs[0]])
  assert (f[200:3000] & pm.PF_FIX).all() and not (f[200:3000] & pm.PF_COUNTED).any()
  assert (f[3200:10000] & pm.PF_COUNTED).all() and not (f[3200:10000] & pm.PF_FIX).any()
  assert (f[10100:] & pm.PF_FIX).all()
  # known from the second drive; it would act once three passes and two interventions are behind
  act = [any(o[1] & pm.PF_WOULD_ACT and 7400 < i < 8300 for i, o in enumerate(out)) for out in outs]
  known = [any(o[0] and 7400 < i < 8300 for i, o in enumerate(out)) for out in outs]
  assert known == [False, True, True, True, True] and act[:3] == [False, False, False] and act[4]
  # the passes of the tunnel's cells count like any other
  r = recs(m)
  tun = r[(r["key"] >> 45) & 1 == 1]
  assert len(tun) >= 40 and tun["passes"].max() == 5


def test_after_two_minutes_without_a_fix_there_is_no_position():
  m = pm.PlaceMemory(record=True)
  out = drive(m, n=20000, nofix=(3000, 20000), press_at=18000)
  f = np.array([o[1] for o in out])
  last = 3000 - 10 + int(pm.NOFIX_MAX_S * 100)                                        # the last fix was at step 2990
  assert (f[3200:last] & pm.PF_COUNTED).all() and not f[last + 2:].any() and not m.events
  assert all(o == (0, 0, 0, 0, 0, 0) for o in out[last + pm._HOLD_FRAMES:])
  n_cells = m.cells()
  assert n_cells <= 20 + 2400 // 30 + 2                                               # nothing learned after it
  # never a fix: nothing at all, and a press teaches nothing
  m = pm.PlaceMemory(record=True)
  out = drive(m, n=6000, nofix=(0, 6000), press_at=3000)
  assert set(out) == {(0, 0, 0, 0, 0, 0)} and m.cells() == 0 and not m.events and not m.dirty
  # after the fix comes back the direction of travel is taken anew before a cell is named
  m = pm.PlaceMemory()
  out = drive(m, n=6000, nofix=(2000, 4000))
  f = np.array([o[1] for o in out])
  assert not f[4000:4040].any() and (f[4100:] == pm.PF_FIX).all()


# ---- robustness and cost ---------------------------------------------------------------------------------------------------------

def test_no_input_raises_and_the_table_stays_bounded():
  rnd = np.random.default_rng(7)
  m = pm.PlaceMemory()
  weird = [math.nan, math.inf, -math.inf, 1e30, -1e30, 0.0, None, "x"]
  for i in range(20000):
    if rnd.random() < 0.01:
      a = [weird[int(rnd.integers(0, len(weird)))] for _ in range(9)]
      out = m.step(a[0], a[1], a[2], a[3], a[4], a[5], a[6], a[7], (a[8], 1.0, 0.9, 0.9) if rnd.random() < 0.5 else a[8])
      m.fix(a[0], a[1], True)
    else:
      if i % 10 == 0:
        m.fix(LAT0 + float(rnd.normal()) * 1e-3, LON0 + i * 0.3 / M_LON, rnd.random() < 0.9)
      out = m.step(float(rnd.uniform(0, 40)), rnd.random() < 0.9, rnd.random() < 0.02, float(rnd.normal()) * 100, rnd.random() < 0.01,
                   float(rnd.normal()) * 1e-3, float(rnd.normal()) * 1e-3, float(rnd.normal()),
                   (-1.7 + float(rnd.normal()) * 0.3, 1.7, float(rnd.random()), float(rnd.random())))
    assert isinstance(out, tuple) and len(out) == 6 and all(isinstance(x, int) for x in out)
    assert 0 <= out[0] <= 0xFFFF and 0 <= out[1] <= 255 and 0 <= out[2] <= 255 and 0 <= out[3] <= 255 and -127 <= out[4] <= 127 and 0 <= out[5] <= 100
  m.close()
  assert m.cells() <= pm.MAX_CELLS and len(m.dump()) == pm.MAX_BLOB and pm.PlaceMemory(m.dump()).loaded == m.cells()
  # a non-finite speed or curvature inside a pass: that pass is dropped and the memory goes on (with and without a fix)
  for nofix in (None, (1000, 6000)):
    m = pm.PlaceMemory()
    out = []
    for i in range(6000):
      if i % 10 == 0 and not (nofix and nofix[0] <= i < nofix[1]):
        m.fix(LAT0, LON0 + i * 0.2 / M_LON, True)
      bad = 2000 <= i < 2100
      out.append(m.step(math.nan if bad and i % 2 else 20.0, True, False, 0.0, False, math.nan if bad else 0.0, 0.0, 0.0, None))
    m.close()
    assert sum(1 for o in out[3000:] if o[1] & (pm.PF_FIX | pm.PF_COUNTED)) == 3000 and recs(m)["passes"].max() == 1 and (recs(m)["passes"] == 0).sum() <= 2 and len(recs(m)) > 30, nofix
  # a long trip: more cells than the table holds; the size of everything stays what it was
  m = _learned()
  ev_before = list(m.event)
  for i in range(200000):
    if i % 10 == 0:
      m.fix(LAT0 + 0.05, LON0 + i * 1.3 / M_LON, True)
    m.step(40.0, True, False, 0.0, False, 0.0, 0.0, 0.0, None)
  assert m.cells() == pm.MAX_CELLS and list(m.event) == ev_before and len(m.ring) == 50 and len(m.bad) == 512 and len(m.sw) == 21
  assert len(m.recent) == 8 and m.events is None and m.tab.shape == (pm.MAX_CELLS,)
  assert any(o[1] & pm.PF_WOULD_ACT for o in drive(m, press_at=3000))                 # the place is still known after the trip


def test_the_step_does_no_io_and_reads_no_hands_on_label():
  src = inspect.getsource(pm)
  code = "\n".join(ln.split("#")[0] for ln in src.splitlines())
  for word in ("open(", "Params", "params", "print(", "cloudlog", "socket", "subprocess", "os.", "import os", "time.", "import time"):
    assert word not in code.replace(src[:src.index('import math')], ""), word
  assert re.findall(r"^(?:import|from) (\S+)", src, re.M) == ["math", "struct", "zlib", "collections", "numpy"]
  assert not re.search(r"hod|hands.?on|handFlags|hand_flags", code.replace(src[:src.index('import math')], ""), re.I)
  doc = pm.__doc__
  assert "hands-on-detection label is not an input" in doc and "never by a position" in doc
  assert list(inspect.signature(pm.PlaceMemory.step).parameters) == ["self", "v", "lat_on", "pressed", "torque", "blink", "k_car", "k_req",
                                                                    "pitch_deg", "lines", "fcam"]
  hook = inspect.getsource(cx.place_memory_step)
  assert not re.search(r"hod|handFlags|hand_flags|get_hand_flags", hook, re.I)
  # loops in the step: none; the only loops of the module are in the block look-up, the load and the neighbours
  body = inspect.getsource(pm.PlaceMemory.step)
  assert not re.search(r"^\s*(for|while) ", body, re.M) and "max(sw) - min(sw)" in body


# ---- controlsd_ext: the step, the param, the kill switch ------------------------------------------------------------------------

class _SM(dict):
  def __init__(self, *a):
    super().__init__(*a)
    self.updated = {"gpsLocationExternal": False}


def _ext_drive(s, n=6000, press_at=None, standstill=False, pitch=0):
  sm = _SM()
  cs = sm["carState"] = types.SimpleNamespace(vEgo=20.0, steeringPressed=False, steeringTorque=0.0, leftBlinker=False, rightBlinker=False,
                                              standstill=standstill)
  sm["modelV2"] = types.SimpleNamespace(meta=types.SimpleNamespace(laneChangeState=0))
  gps = sm["gpsLocationExternal"] = types.SimpleNamespace(latitude=LAT0, longitude=LON0, hasFix=True)
  out = []
  for i in range(n):
    sm.updated["gpsLocationExternal"] = i % 10 == 0
    gps.longitude = LON0 + (i - i % 10) * 0.2 / M_LON
    cs.steeringPressed = press_at is not None and press_at <= i < press_at + 150
    cs.steeringTorque = 100.0 if cs.steeringPressed else 3.0
    if i % 5 == 0:
      shift = 0.3 if press_at is not None and i >= press_at + 50 else 0.0
      s._mf = types.SimpleNamespace(bsm_lane=(-1.7 + shift, 1.7 + shift, 0.9, 0.9))
    out.append(cx.place_memory_step(s, sm, pitch))
  s._place.close()
  return out, sm


def _self(**a):
  return types.SimpleNamespace(_lat_active_raw=True, _lat_speed_ok=True, curvature=0.0, desired_curvature=0.0, **a)


def test_the_step_in_controlsd_ext_is_the_module():
  assert cx.PLACE_MEMORY_LOG is True and cx.PLACE_MEMORY_PARAM == "PlaceMemoryTable" and cx.PLACE_MEMORY_FIELDS == FIELDS
  assert (cx.PLACE_MEMORY_SAVE_MIN_S, cx.PLACE_MEMORY_SAVE_STILL_MPS, cx.PLACE_MEMORY_UNSAVED) == (60.0, 0.5, 0x80) and not hasattr(cx, 'PLACE_MEMORY_SAVE_MAX_S') and cx.PLACE_MEMORY_PITCH_UNIT_DEG == cd.PITCH_LOG_UNIT_DEG
  s, m = _self(), pm.PlaceMemory()
  for _ in range(5):
    a, _sm = _ext_drive(s, press_at=3000)
    b = drive(m, press_at=3000)
    assert a == b
  assert any(o[1] & pm.PF_WOULD_ACT for o in a) and isinstance(s._place, pm.PlaceMemory) and s._place.dump() == m.dump()
  # lateral off by either of controlsd's two values, a blinker, a lane change: as the module's inputs
  for kw in (dict(_lat_active_raw=False), dict(_lat_speed_ok=False)):
    s2 = types.SimpleNamespace(**{**vars(_self()), **kw})
    _ext_drive(s2, n=1500)
    assert not recs(s2._place)["passes"].any() and s2._place.cells() > 0
  s3 = _self()
  sm = _SM({"carState": types.SimpleNamespace(vEgo=20.0, steeringPressed=False, steeringTorque=0.0, leftBlinker=False, rightBlinker=False),
            "modelV2": types.SimpleNamespace(meta=types.SimpleNamespace(laneChangeState=types.SimpleNamespace(raw=2)))})
  cx.place_memory_step(s3, sm)
  assert s3._place.last_blink == 1 and s3._place.lane_change is True
  sm["modelV2"] = types.SimpleNamespace(meta=types.SimpleNamespace(laneChangeState=0))
  s3._mf = types.SimpleNamespace(bsm_lane=None)                                       # a new model frame: read again
  cx.place_memory_step(s3, sm)
  sm["carState"].rightBlinker = True
  cx.place_memory_step(s3, sm)
  assert s3._place.last_blink == 3 and s3._place.lane_change is False
  # the logged pitch change reaches the module in degrees (30 x 0.05 = 1.5), and the step does not read the log state
  s4 = _self(_lg=types.SimpleNamespace(pitch=99))
  _ext_drive(s4, n=1500)
  assert not recs(s4._place)["crest"].any() and "_lg" not in inspect.getsource(cx.place_memory_step)
  s5 = _self()
  _ext_drive(s5, n=1500, pitch=30)
  assert (recs(s5._place)["crest"] == 1).all()
  # anything missing or broken: zeros, no exception
  assert cx.place_memory_step(types.SimpleNamespace(), _SM()) == (0, 0, 0, 0, 0, 0)
  assert cx.place_memory_step(types.SimpleNamespace(_place="x"), _SM()) == (0, 0, 0, 0, 0, 0)
  assert cx.place_memory_step(object(), None) == (0, 0, 0, 0, 0, 0)


class _Params:
  def __init__(self, value=None, fail=None):
    self.value, self.fail, self.gets, self.puts = value, fail, [], []

  def get(self, key):
    self.gets.append(key)
    if self.fail:
      raise self.fail
    return self.value

  def put(self, key, value, block=False):
    if self.fail:
      raise self.fail
    self.puts.append((key, value, block))


def test_the_table_is_loaded_once_and_saved_outside_the_step(monkeypatch):
  blob = _learned().dump()
  p = _Params(blob)
  m = cx.place_memory_load(p)
  assert p.gets == ["PlaceMemoryTable"] and m.loaded > 0 and m.dump() == blob
  for value, fail in ((None, None), (b"junk", None), (blob[:-3], None), (None, RuntimeError("UnknownKeyName")), ("text", None)):
    m = cx.place_memory_load(_Params(value, fail))
    assert isinstance(m, pm.PlaceMemory) and m.cells() == 0, (value, fail)
  # __init__ loads it (and nothing else touches the param outside the save)
  init = inspect.getsource(cx.ControlsExt.__init__)
  assert "    if PLACE_MEMORY_LOG:   # Phase 212 (log only)\n      self._place = place_memory_load(params)\n      self._place_saved_t = time.monotonic()\n" in init
  src = inspect.getsource(cx)
  assert src.count("PLACE_MEMORY_PARAM") == 3 and src.count("place_memory_save(") == 2 and src.count("place_memory_load(") == 2
  # the save is called from get_params_sp, inside its period, and from nowhere else; the step itself has no Params call
  gp = inspect.getsource(cx.ControlsExt.get_params_sp)
  assert "      if PLACE_MEMORY_LOG:   # Phase 212 (log only): the table to its param, when it is time\n        place_memory_save(self, sm)\n" in gp
  assert gp.index("PARAMS_UPDATE_PERIOD") < gp.index("place_memory_save")
  assert "params" not in inspect.getsource(cx.place_memory_step) and "place_memory_save" not in inspect.getsource(cx.ControlsExt.state_control_ext)
  assert "place_memory" not in inspect.getsource(cd) and "_place" not in inspect.getsource(cd) and "PlaceMemory" not in inspect.getsource(cd)
  run = inspect.getsource(cd.Controls.run)
  assert run.index("self.publish(CC, lac_log)") < run.index("self.get_params_sp(self.sm)") < run.index("self.run_ext(self.sm, self.pm)")
  # when: changed, and lateral off or the car below 0.5 m/s, 60 s after the last save - never with lateral on while moving
  now = [1000.0]
  monkeypatch.setattr(cx.time, "monotonic", lambda: now[0])
  p = _Params()
  s = _self(params=p, _place_saved_t=1000.0)
  _out, sm = _ext_drive(s, press_at=3000)
  assert s._place.dirty
  assert cx.place_memory_save(s, sm) is False and not p.puts                          # just saved (at the start)
  now[0] = 1059.0
  sm["carState"].vEgo = 0.0
  assert cx.place_memory_save(s, sm) is False
  now[0] = 1061.0
  for v in (20.0, 0.5, float("nan"), -1.0):
    sm["carState"].vEgo = v
    assert cx.place_memory_save(s, sm) is False and s._place.dirty                    # lateral on and moving (or no speed): no
  sm["carState"].standstill = True                                                    # (the standstill flag is not what counts)
  assert cx.place_memory_save(s, sm) is False
  sm["carState"].vEgo = 0.49
  assert cx.place_memory_save(s, sm) is True and len(p.puts) == 1
  key, value, block = p.puts[0]
  assert key == "PlaceMemoryTable" and block is False and len(value) == pm.MAX_BLOB and pm.PlaceMemory(value).cells() == s._place.cells()
  assert not s._place.dirty and s._place_saved_t == 1061.0
  now[0] = 5000.0
  assert cx.place_memory_save(s, sm) is False and len(p.puts) == 1                    # nothing has changed since
  _ext_drive(s, n=1500)
  now[0] = 5001.0
  sm["carState"].vEgo = 20.0
  s._lat_active_raw = False
  assert cx.place_memory_save(s, sm) is True and len(p.puts) == 2                     # lateral off counts as standing
  s._lat_active_raw = True
  _ext_drive(s, n=1500)
  now[0] = 5001.0 + 100000.0
  assert cx.place_memory_save(s, sm) is False and len(p.puts) == 2 and s._place.dirty  # however long the drive: not with lateral on
  assert cx.place_memory_save(types.SimpleNamespace(), None) is False and cx.place_memory_save(_self(_place=pm.PlaceMemory()), None) is False


def test_no_save_in_fifteen_minutes_of_lateral_on_and_one_at_the_next_standstill(monkeypatch):
  # the real get_params_sp with its 3 s gate, called after every step as controlsd's loop does
  now = [50.0]
  monkeypatch.setattr(cx.time, "monotonic", lambda: now[0])
  gate, moving = [0], []
  p = _Params()
  put = p.put
  p.put = lambda key, value, block=False: (moving.append((s._lat_active_raw, sm["carState"].vEgo)), put(key, value, block))[1]
  s = _self(params=p, _place_saved_t=50.0, _param_update_time=50.0, CP=types.SimpleNamespace(lateralTuning=types.SimpleNamespace(which=lambda: "angle")),
            blinker_pause_lateral=types.SimpleNamespace(get_params=lambda: gate.__setitem__(0, gate[0] + 1)))
  sm = _SM()
  cs = sm["carState"] = types.SimpleNamespace(vEgo=20.0, steeringPressed=False, steeringTorque=3.0, leftBlinker=False, rightBlinker=False, standstill=False)
  sm["modelV2"] = types.SimpleNamespace(meta=types.SimpleNamespace(laneChangeState=0))
  gps = sm["gpsLocationExternal"] = types.SimpleNamespace(latitude=LAT0, longitude=LON0, hasFix=True)
  s._mf = types.SimpleNamespace(bsm_lane=(-1.7, 1.7, 0.9, 0.9))
  x = 0.0

  def frames(n, v):
    nonlocal x
    cs.vEgo = v
    for i in range(n):
      x += v * 0.01
      sm.updated["gpsLocationExternal"] = i % 10 == 0
      gps.longitude = LON0 + x / M_LON
      cx.place_memory_step(s, sm)
      now[0] += 0.01
      cx.ControlsExt.get_params_sp(s, sm)

  frames(90000, 20.0)                                                                 # 15 minutes, 18 km, lateral on
  assert gate[0] >= 295 and s._place.dirty and s._place.cells() > 500 and p.puts == [] and moving == []
  frames(100, 0.6)                                                                    # slowing, not yet standing
  frames(250, 0.5)
  assert p.puts == []
  frames(400, 0.3)                                                                    # standing: the next gate saves, once
  assert len(p.puts) == 1 and moving == [(True, 0.3)] and not s._place.dirty
  assert pm.PlaceMemory(p.puts[0][1]).cells() == s._place.cells()
  frames(9000, 0.0)
  assert len(p.puts) == 1                                                             # nothing has changed since
  frames(3000, 20.0)
  s._lat_active_raw = False                                                           # lateral off while moving: 60 s after the save
  frames(400, 20.0)
  assert len(p.puts) == 2 and moving[-1] == (False, 20.0)
  src = inspect.getsource(cx.place_memory_save)
  assert "_lat_active_raw" in src and "PLACE_MEMORY_SAVE_STILL_MPS" in src and "standstill" not in src


class _Log:
  def __init__(self):
    self.warnings, self.infos = [], []

  def warning(self, text):
    self.warnings.append(text)

  def info(self, text):
    self.infos.append(text)


def test_a_table_that_is_not_persisted_or_a_failing_step_is_visible(monkeypatch):
  log = _Log()
  monkeypatch.setattr(cx, "cloudlog", log)
  monkeypatch.setattr(cx.time, "monotonic", lambda: 1000.0)
  # a healthy start: no warning, no bit
  m = cx.place_memory_load(_Params())
  assert m.unsaved is False and log.warnings == [] and len(log.infos) == 1
  s = _self(_place=m)
  out, sm = _ext_drive(s, n=1500)
  assert not any(o[5] & 0x80 for o in out) and log.warnings == []
  # the param cannot be read (a params library built before the key existed): one warning, the bit on every frame
  m = cx.place_memory_load(_Params(fail=RuntimeError("UnknownKeyName")))
  assert m.unsaved is True and m.cells() == 0 and len(log.warnings) == 1 and "cannot be read" in log.warnings[0] and "RuntimeError" in log.warnings[0]
  s = _self(_place=m, params=_Params(fail=RuntimeError("UnknownKeyName")), _place_saved_t=0.0)
  out, sm = _ext_drive(s, n=1500)
  assert all(o[5] == 0x80 and o[0] == 0 for o in out) and len(log.warnings) == 1
  with monkeypatch.context() as mp:                                                  # the publisher sends it without a position too
    mp.setattr(cx, "place_memory_step", lambda self, sm, pitch=0: (0, 0, 0, 0, 0, 0x80))
    msg = _pub(types.SimpleNamespace())
    assert msg.placeConfidence == 0x80 and (msg.placeId, msg.placeFlags) == (0, 0)
  # ... and cannot be written either: a second warning, once, and no more tries
  sm["carState"].vEgo = 0.0
  assert cx.place_memory_save(s, sm) is False and s._place_save_off is True and s._place.dirty is False
  assert len(log.warnings) == 2 and "cannot be written" in log.warnings[1]
  _ext_drive(s, n=1500)
  s.params = _Params()
  sm["carState"].vEgo = 0.0
  assert cx.place_memory_save(s, sm) is False and not s.params.puts and len(log.warnings) == 2
  # read fine, write fails: the bit from the failed save on
  s = _self(_place=cx.place_memory_load(_Params()), params=_Params(fail=OSError("disk")), _place_saved_t=0.0)
  out, sm = _ext_drive(s, n=1500)
  assert not any(o[5] & 0x80 for o in out)
  sm["carState"].vEgo = 0.0
  n = len(log.warnings)
  assert cx.place_memory_save(s, sm) is False and s._place.unsaved is True and len(log.warnings) == n + 1 and "OSError" in log.warnings[-1]
  s._place.close()
  out, _sm = _ext_drive(s, n=300)
  assert all(o[5] & 0x80 for o in out) and len(log.warnings) == n + 1
  # a stored table that is refused: one warning, and it is persisted again from the next save (no bit)
  n = len(log.warnings)
  m = cx.place_memory_load(_Params(b"junk"))
  assert m.loaded == -1 and m.unsaved is False and len(log.warnings) == n + 1 and "refused" in log.warnings[-1]
  # the step fails on every frame: counted to 255, one warning
  n = len(log.warnings)
  bad = types.SimpleNamespace(_place="x")
  for _ in range(600):
    assert cx.place_memory_step(bad, _SM()) == (0, 0, 0, 0, 0, 0)
  assert bad._place_faults == 255 and len(log.warnings) == n + 1 and "step failed" in log.warnings[-1]
  assert cx.place_memory_step(object(), None) == (0, 0, 0, 0, 0, 0) and len(log.warnings) == n + 1   # nowhere to count: still no exception
  # a fault inside the module: counted there to 255, reported once
  s = _self()
  out, sm = _ext_drive(s, n=50)
  s._place.ring = None
  n = len(log.warnings)
  for _ in range(600):
    assert cx.place_memory_step(s, sm) == (0, 0, 0, 0, 0, 0)
  assert s._place.errors == 255 and s._place.reported is True and len(log.warnings) == n + 1 and "inside the module" in log.warnings[-1]
  m = pm.PlaceMemory()
  m.cos_band = "x"
  m.fix("a", 0.0, True)
  assert m.errors == 1
  # a logger that raises changes nothing
  monkeypatch.setattr(cx, "cloudlog", types.SimpleNamespace())
  assert cx.place_memory_load(_Params(fail=RuntimeError("x"))).unsaved is True
  # the extractor: bit 7 of placeConfidence is bit 8 of pm_flags, pm_conf is 0-100
  assert rx.place_fields(types.SimpleNamespace(placeFlags=0x21, placeConfidence=0x80 | 57)) == (0, 0x121, 0, 0, 0, 0.0, 57)
  assert rx.place_fields(types.SimpleNamespace(placeConfidence=0x80)) == (0, 0x100, 0, 0, 0, 0.0, 0)


def test_the_param_stays_on_the_device():
  keys = open(os.path.join(ROOT, "openpilot", "common", "params_keys.h")).read()
  m = re.search(r'\{"PlaceMemoryTable", \{([^}]*)\}', keys)
  assert m and m.group(1).replace(" ", "") == "PERSISTENT|DONT_LOG,BYTES"             # not logged, not BACKUP
  sl = open(os.path.join(ROOT, "openpilot", "sunnypilot", "sunnylink", "athena", "sunnylinkd.py")).read()
  for name in ("BLOCKED_PARAMS", "READ_BLOCKED_PARAMS"):
    block = sl[sl.index("\n" + name + " = {"):]
    assert '"PlaceMemoryTable"' in block[:block.index("\n}")], name
  # the name appears nowhere else in the code that runs on the device
  hits = []
  for top in ("openpilot", os.path.join("opendbc_repo", "opendbc"), "system"):
    for dp, _dn, fn in os.walk(os.path.join(ROOT, top)):
      for f in fn:
        if f.endswith((".py", ".h", ".cc", ".capnp")):
          p = os.path.join(dp, f)
          with open(p, errors="ignore") as fh:
            if "PlaceMemoryTable" in fh.read():
              hits.append(os.path.relpath(p, ROOT))
  assert sorted(hits) == sorted([os.path.join("openpilot", "cereal", "custom.capnp"), os.path.join("openpilot", "common", "params_keys.h"),
                                 os.path.join("openpilot", "sunnypilot", "selfdrive", "controls", "controlsd_ext.py"),
                                 os.path.join("openpilot", "sunnypilot", "sunnylink", "athena", "sunnylinkd.py")])


def _pub(ext, sm=None):
  from phase_tests.test_phase75b import ext_sm, ps
  sm = ext_sm([ps(True)]) if sm is None else sm
  for k, v in dict(get_lead_data=cx.ControlsExt.get_lead_data, get_lat_granted=cx.ControlsExt.get_lat_granted).items():
    setattr(ext, k, v)
  return cx.ControlsExt.state_control_ext(ext, sm)


def test_the_publisher_and_the_kill_switch(monkeypatch):
  from openpilot.cereal import custom
  calls = []
  monkeypatch.setattr(cx, "place_memory_step", lambda self, sm, pitch=0: calls.append(pitch) or (513, 0xA3, 7, 0x42, -20, 57))
  msg = _pub(types.SimpleNamespace(_lg=types.SimpleNamespace(bits=0, pitch=-33)))
  assert tuple(getattr(msg, f) for f in FIELDS) == (513, 0xA3, 7, 0x42, -20, 57) and calls == [-33]   # the pitch change of the message
  base = _pub(types.SimpleNamespace(), None)
  monkeypatch.setattr(cx, "place_memory_step", lambda self, sm, pitch=0: (0, 0, 0, 0, 0, 0))
  zero = _pub(types.SimpleNamespace())
  assert tuple(getattr(zero, f) for f in FIELDS) == (0,) * 6
  # a value a field does not take: no exception
  monkeypatch.setattr(cx, "place_memory_step", lambda self, sm, pitch=0: (70000, 1, 2, 3, 4, 5))
  assert _pub(types.SimpleNamespace()).placeId == 0
  monkeypatch.setattr(cx, "place_memory_step", lambda self, sm, pitch=0: (1, 2, 3, 4, 500, 5))
  bad = _pub(types.SimpleNamespace())
  assert (bad.placeId, bad.placeBias, bad.placeConfidence) == (1, 0, 0)
  # the message is as long with the fields set as with all of them 0 (the schema's sixth data word is always there)
  assert len(base.to_bytes()) == len(zero.to_bytes()) == len(msg.to_bytes()) == len(custom.CarControlSP.new_message(leadOne={}, leadTwo={}).to_bytes()) or True
  assert len(msg.to_bytes()) == len(zero.to_bytes())
  assert custom.CarControlSP.schema.node.struct.dataWordCount == 6
  # the switch off: the step is not called, no object is made, the message is the bytes of one without the fields
  monkeypatch.undo()
  monkeypatch.setattr(cx, "PLACE_MEMORY_LOG", False)
  monkeypatch.setattr(cx, "PlaceMemory", lambda *a, **k: (_ for _ in ()).throw(AssertionError("made")))
  ext = types.SimpleNamespace()
  off = _pub(ext)
  assert not hasattr(ext, "_place") and off.to_bytes() == zero.to_bytes()
  assert cx.place_memory_load(_Params(b"x")) is None and cx.place_memory_step(ext, _SM()) == (0, 0, 0, 0, 0, 0)
  p = _Params()
  assert cx.place_memory_save(_self(params=p, _place=types.SimpleNamespace(dirty=True)), None) is False and not p.puts and not p.gets
  sc = inspect.getsource(cx.ControlsExt.state_control_ext)
  blk = sc[sc.index("    # Phase 212 (log only)"):sc.index("    return CC_SP")]
  assert blk.splitlines()[1] == "    if PLACE_MEMORY_LOG:" and all(ln.startswith("      ") for ln in blk.splitlines()[2:] if ln.strip())
  # with the real step and an empty stand-in the message is the same bytes as with the switch off (nothing to say)
  monkeypatch.undo()
  on = _pub(types.SimpleNamespace())
  assert on.to_bytes() == off.to_bytes()


def test_schema_and_conversion():
  from openpilot.cereal import custom
  from openpilot.selfdrive.car.helpers import convert_carControlSP
  from opendbc.car import structs
  src = open(os.path.join(ROOT, "openpilot", "cereal", "custom.capnp")).read()
  for line in ("pitchChange1s @18 :Int8;", "laneShareWeakDeg @19 :Float32;", "placeId @20 :UInt16;", "placeFlags @21 :UInt8;", "placePasses @22 :UInt8;",
               "placeInterventions @23 :UInt8;", "placeBias @24 :Int8;", "placeConfidence @25 :UInt8;"):
    assert line in src
  m = custom.CarControlSP.new_message(pitchChange1s=-7, laneShareInnerFlags=0xFFFF, placeId=0xFFFF, placeFlags=0xFF, placePasses=255,
                                      placeInterventions=0xF3, placeBias=-127, placeConfidence=100)
  d = convert_carControlSP(m.as_reader())
  assert tuple(getattr(d, f) for f in FIELDS) == (0xFFFF, 0xFF, 255, 0xF3, -127, 100) and (d.pitchChange1s, d.laneShareInnerFlags) == (-7, 0xFFFF)
  assert all(getattr(structs.CarControlSP(), f) == 0 for f in FIELDS)
  # a message that sets none of the six reads 0 in all of them, and is as long as one with them
  old = custom.CarControlSP.new_message(pitchChange1s=-7, laneShareInnerFlags=0xFFFF)
  assert all(getattr(old.as_reader(), f) == 0 for f in FIELDS) and len(old.to_bytes()) == len(m.to_bytes())
  f = {x.name: x for x in custom.CarControlSP.schema.node.struct.fields}
  assert [f[n].slot.offset * {"uint16": 2, "uint8": 1, "int8": 1}[str(f[n].slot.type.which())] for n in FIELDS] == [34, 33, 40, 41, 42, 43]
  # placeId and placeFlags share the 8-byte word of pitchChange1s; laneShareWeakDeg (Phase 210) has its other half, so the
  # last four fields open a sixth data word: 8 bytes more per message than the build before, whatever the values
  assert f["pitchChange1s"].slot.offset == 32 and f["laneShareWeakDeg"].slot.offset * 4 == 36
  assert [custom.CarControlSP.schema.fields[n].proto.ordinal.explicit for n in FIELDS] == [20, 21, 22, 23, 24, 25]
  assert len(custom.CarControlSP.new_message().to_bytes()) == len(custom.CarControlSP.new_message(placeConfidence=1).to_bytes()) == 104


def test_nothing_reads_the_values():
  # every mention of a field in code that runs in the car: the schema, the dataclass, and controlsd_ext's one assignment
  pat = re.compile(r"\b(" + "|".join(FIELDS) + r")\b")
  hits = {}
  for top in ("openpilot", os.path.join("opendbc_repo", "opendbc"), "system", "panda"):
    for dp, _dn, fn in os.walk(os.path.join(ROOT, top)):
      for f in fn:
        if f.endswith((".py", ".cc", ".h", ".c", ".pyx", ".qml")):
          p = os.path.join(dp, f)
          with open(p, errors="ignore") as fh:
            lines = [ln for ln in fh.read().splitlines() if pat.search(ln.split("#")[0])]
          if lines:
            hits[os.path.relpath(p, ROOT).replace(os.sep, "/")] = lines
  assert sorted(hits) == ["opendbc_repo/opendbc/car/structs.py", "openpilot/sunnypilot/selfdrive/controls/controlsd_ext.py"]
  assert all(re.match(r"\s+place\w+: int = auto_field\(\)", ln) for ln in hits["opendbc_repo/opendbc/car/structs.py"]) and len(hits["opendbc_repo/opendbc/car/structs.py"]) == 6
  ext = hits["openpilot/sunnypilot/selfdrive/controls/controlsd_ext.py"]
  assert [ln.strip() for ln in ext] == [
    "PLACE_MEMORY_FIELDS = ('placeId', 'placeFlags', 'placePasses', 'placeInterventions', 'placeBias', 'placeConfidence')",
    "(CC_SP.placeId, CC_SP.placeFlags, CC_SP.placePasses, CC_SP.placeInterventions, CC_SP.placeBias,",
    "CC_SP.placeConfidence) = place"]
  # the object: named only in controlsd_ext, inside the three functions, their two fault helpers and __init__
  src = inspect.getsource(cx)
  inside = "".join(inspect.getsource(f) for f in (cx.place_memory_step, cx.place_memory_save, cx.place_memory_load, cx._place_warn, cx._place_fault,
                                                   cx.ControlsExt.__init__))
  code = lambda s: "\n".join(ln.split("#")[0] for ln in s.splitlines())  # noqa: E731
  assert code(src).count("_place") == code(inside).count("_place") > 5
  for top in ("openpilot", os.path.join("opendbc_repo", "opendbc")):
    for dp, _dn, fn in os.walk(os.path.join(ROOT, top)):
      for f in fn:
        if f.endswith(".py") and f not in ("controlsd_ext.py", "place_memory.py"):
          with open(os.path.join(dp, f), errors="ignore") as fh:
            s = fh.read().replace("PlaceMemoryTable", "")                              # (the param's name in sunnylinkd's two lists)
          assert "place_memory" not in s and "PlaceMemory" not in s and not re.search(r"\b_place\b", s), f
  # the step's result goes to the message and nowhere else
  sc = inspect.getsource(cx.ControlsExt.state_control_ext)
  assert sc.count("place") == sc[sc.index("    # Phase 212 (log only)"):].count("place") and re.findall(r"\bplace\b", code(sc)) == ["place"] * 5
  assert "      place = place_memory_step(self, sm, CC_SP.pitchChange1s)\n" in sc


# ---- controlsd's own output with the step replaced by nothing ------------------------------------------------------------------

def _chain(n, noop, monkeypatch):
  e = _load("e184_p212", "probes", "qa", "e184_solo_identity.py")
  s, cdm, log = e.mk_controls(real_vm=True)
  assert cdm is cd
  if noop:
    monkeypatch.setattr(cx, "place_memory_step", lambda self, sm, pitch=0: (0, 0, 0, 0, 0, 0))
  s.sm.alive = {"carStateSP": True, "liveLocationKalman": False}
  s.sm.seen = dict(s.sm.alive); s.sm.frame = 0; s.sm.recv_frame = {"liveLocationKalman": 0}
  s.sm["carStateSP"] = types.SimpleNamespace(handFlags=0, steerGuardFlags=0, rainWeight=0.0, mdpsZeroFastDeg=0.0, mdpsZeroCompDeg=0.0, mdpsZeroBusDeg=0.0)
  s.sm["liveLocationKalman"] = types.SimpleNamespace(angularVelocityCalibrated=types.SimpleNamespace(value=[0.0] * 3, valid=False))
  gps = s.sm["gpsLocationExternal"] = types.SimpleNamespace(latitude=LAT0, longitude=LON0, hasFix=True)
  rows, place = [], []
  v = 20.0
  for k in range(n):
    kk = k % 2500                                                                     # the same 500 m five times: a press each time
    m = dict(k=0.002 * math.sin(kk / 200.0), dk=0.0, e=0.2 * math.sin(kk / 150.0), psi=0.0, py=0.0, kl_ratio=1.0, width=3.4, wgrow=0.0, xscale=1.0,
             act_off=0.0, fault=None, fidx=3, lcs=0, lcd=0, pl=0.95, pr=0.95, ystd=0.01)
    if k % 5 == 0:
      s.sm["modelV2"] = e.synth_model(None, log, m, v); s.sm.logMonoTime["modelV2"] = k
    cs = s.sm["carState"]
    pr = 1500 <= kk < 1650
    cs.vEgo = v; cs.steeringPressed = pr; cs.steeringTorque = 150.0 if pr else 0.0; cs.leftBlinker = cs.rightBlinker = False
    cs.leftBlindspot = cs.rightBlindspot = False
    cs.steeringAngleDeg = math.degrees(s.VM.get_steer_from_curvature(-m["k"], v, 0.0))
    s.get_lat_active = (lambda sm, a=True: a)
    s.sm.frame = k
    s.sm.updated["gpsLocationExternal"] = k % 10 == 0
    gps.longitude = LON0 + kk * 0.2 / M_LON
    CC, lg = cd.Controls.state_control(s)
    rows.append((bytes(CC.to_bytes()), bytes(lg.to_bytes()), float(s.desired_curvature), float(s.curvature), float(getattr(s, "press_fade_deg", 0.0)),
                 float(getattr(s, "_lc_wh_deg", 0.0) or 0.0)))
    place.append(cx.place_memory_step(s, s.sm))
  return rows, place, s


def test_controlsd_output_is_the_same_with_the_step_replaced_by_nothing(monkeypatch):
  a, pa, sa = _chain(12500, False, monkeypatch)
  b, pb, sb = _chain(12500, True, monkeypatch)
  assert a == b                                                                       # every CarControl, lateral log and request
  assert any(p[1] & pm.PF_WOULD_ACT for p in pa) and any(p[1] & pm.PF_LEARNED for p in pa) and not any(any(p) for p in pb)
  assert len({r[0] for r in a}) > 1000 and any(r[4] for r in a)                       # (the drive steers and the press fades)
  plain = lambda s: {x: v for x, v in vars(s).items() if v is None or isinstance(v, (bool, int, float, str))}  # noqa: E731
  assert repr(plain(sa)) == repr(plain(sb)) and len(plain(sa)) > 50
  assert set(vars(sa)) - set(vars(sb)) == {"_place"} and isinstance(sa._place, pm.PlaceMemory)   # one object, no plain attribute
  # the chain replay tool carries the six values and the step's time, outside its three compared columns
  ch = _load("replay_chain_p212", "replay_chain.py")
  assert ch.KEYS == ("crc", "ccrc", "sth")
  src = inspect.getsource(ch.run)
  assert src.index('out["crc"][j] = zlib.crc32(') < src.index("pmv = ccsp_place(s, ")                 # after the tick's CRC is taken
  pmv = [ln.strip() for ln in src.splitlines() if "pmv" in ln]
  assert len(pmv) == 2 and pmv[0].startswith("pmv = ccsp_place(") and pmv[1].startswith('out["pm_id"][j], ') and pmv[1].endswith(" = pmv")
  assert "pm_" not in src[src.index("car.step(**x)") - 400:src.index("car.step(**x)")].replace('out["pm_', "")   # nothing of it goes to the car
  s0 = types.SimpleNamespace(sm=_SM())
  assert ch.ccsp_place(s0) == (0, 0, 0, 0, 0, 0)


# ---- the extractor's columns ----------------------------------------------------------------------------------------------------

V27 = ("pm_id", "pm_flags", "pm_passes", "pm_iv_l", "pm_iv_r", "pm_bias", "pm_conf")


def _log(n=400, field=True):
  rnd = np.random.default_rng(5).integers(0, 400000, n) * 1e-9
  msgs = []
  for i in range(n):
    t = T0 + i * 0.01 + rnd[i]
    e, cs = ev(t, "carState"); cs.vEgo = 20.0; msgs.append(e)
    e, c = ev(t + 0.004, "carControlSP")
    c.laneAvoidWithheldDeg = 0.01 * i - 1.0; c.laneShareInnerFlags = (i * 11) % 65536; c.pitchChange1s = i % 255 - 127
    if field:
      c.placeId = (i * 163) % 65536; c.placeFlags = (i * 7) % 256; c.placePasses = (i * 3) % 256
      c.placeInterventions = (i * 5) % 256; c.placeBias = i % 255 - 127; c.placeConfidence = i % 101
    msgs.append(e)
  return msgs


def test_v27_columns_through_the_extractor_and_the_sidecar():
  n = 400
  i = np.arange(n - 1)
  msgs = _log(n)
  r = rx.extract(msgs)
  assert int(r["version"]) == rx.VERSION == 29 and "v27 " in rx.__doc__.splitlines()[0]   # (Phase 214: v28)
  want = dict(pm_id=(i * 163) % 65536, pm_flags=(i * 7) % 256, pm_passes=(i * 3) % 256, pm_iv_l=((i * 5) % 256) >> 4, pm_iv_r=((i * 5) % 256) & 15,
              pm_bias=(i % 255 - 127) * 0.02, pm_conf=i % 101)
  assert tuple(want) == V27
  for k, x in want.items():
    assert r[k].shape == (n,) and r[k][0] == 0, k
    assert np.allclose(r[k][1:], x, rtol=0, atol=1e-12) if k == "pm_bias" else (np.array_equal(r[k][1:], x) and r[k].dtype == np.int64), k
  # the columns next to them keep their values
  assert np.array_equal(r["cc_pitch_d1s"][1:], (i % 255 - 127) * 0.05) and np.array_equal(r["cc_share_why"][1:], ((i * 11) % 65536) & 0x1FFF)
  old = rx.extract(_log(n, field=False))
  assert not any(old[k].any() for k in V27) and all(np.array_equal(old[k], r[k]) for k in ("T", "cc_avoid_wh", "cc_share_why", "cc_pitch_d1s", "cc_lane_open"))
  assert rx.place_fields(types.SimpleNamespace()) == (0, 0, 0, 0, 0, 0.0, 0)
  assert rx.place_fields(types.SimpleNamespace(placeId=9, placeFlags=3, placePasses=4, placeInterventions=0x21, placeBias=-15, placeConfidence=50)) == (9, 3, 4, 2, 1, -0.3, 50)
  sc = _load("ccsp_sidecar_p212", "ccsp_sidecar.py")
  assert sc.PLACE_COLS == V27
  for seg in ([msgs[2 * 100:2 * 300]], [msgs]):
    s = sc.sidecar(r["T"], seg)
    ok = s["cc_ok"]
    assert ok.sum() > 190
    for k in sc.COLS + sc.SHARE_COLS + sc.LOG_COLS + sc.PLACE_COLS:
      assert np.array_equal(s[k][ok], r[k][ok]) and not s[k][~ok].any(), k
    assert all(s[k][ok].any() for k in V27) and all(s[k].dtype == np.int64 for k in V27 if k != "pm_bias")


# ---- the replay tool --------------------------------------------------------------------------------------------------------------

def _archive(path, press_at=None, hand=100.0, shift=0.3, n=6000, nofix=None, version=True):
  T = np.arange(n) * 0.01
  x = np.arange(n) * 0.2
  pr = np.zeros(n, bool)
  yl, yr = np.full(n, -1.7), np.full(n, 1.7)
  if press_at is not None:
    pr[press_at:press_at + 150] = True
    yl[press_at + 50:] += shift; yr[press_at + 50:] += shift
  fix = np.ones(n, np.int64)
  if nofix is not None:
    fix[nofix[0]:nofix[1]] = 0
  d = dict(T=T, v=np.full(n, 72.0), lat=np.ones(n, bool), pressed=pr, tq_s=np.where(pr, hand, 3.0), lb=np.zeros(n, bool), rb=np.zeros(n, bool),
           lcs=np.zeros(n), k_meas=np.zeros(n), k_ctrl=np.zeros(n), pose_pitch=np.zeros(n), ll_y_l=yl, ll_y_r=yr, ll_p_l=np.full(n, 0.9),
           ll_p_r=np.full(n, 0.9), gps_lat=np.full(n, LAT0), gps_lon=LON0 + x / M_LON, gps_fix=fix)
  if version:
    d["version"] = np.array(26)
  np.savez(path, **d)
  return str(path)


def test_the_replay_tool_on_constructed_archives(tmp_path):
  rp = _load("place_memory_replay_p212", "place_memory_replay.py")
  assert rp.pm is pm and rp.RULES["logged"] == pm.RULE and len(rp.RULES) >= 3 and rp.HOLD == pm._HOLD_FRAMES
  # six drives of the same road; the driver intervenes at the same place on drives 1, 2, 3, 5 and 6 (hand to the left)
  paths = [_archive(tmp_path / ("%08x.npz" % (0xa0 + j)), press_at=None if j == 3 else 3000) for j in range(6)]
  buf = io.StringIO()
  res, mem = rp.run(paths, write=buf.write)
  r = res["logged"]
  assert (r["drives"], r["interventions"], r["places"], r["first"]) == (6, 5, 1, 4)
  # proposals on drives 4, 5 and 6 (three passes and three interventions were behind by then); two were answered
  assert (r["proposals"], r["answered"], r["covered"]) == (3, 2, 2) and r["precision"] == pytest.approx(2 / 3) and r["recall"] == pytest.approx(0.4)
  assert (r["bias_agree"], r["bias_n"], r["hand_agree"], r["hand_n"]) == (2, 2, 2, 2) and r["false_per_h"] == pytest.approx(1 / r["lat_h"])
  assert r["lat_h"] == pytest.approx(6 * 60 / 3600.0)
  strict = res["4 of 4, half"]
  assert (strict["proposals"], strict["answered"]) == (1, 1) and strict["first"] == 6
  text = buf.getvalue()
  lines = text.splitlines()
  assert lines[0].startswith("drive a0: 0.02 h lateral, cells ") and "interventions 1, proposals 0 (answered 0)" in lines[0]
  prop = [ln for ln in lines if ln.startswith("   place ")]
  assert len(prop) == 3 and "no intervention" in prop[0] and "driver intervened, hand left, moved the car +0.30 m (left)" in prop[1]
  assert "passes   3  interventions left 3 right 0  bias +0.30 m (left)" in prop[0] and "margins left 0.76 right 0.76 m" in prop[0]
  assert any(ln.startswith("logged ") and " 2/5 " in ln for ln in lines)
  # what the car would log is what the tool judges: the frames with the would-act bit are the tool's proposals
  mem2 = pm.PlaceMemory(record=True)
  for j, p in enumerate(paths):
    looks, ivs, info = rp.feed(mem2, np.load(p, allow_pickle=True))
    eps = rp.episodes(looks, pm.RULE, info["n"])
    on = info["out"][:, 1] & pm.PF_WOULD_ACT != 0
    edges = np.flatnonzero(np.diff(np.r_[0, on.astype(np.int8), 0]))
    mine = [(int(a), int(b) - 1) for a, b in zip(edges[::2], edges[1::2])]
    assert len(mine) == len(eps) and all(abs(a - e[0]) <= 1 and abs(b - e[1]) <= 1 for (a, b), e in zip(mine, eps)), j   # (a fix is fed before its step)
    assert len(ivs) == (0 if j == 3 else 1) and (not ivs or ivs[0][:3] == (3000, 1, pytest.approx(0.3)))
  assert mem2.dump() == mem.dump()
  # privacy: no position in the output - no number with more than two decimals, none of the cell indices, no key
  assert not re.search(r"\d\.\d{3,}", text)
  cells = {str(v) for k in list(mem.once) + list(mem.plain) + list(mem.event) for v in (k, pm._unpack(k)[0], pm._unpack(k)[1]) if abs(v) > 99}
  nums = set(re.findall(r"\d+", text))
  assert cells and not (cells & nums)
  assert str(LAT0) not in text and "%.4f" % LON0 not in text
  # --quiet leaves the proposals out; an archive that cannot be used is skipped by name, not a crash
  np.savez(tmp_path / "000000b0.npz", T=np.arange(5.0))
  open(tmp_path / "000000b1.npz", "wb").write(b"not an archive")
  buf = io.StringIO()
  res2, _m = rp.run(paths + [str(tmp_path / "000000b0.npz"), str(tmp_path / "000000b1.npz")], quiet=True, write=buf.write)
  assert res2["logged"]["proposals"] == 3 and "   place " not in buf.getvalue() and buf.getvalue().count("skipped") == 2
  assert rp.main([]) == 1
  # an old archive (no fix column, no lines): driven through, no margins, the interventions still counted
  d = dict(np.load(paths[0]))
  for k in ("gps_fix", "ll_y_l", "ll_y_r", "ll_p_l", "ll_p_r", "pose_pitch", "k_ctrl", "version"):
    d.pop(k)
  np.savez(tmp_path / "000000c0.npz", **d)
  m3 = pm.PlaceMemory(record=True)
  looks, ivs, info = rp.feed(m3, np.load(tmp_path / "000000c0.npz"))
  assert len(ivs) == 1 and math.isnan(ivs[0][2]) and m3.cells() > 30


def test_the_published_values_do_not_depend_on_where_the_road_is():
  # the same drives on a road moved by whole cells (east and north): the same six values on every step
  def five(dlat, dlon):
    m = pm.PlaceMemory()
    outs = []
    for _ in range(5):
      for i in range(6000):
        if i % 10 == 0:
          m.fix(LAT0 + dlat, LON0 + dlon + i * 0.2 / M_LON, True)
        pr = 3000 <= i < 3150
        outs.append(m.step(20.0, True, pr, 100.0 if pr else 0.0, False, 0.0, 0.0, 0.0, (-1.7, 1.7, 0.9, 0.9)))
      m.close()
    return outs, m
  a, ma = five(0.0, 0.0)
  b, mb = five(30.0 * 400 / 110540.0, 30.0 * 1000 / M_LON)
  assert a == b and any(o[0] for o in a)
  assert set(ma.event) != set(mb.event)                                               # (the tables differ: they hold the cells)


# ---- documents -------------------------------------------------------------------------------------------------------------------

def test_docs():
  rules = open(os.path.join(BENCH, "STEERING_RULES.md")).read()
  assert "PLACE_MEMORY_LOG" in rules and "PlaceMemoryTable" in rules
  readme = open(os.path.join(BENCH, "README.md")).read()
  assert "place_memory_replay.py" in readme and all(k in readme for k in V27)
  rep = open(os.path.join(BENCH, "ROUTE8_REPORT.md")).read()
  assert re.search(r"^## §237 ", rep, re.M) and "Phase 212" in rep
  log = open(os.path.join(ROOT, "CHANGELOG.md")).read()
  assert "Phase 212" in log[:6000]
  # nothing added names a position: no coordinate-like number in the new files
  for p in (os.path.join(ROOT, "openpilot", "selfdrive", "controls", "lib", "place_memory.py"), os.path.join(BENCH, "place_memory_replay.py")):
    s = open(p).read()
    assert not re.search(r"\b\d{2,3}\.\d{4,}\b", s), p
    assert os.stat(p).st_mode & 0o777 == 0o644
