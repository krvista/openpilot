"""Phase 332: the lane-centre place moves up to 0.10 m away from a vehicle in the next lane that is being passed."""
import binascii
import math
import os
import re
import sys
import types

import pytest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
for p in (ROOT, os.path.join(ROOT, "opendbc_repo"), os.path.join(ROOT, "tools", "i6nv3_bench")):
  sys.path.insert(0, p)

from opendbc.car.hyundai import front_objects as fo  # noqa: E402
from openpilot.selfdrive.controls.lib import side_room as sr  # noqa: E402

DT = 0.01
V = 80.0 / 3.6
SEEN = sr.LIST_OK | sr.VEH_LEFT | sr.BEGIN


def src(path):
  with open(os.path.join(ROOT, path)) as f:
    return f.read()


def car(dist, edge, side=-1, v_rel=-5.0, width=1.8, typ=2):
  """a vehicle whose near side is edge beside our centre line; side -1 left, +1 right (the list: + = left)"""
  return typ, dist, -side * (edge + width / 2), v_rel, width


def drive(objects_at, t_end=12.0, room=None, v=V, k=0.0, width=3.4, centre=0.0, bs=None, usable=None):
  """[shift] every control step; objects_at(t) = the list (None = no list)"""
  s, out = room or sr.SideRoom(), []
  for i in range(int(t_end / DT)):
    t = i * DT
    fl, a, b, c, d = sr.summary(objects_at(t), v)
    l, r = bs(t) if bs else (False, False)
    out.append(s.step(DT, fl, (a, b), (c, d), l, r, v, k(t) if callable(k) else k, lambda x: (centre, width),
                      usable(t) if usable else True))
  return out


def passing(side=-1, gap=1.0, v_rel=-5.0, t0=6.0, stay=1.0, **kw):
  """a vehicle we reach at t0 and leave stay later"""
  return lambda t: [car(max((t0 - t) * -v_rel, 0.0), 0.94 + gap, side, v_rel, **kw)] if t < t0 + stay and (t0 - t) * -v_rel < 60 else []


# ------------------------------------------------------------------------------------------------------ the object list
def frame(addr, typ=2, dist=12.0, lat=-3.2, v_rel=-4.0, width=1.8, status=0x23):
  w = status << 24 | typ << 52 | round(dist / 0.05) << 64 | round((lat + 102.4) / 0.05) << 78 | round((v_rel + 100) / 0.05) << 91
  d = bytearray((w | round(width / 0.05) << 161).to_bytes(32, "little"))
  c = binascii.crc_hqx(bytes(d[2:]) + bytes((addr & 0xFF, addr >> 8)), 0) ^ 0x9F5B
  d[0], d[1] = c & 0xFF, c >> 8
  return bytes(d)


def test_decode_matches_the_extractor():
  from route_extract import FRONT_OBJ, parse_front_obj
  for lat in (-4.2, -1.95, 0.0, 3.3):
    for dist in (0.0, 7.35, 120.0):
      f = frame(0x23A, dist=dist, lat=lat, typ=1, width=2.5)
      row = dict(zip(FRONT_OBJ, parse_front_obj(0x23A, f), strict=True))
      assert fo.decode(0x23A, f) == pytest.approx([row[n] for n in ("type", "dist", "lat", "v_rel", "width")])
  assert fo.decode(0x23A, frame(0x23A, status=0)) is None
  bad = bytearray(frame(0x23A)); bad[9] ^= 1
  assert fo.decode(0x23A, bytes(bad)) is False and fo.decode(0x23A, b"\0" * 8) is False and fo.decode(0x23B, frame(0x23A)) is False


def test_reader_stale_slots_and_never_part_of_can_valid():
  r = fo.FrontObjects("x", 2)
  assert r.objects() is None
  ms = 1_000_000
  r.update([(1000 * ms, [(0x235, frame(0x235), 2), (0x236, frame(0x236), 0), (0x300, b"", 2)])])
  assert len(r.objects()) == 1                                   # the other bus is not read
  r.update([(1100 * ms, [(0x236, frame(0x236, status=0), 2)])])
  assert len(r.objects()) == 1
  r.update([(1200 * ms, [(0x236, frame(0x236, status=0), 2)])])
  assert r.objects() == []                                       # the slot is 0.2 s old
  r.update([(1600 * ms, [])])
  assert r.objects() is None                                     # no list for 0.3 s
  assert r.can_valid is True and r.bus_timeout is False


def test_parser_only_on_this_car_and_switch():
  from opendbc.car import Bus
  from opendbc.car.hyundai.carstate import CarState
  from opendbc.car.hyundai.values import CAR, CarControllerParams, HyundaiFlags
  cp = types.SimpleNamespace(carFingerprint=CAR.HYUNDAI_IONIQ_6, safetyConfigs=[0], flags=int(
    HyundaiFlags.CANFD | HyundaiFlags.CCNC | HyundaiFlags.CANFD_LKA_STEER_MSG_ALT | HyundaiFlags.CANFD_LKA_STEER_MSG | HyundaiFlags.CANFD_ALT_BUTTONS))
  get = lambda: CarState.get_can_parsers_canfd(types.SimpleNamespace(), cp)   # noqa: E731
  p = get()
  assert isinstance(p[Bus.adas], fo.FrontObjects) and p[Bus.adas].bus == p[Bus.cam].bus
  CarControllerParams.FRONT_OBJ_PARSE = False
  try:
    assert Bus.adas not in get()
  finally:
    CarControllerParams.FRONT_OBJ_PARSE = True
  cp.flags &= ~int(HyundaiFlags.CANFD_LKA_STEER_MSG_ALT)
  assert Bus.adas not in get()


# ---------------------------------------------------------------------------------------------------------- the summary
def test_summary_picks_the_vehicle_and_the_blocks():
  f = sr.summary(None, V)
  assert f == (0, 0.0, 0.0, 0.0, 0.0)
  assert sr.summary([], V)[0] == sr.LIST_OK
  fl, dist, edge, *_ = sr.summary([car(20.0, 2.0), car(0.0, 2.3)], V)
  assert fl & sr.VEH_LEFT and not fl & sr.VEH_RIGHT and (dist, edge) == pytest.approx((0.0, 2.3))
  assert sr.summary([car(20.0, 2.0, +1, typ=1)], V)[0] & sr.TRUCK_RIGHT
  for o in (car(20.0, 2.0, v_rel=0.0), car(45.0, 2.0, v_rel=-5.0), car(5.0, 2.0, v_rel=-V), car(20.0, 2.0, v_rel=-2 * V),
            car(20.0, 2.0, typ=5), car(20.0, 0.2), car(20.0, 5.0)):
    assert not sr.summary([o], V)[0] & (sr.VEH_LEFT | sr.VEH_RIGHT), o       # steady ahead, far, standing, oncoming, on foot, other lanes
  assert sr.summary([car(70.0, 2.0, v_rel=-2 * V)], V)[0] & sr.BLOCK_LEFT     # oncoming within 5 s
  assert sr.summary([car(20.0, 1.5, +1, v_rel=-V, typ=5)], V)[0] & sr.BLOCK_RIGHT


def test_begins_later_than_it_ends_and_only_for_a_slower_vehicle():
  for o, veh, begin in ((car(20.0, 2.0), 1, 1), (car(30.0, 2.0), 1, 0), (car(5.0, 2.0, v_rel=0.0), 1, 0), (car(5.0, 2.0, v_rel=3.0), 1, 0),
                        (car(8.0, 2.0, v_rel=-0.6), 1, 0), (car(11.0, 2.0, v_rel=-0.6), 0, 0)):
    f = sr.summary([o], V)[0]
    assert (bool(f & sr.VEH_LEFT), bool(f & sr.BEGIN)) == (bool(veh), bool(begin)), o


# ------------------------------------------------------------------------------------------------------------ the shift
@pytest.mark.parametrize("side", [-1, 1])
def test_away_before_beside_and_back(side):
  s = [-side * x for x in drive(passing(side), 14.0)]
  assert min(s) == 0.0 and max(s) == pytest.approx(0.10)
  assert s[90] == 0.0 and s[350] == pytest.approx(0.10) and s[690] == pytest.approx(0.10)   # from 5 s before, full 2.5 s before
  assert s[-1] == 0.0 and max(abs(b - a) for a, b in zip(s, s[1:], strict=False)) <= sr.SIDE_ROOM_RATE * DT * 1.3


def test_size_by_gap_and_type():
  top = lambda **k: max(drive(passing(**k)))  # noqa: E731
  assert top(gap=1.4) == pytest.approx(0.05) and top(gap=1.7) == 0.0
  assert top(gap=1.4, typ=1) == pytest.approx(0.10) and top(gap=1.7, typ=1) == pytest.approx(0.05)
  assert max(drive(passing(), width=2.9)) == pytest.approx(0.10) and max(drive(passing(), width=2.78)) == pytest.approx(0.05)
  assert max(drive(passing(), width=2.6)) == 0.0                 # 0.40 m to the other line is kept
  # the gap is the one from the lane centre: a car off its centre sees the same size
  assert max(drive(passing(gap=1.4 - 0.2), centre=0.2)) == pytest.approx(0.05)


def test_none_in_bends_slow_or_without_room_on_the_other_side():
  assert max(map(abs, drive(passing(), k=1.1e-3))) == 0.0 and max(drive(passing(), k=7.5e-4)) == pytest.approx(0.05)
  assert max(map(abs, drive(passing(), v=49 / 3.6))) == 0.0
  both = lambda t: passing(-1)(t) + passing(1)(t)   # noqa: E731
  assert max(map(abs, drive(both))) == 0.0
  assert max(map(abs, drive(passing(), bs=lambda t: (False, True)))) == 0.0
  assert max(map(abs, drive(lambda t: None))) == 0.0


def test_ends_at_once_for_the_other_side_a_hand_or_a_blinker():
  for kw in (dict(bs=lambda t: (False, t > 5.0)), dict(usable=lambda t: t < 5.0)):
    s = drive(passing(), **kw)
    assert s[499] == pytest.approx(0.10) and s[int(6.1 / DT)] == 0.0 and max(s[620:]) == 0.0
  s = drive(lambda t: passing()(t) if t < 5.0 else None)         # the list goes missing
  assert s[int(6.1 / DT)] == 0.0


def test_stays_while_the_vehicle_is_in_the_blind_spot_and_does_not_flip():
  s = drive(passing(), bs=lambda t: (7.0 < t < 9.0, False), t_end=12.0)
  assert s[895] == pytest.approx(0.10) and s[-1] == 0.0
  seq = lambda t: passing(-1)(t) + passing(1, t0=14.0)(t)        # noqa: E731 - one on the left, the next on the right
  s = drive(seq, 20.0)
  assert max(s) == pytest.approx(0.10) and min(s) == pytest.approx(-0.10)
  i = next(i for i, x in enumerate(s) if x < 0)
  assert 0.0 in s[:i] and max(s[i:]) <= 0.0


def test_beside_for_long_ends_it_once():
  for v_rel, want in ((0.0, 0.0), (3.0, 0.0)):                   # the same speed, or overtaking us: not passing
    assert max(drive(lambda t, r=v_rel: [car(3.0, 1.9, v_rel=r)], 30.0)) == want
  s = drive(lambda t: [car(3.0, 1.9, v_rel=-1.0 if t < 2 else 0.0)], 60.0)
  assert max(s) == pytest.approx(0.10) and s[2200:] == [0.0] * len(s[2200:])
  r = sr.SideRoom()                                              # the follower's lamp after the pass
  s = drive(passing(), 60.0, r, bs=lambda t: (t > 6.5, False))
  assert max(s[2400:]) == 0.0 and r.since > 30.0
  s = drive(lambda t: [car(3.0, 1.9, v_rel=-1.0)] if t < 25 or t > 27 else [], 40.0)
  assert s[2400] == 0.0 and max(s[2800:]) == pytest.approx(0.10)   # the next one is a new pass


def test_no_weaving_at_the_limits():
  for d0, a, per, vr in ((6.0, 0.5, 6.0, -0.55), (9.0, 1.0, 8.0, -1.0)):
    s = drive(lambda t, d0=d0, a=a, per=per, vr=vr: [car(d0 + a * math.sin(2 * math.pi * t / per), 1.9,
                                                         v_rel=vr + 0.9 * math.cos(2 * math.pi * t / per))], 60.0)
    d = [y - x for x, y in zip(s, s[1:], strict=False) if abs(y - x) > 1e-12]
    assert sum(x * y < 0 for x, y in zip(d, d[1:], strict=False)) <= 1


def test_the_next_vehicle_has_its_own_size_and_one_bad_reading_does_nothing():
  s = drive(lambda t: [car(3.0, 1.9 if t < 4 else 2.9, v_rel=-1.0)], 12.0)
  assert s[399] == pytest.approx(0.10) and s[950] == 0.0
  assert max(drive(lambda t: [car(3.0, 1.9 if 200 <= round(t / DT) < 204 else 2.9, v_rel=-1.0)], 6.0)) <= 0.003


@pytest.mark.parametrize("bad", [math.nan, math.inf])
def test_not_a_number(bad):
  assert sr.summary([car(5.0, 2.0)], bad) == (0, 0.0, 0.0, 0.0, 0.0)
  r = sr.SideRoom()
  for a in (dict(v=bad), dict(k=bad), dict(centre=bad), dict(width=bad)):
    for x in drive(passing(), 8.0, r, **{"v": V, **a}) if "v" not in a else ():
      assert math.isfinite(x) and abs(x) <= 0.10
  for v in (bad,):
    x = r.step(DT, SEEN, (0.0, 1.9), (0.0, 0.0), False, False, v, 0.0, lambda x: (0.0, 3.4), True)
    assert math.isfinite(x) and abs(x) <= 0.10
  x = r.step(DT, SEEN, (bad, bad), (0.0, 0.0), False, False, V, 0.0, lambda x: None, True)
  assert math.isfinite(x)


# ------------------------------------------------------------------------------------------------------------- controlsd
def controls():
  import replay_cc as rc
  e = rc.load_e184()
  s, cd, log = e.mk_controls(real_vm=True)
  s.sm.alive = {"carStateSP": True}; s.sm.seen = dict(s.sm.alive)
  s.sm["carStateSP"] = types.SimpleNamespace(sideVehFlags=0, sideVehLeftCm=0, sideVehLeftEdgeCm=0, sideVehRightCm=0, sideVehRightEdgeCm=0)
  return s, cd


def lane_frame(plan_y=0.0):
  pv = (0.0, 0.0, plan_y, 3.4, 3.4)
  return types.SimpleNamespace(k_ahead=0.0, lane_min_p=1.0, lane_preview=lambda d: pv, width_consistent=lambda d: True, lane_fit=lambda d: None,
                               lane_change_state=0, bsm_lane=None)


def loop(s, cd, n, plan_y=0.0):
  cs = types.SimpleNamespace(vEgo=V, leftBlindspot=False, rightBlindspot=False, steeringPressed=False, steeringTorque=0.0, canValid=True,
                             leftBlinker=False, rightBlinker=False)
  s.curvature = 0.0; s._hand_quiet = s._hand_quiet_tq = 1000
  mf, k = lane_frame(plan_y), 0.0
  for _ in range(n):
    if cd.SIDE_ROOM:
      s._side_room_step(mf, cs, True)
    k = s._lane_center(mf, cs, 0.0, True)
  return k


def test_term_steers_away_and_learns_nothing_meanwhile():
  s, cd = controls()
  k0 = loop(s, cd, 310); i0, u0 = s._lc_i, s._lc_usual
  sp = s.sm["carStateSP"]
  sp.sideVehFlags, sp.sideVehLeftEdgeCm = SEEN, 190
  k1 = loop(s, cd, 400)
  assert s._side_room.s == pytest.approx(0.10) and k1 - k0 > 1e-5      # curvature + = right, away from the left
  assert s._lc_i == i0 and s._lc_usual == u0
  # the plan is there already: the proportional part has nothing left to add
  s2, _ = controls(); s2.sm["carStateSP"] = sp
  sp.sideVehFlags = sr.LIST_OK; loop(s2, cd, 310, 0.10 + cd.LANE_CENTER_BIAS_M); sp.sideVehFlags = SEEN
  loop(s2, cd, 400, 0.10 + cd.LANE_CENTER_BIAS_M)
  assert abs(s2._lc_p) < 1e-7 < abs(s._lc_p)   # (the low-pass is still settling)
  sp.sideVehFlags = sr.LIST_OK
  loop(s, cd, 350); assert s._side_room.s == 0.0 and s._side_room.since < 3.0 and s._lc_i == i0
  loop(s, cd, 400); assert s._side_room.since > 3.0 and s._lc_i != i0


def test_hand_and_rain_end_it():
  s, cd = controls(); loop(s, cd, 310)
  s.sm["carStateSP"].sideVehFlags, s.sm["carStateSP"].sideVehLeftEdgeCm = SEEN, 190
  loop(s, cd, 300); assert s._side_room.s > 0.09
  cs = types.SimpleNamespace(vEgo=V, leftBlindspot=False, rightBlindspot=False)
  s._hand_quiet = s._hand_quiet_tq = 0
  for _ in range(101):
    s._side_room_step(lane_frame(), cs, True)
  assert s._side_room.s == 0.0
  s._hand_quiet = s._hand_quiet_tq = 1000; s._rain_w_lane = 1.0
  for _ in range(200):
    s._side_room_step(lane_frame(), cs, True)
  assert s._side_room.s == 0.0


def test_switch_off_is_the_build_before():
  s, cd = controls()
  s.sm["carStateSP"].sideVehFlags, s.sm["carStateSP"].sideVehLeftEdgeCm = SEEN, 190
  a = loop(*controls(), 400)
  cd.SIDE_ROOM = False
  try:
    b = loop(s, cd, 400)
  finally:
    cd.SIDE_ROOM = True
  assert a == b and getattr(s, "_side_room", None) is None


def test_wiring():
  c, ctl, ext = src("openpilot/selfdrive/car/card.py"), src("openpilot/selfdrive/controls/controlsd.py"), src("openpilot/sunnypilot/selfdrive/controls/controlsd_ext.py")
  assert re.search(r"try:\n      self\._side_vehicles\(CS, CS_SP\)\n    except Exception:.*\n.*_log_fault.*\n      CS_SP\.sideVehFlags = 0", c)
  assert ctl.count("self._side_room_step(mf, CS, lc_ok)") == 1
  assert ctl.index("self._side_room_step(mf, CS, lc_ok)") < ctl.index("lc_add = self._lane_center(mf, CS, k_act, lc_ok)")
  assert "self._side_room = None" in ctl and "CC_SP.sideShiftCm" in ext
  assert "hod" not in src("openpilot/selfdrive/controls/lib/side_room.py").lower()


def test_message_fields():
  from openpilot.cereal import custom
  m = custom.CarStateSP.new_message(); m.sideVehFlags = 127; m.sideVehLeftCm, m.sideVehRightEdgeCm = 5000, 480
  assert m.sideVehFlags == 127 and m.sideVehRightEdgeCm == 480
  x = custom.CarControlSP.new_message(); x.sideShiftCm = -10
  assert x.sideShiftCm == -10


def test_the_log_value_reaches_the_car_side_structure():
  from opendbc.car import structs
  from openpilot.cereal import custom
  from openpilot.selfdrive.car.helpers import convert_carControlSP
  x = custom.CarControlSP.new_message(); x.sideShiftCm = -10
  assert structs.CarControlSP(sideShiftCm=-10).sideShiftCm == -10 and convert_carControlSP(x.as_reader()).sideShiftCm == -10


def test_missing_or_stale_message_means_no_vehicle():
  from openpilot.sunnypilot.selfdrive.controls.controlsd_ext import ControlsExt
  s, cd = controls()
  sp = s.sm["carStateSP"]; sp.sideVehFlags, sp.sideVehLeftEdgeCm = SEEN, 190
  assert ControlsExt.get_side_vehicles(s.sm) == (SEEN, (0.0, pytest.approx(1.9)), (0.0, 0.0))
  loop(s, cd, 310); assert s._side_room.s > 0.0
  s.sm.alive["carStateSP"] = False
  assert ControlsExt.get_side_vehicles(s.sm)[0] == 0
  loop(s, cd, 110); assert s._side_room.s == 0.0


@pytest.mark.parametrize("before", [0, 200, 1000])
def test_an_avoiding_plan_is_let_go_as_without_it(before):
  res = []
  s, cd = controls()
  for on in (False, True):
    cd.SIDE_ROOM = on
    try:
      s, _ = controls()
      loop(s, cd, before)
      s.sm["carStateSP"].sideVehFlags, s.sm["carStateSP"].sideVehLeftEdgeCm = SEEN, 190
      loop(s, cd, 1000); loop(s, cd, 200, 0.55)
      res.append(s._lc_wa)
    finally:
      cd.SIDE_ROOM = True
  assert res[0] < 0.05 and res[1] < 0.05


def test_a_new_lane_learns_its_spot_at_once():
  s, cd = controls(); loop(s, cd, 400)
  s.sm["carStateSP"].sideVehFlags, s.sm["carStateSP"].sideVehLeftEdgeCm = SEEN, 190
  loop(s, cd, 300); assert s._side_room.s > 0.09
  s._lc_usual = None; loop(s, cd, 2)
  assert s._lc_usual is not None


def test_documents():
  assert "Phase 332" in src("CHANGELOG.md")[:2500] and "Phase 212" in src("CHANGELOG.md")[:6000]
  r = src("tools/i6nv3_bench/STEERING_RULES.md")
  assert "지금 빌드(Phase 332)" in r and "`SIDE_ROOM = False`" in r and "`FRONT_OBJ_PARSE = False`" in r
  assert "§269 Phase 332" in src("tools/i6nv3_bench/ROUTE8_REPORT.md")
