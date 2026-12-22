"""Phase 147 (12-16, t203, report §179): the owner's rain rule on the whole front-wiper lever position.

  e4 12-16 owner wiper test (bookmark at 18:50:37 KST made in LOW): 0x35C byte 18 bits 0-1 together are the lever
  position (CCNC_WIPER.FRONT_WIPER_MODE: 0 OFF, 1 AUTO, 2 LOW, 3 HIGH). Bit 0 alone (FRONT_WIPER_ON, the Phase 37a / 145
  input) is 1 in AUTO and HIGH but 0 in LOW, so LOW never turned rain mode on. MIST (the stalk pushed the other way, one
  wipe) is bit 6 alone (0x40) with the position field 0; bit 3 is an unknown latch (whole drives on d9 / da / dc).

  rule   rain mode ON after the lever has been in AUTO, LOW or HIGH for 5 s, OFF 60 s after it left all three (or the
         message went stale); a mist never turns it on. (Its kill RAIN_WIPER_MODE = False, bit 0 only as Phase 145, was
         removed in Phase 170; a CarState without the field still reads bit 0.)
  cs     carstate.wiper_mode (input only, never canValid; same message / staleness as wiper_front_on).
  ext-15 route_extract v15: wiper_mode, wipe_park / wipe_auto / rain_lvl (0x3D7).
  The Phase 145 guards (RAIN_DRY_SHADOW, P138_SHADOW) are unchanged: rain mode from LOW / HIGH is still never above the
  dry path in a hand frame."""
import os
import types

import numpy as np
import pytest

from phase_tests.harness import Sim, make_cp, run_signal
from opendbc.can import CANPacker
from opendbc.car import DT_CTRL, structs, Bus
from opendbc.car.hyundai.carcontroller import CarController
from opendbc.car.hyundai.carstate import CarState
from opendbc.car.hyundai.values import DBC, CarControllerParams as P

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
KPH = 1 / 3.6
ON, OFF = P.RAIN_WIPER_ON_FRAMES, P.RAIN_WIPER_OFF_FRAMES


def src(rel):
  with open(os.path.join(ROOT, rel), encoding="utf-8") as f:
    return f.read()


# ====================================================================== the lever field
def test_dbc_lever_field():
  from opendbc import get_generated_dbcs
  dbc = get_generated_dbcs()["hyundai_canfd_generated"]
  assert "FRONT_WIPER_MODE : 144|2@1+ (1,0) [0|3]" in dbc
  assert "FRONT_WIPER_ON : 144|1@1+" in dbc and "WIPER_STALK_PULSE : 150|1@1+" in dbc   # kept (bit 0: the kill switch; bit 6: decoded only)
  assert 'VAL_ 860 FRONT_WIPER_MODE 0 "Off" 1 "Auto" 2 "Low" 3 "High";' in dbc


def _wiper_run(drains, t_step=10_000_000):
  """drains: per carState step, the raw byte-18 values of the CCNC_WIPER frames in that drain (None = no MDPS either)
  -> list of (wiper_mode, wiper_front_on, wiper_stale) (the mist-pulse field of the Phase 143 latch was removed in Phase 170)"""
  CP = make_cp()
  cs = CarState(CP, structs.CarParamsSP())
  ps = cs.get_can_parsers(CP, structs.CarParamsSP())
  pk = CANPacker(DBC['HYUNDAI_IONIQ_6_N'][Bus.pt])
  bus = ps[Bus.pt].bus
  t, out = 0, []
  for vals in drains:
    msgs = [pk.make_can_msg("MDPS", bus, {})]
    for b in vals:
      d = bytearray(24); d[18] = b
      msgs.append((0x35C, bytes(d), bus))
    t += t_step
    for p in ps.values():
      p.update([(t, msgs)])
    cs.update(ps)
    out.append((cs.wiper_mode, cs.wiper_front_on, cs.wiper_stale))
  return out


def test_carstate_decodes_the_lever_position():
  # OFF, AUTO, LOW, HIGH, MIST, bit-3 latch alone, AUTO + bit 3 (d9 / dc), HIGH + bits 3 and 6 (never seen; masked)
  r = _wiper_run([[0x00], [0x01], [0x02], [0x03], [0x40], [0x08], [0x09], [0x4B]])
  assert [x[0] for x in r] == [0, 1, 2, 3, 0, 0, 1, 3]
  assert [x[1] for x in r] == [False, True, False, True, False, False, True, True]   # bit 0: LOW reads OFF
  assert not any(x[2] for x in r)
  assert all(isinstance(x[0], int) for x in r)


def test_carstate_stale_and_never_seen():
  r = _wiper_run([[]] + [[0x02]] + [[]] * 120)
  assert r[0][2] is True and r[0][0] == 0                  # never seen: stale, field reads 0
  assert r[1][:1] == (2,) and r[1][2] is False
  assert r[50][0] == 2 and r[50][2] is False                # 5 Hz gaps: held, not stale
  assert r[-1][0] == 2 and r[-1][2] is True                 # > 1 s silent: stale (the controller treats it as OFF)


def test_carstate_wiper_not_in_can_valid():
  CP = make_cp()
  cs = CarState(CP, structs.CarParamsSP())
  cp = cs.get_can_parsers(CP, structs.CarParamsSP())[Bus.pt]
  assert cp.message_states[0x35c].ignore_alive and cp.message_states[0x35c].ignore_counter
  assert '"FRONT_WIPER_MODE"' in src("opendbc_repo/opendbc/car/hyundai/carstate.py")


# ====================================================================== the rule (real CarController._update_rain)
def _state():
  return types.SimpleNamespace(wiper_on_frames=0, wiper_off_frames=0, wiper_stale_frames=0, rain_active=False, rain_w=0.0)


def _drive(seq, field=True):
  """seq: iterable of (b18, stale) per 100 Hz frame, as carstate would read it -> rain_active per frame"""
  st, cs, act = _state(), types.SimpleNamespace(), []
  for b18, stale in seq:
    cs.wiper_front_on, cs.wiper_stale, cs.wiper_mist_pulse = bool(b18 & 1), bool(stale), bool(b18 & 0x40)
    if field:
      cs.wiper_mode = b18 & 3
    CarController._update_rain(st, cs)
    act.append(st.rain_active)
  return np.array(act)


def _runs(*runs):
  """(b18, seconds[, stale]) runs -> per-frame sequence"""
  out = []
  for r in runs:
    out += [(r[0], r[2] if len(r) > 2 else False)] * int(round(r[1] * 100))
  return out


def _first_on(a):
  i = np.flatnonzero(a)
  return int(i[0]) if len(i) else None


def test_constants_and_kill():
  assert ON == 500 and OFF == 6000 and P.RAIN_DRY_SHADOW is True
  assert not hasattr(P, "RAIN_WIPER_MODE")                    # its kill (bit 0 only) was removed in Phase 170
  assert not hasattr(P, "RAIN_LATCH")                         # the Phase 143 latch (off since 145) was removed in Phase 170


@pytest.mark.parametrize("pos", [1, 2, 3])
def test_each_position_turns_rain_on_after_5s_off_60s_after(pos):
  seq = _runs((0, 2), (pos, 30), (0, 70))
  a = _drive(seq)
  assert _first_on(a) == 200 + ON - 1
  assert a[200 + 3000 + OFF - 2] and not a[200 + 3000 + OFF - 1]   # off on the 6000th frame out of all three


def test_low_was_missed_by_bit0():
  seq = _runs((0, 2), (2, 30), (0, 2))
  assert _first_on(_drive(seq)) == 200 + ON - 1
  assert not _drive(seq, field=False).any()                  # bit 0 alone (Phase 145) never sees LOW


def test_short_positions_do_not_turn_it_on():
  # e4 18:39:14.90-16.00 / 23.10-24.64 (lever moved through positions, 0.1-0.94 s each) and a 4.9 s LOW
  seq = _runs((0, 1), (1, 0.20), (2, 0.60), (1, 0.30), (0, 7.1), (2, 0.10), (3, 0.94), (2, 0.09), (1, 0.11), (0x40, 0.31),
              (0, 5), (2, 4.93), (0, 3))
  assert not _drive(seq).any()


def test_positions_in_a_row_count_as_one_on_period():
  # e4 17:56:58.48: HIGH 4.11 s -> LOW 4.93 s -> AUTO; bit 0 alone (Phase 145) waits for AUTO + 5 s
  seq = _runs((0, 1), (3, 4.11), (2, 4.93), (1, 10))
  new = _first_on(_drive(seq))
  assert new == 100 + ON - 1                                             # 17:57:03.48
  assert _first_on(_drive(seq, field=False)) == 100 + 411 + 493 + ON - 1   # 17:57:12.52 (bit 0 only)


def test_mist_never_turns_rain_on():
  # e4 18:39:40-58: 10 mists 0x40 (0.14-0.31 s) about 2 s apart, then the 11th; also a long held 0x40 and bit 3
  seq = _runs((0, 1), *[x for _ in range(10) for x in ((0x40, 0.31), (0, 1.7))], (0x08, 0.85), (0, 2.4), (0x40, 0.2),
              (0x40, 30), (0x08, 60), (0x48, 10), (0, 1))
  assert not _drive(seq).any()


def test_mist_does_not_extend_rain_mode():
  seq = _runs((1, 10), (0, 30), (0x40, 0.3), (0, 40))
  a = _drive(seq)
  assert a[1000 + OFF - 2] and not a[1000 + OFF - 1]                 # off 60 s after AUTO, mist or not


def test_stale_counts_as_off():
  seq = _runs((2, 10), (2, 70, True))
  a = _drive(seq)
  assert a[999] and a[1000 + OFF - 2] and not a[1000 + OFF - 1]
  assert not _drive(_runs((2, 30, True))).any()


def test_field_absent_is_bit0():
  """a CarState without wiper_mode (older harnesses / non-CCNC) reads bit 0 exactly as Phase 145 (the Phase 37a
  debounce on bit 0)"""
  from phase_tests.test_phase143 import _old_reference
  rng = np.random.default_rng(7)
  vals = [0, 1, 2, 3, 0x40, 0x08, 0x09]
  seq = []
  for _ in range(60):
    seq += [(int(rng.choice(vals)), bool(rng.random() < 0.05))] * int(rng.integers(50, 900))
  ref = [a for a, _ in _old_reference([(b & 1, s, b & 0x40) for b, s in seq])]
  assert (np.array(ref) == _drive(seq, field=False)).all()


def test_lever_rule_is_the_phase_37a_debounce():
  from phase_tests.test_phase143 import _old_reference
  rng = np.random.default_rng(11)
  seq = []
  for _ in range(80):
    seq += [(int(rng.choice([0, 1, 2, 3, 0x40, 0x09])), bool(rng.random() < 0.05))] * int(rng.integers(50, 1200))
  ref = [a for a, _ in _old_reference([(b & 1, s, b & 0x40) for b, s in seq])]
  assert (np.array(ref) == _drive(seq, field=False)).all()   # no field: bit 0 (Phase 145)
  ref = [a for a, _ in _old_reference([((b & 3) != 0, s, b & 0x40) for b, s in seq])]
  assert (np.array(ref) == _drive(seq)).all()     # the new rule is the same debounce on the lever field


# ====================================================================== full controller
def test_controller_low_turns_rain_on(monkeypatch):
  monkeypatch.setattr(P, "RAIN_POSTFILTER", False)   # Phase 151 (later): no dry clone with the rain post-filter
  s = Sim()
  run_signal(s, ON + 100, v=60 * KPH, wiper=False, wiper_mode=2)
  assert s.cc.rain_active and s.cc.rain_w > 0.0
  assert getattr(s.cc, 'dry_shadow', None) is not None          # the Phase 145 dry clone runs as for AUTO
  run_signal(s, OFF + 100, v=60 * KPH, wiper=False, wiper_mode=0)
  assert not s.cc.rain_active


def test_controller_mist_only_never_rain():
  s = Sim()
  for k in range(4000):
    s.step(v=60 * KPH, wiper=False, wiper_mode=0, cmd=1.0, lat_active=True, cruise_enabled=True, lane_prob_min=1.0)
  assert not s.cc.rain_active and s.cc.rain_w == 0.0 and getattr(s.cc, 'dry_shadow', None) is None


@pytest.mark.parametrize("seed,pos", [(31, 2), (33, 3)])
def test_low_high_rain_never_above_dry_in_hand_frames(seed, pos):
  from phase_tests.test_phase145 import fuzz, _check_not_above, _hand
  from opendbc.car.hyundai import carcontroller as ccmod
  sc = fuzz(seed, n=5000)

  def run(mode):
    s, out = Sim(), []
    for k in range(len(sc['lat'])):
      s.step(v=sc['v'] * KPH, tq=float(sc['tq'][k]), wheel=float(sc['wheel'][k]), cmd=float(sc['cmd'][k]),
             lat_active=bool(sc['lat'][k]), cruise_enabled=True, lane_prob_min=1.0, wiper=bool(mode & 1), wiper_mode=mode)
      c = s.cc
      act = bool(c.steer_debug_flags & ccmod.SF_WIRE_ACTIVE)
      out.append((c.aci_gain_wire if act else 0.0, abs(c.wire_sent_last - sc['wheel'][k]), bool(c.rain_active)))
    return np.array(out, dtype=float)
  wet, dry = run(pos), run(0)
  assert wet[:, 2].any() and not dry[:, 2].any()
  _check_not_above(wet, [dry], _hand(sc))


# ====================================================================== ext-15: route_extract v15
def test_ext_15_lever_and_3d7_fields():
  from phase_tests.test_phase75_extract import rx, ev, can_frames, T0
  assert rx.VERSION >= 15   # v16 (Phase 148) adds the button frames / log-cleanup reads
  ex = rx.Extractor(); msgs = []
  for i in range(300):
    t = T0 + i * 0.01
    e, _ = ev(t, "carState"); msgs.append(e)
    if i % 20 == 5:
      d = bytearray(24); d[2] = i // 20
      d[18] = 0x00 if i < 100 else (0x40 if i < 120 else (0x02 if i < 200 else 0x0B))
      w = bytearray(24); w[3] = 0 if i < 200 else 17; w[4] = 0x14 if i < 150 else 0x10; w[5] = 0x12 if i == 225 else 0x10
      e, cn = ev(t + 0.001, "can", 3)
      can_frames(cn, [(0x35C, bytes(d), 1), (0x3D7, bytes(w), 1), (0x3D7, bytes(24), 0)]); msgs.append(e)
  for m in msgs:
    ex.feed(m.as_reader())
  d = ex.result()
  for k in ("wiper_mode", "wipe_park", "wipe_auto", "rain_lvl"):
    assert d[k].dtype.kind == "i" and d[k][:5].tolist() == [-1] * 5, k
  wm = d["wiper_mode"]
  assert wm[50] == 0 and wm[110] == 0 and wm[150] == 2 and d["wiper"][150] == 0 and wm[250] == 3 and d["wiper_b18"][250] == 0x0B
  assert d["wipe_park"][50] == 1 and d["wipe_park"][170] == 0
  assert d["wipe_auto"][230] == 1 and d["wipe_auto"][250] == 0 and d["wipe_auto"][100] == 0
  assert d["rain_lvl"][150] == 0 and d["rain_lvl"][250] == 17


def test_ext_15_old_log_defaults():
  from phase_tests.test_phase75_extract import rx, ev, T0
  ex = rx.Extractor()
  for i in range(50):
    e, _ = ev(T0 + i * 0.01, "carState"); ex.feed(e.as_reader())
  d = ex.result()
  for k in ("wiper_mode", "wipe_park", "wipe_auto", "rain_lvl"):
    assert set(d[k].tolist()) == {-1}, k


# ====================================================================== docs
def test_docs():
  v = src("opendbc_repo/opendbc/car/hyundai/values.py")
  assert "RAIN_WIPER_MODE = False, bit 0 only as Phase 145, was removed in Phase 170" in v and "0 OFF, 1 AUTO, 2 LOW, 3 HIGH" in v
  c = src("CHANGELOG.md")
  assert c.index("* Phase 147 (12-16, t203, 보고서 §179)") < c.index("* Phase 145 (")
  rules = src("tools/i6nv3_bench/STEERING_RULES.md")
  sec6 = rules[rules.index("## 6."):rules.index("## 7.")]
  assert "LOW" in sec6 and "HIGH" in sec6 and "미스트" in sec6 and "FRONT_WIPER_MODE" in sec6
  assert "시험하지 않음(소유자 결정 12-12)" not in sec6
  sec9 = rules[rules.index("## 9."):rules.index("## 10.")]
  assert "`RAIN_WIPER_MODE = False`" not in sec9 and "`RAIN_WIPER_ON_FRAMES = 10**9`" in sec9   # (kill row removed, Phase 170)
  # the entry runs to the next "* Phase " line (a Phase 146 entry merged from t202 may sit between 147 and 145)
  _i147 = c.index("* Phase 147 (")
  entry = c[_i147:c.index("\n* Phase ", _i147 + 1)]
  for doc in (entry, rules):
    assert "LLM" not in doc and " AI " not in doc
