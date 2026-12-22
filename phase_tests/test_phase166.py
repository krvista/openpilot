"""Phase 166: replay fidelity - feed what the car gets, hash what the car reports (tools only, no product code).

The fast replays never handed the car controller CarControlSP.pressFadeDeg / cornerAhead / cornerAheadAddDeg or a
learned CarState.mdps_zero_fast, and they compared messages only (a disabled reverse latch changed no message CRC).
  - e184 Car.step / harness.Sim.step take the fields as keyword arguments; None (the default) leaves the field as it
    is, so every existing digest is unchanged
  - route_extract v18 columns cc_fade / cc_corner / cc_corner_add / cc_slip, ccsp_sidecar.py for an older npz
  - tools/i6nv3_bench/replay_cc.py: per-frame message CRC + state hash, several configurations, the feed, the
    strict-frame ledger; replay_chain.py carries controlsd's four fields into the car step"""
import hashlib
import importlib.util
import inspect
import math
import os
import random
import sys
import types

import numpy as np
import pytest

from phase_tests.harness import Sim
from opendbc.car.hyundai.values import CarControllerParams as P

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
BENCH = os.path.join(ROOT, "tools", "i6nv3_bench")
FIELDS = ("press_fade_deg", "corner_ahead", "corner_ahead_add_deg", "slip_hold_side", "mdps_zero_fast")
SP_NAMES = ("pressFadeDeg", "cornerAhead", "cornerAheadAddDeg", "slipHoldSide")
NEUTRAL = dict(press_fade_deg=0.0, corner_ahead=0.0, corner_ahead_add_deg=0.0, slip_hold_side=0, mdps_zero_fast=(0.0, 0.0, 0))


def _load(name, *rel):
  if BENCH not in sys.path:
    sys.path.insert(0, BENCH)   # replay_chain / ccsp_sidecar import their neighbours by name
  spec = importlib.util.spec_from_file_location(name, os.path.join(BENCH, *rel))
  m = importlib.util.module_from_spec(spec)
  spec.loader.exec_module(m)
  return m


e184 = _load("e184_p166", "probes", "qa", "e184_solo_identity.py")
rc = _load("replay_cc", "replay_cc.py")


def _inputs(i):
  """a weave at 90 km/h with a lagging wheel, a resting hand, one press (3-4 s) and a lateral-off gap (6-6.5 s)"""
  t = i * 0.01
  cmd = 3.0 * math.sin(t / 0.9)
  press = 300 <= i < 400
  return dict(v=25.0, cmd=cmd, wheel=0.5 * cmd, tq=(420.0 if press else 25.0 * math.sin(2.3 * t)), pressed=press,
              lat_active=not (i < 50 or 600 <= i < 650), lane_prob_min=0.9, mads=True, cruise_enabled=True)


def _e184_digest(n=900, extra=None):
  car = e184.Car()
  h = hashlib.sha256()
  for i in range(n):
    car.step(**_inputs(i), **(extra or {}))
    car.fill(h)   # every message sent, the telemetry words and every plain state attribute
  return h.hexdigest(), car


def _sim_digest(n=900, extra=None):
  s = Sim()
  h = hashlib.sha256()
  for i in range(n):
    kw = _inputs(i); kw.pop("mads")
    s.step(**kw, **(extra or {}))
    h.update(repr(s.last_msgs).encode())
    e184.ser_vars(h, s.cc, ())
  return h.hexdigest(), s


# ------------------------------------------------------------------ harness keywords
def test_keywords_default_to_none_in_both_harnesses():
  for fn, names in ((Sim.step, FIELDS), (e184.Car.step, FIELDS + ("hod_state",))):
    par = inspect.signature(fn).parameters
    assert all(par[k].default is None for k in names)


def test_default_arguments_leave_the_e184_digest_unchanged():
  d0, car = _e184_digest()
  # defaults do not touch the namespace the car controller reads: it is the one from before the keywords
  assert not any(hasattr(car.cc._cc_sp, k) for k in SP_NAMES)
  assert car.cc.steer_debug_flags and any(rc.lkas_alt(car.msgs))   # the scenario steers
  # and the neutral values are the absent fields, bit for bit (messages and every plain state attribute)
  d1, car1 = _e184_digest(extra=dict(NEUTRAL, hod_state=-1))
  assert d1 == d0
  assert all(hasattr(car1.cc._cc_sp, k) for k in SP_NAMES)
  # ... while the digest does see a fed field
  assert _e184_digest(extra=dict(press_fade_deg=0.5))[0] != d0


def test_default_arguments_leave_the_sim_digest_unchanged_and_a_field_a_test_set_alone():
  d0, s = _sim_digest()
  assert not any(hasattr(s.cc._cc_sp, k) for k in SP_NAMES)
  assert _sim_digest(extra=NEUTRAL)[0] == d0
  s = Sim()
  s.cc._cc_sp.pressFadeDeg = 0.7        # the way the older tests feed it
  s.step(v=25.0, cmd=1.0)
  assert s.cc._cc_sp.pressFadeDeg == 0.7
  s.step(v=25.0, cmd=1.0, press_fade_deg=-0.2, corner_ahead=0.5, corner_ahead_add_deg=0.3, slip_hold_side=-1)
  sp = s.cc._cc_sp
  assert (sp.pressFadeDeg, sp.cornerAhead, sp.cornerAheadAddDeg, sp.slipHoldSide) == (-0.2, 0.5, 0.3, -1)


def _wire_run(fade_sign, n=900):
  """(active, bus angle, gain, wheel) per frame; pressFadeDeg = fade_sign x 0.6 x (request - wheel)"""
  car = e184.Car()
  out = []
  for i in range(n):
    kw = _inputs(i)
    car.step(**kw, press_fade_deg=(fade_sign * 0.6 * (kw["cmd"] - kw["wheel"]) if fade_sign else None))
    out.append((*rc.lkas_alt(car.msgs), kw["wheel"]))
  return out


def test_a_press_fade_moves_the_wire_toward_the_wheel_and_never_away():
  plain, toward, away = _wire_run(0), _wire_run(+1), _wire_run(-1)
  closer = 0
  for (a0, w0, g0, wh), (a1, w1, g1, _), (a2, w2, g2, _) in zip(plain, toward, away, strict=True):
    assert a0 == a1 == a2
    if not a0:
      continue
    assert abs(w1 - wh) <= abs(w0 - wh) + 1e-6 and (w1 - wh) * (w0 - wh) >= -1e-9   # toward the wheel, never past it
    assert g1 <= g0 + 1e-9 and g1 * abs(w1 - wh) <= g0 * abs(w0 - wh) + 1e-6       # never more authority
    assert abs(w2 - wh) <= abs(w0 - wh) + 1e-6 and g2 <= g0 + 1e-9                 # a fade pointing away moves nothing out
    closer += abs(w1 - wh) < abs(w0 - wh) - 0.05
  assert closer > 200


# ------------------------------------------------------------------ state hash
def test_state_hash_fields_and_float_bytes(monkeypatch):
  assert rc.STATE_FIELDS[:7] == ("steer_debug_flags", "guard_flags", "hand_flags", "gw_flags", "lat_passive_reason",
                                 "lat_passive_indicated", "tx_angle_last")
  car = e184.Car()
  car.step(v=25.0, cmd=1.0)
  cc = car.cc
  h = rc.state_hash(cc)
  assert len(rc.state_out(cc)) == len(rc.STATE_FIELDS) and rc.state_hash(cc) == h
  # every field moves the hash: all that card.py copies off the controller (the two it reads through a method are
  # moved by the state behind them)
  change = dict(steer_debug_flags=cc.steer_debug_flags ^ 1, hand_flags=cc.hand_flags ^ 1, gw_flags=cc.gw_flags ^ 1,
                lat_passive_reason=cc.lat_passive_reason + 1, lat_passive_indicated=not cc.lat_passive_indicated,
                tx_angle_last=cc.tx_angle_last + 0.1, rain_w=0.25, rain_active=not cc.rain_active,
                p138_bound=not cc.p138_bound,          # guard_flags (a property: GF_BOUND)
                mzc_active=not cc.mzc_active)          # mdps_zero_flags (a property: MZF_ACTIVE)
  assert (set(change) - {"p138_bound", "mzc_active"}) | {"guard_flags", "mdps_zero_flags", "mdps_zero_bus_deg",
                                                           "mdps_zero_comp_on"} == set(rc.STATE_FIELDS)
  for name, val in change.items():
    old = getattr(cc, name)
    setattr(cc, name, val)
    assert rc.state_hash(cc) != h, name
    setattr(cc, name, old)
  assert rc.state_hash(cc) == h
  monkeypatch.setattr(P, "MDPS_ZERO_COMP", True)
  h_on = rc.state_hash(cc)
  cc.mzc_bus_c += 3                           # mdps_zero_bus_deg()
  assert rc.state_hash(cc) != h_on
  cc.mzc_bus_c = 0
  h_on = rc.state_hash(cc)
  monkeypatch.setattr(P, "MDPS_ZERO_COMP", False)
  assert rc.state_hash(cc) != h_on            # mdps_zero_comp_on() alone (the bus shift is 0 either way)
  monkeypatch.undo()
  cc.tx_angle_last = 0.0; h0 = rc.state_hash(cc)
  cc.tx_angle_last = -0.0
  assert rc.state_hash(cc) != h0   # floats by their bytes


def test_strict_ledger_counts_a_side_that_steers_where_the_reference_is_passive(tmp_path):
  """Never more authority while the driver presses: a passive LKAS_ALT is gain 0 and force 0, so a configuration (or a
  tree) that is active on a strict frame where the reference is not must count as more, not drop out of the ledger."""
  c = rc.new_ledger()
  rc.ledger_add(c, True, True, 1.0, 0.5, False, math.nan, 0.0, 0.0)    # active 1 deg off the wheel, reference sends nothing
  assert c["strict_act_diff"] == c["strict_g_gt"] == c["strict_f_gt"] == c["g_gt"] == 1 and c["strict_both_act"] == 0
  assert c["strict_max_g"] == 0.5 and c["strict_max_f"] == 0.5
  c = rc.new_ledger()
  rc.ledger_add(c, True, False, math.nan, 0.9, True, 1.0, 0.5, 0.0)    # the other way round is less, whatever the passive bytes say
  assert c["strict_act_diff"] == 1 and c["strict_g_gt"] == c["strict_f_gt"] == c["g_gt"] == c["f_gt"] == 0
  c = rc.new_ledger()
  rc.ledger_add(c, False, True, 2.0, 0.5, True, 1.0, 0.5, 0.0)         # not strict; same gain, farther from the wheel
  assert (c["both_act"], c["g_gt"], c["f_gt"], c["e_gt"], c["side"]) == (1, 0, 1, 1, 0)
  assert not any(v for k, v in c.items() if k.startswith("strict_"))
  rc.ledger_add(c, True, True, -1.0, 0.5, True, 1.0, 0.5, 0.0)         # strict; the other side of the wheel, same force
  assert (c["strict_both_act"], c["strict_side"], c["strict_f_gt"], c["strict_g_gt"]) == (1, 1, 0, 0)
  # --cmp of two outputs (B against A): the same rule per frame
  nan = math.nan
  base = dict(names=np.array(["head"]), idx=np.arange(4), crc=np.zeros((1, 4), np.uint32), sth=np.zeros((1, 4), np.uint32),
              wheel=np.zeros(4, np.float32), strict=np.array([1, 1, 0, 1], np.int8))
  np.savez(tmp_path / "a.npz", **base, act=np.array([[0, 1, 0, 1]], np.int8), sg=np.array([[0.9, 0.5, 0.0, 0.5]], np.float32),
           sw=np.array([[nan, 1.0, nan, 1.0]], np.float32))
  np.savez(tmp_path / "b.npz", **base, act=np.array([[1, 1, 1, 0]], np.int8), sg=np.array([[0.5, 0.5, 0.5, 0.9]], np.float32),
           sw=np.array([[1.0, 1.0, 1.0, nan]], np.float32))
  rows, equal = rc.compare(str(tmp_path / "a.npz"), str(tmp_path / "b.npz"))
  r = rows[0]
  assert (r["strict_frames"], r["strict_act_diff"], r["strict_gain_gt"], r["strict_force_gt"]) == (3, 2, 1, 1)
  rows, _ = rc.compare(str(tmp_path / "b.npz"), str(tmp_path / "a.npz"))   # A against B: frame 3
  assert (rows[0]["strict_gain_gt"], rows[0]["strict_force_gt"]) == (1, 1)


def test_the_state_hash_sees_a_reverse_latch_that_no_message_shows():
  """The regression message CRC missed: with the reverse-gear latch disabled the transmitted bytes stayed identical on
  whole drives while was_in_reverse and the flags that report it differed."""
  a, b = e184.Car(), e184.Car()

  class NoLatch(type(b.cc)):
    was_in_reverse = property(lambda self: False, lambda self, v: None)
  b.cc.__class__ = NoLatch
  same_msg_other_state = differ = 0
  for i in range(700):
    kw = dict(v=(1.5 if i < 500 else 2.0), cmd=0.0, wheel=5.0, lat_active=False, gear=("reverse" if 100 <= i < 300 else "drive"))
    a.step(**kw); b.step(**kw)
    differ += a.cc.was_in_reverse != b.cc.was_in_reverse
    same_msg_other_state += rc.msg_crc(a.msgs) == rc.msg_crc(b.msgs) and rc.state_hash(a.cc) != rc.state_hash(b.cc)
  assert differ >= 200 and same_msg_other_state >= 200


# ------------------------------------------------------------------ extractor v18 / sidecar
def _log(seed=0, n=400):
  """4 s of carState (jittered times, as a real log) and carControlSP 1 ms later; the fields step at 1.5 s / 2.5 s"""
  from phase_tests.test_phase75_extract import ev, T0
  rnd = random.Random(seed)
  msgs = []
  for i in range(n):
    t = T0 + i * 0.01 + rnd.randrange(0, 400000) * 1e-9
    e, cs = ev(t, "carState"); cs.vEgo = 20.0; cs.steeringAngleDeg = 0.01 * i; msgs.append(e)
    e, sp = ev(t + 0.001, "carControlSP")
    if i >= 150:
      sp.pressFadeDeg, sp.cornerAhead, sp.cornerAheadAddDeg = -1.25, 0.5, 0.75
    if i >= 250:
      sp.slipHoldSide = -1
    msgs.append(e)
  return msgs


def test_extractor_v18_columns():
  from phase_tests.test_phase75_extract import rx
  r = rx.extract(_log())
  assert rx.VERSION >= 18 and int(r["version"]) == rx.VERSION   # (Phase 178: v19)
  # frame k holds the last carControlSP at or before its carState: the one sent after frame k - 1
  assert r["cc_fade"][150] == 0.0 and r["cc_fade"][151] == pytest.approx(-1.25) and r["cc_fade"][0] == 0.0
  assert r["cc_corner"][151] == pytest.approx(0.5) and r["cc_corner_add"][151] == pytest.approx(0.75)
  assert r["cc_slip"][250] == 0 and r["cc_slip"][251] == -1 and r["cc_slip"].dtype == np.int64
  assert all(len(r[k]) == len(r["T"]) for k in ("cc_fade", "cc_corner", "cc_corner_add", "cc_slip"))


def test_sidecar_of_a_window_equals_the_v18_columns():
  from phase_tests.test_phase75_extract import rx
  sc = _load("ccsp_sidecar", "ccsp_sidecar.py")
  msgs = _log()
  r = rx.extract(msgs)
  seg = [msgs[2 * a:2 * b] for a, b in ((0, 100), (100, 200), (200, 300), (300, 400))]
  s = sc.sidecar(r["T"], [seg[2], seg[1]])   # a subset of the segments, out of order: no first message of the route
  ok = s["cc_ok"]
  assert ok[101:300].all() and not ok[:101].any() and not ok[300:].any()   # frame 100 would hold from segment 0
  for k in sc.COLS:
    assert np.array_equal(s[k][ok], r[k][ok]) and not s[k][~ok].any()
  assert (s["cc_fade"][ok] != 0).any() and (s["cc_slip"][ok] != 0).any()
  full = sc.sidecar(r["T"], seg)
  assert full["cc_ok"][1:].all() and all(np.array_equal(full[k], r[k]) for k in sc.COLS)
  with pytest.raises(ValueError):
    sc.sidecar(r["T"], [_log(seed=1)[200:400]])   # the logs of another drive do not fit the grid


# ------------------------------------------------------------------ replay_cc
def _route(path, n=1500, feed=True):
  rnd = random.Random(3)
  T = np.cumsum([0.01 + rnd.randrange(0, 400000) * 1e-9 for _ in range(n)])
  i = np.arange(n)
  req = 3.0 * np.sin(i / 90.0)
  ang = 0.5 * req
  press = (i >= 500) & (i < 600)
  d = dict(T=T, v=np.full(n, 90.0), tq_s=np.where(press, 420.0, 25.0 * np.sin(i / 43.0)), ang=ang, apply=req,
           lat=(i >= 50) & ~((i >= 900) & (i < 950)), pressed=press, lb=np.zeros(n, bool), rb=np.zeros(n, bool),
           a_ego=np.zeros(n), gas=np.zeros(n, bool), lane_min=np.full(n, 0.9), bsl=np.zeros(n, bool), bsr=np.zeros(n, bool),
           rate=np.gradient(ang) * 100.0, mads_enabled=np.ones(n, bool), cruise=np.ones(n, bool), version=np.array(18))
  if feed:
    d.update(cc_fade=0.6 * (req - ang), cc_corner=np.zeros(n), cc_corner_add=np.zeros(n), cc_slip=np.zeros(n, np.int64))
  np.savez(path, **d)
  return str(path)


def test_replay_cc_feeds_the_logged_fields_and_compares_per_frame(tmp_path):
  import json
  path = _route(tmp_path / "r.npz")
  res = rc.run(path, ("plain", "fed"), full=True)
  s = json.loads(str(res["summ"]))
  assert s["feed"] == "auto" and s["feed_frames"] == 1500 and s["names"] == ["plain", "fed"] and s["ref"] == "plain"
  fed = s["cfg"]["fed"]
  assert fed["crc_ne_ref"] > 200                                    # the feed changes what is sent
  led = fed["ledger"]
  assert led["strict_both_act"] > 50 and led["g_gt"] == led["f_gt"] == led["strict_g_gt"] == led["strict_f_gt"] == 0
  assert res["crc"].shape == res["sth"].shape == (2, 1500) and res["strict"].sum() == s["strict_frames"] >= 100
  act = res["act"][0] > 0
  assert np.abs(res["sw"][1] - res["wheel"])[act].mean() < np.abs(res["sw"][0] - res["wheel"])[act].mean() - 0.2
  # an npz without the columns is not fed: the stream of the earlier replays, and deterministic
  old = _route(tmp_path / "old.npz", feed=False)
  r0, r1 = rc.run(old), rc.run(old)
  assert json.loads(str(r0["summ"]))["feed"] == "none"
  assert np.array_equal(r0["crc"], r1["crc"]) and np.array_equal(r0["sth"], r1["sth"])
  assert np.array_equal(r0["crc"][0], res["crc"][0]) and np.array_equal(r0["sth"][0], res["sth"][0])
  # --cmp: per frame, both hashes
  np.savez(tmp_path / "a.npz", **r0); np.savez(tmp_path / "b.npz", **r1)
  rows, equal = rc.compare(str(tmp_path / "a.npz"), str(tmp_path / "b.npz"))
  assert equal and rows[0]["frames"] == 1500 and rows[0]["crc_mismatch"] == rows[0]["state_mismatch"] == 0
  r1["sth"][0, 700] ^= 1
  np.savez(tmp_path / "b.npz", **r1)
  rows, equal = rc.compare(str(tmp_path / "a.npz"), str(tmp_path / "b.npz"))
  assert not equal and rows[0]["crc_mismatch"] == 0 and rows[0]["state_mismatch"] == 1 and rows[0]["first_state"] == 700
  # an output without the state hash (an earlier replay's reference) compares messages only, and says so
  np.savez(tmp_path / "c.npz", names=r0["names"], crc=r0["crc"])
  rows, equal = rc.compare(str(tmp_path / "c.npz"), str(tmp_path / "a.npz"))
  assert equal and rows[0]["crc_mismatch"] == 0 and rows[0]["state_mismatch"] is None
  assert rc.settings(np.load(tmp_path / "c.npz")) == {} and rc.settings(np.load(tmp_path / "a.npz"))["cfg"]["head"]["feed"] is True
  # outputs of two drives are not compared
  other = _route(tmp_path / "other.npz", feed=False)
  np.savez(tmp_path / "d.npz", **rc.run(other, win="0:60"))
  np.savez(tmp_path / "e.npz", **rc.run(old, win="0:60"))
  with pytest.raises(SystemExit, match="different routes"):
    rc.compare(str(tmp_path / "d.npz"), str(tmp_path / "e.npz"))
  with pytest.raises(SystemExit, match="different frames"):
    rc.compare(str(tmp_path / "a.npz"), str(tmp_path / "e.npz"))


def test_replay_cc_windows_switches_and_the_offset_feed(tmp_path):
  import json
  path = _route(tmp_path / "r.npz")
  keep = P.MDPS_ZERO_COMP
  res = rc.run(path, ("mz", "nomz@nomz", "kill:MDPS_ZERO_COMP=False", "kill0@nomz:MDPS_ZERO_COMP=False"), win="0:450,700:1300",
               mdps_zero="0.6")
  assert P.MDPS_ZERO_COMP is keep                                   # a configuration's switches end with its step
  s = json.loads(str(res["summ"]))
  assert s["windows"] == [[0, 450], [700, 1300]] and s["frames"] == 1050 == len(res["idx"])
  assert res["warm"][:450].sum() == 0 and res["warm"][450:].sum() == rc.WARM   # a window inside the drive starts cold
  crc = dict(zip(s["names"], res["crc"], strict=True))
  assert np.array_equal(crc["kill"], crc["kill0"])                  # the kill ignores the fed offset
  if keep:
    assert (crc["mz"] != crc["nomz"]).any()                         # the shipped wire shift reads it
  with pytest.raises(SystemExit):
    rc.parse_cfg("x:NO_SUCH_SWITCH=1", P)
  expected = dict(name="dry1", kv={"RAIN_POSTFILTER": False}, dry=True, feed=True, mz=True, interp=False)
  assert rc.parse_cfg("dry1:RAIN_POSTFILTER=False", P) == expected
  assert rc.parse_cfg("dry1@interp:RAIN_POSTFILTER=False", P) == dict(expected, interp=True)


def test_replay_chain_fields_are_the_ones_controlsd_publishes():
  ch = _load("replay_chain", "replay_chain.py")
  src = open(os.path.join(ROOT, "openpilot", "sunnypilot", "selfdrive", "controls", "controlsd_ext.py")).read()
  for line in ("CC_SP.pressFadeDeg = fade if math.isfinite(fade) else 0.0",
               "CC_SP.cornerAhead = min(max(ca, 0.0), 1.0) if math.isfinite(ca) else 0.0",
               "CC_SP.cornerAheadAddDeg = min(max(ad, -5.0), 5.0) if math.isfinite(ad) else 0.0",
               "CC_SP.slipHoldSide = sh if sh in (-1, 1) else 0"):
    assert line in src   # replay_chain.ccsp_fields mirrors these
  f = ch.ccsp_fields
  assert f(types.SimpleNamespace()) == (0.0, 0.0, 0.0, 0)
  assert f(types.SimpleNamespace(press_fade_deg=-2.5, _ant_firm=1.7, _ant_add_deg=-9.0, slip_hold_side=-1)) == (-2.5, 1.0, -5.0, -1)
  assert f(types.SimpleNamespace(press_fade_deg=math.nan, _ant_firm=math.nan, _ant_add_deg=math.inf, slip_hold_side=2)) == (0.0, 0.0, 0.0, 0)
  assert "press_fade_deg=f4[0], corner_ahead=f4[1], corner_ahead_add_deg=f4[2], slip_hold_side=f4[3]" in inspect.getsource(ch.run)


def test_replay_chain_carries_the_press_fade_into_the_car_step(tmp_path):
  """controlsd's press fade reaches the car step only when carried (the earlier chain replay computed it and dropped
  it); two runs of the same input are equal per tick."""
  ch = _load("replay_chain", "replay_chain.py")
  path = _route(tmp_path / "r.npz", n=800, feed=False)
  d = dict(np.load(path))
  n = len(d["T"])
  d.update(fcam_l=np.full(n, -1.6), fcam_r=np.full(n, 1.9), k_model=np.radians(d["apply"]) / 14.0 / 2.8)
  np.savez(path, **d)
  a, b = ch.run(path), ch.run(path, carry=False)
  fed = a["fade"] != 0
  assert fed.sum() > 20 and not fed[:500].any()                       # the press is frames 500-600
  diff = a["ccrc"] != b["ccrc"]
  assert diff.any() and not diff[:int(np.argmax(fed))].any()            # no difference before the first non-zero fade
  assert len(a["idx"]) == n and (a["lat"] > 0).sum() == d["lat"].sum()
  np.savez(tmp_path / "a.npz", **a); np.savez(tmp_path / "b.npz", **b)
  row, equal = ch.compare(str(tmp_path / "a.npz"), str(tmp_path / "b.npz"))
  assert not equal and row["frames"] == n and row["ccrc"] == int(diff.sum())
  row, equal = ch.compare(str(tmp_path / "a.npz"), str(tmp_path / "a.npz"))
  assert equal and row["ccrc"] == row["sth"] == row["crc"] == 0
