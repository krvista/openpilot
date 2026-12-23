"""Phase 185: the drive archive, the replay and a first-drive check for Phases 182 - 184 (tools only, no car code).

route_extract v20 adds cc_avoid_wh (CarControlSP.laneAvoidWithheldDeg) and keeps every bit of carStateSP.mdpsZeroFlags;
replay_cc.py feeds the column to the car step as it feeds the pre-turn add; first_drive_checks.py p182 reads both: step
shares, gain cuts, blocked frames, the strict ledger against the three steps off, the same corner entries on other drives
and avoidances in which the add pulled the car back. Synthetic logs and arrays only."""
import functools
import json
import math
import os
import types

import numpy as np
import pytest

from opendbc.car.hyundai import carcontroller as ccmod
from phase_tests.test_phase75_extract import T0, ev, rx
from phase_tests.test_phase178 import _load

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
BENCH = os.path.join(ROOT, "tools", "i6nv3_bench")
rc = _load("replay_cc_p185", "replay_cc.py")
f = _load("first_drive_checks_p185", "first_drive_checks.py")
N = 400


@pytest.fixture
def _before_phase201():
  """the amounts pinned by the tests that ask for this fixture are those of the build before Phase 201 (the limit on how
  far the avoidance add leads the wheel, which keeps part of it off the bus while the wheel stands, as it does in these
  rigs): held off for those tests only, every other test of the file runs as shipped (the archive `grabbed` is made
  with it held off, see _made_before_phase201); its own tests are in test_phase201.py"""
  P = ccmod.CarControllerParams
  saved = P.POST_STEP_BEYOND_LIMIT
  P.POST_STEP_BEYOND_LIMIT = False
  yield
  P.POST_STEP_BEYOND_LIMIT = saved


def _made_before_phase201(fn):
  """for the module-scoped archive `grabbed`: the Phase 201 limit is held off while the archive is made and replayed
  (its amounts are pinned below), and only then - the tests that read the archive run as shipped"""
  @functools.wraps(fn)
  def made(*a, **k):
    P = ccmod.CarControllerParams
    saved = P.POST_STEP_BEYOND_LIMIT
    P.POST_STEP_BEYOND_LIMIT = False
    try:
      return fn(*a, **k)
    finally:
      P.POST_STEP_BEYOND_LIMIT = saved
  return made


@pytest.fixture(autouse=True, scope="module")
def _whole_share():
  """the wheel of these synthetic drives stands still: the share whole on the bus, without Phase 190's play and its limit against
  the wheel (test_phase190.py)"""
  P = ccmod.CarControllerParams
  saved = P.LANE_AVOID_OFF_WIRE_PLAY, P.LANE_AVOID_OFF_WIRE_AHEAD
  P.LANE_AVOID_OFF_WIRE_PLAY, P.LANE_AVOID_OFF_WIRE_AHEAD = 0, 1000
  yield
  P.LANE_AVOID_OFF_WIRE_PLAY, P.LANE_AVOID_OFF_WIRE_AHEAD = saved


# ------------------------------------------------------------------ route_extract v20
def _log(field=True):
  """carState at t, carStateSP 0.5 ms later (as card: the state after the step before), carControlSP 4 ms later"""
  msgs = []
  for i in range(N):
    t = T0 + i * 0.01
    e, cs = ev(t, "carState"); cs.vEgo = 20.0; msgs.append(e)
    e, sp = ev(t + 0.0005, "carStateSP"); sp.mdpsZeroFlags = i % 256; sp.mdpsZeroBusDeg = 0.1 * (i % 7); msgs.append(e)
    e, c = ev(t + 0.004, "carControlSP")
    c.cornerAheadAddDeg = 0.25
    if field:
      c.laneAvoidWithheldDeg = 0.01 * i - 1.0
    msgs.append(e)
  return msgs


def test_v20_withheld_share_is_the_value_the_step_used():
  r = rx.extract(_log())
  assert rx.VERSION >= 20 and int(r["version"]) == rx.VERSION
  assert r["cc_avoid_wh"].shape == (N,) and r["cc_avoid_wh"][0] == 0.0          # before the first message
  # the last carControlSP at or before the carState, itself (float32), not interpolated
  assert np.array_equal(r["cc_avoid_wh"][1:], np.array([0.01 * i - 1.0 for i in range(N - 1)], np.float32).astype(float))
  assert (r["cc_corner_add"][1:] == 0.25).all() and (r["cc_slip"] == 0).all()    # the v18 columns keep their places


def test_v20_keeps_every_bit_of_the_zero_flags():
  r = rx.extract(_log())
  assert r["mz_flags"].dtype == np.int64
  assert np.array_equal(r["mz_flags"][1:], np.arange(N - 1) % 256)               # all 8 bits of the UInt8, held
  # ... and the check puts them on the row of the step they describe (row k: after the step of row k - 2)
  F = f.step_flags(r)
  assert len(F) == N and np.array_equal(F[:-2], r["mz_flags"][2:]) and (F[-2:] == 0).all()
  # the bits it reads are the controller's
  assert (f.MZF_HAND, f.MZF_PRETURN, f.MZF_AVOID) == (ccmod.MZF_HAND, ccmod.MZF_PRETURN, ccmod.MZF_AVOID) == (2, 4, 8)
  from openpilot.selfdrive.controls.controlsd import STEER_FLAG_LANE_AVOID
  assert f.STEER_FLAG_LANE_AVOID == STEER_FLAG_LANE_AVOID and f.AVOID_MAX_DEG == ccmod.CarControllerParams.LANE_AVOID_OFF_WIRE_MAX_DEG


def test_older_logs_and_schemas_read_0():
  assert not rx.extract(_log(field=False))["cc_avoid_wh"].any()                  # the field at its default
  old = types.SimpleNamespace(pressFadeDeg=-1.0, cornerAhead=0.5, cornerAheadAddDeg=0.75, slipHoldSide=-1)   # no field
  assert rx.ccsp_fields(old) == (-1.0, 0.5, 0.75, -1, 0.0)
  r = rx.extract([m for m in _log() if m.which() == "carState"])                 # no carControlSP / carStateSP at all
  assert not r["cc_avoid_wh"].any() and not r["mz_flags"].any()


def test_sidecar_makes_the_same_column():
  sc = _load("ccsp_sidecar_p185", "ccsp_sidecar.py")
  # (jittered carState times: the sidecar finds its place on the grid by them)
  rnd = np.random.default_rng(5).integers(0, 400000, N) * 1e-9
  msgs = []
  for i in range(N):
    e, cs = ev(T0 + i * 0.01 + rnd[i], "carState"); cs.vEgo = 20.0; msgs.append(e)
    e, c = ev(T0 + i * 0.01 + rnd[i] + 0.001, "carControlSP"); c.laneAvoidWithheldDeg = 0.01 * i; c.slipHoldSide = -1; msgs.append(e)
  r = rx.extract(msgs)
  s = sc.sidecar(r["T"], [msgs[400:600]])
  ok = s["cc_ok"]
  assert ok.sum() > 90 and np.array_equal(s["cc_avoid_wh"][ok], r["cc_avoid_wh"][ok]) and (s["cc_avoid_wh"][ok] > 0).all()
  assert not s["cc_avoid_wh"][~ok].any() and (s["cc_slip"][ok] == -1).all()


# ------------------------------------------------------------------ the replay
def _drive(n=3000, wh=0.0, add=0.0, hand=None, k=0.0, column=True):
  """A drive at 72 km/h, wheel on the request, no hand; hand: (from, to, Nm)."""
  i = np.arange(n)
  z = np.zeros(n)
  tq = np.full(n, 5.0)
  if hand:
    tq[hand[0]:hand[1]] = hand[2]
  req = np.full(n, -k * 2000.0)
  d = dict(T=0.01 * i, v=np.full(n, 72.0), tq_s=tq, ang=req.copy(), apply=req, cc_used=req, lat=i >= 50, pressed=z > 0, lb=z > 0, rb=z > 0,
           a_ego=z, gas=z > 0, lane_min=np.full(n, 0.9), bsl=z > 0, bsr=z > 0, rate=z, mads_enabled=np.ones(n, bool), cruise=np.ones(n, bool),
           mdps_ang=req.copy(), cb_lvl2=np.full(n, 2), mdps_active=np.full(n, 2), lfa_sym=z, hod=z.astype(int), lcs=z.astype(int),
           fcam_l=np.full(n, -1.6), fcam_r=np.full(n, 1.6), fcam_ql=np.full(n, 3), fcam_qr=np.full(n, 3), k_meas=np.full(n, k), k_ctrl=np.full(n, k),
           gps_lat=37.5 + i * 0.2 / 110540.0, gps_lon=np.full(n, 127.0), cc_fade=z, cc_corner=z, cc_corner_add=np.full(n, add) * (i >= 1000),
           cc_slip=z.astype(int), sf_ctl=np.zeros(n, np.int64), tx_reject=z.copy(), tx_active=np.where(i >= 50, 2, 1),
           tx_step_angle=req.copy(), tx_step_gain=np.full(n, 0.5), tx_step_active=np.where(i >= 50, 2, 1), mz_flags=np.zeros(n, np.int64), mz_bus=z,
           version=np.array(20), commit=np.array("0" * 9))
  if column:
    d["cc_avoid_wh"] = np.where((i >= 1000) & (i < 2500), wh, 0.0)
  return d


def _save(path, d):
  np.savez(path, **d)
  return str(path)


def _as_sent(d, res, i=0):
  """the archive of a drive on which the controller sent what configuration i of the replay sent"""
  act = res["act"][i] > 0
  return dict(d, tx_step_angle=np.where(act, res["sw"][i], d["ang"]).astype(float), tx_step_gain=res["sg"][i].astype(float),
              tx_step_active=np.where(act, 2, 1), mz_flags=np.r_[0, 0, res["mf"][i][:-2]].astype(np.int64))


@pytest.mark.usefixtures("_before_phase201")
def test_replay_feeds_the_withheld_share(tmp_path):
  on = rc.run(_save(tmp_path / "on.npz", _drive(wh=0.8)), ("head", "kill:LANE_AVOID_RELEASE_OFF_WIRE=False", "nofeed@nofeed"), full=True)
  zero = rc.run(_save(tmp_path / "zero.npz", _drive(wh=0.0)), ("head",), full=True)
  old = rc.run(_save(tmp_path / "old.npz", _drive(column=False)), ("head",), full=True)
  assert json.loads(str(on["summ"]))["feed"] == "auto"
  # the add reaches the bus angle of the hands-off frames (0.1 deg steps) and the registers of --full say so
  mid = slice(1500, 2400)
  assert np.allclose(on["sw"][0][mid] - on["sw"][1][mid], 0.8, atol=1e-4) and (on["la"][0][mid] == 8).all() and (on["mf"][0][mid] & 8 > 0).all()
  assert (on["la"][1] == 0).all() and np.array_equal(on["crc"][1], on["crc"][2])    # the kill = not fed
  assert np.array_equal(on["cc_avoid_wh"], _drive(wh=0.8)["cc_avoid_wh"].astype(np.float32))
  # an archive without the column: the stream of an archive with zeros (the stream of the earlier replays)
  assert np.array_equal(old["crc"], zero["crc"]) and np.array_equal(old["sth"], zero["sth"]) and "cc_avoid_wh" not in old
  # a sidecar without the column is taken too
  side = {k: v for k, v in _drive().items() if k in ("cc_fade", "cc_corner", "cc_corner_add", "cc_slip")}
  s = rc.run(str(tmp_path / "on.npz"), ("head",), feed=_save(tmp_path / "side.npz", side))
  assert np.array_equal(s["crc"][0], on["crc"][1])


# ------------------------------------------------------------------ first_drive_checks p182
@pytest.fixture(scope="module")
@_made_before_phase201
def grabbed(tmp_path_factory):
  """a hand (200 Nm for 1 s) comes while 0.9 deg of pre-turn add is off the bus and 2.5 deg of the withheld share is on
  it: archive as sent by the controller before Phase 201 (_made_before_phase201), and the replay of the check on it"""
  p = tmp_path_factory.mktemp("p185")
  d = _drive(wh=2.5, add=0.9, hand=(2000, 2100, 200.0))
  first = rc.run(_save(p / "raw.npz", d), ("head",), full=True, slip="logged", cmd="used")
  d = _as_sent(d, first)
  path = _save(p / "new.npz", d)
  return path, d, f.run_replay(path, ("head", f.P182_OFF), ref="off")


def test_shares_cuts_and_ledger_of_a_grab(grabbed):
  _, d, res = grabbed
  s = f.p182_drive(d, res)
  h, c, g = s["shares"], s["cuts"], s["ledger"]
  assert h["bits_seen"] & 12 == 12 and 0.4 < h["pre"]["share"] < 0.75 and 0.3 < h["avoid"]["share"] < 0.5
  assert h["pre"]["done"] == h["avoid"]["done"] == 1.0 and h["pre"]["todo"] > 1000 and h["avoid"]["todo"] > 900
  assert h["avoid"]["size"]["max"] == pytest.approx(2.5) and h["pre"]["size"]["median"] == pytest.approx(0.9)
  # one cut by these steps, at the hand, with its depth against the build without them; the log's upper bound holds it
  assert len(c["rep"]) == 1 and 19.95 <= c["rep"][0]["t"] <= 20.1 and c["rep"][0]["hand"] and not c["rep"][0]["hand_before"]
  assert c["rep"][0]["depth"] > 0.1 and c["log_frames"] >= c["marked_and_cut"] > 0 and any(19.9 <= x["t"] <= 20.1 for x in c["log"])
  # the shipped controller is never above the build without the steps, and the replay is what was sent
  assert g["strict"] >= 100 and g["SAS"]["gain_gt"] == g["SAS"]["force_gt"] == g["S2"]["gain_gt"] == g["S2"]["force_gt"] == g["act_diff"] == 0
  assert g["reproduced"] == g["strict_reproduced"] == 1.0 and g["odd"] == 0 and g["top"] == [] and s["bits_agree"] == 1.0


def test_the_ledger_counts_an_excess_on_strict_frames(grabbed):
  _, d, res = grabbed
  bad = {k: (v.copy() if isinstance(v, np.ndarray) else v) for k, v in res.items()}
  bad["sg"][0, 2050:2060] = bad["sg"][1, 2050:2060] + 0.1               # on the hand: counts
  bad["sg"][0, 2700:2710] = 1.0                                          # no hand: does not
  g = f.p182_ledger(bad, d)
  assert g["SAS"]["gain_gt"] == 10 and g["SAS"]["max_gain"] == pytest.approx(0.1, abs=1e-6) and 20.5 <= g["top"][0]["t"] < 20.6 and len(g["top"]) == 5
  assert g["odd"] == 10 and g["strict_reproduced"] < 1.0                 # and the replay no longer sends what the log has
  # a logged message above the build without the steps that the replay does not reproduce is reported apart
  e = dict(d, tx_step_gain=d["tx_step_gain"].copy())
  e["tx_step_gain"][2050:2055] += 0.2
  g = f.p182_ledger(res, e)
  assert g["SAS"]["gain_gt"] == 0 and g["odd"] == g["odd_over"] == 5 and g["odd_max_gain"] > 0.1


def test_a_road_shock_is_not_a_hand():
  n = 1000
  d = _drive(n)
  d["mz_flags"][[102, 103, 104, 105]] = 8 | 2                            # rows 100-103 of the steps
  d["mz_flags"][[106, 107]] = 2                                          # the climb back after the add is gone
  d["tq_s"][100] = 130.0
  c = f.gain_cuts(d)
  assert c["log_frames"] == 4 and len(c["log"]) == 1 and c["log"][0]["dur"] == pytest.approx(0.06) and not c["log"][0]["hand"]
  d["tq_s"][100:106] = 95.0                                              # 3 rows of 90 Nm: a held hand
  assert f.gain_cuts(d)["log"][0]["hand"]
  d["mz_flags"][:] = 1 | 2                                               # the zero-offset shift yielding: not these steps
  assert f.gain_cuts(d)["log"] == [] and f.gain_cuts(d)["log_frames"] == 0


def test_blocked_frames_leave_the_start_of_the_drive_out():
  d = _drive(6000)
  d["tx_reject"][[40, 60, 200]] = 1                                      # steering from row 50: up to 3 s after it
  b = f.blocked(d)
  assert b["frames"] == 0 and b["off_frames"] == 3 and b["events"] == []
  d["tx_reject"][[3000, 3002, 4000]] = 2
  d["mz_flags"][2998:3003] = 4
  b = f.blocked(d)
  assert b["frames"] == 3 and [x["frames"] for x in b["events"]] == [2, 1] and [x["steps"] for x in b["events"]] == [4, 0]
  assert b["hours"] == pytest.approx(5950 / 360000)
  # the same rate: likely; all events in a tenth of the time: not
  assert f.rate_tail(0, 1.0, 0, 9.0) == 1.0 and f.rate_tail(1, 1.0, 0, 9.0) == pytest.approx(0.1) and f.rate_tail(3, 1.0, 0, 9.0) == pytest.approx(1e-3)


def _curve(inner, lat0=37.5, sg=1, heading=0.0, n=3000, v=60.0):
  """a curve (rows 1500-2200, k = sg x 3e-3) with the car 'inner' m from the inner line's side from row 1400 on"""
  d = _drive(n)
  i = np.arange(n)
  d["v"][:] = v
  d["k_meas"] = np.where((i >= 1500) & (i < 2200), sg * 3e-3, 0.0)
  # + = right of the centre (a 2.8 m lane); the car moves there in 0.5 s (a line that steps 0.3 m in one row is a jump, Phase 192)
  off = np.clip((i - 1400) / 50.0, 0.0, 1.0) * (1.4 - 0.94 - inner) * sg
  d["fcam_l"], d["fcam_r"] = -1.4 - off, 1.4 - off
  m = v / 3.6 * 0.01 * (i - 1500)
  d["gps_lat"] = lat0 + m * math.cos(math.radians(heading)) / 110540.0
  d["gps_lon"] = 127.0 + m * math.sin(math.radians(heading)) / (111320.0 * math.cos(math.radians(37.5)))
  return d


def test_corner_entries_and_their_place():
  for sg in (1, -1):
    (e,), = (f.corner_entries(_curve(0.2, sg=sg, heading=90.0)),)
    assert e["sg"] == sg and e["inner"] == pytest.approx(0.2) and abs(e["hdg"] - 90.0) < 1.0 and abs(e["s"] - 1500) < 40
  d = _curve(0.2)
  d["tq_s"][1500:1520] = 200.0                                            # a hand before the smallest margin: not judged
  d["fcam_r"][1600] -= 0.05
  assert f.corner_entries(d) == []


def test_same_place_matches_position_heading_turn_and_speed():
  E = lambda *a, **k: f.corner_entries(_curve(*a, **k))  # noqa: E731
  new = E(0.35)
  near = 30 / 110540.0
  hit = f.match_entries(new, dict(a=E(0.2, lat0=37.5 + near), far=E(0.2, lat0=37.5 + 4 * near), back=E(0.2, heading=180.0),
                                  left=E(0.2, sg=-1), slow=E(0.2, v=40.0), none=[]))
  assert [nm for nm, _ in hit[0][1]] == ["a"]
  # heading wraps at north; two curves close together: each earlier entry goes to the nearer one only
  assert len(f.match_entries(E(0.3, heading=355.0), dict(a=E(0.2, heading=5.0)))[0][1]) == 1
  two = new + [dict(new[0], y=new[0]["y"] + 40.0)]
  assert [len(h) for _, h in f.match_entries(two, dict(a=[dict(new[0], y=new[0]["y"] + 5.0)]))] == [1, 0]
  # new - the median of the earlier drives, + = farther from the inner line; the floor from the earlier drives alone
  R = f.same_place(dict(n=new), dict(a=E(0.10), b=E(0.20), c=E(0.24)))
  assert R["rows"][0]["earlier"] == pytest.approx(0.20) and R["stats"]["all"]["mean"] == pytest.approx(0.15) and R["stats"]["inside"]["n"] == 1
  assert R["floor"]["all"]["n"] == 3 and R["floor"]["all"]["mean"] == pytest.approx((0.10 - 0.22 + 0.20 - 0.17 + 0.24 - 0.15) / 3)
  assert R["stats"]["moved"]["n"] == 0
  a = f.corner_entries(_curve(0.35), (np.full(3000, -0.9), np.zeros(3000)))
  assert f.same_place(dict(n=a), dict(a=E(0.2)))["stats"]["moved"]["n"] == 1


def _avoid(add, move, k=0.0):
  """the release acts in rows 1000-1400; the car moves 'move' m to the right, the add is 'add' deg (+ = left)"""
  n = 3000
  i = np.arange(n)
  d = _drive(n, k=k)
  d["sf_ctl"][1000:1400] = 1 << 15
  x = move * np.clip((i - 1000) / 200.0, 0, 1)
  d["fcam_l"], d["fcam_r"] = -1.6 - x, 1.6 - x
  return d, (np.zeros(n), np.where((i >= 1000) & (i < 1400), add, 0.0))


def test_avoidance_pull_back_has_the_side_and_the_size():
  # the car moves 0.4 m right; an add to the left (+) pulls it back, one to the right does not
  (r,), total = f.avoidances(*_avoid(+0.8, 0.4))
  assert total == 1 and r["straight"] and r["moved"] == pytest.approx(40.0) and r["shift"] < -8.0 and r["against"] == pytest.approx(-r["shift"])
  assert r["against_5cm_s"] > 1.0 and r["sd"] < 0.4 * abs(r["shift"]) and r["add_s"] == pytest.approx(4.0)
  assert f.avoidances(*_avoid(-0.8, 0.4))[0][0]["against"] == 0.0         # (its rebound after the add is not a pull back)
  assert f.avoidances(*_avoid(+0.8, -0.4))[0][0]["against"] == 0.0
  assert f.avoidances(*_avoid(+0.8, 0.0))[0][0]["against"] == 0.0          # the car did not move: no side to judge
  # in a right-hand curve (k > 0) the add to the left goes outward
  (r,), _ = f.avoidances(*_avoid(+0.8, 0.4, k=3e-3))
  assert not r["straight"] and r["outward"] > 8.0 and r["inward"] < r["outward"] / 4     # (the rebound)
  (r,), _ = f.avoidances(*_avoid(-0.8, 0.4, k=3e-3))
  assert r["inward"] > 8.0 and r["outward"] < r["inward"] / 4


def test_a_line_the_camera_does_not_read_is_not_a_move():
  # an unread line is 0.0 in the archive: half a lane of false move, and the wrong side, if the row were used
  for rows in (slice(1300, 1340), slice(790, 830)):                       # inside the avoidance / at its reference row
    d, mv = _avoid(+0.8, 0.4)
    d["fcam_l"][rows] = 0.0
    d["fcam_ql"][rows] = 0
    (r,), _ = f.avoidances(d, mv)
    assert r["moved"] == pytest.approx(40.0) and r["against"] > 8.0
  d, mv = _avoid(+0.8, 0.4)                                               # ... nor one that jumps to the next lane's line
  d["fcam_l"][1300:1340] = 1.2
  assert f.avoidances(d, mv)[0][0]["moved"] == pytest.approx(40.0)
  d["fcam_ql"][900:1400] = 0                                              # no lines for the most part: no move is claimed
  (r,), _ = f.avoidances(d, mv)
  assert math.isnan(r["moved"]) and r["against"] == 0.0


def test_avoidance_with_a_hand_or_a_blinker_is_not_judged():
  d, mv = _avoid(+0.8, 0.4)
  d["tq_s"][1000:1400] = 150.0
  assert f.avoidances(d, mv) == ([], 1)
  d, mv = _avoid(+0.8, 0.4)
  d["lb"] = np.arange(3000) >= 900
  assert f.avoidances(d, mv) == ([], 1)
  # a hand that comes later ends the part before it, which is kept
  d, mv = _avoid(+0.8, 0.4)
  d["tq_s"][1200:1400] = 150.0
  (r,), _ = f.avoidances(d, mv)
  assert r["dur"] == pytest.approx(2.0) and r["against"] > 0


def test_sizes_without_the_replay_come_from_the_logged_fields(grabbed):
  _, d, res = grabbed
  pre, av = f.bus_moves(d)
  p2, a2 = f.bus_moves(d, res)
  quiet = slice(1500, 1990)
  assert np.allclose(pre[quiet], -0.9) and np.allclose(av[quiet], 2.5) and np.allclose(p2[quiet], -0.9) and np.allclose(a2[quiet], 2.5)
  assert not pre[:990].any() and not av[2520:].any()
  # a drive whose log never set a bit did not have the steps, whatever the replay of this tree would do on it
  for moves in (f.bus_moves(dict(d, mz_flags=np.zeros(3000, int)), res), f.bus_moves(dict(d, mz_flags=np.ones(3000, int)))):
    assert not moves[0].any() and not moves[1].any()


def test_main_runs_the_whole_check(tmp_path, capsys, grabbed):
  path, d, _ = grabbed
  c = {k: v for k, v in _curve(0.2).items() if k not in ("cc_avoid_wh", "cc_corner_add", "mz_flags", "cc_used", "tx_step_angle", "tx_step_gain",
                                                         "tx_step_active", "hod", "version")}
  old = _save(tmp_path / "older.npz", c)                                   # an archive from before the columns
  new = _save(tmp_path / "corner.npz", _curve(0.3))
  out = f.main(["p182", path, new, "--earlier", old, new, "--save-replay", str(tmp_path / "rep")])
  text = capsys.readouterr().out
  assert out["place"]["stats"]["all"]["n"] == 1 and out["place"]["stats"]["all"]["mean"] == pytest.approx(0.1)
  assert set(out["earlier_blocked"]) == {"older.npz"}                      # a new drive is not its own earlier drive
  for w in ("1. steps on", "2. message gain lowered", "3. blocked frames", "4. strict hand frames, replay", "5. corner entries", "6. avoidances",
            "NOTE: neither step was ever on", "against 1 earlier drives"):
    assert w in text, w
  # the saved replay gives the same numbers, the log alone runs too, an old archive says what it lacks
  again = f.main(["p182", path, "--replay", str(tmp_path / "rep" / "p182_new.npz")])
  assert again["drives"]["new.npz"]["ledger"] == out["drives"]["new.npz"]["ledger"]
  assert "ledger" not in f.main(["p182", path, "--no-replay"])["drives"]["new.npz"]
  capsys.readouterr()
  f.main(["p182", old, "--no-replay"])
  assert "no cc_avoid_wh column" in capsys.readouterr().out
  with pytest.raises(SystemExit):
    f.main(["p182", path, "--replay"])


def test_no_data_is_said_and_not_printed_as_zero(tmp_path, capsys, grabbed):
  _, d, res = grabbed
  # no STEERING_ANGLE_2, no hand, no 0x110 to compare with
  s = f.p182_drive(dict(d, mdps_ang=np.full(3000, np.nan)), dict(res, strict=np.zeros_like(res["strict"])))
  f.print_p182("x", s)
  t = capsys.readouterr().out
  assert "force on S2: no data" in t and "force on SAS: no data" in t and "nothing was tested" in t
  s = f.p182_drive({k: v for k, v in d.items() if not k.startswith("tx_step") and k != "tx_reject"}, res)
  f.print_p182("x", s)
  t = capsys.readouterr().out
  assert "force on S2 (100 frames)" in t and "no frame to compare with the 0x110 really sent" in t and "3. blocked frames: no data" in t
  assert "has no tx_reject" in t
  # openpilot never steered
  n = len(d["T"])
  f.print_p182("x", f.p182_drive(dict(d, lat=np.zeros(n, bool), tx_step_active=np.ones(n), tx_active=np.ones(n))))
  t = capsys.readouterr().out
  assert "have no data" in t and " 1. " not in t and "0.00 %" not in t
  # the field is published and no step ever acts: not an older build
  f.print_p182("x", f.p182_drive(dict(d, mz_flags=np.zeros(n, int))))
  t = capsys.readouterr().out
  assert "WARNING: controlsd published a withheld share on 1500 rows" in t and "a build before Phase 182" not in t


def test_an_archive_is_never_its_own_earlier_drive(tmp_path, capsys):
  new, old = _curve(0.3), _curve(0.2)
  old["T"] = old["T"] + np.random.default_rng(1).uniform(0, 1e-3, 3000)
  new["mz_flags"][1300:1500] = 4
  p, q = _save(tmp_path / "a_long_drive_name_1.npz", new), _save(tmp_path / "a_long_drive_name_2.npz", old)
  again = _save(tmp_path / "copy.npz", {k: v for k, v in new.items() if k != "cc_avoid_wh"})   # another archive of the new drive
  cut = _save(tmp_path / "cut.npz", {k: v[:2500] if np.ndim(v) else v for k, v in old.items()})
  out = f.main(["p182", p, "--no-replay", "--earlier", again, q, cut])
  t = capsys.readouterr().out
  assert len(out["earlier_blocked"]) == 1 and "copy.npz = a_long_drive_name_1.npz" in t and "cut.npz = a_long_drive_name_2.npz" in t
  assert out["place"]["stats"]["all"]["n"] == 1 and "95 %" not in t and f"under {f.CI_MIN_N} places: no interval" in t
  # two new drives whose names begin alike are both kept; an earlier drive with the steps on is named
  out = f.main(["p182", p, q, "--no-replay"])
  assert len(out["drives"]) == 2
  capsys.readouterr()
  f.main(["p182", q, "--no-replay", "--earlier", p])
  assert "the steps were on in a_long_drive_name_1.npz" in capsys.readouterr().out
  with pytest.raises(SystemExit):
    f.main(["p182", p, again, "--no-replay"])


def test_a_replay_of_another_drive_is_refused(tmp_path, grabbed):
  path, d, res = grabbed
  rep = _save(tmp_path / "rep.npz", res)
  other = _save(tmp_path / "other.npz", dict(d, ang=d["ang"] + 0.5))
  with pytest.raises(SystemExit):
    f.main(["p182", other, "--replay", rep])
  assert f.main(["p182", path, "--replay", rep])["drives"]["new.npz"]["ledger"]["strict"] >= 100


@pytest.mark.usefixtures("_before_phase201")
def test_the_ledger_finds_a_controller_that_ignores_the_hand(tmp_path):
  # the wheel 1 deg short of the request, the add pointing away from it, and the add's own hand tests out of reach
  d = _drive(wh=2.5, hand=(2000, 2100, 200.0))
  d["ang"] = d["ang"] - 1.0
  d["mdps_ang"] = d["ang"].copy()
  path = _save(tmp_path / "in.npz", d)
  deaf = "head:CORNER_PRETURN_OFF_WIRE=False;" + ";".join(f"LANE_AVOID_OFF_WIRE_{k}_NM=1e6" for k in ("HARD", "SOFT", "LIGHT"))
  g = f.p182_ledger(f.run_replay(path, (deaf, f.P182_OFF), ref="off"), d)
  assert g["strict"] == g["SAS"]["force_gt"] == g["S2"]["force_gt"] == 100 and g["SAS"]["max_force"] == pytest.approx(2.5 * g["top"][0]["gain"], abs=0.01)
  g = f.p182_ledger(f.run_replay(path, ("head", f.P182_OFF), ref="off"), d)
  assert g["strict"] == 100 and g["SAS"]["either_gt"] == g["S2"]["either_gt"] == 0


def test_off_configuration_is_the_three_kills():
  cfg = rc.parse_cfg(f.P182_OFF, ccmod.CarControllerParams)
  assert cfg["name"] == "off" and cfg["kv"] == dict(CORNER_PRETURN_OFF_WIRE=False, LANE_AVOID_RELEASE_OFF_WIRE=False, POST_STEP_CUT_RISE=0.0)
