"""Phase 192: two measurements of the log tools (tools only, no car code).

first_drive_checks.py: the corner entries judge the inner line of the factory camera by itself. A far line on the signal's
largest value (2.0248 m) is 'at least that far', not an invalid row: the rows where a wide lane's car is closest to the
inner line are no longer thrown away (review of Phase 190, 5.1: 20 cm read as 56.6 cm, or the entry dropped). The shares
published with the Phase 83 release off (Phases 186 / 189) are counted beside the avoidance episodes.
route_extract.py v21 / replay_cc.py: the MDPS angle held from the last message before each carState (what the car had)
next to the interpolated one, fed to the replay where the archive has it. Synthetic logs and arrays only."""
import json

import numpy as np
import pytest

from phase_tests.test_phase75_extract import T0, can_frames, ev, frame, rx
from phase_tests.test_phase178 import _load
from phase_tests.test_phase185 import _avoid, _drive, _save

rc = _load("replay_cc_p192", "replay_cc.py")
f = _load("first_drive_checks_p192", "first_drive_checks.py")
HW = f.HALF_W


# ------------------------------------------------------------------ the inner line by itself
def _approach(width, t_in, margin=0.20, sg=1, model=None, n=3000, v=65.0):
  """the review's case: a curve (rows 1500-2200) at 65 km/h, the car goes from the lane centre to 'margin' m from the
  inner line in t_in s and back in the same time (closest at row 1600); both qualities 3, the camera's lines stop at
  its largest value. model: None = the archive has no model lines, else their offset from the true lines (m)."""
  d = _drive(n)
  i = np.arange(n)
  d["v"][:] = v
  d["k_meas"] = np.where((i >= 1500) & (i < 2200), sg * 3e-3, 0.0)
  off = (width / 2 - HW - margin) * np.clip(1.0 - np.abs(i - 1600) / (100.0 * t_in), 0.0, 1.0) * sg   # + = right of the centre
  tl, tr = -width / 2 - off, width / 2 - off
  d["fcam_l"], d["fcam_r"] = np.maximum(tl, -f.FCAM_SAT_M), np.minimum(tr, f.FCAM_SAT_M)
  if model is not None:
    d.update(ll_y_l=tl + model, ll_y_r=tr + model, ll_p_l=np.full(n, 0.9), ll_p_r=np.full(n, 0.9))
  return d


def test_saturation_value_is_the_signals_largest():
  assert f.FCAM_SAT_M == pytest.approx(2.0248375) and f.FCAM_LSB_M == pytest.approx(0.0039625)
  d = _approach(3.5, 0.6)
  R = f._lane_side(d, "l")                                                # the far line of a right curve
  assert R["far"][1600] and not R["ok"][1600] and R["seen"][1600] and R["why"][1600] == 4 and not R["off"][1600]
  assert not R["far"][1000] and R["ok"][1000]                             # 1.75 m: measured
  # a value one step under the limit is a distance, the limit itself is not
  d["fcam_l"][1000], d["fcam_l"][1001] = -(f.FCAM_SAT_M - f.FCAM_LSB_M), -f.FCAM_SAT_M
  R = f._lane_side(d, "l")
  assert R["ok"][1000] and R["far"][1001]


@pytest.mark.parametrize("model", [None, 0.0])
@pytest.mark.parametrize("width,t_in", [(3.00, 0.6), (3.24, 0.6), (3.50, 0.6), (3.50, 1.5), (3.00, 1.5), (3.24, 1.5)])
def test_review_cases_report_the_closest_moment(width, t_in, model):
  for sg in (1, -1):
    drops = []
    E = f.corner_entries(_approach(width, t_in, sg=sg, model=model), drops=drops)
    assert len(E) == 1 and drops == []                                    # none dropped
    e = E[0]
    assert abs(e["inner"] - 0.20) <= 0.02 and e["j"] == 1600 and not e["inner_bound"]
    assert abs(e["inner_cons"] - 0.20) <= 0.02 and e["lost"] == dict(state=0, unread=0, jump=0) and e["disputed"] == 0
    assert e["model_at_min"] == ("none" if model is None else "agrees") and e["inner_agreed"] == pytest.approx(e["inner"])
    if width == 3.0:                                                      # 1.76 m to the far line: both measured
      assert e["w_src"] == "camera" and e["w"] == pytest.approx(3.0) and not e["outer_bound"] and e["far_rows"] == 0
      assert e["outer"] == pytest.approx(3.0 - 2 * HW - 0.20)
    else:
      assert e["far_rows"] > 0 and e["outer_bound"] and e["outer"] >= f.FCAM_SAT_M - HW - 1e-9
      # the width where the far line is on the limit: the model's where it has lines, else the camera's last one
      assert e["w_src"] == ("model" if model is not None else "held") and e["w"] == pytest.approx(width)


def test_saturated_far_line_is_a_bound_not_a_distance():
  d = _approach(3.5, 0.6)
  d["fcam_l"][:] = -f.FCAM_SAT_M                                          # the far line never under the limit, no model
  (e,) = f.corner_entries(d)
  assert e["inner"] == pytest.approx(0.20) and e["w_src"] == "at least" and e["outer_bound"]
  assert e["w"] == pytest.approx(HW + 0.20 + f.FCAM_SAT_M) and e["outer"] == pytest.approx(f.FCAM_SAT_M - HW)
  W, src = f.lane_width(d)
  assert (src == 4).all() and np.allclose(W, d["fcam_r"] + f.FCAM_SAT_M)
  # the model's narrower width cannot undercut what the limit allows
  d.update(ll_y_l=np.full(3000, -1.5), ll_y_r=np.full(3000, 1.5), ll_p_l=np.full(3000, 0.9), ll_p_r=np.full(3000, 0.9))
  W, src = f.lane_width(d)
  assert (src == 2).all() and W[1000] == pytest.approx(1.75 + f.FCAM_SAT_M)
  # an inner line that is itself on the limit all the way: the margin is a bound and says so
  d = _approach(3.5, 0.6)
  d["fcam_r"][:] = f.FCAM_SAT_M
  d["fcam_l"][:] = -1.2
  (e,) = f.corner_entries(d)
  assert e["inner_bound"] and e["inner"] == pytest.approx(f.FCAM_SAT_M - HW)
  # a far line the camera does not read and no other width: not an entry, and the reason is given
  d = _approach(3.5, 0.6)
  d["fcam_l"][:], d["fcam_ql"][:] = 0.0, 0
  drops = []
  assert f.corner_entries(d, drops=drops) == [] and [w for _, w in drops] == ["width"]
  d.update(ll_y_l=np.full(3000, -1.9), ll_y_r=d["fcam_r"].copy(), ll_p_l=np.full(3000, 0.9), ll_p_r=np.full(3000, 0.9))
  (e,) = f.corner_entries(d)                                              # ... with the model's lines it is one
  assert e["inner"] == pytest.approx(0.20) and e["w_src"] == "model"


def test_inner_line_that_jumps_is_not_the_minimum():
  d = _approach(3.5, 1.5)
  d["fcam_r"][1700:1710] = 0.60                                           # another line for 0.1 s: 34 cm inside the car
  (e,) = f.corner_entries(d)
  assert e["inner"] == pytest.approx(0.20) and e["j"] == 1600
  assert e["lost"]["jump"] >= 10 and e["inner_cons"] == pytest.approx(0.60 - HW)   # the smallest plausible keeps it
  R = f._lane_side(d, "r")
  assert not R["seen"][1700:1710].any() and (R["why"][1700:1710] == 2).all() and R["ok"][1600]
  # rows around the closest moment lost to a jump: the reported minimum is from the rows left and the count says so
  d = _approach(3.5, 1.5)
  d["fcam_r"][1595:1606] += 0.5
  (e,) = f.corner_entries(d)
  assert 0.30 < e["inner"] < 0.36 and e["lost"]["jump"] > 60              # (0.3 s on each side of a jump are left out)
  assert e["inner_cons"] < 0.23                                           # ... and the smallest plausible is from those rows
  # the camera goes to another marking and stays there (30 cm inside the car's side): not a margin until the model's line
  # confirms it or 3 s have passed; the smallest plausible carries it
  d = _approach(3.5, 1.5)
  d["fcam_r"][1560:1700] = 0.64
  (e,) = f.corner_entries(d)
  assert e["inner"] > 0.20 and e["j"] < 1560 and e["lost"]["jump"] >= 140 and e["inner_cons"] == pytest.approx(0.64 - HW)
  d.update(ll_y_l=np.full(3000, -1.75), ll_y_r=np.full(3000, 0.64), ll_p_l=np.full(3000, 0.9), ll_p_r=np.full(3000, 0.9))
  d["ll_y_r"][:1560] = d["fcam_r"][:1560]
  d["ll_y_r"][1700:] = d["fcam_r"][1700:]
  (e,) = f.corner_entries(d)                                              # the model has the line there too: measured
  assert e["inner"] == pytest.approx(0.64 - HW) and e["model_at_min"] == "agrees" and 1590 <= e["j"] < 1700
  # jumping all through the approach: the entry stays, read from the rows after it, and the smallest plausible is the camera's
  d = _approach(3.5, 1.5)
  d["fcam_r"][1400:1650:20] += 0.5
  (e,) = f.corner_entries(d)
  assert e["inner"] > 0.30 and e["lost"]["jump"] > 300 and e["inner_cons"] == pytest.approx(0.20, abs=0.005)
  # no row left to measure, or the line not read: not an entry, with the reason
  d["fcam_r"][1300:2000:20] += 0.5
  drops = []
  assert f.corner_entries(d, drops=drops) == [] and [w for _, w in drops] == ["inner line"]
  d = _approach(3.5, 1.5)
  d["fcam_qr"][1400:1700] = 1
  assert f.corner_entries(d, drops=drops) == [] and [w for _, w in drops] == ["inner line"] * 2


def test_inner_line_against_the_models_line():
  (e,) = f.corner_entries(_approach(3.5, 1.5, model=0.10))                # 10 cm apart: agreement
  assert e["inner"] == pytest.approx(0.20) and e["disputed"] == 0 and e["model_at_min"] == "agrees"
  d = _approach(3.5, 1.5, model=0.0)
  d["ll_y_r"][1580:1620] -= 0.25                                          # the model sees the line 25 cm nearer there
  (e,) = f.corner_entries(d)
  # the camera's row stays the measurement (the model is what steers, not the instrument) and the entry says it is disputed
  assert e["inner"] == pytest.approx(0.20) and e["j"] == 1600 and e["disputed"] == 40 and e["model_at_min"] == "differs"
  assert e["inner_agreed"] == pytest.approx(0.20 + 20 * 0.61 / 150, abs=0.006)   # the smallest one the two agree on
  assert e["inner_cons"] == pytest.approx(0.20 - 0.25, abs=0.01)          # the model's line at the closest row
  d["ll_p_r"][1580:1620] = 0.2                                            # a line the model does not believe says nothing
  (e,) = f.corner_entries(d)
  assert e["inner"] == pytest.approx(0.20) and e["disputed"] == 0 and e["inner_cons"] == pytest.approx(0.20) and e["model_at_min"] == "none"


def test_avoidance_move_with_a_line_on_the_limit():
  d, mv = _avoid(+0.8, 0.4)
  (r,), _ = f.avoidances(d, mv)
  assert r["moved"] == pytest.approx(40.0) and r["moved_by"] == "both lines"
  d["fcam_l"] = np.maximum(d["fcam_l"] - 0.3, -f.FCAM_SAT_M)              # 3.5 m lane: the left line on the limit from 0.125 m on
  d["fcam_r"] = d["fcam_r"] + 0.3
  (r,), _ = f.avoidances(d, mv)
  assert r["moved"] == pytest.approx(40.0) and r["moved_by"] == "right line"   # (the mean of the two would show 26 cm)


# ------------------------------------------------------------------ shares with the release off
def _shares(bit15, wh=0.4, k=3e-3):
  d = _drive(3000, k=k)
  i = np.arange(3000)
  d["cc_avoid_wh"] = np.where((i >= 1000) & (i < 1400), wh, 0.0)
  d["sf_ctl"][1000:1400] = (1 << 15) if bit15 else 0
  d["mz_flags"][1002:1402] = f.MZF_AVOID
  return d


def test_shares_published_with_the_release_off_are_counted_apart():
  d = _shares(False)
  h = f.inner_margin_shares(d)
  assert h["has_field"] and h["rows"] == 400 and h["on_bus_rows"] == 400 and len(h["ev"]) == 1
  e = h["ev"][0]
  assert e["dur"] == pytest.approx(4.0) and e["share"] == pytest.approx(0.4) and e["side"] == "outward" and e["on_bus"] == 1.0
  assert f.avoidances(d, f.bus_moves(d)) == ([], 0)                       # the avoidance episodes do not see it
  assert f.inner_margin_shares(_shares(False, wh=-0.4))["ev"][0]["side"] == "inward"
  assert f.inner_margin_shares(_shares(False, k=0.0))["ev"][0]["side"] == "straight"
  h = f.inner_margin_shares(_shares(True))                                # inside the release: the episodes of avoidances()
  assert h["rows"] == 0 and h["ev"] == [] and len(f.avoidances(_shares(True), f.bus_moves(_shares(True)))[0]) == 1
  d = _shares(False)
  d["tq_s"][900:990] = 200.0                                              # a hand in the second before: not an episode
  assert f.inner_margin_shares(d)["rows"] == 400 and [x["t"] for x in f.inner_margin_shares(d)["ev"]] == [pytest.approx(10.89)]
  d = _drive(3000, column=False)
  h = f.inner_margin_shares(d)
  assert not h["has_field"] and h["rows"] == 0


def test_p182_output_names_both(capsys):
  s = f.p182_drive(_shares(False))
  f.print_p182("x", s)
  out = capsys.readouterr().out
  assert "NOT in the episodes above" in out and "on 400 rows" in out and "outward 1" in out
  s = f.p182_drive({k: v for k, v in _approach(3.5, 0.6).items() if k != "cc_avoid_wh"})
  f.print_p182("x", s)
  out = capsys.readouterr().out
  assert "the archive has no cc_avoid_wh" in out and "inner line judged by itself" in out and "held 1" in out


# ------------------------------------------------------------------ route_extract v21: the MDPS angle the step had
N = 200


def _mdps_log(mdps=True, late=0.003):
  """carState every 10 ms; a 0xEA 'late' s BEFORE each carState (the CAN batch the state was built from), the angle
  turning at 100 deg/s"""
  msgs = []
  for i in range(N):
    t = T0 + i * 0.01
    if mdps and i >= 3:
      e, cn = ev(t - late, "can", 1)
      can_frames(cn, [frame("MDPS", 1, {"LKA_ANGLE_ACTIVE": 2, "STEERING_ANGLE": float(i)})])
      msgs.append(e)
    e, cs = ev(t, "carState"); cs.vEgo = 20.0; msgs.append(e)
  return msgs


def test_v21_held_angle_is_the_last_message_before_the_state():
  r = rx.extract(_mdps_log())
  assert rx.VERSION == 29 and int(r["version"]) == 29   # (Phase 205: v24; Phase 206: v25; Phase 210: v26; Phase 212: v27; Phase 214: v28)
  h, age, a = r["mdps_ang_hold"], r["mdps_ang_age"], r["mdps_ang"]
  assert h.shape == age.shape == (N,)
  assert np.isnan(h[:3]).all() and (age[:3] == -1).all()                  # before the first message
  assert np.allclose(h[3:], np.arange(3, N), atol=0.051)                  # the message itself (0.1 deg steps), not a mix
  assert np.allclose(age[3:], 3.0, atol=1e-3)
  # the interpolated column runs ahead of it by the wheel's move over the age of the message (3 ms of 100 deg/s)
  assert np.allclose((a - h)[3:-1], 0.3, atol=0.11) and a[-1] == pytest.approx(h[-1])
  # a message at the very time of the state counts as received
  r = rx.extract(_mdps_log(late=0.0))
  assert np.allclose(r["mdps_ang_age"][3:], 0.0, atol=1e-3) and np.allclose(r["mdps_ang_hold"][3:], r["mdps_ang"][3:])
  r = rx.extract(_mdps_log(mdps=False))                                   # a log without 0xEA
  assert np.isnan(r["mdps_ang_hold"]).all() and (r["mdps_ang_age"] == -1).all() and (r["mdps_ang"] == 0).all()


# ------------------------------------------------------------------ replay_cc: which angle is fed
def _moving(n=N * 3):
  """a drive whose wheel turns; mdps_ang runs 0.6 deg ahead of the held value"""
  d = _drive(n, wh=0.0)
  i = np.arange(n)
  d["ang"] = d["apply"] + 8.0 * np.sin(i / 40.0)
  d["rate"] = 20.0 * np.cos(i / 40.0)
  d["mdps_ang"] = d["ang"] + 0.6 * np.cos(i / 40.0)
  return d


def test_replay_without_the_column_is_the_stream_it_was(tmp_path):
  d = _moving()
  old = _save(tmp_path / "old.npz", d)
  R = rc.Route(old)
  assert R.mdps_col == "mdps_ang" and R.inputs(100, {})[0]["mdps_angle_2"] == pytest.approx(d["mdps_ang"][100])
  a = rc.run(old, ("head", "head2@interp"), full=True)
  s = json.loads(str(a["summ"]))
  assert s["mdps"] == "mdps_ang" and s["cfg"]["head"]["mdps"] == s["cfg"]["head2"]["mdps"] == "mdps_ang"
  assert np.array_equal(a["crc"][0], a["crc"][1]) and np.array_equal(a["sth"][0], a["sth"][1])
  b = rc.run(old, ("head",), full=True, mdps="interp")                    # every way of asking gives that stream
  assert np.array_equal(a["crc"][0], b["crc"][0]) and np.array_equal(a["sth"][0], b["sth"][0]) and np.array_equal(a["sw"][0], b["sw"][0])
  with pytest.raises(SystemExit, match="no mdps_ang_hold"):
    rc.run(old, ("head",), mdps="hold")
  with pytest.raises(SystemExit, match="--mdps"):
    rc.Route(old, "apply", "other")
  # a v21 archive replayed as before: 'interp', or the option on one configuration - the same stream as the old archive
  new = _save(tmp_path / "new.npz", dict(d, mdps_ang_hold=d["ang"].copy(), mdps_ang_age=np.full(len(d["T"]), 3.0), version=np.array(21)))
  c = rc.run(new, ("head", "was@interp"), full=True)
  assert np.array_equal(c["crc"][1], a["crc"][0]) and np.array_equal(c["sth"][1], a["sth"][0])
  e = rc.run(new, ("head",), full=True, mdps="interp")
  assert np.array_equal(e["crc"][0], a["crc"][0]) and json.loads(str(e["summ"]))["mdps"] == "mdps_ang"
  assert np.array_equal(e["sth"][0], a["sth"][0]) and np.array_equal(e["sw"][0], a["sw"][0]) and np.array_equal(e["sg"][0], a["sg"][0])


def test_replay_feeds_the_held_angle_where_the_archive_has_it(tmp_path):
  d = _moving()
  n = len(d["T"])
  new = _save(tmp_path / "new.npz", dict(d, mdps_ang_hold=d["ang"].copy(), mdps_ang_age=np.full(n, 3.0), version=np.array(21)))
  R = rc.Route(new)
  assert R.mdps_col == "mdps_ang_hold" and R.inputs(100, {})[0]["mdps_angle_2"] == pytest.approx(d["ang"][100])
  assert rc.Route(new, "apply", "interp").inputs(100, {})[0]["mdps_angle_2"] == pytest.approx(d["mdps_ang"][100])
  d2 = dict(d, mdps_ang_hold=np.where(np.arange(n) < 5, np.nan, d["ang"]), version=np.array(21))
  assert rc.Route(_save(tmp_path / "nan.npz", d2)).inputs(2, {})[0]["mdps_angle_2"] is None   # before the first message
  s = json.loads(str(rc.run(new, ("head", "was@interp"))["summ"]))
  assert s["mdps"] == "mdps_ang_hold" and s["cfg"]["head"]["mdps"] == "mdps_ang_hold" and s["cfg"]["was"]["mdps"] == "mdps_ang"
  assert rc.settings(dict(summ=np.array(json.dumps(s))))["mdps"] == "mdps_ang_hold"
  # held equal to interpolated (a standing wheel): the same bytes either way
  same = _save(tmp_path / "same.npz", dict(d, mdps_ang_hold=d["mdps_ang"].copy(), version=np.array(21)))
  q = rc.run(same, ("head", "was@interp"))
  assert np.array_equal(q["crc"][0], q["crc"][1]) and np.array_equal(q["sth"][0], q["sth"][1])
  with pytest.raises(SystemExit, match="unknown option"):
    rc.run(new, ("head@held",))
