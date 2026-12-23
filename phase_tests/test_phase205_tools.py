"""Phase 205 tools (post-drive only, no car code): takeover_ledger.py, lane_opening_scan.py and the p205 tables of
first_drive_checks.py, on small synthetic archives. Each table's numbers are pinned; two archives of one drive count
once; an archive without the newer columns (factory lines, model lines, hands-on label, stage gains) still gives its
tables; the hands-on label changes no number but its own columns."""
import importlib.util
import os

import numpy as np
import pytest

BENCH = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "tools", "i6nv3_bench")


def _load(name, rel):
  spec = importlib.util.spec_from_file_location(name, os.path.join(BENCH, rel))
  m = importlib.util.module_from_spec(spec)
  spec.loader.exec_module(m)
  return m


tl = _load("takeover_ledger_p205", "takeover_ledger.py")
los = _load("lane_opening_scan_p205", "lane_opening_scan.py")
f = _load("first_drive_checks_p205", "first_drive_checks.py")
HW = tl.HALF_W


def _arch(n=6000, v=72.0, seed=None):
  """A drive of n rows at 100 Hz: op steering, message active at gain 1, no hand (torque 5), wheel = request = bus = 0,
  a 3.2 m lane read alike by the model (probability 0.9) and the factory camera (quality 3), heading north at v."""
  i = np.arange(n)
  z = np.zeros(n)
  d = dict(T=100.0 + 0.01 * i, v=np.full(n, v), tq_s=np.full(n, 5.0), pressed=z > 0, hand_flags=np.zeros(n, np.int64), lat=np.ones(n, bool),
           lb=z > 0, rb=z > 0, lcs=z.copy(), ang=z.copy(), mdps_ang2_hold=z.copy(), mdps_ang=z.copy(), k_meas=z.copy(), k_model=z.copy(),
           ll_y_l=np.full(n, -1.6), ll_y_r=np.full(n, 1.6), ll_p_l=np.full(n, 0.9), ll_p_r=np.full(n, 0.9),
           fcam_l=np.full(n, -1.6), fcam_r=np.full(n, 1.6), fcam_ql=np.full(n, 3), fcam_qr=np.full(n, 3),
           gain=np.ones(n), tx_step_gain=np.ones(n), tx_step_active=np.full(n, 2), tx_active=np.full(n, 2.0), tx_step_angle=z.copy(), wire=z.copy(),
           cc_used=z.copy(), apply=z.copy(), vid_seg=i // 1200, vid_idx=(i % 1200) // 5, hod=np.zeros(n, np.int64), sp_guard=np.zeros(n, np.int64),
           cc_fade=z.copy(), mz_flags=np.zeros(n, np.int64), pose_pitch=z.copy(), gps_lat=37.5 + i * (v / 360.0) / 110540.0, gps_lon=np.full(n, 127.0),
           version=np.array(22), commit=np.array("abcdef0123"))
  if seed is not None:                                                    # another drive: other first rows
    d["tq_s"] = d["tq_s"] + np.random.default_rng(seed).normal(0.0, 1.0, n)
  return d


def _hand(d, a=1100, flag=1150, end=1300):
  """A road shock at row 1000, then a hand: 130 from row a for 7 rows, a 6-row dip, 200 until 'end', the EPS flag from 'flag'."""
  d["tq_s"][1000:1004] = (-108.0, 315.0, 175.0, -178.0)
  d["tq_s"][a:a + 7] = 130.0
  d["tq_s"][a + 7:a + 13] = -20.0
  d["tq_s"][a + 13:end] = 200.0
  d["pressed"][flag:end] = True
  return d


# ------------------------------------------------------------------ takeover_ledger.py
def test_onset_is_timed_at_the_hand_not_at_the_shock():
  d = _hand(_arch())
  d["tx_step_gain"][1040:1045] = 0.0                                      # a gain cut 0.6 s before the hand
  d["hod"][1040:1300] = 2
  L = tl.ledger(d)
  assert [e["j"] for e in L["onsets"]] == [1100]                          # the shock at 1000 is no onset; the dip does not split the hand
  e = L["onsets"][0]
  assert e["t"] == pytest.approx(11.00) and e["cls"] == "other" and (e["seg"], e["frame"]) == (0, 220)
  assert e["flag_s"] == pytest.approx(0.50) and e["hand_s"] == 0.0 and e["dur"] == pytest.approx(2.00) and e["tq_peak"] == 200.0
  assert e["cut"] == pytest.approx((0.60, 0.0)) and e["gmin"] == 0.0 and e["gain"] == 1.0
  for b in (e["b3"], e["b1"], e["b0"]):
    assert b["v"] == 72.0 and b["mL"] == pytest.approx(1.6 - HW) and b["mR"] == pytest.approx(1.6 - HW) and b["fmL"] == pytest.approx(1.6 - HW)
  assert e["hod"] == 2 and e["hod_on"] == 0.0                             # the label 0.5 s before; off 2 s to 1 s before
  assert L["steer_s"] == 60.0 and L["free_s"] == pytest.approx(60.0 - 2.0)


def test_the_hands_on_label_is_a_column_only():
  a, b = _hand(_arch()), _hand(_arch())
  b["hod"][:] = 3
  c = {k: v for k, v in _hand(_arch()).items() if k != "hod"}
  A, B, C = tl.ledger(a), tl.ledger(b), tl.ledger(c)
  strip = lambda L: [{k: v for k, v in e.items() if k not in ("hod", "hod_on")} for e in L["onsets"]]   # noqa: E731
  assert strip(A) == strip(B) == strip(C) and A["stretches"] == B["stretches"] == C["stretches"] and A["free_s"] == B["free_s"] == C["free_s"]
  assert B["onsets"][0]["hod_on"] == 1.0 and C["onsets"][0]["hod"] == -1 and not C["has_hod"]
  assert los.scan(a)["events"] == los.scan(b)["events"] == []


@pytest.mark.parametrize("cls", ["low speed", "blinker", "line crossing", "turn", "other"])
def test_classes(cls):
  d = _hand(_arch(v=40.0))
  if cls == "low speed":
    d["v"][:] = 15.0
  elif cls == "blinker":
    d["lb"][1300:1400] = True
  elif cls == "line crossing":
    d["ll_y_l"][1300:1400] = -0.5                                         # 0.44 m under the car
  elif cls == "turn":
    d["ang"][1200:] = 30.0
  e = tl.ledger(d)["onsets"]
  assert len(e) == 1 and e[0]["cls"] == cls


def test_light_hold_is_no_onset_but_not_hands_free():
  d = _arch()
  d["tq_s"][2000:2100] = 80.0
  L = tl.ledger(d)
  assert L["onsets"] == [] and L["free_s"] == pytest.approx(59.0) and [(s["a"], s["b"]) for s in L["stretches"]] == [(0, 2000), (2100, 6000)]
  d["tq_s"][2100:2200] = 150.0                                            # the hold grows into a hand: the onset is the first touch
  e = tl.ledger(d)["onsets"]
  assert [x["j"] for x in e] == [2000] and e[0]["hand_s"] == pytest.approx(1.00) and np.isnan(e[0]["flag_s"])


def test_the_rims_own_drag_is_no_hand():
  d = _arch()
  i = np.arange(6000)
  d["ang"] = -0.1 * np.clip(i - 2000, 0, 200)                             # the motor turns the wheel right at 10 deg/s for 2 s
  d["tq_s"][2000:2200] = 110.0                                            # ... and the rim drags to the left
  L = tl.ledger(d)
  assert L["onsets"] == [] and L["free_s"] == 60.0
  d["tq_s"][2000:2200] = -110.0                                           # torque WITH the wheel's motion: a hand turning it
  assert [e["j"] for e in tl.ledger(d)["onsets"]] == [2000]
  d["tq_s"][2000:2200] = 200.0                                            # 150 and more against the motion: a hand that resists
  assert [e["j"] for e in tl.ledger(d)["onsets"]] == [2000]
  d["tq_s"][2000:2200] = 110.0
  d["ang"][:] = 0.0                                                       # the same torque on a wheel that stands: a hand
  assert [e["j"] for e in tl.ledger(d)["onsets"]] == [2000]


def test_no_onset_without_two_free_seconds_or_without_op_steering():
  d = _hand(_arch())
  d["tq_s"][1400:1500] = -300.0                                           # 1 s after the first episode: one manoeuvre
  d["tq_s"][1650:1750] = 300.0                                            # 1.5 s after it: a new episode, but not out of 2 free seconds
  assert [e["j"] for e in tl.ledger(d)["onsets"]] == [1100]
  d = _hand(_arch())
  d["lat"][900:1090] = False
  assert tl.ledger(d)["onsets"] == []


def test_the_count_under_the_catalogue_rule_is_printed_beside_the_ledgers(tmp_path, capsys):
  """The ledger takes a hand from 100; the 12-23 catalogue took it from 150 (or the press flag). Both counts are shown."""
  light = _arch(seed=2)
  light["tq_s"][2000:2030] = 120.0                                        # a hand of 120 for 0.3 s, no flag: an onset here, none there
  L = tl.ledger(light)
  assert [e["j"] for e in L["onsets"]] == [2000] and L["catalogue"] == 0 and tl.catalogue_onsets(light) == []
  d = _hand(_arch())
  assert len(tl.ledger(d)["onsets"]) == 1 and tl.ledger(d)["catalogue"] == 1
  assert tl.catalogue_onsets(d) == [1104]                                 # where the 0.2 s mean reaches 60 (the ledger: 1100, the first row at 100)
  shock = _hand(_arch())
  shock["tq_s"][1000:1004] = (-308.0, 315.0, 275.0, -378.0)               # a road shock 1 s before: no hand here, but it ends the catalogue's free time
  assert len(tl.ledger(shock)["onsets"]) == 1 and tl.ledger(shock)["catalogue"] == 0
  flag = _arch()
  flag["pressed"][3000:3050] = True                                       # a press flag alone is a hand under both rules
  assert len(tl.ledger(flag)["onsets"]) == 1 and tl.catalogue_onsets(flag) == [3000]
  off = _hand(_arch())
  off["lat"][900:1090] = False                                            # not out of op steering: none under either rule
  assert tl.ledger(off)["onsets"] == [] and tl.catalogue_onsets(off) == []
  assert tl.catalogue_onsets({k: (v[:15] if np.ndim(v) else v) for k, v in _hand(_arch()).items()}) == []   # an archive of a few rows
  for nm, x in (("0000aa.npz", d), ("0000cc.npz", light)):
    np.savez(tmp_path / nm, **x)
  tl.main([str(tmp_path / "0000aa.npz"), str(tmp_path / "0000cc.npz")])
  txt = capsys.readouterr().out
  assert "hand onsets out of hands-free 1 (by the rule of the 12-23 catalogue 1)" in txt
  assert "hand onsets out of hands-free 1 (by the rule of the 12-23 catalogue 0)" in txt
  assert "2 drives: op steering 0.0 h, hands-free 0.0 h, onsets 2 (by the rule of the 12-23 catalogue 1; not the same events" in txt


def test_stretch_margin_times_by_both_line_sources():
  d = _arch()
  d["ll_y_r"][3000:3300] = 1.04                                           # margin 0.10
  d["ll_y_r"][3300:3400] = 0.90                                           # margin -0.04
  d["fcam_r"][3000:3200] = 1.04
  d["rb"][3350:3400] = True                                               # blinker rows are not scored
  L = tl.ledger(d)
  assert len(L["stretches"]) == 1
  s = L["stretches"][0]
  assert s["m"]["u20"] == pytest.approx(3.5) and s["m"]["u0"] == pytest.approx(0.5) and s["m"]["low"] == pytest.approx(0.90 - HW)
  assert s["f"]["u20"] == pytest.approx(2.0) and s["f"]["u0"] == 0.0 and s["f"]["low"] == pytest.approx(1.04 - HW)
  m = tl.margin_times(tl.signals(d), 3100, 3350)                          # --span: a window whatever the hands did
  assert m["m"]["u20"] == pytest.approx(2.5) and m["m"]["u0"] == pytest.approx(0.5) and m["f"]["u20"] == pytest.approx(1.0)
  d["fcam_r"][3000:3200] = tl.FCAM_SAT_M                                  # a line on the signal's largest value is not a distance
  assert tl.ledger(d)["stretches"][0]["f"]["u20"] == 0.0


def test_two_archives_of_one_drive_count_once(tmp_path, capsys):
  d = _hand(_arch())
  other = _hand(_arch(seed=1), a=2100, flag=2150, end=2300)
  paths = []
  for nm, x in (("0000aa.npz", d), ("0000aa.v11.npz", dict(d, extra=np.zeros(3))), ("0000aa.cut.npz", {k: (v[:3000] if np.ndim(v) else v) for k, v in d.items()}),
                ("0000bb.npz", other)):
    np.savez(tmp_path / nm, **x)
    paths.append(str(tmp_path / nm))
  kept, dropped = tl.one_per_drive(paths)
  assert kept == [paths[0], paths[3]] and dropped == [paths[1], paths[2]]
  assert tl.one_per_drive(paths[::-1])[0] == [paths[3], paths[1]]         # equal length and version: the first given
  assert tl.one_per_drive(paths + paths[:2]) == (kept, dropped)           # a path given twice is taken once
  np.savez(tmp_path / "0000aa.v24.npz", **dict(d, version=np.array(24)))
  newer = str(tmp_path / "0000aa.v24.npz")
  assert tl.one_per_drive([paths[0], newer, paths[3]]) == ([newer, paths[3]], [paths[0]])   # equal length: the newer archive version
  out = tl.main(paths)
  assert sorted(out) == ["0000aa.npz", "0000bb.npz"] and sum(len(L["onsets"]) for L in out.values()) == 2
  txt = capsys.readouterr().out
  assert txt.count("not read:") == 2 and "2 drives: op steering 0.0 h, hands-free 0.0 h, onsets 2" in txt
  assert "not read: " + paths[1] + " (" in txt and "not read: " + paths[2] + " (" in txt   # the whole path, so two folders can be told apart
  assert sorted(los.main(paths)) == ["0000aa.npz", "0000bb.npz"]


def test_archive_without_the_newer_columns(tmp_path, capsys):
  drop = ("hand_flags", "mdps_ang2_hold", "fcam_l", "fcam_r", "fcam_ql", "fcam_qr", "tx_step_gain", "tx_step_active", "tx_step_angle", "cc_used",
          "vid_seg", "vid_idx", "hod", "ll_y_l", "ll_y_r", "ll_p_l", "ll_p_r", "lcs", "sp_guard", "cc_fade", "mz_flags", "pose_pitch", "k_model")
  d = {k: v for k, v in _hand(_arch()).items() if k not in drop}
  L = tl.ledger(d)
  e = L["onsets"][0]
  assert e["j"] == 1100 and (e["seg"], e["frame"], e["hod"]) == (-1, -1, -1) and np.isnan(e["b0"]["mL"]) and np.isnan(e["b0"]["fmL"]) and e["gain"] == 1.0
  assert not L["has_fcam"] and not L["has_model"] and L["stretches"][0]["m"]["rows"] == 0
  np.savez(tmp_path / "old.npz", **d)
  tl.main([str(tmp_path / "old.npz")])
  los.main([str(tmp_path / "old.npz")])
  s = f.p205([str(tmp_path / "old.npz")])["old.npz"]
  txt = capsys.readouterr().out
  assert "no factory-camera lines in this archive" in txt and "no model lane lines in this archive" in txt and "no pitch in this archive" in txt
  assert len(s["onsets"]) == 1 and s["calm"]["windows"] == 0 and s["cuts"]["cuts"] == [] and not s["cuts"]["staged"] and not s["crest"]["has_pitch"]


# ------------------------------------------------------------------ lane_opening_scan.py
def _opening(side="R", push=200.0, hand=2180):
  """The line of 'side' leaves by 0.8 m in 0.6 s from row 2000 while its probability falls to 0.5; the car moves 0.30 m
  toward the opening by row 2150 (0.25 m by the factory camera); the request steps 3 deg that way at 2030; a hand from
  row 'hand' (None: no hand), the flag 0.5 s later; the road bends toward the opening afterwards."""
  d = _arch()
  i = np.arange(len(d["T"]))
  out, car = 0.8 * np.clip((i - 2000) / 60.0, 0, 1), np.clip((i - 2000) / 150.0, 0, 1)
  sg = 1.0 if side == "R" else -1.0
  o, k = ("r", "l") if side == "R" else ("l", "r")
  d["ll_y_" + o] = sg * (1.6 + out)
  d["ll_p_" + o] = np.where(i >= 2000, 0.5, 0.9)
  d["ll_y_" + k] = -sg * (1.6 + 0.30 * car)
  d["fcam_" + k] = -sg * (1.6 + 0.25 * car)
  d["cc_used"][2030:] = -sg * 3.0
  d["k_meas"][2200:2500] = sg * 2e-3
  if hand is not None:
    d["tq_s"][hand:hand + 100] = push
    d["pressed"][hand + 50:hand + 100] = True
  return d


def test_opening_followed_by_a_hand_back():
  R = los.scan(_opening())
  assert len(R["events"]) == 1 and R["signalled"] == 0
  e = R["events"][0]
  assert e["i"] == 2027 and e["t0"] == pytest.approx(19.27) and e["side"] == "R" and e["what"] == "hand back"   # a push to the left
  assert e["hand_s"] == pytest.approx(2.53) and e["flag_s"] == pytest.approx(3.03)
  assert e["moved"] == pytest.approx(0.30) and e["moved_f"] == pytest.approx(0.25) and e["peak"] == pytest.approx(0.30)
  assert e["req"] == pytest.approx(3.0) and e["bend"] == pytest.approx(2.0) and e["p_keep"] == pytest.approx(0.9) and e["p_other"] == 0.5
  assert e["w0"] == pytest.approx(3.2) and e["w1"] == pytest.approx(3.2 + 0.8 + 0.30) and e["log"] is None and not R["logged"]
  assert (e["seg"], e["frame"], e["hod"]) == (1, 145, 0)


def test_opening_sides_and_what_followed():
  e = los.scan(_opening(push=-200.0))["events"][0]
  assert e["what"] == "hand with"                                          # pushing right, toward the opening
  e = los.scan(_opening(side="L", push=-200.0))["events"][0]
  assert e["side"] == "L" and e["what"] == "hand back" and e["moved"] == pytest.approx(0.30) and e["req"] == pytest.approx(3.0) and e["bend"] == pytest.approx(2.0)
  e = los.scan(_opening(hand=None))["events"][0]
  assert e["what"] == "none" and np.isnan(e["hand_s"]) and e["moved"] == pytest.approx(0.30) and e["moved_f"] == pytest.approx(0.25)
  d = _opening(hand=None)
  d["lb"][2400:2450] = True
  assert los.scan(d)["events"][0]["what"] == "blinker"


def test_what_is_not_an_opening():
  d = _opening()
  d["rb"][2100:2200] = True                                               # signalled: counted apart
  R = los.scan(d)
  assert R["events"] == [] and R["signalled"] == 1
  d = _opening()
  d["ll_p_l"][:] = 0.7                                                    # the kept line under 0.8
  assert los.scan(d)["events"] == []
  assert len(los.scan(d, keep_p=0.6)["events"]) == 1
  d = _opening()
  d["tq_s"][1950:2010] = 150.0                                            # a hand before the line left
  assert los.scan(d)["events"] == []
  d = _opening()
  d["ll_y_r"] = np.where(np.arange(6000) >= 2000, 1.9, 1.6)               # 0.3 m: under the growth asked for
  d["ll_y_l"][:] = -1.6
  assert los.scan(d)["events"] == [] and len(los.scan(d, depart_m=0.25)["events"]) == 1
  d = _arch()                                                             # the car changes lanes without a blinker: both lines move, the width stays
  car = np.clip((np.arange(6000) - 2000) / 100.0, 0, 1)
  d["ll_y_l"], d["ll_y_r"] = -1.6 - car, 1.6 - car
  assert los.scan(d)["events"] == []


def test_the_builds_own_opening_flag_is_read_where_logged():
  d = _opening()
  d["cc_lane_open"] = np.zeros(6000, np.int64)
  d["cc_lane_open"][2010:2100] = 2
  R = los.scan(d)
  assert R["logged"] and R["events"][0]["log"] is True and R["log_s"] == {"L": 0.0, "R": pytest.approx(0.9)}
  d["cc_lane_open"][2010:2100] = 1                                        # flagged, but to the other side
  assert los.scan(d)["events"][0]["log"] is False


# ------------------------------------------------------------------ first_drive_checks.py p205
def _opposed():
  """A hand of 150 (under the press thresholds) for 1 s against a bus 0.8 deg beyond SAS at gain 0.8; the MDPS angle
  sits 0.27 deg per 100 torque units from SAS (the column twist); then 400 with the press flag from row 1120. The
  10-row mean torque is at 100 from row 1002, so the opposed run is rows 1002-1099."""
  d = _arch()
  d["tq_s"][1000:1100] = 150.0
  d["tq_s"][1100:1200] = 400.0
  d["pressed"][1120:1200] = True
  d["mdps_ang2_hold"] = d["ang"] - 0.0027 * d["tq_s"]
  d["tx_step_angle"][1000:1100] = -0.8
  d["tx_step_gain"][1000:1100] = 0.8
  d["sp_guard"][1052:1101] = f.GF_HOLD_FREEZE                             # the freeze of steps 1050-1098
  d["cc_fade"][1002:1100] = 0.5
  return d


def test_opposed_hand_in_both_sensor_frames():
  o = f.opposed_hand(_opposed())
  assert o["twist"] == pytest.approx((0.0, 0.27), abs=1e-6)
  sas = o["frames"]["SAS"]
  assert (sas["runs"], sas["pressed_after"]) == (1, 1) and sas["s"] == pytest.approx(0.98) and sas["list"][0][:2] == (pytest.approx(10.02), pytest.approx(0.98))
  assert sas["freeze"] == pytest.approx(49 / 98) and sas["fade"] == pytest.approx(0.5) and sas["slow"] == 0.0
  # 0.8 deg by SAS is 0.8 - 0.27 x 1.5 = 0.395 deg by the MDPS angle: under the 0.5 deg of an opposed run
  assert list(o["frames"]) == ["SAS", "STEERING_ANGLE_2 (held)", "SAS less the twist"]
  assert o["frames"]["STEERING_ANGLE_2 (held)"]["runs"] == 0 and o["frames"]["SAS less the twist"]["runs"] == 0
  d = _opposed()
  d["v"][:] = 40.0
  d["pressed"][1050:1060] = True                                          # a press flag splits the run: 0.48 s + 0.40 s, neither 0.5 s
  assert f.opposed_hand(d)["frames"]["SAS"]["runs"] == 0
  d = {k: v for k, v in _opposed().items() if k != "mdps_ang2_hold"}
  d["mdps_ang"] = d["ang"] - 0.0027 * d["tq_s"]
  assert list(f.opposed_hand(d)["frames"]) == ["SAS", "MDPS angle (interpolated)", "SAS less the twist"]
  d.pop("mdps_ang")
  o = f.opposed_hand(d)
  assert list(o["frames"]) == ["SAS"] and o["twist"] is None


def test_press_onsets_lead_and_peak():
  r = f.press_onsets(_opposed())
  assert len(r) == 1
  e = r[0]
  assert e["i"] == 1120 and e["lead"] == pytest.approx(1.20)              # torque >= 100 of the flag's sign since row 1000
  assert e["peak_sas"] == pytest.approx(0.8 * 0.8) and e["peak_s2"] == pytest.approx(0.8 * (0.8 - 0.405))
  d = _opposed()
  d["pressed"][1250:1300] = True                                          # 0.5 s after the first flag ended: the same onset
  d["pressed"][3000:3050] = True                                          # a flag with no torque before it
  d["v"][4000:] = 10.0
  d["pressed"][4500:4550] = True                                          # under 20 km/h
  r = f.press_onsets(d)
  assert [x["i"] for x in r] == [1120, 3000] and r[1]["lead"] == 0.0 and r[1]["peak_sas"] == 0.0


def _calm():
  d = _arch(v=100.0)
  t = 0.01 * np.arange(6000)
  x = 0.1 * np.sin(2 * np.pi * 1.5 * t) + 0.05 * np.sin(2 * np.pi * 3.0 * t)
  d["v"][:2000] = d["v"][3600:] = 70.0
  d["cc_used"], d["tx_step_angle"], d["mdps_ang2_hold"], d["ang"] = x.copy(), x.copy(), 0.7 * x, 0.5 * x
  d["k_model"] = -0.1 * np.sin(2 * np.pi * 1.5 * t) / f.MODEL_DEG_PER_K
  return d


def test_straight_calm_bands():
  c = f.straight_calm(_calm())
  assert (c["windows"], c["dropped"], c["s"], c["v"]) == (13, 0, 16.0, 100.0)
  a12, a25 = 0.1 / np.sqrt(2), 0.05 / np.sqrt(2)
  for k, g in (("request", 1.0), ("bus", 1.0), ("MDPS angle", 0.7), ("SAS", 0.5)):
    assert c["rms"][k] == pytest.approx([g * a12, g * a25, g * np.hypot(a12, a25)], rel=2e-3)
  assert c["rms"]["model"] == pytest.approx([a12, 0.0, a12], rel=2e-3, abs=1e-4) and c["fit"] == pytest.approx(f.MODEL_DEG_PER_K, rel=1e-3)
  assert np.isnan(c["hod"]) is np.False_ and c["hod"] == 0.0
  d = _calm()
  d["pressed"][2500:2520] = True                                          # the four windows that hold the hand are left out
  c = f.straight_calm(d)
  assert (c["windows"], c["dropped"]) == (9, 4)
  d = _calm()
  d["tq_s"][2500:2502] = (150.0, -140.0)                                  # a two-row road shock is no hand
  c = f.straight_calm(d)
  assert (c["windows"], c["dropped"], c["shock_rows"]) == (13, 0, 2)
  d = _calm()
  d["v"][4000:5000] = 100.0
  for key in ("cc_used", "tx_step_angle"):
    d[key][3900:5100] += 2.0                                              # a bend at speed: the slow bus angle is 2 deg, not straight
  assert f.straight_calm(d)["windows"] == 13
  d = {k: v for k, v in _calm().items() if k != "k_model"}
  c = f.straight_calm(d)
  assert c["windows"] == 13 and np.isnan(c["rms"]["model"][2]) and np.isnan(c["fit"])


def test_bus_reversals():
  assert np.flatnonzero(f.bus_reversals(np.array([0.0, 0.1, 0.2, 0.1, 0.1, 0.0, 0.1, 0.1]))).tolist() == [3, 6]


def _cut(d, row, shock=127.0, low=0.0):
  d["tx_step_gain"][row:row + 25] = np.maximum(low, 0.04 * np.arange(25))
  d["tq_s"][row] = shock
  return d


def test_handsoff_gain_cuts_and_their_cause():
  d = _cut(_cut(_cut(_cut(_arch(), 1500), 3000), 4500), 5500)
  d["tq_s"][2960:2990] = 80.0                                             # relaxed only: under 90, not under 60
  d["pressed"][4470:4480] = True                                          # a press flag in the half second before: not hands-off
  d["tq_s"][5460:5490] = 95.0                                             # a hand of 95 before: not counted
  d["mz_flags"][1502] = f.MZF_HAND | f.MZF_PRETURN                        # flags of step 1500 (two rows late)
  g = f.handsoff_cuts(d)
  assert [(x["i"], x["strict"], x["rows"], x["g0"], x["low"], x["tq"]) for x in g["cuts"]] == [(1500, True, 25, 1.0, 0.0, 127.0), (3000, False, 25, 1.0, 0.0, 127.0)]
  assert [x["cause"] for x in g["cuts"]] == ["steps 182 / 183 marked", "no step marked (before the post-steps)"] and not g["staged"]
  assert g["hours"] == pytest.approx(6000 / 360000.0) and all(np.isnan(x["flag_s"]) for x in g["cuts"])
  d["mz_flags"][1502] = f.MZF_HAND
  assert f.handsoff_cuts(d)["cuts"][0]["cause"] == "shift or catch-up step marked"
  d["pressed"][1530:1560] = True                                          # a flag 0.3 s after the cut: the start of a grab
  assert f.handsoff_cuts(d)["cuts"][0]["flag_s"] == pytest.approx(0.30)
  # a v24 archive: the stage gains (two rows late) say where in the chain the gain fell
  for k in ("sp_gain_own", "sp_gain_shift", "sp_gain_last", "sp_gain_sent"):
    d[k] = np.r_[1.0, 1.0, d["tx_step_gain"][:-2]] if k == "sp_gain_sent" else np.ones(6000)
  d["sp_gain_own"][3002] = d["sp_gain_shift"][3002] = d["sp_gain_last"][3002] = 0.0
  d["sp_gain_why"] = np.zeros(6000, np.int64)
  d["sp_gain_why"][1502] = (1 << 0) | (1 << 9)
  d["sp_gain_why"][3002] = 1 << 4
  g = f.handsoff_cuts(d)
  assert g["staged"] and [x["cause"] for x in g["cuts"]] == ["the two last steps [last step: across a wheel sensor, last step holds]",
                                                             "the controller's own (before the post-steps) [Phase 107 / 120 ratio]"]
  d = _cut(_arch(), 1500, low=0.80)                                       # a fall of 0.20: under the 0.25 of a cut
  assert f.handsoff_cuts(d)["cuts"] == []
  # two stages fall on the lowest row (1.000 / 0.816 / 0.816 / 0.000): the cause is the stage that took the most
  d = _arch()
  d["tx_step_gain"][1500], d["tx_step_gain"][1501], d["tq_s"][1500] = 0.776, 0.0, 127.0
  d["tx_step_gain"][1502:1527] = 0.04 * np.arange(25)
  for k in ("sp_gain_own", "sp_gain_shift", "sp_gain_last", "sp_gain_sent"):
    d[k] = np.r_[1.0, 1.0, d["tx_step_gain"][:-2]] if k == "sp_gain_sent" else np.ones(6000)
  d["sp_gain_shift"][1502] = d["sp_gain_last"][1502] = 0.776
  d["sp_gain_shift"][1503] = d["sp_gain_last"][1503] = 0.816
  d["sp_gain_why"] = np.zeros(6000, np.int64)
  d["sp_gain_why"][1502], d["sp_gain_why"][1503] = 1 << 5, (1 << 1) | (1 << 5) | (1 << 9)
  g = f.handsoff_cuts(d)["cuts"]
  assert [(x["i"], x["g0"], x["low"]) for x in g] == [(1500, 1.0, 0.0)]
  assert g[0]["cause"] == "the two last steps [last step: on a sensor's count, zero-offset step, last step holds]"
  d["sp_gain_shift"][1503] = d["sp_gain_last"][1503] = 0.4                # ... and here the shift step took 0.6, the last steps 0.4
  d["sp_gain_why"][1503] |= (1 << 14) | (1 << 16)                         # no set flag is dropped: bit 14 has its name, an unknown one its number
  assert f.handsoff_cuts(d)["cuts"][0]["cause"] == ("zero-offset / catch-up step [last step: on a sensor's count, zero-offset step, last step holds, "
                                                    "Phase 176 lift, bit 16]")
  # Phase 204: the count-form freeze's cap is the last min, after the two last steps. A fall to the gain sent on a row
  # with its bit (15) is that freeze's, not those steps' (here the three places before stand at 1.0 and the cap takes all)
  d = _cut(_arch(), 1500)
  for k in ("sp_gain_own", "sp_gain_shift", "sp_gain_last", "sp_gain_sent"):
    d[k] = np.r_[1.0, 1.0, d["tx_step_gain"][:-2]] if k == "sp_gain_sent" else np.ones(6000)
  d["sp_gain_why"] = np.zeros(6000, np.int64)
  d["sp_gain_why"][1502] = f.GC_HOLD_COUNTS
  assert f.handsoff_cuts(d)["cuts"][0]["cause"] == "the count-form freeze [count-form freeze]"
  d["sp_gain_why"][1502] = f.GC_HOLD_COUNTS | (1 << 9) | (1 << 2)         # ... also below a cut of the last step: the gain sent is the cap
  assert f.handsoff_cuts(d)["cuts"][0]["cause"] == "the count-form freeze [last step: force ratio, last step holds, count-form freeze]"
  d["sp_gain_why"][1502] = (1 << 9) | (1 << 2)                            # without the bit: the two last steps, as before
  assert f.handsoff_cuts(d)["cuts"][0]["cause"] == "the two last steps [last step: force ratio, last step holds]"
  d["sp_gain_why"][1502] = f.GC_HOLD_COUNTS | (1 << 5)                    # the bit, but an earlier stage took the most (0.7 against 0.3)
  d["sp_gain_shift"][1502] = d["sp_gain_last"][1502] = 0.3
  assert f.handsoff_cuts(d)["cuts"][0]["cause"] == "zero-offset / catch-up step [zero-offset step, count-form freeze]"
  # Phase 203: the pull-away cut runs after the two last steps and before that cap; its mark is mz_flags bit 4 (the cause
  # word has no free bit). A fall to the gain sent on a row with it is that cut's - also below a cut of the last step
  # (the gain sent is what the pull-away cut gave) - and the mark is printed with the flags
  d = _cut(_arch(), 1500)
  for k in ("sp_gain_own", "sp_gain_shift", "sp_gain_last", "sp_gain_sent"):
    d[k] = np.r_[1.0, 1.0, d["tx_step_gain"][:-2]] if k == "sp_gain_sent" else np.ones(6000)
  d["sp_gain_why"] = np.zeros(6000, np.int64)
  d["mz_flags"][1502] = f.MZF_PULL
  assert f.MZF_PULL == 1 << 4 and f.handsoff_cuts(d)["cuts"][0]["cause"] == "the pull-away cut [pull-away cut]"
  d["sp_gain_why"][1502] = (1 << 9) | (1 << 2)
  assert f.handsoff_cuts(d)["cuts"][0]["cause"] == "the pull-away cut [last step: force ratio, last step holds, pull-away cut]"
  d["sp_gain_why"][1502] = f.GC_HOLD_COUNTS                               # both lowered it: the gain sent is the cap (the last min)
  assert f.handsoff_cuts(d)["cuts"][0]["cause"] == "the count-form freeze [count-form freeze, pull-away cut]"
  d["sp_gain_why"][1502] = 1 << 5                                         # the mark, but an earlier stage took the most
  d["sp_gain_shift"][1502] = d["sp_gain_last"][1502] = 0.3
  assert f.handsoff_cuts(d)["cuts"][0]["cause"] == "zero-offset / catch-up step [zero-offset step, pull-away cut]"
  d["mz_flags"][1502] = 0                                                 # without the mark: as before
  d["sp_gain_why"][1502], d["sp_gain_shift"][1502], d["sp_gain_last"][1502] = (1 << 9) | (1 << 2), 1.0, 1.0
  assert f.handsoff_cuts(d)["cuts"][0]["cause"] == "the two last steps [last step: force ratio, last step holds]"
  # ... and an archive without the stage gains: the mark only
  d = _cut(_arch(), 1500)
  d["mz_flags"][1502] = f.MZF_PULL
  assert f.handsoff_cuts(d)["cuts"][0]["cause"] == "pull-away cut marked"
  d["mz_flags"][1502] = f.MZF_PULL | f.MZF_HAND | f.MZF_PRETURN
  assert f.handsoff_cuts(d)["cuts"][0]["cause"] == "steps 182 / 183 marked, pull-away cut marked"


def test_cause_flag_names_in_bit_order():
  assert len(f.GC_NAMES) == 16 and f.GC_NAMES[14] == "Phase 176 lift" and f.GC_NAMES[4] == "Phase 107 / 120 ratio"
  assert f.GC_NAMES[15] == "count-form freeze" and f.GC_HOLD_COUNTS == 1 << 15                      # Phase 204: the word's last bit
  assert f.gc_names(0) == [] and f.gc_names(0xFFFF) == list(f.GC_NAMES)
  assert f.gc_names((1 << 6) | (1 << 13) | (1 << 15)) == ["catch-up step", "Phase 172 passive", "count-form freeze"]
  assert f.gc_names((1 << 6) | (1 << 16)) == ["catch-up step", "bit 16"]                             # a bit beyond the table: its number
  d = _cut(_arch(v=10.0), 1500)
  assert f.handsoff_cuts(d)["cuts"] == []


def _release():
  """The EPS flag with 300 of torque for 1 s, then the hand lets go at row 2100: the wheel runs from the request (5 deg)
  to 0 in 0.3 s, 28 passive rows, the bus climbs back 0.1 deg a row, the wheel is back by row 2260."""
  d = _arch()
  i = np.arange(6000)
  d["pressed"][2000:2100] = True
  d["tq_s"][2000:2100] = 300.0
  d["cc_used"][:] = 5.0
  d["ang"] = np.where(i < 2100, 5.0, np.where(i < 2130, 5.0 - (i - 2100) / 6.0, np.where(i < 2160, 0.0, np.minimum(5.0, 0.05 * (i - 2160)))))
  d["tx_step_active"][2100:2128] = 1
  d["tx_step_angle"] = np.where(i < 2128, d["ang"], np.minimum(5.0, 0.1 * (i - 2128)))
  d["fcam_r"][2200:2220] = 1.0
  d["ll_y_r"][2200:2220] = 1.04
  return d


def test_release_table():
  R = f.releases(_release())
  assert len(R["releases"]) == 1 and R["active_min"] == pytest.approx((6000 - 28) / 6000.0)
  x = R["releases"][0]
  assert x["i"] == 2100 and (x["wheel"], x["req"], x["run"], x["passive"]) == (5.0, 5.0, 5.0, 28)
  assert x["t_bus"] == pytest.approx(0.73) and x["t_wheel"] == pytest.approx(1.40)
  assert x["margin_f"] == pytest.approx(1.0 - HW) and x["margin_m"] == pytest.approx(1.04 - HW)
  d = _release()
  d["fcam_ql"][2150] = 1                                                  # the camera not readable throughout: the model's margin only
  x = f.releases(d)["releases"][0]
  assert np.isnan(x["margin_f"]) and x["margin_m"] == pytest.approx(1.04 - HW)
  for key, a, b, val in (("lb", 2050, 2060, True), ("v", 0, 6000, 25.0), ("lat", 2200, 2210, False), ("tq_s", 2110, 2170, 120.0)):
    d = _release()
    d[key][a:b] = val
    assert f.releases(d)["releases"] == [], key                           # a blinker, under 30 km/h, op off afterwards, no 40 quiet rows


def _crest():
  """The road falls away for 2 s (pitch -1 deg/s, rows 3000-3200): there the model reads the lane 0.3 m narrow and the
  right line 4 cm under the car, the factory camera reads 3.2 m and 0.31 m of margin."""
  d = _arch()
  i = np.arange(6000)
  d["pose_pitch"] = np.radians(-0.01 * np.clip(i - 3000, 0, 200))
  d["ll_y_l"][3000:3200], d["ll_y_r"][3000:3200] = -2.0, 0.90
  d["fcam_l"][3000:3200], d["fcam_r"][3000:3200] = -1.95, 1.25
  return d


def test_crest_aware_margins():
  c = f.crest_margins(_crest())
  x = c["classes"]["crest"]
  assert x["s"] == pytest.approx(1.81, abs=0.03) and x["dw"] == pytest.approx(-0.30) and x["m20"] == x["m0"] == x["s"] and x["f20"] == x["f0"] == 0.0
  assert c["classes"]["sag"]["s"] == 0.0 and c["classes"]["flat"]["m20"] == 0.0 and c["classes"]["flat"]["s"] == pytest.approx(56.6, abs=0.1)
  assert c["model"]["u20"] == pytest.approx(2.0) and c["model"]["u0"] == pytest.approx(2.0)
  assert c["aware"]["swapped_s"] == x["s"] and c["aware"]["u20"] == pytest.approx(2.0 - x["s"]) and c["aware"]["u0"] == pytest.approx(2.0 - x["s"])
  d = _crest()
  d["fcam_ql"][3000:3200] = 1                                             # the camera not readable there: the model's margin stays
  c = f.crest_margins(d)
  assert c["aware"]["swapped_s"] == 0.0 and c["aware"]["u0"] == pytest.approx(2.0) and c["classes"]["crest"]["s"] == 0.0
  d = _crest()
  d["pose_pitch"] = -d["pose_pitch"]                                      # a sag is scored by the camera as well
  c = f.crest_margins(d)
  assert c["classes"]["sag"]["s"] == pytest.approx(1.81, abs=0.03) and c["classes"]["crest"]["s"] == 0.0 and c["aware"]["u0"] == pytest.approx(0.19, abs=0.03)
  d = {k: v for k, v in _crest().items() if k != "pose_pitch"}
  d["cc_pitch_d1s"] = np.where((np.arange(6000) >= 3100) & (np.arange(6000) < 3250), -1.0, 0.0)   # a v24 log's own pitch change: now less 1 s ago
  assert f.crest_margins(d)["classes"]["crest"]["s"] == pytest.approx(1.50)                         # ... is read 0.5 s later: rows 3050-3200


def test_the_logged_pitch_change_gives_the_crest_of_the_pose():
  """One pitch ramp through both sources: the calibrated pitch (centred change), and the logged field (the pitch now
  less 1 s ago in 0.05 deg steps) read 0.5 s later. The crest rows are the same within 5 rows at either end."""
  d = _crest()
  p = np.degrees(d["pose_pitch"])
  a = np.flatnonzero(f.pitch_change(d) <= -f.CREST_DEG)
  log = dict({k: v for k, v in d.items() if k != "pose_pitch"}, cc_pitch_d1s=np.r_[np.zeros(100), np.round((p[100:] - p[:-100]) / 0.05) * 0.05])
  x = f.pitch_change(log)
  b = np.flatnonzero(x <= -f.CREST_DEG)
  assert len(a) > 150 and (np.diff(a) == 1).all() and (np.diff(b) == 1).all()
  assert abs(int(a[0]) - int(b[0])) <= 5 and abs(int(a[-1]) - int(b[-1])) <= 5
  assert np.isnan(x[-50:]).all() and np.isfinite(x[:-50]).all()            # the last 0.5 s has no later row to read
  assert np.isnan(f.pitch_change({k: v for k, v in d.items() if k != "pose_pitch"})).all()   # neither source: no pitch


def _bend(start_m=0.0, east_m=0.0, south=False):
  """North (or south) along one road at 72 km/h (0.2 m a row) from start_m; a right bend where the drive is 660-700 m up."""
  d = _arch()
  y = start_m + 0.2 * np.arange(6000) * (-1.0 if south else 1.0)
  d["gps_lat"] = 37.5 + y / 110540.0
  d["gps_lon"] = np.full(6000, 127.0 + east_m / (111320.0 * np.cos(np.radians(37.5))))
  bend = (y >= 660.0) & (y < 700.0)
  d["k_meas"] = np.where(bend, 3e-3, 0.0)
  return d, bend


def test_fixed_places_match_by_position():
  ref, _ = _bend()
  place = f.place_ref(ref, 34.0)                                          # the reference pass: row 3400, 680 m up
  assert place["stats"]["turn"] == "right" and place["stats"]["k"] == pytest.approx(3.0) and (place["stats"]["a"], place["stats"]["b"]) == (3000, 3800)
  d, bend = _bend(start_m=-80.0, east_m=3.0)
  d["ll_y_r"][bend], d["fcam_r"][bend] = 1.04, 1.20
  d["tq_s"][3700:3720] = 250.0
  d["tx_step_gain"][3700:3720] = 0.6
  P = f.place_passes(d, place)
  assert len(P) == 1
  q = P[0]
  assert q["t_mid"] == pytest.approx(38.0) and q["off_m"] == pytest.approx(3.0, abs=0.01) and (q["a"], q["b"]) == (3400, 4200) and q["t"] == pytest.approx(34.0)
  assert q["turn"] == "right" and q["k"] == pytest.approx(3.0) and q["v"] == 72.0
  assert q["inner_m"] == pytest.approx(1.04 - HW) and q["u20_m"] == pytest.approx(2.0) and q["inner_f"] == pytest.approx(1.20 - HW) and q["u20_f"] == 0.0
  assert (q["press"], q["tq"], q["gain"], q["gap"]) == (0.0, 250.0, 0.6, 0.0)
  assert f.place_passes(_bend(start_m=1400.0, south=True)[0], place) == []   # the same road the other way
  assert f.place_passes(_bend(east_m=60.0)[0], place) == []                  # 60 m beside it
  assert f.place_passes(_bend(start_m=900.0)[0], place) == []                # starts beyond the place
  no_gps = dict(ref, gps_lat=np.zeros(6000))
  assert f.place_ref(no_gps, 34.0) is None and f.place_passes(no_gps, place) == []
  assert f.place_ref(ref, 2.0) is None                                       # the reference span leaves the archive


def _no_label(x):
  """a result without the hands-on label's own fields"""
  if isinstance(x, dict):
    return {k: _no_label(v) for k, v in x.items() if k not in ("hod", "hod_on", "has_hod")}
  return [_no_label(v) for v in x] if isinstance(x, (list, tuple)) else x


def test_the_hands_on_label_changes_no_number_of_the_scan_or_the_tables():
  place = f.place_ref(_bend()[0], 34.0)
  for make in (_opening, _opposed, _calm, _release, _crest, lambda: _cut(_arch(), 1500), lambda: _bend(start_m=-80.0)[0]):
    a, b = make(), make()
    b["hod"][:] = 3
    c = {k: v for k, v in make().items() if k != "hod"}
    assert repr(_no_label(los.scan(a))) == repr(_no_label(los.scan(b))) == repr(_no_label(los.scan(c)))
    assert repr(_no_label(f.p205_drive(a, [place]))) == repr(_no_label(f.p205_drive(b, [place]))) == repr(_no_label(f.p205_drive(c, [place])))
  assert los.scan(_opening())["events"][0]["hod"] == 0 and f.p205_drive(_calm())["calm"]["hod"] == 0.0


def test_p205_prints_every_table(tmp_path, capsys):
  d = _cut(_release(), 4000)
  d["gps_lat"], d["gps_lon"] = _bend(start_m=-80.0)[0]["gps_lat"], np.full(6000, 127.0)
  np.savez(tmp_path / "ref.npz", **_bend()[0])
  np.savez(tmp_path / "new.npz", **d)
  out = f.main(["p205", str(tmp_path / "new.npz"), "--place", str(tmp_path / "ref.npz"), "34", "--place", str(tmp_path / "ref.npz"), "2"])
  s = out["new.npz"]
  txt = capsys.readouterr().out
  for head in (" (a) opposed hand", " (b) straight calm", " (c) hands-off gain cuts", " (d) releases: 1 in", " (e) crest-aware lane margins", " (f) fixed places"):
    assert head in txt
  assert "place at 2 s of ref.npz: no position there, left out" in txt and len(s["places"]) == 1 and len(s["places"][0][1]) == 1
  assert len(s["cuts"]["cuts"]) == 1 and len(s["releases"]["releases"]) == 1 and len(s["onsets"]) == 1
  assert "HOD" in txt and "/home" not in txt
