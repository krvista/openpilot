"""t186: tools/i6nv3_bench/model_ab.py (driving-model A/B comparison). Synthetic npz routes with known lane positions:
right turn with the car inside, left turn with the car outside and one line crossing, straights with a known bias, a driver
grab, saturation / Turn Too Sharp, a corner re-wind and the same GPS track for both models (same-road cells).
Signs (as the census): k + = right turn, fo = -(fcam_l + fcam_r) / 2 + = right of centre, inside = sign(k) * fo."""
import importlib.util
import json
import warnings
import os

import numpy as np
import pytest

_spec = importlib.util.spec_from_file_location(
  "model_ab", os.path.join(os.path.dirname(__file__), "..", "tools", "i6nv3_bench", "model_ab.py"))
ab = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(ab)

N = 12000          # 120 s at 100 Hz
HALF = 1.25        # lane half width (m): centred margin 1.25 - 0.94 = 0.31 m
K = 4e-3           # R = 250 m (radius band 167-500), v = 50 km/h (speed band 30-56)


def synth(path, model="", ins_right=0.15, out_left=0.25, out_left_peak=0.35, straight_fo=0.05, rewind=True, grab=True,
          sat=True, model_src=None):
  T = np.arange(N) / 100.0
  v = np.full(N, 50.0)
  k = np.zeros(N); fo = np.full(N, straight_fo)
  right = (T >= 20) & (T < 50); left = (T >= 60) & (T < 90)
  k[right] = K; k[left] = -K
  # position changes 0.2 s before / after the curvature so the 0.5 s curvature mean never mixes the two
  fo[(T >= 19.8) & (T < 50.2)] = ins_right            # right turn: + (right of centre) = inside
  fo[(T >= 59.8) & (T < 90.2)] = out_left             # left turn:  + (right of centre) = outside
  fo[(T >= 75) & (T < 80)] = out_left_peak
  fo[(T >= 34) & (T < 36)] += 0.01                     # the inside peak mid-curve (events take k / v at the peak frame)
  fl = -HALF - fo; fr = HALF - fo
  vm = v / 3.6
  yaw = np.degrees(k * vm)                             # deg/s, sign of k
  ang = np.where(right, -20.0, np.where(left, 20.0, 0.0))   # + = left
  if rewind:   # into-corner wheel (right corner: -ang) unwinds 2 deg at 30-31 s and winds back at 31-32 s
    dip = np.interp(T, [29.5, 30.5, 31.5, 32.5], [0, 2.0, 2.0, 0])
    ang = ang + np.where(right, dip, 0.0)
  pressed = np.zeros(N, bool)
  if grab:
    pressed[(T >= 100) & (T < 101)] = True
  lat0, lon0 = 37.55, 127.05
  gps_lat = lat0 + np.cumsum(vm / 100.0) / 110540.0    # due north
  d = dict(T=T, v=v, a_ego=np.zeros(N), k_meas=k, k_model=k, k_ctrl=k, fcam_l=fl, fcam_r=fr,
           fcam_ql=np.full(N, 3), fcam_qr=np.full(N, 3), lat=np.ones(N, bool), lat_paused=np.zeros(N, bool),
           lfa_sym=np.zeros(N, np.int64), cb_lvl2=np.full(N, 2), mdps_active=np.full(N, 2), pressed=pressed,
           tq_s=np.where(pressed, 150.0, 0.0), lb=np.zeros(N, bool), rb=np.zeros(N, bool), lcs=np.zeros(N),
           hod=np.full(N, -1), cb_esa=np.zeros(N, np.int64), cruise=np.zeros(N, bool), gps_lat=gps_lat,
           gps_lon=np.full(N, lon0), rate=np.gradient(ang) * 100.0, ang=ang, yaw=yaw, ll_p_l=np.full(N, 0.9),
           ll_p_r=np.full(N, 0.6), version=np.array(13),
           events=np.array([(110.0, "steerSaturated")] if sat else [], dtype=object).reshape(-1, 2),
           alerts=np.array([(112.0, "Turn Too Sharp", "", "userPrompt")] if sat else [], dtype=object).reshape(-1, 4))
  if model is not None:
    d["model_name"] = np.array(model); d["model_src"] = np.array(model_src or ("param" if model else ""))
  np.savez(path, **d)
  return str(path)


@pytest.fixture(scope="module")
def pair(tmp_path_factory):
  d = tmp_path_factory.mktemp("ab")
  a = synth(d / "000000f1.npz", "MA")
  b = synth(d / "000000f2.npz", "MB", ins_right=0.05, out_left=0.0, out_left_peak=0.0, straight_fo=-0.03, rewind=False,
            grab=False, sat=False)
  md, js = str(d / "r.md"), str(d / "r.json")
  ab.main([a, b, "--boot", "20", "--out-md", md, "--out-json", js])
  return json.load(open(js)), open(md).read(), (a, b)


def test_groups_by_the_v13_model_field(pair):
  res, md, _ = pair
  assert set(res["groups"]) == {"MA", "MB"}
  assert [m["rid"] for m in res["groups"]["MA"]] == ["000000f1"] and res["groups"]["MA"][0]["model_src"] == "param"
  assert "A = MA" in md and "B = MB" in md


def test_inside_sign_and_mean(pair):
  t = pair[0]["tables"]["MA"]
  r = t["curve|off|ALL|R"]; l_ = t["curve|off|ALL|L"]
  assert r["mean_ins_cm"] == pytest.approx(15.0, abs=0.2)          # right turn, car right of centre = inside
  assert l_["mean_ins_cm"] == pytest.approx(-(25 * 25 + 35 * 5) / 30, abs=0.3)   # left turn, car right = outside
  a = t["curve|off|ALL"]
  assert a["min"] == pytest.approx(1.0, abs=0.02)
  assert a["mean_ins_cm"] == pytest.approx((30 * 15 - 25 * 25 - 5 * 35) / 60, abs=0.3)
  assert a["p90_ins_cm"] == pytest.approx(15.0, abs=0.2) and a["p10_ins_cm"] == pytest.approx(-25.0, abs=0.5)
  assert a["share_o10"] == pytest.approx(50.0, abs=1.0)
  # bands: v 50 -> 30-56, R 250 -> 167-500; the other bands are empty
  assert t["curve|off|ALL|v1"]["min"] == pytest.approx(a["min"]) and t["curve|off|ALL|v2"]["min"] == 0
  assert t["curve05|off|ALL|R2"]["min"] == pytest.approx(1.0, abs=0.02) and t["curve05|off|ALL|R0"]["min"] == 0
  assert t["curve05|off|ALL|R2"]["min"] + t["curve05|off|ALL|R3"]["min"] >= a["min"]   # 5e-4..2e-3 edges fall in R 500+
  assert t["curve|on|ALL"]["min"] == 0 and t["curve|off|ACC"]["min"] == 0 and t["curve|off|MADS"]["min"] == pytest.approx(a["min"])


def test_events_counted_once_with_the_right_side(pair):
  a = pair[0]["tables"]["MA"]["curve|off|ALL"]
  # left curve: outside 0.25 (0.35 for 5 s) -> one o10 / o20 event; outer margin 1.25 - 0.25 - 0.94 = 0.06 -> m30 / m15;
  # the 0.35 part: margin -0.04 -> one outer crossing. Right curve: inside 0.15 -> one i10 (no i20); inner margin 0.16 -> im30
  want = dict(o10=1, o20=1, m30=1, m15=1, m0=1, i10=1, i20=0, im30=1, im15=0, im0=0)
  assert {cn: a[f"{cn}_n"] for cn in want} == want
  assert pair[0]["tables"]["MA"]["curve|off|ALL|L"]["o10_n"] == 1 and pair[0]["tables"]["MA"]["curve|off|ALL|R"]["o10_n"] == 0
  assert pair[0]["tables"]["MA"]["curve|off|ALL|R"]["i10_n"] == 1
  assert a["o10_per_min"] == pytest.approx(1 / a["min"], rel=1e-6)
  b = pair[0]["tables"]["MB"]["curve|off|ALL"]
  assert b["o10_n"] == b["m30_n"] == b["m0_n"] == b["i10_n"] == 0 and b["im30_n"] == 1   # inner margin 0.26
  act = pair[0]["tables"]["MA"]["active|ALL"]
  assert act["x0_n"] == 1                                    # the crossing, any side


def test_straight_bias_spread_and_smoothness(pair):
  sa = pair[0]["tables"]["MA"]["straight|off"]; sb = pair[0]["tables"]["MB"]["straight|off"]
  assert sa["bias_cm"] == pytest.approx(5.0, abs=0.05) and sb["bias_cm"] == pytest.approx(-3.0, abs=0.05)   # + = right
  assert sa["spread_cm"] == pytest.approx(0.0, abs=0.05)
  assert sa["jerk_rms"] == pytest.approx(0.0, abs=1e-6) and np.isfinite(pair[0]["tables"]["MA"]["dyn|off"]["curve_jerk_rms"])


def test_grabs_saturation_lane_probability(pair):
  a = pair[0]["tables"]["MA"]["active|ALL"]; b = pair[0]["tables"]["MB"]["active|ALL"]
  assert a["grab_n"] == 1 and b["grab_n"] == 0
  assert a["grab_per_min"] == pytest.approx(1 / a["active_min"], rel=1e-6) and a["active_min"] == pytest.approx(2.0, abs=0.01)
  assert pair[0]["tables"]["MA"]["active|ALL|v1"]["grab_n"] == 1
  assert a["sat_n"] == 1 and a["tts_n"] == 1 and b["sat_n"] == b["tts_n"] == 0
  assert a["llp_mean"] == pytest.approx(0.6, abs=1e-6) and a["llp_both07"] == pytest.approx(0.0)
  # the 1 s press is hands-on (strict) straight driving
  assert pair[0]["tables"]["MA"]["straight|on"]["min"] == pytest.approx(1.0 / 60, abs=0.005)


def test_corner_rewinds(pair):
  a = pair[0]["tables"]["MA"]["corners"]; b = pair[0]["tables"]["MB"]["corners"]
  assert a["corners"] == 2 and b["corners"] == 2
  assert a["rw_per_corner"] == pytest.approx(0.5) and b["rw_per_corner"] == pytest.approx(0.0)
  x = np.r_[np.linspace(0, 5, 50), np.linspace(5, 3.5, 20), np.linspace(3.5, 5.5, 20)]
  assert len(ab.rewinds(x, 1.0)) == 1 and len(ab.rewinds(x, 2.0)) == 0
  assert len(ab.rewinds(np.linspace(0, 5, 50), 1.0)) == 0


def test_same_road_cells_and_paired_difference(pair):
  p = pair[0]["paired"]["curve hands-off"]
  assert p["cells"] >= 15                                    # both drove the same 1.7 km due north
  ta, tb = pair[0]["tables"]["MA"]["curve|off|ALL"], pair[0]["tables"]["MB"]["curve|off|ALL"]
  assert p["a"]["mean_ins_cm"] == pytest.approx(ta["mean_ins_cm"], abs=0.5)
  assert p["b"]["mean_ins_cm"] == pytest.approx(tb["mean_ins_cm"], abs=0.5) and tb["mean_ins_cm"] == pytest.approx(2.5, abs=0.2)
  assert p["diff"]["mean_ins_cm"] == pytest.approx(p["b"]["mean_ins_cm"] - p["a"]["mean_ins_cm"])
  assert p["diff"]["mean_ins_cm"] > 7.5                      # B sits less outside: B - A > 0
  assert p["events_a"]["o10_per_min"] == 1 and p["events_b"]["o10_per_min"] == 0
  lo, hi = p["diff_ci90"]["mean_ins_cm"]
  assert lo <= p["diff"]["mean_ins_cm"] + 1e-9 and hi >= p["diff"]["mean_ins_cm"] - 1e-9
  s = pair[0]["paired"]["straight hands-off"]
  assert s["diff"]["bias_cm"] == pytest.approx(-8.0, abs=0.1)


def test_gps_cells_need_a_moving_fix():
  n = 1000
  lat = np.full(n, 37.6); lon = np.full(n, 127.0); v = np.full(n, 50.0)
  assert (ab.gps_cells(lat, lon, v) == -1).all()            # no movement (before the first fix): no cell
  lat2 = 37.6 + np.cumsum(np.full(n, 50 / 3.6 / 100)) / 110540.0
  c = ab.gps_cells(lat2, lon, v)
  assert (c[150:850] >= 0).all() and set(c[150:850] % ab.HBINS) == {0}   # heading north -> sector 0
  c_e = ab.gps_cells(np.full(n, 37.6), 127.0 + np.cumsum(np.full(n, 50 / 3.6 / 100)) / (111320.0 * np.cos(np.radians(ab.LAT0))), v)
  assert set(c_e[150:850] % ab.HBINS) == {2}                 # east -> sector 2 (45-degree sectors)


def test_merged_runs_census_rule():
  m = np.zeros(400, bool); m[10:40] = True; m[60:90] = True; m[200:240] = True
  # 0.2 s gap merges (<= 0.3 s), the result 0.8 s >= 0.5 s; the lone 0.4 s run is dropped
  assert ab.merged_runs(m, 30, 50) == [(10, 90)]


def test_unknown_model_and_tags(tmp_path):
  a = synth(tmp_path / "000000f3.npz", None)
  b = synth(tmp_path / "000000f4.npz", "default", model_src="default")
  assert ab.load_route(a)["meta"]["model"] == "unknown"
  assert ab.load_route(a, {"000000f3": "CD210"})["meta"]["model"] == "CD210"
  bb = dict(np.load(b, allow_pickle=True)); bb["model_name"] = np.array(""); np.savez(b, **bb)
  assert ab.load_route(b)["meta"]["model"] == "default"
  res = ab.main([a, b, "--tag", "f3=X", "--boot", "0", "--out-md", str(tmp_path / "m.md"), "--out-json", str(tmp_path / "m.json")])
  assert set(res["groups"]) == {"X", "default"}
  with pytest.raises(SystemExit):
    ab.main([a, "--boot", "0", "--out-md", str(tmp_path / "m.md"), "--out-json", str(tmp_path / "m.json")])


def test_stock_capture_routes_are_skipped(tmp_path, capsys):
  s = synth(tmp_path / "0000009b.npz", "MA")
  b = synth(tmp_path / "000000f5.npz", "MB")
  with pytest.raises(SystemExit):
    ab.main([s, b, "--boot", "0", "--out-md", str(tmp_path / "m.md"), "--out-json", str(tmp_path / "m.json")])
  assert "factory LFA capture" in capsys.readouterr().err


def _outs(tmp_path):
  return ["--out-md", str(tmp_path / "m.md"), "--out-json", str(tmp_path / "m.json")]


def test_copies_duplicates_and_corrupt_files(tmp_path, capsys):
  a = synth(tmp_path / "000000b0.npz", "MA"); b = synth(tmp_path / "000000b1.npz", "MB")
  cp = tmp_path / "000000b0.v11.npz"; cp.write_bytes(open(a, "rb").read())          # an older-version copy of b0
  bad = tmp_path / "000000b2.npz"; bad.write_bytes(b"PK\x03\x04 not a zip")          # corrupt npz
  tr = tmp_path / "000000b1.truncated.npz"; tr.write_bytes(b"junk")
  res = ab.main([a, str(cp), b, str(bad), str(tr), "--boot", "0", *_outs(tmp_path)])
  err = capsys.readouterr().err
  assert [m["rid"] for m in res["groups"]["MA"]] == ["000000b0"] and [m["rid"] for m in res["groups"]["MB"]] == ["000000b1"]
  assert "skip " + str(cp) in err and "skip " + str(tr) in err and "skip 000000b2" in err
  sub = tmp_path / "dup"; sub.mkdir(); d2 = synth(sub / "000000b0.npz", "MA")
  with pytest.raises(SystemExit, match="given twice"):
    ab.main([a, d2, b, "--boot", "0", *_outs(tmp_path)])


def test_mixed_model_route_is_skipped_unless_tagged(tmp_path, capsys):
  a = synth(tmp_path / "000000e1.npz", "MA"); b = synth(tmp_path / "000000e2.npz", "MB")
  m = synth(tmp_path / "000000e3.npz", "MA")
  dd = dict(np.load(m, allow_pickle=True)); dd["models"] = np.array(["MA", "MB"]); np.savez(m, **dd)
  res = ab.main([a, b, m, "--boot", "0", *_outs(tmp_path)])
  assert "mixed models MA,MB" in capsys.readouterr().err
  assert [x["rid"] for x in res["groups"]["MA"]] == ["000000e1"]
  res = ab.main([a, b, m, "--tag", "e3=MB", "--boot", "0", *_outs(tmp_path)])
  assert sorted(x["rid"] for x in res["groups"]["MB"]) == ["000000e2", "000000e3"]
  assert res["groups"]["MB"][1]["models"] == ["MA", "MB"]
  assert "MA,MB" in open(tmp_path / "m.md").read()


def test_incompatible_selector_version_is_relabelled_default(tmp_path, capsys):
  a = synth(tmp_path / "000000e4.npz", "MA")
  dd = dict(np.load(a, allow_pickle=True)); dd["model_min_sel"] = np.array(17); dd["commit"] = np.array("06e4bce73")
  np.savez(a, **dd)
  notes = []
  assert ab.model_label(dict(np.load(a, allow_pickle=True)), "000000e4", {}, notes) == "default(CD210)"
  assert "minimumSelectorVersion 17 != REQUIRED_JSON_VERSION 18" in notes[0]
  dd["model_min_sel"] = np.array(18); np.savez(a, **dd)
  assert ab.load_route(a)["meta"]["model"] == "MA"
  dd["model_usbgpu"] = np.array("LM"); np.savez(a, **dd)
  assert any("USB GPU" in x for x in ab.load_route(a)["meta"]["model_notes"])


def test_default_label_resolves_the_build_default():
  assert ab.default_model_at("06e4bce73") == "CD210" and ab.default_label("06e4bce73") == "default(CD210)"
  assert ab.required_json_version_at("06e4bce73") == (18, True)
  assert ab.default_label("zzzzzzz") == "default@zzzzzzz" and ab.default_label("") == "default"
  assert ab.required_json_version_at("zzzzzzz") == (18, False)
  assert ab.model_label({"model_src": np.array("default"), "commit": np.array("06e4bce73")}, "x", {}) == "default(CD210)"


def test_no_gps_routes_pair_on_zero_cells(tmp_path):
  a = synth(tmp_path / "000000e5.npz", "MA"); b = synth(tmp_path / "000000e6.npz", "MB")
  for p in (a, b):
    dd = dict(np.load(p, allow_pickle=True)); del dd["gps_lat"], dd["gps_lon"], dd["cb_esa"]; np.savez(p, **dd)
  with warnings.catch_warnings():
    warnings.simplefilter("error", RuntimeWarning)
    lat = np.full(1000, np.nan); assert (ab.gps_cells(lat, lat, np.full(1000, 50.0)) == -1).all()
  res = ab.main([a, b, "--boot", "5", *_outs(tmp_path)])
  p = res["paired"]["curve hands-off"]
  assert p["cells"] == 0 and np.isnan(p["a"]["mean_ins_cm"]) and np.isnan(p["diff"]["mean_ins_cm"])
  assert res["paired"]["corners"]["cells"] == 0
  assert res["tables"]["MA"]["curve|off|ALL"]["mean_ins_cm"] == pytest.approx((30 * 15 - 25 * 25 - 5 * 35) / 60, abs=0.3)


def test_corners_match_on_any_common_cell():
  n, wa, wb = ab.corner_weights([[1, 2, 3], [9]], [[3, 4], [3], [7]])
  assert n == 1 and list(wa) == [1.0, 0.0] and list(wb) == [0.5, 0.5, 0.0]


def test_output_inside_the_tree_is_refused(tmp_path):
  a = synth(tmp_path / "000000e7.npz", "MA"); b = synth(tmp_path / "000000e8.npz", "MB")
  with pytest.raises(SystemExit, match="read-only tree"):
    ab.main([a, b, "--boot", "0", "--out-md", os.path.join(ab.TREE, "model_ab.md"), "--out-json", str(tmp_path / "m.json")])


def side_route(tmp_path, rid, left, right, turn=1, edit=None):
  path = synth(tmp_path / f"{rid}.npz", rid)
  d = dict(np.load(path, allow_pickle=True))
  d["fcam_l"][:] = left
  d["fcam_r"][:] = right
  d["v"][:] = 38.0
  d["k_meas"][:] = turn * 0.012
  if edit:
    edit(d)
  np.savez(path, **d)
  return ab.load_route(path)


@pytest.mark.parametrize("turn", [-1, 1])
@pytest.mark.parametrize("near_side", ["inner", "outer"])
def test_clipped_opposite_keeps_real_line_only(tmp_path, turn, near_side):
  right_near = (turn > 0) == (near_side == "inner")
  left, right = (-2.024837, 0.90) if right_near else (-0.90, 2.024837)
  r = side_route(tmp_path, "000000f5", left, right, turn)
  p = ab.Pool([r])
  t = ab.curve_block(p)
  far, prefix = ("outer", "im") if near_side == "inner" else ("inner", "m")
  assert t["min"] == 0 and np.isnan(t["mean_ins_cm"]) and t["i20_n"] == t["o20_n"] == 0
  assert t[f"{near_side}_min"] == 2 and t[f"{near_side}_opposite_sat_s"] == 120
  assert t[f"{far}_min"] == 0 and t[f"{prefix}15_pct"] == 100
  assert t[f"{prefix}15_s"] == 120 and t[f"{prefix}0_n"] == 1 and t[f"{prefix}15_per_min"] == 0.5
  assert np.isnan(t["m15_per_min" if prefix == "im" else "im15_per_min"])
  assert ab.active_block(p)["x0_n"] == 1
  assert ab.curve_block(p, "tight")[f"{prefix}15_s"] > 119
  assert ab.curve_block(p, "tight")[f"{prefix}15_n"] == 1


@pytest.mark.parametrize(("value", "quality"), [(0, 2), (-0.7, 3), (np.nan, 3), (np.inf, 3), (0.9, 1), (2.0, 3)])
def test_bad_right_line_no_phantom_crossings(tmp_path, value, quality):
  def edit(d):
    d["fcam_qr"][:] = quality
  p = ab.Pool([side_route(tmp_path, "000000f6", -1.6, value, edit=edit)])
  t = ab.curve_block(p)
  assert t["inner_min"] == t["min"] == 0 and np.isnan(t["im15_pct"])
  assert t["outer_min"] == 2 and t["im15_n"] == ab.active_block(p)["x0_n"] == 0
  assert t["outer_opposite_sat_s"] == (120 if value == 2.0 else 0)


def test_gap_peak_uses_valid_measured_margin(tmp_path):
  def edit(d):
    d["fcam_r"][2200:2280] = 1.0
    d["fcam_r"][2220:2240] = np.nan
    d["fcam_r"][2245] = 0.25    # invalid, more extreme than the real peak
    d["lat"][2245] = False
    d["fcam_r"][2260] = 0.97
  r = side_route(tmp_path, "000000f7", -2.02, 1.7, edit=edit)
  assert r["ev"]["i"][r["ev"]["name"] == "im15"].tolist() == [2260]
  assert ab.curve_block(ab.Pool([r]))["im15_s"] == pytest.approx(0.6)


def test_match_margins_without_shared_centres(tmp_path):
  def edit(d):
    d["fcam_qr"][0:6000] = 0  # loss in A only, including an entire half of the route
  a = side_route(tmp_path, "000000fa", -2.025, 1.00, edit=edit)
  b = side_route(tmp_path, "000000fb", -1.70, 1.40)
  res = ab.run([a], [b], "A", "B", boot=2)
  assert res["paired"]["curve hands-off"]["cells"] == 0
  assert res["paired"]["curve outer hands-off"]["cells"] == 0
  pair = res["paired"]["curve inner hands-off"]
  assert pair["cells"] > 5 and 0.9 < pair["exposure_a"] <= 1.0
  assert pair["events_a"]["im15_per_min"] == 1 and pair["events_b"]["im15_per_min"] == 0
  assert pair["diff"]["im15_pct"] == -100
  assert pair["diff_ci90"]["im15_pct"] == pytest.approx((-100, -100))
  assert res["paired"]["tight inner hands-off"]["diff"]["im15_pct"] == -100
  assert "inner <15 s" in ab.markdown(res, "A", "B")
