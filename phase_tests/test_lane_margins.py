"""Factory lane limits in the model comparison and the first-drive lane report."""
import numpy as np
import pytest

from phase_tests.test_phase178 import _load

ab = _load("model_ab_margin", "model_ab.py")
fd = _load("first_drive_margin", "first_drive_checks.py")


def _drive(k=0.004, n=1000):
  t = np.arange(n) / 100
  z = np.zeros(n)
  return dict(T=t, v=z + 50, k_meas=z + k, k_model=z + k, fcam_l=z - 1.7, fcam_r=z + 1.7, fcam_ql=z + 3, fcam_qr=z + 3,
              lat=z == 0, lfa_sym=z, cb_lvl2=z + 2, mdps_active=z + 2, tq_s=z, lb=z > 0, rb=z > 0, lcs=z,
              pressed=z > 0, a_ego=z, rate=z, ang=z, wire=z, gain=z + 1, cruise=z > 0,
              gps_lat=37.55 + t * 50 / 3.6 / 110540, gps_lon=z + 127.05)


def _read(d, monkeypatch):
  with monkeypatch.context() as patch:
    patch.setattr(ab, "_HOLD", False)
    patch.setattr(np, "load", lambda *a, **kw: d)
    return ab.load_route("000000f4.npz")


@pytest.mark.parametrize("k,near,far", [(0.004, "fcam_r", "fcam_l"), (-0.004, "fcam_l", "fcam_r")])
def test_clipped_far_line_counts_only_toward_margin(monkeypatch, k, near, far):
  d = _drive(k)
  sign = np.sign(k)
  d[far][300:700] = -sign * fd.FCAM_SAT_M
  d[near][300:700] = sign * 1.14
  a = _read(d, monkeypatch)
  b = ab.curve_block(ab.Pool([a]))
  assert b["im30_n"] == 1 and b["im15_n"] == b["m30_n"] == b["i10_n"] == 0
  assert b["margin_min"] == pytest.approx(10 / 60)
  assert b["im30_per_min"] == pytest.approx(6)
  assert b["min"] == pytest.approx(6 / 60) and b["mean_ins_cm"] == pytest.approx(0)
  s = fd.lane_stats(d)
  key = ("R" if k > 0 else "L") + "_mid_30"
  assert s["tab"][key][1] == 400 and s["pos_n"][key] == s["tab"][key][0] - 400
  assert s["tab"][key][4] == 0 and s["episodes"][0]["outer_bound"]


def test_crossing_peak_ignores_gap_and_uses_smallest_valid_clearance(monkeypatch):
  d = _drive()
  d["fcam_r"][:] = fd.FCAM_SAT_M
  d["fcam_l"][300:500] = -0.90
  d["fcam_l"][350:355] = -0.60
  d["fcam_ql"][350:355] = 0
  d["fcam_l"][420] = -0.82
  a = _read(d, monkeypatch)
  for name in ("m0", "m15", "m30", "x0"):
    assert a["ev"]["i"][a["ev"]["name"] == name].tolist() == [420]


def test_margin_pairing_uses_its_own_common_cells(monkeypatch):
  d = _drive()
  d["fcam_l"][:] = -fd.FCAM_SAT_M
  d["fcam_r"][:] = 1.14
  d["fcam_r"][500] = 1.1
  a, b = _read(d, monkeypatch), _read(_drive(), monkeypatch)
  res = ab.run([a], [b], "A", "B", boot=0, min_cell_s=0.1)
  assert res["paired"]["curve hands-off"]["cells"] == 0
  p = res["paired"]["margin hands-off"]
  assert p["cells"] > 0 and p["events_a"]["im30_per_min"] == 1
  assert p["a"]["im30_per_min"] == pytest.approx(1 / p["weighted_exposure_a"])
  assert p["b"]["im30_per_min"] == 0
  assert "margin min" in ab.markdown(res, "A", "B")


def test_straight_exact_positions_and_distances_over_two_metres(monkeypatch):
  d = _drive(0)
  d["fcam_l"][:] = -fd.FCAM_SAT_M
  d["fcam_r"][:] = 1.14
  d["fcam_l"][500:] = -2.01
  b = ab.straight_block(ab.Pool([_read(d, monkeypatch)]))
  assert b["min"] == pytest.approx(5 / 60)
  assert b["bias_cm"] == pytest.approx(43.5)
  s = fd.lane_stats(d)
  assert s["pos_n"]["S_straight_30"] == 500
  assert s["tab"]["S_straight_30"][1] == 1000


def test_clipped_width_can_hide_a_crossing():
  d = _drive()
  d["fcam_r"][300:700] = 0.4
  d["fcam_l"][300:500] = -fd.FCAM_SAT_M
  d["fcam_l"][500:700] = -2.0  # exact width 2.4 m, still excluded
  s = fd.lane_stats(d)
  assert s["tab"]["R_mid_30"][2] == s["unconfirmed_n"]["R_mid_30"] == 200
  assert s["episodes"][0]["width_unconfirmed"] and s["episodes"][0]["outer_bound"]


def test_lane_common_needs_exact_position_on_both_drives(monkeypatch):
  drives = {"a": _drive(), "b": _drive()}
  drives["a"]["fcam_l"][:500] = -fd.FCAM_SAT_M
  drives["a"]["fcam_r"][:500] = 1.14
  monkeypatch.setattr(fd, "_load", drives.__getitem__)
  monkeypatch.setattr(fd, "gps_cells", lambda d: np.repeat([10, 20], 500))
  result = fd.main(["lane", "a", "b", "--common"])
  for s in result.values():
    assert set(s["cells"]) == {10, 20} and set(s["pos_cells"]) == {20}
    assert sum(s["pos_n"].values()) == 500
  assert sum(x[1] for x in result["a"]["tab"].values()) == 500


def test_paired_rates_surface_weighted_counts_and_exposure(monkeypatch):
  d = _drive()
  d["fcam_r"][250:750] = 0.9
  a, b = _read(d, monkeypatch), _read(_drive(), monkeypatch)
  a["cor"] = b["cor"] = [dict(cell=3, cells=[2, 3], rw=2, v=50, dir="R", acc=False)]
  res = ab.run([a, a], [b], "A", "B", boot=0, min_cell_s=0.1)
  for block, metric in (("margin hands-off", "im30_per_min"), ("active", "x0_per_min"), ("corners", "rw_per_corner")):
    row = res["paired"][block]
    assert row["exposure_a"] == pytest.approx(2 * row["weighted_exposure_a"])
    assert row["weighted_exposure_a"] == pytest.approx(row["weighted_exposure_b"])
    assert row["events_a"][metric] == 2 * row["weighted_events_a"][metric] > 0
    assert row["a"][metric] == pytest.approx(row["weighted_events_a"][metric] / row["weighted_exposure_a"])
  report = ab.markdown(res, "A", "B")
  assert "weighted events / weighted exposure" in report and "midpoint" not in report


def test_gap_is_not_a_margin_or_crossing_observation(monkeypatch):
  d = _drive()
  d["fcam_r"][200:250] = 0.90
  d["fcam_ql"][210:240] = 0
  a = _read(d, monkeypatch)
  for event in ("im30", "im15", "im0", "x0"):
    assert event not in a["ev"]["name"]
