"""Phase 211 tool (post-drive only, no car code): steer_scorecard.py on small synthetic archives. Each metric against a
value worked out by hand; the gates fire and name the time; a metric below its minimum exposure is "thin"; the
verdict rules (robust SD, same place, Poisson) on a synthetic history; an archive of an old extractor version does
not crash; no coordinate reaches the printed output or the per-drive JSON; the command line end to end."""
import copy
import importlib.util
import json
import os
import warnings

import numpy as np
import pytest

BENCH = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "tools", "i6nv3_bench")
_spec = importlib.util.spec_from_file_location("steer_scorecard_p211", os.path.join(BENCH, "steer_scorecard.py"))
sc = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(sc)

LAT0, LON0 = 12.3456789, 98.7654321                                       # recognisable position of the synthetic road


def _arch(n=6000, v=72.0, commit="aaaa000001"):
  """n rows at 100 Hz: op steering with gain 1, no hand (torque 5), wheel = request = bus = 0, a 3.2 m lane read alike
  by the model (probability 0.9) and the factory camera (quality 3), heading north at v from the synthetic position."""
  i = np.arange(n)
  z = np.zeros(n)
  return dict(T=100.0 + 0.01 * i, v=np.full(n, v), tq_s=np.full(n, 5.0), pressed=z > 0, hand_flags=np.zeros(n, np.int64), lat=np.ones(n, bool),
              lb=z > 0, rb=z > 0, lcs=z.copy(), ang=z.copy(), k_meas=z.copy(), k_model=z.copy(), k_ctrl=z.copy(), yaw=z.copy(), brake=z > 0, gear=np.full(n, 2),
              ll_y_l=np.full(n, -1.6), ll_y_r=np.full(n, 1.6), ll_p_l=np.full(n, 0.9), ll_p_r=np.full(n, 0.9),
              fcam_l=np.full(n, -1.6), fcam_r=np.full(n, 1.6), fcam_ql=np.full(n, 3), fcam_qr=np.full(n, 3),
              gain=np.ones(n), tx_step_gain=np.ones(n), tx_step_angle=z.copy(), wire=z.copy(), tx_reject=z.copy(), mdps_fault=z.copy(),
              hod=np.zeros(n, np.int64), pose_pitch=z.copy(), pose_roll=z.copy(), wiper=z.copy(), wiper_mode=z.copy(), rain_act=z.copy(),
              gps_lat=LAT0 + i * (v / 360.0) / 110540.0, gps_lon=np.full(n, LON0), version=np.array(24), commit=np.array(commit),
              model_name=np.array("SYNTH"), passive=np.array(False), events=np.zeros((0, 2), object), alerts=np.zeros((0, 4), object))


def _zigzag(n, hold):
  """Bus angle in 0.1 deg steps every 'hold' rows: up, up, down, down ... -> one reversal every 2 * hold rows."""
  k = np.arange(n) // hold
  return 0.1 * np.array([0, 1, 2, 1])[k % 4]


def _m(R, key):
  return R["metrics"][key]


def _rec(d, name="a1"):
  """Analysed record with its passes (own place table, as the command line does it)."""
  R = sc.analyse(d, name)
  pt = dict(origin=[LAT0 - 0.01, LON0 - 0.01], next=1, places=[])
  sc.passes_of(R, pt)
  return R


# ------------------------------------------------------------------ D1 straight lane position
def test_straight_with_a_sinusoidal_offset_gives_its_sd_bias_and_period():
  d = _arch(12000)                                                        # 120 s at 72 km/h: one clean TF straight run
  off = 0.05 + 0.10 * np.sin(2 * np.pi * np.arange(12000) / 1000.0)       # 0.10 m amplitude, 10 s period, 0.05 m right of the centre
  d["fcam_l"], d["fcam_r"] = -1.6 - off, 1.6 - off
  R = sc.analyse(d, "a1")
  assert _m(R, "lane_sd.b60")["v"] == pytest.approx(0.10 / np.sqrt(2), abs=1e-3)
  assert _m(R, "lane_bias.b60")["v"] == pytest.approx(0.05, abs=2e-3)
  # the 1 s mean passes a 10 s wave at sin(pi/10)/(pi/10) = 0.9836 and the 10 s mean removes nothing of it
  assert _m(R, "lane_wander.b60")["v"] == pytest.approx(0.9836 * 0.10 / np.sqrt(2), rel=0.03)
  assert R["info"]["lane_period_s.b60"] == pytest.approx(10.0, abs=0.6)
  assert _m(R, "lane_sd.b30")["st"] == "thin" and _m(R, "lane_sd.b90")["st"] == "thin"


def test_lane_position_needs_thirty_seconds_of_straight_runs():
  d = _arch(4500)                                                         # one 45 s run: 39 s left after the 3 s cut at each end
  assert _m(sc.analyse(d, "a1"), "lane_sd.b60")["st"] == "ok"
  d = _arch(3400)                                                         # 34 s: 28 s left
  R = sc.analyse(d, "a1")
  assert _m(R, "lane_sd.b60") == dict(v=None, st="thin", n=pytest.approx(28.0))
  assert _m(R, "bus_rev_st.b60")["st"] == "ok"                            # 34 s is enough for a band cell (20 s)


# ------------------------------------------------------------------ D2 corner line, D4 responsiveness, corner gate
def _corners(bad=None, n_corners=5):
  """Right turns of 6 s (curvature 4e-3) every 20 s at 50 km/h; inner (right) line at 1.30 m, outer at 1.90 m."""
  d = _arch(2000 * n_corners + 1000, v=50.0)
  d["fcam_l"][:], d["fcam_r"][:] = -1.90, 1.30
  for c in range(n_corners):
    a = 1000 + 2000 * c
    for k in ("k_meas", "k_model", "k_ctrl"):
      d[k][a:a + 600] = 4e-3
    if c == bad:
      d["fcam_r"][a - 300:a + 900] = 0.90                                 # 4 cm of the car over the inner line
  return d


def test_corner_margins_are_line_distance_minus_half_width():
  R = sc.analyse(_corners(), "a1")
  assert R["info"]["corners_tf"] == 5 and sc.HALF_W == 0.94
  for k in ("in_en", "in_mid", "in_ex"):
    assert _m(R, k)["v"] == pytest.approx(1.30 - 0.94)
  for k in ("out_en", "out_mid", "out_ex"):
    assert _m(R, k)["v"] == pytest.approx(1.90 - 0.94)
  assert _m(R, "in_lt02")["v"] == 0.0 and _m(R, "out_lt02")["v"] == 0.0 and R["gates"] == []
  assert _m(R, "yaw_model")["v"] == pytest.approx(1.0)                    # yaw, request and model action are the same step here
  assert _m(R, "t50_yaw_req")["v"] == pytest.approx(0.0) and _m(R, "t50_req_model")["v"] == pytest.approx(0.0)
  assert _m(R, "drift_share")["v"] == 0.0
  e = R["events"]["corners"][0]
  assert e["t"] == pytest.approx(10.0, abs=0.02) and e["S"] == 1 and e["dur"] == pytest.approx(6.0, abs=0.02) and e["tf"] == 1.0


def test_corner_gate_names_the_time_of_the_corner_over_the_line():
  R = sc.analyse(_corners(bad=2), "a1")
  assert [(g["gate"], round(g["t"], 1)) for g in R["gates"]] == [("corner_in", 50.0)]
  assert "inner margin -0.04 m" in R["gates"][0]["detail"]
  assert _m(R, "in_lt02")["v"] == pytest.approx(0.2)                      # one corner of five
  assert _m(R, "in_mid")["v"] == pytest.approx(-0.04 + 0.4 * 0.40)        # P10 of (-0.04, 0.36 x 4), linear
  kinds = [k for k, e in sc.flagged_events(R)]
  assert kinds == ["corner_in"]
  d = _corners()
  d["fcam_l"][6700:7900], d["fcam_r"][6700:7900] = -0.80, 1.90            # the fourth corner: 14 cm over the outer (left) line
  R = sc.analyse(d, "a1")
  assert [(g["gate"], round(g["t"], 1)) for g in R["gates"]] == [("corner_out", 70.0)] and "outer margin -0.14 m" in R["gates"][0]["detail"]
  assert _m(R, "out_lt02") == dict(v=pytest.approx(0.2), st="ok", n=5, k=1) and [k for k, e in sc.flagged_events(R)] == ["corner_out"]
  d["pressed"][6900:7000] = True                                          # with a press in it the corner is not a TF corner: no gate
  assert sc.analyse(d, "a1")["gates"] == []


def test_fewer_than_five_corners_are_thin():
  R = sc.analyse(_corners(n_corners=4), "a1")
  assert R["info"]["corners_tf"] == 4
  assert all(_m(R, k)["st"] == "thin" for k in ("in_en", "out_mid", "in_lt02", "yaw_model", "drift_share"))


def test_yaw_ratio_and_half_rise_follow_the_columns():
  d = _corners()
  d["k_meas"] *= 0.9                                                      # the car turns 10 % less than the model's action
  for c in range(5):
    a = 1000 + 2000 * c
    d["k_ctrl"][a:a + 30] = 0.0                                           # the request starts 0.30 s after the model
  R = sc.analyse(d, "a1")
  assert _m(R, "yaw_model")["v"] == pytest.approx(0.9)
  assert _m(R, "t50_req_model")["v"] == pytest.approx(0.30, abs=0.011)
  assert _m(R, "t50_yaw_req")["v"] == pytest.approx(-0.30, abs=0.011)


# ------------------------------------------------------------------ D3 smoothness
def test_bus_and_wheel_reversals_per_minute():
  d = _arch(6000)
  d["tx_step_angle"] = _zigzag(6000, 25)                                  # a step every 0.25 s, a reversal every 0.5 s
  d["ang"] = 1.0 - np.abs((np.arange(6000) % 200) - 100) / 50.0           # triangle +-1 deg, 2 s period: one reversal a second
  R = sc.analyse(d, "a1")
  assert _m(R, "bus_rev_st.b60")["v"] == pytest.approx(119.0)             # 239 steps in the minute, every second one turns
  assert _m(R, "bus_rev_all")["v"] == pytest.approx(119.0)
  assert _m(R, "wh_rev_st.b60")["v"] == pytest.approx(60.0, abs=1.01)
  assert _m(R, "bus_rev_st.b30")["st"] == "thin" and _m(R, "bus_rev_bd.b60")["st"] == "thin"


def test_wheel_band_rms_and_lateral_jerk():
  d = _arch(6000)
  t = np.arange(6000) / 100.0
  d["ang"] = 0.2 * np.sin(2 * np.pi * 3.0 * t)                            # 3 Hz: inside the 1-5 Hz band (filter gain 0.988)
  d["yaw"] = np.degrees(0.05 * np.sin(2 * np.pi * 0.5 * t) / 20.0)        # lateral acceleration 0.05 sin(pi t) m/s2 at 20 m/s
  R = sc.analyse(d, "a1")
  assert _m(R, "ang15_st.b60")["v"] == pytest.approx(0.988 * 0.2 / np.sqrt(2), rel=0.01)
  # jerk = difference over 0.2 s of the 0.2 s mean: amplitude 0.05 * sinc(0.1 pi)^2 * pi = 0.152, RMS 0.107
  s = np.sin(0.1 * np.pi) / (0.1 * np.pi)
  assert _m(R, "jerk_st.b60")["v"] == pytest.approx(0.05 * np.pi * s * s / np.sqrt(2), rel=0.02)


def test_a_band_cell_below_twenty_seconds_is_thin():
  d = _arch(6000)
  d["v"][:1500] = 45.0                                                    # 15 s in the 30-60 band, 45 s in 60-90
  R = sc.analyse(d, "a1")
  assert _m(R, "bus_rev_st.b30")["st"] == "thin" and _m(R, "bus_rev_st.b30")["v"] is None
  assert _m(R, "bus_rev_st.b60")["st"] == "ok" and _m(R, "pmin_lt05.b30")["st"] == "thin"
  assert R["exposure"]["band"]["b30"]["tf_s"] == pytest.approx(15.0) and R["exposure"]["band"]["b60"]["tf_s"] == pytest.approx(45.0)


# ------------------------------------------------------------------ D6 - D9 events, rates and their gates
def _long(n=60000):
  return _arch(n)                                                         # 600 s: 0.167 TF hours, above the 0.15 h of a rate


def test_gain_loss_is_counted_gated_and_timed():
  d = _long()
  d["tx_step_gain"][2000:2020] = 0.1                                      # 0.20 s at gain 0.1 after gain 1, no hand
  R = sc.analyse(d, "a1")
  assert [(e["t"], e["dur"], e["gain_min"]) for e in R["events"]["gain_loss"]] == [(pytest.approx(20.0), pytest.approx(0.20), 0.1)]
  assert _m(R, "gain_loss_rate") == dict(v=pytest.approx(6.0), st="ok", n=pytest.approx(1 / 6), k=1, e=pytest.approx(1 / 6))
  assert [(g["gate"], round(g["t"], 2)) for g in R["gates"]] == [("gain_loss", 20.0)]
  d["tq_s"][1990:2000] = 130.0                                            # a torque peak of 120 or more just before: no gate, still counted
  R = sc.analyse(d, "a1")
  assert R["gates"] == [] and _m(R, "gain_loss_rate")["k"] == 1
  d = _long()
  d["tx_step_gain"][2000:2004] = 0.1                                      # 0.04 s: too short
  d["tx_step_gain"][3000:3500] = 0.5
  d["tx_step_gain"][3200:3220] = 0.1                                      # from 0.5, never 0.6 in the last second: not a loss
  assert sc.analyse(d, "a1")["events"]["gain_loss"] == []


def test_rates_are_thin_below_the_exposure():
  d = _arch(6000)
  d["tx_step_gain"][2000:2020] = 0.1
  R = sc.analyse(d, "a1")
  assert _m(R, "gain_loss_rate")["st"] == "thin" and _m(R, "gain_loss_rate")["v"] is None and _m(R, "gain_loss_rate")["k"] == 1
  assert [g["gate"] for g in R["gates"]] == ["gain_loss"]                 # the gate does not wait for exposure


def test_intervention_rate_release_and_force_gate():
  d = _long()
  d["pressed"][3000:3200] = True
  d["tq_s"][3000:3200] = 200.0
  d["ang"][3200:3300] = 0.1 * np.arange(100)                              # the wheel runs back at 10 deg/s for 1 s after the hand
  d["ang"][3300:] = 10.0
  d["tx_step_angle"][3200:] = d["ang"][3200:]
  R = sc.analyse(d, "a1")
  p = R["events"]["presses"]
  assert len(p) == 1 and p[0]["t"] == pytest.approx(30.0) and p[0]["dur"] == pytest.approx(2.0) and p[0]["free2s"] and p[0]["tq_peak"] == 200.0
  assert p[0]["release_rate"] == pytest.approx(10.0, rel=0.02) and p[0]["force_p95"] == pytest.approx(0.0, abs=1e-9)
  tf_h = (60000 - 400) / 360000.0                                         # the press and 1 s each side are not torque-free
  assert R["exposure"]["tf_h"] == pytest.approx(tf_h)
  assert _m(R, "interv_rate")["k"] == 1 and _m(R, "interv_rate")["v"] == pytest.approx(1 / tf_h)
  assert _m(R, "release_rate")["st"] == "thin" and R["gates"] == []
  d["tx_step_angle"][3000:3200] = 3.0                                     # op holds 3 deg against the hand at gain 1
  R = sc.analyse(d, "a1")
  assert [(g["gate"], round(g["t"], 2)) for g in R["gates"]] == [("press_force", 30.0)] and "3.00 deg" in R["gates"][0]["detail"]
  d["lb"][2900:3000] = True                                               # with a blinker it is no intervention
  assert _m(sc.analyse(d, "a1"), "interv_rate")["k"] == 0


def test_lane_opening_with_a_request_swing():
  d = _long()
  d["ll_y_r"][3000:] = 2.6                                                # the model's lane opens by 1.0 m to the right
  d["k_ctrl"][3000:] = 0.002                                              # request 0.002 1/m at 20 m/s: 0.8 m/s2 within the second
  R = sc.analyse(d, "a1")
  o = R["events"]["openings"]
  assert len(o) == 1 and o[0]["t"] == pytest.approx(30.0, abs=0.3) and o[0]["tf"] and not o[0]["blink"]
  assert o[0]["swing"] == pytest.approx(0.8) and o[0]["widening"] == pytest.approx(1.0, abs=0.01)
  assert _m(R, "opening_rate")["k"] == 1 and _m(R, "opening_rate")["v"] == pytest.approx(6.0)
  assert [k for k, e in sc.flagged_events(R)] == ["opening"]
  d["k_ctrl"][3000:] = 0.001                                              # 0.4 m/s2: an opening, not a swing
  R = sc.analyse(d, "a1")
  assert len(R["events"]["openings"]) == 1 and _m(R, "opening_rate")["k"] == 0


def test_crest_shock_fault_and_lateral_end():
  d = _long()
  d["pose_pitch"][3000:] = np.radians(1.5)                                # 1.5 deg in one row: a crest
  d["k_ctrl"][3050:] = 0.003                                              # request swing 1.2 m/s2 in its window
  d["tq_s"][10000:10003] = (-110.0, 300.0, -150.0)                        # a road shock, no hand
  d["tx_step_gain"][10003:10030] = 0.4                                    # ... that halves the gain
  for a in (20000, 22000, 24000, 26000):                                  # four more shocks without a gain change
    d["tq_s"][a:a + 3] = (-110.0, 300.0, -150.0)
  d["mdps_fault"][40000:40010] = 1
  d["lat"][50000:] = False                                                # lateral ends at 72 km/h with nothing to explain it
  R = sc.analyse(d, "a1")
  assert _m(R, "crest_rate")["k"] == 1 and R["events"]["crests"][0]["swing"] == pytest.approx(1.2)
  assert len(R["events"]["shocks"]) == 5 and _m(R, "shock_halve")["v"] == pytest.approx(0.2)
  assert [(g["gate"], round(g["t"], 2)) for g in R["gates"]] == [("mdps_fault", 400.0), ("lat_end", 499.99)]
  d["brake"][49900:50000] = True                                          # a brake explains the end
  assert [g["gate"] for g in sc.analyse(d, "a1")["gates"]] == ["mdps_fault"]


def test_lane_change_press_share_and_tx_rejects():
  d = _long()
  for c, a in enumerate((5000, 15000, 25000)):
    d["lcs"][a:a + 400] = 1.0
    d["lb"][a - 100:a + 400] = True
    if c == 0:
      d["pressed"][a:a + 200] = True                                      # the driver holds half of the first lane change
      d["tq_s"][a:a + 200] = 200.0
  d["tx_reject"][30000:30005] = 1
  d["tx_reject"][31000:31002] = 1
  R = sc.analyse(d, "a1")
  assert _m(R, "lc_press")["v"] == pytest.approx(0.5 / 3) and _m(R, "lc_press")["n"] == 3
  assert _m(R, "tx_reject_rate")["k"] == 2 and _m(R, "tx_reject_rate")["v"] == pytest.approx(2 / (1 / 6)) and R["info"]["tx_reject_rows"] == 7


def test_light_hand_ratio():
  d = _arch(12000)
  t = np.arange(12000) / 100.0
  d["ang"] = np.where(t < 60, 0.1, 0.3) * np.sin(2 * np.pi * 3.0 * t)     # three times the 3 Hz motion under the light hand
  d["tq_s"][6000:] = 90.0                                                 # 60 s of a light hand: 60 <= |torque| < 120, no press flag
  R = sc.analyse(d, "a1")
  assert _m(R, "light_ratio")["v"] == pytest.approx(3.0, rel=0.03)
  assert R["exposure"]["light_s"] == pytest.approx(60.0, abs=0.3) and R["exposure"]["tf_h"] == pytest.approx(60.0 / 3600, abs=1e-4)


# ------------------------------------------------------------------ D10 perception, coverage, the label
def test_perception_metrics_and_coverage():
  d = _arch(6000)
  d["ll_p_l"][:1500] = 0.3                                                # a quarter of the time below 0.5
  i = np.arange(6000)
  w = 0.1 * np.sin(2 * np.pi * i / 500.0)                                 # the model's lane is 0.1 sin wider and its centre 0.05 sin to the right
  d["ll_y_l"], d["ll_y_r"] = -1.6 - w / 2 + w / 2, 1.6 + w / 2 + w / 2
  d["wiper"][:3000] = 1
  d["hod"][:3000] = 2                                                     # the label says hands on for half of the drive
  R = sc.analyse(d, "a1")
  assert _m(R, "pmin_lt05.b60")["v"] == pytest.approx(0.25)
  assert _m(R, "wdiff_rms.b60")["v"] == pytest.approx(0.1 / np.sqrt(2), rel=1e-3)
  assert _m(R, "cdiff_rms.b60")["v"] == pytest.approx(0.05 / np.sqrt(2), rel=1e-3)
  X = R["exposure"]
  assert X["lat_h"] == pytest.approx(60 / 3600) and X["tf_h"] == pytest.approx(60 / 3600) and X["rain_share"] == pytest.approx(0.5)
  assert X["label"]["precision"] == pytest.approx(0.5) and X["label"]["recall"] == pytest.approx(1.0)
  d2 = dict(d, hod=np.zeros(6000, np.int64))                              # the label changes its own line and nothing else
  R2 = sc.analyse(d2, "a1")
  assert R2["metrics"] == R["metrics"] and R2["gates"] == R["gates"] and R2["exposure"]["label"]["precision"] == 1.0
  d3 = {k: v for k, v in d.items() if k != "hod"}
  R3 = sc.analyse(d3, "a1")
  assert R3["metrics"] == R["metrics"] and "label" not in R3["exposure"]


# ------------------------------------------------------------------ verdicts
def _history(hold=25, n=5, pos=True, rows=12000):
  d = _arch(rows)
  d["tx_step_angle"] = _zigzag(rows, hold)
  if not pos:
    d = {k: v for k, v in d.items() if k not in ("gps_lat", "gps_lon")}
  base = _rec(d, "a1")
  return [dict(copy.deepcopy(base), drive="a%d" % (k + 1)) for k in range(n)], d


@pytest.mark.parametrize("hold,verdict", [(19, "WORSE"), (36, "BETTER"), (25, "SAME"), (27, "SAME")])
def test_sixth_drive_thirty_percent_off_on_one_metric_robust_sd_rule(hold, verdict):
  hist, d = _history(pos=False)
  d6 = dict(d, tx_step_angle=_zigzag(12000, hold))                        # 25 -> 19 rows a step: +32 % reversals; 36: -31 %; 27: -7 %
  R = _rec(d6, "a6")
  rows = sc.judge(R, hist)
  got = {r["key"]: r["verdict"] for r in rows}
  bus = {"bus_rev_all", "bus_rev_st.b60"}
  assert {k: v for k, v in got.items() if k in bus} == dict.fromkeys(bus, verdict)
  assert all(v in ("SAME", "thin", "n/a") for k, v in got.items() if k not in bus)   # that metric only (n/a: no position here)
  assert got["lane_sd.b60"] == "SAME" and got["ang15_st.b60"] == "SAME" and got["interv_rate"] == "thin"
  r = next(r for r in rows if r["key"] == "bus_rev_all")
  assert r["ref"] == pytest.approx(119.0, abs=1.0) and r["n_ref"] == 5 and r["pair"] is None and "robust SD" in r["rule"]


def test_robust_sd_comes_from_the_history_once_eight_drives_have_the_metric():
  hist, d = _history(pos=False, n=9)
  for k, r in enumerate(hist):                                            # a noisy history: 119 +- 40 % from drive to drive
    r["metrics"]["bus_rev_all"]["v"] = 119.0 * (0.6, 1.4, 0.7, 1.3, 1.0, 0.6, 1.4, 1.0, 1.0)[k]
  R = _rec(dict(d, tx_step_angle=_zigzag(12000, 19)), "aa")
  got = {r["key"]: r for r in sc.judge(R, hist)}
  assert got["bus_rev_all"]["verdict"] == "SAME" and got["bus_rev_st.b60"]["verdict"] == "WORSE"   # +32 % is inside that history's noise
  assert sc.judge(R, hist[:2])[0]["verdict"] in ("no ref", "thin")        # fewer than three reference drives: no verdict


def test_direction_table_higher_is_better_and_distance_from_one():
  assert {m[4] for m in sc.METRICS} == {"low", "high", "zero", "one"} and {m[5] for m in sc.METRICS} == {"cont", "rate", "share"}
  assert len({m[1] for m in sc.METRICS}) == 10 and len(sc.METRICS) >= 24
  base = _rec(_corners(), "a1")
  hist = [dict(copy.deepcopy(base), drive="a%d" % (k + 1)) for k in range(5)]
  d = _corners()
  d["fcam_r"][:] = 1.10                                                   # inner margin 0.36 -> 0.16 m: lower, so WORSE
  d["k_meas"] *= 1.15                                                     # yaw / model 1.00 -> 1.15: further from one, so WORSE
  got = {r["key"]: r["verdict"] for r in sc.judge(_rec(d, "a6"), hist)}
  assert got["in_mid"] == "WORSE" and got["in_en"] == "WORSE" and got["out_mid"] == "SAME" and got["yaw_model"] == "WORSE"
  d = _corners()
  d["fcam_r"][:] = 1.50
  got = {r["key"]: r["verdict"] for r in sc.judge(_rec(d, "a6"), hist)}
  assert got["in_mid"] == "BETTER" and got["yaw_model"] == "SAME"


def test_poisson_rule():
  assert sc.poisson_p(5, 1.0)[0] == pytest.approx(0.0036598, rel=1e-4)    # P(X >= 5 | 1)
  assert sc.poisson_p(0, 3.0)[1] == pytest.approx(np.exp(-3.0)) and sc.poisson_p(0, 3.0)[0] == pytest.approx(1.0)
  assert sc.poisson_p(2, 0.0) == (0.0, 1.0)
  base = _rec(_long(), "a1")                                              # five drives of 1/6 TF hour without an intervention
  hist = [dict(copy.deepcopy(base), drive="a%d" % (k + 1)) for k in range(5)]

  def sixth(n_press):
    d = _long()
    for a in range(n_press):
      d["pressed"][5000 + 5000 * a:5200 + 5000 * a] = True
      d["tq_s"][5000 + 5000 * a:5200 + 5000 * a] = 200.0
    return next(r for r in sc.judge(_rec(d, "a6"), hist) if r["key"] == "interv_rate")
  r = sixth(1)                                                            # expected (0 + 0.5) / (5/6 h) x 0.166 h = 0.10: P(X >= 1) = 0.09
  assert r["verdict"] == "SAME" and "1 events, 0.1 expected" in r["rule"]
  assert sixth(3)["verdict"] == "WORSE" and sixth(0)["verdict"] == "SAME"
  for h in hist:                                                          # a reference of 6 events an hour: none in this drive is no proof either
    h["metrics"]["interv_rate"].update(k=1, v=6.0)
  assert sixth(0)["verdict"] == "SAME"                                    # 1.1 expected, P(0) = 0.33
  for h in hist:
    h["metrics"]["interv_rate"].update(k=4, v=24.0)
  r = sixth(0)                                                            # 4.1 expected, P(0) = 0.017
  assert r["verdict"] == "BETTER" and r["ref"] == pytest.approx(24.0)


def test_binomial_rule_for_shares_of_counted_cases():
  assert sc.binom_p(3, 5, 0.5) == (pytest.approx(0.5), pytest.approx(26 / 32)) and sc.binom_p(0, 4, 0.0)[0] == pytest.approx(1.0)
  base = _rec(_corners(), "a1")                                           # five drives, 25 corners, none with the inner margin below 0.2 m
  hist = [dict(copy.deepcopy(base), drive="a%d" % (k + 1)) for k in range(5)]
  assert _m(base, "in_lt02") == dict(v=0.0, st="ok", n=5, k=0)

  def sixth(n_bad):
    d = _corners()
    for c in range(n_bad):
      d["fcam_r"][700 + 2000 * c:1900 + 2000 * c] = 1.10                  # inner margin 0.16 m in the first n_bad corners
    return {r["key"]: r for r in sc.judge(_rec(d, "a6"), hist)}["in_lt02"]
  r = sixth(1)                                                            # reference share (0 + 0.5) / 26: P(>= 1 of 5) = 0.09
  assert r["verdict"] == "SAME" and r["value"] == pytest.approx(0.2) and r["ref"] == 0.0 and r["rule"] == "binomial: 1 of 5, 0.1 expected"
  assert sixth(2)["verdict"] == "WORSE" and sixth(0)["verdict"] == "SAME"  # P(>= 2 of 5) = 0.004


def test_sign_test():
  assert sc.sign_test_p(0, 5) == pytest.approx(2 / 32) and sc.sign_test_p(5, 5) == pytest.approx(1.0) and sc.sign_test_p(0, 0) == 1.0
  assert sc.sign_test_p(1, 9) == pytest.approx(2 * 11 / 1024)


# ------------------------------------------------------------------ places
def test_same_place_pairing_with_two_passes():
  t = np.arange(12000) / 100.0
  a, b = _arch(12000), _arch(12000)
  a["ang"] = 0.1 * np.sin(2 * np.pi * 3.0 * t)
  b["ang"] = 0.2 * np.sin(2 * np.pi * 3.0 * t)                            # the same road, twice the 3 Hz motion
  A, B = _rec(a, "a1"), _rec(b, "a2")
  assert len(A["passes"]["cx"]) == pytest.approx(80, abs=2)               # 2.4 km in 30 m cells
  st = sc.pair_stats(sc.pair_cells(B, [A], "ang15"))
  assert st["cells"] >= 70 and st["lower"] == 0.0 and st["p"] < 1e-6
  assert st["new"] == pytest.approx(2 * st["ref"], rel=0.02) and st["ref"] == pytest.approx(0.988 * 0.1 / np.sqrt(2), rel=0.03)
  assert sc.pair_stats(sc.pair_cells(B, [A], "ang15", band="b30"))["cells"] == 0      # both drove it at 72 km/h
  c = _arch(12000, v=95.0)                                                # 23 km/h faster: no pair
  c["ang"] = b["ang"]
  assert sc.pair_stats(sc.pair_cells(_rec(c, "a3"), [A], "ang15"))["cells"] == 0
  r = dict(b, wiper=np.ones(12000))                                       # rain against dry: no pair
  assert sc.pair_stats(sc.pair_cells(_rec(r, "a3"), [A], "ang15"))["cells"] == 0
  h = dict(b, tq_s=np.full(12000, 90.0))                                  # a light hand is not torque-free: no pair
  assert sc.pair_stats(sc.pair_cells(_rec(h, "a3"), [A], "ang15"))["cells"] == 0
  n_ = dict(b, gps_lat=b["gps_lat"][::-1].copy())                         # the other direction is another place
  assert sc.pair_stats(sc.pair_cells(_rec(n_, "a3"), [A], "ang15"))["cells"] == 0


def test_same_place_rule_decides_when_forty_cells_are_shared():
  hist, d = _history(pos=True)
  R = _rec(dict(d, tx_step_angle=_zigzag(12000, 19)), "a6")
  got = {r["key"]: r for r in sc.judge(R, hist)}
  r = got["bus_rev_all"]
  assert r["verdict"] == "WORSE" and r["pair"]["cells"] >= 40 and r["rule"].startswith("same place") and r["pair"]["delta"] > 0.2 * r["pair"]["ref"]
  assert {k for k, x in got.items() if x["verdict"] in ("WORSE", "BETTER")} == {"bus_rev_all", "bus_rev_st.b60"}
  R = _rec(dict(d, tx_step_angle=_zigzag(12000, 24)), "a6")               # +4 % at every cell: significant by sign, below 10 %
  r = {x["key"]: x for x in sc.judge(R, hist)}["bus_rev_all"]
  assert r["verdict"] == "SAME" and r["pair"]["cells"] >= 40


def test_place_deviation_and_event_places():
  hist = []
  pt = dict(origin=[LAT0 - 0.01, LON0 - 0.01], next=1, places=[])
  for k in range(4):                                                      # four passes at offsets 0, 0, 0 and (the fourth) 0.10 m
    d = _arch(12000)
    off = 0.10 if k == 3 else 0.0
    d["fcam_l"], d["fcam_r"] = d["fcam_l"] - off, d["fcam_r"] - off
    d["tx_step_gain"][6000:6020] = 0.1                                    # a gain loss at the same spot in every drive
    R = sc.analyse(d, "a%d" % (k + 1))
    sc.passes_of(R, pt)
    sc.place_metric(R, hist)
    placed = sc.place_events(R, hist, pt)
    assert [(e["kind"], e["place"], e["nth"], e["passes"]) for e in placed] == [("gain_loss", 1, k + 1, k + 1)]
    hist.append(R)
  assert hist[0]["metrics"]["place_dev"]["st"] == "thin" and hist[2]["metrics"]["place_dev"]["st"] == "thin"   # fewer than 3 earlier passes
  assert hist[3]["metrics"]["place_dev"]["v"] == pytest.approx(0.10, abs=2e-3) and hist[3]["metrics"]["place_dev"]["n"] >= 70
  assert pt["places"] == [[1] + hist[0]["events"]["gain_loss"][0]["cell"]] and pt["next"] == 2


# ------------------------------------------------------------------ robustness
OLD_MISSING = ("hand_flags", "tx_step_angle", "tx_step_gain", "hod", "wiper", "wiper_mode", "rain_act", "model_name", "fcam_l", "fcam_r", "fcam_ql", "fcam_qr",
               "ll_y_l", "ll_y_r", "ll_p_l", "ll_p_r", "pose_pitch", "pose_roll", "gps_lat", "gps_lon", "k_ctrl", "k_model", "tx_reject", "mdps_fault", "yaw",
               "events", "alerts", "passive", "brake", "gear", "lb", "rb", "lcs", "wire", "version", "commit")


def test_old_archive_without_the_new_columns_gives_na_and_no_crash(tmp_path, capsys):
  d = {k: v for k, v in _corners().items() if k not in OLD_MISSING}
  d["tx_step_angle_unused"] = np.zeros(3)
  with warnings.catch_warnings():
    warnings.simplefilter("error")
    R = sc.analyse(d, "a1")
  for k in ("lane_sd.b30", "in_mid", "out_lt02", "jerk_all", "yaw_model", "t50_yaw_req", "crest_rate", "tx_reject_rate", "opening_rate", "lc_press",
      "pmin_lt05.b30",
            "cdiff_rms.b30", "place_dev"):
    assert R["metrics"].get(k, dict(st="n/a"))["st"] == "n/a", k
  assert _m(R, "bus_rev_bd.b30")["st"] == "ok" and _m(R, "wh_rev_all")["st"] == "ok" and not R["has_pos"] and R["version"] == 0 and R["commit"] == "?"
  np.savez(tmp_path / "000000a1.npz", **d)
  assert sc.main([str(tmp_path / "000000a1.npz"), "--history", str(tmp_path / "h")]) == 0
  out = capsys.readouterr().out
  assert "places: no position" in out and "n/a" in out and "columns missing in this archive" in out and "FAILED" not in out
  assert "no hands-on-detection label" in out


def test_nans_short_drives_and_missing_core_columns(tmp_path, capsys):
  d = _corners(bad=1)
  rng = np.random.default_rng(1)
  for k in ("v", "ang", "tq_s", "gain", "tx_step_gain", "tx_step_angle", "k_meas", "k_ctrl", "k_model", "yaw", "fcam_l", "fcam_r", "ll_y_l", "ll_p_r",
      "gps_lat",
            "gps_lon", "pose_pitch", "tx_reject", "mdps_fault", "lcs"):
    d[k] = d[k].astype(float)
    d[k][rng.integers(0, len(d[k]), 300)] = np.nan
  d["gps_lat"][:500] = 0.0                                                # no fix at the start
  with warnings.catch_warnings():
    warnings.simplefilter("error")                                        # no numpy warning either
    R = sc.analyse(d, "a1")
    sc.passes_of(R, dict(origin=[LAT0, LON0], next=1, places=[]))
    sc.judge(R, [])
  json.dumps(R)                                                           # every value is plain JSON
  assert R["metrics"]["bus_rev_all"]["st"] == "ok"
  np.savez(tmp_path / "000000b1.npz", **{k: (v[:900] if np.ndim(v) == 1 else v) for k, v in _arch(1000).items()})
  np.savez(tmp_path / "000000b2.npz", **{k: v for k, v in _arch(3000).items() if k != "tq_s"})
  np.savez(tmp_path / "000000b3.npz", **_arch(1500))                      # 15 s: everything thin, no crash
  with open(tmp_path / "000000b4.npz", "wb") as f:
    f.write(b"not an archive")
  rc = sc.main([str(tmp_path / ("000000b%d.npz" % k)) for k in (1, 2, 3, 4)] + ["--history", str(tmp_path / "h")])
  out = capsys.readouterr().out
  assert rc == 1 and "SKIPPED 000000b1.npz: archive shorter than 10 s" in out and "FAILED 000000b2.npz: ValueError: archive lacks core column(s) tq_s" in out
  assert "drive b3 |" in out and "FAILED 000000b4.npz" in out and sorted(os.listdir(tmp_path / "h")) == ["drive_b3.json", "places.json"]


# ------------------------------------------------------------------ privacy and the command line
def _coordinate_free(text):
  return all(s not in text for s in ("12.34", "12.35", "98.76", "98.77", "gps_lat", "gps_lon"))


def test_no_coordinate_in_the_output_or_the_drive_json(tmp_path, capsys):
  d = _corners(bad=2)
  d["tx_step_gain"][3000:3020] = 0.1
  d["pressed"][9000:9100] = True                                          # a press that op holds 2 deg against: the proxy gate
  d["tq_s"][9000:9100] = 200.0
  d["tx_step_angle"][9000:9100] = 2.0
  np.savez(tmp_path / "000000c1.npz", **d)
  np.savez(tmp_path / "000000c2.npz", **d)
  h = tmp_path / "h"
  assert sc.main([str(tmp_path / "000000c1.npz"), str(tmp_path / "000000c2.npz"), "--history", str(h), "--by-build"]) == 0
  out = capsys.readouterr().out
  assert "place 1: 2nd occurrence in 2 passes" in out and _coordinate_free(out) and str(tmp_path) not in out
  assert "FAIL press_force t    90.00 s" in out and "is a proxy from the bus and wheel angles, not the rule-1 ledger" in out
  assert "FAIL corner_in   t    50.01 s" in out and "FAIL gain_loss   t    30.00 s" in out
  for nm in ("drive_c1.json", "drive_c2.json"):
    text = (h / nm).read_text()
    assert _coordinate_free(text) and str(tmp_path) not in text
    R = json.loads(text)
    assert "_pos" not in R and "_red" not in R and R["has_pos"] and len(R["passes"]["cx"]) > 20
    cells = np.array([R["passes"]["cx"], R["passes"]["cy"]])
    assert np.abs(cells).max() < 2000                                     # cell indices relative to the random origin: within +-0.2 degrees
  pt = json.loads((h / "places.json").read_text())
  assert set(pt) == {"origin", "next", "places"} and abs(pt["origin"][0] - LAT0) <= 0.2001 and abs(pt["origin"][1] - LON0) <= 0.2001
  assert pt["origin"] != [LAT0, LON0] and [p[0] for p in pt["places"]] == list(range(1, pt["next"]))   # ids are counters
  src = open(os.path.join(BENCH, "steer_scorecard.py")).read()
  assert "gps_lat" in src and "12.3" not in src and "98.7" not in src


def test_command_line_end_to_end(tmp_path, capsys):
  h = str(tmp_path / "hist")
  base = _arch(12000)
  base["tx_step_angle"] = _zigzag(12000, 25)
  paths = []
  for k in range(1, 7):
    d = dict(base)
    if k == 6:
      d.update(tx_step_angle=_zigzag(12000, 19), commit=np.array("bbbb000002"))
      d["tx_step_gain"] = base["tx_step_gain"].copy()
      d["tx_step_gain"][6000:6020] = 0.1
    paths.append(str(tmp_path / ("0000a%d.npz" % k)))
    np.savez(paths[-1], **d)
  assert sc.main(paths[:5] + ["--history", h, "--json-only"]) == 0
  out = capsys.readouterr().out
  assert out.count("\n") == 5 and out.startswith("drive a1: build aaaa000001, TF 0.03 h, gates 0, BETTER 0, WORSE 0")
  assert sorted(os.listdir(h)) == ["drive_a%d.json" % k for k in range(1, 6)] + ["places.json"]
  assert sc.main([paths[5], "--history", h, "--by-build"]) == 0
  out = capsys.readouterr().out
  for s in ("drive a6 | build bbbb000002 | model SYNTH | extractor v24", "1. Coverage",
      "TF hours by speed band: <30 km/h 0.00, 30-60 km/h 0.00, 60-90 km/h 0.03, 90+ km/h 0.00",
            "precision 1.00", "2. Gates: FAIL (1)", "FAIL gain_loss   t    60.00 s", "3. Metrics", "-- D1 straight lane position", "-- D10 perception",
                "4. Events",
            "TF gain loss", "place 1: 1st occurrence in 6 passes", "summary: BETTER 0, WORSE 2,", "per build (the last 2 builds", "aaaa000001",
                "same place (only cells both drove"):
    assert s in out, s
  line = next(x for x in out.splitlines() if x.strip().startswith("bus reversals, TF > 30 km/h"))
  assert "WORSE" in line and "same place" in line and "thin" in next(x for x in out.splitlines() if x.strip().startswith("interventions after TF"))
  line = next(x for x in out.splitlines() if "bus reversals /min" in x and x.strip().startswith("bbbb000002"))
  assert "aaaa000001" in line and "lower in  0 %" in line
  R = json.loads(open(os.path.join(h, "drive_a6.json")).read())
  assert R["reference"] == "last5" and {v["key"]: v["verdict"] for v in R["verdicts"]}["bus_rev_all"] == "WORSE"
  assert R["events"]["gain_loss"][0]["t"] == pytest.approx(60.0) and R["events"]["gain_loss"][0]["place"] == 1
  # a second run of the same drive gives the same card (the history holds the drive once); --ref-build names the reference
  assert sc.main([paths[5], "--history", h, "--ref-build", "aaaa"]) == 0
  out2 = capsys.readouterr().out
  assert "reference: build aaaa" in out2 and "place 1: 1st occurrence in 6 passes" in out2 and len(os.listdir(h)) == 7
  assert sc.main([paths[5], "--history", h, "--ref-build", "zzzz"]) == 0  # an unknown build: no reference, no verdict
  assert "summary: BETTER 0, WORSE 0," in capsys.readouterr().out
  assert sc.main(["--history", h, "--by-build", "--builds", "1", "--places"]) == 0
  out3 = capsys.readouterr().out
  assert "per build (the last 1 builds" in out3 and "recurring places (ids only" in out3
  line = next(x for x in out3.splitlines() if x.strip().startswith("TF gain loss"))
  assert "1 events at   1 places;  0 places with >= 3 drives hold   0 ( 0 %); most: place 1 (1 drives)" in line
  line = next(x for x in out3.splitlines() if "bus reversals /min" in x and "earlier" in x)   # against all earlier builds, >= 3 passes a cell
  assert line.strip().startswith("bbbb000002") and "lower in  0 %" in line


def test_two_archives_of_one_drive_count_once(tmp_path, capsys):
  d = _arch(6000)
  np.savez(tmp_path / "0000d1.npz", **dict(d, version=np.array(20)))
  np.savez(tmp_path / "0000d1.v24.npz", **d)
  np.savez(tmp_path / "0000d1.truncated.npz", **{k: (v[:3000] if np.ndim(v) == 1 else v) for k, v in d.items()})
  assert sc.main([str(tmp_path / x) for x in ("0000d1.truncated.npz", "0000d1.v24.npz", "0000d1.npz")] + ["--history", str(tmp_path / "h"), "--json-only"]) == 0
  out = capsys.readouterr().out
  assert out.count("not used") == 2 and "not used 0000d1.v24.npz" not in out and out.count("drive d1:") == 1
  assert json.loads((tmp_path / "h" / "drive_d1.json").read_text())["rows"] == 6000
