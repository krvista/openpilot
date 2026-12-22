"""Phase 179: first-drive checks and analysis-tool fixes (tools only, no car code).

first_drive_checks.py: p156 bins by the learned offset, adds the mean (own angle - SAS) and a 40 km/h table and prints
the expectation from the stored table; p160 pools 10.24 s windows over drives by speed band with a send-stage interval;
p154 (hold-freeze) and p158 (hand-test debounce) read a replay of the real controller; 'lane' gives the inner / outer
margins with the turn sign of the archives (k > 0 is a RIGHT turn), curve episodes, GPS cells and fresh grabs.
Probe comments that took k > 0 as a left turn are corrected. Synthetic arrays only."""
import importlib.util
import math
import os
import re

import numpy as np
import pytest

from phase_tests.test_phase168 import _p156_drive

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
BENCH = os.path.join(ROOT, "tools", "i6nv3_bench")


def _load():
  spec = importlib.util.spec_from_file_location("first_drive_checks_p179", os.path.join(BENCH, "first_drive_checks.py"))
  m = importlib.util.module_from_spec(spec)
  spec.loader.exec_module(m)
  return m


f = _load()


# ------------------------------------------------------------------ p156
def test_p156_bins_by_the_learned_offset_and_reports_own_minus_sas():
  d = _p156_drive(0.28, True)
  d["mdps_ang"] = d["ang"] + 0.1          # the 0.1 deg grid median reads +0.1 on a drive that learned +0.28
  d["mz_fast"] = np.full(len(d["v"]), 0.28)
  r = f.p156_row(d, servo=False)
  assert abs(r["b"] - 0.1) < 1e-9 and abs(r["bin_b"] - 0.28) < 1e-9
  rows = [(r["minutes"], r["bin_b"], r["gain"], r["base"], r["boosted"], r["err_sas"], r["err_mdps"])]
  assert [b[1] for b in f.p156_bins(rows)] == [0, 1, 0]   # 0.15-0.40, not |b| < 0.15
  assert abs(r["own_sas"]) < 0.05                          # the shift on: the boost input is about 0
  off = f.p156_row(_p156_drive(0.6, False), servo=False)
  assert abs(off["own_sas"] - 0.6) < 0.05 and off["bin_b"] == off["b"]   # no learned offset in the archive: the median
  # without the learner's column (an older archive) or with a zero column the median stays the bin value
  d0 = _p156_drive(0.3, True, logs_shift=False)
  assert f.p156_row(d0, servo=False)["bin_b"] == f.p156_row(d0, servo=False)["b"]


def test_p156_has_a_40_kmh_row_and_the_expectation_comes_from_the_stored_table():
  d = _p156_drive(0.5, True)
  d["v"] = np.full(len(d["v"]), 50.0)
  assert f.p156_row(d, servo=False) is None                # no straight at 60 km/h and above
  r = f.p156_row(d, servo=False, v_min=40.0)
  assert r is not None and r["v_min"] == 40.0
  small = f.p156_bins(f.P156_STORED)[0]
  line = f.p156_expectation()
  assert f"{small[3]:+.3f}" in line and f"{small[5]:.2f}" in line and "+0.028" in line and "0.36" in line
  assert "0 to +0.03" not in line


# ------------------------------------------------------------------ p160 windows
def _delayed(x, k):
  return np.r_[np.full(k, x[0]), x[:-k]] if k else x.copy()


def test_lag_windows_bands_pooling_and_the_send_stage_interval():
  rng = np.random.default_rng(179)
  n = 30000
  from scipy.signal import butter, filtfilt
  b, a = butter(2, 2.0 / 50.0)
  rec = filtfilt(b, a, rng.standard_normal(n)) * 5.0
  log = _delayed(rec, 2)                    # the smoothed request: 20 ms later
  w0, w1 = _delayed(rec, 3), _delayed(log, 4)   # before: 30 ms after rec; after: 40 ms after log = 60 ms after rec
  v = np.where(np.arange(n) < n // 2, 50.0, 70.0)
  mask = np.ones(n, bool)
  mask[:200] = False
  W = f.lag_windows(dict(before=(rec, w0), after=(rec, w1), own_after=(log, w1)), dict(before=w0, after=w1), mask, v, n=1024, tag="x")
  assert {w["band"] for w in W} == {"45-60", "60-80"} and all(w["tag"] == "x" for w in W)
  assert len(W) == len(range(200, n - 1024 + 1, 512))   # every hop-512 window of the run (all in a band)
  T = f.p160_table(W)
  for band in ("45-60", "60-80", "all"):
    s = T[band]
    assert s["freqs"] == (0.3, 1.0)
    for k in ("0.3", "1.0"):
      assert abs(s["before"][k] - 30.0) < 3.0 and abs(s["after"][k] - 60.0) < 3.0 and abs(s["own_after"][k] - 40.0) < 3.0
      tot, snd = s["total"][k], s["send"][k]
      assert abs(tot[0] - 30.0) < 3.0 and tot[1] <= tot[0] <= tot[2]
      assert abs(snd[0] - 10.0) < 3.0 and snd[1] <= snd[0] <= snd[2]
  assert T["30-45"]["windows"] == 0 and "total" not in T["30-45"]
  assert T["all"]["windows"] == T["45-60"]["windows"] + T["60-80"]["windows"]
  # 20.48 s windows give the 0.1 / 0.3 Hz lags of Phase 168
  W2 = f.lag_windows(dict(before=(rec, w0), after=(rec, w1), own_after=(log, w1)), dict(before=w0, after=w1), mask, v, n=2048)
  s2 = f.lag_stats(W2, 2048)
  assert s2["freqs"] == (0.1, 0.3) and abs(s2["total"]["0.1"][0] - 30.0) < 5.0


def test_p160_without_replay_keeps_the_phase168_numbers():
  # the request RMS part is the Phase 168 computation on the 60 km/h hands-off rows
  rng = np.random.default_rng(160)
  nm = 3000
  x20 = np.cumsum(rng.normal(0.0, 2e-5, nm)) + rng.normal(0.0, 1e-5, nm)
  idx = np.repeat(np.arange(nm), 5)
  v = np.where(np.arange(nm * 5) < nm * 5 // 2, 95.0, 115.0)
  y20 = f.ema_forward(x20)
  z = np.zeros(len(v))
  d = dict(v=v, lat=np.ones(len(v), bool), pressed=z > 0, model_frame=idx, k_model=y20[idx], k_ctrl=y20[idx],
           apply=-2000.0 * y20[idx], tq_s=z, lb=z > 0, rb=z > 0, lcs=z.astype(int))
  out = f.p160(d, replay=False)
  assert out["rows"] == len(v) and out["rms_change_pct"] < -10.0 and "bands" not in out


def test_p160_drive_replays_both_arms_and_windows_from_30_kmh():
  # a short drive at 35 / 57 km/h through the real controller: the windows start at 30 km/h (Phase 168 used 60+)
  rng = np.random.default_rng(31)
  nm = 1400
  x20 = np.cumsum(rng.normal(0.0, 4e-5, nm)) + rng.normal(0.0, 1e-5, nm)
  x20 -= np.linspace(x20[0], x20[-1], nm)
  idx = np.repeat(np.arange(nm), 5)
  n = nm * 5
  v = np.where(np.arange(n) < n // 2, 35.0, 57.0)
  y20 = f.ema_forward(x20)
  req = -2500.0 * y20[idx]
  z = np.zeros(n)
  wheel = np.r_[np.zeros(8), req[:-8]]
  d = dict(T=0.01 * np.arange(n), v=v, lat=np.ones(n, bool), pressed=z > 0, model_frame=idx, k_model=y20[idx], k_ctrl=y20[idx],
           apply=req, tq_s=10.0 * rng.standard_normal(n), lb=z > 0, rb=z > 0, lcs=z.astype(int), ang=wheel, a_ego=z, gas=z > 0,
           lane_min=np.ones(n), bsl=z > 0, bsr=z > 0, rate=np.gradient(wheel) * 100.0, cruise=np.ones(n, bool), mdps_ang=wheel)
  out, W = f.p160_drive(d, replay=True, tag="syn")
  assert out["rows"] == 0                    # nothing at 60 km/h and above for the request RMS
  assert len(W) >= 8 and {w["band"] for w in W} == {"30-45", "45-60"} and all(w["start"] >= 1000 for w in W)
  assert sum(w["band"] == "30-45" for w in W) >= 3
  assert all(set(w) >= {"before", "after", "own_after", "rs_before", "rs_after"} for w in W)
  # the total lag of both arms is against the un-smoothed request, the send stage of the shipped arm against its own
  assert all(np.array_equal(w["before"][1], w["after"][1]) for w in W)
  assert all(not np.allclose(w["own_after"][1], w["after"][1]) for w in W)


# ------------------------------------------------------------------ p154 / p158 on replay arrays
def _res(L, names):
  m = len(names)
  return dict(names=np.array(names), idx=np.arange(L), act=np.ones((m, L), np.int8), sg=np.full((m, L), 0.5, np.float32),
              sw=np.zeros((m, L), np.float32), wheel=np.zeros(L, np.float32), strict=np.zeros(L, np.int8),
              hon=np.zeros((m, L), np.int8), gf=np.zeros((m, L), np.int16), mk=np.zeros((m, L), np.int16))


def test_p154_holds_release_cap_and_ledger():
  L = 2000
  res = _res(L, ["head", "p153"])
  tq = np.full(L, 20.0)
  for s, e, rel, cap in ((100, 150, 70.0, 10), (500, 560, 110.0, 0), (900, 1000, 130.0, 25)):
    res["hon"][0, s:e] = 1
    tq[s:e] = 250.0
    tq[e] = rel
    res["gf"][0, s:e + cap] = f.GF_HOLD_FREEZE
  res["gf"][0, 1500:1510] = 1                # another guard bit: not the hold flag
  st = np.zeros(L, bool)
  st[100:150] = st[900:1000] = True
  res["strict"] = st.astype(np.int8)
  res["sg"][0, 120:130] = 0.8                # 10 strict frames with more gain than Phase 153
  res["sw"][0, 140:145] = 2.0                # 5 strict frames with more force (same gain)
  res["act"][1, 900:910] = 0                 # the reference passive: not an op-active strict frame
  d = dict(tq_s=tq, v=np.full(L, 50.0), lat=np.ones(L, bool), mdps_ang=np.zeros(L))
  s = f.p154_stats(res, d)
  assert s["holds"] == 3 and abs(s["holds_per_hour"] - 3 / (L / 360000.0)) < 1e-6
  assert s["release_bins"] == [1, 0, 1, 1] and s["onset_tq"] == 250.0
  assert s["cap_frames_median"] == 10 and s["cap_frames_max"] == 25
  assert s["strict_op"] == int(st.sum()) - 10
  led = s["ledger"]
  # force = gain x |bus - wheel|: the 10 gain frames sit on the wheel (no force), the 5 others carry 0.5 x 2 deg
  assert led["gain_gt"] == 10 and led["force_gt"] == 5 and led["either_gt"] == 15 and abs(led["max_gain"] - 0.3) < 1e-6
  assert abs(led["max_force"] - 1.0) < 1e-6
  # v19: the logged flag is the replay flag two rows earlier
  d["sp_guard"] = np.r_[0, 0, res["gf"][0, :-2]].astype(np.int64)
  assert f.p154_stats(res, d)["logged_flag_agree"] == 1.0
  d["sp_guard"] = res["gf"][0].astype(np.int64)    # same row: off at every edge
  assert f.p154_stats(res, d)["logged_flag_agree"] < 1.0


def test_p158_takeoffs_dips_full_shift_and_ledgers():
  L = 3600
  res = _res(L, ["head", "db0", "off"])
  res["mz_c"] = np.full(L, 0.36, np.float32)  # target 0.3 deg = 3 steps
  res["mk"][:, :] = 3
  for i, starts in ((0, (100, 700, 1300)), (1, (100, 400, 700, 1000, 1300, 1600))):   # three take-offs on head, six on db0
    for s in starts:                          # each one steps down over three frames: one event, three frames
      res["mk"][i, s] = 2
      res["mk"][i, s + 1] = 1
      res["mk"][i, s + 2:s + 30] = 0
  res["sg"][0, 2000:2010] = 0.3               # one dip on head (0.2 below off)
  res["sg"][1, 2000:2010] = 0.3
  res["sg"][1, 2500:2510] = 0.4               # and a second one on db0
  st = np.zeros(L, bool)
  st[3000:3100] = True
  res["strict"] = st.astype(np.int8)
  res["sg"][0, 3050] = 0.9                    # one strict frame above db0 / off
  tq = np.zeros(L)
  tq[3200:3300] = 80.0                        # light hand, not strict
  res["sw"][0, 3200:3220] = 1.0               # head force above off on 20 of them
  tq[3300:3350] = 55.0                        # under 60 Nm: not a light hand
  res["sw"][0, 3300:3310] = 1.0
  d = dict(pressed=np.zeros(L, bool), hod=np.zeros(L, int), tq_s=tq, mdps_ang=np.zeros(L))
  s = f.p158_stats(res, d)
  assert s["head"]["takeoffs"] == 3 and s["db0"]["takeoffs"] == 6
  assert s["head"]["dips"] == 1 and s["db0"]["dips"] == 2
  assert abs(s["head"]["takeoffs_per_hour"] - 3 / (L / 360000.0)) < 1e-6
  assert abs(s["head"]["full_shift"] - (1 - 90 / L)) < 1e-9 and abs(s["db0"]["full_shift"] - (1 - 180 / L)) < 1e-9
  for ref in ("off", "db0"):
    for w in ("SAS", "S2"):
      g = s[f"strict_vs_{ref}_{w}"]
      assert g["frames"] == 100 and g["gain_gt"] == 1 and abs(g["max_gain"] - 0.4) < 1e-6
  assert s["light_SAS"]["frames"] == 100 and s["light_SAS"]["force_gt"] == 20 and abs(s["light_SAS"]["share"] - 0.2) < 1e-9


# ------------------------------------------------------------------ lane: the turn sign
def _lane_drive(k_sign, car_right_m, n=6000, tq_events=()):
  """A 60 s drive at 50 km/h: straight, then a 20 s curve (k = k_sign x 2e-3) from 20 s; the car sits car_right_m right of
  the lane centre in the curve. Factory-camera lines: left at -1.6, right at +1.6 m from the lane centre."""
  T = 0.01 * np.arange(n)
  k = np.where((T >= 20) & (T < 40), k_sign * 2e-3, 0.0)
  off = np.where((T >= 20) & (T < 40), car_right_m, 0.0)
  z = np.zeros(n)
  tq = np.zeros(n)
  for s, e, val in tq_events:
    tq[s:e] = val
  return dict(T=T, v=np.full(n, 50.0), lat=np.ones(n, bool), cb_lvl2=np.full(n, 2), mdps_active=np.full(n, 2), lfa_sym=np.zeros(n),
              tq_s=tq, hod=np.zeros(n, int), pressed=z > 0, lb=z > 0, rb=z > 0, lcs=z.astype(int), a_ego=z,
              fcam_l=-1.6 - off, fcam_r=1.6 - off, fcam_ql=np.full(n, 3), fcam_qr=np.full(n, 3), k_meas=k,
              gps_lat=0.0001 + T * 1e-5, gps_lon=np.full(n, 0.0001), gain=np.full(n, 1.0), wire=-k * 2000.0, ang=-k * 2000.0,
              sf_cc=np.zeros(n, np.int64), mz_bus=z)


def test_lane_margins_use_k_positive_as_a_right_turn():
  # right curve (k > 0), car 0.40 m right of centre: the INNER (right) line is near (1.6 - 0.40 - 0.94 = 0.26 m)
  R = f.lane_stats(_lane_drive(+1, 0.40))
  e = R["tab"]["R_mid_30"]
  assert e[0] > 300 and e[1] == e[0] and e[3] == 0           # inner < 0.30 on every frame, outer never
  assert abs(e[4] / e[0] - 0.40) < 1e-6                       # inward offset +0.40 m
  assert R["tab"]["L_mid_30"][0] == 0
  # the same car position in a LEFT curve is on the outside
  Lr = f.lane_stats(_lane_drive(-1, 0.40))
  e = Lr["tab"]["L_mid_30"]
  assert e[0] > 300 and e[1] == 0 and e[3] == e[0] and abs(e[4] / e[0] + 0.40) < 1e-6
  assert len(R["episodes"]) == 1 and R["episodes"][0]["dir"] == "R" and abs(R["episodes"][0]["inner"] - 0.26) < 1e-6
  assert len(Lr["episodes"]) == 0


def test_lane_margins_distinguish_saturation_from_an_impossible_distance():
  # A true 0.45 m offset puts the outer line at 2.05 m, beyond the camera's encoding.
  d = _lane_drive(+1, 0.45)
  impossible = f.lane_stats(d)
  assert impossible["tab"]["R_mid_30"][0] == 0
  assert not impossible["episodes"]

  # On the bus the far side clips. The near side still gives a 0.21 m inner margin.
  d["fcam_l"] = np.maximum(d["fcam_l"], -f.FCAM_SAT_M)
  clipped = f.lane_stats(d)
  e = clipped["tab"]["R_mid_30"]
  assert e[0] > 300 and e[1] == e[0] and e[3] == 0
  assert clipped["pos_n"]["R_mid_30"] == 0
  assert len(clipped["episodes"]) == 1
  event = clipped["episodes"][0]
  assert event["dir"] == "R" and event["outer_bound"] and abs(event["inner"] - 0.21) < 1e-6


def test_fresh_grabs_into_and_against_the_curve():
  # left curve (k < 0) from 20 s; torque > 0 turns left: into the curve; < 0: against; 1 s grab and a 0.1 s blip
  d = _lane_drive(-1, 0.0, tq_events=((2500, 2600, 300.0), (3200, 3210, -200.0), (1000, 1300, 250.0), (4500, 4525, 200.0)))
  ev, hrs = f.fresh_grabs(d)
  kinds = [(x["kind"], x["grab"]) for x in ev]
  assert kinds == [("straight", True), ("into", True), ("against", False), ("straight", True)]   # 0.25 s is a grab
  assert abs(hrs - 60 / 3600) < 1e-9
  # a hand in the 2 s before makes it not fresh
  d2 = _lane_drive(-1, 0.0, tq_events=((2350, 2360, 80.0), (2500, 2600, 300.0)))
  assert [x["t"] for x in f.fresh_grabs(d2)[0]] == []


def test_gps_cells_are_50_m():
  d = dict(gps_lat=np.array([0.0005, 0.0005 + 10 / 6371000 * 180 / math.pi, 0.0005 + 200 / 6371000 * 180 / math.pi, 0.0]),
           gps_lon=np.array([0.0005, 0.0005, 0.0005, 0.0]))
  c = f.gps_cells(d)
  assert c[0] == c[1] and c[2] != c[0] and c[3] == -1


def test_gps_cells_of_one_place_agree_across_drives():
  # the same corner (37.5 N, 127.0 E) on two drives whose other rows lie 0.05 deg apart: --common must see one cell
  pt_lat, pt_lon = 37.5, 127.0
  a = dict(gps_lat=np.r_[np.full(50, pt_lat), np.full(200, pt_lat - 0.05)], gps_lon=np.full(250, pt_lon))
  b = dict(gps_lat=np.r_[np.full(50, pt_lat), np.full(200, pt_lat + 0.05)], gps_lon=np.full(250, pt_lon))
  ca, cb = f.gps_cells(a), f.gps_cells(b)
  assert ca[0] == cb[0]
  # and a cell is still about 50 m east-west there: 30 m apart shares or neighbours, 120 m apart does not share
  e = dict(gps_lat=np.full(3, pt_lat), gps_lon=pt_lon + np.array([0.0, 30.0, 120.0]) / (6371000 * math.cos(math.radians(pt_lat))) * 180 / math.pi)
  ce = f.gps_cells(e)
  assert ce[2] != ce[0] and abs(int(ce[1] >> 32) - int(ce[0] >> 32)) <= 1


# ------------------------------------------------------------------ the sign comments of the probes
def test_no_probe_says_k_positive_is_a_left_turn():
  # (mode_split.py's 'kl = k_meas * left_sign  # + = left curve' is right: left_sign is measured against SAS)
  bad = re.compile(r"sign\(K\[[^\]]+\]\)\s*#\s*\+\s*=\s*left|K\s*>\s*0\s*left\?|s\s*>\s*0\s*->\s*left turn|is left of the lane centre")
  hits = []
  for dp, _, fs in os.walk(BENCH):
    for fn in fs:
      if fn.endswith(".py"):
        src = open(os.path.join(dp, fn)).read()
        hits += [f"{fn}: {m.group(0)}" for m in bad.finditer(src)]
  assert hits == []
  e151 = open(os.path.join(BENCH, "probes", "qa", "e151_entry_exit_lane_drift.py")).read()
  assert "+ = the car is right of the lane centre" in e151 and "K > 0 = right curve" in e151


def test_main_parses_every_check(tmp_path, capsys):
  for nm in ("a", "b"):
    np.savez(tmp_path / f"{nm}.npz", **_lane_drive(+1, 0.40))
  out = f.main(["lane", str(tmp_path / "a.npz"), str(tmp_path / "b.npz"), "--common"])
  assert set(out) == {"a.npz", "b.npz"} and all(len(x["episodes"]) == 1 for x in out.values())
  assert "GPS cells of 50 m with corner frames on every drive" in capsys.readouterr().out
  with pytest.raises(SystemExit):
    f.main(["p154", str(tmp_path / "a.npz"), "--replay"])      # one replay output per archive


def test_tool_sources_carry_no_machine_paths_or_route_ids():
  src = open(os.path.join(BENCH, "first_drive_checks.py")).read()
  assert "/home/" not in src and "/data/" not in src
  assert not re.search(r"\b0{6}[0-9a-f]{2}\b", src)
