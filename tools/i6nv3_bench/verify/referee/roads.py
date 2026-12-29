"""Build the road pieces from the extracted drives.   python roads.py

A piece is a stretch of 20-90 s (plus PRE_S before it): lateral active, no blinker / lane change / press / strong hand,
both model lines good, 30-130 km/h. The recorded path is the reference; everything is kept against the recorded clock
(the simulated car keeps the recorded speed, so time and distance are the same axis; s = distance is stored).

Fused true lane, per side: mean of the model's line and the factory camera's line at the car, zero-phase low-pass
(FUSE_S); the factory line gets the drive's median difference to the model's removed half and half; where it is missing
or more than 0.2 m away the model's line alone is used (cross-faded). The lane curvature is the curvature of the driven
path (yaw rate / speed) plus the second derivative of the lane centre in the path's frame."""
import json
import os
import zlib

import numpy as np

import common as C

FUSE_S = 0.25
FCAM_LATE_S = 0.08          # the factory camera's lines reach the log about this much after their image (0.07-0.15 fits alike)
LEN_S = (20.0, 90.0)
V_KMH = (30.0, 130.0)
HAND_NM = 180.0
KEYS = """T v v_raw a_ego ang rate pressed tq_s tq_eps lb rb gas bsl bsr lat apply cc_used k_ctrl k_meas k_model lane_min lcs yaw
yaw_valid gear mads_enabled cruise cruise_avail lat_granted gps_seen lead lead_d mdps_ang mdps_ang2_hold mdps_ang_hold
mdps_step_can wiper wiper_b18 hod lfa_sym cb_req cb_req_hold cb_lvl2 tx_reject tx_step_angle tx_step_gain tx_step_active
lp_sr lp_ao lp_roll lp_stiff ll_y_l ll_y_r ll_std_l ll_std_r ll_p_l ll_p_r ll_y_l12 ll_y_l18 ll_y_r12 ll_y_r18
fcam_l fcam_r fcam_ql fcam_qr mz_fast mz_nb frame_age_ms k_plan_b k_plan k_plan_a plan_t_ms mdps_active
model_t20 model_k20""".split()


def hold_fill(x, ok, default=0.0):
  """x with its bad samples replaced by a line between the good neighbours"""
  i = np.flatnonzero(ok)
  return np.interp(np.arange(len(x)), i, np.asarray(x, float)[i]) if len(i) else np.full(len(x), default)


def fuse(d, a, b):
  """dict of the fused lane of rows a:b"""
  s = slice(a, b)
  out = {}
  side = {}
  i = np.arange(b - a)
  age = d["frame_age_ms"][s].astype(float) / 10.0
  age = float(np.median(np.where((age > 2) & (age < 20), age, 6.0)))
  for q, x, m in (("l", "fcam_l", "ll_y_l"), ("r", "fcam_r", "ll_y_r")):
    ml = np.interp(i + age, i, d[m][s].astype(float))        # logged later than the image it belongs to
    j = np.minimum(i + int(FCAM_LATE_S / C.DT), b - a - 1)
    fc = d[x][s].astype(float)[j]
    ok = np.isfinite(fc) & (d["fcam_q" + q][s][j] >= 2) & (np.abs(fc) < 2.02)
    dif = np.where(ok, fc - ml, np.nan)
    bias = float(np.nanmedian(dif)) if ok.sum() > 200 else 0.0
    w = C.smooth(ok & (np.abs(np.nan_to_num(dif) - bias) < 0.2), 0.3) * 0.5
    w = np.where(ok, w, 0.0)
    side[q] = C.smooth(ml + w * np.nan_to_num(dif), FUSE_S)
    out["fcam_part_" + q] = float((w > 0.25).mean())
  v = np.maximum(d["v_raw"][s].astype(float), 1.0)
  k_path = np.radians(d["yaw"][s].astype(float)) / v
  c = 0.5 * (side["l"] + side["r"])
  cs = C.smooth(c, 0.35)
  k_lane = C.smooth(k_path, 0.2) + np.gradient(np.gradient(cs, C.DT), C.DT) / v ** 2
  out.update(yl=side["l"], yr=side["r"], c=c, k_path=k_path, k_lane=C.smooth(k_lane, 0.2), s=np.cumsum(v) * C.DT)
  return out


def pieces(d):
  n = len(d["T"])
  T = d["T"].astype(float)
  tq = np.abs(d["tq_s"].astype(float))
  pl = np.minimum(d["ll_p_l"], d["ll_p_r"]).astype(float)
  w = (d["ll_y_r"] - d["ll_y_l"]).astype(float)
  hod = d["hod"] if "hod" in d else np.zeros(n)
  hard = ((d["lat"] <= 0) | (d["lb"] > 0) | (d["rb"] > 0) | (d["lcs"] != 0) | (d["pressed"] > 0) | (tq >= HAND_NM) | (d["tx_step_active"] != 2)
          | (d["v"] < V_KMH[0]) | (d["v"] > V_KMH[1]) | (np.diff(T, prepend=T[0] - C.DT) > 0.05) | (d["yaw_valid"] != 1)
          | ~np.isfinite(d["yaw"]) | (d["tx_step_gain"] < 0.3) | (d["tx_reject"] > 0) | (hod >= 3))
  soft = (pl < 0.5) | (w < 2.5) | (w > 4.6)
  dy = np.abs(np.diff(d["ll_y_l"].astype(float), prepend=0)) > 0.5
  # a weak line for under 0.3 s does not end a piece
  sb = np.zeros(n, bool)
  for a, b in C.runs(soft | dy):
    if b - a > 30:
      sb[a:b] = True
  bad = hard | sb
  pre, lo, hi = int(C.PRE_S / C.DT), int(LEN_S[0] / C.DT), int(LEN_S[1] / C.DT)
  out = []
  for a, b in C.runs(~bad):
    a += 30; b -= 30
    m = b - a - pre
    if m < lo:
      continue
    k = max(1, int(np.ceil(m / hi)))
    for j in range(k):
      x = a + pre + j * m // k
      out.append((x - pre, a + pre + (j + 1) * m // k))
  return out


def main():
  rd = os.path.join(C.WORK, "roads")
  os.makedirs(rd, exist_ok=True)
  idx_file = os.path.join(rd, "index.json")
  index = json.load(open(idx_file)) if os.path.exists(idx_file) else {"drives": [], "roads": []}
  import score
  if index["roads"] and os.path.isdir(os.path.join(C.WORK, "runs")) and os.listdir(os.path.join(C.WORK, "runs")):
    print("note: runs exist; new drives make new roads for them (run.py adds the missing ones), old roads stay")
  for p in C.drives():
    name = os.path.splitext(os.path.basename(p))[0]
    if name in index["drives"]:
      continue
    try:
      d = C.load(p, KEYS)
    except Exception as e:  # noqa: BLE001 - a file that is still being written
      print("skipped, not readable:", type(e).__name__)
      continue
    di = len(index["drives"])
    index["drives"].append(name)
    if len(d["T"]) < 2500 or "ll_y_l12" not in d:
      continue
    ps = pieces(d)
    for j, (a, b) in enumerate(ps):
      lane = fuse(d, a, b)
      tag = f"r{di:03d}_{j:03d}"
      col = {k: x[a:b] for k, x in d.items() if not k.startswith("model_")}
      m = (d["model_t20"] >= d["T"][a]) & (d["model_t20"] < d["T"][b - 1])
      col["t20"], col["k20"] = d["model_t20"][m] - d["T"][a], d["model_k20"][m]
      col["T"] = col["T"] - col["T"][0]
      np.savez(os.path.join(rd, tag + ".npz"), **col, **{"lane_" + k: np.asarray(x) for k, x in lane.items()})
      seg = score.segments(lane["k_lane"], col["v_raw"].astype(float))
      sec = {c: round(sum(y - x for q, x, y, _ in seg if q == c) * C.DT, 1) for c in score.CLASSES}
      index["roads"].append(dict(road=tag, drive=di, held=zlib.crc32(name.encode()) % 3 == 0, sec=round((b - a) * C.DT - C.PRE_S, 1), **sec))
    with open(idx_file, "w") as f:
      json.dump(index, f)
  r = index["roads"]
  print(f"{len(index['drives'])} drives, {len(r)} roads, {sum(x['sec'] for x in r) / 60:.1f} min;",
        {c: round(sum(x[c] for x in r) / 60, 1) for c in score.CLASSES}, "min per class")


if __name__ == "__main__":
  main()
