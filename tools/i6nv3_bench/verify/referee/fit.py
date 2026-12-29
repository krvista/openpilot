"""Fit the car and the model from the drives.   python fit.py       -> work/fit.json

  wheel    bus angle -> wheel motor angle: transport delay, first-order lag, gain (least squares on band-passed signals)
  turn     wheel motor angle -> path curvature from the yaw rate: delay, lag, gain on the vehicle model's curvature
  model    the action's answer to the car's place: v^2 (action - lane curvature at the action time) = -(a offset + b v heading)
           + c, least squares on 0.05-0.5 Hz filtered signals of the hands-off roads; per speed band and all
  plan     from the logged plan curvature 0.1 s either side of the action time: the plan's change = road x the change of
           the curvature driven afterwards + grow x (action - that curvature): the part of the plan the car did not
           follow in the end is small at the car and grows along the plan
  model_used  what the loop takes: the fit over speed"""
import glob
import json
import os
import sys

import numpy as np
from scipy.signal import butter, sosfiltfilt

import common as C



PB = butter(2, (0.05, 1.0), "bandpass", fs=100, output="sos")


def vm(d):
  """curvature (+ right) per degree of wheel angle: the tree's vehicle model with the logged parameters"""
  from opendbc.car.hyundai.interface import CarInterface
  from opendbc.car.vehicle_model import VehicleModel
  m = VehicleModel(CarInterface.get_non_essential_params("HYUNDAI_IONIQ_6_N"))
  sr = float(np.median(d["lp_sr"])); st = float(np.median(d["lp_stiff"]))
  m.update_params(max(st, 0.1), max(sr, 0.1))
  vs = np.arange(5.0, 41.0, 1.0)
  g = np.array([-m.calc_curvature(np.radians(1.0), v, 0.0) for v in vs])
  return np.interp(d["v_raw"].astype(float), vs, g)


def lag(x, delay, tau):
  """x through a pure delay (s) and a first-order lag (s)"""
  from scipy.signal import lfilter
  n = len(x)
  y = np.interp(np.arange(n) - delay / C.DT, np.arange(n), x)
  if tau <= 0:
    return y
  a = 1.0 - np.exp(-C.DT / tau)
  return lfilter([a], [1.0, a - 1.0], y, zi=[y[0] * (1.0 - a)])[0]


def chain(pairs, band, delays, taus):
  so = butter(2, band, "bandpass", fs=100, output="sos")
  best = None
  ys = [sosfiltfilt(so, y)[100:-100] for _, y in pairs]
  wt = [1.0 / max(float((y * y).mean()), 1e-12) for y in ys]        # every road counts the same, straight or winding
  yy = sum(w * (y * y).sum() for w, y in zip(wt, ys, strict=True))
  for t in taus:
    for dl in delays:
      xs = [sosfiltfilt(so, lag(x, dl, t))[100:-100] for x, _ in pairs]
      xx = sum(w * (x * x).sum() for w, x in zip(wt, xs, strict=True)); xy = sum(w * (x * y).sum() for w, x, y in zip(wt, xs, ys, strict=True))
      e = 1.0 - xy * xy / (xx * yy)
      if best is None or e < best[0]:
        best = (e, dl, t, xy / xx)
  return dict(delay=round(float(best[1]), 3), tau=round(float(best[2]), 3), gain=round(float(best[3]), 4), unexplained=round(float(best[0]), 4))


def main():
  fs = sorted(glob.glob(os.path.join(C.WORK, "roads", "r*.npz")))
  if len(fs) > 250:
    fs = fs[::len(fs) // 250 + 1]
  R = [dict(np.load(f)) for f in fs]
  P1, P2, rows, prow = [], [], [], []
  bp = butter(2, (0.05, 0.5), "bandpass", fs=100, output="sos")
  for d in R:
    v = d["v_raw"].astype(float)
    bus = C_fill(d["tx_step_angle"]); wh = C_fill(d["mdps_ang2_hold"])
    kv = vm(d)
    P1.append((bus, wh)); P2.append((wh * kv, d["lane_k_path"].astype(float)))
    age = np.nan_to_num(d["frame_age_ms"].astype(float), nan=60.0) / 1000
    n = len(v); i = np.arange(n)
    kl = d["lane_k_lane"].astype(float)
    off = -d["lane_c"].astype(float)                       # the car from the lane centre, + right
    head = np.gradient(C.smooth(off, 0.2), C.DT) / v       # its heading against the lane, + right
    look = i + (0.42 - 0.0) / C.DT
    at = np.clip(i - age / C.DT, 0, n - 1)
    want = np.interp(np.clip(look - age / C.DT, 0, n - 1), i, kl)
    y = (d["k_model"].astype(float) - want) * v ** 2
    X = np.stack([np.interp(at, i, off), np.interp(at, i, head) * v], 1)
    f = lambda s: sosfiltfilt(bp, s, axis=0)[200:-200:10]  # noqa: E731
    rows.append((f(X), f(y), v[200:-200:10], np.full(len(v[200:-200:10]), len(rows))))
    if (d["plan_t_ms"] > 0).mean() > 0.9:                   # against the driven path: what the plan was in the end
      kp = C.smooth(d["lane_k_path"], 0.2)
      g = lambda s: np.interp(np.clip(at + s * 100, 0, n - 1), i, kp)  # noqa: E731
      x = np.stack([g(0.52) - g(0.32), d["k_plan"].astype(float) - g(0.42)], 1) * v[:, None] ** 2
      s = (d["k_plan_a"].astype(float) - d["k_plan_b"].astype(float)) * v ** 2
      prow.append((sosfiltfilt(PB, x, axis=0)[200:-200:10], sosfiltfilt(PB, s)[200:-200:10]))
  out = dict(roads=len(R))
  out["wheel"] = chain(P1, (0.1, 2.0), np.arange(0.0, 0.16, 0.01), np.arange(0.02, 0.22, 0.01))
  out["turn"] = chain(P2, (0.1, 1.5), np.arange(0.0, 0.2, 0.02), np.arange(0.0, 0.12, 0.01))
  sm = [p for p in P1 if np.std(sosfiltfilt(butter(2, 0.1, "highpass", fs=100, output="sos"), p[0])) < 0.35]
  if len(sm) > 5:
    out["wheel_small"] = chain(sm, (0.1, 2.0), np.arange(0.0, 0.2, 0.01), np.arange(0.04, 0.26, 0.01))
  X = np.concatenate([r[0] for r in rows]); y = np.concatenate([r[1] for r in rows]); v = np.concatenate([r[2] for r in rows]) * 3.6
  g = np.concatenate([r[3] for r in rows])
  mod = {}
  for nm, lo, hi in (("all", 30, 130), ("30-50", 30, 50), ("50-75", 50, 75), ("75-95", 75, 95), ("95-130", 95, 130)):
    m = (v >= lo) & (v < hi)
    if m.sum() < 2000:
      continue
    co = np.linalg.lstsq(X[m], y[m], rcond=None)[0]
    bs = []
    ids = np.unique(g[m]); rng = np.random.default_rng(0)
    G = {k: (X[m & (g == k)], y[m & (g == k)]) for k in ids}
    for _ in range(100):
      ch = rng.choice(ids, len(ids))
      A = sum(G[k][0].T @ G[k][0] for k in ch); B = sum(G[k][0].T @ G[k][1] for k in ch)
      bs.append(np.linalg.solve(A, B))
    s = np.std(bs, 0)
    mod[nm] = dict(a=round(-co[0], 3), a_sd=round(s[0], 3), b=round(-co[1], 3), b_sd=round(s[1], 3), v_ms=round(float(v[m].mean() / 3.6), 1),
                   r2=round(1 - float(((y[m] - X[m] @ co) ** 2).sum() / (y[m] ** 2).sum()), 3), n=int(m.sum()))
  out["model"] = mod
  if prow:
    A = np.concatenate([p[0] for p in prow]); b = np.concatenate([p[1] for p in prow])
    co = np.linalg.lstsq(A, b, rcond=None)[0]
    out["plan"] = dict(road=round(float(co[0]), 3), grow_per_s=round(float(co[1] / 0.2), 3),
                       r2=round(1 - float(((b - A @ co) ** 2).sum() / (b ** 2).sum()), 3), roads=len(prow))
  bands = [mod[k] for k in ("30-50", "50-75", "75-95", "95-130") if k in mod and mod[k]["b_sd"] < 0.25]
  out["model_used"] = dict(a=mod["all"]["a"], v_kmh=[x["v_ms"] * 3.6 for x in bands], b=[x["b"] for x in bands],
                           grow=max(out.get("plan", {}).get("grow_per_s", 1.2), 0.0), fade=1.0)
  with open(os.path.join(C.WORK, "fit.json"), "w") as f:
    json.dump(out, f, indent=1)
  print(json.dumps(out, indent=1))


def C_fill(x):
  x = np.asarray(x, float)
  ok = np.isfinite(x)
  return np.interp(np.arange(len(x)), np.flatnonzero(ok), x[ok]) if ok.any() else np.zeros(len(x))


if __name__ == "__main__":
  t = os.environ.get("TREE", os.getcwd())
  sys.path[:0] = [t, os.path.join(t, "opendbc_repo")]
  main()
