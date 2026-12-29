"""Compare two runs.   python score.py A B        (ratios are B / A; below 1 = B is calmer)

Road classes, from the fused lane alone (the same for every run):
  bend      |lane curvature| x v^2 (curvature low-passed, sigma 0.5 s) stays over 0.4 m/s2 at some point; it reaches from
            the point where the value first passes 0.15 m/s2 to the point where it falls back below it, at least 1 s
  compound  a group of two or more bends, each less than 4 s after the one before (to the same or the other side: S)
  single    a bend on its own
  straight  the rest, pieces of 5 s and more
A bend group is scored from 1.5 s before it to 1.5 s after it.
The wheel angle is low-passed first (sigma 0.1 s): the fitted wheel lets more of the 20 Hz steps of the bus through than
the real one, and the recorded angle has a 0.1 deg grid; below that both agree (check.py).
Measures per class: wheel travel (deg/min of the wheel angle), reversals of the wheel over 0.5 deg (per min), side
acceleration in 0.2-1 Hz (rms), jerk (rms, below 2 Hz), left-right reversals of the lane offset over 5 cm (per min).
Index = geometric mean of the five ratios. 95 % interval: 1000 resamples of the drives.
Turn-in delay: per bend, the time by which B's wheel passes 30 % of A's largest angle in the bend later than A's."""
import json
import os
import sys

import numpy as np
from scipy.signal import butter, sosfiltfilt

import common as C

CLASSES = ("compound", "single", "straight")
MEAS = ("travel", "wheel_rev", "acc", "jerk", "sway")
BP = butter(2, (0.2, 1.0), "bandpass", fs=100, output="sos")
LP = butter(2, 2.0, fs=100, output="sos")


def bends(k_lane, v):
  """list of (first row, end row, side: 1 right, -1 left)"""
  a = C.smooth(k_lane, 0.5) * v ** 2
  out = []
  for sg in (1, -1):
    for i, j in C.runs(sg * a > 0.15):
      if j - i >= 100 and (sg * a[i:j]).max() > 0.4:
        out.append((int(i), int(j), sg))
  return sorted(out)


def segments(k_lane, v):
  """list of (class, first row, end row, [bends]) without the warm-up"""
  n = len(v)
  lo = int((C.PRE_S + C.SKIP_S) / C.DT)
  gr = []
  for b in bends(k_lane, v):
    if gr and b[0] - gr[-1][-1][1] < 400:
      gr[-1].append(b)
    else:
      gr.append([b])
  out, at = [], lo
  for g in gr:
    a, b = max(g[0][0] - 150, lo), min(g[-1][1] + 150, n)
    if b - a < 300:
      continue
    if a - at >= 500:
      out.append(("straight", at, a, []))
    out.append(("compound" if len(g) > 1 else "single", max(a, at), b, g))
    at = b
  if n - at >= 500:
    out.append(("straight", at, n, []))
  return out


def measures(z, seg):
  """per class: sums [seconds, travel, wheel reversals, acc^2 dt, jerk^2 dt, sway]"""
  acc = z["k_car"].astype(float) * z["v"].astype(float) ** 2
  ab = sosfiltfilt(BP, acc)
  jk = np.gradient(sosfiltfilt(LP, acc), C.DT)
  w, off = C.smooth(z["wheel"], 0.1), z["off"].astype(float)
  out = {}
  for q, a, b, _ in seg:
    m = out.setdefault(q, np.zeros(6))
    m += [(b - a) * C.DT, np.abs(np.diff(w[a:b])).sum(), C.zigzag(w[a:b], 0.5),
          (ab[a:b] ** 2).sum() * C.DT, (jk[a:b] ** 2).sum() * C.DT, C.zigzag(off[a:b], 0.05)]
  return out


def final(m):
  """sums -> (deg/min, 1/min, m/s2, m/s3, 1/min)"""
  t = max(m[0], 1e-6)
  return np.array([m[1] / t * 60, m[2] / t * 60, np.sqrt(m[3] / t), np.sqrt(m[4] / t), m[5] / t * 60])


def ratio(a, b):
  fa, fb = final(a), final(b)
  r = (fb + [0.1, 0.1, 1e-3, 1e-3, 0.1]) / (fa + [0.1, 0.1, 1e-3, 1e-3, 0.1])
  return r, float(np.exp(np.log(r).mean()))


def result(tag, road):
  return C.load(os.path.join(C.WORK, "runs", tag, road + ".npz"), ("wheel", "off", "k_car", "v", "bus", "yl", "yr", "k_lane"))


def roads_of(*tags):
  s = None
  for t in tags:
    x = {f[:-4] for f in os.listdir(os.path.join(C.WORK, "runs", t)) if f.endswith(".npz")}
    s = x if s is None else s & x
  with open(os.path.join(C.WORK, "roads", "index.json")) as f:
    ix = {r["road"]: r for r in json.load(f)["roads"]}
  return [(r, ix[r]["drive"]) for r in sorted(s)]


def turn_in(za, zb, g, n):
  """delay (s) of B's wheel at 30 % of A's largest angle"""
  a, b, sg = g
  i, j = max(a - 200, 0), min(b, n)
  wa, wb = -sg * za["wheel"][i:j].astype(float), -sg * zb["wheel"][i:j].astype(float)
  base = np.median(wa[:50])
  th = base + 0.3 * (wa.max() - base)
  if wa.max() - base < 1.0 or wb.max() < th or wa[0] >= th or wb[0] >= th:
    return None
  return (np.argmax(wb >= th) - np.argmax(wa >= th)) * C.DT


def compare(ta, tb, quiet=False):
  per, delay = {}, []
  for road, dr in roads_of(ta, tb):
    za, zb = result(ta, road), result(tb, road)
    seg = segments(za["k_lane"].astype(float), za["v"].astype(float))
    ma, mb = measures(za, seg), measures(zb, seg)
    for q in ma:
      x = per.setdefault(q, {}).setdefault(dr, [np.zeros(6), np.zeros(6), 0])
      x[0] += ma[q]; x[1] += mb[q]; x[2] += 1
    for _, a, _, gs in seg:
      for g in gs:
        if g[0] >= 500:
          d = turn_in(za, zb, g, len(za["v"]))
          if d is not None:
            delay.append(d)
  rng = np.random.default_rng(0)
  out = {}
  for q in CLASSES:
    if q not in per:
      continue
    A = np.array([x[0] for x in per[q].values()]); B = np.array([x[1] for x in per[q].values()])
    r, ind = ratio(A.sum(0), B.sum(0))
    bs, bt = [], []
    for _ in range(1000):
      i = rng.integers(0, len(A), len(A))
      x, y = ratio(A[i].sum(0), B[i].sum(0))
      bs.append(y); bt.append(x[0])
    out[q] = dict(min=round(A[:, 0].sum() / 60, 1), drives=len(A), roads=sum(x[2] for x in per[q].values()), a=final(A.sum(0)).round(4).tolist(),
                  b=final(B.sum(0)).round(4).tolist(), pct=((r - 1) * 100).round(1).tolist(), index_pct=round((ind - 1) * 100, 1),
                  index_ci=[round(float(x - 1) * 100, 1) for x in np.percentile(bs, (2.5, 97.5))],
                  travel_ci=[round(float(x - 1) * 100, 1) for x in np.percentile(bt, (2.5, 97.5))])
  out["turn_in"] = dict(n=len(delay), median=round(float(np.median(delay)), 3), p90=round(float(np.percentile(delay, 90)), 3),
                        mean=round(float(np.mean(delay)), 3)) if delay else dict(n=0)
  return out


def main():
  ta, tb = sys.argv[1:3]
  o = compare(ta, tb)
  print(f"{tb} against {ta}")
  for q in CLASSES:
    if q in o:
      x = o[q]
      print(f"  {q:8s} {x['min']:6.1f} min {x['drives']:2d} drives {x['roads']:3d} roads  index {x['index_pct']:+.1f} % {x['index_ci']}")
      for i, m in enumerate(MEAS):
        print(f"      {m:9s} {x['a'][i]:9.3f} -> {x['b'][i]:9.3f}  {x['pct'][i]:+.1f} %" + (f" {x['travel_ci']}" if i == 0 else ""))
  print("  turn-in delay (s):", o["turn_in"])


if __name__ == "__main__":
  main()
