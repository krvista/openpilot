#!/usr/bin/env python3
"""Does a build put more steering authority on a hand than the one before?

  python ledger.py NEW BASE [--margin GAIN,FORCE] [--top N]       two npz files of arm.py, or two folders with the same file names

Force = gain x |bus angle - wheel|, for both wheel angles: MDPS (carState.steeringAngleDeg) and STEERING_ANGLE_2, the frame the
bus angle is in. A passive frame has gain 0. Hand classes, each frame in the first that fits: flag = EPS press flag or
driver_pressed of one of the two builds, >=180 / 120-180 / <120 = raw |torque|. Strict = the first two. Per class: frames with
more, more than the margin (default 0.08 gain, 0.20 gain x deg), less, and the largest increase. The largest strict cases
follow, then the mean force on strict frames, the blinker / lane-change frames that differ and the frames the panda refused."""
import argparse
import os

import numpy as np

from ident import pairs

CLASSES = ("flag", ">=180", "120-180", "<120")
KINDS = ("gain", "force MDPS", "force SA2")
EPS = 1e-6


def sides(n, b):
  """class per frame and {kind: (new, base)}"""
  tq = np.abs(np.nan_to_num(b["tq"].astype(float)))
  flag = b["flag"] | n["driver_pressed"] | b["driver_pressed"]
  cl = np.where(flag, 0, np.where(tq >= 180.0, 1, np.where(tq >= 120.0, 2, 3)))
  out = {}
  g = [np.where(o["on"], o["gain"].astype(float).round(3), 0.0) for o in (n, b)]      # 0.004 grid
  out["gain"] = g
  for kind, w in (("force MDPS", "ang"), ("force SA2", "ang2")):
    wheel = b[w].astype(float).round(1)                   # the angles are on a 0.1 deg grid
    out[kind] = [np.where(gg > 0.0, gg * np.abs(np.nan_to_num(o["bus"].astype(float).round(1)) - wheel), 0.0) for gg, o in zip(g, (n, b), strict=True)]
  return cl, out


def main():
  ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
  ap.add_argument("new"); ap.add_argument("base"); ap.add_argument("--margin", default="0.08,0.20"); ap.add_argument("--top", type=int, default=5)
  a = ap.parse_args()
  mg, mf = (float(x) for x in a.margin.split(","))
  todo, alone = pairs(a.new, a.base)
  tab = np.zeros((3, 4, 4)); n_cl = np.zeros(4, int); top = []; tot = np.zeros((3, 2)); blink = [0, 0]; refused = [0, 0]; wire = 0
  for pn, pb in todo:
    with np.load(pn) as zn, np.load(pb) as zb:
      n, b = {k: zn[k] for k in zn.files}, {k: zb[k] for k in zb.files}
    if not np.array_equal(n["idx"], b["idx"]):
      raise SystemExit(f"{pn}: other frames than the base")
    cl, q = sides(n, b)
    n_cl += np.bincount(cl, minlength=4)
    st = cl <= 1
    for i, kind in enumerate(KINDS):
      x, y = q[kind]
      e = x - y
      m = mg if i == 0 else mf
      for c in range(4):
        s = cl == c
        if s.any():
          tab[i, c] = (tab[i, c, 0] + (e[s] > EPS).sum(), tab[i, c, 1] + (e[s] > m + EPS).sum(), tab[i, c, 2] + (e[s] < -EPS).sum(),
                       max(tab[i, c, 3], float(e[s].max())))
      tot[i] += x[st].sum(), y[st].sum()
      for j in np.argsort(np.where(st, e, -1.0))[::-1][:a.top]:
        if st[j] and e[j] > EPS:
          top.append((float(e[j]), kind, os.path.basename(pn)[:-4], int(n["idx"][j]), float(n["v"][j]), CLASSES[cl[j]], float(b["tq"][j])))
    d = (n["bus"] != b["bus"]) & ~(np.isnan(n["bus"]) & np.isnan(b["bus"])) | (n["gain"] != b["gain"]) | (n["on"] != b["on"])
    t = b["blink"] | (b["lcs"] != 0)
    wire += int(d.sum()); blink[0] += int((d & t).sum()); blink[1] += int(t.sum())
    refused[0] += int((n["panda"] == 0).sum()); refused[1] += int((b["panda"] == 0).sum())
  print(f"{len(todo)} files, {int(n_cl.sum())} frames, bus angle / gain / active differ on {wire}" + (f"; {len(alone)} files unpaired" if alone else ""))
  print(f"{'':12s}{'class':>9s}{'frames':>9s}{'more':>8s}{'>margin':>9s}{'less':>8s}{'largest':>9s}")
  for i, kind in enumerate(KINDS):
    for c in range(4):
      x = tab[i, c]
      print(f"{kind:12s}{CLASSES[c]:>9s}{n_cl[c]:9d}{int(x[0]):8d}{int(x[1]):9d}{int(x[2]):8d}{x[3]:9.3f}")
  st = max(int(n_cl[0] + n_cl[1]), 1)
  print("strict frames, mean new / base: " + ", ".join(f"{k} {tot[i, 0] / st:.5f} / {tot[i, 1] / st:.5f}" for i, k in enumerate(KINDS)))
  print(f"blinker or lane-change frames that differ {blink[0]} of {blink[1]}; panda refused new {refused[0]} / base {refused[1]}")
  for kind in KINDS:
    for r in sorted((x for x in top if x[1] == kind), reverse=True)[:a.top]:
      print(f"  +{r[0]:.3f} {r[1]:10s} {r[2]} frame {r[3]}, {r[4]:.0f} km/h, {r[5]}, torque {r[6]:.0f}")


if __name__ == "__main__":
  main()
