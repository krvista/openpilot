"""Curb test R3 per bend: A = today, B = new.   python curb.py A B      (exit code 1 when a bend fails)

Inner tyre clearance = distance from the camera to the true inner line - 0.94 m, from 1.5 s before the bend to 1.5 s
after it. A bend FAILS if B's smallest clearance is under min(A's, 0.30 m) - 0.02 m, or if B is longer below 0.15 m
(+ 0.10 s) or with the tyre over the line (+ 0.05 s) than A. Runs A and B need the same --seed and options."""
import json
import os
import sys

import numpy as np

import common as C
import score


def clear(z, sg):
  return (z["yr"] if sg > 0 else -z["yl"]).astype(float) - C.HALF_M


def verdict(ca, cb):
  ma, mb = float(ca.min()), float(cb.min())
  s = lambda c, th: float((c < th).sum() * C.DT)  # noqa: E731
  why = []
  if mb < min(ma, 0.30) - 0.02:
    why.append("clearance")
  if s(cb, 0.15) > s(ca, 0.15) + 0.10 + 1e-9:
    why.append("under 15 cm")
  if s(cb, 0.0) > s(ca, 0.0) + 0.05 + 1e-9:
    why.append("over the line")
  return why, ma, mb, s(ca, 0.15), s(cb, 0.15), s(ca, 0.0), s(cb, 0.0)


def main():
  ta, tb = sys.argv[1:3]
  opt = []
  for t in (ta, tb):
    with open(os.path.join(C.WORK, "runs", t, "run.json")) as f:
      j = json.load(f)
    opt.append({k: j[k] for k in ("seed", "options")})
  if opt[0] != opt[1]:
    raise SystemExit(f"different seed or options: {opt}")
  n, fails, dm = 0, [], []
  lo = int((C.PRE_S + C.SKIP_S) / C.DT)
  for road, _ in score.roads_of(ta, tb):
    za, zb = score.result(ta, road), score.result(tb, road)
    for a, b, sg in score.bends(za["k_lane"].astype(float), za["v"].astype(float)):
      i, j = max(a - 150, lo), min(b + 150, len(za["v"]))
      if j - i < 100:
        continue
      n += 1
      r = verdict(clear(za, sg)[i:j], clear(zb, sg)[i:j])
      dm.append(r[2] - r[1])
      if r[0]:
        fails.append((road, round(a * C.DT, 1), "right" if sg > 0 else "left", *r))
  print(f"{tb} against {ta}: {n} bends, {len(fails)} fail; smallest clearance new - today: median {100 * np.median(dm):+.1f} cm, "
        f"p1 {100 * np.percentile(dm, 1):+.1f}, worst {100 * min(dm):+.1f}")
  for f in fails:
    print(f"  FAIL {f[0]} at {f[1]} s {f[2]}: {', '.join(f[3])}; clearance {100 * f[4]:.1f} -> {100 * f[5]:.1f} cm, under 15 cm "
          f"{f[6]:.2f} -> {f[7]:.2f} s, over {f[8]:.2f} -> {f[9]:.2f} s")
  raise SystemExit(1 if fails else 0)


if __name__ == "__main__":
  main()
