#!/usr/bin/env python3
"""Choose the standard stretches from the extracted drives by fixed rules and write the list file.

  python stretches.py LIST [--count 72] [--segs 2,3] [--exclude DRIVE,...]      (environment: REPLAY_ARCHIVES)

A candidate is 2 or 3 whole 60 s segments in a row (alternating in the list) with lateral control on for at least half the time,
no gap in the record and the model's messages all through. Every segment is described by the seconds it holds of each kind below.
The stretches are taken one after the other: the next is the one that adds most to the kinds that are still short of their
share, sum over kinds of min(seconds, what is missing) / target. A drive already used counts 1 / (1 + 0.5 x times used), a later
drive a little more (up to +20 %), equal scores go to the later drive and the earlier segment. No random numbers: the same
archives give the same list. LIST has one 'DRIVE:A-B  kinds' line per stretch."""
import argparse
import os

import numpy as np

import replay_lib as rl

# kind: wanted share of all seconds
TARGET = dict(v0_30=0.12, v30_60=0.22, v60_90=0.25, v90_110=0.18, v110=0.08, bend_wide=0.14, bend_tight=0.07, s_bend=0.05, strict=0.06,
              light=0.08, onset=0.0004, blinker=0.07, lane_change=0.03, rain=0.08, weak_line=0.08, unsure_line=0.05, stop_go=0.04)


def kinds(d):
  """{kind: seconds per 60 s segment}, usable per segment"""
  T = np.asarray(d["T"], float)
  ns = int(T[-1] // rl.SEG_S)
  if ns < 1:
    return {}, np.zeros(0, bool)
  seg = np.clip((T // rl.SEG_S).astype(int), 0, ns)
  f = lambda k: np.nan_to_num(np.asarray(d[k], float))  # noqa: E731
  v, tq, k, lat = f("v"), np.abs(f("tq_s")), f("k_model"), f("lat") > 0
  press = f("pressed") > 0
  strict = press | (tq >= 180.0)
  on = strict & ~np.r_[False, strict[:-1]]
  bend = (np.abs(k) * (v / 3.6) ** 2 > 0.5) & (v > 20.0)              # planned side acceleration, m/s2
  sg = np.where(bend, np.sign(k), 0.0)

  def near(m, n=800):                                                # at least 0.4 s of m within 8 s
    c = np.r_[0, np.cumsum(m)]; i = np.arange(len(m))
    return c[np.minimum(i + n // 2, len(m))] - c[np.maximum(i - n // 2, 0)] > 40
  rain = f("rain_act") > 0 if "rain_act" in d else np.zeros(len(T), bool)
  if "wiper" in d:
    rain = rain | (f("wiper") > 0)
  weak = np.minimum(f("ll_p_l"), f("ll_p_r")) < 0.8
  unsure = np.maximum(f("ll_std_l"), f("ll_std_r")) > 0.15
  m = dict(v0_30=v < 30, v30_60=(v >= 30) & (v < 60), v60_90=(v >= 60) & (v < 90), v90_110=(v >= 90) & (v < 110), v110=v >= 110,
           bend_wide=bend & (np.abs(k) < 5e-3), bend_tight=bend & (np.abs(k) >= 5e-3), s_bend=near(sg > 0) & near(sg < 0), strict=strict,
           light=(tq >= 60) & (tq < 180) & ~press, onset=on, blinker=(f("lb") > 0) | (f("rb") > 0), lane_change=f("lcs") > 0, rain=rain,
           weak_line=weak & (v > 30), unsure_line=unsure & (v > 30), stop_go=(v < 15) & (v > 1))
  out = {q: np.bincount(seg[lat & x], minlength=ns + 1)[:ns] * 0.01 for q, x in m.items()}
  cnt = np.bincount(seg, minlength=ns + 1)[:ns]
  latn = np.bincount(seg[lat], minlength=ns + 1)[:ns]
  gap = np.zeros(ns + 1, bool); gap[seg[np.flatnonzero(np.diff(T) > 0.1)]] = True
  tm = np.asarray(d["model_t20"], float)
  mc = np.bincount(np.clip((tm // rl.SEG_S).astype(int), 0, ns), minlength=ns + 1)[:ns]
  return out, (cnt > 5800) & (latn > 0.5 * cnt) & ~gap[:ns] & (mc > 1150)


def main():
  ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
  ap.add_argument("out"); ap.add_argument("--count", type=int, default=72); ap.add_argument("--segs", default="2,3"); ap.add_argument("--exclude", default="")
  a = ap.parse_args()
  segs = [int(x) for x in a.segs.split(",")]
  skip = set(a.exclude.split(","))
  names = sorted(f[:-4] for f in os.listdir(rl.archive_dir()) if f.endswith(".npz") and "." not in f[:-4] and f[:-4] not in skip)
  Q = list(TARGET)
  info = {}
  need = ("T", "v", "tq_s", "k_model", "lat", "pressed", "lb", "rb", "lcs", "ll_p_l", "ll_p_r", "ll_std_l", "ll_std_r", "ll_y_l12", "model_t20",
          "rain_act", "wiper")
  for name in names:
    with np.load(os.path.join(rl.archive_dir(), name + ".npz"), allow_pickle=True) as z:
      if any(k not in z.files for k in need[:15]):
        print(f"{name}: columns missing, left out"); continue
      m, ok = kinds({k: z[k] for k in need if k in z.files})
    if ok.any():
      info[name] = np.stack([m[q] for q in Q]), ok
  order = sorted(info)
  cand = {w: [(i, s, info[n][0][:, s:s + w].sum(1)) for i, n in enumerate(order) for s in range(len(info[n][1]) - w + 1)
              if info[n][1][s:s + w].all()] for w in set(segs)}
  total = rl.SEG_S * sum(segs[i % len(segs)] for i in range(a.count))
  want = np.array([TARGET[q] for q in Q]) * total
  have, used, taken, chosen = np.zeros(len(Q)), np.zeros(len(order), int), {i: set() for i in range(len(order))}, []
  for c in range(a.count):
    w = segs[c % len(segs)]
    left = np.maximum(want - have, 0.0)
    best = None
    for i, s, x in cand[w]:
      if taken[i] & set(range(s, s + w)):
        continue
      sc = float((np.minimum(x, left) / want).sum() + 1e-3 * (x / want).sum()) / (1.0 + 0.5 * used[i]) * (1.0 + 0.2 * i / max(len(order) - 1, 1))
      key = (round(sc, 9), i, -s)
      if best is None or key > best[0]:
        best = key, i, s, x
    if best is None:
      break
    _, i, s, x = best
    have += x; used[i] += 1; taken[i] |= set(range(s, s + w))
    chosen.append((order[i], s, s + w - 1, x))
  chosen.sort(key=lambda r: (r[0], r[1]))
  with open(a.out + ".part", "w") as f:
    for name, s, e, x in chosen:
      f.write(f"{name}:{s}-{e}  " + ",".join(q for q, y, t in zip(Q, x, want, strict=True) if y > 1.5 * t * (e - s + 1) * rl.SEG_S / total) + "\n")
  os.replace(a.out + ".part", a.out)
  sec = sum(e - s + 1 for _, s, e, _ in chosen) * rl.SEG_S
  print(f"{len(chosen)} stretches, {sec / 60:.0f} min, about {int(sec * 100)} frames, {int((used > 0).sum())} of {len(names)} drives")
  print("minutes got / wanted: " + ", ".join(f"{q} {h / 60:.1f}/{t / 60:.1f}" for q, h, t in zip(Q, have, want, strict=True)))


if __name__ == "__main__":
  main()
