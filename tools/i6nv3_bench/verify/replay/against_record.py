#!/usr/bin/env python3
"""How well does a replay repeat the drive? python against_record.py FILE.npz|FOLDER [...]   (environment: REPLAY_ARCHIVES)

Per file and in all: the replayed bus angle, gain and request against the recorded ones (tx_step_angle, tx_step_gain, cc_used), on
frames where both sides steer, the first 20 s left out (the lane integral starts at zero). Printed: bias, median, 90 % and 99 % of
the absolute difference, frames within 0.1 / 0.3 deg, and the frames
where only one side steers. The commit of the drive is printed: another build than the tree in use differs for that reason also."""
import os
import sys

import numpy as np

import replay_lib as rl


def main():
  files = []
  for a in sys.argv[1:]:
    files += sorted(os.path.join(a, f) for f in os.listdir(a) if f.endswith(".npz")) if not a.endswith(".npz") else [a]
  if not files:
    raise SystemExit(__doc__)
  cache, acc = {}, []

  def row(name, e, q, g, n1):
    f = lambda x: f"{x.mean():+.3f} {np.median(abs(x)):.3f} {np.percentile(abs(x), 90):.3f} {np.percentile(abs(x), 99):.3f}"  # noqa: E731
    print(f"{name:28s} {len(e):8d} | {f(e)} {100 * np.mean(abs(e) < .105):5.1f} {100 * np.mean(abs(e) < .305):5.1f} | {f(q)} | {f(g)} "
          f"{100 * np.mean(abs(g) < .006):5.1f} | {n1}")
  print("stretch, frames | bus angle: bias median 90% 99% (deg), % within 0.1 / 0.3 | request: the same four | gain: the same four, % equal | one side only")
  for p in files:
    text = str(np.load(p)["meta"]).split("; ")[1][8:]
    name = text.rpartition(":")[0]
    if name not in cache:
      cache.clear()
      with np.load(os.path.join(rl.archive_dir(), name + ".npz"), allow_pickle=True) as z:
        cache[name] = {k: z[k] for k in ("tx_step_angle", "tx_step_gain", "tx_step_active", "cc_used", "commit")}
    d = cache[name]
    with np.load(p) as z:
      i, bus, on, req, g = z["idx"], z["bus"].astype(float), z["on"], z["request"].astype(float), z["gain"].astype(float)
    late = np.arange(len(i)) >= 2000
    act = d["tx_step_active"][i] == 2
    m = late & on & act
    if m.sum() < 100:
      print(f"{text}: no frames"); continue
    x = (bus - d["tx_step_angle"][i])[m], (req - d["cc_used"][i])[m], (g - d["tx_step_gain"][i])[m], int((late & (on != act)).sum())
    acc.append(x)
    row(f"{text} {str(d['commit'])[:9]}", *x)
  if len(acc) > 1:
    row("all", *(np.concatenate([x[j] for x in acc]) for j in range(3)), sum(x[3] for x in acc))


if __name__ == "__main__":
  main()
