#!/usr/bin/env python3
"""Are two replays equal? python ident.py A B   (two npz files of arm.py, or two folders with the same file names)
Prints the number of differing frames per column, over all files; exit 0 = every column of every file is equal, 1 = not."""
import os
import sys

import numpy as np


def pairs(a, b):
  if not os.path.isdir(a):
    return [(a, b)], []
  fa, fb = ({f for f in os.listdir(p) if f.endswith(".npz")} for p in (a, b))
  return [(os.path.join(a, f), os.path.join(b, f)) for f in sorted(fa & fb)], sorted(fa ^ fb)


def differs(x, y):
  """per frame: not the same value (NaN equals NaN)"""
  if x.shape != y.shape:
    return None
  ne = x != y
  return ne & ~((x != x) & (y != y)) if x.dtype.kind == "f" else ne


def main():
  if len(sys.argv) != 3:
    raise SystemExit(__doc__)
  todo, alone = pairs(sys.argv[1], sys.argv[2])
  count, frames, files, shape = {}, 0, 0, []
  for pa, pb in todo:
    with np.load(pa) as za, np.load(pb) as zb:
      frames += len(za["idx"])
      hit = False
      for k in sorted((set(za.files) | set(zb.files)) - {"meta"}):
        ne = differs(za[k], zb[k]) if k in za.files and k in zb.files else None
        if ne is None:
          shape.append(f"{os.path.basename(pa)}:{k}"); hit = True
          continue
        count[k] = count.get(k, 0) + int(ne.sum()); hit |= bool(ne.any())
      files += hit
  bad = {k: n for k, n in count.items() if n}
  print(f"{len(todo)} files, {frames} frames, {files} files differ; columns equal {len(count) - len(bad)} of {len(count)}")
  for k, n in sorted(bad.items(), key=lambda x: -x[1]):
    print(f"  {k:15s} {n:9d}  {100.0 * n / max(frames, 1):7.3f} %")
  if shape:
    print("  other shape or missing:", *shape[:10])
  if alone:
    print(f"  {len(alone)} files are in one folder only: {' '.join(alone[:5])}")
  same = bool(todo) and not (bad or shape or alone)
  print("EQUAL" if same else "DIFFERENT")
  sys.exit(0 if same else 1)


if __name__ == "__main__":
  main()
