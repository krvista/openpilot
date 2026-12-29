"""Shared parts of the closed-loop road test: paths, drive reading, filters.

Signs: wheel angle + = left; curvature, lane line positions, offsets, side acceleration + = right.
Paths come from the environment: REFEREE_RX = folder with the drives of tools/i6nv3_bench/route_extract.py (*.npz),
REFEREE_WORK = folder for the fit, the roads and the results (default: ./work beside this file)."""
import glob
import json
import os

import numpy as np
from scipy.ndimage import gaussian_filter1d

HERE = os.path.dirname(os.path.abspath(__file__))
WORK = os.environ.get("REFEREE_WORK", os.path.join(HERE, "work"))
RX = os.environ.get("REFEREE_RX", "")
DT = 0.01
HALF_M = 0.94              # camera to the outer tyre face
PRE_S = 3.0                # each road starts with this much recorded driving (warm-up, open loop)
SKIP_S = 2.0               # after the loop closes nothing is scored for this long


def drives():
  if not RX:
    raise SystemExit("set REFEREE_RX to the folder with the extracted drives")
  return sorted(p for p in glob.glob(os.path.join(RX, "*.npz")) if ".tmp" not in os.path.basename(p))


def load(path, keys):
  with np.load(path, allow_pickle=True) as z:
    return {k: z[k] for k in keys if k in z.files}


def smooth(x, s):
  """zero-phase Gaussian low-pass, s = sigma in seconds"""
  return gaussian_filter1d(np.asarray(x, float), s / DT, mode="nearest")


def runs(mask):
  e = np.flatnonzero(np.diff(np.r_[0, np.asarray(mask).astype(np.int8), 0]))
  return e.reshape(-1, 2)


def close_gaps(bad, n):
  """bad frames that are closer than n frames to each other become one bad stretch"""
  out = bad.copy()
  for a, b in runs(~bad):
    if b - a < n:
      out[a:b] = True
  return out


def fit_json():
  with open(os.path.join(WORK, "fit.json")) as f:
    return json.load(f)


def zigzag(x, th):
  """turning points of x with a swing over th: number of reversals"""
  n, hi, lo, sg = 0, x[0], x[0], 0
  for v in np.asarray(x).tolist():
    hi, lo = max(hi, v), min(lo, v)
    if sg >= 0 and v < hi - th:
      n += sg > 0; sg = -1; lo = v
    elif sg <= 0 and v > lo + th:
      n += sg < 0; sg = 1; hi = v
  return n
