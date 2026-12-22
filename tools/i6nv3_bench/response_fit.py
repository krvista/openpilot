"""Offline, 100 Hz TX-to-angle response diagnostic for v22 route extracts.

Use the decoded active 0x110 angle, not the requested angle. Fit only on
the prefix, then score both fixed references and the frozen first-order fit
on the suffix. This measures 10-tick angle changes during high authority.
It does not identify the response to gain changes, hand torque or a new road.

python tools/i6nv3_bench/response_fit.py drive.npz --split-s 960
"""
import argparse
import json

import numpy as np
from scipy.signal import lfilter


def _eligible(d):
  t = d["T"]
  dt = np.diff(t, prepend=np.nan)
  return ((d["tx_step_active"] == 2) & (d["tx_step_gain"] >= .95) & (d["tx_step_gain"] <= 1)
          & np.isfinite(d["tx_step_angle"]) & np.isfinite(d["mdps_ang2_hold"]) & np.isfinite(d["ang"])
          & (d["mdps_ang2_age"] >= 0) & (d["mdps_ang2_age"] < 30)
          & (d["hod"] == 0) & ~d["pressed"].astype(bool) & (np.abs(d["tq_s"]) < 120)
          & (d["v"] >= 50) & ~d["lb"].astype(bool) & ~d["rb"].astype(bool)
          & (dt > 0) & (dt < .03))


def _history(mask, n=55):
  # Do not admit histories spanning a missing sample, a hand or the train/test split.
  c = np.r_[0, np.cumsum(mask)]
  out = np.zeros(len(mask), dtype=bool)
  out[n-1:] = (c[n:] - c[:-n]) == n
  return np.flatnonzero(out)


def _change(y, i):
  return y[i] - y[i-10]


def _rmse(a):
  return float(np.sqrt(np.mean(np.square(a))))


def _fit(tx, y, train, test):
  a, b = _change(y, train), _change(y, test)
  best = None
  for tau in range(20, 161, 10):
    pole = np.exp(-10 / tau)
    filtered = lfilter([1 - pole], [1., -pole], tx)
    for lag in range(3, 22):
      x = _change(filtered, train - lag)
      power = float(x @ x)
      if power <= 1e-9:
        continue
      scale = float(x @ a) / power
      if not 0 < scale <= 2:
        continue
      score = _rmse(a - scale * x)
      if best is None or score < best[0]:
        best = score, lag, tau, scale, filtered
  if best is None or np.std(a) < .01:
    raise ValueError("Insufficient training excitation")
  score, lag, tau, scale, filtered = best
  return dict(lag_ticks=lag, tau_ms=tau, scale=scale, train_rmse_deg=score,
              test_rmse_deg=_rmse(b - scale * _change(filtered, test - lag)), test_signal_rms_deg=_rmse(b))


def evaluate(d, split_s):
  t = d["T"]
  if not np.isfinite(t).all() or np.any(np.diff(t) <= 0):
    raise ValueError("Expected a single chronological drive")
  ok = _eligible(d)
  train, test = _history(ok & (t < split_s)), _history(ok & (t >= split_s))
  if min(len(train), len(test)) < 200:
    raise ValueError("Need >=200 eligible ticks in each partition")
  tx = np.where(np.isfinite(d["tx_step_angle"]), d["tx_step_angle"], 0.)
  md = d["mdps_ang2_hold"]
  # Existing differential simulator's generic two-pole fallback, applied to TX.
  y = lfilter([.00625182, .00589563], [1., -1.8242161191179211, .8386773691522487], tx)
  ref = {str(lag): _rmse(_change(md, test) - _change(y, test - lag)) for lag in (9, 13)}
  return dict(split_s=float(split_s), train_ticks=len(train), test_ticks=len(test), mdps_two_pole_test_rmse_deg=ref,
              mdps=_fit(tx, md, train, test), sas=_fit(tx, d["ang"], train, test))


def main():
  p = argparse.ArgumentParser(description=__doc__)
  p.add_argument("npz")
  p.add_argument("--split-s", required=True, type=float, help="Cut on the extract T clock, in seconds")
  args = p.parse_args()
  with np.load(args.npz, allow_pickle=False) as data:
    result = evaluate(data, args.split_s)
  print(json.dumps(result, indent=2, allow_nan=False))


if __name__ == "__main__":
  main()
