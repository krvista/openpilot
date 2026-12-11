"""roadsim_cal/validate.py - run the log estimator (the report 171 window + delay/lag fit, re-implemented here) on simulated driving, so a
chain preset can be compared with the logs THROUGH THE SAME (closed-loop-biased) ESTIMATOR.
Scenarios: noisy hands-off driving at 40 / 60 / 80 / 100 km/h, drives a1 / a7, 3 seeds, 600 s each, on (1) a winding road =
straight stretches + random curves (R 150-1500 m, 2-3 s ramps, lateral acceleration <= 2 m/s^2) and (2) a plain straight.
usage: python validate.py [preset ...]   (presets from cal.PRESETS)"""
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import roadsim_cal as rs  # noqa: E402
import cal  # noqa: E402

N = 1024; HOP = 512; F = np.fft.rfftfreq(N, 0.01); NB = int(np.searchsorted(F, 3.0)) + 1
AB = (0.0, 0.25, 0.6, 1e9)
PAIRS = (("kc", "wi"), ("wi", "md"), ("md", "ky"), ("kc", "ky"), ("wi", "ky"))
TD = np.arange(0.0, 0.62, 0.01); TAU = np.arange(0.0, 0.62, 0.01)


def road(v_kph, T, rng):
  n = int(T / 0.01); k = np.zeros(n); t = 0.0; v = v_kph / 3.6
  while t < T:
    straight = rng.uniform(5, 25); t += straight
    R = rng.uniform(max(150.0, v * v / 2.0), 1500.0); sg = rng.choice((-1, 1)); ramp = rng.uniform(2, 3); hold = rng.uniform(3, 12)
    tt = np.arange(n) * 0.01
    k += sg / R * np.clip((tt - t) / ramp, 0, 1) * np.clip((t + 2 * ramp + hold - tt) / ramp, 0, 1)
    t += 2 * ramp + hold
  return k


def spectra(P, speeds=(40, 60, 80, 100), seeds=(0, 1, 2), T=600.0):
  acc = {}
  for v in speeds:
    for sd in seeds:
      for dr, kind in (("a1", "wind"), ("a7", "wind"), ("a1", "straight"), ("a7", "straight")):
        rng = np.random.default_rng(1000 + sd)
        kr = road(v, T, rng) if kind == "wind" else np.zeros(int(T / 0.01))
        n = len(kr); scn = dict(name="val", v=np.full(n, v / 3.6), k_road=kr, d=np.full(n, 0.0))
        r = rs.simulate(scn, P=P, drive=dr, seed=sd)
        degk = np.interp(v, P["DEG_PER_K_KPH"], P["DEG_PER_K"])
        S = dict(kc=r["k_cmd"] * 1e3 * degk, wi=r["wire"], md=r["wheel"], ky=r["k_car"] * 1e3 * degk)
        win = np.hanning(N); t = np.arange(N)
        for i in range(3000, n - N, HOP):
          x = S["wi"][i:i + N]; X = np.fft.rfft(x - x.mean()); m = (F >= 0.1) & (F <= 2.0)
          a_ = float(np.sqrt(2 * np.sum(np.abs(X[m]) ** 2)) / N); a = int(np.searchsorted(AB, a_, side="right") - 1)
          Xs = {}
          for k_ in S:
            y = S[k_][i:i + N]; y = y - np.polyval(np.polyfit(t, y, 1), t); Xs[k_] = np.fft.rfft(y * win)[:NB]
          for p, (xa, ya) in enumerate(PAIRS):
            d = acc.setdefault((p, v, a), [np.zeros(NB), np.zeros(NB, complex), 0])
            d[0] += np.abs(Xs[xa]) ** 2; d[1] += np.conj(Xs[xa]) * Xs[ya]; d[2] += 1
  return acc


def fit(sxx, sxy, lo=0.1, hi=1.6):
  m = (F[:NB] >= lo) & (F[:NB] < hi); sxx = sxx[m]; H = sxy[m] / np.maximum(sxx, 1e-30); w = 2 * np.pi * F[:NB][m]
  M = np.exp(-1j * w[None, None, :] * TD[:, None, None]) / (1 + 1j * w[None, None, :] * TAU[None, :, None])
  K = np.real(np.sum(sxx * np.conj(M) * H, -1)) / np.sum(sxx * np.abs(M) ** 2, -1)
  err = np.sum(sxx * np.abs(H - K[..., None] * M) ** 2, -1); i, j = np.unravel_index(np.argmin(err), err.shape)
  return TD[i] + TAU[j], K[i, j]


def summary(acc, speeds=(40, 60, 80, 100)):
  out = {}
  for p, (xa, ya) in enumerate(PAIRS):
    for a in (None, 0, 2):
      keys = [k for k in acc if k[0] == p and (a is None or k[2] == a)]
      if not keys or sum(acc[k][2] for k in keys) < 8:
        continue
      sxx = sum(acc[k][0] for k in keys); sxy = sum(acc[k][1] for k in keys)
      out[(f"{xa}-{ya}", a)] = fit(sxx, sxy) + (sum(acc[k][2] for k in keys),)
  return out


if __name__ == "__main__":
  names = sys.argv[1:] or ["OLD", "CAL"]
  AN = {None: "all", 0: "small", 2: "large"}
  for nm in names:
    acc = spectra(rs.params(**cal.PRESETS[nm]))
    for (pn, a), (eq, K, n) in sorted(summary(acc).items(), key=lambda x: (x[0][0], str(x[0][1]))):
      print(f"{nm:8s} {pn:6s} {AN[a]:6s} n{n:4d}: eq {eq:.3f} K {K:.2f}", flush=True)
