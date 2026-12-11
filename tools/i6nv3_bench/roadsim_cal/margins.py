"""roadsim_cal/margins.py - HEAD closed-loop gain / delay margins on roadsim_cal for chain presets (cal.PRESETS) at the standard
scenarios. Linear chain, no noise (as roadsim.margins). Gain margin = factor on ACT_GAIN at which a sustained oscillation
appears; delay margin = extra transport delay (s) at which it appears.
  straight  50-120 km/h, start 25 cm off (roadsim.margins)
  curve     constant-radius road R 40 / 60 / 80 / 150 / 250 / 500 m at a typical speed, start 25 cm off, left and right (min)
  s-bend    right-left S (k = +-1/R, 2.5 s ramps, 6 s holds) then 40 s straight: the extra delay (s) at which the
            post-exit residual does not decay (ptp over the last 10 s > 4 cm and > 0.7 x the 10 s before) or the peak
            tracking error doubles vs. no extra delay; also the peak error (cm) at 0 extra delay
Models: nominal, stiff, lagged (roadsim.ENSEMBLE). Drive 'none'.
usage: python margins.py [preset ...]  -> margins_<preset>.json + table"""
import json
import os
import sys
from multiprocessing import Pool

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import roadsim_cal as rs  # noqa: E402
import cal  # noqa: E402

DT = 0.01
STRAIGHTS = (50, 60, 70, 80, 90, 100, 110, 120)
CURVES = ((40, 30), (60, 40), (80, 50), (150, 60), (250, 80), (500, 100))       # (R m, km/h)
SBENDS = ((60, 40), (150, 60), (300, 80), (600, 100))
ENS = ("nominal", "stiff", "lagged")


def _osc_curve(v_kph, R, sg, P, ens):
  n = int(90 / DT); sc = dict(name="m", v=np.full(n, v_kph / 3.6), k_road=np.full(n, sg / R), e0=0.25)
  r = rs.simulate(sc, P=P, ens=ens, noise=False)
  x = r["e"][-2500:]; y = r["e"][-6000:-3500]
  return (np.ptp(x) > 0.04 and np.ptp(x) > 0.7 * np.ptp(y)) or not np.isfinite(x).all() or np.abs(x).max() > 3.0


def bis(bad, lo, hi, tol):
  if not bad(hi):
    return hi
  while hi - lo > tol:
    m = 0.5 * (lo + hi)
    if bad(m):
      hi = m
    else:
      lo = m
  return 0.5 * (lo + hi)


def curve_margins(v, R, P, ens, gmax=8.0, dmax=1.2):
  P = dict(P, LINEAR=True); out = []
  for sg in (1, -1):
    g = bis(lambda x: _osc_curve(v, R, sg, dict(P, ACT_GAIN=P["ACT_GAIN"] * x), ens), 1.0, gmax, 0.05)
    d = bis(lambda x: _osc_curve(v, R, sg, dict(P, EXTRA_DELAY_S=x), ens), 0.0, dmax, 0.01)
    out.append((g, d))
  return min(o[0] for o in out), min(o[1] for o in out)


def sbend(v, R, P, ens, extra=0.0):
  sc = rs.synthetic("s_curve", v_kph=v, k=1.0 / R, pre_s=20.0, T=20.0 + 4 * 2.5 + 12.0 + 40.0)
  r = rs.simulate(sc, P=dict(P, LINEAR=True, EXTRA_DELAY_S=extra), ens=ens, noise=False)
  e = r["e"]; i0 = int(20.0 / DT); base = e[i0 - 200:i0].mean(); x = (e - base) * 100
  ex = int(sc["events"]["exit_t"] / DT)
  peak = float(np.abs(x[i0:ex + 500]).max()); a = x[-1000:]; b = x[-2000:-1000]
  osc = (np.ptp(a) > 4.0 and np.ptp(a) > 0.7 * np.ptp(b)) or not np.isfinite(x).all() or np.abs(x).max() > 300
  return peak, bool(osc)


def sbend_margin(v, R, P, ens, dmax=1.2):
  p0, _ = sbend(v, R, P, ens)
  def bad(d):
    p, o = sbend(v, R, P, ens, d)
    return o or p > 2.0 * p0
  return p0, bis(bad, 0.0, dmax, 0.01)


def job(args):
  kind, pre, ens, a, b = args
  P = rs.params(**cal.PRESETS[pre])
  if kind == "straight":
    m = rs.margins(a, P=P, ens=ens); return args, (m["gain_margin"], m["delay_margin_s"])
  if kind == "curve":
    return args, curve_margins(b, a, P, ens)
  return args, sbend_margin(b, a, P, ens)


if __name__ == "__main__":
  pres = sys.argv[1:] or ["OLD", "CAL", "CAL_HI", "CAL_SMALL"]
  jobs = []
  for pre in pres:
    for ens in ENS:
      jobs += [("straight", pre, ens, v, None) for v in STRAIGHTS]
      jobs += [("curve", pre, ens, R, v) for R, v in CURVES]
      jobs += [("sbend", pre, ens, R, v) for R, v in SBENDS]
  with Pool(4) as p:
    res = dict(p.map(job, jobs))
  out = {"|".join(map(str, k)): v for k, v in res.items()}
  json.dump(out, open(os.path.join(HERE, "margins_" + "_".join(pres) + ".json"), "w"), indent=0)
  for ens in ENS:
    print(f"\n== {ens}: gain margin x / delay margin s (s-bend: peak cm at 0 extra / delay margin s)")
    for kind, lst in (("straight", [(v, None) for v in STRAIGHTS]), ("curve", CURVES), ("sbend", SBENDS)):
      for a, b in lst:
        lab = f"{kind} {a}" + (" km/h" if kind == "straight" else f" m @{b}")
        row = []
        for pre in pres:
          x = res[(kind, pre, ens, a, b)]
          row.append(f"{pre} {x[0]:.2f}/{x[1]:.2f}" if kind != "sbend" else f"{pre} {x[0]:.1f}cm/{x[1]:.2f}")
        print(f"  {lab:18s} " + " | ".join(row), flush=True)
