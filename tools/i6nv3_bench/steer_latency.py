#!/usr/bin/env python3
"""i6n Phase 151 (report §185; from t205 measure/chain.py + stale.py): steering-command latency on a drive, post-drive only
(no runtime logging). card and controlsd share core 4; the questions are how often the car controller acts on a STALE
command and how often controlsd waits for card.

  stale-command ratio    carState intervals (consecutive card frames) with no new carControl in between: the car
                         controller's next step reuses the previous command (stale_pct); 2+ in one interval = double_pct
  apply time             card's sendcan - carState of the same frame (ms): the car controller's step
  controlsd wait ratio   selfdriveState -> carControl intervals in which card's sendcan came between the two: controlsd
                         was runnable but waited for card on the shared core (wait_pct), with the latency of both kinds
  by guard flags         the same split by carStateSP.steerGuardFlags of the frame: a Phase 145 clone running (bits 1-2:
                         the clone roughly doubles the car controller's step) / the Phase 151 rain output stage bound
                         (bits 5-7) / none

Usage:
  steer_latency.py <rlog / qlog files or a directory of them> [--json out.json] [--skip-s 60]
  steer_latency.py --pkl <t203 logging seg pkl files of one route>        (pre-extracted logMonoTime tables)
The analysis itself is analyse(T, gf_t=None, gf=None) on per-service sorted times (s); phase_tests/test_phase151 runs it
on synthetic tables."""
import argparse
import collections
import glob
import json
import os
import sys

import numpy as np

SERVICES = ('carState', 'selfdriveState', 'carControl', 'sendcan', 'carStateSP')
GF_CLONE = (1 << 1) | (1 << 2)
GF_RAIN = (1 << 5) | (1 << 6) | (1 << 7)


def _st(x):
  x = np.asarray(x, float)
  if len(x) == 0:
    return None
  return dict(n=int(len(x)), mean=round(float(x.mean()), 3), p50=round(float(np.percentile(x, 50)), 3),
              p90=round(float(np.percentile(x, 90)), 3), p99=round(float(np.percentile(x, 99)), 3), max=round(float(x.max()), 3))


def analyse(T, gf_t=None, gf=None, skip_s=0.0, max_lat_ms=15.0):
  """T: {service: sorted times (s)} with carState, carControl, sendcan, selfdriveState. gf_t / gf: carStateSP times and
  steerGuardFlags (optional). Returns a dict of the metrics (see the module doc)."""
  T = {k: np.sort(np.asarray(v, float)) for k, v in T.items()}
  t_start = T['carState'][0] + skip_s if len(T['carState']) else 0.0
  T = {k: v[v >= t_start] for k, v in T.items()}
  cs, cc, sc, sd = T['carState'], T['carControl'], T['sendcan'], T['selfdriveState']
  out = {}
  if len(cs) < 2 or len(cc) == 0:
    return dict(error='too few carState / carControl')
  # carControl received per card interval (cs[k-1], cs[k]]
  n = np.searchsorted(cc, cs[1:], 'right') - np.searchsorted(cc, cs[:-1], 'right')
  out['card_intervals'] = int(len(n))
  out['stale_pct'] = round(float((n == 0).mean() * 100.0), 3)
  out['double_pct'] = round(float((n >= 2).mean() * 100.0), 3)
  # apply time: the first sendcan after carState and before the next carState
  if len(sc):
    i = np.clip(np.searchsorted(sc, cs), 0, len(sc) - 1)
    nxt = np.r_[cs[1:], np.inf]
    ok = (sc[i] >= cs) & (sc[i] < nxt)
    apply_ms = (sc[i] - cs)[ok] * 1e3
    out['apply_ms'] = _st(apply_ms)
  else:
    ok = np.zeros(len(cs), bool)
    apply_ms = np.array([])
  # controlsd: selfdriveState -> the next carControl; waited = card's sendcan came in between
  if len(sd) and len(sc):
    j = np.clip(np.searchsorted(cc, sd), 0, len(cc) - 1)
    lat = (cc[j] - sd) * 1e3
    okl = (lat >= 0.0) & (lat < max_lat_ms)
    sd2, cc2, lat = sd[okl], cc[j[okl]], lat[okl]
    k = np.clip(np.searchsorted(sc, sd2), 0, len(sc) - 1)
    waited = (sc[k] >= sd2) & (sc[k] < cc2)
    out['controlsd_wait_pct'] = round(float(waited.mean() * 100.0), 3) if len(waited) else None
    out['sd_to_cc_ms'] = dict(all=_st(lat), waited=_st(lat[waited]), not_waited=_st(lat[~waited]))
  # by guard flags of the card frame
  if gf_t is not None and gf is not None and len(gf_t):
    gf_t = np.asarray(gf_t, float); gf = np.asarray(gf, int)
    g = gf[np.clip(np.searchsorted(gf_t, cs, 'right') - 1, 0, len(gf) - 1)]
    gi = g[1:]
    byg = {}
    for name, m in (('clone', (gi & GF_CLONE) != 0), ('rain_stage', ((gi & GF_RAIN) != 0) & ((gi & GF_CLONE) == 0)),
                    ('none', (gi & (GF_CLONE | GF_RAIN)) == 0)):
      if m.sum() == 0:
        continue
      d = dict(intervals=int(m.sum()), stale_pct=round(float((n[m] == 0).mean() * 100.0), 3),
               double_pct=round(float((n[m] >= 2).mean() * 100.0), 3))
      ga = g[ok]
      sel = ((ga & GF_CLONE) != 0) if name == 'clone' else (
        (((ga & GF_RAIN) != 0) & ((ga & GF_CLONE) == 0)) if name == 'rain_stage' else ((ga & (GF_CLONE | GF_RAIN)) == 0))
      d['apply_ms'] = _st(apply_ms[sel]) if len(apply_ms) else None
      byg[name] = d
    out['by_guard_flags'] = byg
  return out


def _read_rlogs(paths):
  from openpilot.tools.lib.logreader import LogReader
  T = collections.defaultdict(list)
  gf_t, gf = [], []
  for p in paths:
    for m in LogReader(p):
      w = m.which()
      if w in SERVICES:
        t = m.logMonoTime * 1e-9
        T[w].append(t)
        if w == 'carStateSP':
          gf_t.append(t)
          gf.append(int(getattr(m.carStateSP, 'steerGuardFlags', 0)))
  return T, gf_t, gf


def _read_pkls(paths):
  import pickle
  T = collections.defaultdict(list)
  for f in sorted(paths, key=lambda f: int(os.path.basename(f).split('_')[-1].split('.')[0]) if f.split('_')[-1][:-4].isdigit() else 0):
    with open(f, 'rb') as fh:
      R = pickle.load(fh)
    for w in SERVICES:
      if w in R['T']:
        T[w].append(np.asarray(R['T'][w], float) * 1e-9)
  return {w: np.concatenate(v) for w, v in T.items()}, None, None


def main(argv=None):
  ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
  ap.add_argument('paths', nargs='+')
  ap.add_argument('--pkl', action='store_true', help='inputs are pre-extracted logging pkl files (t203 format)')
  ap.add_argument('--skip-s', type=float, default=60.0, help='skip the first seconds (start-up)')
  ap.add_argument('--json', default=None)
  a = ap.parse_args(argv)
  files = []
  for p in a.paths:
    files += sorted(glob.glob(os.path.join(p, '*'))) if os.path.isdir(p) else [p]
  if a.pkl:
    T, gt, g = _read_pkls(files)
  else:
    T, gt, g = _read_rlogs(files)
  res = analyse(T, gt, g, skip_s=a.skip_s)
  print(json.dumps(res, indent=1))
  if a.json:
    with open(a.json, 'w') as f:
      json.dump(res, f, indent=1)
  return res


if __name__ == '__main__':
  main(sys.argv[1:])
