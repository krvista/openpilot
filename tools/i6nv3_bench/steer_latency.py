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

Phase 168 (timing chain, rlog only; --chain): camera EOF -> modelV2 -> controlsState -> the 0x110 sendcan -> 0xCB, on
native logMonoTime, one piece per input file (a segment):
  eof_to_model_ms        modelV2 publish - its timestampEof
  plan_age_controls_ms   controlsState publish - the EOF of the plan it used (modeld assumes 50 + 25 = 75 ms)
  can_to_sendcan_ms      the 0x110 sendcan - the can batch before it (card's work before the send; p50 / p90)
  plan_age_sendcan_ms    the 0x110 sendcan - the EOF of the plan behind it (card frame -> its carControl -> that tick)
  relay                  0xCB frames matched to the sent 0x110 by (angle, gain), unique among the last 8 sent: the ADAS
                         controller repeats / advances / skips op frames; sendcan -> first 0xCB with that frame takes
                         one of two values per drive (RELAY_SPLIT_MS: a power-cycle state of the controller, not a build)
  cb_gain_step           largest 0xCB ACI gain change between consecutive frames (the controller slews 0.1 per frame)
  tick_phase             share of the wire movement by tick inside a 20 Hz plan and the model action step in wheel
                         degrees (above 60 km/h, hands off) - descriptive, depends on the road
  limits                 CHAIN_LIMITS of the post-drive check (True = within)

Usage:
  steer_latency.py <rlog / qlog files or a directory of them> [--json out.json] [--skip-s 60] [--chain]
  steer_latency.py --pkl <t203 logging seg pkl files of one route>        (pre-extracted logMonoTime tables)
  steer_latency.py --chain --save-events <dir> <rlogs>     then     steer_latency.py --events <dir>/*.npz
The analysis itself is analyse(T, gf_t=None, gf=None) on per-service sorted times (s); phase_tests/test_phase151 runs it
on synthetic tables. chain(pieces) is the Phase 168 part (phase_tests/test_phase168)."""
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
# Phase 168: post-drive limits of the timing chain (e8, 39 segments: 113.2 / 51.5 ms, 0 gaps)
CHAIN_LIMITS = dict(plan_age_sendcan_p99_ms=120.0, eof_to_model_p99_ms=55.0, model_gaps_steering=0)
RELAY_SPLIT_MS = 31.5   # sendcan -> 0xCB: 27.3-29.7 ms on 18 drives, 33.2-33.9 ms on 10, constant within a drive
CB_GAIN_SLEW = 25       # 0xCB ACI gain counts (0.004) per frame = 0.1
CHAIN_KEYS = ('t_model', 'eof', 'model_k', 't_ctl', 'plan', 't_can', 't_cs', 'cs', 't_cc', 'cc', 't_tx', 'tx', 't_cb', 'cb')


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


def _chain_piece(E):
  """One continuous piece (a segment): raw samples of every chain stage, integer ns. E: t_model / eof (modelV2
  logMonoTime, timestampEof), t_ctl / plan (controlsState, lateralPlanMonoTime), t_can, t_cs, t_cc, t_tx / tx (0x110 in
  sendcan: angle, gain, active), t_cb / cb (0xCB on bus 1: angle, gain); for the tick phase also cs (vEgo m/s, torque,
  pressed), cc (steeringAngleDeg, curvature) and model_k (action.desiredCurvature)."""
  tm, eof, tc, pl = E['t_model'], E['eof'], E['t_ctl'], E['plan']
  tcs, tcc, ttx, tcan, tcb = E['t_cs'], E['t_cc'], E['t_tx'], E['t_can'], E['t_cb']
  tx, cb = E['tx'], E['cb']
  if min(len(tm), len(tc), len(tcs), len(tcc), len(ttx), len(tcan)) < 2:
    return {}
  R = dict(eof_model=tm - eof)
  mi = np.clip(np.searchsorted(tm, pl), 0, len(tm) - 1)
  R['age_ctl'] = (tc - eof[mi])[tm[mi] == pl]
  kc = np.searchsorted(tcan, ttx) - 1
  R['can_tx'] = (ttx - tcan[np.clip(kc, 0, None)])[kc >= 0]
  # the plan behind a 0x110: its card frame -> the carControl that frame had -> the controlsd tick of it -> its plan
  ci = np.searchsorted(tcs, ttx) - 1
  cu = np.searchsorted(tcc, tcs[np.clip(ci, 0, None)] - 100_000) - 1
  k2 = np.clip(np.searchsorted(tc, tcc[np.clip(cu, 0, None)] + 500_000) - 1, 0, None)
  mi2 = np.clip(np.searchsorted(tm, pl[k2]), 0, len(tm) - 1)
  R['age_tx'] = (ttx - eof[mi2])[(ci >= 0) & (cu >= 0) & (tm[mi2] == pl[k2])]
  # a model publish interval above 100 ms with the 0x110 before it active (the log is continuous inside a piece)
  j = np.clip(np.searchsorted(ttx, tm[1:]) - 1, 0, None)
  R['model_gap'] = (np.diff(tm) > 100_000_000) & (tx[j, 2] > 0)
  if len(tcb) > 8:
    # 0xCB -> the sent frame it carries: the same (angle, gain), unique among the 8 latest 0x110 before it
    ka, kg = np.round(tx[:, 0] * 10).astype(np.int64), np.round(tx[:, 1] * 250).astype(np.int64)
    ca, cg = np.round(cb[:, 0] * 10).astype(np.int64), np.round(cb[:, 1] * 250).astype(np.int64)
    il = np.searchsorted(ttx, tcb, 'right') - 1
    hit = np.full(len(cb), -1)
    nm = np.zeros(len(cb), int)
    for k in range(8):
      i = np.clip(il - k, 0, None)
      m = (il - k >= 0) & (ka[i] == ca) & (kg[i] == cg)
      nm += m
      hit = np.where(m & (hit < 0), i, hit)
    last = np.clip(il, 0, None)
    u = (tx[last, 2] > 0) & (tx[last, 1] > 0) & (il >= 8) & (nm == 1)
    R['adv'] = (hit[1:] - hit[:-1])[u[1:] & u[:-1]]
    first = np.r_[False, hit[1:] != hit[:-1]] & u & np.r_[False, u[:-1]]
    R['tx_cb'] = (tcb - ttx[np.clip(hit, 0, None)])[first]
    R['cb_dg'] = np.diff(cg)
    R['tx_dg'] = np.diff(kg)
  if len(E.get('cs', ())) == len(tcs):
    cs = E['cs'][np.clip(ci, 0, None)]
    plan_tx = pl[k2]
    idx = np.arange(len(ttx))
    phase = idx - np.maximum.accumulate(np.where(np.r_[True, np.diff(plan_tx) != 0], idx, 0))
    okf = (tx[:, 2] > 0) & (tx[:, 1] > 0.5) & (cs[:, 0] * 3.6 > 60.0) & (cs[:, 2] == 0) & (np.abs(cs[:, 1]) < 80.0)
    okd = okf & np.r_[False, okf[:-1]]
    R['phase'] = np.clip(phase, 0, 6)[okd]
    R['dwire'] = np.r_[0.0, np.abs(np.diff(tx[:, 0]))][okd]
    cc = E.get('cc', np.zeros((0, 2)))
    kk = np.abs(cc[:, 1]) > 2e-4
    if kk.sum() > 100 and len(E.get('model_k', ())) == len(tm):
      used = np.zeros(len(tm), bool)
      used[np.unique(mi2[okf])] = True
      # wheel degrees per curvature: one median ratio per piece (scale only, about +-30 %)
      R['action_step'] = (np.abs(np.diff(E['model_k'])) * np.median(np.abs(cc[kk, 0] / cc[kk, 1])))[used[1:]]
  return R


def chain(pieces):
  """Phase 168: the timing chain pooled over pieces (see the module doc). Returns a dict; 'limits' holds the post-drive
  check against CHAIN_LIMITS."""
  P = collections.defaultdict(list)
  for E in pieces:
    for k, v in _chain_piece(E).items():
      P[k].append(np.asarray(v))
  C = {k: np.concatenate(v) for k, v in P.items()}
  if 'age_tx' not in C:
    return dict(error='no chain events')

  def ms(k):
    return _st(C[k] * 1e-6) if k in C else None
  out = dict(pieces=len(pieces), eof_to_model_ms=ms('eof_model'), plan_age_controls_ms=ms('age_ctl'),
             can_to_sendcan_ms=ms('can_tx'), plan_age_sendcan_ms=ms('age_tx'), model_gaps_steering=int(C['model_gap'].sum()))
  if len(C.get('adv', ())):
    adv, lat = C['adv'], C['tx_cb'] * 1e-6
    mean = float(lat.mean()) if len(lat) else float('nan')
    out['relay'] = dict(pairs=int(len(adv)), repeat_pct=round(float((adv == 0).mean() * 100.0), 2),
                        advance_pct=round(float((adv == 1).mean() * 100.0), 2), skip_pct=round(float((adv >= 2).mean() * 100.0), 2),
                        sendcan_to_cb_ms=round(mean, 2), n=int(len(lat)),
                        state=('fast' if mean < RELAY_SPLIT_MS else 'slow') if len(lat) >= 100 else 'unknown')
    dg, og = C['cb_dg'], C['tx_dg']
    out['cb_gain_step'] = dict(frames=int(len(dg)), max_up=round(float(dg.max()) * 0.004, 3), max_down=round(float(dg.min()) * 0.004, 3),
                               down=int((dg < 0).sum()), down_at_slew=int((dg == -CB_GAIN_SLEW).sum()),
                               over_slew=int((np.abs(dg) > CB_GAIN_SLEW).sum()),
                               op_drops_over_slew=int((og < -CB_GAIN_SLEW).sum()), op_max_drop=round(float(og.min()) * 0.004, 3))
  if len(C.get('phase', ())):
    ph, dw = C['phase'], C['dwire']
    tot = float(dw.sum())
    tp = dict(n=int(len(ph)), p_step=[round(float((dw[ph == p] > 0.05).mean()), 4) if (ph == p).any() else None for p in range(5)],
              move_share=[round(float(dw[ph == p].sum() / tot), 4) if tot > 0 else None for p in range(5)])
    if len(C.get('action_step', ())):
      a = C['action_step']
      tp['action_step_deg'] = dict(n=int(len(a)), p50=round(float(np.percentile(a, 50)), 3), p90=round(float(np.percentile(a, 90)), 3),
                                   p99=round(float(np.percentile(a, 99)), 3))
    out['tick_phase'] = tp
  out['limits'] = dict(plan_age_sendcan_p99=out['plan_age_sendcan_ms']['p99'] <= CHAIN_LIMITS['plan_age_sendcan_p99_ms'],
                       eof_to_model_p99=out['eof_to_model_ms']['p99'] <= CHAIN_LIMITS['eof_to_model_p99_ms'],
                       model_gaps_steering=out['model_gaps_steering'] <= CHAIN_LIMITS['model_gaps_steering'])
  return out


def _chain_collect(D, m, w, parse_lkas_alt, parse_cb):
  t = m.logMonoTime
  if w == 'modelV2':
    D['model'].append((t, m.modelV2.timestampEof, m.modelV2.action.desiredCurvature))
  elif w == 'controlsState':
    D['ctl'].append((t, m.controlsState.lateralPlanMonoTime))
  elif w == 'carState':
    D['cs'].append((t, m.carState.vEgo, m.carState.steeringTorque, m.carState.steeringPressed))
  elif w == 'carControl':
    D['cc'].append((t, m.carControl.actuators.steeringAngleDeg, m.carControl.actuators.curvature))
  elif w == 'sendcan':
    for c in m.sendcan:
      if c.address == 0x110 and len(c.dat) >= 13:
        D['tx'].append((t, *parse_lkas_alt(c.dat)[:3]))
  elif w == 'can':
    D['can'].append((t,))
    for c in m.can:
      if c.src == 1 and c.address == 0xCB and len(c.dat) >= 9:
        D['cb'].append((t, *parse_cb(c.dat)[:2]))


def _chain_events(D):
  """Rows of _chain_collect -> the arrays of _chain_piece (times and plan / EOF stamps stay exact int64)."""
  def col(k, i, dt=np.int64):
    return np.array([r[i] for r in D[k]], dt)

  def val(k, n):
    return np.array([r[1:1 + n] for r in D[k]], float).reshape(len(D[k]), n)
  return dict(t_model=col('model', 0), eof=col('model', 1), model_k=col('model', 2, float), t_ctl=col('ctl', 0), plan=col('ctl', 1),
              t_can=col('can', 0), t_cs=col('cs', 0), cs=val('cs', 3), t_cc=col('cc', 0), cc=val('cc', 2),
              t_tx=col('tx', 0), tx=val('tx', 3), t_cb=col('cb', 0), cb=val('cb', 2))


def _read_rlogs(paths, pieces=None):
  from openpilot.tools.lib.logreader import LogReader
  T = collections.defaultdict(list)
  gf_t, gf = [], []
  if pieces is not None:
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    from route_extract import parse_cb, parse_lkas_alt
  for p in paths:
    D = collections.defaultdict(list)
    for m in LogReader(p):
      w = m.which()
      if pieces is not None:
        _chain_collect(D, m, w, parse_lkas_alt, parse_cb)
      if w in SERVICES:
        t = m.logMonoTime * 1e-9
        T[w].append(t)
        if w == 'carStateSP':
          gf_t.append(t)
          gf.append(int(getattr(m.carStateSP, 'steerGuardFlags', 0)))
    if pieces is not None:
      pieces.append(_chain_events(D))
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
  ap.add_argument('--chain', action='store_true', help='Phase 168: also the timing chain (rlogs; one piece per file)')
  ap.add_argument('--save-events', default=None, metavar='DIR', help='keep the chain events of every file (npz); implies --chain')
  ap.add_argument('--events', action='store_true', help='inputs are chain event files written by --save-events (chain only)')
  a = ap.parse_args(argv)
  files = []
  for p in a.paths:
    files += sorted(glob.glob(os.path.join(p, '*'))) if os.path.isdir(p) else [p]
  pieces = [] if (a.chain or a.events or a.save_events) else None
  if a.save_events:
    os.makedirs(a.save_events, exist_ok=True)
  if a.events:
    for f in files:
      with np.load(f) as z:
        pieces.append({k: z[k] for k in CHAIN_KEYS})
    res = {}
  elif a.pkl:
    T, gt, g = _read_pkls(files)
  else:
    T, gt, g = _read_rlogs(files, pieces)
  if not a.events:
    res = analyse(T, gt, g, skip_s=a.skip_s)
  if pieces is not None:
    res['chain'] = chain(pieces)
    if a.save_events:
      for f, E in zip(files, pieces):
        np.savez_compressed(os.path.join(a.save_events, os.path.basename(f) + '.events.npz'), **E)
  print(json.dumps(res, indent=1))
  if a.json:
    with open(a.json, 'w') as f:
      json.dump(res, f, indent=1)
  return res


if __name__ == '__main__':
  main(sys.argv[1:])
