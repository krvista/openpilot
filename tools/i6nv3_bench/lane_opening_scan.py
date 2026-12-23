#!/usr/bin/env python3
"""i6n Phase 205: scan for lane openings. Post-drive only, on route_extract archives with the model's lane lines
(ll_y_* / ll_p_*, v20 and later); nothing here runs in the car.

  lane_opening_scan.py <archives> [--depart-m 0.40] [--keep-p 0.8]

Where a lane widens to one side (an exit, a bay, the start of a second lane) the midpoint of the two lines moves toward
the opening although the road goes on along the other line. This lists every hands-free window where that could have
steered the car, how far the car moved toward the opening, and what followed.

An opening: the model's lane width (right line - left line at the car) grows by --depart-m or more within 1 s. The KEPT
line is the one with the higher probability at that row; its median probability over the second before must be --keep-p
or more. The other line is the one that departs. The window must be hands-free (takeover_ledger.py's hand test: no press
flag, no sustained same-sign torque, no light hold in the 1.5 s up to that row), op steering, above 20 km/h. Windows
with a blinker or a lane change from 1 s before to 3 s after are counted apart and not listed. Rows within 3 s of an
event belong to it.

Per event (t0 = 1 s before the row where the growth is reached):
  moved      the kept line's distance at the hand's first row (or, with no hand within 3 s after t0, its largest value in
             those 3 s) less its distance at t0, by the model's line and by the factory camera where that line is
             readable: + = the car went toward the opening. 'peak' is the largest value within 3 s whatever the hands did
  req        the largest change of the request toward the opening within 2 s after t0 (deg)
  followed   'hand back' / 'hand with': a hand within 3 s, pushing toward the kept line / toward the opening, with the
             time from t0 to its first row and to the press flag; 'blinker' within 5 s; else 'none'
  bend       the measured curvature 2 s to 4 s after the row, signed toward the opening (x 1e3): a road that then bends
             that way can explain an early turn-in
  HOD        the car's hands-on label at t0 (a table column only)
  log        whether the build's own opening flag for that side (cc_lane_open of a route_extract v24 archive, logged from
             Phase 205 on) was set between t0 and 3 s after; '-' in a log without the flag

One archive per drive (equal first rows are read once). Turn sign: curvature > 0 is a right turn, wheel angle and
torque > 0 are to the left."""
import argparse
import importlib.util
import os
import sys

import numpy as np

DEPART_M = 0.40                             # the lane width grows this much ...
DEPART_ROWS = 100                           # ... within this many rows
KEEP_P = 0.8                                # the kept line's median probability over the second before
FREE_BEFORE = 150                           # rows up to the event without a hand or a light hold
AFTER_ROWS = 300                            # what followed is read this far after t0
SAME_ROWS = 300                             # rows this close to an event belong to it
WIDTH_M = (2.0, 6.5)                        # lane widths read as a lane, before and after
OPEN_LOG = {'L': 1, 'R': 2}                 # column cc_lane_open of a route_extract v24 archive (Phase 205 log): the lane opens to that side


def _ledger():
  """takeover_ledger.py from this directory (the hand test and the column fallbacks are its own)."""
  if 'i6n_takeover_ledger' not in sys.modules:
    spec = importlib.util.spec_from_file_location('i6n_takeover_ledger', os.path.join(os.path.dirname(os.path.abspath(__file__)), 'takeover_ledger.py'))
    mod = importlib.util.module_from_spec(spec)
    sys.modules['i6n_takeover_ledger'] = mod
    spec.loader.exec_module(mod)
  return sys.modules['i6n_takeover_ledger']


def scan(d, depart_m=DEPART_M, keep_p=KEEP_P):
  tl = _ledger()
  S, H = tl.signals(d), tl.hands(d)
  n, t, tq = S['n'], S['t'], S['tq']
  dist = {'L': S['mL'] + tl.HALF_W, 'R': S['mR'] + tl.HALF_W}       # line distance from the car's centre (m, > 0)
  fdist = {'L': S['fmL'] + tl.HALF_W, 'R': S['fmR'] + tl.HALF_W}
  prob = {'L': np.nan_to_num(S['pL']), 'R': np.nan_to_num(S['pR'])}
  width = dist['L'] + dist['R']
  free = S['lat'] & ~H['touch'] & (S['v'] > tl.FREE_KPH)
  grow = np.zeros(n, bool)
  grow[DEPART_ROWS:] = (width[DEPART_ROWS:] - width[:-DEPART_ROWS] >= depart_m) & (width[:-DEPART_ROWS] >= WIDTH_M[0]) & (width[DEPART_ROWS:] <= WIDTH_M[1])
  grow &= np.isfinite(width)
  req, k, hod = S['req'], np.nan_to_num(S['k']), S['hod']
  opened = np.nan_to_num(tl.col(d, 'cc_lane_open')).astype(np.int64)
  logged = bool((opened > 0).any())
  out, signalled, last = [], 0, -10 ** 9
  for i in np.flatnonzero(grow).tolist():
    if i - last < SAME_ROWS:
      last = i
      continue
    i0 = i - DEPART_ROWS
    keep = 'L' if prob['L'][i] >= prob['R'][i] else 'R'
    if i0 < 50 or i + 1 >= n or np.median(prob[keep][i0:i]) < keep_p or not free[max(0, i - FREE_BEFORE):i + 1].all():
      continue
    last = i
    if S['busy'][i0:min(n, i + 300)].any():
      signalled += 1
      continue
    side = 'R' if keep == 'L' else 'L'
    sgn = 1.0 if side == 'L' else -1.0                               # wheel angle and torque toward the opening
    e = min(n, i0 + AFTER_ROWS)
    hd = np.flatnonzero(H['hand'][i0:e])
    pr = np.flatnonzero(H['press'][i0:min(n, i0 + AFTER_ROWS + 200)])
    mv, fmv = dist[keep][i0:e] - dist[keep][i0], fdist[keep][i0:e] - fdist[keep][i0]
    at = int(hd[0]) if len(hd) else None

    def take(x, at=at):
      if at is not None:                                               # at the hand: the readable rows within 0.1 s of it
        w = x[max(0, at - 10):at + 11]
        return float(np.nanmedian(w)) if np.isfinite(w).any() else float('nan')
      return float(np.nanmax(x)) if np.isfinite(x).any() else float('nan')
    if at is not None:
      push = float(np.sign(tq[i0 + at:min(n, i0 + at + 30)].sum()))
      what = 'hand with' if push * sgn > 0 else 'hand back'
    elif S['lb'][i0:min(n, i0 + 500)].any() or S['rb'][i0:min(n, i0 + 500)].any():
      what = 'blinker'
    else:
      what = 'none'
    w2 = slice(min(n - 1, i + 200), min(n, i + 400))
    out.append(dict(i=int(i), t0=float(t[i0]), t=float(t[i]), side=side, v=float(S['v'][i0]), seg=int(S['seg'][i0]), frame=int(S['frame'][i0]),
                    p_keep=float(np.median(prob[keep][i0:i])), p_keep_min=float(prob[keep][i0:e].min()), p_other=float(prob[side][i]),
                    w0=float(np.nanmedian(width[i0 - 50:i0 + 1])), w1=float(np.nanmax(width[i0:min(n, i + 200)])),
                    moved=take(mv), moved_f=take(fmv), peak=float(np.nanmax(mv)) if np.isfinite(mv).any() else float('nan'),
                    peak_f=float(np.nanmax(fmv)) if np.isfinite(fmv).any() else float('nan'),
                    req=float(np.nanmax(sgn * (req[i0:min(n, i0 + 200)] - req[i0]))), what=what,
                    hand_s=at / 100.0 if at is not None else float('nan'), flag_s=float(pr[0]) / 100.0 if len(pr) else float('nan'),
                    bend=float(-sgn * np.median(k[w2]) * 1e3), hod=int(hod[i0]),
                    log=bool((opened[i0:e] == OPEN_LOG[side]).any()) if logged else None))
  return dict(events=out, signalled=signalled, free_s=float(free.sum()) / 100.0, has_model='ll_y_l' in d and 'll_p_l' in d, logged=logged,
              log_s={sd: float((opened == b).sum()) / 100.0 for sd, b in OPEN_LOG.items()},
              commit=str(d['commit'])[:10] if 'commit' in d else '?')


def _f(x, fmt='%+5.2f', none='    -'):
  return fmt % x if x is not None and np.isfinite(x) else none


def print_scan(name, R):
  ev = R['events']
  if not R['has_model']:
    print(f"== lane openings  {name}: no model lane lines in this archive (extract again, v20 or later)")
    return
  hrs = R['free_s'] / 3600.0
  print(f"== lane openings  {name}  build {R['commit']}: hands-free {R['free_s']:.0f} s, openings {len(ev)}"
        + (f" ({len(ev) / hrs:.0f} per hands-free hour)" if hrs > 0 else '') + f", with a blinker or lane change (not listed) {R['signalled']}")
  hand = [e for e in ev if e['what'].startswith('hand')]
  print(f"   followed by a hand within 3 s: {len(hand)} (pushing back toward the kept line {sum(e['what'] == 'hand back' for e in hand)}), "
        f"by a blinker {sum(e['what'] == 'blinker' for e in ev)}, by nothing {sum(e['what'] == 'none' for e in ev)}")
  print(f"   the build's own opening flag: left {R['log_s']['L']:.1f} s, right {R['log_s']['R']:.1f} s" if R['logged'] else
        "   the build's own opening flag is not in this log (column 'log' empty)")
  if ev:
    print('       t0    row side seg frame    v  | kept p  min  other | width    to   | moved  (cam)  peak  (cam)  req | followed   hand  flag | bend HOD log')
  for e in ev:
    print(f"  {e['t0']:8.2f} {e['i']:6d}  {e['side']}   {e['seg']:3d} {e['frame']:5d} {e['v']:5.1f} |  {e['p_keep']:4.2f} {e['p_keep_min']:4.2f}  {e['p_other']:4.2f} | "
          f"{e['w0']:5.2f} {e['w1']:5.2f}  | {_f(e['moved'])} {_f(e['moved_f'])} {_f(e['peak'])} {_f(e['peak_f'])} {_f(e['req'], '%+4.1f', '   -')} | "
          f"{e['what']:9s} {_f(e['hand_s'], '%5.2f')} {_f(e['flag_s'], '%5.2f')} | {_f(e['bend'])} {e['hod']:2d}  {'-' if e['log'] is None else 'yes' if e['log'] else 'no'}")


def main(argv=None):
  ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
  ap.add_argument('archives', nargs='+')
  ap.add_argument('--depart-m', type=float, default=DEPART_M, help='growth of the lane width within 1 s (m)')
  ap.add_argument('--keep-p', type=float, default=KEEP_P, help='median probability of the kept line over the second before')
  a = ap.parse_args(argv)
  tl = _ledger()
  kept, dropped = tl.one_per_drive(a.archives)
  for p in dropped:
    print(f'not read: {os.path.basename(p)} (the same drive as another archive given, or no steering columns)')
  out = {}
  for p in kept:
    name = os.path.basename(p)[:14]
    out[name] = scan(tl.load(p), a.depart_m, a.keep_p)
    print_scan(name, out[name])
  if len(out) > 1:
    ev = [e for R in out.values() for e in R['events']]
    hrs = sum(R['free_s'] for R in out.values()) / 3600.0
    print(f"== {len(out)} drives: hands-free {hrs:.2f} h, openings {len(ev)}, followed by a hand {sum(e['what'].startswith('hand') for e in ev)} "
          f"(back toward the kept line {sum(e['what'] == 'hand back' for e in ev)})")
  return out


if __name__ == '__main__':
  main(sys.argv[1:])
