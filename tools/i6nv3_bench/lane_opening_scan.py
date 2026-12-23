#!/usr/bin/env python3
"""i6n Phase 205: scan for lane openings. Post-drive only, on route_extract archives with the model's lane lines
(ll_y_* / ll_p_*, v20 and later); nothing here runs in the car.

  lane_opening_scan.py <archives> [--depart-m 0.40] [--keep-p 0.8] [--gates] [--move-m 0.30]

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

Phase 209 (tool only). --gates prints a second table per drive, one line per event:
  2 s        the kept line's distance 2 s after t0 (at the hand's first row where the hand comes earlier) less its distance
             at t0, by the model's line and by the factory camera: how far the car had moved when a hold of 2 s would end
  by         the share of the width's growth (t0 to the row where it is reached) that the departing line made, in percent:
             100 = the kept line did not move, about 50 = the lane widened on both sides (or the car moved meanwhile)
  lead       seconds from the row where the growth is reached (the earliest a rule on that growth can act) to the hand
  gates      seconds after t0 (within 3 s) at which each gate of the lane terms closed, '-' = it did not: 'centre' the
             lane-centre flag of the build went off (sf_ctl bit 12; 'off' = already off at t0), 'release' the avoidance
             release came on (sf_ctl bit 15; 'on' = already on at t0), 'wide' the width passed GATE_WIDTH_M, 'p' the
             weaker line's probability fell under GATE_PROB. The near / far width gate is not in an archive (no line
             positions ahead): a centre flag that goes off with none of the other three is that gate or the speed.
The totals (always printed): openings per hands-free hour by speed band, and of the openings where the car had moved
--move-m or more toward the opening after 2 s, how many were followed by a hand back, a hand with, a blinker, nothing.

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
MOVE_ROWS = 200                             # Phase 209: 'moved after 2 s' is read this far after t0 (or at the hand, if earlier)
MOVE_M = 0.30                               # ... and an opening where the car moved this much is counted apart in the totals
BANDS_KPH = (20.0, 45.0, 70.0, 95.0)        # speed bands of the totals (the last one is open-ended)
GATE_WIDTH_M, GATE_PROB = 4.6, 0.5          # controlsd LANE_CENTER_WIDTH_M[1] and LANE_CENTER_PROB[0]: the lane terms are off beyond them
SF_LANE_CENTER, SF_LANE_AVOID = 1 << 12, 1 << 15   # controlsd STEER_FLAG_LANE_CENTER / STEER_FLAG_LANE_AVOID (column sf_ctl)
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
  sf = np.nan_to_num(tl.col(d, 'sf_ctl')).astype(np.int64) if 'sf_ctl' in d else None   # Phase 209: the gates of the lane terms
  p_min = np.fmin(prob['L'], prob['R'])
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
    # Phase 209: where the car stood 2 s after t0 (at the hand, if earlier), who made the growth, the time left to act, the gates
    j2 = min(n - 1, i0 + (MOVE_ROWS if at is None else min(at, MOVE_ROWS)))

    def after2(x, j2=j2, i0=i0):
      a, b = x[max(i0, j2 - 5):j2 + 6], x[max(0, i0 - 5):i0 + 6]
      return float(np.nanmedian(a) - np.nanmedian(b)) if np.isfinite(a).any() and np.isfinite(b).any() else float('nan')

    def first(m, i0=i0, e=e):
      k = np.flatnonzero(m[i0:e])
      return float(k[0]) / 100.0 if len(k) else float('nan')
    grown = float(width[i] - width[i0])
    gates = dict(centre=first((sf & SF_LANE_CENTER) == 0) if sf is not None else float('nan'),
                 release=first((sf & SF_LANE_AVOID) != 0) if sf is not None else float('nan'),
                 wide=first(width > GATE_WIDTH_M), p=first(p_min < GATE_PROB))
    out.append(dict(i=int(i), t0=float(t[i0]), t=float(t[i]), side=side, v=float(S['v'][i0]), seg=int(S['seg'][i0]), frame=int(S['frame'][i0]),
                    p_keep=float(np.median(prob[keep][i0:i])), p_keep_min=float(prob[keep][i0:e].min()), p_other=float(prob[side][i]),
                    w0=float(np.nanmedian(width[i0 - 50:i0 + 1])), w1=float(np.nanmax(width[i0:min(n, i + 200)])),
                    moved=take(mv), moved_f=take(fmv), peak=float(np.nanmax(mv)) if np.isfinite(mv).any() else float('nan'),
                    peak_f=float(np.nanmax(fmv)) if np.isfinite(fmv).any() else float('nan'),
                    req=float(np.nanmax(sgn * (req[i0:min(n, i0 + 200)] - req[i0]))), what=what,
                    hand_s=at / 100.0 if at is not None else float('nan'), flag_s=float(pr[0]) / 100.0 if len(pr) else float('nan'),
                    bend=float(-sgn * np.median(k[w2]) * 1e3), hod=int(hod[i0]),
                    log=bool((opened[i0:e] == OPEN_LOG[side]).any()) if logged else None,
                    moved2=after2(dist[keep]), moved2_f=after2(fdist[keep]),
                    by=float((dist[side][i] - dist[side][i0]) / grown) if grown > 0.0 else float('nan'),
                    lead_s=(at - DEPART_ROWS) / 100.0 if at is not None else float('nan'), gates=gates))
  v = S['v']
  bands = [float((free & (v >= a) & (v < b)).sum()) / 100.0 for a, b in zip(BANDS_KPH, BANDS_KPH[1:] + (float('inf'),), strict=True)]
  return dict(events=out, signalled=signalled, free_s=float(free.sum()) / 100.0, free_band_s=bands,
              has_model='ll_y_l' in d and 'll_p_l' in d, logged=logged,
              log_s={sd: float((opened == b).sum()) / 100.0 for sd, b in OPEN_LOG.items()},
              commit=str(d['commit'])[:10] if 'commit' in d else '?')


def _f(x, fmt='%+5.2f', none='    -'):
  return fmt % x if x is not None and np.isfinite(x) else none


def totals(runs, move_m=MOVE_M):
  """Phase 209: over the scans of several drives - openings per hands-free hour by speed band (speed at t0), and what
  followed the openings where the car had moved 'move_m' or more toward the opening 2 s after t0 (model line)."""
  ev = [e for R in runs for e in R['events']]
  edges = BANDS_KPH + (float('inf'),)
  band_s = [sum(R['free_band_s'][k] for R in runs) for k in range(len(BANDS_KPH))]
  bands = []
  for k, (a, b) in enumerate(zip(edges, edges[1:], strict=False)):
    sel = [e for e in ev if a <= e['v'] < b]
    bands.append(dict(lo=a, hi=b, hours=band_s[k] / 3600.0, n=len(sel), per_hour=len(sel) / (band_s[k] / 3600.0) if band_s[k] > 0 else float('nan'),
                      **{w: sum(e['what'] == w for e in sel) for w in ('hand back', 'hand with', 'blinker', 'none')}))
  moved = [e for e in ev if np.isfinite(e['moved2']) and e['moved2'] >= move_m]
  both = [e for e in moved if np.isfinite(e['moved2_f']) and e['moved2_f'] >= move_m]
  split = lambda sel: {w: sum(e['what'] == w for e in sel) for w in ('hand back', 'hand with', 'blinker', 'none')}  # noqa: E731
  lead = [e['lead_s'] for e in ev if np.isfinite(e['lead_s'])]
  return dict(n=len(ev), bands=bands, move_m=move_m, moved=dict(n=len(moved), **split(moved)), moved_cam=dict(n=len(both), **split(both)),
              lead_median_s=float(np.median(lead)) if lead else float('nan'), lead_n=len(lead),
              lead_under_half=sum(x < 0.5 for x in lead))


def print_totals(Tt):
  for b in Tt['bands']:
    hi = '+' if not np.isfinite(b['hi']) else f"-{b['hi']:.0f}"
    print(f"   {b['lo']:.0f}{hi} km/h: {b['n']} openings in {b['hours']:.2f} hands-free h ({_f(b['per_hour'], '%.0f', '-')} per hour); "
          f"hand back {b['hand back']}, hand with {b['hand with']}, blinker {b['blinker']}, nothing {b['none']}")
  for key, what in (('moved', 'by the model line'), ('moved_cam', 'by the model line and the factory camera')):
    m = Tt[key]
    print(f"   the car {Tt['move_m']:.2f} m or more toward the opening after 2 s ({what}): {m['n']} - hand back {m['hand back']}, "
          f"hand with {m['hand with']}, blinker {m['blinker']}, nothing {m['none']}")
  print(f"   from the row where the growth is reached to the hand: median {_f(Tt['lead_median_s'], '%.2f', '-')} s over {Tt['lead_n']} hands, "
        f"under 0.5 s in {Tt['lead_under_half']}")


def print_gates(R):
  """Phase 209 (--gates): a second table, one line per event."""
  if not R['events']:
    return
  print('       t0  side |  2 s  (cam)   by  lead | gates: centre release  wide     p')
  for e in R['events']:
    g = e['gates']
    c = ' off' if g['centre'] == 0.0 else _f(g['centre'], '%4.2f', '   -')
    r = '  on' if g['release'] == 0.0 else _f(g['release'], '%4.2f', '   -')
    print(f"  {e['t0']:8.2f}  {e['side']}   | {_f(e['moved2'])} {_f(e['moved2_f'])} {_f(100.0 * e['by'], '%4.0f', '   -')} {_f(e['lead_s'], '%5.2f')} | "
          f"         {c}    {r}  {_f(g['wide'], '%4.2f', '   -')}  {_f(g['p'], '%4.2f', '   -')}")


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
  ap.add_argument('--gates', action='store_true', help='a second table per drive: moved after 2 s, who made the growth, lead, gates')
  ap.add_argument('--move-m', type=float, default=MOVE_M, help='the totals count openings where the car moved this far after 2 s (m)')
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
    if a.gates:
      print_gates(out[name])
  runs = [R for R in out.values() if R['has_model']]
  if len(out) > 1:
    ev = [e for R in out.values() for e in R['events']]
    hrs = sum(R['free_s'] for R in out.values()) / 3600.0
    print(f"== {len(out)} drives: hands-free {hrs:.2f} h, openings {len(ev)}, followed by a hand {sum(e['what'].startswith('hand') for e in ev)} "
          f"(back toward the kept line {sum(e['what'] == 'hand back' for e in ev)})")
  if runs:
    print_totals(totals(runs, a.move_m))
  return out


if __name__ == '__main__':
  main(sys.argv[1:])
