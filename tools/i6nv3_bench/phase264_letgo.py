"""Let-goes of a drive (route_extract.py archive): how much of the wheel angle is left 0.5 s after the hand is gone.

  python tools/i6nv3_bench/phase264_letgo.py DRIVE.npz [...]

Main measures: kept = wheel angle after 0.5 s / at the let-go, and the distance wheel - request after 0.5 s. Side value: the
time until gain x |bus - wheel| toward the request reaches 1 gain-deg (a wheel that is already held may never need it, so
'none' is not a fault). Only let-goes in a bend that op wants to keep: |wheel| >= 8 deg, the request on the same side and at
least 0.6 of the wheel angle, now and 0.5 s later. Reads the log only."""
import argparse

import numpy as np

COLS = 'T v ang cc_used tq_s hand_flags tx_step_angle tx_step_gain tx_step_active lat_reason lcs'.split()
HALF_S = 50           # frames
LATCHED = (5, 6)      # lateralPausedReason: angle latch, low-speed grip latch


def let_goes(d, lo=15., hi=60., min_deg=8., share=.6):
  """d: the archive (or a dict of its columns). One dict per let-go: t, v, wheel, kept, dist, force_ms, latched_ms."""
  x = {k: np.nan_to_num(np.asarray(d[k], float)) for k in COLS}
  lat = np.asarray(d['lat'], bool)
  n = len(lat)
  blink = np.asarray(d['lb'], bool) | np.asarray(d['rb'], bool) | (x['lcs'] > 0)
  # hand_flags and lat_reason are logged two frames after the controller frame they belong to
  late = lambda a: np.r_[a[2:], 0, 0].astype(int)   # noqa: E731
  press = np.asarray(d['pressed'], bool) | ((late(x['hand_flags']) & 2) > 0)
  reason = late(x['lat_reason'])
  gain = np.where(x['tx_step_active'] == 2, x['tx_step_gain'], 0.)
  edge = np.flatnonzero(np.diff(np.r_[False, press, False].astype(int)))
  out = []
  for a, b in zip(edge[::2], edge[1::2], strict=True):
    e = b + HALF_S
    if b - a < 5 or e >= n or not lo <= x['v'][b] < hi or not lat[b:e].all() or press[b:e].any() or blink[max(b - 25, 0):e + 25].any():
      continue
    w, r = x['ang'], x['cc_used']
    if abs(w[b]) < min_deg or min(r[b] / w[b], r[e] / w[b]) < share:
      continue
    toward = gain[b:e] * (x['tx_step_angle'][b:e] - w[b:e]) * np.sign(r[b:e] - w[b:e])
    i = np.flatnonzero(toward >= 1.)
    out.append(dict(t=float(x['T'][b] - x['T'][0]), v=float(x['v'][b]), wheel=float(w[b]), kept=float(w[e] / w[b]),
                    dist=float(abs(w[e] - r[e])), force_ms=int(i[0]) * 10 if len(i) else None,
                    latched_ms=int(np.isin(reason[b:e], LATCHED).sum()) * 10))
  return out


def summary(rows):
  if not rows:
    return dict(n=0)
  f = [r['force_ms'] for r in rows if r['force_ms'] is not None]
  return dict(n=len(rows), kept=round(float(np.median([r['kept'] for r in rows])), 2),
              dist=round(float(np.median([r['dist'] for r in rows])), 1), force_ms=float(np.median(f)) if f else None, no_force=len(rows) - len(f))


if __name__ == '__main__':
  parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
  parser.add_argument('archives', nargs='+')
  every = []
  for path in parser.parse_args().archives:
    rows = let_goes(np.load(path, allow_pickle=True))
    every += rows
    for q in rows:
      print(f"{q['t']:8.1f} s {q['v']:3.0f} km/h  wheel {q['wheel']:6.1f}  kept {q['kept']:5.2f}  dist {q['dist']:5.1f}  "
            f"force {q['force_ms']} ms  latched {q['latched_ms']} ms")
  for name, rows in (('latched >= 0.3 s', [q for q in every if q['latched_ms'] >= 300]), ('others', [q for q in every if q['latched_ms'] < 300])):
    print(name, summary(rows))
