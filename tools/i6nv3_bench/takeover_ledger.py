#!/usr/bin/env python3
"""i6n Phase 205: the takeover ledger. Post-drive only, on route_extract archives (v20 and later); nothing here runs in
the car.

  takeover_ledger.py <archives> [--min-free-s 5] [--all-stretches] [--span T0 T1 ...]

Per drive, every hand onset that follows 2 s without a hand while op steers, and every hands-free stretch.

The onset is timed at the HAND, not at a road shock: a hand is the press flag (the EPS flag or the controller's own,
hand_flags bit 1) or torque of ONE sign at 100 or more for 10 rows in a row; the onset is the first row of that run (the
run that leads into a press flag counts from its own first row). A road shock swings both ways within a few rows and is
not one. A lighter hold (one sign, 60 or more for 30 rows) is not an onset, but its rows are not hands-free; where it
grows into a hand the onset is its first row. Torque under 150 that works AGAINST a wheel the motor is turning at 5 deg/s
or faster is the rim's own drag and counts as no torque (a hand that resists such a turn with less than 150 is timed
late, at 150 or at the press flag). An episode ends after 1 s without a hand.

These counts are NOT those of the takeover catalogue of the 12-23 analysis: there a hand was the press flag or |torque|
of 150 or more for 10 rows, after 2 s with no press flag and a 0.2 s mean |torque| under 60. Here the hand is taken from
100 and a road shock does not end the 2 s without a hand, so more onsets are found (1515 against 727 on the same 81
drives). The count under the catalogue's rule is printed beside every total so the two can be compared.

  class      low speed (under 20 km/h) / blinker (either lamp from 1 s before to 5 s after) / line crossing (a model line
             more than 0.25 m under the car within 5 s) / turn (wheel moved more than 25 deg within 3 s, under 55 km/h) /
             other, tested in that order
  3 s before speed, measured curvature (x 1e3, > 0 = right), lane margins of both sides (line distance - 0.94 m) by the
             model's lines and by the factory camera where its quality is 2 or more and the line is not on the signal's
             largest value, at 3 s and 1 s before and over the last 0.5 s; request, bus, wheel (SAS and the MDPS angle)
             and gain at the onset, the lowest gain of the 3 s, and any gain cut in the 2 s before (the gain falling
             0.25 or more within 3 rows while the message is active and no press flag is set: seconds before the onset
             and the level it fell to)
  video      segment and frame number of the road camera at the onset
  HOD        the car's hands-on label 0.5 s before and the share of the rows 2 s to 1 s before with the label on. A table
             column only: nothing else here reads it

Hands-free stretches: op steering, above 20 km/h, no hand and no light hold, at least --min-free-s long. Per stretch the
time with the nearer margin under 0.20 m and under 0 m, by the model's lines (both probabilities 0.5 or more) and by the
factory camera, on rows without a blinker or lane change. Only stretches with 0.5 s or more under 0.20 m are listed
(--all-stretches lists every one); the totals count all of them. --span T0 T1 prints the same times for a window given in
seconds from the first row, whatever the hands did there.

One archive per drive: archives whose first rows are equal (two extractions of one drive, or a truncated copy) are read
once: the longest of them, of equal length the newer archive version, then the first given. Turn sign: curvature > 0 is a right turn, wheel angle and torque > 0 are to the left."""
import argparse
import os
import sys

import numpy as np

HALF_W = 0.94                               # half the car's width (m): margin = line distance - HALF_W
HAND_NM, HAND_ROWS = 100.0, 10              # a hand: torque of one sign at or above this for this many rows
LIGHT_NM, LIGHT_ROWS = 60.0, 30             # a light hold: not an onset, not hands-free
LEAD_ROWS = 300                             # the same-sign run that leads into a press flag is followed back this far
GAP_ROWS = 10                               # a dip of up to this many rows does not split a run of sustained torque
DRAG_DEG_S, DRAG_NM = 5.0, 150.0            # torque under DRAG_NM against a wheel turning this fast is the rim's own drag, not a hand
FREE_ROWS = 200                             # an onset follows this many rows without a hand
END_ROWS = 100                              # an episode ends after this many rows without a hand
HAND_PRESS = 1 << 1                         # carStateSP.handFlags: the controller's own press (column hand_flags)
CUT_DROP, CUT_ROWS = 0.25, 3                # a gain cut: the gain falls this much within this many rows
FCAM_SAT_M = 511 * 0.0039625                # the factory camera's largest line distance: a line there is that far or farther
FREE_KPH = 20.0
CAT_NM, CAT_ROWS, CAT_QUIET_NM, CAT_MEAN_ROWS = 150.0, 10, 60.0, 20   # the 12-23 catalogue's rule (catalogue_onsets): comparison only
CLASSES = ('low speed', 'blinker', 'line crossing', 'turn', 'other')
COLS = ('T', 'v', 'tq_s', 'pressed', 'hand_flags', 'lat', 'lb', 'rb', 'lcs', 'ang', 'mdps_ang2_hold', 'mdps_ang', 'k_meas',
        'll_y_l', 'll_y_r', 'll_p_l', 'll_p_r', 'fcam_l', 'fcam_r', 'fcam_ql', 'fcam_qr', 'gain', 'tx_step_gain',
        'tx_step_active', 'tx_active', 'tx_step_angle', 'wire', 'cc_used', 'apply', 'vid_seg', 'vid_idx', 'hod', 'commit',
        'version', 'sf_ctl', 'k_model', 'blink_state', 'cc_lane_open')


def load(path, cols=COLS):
  """Only the columns the ledger reads (a whole archive is 200 columns)."""
  with np.load(path, allow_pickle=True) as z:
    return {k: z[k] for k in cols if k in z.files}


def col(d, name, default=0.0):
  """A column as floats, or 'default' on every row where the archive does not have it."""
  n = len(d['T'])
  if name in d and np.ndim(d[name]) and len(d[name]) == n:
    return np.asarray(d[name], float)
  return np.full(n, float(default))


def first_col(d, names, default=np.nan):
  for nm in names:
    if nm in d and np.ndim(d[nm]):
      return col(d, nm, default)
  return col(d, '', default)


def runs(m):
  x = np.diff(np.r_[0, np.asarray(m, int), 0])
  return list(zip(np.flatnonzero(x == 1).tolist(), np.flatnonzero(x == -1).tolist(), strict=True))


def held(tq, nm, rows, gap=GAP_ROWS):
  """Rows inside a run of torque of one sign at 'nm' or more with 'rows' such rows or more. A dip of up to 'gap' rows
  does not split the run unless the torque swings to the other side by LIGHT_NM or more in it (a road shock does)."""
  m = np.zeros(len(tq), bool)
  for sg in (1.0, -1.0):
    x, span = sg * tq, []
    for s, e in runs(x >= nm):
      if span and s - span[-1][1] <= gap and x[span[-1][1]:s].min() > -LIGHT_NM:
        span[-1][1], span[-1][2] = e, span[-1][2] + e - s
      else:
        span.append([s, e, e - s])
    for s, e, k in span:
      if k >= rows:
        m[s:e] = True
  return m


def wheel_drag(d, tq):
  """Rows where the column torque is the rim's own drag: while the motor turns the wheel at DRAG_DEG_S or faster (over
  0.2 s) the rim lags and the torque sensor reads up to about 120 AGAINST the wheel's motion with no hand on it (a
  brisk corner entry holds that for a second and more). Torque under DRAG_NM against such motion is no hand; torque
  that goes with the wheel's motion, or any torque at DRAG_NM and above, is left as it is."""
  sas = np.nan_to_num(col(d, 'ang'))
  n = len(sas)
  i = np.arange(n)
  rate = (sas[np.minimum(i + 10, n - 1)] - sas[np.maximum(i - 10, 0)]) / 0.2
  return (np.sign(tq) * rate <= -DRAG_DEG_S) & (np.abs(tq) < DRAG_NM)


def hands(d):
  """Per row: press (either flag), hand (press or sustained same-sign torque, with the run that leads into a flag) and
  touch (the lighter hold, and every hand row)."""
  tq = np.nan_to_num(col(d, 'tq_s'))
  press = (col(d, 'pressed') > 0) | ((np.nan_to_num(col(d, 'hand_flags')).astype(np.int64) & HAND_PRESS) > 0)
  tq = np.where(wheel_drag(d, tq), 0.0, tq)
  hand = press | held(tq, HAND_NM, HAND_ROWS)
  for s, _ in runs(press):
    sg, j = np.sign(tq[s]), s
    while sg != 0 and j > 0 and s - j < LEAD_ROWS and sg * tq[j - 1] >= HAND_NM:
      j -= 1
    hand[j:s] = True
  return dict(press=press, hand=hand, touch=hand | held(tq, LIGHT_NM, LIGHT_ROWS))


def drive_key(d, n=2000):
  """The first rows of a drive (log times, speed, torque, wheel): equal in two archives of the same drive."""
  return b''.join(np.round(np.nan_to_num(np.asarray(d[k][:n], float)), 6).tobytes() for k in ('T', 'v', 'tq_s', 'ang'))


def one_per_drive(paths):
  """The archives to read: of those with equal first rows the longest, of equal length the newer archive version, then
  the first given; a path given twice is taken once. -> (kept, dropped)."""
  best, order, seen = {}, [], set()
  for p in paths:
    if os.path.realpath(p) in seen:
      continue
    seen.add(os.path.realpath(p))
    with np.load(p, allow_pickle=True) as z:
      if any(k not in z.files for k in ('T', 'v', 'tq_s', 'ang')):
        order.append((None, p))
        continue
      head = {k: z[k] for k in ('T', 'v', 'tq_s', 'ang')}
      rank = (len(head['T']), int(z['version']) if 'version' in z.files else 0)
    key = drive_key(head)
    if key not in best or rank > best[key][0]:
      best[key] = (rank, p)
    order.append((key, p))
  kept = [p for key, p in order if key is not None and best[key][1] == p]
  return kept, [p for _, p in order if p not in kept]


def signals(d):
  """The row signals every table here reads, with the fallbacks for older archives."""
  n = len(d['T'])
  T = np.asarray(d['T'], float)
  act = (col(d, 'tx_step_active') == 2) if 'tx_step_active' in d else (col(d, 'tx_active') == 2)
  g = first_col(d, ('tx_step_gain', 'gain'), 0.0)
  bus = first_col(d, ('tx_step_angle', 'wire'))
  if 'wire' in d:
    bus = np.where(np.isfinite(bus), bus, col(d, 'wire'))
  fl, fr = col(d, 'fcam_l', np.nan), col(d, 'fcam_r', np.nan)
  fq = (col(d, 'fcam_ql') >= 2) & (col(d, 'fcam_qr') >= 2)
  f_ok_l, f_ok_r = fq & (np.abs(fl) < FCAM_SAT_M - 1e-3), fq & (np.abs(fr) < FCAM_SAT_M - 1e-3)
  busy = (col(d, 'lb') > 0) | (col(d, 'rb') > 0) | (col(d, 'lcs') > 0)
  return dict(n=n, t=T - T[0], v=col(d, 'v'), tq=np.nan_to_num(col(d, 'tq_s')), lat=col(d, 'lat') > 0, act=act,
              gain=np.where(act & np.isfinite(g), g, 0.0), bus=bus, req=first_col(d, ('cc_used', 'apply')),
              sas=col(d, 'ang', np.nan), s2=first_col(d, ('mdps_ang2_hold', 'mdps_ang')), k=col(d, 'k_meas', np.nan),
              mL=-col(d, 'll_y_l', np.nan) - HALF_W, mR=col(d, 'll_y_r', np.nan) - HALF_W,
              pL=col(d, 'll_p_l', np.nan), pR=col(d, 'll_p_r', np.nan),
              fmL=np.where(f_ok_l, -fl - HALF_W, np.nan), fmR=np.where(f_ok_r, fr - HALF_W, np.nan),
              lb=col(d, 'lb') > 0, rb=col(d, 'rb') > 0, busy=busy, hod=col(d, 'hod', -1).astype(int),
              seg=col(d, 'vid_seg', -1).astype(int), frame=col(d, 'vid_idx', -1).astype(int))


def gain_cut_before(S, press, j, back=200):
  """The deepest fall of the gain within CUT_ROWS rows in the 'back' rows before row j (message active before and
  after, no press flag at the fall) -> (seconds before j, level it fell to) or None."""
  g, act, best = S['gain'], S['act'], None
  for i in range(max(CUT_ROWS, j - back), j):
    if not act[i] or press[i] or not act[i - CUT_ROWS:i].all():
      continue
    fall = float(g[i - CUT_ROWS:i].max() - g[i])
    if fall >= CUT_DROP and (best is None or fall > best[0]):
      best = (fall, (j - i) / 100.0, float(g[i]))
  return None if best is None else best[1:]


def _med(x):
  x = np.asarray(x, float)
  return float(np.nanmedian(x)) if np.isfinite(x).any() else float('nan')


def _before(S, j, back):
  """v, curvature and the four margins 'back' rows before row j (medians over 0.5 s that end there)."""
  e = max(1, j - back)
  w = slice(max(0, e - 50), e)
  return dict(v=_med(S['v'][w]), k=_med(S['k'][w]), mL=_med(S['mL'][w]), mR=_med(S['mR'][w]), fmL=_med(S['fmL'][w]),
              fmR=_med(S['fmR'][w]), gap=_med(S['req'][w] - S['sas'][w]))


def onsets(d, S=None, H=None):
  """Every hand onset out of 2 s without a hand or a light hold, with op steering in more than 90 % of those 2 s. The
  onset is the first row of the touch that grows into the hand (the hand's own first row if no lighter hold leads in)."""
  S, H = S or signals(d), H or hands(d)
  n, hand, press, tq = S['n'], H['hand'], H['press'], S['tq']
  ep = []
  for s, e in runs(H['touch']):
    if ep and s - ep[-1][1] < END_ROWS:
      ep[-1][1] = e
    else:
      ep.append([s, e])
  out, last = [], -10 ** 9
  for j, e in ep:
    free, last = j - last, e
    hd = np.flatnonzero(hand[j:e])
    if not len(hd) or free < FREE_ROWS or j < FREE_ROWS or S['lat'][j - FREE_ROWS:j].mean() <= 0.9:
      continue
    a, b, c = max(0, j - 100), min(n, j + 500), min(n, j + 300)
    blink = bool(S['lb'][a:b].any() or S['rb'][a:b].any())
    near = np.fmin(S['mL'][j:b], S['mR'][j:b])
    cross = bool((near[np.isfinite(near)] < -0.25).any())
    dang = float(np.nanmax(np.abs(S['sas'][j:c] - S['sas'][j]))) if np.isfinite(S['sas'][j:c]).any() else 0.0
    cls = ('low speed' if S['v'][j] < FREE_KPH else 'blinker' if blink else 'line crossing' if cross else
           'turn' if dang > 25.0 and S['v'][j] < 55.0 else 'other')
    seg = tq[j:e]
    pr = np.flatnonzero(press[j:e])
    w3 = slice(max(0, j - 300), j)
    out.append(dict(j=int(j), t=float(S['t'][j]), cls=cls, dur=(e - j) / 100.0, seg=int(S['seg'][j]), frame=int(S['frame'][j]),
                    side='L' if S['lb'][a:b].any() else 'R' if S['rb'][a:b].any() else '-', dang=dang,
                    push=float(np.sign(tq[j + hd[0]])), tq_peak=float(seg[np.argmax(np.abs(seg))]),
                    hand_s=float(hd[0]) / 100.0, flag_s=float(pr[0]) / 100.0 if len(pr) else float('nan'),
                    b3=_before(S, j, 300), b1=_before(S, j, 100), b0=_before(S, j, 0),
                    req=float(S['req'][j]), bus=float(S['bus'][j]), sas=float(S['sas'][j]), s2=float(S['s2'][j]),
                    gain=float(S['gain'][j]), gmin=float(S['gain'][w3].min()), cut=gain_cut_before(S, press, j),
                    hod=int(S['hod'][max(0, j - 50)]), hod_on=float((S['hod'][max(0, j - 200):max(1, j - 100)] > 0).mean())))
  return out


def catalogue_onsets(d):
  """The onsets under the rule of the 12-23 analysis catalogue, for comparison with its counts only (no table here is
  built on them): a hand is the press flag or |torque| of CAT_NM or more for CAT_ROWS rows; it counts where the 2 s
  before its start had no press flag and a 0.2 s mean |torque| under CAT_QUIET_NM, with op steering in more than 90 %
  of them; the start is followed back over the rows with such a mean (1.5 s at most); the episode ends after 1 s without
  either. A road shock raises that mean, so it ends the free time here. -> the start rows."""
  tq = np.abs(np.nan_to_num(col(d, 'tq_s')))
  n = len(tq)
  if n <= FREE_ROWS:                                                      # no room for the 2 s before an onset
    return []
  press = (col(d, 'pressed') > 0) | ((np.nan_to_num(col(d, 'hand_flags')).astype(np.int64) & HAND_PRESS) > 0)
  now = press | (np.convolve(tq, np.ones(CAT_MEAN_ROWS) / CAT_MEAN_ROWS, mode='same') >= CAT_QUIET_NM)
  i = np.arange(n)
  since = i - np.maximum.accumulate(np.where(now, i, -10 ** 6))            # rows since the last hand row (0 on one)
  c = np.cumsum(np.r_[0, tq >= CAT_NM])
  trig = press.copy()
  trig[CAT_ROWS - 1:] |= (c[CAT_ROWS:] - c[:n - CAT_ROWS + 1]) == CAT_ROWS
  lat = col(d, 'lat') > 0
  out, done = [], 0
  for k in (np.flatnonzero(trig[1:] & ~trig[:-1]) + 1).tolist():
    if k <= done:
      continue
    j = k
    while j > 0 and now[j - 1] and k - j < 150:
      j -= 1
    if j > 0 and since[j - 1] >= FREE_ROWS and lat[max(0, j - FREE_ROWS):j].mean() > 0.9:
      e = k
      while e < n - 1 and since[e] < END_ROWS:
        e += 1
      out.append(int(j))
      done = e
  return out


def margin_times(S, a, b):
  """Seconds of rows a..b with the nearer margin under 0.20 m and under 0 m, and its minimum, by the model's lines and
  by the factory camera, on rows without a blinker or lane change."""
  w = slice(a, b)
  ok = ~S['busy'][w]
  out = {}
  for tag, mL, mR, good in (('m', S['mL'][w], S['mR'][w], (S['pL'][w] >= 0.5) & (S['pR'][w] >= 0.5)),
                            ('f', S['fmL'][w], S['fmR'][w], np.isfinite(S['fmL'][w]) | np.isfinite(S['fmR'][w]))):
    near = np.fmin(mL, mR)
    use = ok & good & np.isfinite(near)
    out[tag] = dict(rows=int(use.sum()), u20=float((use & (near < 0.20)).sum()) / 100.0, u0=float((use & (near < 0.0)).sum()) / 100.0,
                    low=float(near[use].min()) if use.any() else float('nan'))
  return out


def stretches(d, S=None, H=None, min_s=5.0):
  """Hands-free stretches of op steering above FREE_KPH, at least min_s long."""
  S, H = S or signals(d), H or hands(d)
  free = S['lat'] & ~H['touch'] & (S['v'] > FREE_KPH)
  out = []
  for a, b in runs(free):
    if b - a >= int(round(min_s * 100)):
      out.append(dict(a=int(a), b=int(b), t=float(S['t'][a]), dur=(b - a) / 100.0, v=_med(S['v'][a:b]), **margin_times(S, a, b)))
  return out, float(free.sum()) / 100.0


def ledger(d, min_s=5.0):
  S, H = signals(d), hands(d)
  st, free_s = stretches(d, S, H, min_s)
  commit = str(d['commit'])[:10] if 'commit' in d else '?'
  ver = int(d['version']) if 'version' in d else 0
  return dict(commit=commit, version=ver, steer_s=float(S['lat'].sum()) / 100.0, free_s=free_s, onsets=onsets(d, S, H), stretches=st, min_s=min_s,
              catalogue=len(catalogue_onsets(d)),
              has_fcam='fcam_l' in d, has_model='ll_y_l' in d, has_hod='hod' in d)


def _f(x, fmt='%+5.2f', none='    -'):
  return fmt % x if x is not None and np.isfinite(x) else none


def print_ledger(name, L, all_stretches=False):
  ev = L['onsets']
  print(f"== takeover ledger  {name}  build {L['commit']}  archive v{L['version']}: op steering {L['steer_s']:.0f} s, "
        f"hands-free {L['free_s']:.0f} s, hand onsets out of hands-free {len(ev)} (by the rule of the 12-23 catalogue {L['catalogue']})")
  print('   ' + ', '.join(f"{c} {sum(e['cls'] == c for e in ev)}" for c in CLASSES)
        + (f"; hands-on label already on before {sum(e['hod_on'] > 0.5 for e in ev)}" if L['has_hod'] else '; no hands-on label in this archive')
        + f"; with a press flag {sum(np.isfinite(e['flag_s']) for e in ev)}; a gain cut in the 2 s before {sum(e['cut'] is not None for e in ev)}")
  if not L['has_fcam']:
    print('   no factory-camera lines in this archive: those columns are empty')
  if not L['has_model']:
    print('   no model lane lines in this archive: those margins are empty and no line crossing can be found')
  if ev:
    print('        t    row class         seg frame |   v   k1e3   mL    mR    fL    fR  | req    bus    SAS   MDPS  gain gmin  cut(s->g) |'
          '  tq   hand  flag   dur HOD on%')
  for e in ev:
    b = e['b0']
    cut = '%4.2f>%4.2f' % e['cut'] if e['cut'] is not None else '     -   '
    print(f"  {e['t']:8.2f} {e['j']:6d} {e['cls']:13s} {e['seg']:3d} {e['frame']:5d} | {b['v']:5.1f} {_f(b['k'] * 1e3)} {_f(b['mL'])} {_f(b['mR'])} "
          f"{_f(b['fmL'])} {_f(b['fmR'])} | {_f(e['req'], '%+5.1f')} {_f(e['bus'], '%+5.1f')} {_f(e['sas'], '%+5.1f')} {_f(e['s2'], '%+5.1f')} "
          f"{e['gain']:5.2f} {e['gmin']:4.2f} {cut} | {e['tq_peak']:+5.0f} {e['hand_s']:5.2f} {_f(e['flag_s'], '%5.2f')} {e['dur']:5.2f} {e['hod']:3d} {100 * e['hod_on']:3.0f}")
    for tag, b in (('-3 s', e['b3']), ('-1 s', e['b1'])):
      print(f"  {'':8s} {'':6s} {tag:13s} {'':3s} {'':5s} | {b['v']:5.1f} {_f(b['k'] * 1e3)} {_f(b['mL'])} {_f(b['mR'])} {_f(b['fmL'])} {_f(b['fmR'])} "
            f"| request - SAS {_f(b['gap'], '%+5.1f')}")
  st = L['stretches']
  tot = {k: sum(s[tag][k] for s in st) for tag in 'mf' for k in ('u20', 'u0')} if st else {}
  print(f"   hands-free stretches of {L['min_s']:.0f} s and longer: {len(st)}, {sum(s['dur'] for s in st):.0f} s")
  for tag, nm in (('m', 'model lines'), ('f', 'factory camera')):
    rows = sum(s[tag]['rows'] for s in st)
    print(f"     {nm:14s}: readable {rows / 100.0:7.1f} s, nearer margin under 0.20 m {sum(s[tag]['u20'] for s in st):6.1f} s, "
          f"under 0 m {sum(s[tag]['u0'] for s in st):5.1f} s")
  show = [s for s in st if all_stretches or max(s['m']['u20'], s['f']['u20']) >= 0.5]
  if show:
    print('        t    row   dur    v  | model: <0.20  <0   min | factory: <0.20  <0   min')
  for s in show:
    print(f"  {s['t']:8.2f} {s['a']:6d} {s['dur']:5.1f} {s['v']:5.1f} |      {s['m']['u20']:6.1f} {s['m']['u0']:4.1f} {_f(s['m']['low'])} |"
          f"        {s['f']['u20']:6.1f} {s['f']['u0']:4.1f} {_f(s['f']['low'])}")
  return tot


def print_span(S, t0, t1):
  a, b = (int(x) for x in np.searchsorted(S['t'], [t0, t1]))
  m = margin_times(S, a, b)
  print(f"   span {t0:.1f}-{t1:.1f} s (rows {a}-{b}): " + '; '.join(
    f"{nm} readable {m[tag]['rows'] / 100.0:.1f} s, under 0.20 m {m[tag]['u20']:.1f} s, under 0 m {m[tag]['u0']:.1f} s, min {_f(m[tag]['low'])}"
    for tag, nm in (('m', 'model lines'), ('f', 'factory camera'))))
  return m


def main(argv=None):
  ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
  ap.add_argument('archives', nargs='+')
  ap.add_argument('--min-free-s', type=float, default=5.0, help='shortest hands-free stretch (s)')
  ap.add_argument('--all-stretches', action='store_true', help='list every stretch, not only those with 0.5 s under 0.20 m')
  ap.add_argument('--span', nargs=2, type=float, action='append', default=[], metavar=('T0', 'T1'),
                  help='margin times of a window (s from the first row), whatever the hands did')
  a = ap.parse_args(argv)
  kept, dropped = one_per_drive(a.archives)
  for p in dropped:
    print(f'not read: {p} (the same drive as another archive given, or no steering columns)')
  out = {}
  for p in kept:
    d = load(p)
    L = ledger(d, a.min_free_s)
    name = os.path.basename(p)[:14]
    print_ledger(name, L, a.all_stretches)
    if a.span:
      S = signals(d)
      L['spans'] = [print_span(S, t0, t1) for t0, t1 in a.span]
    out[name] = L
  if len(out) > 1:
    ev = [e for L in out.values() for e in L['onsets']]
    print(f"== {len(out)} drives: op steering {sum(L['steer_s'] for L in out.values()) / 3600.0:.1f} h, hands-free "
          f"{sum(L['free_s'] for L in out.values()) / 3600.0:.1f} h, onsets {len(ev)} "
          f"(by the rule of the 12-23 catalogue {sum(L['catalogue'] for L in out.values())}; not the same events, see the head of this file): "
          + ', '.join(f"{c} {sum(e['cls'] == c for e in ev)}" for c in CLASSES)
          + f"; with a press flag {sum(np.isfinite(e['flag_s']) for e in ev)} ('other': {sum(np.isfinite(e['flag_s']) for e in ev if e['cls'] == 'other')}), "
          f"hands-on label already on before {sum(e['hod_on'] > 0.5 for e in ev)}, a gain cut in the 2 s before {sum(e['cut'] is not None for e in ev)}")
  return out


if __name__ == '__main__':
  main(sys.argv[1:])
