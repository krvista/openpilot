#!/usr/bin/env python3
"""ACC vs MADS-only split of the steering metrics (t156, analysis only - no car code).

On the owner's other car (WK2) MADS-only driving (lateral on, cruise off) was 20 % of the steering time but 61-74 % of the
press onsets: the driver rests a hand on the wheel and works the pedals, which inflated the combined press metrics 2-3x.
This helper splits every per-route steering metric into
  ACC       = lateral on and cruiseState.enabled
  MADS-only = lateral on and cruise off
so a route mix with more town driving does not look like a steering regression.

usage: mode_split.py [--json OUT] NPZ...      (route_extract.py npz files; v is km/h)

Per route and mode: steering minutes, press onsets per minute (EPS flag rising edge, onsets closer than MERGE_S to the
previous press are merged), hands-off share (HOD 0 where the route has 'hod', else |tq_s| < HANDS_OFF_NM - raw column
torque, op's own hold torque included, so it under-reads hands-off; HOD and torque are both printed where HOD exists),
|tq_s| median, gas and brake share; press onsets per minute by speed band and on left / right curves / straights;
junction corrections (press onsets within JCT_S of a turn desire > 0.3 or below 40 km/h with lane probability < 0.3).
Lane-change windows (t158 / t159 c9 method, Phase C t160): a blinker rising edge -LC_PRE_S .. +LC_POST_S, and LC_CAM_PRE_S
before a factory-camera lane-line crossing (both FR_CMR_03_50ms line positions jump > LC_CAM_JUMP_M in one frame). The
'>= 30 km/h curves / straights' table is printed again with onsets AND minutes inside these windows removed: in nudge mode
every op lane change needs a steeringPressed nudge, so the plain straight-onset rate mostly counts lane changes.
Steering time = lat and lat_reason == 0 (not passive: parking latch, low-speed grip, ... are not steering) and v >= 5.
Owner's analysis rule: frames within EXCL_S of |a_ego| > 2.5 m/s^2 (hard acceleration / braking, aggressive overtakes)
or of an ESA / FCW event are excluded. Segment joins: a route is concatenated from its segments - lateral edges within 5
frames of a video-segment change and time gaps > 0.1 s are counted and reported, onsets across a gap are dropped.
"""
import argparse
import json
import os
import sys

import numpy as np

MERGE_S = 0.5
HANDS_OFF_NM = 60.0
EXCL_S = 3.0
JCT_S = 2.0
REGRAB_S = 2.0
BANDS = [(5, 30), (30, 50), (50, 70), (70, 90), (90, 200)]
K_CURVE = 1.5e-3     # |measured curvature| (1/m) at or above: curve (R <= 670 m)
K_STRAIGHT = 0.5e-3  # below: straight
LC_PRE_S = 3.0       # lane-change window around a blinker rising edge: -3 .. +6 s
LC_POST_S = 6.0
LC_CAM_PRE_S = 8.0   # and the 8 s before a factory-camera line crossing
LC_CAM_JUMP_M = 1.2


def lc_windows(fs, blinker, fcam_l=None, fcam_r=None):
  """Lane-change windows: -LC_PRE_S .. +LC_POST_S around each blinker rising edge, and LC_CAM_PRE_S before each frame
  where both factory-camera line positions jump by more than LC_CAM_JUMP_M (the car crossed a line)."""
  n = len(blinker)
  bw = np.zeros(n, bool)
  for e in np.where(blinker[1:] & ~blinker[:-1])[0] + 1:
    bw[max(e - int(LC_PRE_S * fs), 0):e + int(LC_POST_S * fs)] = True
  if fcam_l is not None and fcam_r is not None:
    jump = np.zeros(n, bool)
    with np.errstate(invalid='ignore'):
      jump[1:] = (np.abs(np.diff(fcam_l)) > LC_CAM_JUMP_M) & (np.abs(np.diff(fcam_r)) > LC_CAM_JUMP_M)
    for j in np.where(jump)[0]:
      bw[max(j - int(LC_CAM_PRE_S * fs), 0):j + 1] = True
  return bw


def arr(d, k, n, default=0.0):
  """npz field as a length-n array (0-d / missing -> default)."""
  if k not in d.files:
    return np.full(n, default)
  a = d[k]
  if np.ndim(a) == 0 or len(a) != n:
    return np.full(n, default)
  return a


def dilate(mask, w):
  if w <= 0 or not mask.any():
    return mask.copy()
  c = np.convolve(mask.astype(np.int32), np.ones(2 * w + 1, dtype=np.int32), mode='same')
  return c > 0


def onsets(pressed, gap_ok, merge_n):
  """Rising edges of pressed with at least merge_n frames of no press before them; not across a time gap."""
  idx = np.where(pressed[1:] & ~pressed[:-1])[0] + 1
  out = []
  on_idx = np.where(pressed)[0]
  for i in idx:
    # last pressed frame before i
    k = np.searchsorted(on_idx, i) - 1
    prev = on_idx[k] if k >= 0 else -10 ** 9
    if i - prev > merge_n and gap_ok[i]:
      out.append(i)
  return np.array(out, dtype=np.int64)


def route_split(path):
  d = np.load(path, allow_pickle=True)
  T = d['T']
  n = len(T)
  fs = 1.0 / float(np.median(np.diff(T)))
  v = arr(d, 'v', n)
  lat = arr(d, 'lat', n, False).astype(bool)
  reason = arr(d, 'lat_reason', n, 0)
  stock = not lat.any() and 'cam_active' in d.files and np.ndim(d['cam_active']) and np.any(d['cam_active'])
  if stock:   # factory-LFA capture drive: the camera's own LKAS_ALT active flag is the steering
    lat = arr(d, 'cam_active', n, 0).astype(bool)
    reason = np.zeros(n, np.int64)
  cruise = arr(d, 'cruise', n, False).astype(bool)
  pressed = arr(d, 'pressed', n, False).astype(bool)
  tq = arr(d, 'tq_s', n)
  gas = arr(d, 'gas', n, False).astype(bool)
  brake = arr(d, 'brake', n, False).astype(bool)
  a_ego = arr(d, 'a_ego', n)
  esa = arr(d, 'cb_esa', n, 0)
  k_meas = arr(d, 'k_meas', n)
  ang = arr(d, 'ang', n)
  des_turn = arr(d, 'des_turn', n)
  lane_min = arr(d, 'lane_min', n, 1.0)
  has_hod = 'hod' in d.files and np.ndim(d['hod']) and len(d['hod']) == n
  hod = d['hod'] if has_hod else None

  # exclusions (owner rule)
  w = int(round(EXCL_S * fs))
  excl = dilate(np.abs(a_ego) > 2.5, w) | dilate(esa != 0, w)
  ev = d['events'] if 'events' in d.files else np.zeros((0, 2))
  if np.ndim(ev) == 2:
    for t, name in ev:
      s = str(name).lower()
      if 'fcw' in s or 'aeb' in s or 'esa' in s:
        i = int(np.searchsorted(T, float(t)))
        excl[max(i - w, 0):i + w] = True
  # segment joins / time gaps
  gap = np.zeros(n, bool)
  gap[1:] = np.diff(T) > 0.1
  gap_ok = ~dilate(gap, int(round(MERGE_S * fs)))
  vs = arr(d, 'vid_seg', n, -1)
  joins = np.where(np.diff(vs) != 0)[0]
  edges = np.where(np.diff(lat.astype(np.int8)) != 0)[0]
  edges_at_join = int(sum(np.min(np.abs(joins - e)) <= 5 for e in edges)) if len(joins) else 0

  steer = lat & (reason == 0) & (v >= 5.0) & ~excl
  modes = {'ACC': steer & cruise, 'MADS': steer & ~cruise}
  on = onsets(pressed, gap_ok, int(round(MERGE_S * fs)))
  left_sign = 1.0 if np.nanmean(np.sign(k_meas[steer & (np.abs(ang) > 5)]) * np.sign(ang[steer & (np.abs(ang) > 5)])) >= 0 else -1.0
  kl = k_meas * left_sign      # + = left curve
  jct = dilate((des_turn > 0.3) | ((v < 40) & (lane_min < 0.3)), int(round(JCT_S * fs)))
  blinker = arr(d, 'lb', n, False).astype(bool) | arr(d, 'rb', n, False).astype(bool)
  has_fcam = 'fcam_l' in d.files and np.ndim(d['fcam_l']) and len(d['fcam_l']) == n
  lcw = lc_windows(fs, blinker, d['fcam_l'] if has_fcam else None, d['fcam_r'] if has_fcam else None)

  out = {'route': os.path.basename(path).replace('.npz', ''), 'commit': str(d['commit']) if 'commit' in d.files else '',
         'min_total': float(T[-1] - T[0]) / 60.0, 'min_excluded_steer': float((lat & (reason == 0) & excl).sum() / fs / 60.0),
         'time_gaps': int(gap.sum()), 'lat_edges': int(len(edges)), 'lat_edges_at_seg_join': edges_at_join,
         'hod': bool(has_hod), 'stock': bool(stock)}
  tot = sum(m.sum() for m in modes.values())
  for name, m in modes.items():
    mins = m.sum() / fs / 60.0
    o = on[m[on]] if len(on) else on
    r = {'min': mins, 'share': float(m.sum() / tot) if tot else float('nan'), 'onsets': int(len(o)),
         'onset_pm': float(len(o) / mins) if mins > 0 else float('nan')}
    r['hands_off_tq'] = float(np.mean(np.abs(tq[m]) < HANDS_OFF_NM)) if m.any() else float('nan')
    if has_hod:
      r['hands_off_hod'] = float(np.mean(hod[m] == 0)) if m.any() else float('nan')
    r['hands_off'] = r.get('hands_off_hod', r['hands_off_tq'])
    r['tq_med'] = float(np.median(np.abs(tq[m]))) if m.any() else float('nan')
    r['gas'] = float(np.mean(gas[m])) if m.any() else float('nan')
    r['brake'] = float(np.mean(brake[m])) if m.any() else float('nan')
    r['v_med'] = float(np.median(v[m])) if m.any() else float('nan')
    bands = {}
    for lo, hi in BANDS:
      mb = m & (v >= lo) & (v < hi)
      mn = mb.sum() / fs / 60.0
      c = int(mb[o].sum()) if len(o) else 0
      bands['%d-%d' % (lo, hi)] = [mn, c]
    r['bands'] = bands
    curv = {}
    for cname, cm in (('left', kl >= K_CURVE), ('right', kl <= -K_CURVE), ('straight', np.abs(kl) < K_STRAIGHT)):
      mc = m & cm & (v >= 30)
      curv[cname] = [mc.sum() / fs / 60.0, int(mc[o].sum()) if len(o) else 0]
    r['curves_ge30'] = curv
    curv_nolc = {}
    for cname, cm in (('left', kl >= K_CURVE), ('right', kl <= -K_CURVE), ('straight', np.abs(kl) < K_STRAIGHT)):
      mc = m & cm & (v >= 30) & ~lcw
      curv_nolc[cname] = [mc.sum() / fs / 60.0, int(mc[o].sum()) if len(o) else 0]
    r['curves_ge30_nolc'] = curv_nolc
    # re-press: a new onset within REGRAB_S of the end of the previous press (EPS flag falling edge)
    ends = np.where(pressed[:-1] & ~pressed[1:])[0] + 1
    rg = 0
    for i in o:
      k = np.searchsorted(ends, i) - 1
      if k >= 0 and i - ends[k] <= REGRAB_S * fs and m[ends[k]]:
        rg += 1
    r['regrab'] = [rg, int(len(o))]
    r['junction'] = [float((m & jct).sum() / fs / 60.0), int(jct[o].sum()) if len(o) else 0]
    out[name] = r
  return out


def rate(mn, c):
  return '%5.2f' % (c / mn) if mn > 0.2 else '   - '


def show(res):
  print('route     build      steer min  MADS share | onsets/min ACC  MADS | MADS share of onsets | hands-off ACC  MADS (src) |'
        ' |tq| med ACC MADS | gas ACC MADS | brake ACC MADS')
  agg = {'ACC': [0, 0], 'MADS': [0, 0]}
  for r in res:
    a, m = r['ACC'], r['MADS']
    on_tot = a['onsets'] + m['onsets']
    src = ('HOD' if r['hod'] else 'tq<60') + ('*' if r.get('stock') else '')
    print('%s  %-9s  %6.1f    %5.1f %%   |      %5.2f  %5.2f |        %5.1f %%         |      %4.0f %%  %4.0f %% %-5s |'
          '   %4.0f %4.0f    | %4.1f %4.1f %% | %4.1f %4.1f %%' % (
            r['route'], r['commit'][:9], a['min'] + m['min'], 100 * m['share'], a['onset_pm'], m['onset_pm'],
            100 * m['onsets'] / on_tot if on_tot else float('nan'), 100 * a['hands_off'], 100 * m['hands_off'], src,
            a['tq_med'], m['tq_med'], 100 * a['gas'], 100 * m['gas'], 100 * a['brake'], 100 * m['brake']))
    for k in agg:
      agg[k][0] += r[k]['min']; agg[k][1] += r[k]['onsets']
  am, mm = agg['ACC'][0], agg['MADS'][0]
  print('ALL                  %6.1f    %5.1f %%   |      %5.2f  %5.2f |        %5.1f %%' % (
    am + mm, 100 * mm / (am + mm), agg['ACC'][1] / am, agg['MADS'][1] / mm, 100 * agg['MADS'][1] / (agg['ACC'][1] + agg['MADS'][1])))
  print('\npress onsets per minute by speed band (km/h), ACC / MADS-only  [minutes]')
  bands = list(res[0]['ACC']['bands'].keys())
  print('route    ' + ''.join('%-24s' % b for b in bands))
  tot = {b: {'ACC': [0, 0], 'MADS': [0, 0]} for b in bands}
  for r in res:
    s = r['route'] + ' '
    for b in bands:
      a = r['ACC']['bands'][b]; m = r['MADS']['bands'][b]
      s += '%s/%s [%4.1f/%4.1f]  ' % (rate(*a), rate(*m), a[0], m[0])
      for k, x in (('ACC', a), ('MADS', m)):
        tot[b][k][0] += x[0]; tot[b][k][1] += x[1]
    print(s)
  print('ALL      ' + ''.join('%s/%s [%4.0f/%4.0f]  ' % (rate(*tot[b]['ACC']), rate(*tot[b]['MADS']), tot[b]['ACC'][0], tot[b]['MADS'][0]) for b in bands))
  print('\npress onsets per minute >= 30 km/h on left / right curves (|k| >= %.1fe-3) and straights, ACC / MADS-only' % (K_CURVE * 1e3))
  ct = {c: {'ACC': [0, 0], 'MADS': [0, 0]} for c in ('left', 'right', 'straight')}
  for r in res:
    s = r['route'] + ' '
    for c in ct:
      a = r['ACC']['curves_ge30'][c]; m = r['MADS']['curves_ge30'][c]
      s += '%-8s %s/%s [%4.1f/%4.1f]  ' % (c, rate(*a), rate(*m), a[0], m[0])
      for k, x in (('ACC', a), ('MADS', m)):
        ct[c][k][0] += x[0]; ct[c][k][1] += x[1]
    print(s)
  print('ALL      ' + ''.join('%-8s %s/%s [%4.0f/%4.0f]  ' % (c, rate(*ct[c]['ACC']), rate(*ct[c]['MADS']), ct[c]['ACC'][0], ct[c]['MADS'][0]) for c in ct))
  print('\nthe same without lane-change windows (blinker edge -%.0f..+%.0f s, %.0f s before a factory-camera line crossing),'
        ' ACC / MADS-only' % (LC_PRE_S, LC_POST_S, LC_CAM_PRE_S))
  cn = {c: {'ACC': [0, 0], 'MADS': [0, 0]} for c in ('left', 'right', 'straight')}
  for r in res:
    s = r['route'] + ' '
    for c in cn:
      a = r['ACC']['curves_ge30_nolc'][c]; m = r['MADS']['curves_ge30_nolc'][c]
      s += '%-8s %s/%s [%4.1f/%4.1f]  ' % (c, rate(*a), rate(*m), a[0], m[0])
      for k, x in (('ACC', a), ('MADS', m)):
        cn[c][k][0] += x[0]; cn[c][k][1] += x[1]
    print(s)
  print('ALL      ' + ''.join('%-8s %s/%s [%4.0f/%4.0f]  ' % (c, rate(*cn[c]['ACC']), rate(*cn[c]['MADS']), cn[c]['ACC'][0], cn[c]['MADS'][0]) for c in cn))
  st = {kind: [0.0, 0] for kind in ('op', 'stock')}
  for r in res:
    a = r['ACC']['curves_ge30_nolc']['straight']
    st['stock' if r.get('stock') else 'op'][0] += a[0]; st['stock' if r.get('stock') else 'op'][1] += a[1]
  print('KEY ACC straight >= 30 km/h without lane changes: ' + '   '.join(
    '%s %d / %.1f min = %s/min' % (k, x[1], x[0], rate(*x).strip()) for k, x in st.items() if x[0] > 0))
  print('\njunction corrections (press onsets near a turn desire or a lane loss below 40 km/h): count (per junction-minute)')
  ja = [0, 0]; jm = [0, 0]
  for r in res:
    a = r['ACC']['junction']; m = r['MADS']['junction']
    print('%s  ACC %3d (%s/min of %4.1f min)   MADS-only %3d (%s/min of %4.1f min)' % (r['route'], a[1], rate(a[0], a[1]), a[0], m[1], rate(m[0], m[1]), m[0]))
    ja[0] += a[0]; ja[1] += a[1]; jm[0] += m[0]; jm[1] += m[1]
  print('ALL       ACC %3d (%s/min)   MADS-only %3d (%s/min)   MADS share %.0f %%' % (
    ja[1], rate(*ja), jm[1], rate(*jm), 100 * jm[1] / max(ja[1] + jm[1], 1)))
  print('\nre-press: onsets within %.0f s of the previous release, share of onsets, ACC / MADS-only' % REGRAB_S)
  ra = [0, 0]; rm = [0, 0]
  for r in res:
    a = r['ACC']['regrab']; m = r['MADS']['regrab']
    print('%s  ACC %3d/%3d   MADS-only %3d/%3d' % (r['route'], a[0], a[1], m[0], m[1]))
    ra[0] += a[0]; ra[1] += a[1]; rm[0] += m[0]; rm[1] += m[1]
  print('ALL       ACC %.0f %% of %d   MADS-only %.0f %% of %d' % (100 * ra[0] / max(ra[1], 1), ra[1], 100 * rm[0] / max(rm[1], 1), rm[1]))
  print('\nsegment joins: lateral edges within 5 frames of a segment change / time gaps > 0.1 s / excluded steering min')
  for r in res:
    print('%s  edges %3d, at joins %d, gaps %d, excluded %.1f min' % (r['route'], r['lat_edges'], r['lat_edges_at_seg_join'],
                                                                      r['time_gaps'], r['min_excluded_steer']))


def main():
  ap = argparse.ArgumentParser()
  ap.add_argument('--json')
  ap.add_argument('npz', nargs='+')
  a = ap.parse_args()
  res = []
  for p in a.npz:
    r = route_split(p)
    if r['ACC']['min'] + r['MADS']['min'] < 1.0:
      print('%s: < 1 min of steering, skipped' % r['route'], file=sys.stderr)
      continue
    res.append(r)
  show(res)
  if a.json:
    with open(a.json, 'w') as f:
      json.dump(res, f, indent=1)


if __name__ == '__main__':
  main()
