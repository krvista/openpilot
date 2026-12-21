#!/usr/bin/env python3
"""i6n Phase 168: first-drive checks for Phase 156 (MDPS zero-offset shift on) and Phase 160 (50 ms smoothing of the
model output). Post-drive only, on route_extract archives; nothing here runs in the car.

  p156 <archives>
      The error boost of the ACI gain reads request - SAS, which on a straight is the start's MDPS zero offset b, so
      before Phase 156 a start with a large |b| drove straight at a gain near 1.0 instead of the base ceiling. With the
      shift on the error should go to about 0 and every start should sit at the ceiling. Per drive, on straight
      hands-off dry frames at 60 km/h and above: b (median MDPS angle - SAS, and the learned value if the archive has
      it), median gain and base ceiling, share of frames boosted (gain >= ceiling + 0.03), share with |wire - SAS| and
      |wire - MDPS angle| above the boost's error_start, and the small-signal wire -> MDPS-angle transfer and lag
      (0.15-1.5 Hz, 10 s windows above 70 km/h). The 27 drives before the shift are printed beside it (P156_STORED).
      The boost reads the controller's own angle, and with the shift on the bus angle carries the shift on top of it
      (bus - SAS stays near b), so the |wire - SAS| share is taken on the sent angle less the logged bus shift
      (mdpsZeroBusDeg); |wire - MDPS angle| stays on the bus angle, which is what the MDPS follows.
  p160 <archive> [--start S] [--seconds N] [--no-replay]
      The logged model action is the output of the 20 Hz EMA, so the value before the smoothing is recovered exactly
      (ema_invert). The request is rebuilt from it (request - G(v) x curvature difference, G fitted on the drive), the
      1-5 Hz request RMS of both is compared, and both requests are replayed through the real CarController on the
      same window: request -> wire lag at 0.1 / 0.3 Hz and wire direction reversals, paired (95 % interval by block
      bootstrap over windows). The 25 ms plan lead cannot be undone; it is a time shift only. No fixed baseline: on one
      build three drives differ by 26-51 ms. --tau is the filter time constant of the build that made the drive
      (default 0.050 s, Phase 160); the inversion is exact only for that single 20 Hz filter.

Run from the repository root with PYTHONPATH=.:opendbc_repo (the replay imports the car controller)."""
import argparse
import importlib.util
import math
import os
import sys

import numpy as np

LAT_SMOOTH_S = 0.050                        # Phase 160: modeld smooths the action curvature with this time constant


def ema_alpha(tau=LAT_SMOOTH_S, dt=0.05):
  """The weight of the new frame in modeld's smooth_value at 20 Hz frames (1 = no smoothing)."""
  return 1.0 - math.exp(-dt / tau) if tau > 0 else 1.0


EMA_ALPHA = ema_alpha()
MIN_LAT_SPEED_KPH = 0.3 * 3.6               # modeld holds the previous action at or below this speed
SPEED_BP = [0, 20, 40, 120]
BASE_CEILING_V = [0.18, 0.30, 0.75, 0.95]   # compute_torque_reduction_gain: hands-off ceiling (km/h)
ERROR_START_V = [1.25, 0.5, 0.3, 0.2]       # ... and the |request - SAS| (deg) where the error boost starts
# The 27 drives before Phase 156 (shift off): minutes, b, median gain, median ceiling, boosted share,
# share |wire - SAS| > error_start, share |wire - MDPS angle| > error_start
P156_STORED = (
  (1.0, -0.00, 0.892, 0.844, 0.547, 0.445, 0.299), (2.1, +0.10, 0.909, 0.831, 0.643, 0.506, 0.319), (0.7, -0.10, 0.927, 0.859, 0.563, 0.565, 0.360),
  (0.9, +0.20, 0.985, 0.881, 0.812, 0.652, 0.458), (1.0, -0.60, 1.000, 0.827, 0.945, 0.883, 0.296), (1.1, -0.01, 0.864, 0.823, 0.478, 0.484, 0.353),
  (1.0, -0.10, 0.900, 0.823, 0.608, 0.534, 0.321), (0.6, -0.10, 0.844, 0.825, 0.431, 0.585, 0.532), (21.7, -0.30, 0.981, 0.879, 0.692, 0.614, 0.222),
  (20.2, -0.00, 0.892, 0.891, 0.296, 0.236, 0.137), (48.6, -0.20, 0.911, 0.880, 0.475, 0.403, 0.175), (0.9, +0.10, 0.899, 0.829, 0.570, 0.560, 0.278),
  (0.7, +0.10, 0.876, 0.812, 0.513, 0.554, 0.377), (0.5, +0.20, 0.904, 0.822, 0.623, 0.586, 0.229), (1.2, -0.10, 0.879, 0.833, 0.544, 0.435, 0.273),
  (1.0, +0.10, 0.947, 0.810, 0.727, 0.633, 0.422), (1.1, -0.30, 0.963, 0.843, 0.720, 0.679, 0.319), (9.7, -0.10, 0.868, 0.863, 0.425, 0.349, 0.188),
  (33.1, +0.10, 0.895, 0.865, 0.461, 0.376, 0.183), (14.3, +0.23, 0.967, 0.883, 0.683, 0.593, 0.178), (0.5, -0.30, 0.967, 0.844, 0.747, 0.634, 0.317),
  (9.8, -0.50, 1.000, 0.889, 0.946, 0.909, 0.131), (1.6, -0.00, 0.933, 0.855, 0.600, 0.490, 0.322), (1.8, +0.60, 1.000, 0.812, 0.925, 0.867, 0.299),
  (1.6, +0.10, 0.941, 0.830, 0.696, 0.534, 0.345), (1.1, +1.00, 1.000, 0.827, 0.979, 0.999, 0.256), (1.2, +0.00, 0.921, 0.819, 0.644, 0.564, 0.358))
P156_BINS = (('|b| < 0.15', 0.0, 0.15), ('0.15-0.40', 0.15, 0.40), ('>= 0.40', 0.40, 99.0))


def ema_forward(x, alpha=EMA_ALPHA, held=None):
  """modeld's smoothing: y[n] = alpha x[n] + (1 - alpha) y[n-1]; frames with held[n] keep y[n-1]. y[0] = x[0]."""
  x = np.asarray(x, float)
  y = np.empty_like(x)
  p = x[0] if len(x) else 0.0
  for i in range(len(x)):
    if held is None or not held[i]:
      p = alpha * x[i] + (1.0 - alpha) * p
    y[i] = p
  return y


def ema_invert(y, alpha=EMA_ALPHA, held=None):
  """The exact inverse: x[n] = (y[n] - (1 - alpha) y[n-1]) / alpha. Held frames carry no input, they return y[n]."""
  y = np.asarray(y, float)
  x = y.copy()
  x[1:] = (y[1:] - (1.0 - alpha) * y[:-1]) / alpha
  if held is not None:
    h = np.asarray(held, bool)
    x[h] = y[h]
  return x


def _runs(m):
  d = np.diff(np.r_[0, np.asarray(m, int), 0])
  return list(zip(np.flatnonzero(d == 1), np.flatnonzero(d == -1)))


def _mask(d, v_min, tq_max):
  v = d['v']
  m = d['lat'] & ~d['pressed'] & (np.abs(d['tq_s']) < tq_max) & ~d['lb'] & ~d['rb'] & (d['lcs'] == 0) & (v > v_min)
  if 'hod' in d:
    m &= d['hod'] == 0
  if 'rain_w' in d:
    m &= d['rain_w'] < 0.001
  return m


def _bandpass(lo, hi, fs=100.0):
  from scipy.signal import butter, filtfilt
  b, a = butter(2, [lo / (fs / 2), hi / (fs / 2)], btype='band')
  return lambda x: filtfilt(b, a, x)


def servo_windows(d, n=1024, hop=512):
  """Small-signal wire -> MDPS angle on straight hands-off windows above 70 km/h: (lag ms, transfer) per window, from the
  cross-correlation peak of the 0.15-1.5 Hz parts (windows with wire sd above 0.03 deg and correlation above 0.85)."""
  bp = _bandpass(0.15, 1.5)
  v = d['v']
  ms = _mask(d, 70.0, 150.0) & (np.abs(d['k_meas']) * (v / 3.6) ** 2 < 0.3)
  rows = []
  for s, e in _runs(ms):
    if e - s < n + 200:
      continue
    wf, af = bp(d['wire'][s:e]), bp(d['mdps_ang'][s:e])
    for i in range(100, e - s - 100 - n + 1, hop):
      x, y = wf[i:i + n], af[i:i + n]
      if x.std() <= 0.03:
        continue
      c = np.array([np.dot(x[:n - 60], y[k:n - 60 + k]) for k in range(61)])
      k = int(np.argmax(c))
      xx = np.dot(x[:n - 60], x[:n - 60])
      den = c[k - 1] - 2 * c[k] + c[k + 1] if 0 < k < 60 else 0.0
      if den != 0.0 and c[k] / math.sqrt(xx * np.dot(y[k:n - 60 + k], y[k:n - 60 + k])) > 0.85:
        rows.append(((k + 0.5 * (c[k - 1] - c[k + 1]) / den) * 10.0, c[k] / xx))
  return np.array(rows).reshape(-1, 2)


def p156_row(d, servo=True):
  """One drive -> the Phase 156 row (None with under 30 s of straight hands-off dry driving at 60 km/h and above)."""
  if 'mdps_ang' not in d:
    return None
  v = d['v']
  m = _mask(d, 60.0, 100.0) & (np.abs(d['k_meas']) * (v / 3.6) ** 2 < 0.3)
  if m.sum() < 3000:
    return None
  g, vm = d['gain'][m], v[m]
  base, es = np.interp(vm, SPEED_BP, BASE_CEILING_V), np.interp(vm, SPEED_BP, ERROR_START_V)
  wire = d['wire'][m]
  own = wire - np.nan_to_num(d['mz_bus'][m]) if 'mz_bus' in d else wire   # the angle the boost reads (module doc)
  r = dict(minutes=m.sum() / 6000.0, b=float(np.median(d['mdps_ang'][m] - d['ang'][m])), gain=float(np.median(g)),
           base=float(np.median(base)), gain_minus_base=float(np.median(g) - np.median(base)),
           boosted=float(np.mean(g >= base + 0.03)), err_sas=float(np.mean(np.abs(own - d['ang'][m]) > es)),
           err_mdps=float(np.mean(np.abs(wire - d['mdps_ang'][m]) > es)), learned=float('nan'), shift=float('nan'),
           lag_ms=float('nan'), transfer=float('nan'), windows=0)
  for key, names in (('learned', ('mz_fast',)), ('shift', ('mz_bus', 'mz_comp'))):   # shift: what is on the bus
    for name in names:
      if name in d and np.isfinite(d[name][m]).any():
        r[key] = float(np.nanmedian(d[name][m]))
        break
  if servo:
    w = servo_windows(d)
    r['windows'] = len(w)
    if len(w) >= 5:
      r['lag_ms'], r['transfer'] = float(np.median(w[:, 0])), float(np.median(w[:, 1]))
  return r


def p156_bins(rows):
  """Time-weighted means by |b| bin of rows (minutes, b, gain, base, boosted, err_sas, err_mdps)."""
  o = np.array(rows, float).reshape(-1, 7)
  out = []
  for name, lo, hi in P156_BINS:
    k = (np.abs(o[:, 1]) >= lo) & (np.abs(o[:, 1]) < hi)
    w = o[k, 0]
    out.append((name, int(k.sum()), float(w.sum())) + (tuple(float(np.average(c, weights=w)) for c in
                                                             (o[k, 2] - o[k, 3], o[k, 4], o[k, 5], o[k, 6])) if k.any() else (math.nan,) * 4))
  return out


def print_p156(named_rows):
  print('drive            min     b  learned shift   gain  ceiling  boosted  |wire-SAS|>start  |wire-MDPS|>start  servo lag ms  transfer (windows)')
  for name, r in named_rows:
    print(f"{name:14s} {r['minutes']:5.1f} {r['b']:+5.2f}  {r['learned']:+6.2f} {r['shift']:+5.2f}  {r['gain']:.3f}   {r['base']:.3f}     {r['boosted']:.2f}"
          f"            {r['err_sas']:.2f}               {r['err_mdps']:.2f}        {r['lag_ms']:6.0f}     {r['transfer']:.3f} ({r['windows']})")
  new = p156_bins([(r['minutes'], r['b'], r['gain'], r['base'], r['boosted'], r['err_sas'], r['err_mdps']) for _, r in named_rows])
  print('\n|b| bin      before the shift (27 drives)                               |  these drives')
  print('             drives   min  gain-ceiling boosted |w-SAS|>st |w-MDPS|>st  |  drives   min  gain-ceiling boosted |w-SAS|>st |w-MDPS|>st')
  for a, b in zip(p156_bins(P156_STORED), new):
    print(f'{a[0]:11s}' + '  |'.join(f'  {x[1]:5d} {x[2]:6.1f}    {x[3]:+.3f}     {x[4]:.2f}     {x[5]:.2f}      {x[6]:.2f}    ' for x in (a, b)))
  print('|wire-SAS| is taken on the sent angle less the logged bus shift (the angle the boost reads).\n'
        'expected with the shift on: gain - ceiling about 0 to +0.03 and |wire - SAS| > start about 0.2 in every bin;\n'
        'kill MDPS_ZERO_COMP = False if the straight-line response is judged slower.')


def recover_request(d, alpha=EMA_ALPHA):
  """The request (deg) the same drive would have had without the 50 ms smoothing: the 20 Hz action curvature is inverted
  (ema_invert) and the difference is applied to the logged request with the drive's own request gain G(v) (deg per 1/m,
  fitted on 0.2-2 Hz). Returns (request, G fit)."""
  v, lat, mf = d['v'], d['lat'], d['model_frame']
  chg = np.r_[0, np.flatnonzero(np.diff(mf) != 0) + 1]   # first 100 Hz row of every model frame
  y20 = np.nan_to_num(d['k_model'][chg])
  x20 = ema_invert(y20, alpha, held=v[chg] <= MIN_LAT_SPEED_KPH)
  idx = np.searchsorted(chg, np.arange(len(v)), side='right') - 1
  bp = _bandpass(0.2, 2.0)
  ok = lat & ~d['pressed'] & (v > 20)
  ap, kc = bp(d['apply']), bp(d['k_ctrl'])
  vb = np.arange(25, 140, 10)
  G = np.array([-(ap[m] @ kc[m]) / (kc[m] @ kc[m]) if m.sum() > 3000 else np.nan for m in (ok & (np.abs(v - c) < 5) for c in vb)])
  good = np.isfinite(G)
  if good.sum() < 2:
    raise ValueError('too little steering for the request gain fit')
  fit = np.polyfit((vb[good] / 3.6) ** 2, G[good], 1)
  return d['apply'] + np.where(lat, -np.polyval(fit, (v / 3.6) ** 2) * (x20[idx] - y20[idx]), 0.0), fit


def replay_wire(d, request, a, b):
  """Rows a..b of the drive through the real CarController (the e184 Car harness, open loop) with the given request.
  Returns (sent angle, sending). HOD, the rain guard, the learned zero offset and the logged CarControlSP fields
  (pressFadeDeg / cornerAhead / cornerAheadAddDeg, the cc_* columns of a v18 archive) are not fed: both arms of a paired
  comparison get the same inputs, and the comparison is made on dry hands-off frames."""
  here = os.path.dirname(os.path.abspath(__file__))
  spec = importlib.util.spec_from_file_location('e184_solo_identity', os.path.join(here, 'probes', 'qa', 'e184_solo_identity.py'))
  argv, sys.argv = sys.argv, ['x']
  try:
    e = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(e)
  finally:
    sys.argv = argv
  import opendbc.car.hyundai.carcontroller as ccmod
  n = len(d['v'])
  car = e.Car()

  def col(name, default):
    return d[name] if name in d and np.ndim(d[name]) and len(d[name]) == n else np.full(n, default)
  fin = math.isfinite
  lfa, req, lvl, md, ld, lead = col('lfa_sym', -1), col('cb_req', math.nan), col('cb_lvl2', 0), col('mdps_ang', math.nan), col('lead_d', math.nan), col('lead', False)
  wiper, b18 = col('wiper', -1.0), col('wiper_b18', -1)
  wire, act = np.zeros(b - a), np.zeros(b - a, bool)
  for k in range(a, b):
    wp = float(wiper[k])
    car.step(cmd=float(request[k]), v=float(d['v'][k]) / 3.6, tq=float(d['tq_s'][k]), wheel=float(d['ang'][k]), lat_active=bool(d['lat'][k]),
             pressed=bool(d['pressed'][k]), blinker=bool(d['lb'][k]), blinker_right=bool(d['rb'][k]), a_ego=float(d['a_ego'][k]),
             gas=bool(d['gas'][k]), lane_prob_min=float(d['lane_min'][k]) if fin(d['lane_min'][k]) else 0.0, bs_l=bool(d['bsl'][k]),
             bs_r=bool(d['bsr'][k]), wheel_rate=float(d['rate'][k]), lfa_state=int(lfa[k]) if fin(lfa[k]) else -1,
             gw_req_angle=float(req[k]) if fin(req[k]) else None, gw_req_lvl2=int(lvl[k]) if fin(lvl[k]) else 0,
             mads=bool(col('mads_enabled', False)[k]), cruise_enabled=bool(col('cruise', False)[k]),
             cruise_available=bool(col('cruise_avail', True)[k]), gear=e.GEAR.get(int(col('gear', 2)[k]), 'drive'),
             lat_granted=bool(col('lat_granted', True)[k]), gps_fix_seen=bool(col('gps_seen', 1)[k]),
             lead_dist=float(ld[k]) if (bool(lead[k]) and fin(ld[k])) else None, mdps_angle_2=float(md[k]) if fin(md[k]) else None,
             tx_rejected=bool(col('tx_reject', 0)[k]), cc_lc_active=bool(d['lcs'][k] == 2), wiper=fin(wp) and wp > 0,
             wiper_stale=not (fin(wp) and wp >= 0), wiper_mode=(int(b18[k]) & 3 if b18[k] >= 0 else (int(wp) if wp >= 0 else 0)))
    cc = car.cc
    wire[k - a] = cc.rpf_sent if (getattr(ccmod.CarControllerParams, 'RAIN_POSTFILTER', False) and hasattr(cc, 'rpf_sent')) else cc.wire_sent_last
    act[k - a] = bool(cc.steer_debug_flags & ccmod.SF_WIRE_ACTIVE)
  return wire, act


def paired_lag(ref, wires, mask, v, n=2048, hop=1024, seed=0, boot=600):
  """Request -> wire lag of several wires against one reference request, on the same windows (Hann, detrended; hands-off
  rows of mask, mean speed 60 km/h and above). Returns {name: dict(lag ms at 0.1 / 0.3 Hz, reversals and steps per
  minute)} plus 'windows', 'minutes', and for every wire after the first the lag difference to the first with a 95 %
  block-bootstrap interval ('d0.1', 'd0.3')."""
  win = np.hanning(n + 1)[:n]
  f = np.fft.rfftfreq(n, 0.01)
  t = np.arange(n)
  names = list(wires)
  W = []
  for s, e in _runs(mask):
    for i in range(s, e - n + 1, hop):
      sl = slice(i, i + n)
      if v[sl].mean() < 60.0:
        continue

      def F(x):
        return np.fft.rfft((x - np.polyval(np.polyfit(t, x, 1), t)) * win)
      X0 = F(ref[sl])
      rec = dict(P=np.abs(X0) ** 2)
      for nm in names:
        w = wires[nm][sl]
        nz = np.diff(w)
        nz = nz[nz != 0]
        rec[nm] = (np.conj(X0) * F(w), len(nz), int((np.sign(nz[1:]) != np.sign(nz[:-1])).sum()) if len(nz) > 1 else 0)
      W.append(rec)

  def at(p, f0):
    k = int(round(f0 / f[1]))
    return p[k - 1:k + 2].sum()

  def lag(ii, nm, f0):
    h = sum(at(W[j][nm][0], f0) for j in ii) / sum(at(W[j]['P'], f0) for j in ii)
    return -math.degrees(np.angle(h)) / 360.0 / f0 * 1000.0
  out = dict(windows=len(W), minutes=len(W) * n / 2 / 100 / 60)
  if len(W) < 4:
    return out
  ii = range(len(W))
  for nm in names:
    out[nm] = {'0.1': lag(ii, nm, 0.1), '0.3': lag(ii, nm, 0.3), 'rev_per_min': sum(W[j][nm][2] for j in ii) / out['minutes'] / 2,
               'steps_per_min': sum(W[j][nm][1] for j in ii) / out['minutes'] / 2}
  rng = np.random.default_rng(seed)
  blocks = [list(ii)[k:k + 2] for k in range(0, len(W), 2)]   # windows overlap by half: resample pairs
  for nm in names[1:]:
    for f0 in (0.1, 0.3):
      B = []
      for _ in range(boot):
        jj = [j for p in rng.integers(0, len(blocks), len(blocks)) for j in blocks[p]]
        B.append(lag(jj, nm, f0) - lag(jj, names[0], f0))
      out[nm]['d%.1f' % f0] = (out[nm]['%.1f' % f0] - out[names[0]]['%.1f' % f0], *np.percentile(B, [2.5, 97.5]))
  return out


def p160(d, start_s=0.0, seconds=None, replay=True, tau=LAT_SMOOTH_S):
  """The Phase 160 check of one drive; prints and returns the numbers."""
  n = len(d['v'])
  a = min(int(start_s * 100), n)
  b = n if seconds is None else min(n, a + int(seconds * 100))
  rec, fit = recover_request(d, ema_alpha(tau))
  log = d['apply']
  m = _mask(d, 60.0, 150.0)
  m[:a] = False
  m[b:] = False
  bp = _bandpass(1.0, 5.0)
  r1, r0 = bp(log)[m], bp(rec)[m]
  out = dict(rows=int(m.sum()), rms_logged=float(np.sqrt(np.mean(r1 ** 2))) if m.any() else math.nan,
             rms_recovered=float(np.sqrt(np.mean(r0 ** 2))) if m.any() else math.nan, gain_fit=[float(x) for x in fit])
  out['rms_change_pct'] = 100.0 * (out['rms_logged'] / out['rms_recovered'] - 1.0) if m.any() else math.nan
  print(f"hands-off rows at 60 km/h and above: {out['rows']} ({out['rows'] / 6000:.1f} min); request 1-5 Hz RMS without the smoothing "
        f"{out['rms_recovered']:.4f} deg, logged {out['rms_logged']:.4f} deg ({out['rms_change_pct']:+.1f} %)")
  if replay:
    w0, a0 = replay_wire(d, rec, a, b)
    w1, a1 = replay_wire(d, log, a, b)
    mk = m[a:b] & a0 & a1
    mk[:1000] = False
    v = d['v'][a:b]
    tot = paired_lag(rec[a:b], dict(before=w0, after=w1), mk, v)
    own = dict(before=paired_lag(rec[a:b], dict(w=w0), mk, v), after=paired_lag(log[a:b], dict(w=w1), mk, v))
    out.update(total=tot, send_stage=own)
    print(f"paired replay rows {a}..{b}: windows {tot['windows']} ({tot['minutes']:.1f} min)")
    if 'after' in tot:
      for f0 in ('0.1', '0.3'):
        dd = tot['after']['d' + f0]
        print(f"  {f0} Hz  un-smoothed request -> wire: before {tot['before'][f0]:5.1f} ms, after {tot['after'][f0]:5.1f} ms, "
              f"difference {dd[0]:+.1f} [{dd[1]:+.1f}, {dd[2]:+.1f}] ms;  own request -> wire (send stage): "
              f"{own['before']['w'][f0]:5.1f} -> {own['after']['w'][f0]:5.1f} ms")
      print(f"  wire direction reversals per minute {tot['before']['rev_per_min']:.0f} -> {tot['after']['rev_per_min']:.0f}, "
            f"steps per minute {tot['before']['steps_per_min']:.0f} -> {tot['after']['steps_per_min']:.0f}")
  return out


def _load(path):
  with np.load(path, allow_pickle=True) as z:
    return {k: z[k] for k in z.files}


def main(argv=None):
  ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
  sub = ap.add_subparsers(dest='cmd', required=True)
  s1 = sub.add_parser('p156', help='Phase 156 table per drive beside the 27 earlier drives')
  s1.add_argument('archives', nargs='+')
  s1.add_argument('--no-servo', action='store_true', help='skip the wire -> MDPS-angle windows')
  s2 = sub.add_parser('p160', help='Phase 160 request RMS and paired replay')
  s2.add_argument('archive')
  s2.add_argument('--start', type=float, default=0.0, help='window start (s from the first row)')
  s2.add_argument('--seconds', type=float, default=None)
  s2.add_argument('--no-replay', action='store_true')
  s2.add_argument('--tau', type=float, default=LAT_SMOOTH_S, help='smoothing time constant of the drive\'s build (s)')
  a = ap.parse_args(argv)
  if a.cmd == 'p156':
    rows = []
    for p in a.archives:
      r = p156_row(_load(p), servo=not a.no_servo)
      if r is not None:
        rows.append((os.path.basename(p)[:14], r))
    print_p156(rows)
    return rows
  return p160(_load(a.archive), a.start, a.seconds, replay=not a.no_replay, tau=a.tau)


if __name__ == '__main__':
  main(sys.argv[1:])
