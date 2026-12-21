#!/usr/bin/env python3
"""i6n Phase 168 / 179: first-drive checks for Phase 154 (hold-freeze), 156 (MDPS zero-offset shift on), 158 (hand-test
debounce), 160 (50 ms smoothing of the model output) and the lane position in curves. Post-drive only, on route_extract
archives; nothing here runs in the car.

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
      Phase 179: a column with the mean (own angle - SAS), the boost's input (about b before the shift, about 0 with
      it); the drives are binned by the learned offset (mz_fast) where the archive has it; the expectation line is the
      |b| < 0.15 bin of the stored drives; and the same table at 40 km/h and above (urban drives have little at 60+).
  p154 <archives> [--replay OUT ...] [--slip ...]
      Replays each archive through the real CarController (replay_cc.py: the logged zero offset, the logged slip side,
      the used command of a v19 archive) as shipped and with the Phase 153 kill values (P153_KILL), or reads given
      replay_cc --full outputs with configurations 'head' and 'p153'. Holds (runs of the freeze) per lateral hour, the
      onset |torque| and speed, the |torque| at the release (< 80, 80-100, 100-120, >= 120 Nm), the frames from the
      release until the cap stops lowering the gain, and the strict-frame ledger of the shipped controller against
      Phase 153 with the op-active strict frames (both sending) as the denominator (the Phase 154 50 % floor is an
      owner-approved exception, Phase 175). With a v19 archive: agreement of the logged flag (sp_guard).
  p158 <archives> [--replay OUT ...] [--slip ...]
      The same replay with 'head', 'db0' (MDPS_ZERO_COMP_HAND_DEBOUNCE = 0) and 'off' (MDPS_ZERO_COMP = False): shift
      take-offs and gain dips (gain more than 0.05 below the shift off) as events and per hour, the hands-off full-shift
      share, strict ledgers against the shift off (the contract) and against the no-debounce controller, force on SAS
      and on STEERING_ANGLE_2, and the light-hand (60-119 Nm, not strict) frames with more force than the shift off.
  lane <archives> [--common]
      Hands-off op steering (no hand in the second before, |torque| < 60 Nm), factory-camera lines of quality 3 or more:
      the inner / outer line margin (line distance - 0.94 m) per corner phase (entry / mid / exit from the curvature
      run), turn direction and speed band, the inward offset, straights; the curve episodes whose inner margin fell
      under 0.30 m; fresh interventions at 30 km/h and above (into / against the curve, the accel yield in the second
      before, the gap |controller angle - SAS| at full gain). Turn sign: in these archives k_ctrl, k_model and k_meas
      > 0 is a RIGHT turn and SAS > 0 a left turn. --common keeps only the 50 m GPS cells with corner frames on every
      drive (the same curves across builds).
  p160 <archives> [--start S] [--seconds N] [--no-replay] [--win-s 10.24]
      The logged model action is the output of the 20 Hz EMA, so the value before the smoothing is recovered exactly
      (ema_invert) - on the model's own 20 Hz values (model_k20 of a route_extract v19 archive, Phase 178); an older
      archive only has the action interpolated at carState times, taken at each model-frame change, which is near but
      not exact. The logged request is cc_used (v19: the command the car controller used) or else 'apply'. The request is rebuilt from it (request - G(v) x curvature difference, G fitted on the drive), the
      1-5 Hz request RMS of both is compared, and both requests are replayed through the real CarController on the
      same window: request -> wire lag at 0.1 / 0.3 Hz and wire direction reversals, paired (95 % interval by block
      bootstrap over windows). The 25 ms plan lead cannot be undone; it is a time shift only. No fixed baseline: on one
      build three drives differ by 26-51 ms. --tau is the filter time constant of the build that made the drive
      (default 0.050 s, Phase 160); the inversion is exact only for that single 20 Hz filter.
      Phase 179: 10.24 s windows (lags at 0.3 / 1 Hz; --win-s 20.48 gives the 0.1 / 0.3 Hz of Phase 168) from 30 km/h,
      per speed band (30-45, 45-60, 60-80, 80+) and over all, pooled over every archive given, with the send stage
      (each arm's own request -> wire) as a paired difference with its 95 % interval. A replay estimate: the request
      without the smoothing is rebuilt with the drive's fitted G(v).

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


def p156_row(d, servo=True, v_min=60.0):
  """One drive -> the Phase 156 row (None with under 30 s of straight hands-off dry driving at v_min km/h and above).
  Phase 179: own_sas = mean (controller's own angle - SAS), the input of the error boost (about b before the shift, about
  0 with it), and bin_b = the |b| the drive is binned by: the learned offset (mz_fast) when the archive has it - the
  median of MDPS angle - SAS sits on the 0.1 deg grid of both angles and read +0.1 on a drive that learned +0.28."""
  if 'mdps_ang' not in d:
    return None
  v = d['v']
  m = _mask(d, v_min, 100.0) & (np.abs(d['k_meas']) * (v / 3.6) ** 2 < 0.3)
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
           lag_ms=float('nan'), transfer=float('nan'), windows=0, own_sas=float(np.mean(own - d['ang'][m])),
           mean_gain_minus_base=float(np.mean(g - base)), v_min=float(v_min))
  for key, names in (('learned', ('mz_fast',)), ('shift', ('mz_bus', 'mz_comp'))):   # shift: what is on the bus
    for name in names:
      if name in d and np.isfinite(d[name][m]).any():
        r[key] = float(np.nanmedian(d[name][m]))
        break
  r['bin_b'] = r['learned'] if (math.isfinite(r['learned']) and r['learned'] != 0.0) else r['b']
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


def p156_expectation():
  """The expectation line with the shift on: every |b| bin reads like the |b| < 0.15 bin of the stored drives (the boost
  still answers ordinary request - SAS errors; Phase 168 had printed 'about 0 to +0.03 and 0.2', below that level)."""
  small = p156_bins(P156_STORED)[0]
  return (f"expected with the shift on: every |b| bin like the |b| < 0.15 bin before the shift (gain - ceiling {small[3]:+.3f}, "
          f"boosted {small[4]:.2f}, |wire - SAS| > start {small[5]:.2f});")


def print_p156(named_rows, stored=True):
  v_min = named_rows[0][1]['v_min'] if named_rows else 60.0
  print(f'straight hands-off dry frames at {v_min:.0f} km/h and above')
  print('drive            min     b  learned shift  own-SAS   gain  ceiling  boosted  |wire-SAS|>start  |wire-MDPS|>start  servo lag ms  transfer (windows)')
  for name, r in named_rows:
    print(f"{name:14s} {r['minutes']:5.1f} {r['b']:+5.2f}  {r['learned']:+6.2f} {r['shift']:+5.2f}  {r['own_sas']:+6.2f}  {r['gain']:.3f}   {r['base']:.3f}     {r['boosted']:.2f}"
          f"            {r['err_sas']:.2f}               {r['err_mdps']:.2f}        {r['lag_ms']:6.0f}     {r['transfer']:.3f} ({r['windows']})")
  new = p156_bins([(r['minutes'], r['bin_b'], r['gain'], r['base'], r['boosted'], r['err_sas'], r['err_mdps']) for _, r in named_rows])
  if not stored:
    print('\n|b| bin (learned b)  drives   min  gain-ceiling boosted |w-SAS|>st |w-MDPS|>st')
    for x in new:
      print(f'{x[0]:19s}  {x[1]:5d} {x[2]:6.1f}    {x[3]:+.3f}     {x[4]:.2f}     {x[5]:.2f}      {x[6]:.2f}')
    return
  print('\n|b| bin      before the shift (27 drives)                               |  these drives (binned by the learned b)')
  print('             drives   min  gain-ceiling boosted |w-SAS|>st |w-MDPS|>st  |  drives   min  gain-ceiling boosted |w-SAS|>st |w-MDPS|>st')
  for a, b in zip(p156_bins(P156_STORED), new):
    print(f'{a[0]:11s}' + '  |'.join(f'  {x[1]:5d} {x[2]:6.1f}    {x[3]:+.3f}     {x[4]:.2f}     {x[5]:.2f}      {x[6]:.2f}    ' for x in (a, b)))
  print('|wire-SAS| is taken on the sent angle less the logged bus shift (the angle the boost reads).\n'
        + p156_expectation() + '\nkill MDPS_ZERO_COMP = False if the straight-line response is judged slower.')


def logged_request(d):
  """The logged request per row: route_extract v19 cc_used (the command the car controller used in that step) when the
  archive has it, else 'apply' (carControl interpolated at carState times)."""
  return d['cc_used'] if 'cc_used' in d else d['apply']


def model_frames(d, alpha=EMA_ALPHA):
  """(y20, x20, idx): the logged 20 Hz action curvature, the same before the smoothing (ema_invert) and, per 100 Hz row,
  the model frame it belongs to (-1 before the first). Phase 178: from model_k20 / model_t20 (route_extract v19, the
  model's own values, every frame once) when the archive has them; else the first 100 Hz row of every model_frame
  change of the interpolated k_model, which is only near the model's value."""
  v = d['v']
  if 'model_k20' in d and 'model_t20' in d and len(d['model_k20']):
    y20, t20 = np.nan_to_num(np.asarray(d['model_k20'], float)), np.asarray(d['model_t20'], float)
    held = np.interp(t20, d['T'], v) <= MIN_LAT_SPEED_KPH
    idx = np.searchsorted(t20, d['T'], side='right') - 1
  else:
    mf = d['model_frame']
    chg = np.r_[0, np.flatnonzero(np.diff(mf) != 0) + 1]   # first 100 Hz row of every model frame
    y20 = np.nan_to_num(d['k_model'][chg])
    held = v[chg] <= MIN_LAT_SPEED_KPH
    idx = np.searchsorted(chg, np.arange(len(v)), side='right') - 1
  return y20, ema_invert(y20, alpha, held=held), idx


def recover_request(d, alpha=EMA_ALPHA):
  """The request (deg) the same drive would have had without the 50 ms smoothing: the 20 Hz action curvature is inverted
  (ema_invert) and the difference is applied to the logged request with the drive's own request gain G(v) (deg per 1/m,
  fitted on 0.2-2 Hz). Returns (request, G fit)."""
  v, lat = d['v'], d['lat']
  y20, x20, idx = model_frames(d, alpha)
  diff = np.where(idx >= 0, x20[np.clip(idx, 0, len(x20) - 1)] - y20[np.clip(idx, 0, len(y20) - 1)], 0.0)
  req = logged_request(d)
  bp = _bandpass(0.2, 2.0)
  ok = lat & ~d['pressed'] & (v > 20)
  ap, kc = bp(req), bp(d['k_ctrl'])
  vb = np.arange(25, 140, 10)
  G = np.array([-(ap[m] @ kc[m]) / (kc[m] @ kc[m]) if m.sum() > 3000 else np.nan for m in (ok & (np.abs(v - c) < 5) for c in vb)])
  good = np.isfinite(G)
  if good.sum() < 2:
    raise ValueError('too little steering for the request gain fit')
  fit = np.polyfit((vb[good] / 3.6) ** 2, G[good], 1)
  return req + np.where(lat, -np.polyval(fit, (v / 3.6) ** 2) * diff, 0.0), fit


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


P160_BANDS = (('30-45', 30.0, 45.0), ('45-60', 45.0, 60.0), ('60-80', 60.0, 80.0), ('80+', 80.0, 999.0))
WIN_S = 10.24                               # Phase 179: 10.24 s windows (urban drives gave 0-1 windows of 20.48 s at 60+)
P160_DIFFS = (('total', 'before', 'after'), ('send', 'before', 'own_after'))


def lag_freqs(n):
  """The two frequencies a window of n rows (100 Hz) resolves well: 0.1 / 0.3 Hz from 20.48 s windows, else 0.3 / 1 Hz."""
  return (0.1, 0.3) if n >= 2048 else (0.3, 1.0)


def lag_windows(pairs, wires, mask, v, n=1024, hop=None, bands=P160_BANDS, tag=''):
  """Hann windows (detrended, hop n / 2) on the runs of mask. pairs = {name: (reference request, wire)}: per window the
  speed band of its mean speed and, per pair, the cross spectrum reference x wire and the reference power; wires =
  {name: wire}: direction reversals and steps. Windows below the lowest band are dropped."""
  hop = hop or n // 2
  win = np.hanning(n + 1)[:n]
  t = np.arange(n)

  def F(x):
    return np.fft.rfft((x - np.polyval(np.polyfit(t, x, 1), t)) * win)
  W = []
  for s, e in _runs(mask):
    for i in range(s, e - n + 1, hop):
      sl = slice(i, i + n)
      vm = float(np.mean(v[sl]))
      band = next((b for b, lo, hi in bands if lo <= vm < hi), None)
      if band is None:
        continue
      rec = dict(band=band, tag=tag, start=int(i))
      spec = {}
      for nm, (ref, w) in pairs.items():
        if id(ref) not in spec:
          spec[id(ref)] = F(ref[sl])
        X0 = spec[id(ref)]
        rec[nm] = (np.conj(X0) * F(w[sl]), np.abs(X0) ** 2)
      for nm, w in wires.items():
        nz = np.diff(w[sl])
        nz = nz[nz != 0]
        rec['rs_' + nm] = (len(nz), int((np.sign(nz[1:]) != np.sign(nz[:-1])).sum()) if len(nz) > 1 else 0)
      W.append(rec)
  return W


def lag_stats(W, n, diffs=P160_DIFFS, seed=0, boot=600):
  """Lags (ms) pooled over the windows W for every pair at lag_freqs(n), reversals / steps per minute per wire, and for
  each (name, a, b) of diffs the difference b - a with a 95 % block-bootstrap interval (blocks of two neighbouring
  windows, which overlap by half)."""
  f = np.fft.rfftfreq(n, 0.01)
  fr = lag_freqs(n)

  def at(p, f0):
    k = int(round(f0 / f[1]))
    return p[max(k - 1, 1):k + 2].sum()

  def lag(ii, nm, f0):
    h = sum(at(W[j][nm][0], f0) for j in ii) / sum(at(W[j][nm][1], f0) for j in ii)
    return -math.degrees(np.angle(h)) / 360.0 / f0 * 1000.0
  out = dict(windows=len(W), minutes=len(W) * n / 2 / 100 / 60, freqs=fr)
  if len(W) < 4:
    return out
  ii = list(range(len(W)))
  for nm, x in W[0].items():
    if isinstance(x, tuple) and nm.startswith('rs_'):
      out[nm[3:] + '_steps_per_min'] = sum(W[j][nm][0] for j in ii) / out['minutes'] / 2
      out[nm[3:] + '_rev_per_min'] = sum(W[j][nm][1] for j in ii) / out['minutes'] / 2
    elif isinstance(x, tuple):
      out[nm] = {str(f0): lag(ii, nm, f0) for f0 in fr}
  rng = np.random.default_rng(seed)
  blocks = [ii[k:k + 2] for k in range(0, len(W), 2)]
  for name, a, b in diffs:
    out[name] = {}
    for f0 in fr:
      B = []
      for _ in range(boot):
        jj = [j for p in rng.integers(0, len(blocks), len(blocks)) for j in blocks[p]]
        B.append(lag(jj, b, f0) - lag(jj, a, f0))
      out[name][str(f0)] = (out[b][str(f0)] - out[a][str(f0)], *[float(x) for x in np.percentile(B, [2.5, 97.5])])
  return out


def p160_drive(d, start_s=0.0, seconds=None, replay=True, tau=LAT_SMOOTH_S, win_s=WIN_S, tag=''):
  """One drive: the request RMS numbers (hands-off, 60 km/h and above, as Phase 168) and, with the replay, its lag
  windows (hands-off, 30 km/h and above, both arms sending). Returns (numbers, windows)."""
  n = len(d['v'])
  a = min(int(start_s * 100), n)
  b = n if seconds is None else min(n, a + int(seconds * 100))
  rec, fit = recover_request(d, ema_alpha(tau))
  log = logged_request(d)
  m = _mask(d, 60.0, 150.0)
  m[:a] = False
  m[b:] = False
  bp = _bandpass(1.0, 5.0)
  r1, r0 = bp(log)[m], bp(rec)[m]
  out = dict(rows=int(m.sum()), rms_logged=float(np.sqrt(np.mean(r1 ** 2))) if m.any() else math.nan,
             rms_recovered=float(np.sqrt(np.mean(r0 ** 2))) if m.any() else math.nan, gain_fit=[float(x) for x in fit])
  out['rms_change_pct'] = 100.0 * (out['rms_logged'] / out['rms_recovered'] - 1.0) if m.any() else math.nan
  print(f"{tag or 'drive'}: hands-off rows at 60 km/h and above: {out['rows']} ({out['rows'] / 6000:.1f} min); request 1-5 Hz RMS "
        f"without the smoothing {out['rms_recovered']:.4f} deg, logged {out['rms_logged']:.4f} deg ({out['rms_change_pct']:+.1f} %)")
  W = []
  if replay:
    w0, a0 = replay_wire(d, rec, a, b)
    w1, a1 = replay_wire(d, log, a, b)
    mk = _mask(d, 30.0, 150.0)[a:b] & a0 & a1
    mk[:1000] = False
    W = lag_windows(dict(before=(rec[a:b], w0), after=(rec[a:b], w1), own_after=(log[a:b], w1)), dict(before=w0, after=w1), mk,
                    d['v'][a:b], n=int(round(win_s * 100)), tag=tag)
  return out, W


def p160_table(W, win_s=WIN_S, seed=0):
  """Per speed band and over every band: lag_stats of the pooled windows."""
  n = int(round(win_s * 100))
  return {b: lag_stats([w for w in W if b == 'all' or w['band'] == b], n, seed=seed) for b in [x[0] for x in P160_BANDS] + ['all']}


def print_p160(T, win_s=WIN_S):
  print(f"Phase 160 replay estimate ({win_s:.2f} s windows, hands-off, both arms sending; the un-smoothed request is rebuilt "
        f"with the drive's fitted G(v), the 25 ms plan lead is not undone)")
  print('band     windows  min | un-smoothed request -> wire, before / after the smoothing, difference [95 %] | '
        'send stage (own request -> wire) difference [95 %] | wire reversals / min before -> after')
  for b, s in T.items():
    if 'total' not in s:
      print(f"{b:7s} {s['windows']:7d} {s['minutes']:5.1f} | too few windows")
      continue
    cells = []
    for f0 in s['freqs']:
      k = str(f0)
      tt, ss = s['total'][k], s['send'][k]
      cells.append(f"{f0:g} Hz {s['before'][k]:5.1f} / {s['after'][k]:5.1f} ms, {tt[0]:+5.1f} [{tt[1]:+.1f}, {tt[2]:+.1f}] | "
                   f"send {ss[0]:+5.1f} [{ss[1]:+.1f}, {ss[2]:+.1f}]")
    print(f"{b:7s} {s['windows']:7d} {s['minutes']:5.1f} | " + ' ; '.join(cells)
          + f" | {s['before_rev_per_min']:.0f} -> {s['after_rev_per_min']:.0f}")


def p160(d, start_s=0.0, seconds=None, replay=True, tau=LAT_SMOOTH_S, win_s=WIN_S):
  """The Phase 160 check of one drive; prints and returns the numbers (the band table under 'bands' with the replay)."""
  out, W = p160_drive(d, start_s, seconds, replay, tau, win_s)
  if replay:
    out['bands'] = p160_table(W, win_s)
    print_p160(out['bands'], win_s)
  return out


# ------------------------------------------------------------------ Phase 154 / 158 (replays of the real controller)
GF_HOLD_FREEZE = 1 << 4                    # carcontroller.py: the hold-climb freeze lowered the message gain this frame
P153_KILL = 'p153:HOLD_CLIMB_RELEASE_FRAMES=1;HOLD_CLIMB_RELEASE_HARD_NM=0.0;HOLD_CLIMB_RATCHET_FLOOR=0.0;HOLD_CLIMB_REGRAB_FRAMES=0'
P158_CFGS = ('head', 'db0:MDPS_ZERO_COMP_HAND_DEBOUNCE=0', 'off:MDPS_ZERO_COMP=False')
RELEASE_BINS = ((0.0, 80.0), (80.0, 100.0), (100.0, 120.0), (120.0, 1e9))


def _replay_cc():
  here = os.path.dirname(os.path.abspath(__file__))
  spec = importlib.util.spec_from_file_location('replay_cc_fdc', os.path.join(here, 'replay_cc.py'))
  m = importlib.util.module_from_spec(spec)
  spec.loader.exec_module(m)
  return m


def run_replay(path, cfgs, ref=None, slip=None):
  """replay_cc.run of an archive with --full, the logged zero offset (mz_fast) as the per-frame target, the logged slip
  side when the archive has it, and the command the car used (cc_used) on a v19 archive."""
  import tempfile
  rc = _replay_cc()
  with np.load(path, allow_pickle=True) as z:
    files = set(z.files)
    mz = z['mz_fast'].astype(float) if 'mz_fast' in files else None
  tmp, src = None, 'none'
  if mz is not None:
    fd, tmp = tempfile.mkstemp(suffix='.npy')
    os.close(fd)
    np.save(tmp, mz)
    src = tmp
  try:
    return rc.run(path, cfgs, full=True, slip=slip or ('logged' if 'cc_slip' in files else 'guard'), mdps_zero=src, ref=ref,
                  cmd='used' if 'cc_used' in files else 'apply')
  finally:
    if tmp:
      os.remove(tmp)


def _onsets(m):
  return int(np.sum(np.diff(np.r_[0, np.asarray(m, np.int8)]) == 1))


def _ledger(res, i, j, wheel, mask):
  """Frames of mask where configuration i sends more gain / more gain x |bus - wheel| than j (a passive side has 0)."""
  ai, aj = res['act'][i] > 0, res['act'][j] > 0
  gi, gj = np.where(ai, res['sg'][i], 0.0).astype(float), np.where(aj, res['sg'][j], 0.0).astype(float)
  fi = np.where(ai, gi * np.abs(res['sw'][i].astype(float) - wheel), 0.0)
  fj = np.where(aj, gj * np.abs(res['sw'][j].astype(float) - wheel), 0.0)
  dg, df = np.where(mask, gi - gj, 0.0), np.where(mask, fi - fj, 0.0)
  return dict(frames=int(mask.sum()), gain_gt=int((dg > 1e-6).sum()), force_gt=int((df > 1e-4).sum()),
              either_gt=int(((dg > 1e-6) | (df > 1e-4)).sum()),
              max_gain=float(dg.max()) if mask.any() else 0.0, max_force=float(df.max()) if mask.any() else 0.0)


def p154_stats(res, d, head='head', ref='p153'):
  """Phase 154 hold-freeze from a replay with the shipped controller and the Phase 153 kill: holds (runs of hcf_on) per
  lateral hour, onset |torque| and speed, |torque| at the release (bins), frames from the release until the cap stops
  lowering the gain (GF_HOLD_FREEZE), and the strict-frame ledger of the shipped controller against Phase 153 with the
  op-active strict frames (both sending) as the denominator."""
  names = [str(x) for x in res['names']]
  H, R = names.index(head), names.index(ref)
  idx = res['idx']
  L = len(idx)
  tq = np.abs(np.asarray(d['tq_s'], float)[idx])
  v = np.asarray(d['v'], float)[idx]
  hrs = float(np.sum(np.asarray(d['lat'])[idx] > 0)) / 360000.0
  hon = res['hon'][H] > 0
  bound = (res['gf'][H].astype(np.int64) & GF_HOLD_FREEZE) > 0
  holds, rel_tq, cap = _runs(hon), [], []
  for s, e in holds:
    if e < L:
      rel_tq.append(tq[e])
      k = e
      while k < L and bound[k]:
        k += 1
      cap.append(k - e)
  strict = res['strict'] > 0
  both = (res['act'][H] > 0) & (res['act'][R] > 0)
  den = strict & both
  led = _ledger(res, H, R, res['wheel'].astype(float), den)
  if 'mdps_ang' in d:
    s2 = np.asarray(d['mdps_ang'], float)[idx]
    led['force_gt_s2'] = _ledger(res, H, R, s2, den & np.isfinite(s2))['force_gt']
  out = dict(hours=hrs, holds=len(holds), holds_per_hour=len(holds) / hrs if hrs else math.nan,
             onset_tq=float(np.median([tq[s] for s, _ in holds])) if holds else math.nan,
             onset_v=float(np.median([v[s] for s, _ in holds])) if holds else math.nan,
             hold_s=float(np.median([(e - s) / 100.0 for s, e in holds])) if holds else math.nan,
             release_bins=[int(sum(lo <= x < hi for x in rel_tq)) for lo, hi in RELEASE_BINS],
             cap_frames_median=float(np.median(cap)) if cap else math.nan, cap_frames_p90=float(np.percentile(cap, 90)) if cap else math.nan,
             cap_frames_max=int(max(cap)) if cap else 0, strict_op=int(den.sum()), ledger=led,
             gain_gt_share=led['gain_gt'] / max(1, int(den.sum())), force_gt_share=led['force_gt'] / max(1, int(den.sum())))
  if 'sp_guard' in d:   # v19: the logged flag of the controller's step two rows earlier
    lg = (np.asarray(d['sp_guard'], np.int64) & GF_HOLD_FREEZE) > 0
    k = np.arange(2, L)
    ok = idx[k] - idx[k - 2] == 2
    out['logged_flag_agree'] = float(np.mean(lg[idx[k[ok]]] == bound[k[ok] - 2])) if ok.any() else math.nan
  return out


def print_p154(name, s):
  led = s['ledger']
  print(f"{name}: lateral {s['hours'] * 60:.1f} min, holds {s['holds']} ({s['holds_per_hour']:.0f} per hour), onset |torque| median "
        f"{s['onset_tq']:.0f} Nm at {s['onset_v']:.0f} km/h, hold median {s['hold_s']:.2f} s")
  print('  |torque| at the release  <80: %d  80-100: %d  100-120: %d  >=120: %d' % tuple(s['release_bins'])
        + f"; frames from the release until the cap stops lowering the gain: median {s['cap_frames_median']:.0f}, p90 "
        f"{s['cap_frames_p90']:.0f}, max {s['cap_frames_max']}")
  print(f"  strict frames, both sending (op-active): {s['strict_op']}; shipped gain > Phase 153: {led['gain_gt']} "
        f"({100 * s['gain_gt_share']:.1f} %, max +{led['max_gain']:.2f}); gain x |bus - SAS| > Phase 153: {led['force_gt']} "
        f"({100 * s['force_gt_share']:.1f} %, max +{led['max_force']:.2f})" + (f"; against STEERING_ANGLE_2 {led['force_gt_s2']}" if 'force_gt_s2' in led else ''))
  if 'logged_flag_agree' in s:
    print(f"  logged hold flag (v19 sp_guard) = replay flag two rows earlier on {100 * s['logged_flag_agree']:.2f} % of rows")


def p158_stats(res, d, head='head', nodb='db0', off='off'):
  """Phase 158 hand-test debounce from a replay with the shipped controller, the debounce off and the shift off: shift
  take-offs (onsets of the shift stepping toward the wheel) and gain dips (gain below the shift-off gain by more than
  0.05), as events and per hour; the hands-off full-shift share; strict ledgers of the shipped controller against the
  shift off and against the no-debounce controller, the force on SAS and on STEERING_ANGLE_2; the light-hand (60-119 Nm,
  not strict) frames where the shipped force is above the shift off."""
  names = [str(x) for x in res['names']]
  H, D0, OFF = names.index(head), names.index(nodb), names.index(off)
  idx = res['idx']
  sg, mk = res['sg'].astype(float), res['mk'].astype(int)
  both = (res['act'][H] > 0) & (res['act'][D0] > 0) & (res['act'][OFF] > 0)
  hrs = both.sum() / 360000.0
  pressed = np.asarray(d['pressed'], bool)[idx]
  hod = np.asarray(d['hod'], int)[idx] if 'hod' in d else np.zeros(len(idx), int)
  tq = np.abs(np.asarray(d['tq_s'], float)[idx])
  strict = res['strict'] > 0
  c = res['mz_c'].astype(float) if 'mz_c' in res else np.zeros(len(idx))
  tgt = np.floor(np.abs(c) * 10 + 1e-6)
  need = both & ~pressed & (hod == 0) & (tgt >= 1)
  out = dict(hours=hrs, need_min=need.sum() / 6000.0)
  for nm, i in (('head', H), ('db0', D0)):
    dip = both & (sg[i] < sg[OFF] - 0.05)
    tko = both & np.r_[False, np.abs(mk[i][1:]) < np.abs(mk[i][:-1])]
    out[nm] = dict(dips=_onsets(dip), takeoffs=_onsets(tko), full_shift=float(np.mean(np.abs(mk[i][need]) >= tgt[need])) if need.any() else math.nan)
    out[nm].update(dips_per_hour=out[nm]['dips'] / hrs if hrs else math.nan, takeoffs_per_hour=out[nm]['takeoffs'] / hrs if hrs else math.nan)
  wheels = dict(SAS=res['wheel'].astype(float))
  if 'mdps_ang' in d:
    wheels['S2'] = np.nan_to_num(np.asarray(d['mdps_ang'], float)[idx])
  light = both & ~strict & (tq >= 60) & (tq < 120)
  for ref_nm, j in (('off', OFF), ('db0', D0)):
    for wn, wh in wheels.items():
      out[f'strict_vs_{ref_nm}_{wn}'] = _ledger(res, H, j, wh, strict & both)
  for wn, wh in wheels.items():
    lg = _ledger(res, H, OFF, wh, light)
    out[f'light_{wn}'] = dict(frames=lg['frames'], force_gt=lg['force_gt'], share=lg['force_gt'] / max(1, lg['frames']))
  return out


def print_p158(name, s):
  h, z = s['head'], s['db0']
  print(f"{name}: all three sending {s['hours'] * 60:.1f} min; no debounce -> shipped: shift take-offs {z['takeoffs']} -> "
        f"{h['takeoffs']} ({z['takeoffs_per_hour']:.0f} -> {h['takeoffs_per_hour']:.0f} per hour), gain dips {z['dips']} -> "
        f"{h['dips']} ({z['dips_per_hour']:.0f} -> {h['dips_per_hour']:.0f} per hour), hands-off full shift "
        f"{100 * z['full_shift']:.0f} -> {100 * h['full_shift']:.0f} % (of {s['need_min']:.1f} min)")
  for ref_nm in ('off', 'db0'):
    for wn in ('SAS', 'S2'):
      k = f'strict_vs_{ref_nm}_{wn}'
      if k in s:
        g = s[k]
        print(f"  strict frames {g['frames']}: shipped above {ref_nm} ({wn}): gain {g['gain_gt']} (max +{g['max_gain']:.2f}), "
              f"force {g['force_gt']} (max +{g['max_force']:.2f}), either {g['either_gt']}")
  for wn in ('SAS', 'S2'):
    if f'light_{wn}' in s:
      g = s[f'light_{wn}']
      print(f"  light hand (60-119 Nm, not strict) {g['frames']} frames: shipped force above shift off ({wn}) on {g['force_gt']} "
            f"({100 * g['share']:.1f} %)")


# ------------------------------------------------------------------ lane: margins, curve episodes, GPS cells, grabs
HALF_W = 0.94                               # half the car's width (m): margin = line distance - HALF_W
CELL_M = 50.0


def _sm(x, n):
  return np.convolve(np.nan_to_num(np.asarray(x, float)), np.ones(n) / n, 'same')


def _dil(m, n):
  return np.convolve(np.asarray(m, float), np.ones(2 * n + 1), 'same') > 0.5


def _prior(m, n):
  c = np.r_[0, np.cumsum(np.asarray(m, int))]
  i = np.arange(len(m))
  return (c[i + 1] - c[np.maximum(i + 1 - n, 0)]) > 0


def _merge_runs(m, gap, mn):
  out = []
  for s, e in _runs(m):
    if out and s - out[-1][1] <= gap:
      out[-1][1] = e
    else:
      out.append([s, e])
  return [(s, e) for s, e in out if e - s >= mn]


def gps_cells(d, cell=CELL_M):
  """A 50 m GPS cell id per row (-1 without a position): the same curve on two drives falls in the same cells."""
  lat, lon = np.asarray(d['gps_lat'], float), np.asarray(d['gps_lon'], float)
  ok = np.isfinite(lat) & np.isfinite(lon) & (lat != 0.0)
  la, lo = np.where(ok, lat, 0.0), np.where(ok, lon, 0.0)
  y = np.floor(np.radians(la) * 6371000.0 / cell)
  # the east-west scale of the cell's own row, not of the drive (a per-drive median latitude put the same place in
  # cells hundreds of metres apart on two drives, so --common found almost no shared cells)
  c = np.cos((y + 0.5) * cell / 6371000.0)
  x = np.floor(np.radians(lo) * 6371000.0 * c / cell)
  return np.where(ok, (x.astype(np.int64) << 32) ^ (y.astype(np.int64) & 0xFFFFFFFF), -1)


def lane_frames(d):
  """Per row: hands-off op steering with both factory-camera lines (base), the corner phase (0 straight, 1 entry, 2 mid,
  3 exit, 4 other), the turn direction (+1 right, -1 left: in these archives k > 0 is a RIGHT turn - k_meas
  anti-correlates with SAS and with the GPS heading rate), inner / outer line margins (m) and the inward offset (m)."""
  n = len(d['T'])
  v = np.asarray(d['v'], float)
  op = np.asarray(d['lat'], bool) & (v > 5)
  for k, val in (('cb_lvl2', 2), ('mdps_active', 2)):
    if k in d:
      op &= np.asarray(d[k]).astype(int) == val
  if 'lfa_sym' in d:
    op &= np.asarray(d['lfa_sym']).astype(int) != 2
  tq = np.nan_to_num(np.asarray(d['tq_s'], float))
  hod = np.asarray(d['hod'], int) if 'hod' in d else np.zeros(n, int)
  handy = np.asarray(d['pressed'], bool) | (np.abs(tq) >= 120) | (hod > 0)
  busy = _dil(np.asarray(d['lb'], bool) | np.asarray(d['rb'], bool) | (np.asarray(d['lcs']) > 0), 300)
  ho = op & ~_prior(handy, 100) & (np.abs(tq) < 60) & ~busy & (np.abs(np.nan_to_num(np.asarray(d['a_ego'], float))) < 2.5)
  fl, fr = np.asarray(d['fcam_l'], float), np.asarray(d['fcam_r'], float)
  W = fr - fl
  fok = (np.asarray(d['fcam_ql']) >= 3) & (np.asarray(d['fcam_qr']) >= 3) & np.isfinite(fl) & np.isfinite(fr) & (W > 2.5) & (W < 4.2)
  k = _sm(d['k_meas'], 100)
  ph = np.where(np.abs(k) < 5e-4, 0, 4).astype(np.int8)
  cd = np.zeros(n, np.int8)
  runs = []
  for s, e in _merge_runs(np.abs(k) >= 1e-3, 50, 150):
    pk = np.abs(k[s:e]).max()
    hi = np.flatnonzero(np.abs(k[s:e]) >= 0.8 * pk) + s
    a, b = hi[0], hi[-1] + 1
    s0, e1 = max(0, s - 150), min(n, e + 150)
    ph[s0:a] = np.where(ph[s0:a] == 2, 2, 1)
    ph[a:b] = 2
    ph[b:e1] = np.where(ph[b:e1] == 2, 2, 3)
    cd[s0:e1] = int(np.sign(np.median(k[s:e])))
    runs.append((s0, e1))
  ml, mr = -fl - HALF_W, fr - HALF_W
  pos = (fl + fr) / 2                       # + = the car is LEFT of the lane centre
  inner, outer = np.where(cd > 0, mr, ml), np.where(cd > 0, ml, mr)
  return dict(base=ho & fok, op=op, ph=ph, cd=cd, inner=inner, outer=outer, inoff=-pos * cd, ml=ml, mr=mr, pos=pos, v=v, runs=runs)


def fresh_grabs(d):
  """Driver interventions at 30 km/h and above with no hand in the 2 s before (no strict frame, no HOD and no 60 Nm
  until 0.3 s before): every strict onset, and those of 0.2 s or more or with the press flag ('grabs'). Per grab: into
  or against the curve (|k| >= 1e-3; torque > 0 turns left, k > 0 is a right turn), the accel yield (SF bit 15) in the
  second before, and at full gain (>= 0.95) the gap |controller angle - SAS|."""
  v = np.asarray(d['v'], float)
  eng = np.asarray(d['lat'], bool) & (v >= 30)
  tq = np.nan_to_num(np.asarray(d['tq_s'], float))
  pr = np.asarray(d['pressed'], bool)
  hod = np.asarray(d['hod'], int) if 'hod' in d else np.zeros(len(v), int)
  strict = pr | (np.abs(tq) >= 120)
  busy = _dil(np.asarray(d['lb'], bool) | np.asarray(d['rb'], bool) | (np.asarray(d['lcs']) > 0), 300)
  k = _sm(d['k_meas'], 50)
  sf = np.asarray(d['sf_cc'], np.int64) if 'sf_cc' in d else np.zeros(len(v), np.int64)
  own = np.asarray(d['wire'], float) - (np.nan_to_num(np.asarray(d['mz_bus'], float)) if 'mz_bus' in d else 0.0)
  ev = []
  for s, e in _merge_runs(strict, 10, 1):
    if not eng[s] or busy[s] or s < 200:
      continue
    if strict[s - 200:s].any() or (hod[s - 200:s - 30] > 0).any() or (np.abs(tq[s - 200:s - 30]) >= 60).any():
      continue
    sg = np.sign(np.mean(tq[s:e]))
    kind = 'straight' if abs(k[s]) < 1e-3 else ('into' if sg == -np.sign(k[s]) else 'against')
    g0 = float(d['gain'][s - 20])
    ev.append(dict(t=float(d['T'][s]), v=float(v[s]), k=float(k[s]), dur=(e - s) / 100.0, tq_max=float(np.abs(tq[s:e]).max()),
                   grab=bool(e - s >= 20 or pr[s:e].any()), kind=kind, yield_=bool(((sf[s - 100:s + 1] >> 15) & 1).any()),
                   gain=g0, gap=float(abs(own[s] - d['ang'][s])) if g0 >= 0.95 else math.nan))
  return ev, float(eng.sum()) / 360000.0


def lane_stats(d, keep_cells=None):
  """The lane check of one drive (see the module doc). keep_cells: only rows in these GPS cells."""
  F = lane_frames(d)
  base, ph, cd, v = F['base'], F['ph'], F['cd'], F['v']
  if keep_cells is not None:
    base = base & np.isin(gps_cells(d), list(keep_cells))
  tab = {}
  for lo, hi in ((30, 60), (60, 999)):
    for p, pn in ((1, 'entry'), (2, 'mid'), (3, 'exit')):
      for sgn, sn in ((1, 'R'), (-1, 'L')):
        q = base & (ph == p) & (cd == sgn) & (v >= lo) & (v < hi)
        tab[f'{sn}_{pn}_{lo}'] = [int(q.sum()), int((q & (F['inner'] < .30)).sum()), int((q & (F['inner'] < 0)).sum()),
                                  int((q & (F['outer'] < .30)).sum()), float(np.sum(F['inoff'][q]))]
    q = base & (ph == 0) & (v >= lo) & (v < hi)
    tab[f'S_straight_{lo}'] = [int(q.sum()), int((q & (np.minimum(F['ml'], F['mr']) < .30)).sum()), 0, 0, float(np.sum(F['pos'][q]))]
  eps = []
  for s0, e1 in F['runs']:
    q = base[s0:e1] & (v[s0:e1] >= 30)
    if q.sum() < 50:
      continue
    j = s0 + int(np.argmin(np.where(q, F['inner'][s0:e1], np.inf)))
    if F['inner'][j] < 0.30:
      eps.append(dict(t=float(d['T'][j]), v=float(v[j]), dir='R' if cd[j] > 0 else 'L', phase=('', 'entry', 'mid', 'exit', '')[int(ph[j])],
                      inner=float(F['inner'][j]), outer=float(F['outer'][j])))
  ev, hrs = fresh_grabs(d)
  return dict(tab=tab, episodes=eps, grabs=ev, eng_hours=hrs, cells=gps_cells(d)[base & (ph >= 1) & (ph <= 3)])


def print_lane(name, s):
  print(f"{name}: hands-off op steering, factory-camera margins (m to the line from the car's side; inner = the curve's inside)")
  print('  key             s    inner<0.30  inner<0   outer<0.30  inward offset cm')
  for k, (nq, ni, n0, no, off) in s['tab'].items():
    if nq < 300:
      print(f"  {k:13s} {nq / 100:5.0f}  (few)")
      continue
    if k.startswith('S_'):
      print(f"  {k:13s} {nq / 100:5.0f}  either<0.30 {100 * ni / nq:5.1f} %                         position {100 * off / nq:+5.1f} (+ = left)")
    else:
      print(f"  {k:13s} {nq / 100:5.0f}  {100 * ni / nq:8.1f} % {100 * n0 / nq:7.1f} % {100 * no / nq:9.1f} %   {100 * off / nq:+6.1f}")
  print(f"  curve episodes with the inner margin under 0.30 m: {len(s['episodes'])}")
  for e in sorted(s['episodes'], key=lambda x: x['inner'])[:10]:
    print(f"    T {e['t']:7.1f} (seg {int(e['t'] // 60)} +{e['t'] % 60:4.1f} s) {e['v']:3.0f} km/h {e['dir']} {e['phase']:5s} inner {e['inner']:+.2f} m, outer {e['outer']:+.2f} m")
  g = s['grabs']
  gr = [x for x in g if x['grab']]
  h = s['eng_hours']
  print(f"  fresh interventions at 30 km/h and above ({h * 60:.1f} min): strict onsets {len(g)} ({len(g) / h if h else math.nan:.0f} per hour), "
        f"grabs (0.2 s or more, or pressed) {len(gr)} ({len(gr) / h if h else math.nan:.0f} per hour); "
        f"onsets into / against the curve / on a straight {sum(x['kind'] == 'into' for x in g)} / {sum(x['kind'] == 'against' for x in g)} / "
        f"{sum(x['kind'] == 'straight' for x in g)}, with the accel yield in the second before {sum(x['yield_'] for x in g)}")
  for x in gr:
    print(f"    grab T {x['t']:7.1f} {x['v']:3.0f} km/h k {x['k'] * 1e3:+.2f}e-3 {x['kind']:8s} {x['dur']:.2f} s max {x['tq_max']:.0f} Nm, gain "
          f"{x['gain']:.2f}" + (f", |controller angle - SAS| {x['gap']:.2f} deg" if math.isfinite(x['gap']) else '') + (', accel yield' if x['yield_'] else ''))


def _load(path):
  with np.load(path, allow_pickle=True) as z:
    return {k: z[k] for k in z.files}


def main(argv=None):
  ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
  sub = ap.add_subparsers(dest='cmd', required=True)
  s1 = sub.add_parser('p156', help='Phase 156 table per drive beside the 27 earlier drives, then the same at 40 km/h')
  s1.add_argument('archives', nargs='+')
  s1.add_argument('--no-servo', action='store_true', help='skip the wire -> MDPS-angle windows')
  s2 = sub.add_parser('p160', help='Phase 160 request RMS and paired replay, windows pooled over the drives')
  s2.add_argument('archives', nargs='+')
  s2.add_argument('--start', type=float, default=0.0, help='window start (s from the first row)')
  s2.add_argument('--seconds', type=float, default=None)
  s2.add_argument('--no-replay', action='store_true')
  s2.add_argument('--tau', type=float, default=LAT_SMOOTH_S, help='smoothing time constant of the drive\'s build (s)')
  s2.add_argument('--win-s', type=float, default=WIN_S, help='window length (s); 20.48 gives the 0.1 / 0.3 Hz lags of Phase 168')
  for nm, hl in (('p154', 'Phase 154 hold-freeze: holds, release, cap, strict ledger against the Phase 153 kill'),
                 ('p158', 'Phase 158 debounce: take-offs, dips, full shift, strict ledgers, light-hand excess')):
    sp = sub.add_parser(nm, help=hl)
    sp.add_argument('archives', nargs='+')
    sp.add_argument('--replay', nargs='*', default=None, help='replay_cc --full outputs to use instead of replaying (one per archive)')
    sp.add_argument('--slip', default=None, choices=('guard', 'logged', 'none'))
  s5 = sub.add_parser('lane', help='inner / outer margins, curve episodes, fresh grabs; --common: only GPS cells all drives share')
  s5.add_argument('archives', nargs='+')
  s5.add_argument('--common', action='store_true')
  a = ap.parse_args(argv)
  name = lambda p: os.path.basename(p)[:14]  # noqa: E731
  if a.cmd == 'p156':
    out = {}
    for v_min, stored in ((60.0, True), (40.0, False)):
      rows = []
      for p in a.archives:
        r = p156_row(_load(p), servo=not a.no_servo and v_min == 60.0, v_min=v_min)
        if r is not None:
          rows.append((name(p), r))
      if rows:
        print_p156(rows, stored=stored)
      else:
        print(f'no drive has 30 s of straight hands-off dry driving at {v_min:.0f} km/h and above')
      print()
      out[v_min] = rows
    return out
  if a.cmd == 'p160':
    W, outs = [], []
    for p in a.archives:
      o, w = p160_drive(_load(p), a.start, a.seconds, replay=not a.no_replay, tau=a.tau, win_s=a.win_s, tag=name(p))
      outs.append(o)
      W += w
    if a.no_replay:
      return outs
    T = p160_table(W, a.win_s)
    print_p160(T, a.win_s)
    return T
  if a.cmd in ('p154', 'p158'):
    if a.replay is not None and len(a.replay) != len(a.archives):
      ap.error('--replay needs one output per archive')
    res_all = {}
    for i, p in enumerate(a.archives):
      d = _load(p)
      if a.replay is not None:
        res = _load(a.replay[i])
      elif a.cmd == 'p154':
        res = run_replay(p, ('head', P153_KILL), ref='p153', slip=a.slip)
      else:
        res = run_replay(p, P158_CFGS, slip=a.slip)
      if a.cmd == 'p154':
        s = p154_stats(res, d)
        print_p154(name(p), s)
      else:
        s = p158_stats(res, d)
        print_p158(name(p), s)
      res_all[name(p)] = s
    return res_all
  ds = {name(p): _load(p) for p in a.archives}
  keep = None
  if a.common:
    sets = [set(lane_stats(d)['cells'].tolist()) - {-1} for d in ds.values()]
    keep = set.intersection(*sets) if sets else set()
    print(f'GPS cells of {CELL_M:.0f} m with corner frames on every drive: {len(keep)}')
  out = {}
  for nm, d in ds.items():
    out[nm] = lane_stats(d, keep)
    print_lane(nm, out[nm])
  return out


if __name__ == '__main__':
  main(sys.argv[1:])
