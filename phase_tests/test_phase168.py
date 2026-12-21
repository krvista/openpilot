"""i6n Phase 168: measurement tooling (no car output change). The pure parts of the first-drive checks and of the timing
chain: the exact inversion of modeld's 50 ms smoothing, the model frame-gap tripwire, the chain statistics on a synthetic
event table and the Phase 156 table arithmetic. Synthetic inputs only, no route files."""
import importlib.util
import math
import os
import sys

import numpy as np
import pytest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
BENCH = os.path.join(ROOT, 'tools', 'i6nv3_bench')


def _load(name):
  spec = importlib.util.spec_from_file_location('p168_' + name, os.path.join(BENCH, name + '.py'))
  mod = importlib.util.module_from_spec(spec)
  spec.loader.exec_module(mod)
  return mod


def _events():
  sys.path.insert(0, BENCH)
  try:
    import steering_events
  finally:
    sys.path.remove(BENCH)
  return steering_events


def test_ema_alpha_is_the_model_filter():
  # the filter form is smooth_value (drive_helpers); the time constant is the tool's --tau (default 0.050 s, Phase 160)
  from openpilot.selfdrive.controls.lib.drive_helpers import smooth_value
  f = _load('first_drive_checks')
  assert f.LAT_SMOOTH_S == 0.050
  assert math.isclose(f.EMA_ALPHA, 1.0 - math.exp(-1.0), rel_tol=0, abs_tol=1e-15)
  # one step of the tool's forward filter is modeld's smooth_value at 20 Hz, for the default and for another constant
  assert f.ema_forward([1.0, 3.0])[1] == smooth_value(3.0, 1.0, 0.050)
  assert f.ema_forward([1.0, 3.0], f.ema_alpha(0.080))[1] == smooth_value(3.0, 1.0, 0.080)
  assert f.ema_alpha(0.0) == 1.0 and f.ema_forward([1.0, 3.0], f.ema_alpha(0.0))[1] == smooth_value(3.0, 1.0, 0.0) == 3.0
  assert f.MIN_LAT_SPEED_KPH == 0.3 * 3.6


def test_ema_inversion_round_trip():
  f = _load('first_drive_checks')
  rng = np.random.default_rng(168)
  x = np.cumsum(rng.normal(0.0, 2e-5, 20000)) + rng.normal(0.0, 1e-5, 20000)     # curvature-like, 1/m
  y = f.ema_forward(x)
  assert np.abs(y - x).max() > 1e-6                    # the filter does something
  back = f.ema_invert(y)
  assert np.abs(back - x).max() < 1e-15                # float precision (signal scale 1e-3)
  # held frames (speed at or below modeld's minimum): the output repeats and the inverse returns it
  held = np.zeros(len(x), bool)
  held[5000:5100] = True
  yh = f.ema_forward(x, held=held)
  assert np.all(yh[5000:5100] == yh[4999])
  bh = f.ema_invert(yh, held=held)
  assert np.abs(bh[~held] - x[~held]).max() < 1e-15
  assert np.all(bh[held] == yh[held])
  # not a no-op on a signal that was never smoothed: the inverse amplifies it (so the check needs a Phase 160 drive)
  assert np.std(np.diff(f.ema_invert(x))) > 1.3 * np.std(np.diff(x))
  # another time constant round-trips with its own weight and not with the default one
  a80 = f.ema_alpha(0.080)
  y80 = f.ema_forward(x, a80)
  assert np.abs(f.ema_invert(y80, a80) - x).max() < 1e-15
  assert np.abs(f.ema_invert(y80) - x).max() > 1e-6


def test_recover_request_uses_the_given_filter():
  # a synthetic drive: the request is -G(v) x the smoothed 20 Hz curvature; the recovered request must be -G(v) x the
  # curvature before the smoothing, with the filter weight of the build that made the drive
  pytest.importorskip('scipy.signal')
  f = _load('first_drive_checks')
  rng = np.random.default_rng(160)
  nm = 6000
  x20 = np.cumsum(rng.normal(0.0, 2e-5, nm))
  x20 -= np.linspace(x20[0], x20[-1], nm)
  x20 += rng.normal(0.0, 1e-5, nm)
  idx = np.repeat(np.arange(nm), 5)
  v = np.where(np.arange(nm * 5) < nm * 5 // 2, 95.0, 115.0)   # the centres of two speed bins of the gain fit
  G = 1500.0 + 3.0 * (v / 3.6) ** 2                    # deg per 1/m
  for tau in (0.050, 0.080):
    al = f.ema_alpha(tau)
    y20 = f.ema_forward(x20, al)
    d = dict(v=v, lat=np.ones(len(v), bool), pressed=np.zeros(len(v), bool), model_frame=idx, k_model=y20[idx],
             k_ctrl=y20[idx], apply=-G * y20[idx])
    rec, fit = f.recover_request(d, al)
    change = np.abs(d['apply'] - (-G * x20[idx])).max()  # what the smoothing did to the request
    assert change > 0.05
    assert np.abs(rec - (-G * x20[idx])).max() < 0.01 * change
    assert abs(np.polyval(fit, (100 / 3.6) ** 2) / (1500.0 + 3.0 * (100 / 3.6) ** 2) - 1.0) < 1e-3   # the fitted request gain
    other = f.recover_request(d, f.ema_alpha(0.130 - tau))[0]
    assert np.abs(other - (-G * x20[idx])).max() > 0.2 * change
  # the check itself (without the replay) passes its --tau on: the 1-5 Hz request RMS before the smoothing
  z = np.zeros(len(v))
  d.update(tq_s=z, lb=z > 0, rb=z > 0, lcs=z.astype(int))
  true = float(np.sqrt(np.mean(f._bandpass(1.0, 5.0)(-G * x20[idx]) ** 2)))
  out = f.p160(d, replay=False, tau=0.080)
  assert out['rows'] == len(v) and abs(out['rms_recovered'] / true - 1.0) < 0.02 and out['rms_change_pct'] < -10.0
  assert abs(f.p160(d, replay=False)['rms_recovered'] / true - 1.0) > 0.05
  d['lat'] = np.zeros(len(v), bool)
  with pytest.raises(ValueError):
    f.recover_request(d)                               # no steering: no request gain


def _p156_drive(b, shift_on, n=6000, logs_shift=True):
  """A straight at 100 km/h, hands off, closed loop: the MDPS angle sits on the bus angle and SAS = MDPS angle - b.
  Shift off: the controller's own angle has to be +b for a straight wheel. Shift on: its own angle is about 0 and the
  bus carries own + b."""
  rng = np.random.default_rng(156)
  own = (0.0 if shift_on else b) + 0.02 * rng.standard_normal(n)
  bus = np.round((own + (b if shift_on else 0.0)) * 10) / 10
  d = dict(v=np.full(n, 100.0), lat=np.ones(n, bool), pressed=np.zeros(n, bool), tq_s=np.zeros(n), lb=np.zeros(n, bool),
           rb=np.zeros(n, bool), lcs=np.zeros(n, int), k_meas=np.zeros(n), gain=np.full(n, 0.9 if shift_on else 1.0),
           wire=bus, mdps_ang=bus, ang=bus - b)
  if logs_shift:
    d.update(mz_bus=np.full(n, b if shift_on else 0.0), mz_comp=np.full(n, b if shift_on else 0.0), mz_fast=np.full(n, b))
  return d


def test_p160_replay_runs_the_real_controller():
  # the paired replay of the Phase 160 check (replay_wire): the e184 Car harness and the real CarController on synthetic rows
  f = _load('first_drive_checks')
  n = 1500
  t = np.arange(n) * 0.01
  rng = np.random.default_rng(7)
  req = 3.0 * np.sin(2 * np.pi * 0.05 * t) + 0.4 * np.sin(2 * np.pi * 0.3 * t) + 0.05 * rng.standard_normal(n)
  wheel = np.concatenate([[0.0] * 8, req[:-8]]) + 0.1
  z = np.zeros(n)
  d = dict(v=np.full(n, 90.0), tq_s=20.0 * rng.standard_normal(n), ang=wheel, lat=np.r_[np.zeros(100, bool), np.ones(n - 100, bool)],
           pressed=z > 0, lb=z > 0, rb=z > 0, a_ego=z, gas=z > 0, lane_min=np.ones(n), bsl=z > 0, bsr=z > 0,
           rate=np.gradient(wheel) * 100.0, lcs=z.astype(int), cruise=np.ones(n, bool), mdps_ang=wheel + 0.3)
  wire, act = f.replay_wire(d, req, 0, n)
  assert len(wire) == n and len(act) == n and np.isfinite(wire).all()
  assert not act[:100].any() and act[200:].mean() > 0.9           # passive while lateral is off, sending afterwards
  on = np.asarray(act, bool) & (t > 3.0)
  assert np.abs(wire[on] - req[on]).mean() < 0.5                  # the sent angle follows the request it was given
  wire2, act2 = f.replay_wire(d, req + 1.0, 0, n)                 # ... and a different request gives a different wire
  both = on & np.asarray(act2, bool)
  assert both.sum() > 500 and abs(float(np.mean(wire2[both] - wire[both])) - 1.0) < 0.3
  wire3, act3 = f.replay_wire(d, req, 0, n)                       # repeatable: a fresh controller per call
  assert np.array_equal(wire3, wire) and np.array_equal(act3, act)


def test_p156_error_share_is_on_the_controllers_own_angle():
  # with the shift on, bus - SAS stays near b although the boost input (own angle - SAS) is about 0: the share must be
  # taken on the sent angle less the logged bus shift, or a working shift reads as 'still above error_start'
  f = _load('first_drive_checks')
  for b in (0.6, -0.5):
    on = f.p156_row(_p156_drive(b, True), servo=False)
    assert on['err_sas'] < 0.02 and abs(on['b'] - b) < 1e-9 and abs(on['shift'] - b) < 1e-9 and on['boosted'] == 0.0
    assert on['err_mdps'] == 0.0                       # the MDPS follows the bus angle
    off = f.p156_row(_p156_drive(b, False), servo=False)
    assert off['err_sas'] > 0.98 and off['shift'] == 0.0 and off['boosted'] == 1.0
    old = f.p156_row(_p156_drive(b, False, logs_shift=False), servo=False)    # archive of an older extractor
    assert old['err_sas'] > 0.98 and math.isnan(old['shift']) and math.isnan(old['learned'])
  assert f.p156_row(_p156_drive(0.6, True, n=2000), servo=False) is None       # under 30 s: no row


def test_p156_bins_reproduce_the_stored_table():
  f = _load('first_drive_checks')
  assert len(f.P156_STORED) == 27
  bins = f.p156_bins(f.P156_STORED)
  assert [b[1] for b in bins] == [16, 7, 4]
  for b, minutes, gmb, err in zip(bins, (77.6, 87.7, 13.7), (0.028, 0.060, 0.131), (0.36, 0.49, 0.91)):
    assert abs(b[2] - minutes) < 0.15                  # minutes are stored to 0.1 per drive
    assert abs(b[3] - gmb) < 0.002                     # time-weighted gain minus base ceiling
    assert abs(b[5] - err) < 0.006                     # share |wire - SAS| above error_start
  # the tool's ceiling and error_start are the controller's
  src = open(os.path.join(ROOT, 'opendbc_repo', 'opendbc', 'car', 'hyundai', 'carcontroller.py')).read()
  import ast
  import re
  for name, table in (('base_ceiling', f.BASE_CEILING_V), ('error_start', f.ERROR_START_V)):
    bp, val = re.search(name + r' = _interp\(v_ego_kph, (\[[^\]]*\]), (\[[^\]]*\])\)', src).groups()
    assert ast.literal_eval(bp) == f.SPEED_BP and ast.literal_eval(val) == table


def _model(n=400, t0=1_000_000_000):
  return t0 + 50_000_000 * np.arange(n), 100 + np.arange(n)


def test_model_gap_tripwire():
  ev = _events()
  t, frame = _model()
  ref = 1_000_000_000 + 10_000_000 * np.arange(2000)
  on = np.ones(len(ref), bool)
  assert len(ev.model_frame_gaps(t, frame, ref, on)) == 0
  # one lost frame pair while steering: 150 ms between publishes, frame id + 3
  t2, f2 = np.delete(t, [200, 201]), np.delete(frame, [200, 201])
  gaps = ev.model_frame_gaps(t2, f2, ref, on)
  assert list(gaps) == [200] and f2[200] - f2[199] == 3
  # one lost frame: exactly 100 ms between publishes, so only the frame id shows it
  t1, f1 = np.delete(t, 200), np.delete(frame, 200)
  assert t1[200] - t1[199] == ev.MODEL_GAP_NS and list(ev.model_frame_gaps(t1, f1, ref, on)) == [200]
  # the same gap with lateral control off (the 15-18 frame jump at model start) is not a flag
  assert len(ev.model_frame_gaps(t2, f2, ref, ~on)) == 0
  # lateral active only inside the gap still counts
  part = (ref > t2[199]) & (ref < t2[200])
  assert list(ev.model_frame_gaps(t2, f2, ref, part)) == [200]
  # a missing log piece (60 s hole in every stream, 1200 frame ids) is not a model gap
  t3, f3, ref3 = t.copy(), frame.copy(), ref.copy()
  t3[200:] += 60_000_000_000
  f3[200:] += 1200
  ref3[ref3 >= t[200]] += 60_000_000_000
  assert len(ev.model_frame_gaps(t3, f3, ref3, on)) == 0
  # a late publish without a lost frame id: above 100 ms is a flag, a 60 ms interval is not
  t4 = t.copy()
  t4[200] += 55_000_000
  assert len(ev.model_frame_gaps(t4, frame, ref, on)) == 1
  t4 = t.copy()
  t4[200] += 10_000_000
  assert len(ev.model_frame_gaps(t4, frame, ref, on)) == 0


def test_tripwire_on_archives():
  ev = _events()
  # route archive rows (100 Hz): model start jump with lateral off, then clean, then one lost pair while steering
  T = 5.0 + 0.01 * np.arange(6000)
  mf = np.repeat(np.arange(1200), 5)
  mf[mf >= 3] += 16                                    # model start
  lat = T > 10.0
  clean = dict(T=T, model_frame=mf, lat=lat, cal_yaw=np.full(len(T), math.radians(1.7)))
  r = ev.tripwire(clean)
  assert r['gaps'] == 0 and not r['flag'] and abs(r['cal_yaw_deg'] - 1.7) < 1e-9 and r['frames'] == 1199
  bad = dict(clean, model_frame=mf.copy())
  bad['model_frame'][4000:4010] = bad['model_frame'][3999]     # two frames never arrive
  r = ev.tripwire(bad)
  assert r['gaps'] == 1 and r['flag'] and r['gap_t'] == [45.1]
  # event archive: frame-interval jitter above 0.1 ms is a flag of its own
  t, frame = _model()
  model = np.zeros(len(t), ev._SCHEMA['model'])
  model['t_ns'], model['frame'], model['eof_ns'] = t, frame, t - 49_000_000
  tx = np.zeros(2000, ev._SCHEMA['tx'])
  tx['t_ns'], tx['active'] = 1_000_000_000 + 10_000_000 * np.arange(2000), 2
  r = ev.tripwire(dict(model=model, tx=tx))
  assert not r['flag'] and r['frame_sd_ms'] == 0.0
  model['eof_ns'][::2] += 300_000
  r = ev.tripwire(dict(model=model, tx=tx))
  assert r['flag'] and r['gaps'] == 0 and r['frame_sd_ms'] > ev.FRAME_SD_LIMIT_MS
  # an archive without model frames (an older extractor) cannot be checked: an error, not 'clean'
  with pytest.raises(ValueError):
    ev.tripwire(dict(T=T, lat=lat))
  with pytest.raises(ValueError):
    ev.tripwire(dict(model=model))


def test_tripwire_exit_status(tmp_path, monkeypatch, capsys):
  ev = _events()
  T = 5.0 + 0.01 * np.arange(3000)
  mf = np.repeat(np.arange(600), 5)
  clean = dict(T=T, model_frame=mf, lat=np.ones(len(T), bool))
  bad = dict(clean, model_frame=mf.copy())
  bad['model_frame'][2000:2010] = bad['model_frame'][1999]
  for name, d in (('clean', clean), ('bad', bad), ('old', dict(T=T, lat=clean['lat']))):
    np.savez(tmp_path / (name + '.npz'), **d)

  def run(*names):
    monkeypatch.setattr(sys, 'argv', ['steering_events.py', '--tripwire'] + [str(tmp_path / (n + '.npz')) for n in names])
    with pytest.raises(SystemExit) as e:
      ev.main()
    return e.value.code, capsys.readouterr().out
  assert run('clean')[0] == 0
  code, out = run('old', 'clean')                      # the unreadable one is named and the rest is still checked
  assert code == 2 and 'old.npz: NOT CHECKED' in out and 'clean.npz: model frames 599' in out and '0 flagged, 1 not checked' in out
  code, out = run('old', 'bad', 'clean')               # a flag wins over 'not checked'
  assert code == 1 and 'FLAG' in out and '1 flagged, 1 not checked' in out


def _chain_piece(n_model=400, relay_ms=28.0, slew=None, lost=(), active=2.0):
  """A synthetic segment: 20 Hz model (publish 49 ms after EOF), 100 Hz controlsd / card on one clock, the controller
  relaying every 0x110 after relay_ms."""
  ms = 1_000_000
  eof = 10_000 * ms + 50 * ms * np.arange(n_model)
  keep = np.ones(n_model, bool)
  keep[list(lost)] = False
  eof = eof[keep]
  t_model = eof + 49 * ms
  n = (n_model * 5) - 20
  t_can = 10_060 * ms + 10 * ms * np.arange(n)
  t_cs = t_can + 3 * ms
  t_tx = t_can + 5 * ms
  t_ctl = t_can + 7 * ms
  t_cc = t_ctl + 200_000
  plan = t_model[np.clip(np.searchsorted(t_model, t_ctl) - 1, 0, None)]
  k = np.arange(n)
  gain = np.round(np.clip(0.6 + 0.3 * np.sin(k / 37.0), 0, 1) * 250) / 250
  if slew is not None:
    gain[1000:] = 0.0                                  # op drops the gain in one frame
  tx = np.c_[np.round(np.cumsum(np.where(k % 5 == 0, 0.1, 0.0)) % 40.0, 1), gain, np.full(n, active)]
  cb = tx[:, :2].copy()
  if slew is not None:
    for i in range(1, n):                              # the controller's own limit on the relayed gain
      cb[i, 1] = cb[i - 1, 1] + np.clip(cb[i, 1] - cb[i - 1, 1], -slew, slew)
    cb[:, 1] = np.round(cb[:, 1] * 250) / 250
  return dict(t_model=t_model, eof=eof, model_k=np.zeros(len(eof)), t_ctl=t_ctl, plan=plan, t_can=t_can, t_cs=t_cs,
              cs=np.c_[np.full(n, 25.0), np.zeros(n), np.zeros(n)], t_cc=t_cc, cc=np.zeros((n, 2)), t_tx=t_tx, tx=tx,
              t_cb=t_tx + int(relay_ms * ms), cb=cb)


def test_chain_statistics():
  sl = _load('steer_latency')
  c = sl.chain([_chain_piece(), _chain_piece()])
  assert c['pieces'] == 2
  assert c['eof_to_model_ms']['mean'] == 49.0 and c['eof_to_model_ms']['p99'] == 49.0
  assert c['can_to_sendcan_ms']['p50'] == 5.0 and c['can_to_sendcan_ms']['p90'] == 5.0
  # controlsState at +7 ms reads the newest plan: its EOF is 49 + (8 .. 48) ms old, mean 77 ms
  assert c['plan_age_controls_ms']['mean'] == 77.0
  # the sendcan of the next card frame carries it: one 10 ms frame later, 2 ms earlier in the frame
  assert abs(c['plan_age_sendcan_ms']['mean'] - 85.0) < 0.05
  assert c['model_gaps_steering'] == 0 and all(c['limits'].values())
  r = c['relay']
  assert r['state'] == 'fast' and r['sendcan_to_cb_ms'] == 28.0 and r['advance_pct'] == 100.0 and r['skip_pct'] == 0.0
  assert sl.chain([_chain_piece(relay_ms=33.5)])['relay']['state'] == 'slow'
  assert c['tick_phase']['move_share'][0] == 1.0       # the wire moves once per plan, on its first tick
  # a lost model frame pair while the 0x110 is active trips the limit
  bad = sl.chain([_chain_piece(lost=(200, 201))])
  assert bad['model_gaps_steering'] == 1 and not bad['limits']['model_gaps_steering']
  # the same loss with the 0x110 not active (lateral off) is not counted
  off = sl.chain([_chain_piece(lost=(200, 201), active=0.0)])
  assert off['model_gaps_steering'] == 0 and off['limits']['model_gaps_steering'] and 'relay' not in off
  assert sl.chain([dict(_chain_piece(), t_model=np.zeros(0, np.int64))]) == dict(error='no chain events')


def test_chain_reports_the_controller_gain_slew():
  sl = _load('steer_latency')
  g = sl.chain([_chain_piece(slew=0.1)])['cb_gain_step']
  assert g['op_drops_over_slew'] == 1 and g['op_max_drop'] < -0.3
  assert g['over_slew'] == 0 and g['max_down'] == -0.1 and g['down_at_slew'] >= 3
  # a relay without the limit would show up, also one that is only half as much again
  g = sl.chain([_chain_piece(slew=1.0)])['cb_gain_step']
  assert g['over_slew'] == 1
  g = sl.chain([_chain_piece(slew=0.148)])['cb_gain_step']
  assert g['over_slew'] >= 2 and g['max_down'] == -0.148


def test_tools_carry_no_machine_paths_or_route_ids():
  import re
  for name in ('first_drive_checks.py', 'steer_latency.py', 'steering_events.py'):
    src = open(os.path.join(BENCH, name)).read()
    assert '/home/' not in src and '/data/' not in src, name
    assert not re.search(r'\b0{6}[0-9a-f]{2}\b', src), name
