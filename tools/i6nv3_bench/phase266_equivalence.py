"""Capture or compare complete per-tick replay outputs on one checkout at a time."""
import argparse
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
from unittest.mock import patch

import numpy as np

from tools.i6nv3_bench.phase247_replay import chain, samples, write_results

TIMING = {'dt', 'dt_pm', 'dt_cc'}


def differences(base, trial):
  if set(base) != set(trial):
    raise ValueError('replay schema mismatch')
  bad = {}
  for k in base:
    if k in TIMING:
      continue
    a, b = base[k], trial[k]
    if a.shape != b.shape or a.dtype != b.dtype or a.ndim != 1:
      raise ValueError(f'incompatible column {k}')
    if a.tobytes() != b.tobytes():
      bad[k] = int(np.count_nonzero(a.view('V'+str(a.itemsize)) != b.view('V'+str(b.itemsize))))
  return bad


def interval(data, model_times):
  t, logged = data['T'], data['model_t20']
  model_times = np.asarray(model_times)
  if (t.ndim != 1 or not len(t) or not np.isfinite(t).all() or np.any(np.diff(t) <= 0)
      or model_times.ndim != 1 or len(model_times) < 2 or not np.isfinite(model_times).all()
      or np.any(np.diff(model_times) <= 0) or model_times[0] > t[-1]):
    raise ValueError('invalid replay timeline')
  if logged.shape != model_times.shape or not np.allclose(logged, model_times, rtol=0, atol=1e-6):
    raise ValueError('mismatched model times')
  return t.searchsorted(model_times[0]), len(t)


def validate_source(data, model_times):
  start, end = interval(data, model_times)
  can = data['can_valid']
  if can.shape != (end,) or can.dtype != np.bool_:
    raise ValueError('missing CAN validity')
  if np.diff(model_times).max() > .25 or data['T'][-1]-model_times[-1] > .25:
    raise ValueError('incomplete model coverage')
  return start, end


def run(job):
  archive, log, ref, capture = job
  models = samples(str(log))
  with np.load(archive) as d:
    start, end = validate_source(d, models[0])
  chain.rc.load_e184()
  from opendbc.car.hyundai.carcontroller import CarController
  method = CarController.create_canfd_msgs
  elapsed = []
  nested = False

  def timed(*args, **kwargs):
    # The rain/hand comparison paths can run copies of this same method.
    nonlocal nested
    if nested:
      return method(*args, **kwargs)
    nested = True
    t = time.thread_time_ns()
    result = method(*args, **kwargs)
    elapsed.append(time.thread_time_ns() - t)
    nested = False
    return result

  with patch.object(CarController, 'create_canfd_msgs', timed):
    out = chain.run(str(archive), win=f'{start}:{end}', models=models, replay_can_valid=True)
  if len(elapsed) != end-start:
    raise ValueError('expected one controller step per sample')
  out['dt_cc'] = np.asarray(elapsed)
  row = {'segment': archive.stem, 'frames': end-start, 'active': out['bus_on'].sum(),
         'pressed': out['driver_pressed'].sum(), 'floor': out['pf_on'].sum(),
         'max_model_gap_ms': round(1000*np.diff(models[0]).max(), 1)}
  if capture:
    with ref.open('xb') as f:
      np.savez(f, **out)
  with np.load(ref) as base:
    bad = differences(base, out)
    row['diff'] = ','.join(f'{k}={n}' for k, n in sorted(bad.items()))
    for name, src in [('base', base), ('trial', out)]:
      for k in ('dt', 'dt_cc'):
        a = src[k] / 1000.
        row[f'{name}_{k}_us'] = round(float(a.mean()), 3)
        row[f'{name}_{k}_p95_us'] = round(float(np.percentile(a, 95)), 3)
  print(archive.stem, end-start, bad, flush=True)
  return row


if __name__ == '__main__':
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument('reference', type=Path)
  parser.add_argument('output', type=Path)
  parser.add_argument('logs', type=Path)
  parser.add_argument('archives', nargs='+', type=Path)
  parser.add_argument('--capture', action='store_true')
  parser.add_argument('--workers', type=int, default=3)
  args = parser.parse_args()
  if len({p.stem for p in args.archives}) != len(args.archives):
    parser.error('duplicate archive name')
  if args.capture:
    args.reference.mkdir(parents=True, exist_ok=True)
  jobs = [(p, args.logs / (p.stem+'.zst'), args.reference / p.name, args.capture) for p in args.archives]
  with ProcessPoolExecutor(args.workers) as pool:
    rows = list(pool.map(run, jobs))
  write_results(args.output, rows)
  if any(r['diff'] for r in rows):
    raise SystemExit('output differences')
