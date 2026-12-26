"""Offline comparison of the current press floor against the low tail of the LFA sample (§242)."""
import argparse
import csv
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
from unittest.mock import patch

import numpy as np

from tools.i6nv3_bench.phase228_check import chain, samples


def release_only(original, limits):
  """Test a gain-only recovery after release, without feeding the increase into the next floor calculation."""
  def candidate(self, CS, lat_on, gain_tx, bus_tx, base_act, gate, blink, grip, hb, hand, tqa, req, wheel, s2, gov_can, meas, v_kph,
                wire_active):
    prev = getattr(self, 'pf_gain', 0.)
    result = original(self, CS, lat_on, gain_tx, bus_tx, base_act, gate, blink, grip, hb, hand, tqa, req, wheel, s2,
                      gov_can, meas, v_kph, wire_active)
    gain, bus, active = result
    if not (lat_on and base_act and gate and active and self.pf_on and not (grip or hand or hb or blink)
            and 0 <= tqa < 60 and 5 <= self.pf_age <= 50 and .056 <= gain < .104 and s2 is not None
            and self.pf_hold is not None and gain >= self.pf_hold - 1e-6):
      return result
    gap = max(abs(bus-wheel), abs(bus-s2))
    new = min(gain+.012, .104, prev+limits.PRESS_FLOOR_RISE)
    if new > gain and new * gap <= limits.PRESS_FLOOR_F_RELEASE:
      return new, bus, active
    return result
  return candidate


def quiet_gap(original):
  """Bench only. Isolated sub-threshold torque spikes should not hold a two-degree limit indefinitely."""
  def candidate(self, CS, lane_min, hand, pressed_now):
    shift = original(self, CS, lane_min, hand, pressed_now)
    history = getattr(self, '_bench_torque', [])
    tq = abs(CS.steeringTorque)
    if not (shift and self._hlg_on and not pressed_now and not hand and tq < 120. and CS.canValid):
      self._bench_torque = []
      self._bench_relief = 0.
      return shift
    history = (history + [tq])[-30:]
    self._bench_torque = history
    if len(history) == 30 and sum(v < 80. for v in history) >= 27 and tq < 80.:
      self._bench_relief = min(.4, getattr(self, '_bench_relief', 0.) + .02)
    else:
      self._bench_relief = max(0., getattr(self, '_bench_relief', 0.) - .02)
    per_degree = abs(self.VM.calc_curvature(np.pi/180., max(float(CS.vEgo), 1.), 0.))
    return np.sign(shift) * max(0., abs(shift) - per_degree * self._bench_relief)
  return candidate


def compare(paths):
  archive, rlog, recovery, quiet = paths
  models = samples(rlog)
  chain.rc.load_e184()
  from opendbc.car.hyundai.values import CarControllerParams as P
  with np.load(archive) as d:
    if not np.allclose(models[0], d['model_t20'], atol=1e-6, rtol=0):
      raise ValueError('model timestamp mismatch')
    t = d['T']
    start = int(t.searchsorted(models[0][0]))
    if start >= len(t) or np.diff(models[0]).max() > .25 or t[-1] - models[0][-1] > .25:
      raise ValueError('model coverage')
    raw = abs(d['tq_s'][start:])
    pressed = d['pressed'][start:].astype(bool)
    flags = (d['hand_flags'][start:] & 7) != 0
    hod = (d['hod'][start:] >= 1) & (d['hod'][start:] <= 4)
    wheel = np.stack([d['ang'], d['mdps_ang2_hold']])[:, start:]
  win = f'{start}:{len(t)}'
  a = chain.run(archive, win=win, models=models)
  from opendbc.car.hyundai.carcontroller import CarController
  config = patch.multiple(P, PRESS_FLOOR_NM_BP=[250., 300., 400., 500., 700.], PRESS_FLOOR_V=[.040, .032, .032, .012, 0.])
  if recovery:
    config = patch.object(CarController, "_press_floor", release_only(CarController._press_floor, P))
  if quiet:
    controls, _, _ = chain.rc.load_e184().mk_controls()
    cls = type(controls)
    config = patch.object(cls, '_hand_lane_gap', quiet_gap(cls._hand_lane_gap))
  with config:
    b = chain.run(archive, win=win, models=models)
  intervention = pressed | (raw >= 120) | a['driver_pressed'].astype(bool) | b['driver_pressed'].astype(bool)
  proxy = b['gain'] * abs(b['bus'] - wheel) - a['gain'] * abs(a['bus'] - wheel)
  up = (proxy > 1e-6).any(axis=0)
  raised = b['gain'] > a['gain'] + 1e-6
  angle = abs(a['bus'] - b['bus']) > .05
  near = np.convolve(intervention.astype(int), np.ones(51), mode='full')[25:25+len(raw)] > 0
  return {'segment': Path(archive).stem, 'frames': len(raw), 'missing': int((~np.isfinite(proxy)).any(axis=0).sum()),
          'angle_changed': int(angle.sum()), 'active_changed': int((a['bus_on'] != b['bus_on']).sum()),
          'gain_up': int(raised.sum()), 'intervention_gain_up': int((intervention & raised).sum()),
          'intervention_force_proxy_up': int((intervention & up).sum()), 'above300_proxy_up': int(((raw >= 300) & up).sum()),
          'raw60_proxy_up': int(((raw >= 60) & up).sum()), 'touch_proxy_up': int(((flags | hod) & up).sum()),
          'near_250ms_proxy_up': int((near & up).sum()),
          'max_proxy_delta': round(float(np.nanmax(proxy)), 5)}


if __name__ == '__main__':
  p = argparse.ArgumentParser(description=__doc__)
  p.add_argument('output')
  p.add_argument('rlogs', type=Path)
  p.add_argument('archives', nargs='+', type=Path)
  group = p.add_mutually_exclusive_group()
  group.add_argument('--recovery', action='store_true')
  group.add_argument('--quiet', action='store_true')
  args = p.parse_args()
  with ProcessPoolExecutor(2) as pool, open(args.output, 'w', newline='') as dest:
    for i, row in enumerate(pool.map(compare, [(str(f), str(args.rlogs / (f.stem+'.zst')), args.recovery, args.quiet) for f in args.archives])):
      if not i:
        writer = csv.DictWriter(dest, fieldnames=list(row))
        writer.writeheader()
      writer.writerow(row)
      dest.flush()
