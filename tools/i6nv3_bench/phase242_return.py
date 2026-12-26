"""Offline low-speed handover experiments. Use one controller per process and a matching single-segment archive."""
import argparse
import csv
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
from unittest.mock import patch

import numpy as np

from tools.i6nv3_bench.phase228_check import chain, samples


def eligible(out, request, busy):
  wheel = out.steeringAngleDeg
  return (not busy and 25 <= out.vEgoRaw * 3.6 < 30 and not out.steeringPressed and abs(out.steeringTorque) < 60
          and not out.leftBlinker and not out.rightBlinker and 5 <= abs(wheel) <= 30 and wheel * request > 0
          and abs(request-wheel) <= 6)


def guarded(original, params):
  def wrapped(self, apply_steer_req, apply_torque, set_speed_in_units, accel, stopping, hud_control, CS, CC):
    args = (self, apply_steer_req, apply_torque, set_speed_in_units, accel, stopping, hud_control, CS, CC)
    if self.p145_kind is not None:
      return original(*args)
    busy = (not CC.latActive or self.driver_pressed or self.lc_on or CC.leftBlinker or CC.rightBlinker or
            self.rain_active or self.rain_w or self.parking_mode_active or self.low_speed_cam_latched or
            getattr(CS, 'tx_rejected', False) or not self.angle_passive_active)
    ready = eligible(CS.out, CC.actuators.steeringAngleDeg, busy)
    self.bench_quiet = getattr(self, 'bench_quiet', 0) + 1 if ready else 0
    if self.bench_quiet >= 4:
      with patch.object(params, 'ANGLE_PASSIVE_EARLY_MIN_KPH', 25.):
        return original(*args)
    return original(*args)
  return wrapped


def recovery(times, active, gain, begin):
  """First ten continuous active samples at or above 0.20, within the next second."""
  valid = active & (gain >= .20) & (times >= begin) & (times < begin + 1.)
  if len(times) >= 10:
    for i in np.flatnonzero(np.convolve(valid.astype(int), np.ones(10), mode='valid') == 10):
      if np.all((np.diff(times[i:i+10]) > 0) & (np.diff(times[i:i+10]) < .03)):
        return round((times[i]-begin)*1000)
  return -1


def compare(pair, audit=None):
  archive, rlog, broad = pair
  models = samples(str(rlog))
  chain.rc.load_e184()
  from opendbc.car.hyundai.carcontroller import CarController
  from opendbc.car.hyundai.values import CarControllerParams as P
  with np.load(archive) as d:
    if len(models[0]) < 2 or not np.allclose(models[0], d['model_t20'], atol=1e-6, rtol=0):
      raise ValueError('model timestamps')
    t = d['T']
    start = t.searchsorted(models[0][0])
    if start >= len(t) or np.diff(models[0]).max() > .25 or t[-1] - models[0][-1] > .25:
      raise ValueError('model coverage')
    times = t[start:] - t[0]
    raw = abs(d['tq_s'][start:])
    hand = d['pressed'][start:].astype(bool) | (raw >= 120)
    wheel = np.stack([d['ang'], d['mdps_ang2_hold']])[:, start:]
    lane = (d['lcs'][start:] > 0) | (d['blink_state'][start:] > 0)
    if audit is not None:
      pressed = d['pressed'][start:].astype(bool)
      indicator = (d['lcs'][start:] > 0) | d['lb'][start:].astype(bool) | d['rb'][start:].astype(bool)
  win = f'{start}:{len(t)}'
  a = chain.run(str(archive), win=win, models=models)
  experiment = (patch.object(P, 'ANGLE_PASSIVE_EARLY_MIN_KPH', 20.) if broad else
                patch.object(CarController, 'create_canfd_msgs', guarded(CarController.create_canfd_msgs, P)))
  with experiment:
    b = chain.run(str(archive), win=win, models=models)
  result = measure(archive.stem, times, hand, raw, wheel, lane, a, b)
  if audit is not None:
    result.update(audit(raw, pressed, wheel, indicator, a, b))
  return result


def measure(key, times, hand, raw, wheel, lane, a, b):
  hand = hand | a['driver_pressed'].astype(bool) | b['driver_pressed'].astype(bool)
  near = np.convolve(hand.astype(int), np.ones(51), mode='full')[25:25+len(hand)] > 0
  diff = b['gain'] * abs(b['bus']-wheel) - a['gain'] * abs(a['bus']-wheel)
  up = (diff > 1e-6).any(axis=0)
  changed = (abs(a['bus']-b['bus']) > .05) | (abs(a['gain']-b['gain']) > 1e-6) | (a['bus_on'] != b['bus_on'])
  return {'segment': key, 'frames': len(hand), 'missing': int((~np.isfinite(diff)).any(axis=0).sum()),
          'changed': int(changed.sum()), 'lane_frames': int(lane.sum()), 'lane_changed': int((changed & lane).sum()),
          'active_up': int((b['bus_on'] & ~a['bus_on']).sum()), 'hand_up': int((hand & up).sum()),
          'raw60_up': int(((raw >= 60) & up).sum()), 'near_up': int((near & up).sum()), 'peak_delta': round(float(np.nanmax(diff)), 4),
          'recovery_ms_101_52': [recovery(times, x['bus_on'], x['gain'], 31.26) for x in (a, b)] if key == '101_52' else ''}


if __name__ == '__main__':
  p = argparse.ArgumentParser(description=__doc__)
  p.add_argument('output')
  p.add_argument('rlogs', type=Path)
  p.add_argument('archives', nargs='+', type=Path)
  p.add_argument('--broad', action='store_true', help='test a blanket early-return speed threshold of 20 km/h')
  args = p.parse_args()
  with ProcessPoolExecutor(3) as pool, open(args.output, 'w', newline='') as f:
    for i, row in enumerate(pool.map(compare, [(a, args.rlogs / (a.stem+'.zst'), args.broad) for a in args.archives])):
      if not i:
        writer = csv.DictWriter(f, fieldnames=list(row))
        writer.writeheader()
      writer.writerow(row)
      f.flush()
