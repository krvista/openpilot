"""Offline review markers, not vehicle faults or evidence of a lane departure."""
import numpy as np


def demand_gap(t, speed, model_k, actual_k, active, gain, pressed, blinker, raw_torque):
  """Yield [start, stop) samples of sustained under-response at high assist.

  Inputs are aligned to a valid model tick, in seconds, m/s and 1/m. Use signed projection
  so movement away from the requested bend cannot count towards the request. Never join
  opposite turns, stale samples or samples across a driver intervention.
  """
  target = model_k * speed**2
  deficit = abs(target) - np.sign(target) * actual_k * speed**2
  eligible = (active & ~pressed & ~blinker & (abs(raw_torque) < 120) & (speed >= 30 / 3.6)
              & (gain >= .8) & (abs(target) >= 1.) & (deficit >= .8)
              & np.isfinite(t) & np.isfinite(target) & np.isfinite(deficit))
  indices = np.flatnonzero(eligible)
  if not len(indices):
    return
  dt = np.diff(t[indices])
  breaks = (np.diff(indices) != 1) | (dt <= 0.) | (dt > .1) | (np.diff(np.sign(target[indices])) != 0.)
  for run in np.split(indices, np.flatnonzero(breaks) + 1):
    if t[run[-1]] - t[run[0]] >= .35 - 1e-9:
      yield int(run[0]), int(run[-1]+1)


def scan(events):
  """Read one segment. Report time from the first carState and do not interpolate across missing messages."""
  samples = []
  origin = None
  latest = {}
  # Logger interleaves queues. A newer controlsState often precedes an older model frame in file order.
  inputs = (e for e in events if e.which() in ('carState', 'carStateSP', 'controlsState', 'modelV2'))
  for event in sorted(inputs, key=lambda e: e.logMonoTime):
    name = event.which()
    t = event.logMonoTime * 1e-9
    if name == 'carState' and origin is None:
      origin = t
    if not event.valid:
      latest.clear()
      continue
    if name == 'carState':
      cs = event.carState
      latest[name] = t, cs.vEgo, cs.steeringTorque, cs.steeringPressed, cs.leftBlinker or cs.rightBlinker, cs.canValid
    elif name == 'carStateSP':
      sp = event.carStateSP
      latest[name] = t, sp.finalBusValid and sp.finalBusActive, sp.finalBusGain
    elif name == 'controlsState':
      latest[name] = t, event.controlsState.curvature
    elif origin is not None and len(latest) == 3:
      _, speed, torque, pressed, blink, valid = latest['carState']
      _, active, gain = latest['carStateSP']
      fresh = all(0. <= t-row[0] < .05 for row in latest.values())
      samples.append((t-origin, speed, event.modelV2.action.desiredCurvature, latest['controlsState'][1],
                      active and valid and fresh, gain, pressed, blink, torque))
  if not samples:
    return
  cols = [np.asarray(col) for col in zip(*samples, strict=True)]
  for i, j in demand_gap(*cols):
    yield round(samples[i][0], 3), round(samples[j-1][0], 3)


if __name__ == '__main__':
  import argparse
  import csv
  import sys
  from pathlib import Path

  import zstandard
  from openpilot.cereal import log

  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument('segments', nargs='+', type=Path)
  out = csv.writer(sys.stdout)
  out.writerow(('segment', 'start_s', 'last_s'))
  for path in parser.parse_args().segments:
    with path.open('rb') as source, zstandard.ZstdDecompressor().stream_reader(source) as reader:
      for start, last in scan(log.Event.read_multiple_bytes(reader.read())):
        out.writerow((path.name, start, last))
