"""Offline 100 Hz phase-response benchmark. No controller or CAN dependencies."""
import math
import numpy as np

_TIME = np.arange(-199, 1) * .01
_LINEAR = np.column_stack((np.ones(200), _TIME))
_DETREND = np.linalg.pinv(_LINEAR)
_FREQ = math.tau * np.array([.5, .7, .9])
_BASIS = np.array([np.column_stack((_LINEAR, np.sin(w * _TIME), np.cos(w * _TIME))) for w in _FREQ])
_FIT = np.linalg.pinv(_BASIS)
MODES = ('lite', 'energy', 'neutrality', 'alternating')


def _wave(y):
  detrended = y - _LINEAR @ (_DETREND @ y)
  coef = _FIT @ y
  err = y - (_BASIS @ coef[..., None])[..., 0]
  score = 1 - np.sum(err * err, axis=1) / max(detrended @ detrended, 1e-8)
  i = int(score.argmax())
  a, b = coef[i, 2:]
  prediction = a * math.sin(.21 * _FREQ[i]) + b * math.cos(.21 * _FREQ[i])
  return i, score[i], math.atan2(-a, b), prediction, a*a + b*b


def detect(command, mdps, curvature, valid):
  """Return projected residual (degrees) and weaker squared amplitude (deg²). Oldest sample first."""
  cmd, sensor, road = (np.asarray(x, dtype=float) for x in (command, mdps, curvature))
  ok = np.asarray(valid)
  if any(x.shape != (200,) for x in (cmd, sensor, road, ok)):
    return None
  mask = (ok == 1) & np.isfinite(road)
  if not mask[-1] or mask.sum() < 180 or not np.isfinite(cmd).all() or not np.isfinite(sensor).all():
    return None
  parts = mask.reshape(8, 25)
  if np.min(parts.sum(axis=1)) < 15:
    return None
  blocks = road.reshape(8, 25)
  if mask.all():
    center = np.partition(blocks, 12, axis=1)[:, 12]
  else:
    center = np.array([np.median(v[m]) for v, m in zip(blocks, parts, strict=True)])
  if abs(center[-1]) > .00035 or np.ptp(center) > .0001:
    return None
  ref = np.interp(np.arange(200), np.arange(12, 200, 25), center)
  i, r, phase, wave, strength = _wave(cmd + ref * (180 * 2.95 * 14.5 / math.pi))
  if r < .35 or abs(wave) <= .045:
    return None
  j, score, angle, md, power = _wave(sensor)
  if i != j or score <= .3 or wave * md <= 0 or math.cos(phase - angle) <= math.cos(math.pi/6):
    return None
  return wave, min(strength, power)


def estimate(mode, signal, wire, previous, mdps, wheel, signed, total):
  """One-tick hypothetical Gain reduction. Balance uses Gain × angular error, not torque."""
  if mode not in MODES:
    raise ValueError(mode)
  if signal is None or not all(map(math.isfinite, (*signal, wire, previous, mdps, wheel, signed, total))):
    return 0.
  wave, power = signal
  err = wire - mdps
  if abs(wire - previous) >= .05 or not .0999 <= abs(err) <= .60001:
    return 0.
  if err * wave <= 0 or (wire - wheel) * wave < 0:
    return 0.
  units = 3 if mode == 'lite' else max(1, min(3, round(3 * power / .04)))
  if mode == 'alternating' and abs(signed) > .00001 and signed * err <= 0:
    return 0.
  # Both budgets are absolute within one continuous test window. Never reset during a run.
  for n in range(units, 0, -1):
    effect = err * n * .004
    if total + abs(effect) <= .025 and abs(signed - effect) < (.00201 if mode == 'neutrality' else .00601):
      return n * .004
  return 0.


def replay(data, mode):
  """Score one uninterrupted window on its recorded state, without vehicle feedback."""
  fields = 'command mdps curvature valid wire wheel gain eligible'.split()
  cmd, mdps, curvature, valid, wire, wheel, gain, eligible = (np.asarray(data[k], dtype=float) for k in fields)
  if cmd.ndim != 1 or any(a.shape != cmd.shape for a in (mdps, curvature, valid, wire, wheel, gain, eligible)):
    raise ValueError('all inputs must be aligned 1D arrays')
  if mode not in MODES:
    raise ValueError(mode)
  signed = total = 0.
  last = -20
  events = []
  possible = (eligible == 1) & (gain >= .85) & (gain <= 1.) & (valid == 1)
  for index in np.flatnonzero(possible):
    if index < 199 or index - last < 20 or total >= .025:
      continue
    # Reject impossible candidates before fitting the two frequency responses.
    error = wire[index] - mdps[index]
    if abs(wire[index] - wire[index-1]) >= .05 or not .0999 <= abs(error) <= .60001:
      continue
    window = slice(index - 199, index + 1)
    signal = detect(cmd[window], mdps[window], curvature[window], valid[window])
    reduction = estimate(mode, signal, wire[index], wire[index-1], mdps[index], wheel[index], signed, total)
    if reduction:
      last = index
      signed -= error * reduction
      total += abs(error * reduction)
      events.append((int(index), reduction, signed, total))
  return events


if __name__ == '__main__':
  import argparse
  import csv
  import sys
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument('npz', help='Single window of aligned 100 Hz arrays. See README.md.')
  parser.add_argument('--mode', choices=MODES, required=True)
  args = parser.parse_args()
  with np.load(args.npz, allow_pickle=False) as inputs:
    output = csv.writer(sys.stdout)
    output.writerow(('index', 'reduction', 'signed', 'total'))
    output.writerows(replay(inputs, args.mode))
