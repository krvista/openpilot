"""Isolated high-speed timing experiments. Fit only on earlier segments, no on-device learning."""
import math
from dataclasses import dataclass
from statistics import median

from tools.i6nv3_bench.phase267_entry import smooth

MODES = ('retime', 'carry', 'ramp', 'limited', 'onset')


@dataclass(frozen=True)
class Calibration:
  slow: float | None
  fast: float | None

  @staticmethod
  def speed_weight(speed):
    return smooth(min((speed-75.)/5., (115.-speed)/5.))

  def seconds(self, speed):
    if not 75. < speed < 115.:
      return None
    if self.slow is None or self.fast is None:
      return self.slow if speed < 95. else self.fast
    w = smooth((speed-85.)/20.)
    return (1.-w)*self.slow + w*self.fast


def fit(rows):
  """First take the median per segment, so a long stretch cannot outvote several runs."""
  groups = ({}, {})
  observed = {}
  for row in rows:
    v = float(row['kph'])
    key = row['segment']
    end = float(row['end_s'])
    a, b = float(row['first_ms']), float(row['second_ms'])
    if not (75. <= v < 115. and .75 <= float(row['correlation']) <= 1. and 0 < a < 300 and 0 < b < 300
            and abs(a-b) <= 50. and math.isfinite(end) and end >= 2.):
      raise ValueError('unusable response estimate')
    if end - observed.get(key, -math.inf) < 2.:
      raise ValueError('overlapping or unordered windows')
    observed[key] = end
    groups[int(v >= 95.)].setdefault(key, []).append(.5*(a+b))

  def delay(group):
    values = [median(z) for z in group.values()]
    if len(values) < 3:
      return None
    center = median(values)
    if not 150. <= center <= 250. or median(abs(x-center) for x in values) > 30.:
      return None
    return center/1000.
  return Calibration(*(delay(g) for g in groups))


def adjust(state, cd, mode, seconds, speed, action, lead, weight=None):
  """Reshape only the current preview contribution, never its nominal poles or firmness."""
  entry = getattr(state, '_ant_entry', None)
  if entry is None or not math.isfinite(action) or not math.isfinite(lead) or not all(math.isfinite(z) for z in entry):
    state._timing_lag = 0.
    return lead
  side, peak, shape = entry
  if peak <= 0. or side*lead <= 0. or shape <= 0.:
    state._timing_lag = 0.
    return lead
  previous = getattr(state, '_timing_lag', 0.)
  old = previous if side*previous > 0. else 0.
  delayed = old + .01/(seconds+.01)*(lead-old)
  state._timing_lag = delayed
  k = state._ant_kp
  if k is None or len(k) < 25:
    return lead
  # Use only the plan available on this tick, not the future road or measured future yaw.
  slope = side*(float(k[16])-float(k[4]))/.6
  if not math.isfinite(slope) or slope <= 0.:
    return lead
  v = speed/3.6
  if weight is None:
    weight = Calibration.speed_weight(speed)
  strength = smooth((peak*v*v-.45)/.55) * weight
  strength *= smooth(slope*v*v/.4)
  kpd = abs(float(state.VM.calc_curvature(math.radians(1.), v, 0.)))
  if not math.isfinite(kpd) or kpd <= 0.:
    return lead
  # Reduce early onset, preserve more of the previous lead when the road starts to tighten.
  delta = .25*(delayed-lead)*side
  if mode in ('carry', 'ramp'):
    catch = smooth((side*action/peak-.12)/.32) * smooth((.90-side*action/peak)/.35)
    delta += min(.15*kpd, .3*seconds*slope)*catch
    if mode == 'ramp':
      delta *= smooth((side*action/peak+.08)/.20)
  elif mode in ('limited', 'onset'):
    # For the same wheel correction, lateral acceleration grows with speed squared.
    # Bound the perturbation in acceleration instead of adding more lead to a late turn.
    delta *= min(1., (80./speed)**2)
    if mode == 'onset':
      delta = min(delta, 0.)
  elif mode != 'retime':
    raise ValueError(mode)
  limit = max(0., cd.ANT_ENTRY_CAP_DEG*kpd-abs(lead))
  return lead + side * strength * max(-.18*kpd, -.4*abs(lead), min(.18*kpd, limit, delta))


def adaptive(cd, mode, calibration, counts, *, correction=adjust):
  original = cd.Controls._anticipate
  rearm_ticks = getattr(calibration, 'rearm_ticks', 0)
  if not isinstance(rearm_ticks, int) or rearm_ticks < 0:
    raise ValueError('invalid rearming interval')

  def trial(self, mf, cs, action, usable):
    lead = original(self, mf, cs, action, usable)
    speed = float(cs.vEgo)*3.6
    delay = calibration.seconds(speed)
    blocked = (delay is None or not usable or not math.isfinite(lead) or not math.isfinite(action)
               or not cs.canValid or cs.steeringPressed or not abs(cs.steeringTorque) < 60.
               or getattr(cs, 'leftBlinker', False) or getattr(cs, 'rightBlinker', False)
               or mf.lane_change_state != cd.LaneChangeState.off or self._ant_hold or getattr(self, '_rain_w_lane', 0.)
               or not mf.lane_min_p >= .8 or not mf.turn_desire < .05
               or (hasattr(self, 'sm') and self.get_hand_flags(self.sm) & (cd.HAND_PRESS | cd.HAND_ON)))
    lanes = None if blocked else mf.lane_preview(cs.vEgo)
    if (lanes is None or not 2.8 <= lanes[3] <= 4.2 or not abs(lanes[3]-lanes[4]) <= .15
        or not mf.width_consistent(cs.vEgo)):
      self._timing_lag, self._timing_clear = 0., 0
      return lead
    self._timing_clear = min(100+rearm_ticks, getattr(self, '_timing_clear', 0)+1)
    if self._timing_clear < 100:
      return lead
    weight = calibration.speed_weight(speed)
    if rearm_ticks:
      weight *= smooth((self._timing_clear-100)/rearm_ticks)
    value = correction(self, cd, mode, delay, speed, action, lead, weight)
    if value != lead:
      self._ant_add_deg *= value/lead
      counts[0] += 1
    return value
  return trial


def validate_response(training, holdout):
  """Does the inferred delay transfer to a later drive, compared with 200 ms?"""
  if not holdout or not training:
    raise ValueError('missing training or validation observations')
  if {r['segment'].split('_')[0] for r in training} & {r['segment'].split('_')[0] for r in holdout}:
    raise ValueError('overlapping drives')
  calibration = fit(training)
  fit(holdout)  # Apply identical quality and disjoint-window checks, discard the estimates.
  errors, baseline = [], []
  for row in holdout:
    predicted = calibration.seconds(float(row['kph']))
    if predicted is not None:
      actual = .5*(float(row['first_ms'])+float(row['second_ms']))
      errors.append(abs(1000.*predicted-actual))
      baseline.append(abs(200.-actual))
  if not errors:
    raise ValueError('no supported observations')
  return len(errors), sum(errors)/len(errors), sum(baseline)/len(baseline)


if __name__ == '__main__':
  import argparse
  import csv
  from pathlib import Path
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument('training', type=Path)
  parser.add_argument('holdout', type=Path)
  args = parser.parse_args()
  with args.training.open(newline='') as train, args.holdout.open(newline='') as test:
    training_rows = list(csv.DictReader(train))
    print(fit(training_rows))
    n, fitted, fixed = validate_response(training_rows, list(csv.DictReader(test)))
    print(f'Windows scored {n}, mean absolute delay error {fitted:.2f} ms, uniform 200 ms reference {fixed:.2f} ms')
