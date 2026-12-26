"""Counterfactual lower-controller replay. No vehicle packets are transmitted."""
import numpy as np

from tools.i6nv3_bench.phase247_replay import chain

TREND = ('cmd_hyst', 'cmd_lead', 'cmd_trend_w', 'cmd_trend_dir', 'cmd_trend_deg', 'cmd_trend_frames')
ANGLE = ('apply_angle_last',)
PEAK = ('ant_add_peak', 'ant_add_hold')


class Trace(list):
  def __call__(self, inputs, cc):
    self.append((inputs.copy(), {k: getattr(cc, k) for k in ANGLE + TREND + PEAK}))


def restore(cc, previous, inputs, fields):
  # Only the prior tick is available. Never replace transmitted angle, gain, or safety state.
  if inputs['pressed'] or abs(inputs['tq']) >= 60 or inputs['blinker'] or inputs['blinker_right']:
    for k in fields:
      setattr(cc, k, previous[k])


def compare(a, packed, wheel):
  if not np.isfinite(packed).all():
    raise ValueError('nonfinite replay')
  on, angle, gain = np.asarray(packed).T
  changed = (on != a['bus_on']) | (abs(angle-a['bus']) > .05) | (abs(gain-a['gain']) > 1e-6)
  up = (on*gain*abs(angle-wheel) > a['bus_on']*a['gain']*abs(a['bus']-wheel)+1e-6).any(axis=0)
  return changed, up


def guarded_add(inputs, nominal):
  # Never shrink the magnitude consumed by the Phase 107 hand cap.
  key = 'corner_ahead_add_deg'
  if abs(inputs[key]) >= abs(nominal[key]):
    return inputs
  return {**inputs, key: nominal[key]}


def preserve_peak(cc, previous):
  # Do not substitute another signed add in the steering-error or wire path.
  if previous['ant_add_peak'] > cc.ant_add_peak:
    cc.ant_add_peak = previous['ant_add_peak']
    cc.ant_add_hold = previous['ant_add_hold']
  elif previous['ant_add_peak'] == cc.ant_add_peak:
    cc.ant_add_hold = max(cc.ant_add_hold, previous['ant_add_hold'])


def audit(a, b, wheel, i, stock, trial, method):
  if len(stock) != len(trial) or len(stock) != len(a['idx']) or not 20 <= i < len(stock) or not np.array_equal(a['idx'], b['idx']):
    raise ValueError('unpaired traces')
  env = chain.rc.load_e184()
  car = env.Car()
  packed = []
  for j, (inputs, _) in enumerate(trial):
    car.step(**(inputs if j < i else stock[j][0]))
    packed.append(chain.rc.lkas_alt(car.msgs))
  if compare(b, packed, wheel)[0][:i].any():
    raise ValueError('history mismatch')
  changed, up = compare(a, packed, wheel)
  row = {'cmd_diff': (abs(a['cmd']-b['cmd'])[i:] > 1e-6).sum(), 'memory_changed': changed[i:].sum(), 'memory_up': up[i:].sum()}
  profiles = [('reset', ANGLE), ('trend', TREND), ('combined', ANGLE + TREND)]
  if method == 'peak':
    profiles = [('peak', ()), ('protected', ANGLE + TREND)]
  elif method == 'floor':
    profiles = [('floor', ()), ('separate', ANGLE + TREND)]
  for mode, fields in profiles:
    alt = env.Car()
    reset = []
    for j, (inputs, _) in enumerate(trial):
      if j:
        restore(alt.cc, stock[j-1][1], inputs, fields)
        if method == 'floor':
          preserve_peak(alt.cc, stock[j-1][1])
      alt.step(**(guarded_add(inputs, stock[j][0]) if method == 'peak' else inputs))
      reset.append(chain.rc.lkas_alt(alt.msgs))
    diff, more = compare(a, reset, wheel)
    on, tx, g = np.asarray(reset).T
    row.update({mode+'_pre': diff[i-20:i].sum(), mode+'_changed': diff[i:].sum(), mode+'_up': more[i:].sum(),
                mode+'_step': round(abs(tx[i]-tx[i-1]), 3), mode+'_gain': round(abs(g[i]-g[i-1]), 3),
                mode+'_gain_up': (g[i:] > a['gain'][i:]+1e-6).sum(), mode+'_on_up': (on[i:] > a['bus_on'][i:]).sum()})
  return row
