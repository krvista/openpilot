"""Causal, high-speed-only preview hypotheses. Loaded by the offline comparison harness."""
import math

from tools.i6nv3_bench.phase267_entry import smooth
from tools.i6nv3_bench.phase287_adapt import adaptive, adjust
from tools.i6nv3_bench.phase292_cruise import CruisePreview

MODES = ('single', 'near', 'far', 'align')


class Highway(CruisePreview):
  def seconds(self, speed):
    return super().seconds(speed) if 115. < speed < 130. else None

  @staticmethod
  def speed_weight(speed):
    return smooth((speed-115.)/10.) if 115. < speed < 130. else 0.


def correction(state, cd, mode, seconds, speed, action, lead, weight):
  """Compare current action with the curvature in the current plan, in the direction of the turn."""
  if mode not in MODES:
    raise ValueError(mode)
  entry = getattr(state, '_ant_entry', None)
  plan = getattr(state, '_ant_kp', None)
  if (not entry or plan is None or len(plan) < 17 or not all(math.isfinite(x) for x in (*entry, lead, action, speed, weight))
      or not 115. < speed < 130. or not 0. <= weight <= 1.):
    state._timing_lag = 0.
    return lead
  side, peak, shape = entry
  v = speed/3.6
  kpd = abs(float(state.VM.calc_curvature(math.radians(1.), v, 0.)))
  if (not math.isfinite(kpd) or kpd <= 0 or shape <= 0. or peak <= 0. or side*lead <= 0.
      or not all(math.isfinite(plan[i]) for i in (0, 4, 6, 10, 16))):
    state._timing_lag = 0.
    return lead
  # Account for the stock linear fade once. Do not raise either the wheel or curvature limit.
  envelope = min(1., (130.-speed)/5.)
  max_change = min(.12*kpd*envelope, .4*abs(lead))
  room = max(0., envelope*min(cd.ANT_ENTRY_CAP_DEG*kpd, cd.ANT_ENTRY_GAIN*peak) - abs(lead))
  if mode == 'single':
    requested = side*(adjust(state, cd, 'retime', seconds, speed, action, lead, weight)-lead)
  else:
    slope = side*(plan[16]-plan[4])/.6
    target = side*plan[10 if mode == 'far' else 6]
    gap = target - side*(action+lead)
    if mode == 'align':
      # Preserve the beginning of the next turn until the plan and action agree on the new sign.
      gap *= smooth(side*action/peak/.25)
    target_delta = min(room, max_change, max(-max_change, .25*gap))
    target_delta *= smooth(slope*v*v/.4)*smooth((peak*v*v-.45)/.55)
    previous = getattr(state, '_timing_lag', 0.) if getattr(state, '_timing_side', None) == side else 0.
    state._timing_side = side
    state._timing_lag = previous + .01/(.5*seconds+.01)*(target_delta-previous)
    requested = state._timing_lag * weight
  return lead + side*max(-max_change, min(max_change, room, requested))


def method_for(cd, mode, count):
  from tools.i6nv3_bench.phase297_feedback import MODES as SENSOR_MODES, with_sensor
  profile = Highway(distance=True, rearm_ticks=50)
  if mode in SENSOR_MODES:
    return with_sensor(cd, mode, count, profile)
  if mode not in MODES:
    raise ValueError(mode)
  return adaptive(cd, mode, profile, count, correction=correction)
