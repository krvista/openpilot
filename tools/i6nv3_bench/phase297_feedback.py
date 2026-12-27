"""Compare causal timing corrections with and without a measured wheel reference."""
import math

from tools.i6nv3_bench.phase267_entry import smooth
from tools.i6nv3_bench.phase287_adapt import adaptive

RESERVE = ('reserve', 'partial', 'damped', 'tangent')
LANE = ('line', 'pace', 'project', 'scaled', *RESERVE)
STAGED = ('onroad', 'horizon', 'recover', 'unwind')
SMALL = ('quiet', 'margin')
MODES = (*SMALL, *STAGED, 'follow', 'build', 'coast', 'split', *LANE)


def feedback(state, cd, mode, seconds, speed, action, lead, weight):
  entry = getattr(state, '_ant_entry', None)
  plan = getattr(state, '_ant_kp', None)
  wheel = state._observed_wheel
  if (entry is None or plan is None or len(plan) < 17 or not 115. < speed < 130.
      or not 0. <= weight <= 1. or not math.isfinite(seconds) or seconds <= 0.
      or not all(math.isfinite(x) for x in (*entry, lead, action, weight, wheel, plan[0], plan[4], plan[6], plan[10], plan[16]))):
    state._timing_lag, state._over = 0., 0
    return lead
  side, peak, shape = entry
  v = speed/3.6
  kpd = abs(float(state.VM.calc_curvature(math.radians(1.), v, 0.)))
  if not math.isfinite(kpd) or kpd <= 0 or shape <= 0 or peak <= 0 or side*lead <= 0:
    state._timing_lag, state._over = 0., 0
    return lead
  envelope = min(1., (130.-speed)/5.)
  limit = min(.12*kpd*envelope, .4*abs(lead))
  room = max(0., envelope*min(cd.ANT_ENTRY_CAP_DEG*kpd, cd.ANT_ENTRY_GAIN*peak) - abs(lead))
  current = -wheel*side*kpd
  rate = side*(plan[16]-plan[4])/.6
  ahead = side*plan[10]
  gap = ahead-side*(action+lead)
  # Avoid treating a reversal as a fresh entry from a straight road.
  fresh = smooth(1.+side*plan[0]/(.2*peak))
  if mode in SMALL:
    # Only react to sustained overshoot. Reject discrepancies smaller than 70 ms of plan slope
    # or one bus angle count. Do not increase preview on sparse high-speed data.
    if mode == 'margin':
      # Causal upstream proxy only. Do not read or change the lower controller's cut threshold.
      prior = getattr(state, 'desired_curvature', math.nan)
      if not math.isfinite(prior):
        state._over, state._timing_lag = 0, 0.
        return lead
      separation = abs(-prior/kpd-wheel)
      weight *= smooth((.8-separation)/.4)
      if not weight:
        state._over, state._timing_lag = 0, 0.
        return lead
    excess = current - side*plan[4] - max(.1*kpd, .07*rate)
    state._over = (min(10, getattr(state, '_over', 0)+1) if excess > 0. and
                   getattr(state, '_timing_side', None) == side else 0)
    demand = -.125*excess if state._over >= 10 else 0.
    limit = min(limit, .04*kpd*envelope)
  elif mode in STAGED:
    # Delay negative trim until the bend is present in the plan. Avoid extrapolating the wheel rate.
    progress = smooth(side*plan[0]/(.30*peak))
    target = side*plan[4]
    if mode == 'horizon':
      target += (1.-progress)*side*(plan[6]-plan[4])
    demand = .25*(target-current)
    if demand < 0.:
      demand *= progress
    elif mode == 'unwind':
      demand = 0.
    elif mode == 'recover':
      demand *= 1.-progress
  elif mode in LANE:
    # Keep support if the lane centre is already on the inside of the upcoming turn.
    frame = state._observed_frame
    pv = frame.lane_preview(v)
    if pv is None or not math.isfinite(pv[0]):
      state._timing_lag = 0.
      return lead
    offset = side*pv[0]
    if mode == 'project':
      fit = frame.lane_fit(.5*v)
      if fit is None or not math.isfinite(fit[1]):
        state._timing_lag = 0.
        return lead
      offset += side*.4*v*fit[1]
    # Compare a deadband around centre, partial release, and slower recovery near the bend.
    support = smooth((offset-.02)/.05) if mode in RESERVE else smooth(offset/.06)
    if mode == 'partial':
      support *= .65
    elif mode == 'tangent':
      support *= 1.-smooth(side*plan[0]/(.4*peak))
    demand = .25*(side*plan[4]-current)
    if mode == 'pace':
      demand += .25*support*side*(plan[10]-plan[4])
    elif mode == 'scaled':
      demand *= 1.-support
    elif demand < 0.:
      demand *= 1.-support
  elif mode == 'follow':
    demand = .25*(side*plan[4]-current)
  elif mode == 'build':
    demand = .25*max(0., gap)
  elif mode == 'coast':
    demand = -.25*max(0., current-side*plan[4])
  elif mode == 'split':
    demand = .25*(gap if gap >= 0 else gap*fresh*smooth((current-side*plan[4])/(.15*peak)))
  else:
    raise ValueError(mode)
  aim = min(room, limit, max(-limit, demand))*smooth(rate*v*v/.4)*smooth((peak*v*v-.45)/.55)
  previous = getattr(state, '_timing_lag', 0.) if getattr(state, '_timing_side', None) == side else 0.
  state._timing_side = side
  tau = seconds if mode == 'damped' else .5*seconds
  state._timing_lag = previous + .01/(tau+.01)*(aim-previous)
  return lead + side*weight*max(-limit, min(limit, room, state._timing_lag))


def with_sensor(cd, mode, count, profile):
  run = adaptive(cd, mode, profile, count, correction=feedback)

  def trial(state, mf, cs, action, usable):
    state._observed_frame = mf
    state._observed_wheel = float(getattr(cs, 'steeringAngleDeg', math.nan))
    value = run(state, mf, cs, action, usable)
    if mode in SMALL and (state._timing_clear < 100 or getattr(state, '_ant_entry', None) is None):
      state._over = 0
    return value
  return trial
