"""Offline cue candidates. Keep the commanded preview and its published angle consistent."""
import math

from tools.i6nv3_bench.phase267_entry import smooth
from tools.i6nv3_bench.phase287_adapt import adaptive
from tools.i6nv3_bench.phase292_cruise import CruisePreview

MODES = ('cue', 'outside')


def cue(state, cd, mode, seconds, speed, action, lead, weight):
  """Change only the existing lead. Do not change the nominal filters or the lower controller."""
  if mode not in MODES:
    raise ValueError(mode)
  entry = getattr(state, '_ant_entry', None)
  plan = getattr(state, '_ant_kp', None)
  if (entry is None or plan is None or len(plan) < 17 or not 75. < speed < 130. or not 0. < weight <= 1.
      or not all(math.isfinite(t) for t in (*entry, action, lead, plan[0], plan[4], plan[16]))):
    return lead
  side, peak, shape = entry
  if side not in (-1, 1) or side*lead <= 0. or peak <= 0. or shape <= 0. or side*plan[16] <= side*plan[4]:
    return lead
  v = speed/3.6
  kpd = abs(float(state.VM.calc_curvature(math.radians(1.), v, 0.)))
  if not math.isfinite(kpd) or kpd <= 0.:
    return lead
  # Start near a straight tangent, then fade as measured direction or the plan takes over.
  progress = max(abs(plan[0]), abs(action))/peak
  strength = weight*smooth(1.-progress/.45)*smooth(shape)
  if mode == 'outside':
    frame = state._mf
    preview = frame.lane_preview(v)
    fit = frame.lane_fit(.5*v)
    if preview is None or fit is None or not all(math.isfinite(t) for t in (preview[0], fit[1])):
      return lead
    # Lane centre ahead of the vehicle's tangent, in the direction of the bend.
    distance = min(side*preview[0], side*(preview[0]+.4*v*fit[1]))
    strength *= smooth((distance-.02)/.06)
  envelope = min(1., (130.-speed)/5.)
  room = max(0., envelope*min(cd.ANT_ENTRY_CAP_DEG*kpd, cd.ANT_ENTRY_GAIN*peak)-abs(lead))
  return lead + side*strength*min(.08*kpd*envelope, .2*abs(lead), room)


def method(cd, mode, count):
  return adaptive(cd, mode, CruisePreview(distance=True, rearm_ticks=50), count, correction=cue)
