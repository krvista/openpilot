"""Offline only. Preserve the stock filter state when testing a separate blend preview."""
import math
from copy import copy
from unittest.mock import patch


def eligible(state, cs, mf, usable, minimum, contact=False, taper=False):
  speed = cs.vEgo * 3.6
  clear = usable and cs.canValid and not cs.steeringPressed and abs(cs.steeringTorque) < 60
  if contact:
    state._trial_quiet = getattr(state, '_trial_quiet', 0) + 1 if clear else 0
    quiet = state._trial_quiet >= 50
  else:
    quiet = getattr(state, '_hand_quiet', 0) >= 50 and getattr(state, '_preview_quiet', 0) >= 50
  return (usable and minimum <= speed <= (120 if taper else 110) and cs.canValid and not cs.steeringPressed and
          not getattr(cs, 'leftBlinker', False) and not getattr(cs, 'rightBlinker', False) and
          abs(cs.steeringTorque) < 60 and quiet and not getattr(state, '_rain_w_lane', 0.) and
          mf.lane_min_p >= .8 and mf.turn_desire < .05)


def isolated(cd, minimum=60, contact=False, taper=False):
  original = cd.Controls._anticipate

  def trial(self, mf, cs, k_action, usable_ctx):
    if contact and hasattr(self, 'sm') and self.get_hand_flags(self.sm) & (cd.HAND_PRESS | cd.HAND_ON):
      self._trial_quiet = 0
      self._trial251 = None
      return original(self, mf, cs, k_action, usable_ctx)
    if not eligible(self, cs, mf, usable_ctx, minimum, contact, taper):
      self._trial251 = None
      return original(self, mf, cs, k_action, usable_ctx)
    other = copy(self)
    if getattr(self, '_trial251', None) is not None:
      other._ant_lp1, other._ant_lp2 = self._trial251
    base = original(self, mf, cs, k_action, usable_ctx)
    with patch.multiple(cd, ANT_ENTRY_GAIN=.23, ANT_TAU_S=.135):
      candidate = original(other, mf, cs, k_action, usable_ctx)
    self._trial251 = other._ant_lp1, other._ant_lp2
    if math.isfinite(candidate):
      if taper:
        v = cs.vEgo * 3.6
        u = max(0., min(1., (v-minimum)/10., (120-v)/30.))
        weight = u*u*(3.-2.*u)
        self._ant_add_deg += weight * (other._ant_add_deg-self._ant_add_deg)
        return base + weight * (candidate-base)
      self._ant_add_deg = other._ant_add_deg
      return candidate
    self._trial251 = None
    return base
  return trial
