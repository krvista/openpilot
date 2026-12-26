"""Offline only. Test smaller entry leads without a second controller or filter history."""
import math

from tools.i6nv3_bench.phase251_blend import eligible


def smooth(u):
  x = max(0., min(1., u))
  return x * x * (3. - 2. * x)


def reduction(mode, speed, entry, action, lead, first):
  """Return the fraction to trim from the filtered lead. No changes to the pole states."""
  if entry is None or not all(math.isfinite(x) for x in (*entry, speed, action, lead, first)):
    return 0.
  sign, peak, shape = entry
  if not 60./3.6 < speed < 110./3.6 or peak <= 0. or sign * lead <= 0. or shape <= 0. or action * sign < -.1 * peak:
    return 0.
  v = speed * 3.6
  room = smooth(min((v-60.)/10., (110.-v)/20.))
  load = smooth((peak*speed**2-.45)/.45)
  if mode == 'entry':
    return .10 * room * load
  if mode == 'upslope':
    # Finish before the lead peaks. Exclude the unwinding side of an S.
    return .16 * room * load * smooth(sign * (first-lead) / (.045*peak))
  raise ValueError(mode)


def trim(cd, mode):
  original = cd.Controls._anticipate

  def trial(self, mf, cs, k_action, usable_ctx):
    lead = original(self, mf, cs, k_action, usable_ctx)
    if hasattr(self, 'sm') and self.get_hand_flags(self.sm) & (cd.HAND_PRESS | cd.HAND_ON):
      self._trial_quiet = 0
      return lead
    if not eligible(self, cs, mf, usable_ctx, 60, contact=True, taper=True) or self._ant_hold:
      return lead
    cut = reduction(mode, cs.vEgo, getattr(self, '_ant_entry', None), k_action, lead, self._ant_lp1)
    if cut:
      self._ant_add_deg *= 1.-cut
      return lead * (1.-cut)
    return lead
  return trial
