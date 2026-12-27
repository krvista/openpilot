"""Offline-only, transient gain studies. The production controller never imports this module."""
import math
from contextlib import contextmanager
from unittest.mock import patch

HIGH = ('preview', 'brake', 'build', 'crest')
REPLAY = (*HIGH, 'guarded', 'decline')
LOW = ('return', 'coast', 'settle')


def cut_counts(mode, kph, wheel, second, angle, gain, lead, target, change, add, firm, peak=0.):
  """Causal inputs only. A positive answer reduces the magnitude of the outgoing gain."""
  if not all(math.isfinite(x) for x in (kph, wheel, second, angle, gain, lead, target, change, add, firm, peak)):
    return 0
  if abs(second-wheel) > .6 or not .3 <= gain <= 1.:
    return 0
  if mode in REPLAY:
    # During entry, trim a pull in the lead direction, or release a pull opposing it.
    if not (70. <= kph < 103. and firm >= .35 and abs(add) >= .15 and (mode == 'decline' or gain >= .98)):
      return 0
    side = math.copysign(1., add) * (-1 if mode == 'brake' else 1)
    gap = min((angle-wheel)*side, (angle-second)*side)
    if not .1 <= gap <= 1.5:
      return 0
    if mode in ('build', 'crest'):
      # Use the existing hand-cap peak, without editing it. Ignore declines and non-saturated gain.
      if abs(abs(add)-peak) > 1e-6 or gain < 1.-1e-6:
        return 0
      return 2 if mode == 'build' or firm >= .7 else 1
    return 1
  if not (15. <= kph < 60. and abs(wheel) >= 8. and target*wheel > 0. and second*wheel > 0.):
    return 0
  sign = math.copysign(1., target)
  need = min((target-wheel)*sign, (target-second)*sign)
  unwind = min((wheel-angle)*sign, (second-angle)*sign)
  if mode == 'return':
    return 2 if lead > 0. and need > 0. and change*sign > .1 and unwind >= .1 else 0
  if mode == 'coast':
    return 1 if need > .1 and unwind >= .1 else 0
  if mode == 'settle':
    # Near a settled request, reduce the pull if the wheel is about to pass the target.
    return 2 if abs(change) < .05 and -.2 <= need <= 2. and unwind < -.2 and gain > .9 else 0
  raise ValueError(mode)


def relief(original, mode, *, synthetic=False):
  def trial(self, CS, gain, bus, tx, wire, faded, tq, wheel, s2, gov, grip, blink, floor, active):
    gain, bus = original(self, CS, gain, bus, tx, wire, faded, tq, wheel, s2, gov, grip, blink, floor, active)
    if mode == 'decline':
      # Only an observed, consecutive decrease is usable. No future packet is inspected.
      frame, previous = getattr(self, '_bench_gain_history', (-2, None))
      self._bench_gain_history = (self.frame, gain if active else None)
      if frame+1 != self.frame or previous is None or gain is None or not previous-gain >= .004-1e-6:
        return gain, bus
    if mode == 'guarded':
      remaining = getattr(self, '_bench_guard', 0)
      if blink or grip or floor or CS.out.steeringPressed or self.driver_pressed or not abs(tq) < 60:
        remaining = 50
      if remaining:
        self._bench_guard = remaining-1
        return gain, bus
    if (gain is None or s2 is None or gov is None or not active or floor or blink or grip or self.driver_pressed
        or CS.out.steeringPressed or not abs(tq) < 60 or hasattr(self, 'hlg_blink') or self.rain_active or self.rain_w
        or not (synthetic or CS.out.canValid) or self.parking_mode_active or getattr(CS, 'tx_rejected', False)):
      return gain, bus
    q = self.lgl_req
    if mode in LOW and not (self.lgl_go and self.lgl_did and q and len(q) >= 4):
      return gain, bus
    target, change = (q[-1], q[-1]-q[-4]) if q and len(q) >= 4 else (0., 0.)
    cut = cut_counts(mode, CS.out.vEgoRaw*3.6, wheel, s2, bus, gain, self.lgl_lead, target, change,
                     float(getattr(self._cc_sp, 'cornerAheadAddDeg', 0.)), float(getattr(self._cc_sp, 'cornerAhead', 0.)), self.ant_add_peak)
    return (gain-.004*cut if cut else gain), bus
  return trial


@contextmanager
def study(mode, *, synthetic=False):
  from opendbc.car.hyundai.carcontroller import CarController
  with patch.object(CarController, '_hand_lane_gap_wire', relief(CarController._hand_lane_gap_wire, mode, synthetic=synthetic)):
    yield
