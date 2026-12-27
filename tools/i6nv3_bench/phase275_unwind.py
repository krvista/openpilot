"""Offline study of a receding exit lead. Do not inject these outputs on a vehicle."""
import math
from contextlib import contextmanager
from unittest.mock import patch

CONFIRMED = ('confirmed_angle', 'confirmed_gain', 'recover', 'persistent')
OPTIONS = ('ease', 'rejoin', 'holdback', 'plateau', 'flat_gain', *CONFIRMED)


def reposition(mode, wheel, second, angle, target, slope, lead, previous, limit):
  """Move only towards both sensors on a reversal of demand. Angles in degrees."""
  if not all(math.isfinite(x) for x in (wheel, second, angle, target, slope, lead, previous, limit)):
    return angle
  if min(abs(wheel), abs(second)) < 8. or wheel*second <= 0 or target*wheel <= 0 or abs(second-wheel) > .6:
    return angle
  side = math.copysign(1., wheel)
  gap = min((wheel-angle)*side, (second-angle)*side)
  if mode in ('plateau', 'flat_gain'):
    if (gap < .35 or lead < .5 or abs(slope) > .05 or side*(angle-previous) < .05
        or min(side*(target-wheel), side*(target-second)) < .2):
      return angle
  elif mode == 'recover':
    # No reversal of the actual output, even if the smoothed command still lags.
    if gap < .15 or lead < .25 or side*(angle-previous) < .05 or side*(target-angle) < .2 or side*slope < -.05:
      return angle
  elif mode in ('ease', 'rejoin'):
    if gap < .15 or lead < .25 or side*(target-angle) < .2 or side*slope < .15:
      return angle
  else:
    raise ValueError(mode)
  if mode == 'rejoin' and (min(side*(target-wheel), side*(target-second)) < .2 or side*(angle-previous) < .05):
    return angle
  candidate = round(angle*10 + side)*.1
  if abs(candidate-previous) > limit+1e-7:
    return angle
  return candidate


@contextmanager
def unwind_trial(mode):
  from opendbc.car.hyundai.carcontroller import CarController
  original = CarController._hand_lane_gap_wire
  create = CarController.create_canfd_msgs
  raw = None

  def observe(self, *args, **kwargs):
    # The smoothed release target may still be flat when the current command is already tightening.
    nonlocal raw
    previous = raw
    cc = kwargs['CC'] if 'CC' in kwargs else args[-1]
    raw = float(cc.actuators.steeringAngleDeg)
    try:
      return create(self, *args, **kwargs)
    finally:
      raw = previous

  def trial(self, CS, gain, bus, tx, wire, faded, tq, wheel, s2, gov, grip, blink, floor, active):
    gain, bus = original(self, CS, gain, bus, tx, wire, faded, tq, wheel, s2, gov, grip, blink, floor, active)
    # The offline counter belongs to the simulated controller, so a fork gets the same prefix.
    if mode == 'persistent':
      last, streak = getattr(self, '_bench_return_streak', (-2, 0))
      self._bench_return_streak = (self.frame, 0)
    q = self.lgl_req
    if (not active or gov is None or gain is None or gain <= 0 or floor or blink or grip or not abs(tq) < 60 or s2 is None
        or self.driver_pressed or CS.out.steeringPressed or self.rain_active or self.rain_w or self.parking_mode_active
        or hasattr(self, 'hlg_blink') or getattr(CS, 'tx_rejected', False) or not self.lgl_go or not self.lgl_did
        or not 15. <= CS.out.vEgoRaw*3.6 < 60. or not q or len(q) < 4):
      return gain, bus
    target = q[-1]
    slope = q[-1]-q[-4]
    if mode == 'holdback':
      # Reduce a pull towards straight when it already goes beyond the driver's present wheel and the returning request.
      if (min(abs(wheel), abs(s2)) >= 8. and target*wheel > 0. and abs(wheel-s2) <= .6 and gain > .4 and self.lgl_lead >= .25
          and math.copysign(1., wheel)*slope > .15 and (wheel-bus)*wheel > 0. and (s2-bus)*s2 > 0.):
        gain -= .004
      return gain, bus
    step, cap, prev = gov
    if mode in CONFIRMED and (raw is None or not math.isfinite(raw) or math.copysign(1., target)*(raw-target) < .1):
      return gain, bus
    if mode == 'persistent':
      streak = streak + 1 if self.frame == last+1 else 1
      self._bench_return_streak = (self.frame, streak)
      if streak < 3:
        return gain, bus
    output = reposition('plateau' if mode in ('confirmed_angle', 'confirmed_gain', 'persistent') else mode, wheel, s2, bus, target, slope,
                        self.lgl_lead, prev*.1, step*.1)
    if mode in ('flat_gain', 'confirmed_gain'):
      return (gain-.004 if gain >= .4 and output != bus else gain), bus
    return gain, output if abs(output) <= cap*.1 else bus

  with patch.object(CarController, '_hand_lane_gap_wire', trial):
    if mode in CONFIRMED:
      with patch.object(CarController, 'create_canfd_msgs', observe):
        yield
    else:
      yield
