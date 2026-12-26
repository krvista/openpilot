"""Offline low-speed trial. Re-evaluate the existing early path on a quiet unwind, with hysteresis."""
from unittest.mock import patch


def unwind(original, limits, rapid=False, falling=False, centered=False):
  def run(self, apply_steer_req, apply_torque, set_speed_in_units, accel, stopping, hud_control, CS, CC):
    args = (self, apply_steer_req, apply_torque, set_speed_in_units, accel, stopping, hud_control, CS, CC)
    if self.p145_kind is not None:
      return original(*args)
    car = CS.out
    target, wheel = CC.actuators.steeringAngleDeg, car.steeringAngleDeg
    effort = abs(car.steeringTorque)
    last = getattr(self, '_effort255', 0)
    self._effort255 = effort
    easing = falling and self.fr_quiet >= 2 and effort < 90 and effort < last
    settled = centered and self.fr_quiet >= 25 and abs(wheel) < 5 and abs(target) <= 30
    quiet = (car.canValid and CC.latActive and self.angle_passive_active and (28 if rapid else 25) <= car.vEgoRaw * 3.6 < 30 and
             not (self.driver_pressed or car.steeringPressed or self.lc_on or car.leftBlinker or car.rightBlinker or
                  CC.leftBlinker or CC.rightBlinker or self.rain_w or self.rain_active or self.parking_mode_active or
                  self.low_speed_cam_latched or getattr(CS, 'tx_rejected', False)) and (effort < 60 or easing or (settled and effort < 90)))
    aligned = target * wheel > 0 and abs(wheel) < abs(target) <= 75 and abs(target-wheel) <= (24 if settled else 22)
    away = quiet and aligned and wheel * car.steeringRateDeg < 0 and (effort < 40 or easing)
    self._away252 = getattr(self, '_away252', 0) + 1 if away else 0
    keep = (getattr(self, '_hold252', False) and quiet and target*wheel > 0 and abs(target) > abs(wheel)
            and abs(target-wheel) <= (27 if rapid else 24))
    if centered:
      self._hold252 = settled and (keep or self._away252 >= 3)
    else:
      self._hold252 = keep or (away and easing) or self._away252 >= (3 if rapid else 5)
    if self._hold252:
      with patch.object(limits, 'ANGLE_PASSIVE_EARLY_MIN_KPH', 25.):
        return original(*args)
    return original(*args)
  return run


def continuity(original, short=False):
  """Bench only. Taper an already rising ramp by agreement of the two measured angles and command."""
  def run(self, CS, lat_on, gain_tx, bus_tx, base_act, gate, blink, grip, hb, hand, tqa, req, wheel, s2, gov_can,
          meas, v_kph, wire_active):
    result = original(self, CS, lat_on, gain_tx, bus_tx, base_act, gate, blink, grip, hb, hand, tqa, req, wheel,
                      s2, gov_can, meas, v_kph, wire_active)
    gain, bus, active = result
    prev = getattr(self, '_ramp252', None)
    self._ramp252 = None
    if not (lat_on and active and base_act and gate and CS.out.canValid and 20 <= v_kph < 40 and
            not (self.rain_active or self.rain_w or self.parking_mode_active or self.low_speed_cam_latched or self.pf_on or
                 blink or grip or hb or hand or self.driver_pressed or CS.out.steeringPressed or getattr(CS, 'tx_rejected', False))
            and abs(CS.out.steeringTorque) < 40 and s2 is not None and abs(wheel-s2) <= 1. and
            gain is not None and 0 < gain < .4 and req*wheel > 0 and abs(req) > abs(wheel) and
            (bus-wheel)*req > 0 and (bus-s2)*req > 0):
      return result
    gap = max(abs(bus-wheel), abs(bus-s2))
    self._ramp252 = (gain, gain)
    if prev is None or gain <= prev[0] or gap >= 8:
      return result
    weight = min(1., (8-gap)/3.)
    if short:
      # Spend the extra gain only in the first part of the existing ramp.
      # Fully converge at 0.24, before the large angle gaps of a fast unwind.
      boost = min(.044, gain*.3, max(0., .24-gain)*.6)
    else:
      boost = min(.032, gain*.25, .4-gain)
    candidate = max(gain, min(prev[1]+.028, gain + weight*boost))
    self._ramp252 = (gain, candidate)
    return candidate, bus, active
  return run
