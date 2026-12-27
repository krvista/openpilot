"""Offline trials only. Patches require isolated replay processes, never a running vehicle controller."""
from contextlib import ExitStack, contextmanager
from unittest.mock import patch

from tools.i6nv3_bench.phase241_grip import quiet_gap
from tools.i6nv3_bench.phase273_relief import REPLAY, study


def early(original, limits, frames, max_wheel, max_gap, follow=False):
  """Test the existing early-return path after consecutive low-effort samples."""
  def run(self, apply_steer_req, apply_torque, set_speed_in_units, accel, stopping, hud_control, CS, CC):
    args = (self, apply_steer_req, apply_torque, set_speed_in_units, accel, stopping, hud_control, CS, CC)
    if self.p145_kind is not None:
      return original(*args)
    car = CS.out
    target = CC.actuators.steeringAngleDeg
    wheel = car.steeringAngleDeg
    clear = (self.angle_passive_active and CC.latActive and car.canValid and 20 <= car.vEgoRaw * 3.6 < 30 and
             not (self.driver_pressed or self.lc_on or CC.leftBlinker or CC.rightBlinker or car.leftBlinker or
                  car.rightBlinker or self.rain_active or self.rain_w or self.parking_mode_active or self.low_speed_cam_latched or
                  getattr(CS, 'tx_rejected', False) or car.steeringPressed) and abs(car.steeringTorque) < 60)
    same = wheel * target > 0 and abs(wheel) <= max_wheel and abs(target - wheel) <= max_gap
    self.bench_quiet = getattr(self, 'bench_quiet', 0) + 1 if clear and same else 0
    if follow:
      # Start only when the wheel is unwinding away from the requested bend.
      # Recheck opposite effort every tick and never transfer across a sign change.
      moving = wheel * car.steeringRateDeg < 0 and abs(target) > abs(wheel)
      eligible = clear and same and moving and abs(target) <= max_wheel and abs(car.steeringTorque) < 40
      self.bench_away = getattr(self, 'bench_away', 0) + 1 if eligible else 0
      keep = (getattr(self, 'bench_follow', False) and clear and wheel * target > 0 and
              abs(target) > abs(wheel) and abs(target-wheel) <= max_gap + 5)
      self.bench_follow = keep or self.bench_away >= frames
      self.bench_quiet = frames if self.bench_follow else 0
    if self.bench_quiet >= frames:
      with patch.object(limits, 'ANGLE_PASSIVE_EARLY_MIN_KPH', 20.):
        return original(*args)
    return original(*args)
  return run


@contextmanager
def experiment(mode, chain):
  from opendbc.car.hyundai.carcontroller import CarController
  from opendbc.car.hyundai.values import CarControllerParams as P
  profiles = {'short': (4, 40, 20), 'settled': (10, 40, 20), 'wide': (4, 70, 20), 'near': (4, 40, 10),
              'follow': (3, 45, 22, True), 'coast': (2, 70, 15, True)}
  with ExitStack() as stack:
    for name in mode.split('+'):
      if name in profiles:
        stack.enter_context(patch.object(CarController, 'create_canfd_msgs', early(CarController.create_canfd_msgs, P, *profiles[name])))
      elif name in ('continuity', 'compact'):
        from tools.i6nv3_bench.phase252_return import continuity
        stack.enter_context(patch.object(CarController, '_press_floor', continuity(CarController._press_floor, name == 'compact')))
      elif name in ('unwind', 'rapid', 'easing', 'centered'):
        from tools.i6nv3_bench.phase252_return import unwind
        fn = unwind(CarController.create_canfd_msgs, P, name in ('rapid', 'easing'), name == 'easing', name == 'centered')
        stack.enter_context(patch.object(CarController, 'create_canfd_msgs', fn))
      elif name == 'rising':
        stack.enter_context(patch.object(CarController, '_press_floor', rising(CarController._press_floor)))
      elif name in ('ramp', 'yield', 'both', 'soft'):
        fn = effort_trial(CarController._press_floor, name != 'yield', name != 'ramp', name == 'soft')
        stack.enter_context(patch.object(CarController, '_press_floor', fn))
      elif name in REPLAY:
        stack.enter_context(study(name))
      elif name in ('entry', 'upslope'):
        from tools.i6nv3_bench.phase267_entry import trim
        _, cd, _ = chain.rc.load_e184().mk_controls()
        stack.enter_context(patch.object(cd.Controls, '_anticipate', trim(cd, name)))
      elif name in ("isolated", "contact", "tapered"):
        from tools.i6nv3_bench.phase251_blend import isolated
        _, cd, _ = chain.rc.load_e184().mk_controls()
        method = isolated(cd, contact=name in ("contact", "tapered"), taper=name == "tapered")
        stack.enter_context(patch.object(cd.Controls, "_anticipate", method))
      elif name in ("blend", "smooth"):
        from tools.i6nv3_bench.phase248_timing import PROFILES
        _, cd, _ = chain.rc.load_e184().mk_controls()
        stack.enter_context(patch.multiple(cd, **PROFILES[name]))
      elif name == 'quiet':
        cls = type(chain.rc.load_e184().mk_controls()[0])
        stack.enter_context(patch.object(cls, '_hand_lane_gap', quiet_gap(cls._hand_lane_gap)))
      elif name == 'broad':
        stack.enter_context(patch.object(P, 'ANGLE_PASSIVE_EARLY_MIN_KPH', 20.))
      else:
        raise ValueError(name)
    yield


def effort_trial(original, assist, yield_to_hand, soft=False):
  """Test bounded changes to ramp continuity in replay. Keep angle and activation unchanged."""
  def run(self, CS, lat_on, gain_tx, bus_tx, base_act, gate, blink, grip, hb, hand, tqa, req, wheel, s2, gov_can,
          meas, v_kph, wire_active):
    result = original(self, CS, lat_on, gain_tx, bus_tx, base_act, gate, blink, grip, hb, hand, tqa, req, wheel,
                      s2, gov_can, meas, v_kph, wire_active)
    gain, bus, active = result
    prev = getattr(self, 'bench_previous', None)
    self.bench_previous = None
    self.bench_lane = 25 if blink else max(0, getattr(self, 'bench_lane', 0)-1)
    if soft and self.bench_lane:
      return result
    if not (lat_on and base_act and gate and active and not blink and CS.out.canValid and gain is not None and
            s2 is not None and not self.rain_active and not self.rain_w and not self.parking_mode_active and
            not self.low_speed_cam_latched and not getattr(CS, 'tx_rejected', False) and 20 <= v_kph < 110):
      return result
    self.bench_previous = gain
    torque = CS.out.steeringTorque
    if yield_to_hand and abs(torque) >= 180 and torque * (bus-wheel) < 0 and torque * (bus-s2) < 0:
      if soft:
        if prev is None or gain <= prev or abs(torque) < 200:
          return result
        return max(prev, gain-.016), bus, active
      return max(0., gain - min(.04, .0005 * (abs(torque)-179))), bus, active
    if soft and (abs(torque) > 30 or not 20 <= v_kph <= 60 or self.pf_on or abs(wheel-s2) > 1):
      return result
    if (assist and not (grip or hb or hand or self.driver_pressed or CS.out.steeringPressed) and prev is not None and
        .04 <= gain < .24 and gain > prev and abs(torque) < 60 and req * wheel > 0 and abs(req) > abs(wheel) and
        (bus-wheel) * req > 0 and (bus-s2) * req > 0 and max(abs(bus-wheel), abs(bus-s2)) <= 3):
      return max(gain, min(.24, gain + .012, prev + .032)), bus, active
    return result
  return run


def rising(original):
  """Offline only. Compare a small head start during an already rising output, never activate a passive message."""
  def run(self, CS, lat_on, gain_tx, bus_tx, base_act, gate, blink, grip, hb, hand, tqa, req, wheel, s2, gov_can,
          meas, v_kph, wire_active):
    result = original(self, CS, lat_on, gain_tx, bus_tx, base_act, gate, blink, grip, hb, hand, tqa, req, wheel,
                      s2, gov_can, meas, v_kph, wire_active)
    gain, bus, active = result
    last = getattr(self, 'bench_rising', None)
    self.bench_rising = None
    if not (lat_on and base_act and gate and active and CS.out.canValid and s2 is not None and gain is not None and
            20 <= v_kph < 60 and not (self.rain_active or self.rain_w or self.parking_mode_active or self.low_speed_cam_latched or
            self.pf_on or blink or grip or hb or hand or self.driver_pressed or CS.out.steeringPressed or
            getattr(CS, 'tx_rejected', False)) and abs(CS.out.steeringTorque) < 40 and abs(wheel-s2) <= 1 and
            req * wheel > 0 and abs(req) > abs(wheel) and (bus-wheel)*req > 0 and (bus-s2)*req > 0 and
            max(abs(bus-wheel), abs(bus-s2)) <= 6 and 0 < gain < .4):
      return result
    self.bench_rising = (gain, gain)
    if last is None or gain <= last[0]:
      return result
    candidate = max(gain, min(last[1]+.028, gain+.024, 1.25*gain, .4))
    self.bench_rising = (gain, candidate)
    return candidate, bus, active
  return run
