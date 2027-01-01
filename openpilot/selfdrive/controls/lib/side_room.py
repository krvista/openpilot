"""i6n Phase 332: a little more room beside a vehicle in the next lane that is being passed.

The lane-centre term (controlsd _lane_center) brings the car to a place in the lane: LANE_CENTER_BIAS_M from its centre.
SideRoom moves that place, nothing else: up to SIDE_ROOM_MAX_M away from a vehicle on ONE side, from some seconds before
the car is beside it until it is behind. It is a place and not a steering add: as far as the model's plan already goes
there by itself, the term has nothing left to add, and where the model moves further the release of Phase 83 lets it.

card.py: summary() of the factory unit's object list (opendbc hyundai front_objects.py) -> carStateSP.sideVeh*.
controlsd: SideRoom.step() every control step.
Signs here: y and the returned shift + = right (as the model); the object list + = left."""
import math

SIDE_ROOM_MAX_M = 0.10
SIDE_ROOM_GAP_CAR_M = (1.2, 1.6)        # gap between the bodies with the car in the lane centre: full .. no shift
SIDE_ROOM_GAP_TRUCK_M = (1.5, 1.9)
SIDE_ROOM_LINE_M = 0.40                 # kept between the tyre and the line on the other side
SIDE_ROOM_SPEED_KPH = (50.0, 60.0)
SIDE_ROOM_K = (5e-4, 1e-3)              # 1/m: full on straight road, none in a bend
SIDE_ROOM_AHEAD_S = (5.0, 8.0)          # begins this long before the car is beside it, ends beyond the second ...
SIDE_ROOM_NEAR_M = (6.0, 10.0)          # ... or this close behind it
SIDE_ROOM_FAR_M = (50.0, 65.0)
SIDE_ROOM_CLOSING = 0.5                 # m/s: begins only for a vehicle that is slower than the car
SIDE_ROOM_MAX_S = 20.0                  # longer beside it is not passing: back, and not again for this vehicle
SIDE_ROOM_RATE = 0.05                   # m/s, out
SIDE_ROOM_BACK = 0.06                   # m/s, back
SIDE_ROOM_DROP = 0.10                   # m/s, back when something on the other side or a hand ends it
SIDE_ROOM_LEVEL_DOWN = 0.02             # m/s: the next vehicle on that side, or one bad reading, asks for less
SIDE_ROOM_GONE_S = 0.5
SIDE_ROOM_BLOCK_HOLD_S = 1.0
SIDE_ROOM_HALF_M = 0.94                 # half the car's body

VEH_LEFT, VEH_RIGHT, TRUCK_LEFT, TRUCK_RIGHT, BLOCK_LEFT, BLOCK_RIGHT, LIST_OK, BEGIN = (1 << i for i in range(8))

_LAT_M = (1.9, 4.8)                     # lateral of the centre of a vehicle in the next lane
_BLOCK_LAT_M = (1.2, 6.0)               # anything here keeps the car from moving toward it
_BLOCK_NEAR_M, _BLOCK_AHEAD_S, _BLOCK_FAR_M = 25.0, 5.0, 80.0
_MIN_SPEED = 4.0                        # m/s: moves our way (not oncoming, not standing)


def summary(objects, v: float):
  """(flags, left distance, left near edge, right distance, right near edge) in m; the edges are distances from the car's
  centre line to the vehicle's near side. objects: front_objects.FrontObjects.objects(); None = no list."""
  if objects is None or not math.isfinite(v):
    return 0, 0.0, 0.0, 0.0, 0.0
  flags, best = LIST_OK, [None, None]
  for typ, dist, lat, v_rel, width in objects:
    i, a = (0, lat) if lat > 0.0 else (1, -lat)
    t = dist / -v_rel if v_rel < -0.3 else math.inf
    if _BLOCK_LAT_M[0] < a < _BLOCK_LAT_M[1] and (dist < _BLOCK_NEAR_M or (t < _BLOCK_AHEAD_S and dist < _BLOCK_FAR_M)):
      flags |= BLOCK_RIGHT if i else BLOCK_LEFT
    if typ in (1, 2) and _LAT_M[0] < a < _LAT_M[1] and v + v_rel > _MIN_SPEED:
      if v_rel < -SIDE_ROOM_CLOSING and (dist < SIDE_ROOM_NEAR_M[0] or (t < SIDE_ROOM_AHEAD_S[0] and dist < SIDE_ROOM_FAR_M[0])):
        flags |= BEGIN                  # (only read with a vehicle on one side)
      t = 0.0 if dist < SIDE_ROOM_NEAR_M[1] else t
      if t < SIDE_ROOM_AHEAD_S[1] and dist < SIDE_ROOM_FAR_M[1] and (best[i] is None or (t, dist) < best[i][:2]):
        best[i] = (t, dist, a - 0.5 * width, typ == 1)
  out = []
  for i, b in enumerate(best):
    if b is not None:
      flags |= (VEH_RIGHT if i else VEH_LEFT) | ((TRUCK_RIGHT if i else TRUCK_LEFT) if b[3] else 0)
    out += [b[1], b[2]] if b is not None else [0.0, 0.0]
  return (flags, *out)


def _ramp(x, band):
  """1 at band[0] and below, 0 at band[1] and above"""
  return min(max((band[1] - x) / (band[1] - band[0]), 0.0), 1.0)


class SideRoom:
  __slots__ = ("s", "side", "level", "gone", "block", "since", "time")

  def __init__(self):
    self.s = 0.0                        # the shift, m, + = right
    self.side = 0                       # the vehicle's side: -1 left, +1 right, 0 none
    self.level = 0.0                    # the shift asked for by the gap, followed at SIDE_ROOM_RATE / SIDE_ROOM_LEVEL_DOWN
    self.time = 0.0                     # s since it began
    self.gone = 0.0
    self.since = math.inf               # s since the last shift
    self.block = [math.inf, math.inf]   # s since something was last seen on the left / right

  def step(self, dt, flags, left, right, bs_left, bs_right, v, k, lane_at, usable):
    """One control step; returns the shift. left / right = (distance, near edge); k = the larger of the curvature now and
    ahead; lane_at(x) = (lane centre y at x, smaller of the lane widths at the car and at x) or None; usable False = a
    blinker, a lane change, a hand on the wheel, rain, lateral off."""
    for i, on in enumerate((bs_left or flags & BLOCK_LEFT, bs_right or flags & BLOCK_RIGHT)):
      self.block[i] = 0.0 if on else self.block[i] + dt
    target, drop = 0.0, True
    veh = (bool(flags & VEH_LEFT), bool(flags & VEH_RIGHT))
    if self.side == 0 and veh[0] != veh[1] and flags & BEGIN and usable:
      self.side, self.level, self.gone, self.time = (-1 if veh[0] else 1), 0.0, 0.0, 0.0
    self.time += dt
    if self.side and usable and flags & LIST_OK and math.isfinite(v) and math.isfinite(k):
      i = 0 if self.side < 0 else 1
      if self.block[1 - i] >= SIDE_ROOM_BLOCK_HOLD_S:
        drop = False
        self.gone = 0.0 if veh[i] or (bs_right if i else bs_left) else self.gone + dt
        if self.gone < SIDE_ROOM_GONE_S and self.time < SIDE_ROOM_MAX_S:
          x, edge = (right if i else left) if veh[i] else (0.0, 0.0)
          lane = lane_at(x)
          if lane is not None and math.isfinite(lane[0]) and math.isfinite(lane[1]):
            if veh[i]:
              gap = edge - self.side * lane[0] - SIDE_ROOM_HALF_M
              band = SIDE_ROOM_GAP_TRUCK_M if flags & (TRUCK_RIGHT if i else TRUCK_LEFT) else SIDE_ROOM_GAP_CAR_M
              if math.isfinite(gap):
                self.level += min(max(SIDE_ROOM_MAX_M * _ramp(gap, band) - self.level, -SIDE_ROOM_LEVEL_DOWN * dt), SIDE_ROOM_RATE * dt)
            room = max(0.5 * lane[1] - SIDE_ROOM_HALF_M - SIDE_ROOM_LINE_M, 0.0)
            target = -self.side * min(self.level, room) * _ramp(abs(k), SIDE_ROOM_K) * (1.0 - _ramp(v * 3.6, SIDE_ROOM_SPEED_KPH))
    out = abs(target) > abs(self.s) and target * self.s >= 0.0
    step = dt * (SIDE_ROOM_RATE if out else SIDE_ROOM_DROP if drop else SIDE_ROOM_BACK)
    self.s += min(max(target - self.s, -step), step)
    if self.s == 0.0 and target == 0.0 and (self.gone >= SIDE_ROOM_GONE_S or (drop and (self.time < SIDE_ROOM_MAX_S or not veh[0 if self.side < 0 else 1]))):
      self.side, self.level = 0, 0.0
    self.since = 0.0 if self.s != 0.0 else self.since + dt
    return self.s
