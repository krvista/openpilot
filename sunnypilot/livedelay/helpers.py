"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import numpy as np

from openpilot.common.params import Params


# Extra lateral look-ahead for the driving model only (its action time / lateral_control_params), on top of the
# lateral delay. Controls keep the plain delay. WK2 drivelog 8f-94 (1af62ef): on straights the car weaves at ~0.18 Hz
# (+/-0.2 deg, +/-3-4 cm) on every build since 23cf66e; at that frequency the loop from the controls' request to the
# steering-angle lateral accel delivers 0.65-0.9 of it with 0.37-0.73 s effective lag, vs 0.27-0.31 s learned by
# lagd, worse at 49-65 km/h. A linear loop model puts the weave 10-17% lower with 0.1-0.2 s more model look-ahead.
# Experiment: compare the 0.1-0.3 Hz lane-offset / angle power on straights and curve entry timing before vs after.
#
# Result, routes 98-9b (2bc0b86) vs 8f-94: at 65-85 km/h the 0.15-0.4 Hz weave fell (lane offset 2.06 -> 1.66 cm,
# angle 0.23 -> 0.165 deg) and the car answers the road's curvature 80-140 ms earlier below 85 km/h. Above 85 km/h
# the response to the road did not move (580 ms both), the weave gained little (-10%) and the model's request got
# noisier with the longer look-ahead (0.4-1 Hz +21%, 1-3 Hz +32%; steering angle +30% / +44%). So the lead fades
# out between 80 and 95 km/h.
#
# Below 63 km/h the torque rate limit (3 units / 20 ms, panda) holds the car back in curve transients. Replay of
# 7e-94 through a plant fitted per speed band, with only the model plan as look-ahead (curve lat-accel error rms at
# lead 0 / 0.12 / 0.24 / 0.40 s): 48-56 km/h 0.149 / 0.141 / 0.135 / 0.130, 56-63 km/h 0.190 / 0.186 / 0.181 / 0.173,
# 63-95 km/h flat (0.083-0.098 at every lead). Gains, D, jerk feedforward and pre-ramping did nothing there. So
# 0.24 s below 56 km/h was tried (2004f4b) and taken back: drivelog 9c-a1 (0ad57fed3) had a self-excited 0.5 Hz weave
# at 55 km/h with lead 0.24 (model request 6x the lane-line curvature, 1.4 deg at the wheel), against a replay-only
# gain of 3-4%. Back to 0.12 s up to 80 km/h.
#
# Turned off for the WK2 (all speeds). Same-curve comparison (GPS-matched 30 m cells, hands off, |lat accel| >= 0.4):
# with the lead (K-M) the 0.1-0.6 Hz steering swing in curves was 1.39 vs 0.89 deg without (H, I), +52%, higher in
# 69% of 86 cells, and the model's own request swung 0.130 vs 0.089 m/s^2: the longer look-ahead makes the model wind
# and unwind in curves (owner: "in corners the wheel winds and unwinds"). The straight-road gain did not hold on the
# same roads (L vs I at 66-80 km/h: ratio 1.00 over 24 cells); K's lower numbers came from one calm route.
# Per car: (speed breakpoints m/s, lead s), linear in between.
MODEL_LAT_LEAD: dict[str, tuple[list[float], list[float]]] = {}


def get_model_lat_lead(car_fingerprint: str, v_ego: float = 0.) -> float:
  """Model look-ahead (s) for this car at this speed. modeld and controls (curve exit lead) must use the same value."""
  table = MODEL_LAT_LEAD.get(str(car_fingerprint))
  if table is None:
    return 0.
  return float(np.interp(v_ego, table[0], table[1]))


def get_lat_delay(params: Params, live_lat_delay: float) -> float:
  """Lateral delay for modeld/controls/torqued. live_lat_delay is what lagd publishes (liveDelay.lateralDelay).

  Live learning on: lagd's estimate, or the cache until lagd's first message arrives (lateralDelay is 0 until then,
  lagd never publishes less than MIN_LAG). Off: the fixed steerActuatorDelay + software delay LagdToggle caches.
  This used to be the other way round (as sunnypilot master fixed): off used the learned delay, on the cache of it.
  """
  cache = float(params.get("LagdValueCache", return_default=True))
  if params.get_bool("LagdToggle"):
    return float(live_lat_delay) if live_lat_delay > 0. else cache

  return cache
