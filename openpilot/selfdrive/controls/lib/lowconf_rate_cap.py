"""Phase 41: low-lane-confidence steering-RATE cap for the op-active angle path.

Finding (i6nv3 routes 0x17-0x1f, 09-15..09-17, report §23): of 162 op swings >= 4 deg in 0.5 s (lat active, no
blinker, no lane change, >= 30 km/h, driver not pressing at onset) the driver fought 21 with opposite torque; 14 of
those sat where the weaker inner lane line was below 0.3 (33 % of that band's swings vs 2 % above 0.8). All 14 were
the MODEL plan re-centring on a merged/split lane (half had a > 0.3 m lane-width change in 2 s) and op followed it.
Nothing in the logs separates them from the 23 legitimate swings in the same band (lane-width change, plan shift,
speed, request rate, swing toward the weaker line — all overlap), and the two existing guards do not reach them:
the 6g confidence blend mixes per 100 Hz frame so a 0.3 confidence passes the plan within a few frames, and the
39-2 dropout latch needs < 0.15 for 0.3 s at >= 40 km/h (0 of the 162 swings qualified).

Policy, not a discriminator: while the weaker inner line is below LOWCONF_LANE_MIN and the driver is not holding
the wheel, the commanded curvature may change no faster than LOWCONF_CAP_DPS of steering angle per second. A wrong
re-centring becomes a slow drift the driver can veto instead of a snatch; a legitimate corner in the same band
arrives ~0.5-1 s later (the driver was already adding torque in 13 of those 23). Exposure on the 7 routes: 6.8 %
of active >= 30 km/h time is in the band hands-off; a 6 deg/s cap withholds > 2 deg for 0.24 min in 68 min.
Release: when the gate drops the cap ramps from LOWCONF_CAP_DPS to LOWCONF_RELEASE_DPS over LOWCONF_RELEASE_S so
the plan the cap held back cannot land as one step (the snatch, delayed). A driver press, blinker or lane change
lifts the cap at once (the driver has the wheel; the anchor logic in the car controller takes over).
Adoption criteria (§23): opposite-torque grabs after low-confidence swings down >= 50 % per hour; same-direction
assists in the band up no more than 30 %. Kill: LOWCONF_CAP_DPS = 0.0.
"""
import math

# UNVERIFIED judgment values (report §24): none of the four was fitted. Replaying the exact gate+ramp over the 7-route
# corpus defuses 7 of the 21 driver-fought swings (the yank mostly lands as the lines COME BACK, lane_min ~0.31 at the
# swing, after the instantaneous gate has dropped) while slowing 15 legitimate swings; exit hysteresis to 0.5-0.6 or a
# 2-3 s release only reach 9/24, a 4 deg/s cap 12/24. Adoption is decided on-road by the §23 criteria, not by these.
LOWCONF_CAP_DPS = 6.0          # steering-angle rate cap while gated (deg/s); 0.0 = off
# Phase 57 (report §59): the cap must limit its OWN output. controlsd passes prev_k = the previous frame's final command,
# which is the 6h-1 low-pass output; the low-pass only moves alpha = dt/(tau+dt) = 6-11 % of the way per frame, so the
# cap re-anchored to it every frame and the effective rate was alpha * cap = 0.4-0.7 deg/s instead of 6 (Namsan S-bends:
# the command crawled 0.6 deg/s for 4 s behind a 12e-3 model action, then jumped when the lines returned). With
# OWN_STATE the cap ramps from its own last output while engaged (gate or release ramp) — the designed 6 deg/s.
# Kill: LOWCONF_CAP_OWN_STATE = False (previous behaviour).
LOWCONF_CAP_OWN_STATE = True
LOWCONF_RELEASE_DPS = 30.0     # cap at the end of the release ramp (corpus corner-entry request rate p50 ~20 deg/s, yank_probe)
LOWCONF_RELEASE_S = 1.0        # ramp length after the gate drops
LOWCONF_LANE_MIN = 0.3         # gate: min(inner-left, inner-right) lane-line prob below this
# Phase 94: the unwind rate controlsd passes (unwind_dps, see TURN_UNWIND_DPS there) applies only after the cap has held
# the command back from a smaller request of the same sign for this long without a break. Shorter dips of the request
# (a model frame or two) and anything across zero stay on the cap's own rate.
LOWCONF_UNWIND_AFTER_S = 0.25
LOWCONF_MIN_SPEED = 30.0 / 3.6 # m/s; 39-2 characterised only < 25 (plan right at intersections) and >= 40; 30-40 is uncharted:
                               # 27 % of its low-confidence hands-off frames carry a > 6 deg/s request vs 10 % above 40 km/h
NOMINAL_K_PER_DEG = math.radians(1.0) / (2.95 * 15.0)   # fallback curvature per deg of steer (Ioniq 6 wheelbase x ~steer ratio)


class LowConfRateCap:
  def __init__(self, dt: float):
    self.dt = dt
    self.release_frames = int(round(LOWCONF_RELEASE_S / dt))
    self.unwind_frames = int(round(LOWCONF_UNWIND_AFTER_S / dt))
    self.unwind_n = 0        # Phase 94: consecutive frames the cap has held an unwind back
    self.release_left = 0
    self.active = False      # gate on this frame (telemetry / tests)
    self.capped = False      # the cap actually held the command back this frame
    self.engaged = False     # Phase 57: gate or release ramp acted last frame -> ramp from last_out
    self.last_out = 0.0

  def reset(self):
    self.unwind_n = 0
    self.release_left = 0
    self.active = False
    self.capped = False
    self.engaged = False
    self.last_out = 0.0

  def update(self, new_k: float, prev_k: float, lane_min: float, pressed: bool, blinker_or_lc: bool,
             v_ego: float, k_per_deg: float, cap_dps: float = LOWCONF_CAP_DPS, unwind_dps: float = 0.0) -> float:
    """Return the curvature to command. prev_k is the curvature commanded on the previous frame.
    unwind_dps (Phase 94, 0.0 = off): rate toward straight once the cap has held an unwind back LOWCONF_UNWIND_AFTER_S."""
    self.capped = False
    unwind_n, self.unwind_n = self.unwind_n, 0
    sent_k = prev_k
    if cap_dps <= 0.0:
      self.active = False
      self.engaged = False
      return new_k
    if pressed or blinker_or_lc:
      # the driver has the wheel or has declared a manoeuvre: no cap, and no release ramp to trip over afterwards
      self.release_left = 0
      self.active = False
      self.engaged = False
      return new_k
    if LOWCONF_CAP_OWN_STATE and self.engaged:
      prev_k = self.last_out
    gate = (lane_min < LOWCONF_LANE_MIN) and (v_ego >= LOWCONF_MIN_SPEED)
    self.active = gate
    if gate:
      self.release_left = self.release_frames
      dps = cap_dps
    elif self.release_left > 0:
      # linear ramp cap_dps -> LOWCONF_RELEASE_DPS as release_left runs down
      frac = 1.0 - self.release_left / float(self.release_frames)
      dps = cap_dps + (LOWCONF_RELEASE_DPS - cap_dps) * frac
      self.release_left -= 1
    else:
      self.engaged = False
      return new_k
    kpd = k_per_deg if (math.isfinite(k_per_deg) and k_per_deg > 1e-7) else NOMINAL_K_PER_DEG
    step = dps * kpd * self.dt
    # Phase 94: the request stays on this side of straight and asks for no more turn than the cap has let through
    unwind = unwind_dps > 0.0 and new_k * prev_k > 0.0 and abs(new_k) <= abs(prev_k)
    if unwind and abs(new_k - prev_k) > step:
      self.unwind_n = unwind_n + 1
    if self.unwind_n > self.unwind_frames:
      step = max(step, unwind_dps * kpd * self.dt)
      if sent_k * prev_k > 0.0 and abs(sent_k) > abs(prev_k):
        prev_k = sent_k   # the ISO limiter after the cap let less through: go on from the command that was sent
    delta = new_k - prev_k
    self.engaged = True
    if abs(delta) > step:
      self.capped = True
      self.last_out = prev_k + math.copysign(step, delta)
      return self.last_out
    self.last_out = new_k
    return new_k
