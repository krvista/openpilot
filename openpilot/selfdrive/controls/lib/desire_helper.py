from openpilot.cereal import log, custom
from openpilot.common.constants import CV
from openpilot.common.realtime import DT_MDL
from openpilot.sunnypilot.selfdrive.controls.lib.auto_lane_change import AutoLaneChangeController, AutoLaneChangeMode
from openpilot.sunnypilot.selfdrive.controls.lib.lane_turn_desire import LaneTurnController

LaneChangeState = log.LaneChangeState
LaneChangeDirection = log.LaneChangeDirection
TurnDirection = custom.ModelDataV2SP.TurnDirection

LANE_CHANGE_SPEED_MIN = 20 * CV.MPH_TO_MS
LANE_CHANGE_TIME_MAX = 10.
LANE_CHANGE_START_TIME = 0.5
# Phase 37b: abort a lane change already in progress when the BSM radar
# reports the target side occupied. Upstream only gates the START
# (preLaneChange); once laneChangeStarting is reached the blindspot is never
# re-checked. The abort drops to `off` (desire none, lane keeping resumes in
# whichever lane the car is in) and does NOT re-arm until the blinker is
# cycled (the `off` branch needs a fresh blinker edge). Only while the
# crossing is YOUNG (lane_change_timer < ABORT_MAX_S): laneChangeStarting can
# persist for several seconds, and aborting at 2.5 s would leave the car
# past the line settling into the occupied lane with no memory of where it
# came from — a late detection runs on to completion instead.
# Corpus: 619 BSM-on episodes, min duration 0.35 s -> the radar already
# debounces, no extra frame filter. Kill: False.
LANE_CHANGE_BSM_ABORT = True
# 37b-2 (0x5e seg 14, 09-04 07:55, 50 km/h): the BSM flag lit exactly 1.0 s
# into an automatic left change — the window had just closed and op steered
# on for 4 s with the side occupied. 1.0 -> 1.5 s: wheel was < 5 deg through
# +0.5 s, so the displacement at 1.5 s stays well under a metre and the
# "never abort after crossing" rationale survives. A lane-line "not crossed"
# witness was tried and rejected in review (the line estimate wobbled
# 0.9 -> 2.6 -> 1.3 m in that very event; a standing comparison would have
# aborted at +2.25 s, a latched one never).
LANE_CHANGE_BSM_ABORT_MAX_S = 1.5

TURN_DESIRES = {
  TurnDirection.none: log.Desire.none,
  TurnDirection.turnLeft: log.Desire.turnLeft,
  TurnDirection.turnRight: log.Desire.turnRight,
}

# Phase 80d (route a8 1838.7): a running lane change keeps its desire when the speed falls below the lane-turn speed.
# Without this the turn desire replaced laneChangeRight for 1 s and the lane-change desire then came back as a second
# rising edge - the model got a turn pulse and a second lane-change pulse inside one manoeuvre. Kill: False.
LANE_TURN_NOT_IN_LANE_CHANGE = True

# Phase 128 (report §152, t174; t173 laneloss E, §119.3 2-b): A SOFT PUSH STARTS THE MODEL LANE CHANGE. preLaneChange ->
# laneChangeStarting needed carState.steeringPressed (the EPS flag, 350) toward the blinker. This driver crosses with less:
# c7 00:56:10 (98 km/h, right, -260..-317) and 00:58:50 (57 km/h, right, -229..-352, no EPS flag) stayed in preLaneChange
# (des_lc 0.00) and the plan pulled back toward the old lane while he crossed (the Phase 112 / 127 hold only lowers op's
# gain during the blinker; after blinker off op returned to full gain with a plan still pointing back). Now the change
# also starts when, at 100 Hz (card.py, SoftLaneChangePush -> carStateSP.laneChangeSoftPush, +1 left / -1 right), one
# blinker is on and carState.steeringTorque (column torque, + = left) toward its side was >= LC_DESIRE_SOFT_NM for
# LC_DESIRE_SOFT_FRAMES frames in a row (the Phase 86 / 85 rule: a road impact changes sign within 2-3 samples) with no
# torque <= -LC_DESIRE_SOFT_OPP_NM toward the OTHER side in the last LC_DESIRE_SOFT_OPP_FRAMES (a hesitating driver:
# c6 23:00:08 pushed left 150-264 with the right blinker on), held LC_DESIRE_SOFT_HOLD_FRAMES so the 20 Hz model loop
# sees it. Here it counts only at >= LC_DESIRE_SOFT_MIN_KPH (all three soft starts without a line crossing in 6 s over
# b0-c9 were 38-40 km/h junction turns; the press path keeps the 20 mph minimum), only in preLaneChange, and only as a
# FRESH push: preLaneChange entered from off is fresh (the detector restarts its count at the blinker onset), but back
# from laneChangeStarting with the blinker still on (the model ended a change, prob < 0.02) a soft flag still held from
# the change just made does not count until a push-free sample (soft_armed); otherwise it started another change: c3
# 18:59:57.74 (63 km/h, a double change, lcs 2 -> 1 at -285 Nm with the flag set, no third crossing in 6 s). The press
# path is unchanged. The blind-spot / road-edge block, the BSM abort and the lane-change timers are unchanged. The
# steering yield thresholds (350 / 280 / 5 frames) are not touched: this only decides when the model gets its desire.
# Census b0-c9 (9.0 h of op steering, 345 blinker episodes >= 20 mph, the real detector sampled at 20 Hz on the logged
# lcs): from off the soft push starts 31 changes earlier (15) or that never started (16), every one followed by a
# factory-camera line crossing within 6 s; 126 more coincide with the press start (< 0.1 s). Back from
# laneChangeStarting 3 fresh pushes start (all crossing); the held-flag restart (c3 18:59:57.74) is gone.
# Kill: LC_DESIRE_SOFT_NM = 0.0.
LC_DESIRE_SOFT_NM = 220.0
LC_DESIRE_SOFT_FRAMES = 8
LC_DESIRE_SOFT_OPP_NM = 60.0
LC_DESIRE_SOFT_OPP_FRAMES = 50       # 0.5 s
LC_DESIRE_SOFT_HOLD_FRAMES = 10      # > one model frame (DT_MDL)
LC_DESIRE_SOFT_MIN_KPH = 45.0

# Phase 146 (report §178, upstream v1.0 8201ea4 #39549): only a steering press that STARTS while lateral is active counts as
# the lane-change nudge (steeringPressed toward the blinker, the 350 EPS flag). prev_one_blinker is `one_blinker and
# lateral_active`, so engaging with the blinker already on is a blinker edge and enters preLaneChange at once; a press
# toward that side held from before the engagement then started the change on the next model frame (n3: 71 lateral-on
# edges during a press, 0 such starts in 626 - never seen, a hole by construction). The latch is upstream's: true from a
# press edge while lateral is active until the press ends; a press held through engagement counts after it is released
# and pressed again. The Phase 128 soft push (220 Nm, >= 45 km/h) gets the same rule: when preLaneChange is entered on the
# lateral-active edge (not a blinker edge) with a push already held, soft_armed starts False and re-arms at the first
# push-free sample (the existing Phase 128 rule). The car
# controller's lane-change hold (80c / 112 / 122 / 127) reads the torque itself, the BSM / road-edge block and the 37b
# abort are unchanged, and a press held through the end of a change (back to preLaneChange, lateral on all along) counts
# as before. Kill: LC_PRESS_FRESH = False.
LC_PRESS_FRESH = True


class SoftLaneChangePush:
  """Phase 128: the driver pushes toward the one blinker on (see LC_DESIRE_SOFT_NM). update() runs on every carState
  (DT_CTRL) and returns +1 (left) / -1 (right) / 0."""
  def __init__(self):
    self.side = 0             # blinker side of the count (+1 left, -1 right, 0 none / both)
    self.count = 0            # frames in a row with the torque toward that side
    self.age_pos = 10**6      # frames since the torque was >= LC_DESIRE_SOFT_OPP_NM (left)
    self.age_neg = 10**6      # frames since the torque was <= -LC_DESIRE_SOFT_OPP_NM (right)
    self.hold = 0

  def update(self, left_blinker: bool, right_blinker: bool, steering_torque: float) -> int:
    side = (1 if left_blinker else 0) - (1 if right_blinker else 0)
    t = float(steering_torque)
    if t != t:                # NaN
      t = 0.0
    self.age_pos = 0 if t >= LC_DESIRE_SOFT_OPP_NM else min(self.age_pos + 1, 10**6)
    self.age_neg = 0 if t <= -LC_DESIRE_SOFT_OPP_NM else min(self.age_neg + 1, 10**6)
    if LC_DESIRE_SOFT_NM <= 0.0 or side != self.side:
      self.side, self.count, self.hold = side, 0, 0
    if LC_DESIRE_SOFT_NM <= 0.0 or side == 0:
      return 0
    self.count = self.count + 1 if t * side >= LC_DESIRE_SOFT_NM else 0
    opposite = (self.age_neg if side > 0 else self.age_pos) < LC_DESIRE_SOFT_OPP_FRAMES
    if opposite:
      self.hold = 0
    elif self.count >= LC_DESIRE_SOFT_FRAMES:
      self.hold = LC_DESIRE_SOFT_HOLD_FRAMES
    elif self.hold > 0:
      self.hold -= 1
    return side if self.hold > 0 else 0



class DesireHelper:
  def __init__(self):
    self.lane_change_state = LaneChangeState.off
    self.lane_change_direction = LaneChangeDirection.none
    self.lane_change_timer = 0.0
    self.prev_one_blinker = False
    self.desire = log.Desire.none
    self.alc = AutoLaneChangeController(self)
    self.lane_turn_controller = LaneTurnController(self)
    self.lane_turn_direction = TurnDirection.none
    self.soft_armed = False   # Phase 128: a soft push may start the change (a push-free sample seen in this preLaneChange stay)
    self.prev_steering_pressed = False   # Phase 146 (LC_PRESS_FRESH)
    self.steering_pressed = False        # Phase 146: a press that started while lateral was active
    self.prev_lateral_active = False     # Phase 146: soft push held through the engagement (LC_PRESS_FRESH)

  @staticmethod
  def get_lane_change_direction(CS):
    return LaneChangeDirection.left if CS.leftBlinker else LaneChangeDirection.right

  def update(self, carstate, lateral_active, lane_change_prob, left_edge_detected=False, right_edge_detected=False, soft_push=0):
    self.alc.update_params()
    self.lane_turn_controller.update_params()
    v_ego = carstate.vEgo
    one_blinker = carstate.leftBlinker != carstate.rightBlinker
    below_lane_change_speed = v_ego < LANE_CHANGE_SPEED_MIN

    # Lane turn controller update
    self.lane_turn_controller.update_lane_turn(blindspot_left=carstate.leftBlindspot, blindspot_right=carstate.rightBlindspot,
                                               left_blinker=carstate.leftBlinker, right_blinker=carstate.rightBlinker, v_ego=v_ego)
    self.lane_turn_direction = self.lane_turn_controller.get_turn_direction()

    # Phase 146: only count steering presses that start after engaging (LC_PRESS_FRESH)
    self.steering_pressed = lateral_active and carstate.steeringPressed and (self.steering_pressed or not self.prev_steering_pressed)
    self.prev_steering_pressed = carstate.steeringPressed
    press = self.steering_pressed if LC_PRESS_FRESH else carstate.steeringPressed

    if not lateral_active or self.lane_change_timer > LANE_CHANGE_TIME_MAX or self.alc.lane_change_set_timer == AutoLaneChangeMode.OFF:
      self.lane_change_state = LaneChangeState.off
      self.lane_change_direction = LaneChangeDirection.none
      self.lane_change_timer = 0.0
    else:
      if self.lane_change_state == LaneChangeState.off and one_blinker and not self.prev_one_blinker and not below_lane_change_speed:
        self.lane_change_state = LaneChangeState.preLaneChange
        self.lane_change_timer = 0.0
        self.soft_armed = True   # fresh by construction: SoftLaneChangePush restarts its count at the blinker onset
        if LC_PRESS_FRESH and not self.prev_lateral_active and soft_push != 0:
          # Phase 146: entered on the lateral-active edge (blinker already on): a soft push held from before the
          # engagement is not fresh; re-armed by the push-free sample below once it is released
          self.soft_armed = False
        # Initialize lane change direction to prevent UI alert flicker
        self.lane_change_direction = self.get_lane_change_direction(carstate)

      elif self.lane_change_state == LaneChangeState.preLaneChange:
        # Update lane change direction
        self.lane_change_direction = self.get_lane_change_direction(carstate)

        torque_applied = press and \
                         ((carstate.steeringTorque > 0 and self.lane_change_direction == LaneChangeDirection.left) or
                          (carstate.steeringTorque < 0 and self.lane_change_direction == LaneChangeDirection.right))
        # Phase 128: or a FRESH soft push toward the blinker side (card.py SoftLaneChangePush, carStateSP.laneChangeSoftPush):
        # only after a push-free sample in this preLaneChange stay, so a push still held at the end of a change (back from
        # laneChangeStarting with the blinker on) cannot start another one (c3 18:59:57.74)
        if soft_push == 0:
          self.soft_armed = True
        if not torque_applied and self.soft_armed and LC_DESIRE_SOFT_NM > 0.0 and v_ego * CV.MS_TO_KPH >= LC_DESIRE_SOFT_MIN_KPH:
          torque_applied = ((soft_push > 0 and self.lane_change_direction == LaneChangeDirection.left) or
                            (soft_push < 0 and self.lane_change_direction == LaneChangeDirection.right))

        blindspot_detected = (((carstate.leftBlindspot or left_edge_detected) and self.lane_change_direction == LaneChangeDirection.left) or
                              ((carstate.rightBlindspot or right_edge_detected) and self.lane_change_direction == LaneChangeDirection.right))

        self.alc.update_lane_change(blindspot_detected, carstate.brakePressed)

        if not one_blinker or below_lane_change_speed:
          self.lane_change_state = LaneChangeState.off
          self.lane_change_direction = LaneChangeDirection.none
          self.lane_change_timer = 0.0
        elif (torque_applied or self.alc.auto_lane_change_allowed) and not blindspot_detected:
          self.lane_change_state = LaneChangeState.laneChangeStarting
          self.lane_change_timer = 0.0

      elif self.lane_change_state == LaneChangeState.laneChangeStarting:
        self.lane_change_timer += DT_MDL
        bsm_on_target = ((carstate.leftBlindspot and self.lane_change_direction == LaneChangeDirection.left) or
                         (carstate.rightBlindspot and self.lane_change_direction == LaneChangeDirection.right))

        if LANE_CHANGE_BSM_ABORT and bsm_on_target and self.lane_change_timer < LANE_CHANGE_BSM_ABORT_MAX_S:
          # Phase 37b: occupied mid-change -> abort (see constant above)
          self.lane_change_state = LaneChangeState.off
          self.lane_change_direction = LaneChangeDirection.none
          self.lane_change_timer = 0.0
        elif lane_change_prob < 0.02 and self.lane_change_timer >= LANE_CHANGE_START_TIME:
          self.lane_change_timer = 0.0
          if one_blinker:
            self.lane_change_state = LaneChangeState.preLaneChange
            self.lane_change_direction = self.get_lane_change_direction(carstate)
            self.soft_armed = False   # Phase 128: a push still held from the change just made does not count
          else:
            self.lane_change_state = LaneChangeState.off
            self.lane_change_direction = LaneChangeDirection.none

    self.prev_one_blinker = one_blinker and lateral_active
    self.prev_lateral_active = lateral_active   # Phase 146 (LC_PRESS_FRESH)

    if self.lane_turn_direction != TurnDirection.none and not (LANE_TURN_NOT_IN_LANE_CHANGE and
                                                               self.lane_change_state == LaneChangeState.laneChangeStarting):
      self.desire = TURN_DESIRES[self.lane_turn_direction]
    else:
      self.desire = log.Desire.none
      if self.lane_change_state == LaneChangeState.laneChangeStarting:
        if self.lane_change_direction == LaneChangeDirection.left:
          self.desire = log.Desire.laneChangeLeft
        elif self.lane_change_direction == LaneChangeDirection.right:
          self.desire = log.Desire.laneChangeRight

    self.alc.update_state()
