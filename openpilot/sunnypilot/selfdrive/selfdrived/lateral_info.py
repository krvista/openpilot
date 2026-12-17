"""i6n Phase 75o (report §103.6-7): tell the driver when nobody is steering although lateral is on.

The car controller's passive states (parking latch, low-speed gate, angle-passive, VM reject, reverse, camera fault)
were shown by a colour change only. From carStateSP (card.py mirrors the car controller's flags):

  lateralPaused      one prompt (chime + text) per passive episode: the request has been passive above
                     PAUSED_PROMPT_MIN_KPH with no driver press for PAUSED_PROMPT_DWELL_S (with cruise engaged - the
                     driver then expects steering - passive for PAUSED_PROMPT_DWELL_CRUISE_S and no press in the
                     last PAUSED_PROMPT_HANDS_OFF_S). Level-based: an episode that starts at a
                     stop or with hands on prompts once those conditions are met. Under the parking latch without
                     cruise the speed floor is PAUSED_PROMPT_PARKING_MIN_KPH (a1: 4 of 7 prompts were inside the
                     car park at 16-19 km/h; the departure road is caught by the cruise engagement). Never within
                     PAUSED_PROMPT_HANDS_OFF_S of a driver press, at most one per PAUSED_PROMPT_MIN_GAP_S, and an
                     episode only ends after PAUSED_EPISODE_END_S without the flag, so it cannot chatter.
  factoryLfaActive   text while the factory LFA has been active for FACTORY_LFA_DWELL_S with lateral on in the solo
                     profile (a normal hold-off removes it sooner).
  lfaHoldOffPaused   text once when the hold-off pauses (the factory LFA is then left on for a while).

Display only: nothing here feeds the car's hands-on detection or its driver attention warning.
Kill: PAUSED_PROMPT = False / FACTORY_LFA_INFO = False."""
from openpilot.cereal import custom
from openpilot.common.constants import CV
from openpilot.common.realtime import DT_CTRL

EventNameSP = custom.OnroadEventSP.EventName

PAUSED_PROMPT = True
PAUSED_PROMPT_MIN_KPH = 15.0
PAUSED_PROMPT_PARKING_MIN_KPH = 25.0   # parking latch, cruise not engaged (= PAUSED_PROMPT_MIN_KPH: no distinction)
PAUSED_PROMPT_DWELL_S = 1.0
PAUSED_PROMPT_DWELL_CRUISE_S = 0.1
PAUSED_PROMPT_HANDS_OFF_S = 1.0
PAUSED_PROMPT_MIN_GAP_S = 20.0
PAUSED_EPISODE_END_S = 2.0
FACTORY_LFA_INFO = True
FACTORY_LFA_DWELL_S = 1.0

GW_LFA_ACTIVE = 1 << 2   # carStateSP.gatewayFlags bits (opendbc hyundai carcontroller.py GW_*)
GW_SOLO = 1 << 4         # (in the legacy profile the factory LFA is meant to be active)
GW_GAVE_UP = 1 << 7
PR_PARKING = 4           # carStateSP.lateralPausedReason (opendbc hyundai carcontroller.py PR_PARKING)
# Phase 76 (a7: 4 of 8 prompts came 0.6-1.4 s after the driver had turned the wheel through a junction): no prompt for
# the driver-made reasons (angle-passive 5, low-speed grip 6, wheel-outrun 10), and under the parking latch only with
# cruise engaged. Kill: PAUSED_PROMPT_SKIP_REASONS = () / PAUSED_PROMPT_PARKING_NEEDS_CRUISE = False.
PAUSED_PROMPT_SKIP_REASONS = (5, 6, 10)
PAUSED_PROMPT_PARKING_NEEDS_CRUISE = True
PAUSED_PROMPT_DWELL_PARKING_S = 1.5   # longer than the car controller's cruise release (1 s): prompt only if that did not come
# Phase 101c (b7: cruise pressed under the latch at 19 km/h, the brake cancelled it 1.5 s later and steering stayed off for
# 551 s with no prompt): the driver's engagement (cruise or MADS switched on) while the parking latch holds the request
# prompts once after PAUSED_PROMPT_ENGAGE_DWELL_S, whatever the speed or cruise state, unless the latch has released by
# then (the car controller's engagement release takes 0.3 s on a marked road). Kill: PAUSED_PROMPT_ON_ENGAGE = False.
PAUSED_PROMPT_ON_ENGAGE = True
PAUSED_PROMPT_ENGAGE_DWELL_S = 1.0
PAUSED_PROMPT_ENGAGE_PRE_S = 10.0   # Phase 103: a latch arming this soon after an engagement prompts the same way (bf order)
# Phase 102: a silent one-line status for as long as the request stays passive (the prompt above chimes once). Every
# reason except the driver-made ones (angle-passive 5, low-speed grip 6, wheel-outrun 10); shown after
# PAUSED_STATUS_ON_S (the low-speed gate 7 only while moving at PAUSED_STATUS_LOWSPEED_MIN_KPH or more, after
# PAUSED_STATUS_LOWSPEED_ON_S), hidden PAUSED_STATUS_OFF_S after the request is active again. Lowest priority: any other
# alert covers it. Display only. Kill: PAUSED_STATUS = False.
PAUSED_STATUS = True
PAUSED_STATUS_SKIP_REASONS = (5, 6, 10)
PAUSED_STATUS_ON_S = 1.0
PAUSED_STATUS_OFF_S = 0.5
PAUSED_STATUS_LOWSPEED_REASON = 7
PAUSED_STATUS_LOWSPEED_MIN_KPH = 5.0
PAUSED_STATUS_LOWSPEED_ON_S = 2.0
# Phase 119a (c4-c9: 29 'Steering Paused: Steer Manually' flashes, lateralPausedReason 0 at all 29, e.g. c4 07:39:10): the
# status line stays PAUSED_STATUS_OFF_S after the pause has ended, and the alert read the reason of the current frame (0 =
# not passive), so every tail showed the generic text. The tail now keeps the text of the reason that last held the line
# (the line itself is unchanged: same on/off timing). Kill: PAUSED_STATUS_REASON_LATCH = False.
PAUSED_STATUS_REASON_LATCH = True
# Phase 119b (c4-c9: 14 PR8 episodes at 69-97 km/h, the driver pressing in the 2 s before each, |tq| up to 991 Nm, e.g. c4
# 07:56:53, c5 21:24:58): a request outside the envelope (PR8) while the driver pushes the wheel (lane change, overtake) is
# driver-made, yet the line said 'Turn Too Sharp'. With a press (CarState.steeringPressed or the car controller's
# SF_DRIVER_PRESSED / SF_EPS_PRESSED in carStateSP.steerFlags) within PAUSED_PR8_PRESS_S the line reads 'Driver Steering'
# (the reason 5 text) and the chime prompt is skipped like the other driver-made reasons. A PR8 that outlasts the press
# by PAUSED_PR8_PRESS_S reads 'Turn Too Sharp' again. Display only. Kill: PAUSED_PR8_PRESS_TEXT = False.
PAUSED_PR8_PRESS_TEXT = True
PAUSED_PR8_PRESS_S = 2.0
PR_ANGLE = 5                    # carStateSP.lateralPausedReason: angle-passive ('Driver Steering' text)
PR_VM_REJECT = 8                # request outside the lateral envelope ('Turn Too Sharp' text)
PR_NOT_GRANTED = 9              # waiting for the panda's lateral permission ('Not Granted' text)
# Phase 140 (audit eng-4): reason 9 (lateral on, the panda's lateral permission not granted) is not part of
# carStateSP.lateralControlPaused, so the status line STEERING_RULES §8 describes for it could never show. The STATUS LINE
# (only) now also treats reason 9 as paused, with the same PAUSED_STATUS_ON_S (1 s) dwell; the chime prompt, the
# engagement prompt and everything else keep reading lateralControlPaused. Display only.
# Kill: PAUSED_STATUS_NOT_GRANTED = False.
PAUSED_STATUS_NOT_GRANTED = True
SF_DRIVER_PRESSED = 1 << 8      # carStateSP.steerFlags bits (opendbc hyundai carcontroller.py SF_*)
SF_EPS_PRESSED = 1 << 9

# Phase 119: the reason whose text the status alert shows this frame when it differs from carStateSP.lateralPausedReason
# (None = use that reason). Written by LateralInfo.update, read by events.lateral_paused_status_alert in the same process.
_status_text = {'reason': None}


def status_text_reason(reason: int) -> int:
  """Phase 119: the reason the status line's text is taken from (carStateSP.lateralPausedReason unless overridden)."""
  r = _status_text['reason']
  return reason if r is None else r


class LateralInfo:
  def __init__(self, dt: float = DT_CTRL):
    self.dt = dt
    self.since_press = 1e6          # s since the last steeringPressed frame
    self.cond_time = 0.0            # s the prompt condition has held
    self.clear_time = 1e6           # s the paused flag has been clear
    self.since_prompt = 1e6         # s since the last prompt
    self.episode_prompted = False
    self.lfa_active_time = 0.0
    self.gave_up_prev = False
    self.engage_prev = False        # Phase 101c: cruise or MADS enabled on the previous frame
    self.engage_pending = -1.0      # Phase 101c: s since an engagement under the parking latch (-1 = none)
    self.since_engage = 1e6         # Phase 103: s since the last engagement edge
    self.parked_prev = False
    self.status_on_time = 0.0       # Phase 102: s the status condition has held
    self.status_off_time = 1e6      # Phase 102: s since the status condition last held
    self.status_shown = False
    self.status_reason = 0          # Phase 119a: the reason that last held the status line
    self.since_any_press = 1e6      # Phase 119b: s since steeringPressed or a car-controller press flag
    _status_text['reason'] = None

  def update(self, CS, cs_sp, lat_active: bool, mads_enabled: bool = False) -> list[int]:
    """cs_sp: carStateSP, or None when it is not fresh. Returns the events of this frame."""
    events: list[int] = []
    dt = self.dt
    self.since_press = 0.0 if CS.steeringPressed else min(self.since_press + dt, 1e6)
    self.since_prompt = min(self.since_prompt + dt, 1e6)

    paused = bool(cs_sp is not None and cs_sp.lateralControlPaused)
    gw = int(cs_sp.gatewayFlags) if cs_sp is not None else 0
    sf = int(getattr(cs_sp, 'steerFlags', 0)) if cs_sp is not None else 0
    any_press = bool(CS.steeringPressed) or bool(sf & (SF_DRIVER_PRESSED | SF_EPS_PRESSED))
    self.since_any_press = 0.0 if any_press else min(self.since_any_press + dt, 1e6)
    pr8_pressed = PAUSED_PR8_PRESS_TEXT and self.since_any_press < PAUSED_PR8_PRESS_S - 1e-6   # Phase 119b

    # --- request passive
    if paused:
      self.clear_time = 0.0
    else:
      self.clear_time = min(self.clear_time + dt, 1e6)
      if self.clear_time >= PAUSED_EPISODE_END_S:
        self.episode_prompted = False
    min_kph = PAUSED_PROMPT_MIN_KPH
    if paused and int(cs_sp.lateralPausedReason) == PR_PARKING and not CS.cruiseState.enabled:
      min_kph = max(min_kph, PAUSED_PROMPT_PARKING_MIN_KPH)
    reason = int(cs_sp.lateralPausedReason) if paused else 0
    cond = paused and CS.vEgo * CV.MS_TO_KPH > min_kph and not CS.steeringPressed
    if reason in PAUSED_PROMPT_SKIP_REASONS or (reason == PR_PARKING and PAUSED_PROMPT_PARKING_NEEDS_CRUISE
                                                and not CS.cruiseState.enabled):
      cond = False
    if reason == PR_VM_REJECT and pr8_pressed:                    # Phase 119b: driver-made, no chime
      cond = False
    self.cond_time = self.cond_time + dt if cond else 0.0
    dwell = PAUSED_PROMPT_DWELL_CRUISE_S if CS.cruiseState.enabled else PAUSED_PROMPT_DWELL_S
    if reason == PR_PARKING and PAUSED_PROMPT_PARKING_NEEDS_CRUISE:
      dwell = max(dwell, PAUSED_PROMPT_DWELL_PARKING_S)
    if (PAUSED_PROMPT and cond and self.cond_time >= dwell - 1e-6
        and self.since_press >= PAUSED_PROMPT_HANDS_OFF_S - 1e-6 and not self.episode_prompted
        and self.since_prompt >= PAUSED_PROMPT_MIN_GAP_S):
      self.episode_prompted = True
      self.since_prompt = 0.0
      events.append(EventNameSP.lateralPaused)

    # --- Phase 101c: engagement under the parking latch
    engage = bool(CS.cruiseState.enabled) or bool(mads_enabled)
    parked = paused and reason == PR_PARKING
    edge = engage and not self.engage_prev
    self.since_engage = 0.0 if edge else min(self.since_engage + dt, 1e6)
    if edge and parked:
      self.engage_pending = 0.0
    elif parked and not self.parked_prev and self.since_engage <= PAUSED_PROMPT_ENGAGE_PRE_S:
      self.engage_pending = 0.0                                   # Phase 103: engaged first, latch armed after
    elif self.engage_pending >= 0.0:
      self.engage_pending = self.engage_pending + dt if parked else -1.0
    self.engage_prev = engage
    self.parked_prev = parked
    if (PAUSED_PROMPT and PAUSED_PROMPT_ON_ENGAGE and self.engage_pending >= PAUSED_PROMPT_ENGAGE_DWELL_S - 1e-6):
      self.engage_pending = -1.0
      if not self.episode_prompted:
        self.episode_prompted = True
        self.since_prompt = 0.0
        events.append(EventNameSP.lateralPaused)

    # --- Phase 102: persistent status line
    if (PAUSED_STATUS_NOT_GRANTED and not paused and cs_sp is not None
        and int(cs_sp.lateralPausedReason) == PR_NOT_GRANTED):          # Phase 140 (audit eng-4): status line only
      reason = PR_NOT_GRANTED
      st_cond = True
    else:
      st_cond = paused and reason not in PAUSED_STATUS_SKIP_REASONS
    on_s = PAUSED_STATUS_ON_S
    if reason == PAUSED_STATUS_LOWSPEED_REASON:
      on_s = PAUSED_STATUS_LOWSPEED_ON_S
      st_cond = st_cond and CS.vEgo * CV.MS_TO_KPH >= PAUSED_STATUS_LOWSPEED_MIN_KPH
    if st_cond:
      self.status_on_time += dt
      self.status_off_time = 0.0
    else:
      self.status_on_time = 0.0
      self.status_off_time = min(self.status_off_time + dt, 1e6)
    if st_cond and self.status_on_time >= on_s - 1e-6:
      self.status_shown = True
    elif self.status_off_time >= PAUSED_STATUS_OFF_S - 1e-6:
      self.status_shown = False
    if PAUSED_STATUS and self.status_shown:
      events.append(EventNameSP.lateralPausedStatus)
    # Phase 119: which reason's text the line shows (a: the tail keeps the last one; b: PR8 under a press is the driver)
    if st_cond:
      self.status_reason = reason
    text_reason = self.status_reason if (PAUSED_STATUS_REASON_LATCH and self.status_shown and not st_cond) else reason
    if text_reason == PR_VM_REJECT and pr8_pressed:
      text_reason = PR_ANGLE
    _status_text['reason'] = text_reason if text_reason != reason else None

    # --- factory LFA steering / hold-off paused
    lfa_active = bool(gw & GW_LFA_ACTIVE) and bool(gw & GW_SOLO) and bool(lat_active)
    self.lfa_active_time = self.lfa_active_time + dt if lfa_active else 0.0
    gave_up = bool(gw & GW_GAVE_UP)
    if FACTORY_LFA_INFO:
      if self.lfa_active_time >= FACTORY_LFA_DWELL_S - 1e-6:
        events.append(EventNameSP.factoryLfaActive)
      if gave_up and not self.gave_up_prev:
        events.append(EventNameSP.lfaHoldOffPaused)
    self.gave_up_prev = gave_up
    return events


# Phase 151 (report §185, t209): heavy-rain notice. With the wiper lever on LOW or HIGH (carStateSP.wiperMode 2 / 3; AUTO
# never raises it) for HEAVY_RAIN_NOTICE_ON_S while MADS is active and op is really steering (latActive, the request not
# passive, no other status line this frame - design check B1: it must never hide 'Steering Paused' / 'Factory LFA
# Active'), a silent one-line status 'Heavy Rain: Steering Assist Limited' (rain mode slows op's steering at the output).
# Held HEAVY_RAIN_NOTICE_HOLD_S after the lever leaves LOW / HIGH; cleared at once when MADS is no longer active, lateral
# is not active / paused, another status line is up, or carStateSP is not fresh. Informational only: not a hands-off
# warning, no sound, nothing feeds steering, the driver monitor or the hands-on detection. Kill: HEAVY_RAIN_NOTICE = False.
HEAVY_RAIN_NOTICE = True
HEAVY_RAIN_NOTICE_ON_S = 2.0
HEAVY_RAIN_NOTICE_HOLD_S = 10.0
HEAVY_RAIN_NOTICE_STEER_S = 1.0   # op steering this long (no pause / other status line) before the line is (re)drawn
_LATERAL_STATUS_EVENTS = (EventNameSP.lateralPaused, EventNameSP.lateralPausedStatus, EventNameSP.factoryLfaActive,
                          EventNameSP.lfaHoldOffPaused)


class HeavyRainNotice:
  def __init__(self, dt: float = DT_CTRL):
    self.dt = dt
    self.on_t = 0.0        # s the lever has been on LOW / HIGH (with MADS active)
    self.off_t = 1e6       # s since the lever left LOW / HIGH
    self.shown = False
    self.steer_t = 0.0     # s op has been steering with no other status line

  def update(self, cs_sp, mads_active: bool, lat_active: bool, other_events=()) -> list[int]:
    """cs_sp: carStateSP, or None when it is not fresh. other_events: this frame's lateral status events."""
    dt = self.dt
    heavy = cs_sp is not None and int(getattr(cs_sp, 'wiperMode', -1)) in (2, 3)
    if heavy and mads_active:
      self.on_t = min(self.on_t + dt, 1e6)
      self.off_t = 0.0
    else:
      self.on_t = 0.0
      self.off_t = min(self.off_t + dt, 1e6)
    steering = (cs_sp is not None and bool(lat_active) and not bool(getattr(cs_sp, 'lateralControlPaused', False))
                and int(getattr(cs_sp, 'lateralPausedReason', 0)) == 0)
    if not HEAVY_RAIN_NOTICE or cs_sp is None or not mads_active:
      self.shown = False
    elif self.on_t >= HEAVY_RAIN_NOTICE_ON_S - 1e-6:
      self.shown = True
    elif self.off_t >= HEAVY_RAIN_NOTICE_HOLD_S - 1e-6:
      self.shown = False
    clear = steering and not any(e in _LATERAL_STATUS_EVENTS for e in other_events)
    self.steer_t = min(self.steer_t + dt, 1e6) if clear else 0.0
    if self.shown and clear and self.steer_t >= HEAVY_RAIN_NOTICE_STEER_S - 1e-6:
      return [EventNameSP.heavyRainNotice]
    return []
