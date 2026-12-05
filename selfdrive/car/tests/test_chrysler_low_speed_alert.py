import json

from cereal import car, log
from opendbc.car.car_helpers import interfaces
from opendbc.car.chrysler.values import CAR as CHRYSLER
from openpilot.common.realtime import DT_CTRL
from openpilot.selfdrive.car.car_specific import CarSpecificEvents, BELOW_STEER_SPEED_ALERT_DELAY, BELOW_STEER_SPEED_ALERT_SECONDS, \
                                                BELOW_STEER_SPEED_CHIME_COOLDOWN, BELOW_STEER_SPEED_CHIME_SECONDS
from openpilot.selfdrive.controls.lib import low_speed_reengage as lsr_mod

EventName = log.OnroadEvent.EventName
WK2 = CHRYSLER.JEEP_GRAND_CHEROKEE_2019


def make():
  CarInterface = interfaces[WK2]
  return CarSpecificEvents(CarInterface.get_non_essential_params(WK2))


def step(ev, v, lat, frames=1, standstill=False):
  """Returns (audible frames, silent frames) over the run."""
  CS = car.CarState.new_message(vEgo=v, standstill=standstill, cruiseState={'available': True})
  CC = car.CarControl.new_message(latActive=lat)
  loud = quiet = 0
  for _ in range(frames):
    events = ev.update(CS, CS, CC)
    loud += EventName.belowSteerSpeed in events.names
    quiet += ev.below_steer_speed_silent
  return loud, quiet


def drop(ev, frames):
  """Lateral active above minSteerSpeed, then dropped out at 47 km/h for `frames`."""
  step(ev, 17.6, True, 10)
  return step(ev, 47 / 3.6, False, frames)


CHIME = int(BELOW_STEER_SPEED_CHIME_SECONDS / DT_CTRL)


class TestChryslerLowSpeedAlert:
  def test_waits_then_shows_once_per_episode(self):
    ev = make()
    delay, window = int(BELOW_STEER_SPEED_ALERT_DELAY / DT_CTRL), int(BELOW_STEER_SPEED_ALERT_SECONDS / DT_CTRL)
    assert drop(ev, delay) == (0, 0)                      # not before the delay
    assert step(ev, 47 / 3.6, False, window + 300) == (CHIME, window - CHIME)  # chime only at the start
    # a short drop (back on within the delay) shows nothing
    ev = make()
    assert drop(ev, delay - 1) == (0, 0)
    assert step(ev, 17.6, True, 10) == (0, 0)

  def test_chime_cooldown(self):
    ev = make()
    delay, window = int(BELOW_STEER_SPEED_ALERT_DELAY / DT_CTRL), int(BELOW_STEER_SPEED_ALERT_SECONDS / DT_CTRL)
    assert drop(ev, delay + window) == (CHIME, window - CHIME)   # first one chimes
    assert drop(ev, delay + window) == (0, window)       # again within the cooldown: silent, still shown
    step(ev, 17.6, True, int(BELOW_STEER_SPEED_CHIME_COOLDOWN / DT_CTRL))
    assert drop(ev, delay + window) == (CHIME, window - CHIME)   # after the cooldown it chimes again

  def test_no_chime_without_a_real_drop(self):
    # MADS on in city traffic below the floor, lateral never active: shown, silent
    ev = make()
    delay, window = int(BELOW_STEER_SPEED_ALERT_DELAY / DT_CTRL), int(BELOW_STEER_SPEED_ALERT_SECONDS / DT_CTRL)
    assert step(ev, 20 / 3.6, False, delay + window) == (0, window)

  def test_standstill_does_not_count(self):
    ev = make()
    step(ev, 17.6, True, 10)
    assert step(ev, 0., False, 500, standstill=True) == (0, 0)
    loud, quiet = step(ev, 30 / 3.6, False, int(BELOW_STEER_SPEED_ALERT_DELAY / DT_CTRL) + 10)
    assert loud + quiet == 10


def test_alert_text_names_the_resume_speed(tmp_path):
  CP = interfaces[WK2].get_non_essential_params(WK2)
  path = str(tmp_path / "state.json")

  class P:
    def get_param_path(self, key=""):
      return str(tmp_path / key)
  # state as on the car after 603cfed: hold 47.96, entry 50.1 km/h confirmed, searches finished
  json.dump({"version": 1, "min_steer_speed": CP.minSteerSpeed, "hold": 47.96 / 3.6, "entry": 50.1 / 3.6, "hold_ok": 0,
             "entry_ok": 0, "hold_fails": 2, "entry_fails": 2, "ev_n": 0, "ev_sxy": 0., "ev_sxx": 0.}, open(path, "w"))
  before = open(path).read()
  lsr_mod._display["key"] = None
  hold, entry = lsr_mod.display_speeds(CP, path, P())
  assert abs(hold * 3.6 - 47.96) < 0.01 and abs(entry * 3.6 - 50.1) < 0.01
  assert lsr_mod.low_speed_alert_text(CP, True, path) == "Steer Assist Paused, Resumes at 50 km/h"
  assert open(path).read() == before                     # read only: selfdrived never writes the state
  # toggle off: the fixed window (entry at minSteerSpeed)
  (tmp_path / lsr_mod.PARAM).write_text("0")
  lsr_mod._display["key"] = None
  assert lsr_mod.display_speeds(CP, path, P())[1] == CP.minSteerSpeed
  # other cars keep the stock text
  toyota = interfaces["TOYOTA_RAV4"].get_non_essential_params("TOYOTA_RAV4")
  assert lsr_mod.low_speed_alert_text(toyota, True) is None
