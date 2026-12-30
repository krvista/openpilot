from cereal import car, log
from openpilot.selfdrive.selfdrived.helpers import without_button_events


def test_replayed_car_state_has_no_button_edges():
  msg = log.Event.new_message()
  cs = msg.init('carState')
  cs.vEgo = 20.
  cs.gasPressed = True
  cs.buttonEvents = [{'type': 'lkas', 'pressed': True}]
  with log.Event.from_bytes(msg.to_bytes()) as event:
    received = event.carState
    replayed = without_button_events(received)
    assert len(replayed.buttonEvents) == 0
    assert replayed.vEgo == 20. and replayed.gasPressed
    assert len(received.buttonEvents) == 1  # the original is left alone
    assert without_button_events(replayed) is replayed  # nothing copied when there is nothing to drop

  start = car.CarState.new_message()
  assert without_button_events(start) is start
  start.buttonEvents = [{'type': 'lkas', 'pressed': True}]
  assert len(without_button_events(start).buttonEvents) == 0 and len(start.buttonEvents) == 1
