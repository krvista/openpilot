from openpilot.selfdrive.selfdrived.events import wk2_reserve_alert, EVENTS, EventName, ET, AudibleAlert
from openpilot.selfdrive.selfdrived.alertmanager import AlertManager


def test_reserve_is_silent_and_yields_to_steer_saturated():
  advisory = wk2_reserve_alert()
  assert advisory.audible_alert == AudibleAlert.none
  manager = AlertManager()
  manager.add_many(0, [advisory])
  manager.process_alerts(0, set())
  assert manager.current_alert is advisory
  saturated = EVENTS[EventName.steerSaturated][ET.WARNING]
  manager.add_many(1, [saturated])
  manager.process_alerts(1, set())
  assert manager.current_alert is saturated


def test_reserve_clears_with_warnings():
  advisory = wk2_reserve_alert()
  manager = AlertManager()
  manager.add_many(0, [advisory])
  manager.process_alerts(1, {ET.WARNING})
  assert manager.current_alert is not advisory
