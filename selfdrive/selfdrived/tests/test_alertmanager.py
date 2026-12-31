import random

from openpilot.selfdrive.selfdrived.events import Alert, ET, EVENTS, EngagementAlert, EventName, Priority, \
                                                   AlertSize, AlertStatus, AudibleAlert, VisualAlert
from openpilot.selfdrive.selfdrived.alertmanager import AlertManager

from openpilot.sunnypilot.selfdrive.selfdrived.events_base import EmptyAlert


class TestAlertManager:

  def test_duration(self):
    """
      Enforce that an alert lasts for max(alert duration, duration the alert is added)
    """
    for duration in range(1, 100):
      alert = None
      while not isinstance(alert, Alert):
        event = random.choice([e for e in EVENTS.values() if len(e)])
        alert = random.choice(list(event.values()))

      alert.duration = duration

      # check two cases:
      # - alert is added to AM for <= the alert's duration
      # - alert is added to AM for > alert's duration
      for greater in (True, False):
        if greater:
          add_duration = duration + random.randint(1, 10)
        else:
          add_duration = random.randint(1, duration)
        show_duration = max(duration, add_duration)

        AM = AlertManager()
        for frame in range(duration+10):
          if frame < add_duration:
            AM.add_many(frame, [alert, ])
          AM.process_alerts(frame, set())

          shown = AM.current_alert != EmptyAlert
          should_show = frame <= show_duration
          assert shown == should_show, f"{frame=} {add_duration=} {duration=}"

      # check one case:
      # - if alert is re-added to AM before it ends the duration is extended
      if duration > 1:
        AM = AlertManager()
        show_duration = duration * 2
        for frame in range(duration * 2 + 10):
          if frame == 0:
            AM.add_many(frame, [alert, ])

          if frame == duration:
            # add alert one frame before it ends
            assert AM.current_alert == alert
            AM.add_many(frame, [alert, ])
          AM.process_alerts(frame, set())

          shown = AM.current_alert != EmptyAlert
          should_show = frame <= show_duration
          assert shown == should_show, f"{frame=} {duration=}"

  def test_blank_alert_does_not_hide_text_of_the_same_priority(self):
    paused = Alert("Steer Assist Paused", "", AlertStatus.userPrompt, AlertSize.small, Priority.LOWEST,
                   VisualAlert.none, AudibleAlert.none, 0.4)
    override = EVENTS[EventName.steerOverride][ET.OVERRIDE_LATERAL]
    chime = EngagementAlert(AudibleAlert.engage)
    for alert, name in ((paused, "paused"), (override, "override"), (chime, "chime")):
      alert.alert_type = name
    AM = AlertManager()
    for frame in range(400):
      pressed = (frame // 50) % 2 == 1  # the driver presses the wheel on and off
      AM.add_many(frame, [paused] + ([override] if pressed else []) + ([chime] if frame == 300 else []))
      AM.process_alerts(frame, set())
      if frame == 300:
        assert AM.current_alert is chime  # a sound without text still comes through
      elif frame < 300:
        assert AM.current_alert is paused, frame
    AM = AlertManager()
    AM.add_many(0, [override])
    AM.process_alerts(0, set())
    assert AM.current_alert is override
