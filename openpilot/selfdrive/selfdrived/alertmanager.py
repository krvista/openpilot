import copy
import os
import json
from collections import defaultdict
from dataclasses import dataclass

from openpilot.common.basedir import BASEDIR
from openpilot.common.params import Params
from openpilot.selfdrive.selfdrived.events import Alert
from openpilot.sunnypilot.selfdrive.selfdrived.events_base import EmptyAlert


with open(os.path.join(BASEDIR, "openpilot/selfdrive/selfdrived/alerts_offroad.json")) as f:
  OFFROAD_ALERTS = json.load(f)


def set_offroad_alert(alert: str, show_alert: bool, extra_text: str | None = None) -> None:
  if show_alert:
    a = copy.copy(OFFROAD_ALERTS[alert])
    a['extra'] = extra_text or ''
    Params().put(alert, a, block=True)
  else:
    Params().remove(alert)


@dataclass
class AlertEntry:
  alert: Alert | None = None
  start_frame: int = -1
  end_frame: int = -1
  added_frame: int = -1

  def active(self, frame: int) -> bool:
    return frame <= self.end_frame

  def just_added(self, frame: int) -> bool:
    return self.active(frame) and frame == (self.added_frame + 1)

# i6n Phase 140 (audit env-1): the 'Steering Paused' status line (lateralPausedStatus, LOWEST) lost to the empty LOWEST
# override alerts (steerOverride / gasPressedOverride, no text, no sound) on every gas or wheel touch, because their start
# frame is newer. While the status line is active those two empty alerts (of no higher priority) are skipped in the
# selection, so the status line or the newest other visible alert of equal priority wins as before, and any alert of
# higher priority still wins. Display only. Kill: KEEP_PAUSED_STATUS = False.
KEEP_PAUSED_STATUS = True
PAUSED_STATUS_ALERT_TYPE = "lateralPausedStatus/warning"
EMPTY_OVERRIDE_EVENTS = ("steerOverride", "gasPressedOverride")


def _is_empty_override(alert: Alert) -> bool:
  return (alert.alert_type.split("/")[0] in EMPTY_OVERRIDE_EVENTS
          and not alert.alert_text_1 and not alert.alert_text_2)


class AlertManager:
  def __init__(self):
    self.alerts: dict[str, AlertEntry] = defaultdict(AlertEntry)
    self.current_alert = EmptyAlert

  def add_many(self, frame: int, alerts: list[Alert]) -> None:
    for alert in alerts:
      entry = self.alerts[alert.alert_type]
      entry.alert = alert
      if not entry.just_added(frame):
        entry.start_frame = frame
      min_end_frame = entry.start_frame + alert.duration
      entry.end_frame = max(frame + 1, min_end_frame)
      entry.added_frame = frame

  def process_alerts(self, frame: int, clear_event_types: set):
    ae = AlertEntry()
    # i6n Phase 140 (env-1): while the status line is active, the empty overrides of no higher priority are not candidates
    st = self.alerts.get(PAUSED_STATUS_ALERT_TYPE) if KEEP_PAUSED_STATUS else None
    keep_st = bool(st is not None and st.alert is not None and st.alert.event_type not in clear_event_types
                   and st.active(frame))
    for v in self.alerts.values():
      if not v.alert:
        continue

      if v.alert.event_type in clear_event_types:
        v.end_frame = -1

      if keep_st and _is_empty_override(v.alert) and v.alert.priority <= st.alert.priority:
        continue

      # sort by priority first and then by start_frame
      greater = ae.alert is None or (v.alert.priority, v.start_frame) > (ae.alert.priority, ae.start_frame)
      if v.active(frame) and greater:
        ae = v

    self.current_alert = ae.alert if ae.alert is not None else EmptyAlert
