"""Bounded WK2 diagnostic batches carried by the existing logMessage service."""
import math

from openpilot.common.swaglog import cloudlog


class SteeringTrace:
  def __init__(self, name: str, columns: str):
    self.name = name
    self.columns = columns
    self.width = len(columns.split())
    self.rows: list[list] = []

  def add(self, *sample, flush=False):
    # Keep logging out of actuator decisions. Never accumulate a backlog if
    # logmessaged is unavailable or a record is malformed.
    try:
      if len(sample) != self.width:
        return
      self.rows.append([v if not isinstance(v, float) or math.isfinite(v) else None for v in sample])
      if flush or len(self.rows) >= 10:
        rows, self.rows = self.rows, []
        cloudlog.event(self.name, columns=self.columns, samples=rows)
    except Exception:
      self.rows.clear()
