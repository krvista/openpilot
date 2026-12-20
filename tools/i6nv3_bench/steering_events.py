"""Read steering events on their publication clocks. For step counts use raw events, not aligned samples."""
import argparse
import os
from pathlib import Path
from tempfile import NamedTemporaryFile

import numpy as np

if __package__:
  from .route_extract import LogReader, parse_cb, parse_lkas_alt, parse_mdps
else:
  from route_extract import LogReader, parse_cb, parse_lkas_alt, parse_mdps


def _dtype(*fields):
  return np.dtype([("t_ns", "i8"), ("valid", "?"), *fields])


_ANGLE = _dtype(("angle", "f8"), ("gain", "f8"), ("active", "i2"), ("bus", "i2"))
_SCHEMA = {
  "tx": _ANGLE,
  "cb": _ANGLE,
  "mdps": _dtype(("active", "i2"), ("fault", "i2"), ("eps", "f8"), ("angle", "f8"), ("column", "f8"), ("angle2", "f8")),
  "model": _dtype(("frame", "i8"), ("curvature", "f8"), ("lane_l", "f8"), ("lane_r", "f8")),
  "control": _dtype(("model_ns", "i8")),
  "state": _dtype(("speed", "f8"), ("angle", "f8"), ("torque", "f8"), ("eps", "f8"), ("pressed", "?")),
}


def extract_events(messages):
  """Keep logMonoTime in nanoseconds. Ties preserve log order, including multiple frames in one CAN batch."""
  data = {k: [] for k in _SCHEMA}
  for msg in messages:
    t, valid, kind = msg.logMonoTime, msg.valid, msg.which()
    if kind == "carState":
      cs = msg.carState
      data["state"].append((t, valid and cs.canValid, cs.vEgo, cs.steeringAngleDeg, cs.steeringTorque,
                            cs.steeringTorqueEps, cs.steeringPressed))
    elif kind == "controlsState":
      data["control"].append((t, valid, msg.controlsState.lateralPlanMonoTime))
    elif kind == "modelV2":
      m = msg.modelV2
      lines = m.laneLines
      left = right = np.nan
      if len(lines) >= 4 and len(lines[1].y) and len(lines[2].y):
        left, right = lines[1].y[0], lines[2].y[0]
      data["model"].append((t, valid, m.frameId, m.action.desiredCurvature, left, right))
    elif kind == "sendcan":
      for c in msg.sendcan:
        if c.address == 0x110 and len(c.dat) >= 13:
          data["tx"].append((t, valid, *parse_lkas_alt(c.dat)[:3], c.src))
    elif kind == "can":
      for c in msg.can:
        if c.src == 1 and c.address == 0xCB and len(c.dat) >= 9:
          data["cb"].append((t, valid, *parse_cb(c.dat)[:3], c.src))
        elif c.src == 1 and c.address == 0xEA and len(c.dat) >= 24:
          angle2 = int.from_bytes(c.dat[16:18], "little", signed=True) * 0.1
          data["mdps"].append((t, valid, *parse_mdps(c.dat), angle2))
  result = {}
  for key, rows in data.items():
    a = np.array(rows, dtype=_SCHEMA[key])
    if np.any(np.diff(a["t_ns"]) < 0):
      a = a[np.argsort(a["t_ns"], kind="stable")]
    result[key] = a
  return result


def sample_at(events, t_ns, *, max_age_ns):
  """Return the last record at or before each query and its age. Invalid or stale records stay masked."""
  if max_age_ns < 0:
    raise ValueError("max_age_ns must be nonnegative")
  t = np.asarray(t_ns, dtype=np.int64)
  idx = np.searchsorted(events["t_ns"], t, side="right") - 1
  rows = np.zeros(t.shape, dtype=events.dtype)
  present = idx >= 0
  rows[present] = events[idx[present]]
  age = np.where(present, t - rows["t_ns"], -1)
  rows["valid"] &= present & (age <= max_age_ns)
  return rows, age


def main():
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument("rlog", help="one rlog segment")
  parser.add_argument("out", type=Path, help="new event archive (.npz)")
  args = parser.parse_args()
  if args.out.suffix != ".npz" or args.out.exists():
    parser.error("choose a new .npz path")
  data = extract_events(LogReader(args.rlog))
  with NamedTemporaryFile(dir=args.out.parent) as temp:
    np.savez_compressed(temp, **data)
    temp.flush()
    os.link(temp.name, args.out)


if __name__ == "__main__":
  main()
