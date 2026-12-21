"""Read steering events on their publication clocks. For step counts use raw events, not aligned samples.

Phase 168 tripwire (--tripwire <archives>): model frames lost while steering, camera frame-interval jitter, and the
calibration yaw of the drive (printed as is). Reads event archives of this tool or route_extract archives."""
import argparse
import os
import sys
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
  "model": _dtype(("frame", "i8"), ("curvature", "f8"), ("lane_l", "f8"), ("lane_r", "f8"), ("eof_ns", "i8")),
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
      data["model"].append((t, valid, m.frameId, m.action.desiredCurvature, left, right, getattr(m, "timestampEof", 0)))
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


MODEL_GAP_NS = 100_000_000   # Phase 168: a model publish gap above this while steering is a flag (frames are 50 ms)
LOG_GAP_NS = 1_000_000_000   # a hole above this in the dense stream is a missing log piece, not a model gap
FRAME_SD_LIMIT_MS = 0.1      # camera frame-interval sd (measured 49.996 ms, sd 0.014 ms)


def model_frame_gaps(t_ns, frame, ref_t_ns, ref_active, *, gap_ns=MODEL_GAP_NS, log_gap_ns=LOG_GAP_NS):
  """Model frames lost while steering: a frame-id jump or a publish gap above gap_ns, counted only when the log is
  continuous across it (no hole above log_gap_ns between the dense reference times: a missing segment jumps 1200 ids)
  and lateral control is active inside it (every drive jumps 15-18 ids at model start, lateral off). ref_t_ns /
  ref_active: a dense stream (carState rows or the 0x110 frames) and lateral active on it. Returns the indices of the
  model frames that follow a gap."""
  t, frame = np.asarray(t_ns, np.int64), np.asarray(frame, np.int64)
  ref, act = np.asarray(ref_t_ns, np.int64), np.asarray(ref_active, bool)
  out = []
  for i in np.flatnonzero((np.diff(frame) > 1) | (np.diff(t) > gap_ns)) + 1:
    a, b = np.searchsorted(ref, t[i - 1], "right"), np.searchsorted(ref, t[i], "right")
    if np.diff(np.r_[t[i - 1], ref[a:b], t[i]]).max() <= log_gap_ns and act[max(a - 1, 0):b].any():
      out.append(i)
  return np.array(out, dtype=np.int64)


def frame_interval_sd_ms(eof_ns, frame):
  """Standard deviation (ms) of the camera frame interval over consecutive frame ids; NaN without EOF stamps."""
  eof, frame = np.asarray(eof_ns, np.int64), np.asarray(frame, np.int64)
  d = np.diff(eof)[(np.diff(frame) == 1) & (eof[1:] > 0) & (eof[:-1] > 0)]
  return float(np.std(d * 1e-6)) if len(d) > 1 else float("nan")


def tripwire(data):
  """Phase 168 check of one archive: an event archive of this tool (model + tx) or a route_extract archive (100 Hz
  rows: T, model_frame, lat; no EOF stamps there, so no interval sd). Returns frames, gaps, the gap times (s), the
  frame-interval sd (ms), the calibration yaw (deg, route archives only) and flag. ValueError for an archive without
  model frames (an older extractor): it cannot be checked, which is not the same as clean."""
  yaw = sd = float("nan")
  if not (all(k in data for k in ("T", "model_frame", "lat")) or all(k in data for k in ("model", "tx"))):
    raise ValueError("no model frames in this archive (needs T / model_frame / lat rows, or model and tx events)")
  if "model_frame" in data:
    t = np.round(np.asarray(data["T"], float) * 1e9).astype(np.int64)
    mf = np.asarray(data["model_frame"], np.int64)
    new = np.flatnonzero((np.diff(mf) != 0) & (mf[1:] >= 0)) + 1
    mt, frame, ref, act = t[new], mf[new], t, data["lat"]
    if "cal_yaw" in data:
      yaw = float(np.degrees(np.nanmedian(np.asarray(data["cal_yaw"], float))))
  else:
    model, tx = data["model"], data["tx"]
    mt, frame, ref, act = model["t_ns"], model["frame"], tx["t_ns"], tx["active"] > 0
    if "eof_ns" in model.dtype.names:
      sd = frame_interval_sd_ms(model["eof_ns"], frame)
  gaps = model_frame_gaps(mt, frame, ref, act)
  return dict(frames=int(len(mt)), gaps=int(len(gaps)), gap_t=[round(float(mt[i]) * 1e-9, 2) for i in gaps],
              frame_sd_ms=sd, cal_yaw_deg=yaw, flag=bool(len(gaps) or sd > FRAME_SD_LIMIT_MS))


def main():
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument("rlog", nargs="?", help="one rlog segment")
  parser.add_argument("out", nargs="?", type=Path, help="new event archive (.npz)")
  parser.add_argument("--tripwire", nargs="+", type=Path, metavar="NPZ",
                      help="check archives; exit status 1 on a flag, 2 when an archive could not be checked")
  args = parser.parse_args()
  if args.tripwire:
    flags = unchecked = 0
    for path in args.tripwire:
      try:
        with np.load(path, allow_pickle=False) as data:
          r = tripwire(data)
      except ValueError as e:
        unchecked += 1
        print(f"{path.name}: NOT CHECKED ({e})")
        continue
      flags += r["flag"]
      print(f"{path.name}: model frames {r['frames']}, gaps while steering {r['gaps']} {r['gap_t'] or ''}, "
            f"frame interval sd {r['frame_sd_ms']:.3f} ms, calibration yaw {r['cal_yaw_deg']:.3f} deg"
            f"{'  FLAG' if r['flag'] else ''}")
    print(f"{len(args.tripwire)} archives, {flags} flagged, {unchecked} not checked")
    sys.exit(1 if flags else 2 if unchecked else 0)
  if args.rlog is None or args.out is None:
    parser.error("give an rlog and a new .npz path, or --tripwire")
  if args.out.suffix != ".npz" or args.out.exists():
    parser.error("choose a new .npz path")
  data = extract_events(LogReader(args.rlog))
  with NamedTemporaryFile(dir=args.out.parent) as temp:
    np.savez_compressed(temp, **data)
    temp.flush()
    os.link(temp.name, args.out)


if __name__ == "__main__":
  main()
