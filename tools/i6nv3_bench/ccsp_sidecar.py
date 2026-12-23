"""Phase 166: the route_extract v18 carControlSP columns for an npz that was extracted before v18.

cc_fade / cc_corner / cc_corner_add / cc_slip (carControlSP.pressFadeDeg / cornerAhead / cornerAheadAddDeg /
slipHoldSide; v20: cc_avoid_wh = laneAvoidWithheldDeg, 0 in logs without the field; v23: cc_share_wh / cc_share_in /
cc_share_why = its parts and the inner share's reasons; v24: cc_lat_cap / cc_lane_open / cc_pitch_d1s = the request on
the lateral-acceleration limit, the lane opening to a side and the 1 s pitch change, see route_extract.py) on the grid of
an existing route
npz, read from the route's rlogs - all of them or any subset of segments (a window), in any order. cc_ok marks the
frames the given segments cover; the others read 0. The result is what replay_cc.py --feed takes.

The npz grid is log time minus the time of the route's first message, which a subset of segments does not contain. It is
recovered from the carState times of the first segment read: the intervals between consecutive carState messages are a
fingerprint that fits the grid at one place only; every other segment must then land on the grid as well.

Usage (repo root): PYTHONPATH=.:opendbc_repo python tools/i6nv3_bench/ccsp_sidecar.py ROUTE.npz OUT.npz RLOG [RLOG ...]
"""
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from route_extract import ccsp_fields, log_fields, share_fields  # noqa: E402

TOL_S = 1e-7        # log times are ns; grid and log agree to rounding
GAP_S = 0.5         # segments whose log times are closer than this are contiguous (the hold carries across them)
FINGERPRINT = 200   # carState intervals used to find the place on the grid
COLS = ("cc_fade", "cc_corner", "cc_corner_add", "cc_slip", "cc_avoid_wh")
SHARE_COLS = ("cc_share_wh", "cc_share_in", "cc_share_why")   # v23 (optional: 0 in logs without them)
LOG_COLS = ("cc_lat_cap", "cc_lane_open", "cc_pitch_d1s")     # v24 (optional: 0 in logs without them)


def route_t0(T, cs_t, k=FINGERPRINT):
  """The route's first-message time, from the carState log times cs_t (s) of one segment and the npz grid T."""
  k = min(k, len(cs_t) - 1)
  if k < 2 or len(T) <= k:
    raise ValueError("too few carState messages to align")
  da, dT = np.diff(cs_t[:k + 1]), np.diff(T)
  cand = np.arange(len(dT) - k + 1)
  for i in range(k):
    cand = cand[np.abs(dT[cand + i] - da[i]) < TOL_S]
    if not len(cand):
      break
  if len(cand) != 1:
    raise ValueError(f"segment fits the npz grid at {len(cand)} places (not this route's npz, or a parked segment)")
  return float(cs_t[0] - T[cand[0]])


def sidecar(T, segments):
  """T: the npz grid; segments: one iterable of log messages per rlog. Returns the dict of COLS + SHARE_COLS + LOG_COLS +
  cc_ok (len(T))."""
  T = np.asarray(T, float)
  segs = []   # (first carState time, last carState time, carState times, carControlSP rows)
  for msgs in segments:
    cs, rows = [], []
    for m in msgs:
      w = m.which()
      if w == "carState":
        cs.append(m.logMonoTime * 1e-9)
      elif w == "carControlSP":
        rows.append((m.logMonoTime * 1e-9, *ccsp_fields(m.carControlSP), *share_fields(m.carControlSP),
                     *log_fields(m.carControlSP)))
    if cs:
      cs = np.sort(np.array(cs))
      segs.append((cs[0], cs[-1], cs, rows))
  if not segs:
    raise ValueError("no carState in the given logs")
  segs.sort(key=lambda s: s[0])
  t0 = route_t0(T, segs[0][2])
  for _, _, cs, _ in segs:   # every segment's carState must be rows of this npz
    rel = cs - t0
    j = np.clip(np.searchsorted(T, rel - TOL_S), 0, len(T) - 1)
    if np.abs(T[j] - rel).max() > TOL_S:
      raise ValueError("a segment does not lie on the npz grid (logs of another route?)")
  A = np.array(sorted(r for s in segs for r in s[3]), float).reshape(-1, 1 + len(COLS) + len(SHARE_COLS) + len(LOG_COLS))
  out = {k: np.zeros(len(T)) for k in COLS + SHARE_COLS + LOG_COLS}
  ok = np.zeros(len(T), bool)
  if len(A):
    i = np.searchsorted(A[:, 0] - t0, T, side="right") - 1   # the last carControlSP at or before the frame (as v18)
    blocks = []                                              # contiguous runs of segments
    for lo, hi, _, _ in segs:
      if blocks and lo - blocks[-1][1] < GAP_S:
        blocks[-1][1] = max(blocks[-1][1], hi)
      else:
        blocks.append([lo, hi])
    for lo, hi in blocks:
      m = (T >= lo - t0 - TOL_S) & (T <= hi - t0 + TOL_S)
      ok[m] = (i[m] >= 0) & (A[np.clip(i[m], 0, len(A) - 1), 0] >= lo)   # held from inside the run, not across a gap
    ii = np.clip(i, 0, len(A) - 1)
    for c, k in enumerate(COLS + SHARE_COLS + LOG_COLS):
      out[k] = np.where(ok, A[ii, c + 1], 0.0)
  for k in ("cc_slip", "cc_share_why", "cc_lane_open"):
    out[k] = out[k].astype(np.int64)
  out["cc_lat_cap"] = out["cc_lat_cap"] > 0.5
  out["cc_ok"] = ok
  return out


def main(npz, out, *rlogs):
  from openpilot.tools.lib.logreader import LogReader
  T = np.load(npz, allow_pickle=True)["T"]
  d = sidecar(T, (LogReader(f) for f in rlogs))
  np.savez_compressed(out, **d)
  ok = d["cc_ok"]
  print(f"{os.path.basename(npz)}: {len(rlogs)} logs, frames covered {int(ok.sum())} / {len(T)}, "
        + ", ".join(f"{k} != 0: {int((d[k][ok] != 0).sum())}" for k in COLS))


if __name__ == "__main__":
  if len(sys.argv) < 4:
    print(__doc__)
    raise SystemExit(0 if len(sys.argv) == 2 and sys.argv[1] in ("-h", "--help") else 1)
  main(*sys.argv[1:])
