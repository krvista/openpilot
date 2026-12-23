"""Open-loop, read-only A/B of the upper angle request on one local rlog.zst.

Use the repository's IONIQ 6 N harness. No sockets, card, actuation or CAN.
This does not reconstruct the closed-loop vehicle response. See the report.
"""
import argparse
import csv
from pathlib import Path
import sys

import numpy as np
import zstandard

import replay_cc


def ticks(log, path):
  # Select the latest past observation. Do not use a future model at the start.
  required = {"carState", "carStateSP", "modelV2"}
  topics = required | {"vehicleParameters", "lateralDelay", "liveLocationKalman", "carControl"}
  with path.open("rb") as raw, zstandard.ZstdDecompressor().stream_reader(raw) as src:
    data = src.read()
  events = sorted((m for m in log.Event.read_multiple_bytes(data) if m.which() in topics), key=lambda m: m.logMonoTime)
  past = {}
  for m in events:
    topic = m.which()
    if topic != "carControl":
      past[topic] = m
    elif required <= past.keys():
      yield m, past


def replay(path, variant):
  harness = replay_cc.load_e184()
  base, cd, log = harness.mk_controls(real_vm=True)
  trial, _, _ = harness.mk_controls(real_vm=True)
  from openpilot.selfdrive.controls.lib.confidence_path import ConfidencePath
  # Match the original unfiltered response to a constant lane offset at highway speed.
  factors = (0.5, 0.625, 0.75, 0.875, 1.)
  equal = (1. + 0.35 * 1.432 * (2. / 1.5)**2) / (2. * sum(x**-2 for x in factors) / len(factors))
  limit = equal if variant in ("norm", "normarc") else .55 if variant == "moderate" else .85
  trial.confidence_path = ConfidencePath(limit, use_action=variant in ("arc", "normarc"))
  for s in (base, trial):
    s.sm.alive = {}
    s.sm.seen = {}
    s.sm.recv_frame = {}
  for i, (control, past) in enumerate(ticks(log, path)):
    age = control.logMonoTime - past["modelV2"].logMonoTime
    enabled = control.carControl.latActive and age <= 150_000_000 and control.valid and all(
      past[t].valid and control.logMonoTime - past[t].logMonoTime <= 100_000_000 for t in ("carState", "carStateSP"))
    enabled = bool(enabled and past["modelV2"].valid)
    requests = []
    for s in (base, trial):
      sm = s.sm
      sm.frame = i
      for key, event in past.items():
        sm[key] = getattr(event, key)
        sm.logMonoTime[key] = event.logMonoTime
        sm.alive[key] = event.valid and control.logMonoTime - event.logMonoTime <= 500_000_000
        sm.seen[key] = True
        if sm.alive[key]:
          sm.recv_frame[key] = i
      s.get_lat_active = lambda sm, active=enabled: active
      cc, _ = cd.Controls.state_control(s)
      requests.append(float(cc.actuators.steeringAngleDeg))
    p = trial.confidence_path.last
    yield (i, int(enabled), *requests, int(p is not None), p.lane_weight if p else 0., p.curvature_delta() if p else 0.)


def main():
  ap = argparse.ArgumentParser(description=__doc__)
  ap.add_argument("rlog", type=Path)
  ap.add_argument("--variant", choices=("target", "moderate", "arc", "norm", "normarc"), default="target")
  ap.add_argument("--csv", type=Path, help="write per-tick requests to a new file")
  args = ap.parse_args()
  rows = list(replay(args.rlog, args.variant))
  if not rows:
    ap.error("no carControl with preceding carState, carStateSP and modelV2")
  a = np.asarray(rows)
  if not np.isfinite(a).all():
    raise ValueError("nonfinite request")
  if args.csv:
    with args.csv.open("x", newline="") as f:
      w = csv.writer(f)
      w.writerow(("tick", "active", "base_deg", "trial_deg", "used", "lane_weight", "raw_delta_per_m"))
      w.writerows(rows)
  active = a[:, 1] == 1
  delta = np.abs(a[active, 3] - a[active, 2])
  print(f"{args.variant}  ticks {len(a)}  active {active.sum()}  path {int(a[:, 4].sum())}")
  if delta.size:
    print(f"absolute upper request change in degrees  mean {delta.mean():.5f}  peak {delta.max():.5f}")


if __name__ == "__main__":
  main()
