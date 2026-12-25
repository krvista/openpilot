"""Compare Phase 221 and 223 on a single segment with its recorded model geometry.
Run from repo root with PYTHONPATH=.:opendbc_repo. Supply the same segment's route_extract npz and rlog.zst.
"""
import argparse

import numpy as np
import zstandard as zstd

from openpilot.cereal import log
from tools.i6nv3_bench import replay_chain as chain


def samples(path):
  with open(path, "rb") as f, zstd.ZstdDecompressor().stream_reader(f) as reader:
    events = log.Event.read_multiple_bytes(reader.read())
  times, models = [], []
  for i, e in enumerate(events):
    if not i:
      t0 = e.logMonoTime * 1e-9
    if e.which() == "modelV2" and e.valid:
      times.append(e.logMonoTime * 1e-9 - t0)
      models.append(e.modelV2)
  if not times or np.any(np.diff(times) < 0):
    raise ValueError("missing or unordered modelV2")
  return np.array(times), models


def profile(archive, rlog):
  """Geometry only. No claim about actual tyre clearance or closed-loop error."""
  times, models = samples(rlog)
  _, cd, _ = chain.rc.load_e184().mk_controls()
  with np.load(archive) as d:
    idx = np.searchsorted(d["T"], times, side="right") - 1
    speeds, engaged = d["v"][idx] / 3.6, d["lat"][idx]
    if not np.allclose(times, d["model_t20"], atol=1e-6, rtol=0):
      raise ValueError("model timestamps do not match the segment")
  errors, delays = [], []
  blocked = changed = not_reached = 0
  for i, m in enumerate(models):
    v = speeds[i]
    if idx[i] < 0 or not engaged[i] or not cd.ANT_V_MS[0] < v < cd.ANT_V_MS[-1]:
      continue
    mf = cd._ModelFrame(m, i)
    dist = float(np.clip(v * cd.LANE_CENTER_T_S, *cd.LANE_CENTER_L_M))
    pv = mf.lane_preview(dist)
    if pv and mf.lane_min_p > cd.LANE_CENTER_PROB[0] and all(cd.LANE_CENTER_WIDTH_M[0] <= w <= cd.LANE_CENTER_WIDTH_M[1] for w in pv[3:]):
      if abs(pv[4] / pv[3] - 1.) <= cd.LANE_CENTER_WIDTH_RATIO:
        errors.append(abs(pv[0]))
        blocked += int(not mf.width_consistent(dist))
        changed += int(abs(pv[4] - pv[3]) >= cd.LANE_OPEN_LOG_M)
    psi = mf.psi_plan
    if psi is None or mf.lane_min_p <= cd.ANT_LANE_PROB[0]:
      continue
    kp = (np.interp(cd._ANT_AFTER, cd._PLAN_T_IDXS, psi) - np.interp(cd._ANT_BEFORE, cd._PLAN_T_IDXS, psi)) / (cd._ANT_DT * v)
    j = int(np.argmax(abs(kp)))
    signed = kp * np.sign(kp[j])
    peak, start = signed[j], signed[0]
    if peak <= max(start, cd.ANT_ENTRY_K[0]):
      continue
    threshold = start + max(cd.ANT_START_FRAC * (peak - start), cd.ANT_START_MIN_K)
    if threshold > peak:
      not_reached += 1
      continue
    k = int(np.argmax(signed[:j + 1] >= threshold))
    t = cd._ANT_TAU[k]
    if cd.ANT_ENTRY_T_S[1] < t <= cd.ANT_ENTRY_T_S[0]:
      delays.append(1000 * (t - cd._ANT_TAU[k - 1]) * (signed[k] - threshold) / (signed[k] - signed[k - 1]))
  return dict(model_frames=len(times), lane_samples=len(errors), width_delta_ge_40cm=changed, interior_reject=blocked,
              logged_model_abs_center_p95_m=round(float(np.percentile(errors, 95)), 3) if errors else None,
              unreachable=not_reached, onset_samples=len(delays),
              grid_delay_median_ms=round(float(np.median(delays)), 2) if delays else None)


def compare(archive, rlog):
  models = samples(rlog)
  with np.load(archive) as d:
    t = d["T"]
    if len(t) < 2 or not np.allclose(models[0], d["model_t20"], atol=1e-6, rtol=0):
      raise ValueError("model timestamps do not match the segment")
    start = int(np.searchsorted(t, models[0][0]))
    if start >= len(t) or np.diff(models[0]).max() > 0.25 or t[-1] - models[0][-1] > 0.25:
      raise ValueError("missing model coverage")
    hand = (d["pressed"] | (abs(d["tq_s"]) >= 120))[start:]
    wheel = d["ang"][start:]
    s2 = d["mdps_ang2_hold"][start:]
  _, cd, _ = chain.rc.load_e184().mk_controls()
  settings = cd.LANE_CHECK_INTERIOR, cd.CURVE_ONSET_INTERP, cd.LANE_OPENING_DAMP, cd.CURVE_CONFIRMED_TIMING, cd.LANE_TAPER_DAMP
  try:
    cd.LANE_OPENING_DAMP = cd.CURVE_CONFIRMED_TIMING = cd.LANE_TAPER_DAMP = False
    results = []
    for width, onset in [(False, False), (True, False), (False, True), (True, True)]:
      cd.LANE_CHECK_INTERIOR, cd.CURVE_ONSET_INTERP = width, onset
      results.append(chain.run(archive, win=f"{start}:{len(t)}", models=models))
  finally:
    cd.LANE_CHECK_INTERIOR, cd.CURVE_ONSET_INTERP, cd.LANE_OPENING_DAMP, cd.CURVE_CONFIRMED_TIMING, cd.LANE_TAPER_DAMP = settings
  base = results[0]
  rows = {}
  for name, trial in zip(("width", "timing", "both"), results[1:], strict=True):
    mask = hand | base["driver_pressed"] | trial["driver_pressed"]
    delta = abs(trial["bus"] - base["bus"])
    increase = np.zeros(len(hand), bool)
    peak = 0.
    for sensor in (wheel, s2):
      error = trial["gain"] * abs(trial["bus"] - sensor) - base["gain"] * abs(base["bus"] - sensor)
      increase |= error > 1e-6
      peak = max(peak, float(np.max(error[mask & np.isfinite(error)], initial=0.)))
    rows[name] = dict(frames=len(hand), active=int(base["bus_on"].sum()), hand=int(mask.sum()),
                      missing_s2=int(sum(mask & ~np.isfinite(s2))),
                      active_changes=int(sum(trial["bus_on"] != base["bus_on"])),
                      angle_changes=int(sum(delta > 0.05)), max_deg=round(float(np.nanmax(delta)), 2),
                      hand_gain_up=int(sum(mask & (trial["gain"] > base["gain"] + 1e-6))),
                      hand_force_up=int(sum(mask & increase)), max_proxy_increase=round(peak, 5))
  return rows


if __name__ == "__main__":
  p = argparse.ArgumentParser(description=__doc__)
  p.add_argument("archive")
  p.add_argument("rlog")
  p.add_argument("--profile", action="store_true", help="summarise recorded lane geometry and onset discretisation only")
  args = p.parse_args()
  print((profile if args.profile else compare)(args.archive, args.rlog))
