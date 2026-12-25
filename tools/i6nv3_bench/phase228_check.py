"""Phase 228/229 versus Phase 227, same v29 NPZ and single segment rlog.
Use --phase233 for Phase 233 versus Phase 230 or --phase240 for Phase 240 versus Phase 233.
Screen uses necessary geometry conditions only. Run without --screen for the paired controllers.
"""
import argparse
import json
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np

from tools.i6nv3_bench.phase223_check import chain, samples


def screen(cd, models, t, speeds):
  # Test distinct speed values for the cached profile. Ignore hand/turn/engagement limits
  # to include models which cannot actually reach either path in the controller.
  edges = SimpleNamespace()
  opening = corner = 0
  ts, readers = models
  bounds = np.r_[t.searchsorted(ts), len(t)]
  for i, model in enumerate(readers):
    v = speeds[bounds[i]:bounds[i+1]] / 3.6
    if not len(v):
      continue
    mf = cd._ModelFrame(model, i)
    side = cd._opening_side(edges, mf, True)
    if not np.any((v >= 12.5) & (v < 100./3.6)):
      continue
    opening += int(bool(side))
    if not mf.lane_min_p >= .8 or mf.psi_plan is None or abs(mf.fallback) >= .0004:
      continue
    delta = np.interp(cd._ANT_AFTER, cd._PLAN_T_IDXS, mf.psi_plan) - np.interp(cd._ANT_BEFORE, cd._PLAN_T_IDXS, mf.psi_plan)
    # speed for the initial profile and the current tick may differ
    possible = False
    for speed in np.unique(v):
      kp = delta / (cd._ANT_DT * max(float(speed), 1.))
      entry = cd._curve_entry(kp)
      if entry is not None and 0 < entry[2] < 1 and entry[1] >= .001:
        if any(cd._confirmed_shape(mf, float(s), kp, entry[0], entry[1]) is not None for s in v):
          possible = True
          break
    corner += int(possible)
  return dict(opening=opening, corner=corner)


def compare(archive, rlog, screen_only=False, phase233=False, phase240=False):
  models = samples(rlog)
  _, cd, _ = chain.rc.load_e184().mk_controls()
  with np.load(archive) as d:
    t = d["T"]
    if len(models[0]) < 2 or not np.allclose(models[0], d["model_t20"], atol=1e-6, rtol=0):
      raise ValueError("model timestamp mismatch")
    start = int(t.searchsorted(models[0][0]))
    if start >= len(t) or np.diff(models[0]).max() > .25 or t[-1] - models[0][-1] > .25:
      raise ValueError("model coverage")
    if screen_only:
      return screen(cd, models, t, d['v'])
    raw = abs(d['tq_s'][start:])
    hand = d['pressed'][start:] | (raw >= 120)
    hod, flags = d['hod'][start:], d['hand_flags'][start:] & 7
    # sp fields are held from the previous publication, typically two steps behind.
    recorded = ((hod >= 1) & (hod <= 4)) | (flags != 0) | (np.r_[flags[2:], 0, 0][:len(flags)] != 0)
    wheel = np.stack([d['ang'], d['mdps_ang2_hold']])[:, start:]
  win = f"{start}:{len(t)}"
  base = {"CURVE_PROGRESSIVE_ENTRY": False}
  if not phase240:
    base["LANE_TAPER_DAMP"] = False
  if not (phase233 or phase240):
    base.update(LANE_OPENING_DAMP=False, CURVE_CONFIRMED_TIMING=False)
  with patch.multiple(cd, **base):
    a = chain.run(archive, win=win, models=models)
  with patch.multiple(cd, LANE_TAPER_DAMP=phase233 or phase240, CURVE_PROGRESSIVE_ENTRY=phase240):
    b = chain.run(archive, win=win, models=models)
  hand |= a['driver_pressed'] | b['driver_pressed']
  delta = abs(a['bus'] - b['bus'])
  proxy = b['gain'] * abs(b['bus'] - wheel) - a['gain'] * abs(a['bus'] - wheel)
  expanded = hand | recorded
  padded = np.convolve(expanded.astype(float), np.ones(51), mode='full')[25:25+len(hand)] > 0
  return dict(frames=len(hand), hand=int(hand.sum()), missing=int((hand & ~np.isfinite(proxy).all(axis=0)).sum()),
              active_changes=int((b['bus_on'] != a['bus_on']).sum()), angle_changes=int((delta > .05).sum()),
              max_deg=round(float(np.nanmax(delta)), 3), hand_angle_changes=int((hand & (delta > .05)).sum()),
              hand_gain_up=int((hand & (b['gain'] > a['gain'] + 1e-6)).sum()),
              hand_proxy_up=int((hand & (proxy > 1e-6).any(axis=0)).sum()),
              expanded=int(expanded.sum()), expanded_angle_changes=int((expanded & (delta > .05)).sum()),
              expanded_gain_changes=int((expanded & (abs(a['gain'] - b['gain']) > 1e-6)).sum()),
              expanded_proxy_up=int((expanded & (proxy > 1e-6).any(axis=0)).sum()),
              nearby_angle_changes=int((padded & (delta > .05)).sum()),
              nearby_proxy_up=int((padded & (proxy > 1e-6).any(axis=0)).sum()),
              raw60_angle_changes=int(((raw >= 60) & (delta > .05)).sum()),
              raw60_gain_changes=int(((raw >= 60) & (abs(a['gain'] - b['gain']) > 1e-6)).sum()),
              raw60_proxy_up=int(((raw >= 60) & (proxy > 1e-6).any(axis=0)).sum()))


if __name__ == '__main__':
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument('archive')
  parser.add_argument('rlog')
  group = parser.add_mutually_exclusive_group()
  group.add_argument('--screen', action='store_true')
  group.add_argument('--phase233', action='store_true')
  group.add_argument('--phase240', action='store_true')
  args = parser.parse_args()
  print(json.dumps(compare(args.archive, args.rlog, args.screen, args.phase233, args.phase240)))
