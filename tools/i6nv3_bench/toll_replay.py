"""Phase 224–227 single-process experiments. No patches outside the replay context.
Run with a v29 archive and matching rlog as in phase223_check.py, optionally --at SEC.
"""
import argparse
import json
from unittest.mock import patch

import numpy as np

from tools.i6nv3_bench.phase223_check import samples, chain


class Recovery:
  """Phase 224. Confirm three distinct good models only after a short-lived recovery failed."""
  def __init__(self):
    self.key = None
    self.good = 3
    self.unstable = False
    self.block = False

  def update(self, key, good):
    if self.key != key:
      self.key = key
      if not good:
        self.unstable |= 0 < self.good < 3
        self.good = 0
      else:
        self.good = min(3, self.good + 1)
        if self.good == 3:
          self.unstable = False
      self.block = good and self.unstable
    return self.block


def geometry(cd, mf, speed):
  dist = float(np.clip(speed * cd.LANE_CENTER_T_S, *cd.LANE_CENTER_L_M))
  pv = mf.lane_preview(dist)
  if pv is None:
    return False, False
  _, center, plan, near, far = pv
  lo, hi = cd.LANE_CENTER_WIDTH_M
  valid = (lo <= near <= hi and lo <= far <= hi and abs(far / near - 1.) <= cd.LANE_CENTER_WIDTH_RATIO
           and mf.width_consistent(dist))
  # Phase 225. A widening or pinch alone can be symmetric. Require disagreement with the plan too.
  conflict = abs(far - near) >= cd.LANE_OPEN_LOG_M and abs(plan - center) >= 0.5
  return valid and mf.lane_min_p > cd.LANE_CENTER_PROB[0], conflict


def trial(cd, archive, models, win, mode):
  center, profile = cd.Controls._lane_center, cd.Controls._ant_profile
  recovery = Recovery()
  blocked = set()

  def lane(self, mf, cs, k_action, usable_ctx):
    nonlocal recovery
    if not usable_ctx or cs.vEgo <= cd.LANE_CENTER_SPEED_MS[0]:
      recovery = Recovery()
    else:
      good, conflict = geometry(cd, mf, cs.vEgo)
      if (mode == 224 and recovery.update(mf.key, good)) or (mode == 225 and good and conflict):
        blocked.add(mf.key)
        usable_ctx = False
    return center(self, mf, cs, k_action, usable_ctx)

  def anticipate(self, mf, v):
    kp = profile(self, mf, v)
    # Phase 226. Keep the exit profile even if the forecast entry conflicts with the lane.
    if kp is not None and self._ant_entry is not None and self._ant_entry[2] > 0 and geometry(cd, mf, v)[1]:
      blocked.add(mf.key)
      self._ant_entry = None
    return kp

  with patch.object(cd.Controls, '_lane_center', lane if mode in (224, 225) else center), \
       patch.object(cd.Controls, '_ant_profile', anticipate if mode == 226 else profile):
    return chain.run(archive, win=win, models=models), len(blocked)


def width_screen(archive, rlog):
  """Pre-screen at controller rate. Includes driver presses, blinkers, lane changes and dropout."""
  times, readers = samples(rlog)
  _, cd, _ = chain.rc.load_e184().mk_controls()
  with np.load(archive) as d:
    t, v, lat = d['T'], d['v'], d['lat']
    if not len(times) or not np.allclose(times, d['model_t20'], rtol=0, atol=1e-6):
      raise ValueError('model timestamp mismatch')
  indices = np.searchsorted(times, t, side='right') - 1
  count, previous = 0, -1
  rejected = []
  for j in np.flatnonzero((indices >= 0) & (v > cd.LANE_CENTER_SPEED_MS[0] * 3.6) & lat):
    if indices[j] != previous:
      previous = indices[j]
      mf = cd._ModelFrame(readers[previous], previous)
    if mf.lane_min_p <= cd.LANE_CENTER_PROB[0]:
      continue
    dist = min(cd.LANE_CENTER_L_M[1], max(cd.LANE_CENTER_L_M[0], cd.LANE_CENTER_T_S * v[j] / 3.6))
    pv = mf.lane_preview(dist)
    lo, hi = cd.LANE_CENTER_WIDTH_M
    if pv and lo <= pv[3] <= hi and lo <= pv[4] <= hi and abs(pv[4] / pv[3] - 1.) <= cd.LANE_CENTER_WIDTH_RATIO:
      count += 1
      if not mf.width_consistent(dist):
        rejected.append(round(float(t[j] - t[0]), 3))
  return dict(frames=len(t), eligible=count, rejected_s=rejected)


def compare(archive, rlog, at=None, baseline_check=False, phase223=False):
  """Use current settings, or reproduce the original Phase 223 trial with both switches on."""
  _, cd, _ = chain.rc.load_e184().mk_controls()
  with patch.object(cd, 'LANE_CHECK_INTERIOR', phase223 or cd.LANE_CHECK_INTERIOR), \
       patch.object(cd, 'CURVE_ONSET_INTERP', phase223 or cd.CURVE_ONSET_INTERP), \
       patch.object(cd, 'LANE_OPENING_DAMP', not phase223 and cd.LANE_OPENING_DAMP), \
       patch.object(cd, 'CURVE_CONFIRMED_TIMING', not phase223 and cd.CURVE_CONFIRMED_TIMING), \
       patch.object(cd, 'LANE_TAPER_DAMP', not phase223 and cd.LANE_TAPER_DAMP):
    return _compare(cd, archive, rlog, at, baseline_check)


def _compare(cd, archive, rlog, at, baseline_check):
  models = samples(rlog)
  with np.load(archive) as d:
    t = d["T"]
    if at is not None:
      at += t[0]
    if len(models[0]) < 2 or not np.allclose(models[0], d["model_t20"], rtol=0, atol=1e-6):
      raise ValueError("model timestamp mismatch")
    start = int(t.searchsorted(max(models[0][0], at - 10 if at is not None else t[0])))
    end = len(t) if at is None else int(t.searchsorted(at + 8))
    if end <= start or np.diff(models[0]).max() > .25 or t[end-1] - models[0][-1] > .25:
      raise ValueError("incomplete coverage")
    hand = (d["pressed"] | (abs(d["tq_s"]) >= 120))[start:end]
    wheels = np.stack((d["ang"], d["mdps_ang2_hold"]))[:, start:end]
  win = f"{start}:{end}"
  base = chain.run(archive, win=win, models=models)
  rows = dict(frames=end-start, floor=int(base['pf_on'].sum()), assisted=int(base['pf_return'].sum()),
              passive=int((base['lat'].astype(bool) & ~base['bus_on']).sum()))
  if baseline_check:
    with patch.object(cd, 'LANE_CHECK_INTERIOR', False), patch.object(cd, 'CURVE_ONSET_INTERP', False), \
         patch.object(cd, 'LANE_OPENING_DAMP', False), patch.object(cd, 'CURVE_CONFIRMED_TIMING', False), \
         patch.object(cd, 'LANE_TAPER_DAMP', False):
      previous = chain.run(archive, win=win, models=models)
    base, candidate = previous, base
  for mode in ((223,) if baseline_check else (224, 225, 226)):
    if mode == 223:
      alt, count = candidate, None
    else:
      alt, count = trial(cd, archive, models, win, mode)
    h = hand | base['driver_pressed'] | alt['driver_pressed']
    diff = abs(alt['bus'] - base['bus'])
    force = lambda x: x['gain'] * abs(x['bus'] - wheels)  # noqa: E731
    rows[str(mode)] = dict(models=count, cmd=int((abs(alt['cmd'] - base['cmd']) > 1e-5).sum()),
                           bus=int((diff > .05).sum()), peak=round(float(np.nanmax(diff)), 3),
                           active=int((alt['bus_on'] != base['bus_on']).sum()),
                           hand=int(h.sum()), missing=int((h & ~np.isfinite(wheels).all(axis=0)).sum()),
                           gain_up=int((h & (alt['gain'] > base['gain'] + 1e-6)).sum()),
                           force_up=int((h & (force(alt) > force(base) + 1e-6).any(axis=0)).sum()))
  return rows


if __name__ == '__main__':
  p = argparse.ArgumentParser(description=__doc__)
  p.add_argument('archive')
  p.add_argument('rlog')
  p.add_argument('--width-screen', action='store_true', help='screen whole segment for intermediate-width rejections')
  p.add_argument('--at', type=float, help='seconds from first carState, replay -10 to +8 s within this segment')
  p.add_argument('--phase223', action='store_true', help='use original Phase 223 width and onset switches')
  p.add_argument('--baseline-check', action='store_true', help='compare Phase 223 to Phase 221 instead of screening candidates')
  args = p.parse_args()
  if args.width_screen and (args.at is not None or args.baseline_check or args.phase223):
    p.error('--width-screen requires a full segment without other options')
  result = (width_screen(args.archive, args.rlog) if args.width_screen else
            compare(args.archive, args.rlog, args.at, args.baseline_check, args.phase223))
  print(json.dumps(result))
