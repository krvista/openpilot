"""Measure the combined lane share at the final packed 0x110 in a fixed-input replay.

From the repository root, on trusted route_extract v22 archives:
  PYTHONPATH=.:opendbc_repo python -m tools.i6nv3_bench.lane_contribution drive.npz

One JSON record per drive. Two fresh controllers run from frame zero. Only the
CarControlSP.laneAvoidWithheldDeg input differs. The share combines the curve and
inner-margin terms. This does not re-run controlsd or estimate EPS torque, gateway
forwarding or lane motion. A logged match means active, angle and gain agree at
that tick, not that the counterfactual was observed.

Requests of at least half a CAN step count. Coverage is the sum of same-direction
contributions, individually limited to the requested amount, divided by the sum
of absolute requests. Both use the controller's input cap. Excess and opposite
steps never pay off another tick. The raw denominator is shown separately.
Rounded step-tick totals separately show the size before and after the fade
weight. They are not a causal breakdown of later gates. The segment table
is sliced from the continuous replay, without resetting the controller. It is
null in older archives lacking sg. Re-extract with route_extract.main to get it.
A zero-gain command still has an angle. Only pairs active on both sides contribute
to angle statistics. Transition and zero-gain counts are reported separately.

Partial means same direction but below the nearest 0.1 degree step of the
capped request. The gap counters describe coincident conditions, not causes.
Curve subsets use a centered 50-tick mean of k_meas for offline scoring only.
"""
import argparse
import json
from pathlib import Path
from typing import NamedTuple

import numpy as np

from tools.i6nv3_bench import replay_cc as rc


class Trace(NamedTuple):
  active: np.ndarray
  angle: np.ndarray     # decoded from the final 0x110, NaN when it is absent
  gain: np.ndarray
  la: np.ndarray        # intermediate lane add in 0.1 degree steps
  pt: np.ndarray        # downstream pre-turn adjustment in 0.1 degree steps
  weight: np.ndarray    # controller fade weight before play and step limits


def replay(route):
  """Same feed as replay_cc --cmd used --mdps hold --slip logged --mdps-zero logged."""
  required = ('cc_used cc_fade cc_corner cc_corner_add cc_slip cc_avoid_wh mz_fast mz_nb '
              'mdps_ang2_hold mdps_step_can v_raw cb_req_hold tx_step_angle tx_step_gain tx_step_active '
              'k_meas v lat lb rb lcs hod pressed tq_s fcam_l fcam_r fcam_ql fcam_qr').split()
  if route.n == 0 or int(route.d.get('version', 0)) < 22 or route.mdps_col != 'mdps_ang2_hold' or route.cmd_col != 'cc_used':
    raise ValueError('need a nonempty v22 route with held STEERING_ANGLE_2 and cc_used')
  if np.size(route.d.get('seg_err', [])):
    raise ValueError('incomplete extraction: inspect seg_err before replay')
  missing = sorted(set(required) - route.series)
  if missing:
    raise ValueError('missing or misaligned inputs: ' + ', '.join(missing))
  feed = rc.load_feed(route, 'auto')
  if not feed['cc_ok'].all() or not np.isfinite(feed['cc_avoid_wh']).all():
    raise ValueError('incomplete or nonfinite lane share feed')
  zero = rc.mdps_zero_source(route, 'logged')
  harness = rc.load_e184()
  cars = (harness.Car(), harness.Car())
  traces = tuple(Trace(*(np.empty(route.n, dtype) for dtype in (bool, float, float, np.int16, np.int16, float))) for _ in cars)
  for i in range(route.n):
    kw, wm, hod = route.inputs(i, harness.GEAR)
    kw.update(wiper_mode=wm, hod_state=hod, mdps_zero_fast=zero[i], slip_hold_side=int(feed['cc_slip'][i]),
              press_fade_deg=feed['cc_fade'][i], corner_ahead=feed['cc_corner'][i], corner_ahead_add_deg=feed['cc_corner_add'][i])
    for car, trace, share in zip(cars, traces, (feed['cc_avoid_wh'][i], 0.), strict=True):
      car.step(**kw, lane_avoid_withheld_deg=share)
      trace.active[i], trace.angle[i], trace.gain[i] = rc.lkas_alt(car.msgs)
      trace.la[i], trace.pt[i], trace.weight[i] = car.cc.la_q, car.cc.pto_c, car.cc.la_w
  if traces[1].la.any():
    raise RuntimeError('unexpected lane add on the zero-share path')
  return traces


def _count(mask):
  return int(np.count_nonzero(mask))


def _coverage(request, contribution):
  """The denominator and numerator have units of degree-ticks, not degrees per second."""
  target = np.abs(request)
  directed = np.sign(request) * contribution
  amount = float(np.clip(directed, 0., target).sum())
  total = float(target.sum())
  partial = (directed > 0) & (np.rint(10 * directed) < np.rint(10 * target))
  return dict(same=_count(directed > 0), partial=_count(partial), opposite=_count(directed < 0), unchanged=_count(directed == 0),
              credited_deg_ticks=amount, coverage=amount / total if total else None)


def _curve_masks(d, request):
  # Match the bench's centered 0.5 s curvature filter. Avoid a longer output
  # than the input on short clips and exclude rows with missing curvature.
  raw = np.asarray(d['k_meas'], float)
  finite = np.isfinite(raw)
  width = min(50, len(raw))
  k = np.convolve(np.where(finite, raw, 0.), np.ones(width) / width, 'same')
  # Positive measured curvature is right, positive wheel angle is left.
  outward = (finite & (np.abs(k) >= .001) & (request * k > 0) & (d['v'] >= 30) & (d['v'] < 85)
             & (d['lat'] == 1) & (d['hod'] == 0) & (d['pressed'] == 0) & (np.abs(d['tq_s']) < 60)
             & (d['lb'] == 0) & (d['rb'] == 0) & (d['lcs'] == 0))
  # The far line can be saturated. Reserved quality codes are not measurements.
  inside = np.where(k > 0, d['fcam_r'], -d['fcam_l'])
  quality = np.where(k > 0, d['fcam_qr'], d['fcam_ql'])
  return outward, outward & (quality == 3) & (inside > .50) & (inside < .94 + .30)


def summarize(d, head, zero, cap_deg, step_cap):
  raw = np.asarray(d['cc_avoid_wh'], float)
  req = np.clip(raw, -cap_deg, cap_deg)
  issued = np.abs(raw) >= .05
  paired = head.active & zero.active
  net = np.round((head.angle - zero.angle) * 10) / 10
  add = head.la / 10.
  # Compare in CAN steps. A gate, hand or bus window can also limit the add.
  gap = (np.rint(10 * req) - head.la) * np.sign(req) > 0
  step = np.diff(head.la, prepend=0)
  at_cap = (step * np.sign(req) == step_cap) & np.r_[False, head.active[:-1]]
  changed = paired & (net != 0)
  logged = d['tx_step_active'] == 2
  match = (logged & head.active & (np.abs(head.angle - d['tx_step_angle']) < .05)
           & (np.abs(head.gain - d['tx_step_gain']) < .002))

  target_steps = np.abs(np.rint(10 * req))
  weighted_steps = np.abs(np.rint(10 * (head.weight * req)))
  credited_steps = np.clip(head.la * np.sign(req), 0, target_steps)

  def steps(m):
    return dict(request_step_ticks=int(target_steps[m].sum()),
                weight_loss_step_ticks=int((target_steps[m] - weighted_steps[m]).sum()),
                credited_lane_step_ticks=int(credited_steps[m].sum()))

  def metrics(mask):
    m = mask & paired & issued
    final = _coverage(req[m], net[m])
    denom = float(np.abs(raw[m]).sum())
    return dict(ticks=_count(m), **steps(m), above_cap=_count(m & (np.abs(raw) > cap_deg)),
                raw_deg_ticks=denom, capped_deg_ticks=float(np.abs(req[m]).sum()),
                la_q=_coverage(req[m], add[m]), final=final,
                la_gap=_count(m & gap), la_gap_zero_weight=_count(m & gap & (head.weight == 0)),
                la_gap_at_step_cap=_count(m & gap & at_cap),
                final_vs_raw=final['credited_deg_ticks'] / denom if denom else None,
                same_direction_gain_zero=_count(m & (net * req > 0) & (head.gain == 0)))

  outward, near = _curve_masks(d, req)
  segments = None
  if 'sg' in d:
    if np.shape(d['sg']) != raw.shape or not np.issubdtype(np.asarray(d['sg']).dtype, np.integer):
      raise ValueError('expected one integer sg per carState')
    segments = []
    selected = paired & issued & near
    for segment in np.unique(d['sg'][selected]):
      use = selected & (d['sg'] == segment)
      segments.append(dict(segment=int(segment), ticks=_count(use), **steps(use)))
  return dict(near_by_segment=segments, ticks=len(raw), cap_deg=cap_deg, step_cap_deg=step_cap / 10., requested=_count(issued),
              logged_active=_count(logged), logged_active_match=_count(match),
              logged_missing=_count(d['tx_step_active'] < 0),
              head_missing=_count(~np.isfinite(head.angle)), zero_missing=_count(~np.isfinite(zero.angle)),
              head_only_active=_count(head.active & ~zero.active), zero_only_active=_count(zero.active & ~head.active),
              both_active=_count(paired), angle_changed=_count(changed),
              gain_changed=_count(paired & (np.abs(head.gain - zero.gain) > .002)),
              changed_without_request=_count(changed & ~issued),
              beyond_la_and_pt=_count(paired & (np.abs(net - add - (head.pt - zero.pt) / 10.) > .05)),
              all_requests=metrics(issued), logged_exact_requests=metrics(match),
              quiet_curve_outward=metrics(outward), quiet_curve_outward_inner_lt30cm=metrics(near))


def run(path):
  from opendbc.car.hyundai.values import CarControllerParams as P
  if not P.LANE_AVOID_RELEASE_OFF_WIRE:
    raise ValueError('lane add is disabled in this controller')
  route = rc.Route(path, cmd='used', mdps='hold')
  head, zero = replay(route)
  return dict(commit=str(route.d.get('commit', '')), version=int(route.d['version']),
              **summarize(route.d, head, zero, P.LANE_AVOID_OFF_WIRE_MAX_DEG, P.LANE_AVOID_OFF_WIRE_STEPS))


def main():
  parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
  parser.add_argument('routes', type=Path, nargs='+')
  for path in parser.parse_args().routes:
    print(json.dumps(dict(route=path.name, **run(path)), allow_nan=False), flush=True)


if __name__ == '__main__':
  main()
