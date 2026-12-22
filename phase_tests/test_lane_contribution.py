"""Synthetic fixed-input lane-share checks. No drive archives or device needed."""
import io
import json

import numpy as np
import pytest

from tools.i6nv3_bench import lane_contribution as lane


def drive(n):
  i = np.arange(n)
  d = {k: np.zeros(n) for k in ('tq_s ang cc_used pressed lb rb a_ego gas bsl bsr rate hod lcs '
                                 'cc_fade cc_corner cc_corner_add cc_slip mz_fast mz_nb mdps_ang2_hold '
                                 'mdps_step_can cb_req_hold tx_step_angle cc_avoid_wh').split()}
  d.update(version=22, T=i * .01, v=np.full(n, 72.), v_raw=np.full(n, 20.), lat=np.ones(n, bool),
           lane_min=np.full(n, .95), cb_lvl2=np.full(n, 2), mdps_active=np.full(n, 2), lfa_sym=np.zeros(n),
           mads_enabled=np.ones(n, bool), cruise=np.ones(n, bool), tx_step_gain=np.full(n, .8),
           tx_step_active=np.full(n, 2), k_meas=np.full(n, .004), fcam_l=np.full(n, -2.0248375),
           fcam_r=np.full(n, 1.14), fcam_ql=np.full(n, 3), fcam_qr=np.full(n, 3))
  return d


def trace(n):
  return lane.Trace(np.ones(n, bool), np.zeros(n), np.full(n, .8), np.zeros(n, int), np.zeros(n, int), np.ones(n))


def archive(d):
  data = io.BytesIO()
  np.savez(data, **d)
  data.seek(0)
  return data


def test_cap_direction_and_downstream_cancellation():
  d = drive(4)
  d['cc_avoid_wh'][:] = [5., -1., .4, .049]
  head, zero = trace(4), trace(4)
  head.la[:] = [30, -5, 4, 1]
  head.pt[:] = [4, 7, -4, 0]
  head.angle[:] = [3.4, .2, 0., .1]
  head.gain[0] = 0.
  out = lane.summarize(d, head, zero, 3., 1)
  a = out['all_requests']
  assert a['ticks'] == 3 and a['above_cap'] == 1
  assert a['la_q']['coverage'] == pytest.approx(3.9 / 4.4)
  assert a['la_q']['partial'] == 1 and a['final']['partial'] == 0
  assert a['final']['coverage'] == pytest.approx(3 / 4.4)
  assert a['final_vs_raw'] == pytest.approx(3 / 6.4)
  assert [a['final'][k] for k in ('same', 'opposite', 'unchanged')] == [1, 1, 1]
  assert a['same_direction_gain_zero'] == out['gain_changed'] == out['changed_without_request'] == 1
  assert out['beyond_la_and_pt'] == 0
  assert out['logged_exact_requests']['ticks'] == 1


def test_unpaired_and_absent_packets_are_not_zero_angle_samples():
  d = drive(4)
  d['cc_avoid_wh'][:] = 1.
  d['tx_step_active'][2] = -1
  head, zero = trace(4), trace(4)
  head.active[:] = [True, False, False, False]
  zero.active[:] = [False, True, False, True]
  head.angle[2] = zero.angle[2] = np.nan
  out = lane.summarize(d, head, zero, 3., 1)
  assert out['head_only_active'] == 1 and out['zero_only_active'] == 2
  assert out['head_missing'] == out['zero_missing'] == out['logged_missing'] == 1
  assert out['all_requests']['ticks'] == 0 and out['all_requests']['final']['coverage'] is None
  json.dumps(out, allow_nan=False)


@pytest.mark.parametrize('direction', [-1, 1])
def test_near_inside_does_not_require_far_distance(direction):
  d = drive(5)
  d['cc_avoid_wh'][:] = direction * .1
  d['k_meas'] *= direction
  side = 'r' if direction == 1 else 'l'
  d['fcam_' + side][:] = direction * 1.14
  d['fcam_' + ('l' if direction == 1 else 'r')][:] = -direction * 2.0248375
  d['fcam_q' + side][1] = 1
  d['fcam_' + side][2] = direction * 1.3
  d['hod'][3] = 1
  d['cc_avoid_wh'][4] *= -1
  out = lane.summarize(d, trace(5), trace(5), 3., 1)
  assert out['quiet_curve_outward']['ticks'] == 3
  assert out['quiet_curve_outward_inner_lt30cm']['ticks'] == 1


def test_curve_filter_and_invalid_measurements():
  d = drive(140)
  d['k_meas'][40] = -.003  # a one-tick sign reversal does not change the curve side
  d['k_meas'][50:52] = [np.nan, np.inf]
  d['k_meas'][90:] = 0.
  d['fcam_qr'][10:14] = [4, 5, 6, 7]
  d['fcam_r'][14:19] = [.5, 1.24, np.nan, np.inf, .501]
  outward, near = lane._curve_masks(d, np.ones(140))
  ref = np.convolve(np.where(np.isfinite(d['k_meas']), d['k_meas'], 0.), np.ones(50) / 50., 'same')
  assert np.array_equal(outward, (ref >= .001) & np.isfinite(d['k_meas']))
  assert near[40] and not near[50:52].any()
  assert not near[10:18].any() and near[18]


@pytest.mark.parametrize('direction', [-1, 1])
def test_zero_add_partial_add_and_step_limited_gap(direction):
  d = drive(6)
  d['cc_avoid_wh'][:] = direction * np.array([0., .3, .3, .3, .3, .34])
  head = trace(6)
  head.la[:] = direction * np.array([0, 0, 1, 2, 3, 3])
  head.weight[1] = 0.
  a = lane.summarize(d, head, trace(6), 3., 1)['all_requests']
  assert a['la_q']['unchanged'] == 1 and a['la_q']['partial'] == 2
  assert a['la_gap'] == 3 and a['la_gap_zero_weight'] == 1 and a['la_gap_at_step_cap'] == 2
  assert a['final']['unchanged'] == 5


def test_real_packer_only_the_share_input_changes(monkeypatch):
  d = drive(240)
  d['cc_avoid_wh'][100:200] = 1.
  d['cc_corner_add'][120:140] = .1
  harness = lane.rc.load_e184()
  original = harness.Car.step
  seen = []

  def step(car, **kw):
    seen.append((car, kw.copy()))
    original(car, **kw)

  monkeypatch.setattr(harness.Car, 'step', step)
  monkeypatch.setattr(lane.rc, 'load_e184', lambda: harness)
  out = lane.run(archive(d))
  assert len(seen) == 2 * out['ticks']
  for i, ((head, a), (zero, b)) in enumerate(zip(seen[::2], seen[1::2], strict=True)):
    assert head is not zero and head is seen[0][0] and zero is seen[1][0]
    assert a.pop('lane_avoid_withheld_deg') == d['cc_avoid_wh'][i]
    assert b.pop('lane_avoid_withheld_deg') == 0.
    assert a == b and a['corner_ahead_add_deg'] == d['cc_corner_add'][i]
  assert out['angle_changed'] > 0 and out['all_requests']['final']['same'] > 0
  assert out['head_only_active'] == out['zero_only_active'] == 0
  json.dumps(out, allow_nan=False)


@pytest.mark.parametrize('fault', ['no_share', 'nan_share', 'old_version'])
def test_incomplete_inputs_are_not_interpreted_as_zero(fault):
  d = drive(10)
  if fault == 'no_share':
    del d['cc_avoid_wh']
  elif fault == 'nan_share':
    d['cc_avoid_wh'][5] = np.nan
  else:
    d['version'] = 21
  with pytest.raises(ValueError, match='misaligned|nonfinite|v22'):
    lane.run(archive(d))


def test_continuous_replay_groups_only_eligible_near_steps_and_separates_the_weight():
  d = drive(6)
  d['sg'] = np.array([2, 2, 2, 3, 3, 4])
  d['cc_avoid_wh'][:] = .4
  d['hod'][2] = 1
  d['fcam_qr'][-1] = 7
  head, zero = trace(6), trace(6)
  head.weight[:] = [0., .5, 1., 1., 1., 0.]
  head.la[:] = [0, 1, 4, 3, 6, 0]
  out = lane.summarize(d, head, zero, 3., 1)
  assert out['near_by_segment'] == [
    dict(segment=2, ticks=2, request_step_ticks=8, weight_loss_step_ticks=6, credited_lane_step_ticks=1),
    dict(segment=3, ticks=2, request_step_ticks=8, weight_loss_step_ticks=0, credited_lane_step_ticks=7)]
  subset = out['quiet_curve_outward_inner_lt30cm']
  assert subset['request_step_ticks'] == 16 and subset['credited_lane_step_ticks'] == 8
  assert subset['weight_loss_step_ticks'] == 6


def test_archive_without_segments_and_incomplete_extraction():
  d = drive(6)
  assert lane.summarize(d, trace(6), trace(6), 3., 1)['near_by_segment'] is None
  d['sg'] = np.array([8, 9])
  with pytest.raises(ValueError, match='sg'):
    lane.summarize(d, trace(6), trace(6), 3., 1)
  d['seg_err'] = np.array([9])
  with pytest.raises(ValueError, match='seg_err'):
    lane.run(archive(d))


def test_extract_tracks_carstate_file_even_with_empty_or_partial_segments(tmp_path, monkeypatch):
  from openpilot.cereal import log
  from tools.i6nv3_bench import route_extract as rx

  def read(path):
    segment = int(path.split('--')[-2])
    for i in range({2: 2, 3: 0, 7: 1, 10: 2}[segment]):
      event = log.Event.new_message(logMonoTime=10_000_000 * (segment * 10 + i))
      event.init('carState')
      yield event
    if segment == 7:
      raise ValueError('synthetic partial file')

  for segment in [10, 2, 3, 7]:
    (tmp_path / f'test_drive--{segment}--rlog.zst').touch()
  monkeypatch.setattr(rx, 'LogReader', read)
  monkeypatch.setattr(rx, 'MIN_FREE_MB', 0)
  out = tmp_path / 'drive.npz'
  rx.main('drive', str(out), str(tmp_path))
  with np.load(out) as d:
    assert d['sg'].tolist() == [2, 2, 7, 10, 10]
    assert len(d['T']) == len(d['sg'])
    assert d['seg_err'].tolist() == [7]
