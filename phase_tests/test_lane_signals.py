"""Audit raw model probabilities without synthesizing missing lines."""
import pytest

from openpilot.cereal import log
from tools.i6nv3_bench.lane_signals import audit, audit_file


def model(t, probs, valid=True):
  event = log.Event.new_message(valid=valid, logMonoTime=t)
  event.init('modelV2').laneLineProbs = probs
  return event


def test_nan_order_and_run_length_before_resampling():
  start = 2**54 + 1
  missing = float('nan')
  frames = [model(start, [0., .85, missing, 0.]), model(start+1, [0., missing, .85, 0.]),
            model(start+2, [0., 0., 0., 0.]), model(start+3, [], False)]
  r = audit(log.Event.read_multiple_bytes(b''.join(m.to_bytes() for m in frames)))
  assert r == dict(model_frames=4, invalid_event=1, missing_inner=1, nonfinite_left=1, nonfinite_right=1,
                   out_of_range=0, finite_positive_min_on_bad_pair=1, longest_bad_run=2, first_bad_mono_ns=start)


def test_infinite_values_and_finite_range_errors_are_separate():
  r = audit([model(1, [0., 1.5, .5]), model(2, [0., float('inf'), .7]), model(3, [0., .3, -.2])])
  assert r['out_of_range'] == 2 and r['nonfinite_left'] == 1
  assert r['finite_positive_min_on_bad_pair'] == 2 and r['longest_bad_run'] == 3


def test_ignore_other_events():
  other = log.Event.new_message()
  other.init('carState')
  r = audit([other, model(1, [0., .5, .9])])
  assert r['model_frames'] == 1 and r['first_bad_mono_ns'] is None and r['longest_bad_run'] == 0


def test_reject_truncated_segment_instead_of_reporting_only_clean_prefix(tmp_path):
  path = tmp_path / 'rlog'
  frame = model(1, [0., .3, .6, 0.]).to_bytes()
  with pytest.raises(FileNotFoundError):
    audit_file(path)
  path.write_bytes(frame)
  assert audit_file(path)['model_frames'] == 1
  path.write_bytes(frame + frame[:-24])
  with pytest.raises(ValueError, match='Corrupted events detected'):
    audit_file(path)
