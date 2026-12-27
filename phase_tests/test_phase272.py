"""The handover step is measured from the last packet the candidate actually produced."""
from itertools import product

import numpy as np
import pytest

from tools.i6nv3_bench.phase272_boundary import EVENTS, counts, edge, intersection, summarize


def test_interval_agrees_with_all_signed_steps():
  for steps in product(range(-3, 4), repeat=4):
    lo, hi = intersection(steps)
    for d in range(-8, 9):
      assert (lo <= d <= hi) == all(abs(s-d) <= abs(s) for s in steps)


def test_wrong_grid_is_not_silently_rounded():
  assert counts(np.float32(-700.1), .1) == -7001
  assert counts(np.float32(.996), .004) == 249
  for bad in (np.nan, np.inf, 1.04):
    with pytest.raises(ValueError):
      counts(bad, .1)
  with pytest.raises(ValueError):
    intersection([])


def rows():
  for event in ('control', *EVENTS):
    a = {'idx': [1, 2], 'bus': [2., 2.1 if event == 'positive' else 2.], 'gain': [1., .996]}
    b = {'idx': [1, 2], 'bus': [2.1, 2.1], 'gain': [.996, .996]}
    yield {'segment': 'drive', 'index': 2, 'candidate': 'test', 'event': event, **edge(a, b, 1)}


def test_zero_actual_jump_can_have_a_residual():
  r, = summarize(rows())
  assert r['exposed'] and r['bus_outside'] and r['bus_jump_if_equal'] == 3 and not r['bus_jump_actual']
  assert (r['gain_lo'], r['gain_hi']) == (-2, 0)
  assert not r['gain_outside'] and not r['gain_jump_if_equal']


def test_incomplete_or_unpaired_experiments_are_rejected():
  data = list(rows())
  for bad in ([], data[1:], data+[data[-1]], [*data[:-1], {**data[-1], 'bus_d': 0}]):
    with pytest.raises(ValueError):
      summarize(bad)


def test_branches_cannot_be_paired_across_patterns():
  mixed = [*rows(), *({**r, 'pattern': 'pulse'} for r in rows())]
  assert len(summarize(mixed)) == 2
  with pytest.raises(ValueError):
    summarize(mixed[1:6])


def test_overlay_duration_and_planner_channel():
  from tools.i6nv3_bench.phase253_stress import injection
  for pattern in ('sustained', 'pulse', 'immediate'):
    assert not injection('control', 10, pattern)
    assert not injection('positive', -1, pattern)
  assert injection('negative', 4, 'sustained') == {'tq': -180, 'pressed': False}
  assert injection('negative', 5, 'sustained') == {'tq': -300, 'pressed': True}
  assert injection('positive', 0, 'immediate') == {'tq': 430, 'pressed': True}
  assert injection('positive', 0, 'pulse') == {'tq': 180, 'pressed': False}
  assert not injection('positive', 1, 'pulse')
  assert injection('right', 9, 'pulse') == {'blinker': False, 'blinker_right': True}
  assert not injection('right', 10, 'pulse')
  assert injection('left', 0, 'immediate') == {'cc_lc_active': True, 'cc_blinker_left': True, 'cc_blinker_right': False}


def test_effort_step_tracks_both_moving_sensors_and_active_flag():
  from tools.i6nv3_bench.phase253_stress import effort_jump
  a = dict(zip(('idx', 'bus', 'gain', 'bus_on'), map(np.array, ([12, 13], [3., 3.], [1., .996], [True, True])), strict=True))
  b = {**a, 'gain': np.array([.996, .996])}
  sensors = np.array([[2., 2.1], [2., 1.9]])
  assert effort_jump(a, b, sensors, 1) == {'effort_step_1': -.004, 'effort_step_2': .004}
  a['bus_on'][1] = False
  assert effort_jump(a, b, sensors, 1) == {'effort_step_1': -.004, 'effort_step_2': -.004}
  sensors[1, 1] = np.nan
  with pytest.raises(ValueError):
    effort_jump(a, b, sensors, 1)
  with pytest.raises(ValueError):
    effort_jump(a, b, sensors[:1], 1)
