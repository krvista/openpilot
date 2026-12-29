"""The local return experiments have to be tested from a changed packet, not a clear one."""
import numpy as np
import pytest

from tools.i6nv3_bench.phase275_unwind import reposition
from tools.i6nv3_bench.phase276_sweep import EVENTS, HORIZON, assess, interrupt


@pytest.mark.parametrize('side', [-1, 1])
def test_plateau_only_reduces_both_gaps(side):
  def move(prev=22.4, second=23.4, target=24., slope=.0, lead=1.):
    return side*reposition('plateau', side*23.5, side*second, side*22.6, side*target,
                           side*slope, lead, side*prev, .4)
  assert move() == pytest.approx(22.7)
  for y in (move(second=np.nan), move(second=22.), move(prev=22.6), move(prev=22.2), move(target=23.5),
            move(slope=-.1), move(lead=.2)):
    assert y == 22.6


def test_all_event_types_are_distinct():
  signals = [tuple(sorted(interrupt(name, 0).items())) for name in EVENTS]
  assert len(set(signals)) == len(EVENTS)
  assert interrupt('negative', 4)['tq'] == -180 and interrupt('negative', 5)['tq'] == -430
  with pytest.raises(ValueError):
    interrupt('unknown', 1)


def test_sweep_detects_each_increase_and_the_last_sample():
  a = np.tile([2., .6, 1.], (HORIZON+1, 1))
  b = a.copy()
  w = np.full(len(a), 1.5)
  with pytest.raises(ValueError, match='not exposed'):
    assess(a, b, w)
  b[0] = [1.9, .596, 1.]
  b[-1, 1] += .004
  score = assess(a, b, w)
  assert score['after'] == score['up'] == score['gain_up'] == 1 and score['first'] == 0
  assert score['angle_step'] == .1 and score['gain_step'] == .004
  assert score['effort_step'] > 0
  with pytest.raises(ValueError):
    assess(a, b, w[:-1])
  b[20, 1] = np.nan
  with pytest.raises(ValueError):
    assess(a, b, w)


@pytest.mark.usefixtures("before_phase325")   # (Phase 325, later: its message is not the experiment's)
def test_all_changes_forked_and_observer_restored():
  from opendbc.car.hyundai.carcontroller import CarController
  from tools.i6nv3_bench.phase276_sweep import cases, path, run
  create, output = CarController.create_canfd_msgs, CarController._hand_lane_gap_wire
  assert [len(list(cases(h, t))) for h in (False, True) for t in (False, True)] == [64, 48, 96, 72]
  for profile, pivot in [('early', 32), ('gradual', 45), ('late', 75)]:
    demand = path(profile, 30.)
    assert demand(pivot) < demand(pivot-1) and demand(pivot) < demand(pivot+1)
  paths, tests = run(18., 30., 33., True, 'resume', ['confirmed_angle', 'confirmed_gain'])
  assert len(paths) == 3 and len(tests) == 32
  assert len({(r['mode'], r['index'], r['event']) for r in tests}) == len(tests)
  assert {r['event'] for r in tests} == set(EVENTS)
  assert CarController.create_canfd_msgs is create and CarController._hand_lane_gap_wire is output


def test_reversal_grid_and_short_overrides():
  from tools.i6nv3_bench.phase276_sweep import path
  assert interrupt('positive', 0, True) == {'tq': 180.}
  assert not interrupt('positive', 1, True)
  for event in ('press_left', 'press_right', 'left', 'right', 'plan_left', 'plan_right'):
    assert interrupt(event, 9, True) and not interrupt(event, 10, True)
  sampled, brief, reversal = [path(name, 30.) for name in ('sampled', 'brief', 'reversal')]
  assert sampled(54) == sampled(50) < sampled(55)
  assert brief(53) < brief(54) > brief(55)
  assert reversal(55) < reversal(56) > reversal(57)


@pytest.mark.parametrize('side', [-1, 1])
def test_recover_cannot_step_away_from_the_other_sensor(side):
  def move(second, slope):
    return side*reposition('recover', side*23., side*second, side*22.8, side*24., side*slope, 1., side*22.7, .3)
  assert move(23., .07) == pytest.approx(22.9)
  assert move(22.9, .07) == move(23., -.06) == 22.8


@pytest.mark.usefixtures("before_phase325")   # (Phase 325, later: its message is not the experiment's)
def test_later_exit_has_the_same_prefix_until_the_input_changes():
  from tools.i6nv3_bench.phase276_sweep import path, run
  baseline = path('sampled', 30.)
  for name, pivot in [('sample_exit', 60), ('correction', 58)]:
    exit_req = path(name, 30.)
    assert all(exit_req(k) == baseline(k) for k in range(pivot))
    assert exit_req(pivot) < baseline(pivot)
  _, tests = run(18., 30., 33., True, 'sampled', ['persistent'])
  assert {r['index'] for r in tests} == {58}
  assert len(tests) == len(EVENTS)
