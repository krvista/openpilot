"""Regression tests for offline control and decoded-wire steering comparisons."""
from types import SimpleNamespace as NS

import numpy as np
import pytest

from phase_tests.test_phase286 import setup_trial
from tools.i6nv3_bench.phase295_curves import SPEEDS, cases, method_for, paired, vm_points
from tools.i6nv3_bench.phase296_preview import MODES as PREVIEW
from tools.i6nv3_bench.phase297_feedback import MODES as WHEEL
from tools.i6nv3_bench.phase298_handoff import HORIZON, assess
from tools.i6nv3_bench.phase300_admission import can_return
from tools.i6nv3_bench.phase302_logs import after, audit, pto_stages
from tools.i6nv3_bench.phase307_wire import MessageLoop, compare, drive
from tools.i6nv3_bench.phase309_events import residual


def test_grid_includes_every_speed_and_mirror():
  groups = []
  for road in ('standard', 'separate', 'fresh'):
    group = {c for bends in (False, True) for c, _ in cases(road, bends)}
    assert len(group) == (384 if road == 'fresh' else 128)
    assert {c[0] for c in group} == set(SPEEDS)
    for v, side, *rest in group:
      assert (v, -side, *rest) in group
    assert all(group.isdisjoint(previous) for previous in groups)
    groups.append(group)
  speeds, gain = vm_points()
  assert speeds == tuple(range(125, 131)) and np.all(np.diff(gain) > 0.)


def fixture(mode):
  s, mf, cs, _ = setup_trial('retime')
  def stock(state, *_):
    state._ant_add_deg = -.75
    return .00015
  cd = NS(Controls=NS(_anticipate=stock), LaneChangeState=NS(off=0), ANT_ENTRY_CAP_DEG=1., ANT_ENTRY_GAIN=.25)
  cs.vEgo, cs.steeringAngleDeg = 127/3.6, -2.
  s.desired_curvature = .0004
  mf.lane_fit = lambda _: (0., 0.)
  method = method_for(cd, mode, [0])
  return s, mf, cs, lambda: method(s, mf, cs, .0001, True)


@pytest.mark.parametrize('mode', PREVIEW + WHEEL)
def test_gated_and_bounded(mode):
  s, mf, cs, run = fixture(mode)
  for _ in range(100):
    assert run() == .00015
  for _ in range(60):
    lead = run()
    assert lead > 0 and abs(lead-.00015) <= .12*.0002*.6+1e-12
  assert (s._ant_lp1, s._ant_lp2, s._ant_firm) == (.0002, .00015, .9)
  for name, value in [('steeringTorque', -180), ('steeringTorque', 60), ('steeringPressed', True),
                      ('leftBlinker', True), ('rightBlinker', True), ('canValid', False),
                      ('vEgo', 115/3.6), ('vEgo', 130/3.6), ('vEgo', 131/3.6)]:
    previous = getattr(cs, name, False)
    setattr(cs, name, value)
    assert run() == .00015 and s._timing_clear == 0 and s._timing_lag == 0.
    setattr(cs, name, previous)
    for _ in range(150):
      run()
  mf.lane_change_state = 2
  assert run() == .00015 and s._timing_clear == 0


def test_quiet_rejects_noise_and_resets_on_contact():
  s, _, cs, run = fixture('quiet')
  cs.steeringAngleDeg = -.8
  for _ in range(200):
    assert run() == .00015
  cs.steeringAngleDeg = -2.
  for _ in range(9):
    assert run() == .00015
  assert .00015-.04*.0002*.6 <= run() < .00015
  cs.steeringTorque = 180.
  assert run() == .00015 and s._over == 0
  cs.steeringTorque = 0.
  for _ in range(100):
    assert run() == .00015
  cs.steeringAngleDeg = np.nan
  assert run() == .00015 and s._timing_lag == 0.


def pair():
  a = np.tile([1., .4, 1.], (HORIZON+1, 1))
  b = a.copy()
  b[0, 0] += .2
  return a, b, np.zeros((2, len(a)))


def test_zero_residual_can_still_jump():
  a, b, w = pair()
  r = residual(a, b, w, 'negative')
  assert not r['changed'] and r['angle_jump'] and r['jump_if_equal'] and not r['within']
  assert not can_return(a[0], b[0], a[1], w[:, 0])
  with pytest.raises(ValueError, match='no change'):
    assess(a, a, w)
  with pytest.raises(ValueError, match='incomplete'):
    assess(a, b, w[:, :-1])


def test_opposition_duration_and_two_sensors():
  a, b, w = pair()
  b[0:3, 0] = 1.1
  same = residual(a, b, w, 'positive')
  opposed = residual(a, b, w, 'negative')
  assert not same['oppose_ticks'] and same['within'] and not same['clean']
  assert opposed['oppose_ticks'] == 2 and opposed['oppose_peak'] == pytest.approx(.04)
  assert opposed['oppose_area'] == pytest.approx(.0008)
  w[1, :] = 1.
  assert residual(a, b, w, 'negative')['new_opposition'] == 1
  assert not residual(a, b, w, 'negative')['within']
  b[11, 0] = 1.1
  r = residual(a, b, w, 'left')
  assert not r['within'] and r['late'] == 1 and r['last'] == 11


def test_trace_separates_cancelled_and_introduced_changes():
  n = 6
  d = {k: np.zeros(n, bool) for k in ('lb', 'rb', 'lcs', 'tq_s', 'pressed')}
  d.update(v=np.full(n, 127.), **{k: np.ones(n, bool) for k in ('cruise', 'lat', 'can_valid')})
  d['lb'][2] = True
  a = {k: np.zeros(n) for k in ('bus', 'gain', 'cmd', 'add', 'ccrc', 'before', 'shift')}
  a.update(idx=np.arange(n), bus_on=np.ones(n, bool), pto_valid=np.ones(n, bool))
  b = {k: x.copy() for k, x in a.items()}
  b['cmd'][1] = 6e-7
  b['before'][1] = 1
  b['shift'][1:3] = -1
  b['bus'][2] = -.1
  r = audit(d, a, b)
  assert (r['cruise_target_removed'], r['cruise_target_introduced'], r['lane_changed']) == (1, 1, 1)
  assert r['cruise_target_cmd'] == 0 and r['cruise_target_cmd_exact'] == 1
  assert r['cruise_target_max_cmd_delta_deg'] == 6e-7
  assert r['lane_ticks'] == 4 and r['lane_jumps'] == 2
  assert after(d['lb'], 2).tolist() == [False, False, True, True, True, False]
  b['bus'][2] = 0.
  assert audit(d, a, b)['cruise_target_later_removed'] == 1
  with pytest.raises(ValueError, match='inconsistent'):
    pto_stages(NS(pto_b_last_c=4, pto_c=-1, pto_bus_last_c=4))
  b['idx'][0] = 5
  with pytest.raises(ValueError, match='unpaired'):
    audit(d, a, b)


def test_plant_uses_decoded_target_not_surrogate():
  for surrogate in (-20., 20.):
    assert MessageLoop.target(NS(response=0.), surrogate, 1., (-3., .5, 1)) == 3.
    assert MessageLoop.target(NS(response=1.), surrogate, 1., (-3., .5, 1)) == 2.
    assert MessageLoop.target(NS(response=0.), surrogate, 1., (-3., 0., 1)) == 1.
    assert MessageLoop.target(NS(response=0.), surrogate, 1., (-3., .5, 0)) == 1.


def test_real_controller_and_quantized_removal():
  case = (126, -1, 'nominal', 1.6, 8, 1.3, 'clear')
  row, = compare(case, .055, ['follow'], 0.)
  assert row['shifted'] > 0 and row['removed'] > 0 and row['introduced'] > 0
  assert row['changed'] and not row['active_delta'] and not row['passive']
  x, rows, used = drive((130, *case[1:]), .055, 'quiet')
  assert not used and not rows[:, 4].any() and np.isfinite(x['k_car']).all()
  legacy, = paired((case, .055, ['legacy']))
  assert legacy['used'] > 0 and 'trial_abs_fixed_ms' in legacy


def test_review_needs_all_roads_and_evidence():
  from tools.i6nv3_bench.phase295_curves import KEYS
  from tools.i6nv3_bench.phase298_handoff import cases as sites
  from tools.i6nv3_bench.phase310_review import event_review, road_review
  rows = []
  for case, lag in sites():
    row = dict(zip(KEYS, case, strict=True), mode='quiet', lag=lag, ticks=1200, changed=1, active_delta=0, passive=0, response=0.)
    for key in ('mid', 'onset', 'reverse', 'rms', 'peak', 'jerk'):
      row['base_'+key], row['trial_'+key] = 2., 1.
    rows.append(row)
  assert all(r['status'] == 'pass' for r in road_review(rows))
  rows[0]['changed'] = 0
  assert sum(r['status'] == 'hold' for r in road_review(rows)) == 1
  with pytest.raises(ValueError, match='incomplete'):
    list(road_review(rows[1:]))
  with pytest.raises(ValueError, match='duplicate'):
    list(road_review(rows + rows[:1]))
  with pytest.raises(ValueError, match='missing branch'):
    list(event_review(rows, []))


def test_cloned_event_history_is_not_a_new_source_of_error():
  from tools.i6nv3_bench.phase309_events import run
  sites, rows = run(((127, 1, 'lagged', 1.6, 9, 1.3, 'clear'), .055, ['follow']))
  assert sites[0]['changed'] > 0 and len(rows) in (8, 16)
  assert {r['event'] for r in rows} == {'positive', 'negative', 'left', 'right'}


def test_support_does_not_credit_gaps_or_infer_preview():
  from tools.i6nv3_bench.phase311_support import support
  ones = np.ones(5, bool)
  d = {k: np.zeros(5, bool) for k in ('lb', 'rb', 'lcs', 'tq_s', 'pressed', 'brake', 'gas')}
  d.update(T=np.array([0., .01, .21, .22, .23]), v=np.array([120., 126., 126., 129.99, 130.]),
           can_valid=ones, lat=ones, cruise=ones, tx_step_active=ones*2, tx_step_gain=ones,
           cc_corner_add=np.array([0., .5, np.nan, -.05, 1.]))
  d['lb'][0] = True
  low, middle, target, high = support('s', d)
  assert low['lat_s'] == high['lat_s'] == 0.
  assert middle['wire_s'] == .01 and middle['simple_s'] == 0.
  assert target['simple_s'] == pytest.approx(.02)
  assert target['half_count_s'] == target['lead_known_s'] == pytest.approx(.01)


def test_margin_only_uses_past_gap_and_blocks_nonfinite():
  s, _, _, run = fixture('margin')
  for _ in range(150):
    val = run()
  assert val < .00015
  s.desired_curvature = .0006
  assert run() == .00015 and s._over == 0 and s._timing_lag == 0.
  s.desired_curvature = np.nan
  assert run() == .00015 and not s._over


def test_driver_guard_divergence_on_one_count_boundary():
  from tools.i6nv3_bench.phase312_trace import EVENT_TICK, reproduce
  traces = list(reproduce())
  assert len(traces) == 3*(6+HORIZON)
  rows = {r['mode']: r for r in traces if r['tick'] == EVENT_TICK}
  a, b = rows['stock'], rows['quiet']
  assert a['add'] == b['add'] and a['shift'] == b['shift'] == 0
  assert abs(a['angle']-b['angle']) == pytest.approx(.1)
  assert a['cut'] and not b['cut'] and b['gain'] > a['gain']
  assert a['floor'] and a['gain'] == rows['margin']['gain']
