"""Offline, paired-sensor adaptation and intervention guards."""
from types import SimpleNamespace as NS

import numpy as np
import pytest

from tools.i6nv3_bench.phase286_delay import estimate, windows
from tools.i6nv3_bench.phase287_adapt import MODES, Calibration, adaptive, fit
from tools.i6nv3_bench.phase287_bends import run


def signal(t):
  return 2*np.sin(6*t) + 1.1*np.sin(10*t) + .25*np.sin(19*t)


def source():
  t = np.arange(201)*.01
  on, off = np.ones(len(t), dtype=bool), np.zeros(len(t), dtype=bool)
  return {'T': t, 'v': on*100., 'tq_s': off, 'tx_step_angle': signal(t), 'ang': signal(t-.19), 'mdps_ang2_hold': signal(t-.21),
              'can_valid': on, 'lat': on, 'tx_step_active': 2*on, 'tx_step_gain': on, 'pressed': off, 'hand_flags': off, 'lb': off, 'rb': off, 'lcs': off,
              'lane_min': on, 'rain_act': off, 'rain_w': off, 'tx_reject': off, 'mdps_ang2_age': on}


def test_paired_alignment_is_independent_of_constant_offset():
  d = source()
  t = d['T']
  assert estimate(t, signal(t), signal(t-.19)+2., signal(t-.21)-1.) == (190, 210, 1.)
  assert estimate(t, signal(t), signal(t-.19), signal(t-.26)) is None
  assert estimate(t, t, t-.2, t-.19) is None
  assert estimate(t, signal(t), signal(t+.12), signal(t+.13)) is None
  assert estimate(t[::5], signal(t[::5]), signal(t[::5]-.19), signal(t[::5]-.21)) is None
  row, = windows(d, 'a')
  assert (row['first_ms'], row['second_ms']) == (190, 210)


@pytest.mark.parametrize('key,value', [('tx_step_gain', .1), ('lb', True), ('rb', True), ('lcs', 2), ('pressed', True), ('tq_s', -60.),
                                       ('can_valid', False), ('rain_act', True), ('v', 60.), ('mdps_ang2_age', 50.), ('ang', np.nan)])
def test_interrupted_window_does_not_teach(key, value):
  d = source()
  d[key] = d[key].astype(float) if key in ('tx_step_gain', 'lcs', 'tq_s', 'mdps_ang2_age') else d[key].copy()
  d[key][88] = value
  assert not list(windows(d, 'a'))


def row(i, ms, v=98., end=2.):
  return {'segment': str(i), 'end_s': end, 'kph': v, 'first_ms': ms, 'second_ms': ms, 'correlation': .9}


def test_calibration_support_and_scatter():
  rows = [row(1, 160), row(1, 180, end=5.), row(2, 210)]
  assert fit(rows).seconds(110.) is None
  assert fit(rows+[row(3, 260)]).seconds(110.) is None
  c = fit(rows+[row(3, 215)])
  assert c.seconds(110.) == .21 and c.seconds(80.) is None
  both = fit(rows+[row(3, 215)]+[row(i, 190., v=82.) for i in (4, 5, 6)])
  assert both.seconds(95.) == pytest.approx(.20)
  assert both.seconds(75.) is both.seconds(115.) is None
  with pytest.raises(ValueError):
    fit([row(1, 200), row(1, 200, end=3.)])
  with pytest.raises(ValueError):
    fit([row(1, np.nan)])


class TruthyOff:
  """Like a capnp enum, truthy even for laneChangeState.off."""
  def __eq__(self, other):
    return other == 0


def setup_trial(mode):
  def original(state, *_args):
    state._ant_add_deg = -.75
    return .00015
  cd = NS(Controls=NS(_anticipate=original), LaneChangeState=NS(off=0), ANT_ENTRY_CAP_DEG=1.)
  cs = NS(steeringPressed=False, steeringTorque=0., canValid=True, vEgo=25.)
  mf = NS(lane_change_state=TruthyOff(), lane_min_p=.96, turn_desire=0.,
          lane_preview=lambda _: (0., 0., 0., 3.6, 3.6), width_consistent=lambda _: True)
  s = NS(_ant_entry=(1., .002, .7), _ant_hold=0, _ant_kp=np.linspace(0., .002, 51),
         VM=NS(calc_curvature=lambda *_: .0002), _ant_lp1=.0002, _ant_lp2=.00015, _ant_firm=.9)
  trial = adaptive(cd, mode, Calibration(.2, .2), [0])
  return s, mf, cs, lambda: trial(s, mf, cs, .0001, True)


@pytest.mark.parametrize('block', ['leftBlinker', 'rightBlinker', 'steeringPressed', 'steeringTorque', 'canValid', 'lane_change', 'width', 'rain'])
def test_protected_frame_drops_delta_and_rearms_from_zero(block):
  s, mf, cs, step = setup_trial('retime')
  for _ in range(99):
    assert step() == .00015
  assert step() < .00015 and s._timing_lag > 0.
  if block == 'lane_change':
    mf.lane_change_state = 2
  elif block == 'width':
    mf.lane_preview = lambda _: (0., 0., 0., 3.6, 3.3)
  elif block == 'rain':
    s._rain_w_lane = .1
  else:
    setattr(cs, block, {'steeringTorque': 180., 'canValid': False}.get(block, True))
  assert step() == .00015 and s._ant_add_deg == -.75
  assert (s._timing_lag, s._timing_clear) == (0., 0)
  assert (s._ant_lp1, s._ant_lp2, s._ant_firm) == (.0002, .00015, .9)


@pytest.mark.parametrize('mode', MODES)
def test_trial_is_bounded_and_does_not_change_firmness(mode):
  s, _, _, step = setup_trial(mode)
  s._timing_clear = 100
  result = step()
  assert .00015-.18*.0002 <= result <= .00015
  assert s._ant_add_deg == pytest.approx(-result/.0002)
  assert s._ant_firm == .9


@pytest.mark.parametrize('scene', ['rain_gate', 'weak', 'taper', 'clear', 's_curve'])
def test_no_support_or_poor_visibility_keeps_original_trajectory(scene):
  c = Calibration(None, None) if scene in ('clear', 's_curve') else Calibration(.19, .21)
  result, = run(((90, 1, 'nominal', 1.8, 4, 1.4, scene), .035, ['retime'], c))
  assert not result['used']
  assert all(value == result['trial_'+k[5:]] for k, value in result.items() if k.startswith('base_'))


def test_later_drive_cannot_contribute_to_its_own_response_fit():
  from tools.i6nv3_bench.phase287_adapt import validate_response
  ref = [row(f'a_{i}', 210) for i in range(3)]
  assert validate_response(ref, [row('b_2', 220)]) == (1, 10., 20.)
  with pytest.raises(ValueError, match='overlapping'):
    validate_response(ref, [row('a_10', 215)])
  with pytest.raises(ValueError, match='supported'):
    validate_response(ref, [row('b_2', 210, v=81.)])


def test_new_conditions_are_balanced_and_separate():
  from tools.i6nv3_bench.phase251_bends import cases
  from tools.i6nv3_bench.phase290_generalize import scenarios
  for bends in (True, False):
    first = {(c, lag) for split in (True, False) for c, lag, _ in cases(60, bends, split)}
    extra = set(scenarios(bends))
    assert len(extra) == 112 and not first & extra
    assert all((v, -side, *rest) in {case for case, _ in extra} for (v, side, *rest), _ in extra)


def test_s_curve_onset_respects_command_sign_and_magnitude():
  s, _, _, step = setup_trial('onset')
  s._timing_clear = 100
  s._timing_lag = .00028
  assert step() == .00015
  s._ant_entry = (-1., .002, .9)
  assert step() == .00015
  assert s._timing_lag == 0.


def test_invalid_lead_is_not_counted_as_an_adjustment():
  s, mf, cs, _ = setup_trial('retime')
  s._timing_clear, s._timing_lag, s._ant_add_deg = 100, .0002, .8
  cd = NS(Controls=NS(_anticipate=lambda *_: np.nan))
  counts = [0]
  trial = adaptive(cd, 'retime', Calibration(.2, .2), counts)
  assert np.isnan(trial(s, mf, cs, .0001, True))
  assert (s._timing_clear, s._timing_lag, s._ant_add_deg, counts) == (0, 0., .8, [0])


def test_equal_first_packet_can_still_have_a_larger_step():
  from tools.i6nv3_bench.phase288_replay import event_summary
  template = {'segment': '101_24', 'index': 921, 'candidate': 'onset', 'pattern': 'sustained', 'prior_changed': 1, 'bus_d': -1, 'bus_s': 0,
              'bus_r': 0, 'gain_d': 0, 'gain_s': 0, 'gain_r': 0, 'first': 0, 'changed': 0, 'up': 0, 'gain_up': 0, 'active_up': 0,
              'step_delta_deg': .1, 'gain_step_delta': 0., 'effort_step_1': 0., 'effort_step_2': .1}
  events = [dict(template, event=e) for e in ('control', 'left', 'right', 'positive', 'negative')]
  driver, indicator = event_summary(events)
  assert driver['ticks'] == 100 and driver['effort_jump'] == 2
  assert indicator['changed'] == 0 and indicator['status'] == 'hold' and indicator['angle_jump'] == 2
  with pytest.raises(ValueError, match='incomplete'):
    list(event_summary(events[:-1]))
  with pytest.raises(ValueError, match='unmatched'):
    list(event_summary(events + [dict(r, pattern='immediate', index=927) for r in events]))
  with pytest.raises(ValueError, match='unexposed'):
    list(event_summary([dict(r, prior_changed=0) for r in events]))
  with pytest.raises(ValueError, match='invalid intervention'):
    list(event_summary([dict(r, effort_step_2=np.nan) for r in events]))


def test_overall_improvement_does_not_hide_failed_speed():
  from tools.i6nv3_bench.phase290_generalize import summarize
  keys = ('kph', 'side', 'model', 'ramp', 'seed', 'lat', 'scene', 'lag', 'mode', 'used')
  metrics = ('entry_ms', 'reverse_ms', 'rms_cm', 'peak_cm', 'jerk_peak')
  values = [(v, 1, 'nominal', 1., 1, 1., 's_curve', .045, 'retime', n, 10., 10., 10., 10., 1., a, a, a, a, 1.)
            for v, a, n in ((80, 5., 4), (95, 11., 2), (115, 10., 0))]
  data = np.rec.fromrecords(values, names=(*keys, *('base_'+m for m in metrics), *('trial_'+m for m in metrics)))
  total, slow, fast, edge = summarize(data, True)
  assert total['paired_ok'] and total['status'] == 'hold'
  assert (slow['status'], fast['status'], edge['status']) == ('pass', 'hold', 'unexposed')
  with pytest.raises(ValueError, match='repeated'):
    list(summarize(np.concatenate([data, data]), True))
  data['mode'][0] = 'onset'
  with pytest.raises(ValueError, match='unmatched'):
    list(summarize(data, True))
