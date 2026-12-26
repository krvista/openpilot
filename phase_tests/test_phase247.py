import numpy as np
import pytest

from tools.i6nv3_bench.phase247_score import score


def inputs(n=48):
  data = {k: np.zeros(n) for k in ('ang', 'mdps_ang2_hold', 'tq_s', 'pressed', 'hand_flags', 'lcs', 'lb', 'rb',
                                  'blink_state', 'll_y_l', 'll_y_r')}
  data.update(T=np.arange(n)/100, v=np.full(n, 25.), hod=np.ones(n), lane_min=np.ones(n),
              can_valid=np.ones(n, bool), lat=np.ones(n, bool))
  data.update(tx_step_active=np.full(n, 2), tx_step_angle=np.ones(n), tx_step_gain=np.full(n, .2))
  base = {'idx': np.arange(n), 'bus_on': np.ones(n, bool), 'gain': np.full(n, .2), 'bus': np.ones(n),
          'cmd': np.full(n, 2.), 'driver_pressed': np.zeros(n, bool)}
  return data, base, {k: v.copy() for k, v in base.items()}


@pytest.mark.parametrize('sign', [-1, 1])
def test_interference(sign):
  d, a, b = inputs()
  d['tq_s'][10] = -sign * 180
  a['bus'] *= sign
  b['bus'] *= sign
  b['bus'][10] *= 3
  b['gain'][10] *= .5
  row, _ = score(d, a, b)
  assert row['strict_up'] == row['strict_oppose_up'] == 1
  assert row['gain_up_strict'] == 0


def test_sensor_and_indicator():
  d, a, b = inputs()
  d['mdps_ang2_hold'][0] = np.nan
  d['mdps_ang2_hold'][12] = 2.
  d['hand_flags'][12] = 2
  d['rb'][12] = 1
  b['bus'][12] = .5
  b['gain'][34] = .1
  row, _ = score(d, a, b)
  assert row['skipped'] == row['strict_up'] == row['lane_change'] == 1
  assert row['lane_near_change'] == 2
  d['mdps_ang2_hold'][12] = np.nan
  with pytest.raises(ValueError):
    score(d, a, b)


@pytest.mark.parametrize('reason', ['gap', 'effort', 'lane', 'off'])
def test_stop_before_recovery(reason):
  d, a, b = inputs()
  d['pressed'][:8] = 1
  a['gain'][11:16] = 0
  if reason == 'gap':
    d['T'][23:] += .1
  elif reason == 'lane':
    d['lcs'][23] = 1
  elif reason == 'off':
    d['lat'][23] = False
  else:
    d['tq_s'][23] = 180
  _, windows = score(d, a, b)
  w = windows[0]
  assert w['a_steady_ms'] == -1 and w['b_steady_ms'] == 0
  assert w['a_drops'] == 1 and w['b_drops'] == 0
  assert w['window_ms'] == 140


def test_no_pressure_from_contact_alone():
  d, a, b = inputs()
  d['hand_flags'][:] = 4
  row, events = score(d, a, b)
  assert row['light'] == len(d['T']) and row['strict'] == 0 and not events
  b['idx'][7] += 1
  with pytest.raises(ValueError):
    score(d, a, b)


def test_lost_reference_and_duplicate_runs():
  from tools.i6nv3_bench.phase250_summary import summarize
  d, a, b = inputs()
  d['tx_step_active'][4] = -1
  b['bus'][4] = 0.
  row, _ = score(d, a, b)
  assert row['tx_exact'] == row['frames'] - 1
  assert row['tx_changed_unmatched'] == 1
  row.update(segment='left', mode='base')
  assert list(summarize([row], []))[0]['segments'] == 1
  with pytest.raises(ValueError):
    list(summarize([row, row], []))


@pytest.mark.parametrize('side', [-1, 1])
def test_replay_follow_release_guards(side):
  from types import SimpleNamespace as NS
  from tools.i6nv3_bench.phase247_trials import early
  limits = NS(ANGLE_PASSIVE_EARLY_MIN_KPH=30.)
  step = early(lambda *args: limits.ANGLE_PASSIVE_EARLY_MIN_KPH, limits, 2, 45, 22, True)
  ctrl = NS(p145_kind=None, angle_passive_active=True, driver_pressed=False, lc_on=False,
            rain_active=False, rain_w=0, parking_mode_active=False, low_speed_cam_latched=False)
  cs = NS(out=NS(canValid=True, vEgoRaw=7., steeringAngleDeg=12*side, steeringRateDeg=-10*side,
                 steeringTorque=10, leftBlinker=False, rightBlinker=False, steeringPressed=False))
  cc = NS(latActive=True, leftBlinker=False, rightBlinker=False, actuators=NS(steeringAngleDeg=18*side))
  args = (ctrl, True, 0, 0, 0, False, None, cs, cc)
  assert step(*args) == 30.
  assert step(*args) == 20.
  assert limits.ANGLE_PASSIVE_EARLY_MIN_KPH == 30.
  cs.out.canValid = False
  assert step(*args) == 30.
  cs.out.canValid = True
  assert step(*args) == 30.
  cc.leftBlinker = True
  assert step(*args) == 30.
  cc.leftBlinker = False
  cs.out.steeringTorque = -180
  assert step(*args) == 30.


def test_synthetic_lag_is_local():
  from tools.i6nv3_bench.phase240_timing import simulate
  args = (80, -1, 'nominal', 1.8, 4, 1.4, 's_curve')
  before = simulate(args, [(False, {})])
  other = simulate(args, [(False, {'ANT_TAU_S': .15})], .075)
  assert other != before
  assert simulate(args, [(False, {})]) == before


def test_logged_measurements(tmp_path):
  from tools.i6nv3_bench.phase250_logged import baseline
  d, _, _ = inputs()
  for key in ('lb', 'rb', 'pressed'):
    d[key] = d[key].astype(bool)
  d['cc_used'] = np.full(48, 5.)
  d['ll_y_l'][:] = -1.5
  d['ll_y_r'][:] = 1.7
  d['tx_step_active'][0] = -1
  d['tq_s'][1] = 60
  d['tq_s'][2] = -180
  d['rb'][3] = True
  d['v'][4] = 30.
  f = tmp_path / 'log.npz'
  np.savez(f, **d)
  rows = list(baseline([f]))
  assert rows[0]['light'] == rows[0]['clear_samples'] == 44
  assert rows[0]['center_p95_cm'] == 10
  assert rows[0]['same'] == rows[0]['opposed_onset'] == 1
  assert rows[0]['lane'] == 1 and rows[3]['valid'] == 1


def test_rising_trial_keeps_angle_and_stops_on_input():
  from types import SimpleNamespace as NS
  from tools.i6nv3_bench.phase247_trials import rising

  ctrl = NS(rain_active=False, rain_w=0., parking_mode_active=False, low_speed_cam_latched=False,
            pf_on=False, driver_pressed=False)
  cs = NS(out=NS(canValid=True, steeringPressed=False, steeringTorque=0))
  step = rising(lambda state, car, lat, gain, angle, *args: (gain, angle, args[-1]))

  def send(gain, blink=False, active=True):
    return step(ctrl, cs, True, gain, -11., True, True, blink, False, False, False, 0, -14., -9., -9., None,
                -9., 26., active)

  assert send(.08) == (.08, -11., True)
  assert send(.10) == pytest.approx((.108, -11., True))
  assert send(.12, blink=True) == (.12, -11., True)
  assert send(.14) == (.14, -11., True)
  cs.out.steeringTorque = 180
  assert send(.16) == (.16, -11., True)
  assert send(0., active=False) == (0., -11., False)
