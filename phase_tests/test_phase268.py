"""Use elapsed time and separate low gain from low steering support."""
import numpy as np
import pytest

from tools.i6nv3_bench.phase264_letgo import COLS
from tools.i6nv3_bench.phase268_bends import measure, request
from tools.i6nv3_bench.phase268_return import events, response


def data():
  d = {k: np.zeros(240) for k in COLS}
  d['T'] = np.arange(240)*.012
  for k in ('can_valid', 'lat', 'pressed', 'lb', 'rb'):
    d[k] = np.full(240, k in ('can_valid', 'lat'))
  d['v'][:] = 27.
  d['ang'][:] = -30.
  d['cc_used'][:] = -34.
  d['hand_flags'][52:102] = 2
  d['lat_reason'][102:122] = 5
  d['tx_step_active'][103:] = 2
  d['tx_step_gain'][103:] = .15
  d['tx_step_angle'][103:] = -40.
  return d


def test_new_time_axis_and_replay_offset():
  d = data()
  replay = {'idx': np.arange(5, 240), 'bus_on': np.ones(235, bool), 'gain': np.full(235, .3),
            'bus': np.full(235, -24.), 'cmd': np.full(235, -34.)}
  replay['gain'][:96] = 0.
  rows, skip = events(d, replay)
  r, = rows
  assert not skip and r['sec'] == 1.2 and r['elapsed_ms'] == 504 and r['latched_ms'] == 240
  assert r['first_ms'] == 36 and r['steady_ms'] is None and r['toward_ms'] == 36
  assert r['replay_first_ms'] == r['replay_steady_ms'] == 12 and r['replay_toward_ms'] is None
  replay['idx'][10] += 1
  with pytest.raises(ValueError):
    events(d, replay)


def test_zero_and_short_bursts_do_not_count_as_sustained():
  t = np.arange(31)*.01
  gain = np.zeros(31)
  gain[:9] = gain[20:] = .3
  r = response(t, gain > 0, gain, np.ones(31), np.zeros(31), np.ones(31))
  assert r['steady_ms'] == 200 and r['drops'] == 1 and r['above_ms'] == 190
  assert r['toward_ms'] is None


@pytest.mark.parametrize('key,val', [('can_valid', False), ('tx_step_active', -1), ('tx_step_angle', np.nan),
                                      ('cc_used', np.nan), ('lb', True), ('tq_s', 180), ('lat', False)])
def test_interruption_or_missing_data_excluded(key, val):
  d = data()
  d[key][120] = val
  assert not events(d)[0]


def test_gap_and_reverse_time_rejected():
  d = data()
  d['T'][115:] += .1
  assert events(d)[1]['data'] == 1
  d['T'][60] = d['T'][59]
  with pytest.raises(ValueError):
    events(d)


def test_low_speed_profiles_and_units():
  stair = request('stair', 30.)
  assert stair(15) == stair(19) > stair(20)
  resume = request('resume', -30.)
  assert resume(0) == resume(150) < resume(50)
  wheel = np.full(175, 30.)
  q = measure((wheel, wheel-1, wheel*0., wheel*0., 2))
  assert q['lift_ms'] == 20 and q['outside_deg'] == q['rms_deg'] == 1. and q['inside_deg'] == 0.


def test_invalid_history_is_not_used_to_establish_a_press():
  d = data()
  d['can_valid'][82] = False
  assert events(d)[1]['data'] == 1


def test_reinput_observation_ends_before_effort_and_separates_parking():
  d = data()
  d['tq_s'][120:128] = -180
  d['lat_reason'][102:112] = 4
  d['tx_step_gain'][120:] = .9
  assert not events(d)[0]
  rows, _ = events(d, reinput=True)
  row, = rows
  assert row['parking_ms'] == 120 and row['latched_ms'] == 108
  assert row['reinput_ms'] == 240 and row['elapsed_ms'] == 228
  assert row['steady_ms'] is None and row['above_ms'] == 0


@pytest.mark.parametrize('first,length', [(103, 10), (112, 2), (142, 8), (151, 20)])
def test_reinput_rejects_chatter_and_out_of_window_effort(first, length):
  d = data()
  d['tq_s'][first:first+length] = 200
  assert not events(d, reinput=True)[0]
