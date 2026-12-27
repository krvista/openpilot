"""Corner cue screening. Positive road error means right of centre, positive sensor angle means left."""
from types import SimpleNamespace as NS

import numpy as np
import pytest

from phase_tests.test_phase295 import fixture
from tools.i6nv3_bench.phase313_inside import KEYS, TEST_SPEEDS, inward, roads, windows
from tools.i6nv3_bench.phase314_cue import MODES, cue
from tools.i6nv3_bench.phase315_review import review


@pytest.mark.parametrize('side', (-1, 1))
def test_centring_from_outside_is_not_cutting(side):
  a = np.array([-.10, -.08, -.04])*side
  b = np.array([-.08, -.04, 0.])*side
  r = inward(a, b, side)
  assert r['trial_rms_cm'] < r['base_rms_cm']
  assert r['inside_ticks'] == r['added_inside_cm'] == r['new_inside_cm'] == 0
  b[-1] = .01*side
  r = inward(a, b, side)
  assert r['trial_rms_cm'] < r['base_rms_cm']
  assert r['inside_ticks'] == 1 and r['added_inside_cm'] == r['new_inside_cm'] == pytest.approx(1.)


def test_compare_same_tick_even_when_the_peak_shrinks():
  r = inward(np.array([.00, .1]), np.array([.03, .05]), 1)
  assert r['trial_inside_cm'] < r['base_inside_cm'] and r['added_inside_cm'] == pytest.approx(3.)
  with pytest.raises(ValueError, match='invalid paired'):
    inward(np.array([.01]), np.array([np.nan]), 1)


def test_reversal_uses_the_new_inside():
  s = (127, -1, 'lagged', 2.6, 9, 1.3, 's_curve')
  assert list(windows(s, 2640)) == [('before', -1, slice(350, 500)), ('bend', -1, slice(500, 1320)),
                                     ('reverse', 1, slice(1320, 2640))]
  with pytest.raises(ValueError, match='incomplete'):
    list(windows(s, 1100))


@pytest.mark.parametrize('side', (-1, 1))
def test_outside_needs_current_and_projected_room(side):
  state, mf, _, _ = fixture('outside')
  state._mf = mf
  state._ant_entry = (side, .002, .8)
  state._ant_kp *= side
  cd = NS(ANT_ENTRY_CAP_DEG=1., ANT_ENTRY_GAIN=.25)
  lead = side*.00004

  def check(distance, heading, mode='outside'):
    mf.lane_preview = lambda _: (side*distance, 0., 0., 3.6, 3.6)
    mf.lane_fit = lambda _: (0., side*heading, 0.)
    return cue(state, cd, mode, .2, 100., 0., lead, 1.)

  assert check(-.1, 0.) == check(.02, 0.) == check(.1, -.01) == check(np.nan, 0.) == lead
  assert abs(lead) < side*check(.10, 0.) <= 1.2*abs(lead)
  assert check(.10, 0.) == check(0., 0., 'cue')


@pytest.mark.parametrize('mode', MODES)
@pytest.mark.parametrize('gate', ('steeringTorque', 'steeringPressed', 'leftBlinker', 'rightBlinker', 'plan', 'rain', 'width', 'speed'))
def test_inherited_protections_and_preview_reporting(mode, gate):
  s, mf, cs, run = fixture(mode)
  s._mf, cs.vEgo = mf, 100/3.6
  mf.lane_preview = lambda _: (.12, 0., 0., 3.6, 3.6)
  for _ in range(150):
    value = run()
  assert value > .00015
  assert s._ant_add_deg == pytest.approx(-.75*value/.00015)
  if gate == 'plan':
    mf.lane_change_state = 2
  elif gate == 'rain':
    s._rain_w_lane = .2
  elif gate == 'width':
    mf.width_consistent = lambda _: False
  elif gate == 'speed':
    cs.vEgo = 130/3.6
  else:
    setattr(cs, gate, 180 if gate == 'steeringTorque' else True)
  assert run() == .00015 and s._ant_add_deg == -.75 and not s._timing_clear


def test_no_credit_for_undelivered_signal_and_unpaired_windows():
  rows = []
  for c, lag in roads():
    for part, _, _ in windows(c, 2640):
      rows.append(dict(zip(KEYS, c, strict=True), mode='cue', response=0, lag=lag, window=part,
                       base_rms=2., trial_rms=1., added_inside_cm=0., new_inside_cm=0., inside_ticks=0,
                       active_diff=0, changed=0, before_changed=0, signal=0))
  results = list(review(rows))
  assert len(results) == len(TEST_SPEEDS)
  assert all(r['signal_and_better_no_cut'] == r['exposed'] == 0 for r in results)
  with pytest.raises(ValueError, match='incomplete'):
    list(review(rows[1:]))
  with pytest.raises(ValueError, match='duplicate'):
    list(review([*rows, rows[0]]))
