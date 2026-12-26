"""Do not accept an interruption test that never changed the preceding output."""
import numpy as np
import pytest

from tools.i6nv3_bench.phase269_residual import challenge, closing, compare


def test_reversal_requires_growth_on_the_held_side():
  for sign in (-1, 1):
    q = [sign*30.]*8
    assert closing(q, sign*32., sign*23.)
    assert not closing(q, sign*30.1, sign*23.)
    assert not closing(q, sign*32., -sign*23.)
    assert not closing(q[1:], sign*32., sign*23.)
    assert not closing(q, np.nan, sign*23.)
    assert not closing(q, None, sign*23.)


def test_only_select_changes_with_full_followup_and_check_the_prior_sample():
  a = np.zeros((3, 70))
  a[1:] = 1.
  wheel = np.zeros(70)
  assert challenge(a, a, wheel) is None
  b = a.copy()
  b[0, 20:] = 4.
  assert challenge(a, b, wheel) is None
  b[0, 19] = 2.
  assert challenge(a, b, wheel) == 20
  with pytest.raises(ValueError):
    compare(a, b, wheel, 19)
  assert compare(a, b, wheel, 20) == {'first': 1, 'after': 50, 'up': 50, 'active_up': 0, 'gain_up': 0,
                                       'step_deg': 2., 'step_gain': 0.}


def test_equal_force_still_counts_as_a_different_angle():
  a = np.ones((3, 70))
  b = a.copy()
  b[0, 5:7] = -1.
  wheel = np.zeros(70)
  i = challenge(a, b, wheel)
  result = compare(a, b, wheel, i)
  assert i == 6 and result['after'] == 1 and result['up'] == 0


def test_local_lead_keeps_zero_direction_and_rate_bound():
  from tools.i6nv3_bench.phase269_residual import local_lead
  for previous in np.linspace(0., 8., 20):
    for nominal in np.linspace(max(0., previous-.8), min(8., previous+.8), 10):
      new = local_lead(previous, nominal, .8)
      assert 0 <= new and new+1e-9 >= nominal*.8
      assert nominal-.25-1e-9 <= new <= nominal and abs(new-previous) <= .8+1e-9
  assert local_lead(1., 0., .8) == 0.
