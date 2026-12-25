"""Phase 233. Checks on new inputs only, before the unchanged lane low-pass."""
from types import SimpleNamespace as NS

import pytest

from openpilot.selfdrive.controls import controlsd as cd
from phase_tests.test_phase228 import car, frame


@pytest.mark.parametrize('sign', [-1., 1.])
@pytest.mark.parametrize('dw', [-.30, .30])
def test_preview_reduction_cannot_reverse_or_amplify(sign, dw):
  for other in (-2., -1., -.8, 0., 2.):
    result = cd._taper_input(sign, sign * other, -.08 * sign, .1 * sign, dw) * sign
    assert .5 <= result <= 1.
    if other <= -1.:
      assert result == 1.
    else:
      assert .5 * (1 + other) <= result + other <= 1 + other
  assert cd._taper_input(sign, 0., -.08 * sign, .1 * sign, dw) == .5 * sign
  assert cd._taper_input(sign, 0., -.08 * sign, .2 * sign, .10) == .875 * sign


@pytest.mark.parametrize('near,ahead,dw', [
  (.06, .12, .2), (.05, -.12, .2), (.20, -.12, .2), (.07, -.05, .2), (.07, -.1, .099),
  (float('nan'), -.12, .2), (.06, float('nan'), .2), (.06, -.12, float('nan')),
])
def test_no_disagreement_or_unusable(near, ahead, dw):
  assert cd._taper_input(-1., 0., near, ahead, dw) == -1.


def preview(enabled, monkeypatch, quiet=100, prob=.66, torque=0., action=.0004, opening=False):
  monkeypatch.setattr(cd, 'LANE_TAPER_DAMP', enabled)
  # fe/63-like signs, one boundary opening ahead, 18 m/s.
  state = NS(_preview_quiet=quiet, _hand_quiet=200)
  if opening:
    cd.Controls._lane_center(state, frame(0, -1.35, 1.35), car(), action, True)
  m = frame(1, -1.35, 1.57, prob)
  edge = m.ref.laneLines[1]
  edge.y = [-1.35 - .14 * x / 36. for x in edge.x]
  m.ref.position.y = [.07] * len(m.ref.position.x)
  cd.Controls._lane_center(state, m, car(steeringTorque=torque), action, True)
  return state._lc_p, state._lc_i


def test_preview_only(monkeypatch):
  before, integral = preview(False, monkeypatch)
  after, new_integral = preview(True, monkeypatch)
  assert before < after < 0.
  assert integral == new_integral


@pytest.mark.parametrize('kw', [{'quiet': 99}, {'prob': .8}, {'prob': .5}, {'torque': 60.},
                                {'action': .001}, {'opening': True}])
def test_keep_existing_behavior(monkeypatch, kw):
  assert preview(False, monkeypatch, **kw) == preview(True, monkeypatch, **kw)
