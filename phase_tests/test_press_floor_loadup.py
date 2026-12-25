"""Press-floor rise must converge and preserve the passive and strong-press exits."""
from collections import deque
from types import SimpleNamespace

import pytest

from opendbc.car.hyundai.carcontroller import CarController


def _trace(torque, *, sign=1, other=0.0, grip=True, hb=True, gate=True, prior=0):
  cc = SimpleNamespace(rain_active=False, rain_w=0.0, gw_band_prev=False, pf_last_c=0, pf_base_c=0, fr_tq_raw=deque([prior] * 3, maxlen=4))
  out = []
  for tq in torque:
    cc.fr_tq_raw.append(abs(tq))
    cs = SimpleNamespace(out=SimpleNamespace(steeringTorque=tq * sign))
    gain, bus, active = CarController._press_floor(
      cc, cs, True, 0.0, 0.0, False, gate, False, grip, hb, True, abs(tq),
      -1.0 * sign, 0.0, other * sign, (10, 100), 0.0, 80.0, False)
    assert cc.pf_gain == pytest.approx(gain)
    out.append((gain, bus * sign, active))
  return out


@pytest.mark.parametrize('sign', [-1, 1])
def test_opposing_rise_reaches_unchanged_level(sign):
  rows = _trace([400] * 6, sign=sign)
  assert [g for g, _, _ in rows] == pytest.approx([.012, .020, .028, .032, .032, .032])
  assert all(active and bus < 0 for _, bus, active in rows)
  assert [g for g, _, _ in _trace([500] * 4, sign=sign)] == pytest.approx([.012, .012, .012, .012])


@pytest.mark.parametrize('sign', [-1, 1])
def test_assist_and_emergency_exit(sign):
  assert _trace([-400], sign=sign)[0][0] == pytest.approx(.012)
  assert _trace([399], sign=sign)[0][0] == pytest.approx(.012)
  assert _trace([400], sign=sign, gate=False) == [(0.0, 0.0, False)]
  assert _trace([400, 700, 800], sign=sign)[1:] == [(0.0, 0.0, False)] * 2
  assert _trace([400], sign=sign, other=-1.0)[0][0] == pytest.approx(.012)


@pytest.mark.parametrize('sign', [-1, 1])
def test_three_tick_rise_and_sign(sign):
  def step(t, **kw):
    return _trace([t, t], sign=sign, **kw)[1][0]
  assert step(250, prior=240) == pytest.approx(.020)
  assert step(250, prior=241) == pytest.approx(.024)
  assert step(249, prior=239) == pytest.approx(.024)
  assert step(400, prior=500) == pytest.approx(.024)
  assert step(-400) == pytest.approx(.024)
  assert step(400, other=-1.0) == pytest.approx(.024)
  assert step(400, other=-.5) == pytest.approx(.024)
  assert step(400, other=-.4) == pytest.approx(.020)
  # Still higher than three ticks ago, but already easing from 447 to 389.
  assert _trace([447, 389], sign=sign, prior=71)[1][0] == pytest.approx(.024)
