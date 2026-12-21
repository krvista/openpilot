"""Phase 169: the gain the Phase 156 MDPS zero-offset shift takes away is kept away (decision, no change to the car).

The error boost of the ACI gain reads request - SAS. Before the shift that difference carried the start's MDPS zero
offset b, so a start with a large |b| drove at gain 1.0 on straights and in corners whatever the servo error; with the
shift on the controller works in the SAS frame and every start runs the designed schedule of a b = 0 start (base
ceiling, boost on the real servo error). Kept: STEERING_RULES section 2-4, report section 201.

These tests pin that state with the real CarController in a closed-loop model (MDPS angle follows the bus angle with
5 frames of delay, dm/dt = (gain x (bus - m) - D) / 0.15 s, SAS = m - b), so a later change of the coupling is a
deliberate one:
  - with the shift on, the hands-off message gain on a straight and in a held corner does not depend on b;
  - with the shift off a large |b| gives 1.0 (the coupling that the shift removes);
  - corner entries at 3-10 deg/s with the shift on are not later than with it off (owner rule 4 against the build
    before Phase 156); a slow entry (1 deg/s) costs a few ms without the corner-ahead signal and nothing with it."""
import collections

import numpy as np
import pytest

from phase_tests.harness import Sim
from opendbc.car.hyundai import carcontroller as ccmod
from opendbc.car.hyundai.values import CarControllerParams as P

KPH = 1 / 3.6
N0 = 1500           # straight frames before the corner


def _drive(b, shift_on, v_kph, theta=0.0, rate=5.0, hold_s=6.0, droop=0.15, seed=169, ahead=False, catchup=False):
  """Hands off, closed loop. Shift on: the request is in the SAS frame and the learner's target is b. Shift off: the
  request carries b (what the lateral loop had to ask for to put the wheel straight). ahead: CarControlSP.cornerAhead
  rises over the 1.4-0.6 s before the turn-in and holds 1.0 into the ramp. catchup: the Phase 162 step (off by default:
  these tests measure what the shift itself costs; the shift-off run's request carries b, which would open the step's
  centre gate on a straight and so credit the step to the shift-off side). Returns (gain, SAS, theta, n_ramp)."""
  rng = np.random.default_rng(seed)
  old, old_cc = P.MDPS_ZERO_COMP, P.CMD_CATCHUP
  P.MDPS_ZERO_COMP, P.CMD_CATCHUP = bool(shift_on), bool(catchup)
  try:
    s = Sim()
    nr = int(round(abs(theta) / rate * 100)) if theta else 0
    n = N0 + nr + int(hold_s * 100)
    th = np.zeros(n)
    if theta:
      th[N0:N0 + nr] = np.linspace(0.0, theta, nr, endpoint=False)
      th[N0 + nr:] = theta
    m = b
    q = collections.deque([m] * 5, maxlen=5)
    G, SAS = np.zeros(n), np.zeros(n)
    nz = 0.0
    for k in range(n):
      if k % 5 == 0:
        nz = 0.05 * rng.standard_normal()
      ca = None
      if ahead:
        x = min(max((1.4 - (N0 - k) / 100.0) / 0.8, 0.0), 1.0) if k < N0 else (1.0 if k < N0 + nr // 2 + 100 else 0.0)
        ca = x * x * (3 - 2 * x)
      s.step(v=v_kph * KPH, tq=0.0, wheel=m - b, cmd=th[k] + (0.0 if shift_on else b) + nz, mdps_angle_2=m, lat_active=True,
             cruise_enabled=True, lane_prob_min=1.0, mdps_zero_fast=(b, b, 30) if shift_on else None, corner_ahead=ca)
      msg = s.lkas_alt()
      g = float(msg['ADAS_ACIAnglTqRedcGainVal'])
      q.append(float(msg['ADAS_StrAnglReqVal']))
      if int(msg['LKAS_ANGLE_ACTIVE']) == 2:
        d = droop * np.sign(theta) * min(abs(m - b) / abs(theta), 1.0) if theta else 0.0
        m += (g * (q[0] - m) - d) * (0.01 / 0.15)
      G[k], SAS[k] = g, m - b
    return G, SAS, th, nr
  finally:
    P.MDPS_ZERO_COMP, P.CMD_CATCHUP = old, old_cc


def _ramp_lag_ms(sas, th, nr, theta, rate):
  i0 = N0 + min(50, nr // 2)
  return float(np.mean((th[i0:N0 + nr] - sas[i0:N0 + nr]) * np.sign(theta))) / rate * 1000.0


@pytest.mark.parametrize("v_kph,ceiling", [(100.0, 0.900), (60.0, 0.800)])
def test_straight_gain_does_not_depend_on_b_with_the_shift_on(v_kph, ceiling):
  tail = slice(-300, None)
  on = {b: _drive(b, True, v_kph)[0][tail].mean() for b in (0.0, 1.0, -0.5)}
  assert abs(on[0.0] - ceiling) < 0.01                    # the designed hands-off ceiling
  assert all(abs(on[b] - on[0.0]) < 0.005 for b in on)     # a large |b| start runs the same schedule
  off = {b: _drive(b, False, v_kph)[0][tail].mean() for b in (0.0, 1.0, -0.5)}
  assert abs(off[0.0] - on[0.0]) < 0.005
  assert off[1.0] > 0.99 and off[-0.5] > 0.99              # the coupling the shift removed: b fed the boost


def test_mid_corner_gain_does_not_depend_on_b_with_the_shift_on():
  mid = slice(-400, None)
  on = {b: _drive(b, True, 80.0, theta=8.0)[0][mid].mean() for b in (0.0, 1.0, -0.5)}
  assert abs(on[0.0] - 0.848) < 0.01
  assert all(abs(on[b] - on[0.0]) < 0.005 for b in on)
  off = {b: _drive(b, False, 80.0, theta=8.0)[0][mid].mean() for b in (1.0, -0.5)}
  assert min(off.values()) > 0.99


@pytest.mark.parametrize("v_kph,theta,rate", [(80.0, 8.0, 5.0), (100.0, 4.0, 3.0), (100.0, -4.0, 3.0)])
def test_corner_entry_not_later_than_shift_off(v_kph, theta, rate):
  for b in (1.0, -0.5):
    _, sas_on, th, nr = _drive(b, True, v_kph, theta=theta, rate=rate, hold_s=2.0)
    _, sas_off, _, _ = _drive(b, False, v_kph, theta=theta, rate=rate, hold_s=2.0)
    assert _ramp_lag_ms(sas_on, th, nr, theta, rate) <= _ramp_lag_ms(sas_off, th, nr, theta, rate) + 1.0


def test_slow_corner_entry_cost_is_small_and_gone_with_the_corner_ahead_signal():
  # 100 km/h, 4 deg at 1 deg/s: the servo error stays under the boost start during the ramp, so the shift-off run's
  # b-made 1.0 against the ceiling 0.900 shows as a few ms (report section 201: +7.2-7.4 ms); the corner-ahead signal
  # arms the boost (Phase 107c) for both and the difference goes
  cost = {}
  for b in (1.0, -0.5):
    lag = {}
    for on in (True, False):
      for ahead in (False, True):
        _, sas, th, nr = _drive(b, on, 100.0, theta=4.0, rate=1.0, hold_s=2.0, ahead=ahead)
        lag[on, ahead] = _ramp_lag_ms(sas, th, nr, 4.0, 1.0)
    cost[b] = lag[True, False] - lag[False, False]
    assert cost[b] <= 10.0
    assert lag[True, True] <= lag[False, True] + 1.0
  assert cost[1.0] > 3.0     # the cost is real (b side of a b-made 1.0), so the bound above is not vacuous


@pytest.mark.parametrize("v_kph,theta,rate", [(80.0, 8.0, 5.0), (100.0, 4.0, 3.0), (100.0, -4.0, 3.0), (100.0, 4.0, 1.0)])
def test_shift_on_with_the_catchup_step_is_not_later(v_kph, theta, rate):
  # the shipped combination (shift on, Phase 162 step on) is not later at a corner entry than the shift alone
  for b in (1.0, -0.5):
    _, sas_cc, th, nr = _drive(b, True, v_kph, theta=theta, rate=rate, hold_s=2.0, catchup=True)
    _, sas_no, _, _ = _drive(b, True, v_kph, theta=theta, rate=rate, hold_s=2.0)
    assert _ramp_lag_ms(sas_cc, th, nr, theta, rate) <= _ramp_lag_ms(sas_no, th, nr, theta, rate) + 0.5


def test_the_kept_coupling_is_the_error_input(monkeypatch):
  # the closed option, as a guard of the tests above: feeding the applied shift back into the boost input brings the
  # b-made gain back with the shift on (straight 100 km/h, b = +1.0)
  orig = ccmod.compute_torque_reduction_gain
  holder = {}

  def fed_back(steering_torque, v_ego_kph, lat_active, last_gain, steering_error, *a, **kw):
    cc = holder.get('cc')
    shift = (cc.mzc_bus_c / 10.0) if cc is not None else 0.0
    return orig(steering_torque, v_ego_kph, lat_active, last_gain, steering_error + shift, *a, **kw)

  init = ccmod.CarController.__init__

  def grab(self, *a, **kw):
    init(self, *a, **kw)
    holder['cc'] = self

  monkeypatch.setattr(ccmod.CarController, '__init__', grab)
  monkeypatch.setattr(ccmod, 'compute_torque_reduction_gain', fed_back)
  assert _drive(1.0, True, 100.0)[0][-300:].mean() > 0.99
