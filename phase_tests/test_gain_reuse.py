"""Reusing identical ACI evaluations must preserve the press and anticipation histories."""
import pytest

from opendbc.car.hyundai import carcontroller
from phase_tests.harness import Sim


@pytest.fixture
def gain_calls(monkeypatch):
  sim = Sim()
  for _ in range(300):
    sim.step(v=27.5, cmd=.2)
  calls = []
  compute = carcontroller.compute_torque_reduction_gain

  def track(*args, **kwargs):
    result = compute(*args, **kwargs)
    calls.append((args[3], args[4], kwargs["rate_dn_floor"], result))
    return result

  monkeypatch.setattr(carcontroller, "compute_torque_reduction_gain", track)
  return sim, calls


def test_identical_gain_inputs_once_per_tick(gain_calls):
  sim, calls = gain_calls
  for _ in range(3):
    calls.clear()
    sim.step(v=27.5, cmd=.2)
    assert len(calls) == 1
    assert sim.cc.aci_gain_last == sim.cc.ant_sh_last == sim.cc.aci_gain_ref == sim.cc.ant_sh_ref == calls[0][3]


def test_pressed_floors_and_release_histories_stay_separate(gain_calls):
  sim, calls = gain_calls
  sim.step(v=27.5, cmd=.2, tq=450, pressed=True)
  assert calls[0][2] < calls[1][2]
  ref, last = sim.cc.aci_gain_ref, sim.cc.aci_gain_last
  assert ref > last
  assert (sim.cc.ant_sh_ref, sim.cc.ant_sh_last) == (ref, last)
  calls.clear()
  sim.step(v=27.5, cmd=.2, tq=0, pressed=False)
  assert (calls[0][0], calls[1][0]) == (ref, last)
  assert sim.cc.aci_gain_last <= sim.cc.aci_gain_ref


def test_preview_and_divergent_shadow_cannot_use_main_result(gain_calls):
  sim, calls = gain_calls
  sim.cc._cc_sp.cornerAheadAddDeg = .35
  sim.step(v=27.5, cmd=.2)
  assert any(abs(error - (calls[0][1] - .35)) < 1e-6 for _, error, _, _ in calls[1:])
  sim.cc._cc_sp.cornerAheadAddDeg = 0.
  sim.cc.ant_sh_ref, sim.cc.ant_sh_last = .6, .4
  calls.clear()
  sim.step(v=27.5, cmd=.2)
  assert {.6, .4}.issubset(last for last, _, _, _ in calls)
  assert sim.cc.aci_gain_last <= sim.cc.ant_sh_last
