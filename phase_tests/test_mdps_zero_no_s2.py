"""The MDPS zero-offset shift (Phase 155 / 156, _mdps_zero_comp) on a frame without STEERING_ANGLE_2.

A frame without STEERING_ANGLE_2 is a hand frame by the shift's own rule: the shift goes to 0 inside the panda window.
Where the window cannot take all of it off in that frame, the gain is lowered by the force ratio in both angle frames -
and that loop read STEERING_ANGLE_2 itself: TypeError. carstate sets the signal on every update, so the car does not
get there; a rig that drops the signal did. Now such a frame goes out with gain 0, as _cc_force_gain gives without
STEERING_ANGLE_2 (nothing to compare in its frame). With the signal present the loop is the one it was.

Pinned here: no exception at three speeds, gain 0 (the message's and the step's own), the shift taken back by the
governor's step and no more; a frame without the signal while no shift stands does not reach the loop; with the signal
present the lowered gain of a hand frame is the force ratio as before (computed here from the message, both frames)."""
import math

import pytest

import opendbc.car.hyundai.carcontroller as ccmod
from opendbc.car.hyundai.values import CarControllerParams as P
from phase_tests.harness import Sim

KPH = 1 / 3.6
C = ccmod.CarController


@pytest.fixture
def no_s2(monkeypatch):
  """frames listed in the returned set reach the controller without STEERING_ANGLE_2 (the harness always gives one)"""
  drop, n = set(), [0]
  real = C.create_canfd_msgs

  def create(self, a, b, c, d, e, f, CS, CC):
    if n[0] in drop:
      CS.mdps_angle_2 = None
    n[0] += 1
    return real(self, a, b, c, d, e, f, CS, CC)

  monkeypatch.setattr(C, "create_canfd_msgs", create)
  return drop, n


def _to_shift(s, v, steps=11, tq=0.0):
  """drive until the zero-offset shift stands at `steps` x 0.1 deg (target 1.1 deg); returns the governor's step seen"""
  kw = dict(v=v * KPH, wheel=2.0, mdps_angle_2=2.0, cmd=2.0, cruise_enabled=True, lane_prob_min=1.0, lfa_state=0, mdps_zero_fast=1.1)
  for _ in range(3000):
    s.step(tq=tq, **kw)
    if abs(int(s.cc.mzc_bus_c)) >= steps:
      break
  assert int(s.cc.mzc_bus_c) == steps and s.lkas_alt()["LKAS_ANGLE_ACTIVE"] == 2
  return kw


@pytest.mark.parametrize("v,back", [(126.6, 1), (80.0, 2), (50.0, 5)])
def test_a_frame_without_steering_angle_2_while_the_shift_stands(no_s2, v, back):
  drop, n = no_s2
  s = Sim()
  kw = _to_shift(s, v)
  bus = float(s.lkas_alt()["ADAS_StrAnglReqVal"])
  assert float(s.lkas_alt()["ADAS_ACIAnglTqRedcGainVal"]) > 0.3
  drop.add(n[0])
  s.step(tq=0.0, **kw)                       # (raised TypeError before the guard)
  m = s.lkas_alt()
  assert m["LKAS_ANGLE_ACTIVE"] == 2
  assert float(m["ADAS_ACIAnglTqRedcGainVal"]) == 0.0
  # the shift comes off by the governor's step of that speed and no more: the bus stays inside the panda window
  assert int(s.cc.mzc_bus_c) == 11 - back and s.cc.mzc_lag
  assert int(round((bus - float(m["ADAS_StrAnglReqVal"])) * 10.0)) == back
  # the signal is back: the gain climbs again, never an exception
  g = []
  for _ in range(60):
    s.step(tq=0.0, **kw)
    g.append(float(s.lkas_alt()["ADAS_ACIAnglTqRedcGainVal"]))
  assert all(b >= a - 1e-9 for a, b in zip(g[:-1], g[1:])) and g[0] > 0.0 and g[-1] > 0.3, g[:8]


@pytest.mark.parametrize("v", [126.6, 80.0, 50.0])
def test_the_step_itself_returns_gain_0_without_steering_angle_2(no_s2, monkeypatch, v):
  # the message's gain is 0 at 126.6 and 80 km/h whatever this step returns (a later step lowers it on that frame): the
  # step's own return value tells the guard from a gain left as it came, at every speed
  drop, n = no_s2
  seen = []
  real = C._mdps_zero_comp

  def rec(self, CS, gain_tx, wire_tx, wheel, s2, *a, **k):
    out = real(self, CS, gain_tx, wire_tx, wheel, s2, *a, **k)
    if self.p145_kind is None:
      seen.append((gain_tx, s2, out[0], bool(self.mzc_lag)))
    return out

  monkeypatch.setattr(C, "_mdps_zero_comp", rec)
  s = Sim()
  kw = _to_shift(s, v)
  drop.add(n[0])
  s.step(tq=0.0, **kw)
  g_in, s2, g_out, lag = seen[-1]
  assert s2 is None and lag and g_in is not None and g_in > 0.3 and g_out == 0.0, (v, seen[-1])


def test_without_a_shift_the_loop_is_not_reached(no_s2):
  # no shift on the bus: the hand frame has nothing to take off and this step lowers nothing (the frame ran before the
  # guard as well; the later steps treat it as their own hand frame)
  drop, n = no_s2
  s = Sim()
  kw = dict(v=80.0 * KPH, wheel=2.0, mdps_angle_2=2.0, cmd=2.0, cruise_enabled=True, lane_prob_min=1.0, lfa_state=0)
  for _ in range(300):
    s.step(tq=0.0, **kw)
  assert int(s.cc.mzc_bus_c) == 0
  drop.add(n[0])
  s.step(tq=0.0, **kw)
  assert s.lkas_alt()["LKAS_ANGLE_ACTIVE"] == 2 and int(s.cc.mzc_bus_c) == 0 and not s.cc.mzc_lag and s.cc.mzc_gain_cap is None


def test_with_the_signal_the_lowered_gain_is_the_force_ratio_as_before(monkeypatch):
  # a hard hand while the shift stands, STEERING_ANGLE_2 present: the window cannot clear the shift, the gain is the
  # largest on the 0.004 grid with gain x |bus - wheel| not above the gain x |wire - wheel| of the message without the
  # shift, in both frames (0 across a wheel) - the loop of the build before the guard, written out here
  seen = []
  real = C._mdps_zero_comp

  def rec(self, CS, gain_tx, wire_tx, wheel, s2, *a, **k):
    out = real(self, CS, gain_tx, wire_tx, wheel, s2, *a, **k)
    if self.p145_kind is None:
      seen.append((gain_tx, wire_tx, wheel, s2, out[0], out[1], bool(self.mzc_lag), self.mzc_gain_cap))
    return out

  monkeypatch.setattr(C, "_mdps_zero_comp", rec)
  lowered = 0
  for v in (126.6, 80.0, 50.0):
    s = Sim()
    kw = _to_shift(s, v)
    del seen[:]
    cap = None
    for k in range(40):
      s.step(tq=300.0, **dict(kw, wheel=2.0 + 0.1 * (k % 3), mdps_angle_2=1.9 + 0.1 * (k % 2)))
      g0, wire, wheel, s2, g, bus, lag, cap_now = seen[-1]
      if lag and g0 is not None and cap is None:
        r = 1.0
        for wh in (wheel, s2):
          gn, gs = abs(wire - wh), abs(bus - wh)
          if (bus - wh) * (wire - wh) < 0.0:
            r = 0.0
          elif gs > gn + 1e-9:
            r = min(r, gn / gs)
        assert g == math.floor(max(g0 * r, 0.0) / 0.004 + 1e-6) * 0.004, (v, k, seen[-1])
        lowered += g < g0
      cap = cap_now
  assert lowered >= 3, lowered


def test_the_guard_is_in_the_shift_step_only():
  import inspect
  src = inspect.getsource(C._mdps_zero_comp)
  assert "for wh in ((wheel, s2) if s2_ok else ()):" in src and "r = 1.0 if s2_ok else 0.0" in src
  assert P.MDPS_ZERO_COMP
