"""Phase 220 (report §245; owner's decisions of 12-25): five changes of one build.
(a) the hands-on detection no longer delays the yield of the hold freeze (HOLD_CLIMB_FRAMES_HOD0 30 -> 10);
(b) a let-go lead ended by a torque below the grip level starts again after the restarts are used up
    while the bus angle stands 3 deg or more behind the request (FAST_RETURN_RESTART_FREE_NM);
(c) the message gain comes back by 0.02 a frame after the car's own factory LFA (LFA_RETURN_RISE);
(d) a lane-dropout hold in a bend follows a plan that winds further in (LANE_DROPOUT_CURVE_K);
(e) the dropout prompt asks for the driver, with one sound (LANE_DROPOUT_TAKEOVER);
and the three hand levels stand in one place (HAND_LIGHT_NM, HAND_GRIP_NM, the EPS flag). Each has its own kill."""
import os
import re
import types

import pytest

import openpilot.selfdrive.controls.controlsd as cd
from opendbc.car.hyundai.carcontroller import CarController
from opendbc.car.hyundai.values import CarControllerParams as P
from openpilot.selfdrive.selfdrived import events as ev
from phase_tests import test_phase93 as h
from phase_tests import test_phase217 as t

ROOT = os.path.normpath(os.path.join(os.path.dirname(__file__), ".."))
OFF = dict(HOLD_CLIMB_FRAMES_HOD0=30, FAST_RETURN_RESTART_FREE_NM=0.0, LFA_RETURN_RISE=0.0)


def test_shipped_values():
  assert P.HOLD_CLIMB_FRAMES_HOD0 == P.HOLD_CLIMB_FRAMES == 10
  assert P.FAST_RETURN_RESTART_FREE_NM == P.HAND_GRIP_NM == P.RAW_PRESS_NM == 180.0 and P.HAND_LIGHT_NM == 60.0
  assert P.FAST_RETURN_NM == 120.0 and P.FAST_RETURN_RESTARTS == 2
  assert P.LFA_RETURN_RISE == 0.02 <= P.ACIGAIN_RATE_UP_CAP_V[0] and P.LFA_RETURN_HAND_NM < P.FAST_RETURN_NM
  assert (cd.LANE_DROPOUT_CURVE_K, cd.LANE_DROPOUT_CURVE_MIN, cd.LANE_DROPOUT_CURVE_MAX) == (3.0e-3, 1.1, 2.0)
  assert cd.LANE_DROPOUT_CURVE_K == cd.LOWCONF_CURVE_K[1]


# ---------------------------------------------------------------- (a) the hands-on detection
def test_freeze_onset_is_the_same_for_every_hod_reading():
  def run(hod):
    from phase_tests import test_phase204 as q
    rows = [(-220.0, -37, -42, False, hod, 0.6)] * 40
    return q.edges([x[2] for x in q.bare(rows, True)])
  assert run(0) == run(-1) == run(3) != []


def test_hod_zero_changes_no_message_of_the_controller():
  from phase_tests import test_phase167 as q
  import numpy as np
  sc = q.scen(25, n=1500)
  n = len(sc['lat'])
  assert q._hod_run(sc, np.full(n, 0), wiper=False) == q._hod_run(sc, np.full(n, -1), wiper=False)


# ---------------------------------------------------------------- (b) the lead's restarts
def swings(peak):
  """a press in a bend, a let-go, then torque swings of `peak` Nm every 0.12 s while the request runs on"""
  x = [dict(v=30.0, tq=0.0, wheel=5.0, cmd=5.0)] * 300 + [dict(v=30.0, tq=500.0, wheel=8.0, cmd=5.0)] * 60
  for k in range(120):
    tq = peak if (k > 10 and k % 12 < 2) else 20.0
    x.append(dict(v=30.0, tq=tq, wheel=max(8.0 - 0.1 * k, 4.0), cmd=5.0 + 0.2 * k))
  return x


@pytest.mark.usefixtures("before_phase325")   # (Phase 325, later: its bus angle stands nearer to the wheel)
def test_the_bus_does_not_stand_still_behind_torque_swings():
  rows = swings(140.0)
  on, off = t.run(rows)[0], t.run(rows, **OFF)[0]
  gap = lambda r: sum(x['cmd'] - a['bus'] for a, x in zip(r[380:], rows[380:]))
  assert gap(on) < 0.8 * gap(off)
  assert all(a['bus'] >= b['bus'] - 0.3 for a, b in zip(on[380:], off[380:]))


def test_a_grip_counts_as_before():
  rows = swings(200.0)
  on, off = t.run(rows)[0], t.run(rows, **OFF)[0]
  assert all(a['msgs'] == b['msgs'] for a, b in zip(on, off))


@pytest.mark.parametrize("seed", range(20, 28))
def test_press_frames_within_the_margin(seed):
  """EPS flag / driver_pressed / raw >= 180 Nm: not more gain or force than the build before, but the owner's margin"""
  rows = t.fuzz(seed)
  on, off = t.run(rows)[0], t.run(rows, **OFF)[0]
  for a, b, x in zip(on, off, rows):
    if a['eps'] or a['dp'] or abs(x['tq']) >= P.HAND_GRIP_NM:
      fa, fb = (r['g'] * abs(r['bus'] - x['wheel']) if r['act'] else 0.0 for r in (a, b))
      assert a['g'] <= max(b['g'] + 0.08, t.FLOOR) + 1e-9 and fa <= max(fb + 0.20, P.PRESS_FLOOR_F_PRESS) + 1e-6


# ---------------------------------------------------------------- (c) the way back after the factory LFA
def lfr(states, gains, tq=None, grip=None, active=None, rain=False, before=1.0):
  o = types.SimpleNamespace(rain_active=rain, rain_w=0.0, p145_kind=None, hcf_on=False, pf_gain=before)
  out = []
  for k, (s, g) in enumerate(zip(states, gains)):
    v = CarController._lfa_return_rise(o, g, s, True if active is None else active[k], bool(grip and grip[k]), tq[k] if tq else 0.0)
    out.append(v)
    o.pf_gain = v
  return out, o


def test_lfa_return_climbs_to_the_gain_before():
  states = [0] * 5 + [2] * 20 + [3] * 30 + [0] * 150
  slow = [1.0] * 5 + [0.0] * 20 + [min(0.004 * k, 1.0) for k in range(180)]
  out, o = lfr(states, slow)
  assert out[:25] == slow[:25]
  assert all(x >= y - 1e-9 for x, y in zip(out, slow))
  assert max(b - a for a, b in zip(out[25:-1], out[26:])) <= 0.02 + 1e-9
  assert out[25 + 50] >= 0.99 and max(out) <= 1.0


def test_lfa_return_never_under_a_hand_blinker_or_rain():
  states = [0] * 5 + [2] * 20 + [0] * 100
  slow = [1.0] * 5 + [0.0] * 20 + [0.004 * k for k in range(100)]
  hand = [150.0 if k >= 40 else 0.0 for k in range(125)]
  out, _ = lfr(states, slow, tq=hand)
  assert out[40:] == slow[40:] and out[39] > slow[39]
  assert lfr(states, slow, grip=[k >= 30 for k in range(125)])[0][30:] == slow[30:]
  assert lfr(states, slow, active=[k < 26 for k in range(125)])[0][26:] == slow[26:]
  out, o = lfr(states, slow, rain=True)
  assert out == slow and not hasattr(o, 'lfr')


def test_lfa_return_leaves_no_state_without_an_event():
  s = t.run([dict(v=70.0, tq=0.0, wheel=2.0, cmd=2.0)] * 50)[1]
  assert 'lfr' not in s.cc.__dict__


# ---------------------------------------------------------------- (d) the dropout hold in a bend
@pytest.mark.parametrize("sign", [1.0, -1.0])
def test_hold_in_a_bend_follows_a_tighter_plan(sign):
  k = 8e-3
  s = h.latched(v=49.0 / 3.6, k=k, sign=sign)
  hold = abs(s.lane_dropout_hold_k)
  out = h.trace(s, 120, h.mk_lanes(sign * 1.5 * k, 0.05, 0.05))
  assert s.lane_dropout and 1.3 * hold < abs(out[-1]) <= 1.5 * k + 1e-6 and out[-1] * sign > 0.0
  assert h.max_rate_dps(out[1:], out[0]) <= 30.0 * 1.02
  # bounded: a plan that runs away gets no more than twice the held value
  out = h.trace(s, 100, h.mk_lanes(sign * 6.0 * k, 0.05, 0.05))
  assert abs(out[-1]) <= 2.0 * hold + 1e-6


def test_hold_on_a_straight_stays_frozen():
  for k in (0.0, 1.0e-3, 1.8e-3):
    s = h.latched(v=60.0 / 3.6, k=k if k else 1e-5)
    hold = s.lane_dropout_hold_k
    assert abs(hold) < cd.LANE_DROPOUT_CURVE_K
    out = h.trace(s, 200, h.mk_lanes(12e-3, 0.05, 0.05))
    assert s.lane_dropout and all(abs(o - hold) <= h.EPS for o in out)


def test_hold_never_follows_to_the_other_side():
  s = h.latched(v=49.0 / 3.6, k=8e-3)
  hold = s.lane_dropout_hold_k
  assert all(o >= 0.0 for o in h.trace(s, 100, h.mk_lanes(-12e-3, 0.05, 0.05))) and hold > 0.0


# ---------------------------------------------------------------- (e) the prompt
def test_prompt_text_and_sound(monkeypatch):
  a = ev.lane_dropout_alert(None, None, None, True, 0, None)
  assert (a.alert_text_1, a.alert_text_2) == ("Lane Lines Lost", "Hold the Steering Wheel")
  assert (a.alert_text_1 + a.alert_text_2).isascii()
  assert a.audible_alert == ev.AudibleAlert.prompt and a.alert_status == ev.AlertStatus.userPrompt
  monkeypatch.setattr(ev, "LANE_DROPOUT_TAKEOVER", False)
  b = ev.lane_dropout_alert(None, None, None, True, 0, None)
  assert b.alert_text_2 == "Holding steering" and b.audible_alert == ev.AudibleAlert.none


def test_docs():
  rd = lambda p: open(os.path.join(ROOT, p), encoding="utf-8").read()
  assert "Phase 220" in rd("CHANGELOG.md")[:2500]
  rules = rd("tools/i6nv3_bench/STEERING_RULES.md")
  for w in ("Phase 220", "`HAND_GRIP_NM`", "`LFA_RETURN_RISE = 0.0`", "`LANE_DROPOUT_TAKEOVER = False`", "우선순위"):
    assert w in rules, w
  assert re.search(r"^## §245 ", rd("tools/i6nv3_bench/ROUTE8_REPORT.md"), re.M)
