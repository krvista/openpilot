"""Phase 127 (report §152, t174; t173 laneloss A): a soft push toward the blinker side arms the lane-change hold too
(values.py LC_HOLD_SOFT_ARM_*).

A separate copy of the gated Phase 112 / 114 / 122 machine arms when a blinker is on and raw torque (+ = left) toward its
side is >= 150 Nm for 8 frames in a row, at >= 45 km/h with |wheel| < 15 deg on that frame, once per blinker episode.
Its cap only enters the final min(): the message gain is never above HEAD (every frame, strict or not), the wire angle
is unchanged. Kill: LC_HOLD_SOFT_ARM_NM = 0.0 = Phase 124 (HEAD 617b62e81)."""
import hashlib

import numpy as np
import pytest

from phase_tests.harness import Sim
from opendbc.car.hyundai.values import CarControllerParams as P

KPH = 1 / 3.6
# HEAD 617b62e81 (Phase 124, before Phase 127; the switch absent there), every scenario below, every frame (tx, gain, lc_on)
HEAD_DIGEST = "f2c2dfcf73c6ee936996df8e610b60c64e4b0e2df974ebcf609f7b5fb6f27bea"


def c7_soft(i):
  """c7 00:58:50 shape: 57 km/h, right blinker 1.0-3.8 s, the driver crosses with -230..-330 Nm (no EPS flag) from
  2.0 s to 3.0 s, -190 to 3.6 s, then lets go."""
  tq = -280.0 if 200 <= i < 300 else (-190.0 if 300 <= i < 360 else (-20.0 if i >= 360 else 0.0))
  return dict(v=57.0, tq=tq, bl=100 <= i < 380, side=2)


def c7_fast(i):
  """c7 00:56:10 shape: 98 km/h, right blinker 1.0-6.0 s, -260..-317 Nm 1.2-2.6 s, a short push back +240 Nm at 3.0 s
  (the hold stays: a let-go needs < 60 Nm for 0.5 s), light hand -80 to 5.5 s."""
  if 120 <= i < 260:
    tq = -290.0
  elif 300 <= i < 340:
    tq = 240.0
  elif 260 <= i < 550:
    tq = -80.0
  else:
    tq = 0.0
  return dict(v=98.0, tq=tq, bl=100 <= i < 600, side=2)


def press_lc(i):
  """A normal pressed lane change (Phase 112 arms on the EPS flag); the soft machine arms as well, the result is the same."""
  tq = 420.0 if 300 <= i < 340 else (150.0 if 340 <= i < 560 else (80.0 if 560 <= i < 800 else 0.0))
  return dict(v=80.0, tq=tq, bl=330 <= i < 610, side=1)


def rest_hand(i):
  """Blinker on for 6 s, a hand resting 60-140 Nm toward it (below the soft threshold) with a 1.5-4 Hz wobble."""
  tq = (100.0 + 40.0 * np.sin(2 * np.pi * (1.5 + 2.5 * (i % 300) / 300) * i / 100)) if 120 <= i < 700 else 0.0
  return dict(v=80.0, tq=tq, bl=100 <= i < 700, side=1)


def hover_hand(i):
  """Blinker on for 7 s, a hand hovering around the soft threshold (130-190 Nm at 2-4 Hz): at most one arm, no chatter."""
  tq = (160.0 + 30.0 * np.sin(2 * np.pi * 3.0 * i / 100)) if 120 <= i < 800 else 0.0
  return dict(v=80.0, tq=tq, bl=100 <= i < 800, side=1)


def rearm(i):
  """Soft push 1.2-2.2 s, let-go 2.2-3.0 s (ends the hold), soft push again 3.2-4.2 s in the same blinker episode (no second
  arm), blinker off 5.0-6.0 s, then a new episode 6.0-9.0 s with a soft push 6.5-7.5 s (arms again)."""
  if 120 <= i < 220 or 320 <= i < 420 or 650 <= i < 750:
    tq = 200.0
  else:
    tq = 0.0
  return dict(v=80.0, tq=tq, bl=(100 <= i < 500) or (600 <= i < 900), side=1)


def slow_turn(i):
  """A 40 km/h blinker with a 220 deg junction turn while pushing (c6 23:00:08 shape): never armed (speed)."""
  wheel = -220.0 * min(max((i - 250) / 150, 0.0), 1.0) if i < 600 else -220.0 * (1 - min((i - 600) / 150, 1.0))
  tq = -260.0 if 200 <= i < 560 else 0.0
  return dict(v=40.0, tq=tq, bl=100 <= i < 650, side=2, wheel=wheel)


def bend_push(i):
  """60 km/h, wheel already at 20 deg (a ramp bend) when the soft push comes: no soft arm."""
  tq = 220.0 if 200 <= i < 400 else 0.0
  return dict(v=60.0, tq=tq, bl=100 <= i < 600, side=1, wheel=20.0)


def wrong_side(i):
  """Left blinker, torque to the right (the driver holds the car in lane): no soft arm."""
  tq = -250.0 if 150 <= i < 450 else 0.0
  return dict(v=80.0, tq=tq, bl=100 <= i < 600, side=1)


SCEN = (c7_soft, c7_fast, press_lc, rest_hand, hover_hand, rearm, slow_turn, bend_push, wrong_side)


def run(scen, on=True, n=1100):
  """Open loop through the real CarController; the wheel follows the wire loosely when no wheel angle is given."""
  keep = {k: getattr(P, k, None) for k in ("LC_HOLD_SOFT_ARM_NM", "EARLY_YIELD")}
  P.EARLY_YIELD = False
  if not on and keep["LC_HOLD_SOFT_ARM_NM"] is not None:
    P.LC_HOLD_SOFT_ARM_NM = 0.0
  try:
    s = Sim(); out = []; w = 0.0
    for i in range(n):
      x = scen(i)
      if 'wheel' in x:
        w = x['wheel']
      bl, side = x['bl'], x['side']
      s.step(v=x['v'] * KPH, tq=x['tq'], wheel=w, cmd=0.0, cruise_enabled=True, lfa_state=0, pressed=abs(x['tq']) >= 350.0,
             blinker=bl and side & 1, blinker_right=bl and side & 2)
      m = s.lkas_alt(); cc = s.cc
      if 'wheel' not in x:
        w += 0.2 * (m['ADAS_StrAnglReqVal'] - w)
      strict = abs(x['tq']) >= 350.0 or bool(cc.driver_pressed) or (abs(x['tq']) >= 120.0 and not bool(getattr(cc, 'fr_falling', False)))
      sa = getattr(cc, 'lc_sa', (1.0, False))
      out.append(dict(tx=m['ADAS_StrAnglReqVal'], g=m['ADAS_ACIAnglTqRedcGainVal'], on=bool(cc.lc_on), strict=strict,
                      bl=bl, sa_on=bool(sa[1]), sa_cap=float(sa[0]), wheel=w))
    return out
  finally:
    for k, v in keep.items():
      if v is not None:
        setattr(P, k, v)


def digest(on=False):
  h = hashlib.sha256()
  for sc in SCEN:
    for r in run(sc, on):
      h.update(f"{r['tx']:.6f} {r['g']:.6f} {int(r['on'])}|".encode())
  return h.hexdigest()


def arms(rows):
  return sum(1 for a, b in zip(rows, rows[1:]) if b['sa_on'] and not a['sa_on'])


def test_kill_switch_is_head(monkeypatch):
  monkeypatch.setattr(P, "VM_REJECT_ANCHOR", False)  # Phase 140 (later)
  monkeypatch.setattr(P, "HOLD_CLIMB_FREEZE", False)  # Phase 148 (later): no gain rise while a hand holds against op
  assert digest(on=False) == HEAD_DIGEST


@pytest.mark.parametrize("scen", SCEN, ids=lambda f: f.__name__)
def test_never_above_head_and_wire_unchanged(scen):
  on, off = run(scen, True), run(scen, False)
  for a, b in zip(on, off):
    assert a['g'] <= b['g'] + 1e-9
    if a['strict']:
      assert a['g'] * abs(a['tx'] - a['wheel']) <= b['g'] * abs(b['tx'] - b['wheel']) + 1e-6
  # the wire angle of the (open-loop) wheel trace may differ only through the gain the wheel follows; with a given wheel
  # (no feedback) it is identical
  if 'wheel' in scen(0):
    assert all(abs(a['tx'] - b['tx']) < 1e-9 for a, b in zip(on, off))


def test_c7_soft_push_holds_the_gain():
  on, off = run(c7_soft, True), run(c7_soft, False)
  assert not any(r['on'] for r in off)                  # no press: Phase 112 never arms (the c7 defect)
  assert arms(on) == 1
  i_arm = next(i for i, r in enumerate(on) if r['sa_on'])
  assert 207 <= i_arm <= 210                            # 8 frames of >= 150 toward the right blinker
  held = [r['g'] for r in on[i_arm + 25:380]]
  assert max(held) == 0.0                               # held at 0 while the blinker is on
  assert np.mean([r["g"] for r in off[230:380]]) > 0.1  # HEAD kept a gain against the crossing
  # blinker off at 3.8 s (the hand let go at 3.6 s): the soft cap is back out of the way within the Phase 122 return,
  # after that the gain is HEAD's
  assert all(a['g'] == b['g'] for a, b in zip(on[380 + 80:], off[380 + 80:]))


def test_c7_fast_push_back_does_not_rearm_or_end():
  on = run(c7_fast, True)
  assert arms(on) == 1
  i_arm = next(i for i, r in enumerate(on) if r['sa_on'])
  assert all(r['sa_on'] for r in on[i_arm:560])          # the short push back is not a let-go
  assert max(r['g'] for r in on[i_arm + 25:560]) == 0.0
  assert not on[620]['sa_on']                            # ends at blinker off (6.0 s) at the latest


def test_resting_hand_below_threshold_never_arms():
  on, off = run(rest_hand, True), run(rest_hand, False)
  assert arms(on) == 0
  assert [r['g'] for r in on] == [r['g'] for r in off]


def test_hovering_hand_arms_once_no_chatter():
  on, off = run(hover_hand, True), run(hover_hand, False)
  assert arms(on) == 1

  def reversals(rows):
    d = np.sign(np.diff([r['g'] for r in rows[100:900]]))
    d = d[d != 0]
    return int(np.count_nonzero(np.diff(d)))
  # one hold for the whole episode: the gain cycles no more than HEAD's under the same hand (it is flat at 0 while held)
  assert reversals(on) <= reversals(off)
  i_arm = next(i for i, r in enumerate(on) if r['sa_on'])
  assert max(r['g'] for r in on[i_arm + 25:700]) == 0.0


def test_once_per_blinker_episode():
  on = run(rearm, True)
  starts = [i for i, (a, b) in enumerate(zip(on, on[1:])) if b['sa_on'] and not a['sa_on']]
  assert len(starts) == 2
  assert 120 <= starts[0] < 140 and 650 <= starts[1] < 670   # not again at 3.2 s in the same episode


def lamp_gap(i):
  """c7 00:14:24.92 shape: a soft push 1.2-2.2 s, a 0.27 s blinker-lamp gap at 4.0 s (Phase 122 debounces it), a soft
  push again 6.5-7.5 s: the same episode, no second arm."""
  tq = 200.0 if (120 <= i < 220 or 650 <= i < 750) else 0.0
  return dict(v=80.0, tq=tq, bl=(100 <= i < 400) or (427 <= i < 900), side=1)


def test_lamp_gap_is_no_new_episode():
  on = run(lamp_gap, True)
  starts = [i for i, (a, b) in enumerate(zip(on, on[1:])) if b['sa_on'] and not a['sa_on']]
  assert len(starts) == 1 and 120 <= starts[0] < 140
  keep = P.LC_HOLD_GAP_DEBOUNCE_FRAMES
  try:
    P.LC_HOLD_GAP_DEBOUNCE_FRAMES = 20                     # a gap longer than the debounce is a new episode
    on = run(lamp_gap, True)
    starts = [i for i, (a, b) in enumerate(zip(on, on[1:])) if b['sa_on'] and not a['sa_on']]
    assert len(starts) == 2 and 650 <= starts[1] < 670
  finally:
    P.LC_HOLD_GAP_DEBOUNCE_FRAMES = keep


def test_no_arm_on_slow_turn_or_in_a_bend_or_away_from_the_blinker():
  for sc in (slow_turn, bend_push, wrong_side):
    assert arms(run(sc, True)) == 0, sc.__name__


def test_speed_floor_and_wheel_limit_are_the_switches():
  keep = (P.LC_HOLD_SOFT_ARM_MIN_KPH, P.LC_HOLD_SOFT_ARM_MAX_DEG)
  try:
    P.LC_HOLD_SOFT_ARM_MAX_DEG = 25.0
    assert arms(run(bend_push, True)) == 1
    P.LC_HOLD_SOFT_ARM_MAX_DEG, P.LC_HOLD_SOFT_ARM_MIN_KPH = keep[1], 60.0
    assert arms(run(c7_soft, True)) == 0                 # 57 km/h below a 60 km/h floor
  finally:
    P.LC_HOLD_SOFT_ARM_MIN_KPH, P.LC_HOLD_SOFT_ARM_MAX_DEG = keep


def test_kill_switch_off_no_soft_machine():
  rows = run(c7_soft, False)
  assert not any(r['sa_on'] for r in rows) and all(r['sa_cap'] == 1.0 for r in rows)


def test_lateral_off_resets():
  keep = P.EARLY_YIELD
  P.EARLY_YIELD = False
  try:
    s = Sim()
    for i in range(260):
      s.step(v=57.0 * KPH, tq=-280.0 if i >= 120 else 0.0, wheel=0.0, cruise_enabled=True, lfa_state=0, pressed=False,
             blinker_right=i >= 100)
    assert s.cc.lc_sa[1]
    s.step(v=57.0 * KPH, tq=-280.0, wheel=0.0, lat_active=False, cruise_enabled=True, lfa_state=0, pressed=False,
           blinker_right=True)
    assert not s.cc.lc_sa[1] and s.cc.lc_sa[0] == 1.0 and not s.cc.lc_sa_done
  finally:
    P.EARLY_YIELD = keep
