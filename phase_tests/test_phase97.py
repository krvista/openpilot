"""Phase 97 (report 134.3 / 135): while the EPS pressed flag is up the ACI gain descends at least ACIGAIN_PRESS_RATE_DN
per frame toward the unchanged yield target, at every speed. After the release the gain climbs back under the unchanged
rise cap, never above the gain the car would have had without this phase (aci_gain_ref), and the Phase 85 wheel-outrun
driver evidence reads aci_gain_ref, so a road impact after a short press is judged exactly as before.
OFF by default (0.0 = bit-identical); the candidate value is 0.10."""
import os

import numpy as np
import pytest

from phase_tests.harness import Sim
from opendbc.car.hyundai.values import CarControllerParams as P

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
CAND = 0.10


def run(rate, seq, v_kph=50.0, settle=300, full=False):
  """seq = [(raw_tq, eps_flag, wheel, cmd[, extra step kwargs]), ...] after a hands-off settle. Returns the
  transmitted gain per frame (0 when not active), or with full=True also (LKAS_ANGLE_ACTIVE, transmitted angle,
  aci_gain_last, aci_gain_ref) per frame."""
  old = P.ACIGAIN_PRESS_RATE_DN
  P.ACIGAIN_PRESS_RATE_DN = rate
  try:
    sim = Sim()
    v = v_kph / 3.6
    for _ in range(settle):
      sim.step(v=v, tq=0.0, wheel=0.0, cmd=0.0)
    g, rows = [], []
    for tq, flag, wheel, cmd, *extra in seq:
      sim.step(v=v, tq=tq, wheel=wheel, cmd=cmd, pressed=flag, **(extra[0] if extra else {}))
      g.append(sim.tx_gain() if sim.effective_lat_active() else 0.0)
      m = sim.lkas_alt()
      rows.append((int(m["LKAS_ANGLE_ACTIVE"]), float(m["ADAS_StrAnglReqVal"]), sim.cc.aci_gain_last, sim.cc.aci_gain_ref))
    return (np.array(g), np.array(rows)) if full else np.array(g)
  finally:
    P.ACIGAIN_PRESS_RATE_DN = old


def push(frames=80, tq=330.0):
  return [(tq, True, 0.15 * (i + 1), 0.0) for i in range(frames)]


def presses(n, seed, wheel_amp=4.0):
  rng = np.random.default_rng(seed)
  flag = (np.arange(n) % 250) < rng.integers(5, 60, n)
  tq = np.where(flag, rng.uniform(360, 700, n), rng.uniform(-150, 150, n))
  return [(float(t), bool(f), float(w), float(c)) for t, f, w, c in
          zip(tq, flag, np.cumsum(rng.normal(0, 0.05, n)), wheel_amp * np.sin(np.arange(n) / 60.0), strict=True)]


def t_below(g, level=0.20):
  i = np.where(g <= level)[0]
  return i[0] / 100 if len(i) else None


def test_shipped_value():
  assert P.ACIGAIN_PRESS_RATE_DN == 0.10


@pytest.mark.usefixtures("before_phase319")   # (Phase 319, later: reads the message gain as the chain's last gain)
def test_press_reaches_the_target_faster():
  for v in (50.0, 110.0):                                    # no speed gate
    new, old = run(CAND, push(), v), run(0.0, push(), v)
    assert new[0] < old[0]
    assert t_below(new) <= 0.08 and t_below(old) >= t_below(new) + 0.1
    assert np.allclose(new[-20:], old[-20:])                # same target once both arrive


def test_no_flag_is_identical_to_off():
  """A resting hand (no EPS flag) at any torque, and hands-off, are bit-identical to the off value."""
  rng = np.random.default_rng(7)
  seq = [(float(t), False, float(w), float(c)) for t, w, c in
         zip(rng.uniform(-340, 340, 1500), np.cumsum(rng.normal(0, 0.05, 1500)), 3 * np.sin(np.arange(1500) / 80.0), strict=True)]
  for v in (20.0, 50.0, 100.0):
    assert np.array_equal(run(CAND, seq, v), run(0.0, seq, v))


@pytest.mark.usefixtures("before_phase217")   # (Phase 217, later: the press floor held off - the rule this test pins: under a press no more gain, force or bus motion than the build before)
def test_never_more_authority_and_reference_is_the_off_gain():
  """Random presses on a moving wheel: the gain is never above the off value, pressed or not; aci_gain_ref is the off
  car's gain frame by frame; the transmitted angle and active bit are unchanged."""
  seq = presses(3000, 3)
  for v in (30.0, 60.0, 100.0):
    new, rn = run(CAND, seq, v, full=True)
    old, ro = run(0.0, seq, v, full=True)
    assert np.all(new <= old + 1e-9)
    assert np.any(new < old - 0.05)
    assert np.array_equal(rn[:, 3], ro[:, 2])
    assert np.array_equal(rn[:, :2], ro[:, :2])


def test_off_reference_follows_the_gain():
  _, r = run(0.0, presses(1500, 11), 50.0, full=True)
  assert np.array_equal(r[:, 2], r[:, 3])


def test_release_climbs_under_the_rate_cap_to_the_off_level():
  """A 5-frame debounced press on a resting hand: a deeper dip while pressed, then no rise above the cap (0.04 per
  frame), never above the off gain, back on the off value within 1 s."""
  seq = [(360.0 if i < 5 else 120.0, i < 5, 0.0, 0.0) for i in range(300)]
  for v in (30.0, 50.0, 90.0):
    new, old = run(CAND, seq, v), run(0.0, seq, v)
    assert new[4] < old[4]
    assert np.max(np.diff(new[4:])) <= 0.04 + 1e-9
    assert np.all(new <= old + 1e-9)
    assert np.allclose(new[100:], old[100:])


def test_road_impact_after_a_short_press_keeps_the_phase85_decision():
  """Short press, release, then a road impact (4 MDPS samples of 2.5 deg) 0.02-1.2 s later with an alternating light
  torque: wheel-outrun passive frames and the transmitted angle are those of the off value (Phase 85: the lower gain
  left over by this phase is not driver evidence). plen 8 with delay 14/20 at 50/65 km/h are the cases that still
  diverge when the evidence reads aci_gain_last (with the release catch-up in place)."""
  for v in (30.0, 50.0, 65.0, 100.0):
    for plen in (5, 8, 15):
      for delay in (2, 14, 20, 50, 80, 116):
        w, seq = 0.0, []
        for i in range(plen + delay + 150):
          if plen + delay <= i < plen + delay + 4:
            w += 2.5
          seq.append((380.0 if i < plen else (40.0 if i % 2 else -40.0), i < plen, w, 0.0))
        (gn, rn), (go, ro) = run(CAND, seq, v, full=True), run(0.0, seq, v, full=True)
        assert np.array_equal(rn[:, :2], ro[:, :2]), (v, plen, delay)
        assert np.all(gn <= go + 1e-9)
        assert np.array_equal(rn[:, 3], ro[:, 2]), (v, plen, delay)


def test_unrelayed_hold_resets_the_reference():
  """Phase 75e (factory LFA active / lateral not granted / a run of rejected frames) holds the internal ramp at 0:
  the reference is held with it, so after the hold the gain re-ramps exactly like the off value and never above it."""
  for hold in ({"lfa_state": 2}, {"lat_granted": False}, {"tx_rejected": True}):
    seq = ([(450.0, True, 0.2 * i, 0.0) for i in range(12)]                   # a press, gain pulled down
           + [(20.0, False, 2.4, 0.0, hold) for _ in range(150)]              # the hold
           + [(20.0, False, 2.4, 0.0) for _ in range(250)])                   # relayed again
    for v in (50.0, 100.0):
      (gn, rn), (go, ro) = run(CAND, seq, v, full=True), run(0.0, seq, v, full=True)
      assert np.all(gn <= go + 1e-9), hold
      assert np.array_equal(rn[:, 3], ro[:, 2]), hold
      assert np.array_equal(rn[:, :2], ro[:, :2]), hold


def test_switch_is_read_in_one_place():
  src = open(os.path.join(ROOT, "opendbc_repo/opendbc/car/hyundai/carcontroller.py")).read()
  assert src.count("CarControllerParams.ACIGAIN_PRESS_RATE_DN") == 2
  assert "self.aci_gain_ref < CarControllerParams.WHEEL_OUTRUN_DRIVER_GAIN" in src
  assert "self.aci_gain_last < CarControllerParams.WHEEL_OUTRUN_DRIVER_GAIN" not in src


def test_the_phase89_trace():
  """The Phase 89 golden trace is unchanged with the shipped (off) value; with the candidate only the gain changes."""
  from phase_tests.test_phase89 import cc_trace
  keep = P.ACIGAIN_PRESS_RATE_DN
  try:
    P.ACIGAIN_PRESS_RATE_DN = CAND
    _, on, _ = cc_trace(Sim())
  finally:
    P.ACIGAIN_PRESS_RATE_DN = keep
  _, off, _ = cc_trace(Sim())
  assert [s[:2] for s in on] == [s[:2] for s in off]
  assert all(a[2] <= b[2] + 1e-9 for a, b in zip(on, off, strict=True))
