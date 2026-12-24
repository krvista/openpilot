"""Phase 120 (report t169; t168 c6 22:27:46.39): the Phase 107 hand-frame guarantee moved from the GAIN to the WIRE.

In a hand frame (EPS flag, driver_pressed, raw |torque| >= ANT_FIRM_RAW_NM) the anticipation add
(CarControlSP.cornerAheadAddDeg) is taken off the wire (the Phase 106 path: toward the wheel only, never past it, within
the panda governor from the angle sent last) and the gain stays at the shadow (no-add) gain, instead of the Phase 107 cap
shadow x (gap - A) / gap that collapsed the gain in one frame. After the hand the add returns over
ANT_WIRE_RELEASE_FRAMES. In a real press (EPS flag, driver_pressed) the sent gain is also not above the Phase 107 gain chain
(the kill-switch gain), so gain and gain x |wire - wheel| stay <= the kill-switch run there; the shadow gain applies only
in raw-only frames (raw >= ANT_FIRM_RAW_NM without the flag), the exception to the strict-frame rule that needs the
owner's approval (values.py). Kill: ANT_WIRE_SHADOW = False
(= Phase 107 gain cap)."""
import math

import numpy as np
import pytest

from phase_tests.harness import Sim
from opendbc.car.hyundai.values import CarControllerParams as P
import opendbc.car.hyundai.carcontroller as ccmod

V = 15.0          # m/s (54 km/h)


@pytest.fixture(autouse=True)
def keep():
  saved = (P.ANT_WIRE_SHADOW, P.ANT_WIRE_RELEASE_FRAMES, P.TX_GOVERNOR, P.CORNER_PRETURN_OFF_WIRE)
  # Phase 182 (later) takes the add off the bus angle of the frames that are not hand frames, after the whole chain
  # (test_phase182); these tests pin the chain's own Phase 120 wire, so they run with it off
  P.CORNER_PRETURN_OFF_WIRE = False
  yield
  P.ANT_WIRE_SHADOW, P.ANT_WIRE_RELEASE_FRAMES, P.TX_GOVERNOR, P.CORNER_PRETURN_OFF_WIRE = saved


def run(add, on=True, tq=lambda i: 10.0, n=420, wheel=None, cmd=4.0, add_on=(100, 10 ** 6), v=V):
  """a curve request cmd (+ add from add_on[0], fading over 0.3 s after add_on[1]); the wheel follows the wire hands-off
  (first order) or replays `wheel`. Rows: (wire, gain, wheel, hand frame, normal wire, governor delta, shadow gain, add,
  real press (EPS flag or driver_pressed))"""
  P.ANT_WIRE_SHADOW = on
  s = Sim(); w = 0.0; rows = []
  for i in range(n):
    a0, a1 = add_on
    a = add * (0.0 if i < a0 else 1.0 if i < a1 else max(0.0, 1.0 - (i - a1) / 30.0))
    s.cc._cc_sp.cornerAheadAddDeg = a
    t = tq(i)
    if wheel is not None:
      w = wheel[i]
    s.step(v=v, cmd=cmd + a, wheel=w, tq=t)
    m = s.lkas_alt(); tx = m['ADAS_StrAnglReqVal']; g = m['ADAS_ACIAnglTqRedcGainVal']
    d = min(ccmod.get_max_angle_delta_vm(max(v, 1.0), s.cc.BASELINE_VM, s.cc.params), s.cc.params.ANGLE_LIMITS.MAX_ANGLE_RATE)
    prs = bool(s.cc.driver_pressed) or abs(t) > 350.0 and s._press_frames >= 5
    rows.append((tx, g, w, abs(t) >= P.ANT_FIRM_RAW_NM or s.cc.driver_pressed, s.cc.tx_angle_last, d, s.cc.ant_sh_last, a, prs))
    if wheel is None:
      w += 0.08 * (tx - w)
  return np.array(rows, dtype=float)


def spikes(i):
  """op's own hold torque in a curve: single raw frames over 120 Nm (c6 22:27:46: -114, -146, -127, then +56)"""
  return {200: 114.0, 201: 146.0, 202: 127.0, 203: -56.0, 300: 150.0, 301: 140.0}.get(i, 40.0)


def test_shipped_values():
  assert P.ANT_WIRE_SHADOW is True and P.ANT_GAIN_SHADOW is True
  assert P.ANT_WIRE_RELEASE_FRAMES == 50 and P.ANT_WIRE_TOL_DEG == 0.1
  assert P.ANT_FIRM_RAW_NM == 120.0


@pytest.mark.parametrize("add", [0.8, -0.8])
def test_no_one_frame_gain_collapse_on_a_hold_torque_spike(add):
  off = run(add, on=False, tq=spikes); on = run(add, on=True, tq=spikes, wheel=off[:, 2])
  hand = off[:, 3] > 0
  assert hand[201] and hand[300]
  # Phase 107 (kill): the gain collapses in one frame on the spike
  assert (off[:-1, 1] - off[1:, 1]).max() >= 0.2
  # Phase 120: no drop at all on the spike (the shadow gain is the gain: no add error boost here)
  assert (on[150:, 1].max() - on[150:, 1].min()) <= 0.02
  # ... the add comes off the wire instead: toward the wheel, by about the add
  for i in (201, 300):
    assert abs((on[i, 4] - on[i, 0]) - add) <= 0.1 + 1e-9 or abs(on[i, 0] - on[i, 2]) <= 0.1 + 1e-9


@pytest.mark.parametrize("add", [0.8, -0.8, 0.3])
def test_wire_toward_the_wheel_only_and_never_past_it(add):
  def hold():
    return run(add, tq=lambda i: 200.0 if 200 <= i < 260 else 10.0, wheel=np.full(420, 3.5))   # a hand holding 3.5 deg
  r = hold()
  hand = r[:, 3] > 0
  wire, wheel, norm = r[:, 0], r[:, 2], r[:, 4]
  assert np.all((wire - wheel) * (norm - wheel) >= -1e-9)                                 # never past the wheel
  assert np.all(np.abs(wire - wheel)[hand] <= np.abs(norm - wheel)[hand] + 1e-9)          # hand frames: never further away
  # the other frames (raw 10 Nm here): the message may carry the Phase 162 trend step (values.py CMD_CATCHUP: one 0.1-deg
  # grid step on the bus angle, hands off) - at most that one step further, and nothing further with its kill
  assert np.all(np.abs(wire - wheel) <= np.abs(norm - wheel) + 0.1 + 1e-9)
  assert np.any(hand & (np.abs(wire - norm) > 0.05))
  prev = P.CMD_CATCHUP
  P.CMD_CATCHUP = False
  try:
    k = hold()
  finally:
    P.CMD_CATCHUP = prev
  assert np.all(np.abs(k[:, 0] - k[:, 2]) <= np.abs(k[:, 4] - k[:, 2]) + 1e-9)            # the build before: never further away


@pytest.mark.parametrize("add", [0.8, -0.8, 0.3])
@pytest.mark.parametrize("tq", [spikes, lambda i: 200.0 if 200 <= i < 260 else 10.0, lambda i: 450.0 if 200 <= i < 260 else 10.0])
@pytest.mark.parametrize("wheel", ["follow", "held"])
def test_hand_frames_not_above_the_shadow_without_the_add(add, tq, wheel):
  """in a hand frame: gain <= the shadow (no-add) gain, and gain x |wire - wheel| <= shadow x (|no-add wire - wheel| +
  ANT_WIRE_TOL_DEG) (the no-add wire: the normal wire less the add, on the 0.1 deg CAN grid as the wire is)"""
  w = None if wheel == "follow" else np.concatenate((np.linspace(0.0, 3.5, 150), np.full(270, 3.5)))
  c = run(add, tq=tq, wheel=w)
  hand = c[:, 3] > 0
  assert hand.any()
  assert np.all(c[hand, 1] <= c[hand, 6] + 1e-9)
  noadd = np.round((c[:, 4] - c[:, 7]) * 10.0) / 10.0
  fc = c[hand, 1] * np.abs(c[hand, 0] - c[hand, 2]); fs = c[hand, 6] * (np.abs(noadd[hand] - c[hand, 2]) + P.ANT_WIRE_TOL_DEG)
  assert np.all(fc <= fs + 1e-6)
  # ... and never above the Phase 107 frame before the hand came on (no step up in authority at a hand)
  on = np.flatnonzero(hand[1:] & ~hand[:-1]) + 1
  assert np.all(c[on, 1] <= c[on - 1, 1] + 1e-9)


def test_wire_steps_within_the_governor_and_release_is_gradual():
  P.ANT_WIRE_RELEASE_FRAMES = 50
  r = run(1.0, tq=lambda i: 200.0 if 200 <= i < 210 else 10.0, cmd=0.0, wheel=np.zeros(420))   # the hand holds 0 deg
  steps = np.abs(np.diff(r[:, 0]))
  assert np.all(steps <= r[1:, 5] + 0.1 + 1e-9)
  # back to the normal wire over ~50 frames after the hand, not in one frame
  off_wire = r[:, 4] - r[:, 0]
  assert abs(off_wire[209]) >= 0.5
  rel = off_wire[210:275]
  assert np.all(np.abs(np.diff(rel)) <= 1.0 / 50 + 0.1 + 1e-9)
  assert abs(off_wire[235]) > 0.1 and abs(off_wire[275]) <= 0.1 + 1e-9


def test_governor_limited_shift_lowers_the_message_gain_to_the_no_add_force():
  """a large add at a speed where the panda lets the wire move less than the add in one frame"""
  v = 33.0
  r = run(1.0, tq=lambda i: 200.0 if 200 <= i < 230 else 10.0, cmd=0.0, v=v, wheel=np.zeros(420))
  d = r[200, 5]
  assert d < 0.9
  i = 200
  noadd = r[i, 4] - 1.0
  assert abs(r[i, 0] - r[i, 4]) < 1.0 - 0.05                                              # the wire could not get there
  assert r[i, 1] < r[i, 6] - 0.2                                                          # so the message gain is lowered
  assert r[i, 1] * abs(r[i, 0] - r[i, 2]) <= r[i, 6] * abs(round(noadd * 10) / 10 - r[i, 2]) + 0.1 * r[i, 6] + 1e-6
  P.ANT_WIRE_SHADOW = False
  off = run(1.0, on=False, tq=lambda i: 200.0 if 200 <= i < 230 else 10.0, cmd=0.0, v=v, wheel=np.zeros(420))
  assert np.all(r[200:260, 1] >= off[200:260, 1] - 1e-9)                                  # never below the Phase 107 cap
  assert np.all(np.diff(r[i:i + 30, 1]) <= 0.04 + 1e-9)                                  # back up at the 37a rise cap


def test_hands_off_identical_to_kill_switch():
  a = run(0.8, on=True); b = run(0.8, on=False, wheel=a[:, 2])
  assert not (a[:, 3] > 0).any()
  assert np.array_equal(a[:, :2], b[:, :2])


def test_zero_add_identical_to_kill_switch():
  for tq in (spikes, lambda i: 450.0 if 200 <= i < 260 else 10.0):
    a = run(0.0, on=True, tq=tq); b = run(0.0, on=False, tq=tq, wheel=a[:, 2])
    assert np.array_equal(a[:, :2], b[:, :2])


def test_without_governor_the_phase107_gain_cap_applies():
  P.TX_GOVERNOR = False
  a = run(0.8, on=True, tq=spikes); b = run(0.8, on=False, tq=spikes, wheel=a[:, 2])
  assert np.array_equal(a[:, :2], b[:, :2])


def presses(i):
  """op's hold torque spikes (raw-only), then a real press (EPS flag + driver_pressed), a resting hand, another press"""
  if 150 <= i < 200 or 300 <= i < 330:
    return 450.0
  if 200 <= i < 260:
    return 160.0
  return {120: 146.0, 121: 130.0, 270: 150.0}.get(i, 40.0)


@pytest.fixture
def _before_phase203():
  """the tests marked with it compare two builds frame by frame under a hand. Phase 203 (the last step on the message: within
  2 s of a press and with a hand on the wheel the message gain goes to 0 while the chain's angle and the angle sent stand a
  degree or more beyond the wheel, away from the request or with the request anchored on the wheel) reads the angle sent,
  which is not the same angle in the two builds: the one can be at 0 on a frame where the other keeps its own gain. Each is
  at most its own message without Phase 203, which is what these tests compare: held off on them, its own tests are in
  test_phase203.py"""
  saved = P.PULL_AWAY_CUT
  P.PULL_AWAY_CUT = False
  yield
  P.PULL_AWAY_CUT = saved


@pytest.mark.usefixtures("before_phase217")   # (Phase 217, later: the press floor held off - a digest / exact compare with an earlier build)
@pytest.mark.usefixtures("_before_phase203")
@pytest.mark.parametrize("add", [0.8, -0.8, 0.3])
@pytest.mark.parametrize("wheel", ["follow", "held", "swing"])
def test_real_press_frames_not_above_the_kill_switch(add, wheel):
  """review t169: in EPS-flag / driver_pressed frames gain_on <= gain_off and gain_on x |wire_on - wheel| <=
  gain_off x |wire_off - wheel| (the same wheel in both runs)"""
  if wheel == "follow":
    off = run(add, on=False, tq=presses)
  else:
    w = (np.concatenate((np.linspace(0.0, 3.5, 150), np.full(270, 3.5))) if wheel == "held"
         else 3.0 + 2.5 * np.sin(np.arange(420) / 9.0))
    off = run(add, on=False, tq=presses, wheel=w)
  on = run(add, on=True, tq=presses, wheel=off[:, 2])
  prs = (on[:, 8] > 0) | (off[:, 8] > 0)
  assert prs.sum() >= 60
  assert np.all(on[prs, 1] <= off[prs, 1] + 1e-9)
  fon = on[:, 1] * np.abs(on[:, 0] - on[:, 2]); foff = off[:, 1] * np.abs(off[:, 0] - off[:, 2])
  assert np.all(fon[prs] <= foff[prs] + 1e-6)
  # the raw-only frames keep the shadow gain (the drops this phase removes): above the kill switch somewhere
  raw = (on[:, 3] > 0) & ~prs
  assert np.any(on[raw, 1] > off[raw, 1] + 0.1)


def test_phase107_floor_only_with_the_wire_in_band():
  """review t169: the message-gain floor at the Phase 107 cap applies only with the wire between the normal wire and the
  wheel; a governor fallback that leaves the wire further out keeps the gain lowered to the no-add force"""
  P.ANT_WIRE_SHADOW = True
  seen = 0
  for seed in (9, 38):
    rng = np.random.default_rng(seed); s = Sim(); w = 0.0; a = 0.0
    for i in range(500):
      if i % 7 == 0:
        a = rng.choice([-1.0, 0.0, 1.0]) * rng.uniform(0.3, 1.2)
      if i > 50 and rng.random() < 0.15:
        w += rng.uniform(-3, 3)
      s.cc._cc_sp.cornerAheadAddDeg = a
      s.step(v=28.0, cmd=2.0 + a, wheel=w, tq=200.0 if i > 40 else 10.0)
      m = s.lkas_alt(); wt = m['ADAS_StrAnglReqVal']; g = m['ADAS_ACIAnglTqRedcGainVal']; tx = s.cc.tx_angle_last
      if s.cc.ant_hand and abs(wt - w) > abs(tx - w) + 1e-6 and (wt - w) * (tx - w) > 0:
        ga = abs(round((tx - a) * 10) / 10 - w) + P.ANT_WIRE_TOL_DEG; gs = abs(wt - w)
        if gs > ga:
          seen += 1
          assert g <= math.floor(s.cc.aci_gain_sent * ga / gs / 0.004 + 1e-6) * 0.004 + 1e-9
  assert seen >= 20
