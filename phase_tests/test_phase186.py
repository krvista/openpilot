"""Phase 186 (report 217): the withheld share of Phase 183 is published only in curves and only toward their outside.

controlsd weights CarControlSP.laneAvoidWithheldDeg with g (0..1): the ramp of |K| over LANE_AVOID_WITHHELD_K, K = the
larger in size of the plan's curvature over the next LANE_AVOID_WITHHELD_AHEAD_S and the curvature driven now, followed
with LANE_AVOID_WITHHELD_TAU_S; 0 at once where the share points to the inside of a curve (|K| above the ramp's foot),
with a blinker, in a lane change, without a readable plan. The car controller is not touched. Pinned here: the weight itself; the horizon and the
fault cases of the plan's curvature; through state_control a dodge on a straight and toward the outside publishes
nothing, a corner cut to the inside keeps the share; the resets; seeded controlsd streams in which the share is never
larger than, nor of the other sign to, the one with the switch off while the request and every other state are identical;
and on the car controller the S-curve step, the panda window and the hand arriving in the middle of a share (against the
build without the add; what differs against the build with the whole share is in report 217-6)."""
import math
import types

import numpy as np
import pytest

import openpilot.selfdrive.controls.controlsd as cd
from opendbc.car.hyundai.values import CarControllerParams as P
from phase_tests.harness import Sim
from phase_tests.test_phase183 import _load

T = cd._PLAN_T_IDXS
A_UP = cd.DT_CTRL / (0.1 + cd.DT_CTRL)
A_DN = cd.DT_CTRL / (0.3 + cd.DT_CTRL)


@pytest.fixture
def _before_phase201():
  """the amounts pinned by the tests that ask for this fixture are those of the build before Phase 201 (the limit on how
  far the avoidance add leads the wheel, which keeps part of it off the bus while the wheel stands, as it does in these
  rigs; a gain cut such a test waits for no longer comes): held off for those tests only, every other test of the file
  runs as shipped; its own tests are in test_phase201.py"""
  saved = P.POST_STEP_BEYOND_LIMIT
  P.POST_STEP_BEYOND_LIMIT = False
  yield
  P.POST_STEP_BEYOND_LIMIT = saved


@pytest.fixture
def _before_phase201_hard(request):
  """_before_phase201 for the cases with a hard hand (130 Nm and more: the gain cut they wait for);
  the other cases of the test run as shipped"""
  if request.node.callspec.params["nm"] >= 130.0:
    request.getfixturevalue("_before_phase201")


@pytest.fixture
def curve(before_phase323):
  saved = cd.LANE_AVOID_WITHHELD_CURVE, cd.LANE_INNER_SHARE
  cd.LANE_AVOID_WITHHELD_CURVE = True
  cd.LANE_INNER_SHARE = False   # (Phase 189 adds a share of its own to the withheld one: test_phase189.py)
  yield
  cd.LANE_AVOID_WITHHELD_CURVE, cd.LANE_INNER_SHARE = saved


def test_shipped_values():
  assert cd.LANE_AVOID_WITHHELD is True and cd.LANE_AVOID_WITHHELD_CURVE is True
  assert cd.LANE_AVOID_WITHHELD_AHEAD_S == 3.0
  assert cd.LANE_AVOID_WITHHELD_K == [5e-4, 1e-3] and cd.LANE_AVOID_WITHHELD_TAU_S == [0.1, 0.3]
  assert cd.LANE_AVOID_WITHHELD_WAIT_S == 0.5 and cd.LANE_AVOID_WITHHELD_WAIT_G == 0.1
  assert cd.LANE_AVOID_RELEASE is True and P.LANE_AVOID_RELEASE_OFF_WIRE is True   # what it weights is still there


# ---- the weight --------------------------------------------------------------------------------------------------------

def _gate(rows, s=None):
  """rows of (plan curvature ahead or None, measured curvature, share deg, usable); returns (published, state)"""
  s = s if s is not None else types.SimpleNamespace()
  out = []
  for kp, kn, wd, ok in rows:
    s.curvature = kn
    out.append(cd.Controls._lane_withheld_curve(s, types.SimpleNamespace(k_ahead=kp), wd, ok))
  return np.array(out), s


def test_nothing_on_a_straight_nor_toward_the_inside():
  # curvature + = right, share (wheel deg) + = left
  for kp, kn in ((0.0, 0.0), (4.9e-4, -3e-4), (-5e-4, 5e-4)):
    for wd in (1.5, -1.5):
      assert not _gate([(kp, kn, wd, True)] * 100)[0].any()              # below the ramp: nothing for any side
  for k in (2e-3, -2e-3, 7e-4, -7e-4):                                      # (7e-4: from the ramp's foot, not from its top)
    inside = -1.5 if k > 0 else 1.5
    assert not _gate([(k, k, inside, True)] * 100)[0].any()
    assert not _gate([(k, 0.0, inside, True)] * 100)[0].any()
    assert not _gate([(0.0, k, inside, True)] * 100)[0].any()


def test_outside_of_a_curve_the_share_comes_on_and_off_with_its_time_constants():
  for sg in (1.0, -1.0):
    k = sg * 3e-3
    p, s = _gate([(k, 0.0, sg * 2.0, True)] * 100)
    assert p == pytest.approx(sg * 2.0 * (1.0 - (1.0 - A_UP) ** np.arange(1, 101)))        # 0.1 s up
    # the curve ends: 0.3 s down without a step, whatever side the noise around 0 is on
    q, _ = _gate([(sg * 1e-4, sg * 2e-4 * (-1) ** (i // 7), sg * 2.0, True) for i in range(30)]
                 + [(0.0, 0.0, sg * 2.0, True)] * 30, s)
    assert q == pytest.approx(p[-1] * (1.0 - A_DN) ** np.arange(1, 61))
  # the measured curvature alone holds it (the plan already straight at the exit), and the ramp in between
  for kn, w in ((7.5e-4, 0.5), (6e-4, 0.2), (1e-3, 1.0), (5e-4, 0.0)):
    p, _ = _gate([(1e-4, kn, 1.0, True)] * 400)
    assert p[-1] == pytest.approx(w, abs=1e-6)


def test_the_larger_curvature_decides_the_side():
  s0 = _gate([(2e-3, 2e-3, 1.0, True)] * 200)[1]
  g0 = s0._lc_wh_g
  assert g0 > 0.99
  # an S-curve: the plan's next curve to the other side is larger than the one driven now - off at once, from 0 again
  # LANE_AVOID_WITHHELD_WAIT_S after the last such frame
  p, s = _gate([(-3e-3, 2e-3, 1.0, True)] + [(-1e-3, 2e-3, 1.0, True)] * 60, s0)
  n = int(np.argmax(p > 0.0))
  assert not p[:n].any() and abs(n - 1 - 50) <= 1 and p[n:] == pytest.approx(1.0 - (1.0 - A_UP) ** np.arange(1, len(p) - n + 1))
  # sides that flip every frame around equal sizes never add up to more than one frame of the rise
  rows = [((-1.001e-3 if i % 2 else -0.999e-3), 1e-3, 3.0, True) for i in range(200)]
  assert np.abs(_gate(rows)[0]).max() <= 3.0 * A_UP + 1e-12


def test_two_bends_of_the_same_size_do_not_switch_it_on_and_off():
  # the plan's next bend as large as the one driven now, noise on both (the plan's new every 5th frame): which of them is
  # larger changes many times; the share comes off once and stays off
  rng = np.random.default_rng(7)
  kp = -2e-3 + np.repeat(rng.normal(0, 1e-4, 60), 5); kn = 2e-3 + rng.normal(0, 5e-5, 300)
  s = _gate([(2e-3, 2e-3, 1.5, True)] * 200)[1]
  p, _ = _gate([(a, b, 1.5, True) for a, b in zip(kp, kn)], s)
  side = np.abs(kp) > np.abs(kn)
  assert np.abs(np.diff(side.astype(int))).sum() > 40 and ((p[1:] == 0.0) & (p[:-1] > 0.0)).sum() <= 1


def test_the_wait_starts_only_with_a_share_that_was_on():
  # a share that pointed to the inside from its first frame on was never on: no wait when the curve's side turns to it
  p, s = _gate([(-2e-3, -2e-3, 1.0, True)] * 30 + [(2e-3, 2e-3, 1.0, True)] * 3)
  assert not p[:30].any() and p[30:] == pytest.approx(1.0 - (1.0 - A_UP) ** np.arange(1, 4)) and s._lc_wh_cut == 0.0
  # and it holds the side that was cut only: the share toward the other side comes on at once
  s = _gate([(2e-3, 2e-3, 1.0, True)] * 200 + [(-3e-3, 2e-3, 1.0, True)])[1]
  assert s._lc_wh_cut == pytest.approx(cd.LANE_AVOID_WITHHELD_WAIT_S)
  p, _ = _gate([(-3e-3, 2e-3, -1.0, True)] * 3, s)
  assert p == pytest.approx(-(1.0 - (1.0 - A_UP) ** np.arange(1, 4)))


def test_blinker_lane_change_and_unreadable_inputs_take_it_off_at_once():
  for bad in ((2e-3, 2e-3, 1.0, False), (None, 2e-3, 1.0, True), (2e-3, math.nan, 1.0, True), (2e-3, math.inf, 1.0, True),
              (2e-3, 2e-3, 0.0, True)):
    s = _gate([(2e-3, 2e-3, 1.0, True)] * 200)[1]
    p, s = _gate([bad], s)
    assert p[0] == 0.0 and s._lc_wh_g == 0.0
    p, _ = _gate([(2e-3, 2e-3, 1.0, True)], s)
    assert p[0] == pytest.approx(A_UP)                                    # and it starts again from 0
  s = types.SimpleNamespace(_lc_wh_g=math.nan)
  assert _gate([(2e-3, 2e-3, 1.0, True)], s)[0][0] == 0.0 and s._lc_wh_g == 0.0


def test_never_larger_and_never_of_the_other_sign():
  rng = np.random.default_rng(186)
  n = 20000
  kp = np.repeat(rng.choice([0.0, 1.0, -1.0, 0.2], n // 50) * rng.uniform(0, 4e-3, n // 50), 50)
  kn = np.convolve(rng.normal(0, 2e-3, n), np.ones(25) / 5, "same")
  wd = np.convolve(rng.normal(0, 1.5, n), np.ones(50) / 7, "same")
  rows = [(None if rng.random() < 0.01 else float(a), float(b) if rng.random() > 0.01 else math.nan, float(c), bool(rng.random() > 0.02))
          for a, b, c in zip(kp, kn, wd)]
  p, _ = _gate(rows)
  assert np.isfinite(p).all() and np.all(np.abs(p) <= np.abs(wd)) and np.all(p * wd >= 0.0)
  assert (p != 0).sum() > 3000 and (np.abs(p) > 0.9 * np.abs(wd)).sum() > 100


# ---- the plan's curvature ahead ------------------------------------------------------------------------------------------

def _frame(wz, vx, **kw):
  m = types.SimpleNamespace(action=types.SimpleNamespace(desiredCurvature=0.0), position=types.SimpleNamespace(x=[], y=[], yStd=[]),
                            orientationRate=types.SimpleNamespace(z=wz), velocity=types.SimpleNamespace(x=vx), laneLines=[],
                            laneLineProbs=[], **kw)
  return cd._ModelFrame(m, 0)


def test_plan_curvature_ahead():
  vx = [20.0] * 33
  k = lambda t: np.where(t < 2.0, 1e-3, np.where(t <= 3.0, -2e-3, 9e-3))  # noqa: E731
  wz = (k(T) * 20.0).tolist()
  mf = _frame(wz, vx)
  assert mf.k_ahead == pytest.approx(-2e-3) and mf.k_ahead is mf.k_ahead   # the largest in size within 3 s, with its sign; cached
  assert _frame([0.02] * 33, [0.1] * 33).k_ahead == pytest.approx(0.02)   # (the plan's speed is floored at 1 m/s)
  late = [0.0] * 33; late[int(np.argmax(T > 3.0))] = 1.0
  assert _frame(late, vx).k_ahead == 0.0
  for bad in (float("nan"), float("inf")):
    w = list(wz); w[3] = bad
    assert _frame(w, vx).k_ahead is None
    w = list(vx); w[3] = float("nan")
    assert _frame(wz, w).k_ahead is None
  assert _frame(wz[:3], vx[:3]).k_ahead is None and _frame([], []).k_ahead is None
  m = _frame(wz, vx); del m.ref.orientationRate
  assert m.k_ahead is None


# ---- through state_control ------------------------------------------------------------------------------------------------

def _chain(n, st, on=True, cs_fn=None, lat=None, car=None):
  """the real state_control on synthetic model frames; st(k) -> the model state's changes; car = a Sim driven with it.
  Per frame: CarControl bytes, published share, the plain controlsd states."""
  e = _load("e184_p186", "probes", "qa", "e184_solo_identity.py")
  ch = _load("replay_chain_p186", "replay_chain.py")
  s, cdm, log = e.mk_controls(real_vm=True)
  saved = cdm.LANE_AVOID_WITHHELD_CURVE
  cdm.LANE_AVOID_WITHHELD_CURVE = on
  s.sm.alive = {"carStateSP": True, "liveLocationKalman": False}
  s.sm.seen = dict(s.sm.alive); s.sm.frame = 0; s.sm.recv_frame = {"liveLocationKalman": 0}
  s.sm["carStateSP"] = types.SimpleNamespace(handFlags=0, steerGuardFlags=0, rainWeight=0.0, mdpsZeroFastDeg=0.0,
                                             mdpsZeroCompDeg=0.0, mdpsZeroBusDeg=0.0)
  s.sm["liveLocationKalman"] = types.SimpleNamespace(angularVelocityCalibrated=types.SimpleNamespace(value=[0.0] * 3, valid=False))
  raw, wh, states, bus = [], [], [], []
  try:
    for k in range(n):
      m = dict(k=0.0, dk=0.0, e=0.0, psi=0.0, py=0.0, kl_ratio=1.0, width=3.5, wgrow=0.0, xscale=1.0, act_off=0.0,
               fault=None, fidx=3, lcs=0, lcd=0, pl=0.95, pr=0.95, ystd=0.01)
      m.update(st(k))
      if k % 5 == 0:
        s.sm["modelV2"] = e.synth_model(None, log, m, 20.0); s.sm.logMonoTime["modelV2"] = k
      cs = s.sm["carState"]
      cs.vEgo = 20.0; cs.steeringPressed = False; cs.steeringTorque = 0.0; cs.leftBlinker = cs.rightBlinker = False
      cs.steeringAngleDeg = math.degrees(s.VM.get_steer_from_curvature(-m["k"], 20.0, 0.0))   # the wheel on the road's curve
      for a, b in (cs_fn(k) if cs_fn else {}).items():
        setattr(cs, a, b)
      s.get_lat_active = (lambda sm, aa=(lat(k) if lat else True): aa)
      s.sm.frame = k
      CC, _ = cdm.Controls.state_control(s)
      raw.append(bytes(CC.to_bytes())); wh.append(ch.ccsp_withheld(s))
      states.append({a: v for a, v in vars(s).items() if not a.startswith(("_lc_wh", "_ant_pkey"))
                     and (v is None or isinstance(v, (bool, int, float, str, tuple)))})
      if car is not None:
        car.step(v=20.0, tq=cs.steeringTorque, wheel=cs.steeringAngleDeg, cmd=float(CC.actuators.steeringAngleDeg),
                 cruise_enabled=True, lane_prob_min=1.0, lane_avoid_withheld_deg=wh[-1])
        r = car.lkas_alt(); bus.append((r["ADAS_StrAnglReqVal"], r["ADAS_ACIAnglTqRedcGainVal"], car.cc.la_q))
  finally:
    cdm.LANE_AVOID_WITHHELD_CURVE = saved
  return raw, np.array(wh), states, s, bus


def _dodge(k_road, side, k0=500, k1=700):
  """the plan 0.95 m to one side (+ = right) of the lane centre from k0 to k1 on a road of curvature k_road"""
  return lambda k: dict(k=k_road, py=side * 0.95 if k0 <= k < k1 else 0.0)


def _s_curve(k):
  """a plan 0.95 m to the inside of a right curve from frame 500, the road turning to the left from frame 650 on"""
  return dict(k=2.5e-3 if k < 650 else max(-2.5e-3, 2.5e-3 - (k - 650) * 5e-5), py=0.95 if k >= 500 else 0.0)


def _same_request(a, b):
  assert a[0] == b[0]                                                     # CarControl bytes, every frame
  assert all(repr(x) == repr(y) for x, y in zip(a[2], b[2]))             # and every other plain state


@pytest.mark.parametrize("k_road,side,kept", [(0.0, 1, False), (0.0, -1, False), (4e-4, 1, False),       # straight, gentle
                                              (2.5e-3, 1, True), (-2.5e-3, -1, True),                    # corner cut to the inside
                                              (2.5e-3, -1, False), (-2.5e-3, 1, False)])                 # avoidance to the outside
def test_state_control_publishes_it_only_toward_the_outside_of_a_curve(curve, k_road, side, kept):
  on = _chain(1000, _dodge(k_road, side))
  off = _chain(1000, _dodge(k_road, side), on=False)
  _same_request(on, off)
  w, w0 = on[1], off[1]
  assert np.abs(w0[500:900]).max() > 0.2 and np.all(np.abs(w) <= np.abs(w0)) and np.all(w * w0 >= 0.0)
  assert hasattr(on[3], "_lc_wh_g") and not hasattr(off[3], "_lc_wh_g")
  if kept:
    assert np.abs(w).max() > 0.95 * np.abs(w0).max() and np.all(w[550:750] * k_road > 0.0)   # to the outside
    assert np.abs(np.diff(w)).max() < 1.2 * np.abs(np.diff(w0)).max()     # no step at the start or the end
  else:
    assert not w[:700].any() and np.abs(w).max() < 0.15 * np.abs(w0).max()   # (after it: what the usual spot moved)


def test_the_curve_ends_while_the_share_is_large(curve):
  # out of the corner in 0.3 s with the plan still aside: the share fades, it does not step
  def st(k):
    return dict(k=2.5e-3 * min(1.0, max(0.0, (650 - k) / 30.0)), py=0.95 if k >= 500 else 0.0)
  on, off = _chain(900, st), _chain(900, st, on=False)
  _same_request(on, off)
  assert abs(on[1][640]) > 0.2 and np.abs(off[1][760:]).max() > 0.2       # (the kill keeps pulling on the straight)
  assert np.abs(np.diff(on[1])).max() < 1.2 * np.abs(np.diff(off[1][:640])).max() and np.abs(on[1][800:]).max() < 0.02


def test_resets_with_the_other_lane_term_states(curve):
  cut = _dodge(2.5e-3, 1, 500, 900)
  _, w, _, s, _ = _chain(900, cut, lat=lambda k: not 600 <= k < 620)
  assert abs(w[599]) > 0.1 and not w[600:620].any()                       # lateral off
  _, w, _, s, _ = _chain(620, cut, lat=lambda k: k < 600)
  assert s._lc_wh_g == 0.0
  _, w, _, s, _ = _chain(620, cut, cs_fn=lambda k: dict(leftBlinker=k >= 600))
  assert abs(w[599]) > 0.1 and not w[600:].any() and s._lc_wh_g == 0.0    # blinker
  _, w, _, s, _ = _chain(620, cut, cs_fn=lambda k: dict(rightBlinker=k >= 600))
  assert abs(w[599]) > 0.1 and not w[600:].any() and s._lc_wh_g == 0.0
  for q in (1, 2, 3):                                                     # lane change: before, during, finishing
    _, w, _, s, _ = _chain(620, lambda k, q=q: dict(cut(k), lcs=q if k >= 600 else 0, lcd=1 if k >= 600 else 0))
    assert abs(w[599]) > 0.1 and not w[600:].any() and s._lc_wh_g == 0.0
  _, w, _, s, _ = _chain(620, lambda k: dict(cut(k), fault="short" if k >= 600 else None))
  assert abs(w[599]) > 0.1 and not w[600:].any() and s._lc_wh_g == 0.0    # an unreadable plan
  j = int(np.argmax(np.diff(np.abs(_chain(760, _s_curve)[1])) < -0.05)) + 1     # the wait after a cut ends with lateral off
  assert _chain(j + 8, _s_curve)[3]._lc_wh_cut != 0.0
  assert _chain(j + 8, _s_curve, lat=lambda k: k < j + 5)[3]._lc_wh_cut == 0.0


def test_the_nonfinite_model_ramp_carries_the_weighted_share(curve):
  cut = _dodge(2.5e-3, 1, 500, 900)
  _, w, _, _, _ = _chain(700, lambda k: dict(cut(k), fault="nan" if k >= 600 else None))
  ramp = (cd.MODEL_NONFINITE_RAMP_END_S - np.arange(1, 101) * 0.01) / (cd.MODEL_NONFINITE_RAMP_END_S - cd.MODEL_NONFINITE_HOLD_S)
  assert abs(w[599]) > 0.1
  assert w[600:700] == pytest.approx(w[599] * np.cumprod(np.clip(ramp, 0.0, 1.0)), rel=1e-6, abs=1e-9)


def _stream(seed, n):
  """a seeded road (curves of both sides, S-curves, gentle bends), plans that leave the lane centre either way, a wheel
  that is not quite on the curve, blinkers, lane changes, presses, lateral off and model faults"""
  rng = np.random.default_rng(seed)
  def blocks(vals, lo, hi, p=None):
    o = np.zeros(n); k = 0
    while k < n:
      m = int(rng.integers(lo, hi)); o[k:k + m] = rng.choice(vals, p=p); k += m
    return o
  road = np.convolve(blocks([0.0, 4e-4, -4e-4, 1e-3, -1e-3, 2.5e-3, -2.5e-3], 100, 500), np.ones(40) / 40, "same")
  py = blocks([0.0, 0.5, -0.5, 0.95, -0.95], 100, 500, [0.4, 0.1, 0.1, 0.2, 0.2])
  off = np.repeat(rng.normal(0, 1.0, n // 20 + 1), 20)[:n]
  ev = np.full(n, "", dtype=object)
  for name in ("blink", "lane", "press", "off", "nan", "inf", "short", "lane_nan", "psi_nan", "nolanes") * 2:
    a = int(rng.integers(600, n - 60)); ev[a:a + int(rng.choice([1, 5, 50]))] = name
  st = lambda k: dict(k=float(road[k]), py=float(py[k]), lcs=2 if ev[k] == "lane" else 0, lcd=1 if ev[k] == "lane" else 0,  # noqa: E731
                      fault=ev[k] if ev[k] in ("nan", "inf", "short", "lane_nan", "psi_nan", "nolanes") else None)
  sim = _load("e184_p186w", "probes", "qa", "e184_solo_identity.py").mk_controls(real_vm=True)[0]
  def cs_fn(k):
    w = math.degrees(sim.VM.get_steer_from_curvature(-float(road[max(k - 20, 0)]), 20.0, 0.0)) + float(off[k])
    return dict(steeringAngleDeg=w, rightBlinker=ev[k] == "blink", steeringPressed=ev[k] == "press")
  return st, cs_fn, (lambda k: ev[k] != "off")


@pytest.mark.parametrize("seed", [186, 1860, 18600])
def test_seeded_streams_same_request_and_the_share_only_smaller(curve, seed):
  st, cs_fn, lat = _stream(seed, 5000)
  on = _chain(5000, st, cs_fn=cs_fn, lat=lat)
  off = _chain(5000, st, on=False, cs_fn=cs_fn, lat=lat)
  _same_request(on, off)
  w, w0 = on[1], off[1]
  assert np.isfinite(w).all() and np.all(np.abs(w) <= np.abs(w0)) and np.all(w * w0 >= 0.0)
  a = np.abs(w0) > 0.1
  assert a.sum() > 500 and (np.abs(w[a]) > 0.9 * np.abs(w0[a])).sum() > 100 and (w[a] == 0.0).sum() > 100


# ---- on the car controller (unchanged): S-curve, window, hand ---------------------------------------------------------------

def test_an_s_curve_takes_the_share_off_inside_the_panda_window(curve):
  # a share toward the outside of the first curve, then the plan's next curve to the other side: 0 at once in the
  # message to the car controller, off the bus in the panda's steps there, never past the message without a share
  sim = Sim()
  _, w, _, _, bus = _chain(900, _s_curve, car=sim)
  off = _chain(900, _s_curve, on=False)
  j = int(np.argmax(np.diff(np.abs(w)) < -0.05)) + 1
  assert 650 <= j < 760 and w[j] == 0.0 and abs(w[j - 1]) > 0.1 and np.all(np.abs(w) <= np.abs(off[1]))
  q = np.array([b[2] for b in bus])
  assert q[j - 1] > 0 and np.all(q[j + 10:j + 40] == 0) and np.abs(np.diff(q)).max() <= 4 and np.all(q[j:j + 40] >= 0)


@pytest.mark.usefixtures("_before_phase201_hard")
@pytest.mark.parametrize("nm", [70.0, 130.0, 260.0, 420.0])
def test_a_hand_in_the_middle_of_a_share(curve, nm):
  # the hand arriving while the share is on, off or fading: a strict frame carries no more gain and gain x |bus - wheel|
  # than the build without the add (LANE_AVOID_RELEASE_OFF_WIRE off). Against the build with the whole share (this switch
  # off) that does not hold: an add that pointed toward the wheel there lowered the force on such a frame - report 217-6
  cut = _dodge(2.5e-3, 1, 500, 900)
  for k_h in (560, 700, 905):
    def cs_fn(k, k_h=k_h):
      return dict(steeringTorque=nm if k_h <= k < k_h + 60 else 0.0)
    a, b = Sim(), Sim()
    r = _chain(1000, cut, cs_fn=cs_fn, car=a)
    saved = P.LANE_AVOID_RELEASE_OFF_WIRE
    P.LANE_AVOID_RELEASE_OFF_WIRE = False
    try:
      r0 = _chain(1000, cut, cs_fn=cs_fn, car=b)
    finally:
      P.LANE_AVOID_RELEASE_OFF_WIRE = saved
    assert r[0] == r0[0] and any(x[2] for x in r[4])
    wheel = math.degrees(r[3].VM.get_steer_from_curvature(-2.5e-3, 20.0, 0.0))
    for k in range(k_h, k_h + 60):
      if nm < 120.0:
        continue
      (bo, go, _), (bb, gb, _) = r[4][k], r0[4][k]
      assert go <= gb + 1e-9 and go * abs(bo - wheel) <= gb * abs(bb - wheel) + 1e-9, (nm, k_h, k)
    assert all(x[2] == 0 for x in r[4][k_h + 30:k_h + 60])                # the held hand takes the add off
