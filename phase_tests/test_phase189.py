"""Phase 189 (report 220): the inner margin share.

In a curve whose planned line comes closer to the inner lane line than wanted (LANE_INNER_MARGIN_M, at most what a car in
the lane centre has), controlsd publishes an outward share beside the withheld share of Phase 183: gain x 2 x shortfall /
(v t)^2, read 1.5-3 s ahead (the average of a few model frames), less what the share of the last LANE_INNER_DELAY_S will
still do, and never more than the request's own turning to the inside (the wheel turns less, not beyond straight). It has
a backlash while it grows and its own copy of Phase 186's gate, joins CarControlSP.laneAvoidWithheldDeg and reaches the
bus only on frames without a hand; the request does not know it and the withheld share stays what it was. Pinned here:
the shortfall read from the model's lines and plan; size, side, limits and gates of the share; that it falls at once with
its filter and ends at exactly 0; what a noisy plan makes of it; the fault cases and every reset; through state_control
the same request, the same other states and the same withheld share, nothing on straights and for plans that keep clear of
the inner line; an S-curve, lines lost in the middle of a curve, the non-finite ramp; seeded streams; and on the car
controller the hand arriving in the middle (against the build without the add)."""
import math
import types

import numpy as np
import pytest

import openpilot.selfdrive.controls.controlsd as cd
from opendbc.car.hyundai.values import CarControllerParams as P
from phase_tests.harness import Sim
from phase_tests.test_phase183 import _load

T = cd._PLAN_T_IDXS
X = np.array([192.0 * (i / 32.0) ** 2 for i in range(33)])
V = 20.0
N = int(round(cd.LANE_INNER_DELAY_S / cd.DT_CTRL))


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
def inner():
  saved = {k: getattr(cd, k) for k in ("LANE_INNER_SHARE", "LANE_AVOID_WITHHELD_CURVE")}
  cd.LANE_INNER_SHARE = cd.LANE_AVOID_WITHHELD_CURVE = True
  yield
  for k, v in saved.items():
    setattr(cd, k, v)


def test_shipped_values():
  assert cd.LANE_INNER_SHARE is True and cd.LANE_AVOID_WITHHELD is True and P.LANE_AVOID_RELEASE_OFF_WIRE is True
  assert cd.LANE_INNER_T_S == (1.5, 1.875, 2.25, 2.625, 3.0) and cd.LANE_INNER_GAIN == 0.8 and cd.LANE_INNER_DELAY_S == 0.33
  assert (cd.LANE_INNER_MARGIN_M, cd.LANE_INNER_HALF_WIDTH_M, cd.LANE_INNER_WIDTH_M) == (0.50, 0.94, (2.2, 4.6))
  assert cd.LANE_INNER_OUT_M == [-0.10, 0.15] and cd.LANE_INNER_TAU_S == [0.3, 0.2] and cd.LANE_INNER_LEAVES_M == 0.10
  assert cd.LANE_INNER_AVG_FRAMES == 3 and cd.LANE_INNER_HYST_DEG == 0.15
  assert cd.LANE_INNER_SPEED_MS == [30.0 / 3.6, 35.0 / 3.6, 75.0 / 3.6, 85.0 / 3.6]
  assert P.LANE_AVOID_OFF_WIRE_MAX_DEG == 3.0 and P.LANE_AVOID_OFF_WIRE_HARD_NM < P.FAST_RETURN_NM   # the way it takes


# ---- the shortfall --------------------------------------------------------------------------------------------------------

def _frame(k=3e-3, inside=0.3, width=2.8, off=0.0, prob=0.95, v=V, ahead=None, grow=0.0, xscale=1.0, n=33, **bad):
  """a curve k (+ = right) with its lane, the plan `inside` m inside of the lane centre, the lane centre `off` m to the
  right of the car"""
  sg = 1.0 if k > 0 else -1.0
  x = X * xscale; road = 0.5 * k * x ** 2 - cd.LANE_CENTER_BIAS_M + off
  half = 0.5 * width * (1.0 + grow * x / 100.0)
  ln = lambda y: types.SimpleNamespace(x=x[:n].tolist(), y=y[:n].tolist())  # noqa: E731
  yl, yr = road - half, road + half
  if "yl" in bad:
    yl = yl.copy(); yl[3] = bad["yl"]
  k_a = k if ahead is None else ahead
  m = types.SimpleNamespace(
    action=types.SimpleNamespace(desiredCurvature=k), laneLines=[ln(yl - 3), ln(yl), ln(yr), ln(yr + 3)], laneLineProbs=[0.5, prob, prob, 0.5],
    position=types.SimpleNamespace(x=x[:n].tolist(), y=(road + cd.LANE_CENTER_BIAS_M + sg * inside)[:n].tolist(), yStd=[0.01] * n),
    orientationRate=types.SimpleNamespace(z=[k_a * v] * 33), velocity=types.SimpleNamespace(x=[v] * 33), orientation=types.SimpleNamespace(z=[0.0] * 33))
  return cd._ModelFrame(m, 0)


@pytest.mark.parametrize("sg", [1, -1])
def test_shortfall_is_read_to_the_inner_line_and_never_past_the_centre(sg):
  k = sg * 3e-3
  for width, inside, want in ((2.8, 0.3, 0.3), (2.8, 0.0, 0.0), (2.8, -0.2, -0.2),           # narrow: the centre is the aim
                              (3.4, 0.3, 0.5 - (1.7 - 0.94 - 0.3)), (3.4, 0.2, 0.5 - (1.7 - 0.94 - 0.2))):   # wide: 0.50 m
    out, d = _frame(k, inside, width).inner_short(sg, V)
    assert out == pytest.approx(0.0, abs=1e-9) and d == pytest.approx([want] * 5, abs=2e-3), (width, inside)
  out, d = _frame(k, 0.3, 2.8, off=sg * 0.1).inner_short(sg, V)       # the car 10 cm outside of the centre
  assert out == pytest.approx(0.1, abs=1e-9)
  mf = _frame(k, 0.3, 2.8)
  assert mf.inner_short(sg, V) is mf.inner_short(sg, 33.0)            # once per model frame and side
  assert mf.inner_short(-sg, V)[1] == pytest.approx([-0.3] * 5, abs=2e-3)   # the other side: room enough


def test_unusable_geometry_gives_no_shortfall():
  assert _frame(width=2.15).inner_short(1, V) is None and _frame(width=4.7).inner_short(1, V) is None
  assert _frame(inside=0.2, width=2.25).inner_short(1, V) is not None  # (the lane terms themselves stop at 2.5 m)
  assert _frame(grow=0.6).inner_short(1, V) is None and _frame(grow=-0.6).inner_short(1, V) is None   # opens / closes
  assert _frame(xscale=0.3).inner_short(1, V) is None                 # lines and plan end before 3 s
  assert _frame(n=3).inner_short(1, V) is None and _frame(yl=math.nan).inner_short(1, V) is None
  mf = _frame(); mf.ref.laneLines = []
  assert mf.inner_short(1, V) is None
  mf = _frame(); mf.ref.position.x = [x * 0.25 for x in mf.ref.position.x]          # the plan ends 48 m ahead, the lines do not
  assert mf.inner_short(1, V) is None
  mf = _frame()
  for i in (1, 2):
    ln = mf.ref.laneLines[i]; n = int(np.searchsorted(ln.x, 2.9 * V)); ln.x, ln.y = ln.x[:n], ln.y[:n]
  assert mf.inner_short(1, V) is None
  for sg in (1, -1):                                                    # the plan leaves the lane: car side 0.10 m beyond the line
    assert _frame(sg * 3e-3, 0.46 + 0.09, 2.8).inner_short(sg, V) is not None and _frame(sg * 3e-3, 0.46 + 0.11, 2.8).inner_short(sg, V) is None


# ---- the share ------------------------------------------------------------------------------------------------------------

VM = _load("e184_p189vm", "probes", "qa", "e184_solo_identity.py").mk_controls(real_vm=True)[0].VM
F_DN = cd.DT_CTRL / (0.2 + cd.DT_CTRL)


def _kpd(v=V):
  return abs(VM.calc_curvature(math.radians(1.0), v, 0.0))      # curvature per wheel degree


def _run(frames, n=1, v=V, usable=True, kn=None, s=None, k_req=None, **cs):
  """n control frames on every model frame of the list (k_req = the request without the share, default the plan's
  curvature); returns (share curvature per frame, state)"""
  s = s if s is not None else types.SimpleNamespace(VM=VM)
  c = types.SimpleNamespace(**{"vEgo": v, "leftBlindspot": False, "rightBlindspot": False, **cs})
  out = []
  for mf in frames:
    for _ in range(n):
      s.curvature = kn if kn is not None else mf.fallback
      out.append(cd.Controls._lane_inner_share(s, mf, c, mf.fallback if k_req is None else k_req, usable))
  return np.array(out), s


def _steady(short, v=V, out=0.0):
  """a constant shortfall: a = G 2 (d - a' DELAY t) / t^2 at the t that asks most, a' = what is given: less by the backlash"""
  g = cd.LANE_INNER_GAIN * float(np.interp(out, cd.LANE_INNER_OUT_M, [1.0, 0.0])); h = cd.LANE_INNER_HYST_DEG * _kpd(v) * v ** 2; a = 0.0
  for _ in range(400):
    a += 0.2 * (max(g * 2 * (short - max(a - h, 0.0) * N * cd.DT_CTRL * t) / (t * t) for t in cd.LANE_INNER_T_S) - a)
  return max(a - h, 0.0) / v ** 2



@pytest.mark.parametrize("sg", [1, -1])
def test_size_and_side_of_the_share(monkeypatch, sg):
  for inside in (0.2, 0.3, 0.45):
    y, _ = _run([_frame(sg * 3e-3, inside)], 600)
    lo = _steady(inside) - cd.LANE_INNER_HYST_DEG * _kpd() * 0.5
    assert np.all(y * sg <= 0.0) and lo <= abs(y[-1]) <= _steady(inside) + cd.LANE_INNER_HYST_DEG * _kpd()   # outward; what is under way taken off
    assert np.abs(np.diff(y)).max() <= 2 * cd.LANE_INNER_GAIN * inside / 1.5 ** 2 / V ** 2 * 0.048 + 1e-12     # 0.3 s up, 0.2 s down
  full = [abs(_run([_frame(sg * 3e-3, 0.4)], 30, v=v)[1]._lc_whn_y) * v ** 2 for v in (12.0, 20.0)]
  assert full[0] == pytest.approx(full[1], rel=0.02)                      # the same sideways acceleration at every speed
  y, _ = _run([_frame(sg * 3e-3, 1.25, 4.2)], 600)          # (the car side 0.09 m beyond the line)
  assert np.abs(y).max() <= cd.LANE_CENTER_ACC / V ** 2 + 1e-12          # the lane terms' own limit
  monkeypatch.setattr(cd, "LANE_CENTER_ACC", 0.08)
  assert np.abs(_run([_frame(sg * 3e-3, 0.45)], 600)[0]).max() * V ** 2 == pytest.approx(0.08 - cd.LANE_INNER_HYST_DEG * _kpd() * V ** 2, rel=0.02)


@pytest.mark.parametrize("sg", [1, -1])
def test_it_only_takes_off_inside_turning(sg):
  full = _run([_frame(sg * 3e-3, 0.45)], 400)[0]
  for k_req in (2e-4, 5e-5, 0.0, -1e-3):                                  # (a request that turns the other way: nothing)
    y, s = _run([_frame(sg * 3e-3, 0.45)], 400, k_req=sg * k_req)
    lim = max(k_req, 0.0)
    assert np.all(np.abs(y) <= lim + 1e-15) and np.all(y * sg <= 0.0)
    assert abs(s._lc_whn_y) <= lim + 1e-15 and max(abs(p) for p in s._lc_whn_past) <= lim + 1e-15      # no wind-up; what was given, not what was asked for
    q, _ = _run([_frame(sg * 3e-3, 0.45)], 3, s=s)
    assert np.all(np.abs(q) <= lim + 0.16 * abs(full).max())                 # comes in with its time constant again
  # a request that falls below the share takes it down in the same frame, after the backlash as well; unreadable: 0
  s = _run([_frame(sg * 3e-3, 0.45)], 400)[1]
  y, s = _run([_frame(sg * 3e-3, 0.45)], 1, s=s, k_req=sg * 1e-4)
  assert abs(y[0]) == pytest.approx(1e-4) and abs(s._lc_whn_y) == pytest.approx(1e-4)
  assert _run([_frame(sg * 3e-3, 0.45)], 1, s=s, k_req=math.nan)[0][0] == 0.0


def test_nothing_where_the_plan_keeps_clear():
  for mf in (_frame(3e-3, 0.0), _frame(3e-3, -0.4), _frame(3e-3, 0.15, 3.4), _frame(4e-4, 0.4), _frame(-4.9e-4, 0.4), _frame(3e-3, 0.8)):
    assert np.abs(_run([mf], 200)[0]).max() < 1e-15
  assert np.abs(_run([_frame(3e-3, 0.0)] * 40 + [_frame(3e-3, -0.4)] * 40, 5)[0]).max() < 1e-15


def _y(n=400, s=None, **k):
  """the filtered share before its backlash"""
  return abs(_run([_frame(**k.pop("mf", {}))], n, s=s, **k)[1]._lc_whn_y)


@pytest.fixture
def _before_phase210():
  """the test that asks for this fixture pins the inner margin share's lane-line weight at probabilities of 0.5 to 0.8
  (0 at 0.5, the LIS_PROB reason below 0.8): the build before Phase 210 (LANE_WEAK_SHARE: the weight is LANE_WEAK_PROB,
  full from 0.5). Held off for that test only, every other test of the file runs as shipped; the weight as shipped is
  pinned in test_phase210.py"""
  saved = cd.LANE_WEAK_SHARE
  cd.LANE_WEAK_SHARE = False
  yield
  cd.LANE_WEAK_SHARE = saved


@pytest.mark.usefixtures("_before_phase210")
def test_gates():
  full = _y()
  assert full > 2 * cd.LANE_INNER_HYST_DEG * _kpd()
  a = lambda kmh: _y(v=kmh / 3.6) * (kmh / 3.6) ** 2  # noqa: E731
  assert a(29.9) == 0.0 and a(85.1) == 0.0 and a(110) == 0.0                                  # 30-35 in, 75-85 km/h out
  assert a(32.5) < 0.65 * a(36) and a(80) < 0.65 * a(74) and a(75) > 0.97 * a(70)
  assert _y(mf=dict(prob=0.5)) == 0.0 and _y(mf=dict(prob=0.65)) < 0.65 * full and _y(mf=dict(prob=0.8)) == pytest.approx(full)
  assert _y(leftBlindspot=True) == 0.0 and _y(rightBlindspot=True) == pytest.approx(full)     # a car on the outer side only
  assert _run([_frame(-3e-3)], 400, rightBlindspot=True)[1]._lc_whn_y == 0.0
  q = [_y(20, mf=dict(off=off)) for off in (-0.15, -0.10, 0.0, 0.05, 0.10, 0.151)]            # less the farther outside of the centre
  assert q[0] == pytest.approx(q[1]) and q[2] == pytest.approx(0.6 * q[1], rel=0.08) and q[3] == pytest.approx(0.4 * q[1], rel=0.08) and q[4] == pytest.approx(0.2 * q[1], rel=0.08)
  assert q[5] == 0.0
  # the larger of the plan's and the driven curvature decides the side, as for the withheld share
  assert _y(mf=dict(ahead=1e-4), kn=3e-3) == pytest.approx(full) and _y(mf=dict(ahead=4e-3), kn=-3e-3) == pytest.approx(full)
  assert _y(kn=-4e-3) == 0.0


def test_what_counts_as_won_is_what_was_published():
  # not the filter's value (the backlash lies between them), nothing of what the gate cut
  y, s = _run([_frame(inside=0.45)], 60)
  assert list(s._lc_whn_past) == y[-N - 1:-1].tolist() and abs(s._lc_whn) < abs(s._lc_whn_y)
  s._lc_whn_g = 0.5
  _run([_frame(inside=0.45)], 1, s=s)
  assert s._lc_whn_past[-1] == 0.5 * y[-1]


def test_the_shortfall_is_the_average_of_the_last_model_frames():
  a, b = _frame(inside=0.1), _frame(inside=0.4)
  s = _run([_frame(inside=0.25)], 600)[1]
  for mf in (a, b, a):
    _run([mf], 5, s=s)
  assert [d[0] for d in s._lc_whn_d] == pytest.approx([0.1, 0.4, 0.1], abs=2e-3)
  _run([_frame(prob=0.1)], 1, s=s)
  assert s._lc_whn_d == []                                                    # lines lost: starts again
  _run([a], 1, s=s)
  _run([_frame(-3e-3, inside=0.4)], 1, s=s)
  assert [d[0] for d in s._lc_whn_d] == pytest.approx([0.4], abs=2e-3)        # the bend changed sides: nothing of the old one


STATE = dict(_lc_whn=0.0, _lc_whn_y=0.0, _lc_whn_d=[], _lc_whn_side=0)


def test_faults_and_resets_give_zero_at_once_and_start_from_zero():
  y0 = _run([_frame()], 300)[0]
  nov = _frame(); nov.ref.velocity.x = [math.nan] * 33                                        # an unreadable plan
  for kw, mf in ((dict(usable=False), _frame()), (dict(v=math.nan), _frame()), (dict(v=math.inf), _frame()), (dict(kn=math.nan), _frame()),
                 (dict(kn=math.inf), _frame()), (dict(k_req=math.nan), _frame()), ({}, nov)):
    s = _run([_frame()], 300)[1]
    assert abs(s._lc_whn) > 5e-5 and abs(s._lc_whn_y) > 5e-5 and sum(s._lc_whn_past) < -1e-3 and s._lc_whn_d and s._lc_whn_side == 1
    y, s = _run([mf], 1, s=s, **kw)
    assert y[0] == 0.0 and {k: getattr(s, k) for k in STATE} == STATE and list(s._lc_whn_past) == [0.0] * N, kw
    y, _ = _run([_frame()], 300, s=s)
    assert y[:299] == pytest.approx(y0[1:300], rel=1e-9)                                      # as from the first frame on


def test_a_non_finite_state_does_not_stay():
  for k in ("_lc_whn", "_lc_whn_y", "past"):
    s = _run([_frame()], 300)[1]
    if k == "past":
      s._lc_whn_past[-1] = math.nan
    else:
      setattr(s, k, math.nan)
    y, s = _run([_frame()], 400, s=s)
    assert np.isfinite(y[N + 2:]).all() and y[-1] == pytest.approx(_run([_frame()], 400)[0][-1], rel=0.02), k


def test_it_falls_with_its_filter_and_ends_at_exactly_zero():
  # the need goes away - the plan keeps clear or leaves the lane, lines lost, a car beside, too slow, straight: the share
  # follows its 0.2 s filter from the first frame on (the backlash holds nothing back) and ends at exactly 0
  for start in (0.45, 0.25):
    y, s = _run([_frame(inside=start)], 400)
    assert y[-1] < 0.0
    for mk, kw in ((dict(inside=-0.2), {}), (dict(inside=0.9), {}), (dict(prob=0.1), {}), (dict(yl=math.nan), {}), (dict(n=3), {}), (dict(width=5.0), {}),
                   ({}, dict(leftBlindspot=True)), (dict(k=3e-4), {})):
      q = types.SimpleNamespace(**{**vars(s), "_lc_whn_past": s._lc_whn_past.copy(), "_lc_whn_d": list(s._lc_whn_d)})
      e, q = _run([_frame(**mk) for _ in range(40)], 5, s=q, k_req=3e-3, **kw)
      late = 10 if mk.get("inside") == -0.2 else 0                            # (the plan keeps clear: the average takes two model frames)
      f = abs(s._lc_whn_y) * (1 - F_DN) ** np.arange(1 - late, 201 - late)
      assert np.all(np.abs(e[late:]) <= np.minimum(f[late:], abs(y[-1])) * (1 + 1e-9) + 1e-15), (start, mk, kw)
      assert np.all(np.diff(np.abs(e[late:])) <= 1e-15) and np.all(e <= 0.0) and not e[-50:].any() and q._lc_whn == q._lc_whn_y == 0.0, (start, mk, kw)


def test_a_change_of_side_goes_through_zero():
  y, s = _run([_frame(3e-3, 0.45)], 400)
  q, s = _run([_frame(-3e-3, 0.45)], 400, s=s)
  assert y[-1] < 0.0 and q[0] <= 0.0 and q[-1] == pytest.approx(-y[-1], rel=0.02)
  assert np.all(np.diff(q[:60]) >= -1e-15) and int(np.argmax(q > 0.0)) < 50   # never back to the old side (the gate cuts what still points there)


def _nrev(x, h):
  """turns of x with a hysteresis h"""
  n = 0; hi = lo = x[0]; d = 0
  for a in x:
    hi, lo = max(hi, a), min(lo, a)
    if d >= 0 and hi - a >= h:
      n += d > 0; d = -1; lo = hi = a
    elif d <= 0 and a - lo >= h:
      n += d < 0; d = 1; lo = hi = a
  return n


def test_a_noisy_plan_does_not_shake_the_wheel(monkeypatch):
  # the planned margin jitters from model frame to model frame as on the road (about 5 cm at 1.5-3 s): the share on the
  # bus's 0.1 deg grid turns back far less often than without the averaging and the backlash
  rng = np.random.default_rng(189)
  fr = [_frame(inside=0.35 + float(j)) for j in rng.normal(0.0, 0.05, 1600)]
  deg = lambda: np.round(_run(fr, 5)[0][200:] / _kpd() * 10.0)  # noqa: E731
  q = deg()
  monkeypatch.setattr(cd, "LANE_INNER_AVG_FRAMES", 1); monkeypatch.setattr(cd, "LANE_INNER_HYST_DEG", 0.0)
  p = deg()
  assert np.abs(q).max() >= 3 and _nrev(p, 1) >= 60 and _nrev(q, 1) <= 0.35 * _nrev(p, 1), (_nrev(q, 1), _nrev(p, 1))


# ---- through state_control -------------------------------------------------------------------------------------------------

def _chain(n, st, on=True, cs_fn=None, lat=None, car=None):
  """the real state_control on synthetic model frames (st(k): the model state's changes), with the share on or off; car =
  a Sim driven with it. Per frame: CarControl bytes, published share, the other plain states, bus."""
  e = _load("e184_p189", "probes", "qa", "e184_solo_identity.py")
  ch = _load("replay_chain_p189", "replay_chain.py")
  s, cdm, log = e.mk_controls(real_vm=True)
  saved = cdm.LANE_INNER_SHARE
  cdm.LANE_INNER_SHARE = on
  s.sm.alive = {"carStateSP": True, "liveLocationKalman": False}
  s.sm.seen = dict(s.sm.alive); s.sm.frame = 0; s.sm.recv_frame = {"liveLocationKalman": 0}
  s.sm["carStateSP"] = types.SimpleNamespace(handFlags=0, steerGuardFlags=0, rainWeight=0.0, mdpsZeroFastDeg=0.0,
                                             mdpsZeroCompDeg=0.0, mdpsZeroBusDeg=0.0)
  s.sm["liveLocationKalman"] = types.SimpleNamespace(angularVelocityCalibrated=types.SimpleNamespace(value=[0.0] * 3, valid=False))
  raw, wh, states, bus = [], [], [], []
  try:
    for k in range(n):
      m = dict(k=0.0, dk=0.0, e=0.034, psi=0.0, py=0.0, kl_ratio=1.0, width=2.8, wgrow=0.0, xscale=1.0, act_off=0.0,
               fault=None, fidx=3, lcs=0, lcd=0, pl=0.95, pr=0.95, ystd=0.01)
      m.update(st(k))
      if k % 5 == 0:
        s.sm["modelV2"] = e.synth_model(None, log, m, V); s.sm.logMonoTime["modelV2"] = k
      cs = s.sm["carState"]
      cs.vEgo = V; cs.steeringPressed = False; cs.steeringTorque = 0.0; cs.leftBlinker = cs.rightBlinker = False
      cs.leftBlindspot = cs.rightBlindspot = False
      cs.steeringAngleDeg = math.degrees(s.VM.get_steer_from_curvature(-m["k"], V, 0.0))
      for a, b in (cs_fn(k) if cs_fn else {}).items():
        setattr(cs, a, b)
      s.get_lat_active = (lambda sm, aa=(lat(k) if lat else True): aa)
      s.sm.frame = k
      CC, _ = cdm.Controls.state_control(s)
      raw.append(bytes(CC.to_bytes())); wh.append(ch.ccsp_withheld(s))
      states.append({a: v for a, v in vars(s).items() if not a.startswith(("_lc_wh", "_ant_pkey"))
                     and (v is None or isinstance(v, (bool, int, float, str, tuple)))})
      if car is not None:
        car.step(v=V, tq=cs.steeringTorque, wheel=cs.steeringAngleDeg, cmd=float(CC.actuators.steeringAngleDeg),
                 cruise_enabled=True, lane_prob_min=1.0, lane_avoid_withheld_deg=wh[-1])
        r = car.lkas_alt(); bus.append((r["ADAS_StrAnglReqVal"], r["ADAS_ACIAnglTqRedcGainVal"], car.cc.la_q))
  finally:
    cdm.LANE_INNER_SHARE = saved
  return raw, np.array(wh), states, s, bus


def _cut(k_road, side, k0=300, k1=700, py=0.35):
  """the plan `py` m to one side (+ = right) of the lane centre from k0 to k1, less than the avoidance release looks for"""
  return lambda k: dict(k=k_road, py=side * py if k0 <= k < k1 else 0.0)


def _same_request(a, b):
  assert a[0] == b[0]                                                     # CarControl bytes, every frame
  assert all(repr(x) == repr(y) for x, y in zip(a[2], b[2]))             # and every other plain state


@pytest.mark.parametrize("k_road,side,on_wire", [(3e-3, 1, True), (-3e-3, -1, True), (3e-3, -1, False), (-3e-3, 1, False),
                                                 (0.0, 1, False), (4e-4, 1, False)])
def test_state_control_same_request_and_a_share_only_where_the_plan_cuts_a_curve(inner, k_road, side, on_wire):
  on, off = _chain(1000, _cut(k_road, side)), _chain(1000, _cut(k_road, side), on=False)
  _same_request(on, off)
  assert not [a for a in vars(off[3]) if a.startswith("_lc_whn")]                          # the kill leaves no trace
  d = on[1] - off[1]
  if on_wire:
    assert np.all(d[500:700] * k_road > 0.0) and abs(d[690]) > 0.25                         # to the outside (+ = left)
    deg = math.degrees(on[3].VM.get_steer_from_curvature(_steady(0.35), V, 0.0))
    assert abs(abs(d[690]) - abs(deg)) < cd.LANE_INNER_HYST_DEG
    assert np.abs(np.diff(on[1])).max() < 0.08 and np.abs(d[850:]).max() < 0.02             # no step; gone after the cut
  else:
    assert np.abs(d).max() < 1e-9


def test_the_wheel_is_never_turned_beyond_straight(inner):
  # the plan goes inside while the road is still straight and the curve builds up: request + share stay on the inside
  def st(k):
    return dict(k=3e-3 * min(1.0, max(0.0, (k - 400) / 200.0)), dk=1.5e-3 if 300 <= k < 600 else 0.0, py=0.4 if k >= 300 else 0.0)
  on, off = _chain(800, st), _chain(800, st, on=False)
  _same_request(on, off)
  k_of = [math.degrees(on[3].VM.get_steer_from_curvature(-float(x["desired_curvature"]), V, 0.0)) for x in on[2]]
  add = np.array([x.get("_ant_add_deg", 0.0) for x in on[2]])             # (the pre-turn add, which the car takes off)
  bus, share = np.array(k_of) - add + on[1], on[1] - off[1]
  assert share[395:].max() > 0.2 and np.all(share >= -1e-9)
  assert np.all(bus[share > 1e-6] <= 0.06)                                 # (right curve: wheel degrees < 0; the lane terms' own ripple)


@pytest.mark.parametrize("sg", [1, -1])
def test_the_withheld_share_is_never_smaller_with_the_new_one(inner, sg):
  # one model frame whose plan bends the other way more (an S), then a cut big enough for the avoidance release: what the
  # build without the new share publishes must still be there (the wait after a cut belongs to the share that was cut)
  def st(k):
    fl = 560 <= k < 565
    return dict(k=sg * 2e-3, dk=sg * (-2.6e-3 - 2e-3) / 3.0 if fl else 0.0, py=sg * (0.0 if k < 500 else (0.4 if k < 565 else 0.65)))
  on, off = _chain(660, st), _chain(660, st, on=False)
  _same_request(on, off)
  assert np.all(sg * on[1] >= sg * off[1] - 1e-9) and (sg * (on[1] - off[1])).max() > 0.2


@pytest.mark.parametrize("sg", [1, -1])
def test_limit_is_the_request_with_lane_terms_and_withheld_share(inner, monkeypatch, sg):
  seen = []
  orig = cd.Controls._lane_inner_share
  def spy(self, mf, CS, k_req, usable):
    seen.append((k_req, float(self._lc_p) + float(self._lc_f) + float(self._lc_i), float(self._lc_wh_out) * self._lc_wh_g, float(mf.fallback)))
    return orig(self, mf, CS, k_req, usable)
  monkeypatch.setattr(cd.Controls, "_lane_inner_share", spy)
  _chain(700, lambda k: dict(k=sg * 1.5e-3, py=sg * 0.85 if k >= 450 else 0.0))     # a cut big enough for the avoidance release
  a = np.array(seen[460:])
  assert np.abs(a[:, 2]).max() > 1e-4 and a[:, 0] == pytest.approx(a[:, 3] + a[:, 1] + a[:, 2], abs=1e-6)


@pytest.mark.usefixtures("_before_phase201")
def test_an_s_curve_never_points_to_the_inside(inner):
  # to the right with a plan inside, then to the left with a plan inside of that curve as well
  def st(k):
    kr = 3e-3 if k < 700 else max(-3e-3, 3e-3 - (k - 700) * 4e-5)
    return dict(k=kr, py=0.4 if 300 <= k < 720 else (-0.4 if k >= 860 else 0.0))
  sim = Sim()
  on, off = _chain(1200, st, car=sim), _chain(1200, st, on=False)
  _same_request(on, off)
  w = on[1]; q = np.array([b[2] for b in on[4]])
  road = np.array([st(k)["k"] for k in range(1200)])
  assert w[690] > 0.25 and w[1150] < -0.25
  side = np.sign(road[np.arange(1200) // 5 * 5]) * (np.abs(road) > 1e-3)
  assert np.all(w * side >= -1e-9)
  assert np.abs(np.diff(q)).max() <= 4 and q[690] >= 2 and q[1150] <= -2      # (the wheel stands still here: at most 0.3 deg beyond it)


def test_resets_in_state_control(inner):
  cut = _cut(3e-3, 1, 300, 900)
  for kw in (dict(lat=lambda k: not 600 <= k < 620), dict(cs_fn=lambda k: dict(leftBlinker=600 <= k < 620)),
             dict(cs_fn=lambda k: dict(rightBlinker=600 <= k < 620)), dict(cs_fn=lambda k: dict(steeringPressed=600 <= k < 620))):
    _, w, _, s, _ = _chain(700, cut, **kw)
    assert w[599] > 0.25 and not w[600:620].any() and w[640] < 0.75 * w[599] and w[699] > 0.2
  s = _chain(610, cut, lat=lambda k: k < 600)[3]                           # lateral off clears every state of it
  assert {k: getattr(s, k) for k in ("_lc_whn", "_lc_whn_y", "_lc_whn_d", "_lc_whn_g", "_lc_whn_cut")} == dict(_lc_whn=0.0, _lc_whn_y=0.0, _lc_whn_d=[], _lc_whn_g=0.0, _lc_whn_cut=0.0)
  assert s._lc_whn_past is None
  for q in (1, 2, 3):                                                      # lane change: before, during, finishing
    _, w, _, _, _ = _chain(620, lambda k, q=q: dict(cut(k), lcs=q if k >= 600 else 0, lcd=1 if k >= 600 else 0))
    assert w[599] > 0.25 and not w[600:].any()
  _, w, _, _, _ = _chain(700, lambda k: dict(cut(k), fault="nan" if k >= 600 else None))       # the held command's ramp
  ramp = (cd.MODEL_NONFINITE_RAMP_END_S - np.arange(1, 101) * 0.01) / (cd.MODEL_NONFINITE_RAMP_END_S - cd.MODEL_NONFINITE_HOLD_S)
  assert w[600:700] == pytest.approx(w[599] * np.cumprod(np.clip(ramp, 0.0, 1.0)), rel=1e-6, abs=1e-9)
  for lost in (dict(pl=0.1), dict(fault="nolanes"), dict(width=5.0)):
    _, w, _, _, _ = _chain(750, lambda k, lost=lost: dict(cut(k), **(lost if k >= 600 else {})))
    assert w[599] > 0.25 and np.abs(np.diff(w[595:])).max() < 0.08 and w[749] == 0.0


def _stream(seed, n):
  """a seeded road (curves of both sides, S-curves, gentle bends), lanes of 2.3-3.6 m, plans to either side, cars beside,
  blinkers, lane changes, presses, lateral off and model faults"""
  rng = np.random.default_rng(seed)
  def blocks(vals, lo, hi):
    o = np.zeros(n); k = 0
    while k < n:
      m = int(rng.integers(lo, hi)); o[k:k + m] = rng.choice(vals); k += m
    return o
  road = np.convolve(blocks([0.0, 4e-4, 1e-3, -1e-3, 3e-3, -3e-3, 5e-3, -5e-3], 100, 500), np.ones(40) / 40, "same")
  py = np.convolve(blocks([0.0, 0.2, -0.2, 0.4, -0.4, 0.8, -0.8], 60, 400), np.ones(30) / 30, "same") + np.repeat(rng.normal(0, 0.05, n // 5 + 1), 5)[:n]
  wid, car_off = blocks([2.3, 2.6, 2.8, 3.0, 3.6], 300, 900), blocks([0.0, 0.0, 0.1, -0.1, 0.25], 100, 600)
  ev = np.full(n, "", dtype=object)
  for name in ("blink", "lane", "press", "off", "nan", "inf", "short", "lane_nan", "psi_nan", "nolanes", "bs_l", "bs_r") * 2:
    a = int(rng.integers(400, n - 60)); ev[a:a + int(rng.choice([1, 5, 50]))] = name
  st = lambda k: dict(k=float(road[k]), py=float(py[k]), width=float(wid[k]), e=0.034 + float(car_off[k]), lcs=2 if ev[k] == "lane" else 0,  # noqa: E731
                      lcd=1 if ev[k] == "lane" else 0, fault=ev[k] if ev[k] in ("nan", "inf", "short", "lane_nan", "psi_nan", "nolanes") else None)
  cs = lambda k: dict(rightBlinker=ev[k] == "blink", steeringPressed=ev[k] == "press", leftBlindspot=ev[k] == "bs_l", rightBlindspot=ev[k] == "bs_r")  # noqa: E731
  return st, cs, (lambda k: ev[k] != "off"), road


@pytest.mark.parametrize("seed", [189, 1890, 18900])
def test_seeded_streams_same_request_outward_and_limited(inner, seed):
  st, cs_fn, lat, road = _stream(seed, 5000)
  on = _chain(5000, st, cs_fn=cs_fn, lat=lat)
  off = _chain(5000, st, on=False, cs_fn=cs_fn, lat=lat)
  _same_request(on, off)
  w, w0 = on[1], off[1]
  cap = math.degrees(on[3].VM.get_steer_from_curvature(cd.LANE_CENTER_ACC / V ** 2, V, 0.0))
  assert np.isfinite(w).all() and np.abs(w).max() <= np.abs(w0).max() + abs(cap) + 1e-6
  k = road[np.arange(5000) // 5 * 5]
  firm = np.abs(k) > 1.2e-3
  assert np.all(w[firm] * k[firm] >= -1e-9)                                 # never to the inside of a curve
  assert np.all(np.where(k > 0.0, w >= w0 - 1e-9, w <= w0 + 1e-9)[firm])     # and never less of the withheld share
  assert (np.abs(w) > np.abs(w0) + 0.2).sum() > 80


# ---- on the car controller (unchanged) --------------------------------------------------------------------------------------

@pytest.mark.usefixtures("_before_phase201")
@pytest.mark.parametrize("nm", [70.0, 130.0, 260.0, 420.0])
@pytest.mark.parametrize("sg", [1, -1])
def test_a_hand_in_the_middle_of_a_share(inner, nm, sg):
  # a strict frame carries no more gain and gain x |bus - wheel| than the build without the add; a held hand takes it off
  cut = _cut(3e-3, 1, 300, 900)
  for k_h in (420, 700, 905):
    def cs_fn(k, k_h=k_h):
      return dict(steeringTorque=sg * nm if k_h <= k < k_h + 60 else 0.0)
    a, b = Sim(), Sim()
    r = _chain(1000, cut, cs_fn=cs_fn, car=a)
    saved = P.LANE_AVOID_RELEASE_OFF_WIRE
    P.LANE_AVOID_RELEASE_OFF_WIRE = False
    try:
      r0 = _chain(1000, cut, cs_fn=cs_fn, car=b)
    finally:
      P.LANE_AVOID_RELEASE_OFF_WIRE = saved
    assert r[0] == r0[0] and max(x[2] for x in r[4][350:900]) >= 2
    wheel = math.degrees(r[3].VM.get_steer_from_curvature(-3e-3, V, 0.0))
    if nm >= 120.0:
      for k in range(k_h, k_h + 60):
        (bo, go, _), (bb, gb, _) = r[4][k], r0[4][k]
        assert go <= gb + 1e-9 and go * abs(bo - wheel) <= gb * abs(bb - wheel) + 1e-9, (nm, k_h, k)
    assert all(x[2] == 0 for x in r[4][k_h + 30:k_h + 60])
