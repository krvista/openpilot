"""Phase 323 (controlsd PLAN_SMOOTH, drive_helpers.PlanSmoother): the plan action smoothed over successive model frames
inside a tube of tyre clearance.
Pinned here: the shipped values; the kill (no call, no state, the request identical); one step per model frame, before
the first reader of the action; a replanning wobble is reduced and what the plan already holds is not delayed; the
offset beside the unsmoothed path never passes the allowed clearance of either side; a tight lane, an unknown line, a
line reading that jumps and both readings jumping together; the cap, the growth rate and the look ahead of the allowed
offset; the network's answer to the control's own additions and what the control step hands over for it; hand,
blinker, lane change, lateral off and low speed; a frame that is not a number or has the wrong length leaves the
action alone and no memory behind; the change of the action from frame to frame where a gate opens or closes."""
import ast
import inspect
import math
import os
import types

import numpy as np
import pytest

from phase_tests.harness_noncontrol import FakeParams  # noqa: F401 (stub install side effect)
from phase_tests import test_noncontrol_controlsd_state as H
import openpilot.selfdrive.controls.controlsd as cd
import openpilot.selfdrive.controls.lib.drive_helpers as dh
from openpilot.selfdrive.modeld.constants import ModelConstants

TI = np.array(ModelConstants.T_IDXS, dtype=np.float64)
XS = np.array(ModelConstants.X_IDXS, dtype=np.float64)
DT = 0.05
KPH = 1 / 3.6
HALF = dh.PLAN_SMOOTH_HALF_M
NAMES = [n for n in dir(dh) if n.startswith("PLAN_SMOOTH")]


@pytest.fixture(autouse=True)
def keep():
  saved = {k: getattr(dh, k) for k in NAMES}
  sw = cd.PLAN_SMOOTH
  yield
  for k, v in saved.items():
    setattr(dh, k, v)
  cd.PLAN_SMOOTH = sw


def lines(left=1.8, right=1.8, pl=0.95, pr=0.95):
  """straight lane lines `left` / `right` m beside the camera, a straight plan path"""
  return (XS, np.full(len(XS), -left), XS, np.full(len(XS), right), XS, np.zeros(len(XS)), pl, pr)


def step(ps, k, v, kp=None, hand=False, turn=False, **ln):
  kp = np.full(len(TI), k) if kp is None else np.asarray(kp, float)
  return ps.step(k, kp * v, np.full(len(TI), v), TI, v, hand, turn, lines(**ln))


def run(ks, v=70 * KPH, ps=None, **kw):
  """the smoother over a list of actions -> (outputs, offsets e, smoother); a keyword may be a function of the frame"""
  ps = ps or dh.PlanSmoother(); out = []; es = []
  for i, k in enumerate(ks):
    out.append(step(ps, k, v, **{a: (b(i) if callable(b) else b) for a, b in kw.items()})); es.append(ps.e)
  return np.array(out), np.array(es), ps


def wobble(n=600, amp=0.25, hz=0.5, v=70 * KPH, base=0.8):
  """a bend of `base` m/s2 with a replanning wobble of `amp` m/s2 (as 1/m)"""
  t = np.arange(n) * DT
  return (base + amp * np.sin(2 * math.pi * hz * t)) / (v * v)


def model(k, v, left=1.8, right=1.8, lcs=0, plan=True):
  ln = lambda y: types.SimpleNamespace(x=XS.tolist(), y=np.full(len(XS), y).tolist())  # noqa: E731
  m = types.SimpleNamespace(action=types.SimpleNamespace(desiredCurvature=k),
                            position=types.SimpleNamespace(x=XS.tolist(), y=[0.0] * len(XS), yStd=[0.01] * len(XS)),
                            laneLines=[ln(-left - 3.5), ln(-left), ln(right), ln(right + 3.5)], laneLineProbs=[0.9, 0.95, 0.95, 0.9],
                            meta=types.SimpleNamespace(laneChangeState=lcs, laneChangeDirection=0))
  if plan:
    m.orientationRate = types.SimpleNamespace(z=[k * v] * len(TI))
    m.velocity = types.SimpleNamespace(x=[v] * len(TI))
  return m


def ctl_run(s, n=600, lat=lambda i: True, **cs_kw):
  """the real control step on a wobbling action -> (request per control frame, action seen per control frame)"""
  cs = s.sm['carState']; cs.vEgo = 70 * KPH
  for a, b in cs_kw.items():
    setattr(cs, a, b)
  ks = wobble(n // 5 + 1); out = []; act = []
  for i in range(n):
    if i % 5 == 0:
      s.sm['modelV2'] = model(ks[i // 5], cs.vEgo); s.sm.logMonoTime['modelV2'] = i
    s.get_lat_active = lambda sm, on=lat(i): on
    CC, _ = cd.Controls.state_control(s)
    out.append(float(CC.actuators.curvature)); act.append(float(s._mf.fallback))
  return np.array(out), np.array(act), np.repeat(ks, 5)[:n]


def test_shipped_values():
  assert cd.PLAN_SMOOTH is True
  assert dh.PLAN_SMOOTH_TAU_S == 0.2 and dh.PLAN_SMOOTH_FLOOR_M == 0.40 and dh.PLAN_SMOOTH_MAX_M == 0.15
  assert dh.PLAN_SMOOTH_TIGHT_M == (0.30, 0.45) and dh.PLAN_SMOOTH_HAND_NM == 60.0 and dh.PLAN_SMOOTH_SPEEDS_KPH == (40.0, 50.0)
  assert dh.PLAN_SMOOTH_RETURN == 3.0 and dh.PLAN_SMOOTH_PREVIEW_S[-1] == 2.5
  assert dh.PLAN_SMOOTH_FLOOR_M >= 0.30 + 0.09          # 30 cm of free clearance and the lane reading error
  assert dh.PLAN_SMOOTH_HAND_NM == cd.LANE_CENTER_I_HAND_NM   # one raw-torque hand level for the plan and the lane integral


def test_kill_no_call_no_state_request_identical():
  on, act, ks = ctl_run(H.mk_controls())
  assert not np.array_equal(act, ks)
  cd.PLAN_SMOOTH = False
  called = []
  orig_a, orig_b = cd.Controls._plan_smooth, dh.PlanSmoother.step
  cd.Controls._plan_smooth = lambda *a: called.append(1)
  dh.PlanSmoother.step = lambda *a: called.append(2) or 0.0
  try:
    s = H.mk_controls(); off, act, ks = ctl_run(s)
  finally:
    cd.Controls._plan_smooth, dh.PlanSmoother.step = orig_a, orig_b
  assert not called and not any(k.startswith('_plan_smooth') for k in vars(s))
  assert np.array_equal(act, ks)                         # the action every reader sees is the model's
  # with a hand at the raw-torque level the request is the killed one, frame for frame
  cd.PLAN_SMOOTH = True
  hand, act, ks = ctl_run(H.mk_controls(), steeringTorque=dh.PLAN_SMOOTH_HAND_NM)
  assert np.array_equal(hand, off) and np.array_equal(act, ks)
  assert not np.array_equal(on, off)
  # every use in the control step stands behind the switch
  body = inspect.getsource(cd.Controls.state_control).splitlines()
  uses = [i for i, ln in enumerate(body) if '_plan_smooth' in ln]
  assert len(uses) == 2 and all(body[i - 1].strip().startswith('if PLAN_SMOOTH') for i in uses)
  init = inspect.getsource(cd.Controls.__init__).splitlines()
  uses = [i for i, ln in enumerate(init) if '_plan_smoother' in ln]
  assert uses and all(init[i - 1].strip() == 'if PLAN_SMOOTH:' for i in uses)


def test_one_step_per_model_frame_before_the_first_reader():
  s = H.mk_controls(); seen = []
  orig = dh.PlanSmoother.step
  dh.PlanSmoother.step = lambda self, *a: seen.append(a[0]) or orig(self, *a)
  try:
    ctl_run(s, 100)
  finally:
    dh.PlanSmoother.step = orig
  assert len(seen) == 20
  src = inspect.getsource(cd.Controls.state_control)
  assert src.index('self._plan_smooth(') < src.index('mf.fallback') < src.index('self._lookahead_curvature(')


def test_replanning_wobble_is_reduced_and_the_mean_is_kept():
  v2 = (70 * KPH) ** 2
  for hz, most in ((0.5, 0.9), (1.0, 0.7)):                       # a 0.2 s low-pass: 0.85 at 0.5 Hz, 0.62 at 1 Hz
    ks = wobble(hz=hz)
    out, e, _ = run(ks)
    a_in, a_out = ks[200:] * v2, out[200:] * v2
    assert np.ptp(a_out) < most * np.ptp(a_in)
  assert abs(a_out.mean() - a_in.mean()) < 0.01
  assert np.abs(e).max() <= dh.PLAN_SMOOTH_MAX_M + dh.PLAN_SMOOTH_BAND_M + 0.01


def test_what_the_plan_holds_is_not_delayed():
  """a bend the plan shows in full: the output reaches each level no later than the action (within one model frame)"""
  v = 70 * KPH; n = 300; t = np.arange(n) * DT
  road = lambda x: 1.2e-3 * np.clip((x - 4.0) / 2.0, 0, 1)  # noqa: E731
  ps = dh.PlanSmoother(); out = []; ks = []
  for i in range(n):
    k = float(road(t[i] + dh.PLAN_SMOOTH_ACTION_S))
    out.append(step(ps, k, v, kp=road(t[i] + TI))); ks.append(k)
  out, ks = np.array(out), np.array(ks)
  for lv in (0.25, 0.5, 0.75):
    assert np.argmax(out >= lv * 1.2e-3) <= np.argmax(ks >= lv * 1.2e-3) + 1
  assert np.abs(out[-40:] - ks[-40:]).max() < 2e-6


@pytest.mark.parametrize("sign", [1.0, -1.0])
def test_offset_stays_inside_the_clearance_above_the_floor(sign):
  """news that always points to one side: the offset to that side ends at the clearance above the floor"""
  v = 70 * KPH; v2 = v * v; n = 900
  near, far = HALF + 0.50, HALF + 1.2                      # 10 cm above the floor on the side the news points to
  left, right = (far, near) if sign > 0 else (near, far)
  kp = np.zeros(len(TI)); kp[TI >= dh.PLAN_SMOOTH_ACTION_S + 0.1] = sign * 0.3 / v2   # the plan always promises a turn that never comes
  ps = dh.PlanSmoother(); es = []
  for _ in range(n):
    # the lines are seen from the car: e further right means less clearance on the right
    step(ps, 0.0, v, kp=kp, left=left + ps.e, right=right - ps.e); es.append(ps.e)
  es = sign * np.array(es)
  assert es.max() > 0.02                                       # the smoother does take the car that way
  assert es.max() <= 0.10 + dh.PLAN_SMOOTH_BAND_M + 0.01       # ... but not past the clearance above the floor
  cl = (right - es) - HALF if sign > 0 else (left - es) - HALF
  assert cl.min() >= dh.PLAN_SMOOTH_FLOOR_M - dh.PLAN_SMOOTH_BAND_M - 0.01


def test_offset_never_beyond_the_allowed_clearance_on_random_roads():
  """random bends, wobbles, lane widths, speeds and hands: on each side the offset stays within the largest clearance
  above the floor that the unsmoothed path had on that side (at most the cap), plus the fade band"""
  rg = np.random.default_rng(323)
  tol = dh.PLAN_SMOOTH_BAND_M + 0.01
  for case in range(40):
    v = float(rg.uniform(45, 120)) * KPH; n = 500; t = np.arange(n) * DT
    ks = (rg.uniform(-1.5, 1.5) * np.sin(2 * math.pi * t / rg.uniform(6, 20)) + rg.uniform(0.05, 0.6) * np.sin(2 * math.pi * rg.uniform(0.2, 1.2) * t)
          + 0.1 * rg.standard_normal(n)) / (v * v)
    wl = HALF + rg.uniform(0.2, 1.0) + 0.15 * np.sin(2 * math.pi * t / rg.uniform(5, 30))     # the unsmoothed path's distance to the lines
    wr = HALF + rg.uniform(0.2, 1.0) + 0.15 * np.cos(2 * math.pi * t / rg.uniform(5, 30))
    ps = dh.PlanSmoother(); most = [0.0, 0.0]
    for i in range(n):
      kp = ks[i] + rg.uniform(-0.3, 0.3) / (v * v) * (TI > 0.5)
      hand = case % 5 == 0 and 200 <= i < 230
      ahead = ps.e + dh.PLAN_SMOOTH_PREDICT_S * ps.de
      out = step(ps, ks[i], v, kp=kp, left=wl[i] + ps.e, right=wr[i] - ps.e, hand=hand)
      most[0] = max(most[0], min(max(wl[i] - HALF - dh.PLAN_SMOOTH_FLOOR_M, 0.0), dh.PLAN_SMOOTH_MAX_M))
      most[1] = max(most[1], min(max(wr[i] - HALF - dh.PLAN_SMOOTH_FLOOR_M, 0.0), dh.PLAN_SMOOTH_MAX_M))
      assert -ps.e <= most[0] + tol and ps.e <= most[1] + tol, (case, i, ps.e, most)
      # where the allowed offset has shrunk under the car (it shrinks at 0.5 m/s), the whole change points back
      if not hand and -ahead - ps.credit[0] * ps.gate > dh.PLAN_SMOOTH_BAND_M:
        assert out > ks[i], (case, i)
      if not hand and ahead - ps.credit[1] * ps.gate > dh.PLAN_SMOOTH_BAND_M:
        assert out < ks[i], (case, i)


def test_no_offset_toward_a_side_below_the_floor_in_an_s_bend():
  """an S: no bend side is used - a side whose clearance is below the floor gets no offset whichever way the road turns"""
  v = 60 * KPH; n = 800; t = np.arange(n) * DT
  ks = (0.9 * np.sin(2 * math.pi * t / 12.0) + 0.2 * np.sin(2 * math.pi * 0.5 * t)) / (v * v)
  ps = dh.PlanSmoother(); es = []
  for i in range(n):
    step(ps, ks[i], v, left=HALF + 0.35 + ps.e, right=HALF + 1.0 - ps.e); es.append(ps.e)
  assert min(es) >= -(dh.PLAN_SMOOTH_BAND_M + 0.01)            # left is below the floor all the way


def test_tight_lane_and_unknown_line_close_the_tube_and_it_opens_after_the_hold():
  ks = wobble(700)
  tight = HALF + dh.PLAN_SMOOTH_TIGHT_M[0] - 0.02
  hold = dh.PLAN_SMOOTH_TIGHT_HOLD
  dh.PLAN_SMOOTH_JUMP_FRAMES = 0                                # (readings taken at once: the held reading has its own test)
  out, es, _ = run(ks, right=lambda i: tight if 300 <= i < 400 else 1.8)
  v2 = (70 * KPH) ** 2
  assert np.abs(es[360:400 + hold - 1]).max() < 0.005                                      # what was beside the path is taken back
  assert np.abs((out - ks)[360:400 + hold - 1]).max() * v2 < 0.02                          # ... and the action is the model's but for that
  assert np.abs((out - ks)[560:]).max() * v2 > 0.05                                        # open again afterwards
  # a weak line: the smoothing stops the same way; the offset in use is not pushed back, it may only die out, and the
  # allowed offset on that side is no more than what is in use
  ps = dh.PlanSmoother(); out = []; es = []; cr = []
  for i, k in enumerate(ks):
    out.append(step(ps, k, 70 * KPH, pr=dh.PLAN_SMOOTH_LINE_PROB - 0.01 if 300 <= i < 400 else 0.95)); es.append(ps.e); cr.append(ps.credit[1])
  out, es, cr = np.array(out), np.array(es), np.array(cr)
  assert np.abs((out - ks)[360:400 + hold - 1]).max() * v2 < 0.02
  assert np.abs(es[300:400]).max() <= abs(es[299]) + 0.003 and cr[340:400].max() <= max(es[300:400].max(), 0.0) + 1e-9
  assert np.abs((out - ks)[560:]).max() * v2 > 0.05
  out, es, _ = run(ks, left=HALF + 0.2, right=HALF + 0.2)                                  # a narrow lane: never open
  assert np.array_equal(out, ks) and not es.any()
  ps = dh.PlanSmoother(); o = [ps.step(k, np.full(len(TI), k * 19.0), np.full(len(TI), 19.0), TI, 19.0, False, False, None) for k in ks[:200]]
  assert np.array_equal(o, ks[:200]) and ps.e == 0.0                                       # no lines at all: never open


def test_hand_leaves_the_action_and_the_change_fades_back_in():
  ks = wobble(500)
  out, _, _ = run(ks, hand=lambda i: 200 <= i < 260)
  assert np.array_equal(out[200:260], ks[200:260])
  assert not np.array_equal(out[100:200], ks[100:200]) and not np.array_equal(out[300:], ks[300:])
  d = np.abs(out - ks)
  assert d[260] < 0.25 * d[100:200].max()                                                   # fades back in, no step
  # the hand of the control step: raw torque at the level, the EPS press flag, a torque that is not a number
  for kw in (dict(steeringTorque=-dh.PLAN_SMOOTH_HAND_NM), dict(steeringPressed=True), dict(steeringTorque=float('nan'))):
    _, act, ks5 = ctl_run(H.mk_controls(), 300, **kw)
    assert np.array_equal(act, ks5), kw


@pytest.mark.parametrize("kw", [dict(leftBlinker=True), dict(rightBlinker=True), dict(lcs=1), dict(lat=False)])
def test_blinker_lane_change_and_lateral_off_leave_the_action_and_no_memory(kw):
  s = H.mk_controls(); cs = s.sm['carState']; cs.vEgo = 70 * KPH
  ks = wobble(200); lcs = kw.get('lcs', 0); lat = kw.get('lat', True)
  for i in range(600):
    gate = 300 <= i < 400
    if i % 5 == 0:
      s.sm['modelV2'] = model(ks[i // 5], cs.vEgo, lcs=lcs if gate else 0); s.sm.logMonoTime['modelV2'] = i
    for a in ('leftBlinker', 'rightBlinker'):
      setattr(cs, a, bool(kw.get(a)) and gate)
    s.get_lat_active = lambda sm, on=(lat or not gate): on
    cd.Controls.state_control(s)
    ps = s._plan_smoother
    if i == 299:
      assert ps.ys is not None and ps.gate > 0.0 and s._mf.fallback != ks[i // 5]
    if 305 <= i < 400:
      assert s._mf.fallback == ks[i // 5], i                                               # the model's action, exactly
      if i % 5 == 4 or not lat:
        assert ps.e == 0.0 and ps.de == 0.0 and ps.gate == 0.0 and ps.credit == [0.0, 0.0] and (ps.ys is None or lat is False and i % 5 != 4)
  assert s._mf.fallback != ks[599 // 5]                                                    # back afterwards


def test_below_the_active_speed_the_action_is_left_and_only_a_leftover_offset_is_taken_back():
  ks = wobble(500, v=30 * KPH)
  out, es, ps = run(ks, v=(dh.PLAN_SMOOTH_SPEEDS_KPH[0] - 1.0) * KPH)
  assert np.array_equal(out, ks) and not es.any() and ps.ys is None
  # slowing down with an offset beside the path: the memory is cleared at once, the offset goes back to zero, then nothing is left
  v = 70 * KPH; ks = wobble(400, amp=0.5)
  _, es, ps = run(ks, v=v)
  ps.e, ps.de = 0.03, 0.0
  slow = 38 * KPH; out, es, _ = run(np.full(200, 1e-3), v=slow, ps=ps)
  assert ps.ys is None and ps.gate == 0.0 and ps.credit == [0.0, 0.0]
  assert (out[0] - 1e-3) * slow * slow < 0.0                                               # toward the path it left
  assert np.abs(es).max() <= 0.03 + 1e-9 and es[-1] == 0.0 and np.array_equal(out[-60:], np.full(60, 1e-3))


BAD = [
  ("action nan", dict(k=float('nan'))), ("action inf", dict(k=float('inf'))),
  ("plan nan", dict(wz=lambda a: np.r_[a[:3], np.nan, a[4:]])), ("plan inf", dict(wz=lambda a: np.r_[a[:8], -np.inf, a[9:]])),
  ("speeds nan", dict(vx=lambda a: np.r_[np.nan, a[1:]])),
  ("plan short", dict(wz=lambda a: a[:-1])), ("plan long", dict(wz=lambda a: np.r_[a, 0.0], vx=lambda a: np.r_[a, 20.0])),
  ("plan empty", dict(wz=lambda a: a[:0], vx=lambda a: a[:0])), ("plan not numbers", dict(wz=lambda a: None)),
  ("speed nan", dict(v=float('nan'))), ("speed inf", dict(v=float('inf'))),
]


@pytest.mark.parametrize("name,bad", BAD, ids=[b[0] for b in BAD])
def test_one_bad_frame_leaves_the_action_and_no_memory(name, bad):
  """one frame that is not a number or has the wrong length: the action of that frame is handed on as it is, and every
  later frame is exactly what a smoother that never saw the frames before gives"""
  v = 70 * KPH; ks = wobble(400)
  _, _, ps = run(ks[:200], v=v)
  assert ps.ys is not None and ps.gate == 1.0
  k = bad.get('k', ks[200]); vv = bad.get('v', v)
  wz = bad.get('wz', lambda a: a)(np.full(len(TI), ks[200] * v)); vx = bad.get('vx', lambda a: a)(np.full(len(TI), v))
  out = ps.step(k, wz, vx, TI, vv, False, False, lines())
  assert out == k or (math.isnan(out) and math.isnan(k))
  assert ps.ys is None and ps.e == 0.0 and ps.de == 0.0 and ps.gate == 0.0 and ps.credit == [0.0, 0.0] and ps.seen == [None, None]
  after, es, _ = run(ks[201:], v=v, ps=ps)
  fresh, es2, _ = run(ks[201:], v=v)
  assert np.array_equal(after, fresh) and np.array_equal(es, es2)
  assert np.isfinite(after).all() and np.abs(after - ks[201:]).max() * v * v < 0.5


def test_bad_frames_in_the_control_step():
  """the control step: a frame without a plan, with unreadable lines or with a non-finite action never raises, never
  changes the action of that frame, and the request stays finite"""
  s = H.mk_controls(); cs = s.sm['carState']; cs.vEgo = 70 * KPH; ks = wobble(200)
  for i in range(700):
    if i % 5 == 0:
      j = i // 5; m = model(ks[j], cs.vEgo)
      if j == 60:
        del m.orientationRate
      if j == 70:
        m.orientationRate.z[5] = float('nan')
      if j == 80:
        m.velocity.x = m.velocity.x[:-2]
      if j == 90:
        m.action.desiredCurvature = float('nan')
      if j == 100:
        m.laneLines[1].y[2] = float('nan')
      s.sm['modelV2'] = m; s.sm.logMonoTime['modelV2'] = i
    CC, _ = cd.Controls.state_control(s)
    assert math.isfinite(CC.actuators.curvature)
    j = i // 5
    if j in (60, 70, 80):
      assert s._mf.fallback == ks[j] and s._plan_smoother.ys is None and s._plan_smoother.e == 0.0
    if j == 90:
      assert math.isnan(s._mf.fallback) and s._plan_smoother.ys is None
  cs.vEgo = float('nan')
  s.sm['modelV2'] = model(ks[150], 20.0); s.sm.logMonoTime['modelV2'] = 9999
  mf = s._model_frame(s.sm['modelV2']); cd.Controls._plan_smooth(s, mf, cs, False)
  assert mf.fallback == ks[150] and s._plan_smoother.ys is None


def test_frame_to_frame_change_where_a_gate_opens_or_closes():
  """the part the smoother adds (m/s2) moves by small steps where the tube opens or closes (start, tight lane, unknown
  line, speed ramp, after a hand, after a blinker); a hand or a blinker takes it out in one frame, as the plan window
  under a press, and that step is no larger than the part itself"""
  v = 70 * KPH; v2 = v * v; ks = wobble(900)
  tight = HALF + dh.PLAN_SMOOTH_TIGHT_M[0] - 0.02
  cases = dict(start={}, tight=dict(right=lambda i: tight if 300 <= i < 400 else 1.8), weak=dict(pl=lambda i: 0.2 if 300 <= i < 400 else 0.95),
               hand=dict(hand=lambda i: 300 <= i < 330), turn=dict(turn=lambda i: 300 <= i < 330))
  for name, kw in cases.items():
    out, _, _ = run(ks, v=v, **kw)
    add = (out - ks) * v2; st = np.abs(np.diff(add))
    wob = np.abs(np.diff(ks * v2)).max()
    for i in np.flatnonzero(st > 0.6 * wob):
      assert name in ('hand', 'turn') and i == 299 and add[i + 1] == 0.0, (name, i, st[i])          # only the hand / blinker frame itself
    assert np.abs(add).max() < 0.25 + 0.05                                                          # never more than the wobble it removes
  # the speed ramp: closed below, a share above, no step at either end
  n = 900; vs = np.interp(np.arange(n), [0, 300, 600, 900], [36.0, 56.0, 36.0, 56.0]) * KPH
  ps = dh.PlanSmoother(); add = []
  for i in range(n):
    k = 0.6 / vs[i] ** 2 + 0.25 * math.sin(2 * math.pi * 0.5 * i * DT) / vs[i] ** 2
    add.append((step(ps, k, vs[i]) - k) * vs[i] ** 2)
  add = np.array(add)
  assert np.abs(np.diff(add)).max() < 0.03 and np.abs(add).max() > 0.02
  assert not add[:55].any()                                                                          # below 40 km/h


def test_a_jumping_line_reading_is_held_and_the_allowed_offset_does_not_grow():
  assert dh.PLAN_SMOOTH_JUMP_FRAMES == 40 and dh.PLAN_SMOOTH_JUMP_M == 0.08
  ks = wobble(700); hold = dh.PLAN_SMOOTH_JUMP_FRAMES
  ref, es0, _ = run(ks)
  # one line read 0.40 m closer for 1.5 s, the lane still wide: nothing changes
  out, es, ps = run(ks, right=lambda i: 1.4 if 300 <= i < 330 else 1.8)
  assert np.array_equal(out, ref)
  # a reading that stays: taken after the hold, then the tight lane closes the tube
  tight = HALF + dh.PLAN_SMOOTH_TIGHT_M[0] - 0.02
  out, es, ps = run(ks, right=lambda i: tight if i >= 300 else 1.8)
  assert np.array_equal(out[:300 + hold], ref[:300 + hold]) and np.abs(es[300 + hold + 60:]).max() < 0.005
  # a reading that jumps away is not believed either: the allowed offset does not grow on it
  ps = dh.PlanSmoother()
  for i in range(300):
    step(ps, ks[i], 70 * KPH, right=HALF + 0.45, left=1.8)
  c0 = ps.credit[1]
  for i in range(300, 300 + hold):
    step(ps, ks[i], 70 * KPH, right=HALF + 0.85, left=1.8)
    assert ps.credit[1] <= c0
  for i in range(300 + hold, 460 + hold):
    step(ps, ks[i], 70 * KPH, right=HALF + 0.85, left=1.8)
  assert ps.credit[1] > c0


def test_both_lines_jumping_the_same_way_is_the_car_that_moved_and_nothing_is_held():
  """a push from the side shows as both readings moving the same way with the lane as wide as before: taken at once,
  so a tyre that is now near a line closes the tube without waiting. Anything else that jumps is held as before"""
  ks = wobble(500); v = 70 * KPH; hold = dh.PLAN_SMOOTH_JUMP_FRAMES
  tight = HALF + dh.PLAN_SMOOTH_TIGHT_M[0] - 0.02; push = 1.8 - tight            # the car 0.58 m to the right from frame 300 on
  kw = dict(left=lambda i: 1.8 + push if i >= 300 else 1.8, right=lambda i: tight if i >= 300 else 1.8)
  out, es, ps = run(ks, **kw)
  assert ps.unsure == [0, 0] and ps.gate == 0.0
  dh.PLAN_SMOOTH_JUMP_FRAMES = 0
  at_once, _, _ = run(ks, **kw)
  dh.PLAN_SMOOTH_JUMP_FRAMES = hold
  assert np.array_equal(out, at_once)                                            # exactly as with readings taken at once
  ref, _, _ = run(ks)
  assert np.array_equal(out[:300], ref[:300]) and not np.array_equal(out[300:310], ref[300:310])
  assert np.abs(es[360:]).max() < 0.005 and np.abs((out - ks)[360:]).max() * v * v < 0.02   # closed, the rest taken back
  # the state after one frame of each kind of jump, from the same open tube
  def after(left, right):
    ps = run(ks[:300])[2]
    step(ps, ks[300], v, left=left, right=right)
    return ps.unsure, ps.seen
  wide = pytest.approx(1.8 - HALF)
  assert after(2.1, 1.5) == ([0, 0], [pytest.approx(2.1 - HALF), pytest.approx(1.5 - HALF)])     # the car 0.30 m to the right
  assert after(1.5, 2.1) == ([0, 0], [pytest.approx(1.5 - HALF), pytest.approx(2.1 - HALF)])     # ... to the left
  assert after(1.8 + 0.09, 1.8 - 0.09) == ([0, 0], [pytest.approx(1.89 - HALF), pytest.approx(1.71 - HALF)])
  assert after(2.1, 2.1) == ([1, 1], [wide, wide])                               # the lane 0.60 m wider at once: both held
  assert after(1.5, 1.5) == ([1, 1], [wide, wide])                               # ... narrower: both held
  assert after(2.1, 1.65) == ([1, 1], [wide, wide])                              # the same way, but the width changed by 0.15 m
  assert after(1.9, 1.77) == ([1, 0], [wide, pytest.approx(1.77 - HALF)])        # one line 0.10 m, the other 0.03 m: one held
  assert after(1.4, 1.8) == ([1, 0], [wide, wide])                               # one line alone


def test_the_allowed_offset_ends_at_the_cap_in_a_wide_lane():
  """a lane with far more clearance than the cap on both sides, news that always points to one side: the offset ends
  at PLAN_SMOOTH_MAX_M, not at the clearance above the floor"""
  v = 70 * KPH; v2 = v * v; wide = HALF + 1.2
  for sign in (1.0, -1.0):
    kp = np.zeros(len(TI)); kp[TI >= dh.PLAN_SMOOTH_ACTION_S + 0.1] = sign * 0.3 / v2
    ps = dh.PlanSmoother(); es = []
    for _ in range(900):
      step(ps, 0.0, v, kp=kp, left=wide + ps.e, right=wide - ps.e); es.append(sign * ps.e)
    assert max(ps.credit) == dh.PLAN_SMOOTH_MAX_M
    assert max(es) > 0.8 * dh.PLAN_SMOOTH_MAX_M                              # the cap is what ends it here
    assert max(es) <= dh.PLAN_SMOOTH_MAX_M + dh.PLAN_SMOOTH_BAND_M + 0.01


def test_the_allowed_offset_grows_slowly_and_shrinks_fast():
  """from closed, the allowed offset grows by PLAN_SMOOTH_CREDIT_MPS[0] per second and no faster; when the clearance
  goes it shrinks by PLAN_SMOOTH_CREDIT_MPS[1] per second"""
  assert dh.PLAN_SMOOTH_CREDIT_MPS == (0.05, 0.5)
  dh.PLAN_SMOOTH_JUMP_FRAMES = 0                               # (readings taken at once)
  up, down = dh.PLAN_SMOOTH_CREDIT_MPS; v = 70 * KPH
  ps = dh.PlanSmoother(); cr = []
  for i in range(120):
    step(ps, 0.0, v); cr.append(list(ps.credit))
    assert max(ps.credit) <= min((i + 1) * up * DT, dh.PLAN_SMOOTH_MAX_M) + 1e-12, i
  cr = np.array(cr)
  assert cr[19] == pytest.approx([up, up], abs=1e-9)                                       # 5 cm after the first second
  assert np.array_equal(cr[-1], [dh.PLAN_SMOOTH_MAX_M] * 2) and (cr[58] < dh.PLAN_SMOOTH_MAX_M).all()
  # the right side loses its clearance above the floor: 15 cm are gone in 0.3 s, one step of 2.5 cm per frame
  for i in range(8):
    c0 = ps.credit[1]
    step(ps, 0.0, v, right=HALF + dh.PLAN_SMOOTH_FLOOR_M + 0.05)
    assert ps.credit[1] == pytest.approx(max(c0 - down * DT, 0.05), abs=1e-12) and ps.credit[0] == dh.PLAN_SMOOTH_MAX_M
  assert ps.credit[1] == pytest.approx(0.05, abs=1e-12)


def test_clearance_is_read_at_the_car_and_along_the_plan():
  """a line that comes closer ahead, or a plan that goes toward a line, counts before the car is there: the smallest
  clearance up to PLAN_SMOOTH_PREVIEW_S[-1] along the plan is what the tube works with"""
  v = 70 * KPH; flat = np.zeros(len(XS)); far = np.full(len(XS), 1.8)
  near = HALF + dh.PLAN_SMOOTH_FLOOR_M - 0.05                  # below the floor
  closing = np.interp(XS, [0.0, 1.0 * v, 2.0 * v], [1.8, 1.8, near])       # 1.8 m at the car, below the floor from 2 s on
  (l_at, l_low, l_ok), (r_at, r_low, r_ok) = dh.PlanSmoother.clearance((XS, -far, XS, closing, XS, flat, 0.95, 0.95), v)
  assert l_ok and r_ok and l_at == pytest.approx(1.8 - HALF) and l_low == pytest.approx(1.8 - HALF)
  assert r_at == pytest.approx(1.8 - HALF) and r_low == pytest.approx(near - HALF, abs=0.01)
  # the same on the left, by the plan going 0.5 m to the left within 2 s
  plan = np.interp(XS, [0.0, 1.0 * v, 2.0 * v], [0.0, 0.0, -0.5])
  (l_at, l_low, _), (r_at, r_low, _) = dh.PlanSmoother.clearance((XS, -far, XS, far, XS, plan, 0.95, 0.95), v)
  assert l_at == pytest.approx(1.8 - HALF) and l_low == pytest.approx(1.3 - HALF, abs=0.01) and r_low == pytest.approx(1.8 - HALF)
  # beyond the last preview time nothing counts
  late = np.interp(XS, [0.0, (dh.PLAN_SMOOTH_PREVIEW_S[-1] + 0.5) * v, (dh.PLAN_SMOOTH_PREVIEW_S[-1] + 1.5) * v], [1.8, 1.8, near])
  assert dh.PlanSmoother.clearance((XS, -far, XS, late, XS, flat, 0.95, 0.95), v)[1][1] == pytest.approx(1.8 - HALF)
  # the tube. A side that falls below the floor ahead: closed, the action is the model's
  ks = wobble(400)
  ps = dh.PlanSmoother()
  out = [ps.step(k, np.full(len(TI), k * v), np.full(len(TI), v), TI, v, False, False, (XS, -far, XS, closing, XS, flat, 0.95, 0.95)) for k in ks]
  assert np.array_equal(out, ks) and ps.gate == 0.0 and ps.credit[1] == 0.0 and ps.e == 0.0
  # a side with 10 cm above the floor ahead: news that always points to it gets those 10 cm, not the cap
  ahead = np.interp(XS, [0.0, 1.0 * v, 2.0 * v], [1.8, 1.8, HALF + dh.PLAN_SMOOTH_FLOOR_M + 0.10])
  kp = np.zeros(len(TI)); kp[TI >= dh.PLAN_SMOOTH_ACTION_S + 0.1] = 0.3 / (v * v)
  ps = dh.PlanSmoother(); es = []
  for _ in range(900):
    ps.step(0.0, kp * v, np.full(len(TI), v), TI, v, False, False, (XS, -(far + ps.e), XS, ahead - ps.e, XS, flat, 0.95, 0.95)); es.append(ps.e)
  assert ps.gate > 0.5 and ps.credit[0] == dh.PLAN_SMOOTH_MAX_M and max(es) > 0.05
  assert max(es) <= 0.10 + dh.PLAN_SMOOTH_BAND_M + 0.01


def car_place(n, v, push):
  """the car's place (m, + right) under a sideways push of the control (m/s2 per frame, + right) and the network's
  answer to it, as PlanSmoother counts them -> the answer as an action (1/m) per frame"""
  c = float(np.interp(v * 3.6, *dh.PLAN_SMOOTH_MODEL_C)) * v
  x = dx = 0.0; ks = []
  for i in range(n):
    ks.append(-(dh.PLAN_SMOOTH_MODEL_S * x + c * dx) / (v * v))
    dx += DT * (push[i] - dh.PLAN_SMOOTH_MODEL_S * x - c * dx); x += DT * dx
  return np.array(ks)


@pytest.mark.parametrize("sign", [1.0, -1.0])
def test_the_networks_answer_to_what_the_control_added_goes_round_the_low_pass(sign):
  """the control pushes the car aside (lane terms: `added`), the network answers by steering back. That answer is no
  replanning wobble: the smoother hands it on as it comes, where a plain low-pass holds part of it back"""
  assert dh.PLAN_SMOOTH_ANSWER == 1.0
  v = 70 * KPH; v2 = v * v; n = 300
  push = np.where((np.arange(n) >= 100) & (np.arange(n) < 160), sign * 0.4, 0.0)       # 3 s of 0.4 m/s2 to one side
  ks = car_place(n, v, push)
  assert np.abs(ks).max() * v2 > 0.2                                                        # the answer is no small thing

  def go():
    ps = dh.PlanSmoother(); out = []
    for i in range(n):
      out.append(ps.step(ks[i], np.full(len(TI), ks[i] * v), np.full(len(TI), v), TI, v, False, False, lines(), push[i] / v2))
    return np.array(out), ps
  out, ps = go()
  assert np.abs(out - ks).max() * v2 < 1e-9 and abs(ps.e) < 1e-9                             # handed on as it comes
  assert sign * ps.te > 0.0                                                                 # the place it counted is the side of the push
  dh.PLAN_SMOOTH_ANSWER = 0.0
  plain, _ = go()
  assert np.abs(plain - ks).max() * v2 > 0.01                                               # the plain low-pass holds it back
  late = sign * (plain - ks)[100:160] * v2
  assert late.max() > 0.01 and late.min() > -1e-9                                           # ... on the side of the push, so the car goes further


def test_the_control_step_hands_over_what_it_added_to_the_last_action():
  """`added` of a model frame is the request as it stands minus the action the frame before handed on; nothing after a
  frame whose action was not a number, and nothing on the first frame"""
  s = H.mk_controls(); cs = s.sm['carState']; cs.vEgo = 70 * KPH; ks = wobble(60); seen = []
  orig = dh.PlanSmoother.step

  def spy(self, *a):
    out = orig(self, *a)
    seen.append((a[8], float(s.desired_curvature), out))
    return out
  dh.PlanSmoother.step = spy
  try:
    for i in range(300):
      if i % 5 == 0:
        j = i // 5; m = model(ks[j], cs.vEgo, left=1.5, right=2.1)                 # off the lane centre: the lane terms add something
        if j == 30:
          m.action.desiredCurvature = float('nan')
        s.sm['modelV2'] = m; s.sm.logMonoTime['modelV2'] = i
      cd.Controls.state_control(s)
  finally:
    dh.PlanSmoother.step = orig
  assert len(seen) == 60 and seen[0][0] == 0.0
  some = 0
  for j in range(1, 60):
    added, request, _ = seen[j]
    if j in (30, 31):
      assert added == 0.0 or j == 30, j                        # the frame after the bad one starts without a last action
      continue
    assert added == request - seen[j - 1][2], j
    some += added != 0.0
  assert seen[31][0] == 0.0 and math.isnan(seen[30][2]) and some > 40


@pytest.mark.parametrize("side", [0, 1])
def test_a_weak_line_on_either_side_stops_the_smoothing_and_leaves_the_offset_to_die_out(side):
  """an offset is in use when a line turns weak (either line, the offset toward it or away from it): the smoothing
  stops and nothing pushes the offset back - once the weight is 0 the action is the model's, and the offset dies out
  by the model's own answer. The allowed offset on the weak side shrinks to what is in use"""
  v = 70 * KPH; weak = dh.PLAN_SMOOTH_LINE_PROB - 0.01; k = 0.8 / (v * v)                   # a steady bend: nothing to smooth
  c = float(np.interp(70.0, *dh.PLAN_SMOOTH_MODEL_C)) * v
  for sign in (1.0, -1.0):
    ps = dh.PlanSmoother(); out = []; es = []; x, dx = 0.06, 0.0
    for i in range(480):
      if i == 400:
        assert ps.gate == 1.0 and ps.credit == [dh.PLAN_SMOOTH_MAX_M] * 2
        ps.e, ps.de = sign * 0.06, 0.0                                                      # 6 cm beside the path, well inside the tube
      pr = {} if i < 400 else dict(pl=weak) if side == 0 else dict(pr=weak)
      out.append(step(ps, k, v, **pr)); es.append(sign * ps.e)
      if i >= 400:
        in_use = max(-ps.e if side == 0 else ps.e, 0.0)
        assert ps.credit[side] <= max(dh.PLAN_SMOOTH_MAX_M - (i - 399) * dh.PLAN_SMOOTH_CREDIT_MPS[1] * DT + 1e-9, in_use + 0.002), i
        assert ps.credit[1 - side] == dh.PLAN_SMOOTH_MAX_M
        dx += DT * (-dh.PLAN_SMOOTH_MODEL_S * x - c * dx); x += DT * dx                     # the model's answer alone
        assert es[-1] == pytest.approx(x, abs=1e-12), i
    assert ps.gate == 0.0 and out == [k] * 480                                              # the model's action all the way, nothing taken back
    assert 0.5 * 0.06 < es[420] < 0.06


def test_module_text():
  root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
  for rel in ('openpilot/selfdrive/controls/controlsd.py', 'openpilot/selfdrive/controls/lib/drive_helpers.py', 'phase_tests/test_phase323.py'):
    with open(os.path.join(root, rel)) as f:
      src = f.read()
    ast.parse(src)
    i = 0
    while True:
      i = src.find('Phase 323', i + 1)
      if i < 0:
        break
      part = src[max(i - 200, 0):i + 3000]
      assert ('/ho' + 'me/') not in part and ('/t' + 'mp') not in part and ('scr' + 'atch') not in part
