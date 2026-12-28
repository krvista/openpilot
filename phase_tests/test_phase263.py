"""Phase 263 (report 252): the hand-lane gap of Phase 115 on the bus angle itself, and only while a hand opposes.

controlsd takes the part of the raw request beyond the allowed gap; the wire took it off an angle that is already limited, so
the bus stood ON the wheel at full gain in a bend with nobody on the wheel. The car controller's last step puts back what
was too much (HAND_LANE_GAP_ON_WIRE) and opens the gap while nobody pushes against the request (HAND_LANE_GAP_RELIEF).
Pinned here: the field and its producer; the kills; the state the chain does not see; on every strict frame of fuzzed
drives gain and gain x |bus - wheel| (both angle frames) at most the build's; the panda window; a shock of 1-4 frames; a
hand that opposes keeps the build's message; blinkers, rain and the Phase 106 press fade; the pre-turn add stays off; the
wait of Phases 228-233 without the touch sensor; the table of the bench tool."""
import inspect
import math
import os
import re
import types

import numpy as np
import pytest

import openpilot.selfdrive.controls.controlsd as cd
from phase_tests import test_phase115 as t115
from phase_tests import test_phase217 as t217
from phase_tests.harness import Sim, ccmod

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
P = ccmod.CarControllerParams
TELEMETRY = ("gain_log", "hand_log", "gw_flags", "gw_relay")   # (written after the message; the relay test reads the angle sent)
OFF = dict(HAND_LANE_GAP_ON_WIRE=False, HAND_LANE_GAP_RELIEF=False)
switches = t115.switches


@pytest.fixture
def car(monkeypatch):
  def setp(**kw):
    for k, v in kw.items():
      monkeypatch.setattr(P, k, v)
  return setp


def _run(rows, **kw):
  """the drive through the real car controller; per frame act, bus, gain, press, the shift, the opened part"""
  keep = {k: getattr(P, k) for k in kw}
  for k, v in kw.items():
    setattr(P, k, v)
  try:
    s, out, press, exist = Sim(), [], 0, False
    for x in rows:
      press = press + 1 if abs(x['tq']) > 350.0 else 0
      wip = bool(x.get('wiper', False))
      s.step(v=x['v'] / 3.6, tq=x['tq'], wheel=x['wheel'], cmd=x['cmd'], mdps_angle_2=x['wheel'] + x.get('b', 0.0),
             lat_active=x.get('lat', True), cruise_enabled=True, lane_prob_min=x.get('lm', 0.3), pressed=press >= 5,
             blinker=bool(x.get('blinker', False)), wiper=wip, wiper_mode=(2 if wip else None), tx_rejected=bool(x.get('rej', False)),
             press_fade_deg=x.get('fade', 0.0), hand_gap_cdeg=x.get('gap', 0), corner_ahead_add_deg=x.get('add', 0.0))
      m = s.lkas_alt(); act = int(m['LKAS_ANGLE_ACTIVE']) == 2
      exist |= any(hasattr(s.cc, k) for k in ccmod._P263_HLG)
      out.append((act, float(m['ADAS_StrAnglReqVal']), float(m['ADAS_ACIAnglTqRedcGainVal']) if act else 0.0,
                  press >= 5 or bool(s.cc.driver_pressed), int(getattr(s.cc, 'hlg_c', 0)), float(getattr(s.cc, 'hlg_open', 0.0))))
    s.exist = exist
    return np.array(out, float), s
  finally:
    for k, v in keep.items():
      setattr(P, k, v)


def _strict(rows, a):
  return (a[:, 3] > 0) | (np.abs([x['tq'] for x in rows]) >= 180.0)


def _pair(rows, **kw):
  """with the step, without it: what holds on every drive is asserted here"""
  a, sa = _run(rows, **kw)
  b, sb = _run(rows, **OFF)
  w = np.array([x['wheel'] for x in rows]); w2 = w + np.array([x.get('b', 0.0) for x in rows])
  st = _strict(rows, a) | _strict(rows, b)
  assert np.array_equal(a[:, 0], b[:, 0])
  assert np.all(a[:, 2] <= b[:, 2] + 1e-9)                                     # the gain: on no frame above
  for wh in (w, w2):
    fa, fb = a[:, 2] * np.abs(a[:, 1] - wh), b[:, 2] * np.abs(b[:, 1] - wh)
    assert np.all(fa[st] <= fb[st] + 1e-9), np.flatnonzero(st & (fa > fb + 1e-9))[:5]
  z = a[:, 4] == 0
  assert np.array_equal(a[z, 1], b[z, 1])
  ka, kb = ({k: repr(v) for k, v in vars(s.cc).items() if k not in ccmod._P263_HLG and k not in TELEMETRY
             and isinstance(v, (bool, int, float, str, tuple, type(None)))} for s in (sa, sb))
  assert ka == kb                                                              # nothing before the step reads it
  assert not sb.exist                                                          # the kill leaves no attribute at all
  ok = (a[1:, 0] > 0) & (a[:-1, 0] > 0) & ~np.array([bool(x.get('rej', False)) for x in rows[1:]])   # (an echo: the panda is at the wheel)
  da, db = np.abs(np.diff(np.round(a[:, 1] * 10))), np.abs(np.diff(np.round(b[:, 1] * 10)))
  d = np.array([sa.cc._press_floor_window(x['v'] / 3.6)[0] for x in rows[1:]])
  assert np.all(da[ok] <= np.maximum(d, db)[ok])                               # the panda window
  return a, b, st, sa


def _gapped(rows, seed):
  """a hand-lane gap that comes and goes at any time, with the fade controlsd would send for it"""
  r = np.random.RandomState(3000 + seed)
  gap = np.repeat(r.choice([0.0, 2.0, 2.0, 5.0, 12.0], 30), 70)
  add = np.repeat(r.choice([0.0, 0.0, 1.5, -1.5], 30), 70)
  out = []
  for k, x in enumerate(rows):
    j = k % len(gap)
    d = x['cmd'] - x['wheel']
    f = math.copysign(max(abs(d) - gap[j], 0.0), d) if gap[j] else 0.0
    out.append(dict(x, gap=int(gap[j] * 100), fade=f, add=float(add[j])))
  return out


def _bend(n=700, at=250, v=32.0, tq=lambda k: 0.0, wheel=lambda k: -10.0, rate=0.3, start=-12.0, **kw):
  """the slip road: the wheel stands at -10 deg, the request runs away to the right, the gap stays 2 deg"""
  rows = []
  for k in range(n):
    cmd = start - max(k - at, 0) * rate
    w = float(wheel(k))
    d = cmd - w
    g = 2.0 if k >= at else 0.0
    rows.append(dict(v=v, tq=float(tq(k)), wheel=w, cmd=cmd, b=0.2, gap=int(g * 100),
                     fade=math.copysign(max(abs(d) - g, 0.0), d) if g else 0.0, **{c: (f(k) if callable(f) else f) for c, f in kw.items()}))
  return rows


def test_shipped_values():
  assert (P.HAND_LANE_GAP_ON_WIRE, P.HAND_LANE_GAP_RELIEF, cd.HAND_LANE_GAP_SEND, cd.PREVIEW_QUIET_NO_HOD) == (True,) * 4
  assert P.HAND_LANE_GAP_STRICT_NM == P.RAW_PRESS_NM == 180.0
  assert (P.HAND_LANE_GAP_RELIEF_NM, P.HAND_LANE_GAP_TQ_CLIP, P.HAND_LANE_GAP_TQ_ALPHA) == (60.0, 150.0, 0.1)
  assert (P.HAND_LANE_GAP_OPEN_DPS, P.HAND_LANE_GAP_CLOSE_DPS, P.HAND_LANE_GAP_OPEN_MAX) == (30.0, 100.0, cd.HAND_LANE_GAP_RELEASE_DEG)
  assert (P.HAND_LANE_GAP_SHOCK_FRAMES, P.HAND_LANE_GAP_BLINKER_FRAMES) == (4, 25)
  assert (cd.HAND_LANE_GAP_TQ, cd.HAND_LANE_GAP_OFF_TQ, cd.HAND_LANE_GAP_MIN_DEG) == (120.0, 80.0, 2.0)   # Phase 115's own: as before


# ---- controlsd ---------------------------------------------------------------------------------------------------------------

def test_the_message_field():
  from openpilot.cereal import custom
  from opendbc.car import structs
  assert custom.CarControlSP.schema.fields["handGapCdeg"].proto.ordinal.explicit == 27
  n0 = len(custom.CarControlSP.new_message().to_bytes())
  assert len(custom.CarControlSP.new_message(handGapCdeg=65535).to_bytes()) == n0                      # no byte more
  assert custom.CarControlSP.new_message().handGapCdeg == 0 == structs.CarControlSP().handGapCdeg


def test_controlsd_sends_the_gap_beside_the_unchanged_fade(switches, monkeypatch):
  gaps = []
  step = cd.Controls.state_control
  def rec(s):
    r = step(s)
    gaps.append(getattr(s, "hand_gap_deg", 0.0))
    return r
  monkeypatch.setattr(cd.Controls, "state_control", rec)
  on = t115.drive(True, **t115.HELD); g_on = gaps[:]; gaps.clear()
  monkeypatch.setattr(cd, "HAND_LANE_GAP_SEND", False)
  off = t115.drive(True, **t115.HELD)
  assert on == off and not any(gaps)                                                     # the request, the fade; no attribute
  bound = [k for k, r in enumerate(on) if r[2] != 0.0]
  assert len(bound) > 300
  for k in bound:                                                                                      # fade + gap = the whole distance
    assert abs(on[k][2]) + g_on[k] == pytest.approx(abs(on[k][1] - on[k][3]), abs=1e-6)
  assert min(g_on[k] for k in bound) == pytest.approx(cd.HAND_LANE_GAP_MIN_DEG, abs=1e-6)
  assert g_on[100] == 0.0


def test_the_gap_is_not_sent_with_a_press_fade_and_the_values_that_go_out():
  src = inspect.getsource(cd.Controls.state_control)
  assert 'self._hand_gap_allowed(CS) if (self._hlg_cap is not None and getattr(self, "_press_x", 0.0) == 0.0) else 0.0' in src
  ext = open(os.path.join(ROOT, "openpilot/sunnypilot/selfdrive/controls/controlsd_ext.py"), encoding="utf-8").read()
  assert "CC_SP.handGapCdeg = max(1, min(int(round(hg * 100.0)), 65535))" in ext


def test_the_preview_wait_reads_no_touch_sensor():
  s = types.SimpleNamespace(_preview_quiet=200, _hand_quiet=0, _rain_w_lane=0.0)
  cs = types.SimpleNamespace(canValid=True, steeringPressed=False, steeringTorque=0.0)
  assert not cd._quiet_preview(s, cs, 18.0)                                    # the kill: the learning freeze's count
  s._hand_quiet_tq = 200
  assert cd._quiet_preview(s, cs, 18.0)
  s._hand_quiet_tq = 99
  assert not cd._quiet_preview(s, cs, 18.0)


@pytest.mark.parametrize("on", [True, False])
def test_the_count_of_the_preview_wait(monkeypatch, on):
  from phase_tests import test_noncontrol_controlsd_state as H
  monkeypatch.setattr(cd, "PREVIEW_QUIET_NO_HOD", on)
  s = H.mk_controls(); s.VM = t115._VM(); cs = s.sm['carState']; cs.vEgo = 15.0; cs.canValid = True
  box = {}
  s.get_hand_flags = lambda sm: box['f']
  for i in range(400):
    if i % 5 == 0:
      s.sm['modelV2'] = t115.ctl_model(0.0, prob=0.9); s.sm.logMonoTime['modelV2'] = i + 1
    box['f'] = cd.HAND_HOD if i < 250 else (cd.HAND_ON if i < 260 else 0)
    cs.steeringTorque = 0.0
    cd.Controls.state_control(s)
    if i == 240:
      assert s._hand_quiet == 0 and s._preview_quiet == (100 if on else 0) and hasattr(s, "_hand_quiet_tq") == on
    if i == 259:
      assert s._preview_quiet == 0                                             # a hand by torque counts in both
  assert s._hand_quiet == 140 and s._preview_quiet == 100


# ---- the car side: the bend ----------------------------------------------------------------------------------------------------

def test_the_bus_no_longer_stands_on_the_wheel():
  rows = _bend(420)
  a, b, st, _ = _pair(rows)
  assert not st.any()
  assert np.abs(b[380:, 1] + 10.0).max() < 1.1 and b[380:, 2].min() > 0.8      # the build: on the wheel at full gain
  assert a[400, 1] < -30.0 and np.array_equal(a[:, 2], b[:, 2])                 # now it follows the request, the gain is the build's
  assert np.all(a[:, 1] >= np.array([x['cmd'] for x in rows]) - 0.35)           # never past it (and STEERING_ANGLE_2's rounding)


def test_each_part_alone():
  rows = _bend(420)
  a, _, _, _ = _pair(rows, HAND_LANE_GAP_RELIEF=False)
  assert np.abs(a[300:, 1] + 10.0).max() == pytest.approx(2.0, abs=0.25) and np.abs(a[350:, 1] + 10.0).min() > 1.7   # the allowed gap
  r, _, _, _ = _pair(rows, HAND_LANE_GAP_ON_WIRE=False)
  assert r[400, 1] < -20.0                                                     # the gap opens at 30 deg/s
  k = _run(rows, **OFF)[0]
  z = _run([dict(x, gap=0) for x in rows])[0]
  assert np.array_equal(k, z)                                                  # no field (an old log): the build


def test_the_pre_turn_add_the_fade_had_off_stays_off():
  a, _, _, _ = _pair(_bend(420, add=-1.5))
  n, _, _, _ = _pair(_bend(420))
  assert np.all(a[380:, 1] >= n[380:, 1] + 1.2)


# ---- shocks and hands --------------------------------------------------------------------------------------------------------------

@pytest.mark.parametrize("nm", [130.0, -130.0, 200.0, -200.0, 400.0, -400.0, 700.0, -700.0])
@pytest.mark.parametrize("n", [1, 2, 3, 4])
def test_a_road_shock_costs_the_gain_on_its_own_frames_only(nm, n):
  rows = _bend(480, tq=lambda k: nm if 380 <= k < 380 + n else 0.0)
  a, b, st, s = _pair(rows)
  assert a[379, 1] < -25.0
  lag = 40
  assert np.all(a[380:380 + lag, 1] < -24.0)                                   # the angle stays out in the bend
  if not (a[380:400, 3] > 0).any():
    assert np.array_equal(a[380 + n:, 2], b[380 + n:, 2])                      # and the gain is back on the next frame
  if abs(nm) >= 180.0:
    assert a[380:380 + n, 2].max() <= 0.12


@pytest.mark.usefixtures("before_phase319")   # (Phase 319, later: reads the message gain as the chain's last gain)
@pytest.mark.parametrize("nm", [80.0, 100.0, 150.0, 170.0, 200.0, 300.0, 500.0])
def test_a_hand_that_opposes_gets_the_build(nm):
  rows = _bend(560, tq=lambda k: nm if k >= 380 else 0.0)                      # the request goes right (-), the hand pushes left (+)
  a, b, st, s = _pair(rows)
  assert a[379, 1] < -25.0
  assert np.array_equal(a[460:, 1:3], b[460:, 1:3])                            # soon the build's message itself
  w = np.array([x['wheel'] for x in rows])
  dist = np.abs(a[380:, 1] - w[380:])
  first = np.flatnonzero(np.diff(dist) < 0)
  assert len(first) and np.all(np.diff(dist)[first[0] + 1:] <= 0.31)           # once it goes back, it goes back
  # from the start, before anything has opened
  a, b, st, s = _pair(_bend(560, tq=lambda k: nm if k >= 200 else 0.0))
  assert np.array_equal(a[300:, 1:3], b[300:, 1:3])


def test_the_hand_that_started_the_gap_opposes_from_the_first_frame():
  """the smoothing starts at the torque of the frame the gap comes, not at 0: no angle and no force beyond the build's in
  the first frames of the hand that started it; a road shock on that frame costs 9 frames at most"""
  for nm in (80.0, 120.0, 170.0):
    a, b, _, _ = _pair(_bend(420, start=-22.0, tq=lambda k, nm=nm: nm if k >= 249 else 0.0))
    assert not a[:, 4].any() and np.array_equal(a[:, 1:3], b[:, 1:3])
  z = _pair(_bend(420, start=-22.0))[0]
  a, b, _, _ = _pair(_bend(420, start=-22.0, tq=lambda k: 170.0 if k == 250 else 0.0))
  f0, f1 = (int(np.flatnonzero(x[:, 4])[0]) for x in (z, a))
  assert 0 < f1 - f0 <= 10 and a[400, 1] < -30.0


@pytest.mark.parametrize("nm,decided", [(80.0, 14), (110.0, 9), (150.0, 6)])
@pytest.mark.parametrize("v", [32.0, 72.0])
def test_how_long_the_way_back_takes(v, nm, decided):
  """the decision takes 0.05-0.14 s, after it the shift comes off at the panda's rate (about 1.2 deg a frame at 30 km/h, 0.2 at 72)"""
  a, b, _, s = _pair(_bend(520, v=v, tq=lambda k: nm if k >= 330 else 0.0))
  d = np.abs(np.round((a[:, 1] - b[:, 1]) * 10))
  assert d[329] > 50
  turn = int(np.flatnonzero(np.diff(d[330:]) < -1)[0]) + 1
  assert turn <= decided + 1
  step = s.cc._press_floor_window(v / 3.6)[0]
  assert not d[330 + turn + int(math.ceil(d[330 + turn - 1] / step)) + 2:].any()


def test_the_published_shift_leaves_it_out_and_the_field_alone_leaves_a_blinker_register_only():
  """carStateSP.mdpsZeroBusDeg (lagd takes the request plus it as the angle sent) has no part of the fade nor of this shift"""
  rows = _bend(420)
  s, k = Sim(), Sim()
  for x in rows:
    for q, g in ((s, x['gap']), (k, 0)):
      q.step(v=x['v'] / 3.6, tq=0.0, wheel=x['wheel'], cmd=x['cmd'], mdps_angle_2=x['wheel'] + 0.2, lat_active=True, cruise_enabled=True,
             lane_prob_min=0.3, press_fade_deg=x['fade'], hand_gap_cdeg=g)
    assert s.cc.mdps_zero_bus_deg() == k.cc.mdps_zero_bus_deg()
  assert s.cc.hlg_c < -100
  a, sa = _run([dict(x, gap=0, blinker=i > 400) for i, x in enumerate(rows)])
  b, _ = _run([dict(x, blinker=i > 400) for i, x in enumerate(rows)], **OFF)
  assert np.array_equal(a, b) and {k for k in ccmod._P263_HLG if hasattr(sa.cc, k)} == {"hlg_blink"}


def test_a_hand_that_helps_or_a_light_one_keeps_the_bend():
  for nm in (-150.0, -80.0, 50.0):
    a, b, st, _ = _pair(_bend(420, tq=lambda k, nm=nm: nm if k >= 300 else 0.0))
    assert a[400, 1] < -30.0 and np.abs(b[400, 1] + 10.0) < 1.2


@pytest.mark.usefixtures("before_phase319")   # (Phase 319, later: reads the message gain as the chain's last gain)
@pytest.mark.parametrize("seed,kw", [(s, {}) for s in range(10)] + [(20, dict(rain=True)), (21, dict(big=True)), (22, dict(v=105.0)), (23, dict(v=35.0)), (24, dict(v=35.0))])
def test_no_strict_frame_is_above_the_build(seed, kw):
  for part in ({}, dict(HAND_LANE_GAP_RELIEF=False), dict(HAND_LANE_GAP_ON_WIRE=False)):
    a, b, st, s = _pair(_gapped(t217.fuzz(seed, **kw), seed), **part)


def test_the_fuzzed_drives_have_shifts_and_hands_on_them():
  n = hands = 0
  for seed in range(6):
    rows = _gapped(t217.fuzz(seed, v=35.0), seed)
    a, _, st, _ = _pair(rows)
    n += int((a[:, 4] != 0).sum()); hands += int((st & (np.r_[0.0, a[:-1, 4]] != 0)).sum())
  assert n > 400 and hands > 20


# ---- where it does not act ----------------------------------------------------------------------------------------------------------

def test_blinker_rain_passive_and_a_rejected_echo():
  a, b, _, _ = _pair(_bend(520, blinker=lambda k: 300 <= k < 360))
  t = a[:, 4] != 0
  assert t[299] and not t[325:360].any() and not t[360:384].any() and t[395]    # off in it and 25 frames after it
  a, b, _, s = _pair(_bend(1100, at=900, wiper=True))                            # (rain mode is on after 5 s of wiping)
  assert s.cc.rain_active and not a[:, 4].any()
  rows = _bend(480)
  for k in range(400, 410):
    rows[k]['lat'] = False
  rows[440]['rej'] = True
  a, b, _, _ = _pair(rows)
  assert a[399, 4] < 0 and np.array_equal(a[400:411, :3], b[400:411, :3]) and np.array_equal(a[440, :3], b[440, :3])


def test_no_state_is_left():
  rows = _bend(420) + [dict(x, gap=0, fade=0.0, wheel=-10.0, cmd=-10.0) for x in _bend(200)]
  a, b, _, s = _pair(rows)
  assert not any(hasattr(s.cc, k) for k in ccmod._P263_HLG) and np.array_equal(a[-100:, :3], b[-100:, :3])


def test_the_step_is_the_last_one_and_not_in_a_clone():
  src = inspect.getsource(ccmod.CarController.create_canfd_msgs)
  assert src.count("self._hand_lane_gap_wire(") == 1
  at = [src.index(x) for x in ("self._avoid_first_off_wire(", "self._hand_lane_gap_wire(", "# Phase 205 (log only, card.py", "create_steering_messages(")]
  assert at == sorted(at)
  code = inspect.getsource(ccmod.CarController._hand_lane_gap_wire).split('"""')[2]
  assert not re.search(r"hod", code, re.I)


# ---- the bench table --------------------------------------------------------------------------------------------------------------------

def test_the_bench_table():
  from tools.i6nv3_bench import first_drive_checks as fd
  n = 1000
  d = dict(T=np.arange(n) * 0.01, v=np.full(n, 40.0), lat=np.ones(n, bool), pressed=np.zeros(n, bool), lb=np.zeros(n, bool), rb=np.zeros(n, bool),
           ang=np.zeros(n), cc_used=np.full(n, 10.0), tq_s=np.zeros(n), cc_fade=np.zeros(n), hand_flags=np.zeros(n, int),
           tx_step_angle=np.full(n, 10.0), tx_step_gain=np.ones(n), tx_step_active=np.full(n, 2), hod=np.zeros(n, int))
  for s, e, tq in ((100, 200, 0.0), (300, 350, -150.0), (500, 520, 0.0)):
    d['cc_fade'][s:e] = 8.0; d['tx_step_angle'][s:e] = 2.0; d['tq_s'][s:e] = tq
  d['pressed'][500:520] = True                                                 # a press: not counted
  h = fd.p263_drive(d)
  assert (h['n'], h['n_opposed'], h['n_free']) == (2, 1, 1)
  assert (h['opposed_s'], h['free_s']) == (pytest.approx(0.5), pytest.approx(1.0)) and h['free_deg_s'] == pytest.approx(8.0)
  assert [(round(x['t'], 2), x['opposed']) for x in h['events']] == [(1.0, False), (3.0, True)]
  assert fd.p263_drive({k: v for k, v in d.items() if k != 'cc_fade'}) is None


def test_docs():
  rd = lambda p: open(os.path.join(ROOT, p), encoding="utf-8").read()  # noqa: E731
  rules = rd("tools/i6nv3_bench/STEERING_RULES.md")
  for name in ("HAND_LANE_GAP_ON_WIRE", "HAND_LANE_GAP_RELIEF", "HAND_LANE_GAP_SEND", "PREVIEW_QUIET_NO_HOD"):
    assert f"`{name} = False`" in rules
  assert "handGapCdeg" in rules and "Phase 263" in rd("CHANGELOG.md")[:2500]
  assert "§252 Phase 263" in rd("tools/i6nv3_bench/ROUTE8_REPORT.md")
