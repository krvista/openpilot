"""Phase 143 (12-10, t192): owner report "wiper in AUTO, not moving -> the droplet turns off; the droplet is too small".

  rain-1  rain LATCH on CCNC_WIPER FRONT_WIPER_ON (no switch-position signal exists on the device buses): once active, rain
          mode holds until the bit has been not-ON for RAIN_LATCH_HOLD_FRAMES (600 s); a WIPER_STALK_PULSE (mist) re-arms
          it while active; a lost message still ends it after 60 s; 5 s on-debounce unchanged. Kill: RAIN_LATCH = False.
  rain-2  carstate wiper_mist_pulse (bit 6 over every frame of the drain), card / CarStateSP.rainActive (@16)
  ui-7    the mici droplet: 2.5x larger, outlined, full opacity once the 3 s on-blend is over, drawn while rainActive,
          independent of the wheel icon's fade, in the bottom-right corner clear of the other HUD elements, hidden while
          the blind-spot indicator or the eGPU model icon (same corner) is up
  ext-14  route_extract v14: wiper_b18, wiper_cnt, rain_w, rain_act

Phase 145 (report §173/§174): the bit is the AUTO switch POSITION, so RAIN_LATCH is OFF by default (the switch-based
Phase 37a rule; test_phase145). The latch tests below switch it on (fixture `latch`) and keep checking the latch itself.
"""
import math
import os
import types
from unittest.mock import MagicMock

import numpy as np
import pytest

from phase_tests.harness import Sim, make_cp, run_signal
from opendbc.can import CANPacker
from opendbc.car import DT_CTRL, structs, Bus
from opendbc.car.hyundai.carcontroller import CarController
from opendbc.car.hyundai.carstate import CarState
from opendbc.car.hyundai.values import DBC, CarControllerParams as P

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
KPH = 1 / 3.6


def src(rel):
  with open(os.path.join(ROOT, rel), encoding="utf-8") as f:
    return f.read()


# ====================================================================== rain-1: the latch (real CarController._update_rain)
@pytest.fixture
def latch(monkeypatch):
  monkeypatch.setattr(P, "RAIN_LATCH", True)


def _state():
  return types.SimpleNamespace(wiper_on_frames=0, wiper_off_frames=0, wiper_stale_frames=0, rain_active=False, rain_w=0.0)


def _drive(seq, st=None):
  """seq: iterable of (front_on, stale, mist) per 100 Hz frame -> (rain_active list, rain_w list, state)"""
  st = st or _state()
  cs = types.SimpleNamespace()
  act, w = [], []
  for on, stale, mist in seq:
    cs.wiper_front_on, cs.wiper_stale, cs.wiper_mist_pulse = bool(on), bool(stale), bool(mist)
    CarController._update_rain(st, cs)
    act.append(st.rain_active); w.append(st.rain_w)
  return act, w, st


def _old_reference(seq):
  """the Phase 37a logic verbatim (HEAD ad26fc5b7 carcontroller): the kill switch must reproduce it exactly"""
  on_f = off_f = 0; active = False; rw = 0.0; out = []
  for on, stale, _mist in seq:
    wiper_on = bool(on) and not bool(stale)
    if wiper_on:
      on_f = min(on_f + 1, 10**6); off_f = 0
    else:
      off_f = min(off_f + 1, 10**6); on_f = 0
    if on_f >= P.RAIN_WIPER_ON_FRAMES:
      active = True
    elif off_f >= P.RAIN_WIPER_OFF_FRAMES:
      active = False
    rt = P.RAIN_RAMP_UP_TAU_S if active else P.RAIN_RAMP_DN_TAU_S
    rw += (DT_CTRL / (rt + DT_CTRL)) * ((1.0 if active else 0.0) - rw)
    out.append((active, rw))
  return out


def _seg(n, on=False, stale=False, mist=False):
  return [(on, stale, mist)] * int(n)


def test_rain_1_constants():
  assert P.RAIN_LATCH is False and P.RAIN_LATCH_HOLD_FRAMES == 60000                # Phase 145: off by default
  assert P.RAIN_WIPER_ON_FRAMES == 500 and P.RAIN_WIPER_OFF_FRAMES == 6000       # owner: 5 s on, 60 s off kept
  assert P.RAIN_LATCH_HOLD_FRAMES * DT_CTRL >= 3 * 195                          # longest in-rain AUTO gap seen (cc)


def test_rain_1_on_debounce_unchanged(latch):
  act, _, _ = _drive(_seg(P.RAIN_WIPER_ON_FRAMES - 1, on=True))
  assert not any(act)
  act, _, _ = _drive(_seg(P.RAIN_WIPER_ON_FRAMES, on=True))
  assert act[-1] and not act[-2]


def test_rain_1_auto_pause_holds_until_the_latch_expires(latch):
  """AUTO with the rain sensor not asking for wipes (bit 0 = 0): held for 600 s, not 60 s"""
  seq = _seg(1000, on=True) + _seg(P.RAIN_LATCH_HOLD_FRAMES - 1) + _seg(1)
  act, w, _ = _drive(seq)
  assert all(act[P.RAIN_WIPER_ON_FRAMES - 1:-1])                 # through the old 60 s point and 195 / 297 s gaps
  assert act[1000 + P.RAIN_WIPER_OFF_FRAMES + 10] and w[1000 + 30000] > 0.99
  assert not act[-1]                                             # 600 s after the last ON frame


def test_rain_1_any_on_frame_restarts_the_hold(latch):
  seq = _seg(600, on=True) + _seg(50000) + _seg(1, on=True) + _seg(P.RAIN_LATCH_HOLD_FRAMES - 1)
  act, _, _ = _drive(seq)
  assert all(act[600:])


def test_rain_1_mist_pulse_rearms_but_never_starts(latch):
  # active: a 0.3 s mist flick 500 s into a pause re-arms the hold (600 s from the flick)
  seq = _seg(600, on=True) + _seg(50000) + _seg(30, mist=True) + _seg(P.RAIN_LATCH_HOLD_FRAMES - 1)
  act, _, _ = _drive(seq)
  assert all(act[600:])
  act2, _, _ = _drive(seq + _seg(1))
  assert not act2[-1]
  # dry: a washer / mist flick alone never starts rain mode, nor do repeated ones
  act, w, _ = _drive((_seg(30, mist=True) + _seg(200)) * 20)
  assert not any(act) and max(w) == 0.0
  # a mist bit on a stale message is not evidence
  act, _, _ = _drive(_seg(600, on=True) + _seg(55000) + _seg(30, stale=True, mist=True) + _seg(5000))
  assert not act[-1]


def test_rain_1_lost_message_still_ends_after_60_s(latch):
  """unknown input keeps the old 'not rain' fallback: stale for RAIN_WIPER_OFF_FRAMES (60 s) ends rain mode"""
  act, _, _ = _drive(_seg(600, on=True) + _seg(P.RAIN_WIPER_OFF_FRAMES - 1, stale=True))
  assert act[-1]
  act, _, _ = _drive(_seg(600, on=True) + _seg(P.RAIN_WIPER_OFF_FRAMES, stale=True))
  assert not act[-1]
  # identical to the old logic for a message lost straight from ON
  seq = _seg(600, on=True) + _seg(8000, stale=True)
  assert [a for a, _ in _old_reference(seq)] == _drive(seq)[0]
  # a short dropout inside an AUTO pause does not end it (stale run < 60 s, latch still running)
  act, _, _ = _drive(_seg(600, on=True) + _seg(20000) + _seg(3000, stale=True) + _seg(20000))
  assert act[-1]
  # stale ON never counts as ON (as before)
  act, w, _ = _drive(_seg(2000, on=True, stale=True))
  assert not any(act) and max(w) == 0.0


def _mixed_seq(seed=7, n=150000):
  rng = np.random.default_rng(seed)
  seq = []
  while len(seq) < n:
    kind = rng.integers(0, 5)
    ln = int(rng.integers(1, 9000))
    seq += _seg(ln, on=kind in (0, 1), stale=kind == 2, mist=kind == 3 and ln < 40)
  return seq[:n]


def test_rain_1_kill_switch_restores_phase_37a_exactly(monkeypatch):
  monkeypatch.setattr(P, "RAIN_LATCH", False)
  seq = _mixed_seq()
  act, w, _ = _drive(seq)
  ref = _old_reference(seq)
  assert act == [a for a, _ in ref] and w == [x for _, x in ref]          # bit-identical flag and weight
  assert sum(1 for a, b in zip(act, act[1:]) if a and not b) >= 2         # the sequence does exercise releases


def test_rain_1_latch_only_ever_holds_longer(latch):
  """the latch only adds rain-mode frames (rain mode lowers authority): every old-active frame is new-active"""
  seq = _mixed_seq(seed=11)
  new, wn, _ = _drive(seq)
  old = _old_reference(seq)
  assert all(n or not o for n, (o, _) in zip(new, old))
  assert all(a >= b - 1e-12 for a, (_, b) in zip(wn, old))


# cc 12-07 morning (rain) FRONT_WIPER_ON runs from the extracted route (state, seconds), t192
CC_RUNS = [(0, 730.1), (1, 14.9), (0, 91.6), (1, 783.9), (0, 195.3), (1, 26.3), (0, 297.0)]
CD_RUNS = [(0, 138.0), (1, 1504.6), (0, 82.5)]


def _from_runs(runs):
  seq = []
  for s, ln in runs:
    seq += _seg(round(ln / DT_CTRL), on=bool(s))
  return seq


@pytest.mark.parametrize("runs,old_rel", [(CC_RUNS, 3), (CD_RUNS, 1)])
def test_rain_1_rainy_routes(runs, old_rel, latch):
  seq = _from_runs(runs)
  new, _, _ = _drive(seq)
  old = [a for a, _ in _old_reference(seq)]
  rel = lambda a: sum(1 for x, y in zip(a, a[1:]) if x and not y)   # noqa: E731
  first = new.index(True)
  assert rel(old) == old_rel and rel(new) == 0
  assert all(new[first:])                                       # on from the first 5 s of wiping to the end of the drive
  assert old.index(True) == first                               # the same start: nothing before the first wipe


# ====================================================================== rain-2: carstate / card / capnp
def _wiper_run(drains):
  """drains: per carState step, the byte-18 values of the CCNC_WIPER frames in that drain -> (front_on, mist, stale)"""
  CP = make_cp()
  cs = CarState(CP, structs.CarParamsSP())
  ps = cs.get_can_parsers(CP, structs.CarParamsSP())
  pk = CANPacker(DBC['HYUNDAI_IONIQ_6_N'][Bus.pt])
  bus = ps[Bus.pt].bus
  t, out = 0, []
  for vals in drains:
    msgs = [pk.make_can_msg("MDPS", bus, {})]
    for b in vals:
      msgs.append(pk.make_can_msg("CCNC_WIPER", bus, {"FRONT_WIPER_ON": b & 1, "WIPER_STALK_PULSE": (b >> 6) & 1}))
    t += 10_000_000
    for p in ps.values():
      p.update([(t, msgs)])
    cs.update(ps)
    out.append((cs.wiper_front_on, cs.wiper_mist_pulse, cs.wiper_stale))
  return out


def test_rain_2_carstate_mist_pulse_inside_one_drain():
  r = _wiper_run([[0x00]] * 3 + [[0x40, 0x00]] + [[0x00], [], [0x01]])
  assert [m for _, m, _ in r] == [False, False, False, True, False, False, False]
  assert r[-1][0] is True and r[0][2] is False
  r = _wiper_run([[0x41]])
  assert r[0][:2] == (True, True)


def test_rain_2_card_and_capnp():
  c = src("openpilot/selfdrive/car/card.py")
  assert "CS_SP.rainActive = bool(getattr(self.CI.CC, 'rain_active', False))" in c
  from openpilot.cereal import custom
  m = custom.CarStateSP.new_message()
  assert m.rainActive is False                                  # an old log: no droplet
  m.rainActive = True
  with custom.CarStateSP.from_bytes(m.to_bytes()) as r:
    assert r.rainActive is True
  assert "rainActive @16 :Bool;" in src("openpilot/cereal/custom.capnp")


def test_rain_2_controller_runs_the_latch(latch):
  s = Sim()
  run_signal(s, P.RAIN_WIPER_ON_FRAMES + 100, v=60 * KPH, wiper=True)
  assert s.cc.rain_active
  run_signal(s, P.RAIN_WIPER_OFF_FRAMES + 500, v=60 * KPH, wiper=False)   # an AUTO pause longer than 60 s
  assert s.cc.rain_active and s.cc.rain_w > 0.99


# ====================================================================== ui-7: the droplet
HUD = "openpilot.selfdrive.ui.mici.onroad.hud_renderer"
HUD_STUBS = ("pyray", "openpilot.system.ui", "openpilot.selfdrive.ui.ui_state", "openpilot.selfdrive.ui.mici.onroad.torque_bar")


@pytest.fixture
def hud(monkeypatch):
  from phase_tests.test_phase141 import _import_stubbed, _cleanup
  from phase_tests.test_phase142 import _hud_prep
  mod = _import_stubbed(monkeypatch, HUD, HUD_STUBS, _hud_prep)
  yield mod
  _cleanup(monkeypatch, HUD, HUD_STUBS)


class RainSM(dict):
  def __init__(self, sp="ok", w=1.0, active=True):
    super().__init__()
    self.alive, self.valid = {}, {}
    if sp != "missing":
      self["carStateSP"] = types.SimpleNamespace(rainWeight=w, rainActive=active) if sp != "nofield" else types.SimpleNamespace()
      self.alive["carStateSP"] = sp != "stale"
      self.valid["carStateSP"] = sp != "invalid"


def test_ui_7_rain_active(hud):
  assert hud.rain_active(RainSM()) is True and hud.rain_active(RainSM(active=False)) is False
  for sp in ("missing", "nofield", "stale", "invalid"):
    assert hud.rain_active(RainSM(sp=sp)) is False, sp


def test_ui_7_alpha_full_after_the_on_blend(hud, monkeypatch):
  assert hud.rain_droplet_alpha(False, 1.0) == 0                 # rain mode off (also during the weight decay)
  a0 = hud.rain_droplet_alpha(True, 0.0)
  assert a0 == round(255 * hud.RAIN_DROPLET_START_ALPHA) and a0 >= 100
  # the real weight ramp: full opacity from ~3 s, monotone before
  w, al = 0.0, []
  for _ in range(1000):
    w += (DT_CTRL / (P.RAIN_RAMP_UP_TAU_S + DT_CTRL)) * (1.0 - w)
    al.append(hud.rain_droplet_alpha(True, w))
  assert all(b >= a for a, b in zip(al, al[1:]))
  full = al.index(255)
  assert 290 <= full <= 310 and set(al[full:]) == {255}
  assert hud.rain_droplet_alpha(True, float("nan")) == a0
  monkeypatch.setattr(hud, "RAIN_DROPLET_SHOWN", False)
  assert hud.rain_droplet_alpha(True, 1.0) == 0


def test_ui_7_size_and_contrast(hud):
  r = hud.RAIN_DROPLET_RADIUS
  assert 2 * r >= 2.4 * 18 and 2.5 * r >= 2.5 * 22                # Phase 142: 18 x 22 px
  lum = lambda c: 0.2126 * c[0] + 0.7152 * c[1] + 0.0722 * c[2]   # noqa: E731
  assert lum(hud.RAIN_DROPLET_COLOR) > 150 and lum(hud.RAIN_DROPLET_OUTLINE_COLOR) < 30 and hud.RAIN_DROPLET_OUTLINE >= 2
  assert lum(hud.RAIN_DROPLET_HIGHLIGHT_COLOR) > 240


def test_ui_7_draw(hud):
  hud.rl.reset_mock()
  hud.HudRenderer._draw_rain_droplet(100, 100, 0)
  assert not hud.rl.draw_triangle.called and not hud.rl.draw_circle_sector.called
  hud.HudRenderer._draw_rain_droplet(100, 100, 255)
  assert hud.rl.draw_triangle.call_count == 4 and hud.rl.draw_circle_sector.call_count == 2 and hud.rl.draw_circle.call_count == 1
  (c_o, r_o, *_), (c_f, r_f, *_) = (c[0] for c in hud.rl.draw_circle_sector.call_args_list)
  assert r_o == hud.RAIN_DROPLET_RADIUS + hud.RAIN_DROPLET_OUTLINE and r_f == hud.RAIN_DROPLET_RADIUS
  # outline first, the same circle centre, so the outline is an even ring around the fill
  assert hud.rl.Vector2.call_args_list  # built through rl.Vector2
  cols = [c[0][-1] for c in hud.rl.draw_circle_sector.call_args_list]
  assert hud.rl.Color.call_args_list[0][0][:3] == hud.RAIN_DROPLET_OUTLINE_COLOR and cols[0] is not None
  # droplet_points: bounding box centred, tip 1.5 r above the circle centre, tangent points on the circle
  tip, left, right, centre = hud.droplet_points(100, 100, 20)
  assert (tip[1] + centre[1] + 20) / 2 == pytest.approx(100) and centre[1] - tip[1] == pytest.approx(30)
  for p in (left, right):
    assert math.hypot(p[0] - centre[0], p[1] - centre[1]) == pytest.approx(20, rel=2e-3)


def _boxes(hud, rect):
  """the droplet's box (outline included) and the HUD elements' boxes at the mici resolution (x0, y0, x1, y1)"""
  cx, cy = hud.droplet_center(rect, 50, 50)
  r, o = hud.RAIN_DROPLET_RADIUS, hud.RAIN_DROPLET_OUTLINE
  drop = (cx - r - o, cy - 1.25 * r - 1.5 * o, cx + r + o, cy + 1.25 * r + o)
  wx = rect.x + 21; wy = rect.y + rect.height - 14 - 50
  m = 25
  wheel = (wx - m, wy - m, wx + 50 + m, wy + 50 + m)                # wheel + the lane-change arrow band around it
  excl = (wx + 50 + 10 - 5, wy, wx + 50 + 10 + 9, wy + 50)
  # torque bar (torque_bar.py): arc of radius 1200 + up to 56 px high, span 12.7 deg, centred 8 px right of the middle
  half = math.radians(12.7 / 2)
  bar_cx = rect.x + rect.width / 2 + 8
  bar_w = (1200 + 56) * math.sin(half) + 7
  torque = (bar_cx - bar_w, rect.y + rect.height - 26 - 56 - 10, bar_cx + bar_w, rect.y + rect.height)
  set_speed = (rect.x, rect.y, rect.x + 220, rect.y + 162)          # 3 digits at 112 px + 'MAX' + the shadow circle
  dm = (rect.x + 16, rect.y + 10, rect.x + 76, rect.y + 70)         # driver-monitoring icon (60 px)
  alert_icon = (rect.x + rect.width - 134 - 8, rect.y, rect.x + rect.width, rect.y + 150)   # tallest alert side icon
  return drop, dict(wheel=wheel, excl=excl, torque=torque, set_speed=set_speed, dm=dm, alert_icon=alert_icon)


def _overlap(a, b):
  return a[0] < b[2] and b[0] < a[2] and a[1] < b[3] and b[1] < a[3]


def test_ui_7_position_clear_of_the_hud(hud):
  rect = types.SimpleNamespace(x=0, y=0, width=536 - 60, height=240)       # mici camera view (side panel 60 px)
  drop, others = _boxes(hud, rect)
  assert 0 <= drop[0] and 0 <= drop[1] and drop[2] <= rect.width and drop[3] <= rect.height
  for k, b in others.items():
    assert not _overlap(drop, b), k
  # inside the rounded corner (radius ~24 px of the camera view's border): the box corner is beyond it only by the
  # droplet's own round bottom, whose lowest-rightmost point stays inside the arc
  rc = 0.2 * 1.02 * rect.height / 2
  ccx, ccy = drop[2] - rc, drop[3] - rc
  cx, cy = hud.droplet_center(rect, 50, 50)
  r, o = hud.RAIN_DROPLET_RADIUS, hud.RAIN_DROPLET_OUTLINE
  circ = (cx, cy + 0.25 * r)
  far = (circ[0] + (r + o) * math.cos(math.pi / 4), circ[1] + (r + o) * math.sin(math.pi / 4))
  assert rect.width - far[0] > 14 or rect.height - far[1] > 14 or math.hypot(far[0] - ccx, far[1] - ccy) <= rc


def test_ui_7_wheel_draws_droplet(hud, monkeypatch):
  """drawn while rainActive at full alpha, also with the wheel faded out (disengaged); hidden under the BSM icon"""
  calls = []
  monkeypatch.setattr(hud.HudRenderer, "_draw_rain_droplet", staticmethod(lambda x, y, a: calls.append((x, y, a))))
  me = hud.HudRenderer.__new__(hud.HudRenderer)
  me._txt_wheel = me._txt_wheel_critical = types.SimpleNamespace(width=50, height=50)
  me._txt_exclamation_point = types.SimpleNamespace(width=9, height=44)
  me._wheel_alpha_filter = types.SimpleNamespace(update=lambda v: None, x=0.0)     # wheel icon invisible
  me._wheel_y_filter = types.SimpleNamespace(update=lambda v: None, x=25.0)        # and slid down
  me._turn_intent = MagicMock()
  rect = types.SimpleNamespace(x=0, y=0, width=476, height=240)
  hud.ui_state.status = object()
  hud.rl.get_time = lambda: 100.0                                                   # no eGPU icon drawn
  for crit in (False, True):
    for sm, bsm, want in ((RainSM(), False, 255), (RainSM(active=False), False, 0), (RainSM(sp="nofield"), False, 0),
                          (RainSM(), True, 0)):
      me._show_wheel_critical = crit
      me._has_blind_spot_detected = lambda b=bsm: b
      hud.gui_app.sunnypilot_ui = lambda: True
      sm["carState"] = types.SimpleNamespace(steeringAngleDeg=0.0)
      hud.ui_state.sm = sm
      calls.clear()
      me._draw_steering_wheel(rect)
      assert len(calls) == 1 and calls[0][2] == want
      assert (calls[0][0], calls[0][1]) == hud.droplet_center(rect, 50, 50)       # fixed place (no slide, no shift)
  # yields to the eGPU model icon (same corner) while it is drawn, and comes back 0.2 s after
  me._show_wheel_critical, me._has_blind_spot_detected = False, (lambda: False)
  hud.ui_state.sm = RainSM(); hud.ui_state.sm["carState"] = types.SimpleNamespace(steeringAngleDeg=0.0)
  for drawn_ago, want in ((0.0, 0), (0.1, 0), (0.5, 255)):
    hud.rl.get_time = lambda: 100.0
    me._egpu_drawn_t = 100.0 - drawn_ago
    calls.clear(); me._draw_steering_wheel(rect)
    assert calls[0][2] == want, drawn_ago


# ====================================================================== ext-14: route_extract v14
def test_ext_14_wiper_bytes_and_rain_fields():
  from phase_tests.test_phase75_extract import rx, ev, can_frames, T0
  assert rx.VERSION >= 14   # v15 (Phase 147) adds wiper_mode / 0x3D7 fields
  ex = rx.Extractor(); msgs = []
  for i in range(300):
    t = T0 + i * 0.01
    e, _ = ev(t, "carState"); msgs.append(e)
    if i % 20 == 5:
      d = bytearray(24); d[2] = 0x10 + i // 100
      d[18] = 0x00 if i < 100 else (0x40 if i < 120 else 0x01)
      e, cn = ev(t + 0.001, "can", 2); can_frames(cn, [(0x35C, bytes(d), 1), (0x35C, bytes(24), 0)]); msgs.append(e)
    if i == 150:
      e, x = ev(t, "carStateSP"); x.rainWeight = 0.5; x.rainActive = True; msgs.append(e)
  for m in msgs:
    ex.feed(m.as_reader())
  d = ex.result()
  b18, cnt = d["wiper_b18"], d["wiper_cnt"]
  assert b18.dtype.kind == cnt.dtype.kind == "i"
  assert b18[:5].tolist() == [-1] * 5 and cnt[:5].tolist() == [-1] * 5
  assert b18[50] == 0 and b18[110] == 0x40 and d["wiper"][110] == 0 and b18[200] == 1 and d["wiper"][200] == 1
  assert cnt[50] == 0x10 and cnt[150] == 0x11 and cnt[250] == 0x12
  assert not d["rain_act"][:150].any() and d["rain_act"][160] and d["rain_w"][160] == pytest.approx(0.5)


def test_ext_14_old_log_defaults():
  from phase_tests.test_phase75_extract import rx, ev, T0
  ex = rx.Extractor()
  for i in range(50):
    e, _ = ev(T0 + i * 0.01, "carState"); ex.feed(e.as_reader())
  d = ex.result()
  assert set(d["wiper_b18"].tolist()) == {-1} and set(d["wiper_cnt"].tolist()) == {-1}
  assert not d["rain_act"].any() and not d["rain_w"].any()


# ====================================================================== docs / kill switches
def test_docs_and_kill_switches():
  v = src("opendbc_repo/opendbc/car/hyundai/values.py")
  assert "RAIN_LATCH             = False" in v and "RAIN_LATCH = True restores the Phase 143 hold" in v
  assert "Kill: RAIN_LATCH = False -> exactly the Phase 37a logic." in src("opendbc_repo/opendbc/car/hyundai/carcontroller.py")
  rules = src("tools/i6nv3_bench/STEERING_RULES.md")
  assert "RAIN_LATCH = False" in rules and "Phase 143" in rules
  assert "Phase 143" in src("CHANGELOG.md")
