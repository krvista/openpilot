"""Phase 221 (report 246): the model's avoidance goes first in curves as well.

Both parts of the lane share that reaches the bus without a hand (the withheld share of Phases 183 / 186, the inner
margin share of Phase 189) point to the OUTSIDE of a curve. While the plan's move to the inside is larger than the curve
ahead explains (LANE_AVOID_FIRST_*), controlsd publishes how much of that share is to come off again
(CarControlSP.laneAvoidFirstPct) beside the unchanged share, and the last step on the car's message takes it off, on
frames without a hand only. Pinned here: the weight's target and its rates; an avoidance and an ordinary corner cut; the
published share, the request bytes and every other state are those of the build without it; the kill; resets; that no
hand signal is read in controlsd. On the car: on every hand frame gain and gain x |bus - wheel| (both angle frames) are
at most those of the build without it, on fuzzed drives with the part going on and off at any time; a hand that arrives
while the share is off and while it is going; every other state of the controller unchanged; the steps of the bus."""
import hashlib
import inspect
import math
import os
import re
import types

import numpy as np
import pytest

import openpilot.selfdrive.controls.controlsd as cd
from phase_tests import test_phase189 as t189
from phase_tests import test_phase198 as t198
from phase_tests import test_phase217 as t217
from phase_tests.harness import Sim, ccmod

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
V = t198.V
L = 2.0 * V                                                 # the preview distance at V
NAN = math.nan


@pytest.fixture
def sw():
  saved = {k: getattr(cd, k) for k in ("LANE_AVOID_FIRST", "LANE_AVOID_WITHHELD", "LANE_INNER_SHARE")}
  yield cd
  for k, v in saved.items():
    setattr(cd, k, v)


def _chain(n, st, lat=None, **kw):
  """test_phase198's chain, with the part to take off (0..1) of every frame as "off" (read where the chain asks lat(k), i.e.
  before frame k: shifted back by one below)"""
  w = []
  box = {}
  def asked(k):
    w.append(1.0 - getattr(box["s"], "_lc_wh_af", 1.0) if "s" in box else 0.0)
    return lat(k) if lat else True
  mk = t198._load
  def load(name, *path):
    m = mk(name, *path)
    if name.startswith("e184"):
      f = m.mk_controls
      def mk_controls(*a, **k):
        r = f(*a, **k); box["s"] = r[0]
        return r
      m = types.SimpleNamespace(**{**vars(m), "mk_controls": mk_controls})
    return m
  t198._load = load
  try:
    o = t198._chain(n, st, lat=asked, **kw)
  finally:
    t198._load = mk
  o["off"] = np.array(w[1:] + [1.0 - getattr(o["s"], "_lc_wh_af", 1.0)])
  return o


def _pair(n, st, **kw):
  """(on, off): the same drive with the switch as shipped and killed"""
  cd.LANE_AVOID_FIRST = True
  a = _chain(n, st, **kw)
  cd.LANE_AVOID_FIRST = False
  b = _chain(n, st, **kw)
  cd.LANE_AVOID_FIRST = True
  return a, b


def _same(a, b):
  t198._same_request(a, b)                                  # CarControl bytes, every frame, and every other plain state
  assert t198._p186(a) == t198._p186(b)                     # the shares' own states and gates
  for c in ("part", "inner", "wh", "why", "sf"):
    assert np.array_equal(a[c], b[c]), c                    # the published share: to the bit
  assert not b["off"].any() and a["off"].min() >= 0.0 and a["off"].max() <= 1.0


def test_shipped_values():
  assert cd.LANE_AVOID_FIRST is True
  assert (cd.LANE_AVOID_FIRST_DEV_M, cd.LANE_AVOID_FIRST_CURVE, cd.LANE_AVOID_FIRST_FADE_S) == ([0.10, 0.25], 0.25, [0.3, 1.5])
  assert cd.LANE_AVOID_WITHHELD_K == [5e-4, 1e-3]


# ---- the weight ------------------------------------------------------------------------------------------------------------

def _weight(k, inside, n=400, usual=None, kn=None, usable=True, v=V, s=None, p=0.95, **kw):
  """_lane_avoid_first on one model frame: curvature k (+ = right), the plan `inside` m inside of the lane centre"""
  m = t189._frame(k, inside + math.copysign(0.034, k), 3.0, **kw).ref   # (in that frame the plan of a centred car runs 0.034 m left of the lane centre)
  m.laneLineProbs = [0.5, p, p, 0.5]
  s = s or types.SimpleNamespace()
  s.curvature, s._lc_usual = k if kn is None else kn, usual
  mf = cd._ModelFrame(m, 0)
  out = []
  for _ in range(n):
    cd.Controls._lane_avoid_first(s, mf, types.SimpleNamespace(vEgo=v), usable); out.append(s._lc_wh_af)
  return out, s


@pytest.mark.parametrize("sg", [1, -1])
def test_the_target_is_the_move_less_a_quarter_of_the_arc(sg):
  for k, x, want in ((1e-3, 0.05, 1.0), (1e-3, 0.10, 1.0), (1e-3, 0.175, 0.5), (1e-3, 0.25, 0.0), (1e-3, 0.6, 0.0), (4e-3, 0.0, 1.0), (4e-3, 0.3, 0.0)):
    arc = 0.25 * k * L ** 2 / 2.0
    assert _weight(sg * k, arc + x)[0][-1] == pytest.approx(want, abs=0.02), (k, x)
  assert _weight(sg * 1e-3, -0.6)[0][-1] == 1.0                                    # a plan to the outside: these shares are 0 there anyway
  # the usual spot counts where it is inside; one outside of the centre does not make a plan in the centre an avoidance
  arc = 0.25 * 1e-3 * L ** 2 / 2.0
  assert _weight(sg * 1e-3, arc + 0.4, usual=sg * 0.3)[0][-1] == pytest.approx(1.0, abs=0.02)
  assert _weight(sg * 1e-3, 0.0, usual=-sg * 0.8)[0][-1] == 1.0
  # the larger of the plan's curvature and the measured one gives the arc (a car still in the bend whose plan straightens)
  assert _weight(sg * 1e-3, 0.5)[0][-1] == 0.0 and _weight(sg * 1e-3, 0.5, kn=sg * 3e-3)[0][-1] == 1.0


def test_rates_and_what_cannot_be_read():
  w, s = _weight(1e-3, 0.9)
  assert max(-np.diff([1.0] + w)) == pytest.approx(cd.DT_CTRL / 0.3) and w[28] > 0.0 and w[30] == 0.0      # 0.3 s to 0
  back, _ = _weight(1e-3, 0.0, s=s)
  assert max(np.diff([0.0] + back)) == pytest.approx(cd.DT_CTRL / 1.5) and back[147] < 1.0 and back[150] == 1.0
  for kw in (dict(usable=False), dict(v=NAN), dict(p=0.3), dict(p=NAN), dict(kn=NAN)):                     # goes back at the slow rate
    s = types.SimpleNamespace(_lc_wh_af=0.0)
    w = _weight(1e-3, 0.9, n=10, s=s, **kw)[0]
    assert w[-1] == pytest.approx(10 * cd.DT_CTRL / 1.5) and np.isfinite(w).all(), kw
  assert _weight(4e-4, 0.9)[0][-1] == 1.0                                          # no curve


def test_no_hand_signal_is_read():
  src = inspect.getsource(cd.Controls._lane_avoid_first)
  code = src.split('"""')[2].lower()
  assert not [w for w in ("hod", "hand", "torque", "pressed", "frozen", "carstatesp") if w in code]


# ---- through state_control -------------------------------------------------------------------------------------------------

@pytest.mark.parametrize("sg", [1, -1])
def test_an_avoidance_takes_the_share_off_without_a_step_and_gives_it_back_slowly(sw, sg):
  # a mild curve (R 400 m, arc 2 m), the plan 0.8 m inside of the centre: x = 0.3 m
  a, b = _pair(1400, lambda k: dict(k=sg * 2.5e-3, py=sg * (0.84 if 500 <= k < 700 else 0.2 if k >= 700 else 0.0)), width=3.4)
  _same(a, b)
  assert np.abs(b["part"][600:700]).min() > 0.1 and np.abs(b["wh"][560:700]).min() > 0.5       # the build before pushes it back outward
  assert np.all(a["off"][535:700] == 1.0) and not a["off"][:499].any()                        # 0.35 s: all of it, as long as it lasts
  assert abs(a["states"][699]["_lc_usual"]) > 0.15                                            # (the young usual spot has taken over part of the move)
  d = np.diff(a["off"])
  assert d.max() < 0.035 and d.min() > -0.0068 and a["off"][860] == 0.0                       # on over 0.3 s, back over 1.5 s


@pytest.mark.parametrize("sg", [1, -1])
@pytest.mark.parametrize("k,py", [(2.5e-3, 0.4), (4e-3, 0.5), (5e-3, 0.55)])
def test_an_ordinary_corner_cut_keeps_its_share(sw, sg, k, py):
  a, b = _pair(800, lambda i: dict(k=sg * k, py=sg * py if i >= 400 else 0.0), width=3.4)
  _same(a, b)
  assert np.abs(b["wh"][420:]).max() > 0.09 and not a["off"].any()


def test_a_bend_that_is_only_ahead_explains_the_move_already(sw):
  # the entry: the action is straight, the plan turns within 3 s and leaves the centre by a part of that arc
  a, b = _pair(700, lambda i: dict(k=2e-4, dk=2e-3 if i >= 400 else 0.0, py=0.40 if i >= 400 else 0.0), width=3.4)
  _same(a, b)
  assert not a["off"].any()


@pytest.mark.parametrize("seed", range(4))
def test_seeded_streams_publish_what_the_build_before_publishes(sw, seed):
  rng = np.random.default_rng(2210 + seed)
  kr = np.repeat(rng.choice([-5e-3, -2.5e-3, -1e-3, -6e-4, 0.0, 6e-4, 1e-3, 2.5e-3, 5e-3], 12), 100)
  py = np.repeat(rng.uniform(-0.9, 0.9, 24), 50); pp = np.repeat(rng.uniform(0.6, 1.4, 24), 50).clip(0, 1); wd = np.repeat(rng.uniform(2.6, 4.2, 12), 100)
  fl = np.repeat(rng.choice([""] * 12 + ["nan", "lane_nan", "pos_nan", "short", "nolanes"], 24), 50)
  bl = np.repeat(rng.random((24, 4)) < 0.06, 50, axis=0)
  st = lambda k: dict(k=float(kr[k]), py=float(py[k]), pl=float(pp[k]), pr=float(pp[k]), width=float(wd[k]), fault=str(fl[k]) or None)  # noqa: E731
  cs = lambda k: dict(leftBlinker=bool(bl[k, 0]), leftBlindspot=bool(bl[k, 1]), rightBlindspot=bool(bl[k, 2]), steeringPressed=bool(bl[k, 3]))  # noqa: E731
  a, b = _pair(1200, st, cs_fn=cs, lat=lambda k: not 800 <= k < 820)
  _same(a, b)
  assert a["off"].max() > 0.0 and np.isfinite(a["off"]).all() and a["off"][801] == 0.0


# ---- the kill, resets ------------------------------------------------------------------------------------------------------

def _runs():
  dodge, both = t198._dodge, t198._both
  return ((900, dodge(2.5e-3, 1), {}), (900, dodge(-2.5e-3, -1), {}), (900, both(1), dict(width=3.4)), (900, both(-1), dict(width=3.4)),
          (1000, dodge(2.5e-3, 1), dict(cs_fn=t198._bsm(-1, 650, 700))), (1000, t198._s_bend(1), {}),
          (900, dodge(1.2e-3, 1), dict(lat=lambda k: not 600 <= k < 620)),
          (900, lambda k: dict(both(1)(k), **(dict(fault="nan") if 700 <= k < 740 else {})), dict(width=3.4)))


# CarControl bytes, the published share and its parts, the reasons and every plain state of the drives above, written by the
# controlsd.py of the build before this phase
BASE_DIGEST = "f172addd64cf8b03dd49c454"


def _digest():
  h = hashlib.sha256()
  for n, st, kw in _runs():
    r = t198._chain(n, st, **kw)
    h.update(b"".join(r["raw"]))
    for c in ("wh", "part", "inner", "why", "sf"):
      h.update(r[c].tobytes())
    h.update(repr(r["lcw"]).encode()); h.update(repr(r["states"]).encode())
  return h.hexdigest()[:24]


@pytest.mark.parametrize("on", [True, False])
def test_what_controlsd_sent_before_is_sent_with_the_switch_on_or_off(sw, on, before_phase223, before_phase323, before_phase332):
  cd.LANE_AVOID_FIRST = on
  assert _digest() == BASE_DIGEST
  r = t198._chain(700, t198._dodge(2.5e-3, 1))
  assert hasattr(r["s"], "_lc_wh_af") is on


def test_resets(sw):
  r = _chain(720, t198._dodge(1.5e-3, 1), lat=lambda k: k < 700)
  assert np.all(r["off"][560:699] == 1.0) and not r["off"][700:].any() and r["s"]._lc_wh_af == 1.0      # lateral off


def test_the_message_field():
  from openpilot.cereal import custom
  from opendbc.car import structs
  assert custom.CarControlSP.schema.fields["laneAvoidFirstPct"].proto.ordinal.explicit == 26
  n0 = len(custom.CarControlSP.new_message().to_bytes())
  assert len(custom.CarControlSP.new_message(laneAvoidFirstPct=100).to_bytes()) == n0                 # no byte more
  assert custom.CarControlSP.new_message().laneAvoidFirstPct == 0 == structs.CarControlSP().laneAvoidFirstPct


# ---- the car side -----------------------------------------------------------------------------------------------------------

TELEMETRY = ("gain_log", "hand_log", "gw_flags")   # (what is written after the message, and the relay bit of the bus angle sent)


def _car(rows):
  """rows through the real car controller: (active, bus, gain, share on the bus, shift) per frame, and the Sim"""
  s, out, press = Sim(), [], 0
  for x in rows:
    press = press + 1 if abs(x['tq']) > 350.0 else 0
    wip = bool(x.get('wiper', False))
    s.step(v=x['v'] / 3.6, tq=x['tq'], wheel=x['wheel'], cmd=x['cmd'], mdps_angle_2=x['wheel'] + x.get('b', 0.0), lat_active=x.get('lat', True),
           cruise_enabled=True, lane_prob_min=1.0, pressed=press >= 5, blinker=bool(x.get('blinker', False)), wiper=wip,
           wiper_mode=(2 if wip else None), mdps_zero_fast=(0.0, 0.0, 30), tx_rejected=bool(x.get('rej', False)),
           lane_avoid_withheld_deg=x['share'], lane_avoid_first=x['pct'])
    m = s.lkas_alt(); act = int(m['LKAS_ANGLE_ACTIVE']) == 2
    out.append((act, float(m['ADAS_StrAnglReqVal']), float(m['ADAS_ACIAnglTqRedcGainVal']) if act else 0.0, int(s.cc.la_q),
                int(getattr(s.cc, 'af_c', 0)), press >= 5 or bool(s.cc.driver_pressed)))
  return np.array(out, float), s


def _car_pair(rows):
  """with the part, without it: what holds on every drive is asserted here"""
  a, sa = _car(rows); b, sb = _car([dict(x, pct=0) for x in rows])
  w = np.array([x['wheel'] for x in rows]); w2 = w + np.array([x.get('b', 0.0) for x in rows]); tq = np.abs([x['tq'] for x in rows])
  hand = (a[:, 5] > 0) | (b[:, 5] > 0) | (tq >= 120.0)
  assert np.array_equal(a[:, 0], b[:, 0]) and np.array_equal(a[:, 3], b[:, 3])                # active frames, the chain's own share
  assert np.all(a[:, 2] <= b[:, 2] + 1e-9)                                                    # the gain: on no frame above
  for wh in (w, w2):
    fa, fb = a[:, 2] * np.abs(a[:, 1] - wh), b[:, 2] * np.abs(b[:, 1] - wh)
    assert np.all(fa[hand] <= fb[hand] + 1e-9), np.flatnonzero(hand & (fa > fb + 1e-9))[:5]
  still = np.array_equal(a[~a[:, 4].astype(bool)][:, 1], b[~a[:, 4].astype(bool)][:, 1])
  assert still                                                                                # no shift: the build's angle
  ka, kb = ({k: repr(v) for k, v in vars(s.cc).items() if k not in ccmod._P221_AF and k not in TELEMETRY
             and isinstance(v, (bool, int, float, str, tuple, type(None)))} for s in (sa, sb))
  assert ka == kb                                                                             # nothing before the step reads it
  return a, b, hand, sa


def _share(rows, seed):
  r = np.random.RandomState(1000 + seed)
  share = np.repeat(r.choice([0.0, 0.6, 1.5, 3.0, -0.8, -2.0, -3.0], 40), 65); pct = np.zeros(2600); p = 0.0
  goal = np.repeat(r.choice([0.0, 100.0, 100.0], 65), 40)
  for k in range(2600):
    p = min(p + 100.0 / 30.0, goal[k]) if goal[k] > p else max(p - 100.0 / 150.0, goal[k]); pct[k] = round(p)
  return [dict(x, share=float(share[k]), pct=int(pct[k])) for k, x in enumerate(rows)]


@pytest.mark.parametrize("seed,kw", [(s, {}) for s in range(10)] + [(20, dict(rain=True)), (21, dict(big=True)), (22, dict(v=105.0)), (23, dict(v=35.0))])
def test_no_hand_frame_is_above_the_build_without_it(seed, kw):
  rows = _share(t217.fuzz(seed, **kw), seed)
  a, b, hand, s = _car_pair(rows)
  # the bus never moves more in a frame than the window or the build's own move
  ok = (a[1:, 0] > 0) & (a[:-1, 0] > 0)
  d = s.cc._press_floor_window(rows[0]['v'] / 3.6)[0]
  da, db = np.abs(np.diff(np.round(a[:, 1] * 10))), np.abs(np.diff(np.round(b[:, 1] * 10)))
  assert np.all(da[ok] <= np.maximum(d, db[ok]))


def test_the_fuzzed_drives_have_shifts_and_hands_on_them():
  n = hands = 0
  for seed in range(6):
    a, _, hand, _ = _car_pair(_share(t217.fuzz(seed), seed))
    n += int((a[:, 4] != 0).sum()); hands += int((hand & (np.r_[0.0, a[:-1, 4]] != 0)).sum())
  assert n > 400 and hands > 20


def _curve(n, tq=lambda k: 0.0, pct=lambda k: 0, wheel=lambda k: -4.0, v=60.0, **kw):
  return [dict(v=v, tq=float(tq(k)), wheel=float(wheel(k)), cmd=-6.0, b=0.2, share=1.5, pct=int(pct(k)), **kw) for k in range(n)]


def test_hands_off_the_part_comes_off_and_returns_without_a_step():
  pct = lambda k: min(max((k - 300) * 3.4, 0), 100) if k < 500 else max(100 - (k - 500) / 1.5, 0)  # noqa: E731
  a, b, hand, s = _car_pair(_curve(800, pct=pct))
  assert not hand.any() and b[400:500, 3].min() >= 10                                         # the share is on the bus of the build
  assert np.array_equal(a[360:500, 4], -b[360:500, 3])                                        # all of it is off
  assert np.abs(np.diff(np.round(a[250:, 1] * 10))).max() <= 1 and np.array_equal(a[:, 2], b[:, 2])
  assert np.array_equal(a[700:, :4], b[700:, :4]) and not any(hasattr(s.cc, k) for k in ccmod._P221_AF)   # and leaves no state


@pytest.mark.usefixtures("before_phase319")   # (Phase 319, later: reads the message gain as the chain's last gain)
@pytest.mark.parametrize("nm", [130.0, -130.0, 190.0, -190.0, 420.0, -420.0])
@pytest.mark.parametrize("at", [303, 310, 320, 345, 420, 505, 560])                           # while it goes, while it is off, while it returns
def test_a_hand_that_arrives_meets_the_build_without_it(nm, at):
  pct = lambda k: min(max((k - 300) * 3.4, 0), 100) if k < 500 else max(100 - (k - 500) / 1.5, 0)  # noqa: E731
  for wheel in (lambda k: -4.0, lambda k: -4.0 + 0.004 * nm * min(max(k - at, 0), 40) / 40.0, lambda k: -5.7, lambda k: -4.4):
    a, b, hand, s = _car_pair(_curve(760, tq=lambda k: nm if at <= k < at + 60 else 0.0, pct=pct, wheel=wheel))
    assert hand[at:at + 60].all()
    assert np.array_equal(a[at + 30:at + 60, 1:3], b[at + 30:at + 60, 1:3])                   # soon the message itself


def test_a_light_hand_takes_the_shift_back():
  a, b, hand, _ = _car_pair(_curve(700, tq=lambda k: 80.0 if k >= 450 else 0.0, pct=lambda k: 100 if k >= 300 else 0))
  assert a[440, 4] <= -10 and not hand.any() and not a[520:, 4].any()


def test_passive_frames_and_a_rejected_echo_send_the_build():
  rows = _curve(700, pct=lambda k: 100 if k >= 300 else 0)
  for k in range(400, 420):
    rows[k]['lat'] = False
  rows[550]['rej'] = True
  a, b, _, _ = _car_pair(rows)
  assert a[390, 4] < 0 and a[540, 4] < 0 and np.array_equal(a[400:421, :3], b[400:421, :3]) and np.array_equal(a[550, :3], b[550, :3])


def test_the_step_is_after_every_other_step_and_not_in_a_clone():
  src = inspect.getsource(ccmod.CarController.create_canfd_msgs)
  assert src.count("self._avoid_first_off_wire(") == 1
  at = [src.index(x) for x in ("self._press_floor(", "self._avoid_first_off_wire(", "# Phase 205 (log only, card.py", "create_steering_messages(")]
  assert at == sorted(at)
  assert 'if self.p145_kind is None and ccnc_lka_alt:\n      _af_act' in src


def test_docs():
  rd = lambda p: open(os.path.join(ROOT, p), encoding="utf-8").read()  # noqa: E731
  assert "`LANE_AVOID_FIRST = False`" in rd("tools/i6nv3_bench/STEERING_RULES.md")
  assert "Phase 221" in rd("CHANGELOG.md")[:2500] and "laneAvoidFirstPct" in rd("tools/i6nv3_bench/STEERING_RULES.md")
  rep = rd("tools/i6nv3_bench/ROUTE8_REPORT.md")
  assert re.search(r"^## §246 ", rep, re.M) and "LANE_AVOID_FIRST" in rep.split("## §246 ")[1]
