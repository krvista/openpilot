"""Phase 210 (report 235): the inner margin share on weak lane lines.

Where a lane widens before a bend the model's lane-line probabilities fall under LANE_CENTER_PROB and the inner margin
share of Phase 189 - weighted by the weaker of the two lines on that schedule - is off while the plan runs toward the
inner line. Its lane-line weight is now the lower schedule LANE_WEAK_PROB (0 at 0.3, full at 0.5) on the same weaker
line. Nothing else of the share changes. Pinned here: the weight (exactly the share of the build before at the same
weight, whichever line is the weaker one), a lost line on either side takes the share off, the plan that leaves the
lane over the inner line still switches it off (Phase 189's gate, at every distance); that nothing is published toward
a lane or a line that opens, recedes or is misread on the OUTSIDE (the cases of the review of the first form, each
exactly the build before); an S-bend; what a misread INNER line can do at most; never beyond straight, never more than
the acceleration cap; gates (blinker, lane change, press flag, blind spot); a raw torque without the press flag leaves
the published value alone and the car takes it off the bus; the request bytes and every other state with the switch on
or off; the kill = the controlsd.py of the build before, by digest; the width limit of the withheld part still 4.0 m;
resets; the log field and the extractor column."""
import hashlib
import math
import types

import numpy as np
import pytest

import openpilot.selfdrive.controls.controlsd as cd
from opendbc.car.hyundai.values import CarControllerParams as P
from phase_tests.harness import Sim
from phase_tests import test_phase189 as t189
from phase_tests import test_phase198 as t198
from phase_tests.test_phase75_extract import T0, ev, rx

V = t198.V
NAN, INF = math.nan, math.inf
R = 2e-3
SWITCHES = ("LANE_WEAK_SHARE", "LANE_WEAK_PROB", "LANE_INNER_SHARE", "LANE_AVOID_WITHHELD",
            "LANE_AVOID_WITHHELD_CURVE", "LANE_AVOID_WITHHELD_BSM", "LANE_CENTER_PROB")


@pytest.fixture
def sw():
  saved = {k: getattr(cd, k) for k in SWITCHES}
  yield cd
  for k, v in saved.items():
    setattr(cd, k, v)


def test_shipped_values():
  assert cd.LANE_WEAK_SHARE is True and cd.LANE_WEAK_PROB == [0.3, 0.5] and cd.LANE_CENTER_PROB == [0.5, 0.8]
  assert cd.LANE_WEAK_PROB[1] == cd.LANE_CENTER_PROB[0] and cd.LANE_INNER_LEAVES_M == 0.10
  assert not [n for n in dir(cd) if n.startswith("LANE_WEAK_") and n not in ("LANE_WEAK_SHARE", "LANE_WEAK_PROB")]
  assert cd.LANE_AVOID_WITHHELD_WIDTH_M == 4.0 and cd.LANE_INNER_WIDTH_M == (2.2, 4.6)      # the width limits are those of the build before
  assert cd.LANE_INNER_MARGIN_M == 0.50 and cd.LANE_CENTER_ACC == 0.4
  assert P.LANE_AVOID_OFF_WIRE_MAX_DEG == 3.0 and P.LANE_AVOID_OFF_WIRE_HARD_NM < P.FAST_RETURN_NM == 120.0   # the car side is as it was


# ---- the share itself: _lane_inner_share on one model frame ------------------------------------------------------------------

def _frame(pl, pr, k=3e-3, inside=0.3, width=2.8, **kw):
  """test_phase189's frame (a curve k, + = right, the plan `inside` m inside of the lane centre) with the two lines'
  own probabilities"""
  m = t189._frame(k, inside, width, **kw).ref
  m.laneLineProbs = [0.5, pl, pr, 0.5]
  return cd._ModelFrame(m, 0)


def _share(mf, n=600, **kw):
  return t189._run([mf], n, **kw)[0]


@pytest.mark.parametrize("sg", [1, -1])
@pytest.mark.parametrize("p, same_as", [(0.5, 0.8), (0.45, 0.725), (0.4, 0.65), (0.35, 0.575)])
def test_the_weight_is_the_weak_schedule_on_the_weaker_line(sw, sg, p, same_as):
  # the weaker line at p - the inner one, the outer one, or both: the share of the build before with both lines at the
  # probability that gives the same weight on LANE_CENTER_PROB
  cd.LANE_WEAK_SHARE = False
  ref = _share(_frame(same_as, same_as, sg * 3e-3))
  for pl, pr in ((0.95, p), (p, 0.95), (p, p), (p, 0.6)):
    cd.LANE_WEAK_SHARE = True
    on = _share(_frame(pl, pr, sg * 3e-3))
    cd.LANE_WEAK_SHARE = False
    off = _share(_frame(pl, pr, sg * 3e-3))
    assert on == pytest.approx(ref, rel=1e-9, abs=1e-15) and np.abs(on).max() > 1e-6 and np.all(sg * on <= 0.0)   # outward
    assert not off.any()                                                                    # the build before: the weaker line at 0.5 or less


@pytest.mark.parametrize("sg", [1, -1])
def test_a_line_that_is_gone_on_either_side_takes_the_share_off(sw, sg):
  k = sg * 3e-3
  for p in (0.3, 0.29, 0.1, 0.0):                                       # the outer line gives width, centre and where the car stands
    for other in (0.95, 0.45):
      assert not _share(_frame(p, other, k)).any() and not _share(_frame(other, p, k)).any(), (p, other)
  full = _share(_frame(0.95, 0.95, k))
  for p in (0.95, 0.8, 0.7, 0.5):                                       # both at 0.5 or more: the full weight
    assert np.array_equal(_share(_frame(p, p, k)), full) and np.array_equal(_share(_frame(0.95, p, k)), full)
  for p in (0.95, 0.8):                                                 # both sure: the build before, to the bit
    cd.LANE_WEAK_SHARE = False
    assert np.array_equal(_share(_frame(p, p, k)), full)
    cd.LANE_WEAK_SHARE = True
  cd.LANE_WEAK_SHARE = False
  b = _share(_frame(0.7, 0.7, k))                                       # (the build before at 0.7: two thirds of the weight)
  assert 0.0 < np.abs(b).max() < np.abs(full).max()


def test_the_speed_weight_of_the_share_stays(sw):
  # LANE_INNER_SPEED_MS (none below 30 and above 85 km/h) holds for a weak inner line as for a sure one
  a = lambda kmh, p: np.abs(_share(_frame(0.95, p, 1.5e-3, v=kmh / 3.6), v=kmh / 3.6)).max() * (kmh / 3.6) ** 2  # noqa: E731
  for p in (0.45, 0.95):
    assert a(29.9, p) == 0.0 and a(85.1, p) == 0.0 and a(110.0, p) == 0.0
    assert 0.0 < a(80.0, p) < 0.65 * a(74.0, p) and 0.0 < a(32.5, p) < 0.65 * a(36.0, p)


@pytest.mark.parametrize("bad", [NAN, INF, -INF])
def test_non_finite_probabilities(sw, bad):
  for pl, pr in ((bad, 0.95), (0.95, bad), (bad, bad)):
    for sg in (1, -1):
      y = _share(_frame(pl, pr, sg * 3e-3), 200)
      cd.LANE_WEAK_SHARE = False
      ref = _share(_frame(pl, pr, sg * 3e-3), 200)
      cd.LANE_WEAK_SHARE = True
      assert np.isfinite(y).all() and np.all(sg * y <= 0.0)
      if math.isnan(bad):
        assert np.array_equal(y, ref)                                     # a NaN on either line: the build before, to the bit
        if math.isnan(pl):                                                # (the value the weight is read from is NaN: no log weight)
          assert t189._run([_frame(pl, pr, sg * 3e-3)], 20)[1]._lc_whn_wf == 0.0
  s = t189._run([_frame(0.45, 0.45)], 50)[1]
  assert s._lc_whn_wf == 1.0
  s = t189._run([_frame(0.45, 0.45)], 5, usable=False, s=s)[1]            # not usable: the log weight is cleared with the share
  assert s._lc_whn_wf == 0.0 and s._lc_whn == 0.0


# ---- a plan that leaves the lane over the inner line: Phase 189's gate, as before -----------------------------------------------

@pytest.mark.parametrize("sg", [1, -1])
@pytest.mark.parametrize("p", [0.95, 0.7, 0.45])
def test_a_plan_that_leaves_the_lane_switches_the_share_off_as_before(sw, sg, p):
  k = sg * 3e-3
  lv = lambda inside: _frame(p, p, k, inside)  # noqa: E731       (2.8 m lane: the car side reaches the line at 0.46 m inside)
  assert lv(0.46 + 0.09).inner_short(sg, V) is not None and lv(0.46 + 0.11).inner_short(sg, V) is None
  assert not _share(lv(0.8)).any() and not _share(lv(1.5)).any()
  # ... at every distance it is read at: a plan in the lane at 1.5 s that crosses the line by 3 s
  mf = lv(0.3)
  x = np.array(mf.ref.position.x); y = np.array(mf.ref.position.y)
  mf.ref.position.y = (y + sg * 0.5 * np.clip((x - 1.5 * V) / (1.5 * V), 0.0, 1.0)).tolist()
  mf = cd._ModelFrame(mf.ref, 0)
  assert mf.inner_short(sg, V) is None and not _share(mf).any()
  s = t189._run([lv(0.8)], 100)[1]
  assert s._lc_wh_why & cd.LIS_LEAVES and s._lc_whn == 0.0


@pytest.mark.parametrize("p", [0.6, 0.45, 0.35])
@pytest.mark.parametrize("inside", [0.3, 0.4, 0.5, 0.55])
def test_never_more_than_the_cap_and_never_beyond_straight(sw, p, inside):
  for v in (12.0, 20.0, 23.0):
    k = 3e-3 if v < 21.0 else 1.5e-3
    mf = _frame(p, p, k, inside, v=v)
    y = _share(mf, v=v)
    assert np.all(y <= 0.0) and np.abs(y).max() <= cd.LANE_CENTER_ACC / v ** 2 + 1e-12      # at most 0.4 m/s2 outward
    for k_req in (k, 0.3 * k, 0.0, -k):
      y = _share(mf, v=v, k_req=k_req)
      assert np.all(y <= 0.0) and np.all(y >= -max(k_req, 0.0) - 1e-15)                     # never beyond straight


def test_the_log_weight(sw):
  for (pl, pr), want, prob_bit in (((0.95, 0.5), 1.0, False), ((0.95, 0.4), 1.0, True), ((0.65, 0.65), 0.5, False), ((0.65, 0.95), 0.5, False),
                                   ((0.95, 0.95), 0.0, False), ((0.8, 0.9), 0.0, False), ((0.2, 0.95), 0.0, True)):
    s = t189._run([_frame(pl, pr, 3e-3, 0.3)], 300)[1]
    assert s._lc_whn_wf == pytest.approx(want) and bool(s._lc_wh_why & cd.LIS_PROB) == prob_bit, (pl, pr)


# ---- through state_control ------------------------------------------------------------------------------------------------------

def _chain(n, st, post=None, **kw):
  """test_phase198's chain (the real state_control on synthetic model frames); post(model, k) changes the model message of
  frame k; with the weak part per frame (key weak)"""
  seen, box, cnt = [], {}, [0]
  fn = kw.pop("cs_fn", None)

  def cs_fn(k):
    if k:
      seen.append(float(getattr(box["s"], "_lc_wh_weak", 0.0)))
    return fn(k) if fn else {}
  orig = t198._load

  def load(name, *rel):
    m = orig(name, *rel)
    if hasattr(m, "mk_controls"):
      mk, synth = m.mk_controls, m.synth_model

      def mk2(**a):
        r = mk(**a); box["s"] = r[0]; return r

      def synth2(*a):
        mo = synth(*a)
        if post:
          post(mo, 5 * cnt[0])
        cnt[0] += 1
        return mo
      m.mk_controls, m.synth_model = mk2, synth2
    return m
  t198._load = load
  try:
    r = t198._chain(n, st, cs_fn=cs_fn, **kw)
  finally:
    t198._load = orig
  seen.append(float(getattr(r["s"], "_lc_wh_weak", 0.0)))
  r["weak"] = np.array(seen)
  return r


def _shift(mo, li, f):
  ln = mo.laneLines[li]; ln.y = [y + f(x) for x, y in zip(ln.x, ln.y, strict=True)]


def _pair(n, st, post=None, **kw):
  on = _chain(n, st, post, **dict(kw))
  saved = cd.LANE_WEAK_SHARE
  cd.LANE_WEAK_SHARE = False
  try:
    off = _chain(n, st, post, **dict(kw))
  finally:
    cd.LANE_WEAK_SHARE = saved
  return on, off


def _same(a, b):
  """the build before, to the bit: the request, the published sum and its parts, every other state (the reason bits of
  the log may differ: the line weight is another one)"""
  assert a["raw"] == b["raw"] and np.array_equal(a["wh"], b["wh"]) and np.array_equal(a["part"], b["part"])
  assert np.array_equal(a["inner"], b["inner"]) and not a["weak"].any()
  assert all(repr(x) == repr(y) for x, y in zip(a["states"], b["states"], strict=True))


def _same_request(a, b):
  assert a["raw"] == b["raw"] and np.array_equal(a["part"], b["part"]) and np.array_equal(a["sf"], b["sf"])
  assert all(repr(x) == repr(y) for x, y in zip(a["states"], b["states"], strict=True))
  assert repr([x[:5] for x in a["lcw"]]) == repr([x[:5] for x in b["lcw"]])       # Phase 183 / 186 / 191's states of the withheld part


def _walk_out(li, d, k0=400, frames=300):
  """line li moves d m (+ = right) at every distance, over `frames` control frames from k0"""
  return lambda mo, k: _shift(mo, li, lambda x: d * min(max(k - k0, 0) / float(frames), 1.0)) if k >= k0 else None


# the cases of the review of the first form (the lane-centre parts at a lower weight: published +1.6 .. +2.1 deg toward the
# opening): a right curve unless said, the outer line is the left one (index 1)
OUTSIDE = {
  "a second lane opens on the outside, its line at 0.5": (lambda k: dict(k=R, **(dict(pl=0.5) if k >= 400 else {})), _walk_out(1, -1.0)),
  "second lane, line at 0.45": (lambda k: dict(k=R, **(dict(pl=0.45) if k >= 400 else {})), _walk_out(1, -1.0)),
  "second lane, line at 0.35": (lambda k: dict(k=R, **(dict(pl=0.35) if k >= 400 else {})), _walk_out(1, -1.0)),
  "second lane, line at 0.29": (lambda k: dict(k=R, **(dict(pl=0.29) if k >= 400 else {})), _walk_out(1, -1.0)),
  "second lane, both lines at 0.45": (lambda k: dict(k=R, **(dict(pl=0.45, pr=0.45) if k >= 400 else {})), _walk_out(1, -1.0)),
  "the outer line recedes 1.5 m in 2 s (report 222), at 0.95": (lambda k: dict(k=R), _walk_out(1, -1.5, frames=200)),
  "receding outer line at 0.6": (lambda k: dict(k=R, **(dict(pl=0.6) if k >= 400 else {})), _walk_out(1, -1.5, frames=200)),
  "receding outer line at 0.45": (lambda k: dict(k=R, **(dict(pl=0.45) if k >= 400 else {})), _walk_out(1, -1.5, frames=200)),
  "receding outer line at 0.35": (lambda k: dict(k=R, **(dict(pl=0.35) if k >= 400 else {})), _walk_out(1, -1.5, frames=200)),
  "an exit peels off on the outside of a left curve (0.8 m at 40 m), its line at 0.45":
    (lambda k: dict(k=-R, **(dict(pr=0.45) if k >= 400 else {})),
     lambda mo, k: _shift(mo, 2, lambda x: 0.8 * min(x / 40.0, 1.0) * min((k - 400) / 200.0, 1.0)) if k >= 400 else None),
  "the outer line misread 1.0 m out at once, at 0.5": (lambda k: dict(k=R, **(dict(pl=0.5) if k >= 400 else {})), _walk_out(1, -1.0, frames=1)),
  "the outer line misread 0.6 m out, at 0.4": (lambda k: dict(k=3e-3, **(dict(pl=0.4) if k >= 400 else {})), _walk_out(1, -0.6, frames=1)),
  "a 4.2 m lane read as one, lines at 0.45": (lambda k: dict(k=R, **(dict(pl=0.45, pr=0.45, width=4.2, e=-0.35) if k >= 400 else {})), None),
  "a 4.5 m lane read as one, lines at 0.45": (lambda k: dict(k=R, **(dict(pl=0.45, pr=0.45, width=4.5, e=-0.5) if k >= 400 else {})), None),
  "a 4.5 m lane read as one, lines at 0.95": (lambda k: dict(k=R, **(dict(width=4.5, e=-0.5) if k >= 400 else {})), None),
  "the car near the outer line, the plan heads back in, lines at 0.45":
    (lambda k: dict(k=R, **(dict(pl=0.45, pr=0.45, e=0.6, psi=0.0225) if k >= 400 else {})), None),
  "near the outer line, steeper": (lambda k: dict(k=R, **(dict(pl=0.45, pr=0.45, e=0.7, psi=0.03) if k >= 400 else {})), None),
}


@pytest.mark.parametrize("name", list(OUTSIDE))
def test_nothing_toward_what_opens_recedes_or_is_misread_on_the_outside(sw, name):
  st, post = OUTSIDE[name]
  on, off = _pair(1200, st, post)
  _same(on, off)                                                          # the build before, to the bit ...
  assert not on["inner"].any() and not on["weak"].any()                   # ... and the inner share itself is 0 there


@pytest.mark.parametrize("e, psi, dk, p", [(-0.5, -0.025, -2.5e-3, 0.45), (-0.5, -0.03, -2.5e-3, 0.45), (-0.4, -0.03, -2.5e-3, 0.5),
                                           (-0.6, -0.035, -3e-3, 0.5)])
def test_an_s_bend_with_the_car_near_the_line_of_the_bend_it_is_in(sw, e, psi, dk, p):
  # in a right bend, a stronger left bend within 3 s; the car right of the centre, the plan left of it ahead: the first
  # form published -0.56 deg toward the nearer line; here the car stands outside of the centre for the coming bend
  on, off = _pair(900, lambda k: dict(k=1.5e-3, dk=dk, **(dict(pl=p, pr=p, e=e, psi=psi) if k >= 400 else {})))
  _same(on, off)
  assert not on["inner"].any()


@pytest.mark.parametrize("p_out, p_in", [(0.45, 0.95), (0.45, 0.45), (0.5, 0.5)])
def test_with_a_short_inner_margin_the_outer_line_does_not_make_the_share(sw, p_out, p_in):
  # the plan 0.45 m inside of a 3.5 m lane (margin to the inner line 0.36 m, wanted 0.50), with and without the outer line
  # 1.0 m out: the share acts on the inner line's shortfall. The outer line only lifts the cap of the wanted margin (never
  # above LANE_INNER_MARGIN_M) and moves the reading of where the car stands - it never makes a shortfall by itself
  st = lambda k: dict(k=R, **(dict(pl=p_out, pr=p_in, py=0.45) if k >= 400 else {}))  # noqa: E731
  a, a0 = _pair(900, st)
  b, b0 = _pair(900, st, _walk_out(1, -1.0, frames=1))
  for on, off in ((a, a0), (b, b0)):
    _same_request(on, off)
    assert not off["inner"].any() and on["inner"][899] > 0.1 and np.all(on["inner"] >= 0.0)   # + = left = outward of a right curve
  assert np.abs(b["inner"]).max() <= np.abs(a["inner"]).max() + 0.35      # (the car reads farther inside of the centre: its weight up to 1)
  nothing = _pair(900, lambda k: dict(k=R, **(dict(pl=p_out, pr=p_in, py=0.25) if k >= 400 else {})), _walk_out(1, -1.0, frames=1))
  _same(*nothing)                                                         # margin 0.56 m: enough, with the outer line anywhere


@pytest.mark.parametrize("lost", [dict(pl=0.1), dict(pl=0.0), dict(pl=0.29), dict(pr=0.1), dict(pr=0.29), dict(pl=0.2, pr=0.2)])
def test_a_share_that_is_on_goes_when_a_line_is_lost(sw, lost):
  # the plan 0.4 m inside of a right curve, the share on; from frame 600 a line (outer = left, inner = right) is lost
  on, off = _pair(800, lambda k: dict(k=3e-3, **(dict(py=0.4) if k >= 300 else {}), **(lost if k >= 600 else {})))
  _same(on, off)                                                          # the build before, to the bit
  assert on["inner"][599] > 0.2 and not on["inner"][720:].any()


@pytest.mark.parametrize("d, p, acts", [(0.8, 0.95, False), (0.8, 0.6, True), (0.8, 0.45, True), (1.2, 0.6, False), (1.2, 0.45, False)])
def test_what_a_misread_inner_line_can_do(sw, d, p, acts):
  # the inner line read d m inward far ahead (0 at the car, d from 40 m), the plan in the lane centre. Weak: the share
  # acts on it as Phase 189 does on a sure one - outward, never past the centre of the lane as read, never beyond
  # straight; a line read more than a quarter of the width inward is the width gate's
  post = lambda mo, k: _shift(mo, 2, lambda x: -d * min(x / 40.0, 1.0)) if k >= 400 else None  # noqa: E731
  on, off = _pair(900, lambda k: dict(k=R, **(dict(pr=p) if k >= 400 else {})), post)
  _same_request(on, off)
  req = np.array([math.degrees(float(on["s"].VM.get_steer_from_curvature(-x["desired_curvature"], V, 0.0))) for x in on["states"]])
  assert np.all(on["inner"] >= 0.0) and np.all(req + on["wh"] <= 1e-6)    # outward only, never beyond straight (a right curve: -)
  assert (np.abs(on["inner"] - off["inner"]).max() > 0.3) == acts
  assert np.abs(on["inner"]).max() <= 1.0                                 # (0.4 m short at 3 s: about 0.9 deg at 72 km/h)


@pytest.mark.parametrize("sg", [1, -1])
def test_the_plan_toward_a_weak_inner_line_is_held_back(sw, sg):
  # what the phase is for: both lines at 0.45, the plan 0.6 m inside
  on, off = _pair(900, lambda k: dict(k=sg * R, **(dict(pl=0.45, pr=0.45, py=sg * 0.6) if k >= 400 else {})))
  _same_request(on, off)
  assert not off["inner"].any() and not off["wh"][450:].any()
  assert sg * on["inner"][899] > 0.2 and np.all(sg * on["inner"] >= 0.0) and np.array_equal(on["weak"], on["inner"])
  assert on["wh"] == pytest.approx(on["part"] + on["inner"], abs=1e-6)


@pytest.mark.parametrize("p, part", [(0.65, 0.5), (0.74, 0.2), (0.5, 1.0), (0.8, 0.0)])
def test_the_log_field_is_the_share_times_the_part_of_the_weight_from_the_weak_schedule(sw, p, part):
  # both lines at p: the normal weight is (p - 0.5) / 0.3, the weak one 1
  on, off = _pair(900, lambda k: dict(k=R, **(dict(pl=p, pr=p, py=0.6) if k >= 300 else {})))
  _same_request(on, off)
  assert on["inner"][899] > 0.2 and on["weak"] == pytest.approx(part * on["inner"], abs=1e-9)
  assert (np.abs(on["inner"] - off["inner"]).max() > 0.05) == (part > 0.0)


@pytest.mark.parametrize("gate", ["leftBlinker", "rightBlinker", "steeringPressed", "lcs"])
def test_blinker_lane_change_and_press_flag_take_it_off_at_once(sw, gate):
  st = lambda k: dict(k=R, **(dict(pl=0.45, pr=0.45, py=0.6) if k >= 300 else {}))  # noqa: E731
  on = lambda k: 600 <= k < 700  # noqa: E731
  r = _chain(900, (lambda k: dict(st(k), lcs=1 if on(k) else 0)) if gate == "lcs" else st, cs_fn=None if gate == "lcs" else (lambda k: {gate: on(k)}))
  w = r["weak"]
  assert w[599] > 0.2 and not w[600:700].any() and w[899] > 0.2 and w[705] < 0.5 * w[599]


@pytest.mark.parametrize("nm", [130.0, -130.0, 300.0])
def test_a_raw_torque_without_the_press_flag_leaves_the_published_value_and_the_car_takes_it_off(sw, nm):
  # controlsd does not read the raw torque for the share: under 130 - 300 Nm without the EPS flag the published value
  # stays; the car controller's hand frames (raw >= 115 Nm: every strict frame) take it off the bus
  st = lambda k: dict(k=R, **(dict(pl=0.45, pr=0.45, py=0.6) if k >= 300 else {}))  # noqa: E731
  cs = lambda k: dict(steeringTorque=nm if 600 <= k < 660 else 0.0)  # noqa: E731
  a, b = Sim(), Sim()
  on = _chain(900, st, cs_fn=cs, car=a)
  cd.LANE_WEAK_SHARE = False
  off = _chain(900, st, cs_fn=cs, car=b)
  assert on["raw"] == off["raw"]
  assert on["weak"][599] > 0.2 and on["weak"][600:660] == pytest.approx(on["weak"][599], abs=1e-4)           # published as before the hand
  assert max(x[2] for x in on["bus"][400:600]) >= 1 and not any(x[2] for x in off["bus"])
  wheel = math.degrees(on["s"].VM.get_steer_from_curvature(-R, V, 0.0))
  for k in range(600, 660):
    (bo, go, qo, _), (bb, gb, _, _) = on["bus"][k], off["bus"][k]
    assert go <= gb + 1e-9 and go * abs(bo - wheel) <= gb * abs(bb - wheel) + 1e-9, k
    assert qo == 0 or abs(bo - wheel) <= abs(bb - wheel) + 1e-9, k
  assert all(x[2] == 0 for x in on["bus"][630:660])


@pytest.mark.parametrize("sg", [1, -1])
def test_not_toward_an_occupied_blind_spot(sw, sg):
  side = "leftBlindspot" if sg > 0 else "rightBlindspot"                 # the outer side: left in a right curve
  st = lambda k: dict(k=sg * R, **(dict(pl=0.45, pr=0.45, py=sg * 0.6) if k >= 300 else {}))  # noqa: E731
  ref = _chain(1100, st)
  r = _chain(1100, st, cs_fn=lambda k: {side: 600 <= k < 650})
  hold = int(round(cd.LANE_AVOID_WITHHELD_BSM_HOLD_S / cd.DT_CTRL))
  assert abs(ref["weak"][600]) > 0.2 and not r["weak"][600:650 + hold].any() and not r["wh"][600:650 + hold].any()
  assert np.all(np.abs(r["weak"]) <= np.abs(ref["weak"]) + 1e-9) and r["raw"] == ref["raw"]


# ---- the request never changes; the kill is the build before ------------------------------------------------------------------

def _weak(sg, p=0.45, py=0.6, k0=300, k1=10 ** 9, kr=R):
  return lambda k: dict(k=sg * kr, **(dict(py=sg * py, pl=p, pr=p) if k0 <= k < k1 else {}))


RUNS = ((900, _weak(1), {}), (900, _weak(-1), {}), (900, _weak(1, p=0.6), dict(width=3.4)), (900, _weak(-1, p=0.35, py=0.5), {}),
        (900, _weak(1, py=-0.3), {}), (1000, _weak(1, k1=700), dict(cs_fn=lambda k: dict(leftBlindspot=600 <= k < 640))),
        (1000, _weak(-1), dict(cs_fn=lambda k: dict(leftBlinker=500 <= k < 560, steeringPressed=700 <= k < 730))),
        (900, lambda k: dict(_weak(1)(k), width=4.3 if k >= 500 else 3.5), {}),
        (900, lambda k: dict(_weak(1, py=0.95)(k), width=4.1 if k >= 500 else 3.5), {}),
        (1000, lambda k: dict(_weak(1)(k), **(dict(fault="nan", pl=NAN, pr=NAN, ystd=NAN) if 600 <= k < 700 else {})), {}),
        (900, _weak(1), dict(lat=lambda k: not 500 <= k < 520)),
        (1000, lambda k: dict(k=2e-3 if k < 500 else -2e-3, py=0.3 if k < 500 else -0.3, pl=0.5, pr=0.45), {}),
        (900, _weak(1, p=0.85, py=0.9), {}), (900, lambda k: dict(k=R, pl=0.95, pr=0.45 if k >= 300 else 0.95, py=0.4), {}),
        (900, lambda k: dict(k=R, pl=0.45 if k >= 300 else 0.95, pr=0.95, py=0.4), {}), (900, lambda k: dict(k=R, pl=0.1 if k >= 500 else 0.6, pr=0.6, py=0.4), {}))
# CarControl bytes, the published share and its two parts, the reasons, steerFlags, the share's states and every other
# plain state of the drives above, written by the controlsd.py of the build before this phase (b5f20cab86)
BASE_DIGEST = "31b5934872f590f034dd4e72"


def _digest(runs):
  h = hashlib.sha256()
  for n, st, kw in runs:
    r = t198._chain(n, st, **kw)
    h.update(b"".join(r["raw"])); h.update(r["wh"].tobytes()); h.update(r["part"].tobytes()); h.update(r["inner"].tobytes())
    h.update(r["why"].tobytes()); h.update(r["sf"].tobytes()); h.update(repr(r["lcw"]).encode()); h.update(repr(r["states"]).encode())
  return h.hexdigest()[:24]


def test_kill_is_the_build_before(sw, before_phase223, before_phase323, before_phase332):
  shipped = _digest(RUNS)
  cd.LANE_WEAK_SHARE = False
  assert _digest(RUNS) == BASE_DIGEST != shipped


def test_killed_it_leaves_no_state_behind(sw):
  cd.LANE_WEAK_SHARE = False
  r = t198._chain(700, _weak(1), lat=lambda k: k < 650)
  assert not [a for a in vars(r["s"]) if a in ("_lc_whn_wf", "_lc_wh_weak")]


@pytest.mark.parametrize("i", range(len(RUNS)))
def test_the_request_and_every_other_state_are_the_same_with_the_switch_on_or_off(sw, i):
  n, st, kw = RUNS[i]
  a, b = _pair(n, st, **kw)
  _same_request(a, b)
  assert not b["weak"].any() and a["wh"] == pytest.approx(a["part"] + a["inner"], abs=1e-6)
  if i in (0, 1, 2, 13, 14):
    assert np.abs(a["inner"] - b["inner"]).max() > 0.15
  if i == 12:
    assert np.array_equal(a["inner"], b["inner"])                         # a plan that leaves the lane: as before


@pytest.mark.parametrize("seed", range(6))
def test_seeded_streams_keep_the_request(sw, seed):
  rng = np.random.default_rng(2100 + seed)
  kr = np.repeat(rng.choice([-3e-3, -1.5e-3, -6e-4, 0.0, 6e-4, 1.5e-3, 3e-3], 12), 100)
  py = np.repeat(rng.uniform(-0.9, 0.9, 24), 50)
  pp = np.repeat(rng.uniform(0.2, 1.0, (48, 2)), 25, axis=0)
  wd = np.repeat(rng.uniform(2.8, 4.8, 12), 100)
  bl = np.repeat(rng.random(24) < 0.1, 50); bs = np.repeat(rng.random((24, 2)) < 0.15, 50, axis=0)
  tq = np.repeat(rng.choice([0.0, 0.0, 0.0, 130.0, -400.0], 24), 50)
  st = lambda k: dict(k=float(kr[k]), py=float(py[k]), pl=float(pp[k, 0]), pr=float(pp[k, 1]), width=float(wd[k]))  # noqa: E731
  cs = lambda k: dict(leftBlinker=bool(bl[k]), leftBlindspot=bool(bs[k, 0]), rightBlindspot=bool(bs[k, 1]),  # noqa: E731
                      steeringTorque=float(tq[k]), steeringPressed=abs(float(tq[k])) > 350.0)
  a, b = _pair(1200, st, cs_fn=cs)
  _same_request(a, b)
  w = a["inner"]
  assert np.isfinite(w).all() and np.abs(a["wh"]).max() <= 5.0
  road = kr[np.arange(1200) // 5 * 5]
  assert np.all(w[np.abs(road) > 1e-3] * np.sign(road[np.abs(road) > 1e-3]) >= -1e-9)   # in a curve: to its outside (+ = left) or 0
  assert not w[bl[:1200]].any() and not w[np.abs(tq[:1200]) > 350.0].any()
  assert not w[(w > 0) & bs[:1200, 0]].any() and not w[(w < 0) & bs[:1200, 1]].any()
  req = np.array([math.degrees(float(a["s"].VM.get_steer_from_curvature(-x["desired_curvature"], V, 0.0))) for x in a["states"]])
  assert np.all((req * (req + w) >= -1e-6) | (np.abs(w) < 1e-9) | (np.abs(req + w) < 0.2))   # the inner share never beyond straight
  #                                                                    (a request that changes side under it: within 0.2 deg, as before)


def test_the_withheld_part_keeps_its_4_0_m_limit(sw):
  # the build before's gate (Phase 191): the withheld part off in a lane read wider than 4.0 m, with weak lines too
  for p in (0.95, 0.6):
    st = lambda k: dict(k=1.5e-3, py=0.85 if k >= 450 else 0.0, width=4.3 if k >= 300 else 3.0, **(dict(pl=p, pr=p) if k >= 300 else {}))  # noqa: E731
    a, b = _pair(700, st)
    assert not a["part"][320:].any() and np.array_equal(a["part"], b["part"]) and a["s"]._lc_wh_wide is True


# ---- resets -------------------------------------------------------------------------------------------------------------------

def test_state_reset(sw):
  r = _chain(700, _weak(1), lat=lambda k: k < 650)                         # lateral off clears the log copies with the share
  s = r["s"]
  assert r["weak"][649] > 0.2 and not r["weak"][650:].any() and (s._lc_whn_wf, s._lc_wh_weak, s._lc_whn) == (0.0, 0.0, 0.0)
  base = _weak(1)
  r = _chain(1000, lambda k: dict(base(k), **(dict(fault="nan") if 600 <= k < 900 else {})))   # a non-finite action: the ramp of the sum
  w = r["weak"]
  assert w[599] > 0.2 and np.all(np.diff(w[600:900]) <= 0.0) and w[899] == 0.0 and np.isfinite(w).all()
  assert r["wh"][600:900] == pytest.approx(w[600:900], abs=1e-6)
  r = _chain(1000, lambda k: dict(base(k), **(dict(fault="nan") if 600 <= k < 900 else {})), cs_fn=lambda k: dict(leftBlindspot=620 <= k < 640))
  assert r["weak"][619] > 0.0 and not r["weak"][620:900].any() and not r["wh"][620:900].any()


# ---- the log field and the extractor column ---------------------------------------------------------------------------------

def test_the_log_field_and_the_extractor_column():
  from openpilot.cereal import custom
  assert custom.CarControlSP.schema.fields["laneShareWeakDeg"].proto.ordinal.explicit == 19
  n0 = len(custom.CarControlSP.new_message().to_bytes())
  assert len(custom.CarControlSP.new_message(laneShareWeakDeg=1.25).to_bytes()) == n0 == 104   # (the word pitchChange1s opened: no byte more; Phase 212's fields: 96 -> 104)
  assert rx.weak_field(types.SimpleNamespace(laneShareWeakDeg=-0.75)) == -0.75 and rx.weak_field(types.SimpleNamespace()) == 0.0
  assert rx.VERSION == 31 and "v26 " in rx.__doc__.splitlines()[0]   # (Phase 212: v27; Phase 214: v28)


def test_the_extractor_reads_the_part_and_an_old_log_reads_zero():
  def msgs(with_field):
    out = []
    for i in range(300):
      t = T0 + i * 0.01
      e, cs = ev(t, "carState"); cs.vEgo = 20.0; out.append(e)
      e, c = ev(t + 0.004, "carControlSP"); c.laneAvoidWithheldDeg = 0.9; c.laneShareWithheldDeg = 0.2
      if with_field:
        c.laneShareWeakDeg = 0.7 if i >= 100 else 0.0
      out.append(e)
    return out
  r = rx.extract(msgs(True))
  assert int(r["version"]) == rx.VERSION and r["cc_share_weak"][150] == pytest.approx(0.7) and not r["cc_share_weak"][:100].any()
  old = rx.extract(msgs(False))
  assert not old["cc_share_weak"].any() and old["cc_share_wh"][150] == pytest.approx(0.2)
