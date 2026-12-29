"""Phase 204 (12-23): the run of the hold-climb freeze decided on 0.1 deg counts (values.py HOLD_CLIMB_COUNTS).

The freeze (Phase 148 / 150 / 152 / 153 / 154) counts a frame toward its onset when |normal wire - wheel| >=
HOLD_CLIMB_MIN_DEG (0.5 deg), in floating point. The wire is counts / 10.0 and the wheel sensor a float32 of counts x 0.1,
so a gap of exactly 5 counts reads 0.4999998 on some wheel values and 0.5000002 on others; where it reads short the frame
is not counted, the run restarts and the freeze starts late or misses the hold, and the gain climbs against a hand that
holds. Two road cases are kept below as logged (the inputs of the freeze step per frame, from the replay of the drives
through the car controller): drive f4 frames 104,760-104,830 (onset 2 frames late: message gain 0.804 instead of 0.696
at -315 Nm) and drive f1 frames 139,690-139,830 (the first hold missed, so the re-grab has nothing to re-enter: 0.764
instead of 0.396 on the frame before the late onset).

HOLD_CLIMB_COUNTS runs the same freeze a second time (same code and constants) with the run decided on the gap in 0.1 deg
counts, and applies its cap as the last min on the message gain. The freeze proper, every other state and the bus angle
are those of the switch off, and the message gain is min(the gain with the switch off, the count-form cap) on every
frame: never above the build without it on the same inputs, by construction. The gain law does not feed the angle here
(the bus angle is identical on every frame of every same-input drive below). It is not a statement about the car, where
the lower gain lets the wheel give way and the inputs then differ: the level is 0.8 x the gain sent before the onset,
and under a firm hand that gain is falling, so a timely onset can hold a higher level than the late onset of the build
without it (test_never_above_is_for_the_same_inputs: a spring hand and a wheel per build). Kill: HOLD_CLIMB_COUNTS =
False = the build before (KILL_DIGEST)."""
import hashlib

import numpy as np
import pytest

from phase_tests.harness import Sim
from phase_tests.test_phase148 import KPH, cfg, src
from opendbc.car.hyundai import carcontroller as ccmod
from opendbc.car.hyundai.values import CarControllerParams as P

GRID = 0.004
# sha256 of _trace(False) on the tree before Phase 204 (474f3856ce, which has no such switch)
KILL_DIGEST = "9000c490e77d0ba9af4b31ec8556a96aba36e20f46dd1ff4b027947098545713"

# the freeze step's inputs per frame as logged: raw column torque (Nm), the normal wire and the wheel sensor in 0.1 deg
# counts (the sensor reaches the controller as float32(counts x 0.1)), the gain before the freeze in 0.004 steps; the EPS
# press flag stands from frame *_EPS_FROM of the window on, the capacitive hand state is *_HOD throughout
F4_TQ = (
  "-133 -127 -127 -124 -124 -117 -117 -90 -97 -97 -101 -104 -107 -116 -128 -140 -149 -159 -150 -172 -203 "
  "-224 -224 -232 -224 -246 -257 -272 -274 -309 -301 -315 -318 -302 -331 -339 -373 -377 -402 -414 -402 -412 "
  "-424 -439 -462 -477 -465 -480 -458 -435 -397 -380 -395 -387 -393 -373 -380 -387 -407 -431 -447 -442 -442 "
  "-442 -443 -447 -463 -453 -443 -443 -448 "
)
F4_WIRE = (
  "-43 -43 -43 -43 -42 -42 -42 -42 -42 -41 -41 -41 -41 -40 -39 -39 -39 -39 -38 -37 -37 -37 -37 -36 -36 -36 "
  "-35 -35 -34 -33 -33 -33 -33 -31 -30 -30 -30 -30 -28 -28 -28 -32 -36 -40 -44 -48 -52 -54 -55 -56 -56 -59 "
  "-60 -63 -66 -66 -70 -74 -78 -82 -82 -86 -90 -94 -98 -102 -106 -110 -114 -118 -122 "
)
F4_WHEEL = (
  "-38 -39 -39 -39 -39 -39 -39 -39 -39 -39 -39 -39 -39 -39 -39 -40 -40 -40 -40 -41 -41 -42 -42 -43 -43 -44 "
  "-44 -45 -45 -46 -46 -47 -48 -48 -48 -49 -49 -50 -50 -50 -50 -51 -51 -51 -52 -53 -53 -54 -55 -56 -56 -59 "
  "-60 -63 -66 -66 -71 -74 -78 -82 -82 -90 -93 -98 -102 -105 -109 -112 -116 -118 -122 "
)
F4_GAIN = (
  "147 148 149 150 150 149 148 147 146 145 144 143 143 144 144 145 145 145 146 147 148 149 150 153 156 160 "
  "164 169 176 184 192 201 211 220 225 226 223 198 173 148 123 98 73 48 38 38 38 15 15 15 15 15 15 15 15 15 "
  "15 15 15 14 14 14 14 14 14 14 14 14 14 14 14 "
)
F4_EPS_FROM, F4_HOD = 41, 3
F1_TQ = (
  "-217 -213 -212 -184 -177 -179 -166 -139 -135 -140 -155 -208 -239 -244 -265 -257 -306 -298 -302 -291 -274 "
  "-290 -299 -285 -266 -229 -197 -175 -156 -138 -112 -123 -125 -128 -131 -130 -130 -123 -123 -116 -101 -102 "
  "-97 -93 -92 -90 -91 -87 -87 -82 -68 -65 -64 -73 -59 -57 -60 -73 -80 -77 -76 -74 -83 -73 -74 -75 -73 -77 "
  "-76 -75 -83 -87 -90 -93 -122 -138 -146 -135 -147 -153 -155 -156 -149 -177 -169 -174 -182 -174 -198 -223 "
  "-240 -227 -227 -249 -270 -310 -314 -322 -282 -293 -301 -294 -294 -264 -292 -324 -334 -334 -335 -341 -343 "
  "-334 -298 -291 -287 -294 -280 -262 -232 -218 -205 -206 -207 -190 -215 -201 -198 -197 -194 -194 -169 -151 "
  "-134 -99 -130 -130 -124 -124 -87 -55 -41 "
)
F1_WIRE = (
  "-1 -1 -1 -1 -1 -1 -1 -1 -1 -1 -1 -1 -1 -3 -4 -6 -8 -9 -11 -13 -14 -16 -18 -20 -20 -20 -20 -20 -20 -20 "
  "-20 -20 -22 -22 -22 -22 -22 -22 -22 -22 -21 -21 -20 -20 -20 -19 -19 -17 -17 -17 -17 -17 -15 -15 -15 -15 "
  "-15 -14 -14 -14 -14 -14 -13 -13 -13 -13 -13 -13 -13 -13 -13 -13 -13 -13 -13 -13 -13 -13 -13 -13 -13 -13 "
  "-13 -13 -13 -13 -13 -15 -15 -15 -15 -15 -15 -15 -15 -15 -15 -13 -13 -12 -12 -12 -10 -10 -10 -10 -8 -8 -8 "
  "-8 -7 -6 -6 -6 -6 -6 -6 -6 -6 -6 -6 -6 -6 -6 -6 -6 -6 -6 -6 -6 -6 -4 -4 -4 -4 -4 -3 -3 -3 -3 -2 "
)
F1_WHEEL = (
  "14 12 10 9 7 6 4 1 1 -1 -3 -5 -8 -9 -12 -13 -15 -17 -18 -19 -21 -21 -21 -22 -22 -22 -22 -22 -22 -22 -21 "
  "-21 -21 -21 -21 -21 -21 -21 -21 -21 -21 -21 -21 -21 -21 -21 -21 -21 -21 -21 -21 -21 -21 -21 -21 -21 -21 "
  "-21 -21 -21 -21 -21 -21 -21 -21 -21 -21 -21 -21 -21 -21 -21 -21 -21 -21 -21 -21 -21 -21 -21 -21 -21 -21 "
  "-21 -21 -21 -21 -21 -21 -21 -21 -21 -21 -21 -22 -22 -22 -23 -23 -23 -24 -24 -24 -24 -25 -25 -26 -26 -26 "
  "-26 -26 -26 -26 -26 -26 -26 -26 -26 -26 -26 -26 -26 -26 -26 -26 -26 -26 -26 -26 -26 -25 -25 -23 -23 -22 "
  "-22 -21 -20 -20 -20 -19 "
)
F1_GAIN = (
  "10 15 19 21 27 31 41 51 60 61 62 63 66 68 66 69 67 65 63 61 63 61 59 60 61 62 63 64 65 66 67 68 69 70 71 "
  "72 73 74 75 76 77 78 79 80 81 82 83 84 85 86 87 88 90 92 94 96 98 101 104 107 110 113 116 119 122 125 "
  "128 131 134 137 140 143 146 149 152 155 158 161 164 167 170 173 176 179 182 185 188 190 192 194 194 191 "
  "187 184 180 177 173 170 166 163 159 156 152 149 145 142 138 135 131 128 124 121 120 120 120 120 120 120 "
  "120 120 120 120 120 120 120 120 120 120 120 120 120 120 120 120 120 120 120 120 120 120 120 "
)
F1_EPS_FROM, F1_HOD = 141, 3

F4_FIRST, F1_FIRST = 104760, 139690     # the drive frame of the first row


def rows_of(tq, wire, wheel, gain, eps_from, hod):
  tq, wire, wheel, gain = (np.array(x.split(), dtype=int) for x in (tq, wire, wheel, gain))
  assert len(tq) == len(wire) == len(wheel) == len(gain)
  return [(float(tq[k]), int(wire[k]), int(wheel[k]), k >= eps_from, hod, gain[k] * GRID) for k in range(len(tq))]


F4 = rows_of(F4_TQ, F4_WIRE, F4_WHEEL, F4_GAIN, F4_EPS_FROM, F4_HOD)
F1 = rows_of(F1_TQ, F1_WIRE, F1_WHEEL, F1_GAIN, F1_EPS_FROM, F1_HOD)


def sensor(count):
  """the wheel sensor value the controller gets for a 0.1 deg count"""
  return float(np.float32(count * 0.1))


def bare(rows, on):
  """the freeze step alone on logged inputs, called as create_canfd_msgs calls it (the freeze proper with its own gain
  of the frame before, then the count-form instance from the same inputs, then the last min). Per frame: (message gain,
  float-form on, count-form on, float-form cap, count-form cap, count-form level, count-form re-grab)"""
  out = []
  with cfg(HOLD_CLIMB_COUNTS=on):
    cc = Sim().cc
    for tq, wire, wheel, eps, hod, g in rows:
      err = wire / 10.0 - sensor(wheel)
      cc.aci_gain_wire = cc.hcf_norm_last
      o = cc._hold_climb_freeze(g, True, tq, err, eps, hod)
      if on:
        cc._hold_climb_counts(g, True, tq, err, eps, hod)
      cc.hcf_norm_last = o
      m = cc.hcc_cap if (on and cc.hcc_cap is not None and o > cc.hcc_cap + 1e-9) else o
      st = cc.hcc_st
      out.append((m, bool(cc.hcf_on), bool(st[1]), cc.hcf_cap, cc.hcc_cap, st[5], bool(st[11])))
  return out


def edges(flags, first=0):
  f = np.array(flags, dtype=bool)
  return [first + int(k) for k in np.flatnonzero(f[1:] & ~f[:-1]) + 1]


# ====================================================================== constants / source
@pytest.mark.usefixtures("before_phase220")
def test_constants():
  assert P.HOLD_CLIMB_COUNTS is True
  # the owner's freeze settings and the press thresholds are untouched: only WHEN the run counts changes
  assert P.HOLD_CLIMB_FREEZE is True and P.HOLD_CLIMB_RELEASE_RAMP is True
  assert (P.HOLD_CLIMB_NM, P.HOLD_CLIMB_RELEASE_NM, P.HOLD_CLIMB_FRAMES, P.HOLD_CLIMB_FRAMES_HOD0) == (150.0, 120.0, 10, 30)
  assert P.HOLD_CLIMB_MIN_DEG == 0.5
  assert (P.HOLD_CLIMB_SOFT, P.HOLD_CLIMB_SOFT_FLAT, P.HOLD_CLIMB_RATCHET) == (True, True, True)
  assert (P.HOLD_CLIMB_SCALE, P.HOLD_CLIMB_DROP_RATE, P.HOLD_CLIMB_RETURN_FRAMES) == (0.8, 0.02, 20)
  assert (P.HOLD_CLIMB_RELEASE_FRAMES, P.HOLD_CLIMB_RELEASE_HARD_NM) == (15, 80.0)
  assert (P.HOLD_CLIMB_RATCHET_FLOOR, P.HOLD_CLIMB_REGRAB_FRAMES) == (0.5, 100)
  assert (P.ACIGAIN_PRESS_RAW_NM, P.FAST_RETURN_TOP_NM, P.FAST_RETURN_NM) == (350.0, 280.0, 120.0)


def test_source_both_comparisons_and_the_last_min():
  s = src("opendbc_repo/opendbc/car/hyundai/carcontroller.py")
  flt = "opp = a >= P.HOLD_CLIMB_NM and abs(e) >= P.HOLD_CLIMB_MIN_DEG and t * e < 0.0 and not eps_press"
  cnt = "opp = a >= P.HOLD_CLIMB_NM and abs(cnt) >= P.HOLD_CLIMB_MIN_DEG * 10.0 - 1e-6 and t * cnt < 0.0 and not eps_press"
  for name in ("  def _hold_climb_freeze(", "  def _hold_climb_soft("):     # both places that decide the run
    i = s.index(name)
    f = s[i:s.index("\n  def ", i + 10)]
    assert f.count(flt) == 1 and f.count(cnt) == 1
    assert f.index("if cnt is None:") < f.index(flt) < f.index(cnt)       # the float form whenever no counts are passed
  # the count-form instance is the same function on its own registers; nothing but the last min reads its cap
  i = s.index("  def _hold_climb_counts(")
  f = s[i:s.index("\n  def ", i + 10)]
  assert "self._hold_climb_freeze(gain_in, active, tq_raw, err, eps_press, hod, cnt)" in f
  assert "if not (P.HOLD_CLIMB_COUNTS and P.HOLD_CLIMB_FREEZE) or self.p145_kind is not None:\n      return" in f
  assert s.count("self.hcc_cap") == 5 and s.count("_hold_climb_counts(") == 3   # set at rest, set by the step, the last min
  # the last min sits after every gain step and before the message is packed; no hands-on-detection state in it
  i = s.index("    self.hcc_bound = False\n    if (CarControllerParams.HOLD_CLIMB_COUNTS and self.hcc_cap is not None")
  j = s.index("can_sends.extend(hyundaicanfd.create_steering_messages(", i)
  assert s.rindex("gain_tx, bus_tx = self._preturn_off_wire(") < i
  # (Phase 319, later: its step is one more min after it; nothing else sets the gain in between)
  assert s[s.index("True\n", i):j].count("gain_tx =") == s[i:j].count("gain_tx = self._grab_gain_fall(") == 1
  assert "hod" not in s[i:s.index("True\n", i)]
  assert ccmod._P204_HCC == frozenset(('hcc_st', 'hcc_last', 'hcc_cap', 'hcc_bound'))
  assert "k in _P204_HCC" in s[s.index("  def _p145_same("):s.index("  def _p145_guard(")]
  cc = Sim().cc
  assert all(k in vars(cc) for k in ccmod._P204_HCC) and cc.hcc_st == ccmod._HCC_REST and cc.hcc_cap is None


# ====================================================================== the two road cases
def test_road_f4_onset_two_frames_late():
  off, on = bare(F4, False), bare(F4, True)
  k = lambda frame: frame - F4_FIRST
  # frames 104,781-104,782: wire -3.7, wheel -4.2 = -4.19999981: 5 counts, 0.4999998 deg - the float run starts 2 late
  assert [(F4[k(f)][1], F4[k(f)][2]) for f in (104781, 104782)] == [(-37, -42)] * 2
  assert -3.7 - sensor(-42) < 0.5 and abs(-3.7 - sensor(-42) - 0.5) < 1e-6
  assert edges([r[1] for r in off], F4_FIRST) == [104792] and edges([r[2] for r in on], F4_FIRST) == [104790]
  assert [round(off[k(f)][0], 3) for f in (104790, 104791, 104792)] == [0.768, 0.804, 0.784]
  assert [round(on[k(f)][0], 3) for f in (104790, 104791, 104792)] == [0.716, 0.696, 0.676]
  assert F4[k(104791)][0] == -315.0 and on[k(104790)][5] == pytest.approx(0.588, abs=1e-9)   # 0.8 x 0.736 sent before it
  lower = [F4_FIRST + i for i in range(len(off)) if on[i][0] < off[i][0] - 1e-9]
  assert lower == list(range(104790, 104800))
  _never_above(off, on)


def test_road_f1_missed_hold_and_regrab():
  off, on = bare(F1, False), bare(F1, True)
  k = lambda frame: frame - F1_FIRST
  # frame 139,711: wire -1.6, wheel -2.1 = -2.0999999: the tenth frame of the run reads 0.4999999 and the float run
  # restarts; the hand eases before ten more frames stand, so the float form misses this hold
  assert (F1[k(139711)][1], F1[k(139711)][2]) == (-16, -21) and -1.6 - sensor(-21) < 0.5
  assert edges([r[1] for r in off], F1_FIRST) == [139782]
  assert edges([r[2] for r in on], F1_FIRST) == [139711, 139769]
  assert [on[k(f)][6] for f in (139711, 139769)] == [False, True]            # the second one is the Phase 154 re-grab
  assert [on[k(f)][5] for f in (139711, 139769)] == [pytest.approx(0.2, abs=1e-9)] * 2    # with the level of the hold before
  assert edges([not r[2] for r in on], F1_FIRST)[:1] == [139740]              # the count form's release in between
  # the frame before the float form's late onset (13 frames after the re-grab): 0.764 against 0.396 at -227 Nm
  assert (round(off[k(139781)][0], 3), round(on[k(139781)][0], 3), F1[k(139781)][0]) == (0.764, 0.396, -227.0)
  d = [off[i][0] - on[i][0] for i in range(len(off))]
  assert max(d) == pytest.approx(0.408, abs=1e-9) and F1_FIRST + int(np.argmax(d)) == 139791
  assert sum(x > 1e-9 for x in d) == 95
  _never_above(off, on)


def _never_above(off, on):
  for a, b in zip(off, on):
    assert b[0] <= a[0] + 1e-12
    assert (a[1], a[3]) == (b[1], b[3])                  # the freeze proper is the one of the switch off
    assert b[0] == pytest.approx(a[0] if b[4] is None else min(a[0], b[4]), abs=1e-12)


def test_lottery_of_the_float_form():
  """the same hold (torque, gain, a gap of exactly 5 counts) on two wheel values 0.1 deg apart: the float form freezes on
  one and not on the other; the count form freezes on both, on the same frame, at the same gains"""
  assert -3.7 - sensor(-42) < 0.5 < -3.8 - sensor(-43)
  def hold(wire, wheel):
    return [(0.0, wire, wire, False, -1, 0.5 + 0.004 * min(k, 100)) for k in range(30)] + \
           [(-220.0, wire, wheel, False, -1, 0.62 + 0.004 * min(k, 80)) for k in range(120)]
  a_off, b_off = bare(hold(-37, -42), False), bare(hold(-38, -43), False)
  a_on, b_on = bare(hold(-37, -42), True), bare(hold(-38, -43), True)
  assert edges([r[1] for r in a_off]) == [] and edges([r[1] for r in b_off]) == [39]
  assert max(r[0] for r in a_off) == pytest.approx(0.94, abs=1e-9)           # off, short side: the gain climbs all the way
  assert max(r[0] for r in b_off[39:]) <= 0.656 + 1e-9                        # off, long side: held at the onset's gain
  assert edges([r[2] for r in a_on]) == edges([r[2] for r in b_on]) == [39]
  assert [r[0] for r in a_on] == [r[0] for r in b_on] == [r[0] for r in b_off]


@pytest.mark.parametrize("gap,expect", [(4, (None, None)), (5, (None, 39)), (6, (39, 39))])
def test_gaps_of_4_5_6_counts(gap, expect):
  """on a wheel value whose float32 falls short of its count (-4.2): 0.4 deg never counts, 0.6 deg always, 0.5 deg only
  in the count form"""
  rows = [(0.0, -42 + gap, -42 + gap, False, -1, 0.5)] * 30 + [(-220.0, -42 + gap, -42, False, -1, 0.6)] * 60
  r = bare(rows, True)
  first = lambda fl: (edges(fl) or [None])[0]
  assert (first([x[1] for x in r]), first([x[2] for x in r])) == expect


@pytest.mark.usefixtures("before_phase220")
def test_side_from_the_counts_and_press_flag():
  rows = [(220.0, -37, -42, False, -1, 0.6)] * 40      # the hand pushes WITH op (wire above the wheel, torque positive)
  assert not any(x[2] for x in bare(rows, True))
  rows = [(-220.0, -37, -42, True, -1, 0.6)] * 40      # the EPS press flag stands: the press machines own the frame
  assert not any(x[2] for x in bare(rows, True))
  rows = [(-149.0, -37, -42, False, -1, 0.6)] * 40     # below HOLD_CLIMB_NM
  assert not any(x[2] for x in bare(rows, True))
  rows = [(-220.0, -37, -42, False, 0, 0.6)] * 40      # the capacitive state reads 0: the existing 30-frame run, as before
  assert edges([x[2] for x in bare(rows, True)]) == [29]


# ====================================================================== through the controller
def plan(seed, n=1500):
  """segments (kind, frames, side, gap in counts, torque, command offset in counts): in a 'hold' a hand keeps the wheel
  exactly gap counts from the normal wire of the frame before, against op; otherwise the wheel walks to the wire under a
  lighter or no hand. The command moves a few counts between holds, so the holds stand on different wheel values"""
  rng = np.random.default_rng(seed)
  segs, k = [('free', 150, 1, 0, 0.0, 0)], 150
  while k < n:
    ln, side, dc = int(rng.integers(25, 160)), int(rng.choice([-1, 1])), int(rng.integers(-6, 7))
    gap, tq = int(rng.choice([4, 5, 5, 5, 6])), float(rng.choice([160, 200, 240, 300, 340]))
    segs.append(('hold', ln, side, gap, tq, dc))
    rest = int(rng.choice([3, 8, 20, 40, 90, 160]))        # a release: short ones are re-grabs inside the 1 s window
    segs.append((str(rng.choice(['free', 'light'])), rest, side, gap, float(rng.choice([0, 60, 100, 130])), dc))
    k += ln + rest
  return segs


def drive(segs, on, wheel0=-42, cmd_c=-37, feed=None, v_kph=60.0):
  """closed loop when feed is None (a hold frame's wheel = the wire of the frame before -/+ gap counts); with feed (the
  wheel counts, torques and commands of such a run) open loop on exactly those inputs. Returns (rows, inputs); a row =
  (active, bus angle, message gain, normal wire, freeze on, freeze cap, freeze run, count-form registers, count-form
  cap, count-form bound, guard flags)"""
  rows, inp = [], []
  with cfg(HOLD_CLIMB_COUNTS=on):
    s = Sim()
    cc, wc, k = s.cc, wheel0, 0
    for kind, ln, side, gap, tq, dc in segs:
      for _ in range(ln):
        if feed is None:
          wire_c = int(round(cc.tx_angle_last * 10.0))
          if kind == 'hold':
            wc, t = wire_c - side * gap, -side * tq
          else:
            wc, t = wc + int(np.sign(wire_c - wc)), -side * tq
          c = cmd_c + dc
        else:
          wc, t, c = feed[k]
        inp.append((wc, t, c))
        s.step(v=v_kph * KPH, tq=t, wheel=wc * 0.1, cmd=c / 10.0, lat_active=True, cruise_enabled=True, lane_prob_min=1.0)
        m = s.lkas_alt()
        rows.append((int(m['LKAS_ANGLE_ACTIVE']), float(m['ADAS_StrAnglReqVal']), float(m['ADAS_ACIAnglTqRedcGainVal']),
                     float(cc.tx_angle_last), bool(cc.hcf_on), cc.hcf_cap, int(cc.hcf_run),
                     getattr(cc, 'hcc_st', None), getattr(cc, 'hcc_cap', None), bool(getattr(cc, 'hcc_bound', False)),
                     int(cc.guard_flags)))
        k += 1
  return rows, inp


def both(seed):
  segs = plan(seed)
  off, inp = drive(segs, False, wheel0=-42 - seed, cmd_c=-37 - seed)
  on, inp2 = drive(segs, True, feed=inp)
  assert inp2 == inp
  return off, on, inp


@pytest.mark.usefixtures("before_phase325")   # (Phase 325, later: reads the message gain as the chain's last gain)
@pytest.mark.usefixtures("before_phase319")   # (Phase 319, later: reads the message gain as the chain's last gain)
@pytest.mark.parametrize("seed", range(8))
def test_property_never_above_and_the_count_form_decides(seed):
  off, on, inp = both(seed)
  run_c = run_f = 0
  n = dict(lower=0, short=0, beyond=0, count_only=0, bound=0)
  for k, (a, b) in enumerate(zip(off, on)):
    wc, t, _ = inp[k]
    # the bus angle, the normal wire and the freeze proper are those of the switch off (the gain does not feed the angle)
    assert (a[0], a[1], a[3]) == (b[0], b[1], b[3]) and a[4:7] == b[4:7], k
    # the message gain: never above, and exactly min(the gain with the switch off, the count-form cap)
    assert b[2] <= a[2] + 1e-9, k
    assert b[2] == pytest.approx(a[2] if b[8] is None else min(a[2], b[8]), abs=1e-9), k
    assert b[9] == (b[2] < a[2] - 1e-9) and (not b[9] or b[10] & ccmod.GF_HOLD_FREEZE), k
    # an independent count of the run from the frame's inputs: the gap of the normal wire and the wheel in counts
    cnt = int(round(b[3] * 10.0)) - wc
    e = b[3] - sensor(wc)
    oc = abs(t) >= P.HOLD_CLIMB_NM and abs(cnt) >= 5 and t * cnt < 0
    of = abs(t) >= P.HOLD_CLIMB_NM and abs(e) >= P.HOLD_CLIMB_MIN_DEG and t * e < 0.0
    assert not of or oc, k                              # on the grid the count form counts every frame the float form does
    live = b[0] == 2
    run_c = run_c + 1 if (oc and live) else 0
    run_f = run_f + 1 if (of and live) else 0
    st = b[7]
    assert st[0] == run_c and b[6] == run_f, k          # the count-form run is the one the counts say; the float run as before
    was = bool(on[k - 1][7][1]) if k else False
    if st[1] and not was:                               # a count-form onset: the tenth frame of its run, or a re-grab
      assert run_c == P.HOLD_CLIMB_FRAMES or (st[11] and run_c >= 1), k
    if run_c >= P.HOLD_CLIMB_FRAMES:
      assert st[1], k                                   # ten frames of the count-form run: frozen on that frame
    if abs(cnt) == 5 and oc:
      n['short' if not of else 'beyond'] += 1
    n['lower'] += b[2] < a[2] - 1e-9
    n['count_only'] += st[1] and not b[4]
    n['bound'] += b[9]
  # the drive holds at exactly 5 counts on wheel values of both kinds, and the count form acts where the float form does not
  assert n['short'] > 20 and n['beyond'] > 20 and n['count_only'] > 0 and n['lower'] > 0, n


def test_exact_gap_holds_through_the_controller():
  """a hand holds the wheel exactly 0.4 / 0.5 / 0.6 deg from the wire for 1 s, on twelve neighbouring wheel values: at 0.4
  neither form freezes, at 0.6 both on the same frame; at 0.5 the count form always on the tenth frame, the float form
  only where the float32 wheel value falls beyond its count"""
  seen = {4: set(), 5: set(), 6: set()}
  for base in range(12):
    for gap in (4, 5, 6):
      segs = [('free', 150, 1, 0, 0.0, 0), ('hold', 100, 1, gap, 220.0, 0), ('free', 60, 1, 0, 0.0, 0)]
      off, inp = drive(segs, False, wheel0=-42 - base, cmd_c=-37 - base)
      on, _ = drive(segs, True, feed=inp)
      cnts = [int(round(on[k][3] * 10.0)) - inp[k][0] for k in range(150, 250)]
      if len(set(cnts[1:])) != 1:
        continue                                          # the wire moved under this hold: not an exact-gap case
      assert cnts[1] == gap
      short = on[200][3] - sensor(inp[200][0]) < gap / 10.0
      f_on, c_on = edges([r[4] for r in off]), edges([r[7][1] for r in on])
      first = 150 + (1 if cnts[0] != gap else 0) + P.HOLD_CLIMB_FRAMES - 1
      if gap == 4:
        assert f_on == c_on == []
      elif gap == 6:
        assert f_on == c_on == [first]
      else:
        assert c_on == [first] and f_on == ([] if short else [first])
        if short:                                         # the hold the float form misses: the count form lowers the gain
          assert any(b[2] < a[2] - 1e-9 for a, b in zip(off[first:250], on[first:250]))
      assert all(b[2] <= a[2] + 1e-9 and (a[0], a[1]) == (b[0], b[1]) for a, b in zip(off, on))
      seen[gap].add(short)
  assert seen[5] == {True, False} and seen[4] and seen[6]


def test_a_frame_that_is_not_active_puts_the_count_form_at_rest():
  """a hold only the count form sees (a gap of exactly 5 counts on a wheel value that reads short), lateral off for 10
  frames inside it with the hand still on: on those frames the count-form registers are at rest and it has no cap, and
  after re-engaging the message gain is the one of the switch off until a fresh run reaches its onset (the old hold and
  its cap do not carry over a disengage)"""
  t0, t1, off0, off1, n = 300, 520, 450, 460, 560

  def run(on):
    rows = []
    with cfg(HOLD_CLIMB_COUNTS=on):
      s = Sim()
      cc, wc = s.cc, -38
      for f in range(n):
        wire_c = int(round(cc.tx_angle_last * 10.0))
        away = off0 <= f < off1
        if away:
          tq = -220.0                                       # the hand stays, the wheel stands
        elif t0 <= f < t1:
          wc, tq = wire_c - 5, -220.0
        else:
          wc, tq = wc + int(np.sign(wire_c - wc)), 0.0
        s.step(v=70.0 * KPH, tq=tq, wheel=wc * 0.1, cmd=-3.8, lat_active=not away, cruise_enabled=True, lane_prob_min=1.0)
        m = s.lkas_alt()
        rows.append((int(m['LKAS_ANGLE_ACTIVE']), float(m['ADAS_StrAnglReqVal']), float(m['ADAS_ACIAnglTqRedcGainVal']),
                     bool(cc.hcf_on), cc.hcc_st, cc.hcc_cap))
    return rows

  off, on = run(False), run(True)
  c_on = edges([r[4][1] for r in on])
  first, again = t0 + P.HOLD_CLIMB_FRAMES - 1, off1 + P.HOLD_CLIMB_FRAMES - 1
  assert not any(r[3] for r in on[:off0]) and c_on[0] == first          # the float form misses it, the count form holds it
  assert on[off0 - 1][2] < off[off0 - 1][2] - 0.1 and on[off0 - 1][5] is not None
  for k in range(off0, off1):                                           # not active: at rest, no cap
    assert on[k][0] != 2 and on[k][4] == ccmod._HCC_REST and on[k][5] is None, k
  assert [k for k in c_on if k >= off1][:1] == [again]                   # a fresh run: its tenth frame
  for k in range(off0, again):
    assert abs(on[k][2] - off[k][2]) < 1e-9, k
  assert on[again][2] < off[again][2] - 1e-9
  assert all(b[2] <= a[2] + 1e-9 and a[:2] == b[:2] for a, b in zip(off, on))


def spring_hand(on, feed=None, n=620, v_kph=80.0, base=-3.7, km=15.0, kh=5.0, gap=0.5, tq_goal=250.0, t0=250, ln=330,
                lag=0.5):
  """a wheel that answers the force, one per build: the wheel rate follows km x gain x (bus - wheel) + kh x (hand target -
  wheel) through a first-order lag, the column torque is kt x (hand target - wheel). The hand comes on over 0.3 s at
  frame t0, against op, and leaves over its last 0.15 s; its target and kt are set so that at a gain of 0.7 the wheel
  stands `gap` deg from the bus angle under tq_goal Nm. With feed (the torques and wheel counts of such a run) open
  loop on exactly those inputs. A row = (message gain, bus angle, wheel count, torque, float-form on, count-form on,
  float-form level, count-form level)"""
  d = -gap * (km * 0.7 + kh) / kh
  kt = tq_goal / (abs(d) - gap)
  rows = []
  with cfg(HOLD_CLIMB_COUNTS=on):
    s = Sim()
    cc, w, rate, bus, gain, act = s.cc, base, 0.0, base, 0.0, False
    for f in range(n):
      if feed is None:
        tq, want = 0.0, km * (gain if act else 0.0) * (bus - w)
        if t0 <= f < t0 + ln:
          tgt = base + d * min(1.0, (f - t0 + 1) / 30.0, max(0.0, (t0 + ln - f) / 15.0))
          tq = float(np.clip(kt * (tgt - w), -900.0, 900.0))
          want += kh * (tgt - w)
        rate += (want - rate) * lag
        w += rate * 0.01
        wc = int(round(w * 10.0))
      else:
        tq, wc = feed[f]
      s.step(v=v_kph * KPH, tq=tq, wheel=wc * 0.1, cmd=base, lat_active=True, cruise_enabled=True, lane_prob_min=1.0)
      m = s.lkas_alt()
      act = m['LKAS_ANGLE_ACTIVE'] == 2
      bus, gain = float(m['ADAS_StrAnglReqVal']), float(m['ADAS_ACIAnglTqRedcGainVal'])
      rows.append((gain, bus, wc, tq, bool(cc.hcf_on), bool(cc.hcc_st[1]), cc.hcf_flat, cc.hcc_st[5]))
  return rows


@pytest.mark.usefixtures("before_phase319")   # (Phase 319, later: reads the message gain as the chain's last gain)
def test_never_above_is_for_the_same_inputs():
  """the limit of 'never above the build without it': it holds frame by frame on the same inputs, not between two cars.
  A model, not the road: each build has its own wheel, which gives way to the force, and the hand is a spring. With
  the switch on the count form starts on time; the lower gain lets the wheel give one count, the torque and the later
  frames differ, and the level the timely onset holds (0.8 x the gain sent before it, which is falling under a firm
  hand) is above the level of the late onset of the build without it. Here: the count form starts at frame 288 and
  holds 0.752. The build without it has no freeze until frame 365 (its gain between 1.0 and 0.756 meanwhile: the 77
  frames where the switch-on run is below it, by up to 0.248), then holds 0.604 to the let-go on a wheel one count
  further from the bus angle: the 206 frames where the switch-on run is above it, by up to 0.148 (frames with 120 Nm
  or more in both runs; mean gain over them 0.767 with the switch on, 0.704 without)"""
  off, on = spring_hand(False), spring_hand(True)
  # (a) the same inputs: a switch-off controller fed the torque and the wheel of the switch-on run is never below it,
  # with the same bus angle
  same = spring_hand(False, feed=[(r[3], r[2]) for r in on])
  assert all(b[0] <= a[0] + 1e-9 and a[1] == b[1] for a, b in zip(same, on))
  assert any(b[0] < a[0] - 1e-9 for a, b in zip(same, on))
  # (b) a wheel per build: above the switch-off run on frames with 120 Nm or more in both
  up = [b[0] - a[0] for a, b in zip(off, on) if abs(a[3]) >= 120.0 and abs(b[3]) >= 120.0 and b[0] > a[0] + 0.02]
  assert len(up) >= 100 and 0.04 < max(up) <= 0.15, (len(up), max(up, default=0.0))
  assert any(a[2] != b[2] for a, b in zip(off, on))                    # the two wheels are not at the same count
  c_on, f_off = edges([r[5] for r in on]), edges([r[4] for r in off])
  assert len(c_on) == len(f_off) == 1 and c_on[0] < f_off[0]           # the timely onset and the late one
  assert on[c_on[0]][7] > off[f_off[0]][6] + 0.1                       # the timely one holds the higher level


def _state_diff(a, b, path=""):
  """the names of every plain value, container or clone state that differs between two controllers (the count-form
  instance's own four names left out, and the log record of Phase 205, which holds the gain sent and the cap's own bit:
  the caller compares it place by place)"""
  out = []
  for k, v in vars(a).items():
    if k in ccmod._P204_HCC or k in ccmod._P205_LOG:
      continue
    w = vars(b).get(k)
    if isinstance(v, ccmod.CarController):
      out += _state_diff(v, w, path + k + ".") if isinstance(w, ccmod.CarController) else [path + k]
    elif isinstance(v, float):
      if not (isinstance(w, float) and (v == w or (v != v and w != w))):
        out.append(path + k)
    elif v is None or isinstance(v, (bool, int, str, tuple)):
      if type(v) is not type(w) or v != w:
        out.append(path + k)
    elif isinstance(v, (list, dict, set)) or type(v).__name__ == 'deque':
      if type(v) is not type(w) or list(v) != list(w):
        out.append(path + k)
  return out


@pytest.mark.usefixtures("before_phase319")   # (Phase 319, later: reads the message gain as the chain's last gain)
@pytest.mark.usefixtures("before_phase217")   # (Phase 217, later: the press floor held off - the controller's whole state against a build without the floor's registers)
@pytest.mark.usefixtures("before_phase214")   # (Phase 214, later: its log state hand_log follows the gain sent, which this switch changes - held off)
@pytest.mark.parametrize("seed", [0, 5])
def test_every_other_state_is_the_one_of_the_switch_off(seed):
  """two controllers side by side on the same inputs, one with the switch off: after every frame all of the controller's
  state except the count-form instance's own registers is equal (the freeze proper, the gain chain, the post-steps, the
  Phase 145 clones), and so are the messages except the LKAS_ALT gain. The log record (gain_log, read by nothing): the
  three places before the cap and every other bit are equal, the gain sent is not above, and the cap's own bit
  (GC_HOLD_COUNTS) stands exactly where the cap lowered the message gain"""
  segs = plan(seed, n=700)
  _, inp = drive(segs, False, wheel0=-42 - seed, cmd_c=-37 - seed)
  sa, sb = Sim(), Sim()
  lower = 0
  for wc, t, c in inp:
    msgs = []
    for sim, on in ((sa, False), (sb, True)):
      with cfg(HOLD_CLIMB_COUNTS=on):
        sim.step(v=60.0 * KPH, tq=t, wheel=wc * 0.1, cmd=c / 10.0, lat_active=True, cruise_enabled=True, lane_prob_min=1.0)
      msgs.append(sim.last_msgs)
    assert _state_diff(sa.cc, sb.cc) == []
    la, lb = sa.cc.gain_log, sb.cc.gain_log
    assert la[0] & 0xFFFFFF == lb[0] & 0xFFFFFF and lb[0] >> 24 <= la[0] >> 24 and la[1] == lb[1] & ~ccmod.GC_HOLD_COUNTS
    assert bool(lb[1] & ccmod.GC_HOLD_COUNTS) == bool(sb.cc.hcc_bound) and (lb[0] >> 24 == la[0] >> 24 or sb.cc.hcc_bound)
    assert not la[1] & ccmod.GC_HOLD_COUNTS
    assert len(msgs[0]) == len(msgs[1])
    for x, y in zip(msgs[0], msgs[1]):
      if x[0] == "LKAS_ALT":
        gx, gy = x[2]["ADAS_ACIAnglTqRedcGainVal"], y[2]["ADAS_ACIAnglTqRedcGainVal"]
        assert gy <= gx + 1e-12 and {k: v for k, v in x[2].items() if k != "ADAS_ACIAnglTqRedcGainVal"} == \
               {k: v for k, v in y[2].items() if k != "ADAS_ACIAnglTqRedcGainVal"}
        lower += gy < gx - 1e-9
      else:
        assert x == y
  assert lower > 0


# ====================================================================== kill switch
def _trace(on):
  h = hashlib.sha256()
  for seed in (1, 2, 3):
    segs = plan(seed, n=900)
    _, inp = drive(segs, False, wheel0=-42 - seed, cmd_c=-37 - seed)
    rows, _ = drive(segs, on, feed=inp)
    for r in rows:
      h.update(b"%d,%.4f,%.4f,%.4f,%d,%d;" % (r[0], r[1], r[2], r[3], r[4], r[10]))
  return h.hexdigest()


@pytest.mark.usefixtures("before_phase325")   # (Phase 325, later: digests of an earlier build over drives with let-gos)
@pytest.mark.usefixtures("before_phase319")   # (Phase 319, later: digests of an earlier build over drives with sudden grabs)
def test_kill_is_the_build_before():
  assert _trace(False) == KILL_DIGEST
  assert _trace(True) != KILL_DIGEST


def test_kill_leaves_the_registers_at_rest_and_needs_the_freeze():
  segs = plan(3, n=600)
  off, inp = drive(segs, False)
  assert all(r[7] == ccmod._HCC_REST and r[8] is None and not r[9] for r in off)
  with cfg(HOLD_CLIMB_FREEZE=False):                      # without the freeze there is no count form of it either
    a, _ = drive(segs, False, feed=inp)
    b, _ = drive(segs, True, feed=inp)
  assert [r[:4] for r in a] == [r[:4] for r in b] and all(r[8] is None for r in b)
  with cfg(HOLD_CLIMB_SOFT=False):                        # the Phase 148 freeze: its comparison is on counts too
    a, _ = drive(segs, False, feed=inp)
    b, _ = drive(segs, True, feed=inp)
  assert all(y[2] <= x[2] + 1e-9 and (x[0], x[1]) == (y[0], y[1]) for x, y in zip(a, b))
  assert any(y[2] < x[2] - 1e-9 for x, y in zip(a, b))


def test_a_clone_neither_runs_nor_applies_the_count_form():
  cc = Sim().cc
  cc.p145_kind = 'p138'
  cc.hcc_cap = 0.1                                         # a cap the clone was copied with is not its own
  st = cc.hcc_st
  cc._hold_climb_counts(0.9, True, -220.0, 0.5, False, -1)
  assert cc.hcc_st is st and cc.hcc_cap == 0.1
  s = src("opendbc_repo/opendbc/car/hyundai/carcontroller.py")
  assert "self.hcc_cap is not None and self.p145_kind is None" in s
