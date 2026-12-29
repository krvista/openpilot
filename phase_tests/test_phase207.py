"""Phase 207 (report §233, log only): carStateSP.mdpsZeroFlags bit 5 (carcontroller.MZF_AFTER, values.py
AFTERMATH_CUT_LOG) names the frames in which one of the three aftermath caps - Phase 121 (ap_after_cap), Phase 140
(vmr_after_cap), Phase 124 (lsg_after_cap) - holds the message gain below the gain that entered them.

For 3 s after one of these latches ended, one strict hand frame (EPS flag, driver_pressed, raw |torque| >=
FAST_RETURN_NM not falling) takes the message gain to 0 and the cap rises 0.04 a frame. A single road pulse with nobody
on the wheel is such a frame (road f5 684.05 s: -140 Nm for one frame, 1.3 s after the angle-passive latch ended; the gain
stage log shows the first stage fall 1.0 -> 0 with no cause bit). The bit is that cause. No message changes with the
switch on or off, and nothing reads the bit. Kill: AFTERMATH_CUT_LOG = False = the build before exactly (BASE_DIGEST
below was made by running _trace() on b0ecf21b52, which does not have the constant).

A lift of the gain after such a cut was built and measured with this phase and is not carried (report §233): the
controller has no step, state or constant for it.

The windows of these tests are opened by writing the window counter (ap_after_left / vmr_after_left / lsg_after_left =
300, the state the latch leaves when it ends); test_real_corner_release_then_a_pulse goes through the Phase 121 latch
itself."""
import contextlib
import hashlib
import os
import re

import numpy as np
import pytest

from phase_tests.harness import PRESS_DEBOUNCE_FRAMES, PRESS_THRESHOLD_NM, Sim
from opendbc.car.hyundai import carcontroller as ccmod
from opendbc.car.hyundai.values import CarControllerParams as P

KPH = 1 / 3.6
ROOT = os.path.normpath(os.path.join(os.path.dirname(__file__), ".."))
# sha256 of _trace() on the build before (b0ecf21b52: no AFTERMATH_CUT_LOG): the kill reproduces it
BASE_DIGEST = "e3b2aa506bc656f08c0c986b7f72e38f4568c3b0d140943ed39bf1bd23592b11"
KILL = dict(AFTERMATH_CUT_LOG=False)
WINDOWS = ("ap_after_left", "vmr_after_left", "lsg_after_left")
CAPS = ("ap_after_cap", "vmr_after_cap", "lsg_after_cap")
AT = 500   # the pulse frame of the single-pulse drives


@contextlib.contextmanager
def cfg(**kw):
  keep = {k: getattr(P, k) for k in kw if hasattr(P, k)}
  for k, v in kw.items():
    setattr(P, k, v)
  try:
    yield
  finally:
    for k in kw:
      if k in keep:
        setattr(P, k, keep[k])
      else:
        delattr(P, k)


def run(sc, **kw):
  """per frame dict: act, bus (angle), g (message gain), mzf (mdps_zero_flags), sf, msgs (every message of the frame),
  caps (the three caps after the frame), state (the controller's attributes, last frame only). sc: tq, and optionally
  v (km/h), cmd, wheel, b (STEERING_ANGLE_2 - wheel), open = {frame: window counter name}, pressed, wiper, lat."""
  tq = sc['tq']
  n = len(tq)
  out = []
  with cfg(**kw):
    s = Sim()
    run_ = 0
    for k in range(n):
      t = float(tq[k])
      run_ = run_ + 1 if abs(t) > PRESS_THRESHOLD_NM else 0
      eps = bool(sc['pressed'][k]) if 'pressed' in sc else run_ >= PRESS_DEBOUNCE_FRAMES
      w = float(sc['wheel'][k]) if 'wheel' in sc else 1.0
      wip = bool(sc['wiper'][k]) if 'wiper' in sc else False
      if k in sc.get('open', {}):
        setattr(s.cc, sc['open'][k], 300)
      s.step(v=sc.get('v', 40.0) * KPH, tq=t, wheel=w, cmd=float(sc['cmd'][k]) if 'cmd' in sc else 3.0,
             mdps_angle_2=w + sc.get('b', 0.0), lat_active=bool(sc['lat'][k]) if 'lat' in sc else True,
             cruise_enabled=True, lane_prob_min=1.0, pressed=eps, wiper=wip, wiper_mode=(2 if wip else None),
             mdps_zero_fast=(0.0, 0.0, 30))
      m, cc = s.lkas_alt(), s.cc
      out.append(dict(act=int(m['LKAS_ANGLE_ACTIVE']), bus=float(m['ADAS_StrAnglReqVal']),
                      g=float(m['ADAS_ACIAnglTqRedcGainVal']), mzf=int(cc.mdps_zero_flags), sf=int(cc.steer_debug_flags),
                      msgs=repr(s.last_msgs), caps=tuple(getattr(cc, c) for c in CAPS),
                      state=dict(cc.__dict__) if k == n - 1 else None))
  return out


def pulse(win, n=700, tq=-140.0, length=1, after=None, **kw):
  """hands off, the window `win` opened 0.5 s before a pulse of `length` frames at frame AT; after = torque of the frames
  behind the pulse (an array)"""
  t = np.zeros(n)
  t[AT:AT + length] = tq
  if after is not None:
    t[AT + length:AT + length + len(after)] = after
  return dict(tq=t, open={AT - 50: win}, **kw)


def fuzz(seed, n=2600):
  """windows of the three kinds, each with pulses (1-3 frames of 120-300 Nm) followed by one of: nothing, a ringing wheel
  (40-110 Nm for some frames), a hand ramp of 500-4000 Nm/s from the pulse, a step to 130-450 Nm, a 60-119 Nm hand, an
  EPS flag with little torque; even seeds with rain in the last third; STEERING_ANGLE_2 off the wheel by a tenth or two"""
  rng = np.random.default_rng(seed)
  tq, pr, wip = np.zeros(n), np.zeros(n, bool), np.zeros(n, bool)
  op = {}
  k = 420
  while k < n - 260:
    op[k] = WINDOWS[int(rng.integers(0, 3))]
    j = k + int(rng.integers(5, 120))
    for _ in range(int(rng.integers(1, 4))):
      ln, a, sg = int(rng.integers(1, 4)), float(rng.uniform(120, 300)), float(rng.choice((-1.0, 1.0)))
      tq[j:j + ln] = sg * a
      j += ln
      kind = int(rng.integers(0, 6))
      if kind == 1:
        m = int(rng.integers(3, 25))
        tq[j:j + m] = rng.uniform(40, 110, m) * rng.choice((-1.0, 1.0), m)
      elif kind == 2:
        r, m = float(rng.uniform(500, 4000)) * 0.01, int(rng.integers(10, 60))
        tq[j:j + m] = sg * np.minimum(a + r * np.arange(1, m + 1), 500.0)
      elif kind == 3:
        d, m = int(rng.integers(0, 12)), int(rng.integers(5, 50))
        tq[j + d:j + d + m] = sg * float(rng.uniform(130, 450))
      elif kind == 4:
        d, m = int(rng.integers(0, 10)), int(rng.integers(5, 40))
        tq[j + d:j + d + m] = sg * rng.uniform(60, 119, m)
      elif kind == 5:
        d, m = int(rng.integers(0, 12)), int(rng.integers(2, 20))
        pr[j + d:j + d + m] = True
        tq[j + d:j + d + m] = sg * 40.0
      j += int(rng.integers(8, 70))
    k = j + int(rng.integers(40, 200))
  if seed % 2 == 0:
    wip[2 * n // 3:] = True
  tq += rng.normal(0.0, 6.0, n)
  return dict(tq=tq, pressed=pr, wiper=wip, open=op, v=float(rng.choice((12.0, 25.0, 40.0, 58.0, 80.0))),
              b=float(rng.choice((0.0, 0.1, -0.2))), cmd=np.full(n, float(rng.uniform(1.5, 6.0))))


def _trace():
  """Digest of the message (active, angle, gain), mdps_zero_flags and the steer flags over the single pulses and four
  fuzz drives with the switch off. Golden: b0ecf21b52 with this function (it does not have the constant: cfg() sets and
  removes it, nothing reads it there)."""
  h = hashlib.sha256()
  scs = [pulse(w) for w in WINDOWS] + [pulse("ap_after_left", after=np.array([-97.0, -27, 11, 17, 39, 54, 33, 11, -22, -55, -62]))]
  scs += [fuzz(s) for s in (1, 2, 3, 4)]
  for sc in scs:
    for r in run(sc, **KILL):
      h.update(b"%d,%.4f,%.4f,%d,%d;" % (r['act'], r['bus'], r['g'], r['mzf'], r['sf']))
  return h.hexdigest()


@pytest.fixture
def probe(monkeypatch):
  """What the bit has to say, read beside the controller: the gain the step before the three caps returned (_gain_caps),
  the gain and the active flag handed to the step after them (_p145_guard). One record per frame of the controller
  itself (the Phase 145 clones are left out)."""
  rec = []
  caps, guard = ccmod.CarController._gain_caps, ccmod.CarController._p145_guard

  def caps_(self, *a, **k):
    g = caps(self, *a, **k)
    if self.p145_kind is None:
      rec.append([g, None, None])
    return g

  def guard_(self, gain_tx, *a, **k):
    if self.p145_kind is None:
      rec[-1][1:] = [gain_tx, bool(a[-1])]
    return guard(self, gain_tx, *a, **k)

  monkeypatch.setattr(ccmod.CarController, "_gain_caps", caps_)
  monkeypatch.setattr(ccmod.CarController, "_p145_guard", guard_)
  return rec


def held(rec):
  return [bool(act and g_in is not None and g_out is not None and g_out < g_in - 1e-9) for g_in, g_out, act in rec]


def test_shipped_values():
  assert P.AFTERMATH_CUT_LOG is True
  assert ccmod.MZF_AFTER == 1 << 5
  bits = [getattr(ccmod, k) for k in dir(ccmod) if k.startswith("MZF_")]
  assert len(set(bits)) == len(bits) and sum(bits) < 256   # carStateSP.mdpsZeroFlags is one byte (card.py masks it)
  assert sorted(bits) == [1 << k for k in range(6)]        # bit 6 is free: the lift is not carried
  assert P.FAST_RETURN_NM == 120.0   # the strict level of the caps is not touched


def test_the_lift_is_not_in_the_build():
  assert not [k for k in dir(P) if k.startswith("AFTERMATH_CUT") and k != "AFTERMATH_CUT_LOG"]
  assert not hasattr(ccmod, "MZF_AFTER_UP") and not hasattr(ccmod.CarController, "_aftermath_cut_rise")
  assert not [k for k in run(pulse("ap_after_left"))[-1]['state'] if k.startswith("acr_") and k != "acr_low"]


@pytest.mark.usefixtures("before_phase325")   # (Phase 325, later: digests of an earlier build over drives with let-gos)
@pytest.mark.usefixtures("before_phase217")   # (Phase 217, later: the press floor held off - a digest / exact compare with an earlier build)
@pytest.mark.usefixtures("before_phase215")   # (Phase 215, later: the raw-torque leg of the strict frame held at 120 Nm, the rule this test pins)
def test_kill_is_the_build_before():
  assert _trace() == BASE_DIGEST


def test_kill_keeps_no_state():
  r = run(pulse("ap_after_left"), **KILL)
  assert not any(k.startswith("acr_") for k in r[-1]['state'])
  assert all(x['mzf'] & ccmod.MZF_AFTER == 0 for x in r)
  assert "acr_low" in run(pulse("ap_after_left"))[-1]['state']


@pytest.mark.usefixtures("before_phase215")   # (Phase 215, later: the raw-torque leg of the strict frame held at 120 Nm, the rule this test pins)
@pytest.mark.parametrize("win,cap", tuple(zip(WINDOWS, CAPS)))
def test_single_pulse_the_bit_names_the_cut_and_its_climb(win, cap, probe):
  on = run(pulse(win))
  want = held(probe)
  del probe[:]
  off = run(pulse(win), **KILL)
  g = np.array([r['g'] for r in on])
  low = [bool(r['mzf'] & ccmod.MZF_AFTER) for r in on]
  assert g[AT - 1] == 1.0 and g[AT] == 0.0                                  # the pulse frame: the cut
  assert np.allclose(g[AT:AT + 26], np.minimum(0.04 * np.arange(26), 1.0))  # 0.04 a frame, 25 frames
  assert not any(low[:AT]) and all(low[AT:AT + 25]) and not any(low[AT + 25:])
  assert low == want and len(want) == len(on)
  i = CAPS.index(cap)
  assert all(r['caps'][i] is not None for r in on[AT:AT + 25])              # ... and it is this window's cap
  assert all(c is None for r in on[AT:AT + 25] for j, c in enumerate(r['caps']) if j != i)
  assert [r['msgs'] for r in on] == [r['msgs'] for r in off]
  assert [r['mzf'] & ~ccmod.MZF_AFTER for r in on] == [r['mzf'] for r in off]


@pytest.mark.parametrize("seed", range(12))
def test_the_bit_is_set_exactly_when_a_cap_holds_the_gain_down(seed, probe):
  sc = fuzz(seed)
  on = run(sc)
  want = held(probe)
  off = run(sc, **KILL)
  assert len(want) == len(on)
  low = [bool(r['mzf'] & ccmod.MZF_AFTER) for r in on]
  assert low == want
  assert 50 < sum(low) < len(low) - 50
  for k, (a, b) in enumerate(zip(on, off)):
    assert a['msgs'] == b['msgs'], (seed, k)                   # every message of the frame, with the switch on or off
    assert (a['sf'], a['caps']) == (b['sf'], b['caps'])
    assert a['mzf'] & ~ccmod.MZF_AFTER == b['mzf'], (seed, k)
    if low[k]:
      assert any(c is not None for c in a['caps']), (seed, k)  # a cap of the three is engaged
  sa, sb = on[-1]['state'], off[-1]['state']
  assert set(sa) - set(sb) == {"acr_low"} and not set(sb) - set(sa)


@pytest.mark.usefixtures("before_phase215")   # (Phase 215, later: the raw-torque leg of the strict frame held at 120 Nm, the rule this test pins)
def test_the_bit_is_off_with_lateral_off_and_in_a_window_without_a_cut(probe):
  sc = pulse("ap_after_left", tq=-100.0)      # 100 Nm: not a strict frame, the window is open and nothing is cut
  r = run(sc)
  assert not any(x['mzf'] & ccmod.MZF_AFTER for x in r) and not any(held(probe))
  del probe[:]
  sc = pulse("ap_after_left")
  sc['lat'] = np.ones(len(sc['tq']), bool)
  sc['lat'][AT + 5:] = False
  r = run(sc)
  low = [bool(x['mzf'] & ccmod.MZF_AFTER) for x in r]
  assert low == held(probe) and all(low[AT:AT + 5])
  assert not any(low[k] for k in range(AT + 5, len(r)) if r[k]['act'] != 2)


def test_nothing_reads_the_bit(monkeypatch):
  def src(rel):
    with open(os.path.join(ROOT, rel), encoding="utf-8") as f:
      return f.read()
  cc = src("opendbc_repo/opendbc/car/hyundai/carcontroller.py")
  # the attribute: one write, and by name in its set (the clone comparison leaves it out) and in the flags getter
  assert cc.count("self.acr_low") == 1 and cc.count("self.acr_low = bool(") == 1
  assert cc.count("'acr_low'") == 2 and cc.count("getattr(self, 'acr_low', False)") == 1
  assert len(re.findall(r"\bMZF_AFTER\b(?! while)", cc)) == 2 and cc.count("(MZF_AFTER if getattr(self, 'acr_low', False) else 0)") == 1
  assert cc.count("AFTERMATH_CUT_LOG") - cc.count("values.py AFTERMATH_CUT_LOG") == 1   # one read, the rest are comments
  assert "acr_low" in ccmod._P207_LOG
  for rel in ("opendbc_repo/opendbc/car/hyundai/carstate.py", "opendbc_repo/opendbc/car/hyundai/hyundaicanfd.py",
              "openpilot/selfdrive/controls/controlsd.py", "openpilot/selfdrive/car/card.py"):
    assert "acr_low" not in src(rel) and "MZF_AFTER" not in src(rel) and "AFTERMATH_CUT_LOG" not in src(rel), rel
  # ... and a controller whose attribute is held True on every frame sends the same messages and ends in the same state
  sc = fuzz(3)
  on = run(sc)
  guard = ccmod.CarController._p145_guard

  def stuck(self, *a, **k):
    if self.p145_kind is None:
      self.acr_low = True
    return guard(self, *a, **k)
  monkeypatch.setattr(ccmod.CarController, "_p145_guard", stuck)
  st = run(sc)
  assert all(x['mzf'] & ccmod.MZF_AFTER for x in st[1:])
  assert [x['msgs'] for x in st] == [x['msgs'] for x in on]
  assert [(x['sf'], x['caps'], x['mzf'] & ~ccmod.MZF_AFTER) for x in st] == [(x['sf'], x['caps'], x['mzf'] & ~ccmod.MZF_AFTER) for x in on]


@pytest.mark.usefixtures("before_phase215")   # (Phase 215, later: the raw-torque leg of the strict frame held at 120 Nm, the rule this test pins)
def test_real_corner_release_then_a_pulse():
  # through the Phase 121 latch itself: a corner held by the driver, a clean let-go ends the latch early and opens the
  # aftermath window; a one-frame 140 Nm pulse inside it, more than a second after the hand left
  def drive(**kw):
    out = []
    with cfg(**kw):
      s = Sim()
      wheel, k_p = 45.0, None
      for k in range(700):
        t = k * 0.01
        tq = 430.0 if 0.5 <= t < 2.0 else (430.0 * (1.0 - (t - 2.0) / 0.06) if t < 2.06 else 0.0)
        if k_p is None and t > 3.3 and s.cc.ap_after_left > 50 and s.lkas_alt()["ADAS_ACIAnglTqRedcGainVal"] >= 0.5:
          k_p = k
        if k == k_p:
          tq = 140.0
        s.step(v=45.0 * KPH, tq=tq, wheel=wheel, cmd=45.0, mdps_angle_2=wheel, cruise_enabled=True, lane_prob_min=1.0,
               mdps_zero_fast=(0.0, 0.0, 30))
        m = s.lkas_alt()
        out.append((int(m['LKAS_ANGLE_ACTIVE']), float(m['ADAS_StrAnglReqVal']), float(m['ADAS_ACIAnglTqRedcGainVal']),
                    int(s.cc.mdps_zero_flags), repr(s.last_msgs)))
    return out, k_p
  (on, kp), (off, kp0) = drive(), drive(**KILL)
  assert kp is not None and kp == kp0
  assert [r[:3] + (r[3] & ~ccmod.MZF_AFTER, r[4]) for r in on] == off
  assert on[kp][2] == 0.0 and on[kp - 1][2] >= 0.5
  assert on[kp][3] & ccmod.MZF_AFTER and not on[kp - 1][3] & ccmod.MZF_AFTER   # the pulse frame carries the bit
  assert all(r[3] & ccmod.MZF_AFTER for r in on[kp:kp + 10])


def test_documents():
  def src(rel):
    with open(os.path.join(ROOT, rel), encoding="utf-8") as f:
      return f.read()
  rules, log = src("tools/i6nv3_bench/STEERING_RULES.md"), src("CHANGELOG.md")
  assert "`AFTERMATH_CUT_LOG = False`" in rules and "MZF_AFTER" in rules
  assert "Phase 207" in log and "AFTERMATH_CUT_LOG" in log
  for text in (rules, log, src("tools/i6nv3_bench/ROUTE8_REPORT.md")):
    for gone in ("AFTERMATH_CUT_RISE", "AFTERMATH_CUT_CALM_FRAMES", "AFTERMATH_CUT_PULSE_FRAMES", "MZF_AFTER_UP"):
      assert gone not in text, gone                # the lift is not carried: no document names a switch of it
  assert "## §233 " in src("tools/i6nv3_bench/ROUTE8_REPORT.md")
