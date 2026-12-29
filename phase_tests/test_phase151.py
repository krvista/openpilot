"""Phase 151 (12-17, t209, report §185): rain mode redesigned - compute exactly the normal (dry) way, then only make it
slower / softer at the output (owner 12-17), plus four safety additions.

  RAIN_POSTFILTER (values.py): the internal rain tables are off (37a rise cap / recovery jerk, 37c 30 Nm yield start,
  Phase 104 post-release jerk: _rain_w_int() = 0), so every phase machine runs exactly as dry; the Phase 145 dry clone
  is not created (the P138 clone stays; it skips the output stages). Output stages, each only slower / smaller:
    (A)/(2) _rain_wire_filter: wire motion AWAY from the wheel at most RAIN_SLEW_JERK (2.0 m/s^3 at rain_w 1, blended;
            off at >= RAIN_SLEW_OFF_JERK); toward the wheel never slowed; a no-hand unwind toward straight not slowed (R5);
            between the wheel and the normal wire always (B3 crossing, R13 rounding); inside the panda window from the
            angle really sent; a window that cannot reach the segment sends the nearest allowed angle with the gain
            lowered so gain x |wire - wheel| <= normal (B2). The normal chain (wire_sent_last / wire_fade_on) is untouched.
    (B)     Phase 133 (unchanged) on the gain; the Phase 148 / 150 freeze runs on the normal gain (B2) as one more min.
    (1)     slip hold: CarControlSP.slipHoldSide (controlsd rain_guard.py) stops outward wire motion on that side (rain).
    (3)     controlsd rain lane-centre fade (LANE_CENTER_RAIN_FADE).
    (4)     heavy-rain notice (lateral_info.HeavyRainNotice) - informational, never over a lateral status line (B1).
  Kill: RAIN_POSTFILTER = False (= Phase 153 bit for bit, dry clone included); per item RAIN_SLEW_JERK = 10.0 (any value
  at or above the dry MAX_LATERAL_JERK: the blend never falls below RAIN_SLEW_OFF_JERK; its 0.0 branch was removed in Phase 170),
  RAIN_CLIMB_SCALE = False, RAIN_SLIP_HOLD = False, rain_guard.RAIN_SLIP_RATIO = 0.0 / RAIN_SLIP_GUARD = False,
  LANE_CENTER_RAIN_FADE = False, HEAVY_RAIN_NOTICE = False. Digests below: _trace() on the main tree 2502518b4b (HEAD, Phase 153)."""
import ast
import contextlib
import hashlib
import math
import os
import types

import numpy as np
import pytest

from phase_tests.harness import Sim
from opendbc.car import DT_CTRL
from opendbc.car.lateral import get_max_angle_delta_vm
from opendbc.car.hyundai import carcontroller as ccmod
from opendbc.car.hyundai.values import CarControllerParams as P

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
KPH = 1 / 3.6

# sha256 of _trace(wiper) on d3586803b (Phase 150), d23890085e (Phase 152) and HEAD 2502518b4b (Phase 153; the same digests - these
# scenarios hold no counter-steering hand long enough for the freeze): with the rain scenario's wiper input / without it
HEAD_DIGEST_RAIN = "5947f9d301cd50b6aea84c58361c7ed20da8273fa760df32ef2940b33b084c0b"
HEAD_DIGEST_DRY = "eee50166931fdd024206e0fe239d0b0c99a90f850234a00852949ab0d809528a"


def src(rel):
  with open(os.path.join(ROOT, rel), encoding="utf-8") as f:
    return f.read()


@contextlib.contextmanager
def cfg(**kw):
  keep = {k: getattr(P, k, None) for k in kw}
  for k, v in kw.items():
    setattr(P, k, v)
  try:
    yield
  finally:
    for k, v in keep.items():
      setattr(P, k, v)


def scen(seed, n=3000, v=None, rain=(0.05, 0.9)):
  """random hands (holds, presses, blips, lateral off), a moving request and a wheel that follows it with lag (open
  loop around it); wiper lever LOW over the rain share"""
  rng = np.random.default_rng(seed)
  lat = np.ones(n, bool)
  tq = np.zeros(n)
  k = 0
  while k < n:
    ln = int(rng.integers(40, 400))
    kind = rng.integers(0, 7)
    if kind == 0 and k > 600:
      lat[k:k + ln // 2] = False
    elif kind in (1, 2):
      tq[k:k + ln] = rng.choice([-1, 1]) * rng.choice([90, 130, 160, 250, 400, 600])
    elif kind == 3:
      tq[k:k + min(ln, 40)] = rng.choice([-1, 1]) * 140
    k += ln
  i = np.arange(n)
  cmd = 8.0 * np.sin(i / rng.uniform(60, 250)) + 3.0 * np.sign(np.sin(i / rng.uniform(150, 400))) + rng.uniform(-3, 3)
  wheel = np.zeros(n)
  for j in range(1, n):
    wheel[j] = wheel[j - 1] + rng.uniform(0.02, 0.08) * (cmd[j - 1] - wheel[j - 1]) + 0.3 * np.sign(tq[j]) * (abs(tq[j]) > 300)
  wm = np.zeros(n, int)
  wm[int(n * rain[0]):int(n * rain[1])] = 2
  return dict(lat=lat, tq=tq, cmd=cmd, wheel=wheel, wm=wm, v=float(v if v is not None else rng.choice([25, 45, 70, 100, 120])))


class Run:
  def __init__(self, sc, wiper=True, hold=None, rain_w=None, record_state=False):
    s = Sim()
    self.rows, self.sent, self.wn, self.gain, self.act, self.rw, self.gf, self.state = [], [], [], [], [], [], [], []
    for k in range(len(sc['lat'])):
      if hold is not None:
        s.cc._cc_sp.slipHoldSide = int(hold[k])
      if rain_w is not None:
        s.cc.rain_w = rain_w
      w = int(sc['wm'][k]) if wiper else 0
      s.step(v=sc['v'] * KPH, tq=float(sc['tq'][k]), wheel=float(sc['wheel'][k]), cmd=float(sc['cmd'][k]),
             lat_active=bool(sc['lat'][k]), cruise_enabled=True, lane_prob_min=1.0, wiper=w > 0, wiper_mode=w)
      m = s.lkas_alt()
      r = (int(m['LKAS_ANGLE_ACTIVE']), float(m['ADAS_StrAnglReqVal']), float(m['ADAS_ACIAnglTqRedcGainVal']))
      self.rows.append(r)
      c = s.cc
      self.sent.append(r[1]); self.gain.append(r[2] if r[0] == 2 else 0.0); self.act.append(r[0] == 2)
      self.wn.append(c.wire_sent_last); self.rw.append(c.rain_w); self.gf.append(int(c.guard_flags))
      if record_state:
        self.state.append(dict(c.__dict__))
    self.cc = s.cc
    for k in ('sent', 'wn', 'gain', 'act', 'rw', 'gf'):
      setattr(self, k, np.array(getattr(self, k)))


def _trace(wiper):
  """digest of the message rows over rain scenarios (the lever LOW for most of each)"""
  h = hashlib.sha256()
  for seed in (1, 2, 3):
    sc = scen(seed, n=2500)
    for r in Run(sc, wiper=wiper).rows:
      h.update(b"%d,%.4f,%.4f;" % r)
  return h.hexdigest()


ST_SKIP = set(getattr(ccmod, '_P151_POST', ())) | {'rain_w', 'rain_active', 'wiper_on_frames', 'wiper_off_frames', 'wiper_stale_frames',
                                     'climb_cap', 'fr_gain_rate', 'mh_rate', 'climb_floor', 'rain_lim_rate', 'aci_gain_wire',
                                     'hcf_run', 'hcf_on', 'hcf_frames', 'hcf_cap', 'hcf_bound', 'hcf_ret', 'packer', '_cc_sp',
                                     'wiper_mode_last', 'gw_relay', 'gw_flags',
                                     'mzc_gain_sent',   # Phase 155: the message gain sent (an output, as aci_gain_wire)
                                     'ay_msg_last',     # Phase 176: the message gain sent last (the lift's rise limit)
                                     *getattr(ccmod, '_P184_PCR', ()),   # Phase 184: the message gain sent last (its climb), quiet count, lifted flag
                                     *getattr(ccmod, '_P155_MZC', ()),   # Phase 156: the shift's own state (the bus angle sent)
                                     *getattr(ccmod, '_P172_TXL', ()),   # Phase 172: the last bus step's state (the bus angle sent)
                                     *getattr(ccmod, '_P183_LA', ()),    # Phase 183: the avoidance add's state (the bus angle sent)
                                     *getattr(ccmod, '_P182_PTO', ()),   # Phase 182: a dry-only step's own state (the bus angle sent)
                                     'hcf_low', 'hcf_floor', 'hcf_since', 'hcf_rg', 'hcf_sgn', 'hcf_regrab'}   # (Phase 154 freeze state)


def _vm_cap(cc, J, v):
  vs = max(v, 1.0)
  return min(math.degrees(cc.VM.get_steer_from_curvature(J / vs ** 2, vs, 0)),
             math.degrees(cc.BASELINE_VM.get_steer_from_curvature(J / vs ** 2, vs, 0))) * DT_CTRL


# ====================================================================== constants / kill switches
def test_constants():
  assert P.RAIN_HOLD_RATCHET is True
  assert P.RAIN_POSTFILTER is True and P.RAIN_SLEW_JERK == 2.0 and P.RAIN_SLEW_OFF_JERK == 3.4 and P.RAIN_SLIP_HOLD is True
  assert P.RAIN_CLIMB_SCALE is True and P.RAIN_CLIMB_MIN_W == 1e-3 and P.RAIN_DRY_SHADOW is True and P.P138_SHADOW is True
  for k in ("RAIN_SLIP_HOLD_ROUND_IN", "RAIN_FB_CLIMB", "RAIN_WIPER_MODE"):   # sub-switches removed in Phase 170
    assert not hasattr(P, k), k
  # press thresholds unchanged (350 / 280 / 5)
  assert P.ACIGAIN_PRESS_RAW_NM == 350.0 and P.FAST_RETURN_TOP_NM == 280.0
  from phase_tests import harness
  assert harness.PRESS_THRESHOLD_NM == 350.0 and harness.PRESS_DEBOUNCE_FRAMES == 5
  assert ccmod.GF_RAIN_SLEW == 32 and ccmod.GF_SLIP_HOLD == 64 and ccmod.GF_RAIN_GAIN == 128


@pytest.fixture
def _before_phase203():
  """the tests marked with it pin the build before Phase 203: digests and exact message gains of drives that press the
  wheel, and frame by frame comparisons of two builds under a hand. Phase 203 (the last step on the message: within 2 s of a
  press and with a hand on the wheel the message gain goes to 0 while the chain's angle and the angle sent stand a degree or
  more beyond the wheel, away from the request or with the request anchored on the wheel) only lowers the message gain, and
  it reads the angle sent, which is not the same angle in two builds: the one can be at 0 on a frame where the other keeps
  its own gain, each at most its own message without Phase 203. Its climb back under a hand follows the chain's rise cap,
  which is the rain one in a rain build also with the output items killed (0.008 against 0.012 a frame): the two tests that
  compare such a build with the dry path are held off for that. Phase 203 starts no cut in rain (the rain rise cap would
  keep the gain under the chain's after a let-go), so on a frame the dry build cuts, the rain build's gain - the same as
  without Phase 203 - is above the dry build's: the two rain hold tests that pin "never above the dry path" on every
  active frame are held off for that; the comparison they keep is rain against dry, both without Phase 203. Held off on
  these tests, its own tests are in test_phase203.py"""
  saved = P.PULL_AWAY_CUT
  P.PULL_AWAY_CUT = False
  yield
  P.PULL_AWAY_CUT = saved


@pytest.mark.usefixtures("before_phase325")   # (Phase 325, later: digests of an earlier build over drives with let-gos)
@pytest.mark.usefixtures("_before_phase203")
def test_kill_is_head_bit_for_bit(monkeypatch):
  monkeypatch.setattr(P, "CMD_CATCHUP", False)   # Phase 162 (later): one 0.1-deg step on the bus angle on a confirmed trend
  with cfg(RAIN_POSTFILTER=False):
    assert _trace(True) == HEAD_DIGEST_RAIN
    assert _trace(False) == HEAD_DIGEST_DRY


@pytest.mark.usefixtures("before_phase325")   # (Phase 325, later: digests of an earlier build over drives with let-gos)
@pytest.mark.usefixtures("_before_phase203")
def test_dry_is_head_bit_for_bit(monkeypatch):
  monkeypatch.setattr(P, "CMD_CATCHUP", False)   # Phase 162 (later): one 0.1-deg step on the bus angle on a confirmed trend
  assert _trace(False) == HEAD_DIGEST_DRY


def test_kill_keeps_the_dry_clone():
  sc = scen(4, n=1500)
  with cfg(RAIN_POSTFILTER=False):
    r = Run(sc)
  assert (r.gf & ccmod.GF_DRY).any()
  r = Run(sc)
  assert not (r.gf & ccmod.GF_DRY).any()
  assert not (r.gf & (ccmod.GF_RAIN_SLEW | ccmod.GF_RAIN_GAIN))[:int(0.05 * 1500)].any()


@pytest.mark.usefixtures("before_phase217")   # (Phase 217, later: the press floor held off - a digest / exact compare with an earlier build)
@pytest.mark.usefixtures("_before_phase203")
def test_all_output_items_off_is_the_dry_path_exactly(monkeypatch):
  """post-filter with (A), (B) and the hold off = the dry path's messages in rain: the internal paths are dry"""
  monkeypatch.setattr(P, "CMD_CATCHUP", False)   # Phase 162 (later): a dry-only step on the bus angle; the rain path never carries it
  for seed in (5, 6):
    sc = scen(seed, n=2500)
    with cfg(RAIN_SLEW_JERK=10.0, RAIN_SLIP_HOLD=False, RAIN_CLIMB_SCALE=False, RAIN_HOLD_RATCHET=False):
      a = Run(sc, hold=np.ones(len(sc['lat']), int))
    b = Run(sc, wiper=False)
    assert a.rows == b.rows
    assert (a.rw > 0.5).any()


@pytest.mark.usefixtures("before_phase217")   # (Phase 217, later: the press floor held off - a digest / exact compare with an earlier build)
@pytest.mark.usefixtures("_before_phase203")
def test_per_item_kills(monkeypatch):
  monkeypatch.setattr(P, "CMD_CATCHUP", False)   # Phase 162 (later): a dry-only step on the bus angle; the rain path never carries it
  sc = scen(7, n=2500, v=100)
  d = Run(sc, wiper=False)
  with cfg(RAIN_SLEW_JERK=10.0):                      # no slew: the wire is the normal wire, the gain still limited
    a = Run(sc)
  assert np.array_equal(a.sent, d.sent) and (a.gain <= d.gain + 1e-9).all()
  with cfg(RAIN_CLIMB_SCALE=False):                   # no gain limit: the gain is the dry gain, the wire still slewed
    b = Run(sc)
  assert np.array_equal(b.gain, d.gain)
  hold = np.ones(len(sc['lat']), int)
  with cfg(RAIN_SLIP_HOLD=False):
    c1 = Run(sc, hold=hold)
  c0 = Run(sc)
  assert c1.rows == c0.rows                           # the hold input is ignored


# ====================================================================== the normal path is dry; never above it
@pytest.mark.usefixtures("before_phase217")   # (Phase 217, later: the press floor held off - the controller's whole state against a build without the floor's registers)
@pytest.mark.parametrize("seed", [11, 12, 13, 14])
def test_internal_state_is_dry(seed, monkeypatch):
  monkeypatch.setattr(P, "CMD_CATCHUP", False)   # Phase 162 (later): a dry-only step on the bus angle; the rain path never carries it
  sc = scen(seed, n=2000)
  a = Run(sc, record_state=True)
  b = Run(sc, wiper=False, record_state=True)
  for k in range(len(a.state)):
    for key, v in a.state[k].items():
      if key in ST_SKIP or key.startswith('wiper'):
        continue
      w = b.state[k].get(key)
      if isinstance(v, (float, int, bool, str, tuple)) or v is None:
        assert v == w or (isinstance(v, float) and v != v and w != w), (k, key, v, w)


@pytest.mark.usefixtures("_before_phase203")
@pytest.mark.parametrize("seed", [21, 22, 23, 24, 25, 26])
def test_never_above_dry(seed, monkeypatch):
  monkeypatch.setattr(P, "CMD_CATCHUP", False)   # Phase 162 (later): a dry-only step on the bus angle; the rain path never carries it
  sc = scen(seed, n=2500)
  hold = np.zeros(len(sc['lat']), int)
  hold[800:1400] = 1
  hold[1600:2000] = -1
  a = Run(sc, hold=hold, record_state=True)
  b = Run(sc, wiper=False, hold=hold)
  fb = np.array([st['rpf_fb'] for st in a.state])
  wh = sc['wheel']
  ea, eb = np.abs(a.sent - wh), np.abs(b.sent - wh)
  both = a.act & b.act
  hand = np.abs(sc['tq']) >= 120.0          # (the EPS flag and driver_pressed need more: inside this set)
  assert np.array_equal(a.act, b.act)
  # every frame: gain and force never above the normal path
  assert not (both & (a.gain > b.gain + 1e-9)).any()
  assert not (both & (a.gain * ea > b.gain * eb + 1e-6)).any()
  # the wire never further from the wheel than the normal one (half a CAN unit of rounding) - except where the panda
  # window cannot reach [wheel, normal wire] (a wheel sweeping across the wire faster than the panda lets either wire
  # follow): then the nearest allowed angle, at most one unit further, with the gain lowered (force <= normal above)
  # and 0 across the wheel
  # (review round 1) a slip-hold frame rounds the wheel bound to the inside: up to one unit across the wheel on the
  # inside (away from the held side), the force still not above the normal one (checked above for every frame)
  hb = np.array([st['rpf_hold_bound'] for st in a.state])
  hs = np.where(np.arange(len(hold)) < 1500, 1, -1)
  assert not (both & ~fb & ~hb & (ea > eb + 0.05 + 1e-9)).any()
  assert not (both & (ea > eb + 0.1 + 1e-9)).any()
  across = both & ((a.sent - wh) * (b.sent - wh) < 0.0)
  assert not (across & ~fb & ~hb).any() and (a.gain[across & ~hb] == 0.0).all()
  ah = across & hb
  assert not (ah & ((a.sent - wh) * hs > 0.0)).any()   # a hold-frame crossing is always to the inside
  assert not (ah & ~fb & (ea > 0.1 + 1e-9)).any()      # ... by less than one unit (a fallback frame: gain 0, above)
  assert not (ah & ~fb & hand).any()                  # the inside rounding is for no-hand frames only
  assert fb.mean() < 0.05
  assert (a.rw > 0.5).any() and (a.sent != b.sent).any()


@pytest.mark.parametrize("tq,v", [(-220.0, 30.0), (-180.0, 60.0), (-300.0, 45.0)])
def test_phase152_flat_freeze_runs_on_the_normal_path_in_rain(tq, v):
  """(rebase onto Phase 152) the hold freeze's onset level hcf_flat comes from the normal path's gain (as dry) in rain,
  every hcf_* state equals the dry run's frame by frame, and the message gain is never above the dry one"""
  n = 1400
  t = np.zeros(n); t[700:1020] = tq; t[1020:1060] = np.linspace(tq, 0.0, 40)
  sc = dict(lat=np.ones(n, bool), tq=t, cmd=np.full(n, 6.0), wheel=np.full(n, 0.5), wm=np.full(n, 2), v=v)
  a = Run(sc, record_state=True)
  b = Run(sc, wiper=False, record_state=True)
  assert P.HOLD_CLIMB_SOFT_FLAT is True
  on = np.array([st['hcf_on'] for st in a.state])
  assert on.any() and (a.rw[on] > 0.5).all()
  for k in range(n):
    for key in ('hcf_on', 'hcf_flat', 'hcf_cap', 'hcf_ret', 'hcf_run', 'hcf_frames', 'hcf_pre'):
      assert a.state[k][key] == b.state[k][key], (k, key, a.state[k][key], b.state[k][key])
    assert a.state[k]['hcf_norm_last'] == b.state[k]['aci_gain_wire'] or not a.act[k], k
  assert not (a.act & (a.gain > b.gain + 1e-9)).any()
  fl = [st['hcf_flat'] for st in a.state if st['hcf_flat'] is not None]
  assert len(set(fl)) == 1                           # one level per hold, set at the onset


def _press_then_hold(v, gap, n=1600, hold_tq=-160.0):
  t = np.zeros(n); t[600:700] = -400.0; t[700 + gap:1100 + gap] = hold_tq
  t[1100 + gap:1140 + gap] = np.linspace(hold_tq, 0.0, 40)
  return dict(lat=np.ones(n, bool), tq=t, cmd=np.full(n, 6.0), wheel=np.full(n, 0.5), wm=np.full(n, 2), v=float(v))


@pytest.mark.usefixtures("_before_phase203")
@pytest.mark.parametrize("v,gap", [(60, 60), (100, 60), (100, 40), (100, 80), (60, 20)])
def test_hold_ratchet_no_gain_rise_during_a_rain_hold(v, gap):
  """(review round 2) a hold that starts while the Phase 133 rain limit is still climbing after a press release: on
  every hcf_on frame the message gain is non-increasing, never above the kill-path controller (RAIN_POSTFILTER = False = Phase 153)
  nor the dry path; after the let-go it is back on the gain without the ratchet within HOLD_CLIMB_RETURN_FRAMES and
  climbs no faster than the Phase 150 release; the kill restores the round-1 behaviour (gain rises in the hold)"""
  sc = _press_then_hold(v, gap)
  N = Run(sc, record_state=True)
  with cfg(RAIN_POSTFILTER=False):
    K = Run(sc)
  D = Run(sc, wiper=False)
  with cfg(RAIN_HOLD_RATCHET=False):
    R1 = Run(sc, record_state=True)
  on = np.array([bool(st['hcf_on']) for st in N.state])
  idx = np.flatnonzero(on)
  assert len(idx) > 300 and (N.rw[on] > 0.5).all()
  assert (np.diff(N.gain[idx]) <= 1e-9).all()
  assert (N.gain[on] <= K.gain[on] + 1e-9).all()
  assert (N.gain[N.act] <= D.gain[N.act] + 1e-9).all()
  # the kill: the normal-path freeze only (the gain can still climb at the Phase 133 rate in the hold)
  on1 = np.array([bool(st['hcf_on']) for st in R1.state])
  assert np.array_equal(on, on1)
  assert (N.gain[on] <= R1.gain[on] + 1e-9).all()
  # the let-go: back on the round-1 gain (= min(normal freeze, rain limit)) within the Phase 150 return window
  rel = idx[-1] + 1
  w = P.HOLD_CLIMB_RETURN_FRAMES + 2
  assert np.array_equal(N.gain[rel + w:], R1.gain[rel + w:])
  assert ([st['rpf_hcf_r'] for st in N.state[rel + w:]] == [None] * (len(N.state) - rel - w))


@pytest.mark.usefixtures("before_phase217")   # (Phase 217, later: the press floor held off - the rule this test pins: under a press no more gain, force or bus motion than the build before)
@pytest.mark.usefixtures("_before_phase203")
@pytest.mark.parametrize("seed", [2, 3, 8, 22, 24])
def test_hold_ratchet_fuzz_no_rise_in_any_rain_hold(seed):
  """(review round 2, with Phase 153) random hands in rain: in every hold (hcf_on run) the message gain never rises,
  from the frame before the onset on, and is never above the dry path"""
  sc = scen(seed, n=3000)
  # (seed 24 with Phase 172 off: it sends passive a frame a panda would drop and reads that drop next frame; with no
  # panda here the dry run alone met it - 120 km/h, a dry frame 0.3 deg outside the envelope - and the two runs then
  # compare a dropped-frame echo against none. test_phase172 runs rain against its kill with the panda.)
  with cfg(TX_ENVELOPE_PASSIVE=seed != 24):
    N = Run(sc, record_state=True)
    D = Run(sc, wiper=False)
  on = np.array([bool(st['hcf_on']) for st in N.state])
  assert on.any()
  for k in np.flatnonzero(on):
    if N.act[k] and N.act[k - 1]:
      # (with Phase 154: a gain that fell below the ratchet floor may come back up to it, never above)
      fl = N.state[k].get('rpf_hcf_floor') or 0.0
      assert N.gain[k] <= max(N.gain[k - 1], fl) + 1e-9, k
  assert (N.gain[N.act] <= D.gain[N.act] + 1e-9).all()


def test_hold_ratchet_never_arms_dry():
  sc = _press_then_hold(100, 60)
  sc['wm'] = np.zeros(len(sc['lat']), int)
  a = Run(sc, wiper=False, record_state=True)
  assert any(st['hcf_on'] for st in a.state)
  assert all(st['rpf_hcf_r'] is None for st in a.state)
  with cfg(RAIN_HOLD_RATCHET=False):
    b = Run(sc, wiper=False)
  assert a.rows == b.rows


# ====================================================================== wire filter mechanics
@pytest.mark.parametrize("v", [30, 60, 100, 120])
def test_away_steps_capped_toward_free(v):
  n = 1600
  sc = dict(lat=np.ones(n, bool), tq=np.zeros(n), wm=np.full(n, 2), v=float(v),
            cmd=np.where(np.arange(n) < 900, 0.0, np.where(np.arange(n) < 1200, 6.0, 0.5)), wheel=np.zeros(n))
  # the wheel lags the request
  s = Sim(); sent = []; wheel = 0.0; wh = []; wn = []; rws = []
  for k in range(n):
    s.step(v=v * KPH, wheel=wheel, cmd=float(sc['cmd'][k]), lat_active=True, cruise_enabled=True, lane_prob_min=1.0,
           wiper=True, wiper_mode=2)
    m = s.lkas_alt(); sent.append(m['ADAS_StrAnglReqVal']); wh.append(wheel); wn.append(s.cc.wire_sent_last)
    rws.append(s.cc.rain_w)
    wheel += 0.02 * (sent[-1] - wheel)
  sent, wh, wn = np.array(sent), np.array(wh), np.array(wn)
  cc = s.cc
  J = P.ANGLE_LIMITS.MAX_LATERAL_JERK + np.array(rws) * (P.RAIN_SLEW_JERK - P.ANGLE_LIMITS.MAX_LATERAL_JERK)
  caps = np.array([_vm_cap(cc, j, v * KPH) for j in J])
  cap = caps[-1]
  st = np.diff(sent)
  cross = (sent[:-1] - wh[1:]) * (sent[1:] - wh[1:]) < 0.0
  unwind = (sent[:-1] * sent[1:] > 0) & (np.abs(sent[1:]) < np.abs(sent[:-1]))   # R5: no hand here - never slowed
  away = ~cross & ~unwind & (st * (sent[1:] - wh[1:]) > 0) & (np.abs(sent[1:] - wh[1:]) > np.abs(sent[:-1] - wh[1:]))
  assert away.sum() > 10
  assert (np.abs(st[away]) <= caps[1:][away] + 0.1 + 1e-9).all()
  # a crossing restarts from the wheel: the part beyond it within one cap
  assert (np.abs(sent[1:] - wh[1:])[cross & ~unwind] <= caps[1:][cross & ~unwind] + 0.1 + 1e-9).all()
  # never further from the wheel than the normal wire, same side
  assert (np.abs(sent - wh) <= np.abs(wn - wh) + 1e-9).all()
  assert not ((sent - wh) * (wn - wh) < -1e-12).any()
  # the step back (toward the wheel at 1200) is the normal wire at once
  k0 = 1200
  back = np.flatnonzero((np.arange(n) > k0) & (wn != sent))
  toward = [k for k in back if abs(wn[k] - wh[k]) < abs(sent[k - 1] - wh[k])]
  assert not toward
  # average slew while binding ~ J-consistent (the float position keeps sub-unit slew)
  if v >= 100:
    seg = sent[900:1100]
    i1 = int(np.argmax(seg >= 3.0))
    assert i1 > 0 and seg[i1] / i1 <= cap * 1.15 + 0.01 and seg[i1] / i1 >= cap * 0.7


def test_steps_inside_the_panda_window():
  for seed in (31, 32, 33):
    sc = scen(seed, n=2500)
    s = Sim(); prev = None
    for k in range(len(sc['lat'])):
      s.step(v=sc['v'] * KPH, tq=float(sc['tq'][k]), wheel=float(sc['wheel'][k]), cmd=float(sc['cmd'][k]),
             lat_active=bool(sc['lat'][k]), cruise_enabled=True, lane_prob_min=1.0, wiper=sc['wm'][k] > 0,
             wiper_mode=int(sc['wm'][k]))
      m = s.lkas_alt()
      a = int(round(m['ADAS_StrAnglReqVal'] * 10))
      if m['LKAS_ANGLE_ACTIVE'] == 2 and prev is not None:
        vg = max(sc['v'] * KPH, 1.0)
        allow = int(min(get_max_angle_delta_vm(max(vg - 1.0, 1.0), s.cc.BASELINE_VM, s.cc.params),
                        s.cc.params.ANGLE_LIMITS.MAX_ANGLE_RATE) * 10.0) + 1
        assert abs(a - prev) <= allow, (seed, k, a, prev, allow)
      prev = a if m['LKAS_ANGLE_ACTIVE'] == 2 else None


def _unit_cc(rain_w=1.0):
  cc = Sim().cc
  cc.rain_w = rain_w
  return cc


def test_unit_crossing_restarts_from_the_wheel():
  """B3: the last sent angle on the other side of the wheel - the step starts at the wheel"""
  cc = _unit_cc()
  cc.rpf_sent, cc.rpf_diff, cc.rpf_f = -2.0, True, None
  out, g = cc._rain_wire_filter(3.0, 0.8, 0.0, (20, 5000, 0), 0, False, True, 100 * KPH, 0, True)
  cap = _vm_cap(cc, P.RAIN_SLEW_JERK, 100 * KPH)
  assert 0.0 <= out <= cap + 0.1 and g is None


def test_unit_never_across_the_wheel_rounding():
  """R13: the wheel rounded toward the normal wire - the output never on the other side of the wheel"""
  cc = _unit_cc()
  for wheel in (0.04, 0.05, 0.06, -0.04, 1.234, -1.251):
    for wn in (wheel + 2.0, wheel - 2.0):
      wn = round(wn * 10) / 10.0
      cc.rpf_sent, cc.rpf_diff, cc.rpf_f = wheel, True, None
      out, _ = cc._rain_wire_filter(wn, 0.8, wheel, (30, 5000, int(round(wheel * 10))), int(round(wheel * 10)), False, True,
                                    50 * KPH, 0, True)
      assert (out - wheel) * (wn - wheel) >= -1e-12, (wheel, wn, out)


def test_unit_out_of_reach_force_rule():
  """B2: the panda window cannot reach [wheel, normal wire]: the nearest allowed angle, gain x distance <= normal"""
  cc = _unit_cc()
  cc.rpf_sent, cc.rpf_diff, cc.rpf_f = 10.0, True, None
  out, g = cc._rain_wire_filter(2.0, 0.8, 1.0, (3, 5000, 20), 20, False, True, 60 * KPH, 0, True)
  assert out == pytest.approx(9.7) and g is not None and g * abs(out - 1.0) <= 0.8 * 1.0 + 1e-9
  # across the wheel: no force
  cc.rpf_sent, cc.rpf_diff, cc.rpf_f = -10.0, True, None
  out, g = cc._rain_wire_filter(2.0, 0.8, 1.0, (3, 5000, 20), 20, False, True, 60 * KPH, 0, True)
  assert out < 1.0 and g == 0.0


def test_unit_unwind_no_hand_free_hand_slowed():
  """R5: a step that keeps the side and reduces |wire| is not slowed with no hand on; with a hand it is (away case)"""
  cc = _unit_cc()
  # wheel further out than the wire (curve exit): wire 5 -> 3 moves away from the wheel at 8, toward straight
  cc.rpf_sent, cc.rpf_diff, cc.rpf_f = 5.0, True, None
  out, _ = cc._rain_wire_filter(3.0, 0.8, 8.0, (50, 5000, 30), 30, False, True, 100 * KPH, 0, False)
  assert out == pytest.approx(3.0)
  cc.rpf_sent, cc.rpf_diff, cc.rpf_f = 5.0, True, None
  out, _ = cc._rain_wire_filter(3.0, 0.8, 8.0, (50, 5000, 30), 30, False, True, 100 * KPH, 0, True)
  assert out > 4.7


def test_unit_slip_hold():
  cc = _unit_cc()
  for hold, wn, exp_frozen in ((1, 4.0, True), (-1, 4.0, False), (-1, -4.0, True), (1, -4.0, False)):
    cc.rpf_sent, cc.rpf_diff, cc.rpf_f = (2.0 if wn > 0 else -2.0), True, None
    out, _ = cc._rain_wire_filter(wn, 0.8, 0.0, (50, 5000, 0), 0, False, True, 60 * KPH, hold, False)
    if exp_frozen:
      assert out == pytest.approx(2.0 if wn > 0 else -2.0) and cc.rpf_hold_bound
    else:
      assert abs(out) > 2.0 and not cc.rpf_hold_bound
  # inward (toward the wheel) is free on the held side
  cc.rpf_sent, cc.rpf_diff, cc.rpf_f = 4.0, True, None
  out, _ = cc._rain_wire_filter(1.0, 0.8, 0.0, (50, 5000, 0), 0, False, True, 60 * KPH, 1, True)
  assert out == pytest.approx(1.0)
  # dry: ignored
  cc = _unit_cc(rain_w=0.0)
  out, _ = cc._rain_wire_filter(4.0, 0.8, 0.0, (50, 5000, 20), 20, False, True, 60 * KPH, 1, False)
  assert out == 4.0


def test_unit_slip_hold_wheel_creeping_out_is_not_followed():
  """(review round 1) a no-hand slip hold with the wheel creeping outward a little each frame: the sent wire never goes
  further out than the angle sent last frame (rounded to the inside, not toward the normal wire), at most one unit
  across the wheel to the inside, force not above the normal one; with a hand the old rounding (never across)"""
  for hold in (1, -1):
    cc = _unit_cc()
    wheel, sent = 2.0 * hold, 2.0 * hold
    cc.rpf_sent, cc.rpf_diff, cc.rpf_f = sent, True, None
    wn = 6.0 * hold
    for k in range(150):
      wheel += 0.013 * hold                         # the wheel creeps outward (understeer, tyre load)
      out, g = cc._rain_wire_filter(wn, 0.8, wheel, (50, 5000, int(round(sent * 10))), int(round(sent * 10)), False, True,
                                    60 * KPH, hold, False)
      assert (out - wheel) * hold <= 1e-9, (hold, k, out, wheel)   # never outside the wheel on the held side
      # never further out than sent last frame, unless the wheel itself went more than one unit past it (then the
      # wheel rounded to the inside: less than one unit inside it)
      assert (out - sent) * hold <= 1e-9 or ((wheel - sent) * hold > 0.1 - 1e-9 and (wheel - out) * hold < 0.1), (hold, k, out, sent)
      gg = 0.8 if g is None else min(0.8, g)
      assert gg * abs(out - wheel) <= 0.8 * abs(wn - wheel) + 1e-9
      sent = out
    assert abs(sent) <= abs(wheel) + 1e-9           # op never pushes outward: the wire stays at or inside the wheel
    # with a hand on: never across the wheel (the driver steers; the old rounding)
    cc = _unit_cc()
    wheel = 2.03 * hold
    cc.rpf_sent, cc.rpf_diff, cc.rpf_f = 2.0 * hold, True, None
    out, _ = cc._rain_wire_filter(wn, 0.8, wheel, (50, 5000, 20 * hold), 20 * hold, False, True, 60 * KPH, hold, True)
    assert (out - wheel) * hold >= -1e-12
  # no hand: the wheel bound is rounded to the inside (the Phase 151 first build rounded toward the normal wire: 2.1;
  # its kill switch RAIN_SLIP_HOLD_ROUND_IN was removed in Phase 170)
  cc = _unit_cc()
  cc.rpf_sent, cc.rpf_diff, cc.rpf_f = 2.0, True, None
  out, _ = cc._rain_wire_filter(6.0, 0.8, 2.03, (50, 5000, 20), 20, False, True, 60 * KPH, 1, False)
  assert out == pytest.approx(2.0)


def test_unit_fallback_gain_climbs_back():
  """(review round 1) after a panda-window fallback frame (gain 0 across the wheel) the filter's limit climbs back at
  ACIGAIN_RATE_UP_CAP_V[0] / frame - no step from 0 straight to the normal gain (its kill switch RAIN_FB_CLIMB, one
  frame only, was removed in Phase 170)"""
  cc = _unit_cc()
  cc.rpf_sent, cc.rpf_diff, cc.rpf_f = -10.0, True, None
  out, g = cc._rain_wire_filter(2.0, 0.8, 1.0, (3, 5000, 20), 20, False, True, 60 * KPH, 0, True)
  assert g == 0.0
  gs = []
  for _ in range(30):
    out, g = cc._rain_wire_filter(2.0, 0.8, 1.0, (500, 5000, int(round(out * 10))), int(round(out * 10)), False, True,
                                  60 * KPH, 0, True)
    gs.append(g)
  lim = [x for x in gs if x is not None]
  assert lim[0] == pytest.approx(P.ACIGAIN_RATE_UP_CAP_V[0]) and np.all(np.diff(lim) <= P.ACIGAIN_RATE_UP_CAP_V[0] + 1e-9)
  assert gs[-1] is None and len(lim) == int(math.ceil(0.8 / P.ACIGAIN_RATE_UP_CAP_V[0] - 1e-9))


def test_slip_hold_in_the_controller():
  n = 1400
  sc = dict(lat=np.ones(n, bool), tq=np.zeros(n), wm=np.full(n, 2), v=60.0,
            cmd=np.where(np.arange(n) < 900, 0.0, 5.0), wheel=np.zeros(n))
  hold = np.where(np.arange(n) >= 905, 1, 0)
  a = Run(sc, hold=hold)
  assert a.sent[910:].max() == a.sent[905] and (a.gf[906:] & ccmod.GF_SLIP_HOLD).any()
  b = Run(sc, hold=-hold)
  assert b.sent[-1] > 4.0
  with cfg(RAIN_SLIP_HOLD=False):
    c = Run(sc, hold=hold)
  assert c.sent[-1] > 4.0


def test_filter_off_when_dry_or_inactive():
  cc = _unit_cc(rain_w=5e-4)
  out, g = cc._rain_wire_filter(4.0, 0.8, 0.0, (50, 5000, 20), 20, False, True, 60 * KPH, 0, False)
  assert out == 4.0 and g is None and not cc.rpf_diff
  cc = _unit_cc()
  cc.rpf_sent, cc.rpf_diff = 2.0, True
  out, g = cc._rain_wire_filter(4.0, 0.8, 0.0, (50, 5000, 20), 20, False, False, 60 * KPH, 0, False)
  assert out == 4.0 and not cc.rpf_diff and cc.rpf_f is None
  # the decay tail (blended jerk >= RAIN_SLEW_OFF_JERK): no slew
  cc = _unit_cc(rain_w=0.05)
  out, _ = cc._rain_wire_filter(4.0, 0.8, 0.0, (50, 5000, 20), 20, False, True, 60 * KPH, 0, False)
  assert out == 4.0
  # a rejected echo realigns to the measured angle (the normal chain's reference)
  cc = _unit_cc()
  cc.rpf_sent, cc.rpf_diff, cc.rpf_f = 9.0, True, 9.0
  out, _ = cc._rain_wire_filter(2.5, 0.8, 0.0, (5, 5000, 20), 20, True, True, 60 * KPH, 0, False)
  assert abs(out * 10 - 20) <= 5


def test_clone_skips_the_output_stages():
  cc = _unit_cc()
  cc.p145_kind = 'p138'
  out, g = cc._rain_wire_filter(4.0, 0.8, 0.0, (50, 5000, 0), 0, False, True, 60 * KPH, 1, False)
  assert out == 4.0 and g is None
  cc.rain_lim_last = 0.0
  assert cc._rain_climb_limit(0.9, True) == 0.9


# ====================================================================== gain
def test_gain_rise_limited_descents_pass():
  sc = scen(41, n=3000, v=90)
  a = Run(sc)
  d = Run(sc, wiper=False)
  rain = a.rw >= P.RAIN_CLIMB_MIN_W
  up = np.diff(a.gain)
  # Phase 133 rate at full rain is at most max(0.04-ish blend, handover 0.06) per frame (+ one grid step)
  assert (up[rain[1:] & a.act[1:] & a.act[:-1]] <= 0.06 + 0.004 + 1e-9).all()
  assert (a.gain <= d.gain + 1e-9).all()


def test_p138_clone_converges_with_the_filter_binding():
  """R14: the P138 clone lives exactly as on the dry path (it skips the output stages; their state is not compared),
  also while the rain filter binds the sent wire"""
  from phase_tests.test_phase145 import incident
  n = 2500
  sc0 = incident(n=n, v_kph=60.0, cmd=3.0)
  i = np.arange(n)
  cmd = np.where(sc0['lat'], 3.0 + 4.0 * np.sin(np.maximum(i - 1000, 0) / 6.0), 0.0)
  sc = dict(lat=sc0['lat'], tq=sc0['tq'], cmd=cmd, wheel=sc0['wheel'], wm=np.full(n, 2), v=60.0)
  a = Run(sc)
  b = Run(sc, wiper=False)
  on, ond = (a.gf & ccmod.GF_P138) != 0, (b.gf & ccmod.GF_P138) != 0
  assert on.any() and np.array_equal(on, ond)                # made and dropped on the same frames as dry
  assert (on & (a.sent != b.sent)).any()                     # the filter bound while it ran
  sc0 = incident(n=n, v_kph=60.0, cmd=3.0)                   # a converging case (dropped long before the time cap)
  sc = dict(lat=sc0['lat'], tq=sc0['tq'], cmd=sc0['cmd'], wheel=sc0['wheel'], wm=np.full(n, 2), v=60.0)
  on = (Run(sc).gf & ccmod.GF_P138) != 0
  assert on.any() and int(np.flatnonzero(on).max()) < 1100
  assert not (a.gf & ccmod.GF_DRY).any()


# ====================================================================== slip guard (controlsd lib rain_guard.py)
def _guard():
  from openpilot.selfdrive.controls.lib import rain_guard as rg
  return rg


def _feed(g, n, v=60 * KPH, k=2e-3, ratio=0.5, k_req=None, pressed=False, lc=False, ok=True, lat=True):
  out = []
  for i in range(n):
    kk = k(i) if callable(k) else k
    rr = ratio(i) if callable(ratio) else ratio
    kr = (k_req(i) if callable(k_req) else k_req) if k_req is not None else kk
    out.append(g.update(v, kk, rr * kk * v, ok(i) if callable(ok) else ok, kr, pressed(i) if callable(pressed) else pressed,
                        lc, lat))
  return np.array(out)


def test_guard_constants():
  rg = _guard()
  assert (rg.RAIN_SLIP_RATIO, rg.RAIN_SLIP_RELEASE_RATIO, rg.RAIN_SLIP_RELEASE_S) == (0.70, 0.85, 0.3)
  assert (rg.RAIN_SLIP_MIN_ACC, rg.RAIN_SLIP_RELEASE_ACC, rg.RAIN_SLIP_MIN_DEFICIT, rg.RAIN_SLIP_PERSIST_S) == (1.0, 0.7, 0.4, 0.5)
  assert (rg.RAIN_SLIP_MIN_KPH, rg.RAIN_SLIP_SMOOTH_S, rg.RAIN_SLIP_ANG_LAG_S, rg.RAIN_SLIP_REQ_LAG_S) == (30.0, 0.3, 0.1, 1.0)
  assert (rg.RAIN_SLIP_MAX_HOLD_S, rg.RAIN_SLIP_REARM_S, rg.RAIN_SLIP_ENGAGE_S) == (1.5, 1.0, 1.0)


def test_guard_triggers_at_0p5_s_with_the_wheel_sign():
  rg = _guard()
  g = rg.RainSlipGuard()
  # 1.5 s normal (buffers, engage), then understeer: ratio 0.5, demand v^2 k = 16.7^2 * 3e-3 = 0.83?  use k = 6e-3 (1.67)
  k = 6e-3
  out = _feed(g, 400, k=k, ratio=lambda i: 1.0 if i < 150 else 0.5)
  first = int(np.argmax(out != 0))
  # smoothing (0.3 s box) + persistence 0.5 s after the onset at 150
  assert 150 + 50 <= first <= 150 + 50 + 32, first
  assert out[first] == -1                     # curvature + = wheel angle - (controlsd sign)
  g2 = rg.RainSlipGuard()
  out2 = _feed(g2, 400, k=-k, ratio=lambda i: 1.0 if i < 150 else 0.5)
  assert out2[int(np.argmax(out2 != 0))] == 1


@pytest.mark.parametrize("case", ["ratio075", "deficit", "slow", "press", "lc", "yaw", "opp_req", "not_engaged"])
def test_guard_does_not_trigger(case):
  rg = _guard()
  g = rg.RainSlipGuard()
  kw = dict(k=6e-3, ratio=lambda i: 1.0 if i < 150 else 0.5)
  n = 500
  if case == "ratio075":
    kw['ratio'] = lambda i: 1.0 if i < 150 else 0.75
  elif case == "deficit":            # demand 1.1 m/s^2, ratio 0.69: deficit 0.34 < 0.4
    kw = dict(k=1.1 / (60 * KPH) ** 2, ratio=lambda i: 1.0 if i < 150 else 0.69)
  elif case == "slow":
    kw['v'] = 25 * KPH
    kw['k'] = 2.0 / (25 * KPH) ** 2
  elif case == "press":
    kw['pressed'] = True
  elif case == "lc":
    kw['lc'] = True
  elif case == "yaw":
    kw['ok'] = False
  elif case == "opp_req":
    kw['k_req'] = -6e-3
  elif case == "not_engaged":
    n = 99
    kw['ratio'] = 0.5
  assert not _feed(g, n, **kw).any()


def test_guard_bank_pattern_wheel_beyond_request_does_not_trigger():
  """the c5 314.6 s pattern: the wheel turned further than requested, yaw follows the request - ref = min(|k_ang|, |k_req|)"""
  rg = _guard()
  g = rg.RainSlipGuard()
  out = _feed(g, 500, k=6e-3, k_req=4.5e-3, ratio=0.76)   # yaw = 0.76 x k_ang = 1.01 x k_req
  assert not out.any()


def test_guard_releases():
  rg = _guard()
  base = dict(k=6e-3)
  # ratio restored
  g = rg.RainSlipGuard()
  out = _feed(g, 600, ratio=lambda i: 0.5 if 150 <= i < 300 else 1.0, **base)
  on = np.flatnonzero(out)
  assert len(on) and on.max() < 300 + 30 + 30 + 2
  # a press releases at once
  g = rg.RainSlipGuard()
  out = _feed(g, 500, ratio=lambda i: 1.0 if i < 150 else 0.5, pressed=lambda i: i >= 260, **base)
  assert out[255] != 0 and not out[260:].any()
  # max hold 1.5 s, then re-arm only after the ratio is back >= 0.85 for 1 s
  g = rg.RainSlipGuard()
  out = _feed(g, 1200, ratio=lambda i: 1.0 if (i < 150 or i >= 900) else 0.5, **base)
  on = np.flatnonzero(out)
  assert on.max() - on.min() + 1 <= 150
  assert not out[on.max() + 1:900].any()
  # lateral off resets (no output until engaged 1 s again)
  g = rg.RainSlipGuard()
  _feed(g, 300, ratio=1.0, **base)
  g.update(60 * KPH, 6e-3, 0.5 * 6e-3 * 60 * KPH, True, 6e-3, False, False, False)
  assert g.engaged == 0
  out = _feed(g, 140, ratio=0.5, **base)
  assert not out.any()


def test_guard_kill():
  rg = _guard()
  keep = rg.RAIN_SLIP_RATIO
  try:
    rg.RAIN_SLIP_RATIO = 0.0
    g = rg.RainSlipGuard()
    assert not _feed(g, 500, k=6e-3, ratio=lambda i: 1.0 if i < 150 else 0.3).any()
  finally:
    rg.RAIN_SLIP_RATIO = keep


# ====================================================================== controlsd: lane fade, slip guard wiring
def _cd():
  import openpilot.selfdrive.controls.controlsd as cd
  return cd


class _MF:
  def __init__(self, lane_min, pv=(0.3, 0.4, 0.0, 3.5, 3.5)):
    self.lane_min_p = lane_min
    self._pv = pv

  def width_consistent(self, dist):
    return True  # uniform-width synthetic lane

  def lane_preview(self, dist):
    return self._pv

  def lane_fit(self, rng):
    return None


def _lc_run(cd, lane, rw, n=400, v=25.0):
  me = types.SimpleNamespace(_rain_w_lane=rw)
  CS = types.SimpleNamespace(vEgo=v)
  out = []
  for i in range(n):
    out.append(cd.Controls._lane_center(me, _MF(lane(i) if callable(lane) else lane), CS, 0.0, True))
  return np.array(out), me


def test_lane_fade_shipped_off_by_the_6c_gate():
  cd = _cd()
  assert cd.LANE_CENTER_RAIN_FADE is False and cd.LANE_CENTER_PROB_RAIN == [0.6, 0.9]
  assert (cd.LANE_CENTER_RAIN_FALL_TAU_S, cd.LANE_CENTER_RAIN_RISE_PER_S) == (0.5, 0.5)
  lane = lambda i: 0.95 if (i // 40) % 2 == 0 else 0.7   # noqa: E731
  assert np.array_equal(_lc_run(cd, lane, 1.0)[0], _lc_run(cd, lane, 0.0)[0])   # off: rain changes nothing


@pytest.fixture
def fade_on():
  cd = _cd()
  keep = cd.LANE_CENTER_RAIN_FADE
  cd.LANE_CENTER_RAIN_FADE = True
  yield cd
  cd.LANE_CENTER_RAIN_FADE = keep


def test_lane_fade_dry_identical_and_only_lowers(fade_on):
  cd = fade_on
  lane = lambda i: 0.95 if (i // 40) % 2 == 0 else 0.7   # noqa: E731
  d0, _ = _lc_run(cd, lane, 0.0)
  cd.LANE_CENTER_RAIN_FADE = False
  d1, _ = _lc_run(cd, lane, 1.0)
  cd.LANE_CENTER_RAIN_FADE = True
  assert np.array_equal(d0, d1)                    # rw = 0 and the kill: the same
  r, _ = _lc_run(cd, lane, 1.0)
  assert (np.abs(r) <= np.abs(d0) + 1e-15).all() and (np.abs(r) < np.abs(d0) - 1e-9).any()
  h, _ = _lc_run(cd, lane, 0.5)
  assert (np.abs(h) <= np.abs(d0) + 1e-15).all() and (np.abs(h) >= np.abs(r) - 1e-15).all()


def test_lane_fade_smoother_rates(fade_on):
  cd = fade_on
  me = types.SimpleNamespace(_rain_w_lane=1.0)
  CS = types.SimpleNamespace(vEgo=25.0)
  cd.Controls._lane_center(me, _MF(0.95), CS, 0.0, True)
  assert me._lc_rs == pytest.approx(1.0)
  for _ in range(50):                              # 0.5 s at q = 0: tau 0.5 s -> ~1/e
    cd.Controls._lane_center(me, _MF(0.6), CS, 0.0, True)
  assert me._lc_rs == pytest.approx((1 - DT_CTRL / (0.5 + DT_CTRL)) ** 50, rel=1e-9)
  s0 = me._lc_rs
  for _ in range(20):                              # rise at most 0.5 / s
    cd.Controls._lane_center(me, _MF(0.95), CS, 0.0, True)
  assert me._lc_rs == pytest.approx(min(1.0, s0 + 20 * 0.5 * DT_CTRL), rel=1e-9)


def test_lane_fade_integral_output_fades(fade_on):
  cd = fade_on
  me = types.SimpleNamespace(_rain_w_lane=1.0, _lc_i=0.2e-3, _lc_rs=0.0)
  CS = types.SimpleNamespace(vEgo=25.0)
  out = cd.Controls._lane_center(me, _MF(0.3), CS, 0.0, False)
  assert abs(out) < 1e-12 and me._lc_i > 0.19e-3      # output faded, state kept (bleeds as before)


def test_rain_weight_ramps_out_when_stale():
  cd = _cd()
  me = types.SimpleNamespace(_rain_w_lane=1.0, sm=types.SimpleNamespace(alive={}, seen={}))
  for _ in range(100):
    cd.Controls._rain_weight_update(me)
  assert me._rain_w_lane == pytest.approx(0.5, abs=1e-9)


def test_controlsd_wiring_source():
  s = src("openpilot/selfdrive/controls/controlsd.py")
  assert "from openpilot.selfdrive.controls.lib.rain_guard import RainSlipGuard" in s
  assert "self._slip_guard_step(CS, CC, mf, pressed_now)" in s and "self._rain_weight_update()" in s
  e = src("openpilot/sunnypilot/selfdrive/controls/controlsd_ext.py")
  assert "'liveLocationKalman'" in e and "CC_SP.slipHoldSide" in e
  c = src("openpilot/cereal/custom.capnp")
  assert "slipHoldSide @13 :Int8;" in c and "wiperMode @18 :Int8 = -1;" in c and "heavyRainNotice @32;" in c


# ====================================================================== heavy-rain notice
def _notice():
  from openpilot.sunnypilot.selfdrive.selfdrived import lateral_info as li
  return li


def _cs_sp(wm, paused=False, reason=0):
  return types.SimpleNamespace(wiperMode=wm, lateralControlPaused=paused, lateralPausedReason=reason)


def test_notice_debounce_hold_and_clears():
  li = _notice()
  h = li.HeavyRainNotice()
  ev = li.EventNameSP.heavyRainNotice
  # 1.1 s blips of LOW: nothing
  for _ in range(3):
    for _ in range(110):
      assert h.update(_cs_sp(2), True, True) == []
    for _ in range(50):
      assert h.update(_cs_sp(0), True, True) == []
  out = [h.update(_cs_sp(3), True, True) for _ in range(250)]
  first = next(i for i, x in enumerate(out) if x)
  assert first == 199 and out[-1] == [ev]
  # held 10 s after the lever leaves LOW / HIGH
  out = [h.update(_cs_sp(1), True, True) for _ in range(1100)]
  assert out[998] == [ev] and out[1000] == []
  # MADS off / stale clears at once
  for _ in range(300):
    h.update(_cs_sp(2), True, True)
  assert h.update(_cs_sp(2), False, True) == [] and h.update(None, True, True) == []


def test_notice_auto_never_and_never_over_a_status_line():
  li = _notice()
  h = li.HeavyRainNotice()
  assert not any(h.update(_cs_sp(1), True, True) for _ in range(2000))   # AUTO never
  h = li.HeavyRainNotice()
  for _ in range(300):
    h.update(_cs_sp(2), True, True)
  ev = li.EventNameSP
  assert h.update(_cs_sp(2), True, True) == [ev.heavyRainNotice]
  assert h.update(_cs_sp(2), True, True, [ev.lateralPausedStatus]) == []
  assert h.update(_cs_sp(2), True, True, [ev.factoryLfaActive]) == []
  assert h.update(_cs_sp(2, paused=True, reason=4), True, True) == []
  assert h.update(_cs_sp(2), True, False) == []
  keep = li.HEAVY_RAIN_NOTICE
  try:
    li.HEAVY_RAIN_NOTICE = False
    assert h.update(_cs_sp(2), True, True) == []
  finally:
    li.HEAVY_RAIN_NOTICE = keep


def test_notice_alert_is_informational():
  s = src("openpilot/sunnypilot/selfdrive/selfdrived/events.py")
  i = s.index("EventNameSP.heavyRainNotice: {")
  blk = s[i:i + 400]
  assert "AudibleAlert.none" in blk and "Priority.LOWEST" in blk and "ET.WARNING" in blk and "VisualAlert.none" in blk
  assert "hands" not in blk.lower() and "take control" not in blk.lower()
  sd = src("openpilot/selfdrive/selfdrived/selfdrived.py")
  assert "self.heavy_rain.update(cs_sp, bool(self.mads.active), self.sm['carControl'].latActive, self.events_sp.names)" in sd
  ui = src("openpilot/selfdrive/ui/mici/onroad/alert_renderer.py")
  assert "'heavyRainNotice'" in ui
  card = src("openpilot/selfdrive/car/card.py")
  assert "CS_SP.wiperMode = -1 if (_wm is None or _ws) else (int(_wm) & 3)" in card
  # nothing in the car controller reads the lever mirror
  assert "wiperMode" not in src("opendbc_repo/opendbc/car/hyundai/carcontroller.py")


# ====================================================================== GPU metric, latency tool
def _gpu_fn():
  s = src("openpilot/common/hardware/comma/hardware.py")
  tree = ast.parse(s)
  ns = {}
  keep = [n for n in tree.body if (isinstance(n, ast.Assign) and any(getattr(t, 'id', '').startswith(('GPU_', '_gpu')) for t in n.targets))
          or (isinstance(n, ast.FunctionDef) and n.name == 'read_gpu_usage_percent')]
  exec(compile(ast.Module(body=keep, type_ignores=[]), 'hw', 'exec'), ns)
  return ns


def test_gpu_usage_metric(tmp_path):
  ns = _gpu_fn()
  f = ns['read_gpu_usage_percent']
  pct, busy = tmp_path / 'pct', tmp_path / 'busy'
  # kgsl: both files come from the same busy / total counters - "0 0" and "0 %" together is the broken case: unknown
  busy.write_text("0 0\n")
  pct.write_text("0 %\n")
  assert f(str(pct), str(busy)) == -1.0              # unknown, not a silent 0 (the percentage file is not trusted here)
  busy.write_text("250 1000\n")
  assert f(str(pct), str(busy)) == pytest.approx(25.0)   # gpubusy first (the percentage file still says 0 %)
  busy.write_text("0 0\n")
  for _ in range(ns['GPU_USAGE_HOLD_READS']):
    assert f(str(pct), str(busy)) == pytest.approx(25.0)   # held a few reads
  assert f(str(pct), str(busy)) == -1.0
  busy.write_text("0 1000\n")
  assert f(str(pct), str(busy)) == 0.0               # a real idle GPU (a closed window) reads 0
  busy.write_text("garbage\n")
  pct.write_text("37 %\n")
  assert f(str(pct), str(busy)) == pytest.approx(37.0)   # gpubusy not parseable: the driver's percentage
  busy.unlink()
  assert f(str(pct), str(busy)) == pytest.approx(37.0)   # gpubusy missing: the driver's percentage
  pct.unlink()
  for _ in range(ns['GPU_USAGE_HOLD_READS']):
    f(str(pct), str(busy))
  assert f(str(pct), str(busy)) == -1.0              # nothing readable: unknown
  assert ns['GPU_USAGE_FIX'] is True


def test_steer_latency_tool():
  import importlib.util
  spec = importlib.util.spec_from_file_location('sl', os.path.join(ROOT, 'tools/i6nv3_bench/steer_latency.py'))
  sl = importlib.util.module_from_spec(spec)
  spec.loader.exec_module(sl)
  n = 1000
  cs = np.arange(n) * 0.01
  cc = cs + 0.005
  cc = np.delete(cc, [100, 200, 300])                 # 3 card intervals without a new command
  sc = cs + 0.003
  sd = cs + 0.0005
  cc_w = cc.copy()
  r = sl.analyse(dict(carState=cs, carControl=cc_w, sendcan=sc, selfdriveState=sd),
                 gf_t=cs, gf=np.where(np.arange(n) < 500, 2, 32))
  assert r['stale_pct'] == pytest.approx(300 / 999, abs=1e-3)
  assert r['apply_ms']['p50'] == pytest.approx(3.0, abs=1e-6)
  assert r['controlsd_wait_pct'] == pytest.approx(100.0)
  assert set(r['by_guard_flags']) == {'clone', 'rain_stage'}


# ====================================================================== docs
def test_docs():
  ch = src("CHANGELOG.md")
  assert "* Phase 151 (12-17, t209, 보고서 §185)" in ch
  rules = src("tools/i6nv3_bench/STEERING_RULES.md")
  for k in ("RAIN_POSTFILTER", "RAIN_SLEW_JERK", "RAIN_SLIP_HOLD", "LANE_CENTER_RAIN_FADE", "HEAVY_RAIN_NOTICE", "GPU_USAGE_FIX",
            "RAIN_SLIP_GUARD", "RAIN_HOLD_RATCHET"):
    assert k in rules
  assert "`RAIN_HOLD_RATCHET = False`" in rules[rules.index("## 9."):rules.index("## 10.")]
  assert "RAIN_HOLD_RATCHET" in ch[:ch.index("* Phase 153 (")]


@pytest.mark.parametrize("rw", [0.0, 0.4, 1.0])
def test_roadsim_port_of_the_rain_fade_equals_controlsd(rw):
  """tools/i6nv3_bench/sim/roadsim.py head_controller carries the same fade (Obs.rain_w): port = controlsd, frame by frame"""
  from phase_tests import test_bench_sim as tb
  cd, rs = tb.cd, tb.rs
  keep = cd.LANE_CENTER_RAIN_FADE
  try:
    cd.LANE_CENTER_RAIN_FADE = True
    P_ = rs.params(LANE_CENTER_RAIN_FADE=True)
    rng = np.random.default_rng(5); n = 2000; ctrl = rs.head_controller(P_); me = types.SimpleNamespace(_rain_w_lane=rw)
    o = rs.Obs(); o.rain_w = rw
    t_idx = np.array(cd._PLAN_T_IDXS); worst = 0.0
    for i in range(n):
      if i % 5 == 0:
        o.k_action = 2.0e-3 * math.sin(i / 260.0) + rng.normal(0, 5e-5)
        o.c0 = 0.15 * math.sin(i / 410.0) + rng.normal(0, 0.03); o.plan_off = -0.1 + rng.normal(0, 0.02)
        o.cL_minus_plan = -o.plan_off; o.psi_lane = rng.normal(0, 4e-3)
        kl = o.k_action + rng.normal(0, 2e-4); o.k_lane_ahead = (kl, kl, kl)
        o.lane_prob = float(np.clip(0.75 + 0.35 * math.sin(i / 37.0), 0.0, 1.0))
        psi = 0.5 * 25.0 * t_idx * o.k_action
      o.v = 25.0; o.usable = not (900 <= i < 1000); o.new_frame = i % 5 == 0
      o.L = float(np.clip(o.v * cd.LANE_CENTER_T_S, *cd.LANE_CENTER_L_M))
      t1 = cd.LOOKAHEAD_DELAY_BASE_S + cd.ENTRY_LEAD_FRAME_S; t2 = t1 + cd.ENTRY_LEAD_S
      o.k_lead = (2.0 / o.v) * (float(np.interp(t2, t_idx, psi)) / t2 - float(np.interp(t1, t_idx, psi)) / t1)
      mf = tb.FakeFrame(o, psi); CS = types.SimpleNamespace(vEgo=o.v)
      want = cd.Controls._lane_center(me, mf, CS, o.k_action, o.usable) + cd.Controls._entry_lead(me, mf, CS, o.k_action, o.usable)
      got, _ = ctrl(o)
      worst = max(worst, abs(got - o.k_action - want))
    assert worst < 1e-12
  finally:
    cd.LANE_CENTER_RAIN_FADE = keep


def test_notice_reshown_only_after_1s_of_steering():
  li = _notice()
  h = li.HeavyRainNotice()
  for _ in range(300):
    h.update(_cs_sp(2), True, True)
  assert h.update(_cs_sp(2, paused=True, reason=5), True, True) == []          # a pause hides it at once
  out = [h.update(_cs_sp(2), True, True) for _ in range(150)]
  assert not any(out[:99]) and out[100] == [li.EventNameSP.heavyRainNotice]   # no one-frame flicker back
