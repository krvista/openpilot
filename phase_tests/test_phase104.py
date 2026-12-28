"""Phase 104 (report t152): fast return after a let-go (values.py FAST_RETURN_*).

A press arms one "lead": after FAST_RETURN_FRAMES let-go frames (no EPS flag / driver_pressed / blinker, raw |torque|
below FAST_RETURN_NM, or below FAST_RETURN_TOP_NM while falling) the wire chases the request at <= FAST_RETURN_DPS
(acceleration <= FAST_RETURN_DPS2) and the sent gain rises at FAST_RETURN_GAIN_RATE, capped by the torque map (normal
gain at FAST_RETURN_TOP_NM). Overlay: the normal state is never written. Any other frame ends the lead in the same frame;
until the wire is back on the normal path the gain is then 0 in every non-let-go frame (never more authority against a
hand than the normal path) and ramps back up otherwise."""
import hashlib
import math

import numpy as np
import pytest

from phase_tests.harness import Sim
from opendbc.car.hyundai.values import CarControllerParams as P

KPH = 1 / 3.6
DT = 0.01

# sha256 of scenario_trace() run on HEAD bc42e4d24 (before Phase 104), see golden note in scenario_trace
HEAD_DIGEST = "23adbf2bf1674c4f1a78b82afe99bea6142987dbb697fdeb8c59c7c763802a3c"


@pytest.fixture
def fast(request):
  keep = P.FAST_RETURN
  P.FAST_RETURN = request.param if hasattr(request, 'param') else True
  yield P.FAST_RETURN
  P.FAST_RETURN = keep


def release_run(fast_on, v_kph=35.0, req=0.0, held=-20.0, t_re=None, re_tq=500.0, blinker=False, seed=0, n=400,
                press_tq=500.0, hold_tq=None, rel_s=0.06):
  """Closed-loop-ish release: the driver holds the wheel at `held` (press_tq) for 1.5 s, lets go (torque ramps to 0 in
  60 ms); hands off the wheel follows the transmitted angle (first-order, gain-weighted, 30 ms delay). Optional re-grab
  t_re s after the let-go (torque ramp to re_tq in 50 ms, the wheel held where it is). Returns per-frame rows."""
  keep = getattr(P, 'FAST_RETURN', False)
  P.FAST_RETURN = fast_on
  try:
    rng = np.random.default_rng(seed)
    s = Sim(); v = v_kph * KPH
    wheel = 0.0; buf = [(0.0, 0.0)] * 3
    rows = []
    t_rel = 2.0
    for k in range(int(t_rel / DT) + n):
      t = k * DT
      sgn = math.copysign(1.0, held - req)
      if 0.5 <= t < t_rel:
        hand, tq = 1.0, press_tq * sgn
      elif t_rel <= t < t_rel + rel_s:
        hand = 1.0 - (t - t_rel) / rel_s; tq = press_tq * sgn * hand
      else:
        hand, tq = 0.0, 0.0
      regrab = t_re is not None and t >= t_rel + t_re
      if regrab:
        f = min((t - t_rel - t_re) / 0.05, 1.0); hand, tq = f, re_tq * sgn * f
      if hold_tq is not None and t >= t_rel:          # the press eases to a steady hold_tq (60 ms), the hand stays
        regrab = True
        f = min((t - t_rel) / 0.06, 1.0); hand, tq = 1.0, (press_tq + (hold_tq - press_tq) * f) * sgn
      wd, gd = buf[0]
      tq += rng.normal(0.0, 10.0) - 20.0 * gd * (wd - wheel) * (1.0 - hand)
      if regrab:
        pass
      elif hand >= 0.999:
        wheel += float(np.clip(held - wheel, -2.0, 2.0))
      else:
        wheel += (1.0 - hand) * gd * (wd - wheel) * DT / 0.06
      s.step(v=v, tq=tq, wheel=wheel, cmd=req, blinker=blinker)
      m = s.lkas_alt(); act = m['LKAS_ANGLE_ACTIVE'] == 2
      tx = m['ADAS_StrAnglReqVal'] if act else wheel
      g = m['ADAS_ACIAnglTqRedcGainVal'] if act else 0.0
      buf = buf[1:] + [(tx, g)]
      rows.append(dict(t=t, tq=tq, wheel=wheel, tx=tx, g=g, gl=float(s.cc.aci_gain_last), act=act, tn=float(getattr(s.cc, 'fr_tx_norm', tx)),
                       falling=bool(getattr(s.cc, 'fr_falling', False)), after=bool(getattr(s.cc, 'fr_after', False)),
                       aw=bool(getattr(s.cc, 'fr_after_wire', False)), eps=s._press_frames >= 5, drv=bool(s.cc.driver_pressed), fr=bool(getattr(s.cc, 'fr_on', False)),
                       hold=bool(getattr(s.cc, 'fr_hold', False)), sf=int(s.cc.steer_debug_flags)))
    return rows
  finally:
    P.FAST_RETURN = keep


def open_loop_run(fast_on, seed):
  """Open loop over a scripted drive: random presses / let-gos / re-grabs / noise at 15-90 km/h, request steps and
  curves. Same inputs ON and OFF."""
  keep = getattr(P, 'FAST_RETURN', False)
  P.FAST_RETURN = fast_on
  try:
    rng = np.random.default_rng(seed)
    s = Sim()
    out = []
    v = 40 * KPH; req = 0.0; wheel = 0.0; tq_level = 0.0; blink = False
    for k in range(6000):
      if k % 200 == 0:
        v = float(rng.uniform(15, 90)) * KPH; req = float(rng.uniform(-25, 25)); blink = rng.random() < 0.1
      if k % 150 == 0:
        tq_level = float(rng.choice([0.0, 0.0, 80.0, 200.0, 450.0, 700.0])) * float(rng.choice([-1, 1]))
      tq = tq_level + float(rng.normal(0, 25))
      if abs(tq_level) >= 350:
        wheel += float(np.sign(tq_level)) * 0.3
      else:
        wheel += 0.05 * (req - wheel)
      s.step(v=v, tq=tq, wheel=wheel, cmd=req, blinker=blink)
      m = s.lkas_alt()
      out.append((m['LKAS_ANGLE_ACTIVE'], m['ADAS_StrAnglReqVal'], m['ADAS_ACIAnglTqRedcGainVal'], tq,
                  s._press_frames >= 5, bool(s.cc.driver_pressed), bool(getattr(s.cc, 'fr_on', False)),
                  bool(getattr(s.cc, 'fr_hold', False)), req, wheel, bool(getattr(s.cc, 'fr_falling', False))))
    return out
  finally:
    P.FAST_RETURN = keep


def scenario_trace():
  """Digest of the full LKAS_ALT output (active flag, angle, gain) and the steer flags over release_run scenarios and
  one open-loop drive. Golden: computed on HEAD bc42e4d24 (Phase 103) with this exact function (FAST_RETURN absent
  there); with FAST_RETURN = False the tree must reproduce it bit for bit."""
  h = hashlib.sha256()
  for kw in (dict(), dict(v_kph=20.0, req=5.0, held=-10.0), dict(v_kph=60.0, req=0.0, held=-6.0), dict(t_re=0.3),
             dict(v_kph=50.0, t_re=0.15, req=30.0, held=-10.0), dict(blinker=True)):
    for r in release_run(False, **kw):
      h.update(b"%d,%.4f,%.4f,%d;" % (r['act'], r['tx'], r['g'], r['sf']))
  for row in open_loop_run(False, seed=3):
    h.update(b"%d,%.4f,%.4f;" % (row[0], row[1], row[2]))
  return h.hexdigest()


def test_shipped_values():
  assert P.FAST_RETURN is True                                       # owner-approved ON (report t152)
  assert P.FAST_RETURN_NM == 120.0 and P.FAST_RETURN_TOP_NM == 280.0 and P.FAST_RETURN_FRAMES == 3
  assert P.FAST_RETURN_FALL_NM == 30.0 and P.FAST_RETURN_FALL_FRAMES == 10 and P.FAST_RETURN_RESTARTS == 2
  assert P.FAST_RETURN_DPS == 50.0 and P.FAST_RETURN_DPS2 == 500.0 and P.FAST_RETURN_GAIN_RATE == 0.02
  assert P.FAST_RETURN_GAIN_RATE <= max(P.ACIGAIN_RATE_UP_CAP_V)


@pytest.fixture
def _before_phase203():
  """the tests marked with it pin the build before Phase 203: digests and exact message gains of drives that press the
  wheel, and frame by frame comparisons of two builds under a hand. Phase 203 (the last step on the message: within 2 s of a
  press and with a hand on the wheel the message gain goes to 0 while the chain's angle and the angle sent stand a degree or
  more beyond the wheel, away from the request or with the request anchored on the wheel) only lowers the message gain, and
  it reads the angle sent, which is not the same angle in two builds: the one can be at 0 on a frame where the other keeps
  its own gain, each at most its own message without Phase 203. Held off on these tests, its own tests are in
  test_phase203.py"""
  saved = P.PULL_AWAY_CUT
  P.PULL_AWAY_CUT = False
  yield
  P.PULL_AWAY_CUT = saved


@pytest.mark.usefixtures("before_phase319")   # (Phase 319, later: digests of an earlier build over drives with sudden grabs)
@pytest.mark.usefixtures("before_phase217")   # (Phase 217, later: the press floor held off - a digest / exact compare with an earlier build)
@pytest.mark.usefixtures("before_phase264")   # (Phase 264, later: a digest of an earlier build over drives with a let-go under a blinker)
@pytest.mark.usefixtures("_before_phase203")
def test_kill_switch_identical_to_head(monkeypatch):
  monkeypatch.setattr(P, "CMD_CATCHUP", False)   # Phase 162 (later): one 0.1-deg step on the bus angle on a confirmed trend
  monkeypatch.setattr(P, "TX_ENVELOPE_PASSIVE", False)   # Phase 172 (later): a frame the panda must drop goes out passive
  monkeypatch.setattr(P, "EARLY_YIELD", False)   # Phase 111 (later) caps the message gain under a hand on straights
  monkeypatch.setattr(P, "LC_HOLD", False)       # Phase 112 (later) holds the gain low through a blinker lane change
  monkeypatch.setattr(P, "VM_REJECT_ANCHOR", False)  # Phase 140 (later)
  assert scenario_trace() == HEAD_DIGEST


def test_kill_switch_never_leads():
  for kw in (dict(), dict(t_re=0.3), dict(v_kph=60.0, held=-6.0)):
    assert not any(r['fr'] or r['hold'] for r in release_run(False, **kw))


@pytest.mark.usefixtures("before_phase217")   # (Phase 217, later: the press floor held off - the rule this test pins: under a press no more gain, force or bus motion than the build before)
@pytest.mark.usefixtures("before_phase264")   # (Phase 264, later: op steers earlier after a let-go, so frames of 120-180 Nm without a flag may carry more)
@pytest.mark.usefixtures("_before_phase203")
@pytest.mark.parametrize("seed", [0, 1, 2])
def test_strict_frames_never_more_authority(seed):
  """Flag, driver_pressed, or |torque| >= FAST_RETURN_NM not falling: gain <= HEAD and gain * |wire - wheel| <= HEAD
  (same inputs, open loop). Only let-go frames (below FAST_RETURN_NM, or falling below FAST_RETURN_TOP_NM) may differ
  upward."""
  on, off = open_loop_run(True, seed), open_loop_run(False, seed)
  assert any(r[6] for r in on), "the scripted drive must exercise the lead"
  n_strict = 0
  for a, b in zip(on, off):
    strict = a[4] or a[5] or (abs(a[3]) >= P.FAST_RETURN_NM and not a[10])
    if strict:
      n_strict += 1
      assert not a[6]                                                # the lead never runs in such a frame
      assert a[2] <= b[2] + 1e-9
      assert a[2] * abs(a[1] - a[9]) <= b[2] * abs(b[1] - b[9]) + 1e-9
  assert n_strict > 500
  first = next(i for i, r in enumerate(on) if r[6])
  assert [r[:3] for r in on[:first]] == [r[:3] for r in off[:first]]   # before the first lead: HEAD's output


@pytest.mark.usefixtures("before_phase217")   # (Phase 217, later: the press floor held off - the rule this test pins: under a press no more gain, force or bus motion than the build before)
def test_regrab_cancels_in_the_same_frame():
  t_re = 0.25
  on = release_run(True, t_re=t_re); off = release_run(False, t_re=t_re)
  k_re = next(i for i, r in enumerate(on) if r['t'] >= 2.0 + t_re and abs(r['tq']) >= P.FAST_RETURN_NM)
  assert any(r['fr'] for r in on[k_re - 15:k_re])          # the lead was running
  for a in on[k_re:]:
    if a['eps'] or a['drv'] or (abs(a['tq']) >= P.FAST_RETURN_NM and not a['falling']):
      assert not a['fr']
      assert a['g'] <= a['gl'] + 1e-6                                 # never above the normal gain
      if a['after'] and not a['aw']:                                  # wire off the normal path: no more force than it
        assert a['g'] * abs(a['tx'] - a['wheel']) <= a['gl'] * abs(a['tn'] - a['wheel']) + 0.01
  # after the re-grab the wire never advances toward the request again in this episode while the hand is on
  seg = [r['tx'] for r in on[k_re:k_re + 50]]
  assert all(abs(0.0 - y) >= abs(0.0 - x) - 1e-6 for x, y in zip(seg, seg[1:]))


@pytest.mark.usefixtures("before_phase217")   # (Phase 217, later: the press floor held off - the rule this test pins: under a press no more gain, force or bus motion than the build before)
def test_fast_return_on_clean_let_go():
  on, off = release_run(True), release_run(False)
  k0 = int(2.06 / DT)
  def conv(rows):
    return next(i for i, r in enumerate(rows[k0:]) if abs(r['tx'] - 0.0) < 2.0) * DT
  assert conv(on) <= conv(off) - 0.3                       # the wire reaches the request >= 0.3 s sooner
  first = next(i for i, r in enumerate(on) if r['fr'])
  clean = [i for i in range(k0 - 10, first + 1)
           if not (on[i]['eps'] or on[i]['drv']) and (abs(on[i]['tq']) < P.FAST_RETURN_NM or on[i]['falling'])]
  assert first - P.FAST_RETURN_FRAMES + 1 in clean          # started after FAST_RETURN_FRAMES clean frames
  assert all(r['g'] >= r['gl'] - 1e-6 for r in on if r['fr'] and not r['after'])   # the lead only raises the gain
  assert all(r['g'] <= r['gl'] + 1e-6 for r in on if r['act'] and not r['fr'])      # elsewhere never above normal


def test_slew_bound():
  for kw in (dict(), dict(v_kph=20.0, req=30.0, held=-10.0), dict(v_kph=70.0)):
    on = release_run(True, **kw)
    tx = np.array([r['tx'] for r in on]); fr = np.array([r['fr'] for r in on])
    rate = np.diff(tx) / DT
    lead = fr[1:]
    assert lead.any()
    assert np.abs(rate[lead]).max() <= P.FAST_RETURN_DPS + 10.0 + 1e-6      # + one 0.1 deg CAN unit per frame
    acc = np.diff(rate) / DT
    both = fr[2:] & fr[1:-1]
    assert np.abs(acc[both]).max() <= P.FAST_RETURN_DPS2 + 2 * 10.0 / DT + 1e-6   # + CAN quantization


def test_no_lead_without_a_press_or_with_the_blinker():
  s_rows = release_run(True, press_tq=200.0)       # a 200 Nm hold: no EPS flag, no driver_pressed -> no episode
  assert not any(r['fr'] for r in s_rows)
  assert not any(r['fr'] for r in release_run(True, blinker=True))


def test_steady_200nm_grip_gets_no_gain_increase():
  """After a press the driver keeps a steady 200 Nm (below the EPS flag, noise 10 Nm): not a let-go, no lead, the gain is
  never above the normal gain."""
  rows = release_run(True, press_tq=500.0, hold_tq=200.0)
  rel = [r for r in rows if r['t'] >= 2.2]                          # steady from 2.06 s; the EMA settles in 0.1 s
  assert not any(r['fr'] for r in rel)
  assert all(r['g'] <= r['gl'] + 1e-9 for r in rel)


def test_lead_starts_while_torque_is_still_falling():
  """The lead starts on the falling torque (above FAST_RETURN_NM), not only after it is below FAST_RETURN_NM."""
  rows = release_run(True, rel_s=0.4)                             # a slow let-go: 500 -> 0 Nm in 0.4 s
  first = next(i for i, r in enumerate(rows) if r['fr'])
  assert abs(rows[first]['tq']) >= P.FAST_RETURN_NM
  assert any(rows[i]['falling'] for i in range(first - P.FAST_RETURN_FRAMES, first + 1))
