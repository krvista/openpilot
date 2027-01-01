"""Phase 214 (report §239, log only): a hand confidence with memory and the gains one authority law driven by it would
send, recorded next to the gain really sent (values.py HAND_CONF_LOG; carcontroller _hand_conf_step, CarController
hand_log; card.py -> carStateSP.handConfidence / handShadowGain / handTorqueEma / handHoldGain; route_extract v28;
first_drive_checks.py p214).

The confidence rises at once with torque on a strict frame (EPS press flag, driver_pressed, raw |torque| >= 120 Nm; band
120-220 Nm on the 3-frame low-pass of the raw torque) and falls by 0.01 a frame after a long hand, by 0.12 after a short
pulse. Torque below the strict threshold never raises it: a light resting hand is not lowered (the owner's decision).
The shadow gain is min(gain sent, 1 - confidence); the hold gain is the gain sent on strict frames and at least the gain
sent elsewhere. No message changes with the switch on or off, and nothing reads the record. Kill: HAND_CONF_LOG = False
= the build before exactly (BASE_DIGEST below was made by running _trace() on 3698026351, which does not have the
constant)."""
import contextlib
import hashlib
import importlib.util
import os
import re
import types
from collections import deque

import numpy as np
import pytest

from phase_tests.harness import PRESS_DEBOUNCE_FRAMES, PRESS_THRESHOLD_NM, Sim
from phase_tests.test_phase207 import fuzz
from opendbc.car.hyundai import carcontroller as ccmod
from opendbc.car.hyundai.values import CarControllerParams as P

KPH = 1 / 3.6
ROOT = os.path.normpath(os.path.join(os.path.dirname(__file__), ".."))
# sha256 of _trace() on the build before (3698026351: no HAND_CONF_LOG): the kill reproduces it
BASE_DIGEST = "cf4dc44f2e5b8156b6d24b59151f61f7cecf8cbd9c97cd09ed17b361b04973eb"
KILL = dict(HAND_CONF_LOG=False)
PLAIN = (float, int, bool, str, tuple, list, deque, dict, set, type(None))


def _load(name, rel):
  spec = importlib.util.spec_from_file_location(name, os.path.join(ROOT, "tools", "i6nv3_bench", rel))
  m = importlib.util.module_from_spec(spec)
  spec.loader.exec_module(m)
  return m


fdc = _load("first_drive_checks_p214", "first_drive_checks.py")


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


def _state(cc):
  """the plain attributes of a controller, by name (containers as lists)"""
  out = {}
  for k, v in sorted(cc.__dict__.items()):
    if isinstance(v, PLAIN):
      out[k] = repr(list(v)) if isinstance(v, (deque, list)) else repr(v)
  return out


def run(sc, **kw):
  """per frame dict: act (LKAS_ANGLE_ACTIVE), g (message gain), msgs (every message of the frame), tq, strict (EPS flag,
  driver_pressed, raw |torque| >= 120), sent (the Phase 205 stage byte of the gain sent), rec (the record: four bytes,
  None without hand_log), out (the flag words that leave the process); state = the controller's plain attributes
  (every 97th frame and the last)."""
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
      hl = getattr(cc, 'hand_log', None)
      rec = None if hl is None else tuple((int(hl[6]) >> (8 * i)) & 0xFF for i in range(4))
      out.append(dict(act=int(m['LKAS_ANGLE_ACTIVE']), g=float(m['ADAS_ACIAnglTqRedcGainVal']), msgs=repr(s.last_msgs), tq=t,
                      strict=bool(eps or cc.driver_pressed or abs(t) >= 120.0), sent=(int(cc.gain_log[0]) >> 24) & 0xFF, rec=rec,
                      out=(int(cc.mdps_zero_flags), int(cc.steer_debug_flags), int(cc.guard_flags), int(cc.hand_flags),
                           int(cc.gw_flags), tuple(cc.gain_log)),
                      state=_state(cc) if (k % 97 == 0 or k == n - 1) else None))
  return out


def hands(seed, n=3000):
  """a drive with the hands this phase is about: light resting hands (62-100 Nm before the sensor noise, no flag) for seconds, long firm hands
  (150-400 Nm for 0.5-3 s, with and without the EPS flag), short pulses (1-4 frames of 130-350 Nm), let-goes, and a
  lateral-off stretch"""
  rng = np.random.default_rng(seed)
  tq, pr, lat = np.zeros(n), np.zeros(n, bool), np.ones(n, bool)
  k = 300
  while k < n - 400:
    kind, sg = int(rng.integers(0, 5)), float(rng.choice((-1.0, 1.0)))
    if kind == 0:      # a light resting hand
      m = int(rng.integers(100, 350))
      tq[k:k + m] = sg * rng.uniform(62, 100, m)
    elif kind == 1:    # a long firm hand
      m = int(rng.integers(50, 300))
      tq[k:k + m] = sg * (float(rng.uniform(150, 400)) + rng.normal(0, 15, m))
      if rng.integers(0, 2):
        pr[k + 8:k + m] = True
    elif kind == 2:    # a short pulse
      m = int(rng.integers(1, 5))
      tq[k:k + m] = sg * float(rng.uniform(130, 350))
    elif kind == 3:    # a firm hand that eases onto a light one
      m, m2 = int(rng.integers(40, 150)), int(rng.integers(80, 250))
      tq[k:k + m] = sg * float(rng.uniform(160, 300))
      tq[k + m:k + m + m2] = sg * rng.uniform(62, 100, m2)
      m += m2
    else:              # lateral off for a while
      m = int(rng.integers(30, 120))
      lat[k:k + m] = False
    k += m + int(rng.integers(20, 260))
  tq += rng.normal(0.0, 5.0, n)
  return dict(tq=tq, pressed=pr, lat=lat, v=float(rng.choice((25.0, 40.0, 58.0, 80.0, 100.0))), b=float(rng.choice((0.0, 0.1))),
              cmd=np.full(n, float(rng.uniform(1.5, 6.0))))


SCENES = [hands(1), hands(2), hands(3), fuzz(1), fuzz(2)]


def _trace():
  """Digest of every message, the flag words that leave the process and the controller's plain attributes over five
  drives with the switch off. Golden: 3698026351 with this function (it does not have the constant: cfg() sets and
  removes it, nothing reads it there)."""
  h = hashlib.sha256()
  for sc in SCENES:
    for r in run(sc, **KILL):
      h.update(r['msgs'].encode())
      h.update(repr(r['out']).encode())
      if r['state'] is not None:
        h.update(repr(sorted(r['state'].items())).encode())
  return h.hexdigest()


def test_shipped_values():
  assert P.HAND_CONF_LOG is True
  assert (P.HAND_CONF_EMA_FRAMES, P.HAND_CONF_LO_NM, P.HAND_CONF_HI_NM) == (3.0, 120.0, 220.0)
  assert (P.HAND_CONF_DECAY_FAST, P.HAND_CONF_DECAY_SLOW, P.HAND_CONF_MEM_TAU, P.HAND_CONF_MEM_FULL) == (0.12, 0.01, 100.0, 30.0)
  assert (P.HAND_CONF_QUIET_NM, P.HAND_CONF_QUIET_FRAMES) == (40.0, 12)
  assert (P.HAND_CONF_HOLD_BLOCK_FRAMES, P.HAND_CONF_HOLD_BLOCKS, P.HAND_CONF_HOLD_RISE, P.HAND_CONF_HOLD_AFTER_FRAMES) == (50, 6, 0.04, 100)
  assert P.HAND_CONF_LO_NM == P.FAST_RETURN_NM == fdc.P214_STRICT_NM   # the band starts at the strict threshold
  # the table tool's copy of the constants is the car's
  assert fdc.HAND_CONF == dict(ema=P.HAND_CONF_EMA_FRAMES, lo=P.HAND_CONF_LO_NM, hi=P.HAND_CONF_HI_NM, fast=P.HAND_CONF_DECAY_FAST,
                               slow=P.HAND_CONF_DECAY_SLOW, tau=P.HAND_CONF_MEM_TAU, full=P.HAND_CONF_MEM_FULL,
                               quiet_nm=P.HAND_CONF_QUIET_NM, quiet=P.HAND_CONF_QUIET_FRAMES, block=P.HAND_CONF_HOLD_BLOCK_FRAMES,
                               blocks=P.HAND_CONF_HOLD_BLOCKS, rise=P.HAND_CONF_HOLD_RISE, after=P.HAND_CONF_HOLD_AFTER_FRAMES)
  assert fdc.P214_MEMORY == round(1.0 / P.HAND_CONF_DECAY_SLOW) == 100
  assert ccmod._P214_LOG == frozenset(('hand_log',))


@pytest.mark.usefixtures("before_phase319")   # (Phase 319, later: digests of an earlier build over drives with sudden grabs)
@pytest.mark.usefixtures("before_phase264")   # (Phase 264, later: a digest of an earlier build over drives with a let-go below 60 km/h)
@pytest.mark.usefixtures("before_phase217")   # (Phase 217, later: the press floor held off - a digest / exact compare with an earlier build)
@pytest.mark.usefixtures("before_phase215")   # (Phase 215, later: the raw-torque leg of the strict frame held at 120 Nm, the rule of the build this test pins)
@pytest.mark.usefixtures("_before_phase213")   # (the digest is of the build before Phase 213 was switched on; Phase 213 changes the gain sent on light-hand frames)
def test_kill_is_the_build_before():
  assert _trace() == BASE_DIGEST


def test_kill_keeps_no_state():
  r = run(SCENES[0], **KILL)
  assert all(x['rec'] is None for x in r) and "hand_log" not in r[-1]['state']
  assert "hand_log" in run(SCENES[0])[-1]['state']


@pytest.mark.parametrize("i", range(len(SCENES)))
def test_the_switch_changes_no_message_and_only_the_named_state(i):
  on, off = run(SCENES[i]), run(SCENES[i], **KILL)
  assert [x['msgs'] for x in on] == [x['msgs'] for x in off]            # every message of every frame, byte for byte
  assert [x['out'] for x in on] == [x['out'] for x in off]              # the flag words and the Phase 205 record
  n_cmp = 0
  for a, b in zip(on, off, strict=True):
    if a['state'] is None:
      continue
    assert set(a['state']) - set(b['state']) == {"hand_log"} and not set(b['state']) - set(a['state'])
    assert all(a['state'][k] == b['state'][k] for k in b['state'])
    n_cmp += 1
  assert n_cmp > 25
  assert any(x['rec'][0] for x in on) and any(x['act'] == 2 and x['g'] > 0.3 for x in on)


@pytest.mark.parametrize("i", range(len(SCENES)))
def test_the_record_is_the_law_of_the_table_tool(i):
  r = run(SCENES[i])
  ref = fdc.hand_conf_law([x['tq'] for x in r], [x['strict'] for x in r], [x['sent'] * 0.004 for x in r], [x['act'] == 2 for x in r])
  car = np.array([x['rec'] for x in r], np.uint8).T
  assert np.array_equal(car, ref)
  assert car[0].max() == 255 and (car[0] == 0).sum() > 300


@pytest.mark.parametrize("i", range(len(SCENES)))
def test_what_holds_by_construction(i):
  r = run(SCENES[i])
  since = 10 ** 6
  seen = dict(clear=0, light=0, lower=0, hold_up=0)
  for x in r:
    conf, shadow, ema, hold = x['rec']
    sent = x['sent']
    since = 0 if x['strict'] else since + 1
    assert shadow <= sent <= 250                      # the shadow gain is never above the gain sent
    assert hold >= sent                               # the hold gain is never below it ...
    if x['strict']:
      assert hold == sent                             # ... and is the gain sent on every strict frame (rule 1)
    if x['act'] != 2:
      assert shadow == 0 and hold == 0 and sent == 0  # a frame that does not send
    if conf == 0:
      assert shadow == sent
    if since >= fdc.P214_MEMORY:                      # no strict frame in the memory: confidence 0, shadow = sent
      assert conf == 0 and shadow == sent
    if since > P.HAND_CONF_HOLD_AFTER_FRAMES + 25:    # ... and the hold gain is back on the gain sent (0.04 a frame from 1)
      assert hold == sent
      seen['clear'] += 1
      seen['light'] += 60.0 <= abs(x['tq']) < 120.0
    seen['lower'] += shadow < sent
    seen['hold_up'] += hold > sent
  assert seen['clear'] > 300 and seen['lower'] >= (21 if i < 3 else 0)
  if i < 3:
    assert seen['light'] > 50 and seen['hold_up'] > 20


def _steps(tq, strict=None, sent=None, sending=None):
  st = [0.0, 0.0, 0.0, 0, 0.0, 0, 0, int(P.HAND_CONF_HOLD_AFTER_FRAMES) + 1] + [0.0] * int(P.HAND_CONF_HOLD_BLOCKS)
  out = []
  for k, t in enumerate(tq):
    ccmod._hand_conf_step(st, float(t), abs(t) >= 120.0 if strict is None else bool(strict[k]), 1.0 if sent is None else float(sent[k]),
                          True if sending is None else bool(sending[k]))
    out.append((st[1], ((st[6] >> 8) & 0xFF) * 0.004, ((st[6] >> 24) & 0xFF) * 0.004, st[0]))
  return np.array(out)


def test_a_light_resting_hand_never_raises_the_confidence():
  rng = np.random.default_rng(4)
  for sign in (1.0, -1.0):
    c = _steps(sign * rng.uniform(60.0, 119.9, 2000))
    assert not c[:, 0].any() and (c[:, 1] == 1.0).all() and (c[:, 2] == 1.0).all()
  # ... not even when its low-pass stands in the band, as long as no frame is strict (torque 119.9, or an EPS flag missing)
  c = _steps(np.full(500, 300.0), strict=np.zeros(500, bool))
  assert not c[:, 0].any() and abs(c[-1, 3] - 300.0) < 1e-6
  # ... and a strict frame by the flag alone, with the low-pass under the band, is no torque evidence
  c = _steps(np.full(500, 100.0), strict=np.ones(500, bool))
  assert not c[:, 0].any()


def test_up_at_once_down_slowly_after_a_long_hand_fast_after_a_pulse():
  # a long hand: 1 s of 300 Nm, then nothing
  c = _steps(np.r_[np.zeros(50), np.full(100, 300.0), np.full(300, 50.0)])[:, 0]
  assert c[49] == 0.0 and c[50] == 0.0 and c[51] > 0.4 and c[52] > 0.9 and c[53] == 1.0   # low-pass 100 / 167 / 211 / 241: full on the fourth frame
  assert c[149] == 1.0
  d = -np.diff(c[150:250])
  assert np.allclose(d[:70], 0.01, atol=1e-9)                           # 0.01 a frame while the memory is full ...
  assert abs(c[150 + 49] - 0.5) < 1e-9 and (d[72:86] > 0.0105).all() and d[72:86].max() < 0.026   # ... a little faster as it drains
  assert c[150 + 86] > 0.0 and not c[150 + 88:].any()                   # 0.88 s from 1 to 0
  # a short pulse: 3 frames of 300 Nm
  c = _steps(np.r_[np.zeros(50), np.full(3, 300.0), np.zeros(100)])[:, 0]
  k = int(np.argmax(c))
  d = -np.diff(c[k:k + 7])
  assert c[k] > 0.9 and d.min() > 0.11 and d.max() < 0.1201             # nearly the fast decay: the memory holds 3 frames
  assert not c[k + 9:].any()                                            # gone within 9 frames
  # a long hand that lets go completely: once the low-pass has been under 40 Nm for 12 frames the decay is the fast one
  c = _steps(np.r_[np.zeros(50), np.full(100, 300.0), np.zeros(200)])[:, 0]
  d = -np.diff(c[150:190])
  assert abs(d[2] - 0.01) < 1e-9 and abs(d[16] - 0.12) < 1e-9 and c[150 + 20] > 0.0 and not c[150 + 22:].any()


def test_the_hold_gain_comes_back_at_once_after_a_strict_frame_under_a_light_hand():
  q = lambda x: np.floor(np.asarray(x) / 0.004 + 0.5) * 0.004  # noqa: E731
  # no strict frame: whatever the car's laws do to the gain under a light hand, the hold gain is the gain sent
  tq = np.r_[np.zeros(200), np.full(400, 90.0)]
  sent = np.r_[np.ones(200), np.maximum(0.4, 1.0 - 0.01 * np.arange(400))]
  c = _steps(tq, sent=sent)
  assert not c[:, 0].any() and np.allclose(c[:, 1], q(sent)) and np.allclose(c[:, 2], q(sent))
  # a light hand with one pulse of two strict frames: the stack cuts to 0 and climbs 0.004 a frame; the confidence is
  # gone in six frames, so the hold gain climbs 0.04 a frame to the level of before and stays for the memory
  tq = np.r_[np.zeros(100), np.full(100, 90.0), np.full(2, 250.0), np.full(398, 90.0)]
  sent = np.r_[np.ones(200), np.zeros(2), np.minimum(1.0, 0.004 * np.arange(1, 399))]
  c = _steps(tq, sent=sent)
  assert (c[200:202, 2] == 0.0).all() and c[201, 0] > 0.1 and not c[208:, 0].any()
  assert np.diff(c[201:300, 2]).max() <= 0.04 + 1e-9 and (c[230:302, 2] == 1.0).all()       # full again 0.3 s after the pulse
  assert (c[:, 2] >= q(sent) - 1e-9).all() and (c[:, 1] <= q(sent) + 1e-9).all()
  # ... and after HAND_CONF_HOLD_AFTER_FRAMES it goes back to the gain sent by 0.04 a frame
  assert c[301, 2] == 1.0 and abs(c[302, 2] - 0.96) < 1e-9 and np.allclose(c[330:, 2], q(sent[330:]))
  # a firm hand of a second, then a light one: the confidence keeps the hold gain down while its memory lasts
  tq = np.r_[np.zeros(200), np.full(100, 300.0), np.full(300, 90.0)]
  sent = np.r_[np.ones(200), np.zeros(100), np.minimum(1.0, 0.004 * np.arange(1, 301))]
  c = _steps(tq, sent=sent)
  assert (c[200:300, 2] == 0.0).all() and (c[200:300, 1] == 0.0).all()
  k = np.arange(300, 380)
  assert (c[k, 2] <= (1.0 - c[k, 0]) + 0.004).all() and c[340, 0] > 0.5 and c[340, 2] < 0.5   # under 1 - confidence
  assert (c[300:, 2] >= q(sent[300:]) - 1e-9).all() and c[395, 2] > q(sent[395]) + 0.3      # ... and above the stack as it fades
  # a frame that does not send: 0, and the level starts afresh
  n = 600
  c = _steps(np.r_[np.zeros(195), np.full(2, 250.0), np.zeros(403)], sent=np.r_[np.ones(200), np.zeros(10), np.full(390, 0.2)],
             sending=np.r_[np.ones(200), np.zeros(10), np.ones(390)] > 0)
  assert len(c) == n and (c[200:210, 2] == 0.0).all() and (c[210:, 2] == 0.2).all()


def test_nothing_reads_the_record():
  def src(rel):
    with open(os.path.join(ROOT, rel), encoding="utf-8") as f:
      return f.read()
  cc = src("opendbc_repo/opendbc/car/hyundai/carcontroller.py")
  # the attribute: one write, one hand-over to the step, and by name in its skip set and in the test for its start
  assert cc.count("self.hand_log") == 2 and cc.count("self.hand_log = ([") == 1
  assert cc.count("getattr(self, 'hand_log', None) is None") == 1 and cc.count("_hand_conf_step(self.hand_log, ") == 1
  assert cc.count("'hand_log'") == 2 and cc.count("_hand_conf_step(") == 2
  assert cc.count("CarControllerParams.HAND_CONF_LOG") == 1 and cc.count("k in _P214_LOG") == 1
  body = cc[cc.index("def _hand_conf_step("):cc.index("def process_hud_alert(")]
  assert "self" not in body.split('"""')[2] and "CS." not in body      # the step reads its arguments and the constants only
  for rel in ("opendbc_repo/opendbc/car/hyundai/carstate.py", "opendbc_repo/opendbc/car/hyundai/hyundaicanfd.py",
              "openpilot/selfdrive/controls/controlsd.py", "openpilot/sunnypilot/selfdrive/controls/controlsd_ext.py"):
    assert "hand_log" not in src(rel) and "HAND_CONF" not in src(rel) and "handShadowGain" not in src(rel), rel
  card = src("openpilot/selfdrive/car/card.py")
  assert card.count("hand_log") == 1 and all(card.count("CS_SP." + k) == 1 for k in ("handConfidence", "handShadowGain", "handTorqueEma", "handHoldGain"))
  for name in ("handConfidence", "handShadowGain", "handTorqueEma", "handHoldGain"):
    hits = [rel for rel in ("openpilot/selfdrive/controls/controlsd.py", "openpilot/selfdrive/selfdrived/selfdrived.py",
                            "openpilot/sunnypilot/selfdrive/controls/controlsd_ext.py") if os.path.exists(os.path.join(ROOT, rel))
            and name in src(rel)]
    assert not hits, (name, hits)


def test_a_record_held_at_any_value_changes_nothing(monkeypatch):
  sc = SCENES[2]
  on = run(sc)
  step = ccmod._hand_conf_step

  def stuck(st, *a, **k):
    step(st, *a, **k)
    st[1], st[4], st[6] = 1.0, 1.0, 0xFAFFFFFF
  monkeypatch.setattr(ccmod, "_hand_conf_step", stuck)
  st = run(sc)
  assert [x['msgs'] for x in st] == [x['msgs'] for x in on] and [x['out'] for x in st] == [x['out'] for x in on]
  assert all(x['rec'] == (255, 255, 255, 250) for x in st)


def test_schema_and_the_publisher():
  from openpilot.cereal import custom
  src = open(os.path.join(ROOT, "openpilot", "cereal", "custom.capnp")).read()
  for line in ("gainCauseFlags @31 :UInt16;", "handConfidence @32 :UInt8;", "handShadowGain @33 :UInt8;", "handTorqueEma @34 :UInt8;",
               "handHoldGain @35 :UInt8;"):
    assert line in src
  sp = custom.CarStateSP.new_message(handConfidence=255, handShadowGain=250, handTorqueEma=255, handHoldGain=250, gainCauseFlags=0xFFFF)
  assert (sp.handConfidence, sp.handShadowGain, sp.handTorqueEma, sp.handHoldGain, sp.gainCauseFlags) == (255, 250, 255, 250, 0xFFFF)
  # a message of the build before reads 0 in all four (and the fields next to them keep their values)
  old = custom.CarStateSP.new_message(gainStageSent=250, gainCauseFlags=0x8001, laneShareBusFlags=0x7F).as_reader()
  assert (old.handConfidence, old.handShadowGain, old.handTorqueEma, old.handHoldGain) == (0, 0, 0, 0)
  assert (old.gainStageSent, old.gainCauseFlags, old.laneShareBusFlags) == (250, 0x8001, 0x7F)
  # Phase 214 used spare bytes. Phase 222 adds three words to the former nine, the counter and press-floor fields of Phases 224-227 one more,
  # the vehicles of Phase 332 one more.
  assert custom.CarStateSP.schema.node.struct.dataWordCount == 14
  assert len(custom.CarStateSP.new_message().to_bytes()) == len(sp.to_bytes()) == CARSTATESP_BYTES
  # card.state_update's own lines on a car
  lines = open(os.path.join(ROOT, "openpilot", "selfdrive", "car", "card.py")).read().splitlines()
  i0 = next(i for i, ln in enumerate(lines) if ln.strip() == "_hl = getattr(self.CI.CC, 'hand_log', None)")
  lines = [ln.strip() for ln in lines[i0:i0 + 4]]
  assert lines[3].startswith("CS_SP.handTorqueEma, CS_SP.handHoldGain = ")

  def card(cc):
    m = custom.CarStateSP.new_message()
    env = {"CS_SP": m, "self": types.SimpleNamespace(CI=types.SimpleNamespace(CC=cc))}
    for ln in lines:
      exec(ln, env)
    return m.handConfidence, m.handShadowGain, m.handTorqueEma, m.handHoldGain
  assert card(None) == card(types.SimpleNamespace()) == card(types.SimpleNamespace(hand_log=None)) == (0, 0, 0, 0)
  assert card(types.SimpleNamespace(hand_log=[0.0, 0.0, 0.0, 0, 0.0, 0, None, 101])) == (0, 0, 0, 0)
  assert card(types.SimpleNamespace(hand_log=[0.0] * 6 + [255 | 250 << 8 | 7 << 16 | 51 << 24])) == (255, 250, 7, 51)
  s = Sim()
  for k in range(400):
    s.step(v=40.0 * KPH, tq=260.0 if 200 <= k < 260 else 0.0, wheel=1.0, cmd=3.0, mdps_angle_2=1.0, lat_active=True, cruise_enabled=True,
           lane_prob_min=1.0, pressed=False, mdps_zero_fast=(0.0, 0.0, 30))
    assert card(s.cc) == tuple((int(s.cc.hand_log[6]) >> (8 * i)) & 0xFF for i in range(4))
  assert card(s.cc)[0] == 0 and s.cc.hand_log[1] == 0.0
  rc = _load("replay_cc_p214", "replay_cc.py")
  h = rc.hand_stages(np.array([255 | 250 << 8 | 7 << 16 | 51 << 24], np.uint32))
  assert [round(float(x[0]), 3) for x in h] == [1.0, 1.0, 28.0, 0.204]


CARSTATESP_BYTES = 128   # Phase 222 adds three words, Phases 224-227 one, Phase 332 one


# ---- the v28 columns and the table ---------------------------------------------------------------------------------------

V28 = ("sp_hand_conf", "sp_hand_shadow", "sp_hand_ema", "sp_hand_hold")


def test_v28_columns_through_the_extractor():
  from phase_tests.test_phase205 import T0, ev
  import tools.i6nv3_bench.route_extract as rx
  n = 400
  i = np.arange(n - 1)

  def log(field=True):
    rnd = np.random.default_rng(5).integers(0, 400000, n) * 1e-9
    msgs = []
    for j in range(n):
      t = T0 + j * 0.01 + rnd[j]
      e, cs = ev(t, "carState"); cs.vEgo = 20.0; msgs.append(e)
      e, sp = ev(t + 0.0005, "carStateSP")
      sp.gainStageSent = (j * 7) % 251; sp.gainCauseFlags = (j * 331) % 65536
      if field:
        sp.handConfidence = j % 256; sp.handShadowGain = (j * 3) % 251; sp.handTorqueEma = (j * 5) % 256; sp.handHoldGain = (j * 11) % 251
      msgs.append(e)
    return msgs
  r = rx.extract(log())
  assert int(r["version"]) == rx.VERSION == 31 and "v28 " in rx.__doc__.splitlines()[0]
  want = dict(sp_hand_conf=(i % 256) / 255.0, sp_hand_shadow=((i * 3) % 251) * 0.004, sp_hand_ema=((i * 5) % 256) * 4.0,
              sp_hand_hold=((i * 11) % 251) * 0.004, sp_gain_sent=((i * 7) % 251) * 0.004)
  for k, x in want.items():   # row k holds the last message before its carState: the one of frame k - 1 (as the v24 columns)
    assert r[k].shape == (n,) and r[k][0] == 0 and np.allclose(r[k][1:], x, rtol=0, atol=1e-12), k
  assert np.array_equal(r["sp_gain_why"][1:], (i * 331) % 65536)
  old = rx.extract(log(field=False))
  assert not any(old[k].any() for k in V28) and all(np.array_equal(old[k], r[k]) for k in ("T", "sp_gain_sent", "sp_gain_why"))
  assert rx.hand_fields(types.SimpleNamespace()) == (0.0, 0.0, 0.0, 0.0)
  assert rx.hand_fields(types.SimpleNamespace(handConfidence=255, handShadowGain=250, handTorqueEma=30, handHoldGain=125)) == (1.0, 1.0, 120.0, 0.5)


def _archive(n=9000, seed=3, v=60.0):
  """an archive as the extractor writes it from a car with the fields: hands off, a light resting hand, a firm press with
  the EPS flag, a let-go, a pulse; the hands-on label follows the hand; the logged columns are the law's own bytes on
  the rows of their steps (two rows later)"""
  rng = np.random.default_rng(seed)
  tq, pr, hod = rng.normal(0.0, 6.0, n), np.zeros(n, bool), np.zeros(n, int)
  tq[1000:2500] += 90.0; hod[900:2600] = 3                                   # a light resting hand
  tq[3000:3400] += 300.0; pr[3010:3400] = True; hod[2950:3420] = 3            # a press, then a let-go
  tq[5000:5003] += 260.0                                                      # a pulse with nobody there
  tq[6000:6600] += 95.0; tq[6300:6310] += 80.0; hod[5900:6700] = 3            # a light hand with ten strict rows in it
  tq[7000:7150] += 320.0; pr[7010:7150] = True; tq[7150:7170] += 100.0; tq[7170:7300] += 330.0; pr[7180:7300] = True
  hod[6950:7350] = 3                                                          # a manoeuvre: press, ease for 0.2 s, press
  strict = pr | (np.abs(tq) >= 120.0)
  sent = np.ones(n)
  g = 1.0
  for k in range(n):                                                          # a plain stack: 0 on strict rows, back at 0.04 a row
    g = 0.0 if strict[k] else min(1.0, g + 0.04)
    sent[k] = g
  act = np.ones(n, bool)
  hb = fdc.hand_conf_law(tq, strict, sent, act)
  lag = lambda x: np.r_[np.zeros(2), x[:-2]]  # noqa: E731
  d = dict(T=100.0 + 0.01 * np.arange(n), v=np.full(n, v), tq_s=tq, pressed=pr.astype(float), hand_flags=np.zeros(n), lat=np.ones(n),
           lb=np.zeros(n), rb=np.zeros(n), lcs=np.zeros(n), ang=np.zeros(n), mdps_ang2_hold=np.zeros(n), k_meas=np.zeros(n),
           gain=sent, tx_step_gain=sent, tx_step_active=np.full(n, 2.0), tx_step_angle=np.full(n, 1.0), hod=hod,
           sp_gain_own=lag(sent), sp_gain_shift=lag(sent), sp_gain_last=lag(sent), sp_gain_sent=lag(sent), sp_gain_why=np.zeros(n),
           sp_hand_conf=lag(hb[0] / 255.0), sp_hand_shadow=lag(hb[1] * 0.004), sp_hand_ema=lag(hb[2] * 4.0), sp_hand_hold=lag(hb[3] * 0.004))
  return d, hb, sent, strict


def test_the_table_on_a_constructed_drive(capsys):
  d, hb, sent, strict = _archive()
  s = fdc.p214_drive(d)
  assert s['src'] == 'logged' and s['has_hod']
  S = fdc.p214_signals(d)
  assert np.array_equal(S['conf_b'][:-2], hb[0][:-2]) and np.array_equal(S['shadow_b'][:-2], hb[1][:-2])   # on the rows of their steps
  # an archive without the fields: the same law computed from the logged columns, the same table
  d0 = {k: v for k, v in d.items() if not k.startswith('sp_hand_')}
  s0 = fdc.p214_drive(d0)
  assert s0['src'] == 'computed'
  assert s0['man'] == s['man'] and s0['light']['all']['rows'] == s['light']['all']['rows']
  # 1 the label: the confidence is above 0 on label-on rows only where a strict row was near; never with nobody there but the pulse
  r = next(x for x in s['roc'] if x['band'] == (60.0, 90.0))
  assert r['on'] > 3000 and r['off'] > 3000 and r['auc'] > 0.55 and r['fpr0'] < 0.01 and r['tpr0'] > 0.2
  # 2 the manoeuvres (a press; press, ease, press): the stack comes back between the presses, the shadow does not
  m = s['man']
  assert m['n'] == 2 and m['rev'][0] > m['rev'][1] and m['teeth'][0] > m['teeth'][1] and m['force'][0] > m['force'][1]
  assert max(m['half'][1]) <= max(m['half'][0])
  # 3 the let-go at row 3400: the shadow is the gain sent again within the memory
  assert len(s['rel']['equal']) >= 1 and 20 < max(s['rel']['equal']) <= fdc.P214_MEMORY + 2
  assert s['rel']['half'][1][0] >= s['rel']['half'][0][0]
  # 4 the light resting hand: equal where no strict row is in the memory (checked inside), lower only after the ten strict rows
  lh = s['light']
  assert lh['clear']['rows'] > 1500 and lh['clear']['differ'] == 0 and lh['clear']['sent'] == lh['clear']['shadow'] == 1.0
  assert lh['all']['rows'] > lh['clear']['rows'] and 0 < lh['all']['differ'] < 150 and lh['all']['hold'] >= lh['all']['sent']
  # 5 hands off: the pulse raises the confidence for a moment
  assert s['off']['conf_ep'] == 1 and s['off']['conf_rows'] < 15
  fdc.print_p214('constructed', s)
  out = capsys.readouterr().out
  assert "equal by construction: checked" in out and "(logged;" in out and "5 hands off" in out
  # a record that lowers a light resting hand stops the table
  bad = dict(d, sp_hand_shadow=np.where((np.arange(len(sent)) > 1500) & (np.arange(len(sent)) < 1600), 0.5, d['sp_hand_shadow']))
  with pytest.raises(AssertionError):
    fdc.p214_drive(bad)
  # ... and so does a shadow above the gain sent
  with pytest.raises(AssertionError):
    fdc.p214_drive(dict(d, sp_hand_shadow=d['sp_hand_shadow'] + 0.1 * (d['sp_gain_sent'] < 0.5)))


def test_the_table_reads_a_replay():
  rc = _load("replay_cc_p214b", "replay_cc.py")
  assert "hlg" in open(rc.__file__).read() and callable(rc.hand_stages)
  d, hb, sent, strict = _archive(4000)
  n = len(sent)
  sb = np.floor(sent / 0.004 + 0.5).astype(np.uint32)
  res = dict(idx=np.arange(n), act=np.ones((1, n), np.int8), dp=np.zeros((1, n), bool), sw=np.ones((1, n), np.float32),
             gst=(sb | sb << 8 | sb << 16 | sb << 24)[None], gwy=np.zeros((1, n), np.uint16),
             hlg=(hb[0].astype(np.uint32) | hb[1].astype(np.uint32) << 8 | hb[2].astype(np.uint32) << 16 | hb[3].astype(np.uint32) << 24)[None])
  s = fdc.p214_drive({k: v for k, v in d.items() if not k.startswith('sp_hand_')}, res)
  assert s['src'] == 'replay' and s['light']['clear']['differ'] == 0 and s['light']['clear']['rows'] > 1000
  with pytest.raises(SystemExit):
    fdc.p214_drive(d, dict(res, idx=np.arange(n - 1)))


def test_documents():
  def src(rel):
    with open(os.path.join(ROOT, rel), encoding="utf-8") as f:
      return f.read()
  rules, log, rep, readme = (src("tools/i6nv3_bench/STEERING_RULES.md"), src("CHANGELOG.md"), src("tools/i6nv3_bench/ROUTE8_REPORT.md"),
                             src("tools/i6nv3_bench/README.md"))
  assert "`HAND_CONF_LOG = False`" in rules and "handShadowGain" in rules
  assert "Phase 214" in log and "HAND_CONF_LOG" in log and log.index("Phase 214") < log.index("Phase 212")
  assert "## §239 " in rep
  assert "p214" in readme and "v28" in readme and "sp_hand_conf" in readme
  for text in (rules, log, rep, readme):
    assert not re.search(r"HAND_CONF_HOLD_CLEAR", text)
