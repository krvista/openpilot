"""Phase 145 (12-12, t198, report §174): two strict-frame authority increases found in report §173, fixed.

  rain   0x35C byte 18 bit 0 is the front-wiper switch POSITION AUTO (t197 wiper test), so the Phase 143 latch (600 s
         after the bit was last 1) only stretched rain mode past the switch leaving AUTO (de 12-11: 868 s on a dry road,
         24 hand frames with more gain). RAIN_LATCH = False: the owner's switch-based rule (on 5 s after AUTO, off 60 s
         after the switch leaves AUTO). Rain mode itself still left 77-277 hand frames per rainy drive with more gain
         than the dry path (open-loop divergence of the slower ramps), so RAIN_DRY_SHADOW: a clone with the rain input
         forced off runs while rain mode can act, and in a hand frame the sent wire / gain / gain x |wire - wheel| are not
         above the clone's. Kill: RAIN_DRY_SHADOW = False.
  p138   Phase 138 cc1-1 (FAST_RETURN_ARM_LAT_ONLY) took the re-engage through the taper, which in hand frames right
         after lateral came back carried more than the pre-138 path (cc 07:51:14 0.08 -> 0.84-1.0). P138_SHADOW: a clone
         running the pre-138 rule from the first lateral-on frame where it differs, the same guard. Kill: P138_SHADOW =
         False.
  All kill switches together (and RAIN_LATCH = True) were HEAD 0ee01d084 (Phase 144) bit for bit. Phase 170 removed the
  Phase 143 latch (off since this phase), so the kills are pinned to the base build d2e16f2463 with the latch at its
  shipped off position (BASE_* below, _trace() run on that tree)."""
import contextlib
import hashlib
import os
import re
import types

import numpy as np
import pytest

from phase_tests.harness import Sim
from opendbc.car import DT_CTRL
from opendbc.car.hyundai import carcontroller as ccmod
from opendbc.car.hyundai.carcontroller import CarController
from opendbc.car.hyundai.values import CarControllerParams as P

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
KPH = 1 / 3.6

# Phase 170: _trace() on d2e16f2463 with KILL (latch off as shipped) / and FAST_RETURN_ARM_LAT_ONLY = False
BASE_DIGEST = "2e41bf994566e3ce77b5d3c84cf65cc23f646e761fc78484e3a918fb84e0248a"
BASE_DIGEST_ARM_OFF = "081428c892e36642c10a8619752ed67fe9377dad7e0d90d7817b6f2623c6d29e"
KILL = dict(P138_SHADOW=False, RAIN_DRY_SHADOW=False, HOLD_CLIMB_FREEZE=False,   # (Phase 148 later)
            RAIN_POSTFILTER=False)                                                                # (Phase 151 later)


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


def incident(v_kph=27.0, blip_at=1050, blip_nm=140.0, blip_len=50, cmd=8.0, n=1400, lat_on=1000, wiper=None):
  """cc 07:51:14 type: lateral off with a 500 Nm press (5-6 s), lateral on at 10 s with op 8 deg off the wheel, a short
  125-149 Nm blip just after"""
  lat = np.arange(n) >= lat_on
  tq = np.zeros(n)
  tq[500:600] = 500.0
  tq[blip_at:blip_at + blip_len] = blip_nm
  return dict(lat=lat, tq=tq, v=v_kph, cmd=np.where(lat, cmd, 0.0), wheel=np.zeros(n),
              wiper=np.zeros(n, bool) if wiper is None else wiper)


def fuzz(seed, n=4000, rain=False):
  rng = np.random.default_rng(seed)
  lat = np.ones(n, bool)
  tq = np.zeros(n)
  k = 0
  while k < n:
    ln = int(rng.integers(50, 600))
    kind = rng.integers(0, 6)
    if kind == 0:
      lat[k:k + ln] = False
      if rng.random() < 0.8:
        tq[k + ln // 3:k + ln // 3 + 100] = rng.choice([-1, 1]) * 500
      if rng.random() < 0.8:
        b = k + ln + int(rng.integers(5, 200))
        tq[b:b + int(rng.integers(10, 60))] = rng.choice([-1, 1]) * rng.choice([125, 140, 200, 300])
      k += ln + 250
      continue
    if kind in (1, 2):
      tq[k:k + ln] = rng.choice([-1, 1]) * rng.choice([130, 160, 250, 400, 600])
    if kind == 3:
      tq[k:k + min(ln, 40)] = rng.choice([-1, 1]) * 140
    k += ln
  wiper = np.zeros(n, bool)
  if rain:
    wiper[int(n * 0.1):int(n * 0.6)] = True
  i = np.arange(n)
  return dict(lat=lat, tq=tq, wiper=wiper, v=float(rng.choice([8, 15, 27, 50, 80])),
              cmd=6.0 * np.sin(i / rng.uniform(80, 300)) + rng.uniform(-4, 4), wheel=3.0 * np.sin(i / rng.uniform(100, 400)))


def run(sc, wiper=True, rows=False):
  """open loop (the wheel is the scenario's): per frame (sent gain, |sent wire - wheel|) or the message rows"""
  s = Sim()
  out = []
  for k in range(len(sc['lat'])):
    s.step(v=sc['v'] * KPH, tq=float(sc['tq'][k]), wheel=float(sc['wheel'][k]), cmd=float(sc['cmd'][k]),
           lat_active=bool(sc['lat'][k]), cruise_enabled=True, lane_prob_min=1.0, wiper=bool(sc['wiper'][k]) and wiper)
    if rows:
      m = s.lkas_alt()
      out.append((int(m['LKAS_ANGLE_ACTIVE']), float(m['ADAS_StrAnglReqVal']), float(m['ADAS_ACIAnglTqRedcGainVal'])))
    else:
      c = s.cc
      act = bool(c.steer_debug_flags & ccmod.SF_WIRE_ACTIVE)
      out.append((c.aci_gain_wire if act else 0.0, abs(c.wire_sent_last - sc['wheel'][k]), bool(c.fr_on),
                  getattr(c, 'p138_shadow', None) is not None, getattr(c, 'dry_shadow', None) is not None))
  return out if rows else np.array(out, dtype=float)


def _trace():
  """digest of the message rows over the incident scenarios (no rain), a rainy one with presses and a rainy re-engage"""
  h = hashlib.sha256()
  n = 21000
  rain = np.zeros(n, bool)
  rain[1000:5000] = True
  scen = [incident(), incident(v_kph=15.0, blip_at=1020), incident(v_kph=50.0, blip_at=1050, cmd=3.0),
          dict(fuzz(3, n=n), wiper=rain), dict(incident(n=n, lat_on=6000), wiper=rain), fuzz(5, n=3000)]
  for sc in scen:
    for r in run(sc, rows=True):
      h.update(b"%d,%.4f,%.4f;" % r)
  return h.hexdigest()


def _hand(sc):
  return np.abs(sc['tq']) >= 120.0      # (the EPS flag needs 350 for 5 frames: inside this set)


def _check_not_above(new, refs, hand):
  gm = np.min([x[:, 0] for x in refs], 0)
  em = np.min([x[:, 1] for x in refs], 0)
  fm = np.min([x[:, 0] * x[:, 1] for x in refs], 0)
  assert not (hand & (new[:, 0] > gm + 1e-9)).any()
  assert not (hand & (new[:, 0] * new[:, 1] > fm + 1e-6)).any()
  assert not (hand & (new[:, 1] > em + 1e-6)).any()


# ====================================================================== constants / kill switches
def test_constants():
  assert not hasattr(P, "RAIN_LATCH") and P.RAIN_WIPER_ON_FRAMES == 500 and P.RAIN_WIPER_OFF_FRAMES == 6000   # (Phase 170)
  assert P.P138_SHADOW is True and P.RAIN_DRY_SHADOW is True and P.FAST_RETURN_ARM_LAT_ONLY is True
  assert P.P138_SHADOW_MAX_FRAMES == 6000 and P.RAIN_DRY_TAIL_FRAMES == 6000
  # press thresholds unchanged
  assert P.DRIVER_PRESSED_RAW_NM == 250.0 and P.FAST_RETURN_NM == 120.0


@pytest.mark.usefixtures("before_phase319")   # (Phase 319, later: digests of an earlier build over drives with sudden grabs)
def test_kill_switches_are_head_bit_for_bit(monkeypatch):
  monkeypatch.setattr(P, "CMD_CATCHUP", False)   # Phase 162 (later): one 0.1-deg step on the bus angle on a confirmed trend
  with cfg(**KILL):
    assert _trace() == BASE_DIGEST
  with cfg(**KILL, FAST_RETURN_ARM_LAT_ONLY=False):
    assert _trace() == BASE_DIGEST_ARM_OFF
  # the pre-138 switch alone turns the clone off (nothing to guard against)
  with cfg(FAST_RETURN_ARM_LAT_ONLY=False):
    r = run(incident())
  assert not r[:, 3].any()


# ====================================================================== rain: the switch-based rule
def _state():
  return types.SimpleNamespace(wiper_on_frames=0, wiper_off_frames=0, wiper_stale_frames=0, rain_active=False, rain_w=0.0)


def _drive(seq):
  st, cs, act, w = _state(), types.SimpleNamespace(), [], []
  for on, stale in seq:
    cs.wiper_front_on, cs.wiper_stale, cs.wiper_mist_pulse = bool(on), bool(stale), False
    CarController._update_rain(st, cs)
    act.append(st.rain_active)
    w.append(st.rain_w)
  return act, w


def test_rain_switch_based_on_5s_off_60s():
  """AUTO for 120 s, then OFF: rain mode from 5 s after AUTO to 60 s after the switch leaves AUTO (no 600 s hold)"""
  seq = [(1, 0)] * 12000 + [(0, 0)] * 20000
  act, w = _drive(seq)
  assert act.index(True) == P.RAIN_WIPER_ON_FRAMES - 1
  off = 12000 + P.RAIN_WIPER_OFF_FRAMES - 1
  assert act[off - 1] and not act[off] and not any(act[off:])
  # the weight decays as before (the controller's rain rule is exactly Phase 37a)
  assert all(b <= a for a, b in zip(w[off:], w[off + 1:], strict=False)) and w[-1] > 0.0
  with cfg(RAIN_DRY_SHADOW=False):
    assert _drive(seq) == (act, w)


def test_rain_de_type_auto_switch_dry_road():
  """de 12-11: the switch left in AUTO for 286 s on a dry road, then OFF: rain mode ends 60 s after it (was 600 s)"""
  seq = [(0, 0)] * 1000 + [(1, 0)] * 28600 + [(0, 0)] * 70000
  act, _ = _drive(seq)
  on = sum(act) * DT_CTRL
  assert on == pytest.approx(286.0 - 5.0 + 60.0, abs=0.02)   # (the Phase 143 latch held it 600 s; removed in Phase 170)


def test_rain_stale_counts_as_off():
  act, _ = _drive([(1, 0)] * 1000 + [(1, 1)] * (P.RAIN_WIPER_OFF_FRAMES + 10))
  assert act[999] and not act[-1]


# ====================================================================== p138: the pre-138 clone
def test_p138_incident_capped_by_the_pre138_path():
  """cc 07:51:14 type (27 km/h, 140 Nm blip right after re-engage): HEAD 1.0, pre-138 0.04-0.2, now the minimum"""
  sc = incident()
  new = run(sc)
  with cfg(P138_SHADOW=False):
    head = run(sc)
  with cfg(FAST_RETURN_ARM_LAT_ONLY=False):
    pre = run(sc)
  hand = _hand(sc)
  b = slice(1050, 1060)
  assert head[b, 0].min() >= 0.99 and pre[b, 0].max() < 0.5        # the §173 increase is in this scenario
  _check_not_above(new, [head, pre], hand)
  assert np.allclose(new[1050:1100, 0], np.minimum(head[1050:1100, 0], pre[1050:1100, 0]))
  # the clone runs from the engage (here the pre-138 path keeps its handover armed below MATCH_HANDOVER_MIN_KPH, so
  # it is still running at the end; test_p138_clone_time_cap / test_p138_clone_drops_after_converging)
  assert not new[:1000, 3].any() and new[1000:, 3].all()


@pytest.mark.parametrize("v_kph,blip_at,cmd", [(15.0, 1020, 8.0), (27.0, 1020, 3.0), (50.0, 1050, 8.0), (50.0, 1020, 8.0)])
def test_p138_incident_variants(v_kph, blip_at, cmd):
  sc = incident(v_kph=v_kph, blip_at=blip_at, cmd=cmd)
  new = run(sc)
  with cfg(P138_SHADOW=False):
    head = run(sc)
  with cfg(FAST_RETURN_ARM_LAT_ONLY=False):
    pre = run(sc)
  hand = _hand(sc)
  assert (hand & (head[:, 0] > pre[:, 0] + 0.005)).any()
  _check_not_above(new, [head, pre], hand)


def test_p138_hands_off_taper_kept():
  """cc1-1's intended benefit: the hands-off re-engage goes through the taper, no let-go lead; until the first hand
  frame every frame is exactly the cc1-1 path"""
  sc = incident(blip_at=1300)
  new = run(sc)
  with cfg(P138_SHADOW=False):
    head = run(sc)
  with cfg(FAST_RETURN_ARM_LAT_ONLY=False):
    pre = run(sc)
  assert pre[1000:1300, 2].any() and not new[:, 2].any()           # pre-138: a lead; cc1-1 (and now): none
  assert np.array_equal(new[:1300, :2], head[:1300, :2])


@pytest.mark.parametrize("seed", range(8))
def test_fuzz_never_above_any_reference(seed):
  """random lateral-off presses, re-engages, blips and holds (odd seeds with rain): in every hand frame the sent gain,
  gain x |wire - wheel| and |wire - wheel| are not above the cc1-1 path, the pre-138 path, nor (rain) the dry path"""
  rain = seed % 2 == 1
  sc = fuzz(seed, rain=rain)
  new = run(sc)
  refs = []
  with cfg(P138_SHADOW=False, RAIN_DRY_SHADOW=False):
    refs.append(run(sc))
  with cfg(FAST_RETURN_ARM_LAT_ONLY=False, RAIN_DRY_SHADOW=False):
    refs.append(run(sc))
  if rain:
    refs.append(run(sc, wiper=False))
  _check_not_above(new, refs, _hand(sc))


def test_clone_identity_and_sync():
  """a clone without a change runs exactly as the controller (every message, every frame), rain and presses included"""
  sc = fuzz(11, n=2500, rain=True)
  a, b = Sim(), Sim()
  for k in range(500):
    for s in (a, b):
      s.step(v=sc['v'] * KPH, tq=float(sc['tq'][k]), wheel=float(sc['wheel'][k]), cmd=float(sc['cmd'][k]),
             lat_active=bool(sc['lat'][k]), cruise_enabled=True, lane_prob_min=1.0, wiper=bool(sc['wiper'][k]))
  with cfg(P138_SHADOW=False, RAIN_DRY_SHADOW=False):
    b.cc = b.cc._p145_clone('x')
    b.cc.p145_kind = None
    for k in range(500, 2500):
      ma = a.step(v=sc['v'] * KPH, tq=float(sc['tq'][k]), wheel=float(sc['wheel'][k]), cmd=float(sc['cmd'][k]),
                  lat_active=bool(sc['lat'][k]), cruise_enabled=True, lane_prob_min=1.0, wiper=bool(sc['wiper'][k]))
      mb = b.step(v=sc['v'] * KPH, tq=float(sc['tq'][k]), wheel=float(sc['wheel'][k]), cmd=float(sc['cmd'][k]),
                  lat_active=bool(sc['lat'][k]), cruise_enabled=True, lane_prob_min=1.0, wiper=bool(sc['wiper'][k]))
      assert repr(ma) == repr(mb)
    assert a.cc._p145_same(b.cc)


def test_sync_list_covers_update_and_mixins():
  """what CarController.update() and the sunnypilot mixins assign is taken from the controller every frame"""
  names = set()
  for rel in ("opendbc_repo/opendbc/sunnypilot/car/hyundai/longitudinal/controller.py",
              "opendbc_repo/opendbc/sunnypilot/car/hyundai/lead_data_ext.py",
              "opendbc_repo/opendbc/sunnypilot/car/hyundai/mads.py", "opendbc_repo/opendbc/sunnypilot/car/hyundai/escc.py",
              "opendbc_repo/opendbc/sunnypilot/car/hyundai/icbm.py"):
    names |= set(re.findall(r"self\.([A-Za-z_]\w*)\s*[-+]?=[^=]", src(rel)))
  cc = src("opendbc_repo/opendbc/car/hyundai/carcontroller.py")
  upd = cc[cc.index("  def update(self, CC, CC_SP, CS, now_nanos):"):cc.index("  def create_can_msgs(")]
  names |= set(re.findall(r"self\.([A-Za-z_]\w*)\s*[-+]?=[^=]", upd))
  names -= {"CP", "CP_SP"}                  # constants (shared by the clone)
  assert names <= ccmod._P138_SYNC, names - ccmod._P138_SYNC


def _counter_run(sc, own_packer=True):
  """the real CAN packer; per frame the (address, bus, COUNTER) of every sent message with a COUNTER, the packer's
  counter dict, and whether each clone ran"""
  from opendbc.can.packer import CANPacker
  from opendbc.can.parser import get_raw_value
  s = Sim()
  s.cc.packer = CANPacker('hyundai_canfd_generated')
  if not own_packer:
    s.cc._p145_own_packer = lambda sh: None          # the t198 round-1 defect: the clone packs with the same packer
  msgs = s.cc.packer.dbc.addr_to_msg
  seq, cnt, clones = [], [], []
  for k in range(len(sc['lat'])):
    out = s.step(v=sc['v'] * KPH, tq=float(sc['tq'][k]), wheel=float(sc['wheel'][k]), cmd=float(sc['cmd'][k]),
                 lat_active=bool(sc['lat'][k]), cruise_enabled=True, lane_prob_min=1.0, wiper=bool(sc['wiper'][k]))
    row = []
    for addr, dat, bus in out:
      m = msgs.get(addr)
      sig = next((x for x in m.sigs.values() if x.name == "COUNTER"), None) if m is not None else None
      if sig is not None:
        row.append((addr, bus, get_raw_value(dat, sig)))
    seq.append(row)
    cnt.append(dict(s.cc.packer.counters))
    clones.append((s.cc.p138_shadow is not None, s.cc.dry_shadow is not None))
  return seq, cnt, np.array(clones, dtype=bool)


def _counter_scenario():
  n = 8000
  rain = np.zeros(n, bool)
  rain[1000:5000] = True
  return dict(incident(n=n, lat_on=6000), wiper=rain)


def test_clones_do_not_touch_the_controllers_counters(monkeypatch):
  monkeypatch.setattr(P, "RAIN_POSTFILTER", False)   # Phase 151 (later): the dry clone exists only with the kill
  """both clones (rain and the pre-138 re-engage, at times together): every COUNTER the controller sends, and the
  packer's counter dict, frame for frame as with the kill switches (HEAD); each packer-countered address +1 per send"""
  sc = _counter_scenario()
  seq, cnt, clones = _counter_run(sc)
  assert clones[:, 0].any() and clones[:, 1].any() and (clones[:, 0] & clones[:, 1]).any()
  with cfg(**KILL):
    seq_k, cnt_k, clones_k = _counter_run(sc)
  assert not clones_k.any()
  assert seq == seq_k and cnt == cnt_k
  steps = 0
  # +1 per send for the addresses the packer numbers (no COUNTER value given by the caller)
  from opendbc.can.packer import CANPacker
  dbc = CANPacker('hyundai_canfd_generated').dbc
  for key in {(a, b) for row in seq for a, b, _ in row}:
    cs = [c for row in seq for a, b, c in row if (a, b) == key]
    size = 1 << next(x.size for x in dbc.addr_to_msg[key[0]].sigs.values() if x.name == "COUNTER")
    if all((y - x) % size == 1 for x, y in zip(cs, cs[1:], strict=False)):
      steps += 1
  assert steps > 0
  # a clone does not pack LKAS_ALT (its messages are discarded): even with the packer shared the sent counters do not skip
  seq_bad, _, _ = _counter_run(sc, own_packer=False)
  assert seq_bad == seq_k


def test_clone_shares_only_listed_objects():
  """a clone shares no object with the controller other than _P145_SHARED (constants / inputs); its packer and the
  packer's counter dict are its own"""
  sc = _counter_scenario()
  s = Sim()
  for k in range(6001):
    s.step(v=sc['v'] * KPH, tq=float(sc['tq'][k]), cmd=float(sc['cmd'][k]), lat_active=bool(sc['lat'][k]),
           cruise_enabled=True, lane_prob_min=1.0, wiper=bool(sc['wiper'][k]))
  for sh in (s.cc._p145_clone('p138'), s.cc._p145_clone('dry')):
    shared = set()
    for k, v in vars(s.cc).items():
      if v is None or isinstance(v, (bool, int, float, str, bytes, tuple, np.floating, np.integer)):
        continue
      if getattr(sh, k, None) is v:
        shared.add(k)
    assert shared == set(ccmod._P145_SHARED) & set(vars(s.cc)), shared ^ set(ccmod._P145_SHARED)
    assert sh.packer is not s.cc.packer
  # the shared objects are only read inside create_canfd_msgs (no attribute assignment on them)
  body = src("opendbc_repo/opendbc/car/hyundai/carcontroller.py")
  body = body[body.index("  def create_canfd_msgs("):]
  for k in ccmod._P145_SHARED:
    assert not re.search(rf"self\.{re.escape(k)}\.\w+\s*[-+*/]?=[^=]", body), k


def test_clone_failure_drops_the_clone():
  sc = incident()
  s = Sim()
  for k in range(1001):
    s.step(v=27 * KPH, tq=float(sc['tq'][k]), cmd=float(sc['cmd'][k]), lat_active=bool(sc['lat'][k]), cruise_enabled=True)
  assert s.cc.p138_shadow is not None

  def boom(*a, **k):
    raise RuntimeError("x")
  s.cc.p138_shadow.create_canfd_msgs = boom
  s.step(v=27 * KPH, tq=140.0, cmd=8.0, cruise_enabled=True)
  assert s.cc.p138_shadow is None and s.effective_lat_active()


def test_p138_clone_drops_after_converging():
  """50 km/h, the pre-138 lead runs after the engage and finishes: the clone's state comes back to the controller's and
  it is dropped"""
  r = run(incident(v_kph=50.0, blip_at=1300, n=3000))
  on = np.flatnonzero(r[:, 3])
  assert on[0] == 1000 and on[-1] < 2999


def test_p138_clone_time_cap():
  with cfg(P138_SHADOW_MAX_FRAMES=50):
    r = run(incident(blip_at=1300))
  on = np.flatnonzero(r[:, 3])
  assert len(on) and on[-1] - on[0] <= 51


# ====================================================================== rain: the dry clone
def test_rain_dry_clone_lifetime(monkeypatch):
  monkeypatch.setattr(P, "RAIN_POSTFILTER", False)   # Phase 151 (later): the dry clone exists only with the kill
  n = 21000
  w = np.zeros(n, bool)
  w[1000:5000] = True
  sc = dict(fuzz(3, n=n), wiper=w)
  r = run(sc)
  dry = r[:, 4].astype(bool)
  assert not dry[:1000 + P.RAIN_WIPER_ON_FRAMES - 2].any() and dry[1000 + P.RAIN_WIPER_ON_FRAMES:5000 + P.RAIN_WIPER_OFF_FRAMES].all()
  assert not dry[-1]                          # dropped once the weight is below RAIN_CLIMB_MIN_W and the state matches
  # no rain input: never a clone
  assert not run(fuzz(3, n=3000))[:, 4].any()


@pytest.mark.parametrize("seed", [21, 23, 25])
def test_rain_never_above_dry_in_hand_frames(seed):
  sc = fuzz(seed, n=5000, rain=True)
  sc['wiper'][:] = True
  new, dry = run(sc), run(sc, wiper=False)
  _check_not_above(new, [dry], _hand(sc))


# ====================================================================== round-2 review
def test_dry_clone_made_once_per_rain_period(monkeypatch):
  monkeypatch.setattr(P, "RAIN_POSTFILTER", False)   # Phase 151 (later): the dry clone exists only with the kill
  """the weight decays toward 0 but never reaches it: after the clone is dropped no new one is made (no clone made and
  dropped every frame for the rest of the drive); the clone runs from the frame the 5 s on-debounce completes"""
  made = []
  orig = CarController._p145_clone

  def wrap(self, kind):
    made.append((self.frame, kind))
    return orig(self, kind)
  CarController._p145_clone = wrap
  try:
    s = Sim()
    first = None
    for k in range(22000):
      s.step(v=50 * KPH, tq=0.0, cmd=2.0, lat_active=True, cruise_enabled=True, lane_prob_min=1.0, wiper=1000 <= k < 5000)
      if first is None and s.cc.rain_active:
        first = (k, s.cc.dry_stepped)
  finally:
    CarController._p145_clone = orig
  assert first == (1000 + P.RAIN_WIPER_ON_FRAMES - 1, True)
  assert len(made) == 1 and made[0][1] == 'dry'
  assert s.cc.dry_shadow is None and 0.0 < s.cc.rain_w < P.RAIN_CLIMB_MIN_W


def _p138_cap_lat_off(release=None):
  """15 km/h: re-engage (the pre-138 clone starts), lateral off after 0.6 s with a press at once (arms the clone's
  pre-138 state), the time cap while lateral is still off, re-engage 2.5 s later"""
  n = 1000 + 60 + 300
  lat = np.zeros(n, bool)
  lat[1000:1060] = True
  lat[1310:] = True
  tq = np.zeros(n)
  tq[500:600] = 500.0
  tq[1060:1075] = 500.0
  orig = CarController._p138_release
  if release is not None:
    CarController._p138_release = release
  try:
    with cfg(P138_SHADOW_MAX_FRAMES=85):
      s = Sim()
      for k in range(1311):
        s.step(v=15 * KPH, tq=float(tq[k]), cmd=8.0 if lat[k] else 0.0, lat_active=bool(lat[k]), cruise_enabled=True,
               lane_prob_min=1.0)
        if k == 1085:
          at_cap = (s.cc.p138_shadow is None, s.cc.p138_diff)
  finally:
    CarController._p138_release = orig
  return at_cap, s.cc.p138_shadow is not None


def test_p138_cap_on_lateral_off_carries_the_pre138_state():
  at_cap, clone = _p138_cap_lat_off()
  assert at_cap == (True, True) and clone                 # the next re-engage still gets the pre-138 clone

  def plain(self, sh, lat_on):
    self.p138_shadow = None
  at_cap, clone = _p138_cap_lat_off(plain)
  assert not clone                                        # (before round 2: lost, no cap at that re-engage)


def test_p138_failed_run_on_lateral_off_carries_the_pre138_state():
  s = Sim()
  for k in range(1001):
    s.step(v=27 * KPH, tq=500.0 if 500 <= k < 600 else 0.0, cmd=8.0 if k >= 1000 else 0.0, lat_active=k >= 1000,
           cruise_enabled=True)
  sh = s.cc.p138_shadow
  assert sh is not None
  sh.fr_episode, sh.mh_armed, sh.fr_restarts = True, True, 1

  def boom(*a, **k):
    sh.fr_episode, sh.fr_restarts = False, 0                # a partial run, then the failure
    raise RuntimeError("x")
  sh.create_canfd_msgs = boom
  s.step(v=27 * KPH, tq=0.0, cmd=0.0, lat_active=False, cruise_enabled=True)
  assert s.cc.p138_shadow is None and s.cc.p145_failures == 1 and s.cc.guard_flags & ccmod.GF_FAILED
  assert s.cc.p138_v == (True, True, 1) and s.cc.p138_diff   # as the clone held them before the failed run
  s.step(v=27 * KPH, tq=0.0, cmd=0.0, lat_active=False, cruise_enabled=True)
  assert not s.cc.guard_flags & ccmod.GF_FAILED and s.cc.p138_v == (True, True, 1)


def test_clone_gets_its_own_cs_dicts():
  """a clone that edits CS's dicts in place (hyundaicanfd.create_ccnc: msg_161 / msg_162) leaves the controller's CS
  as it was"""
  sc = incident()
  s = Sim()
  for k in range(1001):
    s.step(v=27 * KPH, tq=float(sc['tq'][k]), cmd=float(sc['cmd'][k]), lat_active=bool(sc['lat'][k]), cruise_enabled=True)
  sh = s.cc.p138_shadow
  assert sh is not None
  seen = []
  orig = sh.create_canfd_msgs

  def edit(*a):
    cs = a[6]
    seen.append(cs)
    for k, v in vars(cs).items():
      if isinstance(v, dict):
        v['p145_probe'] = 1
    return orig(*a)
  sh.create_canfd_msgs = edit
  given = []
  run0 = CarController.__dict__['_p145_run']

  def run_spy(c, args):
    given.append(args[6])
    return run0.__func__(c, args)
  CarController._p145_run = staticmethod(run_spy)
  try:
    s.step(v=27 * KPH, tq=0.0, cmd=8.0, cruise_enabled=True)
  finally:
    CarController._p145_run = run0
  assert seen and given and seen[0] is not given[0]
  assert any(isinstance(v, dict) for v in vars(seen[0]).values())
  for k, v in vars(given[0]).items():
    if isinstance(v, dict):
      assert 'p145_probe' not in v, k


def test_guard_flags_and_card():
  r = []
  sc = incident()
  s = Sim()
  for k in range(1100):
    s.step(v=27 * KPH, tq=float(sc['tq'][k]), cmd=float(sc['cmd'][k]), lat_active=bool(sc['lat'][k]), cruise_enabled=True,
           lane_prob_min=1.0)
    r.append(s.cc.guard_flags)
  r = np.array(r)
  assert not r[:1000].any() and (r[1000:] & ccmod.GF_P138).all() and (r[1050:1100] & ccmod.GF_BOUND).any()
  c = src("openpilot/selfdrive/car/card.py")
  assert "CS_SP.steerGuardFlags = int(getattr(self.CI.CC, 'guard_flags', 0)) & 0xFF" in c
  assert "steerGuardFlags @17 :UInt8;" in src("openpilot/cereal/custom.capnp")
  from openpilot.cereal import custom
  m = custom.CarStateSP.new_message()
  assert m.steerGuardFlags == 0
  m.steerGuardFlags = ccmod.GF_BOUND | ccmod.GF_DRY
  with custom.CarStateSP.from_bytes(m.to_bytes()) as rd:
    assert rd.steerGuardFlags == 5


def test_tx_governor_kill_keeps_the_gain_caps():
  """the guard is not gated on TX_GOVERNOR: with that kill the gain and gain x |wire - wheel| caps still apply (the wire
  bound needs the governor's window)"""
  sc = incident()
  with cfg(TX_GOVERNOR=False):
    new = run(sc)
    with cfg(P138_SHADOW=False):
      head = run(sc)
    with cfg(FAST_RETURN_ARM_LAT_ONLY=False):
      pre = run(sc)
  hand = _hand(sc)
  assert (hand & (head[:, 0] > pre[:, 0] + 0.005)).any()
  assert not (hand & (new[:, 0] > np.minimum(head[:, 0], pre[:, 0]) + 1e-9)).any()
  f = lambda x: x[:, 0] * x[:, 1]
  assert not (hand & (f(new) > np.minimum(f(head), f(pre)) + 1e-6)).any()


# ====================================================================== docs
def test_docs():
  v = src("opendbc_repo/opendbc/car/hyundai/values.py")
  assert "Kill: P138_SHADOW = False" in v and "Kill: RAIN_DRY_SHADOW = False" in v and "switch POSITION AUTO" in v
  c = src("CHANGELOG.md")
  assert c.index("* Phase 145 (12-12, t198, 보고서 §174)") < c.index("* Phase 144 (")
  rules = src("tools/i6nv3_bench/STEERING_RULES.md")
  assert "P138_SHADOW" in rules and "RAIN_DRY_SHADOW" in rules and "AUTO" in rules
  entry = c[c.index("* Phase 145 ("):c.index("* Phase 144 (")]
  for doc in (entry, rules):
    assert "LLM" not in doc and " AI " not in doc
