"""Phase 142: owner decisions on the non-driving audit proposals (nondriving_proposals_141.md).
  settings-3  joystick debug mode cannot be enabled (process_config ignores the param, manager drops it, toggles hidden)
  log-8       GNSS assist: last fix saved (DONT_LOG), sent as UBX-MGA-INI-TIME_UTC + POS_LLH on a boot with an invalid clock
  dm-6        HOD touch counts as a driver response under the wheeltouch policy only
  log-7       Sentry crash reporting off, no switch
  ui-6        rain-mode droplet next to the mici steering icon (carStateSP.rainWeight)
Each has a kill switch restoring HEAD; tests run both ways where it matters."""
import json
import math
import os
import re
import struct
import types
from datetime import datetime, timedelta, UTC
from unittest.mock import MagicMock

import pytest

import phase_tests.harness_noncontrol  # noqa: F401  (paths + msgq / params stubs)
from phase_tests.test_phase141 import _import_stubbed, _cleanup, _Params, DEV, DEV_STUBS, _dev_prep

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def src(rel):
  with open(os.path.join(ROOT, rel), encoding="utf-8") as f:
    return f.read()


# ====================================================================== settings-3: joystick debug mode
@pytest.fixture
def pc():
  import openpilot.system.manager.process_config as pc
  return pc


class _P:
  def __init__(self, d): self.d = d
  def get_bool(self, k, block=False): return bool(self.d.get(k, False))
  def get(self, k, block=False): return self.d.get(k)
  def put_bool(self, k, v, block=False): self.d[k] = bool(v)


CAR = types.SimpleNamespace(notCar=False)
BODY = types.SimpleNamespace(notCar=True)


def _runs(pc, params, CP, started=True):
  return {n: pc.managed_processes[n].should_run(started, params, CP) for n in ("controlsd", "joystickd", "joystick")}


def test_settings_3_param_ignored(pc):
  assert pc.JOYSTICK_DEBUG_DISABLED is True
  p = _P({"JoystickDebugMode": True})
  assert _runs(pc, p, CAR) == {"controlsd": True, "joystickd": False, "joystick": False}
  assert _runs(pc, _P({}), CAR) == {"controlsd": True, "joystickd": False, "joystick": False}
  assert _runs(pc, p, CAR, started=False) == {"controlsd": False, "joystickd": False, "joystick": False}
  # the comma body (notCar) keeps its joystickd, as upstream
  assert _runs(pc, p, BODY)["joystickd"] is True and _runs(pc, p, BODY)["controlsd"] is False


def test_settings_3_kill_switch_restores_upstream(pc, monkeypatch):
  monkeypatch.setattr(pc, "JOYSTICK_DEBUG_DISABLED", False)
  assert _runs(pc, _P({"JoystickDebugMode": True}), CAR) == {"controlsd": False, "joystickd": True, "joystick": True}
  assert _runs(pc, _P({}), CAR) == {"controlsd": True, "joystickd": False, "joystick": False}


def test_settings_3_manager_removes_param():
  s = src("openpilot/system/manager/manager.py")
  body = s[s.index("def manager_init"):s.index("def ", s.index("def manager_init") + 10)]
  assert re.search(r'if JOYSTICK_DEBUG_DISABLED:\s*\n\s*params\.remove\("JoystickDebugMode"\)', body)
  assert "JOYSTICK_DEBUG_DISABLED" in s.split("def manager_init")[0]   # imported from process_config
  keys = src("openpilot/common/params_keys.h")
  assert re.search(r'"JoystickDebugMode", \{CLEAR_ON_MANAGER_START', keys)   # and still cleared upstream's way


def test_settings_3_no_other_writer_of_joystick_param():
  """only the (hidden) developer toggles ever write JoystickDebugMode (process_replay sets it for its own replay)"""
  hits = []
  for base in ("openpilot/selfdrive", "openpilot/sunnypilot", "openpilot/system", "openpilot/common"):
    for dp, _, fs in os.walk(os.path.join(ROOT, base)):
      for f in fs:
        if f.endswith(".py") and "/tests" not in dp and "process_replay" not in dp:
          t = open(os.path.join(dp, f), encoding="utf-8", errors="replace").read()
          if re.search(r'put(_bool)?\("JoystickDebugMode"', t):
            hits.append(os.path.relpath(os.path.join(dp, f), ROOT))
  assert sorted(hits) == ["openpilot/selfdrive/ui/layouts/settings/developer.py",
                          "openpilot/selfdrive/ui/mici/layouts/settings/developer.py"], hits
  assert "JoystickDebugMode" not in src("openpilot/sunnypilot/sunnylink/settings_ui_src/pages/developer.yaml")


@pytest.fixture
def dev(monkeypatch):
  mod = _import_stubbed(monkeypatch, DEV, DEV_STUBS, _dev_prep)
  yield mod
  _cleanup(monkeypatch, DEV, DEV_STUBS)


def _mici(dev, d):
  dev.BigToggle = lambda *a, **k: MagicMock()
  dev.ui_state.params = _Params(d)
  dev.ui_state.is_release = False
  return dev.DeveloperLayoutMici()


def test_settings_3_mici_toggles_hidden_and_inert(dev):
  me = _mici(dev, {"JoystickDebugMode": True, "LongitudinalManeuverMode": True})
  me._joystick_toggle.set_visible.assert_called_with(False)
  me._long_maneuver_toggle.set_visible.assert_called_with(False)
  assert {"JoystickDebugMode", "LongitudinalManeuverMode"} <= set(dev.ui_state.params.removed)
  me._on_joystick_debug_mode(True)                              # a stray callback cannot switch it on
  assert dev.ui_state.params.d["JoystickDebugMode"] is False
  me._on_long_maneuver_mode(True)
  assert dev.ui_state.params.d["LongitudinalManeuverMode"] is False


def test_settings_3_mici_kill_switch(dev, monkeypatch):
  monkeypatch.setattr(dev, "JOYSTICK_TOGGLE_HIDDEN", False)
  monkeypatch.setattr(dev, "LONG_MANEUVER_TOGGLE_HIDDEN", False)
  me = _mici(dev, {})
  me._joystick_toggle.set_visible.assert_called_with(True)
  assert "JoystickDebugMode" not in dev.ui_state.params.removed
  me._on_joystick_debug_mode(True)
  assert dev.ui_state.params.d["JoystickDebugMode"] is True


BIG = "openpilot.selfdrive.ui.layouts.settings.developer"
BIG_STUBS = ("pyray", "openpilot.system.ui", "openpilot.selfdrive.ui.widgets", "openpilot.selfdrive.ui.ui_state")


def _big_prep():
  import openpilot.system.ui.widgets as w
  w.Widget = type("Widget", (), {"__init__": lambda self: None, "show_event": lambda self: None})


@pytest.fixture
def big(monkeypatch):
  mod = _import_stubbed(monkeypatch, BIG, BIG_STUBS, _big_prep)
  yield mod
  _cleanup(monkeypatch, BIG, BIG_STUBS)


def _big(big, d):
  p = _Params(d)
  big.Params = lambda: p
  big.toggle_item = lambda *a, **k: MagicMock()
  me = big.DeveloperLayout()
  me._update_toggles()
  return me, p


def test_settings_3_big_panel_hidden(big):
  me, p = _big(big, {"JoystickDebugMode": True, "LongitudinalManeuverMode": True})
  me._joystick_toggle.set_visible.assert_called_with(False)
  me._long_maneuver_toggle.set_visible.assert_called_with(False)
  assert {"JoystickDebugMode", "LongitudinalManeuverMode"} <= set(p.removed)
  me._on_joystick_debug_mode(True)
  assert p.d["JoystickDebugMode"] is False


def test_settings_3_big_panel_kill_switch(big, monkeypatch):
  monkeypatch.setattr(big, "JOYSTICK_TOGGLE_HIDDEN", False)
  me, p = _big(big, {})
  me._joystick_toggle.set_visible.assert_called_with(True)
  assert "JoystickDebugMode" not in p.removed


def test_settings_3_sp_panel_inherits_big():
  s = src("openpilot/selfdrive/ui/sunnypilot/layouts/settings/developer.py")
  assert "class DeveloperLayoutSP(DeveloperLayout)" in s and "_update_toggles" not in s


def _plan_runs(pc, params, CP, started=True):
  return {n: pc.managed_processes[n].should_run(started, params, CP) for n in ("plannerd", "maneuversd")}


def test_settings_3_long_maneuver_process_needs_op_long(pc):
  """review r1: process_config used to obey LongitudinalManeuverMode alone; now it needs openpilot longitudinal too,
  so a param set over ssh / sunnylink never stops plannerd on this car (stock SCC)"""
  p = _P({"LongitudinalManeuverMode": True})
  stock = types.SimpleNamespace(notCar=False, openpilotLongitudinalControl=False)
  oplong = types.SimpleNamespace(notCar=False, openpilotLongitudinalControl=True)
  assert _plan_runs(pc, p, stock) == {"plannerd": True, "maneuversd": False}
  assert _plan_runs(pc, _P({}), stock) == {"plannerd": True, "maneuversd": False}
  assert _plan_runs(pc, _P({}), oplong) == {"plannerd": True, "maneuversd": False}
  assert _plan_runs(pc, p, oplong) == {"plannerd": False, "maneuversd": True}         # upstream with op long
  assert _plan_runs(pc, p, stock, started=False) == {"plannerd": False, "maneuversd": False}


def test_settings_3_manager_removes_long_maneuver_param():
  s = src("openpilot/system/manager/manager.py")
  body = s[s.index("def manager_init"):s.index("def ", s.index("def manager_init") + 10)]
  assert 'params.remove("LongitudinalManeuverMode")' in body


def test_settings_3_long_maneuver_needs_op_long():
  """the long maneuver toggle: both panels enable it only with openpilot longitudinal, and sunnylink's remote toggle
  has the same 'longitudinal' enablement (process selection: test above)"""
  for rel in ("openpilot/selfdrive/ui/layouts/settings/developer.py", "openpilot/selfdrive/ui/mici/layouts/settings/developer.py"):
    assert "long_man_enabled = ui_state.has_longitudinal_control and ui_state.is_offroad()" in src(rel)
  y = src("openpilot/sunnypilot/sunnylink/settings_ui_src/pages/developer.yaml")
  blk = y[y.index("key: LongitudinalManeuverMode"):][:400]
  assert "#/macros/longitudinal" in blk


# ====================================================================== log-8: GNSS assist
import openpilot.system.ubloxd.pigeond as pg

T_MS = int(datetime(2026, 12, 8, 21, 30, 15, tzinfo=UTC).timestamp() * 1000)
FIX = {"t_ms": T_MS, "lat": 37.5665123, "lon": 126.9780456, "alt": 52.3}


def _ubx_ok(msg):
  assert msg[:2] == b"\xb5\x62"
  n = msg[4] | (msg[5] << 8)
  assert len(msg) == 6 + n + 2
  assert pg.add_ubx_checksum(msg[:-2]) == msg
  return msg[2], msg[3], msg[6:-2]


def test_log_8_time_utc_layout():
  t = datetime(2026, 12, 9, 15, 42, 7)
  cls, mid, p = _ubx_ok(pg.mga_ini_time_utc(t, 65535))
  assert (cls, mid, len(p)) == (0x13, 0x40, 24)
  typ, ver, ref, leap, year, mon, day, hh, mm, ss, _r1, ns, tacc_s, _r2a, _r2b, tacc_ns = struct.unpack("<BBBbHBBBBBBIHBBI", p)
  assert (typ, ver, ref, leap) == (0x10, 0, 0, -128)
  assert (year, mon, day, hh, mm, ss, ns) == (2026, 12, 9, 15, 42, 7, 0)
  assert (tacc_s, tacc_ns) == (65535, 0)
  assert pg.mga_ini_time_utc(t, 10**9)[6 + 16:6 + 18] == b"\xff\xff"   # clamped to U2


def test_log_8_time_utc_same_layout_as_upstream_system_time_message():
  """the existing system-time UBX-MGA-INI-TIME_UTC in init_pigeon packs the same fields (tAccS 30 there)"""
  t = datetime(2026, 1, 2, 3, 4, 5)
  up = pg.add_ubx_checksum(b"\xB5\x62\x13\x40\x18\x00" + struct.pack("<BBBBHBBBBBxIHxxI", 0x10, 0x00, 0x00, 0x80,
                                                                       t.year, t.month, t.day, t.hour, t.minute, t.second, 0, 30, 0))
  assert pg.mga_ini_time_utc(t, 30) == up


def test_log_8_pos_llh_layout():
  cls, mid, p = _ubx_ok(pg.mga_ini_pos_llh(-33.8688197, 151.2092955, -12.34, 100e3))
  assert (cls, mid, len(p)) == (0x13, 0x40, 20)
  typ, ver, r0, r1, lat, lon, alt, acc = struct.unpack("<BBBBiiiI", p)
  assert (typ, ver, r0, r1) == (0x01, 0, 0, 0)
  assert (lat, lon, alt, acc) == (-338688197, 1512092955, -1234, 10_000_000)   # 1e-7 deg, 1e-7 deg, cm, cm


def test_log_8_assist_messages_centre_the_window():
  tmsg, pmsg = pg.gnss_assist_messages(FIX)
  p = _ubx_ok(tmsg)[2]
  year, mon, day, hh, mm, ss = struct.unpack("<HBBBBB", p[4:11])
  sent = datetime(year, mon, day, hh, mm, ss)
  saved = datetime.fromtimestamp(T_MS / 1e3, UTC).replace(tzinfo=None)
  acc = struct.unpack("<H", p[16:18])[0]
  assert acc == pg.GNSS_ASSIST_TIME_ACC_S == 65535
  assert sent - saved == timedelta(seconds=acc)                 # window [saved, saved + 2 acc]: the saved time is a lower bound
  lat, lon, alt, pacc = struct.unpack("<iiiI", _ubx_ok(pmsg)[2][4:])
  assert (lat, lon, alt, pacc) == (375665123, 1269780456, 5230, int(pg.GNSS_ASSIST_POS_ACC_M * 100))


def _gps(**kw):
  d = {"hasFix": True, "horizontalAccuracy": 4.0, "unixTimestampMillis": T_MS, "latitude": 37.5, "longitude": 127.0, "altitude": 40.0}
  d.update(kw)
  return types.SimpleNamespace(**d)


def test_log_8_saver_first_fix_then_rate_limited():
  s = pg.GnssFixSaver()
  saved = [t for t in [x * 0.25 for x in range(4 * 200)] if s.update(t, _gps(unixTimestampMillis=T_MS + int(t * 1000)))]
  assert saved[0] == 0.0 and all(b - a >= pg.GNSS_ASSIST_SAVE_PERIOD_S for a, b in zip(saved, saved[1:], strict=False))
  assert len(saved) == 4                                         # 0, 60, 120, 180 s of 200 s: never per frame
  fix = pg.GnssFixSaver().update(0.0, _gps())
  assert set(fix) == {"t_ms", "lat", "lon", "alt", "hacc"} and json.loads(json.dumps(fix)) == fix


@pytest.mark.parametrize("bad", [{"hasFix": False}, {"horizontalAccuracy": 120.0}, {"horizontalAccuracy": float("nan")},
                                 {"horizontalAccuracy": 0.0}, {"latitude": float("nan")}, {"latitude": 0.0, "longitude": 0.0},
                                 {"latitude": 95.0}, {"altitude": 1e6}, {"unixTimestampMillis": 0},
                                 {"unixTimestampMillis": 4102444800000}, {"latitude": None}])
def test_log_8_saver_ignores_bad_fixes(bad):
  s = pg.GnssFixSaver()
  assert s.update(0.0, _gps(**bad)) is None
  assert s.update(1.0, _gps()) is not None                       # a bad fix does not use up the save slot


def test_log_8_saver_missing_fields():
  assert pg.GnssFixSaver().update(0.0, types.SimpleNamespace(hasFix=True)) is None


@pytest.mark.parametrize("stored, ok", [(None, False), ("not json", False), (b"{bad", False), ([1, 2], False),
                                        ({"lat": 1.0}, False), ({**FIX, "lat": "x"}, False), ({**FIX, "t_ms": 0}, False),
                                        ({**FIX, "lon": float("inf")}, False), (FIX, True), (json.dumps(FIX), True),
                                        (json.dumps(FIX).encode(), True)])
def test_log_8_load_never_raises(stored, ok):
  p = _P({pg.GNSS_ASSIST_PARAM: stored})
  got = pg.load_last_fix(p)
  assert (got is not None) == ok
  if ok:
    assert got["t_ms"] == T_MS


def test_log_8_load_param_raising():
  class Boom:
    def get(self, k, block=False): raise RuntimeError("unknown key")
  assert pg.load_last_fix(Boom()) is None


class FakePigeon:
  def __init__(self, ack_timeout_on=None):
    self.sent = []
    self.ack_timeout_on = ack_timeout_on   # bytes prefix whose ack times out

  def send(self, dat): self.sent.append(bytes(dat))
  def receive(self): return b""

  def send_with_ack(self, dat, ack=pg.UBLOX_ACK, nack=pg.UBLOX_NACK):
    self.send(dat)
    if self.ack_timeout_on is not None and dat.startswith(self.ack_timeout_on):
      raise TimeoutError("No response from ublox")

  def wait_for_backup_restore_status(self, timeout=1.):
    return 2


def test_log_8_send_assist():
  pig = FakePigeon()
  assert pg.send_gnss_assist(pig, _P({pg.GNSS_ASSIST_PARAM: FIX})) is True
  assert pig.sent == pg.gnss_assist_messages(FIX)
  pig = FakePigeon()
  assert pg.send_gnss_assist(pig, _P({})) is False and pig.sent == []


def test_log_8_send_assist_timeout_is_swallowed():
  pig = FakePigeon(ack_timeout_on=b"\xb5\x62\x13\x40")
  assert pg.send_gnss_assist(pig, _P({pg.GNSS_ASSIST_PARAM: FIX})) is False   # no raise
  assert pig.sent == pg.gnss_assist_messages(FIX)                              # both were still tried


def test_log_8_time_timeout_still_sends_position():
  """review r1: each message on its own; a missing ACK for the time hint does not drop the position hint"""
  t_msg, p_msg = pg.gnss_assist_messages(FIX)
  pig = FakePigeon(ack_timeout_on=t_msg[:6])
  assert pg.send_gnss_assist(pig, _P({pg.GNSS_ASSIST_PARAM: FIX})) is True
  assert pig.sent == [t_msg, p_msg]
  pig = FakePigeon(ack_timeout_on=p_msg[:6])
  assert pg.send_gnss_assist(pig, _P({pg.GNSS_ASSIST_PARAM: FIX})) is True
  assert pig.sent == [t_msg, p_msg]


def test_log_8_kill_switch(monkeypatch):
  monkeypatch.setattr(pg, "GNSS_ASSIST_SAVED", False)
  pig = FakePigeon()
  assert pg.send_gnss_assist(pig, _P({pg.GNSS_ASSIST_PARAM: FIX})) is False and pig.sent == []


RESTORE = b"\xB5\x62\x09\x14\x00\x00\x1D\x60"


def _init(monkeypatch, time_valid, pig, stored=FIX):
  monkeypatch.setattr(pg, "system_time_valid", lambda: time_valid)
  monkeypatch.setattr(pg, "Params", lambda: _P({pg.GNSS_ASSIST_PARAM: stored}))
  assert pg.init_pigeon(pig) is True
  return pig.sent


def test_log_8_init_invalid_clock_sends_assist_after_almanac_restore(monkeypatch):
  sent = _init(monkeypatch, False, FakePigeon())
  i = sent.index(RESTORE)
  assert sent[i + 1:] == pg.gnss_assist_messages(FIX)
  assert sent.count(RESTORE) == 1


def test_log_8_init_valid_clock_unchanged(monkeypatch):
  sent = _init(monkeypatch, True, FakePigeon())
  tail = sent[sent.index(RESTORE) + 1:]
  assert len(tail) == 1 and tail[0][:6] == b"\xB5\x62\x13\x40\x18\x00"      # the system-time message only
  assert struct.unpack("<H", tail[0][6 + 16:6 + 18])[0] == 30
  assert not any(m[:7] == b"\xB5\x62\x13\x40\x14\x00\x01" for m in sent)


def test_log_8_init_assist_timeout_does_not_rerun_init(monkeypatch):
  sent = _init(monkeypatch, False, FakePigeon(ack_timeout_on=b"\xb5\x62\x13\x40"))
  assert sent.count(RESTORE) == 1                                # the init ran once; boot goes on


def test_log_8_init_corrupt_param(monkeypatch):
  sent = _init(monkeypatch, False, FakePigeon(), stored="{garbage")
  assert sent[-1] == RESTORE                                     # nothing after the restore


def test_log_8_param_is_private():
  keys = src("openpilot/common/params_keys.h")
  m = re.search(r'\{"GnssLastFix", \{([^}]*)\}', keys)
  assert m and "DONT_LOG" in m.group(1) and "PERSISTENT" in m.group(1) and "BACKUP" not in m.group(1), m
  # loggerd writes every param into initData except DONT_LOG ones
  assert "!(params.getKeyFlag(key) & DONT_LOG)" in src("openpilot/system/loggerd/logger.cc")


def test_log_8_sunnylink_never_returns_or_accepts_the_fix():
  """review r1 (privacy): sunnylinkd getParams / getParamsAllKeys never return GnssLastFix, saveParams refuses it"""
  import ast
  s = src("openpilot/sunnypilot/sunnylink/athena/sunnylinkd.py")
  sets = {}
  for node in ast.parse(s).body:
    if isinstance(node, ast.Assign) and isinstance(node.targets[0], ast.Name) and isinstance(node.value, ast.Set):
      sets[node.targets[0].id] = {e.value for e in node.value.elts}
  assert "GnssLastFix" in sets["READ_BLOCKED_PARAMS"] and "GnssLastFix" in sets["BLOCKED_PARAMS"]
  all_keys = s[s.index("def getParamsAllKeys"):s.index("@dispatcher", s.index("def getParamsAllKeys"))]
  assert "not in READ_BLOCKED_PARAMS" in all_keys
  get = s[s.index("def getParams("):s.index("@dispatcher", s.index("def getParams("))]
  assert "key in available_keys and key not in READ_BLOCKED_PARAMS" in get
  save = s[s.index("def saveParams("):]
  assert "if key in BLOCKED_PARAMS:" in save[:400]


def test_log_8_loop_saves_on_gps_update_and_never_raises():
  s = src("openpilot/system/ubloxd/pigeond.py")
  loop = s[s.index("def run_receiving"):]
  assert "fix_saver.update(now, sm['gpsLocationExternal'])" in loop
  i = loop.index("params.put(GNSS_ASSIST_PARAM, fix)")
  assert "try:" in loop[i - 60:i] and "except Exception" in loop[i:i + 200]


# ---- the parking latch's 'no fix yet' signature keeps its arming window (controlsd_ext)
import openpilot.sunnypilot.selfdrive.controls.controlsd_ext as cx


class _SM(dict):
  def __init__(self, fix):
    super().__init__(gpsLocationExternal=types.SimpleNamespace(hasFix=fix))
    self.seen = {"gpsLocationExternal": True}


def _first_seen(fix_from, n=3000):
  me = types.SimpleNamespace()
  for i in range(1, n + 1):
    if cx.ControlsExt.update_gps_fix_seen(me, _SM(i >= fix_from)):
      return i
  return None


def test_log_8_gps_fix_seen_not_in_first_15_s():
  assert cx.GPS_FIX_SEEN_MIN_FRAMES == 1500
  assert _first_seen(1) == 1501                                  # an assisted fix at once counts only after 15 s
  assert _first_seen(700) == 1501
  assert _first_seen(2000) == 2000                               # a later fix: as at HEAD (same frame)


def test_log_8_gps_fix_seen_kill(monkeypatch):
  monkeypatch.setattr(cx, "GPS_FIX_SEEN_MIN_FRAMES", 0)
  assert _first_seen(1) == 1 and _first_seen(700) == 700        # HEAD


def _first_seen_inst(guard, fix_from, n=3000):
  me = types.SimpleNamespace(_gps_fix_guard=guard)
  for i in range(1, n + 1):
    if cx.ControlsExt.update_gps_fix_seen(me, _SM(i >= fix_from)):
      return i
  return None


def test_log_8_gps_fix_guard_only_on_cold_boot(monkeypatch):
  """review r1: the 15 s guard only when the clock is invalid as controlsd starts (the GNSS assist can run then).
  A start with a valid clock (OnroadCycleRequested cycle, controlsd / manager restart mid-drive) is HEAD."""
  monkeypatch.setattr(cx, "system_time_valid", lambda: True)
  assert cx.gps_fix_guard_frames() == 0
  assert _first_seen_inst(cx.gps_fix_guard_frames(), 1) == 1                  # warm fix on frame 1 counts (HEAD)
  assert _first_seen_inst(cx.gps_fix_guard_frames(), 700) == 700
  monkeypatch.setattr(cx, "system_time_valid", lambda: False)
  assert cx.gps_fix_guard_frames() == 1500
  assert _first_seen_inst(cx.gps_fix_guard_frames(), 1) == 1501               # cold boot: guard holds 1500 frames
  def boom(): raise OSError("stat failed")
  monkeypatch.setattr(cx, "system_time_valid", boom)
  assert cx.gps_fix_guard_frames() == 1500                                    # unknown: keep the (passive) guard
  monkeypatch.setattr(cx, "system_time_valid", lambda: False)
  monkeypatch.setattr(cx, "GPS_FIX_SEEN_MIN_FRAMES", 0)
  assert cx.gps_fix_guard_frames() == 0                                        # kill switch


def test_log_8_gps_fix_guard_set_in_init():
  s = src("openpilot/sunnypilot/selfdrive/controls/controlsd_ext.py")
  init = s[s.index("class ControlsExt"):s.index("def initialize_lateral_control")]
  assert "self._gps_fix_guard = gps_fix_guard_frames()" in init
  assert "self._gps_frames > getattr(self, '_gps_fix_guard', GPS_FIX_SEEN_MIN_FRAMES)" in s


def test_log_8_gps_fix_seen_missing_service():
  me = types.SimpleNamespace()
  sm = types.SimpleNamespace(seen={})
  assert all(not cx.ControlsExt.update_gps_fix_seen(me, sm) for _ in range(2000))


# ====================================================================== dm-6: HOD touch (wheeltouch policy only)
from openpilot.cereal import log as _log
import openpilot.selfdrive.monitoring.policy as pol
from openpilot.common.realtime import DT_DMON

WHEELTOUCH = _log.DriverMonitoringState.MonitoringPolicy.wheeltouch
VISION = _log.DriverMonitoringState.MonitoringPolicy.vision


def _ds(face):
  ds = _log.DriverStateV2.new_message()
  d = ds.leftDriverData
  d.faceOrientation = [0., 0., 0.]
  d.facePosition = [0., 0.]
  d.faceProb = 1. if face else 0.
  d.leftEyeProb = d.rightEyeProb = 1.
  d.leftBlinkProb = d.rightBlinkProb = 0.
  d.faceOrientationStd = [0., 0., 0.]
  d.facePositionStd = [0., 0.]
  d.phoneProb = 0.
  return ds


class DmSM(dict):
  def __init__(self, face, hand_flags=0, sp="ok", pressed=False):
    cs = types.SimpleNamespace(vEgo=27.0, gearShifter=pol.car.CarState.GearShifter.drive, steeringPressed=pressed,
                               gasPressed=False, steeringAngleDeg=0.0)
    super().__init__(carState=cs, selfdriveState=types.SimpleNamespace(enabled=True),
                     carControl=types.SimpleNamespace(latActive=True),
                     modelV2=types.SimpleNamespace(meta=types.SimpleNamespace(
                       disengagePredictions=types.SimpleNamespace(brakeDisengageProbs=[0.0]))),
                     extrinsicsCalibration=types.SimpleNamespace(rpyCalib=[0., 0., 0.]), driverStateV2=_ds(face))
    self.alive, self.valid, self.seen = {}, {}, {}
    if sp != "missing":
      self["carStateSP"] = types.SimpleNamespace(handFlags=hand_flags) if sp != "nofield" else types.SimpleNamespace()
      self.alive["carStateSP"] = sp != "stale"
      self.valid["carStateSP"] = sp != "invalid"
      self.seen["carStateSP"] = True


def _run(face, seconds, **kw):
  dm = pol.DriverMonitoring()
  lv = []
  for _ in range(int(seconds / DT_DMON)):
    dm.run_step(DmSM(face, **kw))
    lv.append(dm.alert_level)
  return dm, lv


def test_dm_6_hod_resets_wheeltouch():
  t = pol.DRIVER_MONITOR_SETTINGS()._WHEELTOUCH_POLICY_ALERT_1_TIMEOUT + 5
  dm, lv = _run(False, t)                                        # no face, no hand: the wheeltouch alert comes
  assert dm.active_policy == WHEELTOUCH and max(lv) >= 1
  dm, lv = _run(False, t, hand_flags=pol.HAND_HOD)               # HOD hand: a response, no alert
  assert dm.active_policy == WHEELTOUCH and max(lv) == 0 and dm.awareness == 1.0
  assert dm.driver_interacting


@pytest.mark.parametrize("kw", [{"hand_flags": pol.HAND_HOD, "sp": "stale"}, {"hand_flags": pol.HAND_HOD, "sp": "invalid"},
                                {"sp": "missing"}, {"sp": "nofield"}, {"hand_flags": 1 | 2 | 8}])
def test_dm_6_stale_invalid_missing_or_other_bits_do_not_count(kw):
  t = pol.DRIVER_MONITOR_SETTINGS()._WHEELTOUCH_POLICY_ALERT_1_TIMEOUT + 5
  _, lv = _run(False, t, **kw)
  assert max(lv) >= 1


def test_dm_6_vision_policy_unchanged():
  """a face and a HOD hand: the vision policy runs exactly as without HOD (driver_interacting stays the EPS flag)"""
  dm_a = pol.DriverMonitoring()
  dm_b = pol.DriverMonitoring()
  for _ in range(int(20 / DT_DMON)):
    dm_a.run_step(DmSM(True, hand_flags=pol.HAND_HOD))
    dm_b.run_step(DmSM(True, hand_flags=0))
    assert dm_a.active_policy == VISION
    assert (dm_a.awareness, dm_a.alert_level, dm_a.driver_interacting) == (dm_b.awareness, dm_b.alert_level, dm_b.driver_interacting)
  assert not dm_a.driver_interacting


def test_dm_6_kill_switch(monkeypatch):
  monkeypatch.setattr(pol, "DM_HOD_TOUCH", False)
  t = pol.DRIVER_MONITOR_SETTINGS()._WHEELTOUCH_POLICY_ALERT_1_TIMEOUT + 5
  _, lv = _run(False, t, hand_flags=pol.HAND_HOD)
  assert max(lv) >= 1


def test_dm_6_steering_pressed_still_counts():
  t = pol.DRIVER_MONITOR_SETTINGS()._WHEELTOUCH_POLICY_ALERT_1_TIMEOUT + 5
  _, lv = _run(False, t, pressed=True, sp="missing")
  assert max(lv) == 0


def test_dm_6_hod_bit_matches_card_and_dmonitoringd_wiring():
  assert pol.HAND_HOD == (1 << 2)
  assert "((1 << 2) if 1 <= _hod <= 4 else 0)" in src("openpilot/selfdrive/car/card.py")
  d = src("openpilot/selfdrive/monitoring/dmonitoringd.py")
  assert "'carStateSP'" in d and "ignore_alive=['carStateSP']" in d and "ignore_valid=['carStateSP']" in d
  # no steering path reads the DM policy
  for rel in ("openpilot/selfdrive/controls/controlsd.py", "opendbc_repo/opendbc/car/hyundai/carcontroller.py"):
    assert "DM_HOD_TOUCH" not in src(rel)


# ====================================================================== log-7: Sentry off
import openpilot.system.sentry as sentry


def test_log_7_off_by_default_no_switch(monkeypatch, tmp_path):
  assert sentry.SENTRY_REPORTING_ENABLED is False
  sdk = MagicMock()
  monkeypatch.setattr(sentry, "sentry_sdk", sdk)
  monkeypatch.setattr(sentry, "CRASHES_DIR", str(tmp_path))
  assert sentry.init(sentry.SentryProject.SELFDRIVE) is True     # True keeps tombstoned's local crash copies
  try:
    raise ValueError("boom")
  except ValueError:
    sentry.capture_exception()
  sentry.report_tombstone("fn", "msg", "contents")
  sentry.capture_fingerprint("HYUNDAI_IONIQ_6", "hyundai")
  sentry.capture_fingerprint_mock()
  sentry.set_tag("daemon", "x")
  sentry.set_user()
  assert sdk.mock_calls == []                                   # nothing reaches the SDK: no client, nothing sent
  assert (tmp_path / "error.log").exists()                       # the local crash log is still written
  # no param / UI switch
  assert "SentryEnabled" not in src("openpilot/common/params_keys.h")
  assert "Params().get_bool" not in src("openpilot/system/sentry.py")


def test_log_7_kill_switch_restores_reporting(monkeypatch, tmp_path):
  monkeypatch.setattr(sentry, "SENTRY_REPORTING_ENABLED", True)
  sdk = MagicMock()
  monkeypatch.setattr(sentry, "sentry_sdk", sdk)
  monkeypatch.setattr(sentry, "CRASHES_DIR", str(tmp_path))
  monkeypatch.setattr(sentry, "get_properties", lambda: ("d", "u", "s"))
  sentry.capture_fingerprint("X", "y")
  assert sdk.capture_message.called


# ====================================================================== ui-6: rain droplet
HUD = "openpilot.selfdrive.ui.mici.onroad.hud_renderer"
HUD_STUBS = ("pyray", "openpilot.system.ui", "openpilot.selfdrive.ui.ui_state", "openpilot.selfdrive.ui.mici.onroad.torque_bar")


def _hud_prep():
  import openpilot.system.ui.widgets as w
  w.Widget = type("Widget", (), {})


@pytest.fixture
def hud(monkeypatch):
  mod = _import_stubbed(monkeypatch, HUD, HUD_STUBS, _hud_prep)
  yield mod
  _cleanup(monkeypatch, HUD, HUD_STUBS)


class RainSM(dict):
  def __init__(self, sp="ok", w=0.5):
    super().__init__()
    self.alive, self.valid = {}, {}
    if sp != "missing":
      self["carStateSP"] = types.SimpleNamespace(rainWeight=w) if sp != "nofield" else types.SimpleNamespace()
      self.alive["carStateSP"] = sp != "stale"
      self.valid["carStateSP"] = sp != "invalid"


def test_ui_6_rain_weight(hud):
  assert hud.rain_weight(RainSM(w=0.5)) == 0.5
  assert hud.rain_weight(RainSM(w=1.7)) == 1.0 and hud.rain_weight(RainSM(w=-1.0)) == 0.0
  for sp in ("missing", "nofield", "stale", "invalid"):
    assert hud.rain_weight(RainSM(sp=sp)) == 0.0, sp
  assert hud.rain_weight(RainSM(w=float("nan"))) == 0.0


def test_ui_6_old_log_field_default():
  """an old log's carStateSP has no rainWeight: capnp reads the default 0.0 -> no droplet"""
  from openpilot.cereal import custom
  m = custom.CarStateSP.new_message()
  assert m.rainWeight == 0.0
  m.rainWeight = 0.75
  with custom.CarStateSP.from_bytes(m.to_bytes()) as r:
    assert r.rainWeight == pytest.approx(0.75)


def test_ui_6_alpha(hud, monkeypatch):
  # Phase 143 (ui-7): the droplet follows rainActive (full opacity after the 3 s on-blend), no longer the wheel fade;
  # the details are in test_phase143
  assert hud.rain_droplet_alpha(False, 1.0) == 0
  assert 0 < hud.rain_droplet_alpha(True, 0.1) < hud.rain_droplet_alpha(True, 1.0) == 255
  monkeypatch.setattr(hud, "RAIN_DROPLET_SHOWN", False)
  assert hud.rain_droplet_alpha(True, 1.0) == 0


def test_ui_6_draw(hud):
  hud.rl.reset_mock()
  hud.HudRenderer._draw_rain_droplet(100, 200, 0)
  assert not hud.rl.draw_triangle.called and not hud.rl.draw_circle_sector.called
  hud.HudRenderer._draw_rain_droplet(100, 200, 180)
  # Phase 143: outline + fill (two kites and two sectors) and a highlight
  assert hud.rl.draw_triangle.call_count == 4 and hud.rl.draw_circle_sector.call_count == 2
  # the round part's centre, radius and the sector between the two tangent points
  c, r, a0, a1, _seg, _col = hud.rl.draw_circle_sector.call_args[0]
  assert r == hud.RAIN_DROPLET_RADIUS and (a0, a1) == (-41.8, 221.8)
  assert math.isclose(math.degrees(math.acos(1 / 1.5)), 90 - 41.8, abs_tol=0.1)   # tangent from a tip 1.5 r away


def test_ui_6_wheel_draws_droplet(hud, monkeypatch):
  """_draw_steering_wheel draws the droplet from carStateSP and nothing when it is missing (Phase 143: rainActive)"""
  calls = []
  monkeypatch.setattr(hud.HudRenderer, "_draw_rain_droplet", staticmethod(lambda x, y, a: calls.append((x, y, a))))
  me = hud.HudRenderer.__new__(hud.HudRenderer)
  me._txt_wheel = me._txt_wheel_critical = types.SimpleNamespace(width=50, height=50)
  me._txt_exclamation_point = types.SimpleNamespace(width=9, height=44)
  me._show_wheel_critical = False
  me._wheel_alpha_filter = types.SimpleNamespace(update=lambda v: None, x=229.5)
  me._wheel_y_filter = types.SimpleNamespace(update=lambda v: None, x=0.0)
  me._turn_intent = MagicMock()
  me._has_blind_spot_detected = lambda: False
  hud.gui_app.sunnypilot_ui = lambda: False
  hud.ui_state.status = object()
  hud.rl.get_time = lambda: 100.0
  rect = types.SimpleNamespace(x=0, y=0, width=536, height=240)
  for sm, want in ((RainSM(w=1.0), True), (RainSM(sp="missing"), False), (RainSM(sp="nofield"), False)):
    if "carStateSP" in sm and hasattr(sm["carStateSP"], "rainWeight"):
      sm["carStateSP"].rainActive = True
    sm["carState"] = types.SimpleNamespace(steeringAngleDeg=0.0)
    hud.ui_state.sm = sm
    calls.clear()
    me._draw_steering_wheel(rect)
    assert len(calls) == 1 and (calls[0][2] > 0) == want


def test_ui_6_card_mirrors_rain_w():
  c = src("openpilot/selfdrive/car/card.py")
  assert "getattr(self.CI.CC, 'rain_w', 0.0)" in c and "CS_SP.rainWeight" in c
  cap = src("openpilot/cereal/custom.capnp")
  blk = cap[cap.index("struct CarStateSP"):]
  blk = blk[:blk.index("\n}")]
  ords = [int(x) for x in re.findall(r"@(\d+) :", blk)]
  assert ords == list(range(len(ords))) and "rainWeight @15 :Float32;" in blk
  assert "self.rain_w = 0.0" in src("opendbc_repo/opendbc/car/hyundai/carcontroller.py")
