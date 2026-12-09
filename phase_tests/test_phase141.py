"""Phase 141: the A-class fixes of the non-driving audit (UI, settings, logging, upload, power, tooling). One or more tests
per audit id, named by it; each behaviour change has a kill switch that restores HEAD. No steering / longitudinal code."""
import ast
import importlib
import importlib.abc
import importlib.machinery
import json
import os
import re
import shutil
import subprocess
import sys
import time
import types
from unittest.mock import MagicMock

import pytest

import phase_tests.harness_noncontrol  # noqa: F401  (paths + msgq / params stubs)

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def src(rel):
  with open(os.path.join(ROOT, rel), encoding="utf-8") as f:
    return f.read()


class _StubFinder(importlib.abc.MetaPathFinder, importlib.abc.Loader):
  def __init__(self, prefixes):
    self.prefixes = prefixes

  def find_spec(self, name, path, target=None):
    if name.startswith(self.prefixes):
      return importlib.machinery.ModuleSpec(name, self, is_package=True)
    return None

  def create_module(self, spec):
    m = MagicMock(); m.__path__ = []; m.__spec__ = spec; return m

  def exec_module(self, module):
    pass


def _import_stubbed(monkeypatch, name, prefixes, prep=None):
  for k in [k for k in sys.modules if k.startswith(prefixes) or k == name]:
    monkeypatch.delitem(sys.modules, k)
  monkeypatch.setattr(sys, "meta_path", [_StubFinder(prefixes)] + sys.meta_path)
  if prep:
    prep()
  mod = importlib.import_module(name)
  return mod


def _cleanup(monkeypatch, name, prefixes):
  # plain pop: the stubs go; monkeypatch's own undo then puts back whatever real modules setup removed
  for k in [k for k in sys.modules if k.startswith(prefixes) or k == name]:
    m = sys.modules.pop(k, None)
    parent, _, child = k.rpartition(".")
    if parent in sys.modules and getattr(sys.modules[parent], child, None) is m:
      try:
        delattr(sys.modules[parent], child)   # the parent package must not keep pointing at the stub
      except AttributeError:
        pass


# ------------------------------------------------------------------ ui-1 / ui-2 (mici alert renderer)
AR = "openpilot.selfdrive.ui.mici.onroad.alert_renderer"
AR_STUBS = ("pyray", "openpilot.system.ui", "openpilot.selfdrive.ui.ui_state", "openpilot.selfdrive.ui.sunnypilot.onroad")


def _ar_prep():
  import openpilot.system.ui.widgets as w
  w.Widget = type("Widget", (), {})
  import openpilot.selfdrive.ui.sunnypilot.onroad.speed_limit as sl
  sl.SpeedLimitAlertRenderer = type("SpeedLimitAlertRenderer", (), {})


@pytest.fixture
def ar(monkeypatch):
  mod = _import_stubbed(monkeypatch, AR, AR_STUBS, _ar_prep)
  yield mod
  _cleanup(monkeypatch, AR, AR_STUBS)


def _alert(ar, alert_type, text1="Steering Paused: Parking Mode", text2="Resumes at 30 km/h for 3 s or on marked lanes"):
  return ar.Alert(text1=text1, text2=text2, size=1, status=0, alert_type=alert_type)


FORK_STATUS = ("lateralPausedStatus/permanent", "laneTurnLeft/warning", "laneTurnRight/warning")
WHO_STEERS = (("factoryLfaActive/permanent", "Factory LFA Active", "openpilot Not Steering"),
              ("lfaHoldOffPaused/permanent", "LFA Hold-Off Paused", "Factory LFA May Steer"))


def test_ui_1_compact_status_classifies(ar, monkeypatch):
  for t in FORK_STATUS:
    assert ar.compact_status(_alert(ar, t, text2="")), t
    assert not ar.compact_status(_alert(ar, t)), t             # a status line with a hint keeps the full layout
  for t, t1, t2 in WHO_STEERS:                                  # who-steers lines are never compact
    assert not ar.compact_status(_alert(ar, t, t1, t2)), t
    assert not ar.compact_status(_alert(ar, t, t1, "")), t
  for t in ("preLaneChangeLeft/preEnable", "laneChange/warning", "steerTempUnavailable/softDisable", ""):
    assert not ar.compact_status(_alert(ar, t, text2="")), t
  assert not ar.compact_status(None)
  monkeypatch.setattr(ar, "MICI_COMPACT_STATUS_LINE", False)
  for t in FORK_STATUS:
    assert not ar.compact_status(_alert(ar, t, text2=""))


def _bg_height(ar, alert):
  me = types.SimpleNamespace(_rect=types.SimpleNamespace(x=0, y=0, width=536, height=240),
                             _alpha_filter=types.SimpleNamespace(x=1.0))
  ar.rl.reset_mock()
  ar.AlertRenderer._draw_background(me, alert)
  solid = ar.rl.draw_rectangle.call_args[0][3]
  grad = ar.rl.draw_rectangle_gradient_v.call_args[0][3]
  return solid + grad


def test_ui_1_background_heights(ar, monkeypatch):
  assert _bg_height(ar, _alert(ar, "lateralPausedStatus/permanent", text2="")) == round(240 * 0.583)   # small band
  assert _bg_height(ar, _alert(ar, "lateralPausedStatus/permanent")) == 240                            # hint: full
  for t, t1, t2 in WHO_STEERS:
    assert _bg_height(ar, _alert(ar, t, t1, t2)) == 240
  assert _bg_height(ar, _alert(ar, "preLaneChangeLeft/preEnable")) == round(240 * 0.583)       # upstream unchanged
  assert _bg_height(ar, _alert(ar, "laneChangeBlocked/preEnable")) == round(240 * 0.833)
  assert _bg_height(ar, _alert(ar, "steerTempUnavailable/softDisable")) == 240
  monkeypatch.setattr(ar, "MICI_COMPACT_STATUS_LINE", False)
  assert _bg_height(ar, _alert(ar, "lateralPausedStatus/permanent", text2="")) == 240          # HEAD


def _drawn_texts(ar, alert):
  t1 = MagicMock(); t2 = MagicMock()
  t1.rect = types.SimpleNamespace(y=0); t1.get_content_height.return_value = 60
  me = types.SimpleNamespace(_alert_text1_label=t1, _alert_text2_label=t2, _alpha_filter=types.SimpleNamespace(x=1.0),
                             _text_gen_time=0.0, _alert_text2_gen="")
  layout = types.SimpleNamespace(icon=None, text_rect=types.SimpleNamespace(x=18, y=10, width=500, height=220))
  ar.AlertRenderer._draw_text(me, alert, layout)
  return (t1.set_text.call_args[0][0], t2.set_text.call_args[0][0] if t2.set_text.called else None,
          t1.set_font_size.call_args[0][0])


def test_ui_1_text2_kept_and_top_icons_hidden(ar, monkeypatch):
  monkeypatch.setattr(ar, "DEBUG", False, raising=False)
  for t, t1, t2 in WHO_STEERS:
    assert _drawn_texts(ar, _alert(ar, t, t1, t2))[:2] == (t1.lower(), t2.lower()), t
  txt1, txt2, _ = _drawn_texts(ar, _alert(ar, "lateralPausedStatus/permanent", "Steering Paused: Not Granted",
                                          "Waiting for Steering Permission"))
  assert txt2 == "waiting for steering permission"
  _, txt2, fs = _drawn_texts(ar, _alert(ar, "lateralPausedStatus/permanent", "Steering Paused: Driver Override", ""))
  assert txt2 is None and fs <= 54                              # compact: one line, font capped
  s = src("openpilot/selfdrive/ui/mici/onroad/alert_renderer.py")
  assert "alert_text2 = alert.text2.lower()" in s and "'' if compact" not in s
  v = src("openpilot/selfdrive/ui/mici/onroad/augmented_road_view.py")
  assert "set_can_draw_top_icons(alert_to_render is None)" in v and "compact_status" not in v   # upstream: MAX box hidden


class _SM(dict):
  def __init__(self, enabled, mads, age):
    super().__init__(selfdriveState=types.SimpleNamespace(enabled=enabled, alertSize=0),
                     selfdriveStateSP=types.SimpleNamespace(mads=types.SimpleNamespace(enabled=mads)))
    self.updated = {"selfdriveState": False}
    self.recv_frame = {"selfdriveState": 10}
    self.recv_time = {"selfdriveState": time.monotonic() - age}


@pytest.mark.parametrize("enabled, mads, kill, want", [
  (False, True, False, "TIMEOUT"),     # MADS lat-only, cruise off: take control text, matching soundd's sound
  (True, False, False, "TIMEOUT"),
  (False, False, False, "REBOOT"),
  (False, True, True, "REBOOT"),       # kill switch: HEAD
])
def test_ui_2_timeout_text_counts_mads(ar, monkeypatch, enabled, mads, kill, want):
  monkeypatch.setattr(ar, "COMMA_HARDWARE", True)
  monkeypatch.setattr(ar, "TIMEOUT_TEXT_COUNTS_MADS", not kill)
  ar.ui_state.started_frame = 0
  ar.ui_state.started_time = time.monotonic() - 100
  got = ar.AlertRenderer.get_alert(types.SimpleNamespace(), _SM(enabled, mads, age=6.0))
  assert got is (ar.ALERT_CRITICAL_TIMEOUT if want == "TIMEOUT" else ar.ALERT_CRITICAL_REBOOT)


def test_ui_2_long_stall_still_reboot_text(ar, monkeypatch):
  monkeypatch.setattr(ar, "COMMA_HARDWARE", True)
  ar.ui_state.started_frame = 0
  ar.ui_state.started_time = time.monotonic() - 100
  got = ar.AlertRenderer.get_alert(types.SimpleNamespace(), _SM(False, True, age=20.0))
  assert got is ar.ALERT_CRITICAL_REBOOT


# ------------------------------------------------------------------ ui-4 (not-granted colour)
UIS = "openpilot.selfdrive.ui.sunnypilot.ui_state"
UIS_STUBS = ("pyray", "openpilot.system.ui", "openpilot.selfdrive.ui.sunnypilot.layouts", "openpilot.sunnypilot.models",
             "openpilot.sunnypilot.sunnylink")


@pytest.fixture
def uis(monkeypatch):
  mod = _import_stubbed(monkeypatch, UIS, UIS_STUBS)
  yield mod
  _cleanup(monkeypatch, UIS, UIS_STUBS)


def _status(uis, held, mads_enabled=True, reason=9):
  from openpilot.cereal import log, custom
  st = custom.ModularAssistiveDrivingSystem.ModularAssistiveDrivingSystemState
  ss = types.SimpleNamespace(state=log.SelfdriveState.OpenpilotState.enabled, enabled=False)
  sp = types.SimpleNamespace(mads=types.SimpleNamespace(state=st.enabled if mads_enabled else st.disabled,
                                                        available=True, enabled=mads_enabled))
  cs = types.SimpleNamespace(lateralControlPaused=False, gatewayFlags=0, lateralPausedReason=reason)
  return uis.UIStateSP.update_status(ss, sp, [], cs, not_granted_held=held)


def test_ui_4_not_granted_held_shows_paused(uis, monkeypatch):
  assert _status(uis, True) == "override"
  assert _status(uis, False) == "lat_only"
  assert _status(uis, True, mads_enabled=False) == "disengaged"
  monkeypatch.setattr(uis, "UI_OVERRIDE_ON_NOT_GRANTED", False)
  assert _status(uis, True) == "lat_only"


def test_ui_4_dwell(uis):
  cs9 = types.SimpleNamespace(lateralPausedReason=9)
  cs0 = types.SimpleNamespace(lateralPausedReason=0)
  since, held = uis.UIStateSP.not_granted_tick(None, 100.0, cs9, True)
  assert since == 100.0 and not held
  assert uis.UIStateSP.not_granted_tick(since, 100.5, cs9, True) == (100.0, False)
  assert uis.UIStateSP.not_granted_tick(since, 101.2, cs9, True) == (100.0, True)
  assert uis.UIStateSP.not_granted_tick(since, 101.2, cs0, True) == (None, False)     # reason gone: reset
  assert uis.UIStateSP.not_granted_tick(since, 101.2, cs9, False) == (None, False)    # MADS off
  assert uis.UIStateSP.not_granted_tick(since, 101.2, None, True) == (None, False)    # no live carStateSP
  u = src("openpilot/selfdrive/ui/ui_state.py")
  assert "not_granted_held=not_granted_held" in u
  tr = u[u.index("# Handle onroad/offroad transition"):u.index("def update_params")]
  assert "self._not_granted_since = None" in tr                  # each drive starts the 1 s dwell afresh


# ------------------------------------------------------------------ ui-5 (dashcam reason text)
def test_ui_5_dashcam_reason_text(monkeypatch):
  import openpilot.selfdrive.selfdrived.events as ev
  from openpilot.selfdrive.selfdrived.events import ET, EVENTS, EventName
  assert EVENTS[EventName.dashcamMode][ET.PERMANENT] is ev.dashcam_mode_alert
  assert EVENTS[EventName.startupNoControl][ET.PERMANENT] is ev.startup_no_control_alert

  def texts(dashcam_only, capture):
    monkeypatch.setattr(ev, "DASHCAM_CAPTURE", capture)
    CP = types.SimpleNamespace(dashcamOnly=dashcam_only)
    a = ev.dashcam_mode_alert(CP, None, None, True, 0, None)
    b = ev.startup_no_control_alert(CP, None, None, True, 0, None)
    assert a.alert_text_1 == "Dashcam Mode" and b.alert_text_1 == "Dashcam mode"
    assert a.priority == ev.Priority.LOWEST
    return a.alert_text_2, b.alert_text_2

  assert texts(True, False) == ("Camera Not Seen at Start: Restart Car",) * 2
  assert texts(True, True)[0] == "Camera Not Seen at Start: Restart Car"
  assert texts(False, True) == ("Stock LFA Capture: This Drive Only",) * 2
  assert texts(False, False)[0] == ""
  monkeypatch.setattr(ev, "DASHCAM_REASON_TEXT", False)
  assert texts(True, False)[0] == "" and texts(False, True)[0] == ""
  s = src("openpilot/selfdrive/selfdrived/selfdrived.py")
  assert "events_mod.DASHCAM_CAPTURE = bool(self.CP.passive and stock_lfa_capture.capture_requested(self.params))" in s


# ------------------------------------------------------------------ settings-1 (model alert without HTML)
def test_settings_1_model_alert_plain_text():
  import openpilot.sunnypilot.models.tuned_alert as ta
  text = json.loads(src("openpilot/selfdrive/selfdrived/alerts_offroad.json"))["Offroad_ModelNotTuned"]["text"]
  assert "<" not in text and "%1" in text
  full = text.replace("%1", ta.model_not_tuned_text(None))
  # mici AlertItem._split_text (offroad_alerts.py): title = up to the first sentence end
  body_src = src("openpilot/selfdrive/ui/mici/layouts/offroad_alerts.py")
  assert "re.search(r'[.!?](?:\\s+|$)', text)" in body_src
  m = re.search(r'[.!?](?:\s+|$)', full)
  title, body = full[:m.start()].strip(), full[m.end():].strip()
  assert title.startswith("Driving model is ") and title.endswith("steering was tuned on OPM10V3")
  assert body.startswith("Select it")


# ------------------------------------------------------------------ settings-2 / settings-5 (developer screen)
DEV = "openpilot.selfdrive.ui.mici.layouts.settings.developer"
DEV_STUBS = ("pyray", "openpilot.system.ui", "openpilot.selfdrive.ui.mici.widgets", "openpilot.selfdrive.ui.widgets",
             "openpilot.selfdrive.ui.layouts.settings.common", "openpilot.selfdrive.ui.ui_state")


def _dev_prep():
  import openpilot.system.ui.widgets.scroller as scroller
  scroller.NavScroller = type("NavScroller", (), {"__init__": lambda self: setattr(self, "_scroller", MagicMock()),
                                                  "_update_state": lambda self: None, "show_event": lambda self: None})


@pytest.fixture
def dev(monkeypatch):
  mod = _import_stubbed(monkeypatch, DEV, DEV_STUBS, _dev_prep)
  yield mod
  _cleanup(monkeypatch, DEV, DEV_STUBS)


class _Params:
  def __init__(self, d=None): self.d = dict(d or {}); self.removed = []
  def get(self, k, block=False, return_default=False): return self.d.get(k)
  def get_bool(self, k, block=False): return bool(self.d.get(k, False))
  def put_bool(self, k, v, block=False): self.d[k] = bool(v)
  def remove(self, k): self.removed.append(k); self.d.pop(k, None)


def _construct(dev):
  dev.BigToggle = lambda *a, **k: MagicMock()
  dev.ui_state.params = _Params({"LateralManeuverMode": True})
  dev.ui_state.is_release = False
  return dev.DeveloperLayoutMici()


def test_settings_2_lat_maneuver_toggle_hidden(dev):
  me = _construct(dev)
  me._lat_maneuver_toggle.set_visible.assert_called_with(False)
  assert "LateralManeuverMode" in dev.ui_state.params.removed


def test_settings_2_kill_switch(dev, monkeypatch):
  monkeypatch.setattr(dev, "LAT_MANEUVER_TOGGLE_HIDDEN", False)
  me = _construct(dev)
  me._lat_maneuver_toggle.set_visible.assert_called_with(True)
  assert "LateralManeuverMode" not in dev.ui_state.params.removed


def test_settings_2_no_consumer_of_lateral_maneuver_plan():
  """the toggle is hidden because nothing applies lateralManeuverPlan: fail if a consumer appears"""
  hits = []
  for base in ("openpilot/selfdrive/controls", "openpilot/sunnypilot/selfdrive/controls", "opendbc_repo/opendbc/car"):
    for dp, _, fs in os.walk(os.path.join(ROOT, base)):
      for f in fs:
        if f.endswith(".py") and "/tests" not in dp:
          for line in open(os.path.join(dp, f), encoding="utf-8", errors="replace"):
            if "lateralManeuverPlan" in line:
              hits.append((os.path.relpath(os.path.join(dp, f), ROOT), line.strip()))
  # the only mention is controlsd's SubMaster service list (a quoted name in a list, never read)
  assert len(hits) == 1 and hits[0][0] == "openpilot/selfdrive/controls/controlsd.py", hits
  assert "'lateralManeuverPlan'" in hits[0][1] and "sm['lateralManeuverPlan']" not in hits[0][1], hits


class _Tog:
  def __init__(self): self.checked = None; self.value = ""
  def set_checked(self, c): self.checked = c
  def set_value(self, v): self.value = v
  def get_value(self): return self.value


def test_settings_5_offroad_text_and_no_restart(dev):
  me = types.SimpleNamespace(_stock_capture_toggle=_Tog(), _stock_capture_refresh_n=0)
  me._show_stock_capture = lambda: dev.DeveloperLayoutMici._show_stock_capture(me)
  dev.ui_state.params = _Params()
  dev.restart_needed_callback.reset_mock()
  dev.ui_state.is_offroad = lambda: True
  dev.DeveloperLayoutMici._show_stock_capture(me)
  assert me._stock_capture_toggle.value == dev.STOCK_LFA_CAPTURE_TEXT_OFFROAD[False]
  assert me._stock_capture_toggle.value.startswith("next drive only")
  dev.DeveloperLayoutMici._on_stock_capture_toggled(me, True)
  assert me._stock_capture_toggle.value == dev.STOCK_LFA_CAPTURE_TEXT_OFFROAD[True]
  dev.restart_needed_callback.assert_not_called()                 # offroad: no session to restart
  dev.ui_state.is_offroad = lambda: False
  dev.DeveloperLayoutMici._on_stock_capture_toggled(me, False)
  dev.restart_needed_callback.assert_called_once()                # onroad: as before
  assert me._stock_capture_toggle.value == dev.STOCK_LFA_CAPTURE_TEXT[False]


# ------------------------------------------------------------------ log-1 (loggerd durable flush)
_ZSTD_H = r"""
#pragma once
#include <stddef.h>
extern "C" {
typedef struct ZSTD_CCtx_s ZSTD_CCtx; typedef ZSTD_CCtx ZSTD_CStream;
typedef struct { const void* src; size_t size; size_t pos; } ZSTD_inBuffer;
typedef struct { void* dst; size_t size; size_t pos; } ZSTD_outBuffer;
typedef enum { ZSTD_e_continue = 0, ZSTD_e_flush = 1, ZSTD_e_end = 2 } ZSTD_EndDirective;
ZSTD_CStream* ZSTD_createCStream(void); size_t ZSTD_freeCStream(ZSTD_CStream*);
size_t ZSTD_initCStream(ZSTD_CStream*, int); size_t ZSTD_CStreamInSize(void); size_t ZSTD_CStreamOutSize(void);
size_t ZSTD_compressStream2(ZSTD_CCtx*, ZSTD_outBuffer*, ZSTD_inBuffer*, ZSTD_EndDirective); unsigned ZSTD_isError(size_t);
}
"""
_CAPNP_H = r"""
#pragma once
#include <cstddef>
namespace capnp { typedef unsigned char byte; }
namespace kj { template <typename T> struct ArrayPtr { T* b; size_t n; T* begin() { return b; } size_t size() { return n; } }; }
"""
_UTIL_H = r"""
#pragma once
#include <cstdio>
#include <cerrno>
#include <cstdint>
namespace util {
inline FILE* safe_fopen(const char* f, const char* m) { return fopen(f, m); }
inline size_t safe_fwrite(const void* p, size_t s, size_t c, FILE* f) { return fwrite(p, s, c, f); }
inline int safe_fflush(FILE* f) { return fflush(f); }
}
"""
_MAIN = r"""
#include <cstdlib>
#include <string>
#include <unistd.h>
#include "system/loggerd/zstd_writer.h"
int main(int argc, char** argv) {
  // argv: out, n_messages, do_flush. Writes n 1000-byte messages, optionally flushes, then dies without the destructor
  ZstdFileWriter* w = new ZstdFileWriter(argv[1], 10);
  int n = atoi(argv[2]);
  for (int i = 0; i < n; i++) {
    std::string m(1000, 'a' + (i % 26));
    m += std::to_string(i);
    m.resize(1000, '.');
    w->write((void*)m.data(), m.size());
  }
  if (atoi(argv[3])) w->flush();
  _exit(0);   // power cut: no destructor, no END frame
}
"""


def _zstd_lib():
  for p in ("/usr/lib/x86_64-linux-gnu/libzstd.so.1", "/usr/lib/aarch64-linux-gnu/libzstd.so.1", "/usr/lib/libzstd.so.1"):
    if os.path.exists(p):
      return p
  return None


@pytest.fixture(scope="module")
def zstd_harness(tmp_path_factory):
  zstandard = pytest.importorskip("zstandard")
  lib = _zstd_lib()
  if shutil.which("g++") is None or lib is None:
    pytest.skip("no g++ / libzstd")
  d = tmp_path_factory.mktemp("zw")
  (d / "inc/capnp").mkdir(parents=True); (d / "inc/common").mkdir()
  (d / "inc/zstd.h").write_text(_ZSTD_H)
  (d / "inc/capnp/common.h").write_text(_CAPNP_H)
  (d / "inc/common/util.h").write_text(_UTIL_H)
  (d / "main.cc").write_text(_MAIN)
  exe = d / "zw"
  cmd = ["g++", "-std=c++17", "-O1", f"-I{d / 'inc'}", f"-I{os.path.join(ROOT, 'openpilot')}", str(d / "main.cc"),
         os.path.join(ROOT, "openpilot/system/loggerd/zstd_writer.cc"), lib, "-o", str(exe)]
  r = subprocess.run(cmd, capture_output=True, text=True)
  assert r.returncode == 0, r.stderr
  return exe, zstandard, d


def _decoded(zstandard, path):
  dobj = zstandard.ZstdDecompressor().decompressobj()
  with open(path, "rb") as f:
    return dobj.decompress(f.read())


def test_log_1_flush_makes_everything_decodable(zstd_harness):
  exe, zstandard, d = zstd_harness
  n = 300                                      # 300 KB: more than the 128 KB input cache, not a multiple of it
  for flush, want_all in ((1, True), (0, False)):
    out = d / f"rlog{flush}.zst"
    subprocess.run([str(exe), str(out), str(n), str(flush)], check=True)
    got = _decoded(zstandard, out)
    assert len(got) % 1000 == 0
    if want_all:
      assert len(got) == n * 1000              # every message written before the flush comes back
      assert got[-1000:].startswith(b"n")      # (299 % 26 = 13 -> 'n')
    else:
      assert len(got) < n * 1000               # HEAD: the cache tail is lost on a power cut


def test_log_1_loggerd_wiring():
  s = src("openpilot/system/loggerd/loggerd.cc")
  assert "constexpr double LOG_DURABLE_FLUSH_S = 2.0;" in s
  assert "syncer->submit(s.logger.flush());" in s and "if (LOG_DURABLE_FLUSH_S > 0) syncer" in s
  assert "fdatasync(fd);" in s
  lc = src("openpilot/system/loggerd/logger.cc")
  assert "w->flush();" in lc and "dup(w->fd())" in lc


# ------------------------------------------------------------------ log-3 (hardwared param writes)
def test_log_3_params_written_on_change_only():
  s = src("openpilot/system/hardware/hardwared.py")
  assert 'set_offroad_alert("Offroad_TiciSupport"' not in s
  assert 'set_offroad_alert_if_changed("Offroad_TiciSupport", is_unsupported_combo' in s
  assert re.search(r'if gh_voltage != gh_voltage_prev:\n\s+params\.put_bool\("GithubRunnerSufficientVoltage", gh_voltage\)', s)
  assert re.search(r'if msg\.deviceState\.networkMetered != network_metered_prev:.*\n\s+params\.put_bool\("NetworkMetered"', s)
  # every put_bool of the two keys sits behind its change check
  assert s.count('params.put_bool("GithubRunnerSufficientVoltage"') == 1 and s.count('params.put_bool("NetworkMetered"') == 1


# ------------------------------------------------------------------ log-4 / dm-2 (startLocalProxy pre-check)
class _AthParams:
  store: dict = {}
  def __init__(self, *a, **k): pass
  def get(self, k, block=False, return_default=False): return self.store.get(k)
  def put(self, k, v, block=False): self.store[k] = v


@pytest.fixture
def athena(monkeypatch):
  ws = types.ModuleType("websocket")
  for n in ("ABNF", "WebSocket", "create_connection"):
    setattr(ws, n, MagicMock(name=n))
  for n in ("WebSocketException", "WebSocketTimeoutException", "WebSocketConnectionClosedException"):
    setattr(ws, n, type(n, (Exception,), {}))
  names = ("openpilot.system.athena.athenad", "openpilot.sunnypilot.sunnylink.athena.sunnylinkd")
  for k in names:
    monkeypatch.delitem(sys.modules, k, raising=False)
  monkeypatch.setitem(sys.modules, "websocket", ws)
  a = importlib.import_module(names[0])
  s = importlib.import_module(names[1])
  monkeypatch.setattr(a, "Params", _AthParams)
  _AthParams.store.clear()
  yield a, s
  for k in names:
    sys.modules.pop(k, None)


@pytest.mark.parametrize("uri, port, ok", [
  ("wss://ssh.sunnylink.ai/abc", 8022, True),
  ("wss://a.b.sunnypilot.ai:443/x", 22, True),
  ("wss://evil.example.com/sunnylink.ai", 8022, False),
  ("wss://sunnylink.ai.evil.com/", 8022, False),
  ("ws://ssh.sunnylink.ai/abc", 8022, False),
  ("wss://user:pw@ssh.sunnylink.ai/abc", 8022, False),
  ("wss://ssh.sunnylink.ai/abc", 5432, False),
])
def test_log_4_sunnylink_proxy_precheck(athena, monkeypatch, uri, port, ok):
  _, s = athena
  cc = MagicMock(); monkeypatch.setattr(s, "create_connection", cc)
  monkeypatch.setattr(s, "start_local_proxy_shim", lambda *a: {"success": 1})
  monkeypatch.setattr(s, "SunnylinkApi", lambda *a: types.SimpleNamespace(get_token=lambda: "tok"))
  if ok:
    assert s.startLocalProxy(None, uri, port) == {"success": 1}
    import ssl
    assert cc.call_args.kwargs["sslopt"] == {"cert_reqs": ssl.CERT_REQUIRED}
  else:
    with pytest.raises(Exception, match="not allowed|not whitelisted"):
      s.startLocalProxy(None, uri, port)
    cc.assert_not_called()                     # the token never left the device


def test_log_4_sunnylink_kill_switch(athena, monkeypatch):
  _, s = athena
  cc = MagicMock(); monkeypatch.setattr(s, "create_connection", cc)
  monkeypatch.setattr(s, "start_local_proxy_shim", lambda *a: {"success": 1})
  monkeypatch.setattr(s, "SunnylinkApi", lambda *a: types.SimpleNamespace(get_token=lambda: "tok"))
  monkeypatch.setattr(s, "SUNNYLINK_PROXY_PRECHECK", False)
  s.startLocalProxy(None, "wss://evil.example.com/", 8022)
  cc.assert_called_once()                      # HEAD


@pytest.mark.parametrize("uri, port, ok", [
  ("wss://ssh.comma.ai/0123456789abcdef", 22, True),
  ("wss://ssh.comma.ai:8443/0123456789abcdef", 22, True),
  ("wss://ssh.comma.ai/0123456789abcdef", 8022, False),          # the post-connect check rejects 8022 too
  ("wss://ssh.example.com/", 22, False),
  ("wss://ssh.comma.ai/0123456789abcdef", 80, False),
])
def test_dm_2_comma_proxy_precheck(athena, monkeypatch, uri, port, ok):
  a, _ = athena
  cc = MagicMock(); monkeypatch.setattr(a, "create_connection", cc)
  monkeypatch.setattr(a, "start_local_proxy_shim", lambda *x: {"success": 1})
  monkeypatch.setattr(a, "Api", lambda *x: types.SimpleNamespace(get_token=lambda: "tok"))
  _AthParams.store["DongleId"] = "x"
  if ok:
    assert a.startLocalProxy(None, uri, port) == {"success": 1}
  else:
    with pytest.raises(Exception, match="not allowed"):
      a.startLocalProxy(None, uri, port)
    cc.assert_not_called()


# ------------------------------------------------------------------ log-5 (in-flight uploads cached)
def _item(a, i, current=False, progress=0.0):
  return a.UploadItem(path=f"/data/media/0/realdata/r--{i}/qlog.zst", url="https://x", headers={}, created_at=1765000000000,
                      id=f"id{i}", current=current, progress=progress)


def test_log_5_inflight_item_cached(athena, monkeypatch):
  a, _ = athena
  monkeypatch.setattr(a, "upload_queue", a.queue.Queue())
  monkeypatch.setattr(a, "cur_upload_items", {})
  a.cur_upload_items[1] = _item(a, 1, current=True, progress=0.5)
  a.cur_upload_items[2] = None
  a.upload_queue.put(_item(a, 2))
  a.upload_queue.put(_item(a, 1))                       # retry_upload re-queued it before clearing cur: no duplicate
  a.UploadQueueCache.cache(a.upload_queue)
  items = _AthParams.store["AthenadUploadQueue"]
  assert [i["id"] for i in items] == ["id2", "id1"]
  assert all(i["current"] is False and i["progress"] == 0 for i in items)
  # only in flight
  monkeypatch.setattr(a, "upload_queue", a.queue.Queue())
  a.UploadQueueCache.cache(a.upload_queue)
  assert [i["id"] for i in _AthParams.store["AthenadUploadQueue"]] == ["id1"]
  monkeypatch.setattr(a, "CACHE_INFLIGHT_UPLOADS", False)
  a.UploadQueueCache.cache(a.upload_queue)
  assert _AthParams.store["AthenadUploadQueue"] == []   # HEAD
  assert "cur_upload_items[tid] = None   # Phase 141 (log-5)" in src("openpilot/system/athena/athenad.py")


# ------------------------------------------------------------------ log-6 (encoderd first keyframe)
def test_log_6_encoderd_waits_for_subscribers():
  s = src("openpilot/system/loggerd/encoderd.cc")
  assert "constexpr int ENCODERD_SUB_WAIT_MS = 200;" in s
  i_init = s.index("e->encoder_open();")
  i_wait = s.index("if (ENCODERD_SUB_WAIT_MS > 0) util::sleep_for(ENCODERD_SUB_WAIT_MS);")
  i_loop = s.index("VisionBuf* buf = vipc_client.recv(&extra);")
  assert i_init < i_wait < i_loop               # after the publishers exist, before the first frame


# ------------------------------------------------------------------ power-1 (switch_branch onroad guard)
def _guard_script(tmp_path):
  s = src("tools/i6nv3_bench/switch_branch.sh")
  assert "/IsOnroad" not in s and "$PARAMS_D/IsOffroad" in s
  m = re.search(r'(PARAMS_D="\$\{PARAMS_D:-/data/params/d\}"\nif .*?\nfi\n)', s, re.S)
  assert m, "guard block not found"
  p = tmp_path / "guard.sh"
  p.write_text("set -euo pipefail\n" + m.group(1) + "echo PASS\n")
  return p


@pytest.mark.parametrize("content, rc", [("0", 1), ("1", 0), (None, 0)])
def test_power_1_onroad_guard(tmp_path, content, rc):
  g = _guard_script(tmp_path)
  d = tmp_path / "d"; d.mkdir()
  if content is not None:
    (d / "IsOffroad").write_text(content)
  r = subprocess.run(["bash", str(g)], env={**os.environ, "PARAMS_D": str(d)}, capture_output=True, text=True)
  assert r.returncode == rc, r.stdout + r.stderr
  assert ("PASS" in r.stdout) == (rc == 0)


# ------------------------------------------------------------------ power-2 (failed build vs quickboot)
class _FakeStderr:
  def __init__(self, lines): self.lines = list(lines)
  def readline(self): return self.lines.pop(0) if self.lines else b""
  def read(self): return b""


class _FakeScons:
  def __init__(self, rc, lines):
    self.returncode = None; self._rc = rc; self.stderr = _FakeStderr(lines)
  def __enter__(self): return self
  def __exit__(self, *a): return False
  def poll(self):
    if not self.stderr.lines:
      self.returncode = self._rc
    return self.returncode


def _run_build(monkeypatch, tmp_path, rc, lines):
  import openpilot.system.manager.build as b
  monkeypatch.setattr(b, "BUILD_FAILED_MARKER", str(tmp_path / ".build_failed"))
  monkeypatch.setattr(b, "Spinner", MagicMock())
  shown = []

  class TW:
    def __init__(self, text): shown.append(text)
    def __enter__(self): return self
    def __exit__(self, *a): return False
    def wait_for_exit(self): pass
  monkeypatch.setattr(b, "TextWindow", TW)
  monkeypatch.setattr(b, "HARDWARE", MagicMock())
  monkeypatch.setattr(b, "AGNOS", False)
  monkeypatch.setattr(b.os, "sync", lambda: None)
  monkeypatch.delenv("CI", raising=False)
  monkeypatch.setattr(b.subprocess, "Popen", lambda *a, **k: _FakeScons(rc, lines))
  if rc:
    with pytest.raises(SystemExit):
      b.build()
  else:
    b.build()
  return b, shown


def test_power_2_failed_build_marker_and_capped_text(monkeypatch, tmp_path):
  big = [b"warning: " + b"x" * 990 for _ in range(200)]              # ~200 KB of output: above MAX_ARG_STRLEN
  b, shown = _run_build(monkeypatch, tmp_path, 1, big)
  assert os.path.exists(b.BUILD_FAILED_MARKER)
  assert len(shown) == 1 and len(shown[0]) < 131072
  b, shown = _run_build(monkeypatch, tmp_path, 0, [b"ok"])
  assert not os.path.exists(b.BUILD_FAILED_MARKER)                   # a good build clears it


def test_power_2_kill_switch(monkeypatch, tmp_path):
  import openpilot.system.manager.build as b
  monkeypatch.setattr(b, "BUILD_FAILED_MARKER_ON", False)
  b, shown = _run_build(monkeypatch, tmp_path, 1, [b"e" * 200000])
  assert not os.path.exists(b.BUILD_FAILED_MARKER) and len(shown[0]) > 131072   # HEAD


def test_power_2_manager_skips_prebuilt_after_failed_build():
  s = src("openpilot/system/manager/manager.py")
  assert 'BUILD_FAILED_MARKER = os.path.join(BASEDIR, ".build_failed")' in s
  assert 'and not PC and not build_failed:' in s
  import openpilot.system.manager.build as b
  import openpilot.system.manager.manager as m
  assert b.BUILD_FAILED_MARKER == m.BUILD_FAILED_MARKER


# ------------------------------------------------------------------ power-3 / power-5 (docs, comments)
def test_power_3_docs_note_power_cut():
  r = src("tools/i6nv3_bench/README.md")
  assert "Phase 141 (power-3)" in r and "MaxTimeOffroad" in r and "powerDrawW" in r


def test_power_5_core_comment():
  s = src("openpilot/common/hardware/comma/hardware.py")
  block = s[s.index("# i6n: display + touch IRQ"):s.index('affine_irq(1, "fts_ts")')]
  assert "30 fps" not in block and "20 fps" in block and "0-2 affinity below" not in block


# ------------------------------------------------------------------ dm-1 (process_replay pubs)
def _replay_pubs():
  tree = ast.parse(src("openpilot/selfdrive/test/process_replay/process_replay.py"))
  out = {}
  for node in ast.walk(tree):
    if isinstance(node, ast.Call) and getattr(node.func, "id", None) == "ProcessConfig":
      kw = {k.arg: k.value for k in node.keywords}
      if "proc_name" in kw and "pubs" in kw and isinstance(kw["pubs"], ast.List):
        out[kw["proc_name"].value] = [e.value for e in kw["pubs"].elts]
  return out


def test_dm_1_replay_feeds_what_the_daemons_read():
  pubs = _replay_pubs()
  assert {"carControlSP", "longitudinalPlanSP"} <= set(pubs["card"])
  card = src("openpilot/selfdrive/car/card.py")
  assert "carControlSP" in card and "longitudinalPlanSP" in card
  ext = src("openpilot/sunnypilot/selfdrive/controls/controlsd_ext.py")
  m = re.search(r"self\.sm_services_ext = \[(.*?)\]", ext, re.S)
  ext_services = set(re.findall(r"'(\w+)'", m.group(1)))
  assert ext_services <= set(pubs["controlsd"]), ext_services - set(pubs["controlsd"])


# ------------------------------------------------------------------ dm-4 (setNavDestination)
def test_dm_4_set_nav_destination_structured_error(athena):
  a, _ = athena
  assert a.setNavDestination(1, 2) == {"success": 0, "error": "navigation not supported"}
  assert '"NavDestination"' not in src("openpilot/common/params_keys.h")
