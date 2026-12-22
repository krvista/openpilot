"""Phase 178: road archive v19 (tools only, no car code).

route_extract v19 keeps every v18 column and adds the exact step values next to the interpolated ones:
  cc_used (the last carControl before each carState: the command the car controller used), tx_step_angle /
  tx_step_gain / tx_step_active (the first 0x110 after each carState and before the next), sp_guard / hand_flags
  (carStateSP.steerGuardFlags / handFlags, sample and hold), model_k20 / model_t20 (the 20 Hz model action and its times).
replay_cc.py --cmd used feeds cc_used and measures the wire against tx_step_*; first_drive_checks.py p160 inverts
model_k20 directly. Synthetic logs and arrays only."""
import importlib.util
import json
import math
import os
import random
import sys

import numpy as np
import pytest

from phase_tests.test_phase75_extract import T0, can_frames, ev, frame, rx

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
BENCH = os.path.join(ROOT, "tools", "i6nv3_bench")


def _load(name, *rel):
  spec = importlib.util.spec_from_file_location(name, os.path.join(BENCH, *rel))
  m = importlib.util.module_from_spec(spec)
  spec.loader.exec_module(m)
  return m


rc = _load("replay_cc_p178", "replay_cc.py")
fdc = _load("first_drive_checks_p178", "first_drive_checks.py")

N = 400
NO_TX = {37, 38, 200}   # steps that send no LKAS_ALT


def _log(seed=0):
  """4 s as card logs it: carState at t (jittered), carStateSP 0.5 ms later, the step's sendcan 3 ms later, controlsd's
  carControl for the NEXT step 4 ms later (command 0.1 x (step + 1)), a 20 Hz model 2 ms after every 5th carState."""
  rnd = random.Random(seed)
  msgs = []
  for i in range(N):
    t = T0 + i * 0.01 + rnd.randrange(0, 400000) * 1e-9
    e, cs = ev(t, "carState"); cs.vEgo = 20.0; msgs.append(e)
    e, sp = ev(t + 0.0005, "carStateSP")
    sp.steerGuardFlags = 16 if 100 <= i < 150 else 0
    sp.handFlags = (1 | 8) if 120 <= i < 130 else (4 if i >= 300 else 0)
    msgs.append(e)
    if i not in NO_TX:
      fr = [frame("LKAS_ALT", 0, {"ADAS_StrAnglReqVal": 0.1 * (i % 50), "ADAS_ACIAnglTqRedcGainVal": 0.004 * (i % 200),
                                  "LKAS_ANGLE_ACTIVE": 2 if i >= 20 else 1})]
      e, sc = ev(t + 0.003, "sendcan", 1); can_frames(sc, fr); msgs.append(e)
    e, c = ev(t + 0.004, "carControl"); c.latActive = i >= 10; c.actuators.steeringAngleDeg = 0.1 * (i + 1); msgs.append(e)
    if i % 5 == 0:
      e, md = ev(t + 0.002, "modelV2"); md.action.desiredCurvature = 1e-4 * math.sin(i / 17.0) + 1e-6 * i; msgs.append(e)
  return msgs


@pytest.fixture(scope="module")
def r19():
  return rx.extract(_log())


def test_version_and_every_v18_column_kept(r19):
  assert rx.VERSION >= 19 and int(r19["version"]) == rx.VERSION   # (Phase 185: v20)
  for k in ("apply", "wire", "gain", "tx_active", "k_model", "sf_cc", "cc_fade", "mz_bus", "mz_flags", "hod"):
    assert k in r19 and len(r19[k]) == N, k
  for k in ("cc_used", "tx_step_angle", "tx_step_gain", "tx_step_active", "sp_guard", "hand_flags"):
    assert r19[k].shape == (N,), k
  assert r19["tx_step_active"].dtype == np.int64 and r19["sp_guard"].dtype == np.int64 and r19["hand_flags"].dtype == np.int64


def test_cc_used_is_the_last_carcontrol_before_the_carstate(r19):
  # carControl of step k - 1 (sent after carState k - 1) is what step k uses; the interpolated 'apply' lies between two
  assert r19["cc_used"][0] == 0.0                       # no carControl yet
  assert np.allclose(r19["cc_used"][1:], 0.1 * np.arange(1, N))
  assert np.mean(np.abs(r19["apply"][1:] - r19["cc_used"][1:]) < 1e-4) < 0.05


def test_tx_step_is_the_first_lkas_alt_after_the_carstate(r19):
  i = np.arange(N)
  sent = ~np.isin(i, list(NO_TX))
  assert np.allclose(r19["tx_step_angle"][sent], 0.1 * (i[sent] % 50), atol=1e-6)
  assert np.allclose(r19["tx_step_gain"][sent], 0.004 * (i[sent] % 200), atol=1e-6)
  assert (r19["tx_step_active"][sent] == np.where(i[sent] >= 20, 2, 1)).all()
  # a step that sent none reads NaN / -1, never the next step's frame
  assert np.isnan(r19["tx_step_angle"][~sent]).all() and np.isnan(r19["tx_step_gain"][~sent]).all()
  assert (r19["tx_step_active"][~sent] == -1).all()
  # the interpolated wire of the same rows is not the step value
  assert np.mean(np.abs(r19["wire"][sent] - r19["tx_step_angle"][sent]) < 1e-4) < 0.2


def test_flags_are_held_not_interpolated(r19):
  # carStateSP comes after the carState of its step: row k holds the message of step k - 1
  g, h = r19["sp_guard"], r19["hand_flags"]
  assert g[0] == 0 and h[0] == 0
  assert (g[101:151] == 16).all() and (g[:101] == 0).all() and (g[151:] == 0).all()
  assert (h[121:131] == 9).all() and (h[131:301] == 0).all() and (h[301:] == 4).all()
  assert set(np.unique(h)) == {0, 4, 9}                 # no interpolated in-between values


def test_model_k20_are_the_model_values_and_times(r19):
  k = np.arange(0, N, 5)
  assert len(r19["model_k20"]) == len(r19["model_t20"]) == len(k)
  # the message carries float32: the column is that value itself
  assert np.array_equal(r19["model_k20"], np.array([1e-4 * math.sin(i / 17.0) + 1e-6 * i for i in k], np.float32).astype(float))
  T = r19["T"]
  assert (r19["model_t20"] > T[k]).all() and (r19["model_t20"] < T[k] + 0.0021).all()


def test_an_older_log_reads_the_defaults():
  msgs = [m for m in _log(1) if m.which() in ("carState", "carControl")]
  r = rx.extract(msgs)
  assert np.isnan(r["tx_step_angle"]).all() and (r["tx_step_active"] == -1).all()
  assert not r["sp_guard"].any() and not r["hand_flags"].any() and len(r["model_k20"]) == 0 == len(r["model_t20"])


# ------------------------------------------------------------------ replay_cc --cmd used / tx_step reference
def _route(path, n=1200, v19=True):
  i = np.arange(n)
  req = 3.0 * np.sin(i / 90.0)
  ang = 0.5 * req
  d = dict(T=0.01 * i, v=np.full(n, 90.0), tq_s=25.0 * np.sin(i / 43.0), ang=ang, apply=req, lat=i >= 50,
           pressed=np.zeros(n, bool), lb=np.zeros(n, bool), rb=np.zeros(n, bool), a_ego=np.zeros(n), gas=np.zeros(n, bool),
           lane_min=np.full(n, 0.9), bsl=np.zeros(n, bool), bsr=np.zeros(n, bool), rate=np.gradient(ang) * 100.0,
           mads_enabled=np.ones(n, bool), cruise=np.ones(n, bool), wire=np.round(req * 10) / 10, gain=np.full(n, 0.5),
           tx_active=np.where(i >= 50, 2, 0), version=np.array(19 if v19 else 18))
  if v19:
    d.update(cc_used=req + 0.7, tx_step_angle=np.full(n, np.nan), tx_step_gain=np.full(n, np.nan), tx_step_active=np.full(n, -1))
  np.savez(path, **d)
  return str(path)


def test_replay_feeds_the_used_command(tmp_path):
  p = _route(tmp_path / "r.npz")
  a = rc.run(p, full=True)
  u = rc.run(p, full=True, cmd="used")
  sa, su = json.loads(str(a["summ"])), json.loads(str(u["summ"]))
  d = np.load(p)
  assert sa["cmd"] == "apply" and su["cmd"] == "cc_used"
  assert np.array_equal(a["cmd"], d["apply"].astype(np.float32)) and np.array_equal(u["cmd"], d["cc_used"].astype(np.float32))
  on = (a["act"][0] > 0) & (u["act"][0] > 0) & (np.arange(1200) > 400)
  assert abs(float(np.mean(u["sw"][0][on] - a["sw"][0][on])) - 0.7) < 0.15   # the controller got the other command
  with pytest.raises(SystemExit, match="cc_used"):
    rc.run(_route(tmp_path / "old.npz", v19=False), cmd="used")
  with pytest.raises(SystemExit):
    rc.Route(p, "other")


def test_wire_error_is_measured_against_the_step_values(tmp_path):
  p = _route(tmp_path / "r.npz")
  u = rc.run(p, full=True, cmd="used")
  d = dict(np.load(p))
  # the step values = what this replay sent, except 25 frames where the angle is one step off and 40 where the gain is
  act = u["act"][0] > 0
  d["tx_step_angle"] = np.where(act, u["sw"][0], np.nan).astype(float)
  d["tx_step_gain"] = np.where(act, u["sg"][0], np.nan).astype(float)
  d["tx_step_active"] = np.where(act, 2, -1)
  on = np.flatnonzero(act)
  d["tx_step_angle"][on[100:125]] += 0.1
  d["tx_step_gain"][on[300:340]] += 0.004
  np.savez(tmp_path / "s.npz", **d)
  s = json.loads(str(rc.run(str(tmp_path / "s.npz"), cmd="used")["summ"]))
  c = s["cfg"]["head"]
  assert s["wire_ref"] == "tx_step" and c["wire_err_n"] == len(on)
  assert c["wire_exact_pct"] == round(100.0 * (len(on) - 25) / len(on), 2)
  assert c["gain_exact_pct"] == round(100.0 * (len(on) - 40) / len(on), 2)
  assert c["wire_err_deg"] == pytest.approx(25 * 0.1 / len(on), abs=1e-4)
  # an archive without the step values is measured against the interpolated wire, and says so
  s0 = json.loads(str(rc.run(_route(tmp_path / "old.npz", v19=False))["summ"]))
  assert s0["wire_ref"] == "logged" and s0["cmd"] == "apply" and s0["cfg"]["head"]["wire_exact_pct"] is not None
  assert rc.settings(np.load(tmp_path / "s.npz", allow_pickle=True)) == {}


# ------------------------------------------------------------------ first_drive_checks p160 on model_k20
def test_p160_inverts_the_model_values_themselves():
  rng = np.random.default_rng(178)
  nm = 600
  x20 = np.cumsum(rng.normal(0.0, 2e-5, nm)) + rng.normal(0.0, 1e-5, nm)
  y20 = fdc.ema_forward(x20)
  t20 = 0.05 * np.arange(nm) + 0.0123
  T = 0.01 * np.arange(nm * 5) + 0.01
  v = np.full(len(T), 80.0)
  k_model = np.interp(T, t20, y20)                       # what an interpolated column holds
  d = dict(T=T, v=v, model_k20=y20, model_t20=t20, k_model=k_model, model_frame=np.searchsorted(t20, T, side="right") - 1)
  y, x, idx = fdc.model_frames(d)
  assert np.array_equal(y, y20) and np.allclose(x, x20, rtol=0, atol=1e-12)
  assert (idx[T < t20[0]] == -1).all() and (idx[T >= t20[0]] >= 0).all()
  assert np.array_equal(idx, np.searchsorted(t20, T, side="right") - 1)
  # without model_k20: the interpolated column at each model-frame change, which is not the model value
  old = {k: d[k] for k in ("T", "v", "k_model", "model_frame")}
  yo, xo, _ = fdc.model_frames(old)
  assert np.abs(xo[2:] - x20[1:len(xo) - 1]).max() > 1e-6
  # held frames (at or below modeld's minimum lateral speed) carry no input
  d2 = dict(d, v=np.where(T < 2.0, 0.5, 80.0))
  _, x2, _ = fdc.model_frames(d2)
  slow = t20 < 1.99
  assert np.array_equal(x2[slow], y20[slow]) and np.allclose(x2[t20 > 2.01], x20[t20 > 2.01], atol=1e-12)


def test_p160_reads_the_used_command_when_the_archive_has_it():
  n = 10
  d = dict(apply=np.zeros(n), cc_used=np.ones(n))
  assert fdc.logged_request(d) is d["cc_used"]
  del d["cc_used"]
  assert fdc.logged_request(d) is d["apply"]


def test_tool_sources_carry_no_machine_paths_or_route_ids():
  import re
  for name in ("route_extract.py", "replay_cc.py", "first_drive_checks.py"):
    src = open(os.path.join(BENCH, name)).read()
    assert not re.search(r"/z/t\d{3}/|/w/t\d{3}\b|/w/h2\b|/n3/", src), name   # no scratch or archive folders
    assert not re.search(r"\b0{6}[0-9a-f]{2}\b", src), name


if __name__ == "__main__":
  sys.exit(pytest.main([__file__, "-q"]))
