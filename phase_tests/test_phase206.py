"""Phase 206: log-only telemetry - does the wheel turn on time at a corner entry?

modelDataV2SP (both modeld's fill_plan_log, from drive_helpers plan_curvature_log): the plan's curvature by the formula
the model's action comes from, on the plan, speed, press flag and action time of that frame, at the action time, 0.1 s
before it and 0.1 s after it (planCurvatureBefore / planCurvature / planCurvatureAfter, 1e-5 1/m), and the action time
in ms (planActionTimeMs; 0 in all four = no plan). The values are made in modeld because only modeld has the action time
it used (the told delay + the model's own lead + the frame terms), its speed and its plan (with the planplus part).
Pinned: each value against an independent computation and against the real action function, the edge cases, the schema
(old messages read 0), the two publishers' lines, the extractor's and the sidecar's columns from a log, the entry-timing
table on a synthetic archive with a known lag - and that nothing reads any of it: the action, the model output and the
request (CarControl bytes of the real state_control) are the same with the log step replaced by a no-op."""
import inspect
import math
import os
import re
import types

import numpy as np
import pytest

import openpilot.selfdrive.controls.lib.drive_helpers as dh
from phase_tests.test_phase183 import _load
from phase_tests.test_phase75_extract import T0, ev, rx

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
NAMES = ("planCurvatureBefore", "planCurvature", "planCurvatureAfter", "planActionTimeMs")


def _plan(seed, n=33):
  """a smooth random plan on the model's time base: (t, heading, yaw rate)"""
  from openpilot.selfdrive.modeld.constants import ModelConstants
  r = np.random.default_rng(seed)
  t = np.array(ModelConstants.T_IDXS, float)[:n]
  k0, k1, v = r.uniform(-4e-3, 4e-3), r.uniform(-3e-3, 3e-3), r.uniform(3.0, 38.0)
  rate = (k0 + k1 * t + r.uniform(-1e-4, 1e-4) * t * t) * v
  psi = np.concatenate([[0.0], np.cumsum(0.5 * (rate[1:] + rate[:-1]) * np.diff(t))]) + r.normal(0, 2e-4, n) * (t > 0)
  return t, psi.astype(np.float32), rate.astype(np.float32), float(v)


def _formula(t, psi, rate, v, at, pressed):
  """the action's formula, written out: the heading the plan has at `at`, reached at a constant curvature rate from the
  yaw rate now; above 70-80 km/h blended to the mean of the same over +-0.3 s"""
  def one(x):
    target = float(np.interp(x, t, psi)) if x >= 0.3 else (x / 0.3) * float(np.interp(0.3, t, psi))
    return 2.0 * target / (max(v, 1.0) * x) - float(rate[0]) / max(v, 1.0)
  k = one(at)
  w = min(max((v - 19.44) / (22.22 - 19.44), 0.0), 1.0)
  if pressed or w <= 0.0:
    return k
  ts = [max(at + d, 0.05) for d in (-0.3, -0.15, 0.0, 0.15, 0.3)]
  kw = sum(2.0 * float(np.interp(x, t, psi)) / (max(v, 1.0) * x) - float(rate[0]) / max(v, 1.0) for x in ts) / 5.0
  return k + w * (kw - k)


@pytest.mark.parametrize("seed", range(40))
def test_each_value_against_the_formula_written_out(seed):
  t, psi, rate, v = _plan(seed)
  at = float(np.random.default_rng(1000 + seed).uniform(0.2, 0.6))
  for pressed in (False, True):
    kb, k0, ka, tm = dh.plan_curvature_log(psi, rate, t, v, at, pressed)
    want = [_formula(t, psi, rate, v, x, pressed) for x in (at - 0.1, at, at + 0.1)]
    assert [kb, k0, ka] == [int(round(x / 1e-5)) for x in want] or np.allclose([kb, k0, ka], np.array(want) / 1e-5, rtol=0, atol=0.5 + 1e-6)
    assert tm == int(round(at * 1000.0)) and all(type(x) is int for x in (kb, k0, ka, tm))
    # the middle one is the action's own value, the other two the action's at the two other times
    for x, d in ((kb, -0.1), (k0, 0.0), (ka, 0.1)):
      assert x == int(round(float(dh.get_curvature_from_plan_win(psi, rate, t, v, at + d, pressed)) / 1e-5))


def test_edge_cases():
  t, psi, rate, v = _plan(3)
  z = (0, 0, 0, 0)
  assert dh.plan_curvature_log(psi[:5], rate[:5], t, v, 0.4) == z                 # a short plan
  assert dh.plan_curvature_log(psi, rate[:5], t, v, 0.4) == z
  bad = psi.copy(); bad[7] = np.nan
  assert dh.plan_curvature_log(bad, rate, t, v, 0.4) == z                          # a plan that is not a number
  bad = rate.copy(); bad[0] = np.inf
  assert dh.plan_curvature_log(psi, bad, t, v, 0.4) == z
  for at in (0.0, -0.1, math.nan, math.inf):
    assert dh.plan_curvature_log(psi, rate, t, v, at) == z
  assert dh.plan_curvature_log(psi, rate, t, math.nan, 0.4) == z
  assert dh.plan_curvature_log(None, None, t, v, 0.4) == z and dh.plan_curvature_log(psi, rate, None, v, 0.4) == z
  # the range: a plan far beyond 0.33 1/m stops at the ends, each side
  big = dh.plan_curvature_log(psi * 0 + 50.0 * t.astype(np.float32), rate, t, 1.0, 0.4)
  assert big[:3] == (32767, 32767, 32767) and dh.plan_curvature_log(psi * 0 - 50.0 * t.astype(np.float32), rate, t, 1.0, 0.4)[:3] == (-32767,) * 3
  assert dh.plan_curvature_log(psi, rate, t, v, 100.0)[3] == 65535 and dh.plan_curvature_log(psi, rate, t, v, 0.0004)[3] == 1
  # an action time under 0.15 s: the earlier time stops at PLAN_LOG_MIN_T_S
  kb = dh.plan_curvature_log(psi, rate, t, v, 0.12)[0]
  assert kb == int(round(float(dh.get_curvature_from_plan_win(psi, rate, t, v, 0.05, False)) / 1e-5))
  assert (dh.PLAN_LOG_DT_S, dh.PLAN_LOG_MIN_T_S, dh.PLAN_LOG_UNIT, dh.PLAN_LOG_MAX) == (0.1, 0.05, 1e-5, 32767)
  # the inputs are not written to
  a, b = psi.copy(), rate.copy()
  dh.plan_curvature_log(psi, rate, t, v, 0.4)
  assert a.tobytes() == psi.tobytes() and b.tobytes() == rate.tobytes()


# ---- the two modeld -----------------------------------------------------------------------------------------------------------

def _output(seed, planplus=False):
  from openpilot.sunnypilot.modeld_v2.constants import Plan
  t, psi, rate, v = _plan(seed)
  plan = np.random.default_rng(seed).normal(0, 0.01, (1, 33, 15)).astype(np.float32)
  plan[0, :, Plan.VELOCITY][:, 0] = v
  plan[0, :, Plan.T_FROM_CURRENT_EULER][:, 2] = psi
  plan[0, :, Plan.ORIENTATION_RATE][:, 2] = rate
  out = {"plan": plan}
  if planplus:
    out["planplus"] = np.random.default_rng(seed + 7).normal(0, 0.003, (1, 33, 15)).astype(np.float32)
  return out, v


@pytest.mark.parametrize("seed,planplus,pressed", [(s, s % 2 == 1, s % 3 == 0) for s in range(12)])
def test_the_tinygrad_modeld_logs_what_its_action_is_made_of(seed, planplus, pressed):
  from openpilot.cereal import custom, log
  from openpilot.sunnypilot.modeld_v2 import fill_model_msg as fm
  from openpilot.sunnypilot.modeld_v2.tests.test_lateral_timing import make_state
  state = make_state()
  assert (state.LAT_SMOOTH_SECONDS, state.LAT_LEAD_SECONDS) == (0.050, 0.025)     # the car's model: told delay + 0.025 + 0.075
  state.PLANPLUS_CONTROL = 1.6 if planplus else 1.0
  out, v = _output(seed, planplus)
  before = {k: x.tobytes() for k, x in out.items()}
  at = 0.3 + state.LAT_LEAD_SECONDS + 0.075
  prev = log.ModelDataV2.Action(desiredCurvature=0.0)
  act = state.get_action_from_model(out, prev, at, 0.875, v, pressed)
  sp = custom.ModelDataV2SP.new_message()
  fm.fill_plan_log(sp, out, state.PLANPLUS_CONTROL, v, at, pressed)
  assert {k: x.tobytes() for k, x in out.items()} == before                        # the model output is not written to
  again = state.get_action_from_model(out, prev, at, 0.875, v, pressed)
  assert again.to_bytes() == act.to_bytes()                                        # nor the action after it
  # the action is the logged curvature through modeld's 0.05 s filter from the action before (0 here): undo the filter
  alpha = 1.0 - math.exp(-0.05 / state.LAT_SMOOTH_SECONDS)
  assert abs(act.desiredCurvature / alpha - sp.planCurvature * 1e-5) < 0.5e-5 + 1e-9
  assert sp.planActionTimeMs == 400
  # the two others: the same action function asked for the two other times
  state.LAT_SMOOTH_SECONDS = 0.0
  for name, d in (("planCurvatureBefore", -0.1), ("planCurvature", 0.0), ("planCurvatureAfter", 0.1)):
    k = state.get_action_from_model(out, prev, at + d, 0.875, v, pressed).desiredCurvature
    assert getattr(sp, name) == int(round(k / 1e-5)), name
  if planplus:   # without the planplus part the values differ: the log follows the plan the action uses
    sp1 = custom.ModelDataV2SP.new_message()
    fm.fill_plan_log(sp1, out, 1.0, v, at, pressed)
    assert [getattr(sp1, n) for n in NAMES[:3]] != [getattr(sp, n) for n in NAMES[:3]]
  # an output without a plan, or a broken one: zeros, no exception
  for broken in ({}, {"plan": None}, {"plan": np.zeros((1, 3, 15), np.float32)}, {"plan": out["plan"] * np.nan}):
    sp2 = custom.ModelDataV2SP.new_message(laneTurnDirection="turnLeft")
    fm.fill_plan_log(sp2, broken, 1.0, v, at, pressed)
    assert [getattr(sp2, n) for n in NAMES] == [0, 0, 0, 0] and str(sp2.laneTurnDirection) == "turnLeft"


@pytest.mark.parametrize("seed", range(6))
def test_the_stock_modeld_logs_what_its_action_is_made_of(seed):
  from openpilot.cereal import custom
  from openpilot.selfdrive.modeld import fill_model_msg as fm
  from openpilot.selfdrive.modeld.constants import ModelConstants, Plan
  t, psi, rate, v = _plan(seed)
  plan = np.zeros((1, ModelConstants.IDX_N, ModelConstants.PLAN_WIDTH), np.float32)
  plan[0, :, Plan.T_FROM_CURRENT_EULER][:, 2] = psi
  plan[0, :, Plan.ORIENTATION_RATE][:, 2] = rate
  sp = custom.ModelDataV2SP.new_message()
  fm.fill_plan_log(sp, {"plan": plan}, v, 0.375, seed % 2 == 0)
  # the stock runner's action: drive_helpers get_curvature_from_plan_win on these two columns, no filter (LAT_SMOOTH_SECONDS 0)
  for name, d in (("planCurvatureBefore", -0.1), ("planCurvature", 0.0), ("planCurvatureAfter", 0.1)):
    k = float(dh.get_curvature_from_plan_win(plan[0][:, Plan.T_FROM_CURRENT_EULER][:, 2], plan[0][:, Plan.ORIENTATION_RATE][:, 2],
                                             ModelConstants.T_IDXS, v, 0.375 + d, seed % 2 == 0))
    assert getattr(sp, name) == int(round(k / 1e-5)), name
  assert sp.planActionTimeMs == 375
  src = open(os.path.join(ROOT, "openpilot", "selfdrive", "modeld", "modeld.py")).read()
  assert "\nLAT_SMOOTH_SECONDS = 0.0\n" in src
  body = src[src.index("def get_action_from_model("):src.index("  stop = should_stop(")]
  assert "get_curvature_from_plan_win(plan[:,Plan.T_FROM_CURRENT_EULER][:,2]," in body and "plan[:,Plan.ORIENTATION_RATE][:,2]," in body


def _py_files():
  for top in ("openpilot", "opendbc_repo", "panda"):
    for d, dirs, files in os.walk(os.path.join(ROOT, top)):
      dirs[:] = [x for x in dirs if x not in ("tests", "test", ".git", "third_party", "node_modules", "__pycache__")]
      for f in files:
        if f.endswith((".py", ".cc", ".h", ".c", ".pyx")):
          yield os.path.join(d, f)


def test_source_nothing_reads_them():
  words = NAMES + ("plan_curvature_log", "fill_plan_log", "PLAN_LOG_")
  hits = {}
  for p in _py_files():
    try:
      s = open(p, encoding="utf-8", errors="ignore").read()
    except OSError:
      continue
    if any(w in s for w in words):
      hits[os.path.relpath(p, ROOT)] = s
  rel = lambda *a: os.path.join(*a)  # noqa: E731
  helpers, fm_stock, fm_v2 = (rel("openpilot", "selfdrive", "controls", "lib", "drive_helpers.py"),
                              rel("openpilot", "selfdrive", "modeld", "fill_model_msg.py"), rel("openpilot", "sunnypilot", "modeld_v2", "fill_model_msg.py"))
  md_stock, md_v2 = rel("openpilot", "selfdrive", "modeld", "modeld.py"), rel("openpilot", "sunnypilot", "modeld_v2", "modeld.py")
  assert set(hits) == {helpers, fm_stock, fm_v2, md_stock, md_v2}                  # nowhere else: not controlsd, card, the car, selfdrived
  # the fields: written once in each fill_plan_log, in one assignment, and read nowhere
  for p in (fm_stock, fm_v2):
    s = hits[p]
    for n in NAMES:
      assert len(re.findall(r"\b%s\b" % n, s)) == 1 and ("sp_msg." + n) in s, (p, n)
    assert s.count("plan_curvature_log") == 3 and s.count("def fill_plan_log(") == 1 and s.count("fill_plan_log") == 1   # import, docstring, call
    body = inspect.cleandoc(s[s.index("def fill_plan_log("):s.index("class PublishState:")])
    assert "return" not in body.split('"""')[2] and body.rstrip().endswith("pass")
  for n in NAMES:
    assert n not in hits[helpers] and n not in hits[md_stock] and n not in hits[md_v2]
  # the helper: one definition, the result goes nowhere but the two callers above
  s = hits[helpers]
  assert s.count("def plan_curvature_log(") == 1 and s.count("plan_curvature_log") == 2     # the comment and the definition
  fn = inspect.getsource(dh.plan_curvature_log)
  assert s.rstrip().endswith(fn.rstrip()) and "PLAN_LOG_" not in s[:s.index("# i6n Phase 206")]   # at the end: nothing above uses it
  # each modeld: imported, called once, after the three messages controls read are out and before modelDataV2SP goes out,
  # with the speed, the action time and the press flag the action was made with
  for p, call in ((md_stock, "fill_plan_log(mdv2sp_send.modelDataV2SP, model_output, v_ego, lat_action_t, bool(sm['carState'].steeringPressed))"),
                  (md_v2, "fill_plan_log(mdv2sp_send.modelDataV2SP, model_output, model.PLANPLUS_CONTROL, v_ego, lat_action_t,\n"
                          "                    bool(sm['carState'].steeringPressed))")):
    s = hits[p]
    assert s.count("fill_plan_log") == 2 and s.count(call) == 1
    order = [s.index(x) for x in ("pm.send('modelV2', modelv2_send)", "pm.send('drivingModelData', drivingdata_send)",
                                  "pm.send('cameraOdometry', posenet_send)", call, "pm.send('modelDataV2SP', mdv2sp_send)")]
    assert order == sorted(order)
    act = s[s.index("get_action_from_model(model_output, prev_action, lat_action_t, long_action_t, v_ego,"):]
    assert act.split("\n")[1].strip() == "bool(sm['carState'].steeringPressed))"
    between = s[s.index("get_action_from_model(model_output, prev_action, lat_action_t, long_action_t, v_ego,"):s.index(call)]
    assert not any(x in between for x in ("sm.update(", "v_ego =", "lat_action_t =", "PLANPLUS_CONTROL ="))
  # the tinygrad runner's log uses the plan expression of its action
  v2 = hits[md_v2]
  assert "curvature_plan = (plan + (self.PLANPLUS_CONTROL - 1.0) * model_output['planplus'][0]\n" in v2
  assert "if 'planplus' in model_output and self.PLANPLUS_CONTROL != 1.0 else plan)" in v2
  assert "    if 'planplus' in output and planplus_control != 1.0:\n      plan = plan + (planplus_control - 1.0) * output['planplus'][0]\n" in hits[fm_v2]
  assert "plan[:, Plan.T_FROM_CURRENT_EULER][:, 2], plan[:, Plan.ORIENTATION_RATE][:, 2]" in hits[fm_v2].split("def fill_plan_log(")[0]


def test_the_request_is_the_same_without_the_log_step(monkeypatch):
  # the real state_control on synthetic model frames (as test_phase205): CarControl bytes, the request and the published
  # fields with the log helper as it is and replaced by a no-op
  import phase_tests.test_phase205 as t205
  st = lambda k: dict(t205._bend(3.6 / t205.V ** 2)(k), width=3.0 + (1.2 if 500 <= k < 800 else 0.0), e=0.2 * math.sin(k / 150.0))  # noqa: E731
  a, _ = t205._controls(1500, st)
  monkeypatch.setattr(dh, "plan_curvature_log", lambda *x, **k: (0, 0, 0, 0))
  b, _ = t205._controls(1500, st)
  assert a == b and len({r[0] for r in a}) > 300


# ---- schema ----------------------------------------------------------------------------------------------------------------

def test_schema():
  from openpilot.cereal import custom
  src = open(os.path.join(ROOT, "openpilot", "cereal", "custom.capnp")).read()
  for line in ("planCurvatureBefore @3 :Int16;", "planCurvature @4 :Int16;", "planCurvatureAfter @5 :Int16;", "planActionTimeMs @6 :UInt16;",
               "laneTurnDirection @0 :TurnDirection;", "leftLaneChangeEdgeBlock @1 :Bool;", "rightLaneChangeEdgeBlock @2 :Bool;"):
    assert line in src
  for vals in ((-32767, 32767, -1, 65535), (5, -7, 9, 400), (0, 0, 0, 0)):
    m = custom.ModelDataV2SP.new_message(laneTurnDirection="turnRight", rightLaneChangeEdgeBlock=True, **dict(zip(NAMES, vals, strict=True)))
    r = custom.ModelDataV2SP.from_bytes(m.to_bytes())
    with r as x:
      assert tuple(getattr(x, n) for n in NAMES) == vals and str(x.laneTurnDirection) == "turnRight"
      assert x.rightLaneChangeEdgeBlock and not x.leftLaneChangeEdgeBlock
  # a message of the build before (one data word) reads 0 in all four, and its own fields keep their values
  old = custom.ModelDataV2SP.new_message(laneTurnDirection="turnLeft", leftLaneChangeEdgeBlock=True).as_reader()
  assert tuple(getattr(old, n) for n in NAMES) == (0, 0, 0, 0) and str(old.laneTurnDirection) == "turnLeft" and old.leftLaneChangeEdgeBlock
  # the cost on the wire: the struct goes from one data word to two, 8 bytes per message at 20 Hz
  st = custom.ModelDataV2SP.schema.node.struct
  assert st.dataWordCount == 2 and st.pointerCount == 0
  assert len(custom.ModelDataV2SP.new_message().to_bytes()) == 32
  from openpilot.cereal.services import SERVICE_LIST
  assert SERVICE_LIST["modelDataV2SP"].frequency == 20.0 and SERVICE_LIST["modelDataV2SP"].should_log


# ---- the v25 columns from a log -----------------------------------------------------------------------------------------------

V25 = ("k_plan_b", "k_plan", "k_plan_a", "plan_t_ms", "plan_age_ms")


def _log(n=600, field=True):
  """carState every 10 ms (jittered); every 5th: modelV2 3.2 ms later (its camera frame 47 ms old) and modelDataV2SP
  0.4 ms after that, with distinct values"""
  rnd = np.random.default_rng(6).integers(0, 400000, n) * 1e-9
  msgs, truth = [], []
  for i in range(n):
    t = T0 + i * 0.01 + rnd[i]
    e, cs = ev(t, "carState"); cs.vEgo = 20.0; msgs.append(e)
    if i % 5 == 2:
      e, m = ev(t + 0.0032, "modelV2")
      m.timestampEof = int(round((t + 0.0032 - 0.047) * 1e9)); m.action.desiredCurvature = 1e-4 * i
      msgs.append(e)
      e, sp = ev(t + 0.0036, "modelDataV2SP")
      sp.laneTurnDirection = "turnLeft"
      if field:
        sp.planCurvatureBefore, sp.planCurvature, sp.planCurvatureAfter, sp.planActionTimeMs = i - 300, 2 * i - 500, 300 - 3 * i, 300 + i % 150
      msgs.append(e)
      truth.append((t + 0.0036, i))
  return msgs, truth


def test_v25_columns_through_the_extractor_and_the_sidecar():
  n = 600
  msgs, truth = _log(n)
  r = rx.extract(msgs)
  assert int(r["version"]) == rx.VERSION == 29 and "v25 " in rx.__doc__.splitlines()[0]   # (Phase 210: v26; Phase 212: v27; Phase 214: v28)
  t_first = msgs[0].logMonoTime * 1e-9                                             # the archive's clock starts at the first message
  T = r["T"] + t_first
  tm = np.array([x[0] for x in truth]); ii = np.array([x[1] for x in truth])
  j = np.searchsorted(tm, T, side="right") - 1                                     # the last message at or before the row
  has = j >= 0
  i = ii[np.clip(j, 0, len(ii) - 1)]
  want = dict(k_plan_b=(i - 300) * 1e-5, k_plan=(2 * i - 500) * 1e-5, k_plan_a=(300 - 3 * i) * 1e-5, plan_t_ms=300 + i % 150,
              plan_age_ms=(T - tm[np.clip(j, 0, len(tm) - 1)]) * 1e3)
  for k, x in want.items():
    assert r[k].shape == (n,), k
    assert np.allclose(r[k][has], x[has], rtol=0, atol=1e-9 if k != "plan_age_ms" else 1e-6), k
    assert (r[k][~has] == (-1.0 if k == "plan_age_ms" else 0)).all() and (~has).sum() == 3, k
  assert r["plan_t_ms"].dtype == np.int64 and r["k_plan"].dtype == np.float64
  assert 0 < r["plan_age_ms"][has].min() and r["plan_age_ms"][has].max() < 51.0     # held: 20 Hz on 100 Hz rows
  assert np.allclose(r["frame_age_ms"][has], 47.0, rtol=0, atol=1e-3) and (r["frame_age_ms"][~has] == -1.0).all()
  # the road time a row's k_plan is for
  road = r["T"] - (r["plan_age_ms"] + r["frame_age_ms"] - r["plan_t_ms"]) / 1e3
  assert np.allclose(road[has], (tm[np.clip(j, 0, len(tm) - 1)] - t_first - 0.047 + (300 + i % 150) / 1e3)[has], rtol=0, atol=1e-6)
  # a log of a build without the fields: 0 in the four, the age still that of the message, every other column as it was
  old = rx.extract(_log(n, field=False)[0])
  assert not any(old[k].any() for k in V25[:4]) and np.array_equal(old["plan_age_ms"], r["plan_age_ms"])
  assert all(np.array_equal(old[k], r[k]) for k in ("T", "k_model", "v", "frame_age_ms", "lane_min"))
  # a log without the message at all
  bare = rx.extract([m for m in msgs if m.which() == "carState"])
  assert not any(bare[k].any() for k in V25[:4]) and (bare["plan_age_ms"] == -1.0).all() and (bare["frame_age_ms"] == -1.0).all()
  # the helper on plain objects
  assert rx.plan_fields(types.SimpleNamespace()) == (0.0, 0.0, 0.0, 0)
  assert rx.plan_fields(types.SimpleNamespace(planCurvatureBefore=-125, planCurvature=80, planCurvatureAfter=32767, planActionTimeMs=400)) == \
    (-125e-5, 80e-5, 32767e-5, 400)
  # the sidecar makes the same columns, of a window and of the whole (a row whose message lies before the window has none)
  sc = _load("ccsp_sidecar_p206", "ccsp_sidecar.py")
  assert sc.PLAN_COLS == V25
  cut = [k for k, m in enumerate(msgs) if m.which() == "carState"]
  for seg in ([msgs[cut[100]:cut[300]]], [msgs]):
    s = sc.sidecar(r["T"], seg)
    got = s["plan_age_ms"] >= 0
    assert got.sum() > 190 and s["plan_t_ms"].dtype == np.int64
    for k in V25:
      assert np.allclose(s[k][got], r[k][got], rtol=0, atol=1e-6), k
    assert not any(s[k][~got].any() for k in V25[:4]) and all(s[k][got].any() for k in V25)
  s = sc.sidecar(r["T"], [[m for m in msgs if m.which() != "modelDataV2SP"]])
  assert not any(s[k].any() for k in V25[:4]) and (s["plan_age_ms"] == -1.0).all()


# ---- the entry-timing table ---------------------------------------------------------------------------------------------------

def _archive(lag_s=0.08, t_a=0.4, frame_age=0.05, drift_m=0.10, hand_at=None, speeds=(40.0, 60.0, 80.0, 100.0), per=6, measured=True):
  """a synthetic drive: per speed `per` corners (a 1 s ramp to 1/250 m, alternately left and right, held 5 s, 1.5 s back);
  the model's plan is the road's curvature at the road time it is for, logged every 50 ms; the car's curvature is the
  road's delayed by lag_s; the wheel angles follow at their own delays; the car drifts drift_m to the outside over the
  first second"""
  period, n_c = 20.0, per * len(speeds)
  n = int((n_c * period + 10.0) * 100)
  T = 5.0 + np.arange(n) * 0.01
  starts = 12.0 + period * np.arange(n_c)
  side = np.where(np.arange(n_c) % 2 == 0, 1.0, -1.0)

  def shape(t):
    y = np.zeros_like(t)
    for s0, sg in zip(starts, side, strict=True):
      u = t - s0
      y += sg * (np.clip(u, 0.0, 1.0) - np.clip((u - 6.0) / 1.5, 0.0, 1.0)) / 250.0
    return y
  v = np.repeat(np.array(speeds), per)[np.clip(((T - 2.0) // period).astype(int), 0, n_c - 1)]
  tm = np.arange(T[0] - 0.2, T[-1], 0.05) + 0.0031                                 # model message times
  j = np.searchsorted(tm, T, side="right") - 1
  road = tm - frame_age + t_a                                                       # the road time each message's action is for
  drift = np.zeros(n)
  for s0 in starts:
    drift += drift_m * (np.clip(T - s0 - lag_s, 0.0, 1.0) - np.clip((T - s0 - 6.0) / 1.5, 0.0, 1.0))
  out_right = np.zeros(n)                                                           # + = the car right of the lane centre
  for s0, sg in zip(starts, side, strict=True):
    m = (T >= s0 - 5.0) & (T < s0 + 15.0)
    out_right[m] = -drift[m] * sg                                                   # curvature + = a right turn here: the outside is the left
  kc = shape(T - lag_s)
  tq = np.zeros(n)
  if hand_at is not None:
    tq[(T > starts[hand_at] - 0.5) & (T < starts[hand_at] + 0.5)] = 80.0
  d = dict(T=T, v=v, tq_s=tq, pressed=np.zeros(n, bool), hand_flags=np.zeros(n, np.int64), lat=np.ones(n, bool), lb=np.zeros(n, bool),
           rb=np.zeros(n, bool), lcs=np.zeros(n), tx_step_active=np.full(n, 2.0), tx_step_gain=np.ones(n), gain=np.ones(n),
           cc_used=-900.0 * shape(T + 0.19), tx_step_angle=-900.0 * shape(T + 0.18), wire=-900.0 * shape(T + 0.18),
           mdps_ang2_hold=-900.0 * shape(T - 0.01), ang=-900.0 * shape(T - 0.02), yaw=np.degrees(kc * v / 3.6), k_meas=kc,
           k_model=shape(T - frame_age + t_a), ll_y_l=-1.75 - out_right, ll_y_r=1.75 - out_right, ll_p_l=np.full(n, 0.9), ll_p_r=np.full(n, 0.9),
           k_plan_b=np.round(shape(road - 0.1) / 1e-5)[j] * 1e-5, k_plan=np.round(shape(road) / 1e-5)[j] * 1e-5,
           k_plan_a=np.round(shape(road + 0.1) / 1e-5)[j] * 1e-5, plan_t_ms=np.full(n, int(round(t_a * 1000))), plan_age_ms=(T - tm[j]) * 1e3)
  if measured:
    d["frame_age_ms"] = np.full(n, frame_age * 1e3)
  return d


def _fdc():
  return _load("first_drive_checks_p206", "first_drive_checks.py")


@pytest.mark.parametrize("lag_ms,t_a,frame_age", [(80, 0.4, 0.05), (-30, 0.4, 0.05), (0, 0.375, 0.062), (140, 0.33, 0.035)])
def test_the_table_prints_the_lag_that_was_put_in(lag_ms, t_a, frame_age, capsys):
  f = _fdc()
  d = _archive(lag_ms / 1e3, t_a, frame_age)
  res = f.print_p206("synthetic", d)
  txt = capsys.readouterr().out
  assert "plan logged on" in txt and "action time %d ms" % round(t_a * 1000) in txt and "camera frame's age %d ms (measured" % round(frame_age * 1e3) in txt
  tab = res["1/800 m from 30 km/h"]
  assert [b["n"] for b in tab] == [6, 6, 6, 6] and [b["band"] for b in tab] == list(f.ENTRY_BANDS)
  for b in tab:
    for nm in ("lag_k", "lag_b", "lag_a"):
      med, q1, q3, cnt = b[nm]
      assert cnt == 6 and abs(med - lag_ms) < 6.0 and q3 - q1 < 8.0, (b["band"], nm, b[nm])
    # the order of the chain as it was put in: plan, request (-190 ms on the road clock), bus, the two wheel sensors, the car
    p50 = {nm: b[nm][1] for nm, _ in f.ENTRY_SIGNALS}
    assert abs((p50["plan"] - p50["req"]) - (t_a - frame_age - 0.19) * -1e3) < 8.0
    assert abs((p50["bus"] - p50["req"]) - 10.0) < 6.0 and abs((p50["sas"] - p50["s2"]) - 10.0) < 6.0
    assert abs((p50["car"] - p50["sas"]) - (lag_ms - 20.0)) < 8.0
    assert all(b[nm][0] < b[nm][1] < b[nm][2] for nm, _ in f.ENTRY_SIGNALS)
    # the entry (the logged plan through 1/800 m) is 0.3125 s into the plan's ramp, which leads the road by t_a - the frame's age
    t_e = 0.3125 - (t_a - frame_age)
    assert abs(b["out05"][0] - 10.0 * min(max(t_e + 0.5 - lag_ms / 1e3, 0.0), 1.0)) < 1.0 and b["out05"][3] == 6
    assert abs(b["out10"][0] - 10.0 * min(max(t_e + 1.0 - lag_ms / 1e3, 0.0), 1.0)) < 1.0
  hw = res["1/2000 m from 70 km/h"]
  assert [b["n"] for b in hw] == [0, 0, 6, 6] and all(abs(b["lag_k"][0] - lag_ms) < 6.0 for b in hw[2:])
  assert math.isnan(hw[0]["lag_k"][0]) and hw[0]["lag_k"][3] == 0
  # the printed line of the 80 km/h band says the same number
  line = next(ln for ln in txt.splitlines() if ln.strip().startswith("the plan at the action time"))
  assert ("%+4.0f [" % tab[2]["lag_k"][0]) in line and "n 6" in line


def test_the_table_on_other_archives(capsys):
  f = _fdc()
  # an archive from before the columns, or with the columns all 0 (a log of an older build through extractor v25)
  d = _archive()
  old = {k: x for k, x in d.items() if not k.startswith(("k_plan", "plan_", "frame_age"))}
  assert f.print_p206("old", old) is None and f.entry_plan(old) is None and f.entry_timing(old, 1 / 800.0, 30.0) is None
  assert "the plan is not logged in this archive" in capsys.readouterr().out
  zero = dict(d, plan_t_ms=np.zeros(len(d["T"]), np.int64), k_plan=np.zeros(len(d["T"])))
  assert f.print_p206("zero", zero) is None and "the plan is not logged" in capsys.readouterr().out
  # a hand at one entry (torque 80): that entry is left out
  res = f.print_p206("hand", _archive(hand_at=7))
  assert [b["n"] for b in res["1/800 m from 30 km/h"]] == [6, 5, 6, 6]
  # a press flag, a blinker, lateral off, a frame not sending: each takes its entry out
  for k, key, val in ((1, "pressed", True), (8, "lb", True), (13, "lat", False), (20, "tx_step_active", 1.0)):
    d = _archive()
    s0 = 12.0 + 20.0 * k
    d[key] = np.where((d["T"] > s0 - 0.3) & (d["T"] < s0 + 0.3), val, d[key])
    n = [b["n"] for b in f.entry_table(f.entry_timing(d, 1 / 800.0, 30.0))]
    assert sum(n) == 23 and n[k // 6] == 5, key
  # without the measured age of the camera frame the 50 ms modeld assumes is used, and said
  capsys.readouterr()
  res = f.print_p206("assumed", _archive(0.08, 0.4, 0.05, measured=False))
  assert "the figure modeld assumes" in capsys.readouterr().out and abs(res["1/800 m from 30 km/h"][1]["lag_k"][0] - 80.0) < 6.0
  # a camera frame 20 ms older than assumed moves the reading by those 20 ms: the measured age is what makes it exact
  res = f.print_p206("older", _archive(0.08, 0.4, 0.07, measured=False))
  assert abs(res["1/800 m from 30 km/h"][1]["lag_k"][0] - 60.0) < 6.0
  # the command line
  assert "p206" in f.__doc__ and f.P206_COLS[-7:] == ("yaw", "k_plan_b", "k_plan", "k_plan_a", "plan_t_ms", "plan_age_ms", "frame_age_ms")


def test_docs():
  log = open(os.path.join(ROOT, "CHANGELOG.md"), encoding="utf-8").read()
  entry = next(ln for ln in log.splitlines() if ln.startswith("* Phase 206 "))
  assert log.index("* Phase 206 ") < log.index("* Phase 203 ") < log.index("* Phase 205 ")
  for w in NAMES + ("modelDataV2SP", "k_plan", "plan_t_ms", "plan_age_ms", "frame_age_ms", "p206", "phase_tests/test_phase206.py", "0.16 kB/s"):
    assert w in entry, w
  rules = open(os.path.join(ROOT, "tools", "i6nv3_bench", "STEERING_RULES.md"), encoding="utf-8").read()
  assert "**Phase 206 " in rules and all(n in rules for n in NAMES) and any(ln.startswith("기준 빌드") and "206" in ln for ln in rules.split("\n"))
  readme = open(os.path.join(ROOT, "tools", "i6nv3_bench", "README.md"), encoding="utf-8").read()
  assert "route_extract v25(Phase 206)" in readme and "first_drive_checks.py p206" in readme and all(c in readme for c in V25 + ("frame_age_ms",))
