"""Replay of a stretch of an extracted drive through the controlsd and car controller of the tree in the working directory.

tools/i6nv3_bench/replay_chain.py does the loop. This file adds what it does not have:
  models   modelV2 messages rebuilt from the archive's 20 Hz columns (rebuild_models). The archive holds the action, the own
           lane lines at 0 / 12 / 18.75 m, their probability and std, the road edges and the lane-change state; the plan and
           the lines further ahead are not in it and are rebuilt from what the car did next.
  params   vehicleParameters (steer ratio, stiffness, angle offset, roll) as recorded, per frame
  panda    every LKAS_ALT goes into the real safety code; a refused frame comes back as tx_rejected on the next one
  ripple   a sine added to the request, for comparison with a real change of the same size
"""
import math
import os
import subprocess
import sys
import types

import numpy as np

ROOT = os.getcwd()
for _p in (os.path.join(ROOT, "tools", "i6nv3_bench"), os.path.join(ROOT, "opendbc_repo"), ROOT):
  if _p not in sys.path:
    sys.path.insert(0, _p)

SEG_S = 60.0
ACTION_S = 0.42                                     # the plan time the action stands for (drive_helpers PLAN_SMOOTH_ACTION_S)
PLAN_SHARE = 0.5                                    # lines beyond 18.75 m: this share parallel to the plan, the rest from the car's way
SMOOTH_S = 0.20                                     # width of the zero-phase low-pass that separates the plan from its jitter
T_IDX = np.array([10.0 * (k / 32) ** 2 for k in range(33)])
X_IDX = np.array([192.0 * (k / 32) ** 2 for k in range(33)])
I12, I18 = 8, 10                                    # X_IDX at 12 and 18.75 m


def archive_dir():
  d = os.environ.get("REPLAY_ARCHIVES")
  if not d:
    raise SystemExit("set REPLAY_ARCHIVES to the folder of the extracted drives (route_extract.py npz)")
  return d


def parse_stretch(text):
  """'DRIVE:A-B' -> (drive, first segment, last segment); 60 s segments of the archive's T axis, both included"""
  drive, _, seg = text.rpartition(":")
  a, _, b = seg.partition("-")
  return drive, int(a), int(b or a)


def load(drive):
  with np.load(os.path.join(archive_dir(), drive + ".npz"), allow_pickle=True) as z:
    return {k: z[k] for k in z.files}


def frames(d, a, b):
  """first and last + 1 frame of the segments a..b, from the first model frame on"""
  t = d["T"]
  return int(np.searchsorted(t, max(a * SEG_S, float(d["model_t20"][0])))), int(np.searchsorted(t, (b + 1) * SEG_S))


def stand_ins():
  """what the control code imports but does not need here: messaging / params (the test harness's) and, without tinygrad,
  modeld.py (controlsd reads one constant from it; the constant is taken from the source text)"""
  import importlib.util
  import re
  import phase_tests.harness_noncontrol  # noqa: F401
  name = "openpilot.selfdrive.modeld.modeld"
  if name in sys.modules or importlib.util.find_spec("tinygrad") is not None and importlib.util.find_spec("tinygrad.tensor"):  # noqa: E501
    return
  with open(os.path.join(ROOT, *name.split(".")) + ".py") as f:
    val = re.search(r"^LAT_SMOOTH_SECONDS *= *([0-9.]+)", f.read(), re.M)
  m = types.ModuleType(name); m.LAT_SMOOTH_SECONDS = float(val.group(1))
  sys.modules[name] = m


# ---------------------------------------------------------------------------------------------------------------- model
def _unjump(y, lim=1.0):
  """a line that moves by more than lim between two model frames is another line: the step is taken out"""
  dy = np.diff(y, prepend=y[:1])
  return y - np.cumsum(np.where(np.abs(dy) > lim, dy, 0.0))


def rebuild_models(d, n0, n1):
  """(sample times, modelV2 stand-ins) for the frames n0..n1.
  plan: the low-passed later actions (the action stands for the plan at ACTION_S), moved to this frame's action.
  lines: the recorded ones to 18.75 m; beyond that the mean of two estimates, each set to the recorded points: the way the car
  took over the next seconds (recorded speed and yaw rate) plus its distance to the line there, and parallel to the plan."""
  from openpilot.cereal import log
  T = np.asarray(d["T"], float)
  tm, act = np.asarray(d["model_t20"], float), np.asarray(d["model_k20"], float)
  i0 = max(int(np.searchsorted(tm, T[n0], side="right")) - 1, 0)
  i1 = int(np.searchsorted(tm, T[min(n1, len(T)) - 1], side="right"))
  if i1 <= i0 or tm[i0] > T[n0] + 1e-9:
    raise ValueError("no model frame at the start of the stretch")
  # 20 Hz signals of the whole neighbourhood (the look-ahead reads up to 12 s past the end)
  hi = min(int(np.searchsorted(tm, T[min(n1, len(T)) - 1] + 13.0)) + 1, len(tm)); lo = max(i0 - 20, 0)
  tt = tm[lo:hi]
  row = np.clip(np.searchsorted(T, tt), 0, len(T) - 1)
  col = lambda k: np.asarray(d[k], float)[row]  # noqa: E731
  a = act[lo:hi]
  af = np.where(np.isfinite(a), a, 0.0)
  g = np.exp(-0.5 * (np.arange(-12, 13) * 0.05 / SMOOTH_S) ** 2); g /= g.sum()
  s = np.convolve(np.pad(af, 12, mode="edge"), g, "valid")
  v = np.maximum(col("v") / 3.6, 0.1)
  fine = np.arange(tt[0], tt[-1] + 1e-9, 0.05)
  yaw = np.radians(np.nan_to_num(np.asarray(d["yaw"], float)))
  sgn = yaw_sign(d)
  vf = np.maximum(np.interp(fine, T, np.asarray(d["v"], float) / 3.6), 0.1)
  wf = sgn * np.interp(fine, T, yaw)
  dist = np.r_[0.0, np.cumsum(0.5 * (vf[1:] + vf[:-1]) * np.diff(fine))]
  head = np.r_[0.0, np.cumsum(0.5 * (wf[1:] + wf[:-1]) * np.diff(fine))]
  north = np.r_[0.0, np.cumsum(np.cos(0.5 * (head[1:] + head[:-1])) * np.diff(dist))]
  east = np.r_[0.0, np.cumsum(np.sin(0.5 * (head[1:] + head[:-1])) * np.diff(dist))]
  ll = {}
  for side in "lr":
    y = [col(f"ll_y_{side}{x}") for x in ("", "12", "18")]
    ll[side] = y + [np.interp(fine, tt, _unjump(np.nan_to_num(y[0])))]
  pl, pr, sl, sr = (np.nan_to_num(col(k)) for k in ("ll_p_l", "ll_p_r", "ll_std_l", "ll_std_r"))
  opt = lambda k, x: np.nan_to_num(col(k), nan=x) if k in d else np.full(len(tt), x)  # noqa: E731
  lcs, lcd, turn, lch = opt("lcs", 0), opt("lc_dir", 0), opt("des_turn", 0.0), opt("des_lc", 0.0)
  olp, orp = opt("ol_p_l", 0.0), opt("ol_p_r", 0.0)
  olt, ort = opt("ol_y_l0", math.nan), opt("ol_y_r0", math.nan)
  rel, rer, rsl, rsr = opt("re_y_l", -9.0), opt("re_y_r", 9.0), opt("re_std_l", 9.0), opt("re_std_r", 9.0)
  states = (log.LaneChangeState.off, log.LaneChangeState.preLaneChange, log.LaneChangeState.laneChangeStarting,
            log.LaneChangeState.laneChangeFinishing)
  sides = (log.LaneChangeDirection.none, log.LaneChangeDirection.left, log.LaneChangeDirection.right)
  NS = types.SimpleNamespace
  xs, out = X_IDX.tolist(), []
  tau = np.maximum(T_IDX - ACTION_S, -ACTION_S)
  for i in range(i0 - lo, i1 - lo):
    t = tt[i]
    k = np.interp(t + tau, tt, s) + (af[i] - s[i])
    vx = np.interp(t + T_IDX, fine, vf)
    psi = np.r_[0.0, np.cumsum(0.5 * (k[1:] * vx[1:] + k[:-1] * vx[:-1]) * np.diff(T_IDX))]
    ds = np.r_[0.0, np.cumsum(0.5 * (vx[1:] + vx[:-1]) * np.diff(T_IDX))]
    pm = 0.5 * (psi[1:] + psi[:-1])
    px, py = np.r_[0.0, np.cumsum(np.cos(pm) * np.diff(ds))], np.r_[0.0, np.cumsum(np.sin(pm) * np.diff(ds))]
    ys = {}
    h = np.interp(t, fine, head); c0, s0 = math.cos(h), math.sin(h)
    n, e = north - np.interp(t, fine, north), east - np.interp(t, fine, east)
    j0 = int(np.searchsorted(fine, t)); j1 = min(j0 + 241, len(fine))
    fx, fy = (n * c0 + e * s0)[j0:j1], (e * c0 - n * s0)[j0:j1]
    grow = np.maximum.accumulate(fx) if len(fx) else fx
    for side in "lr":
      y0, y12, y18, yf = ll[side]
      near = np.interp(X_IDX, X_IDX[[0, I12, I18]], (y0[i], y12[i], y18[i]))
      yp = np.interp(X_IDX, px, py) + y0[i]
      if len(fx) > 2 and grow[-1] > X_IDX[I18]:
        yy = fy + (yf[j0:j1] - np.interp(t, fine, yf)) + y0[i]
        y = np.interp(X_IDX, grow, yy)
        far = X_IDX > grow[-1]
        if far.any():                               # past the recorded way: straight on
          m = max(len(fx) - 20, 0)
          sl_ = (yy[-1] - yy[m]) / max(grow[-1] - grow[m], 0.5)
          y[far] = yy[-1] + float(np.clip(sl_, -0.5, 0.5)) * (X_IDX[far] - grow[-1])
        y = PLAN_SHARE * yp + (1.0 - PLAN_SHARE) * y
      else:
        y = yp
      r = near - y
      y = y + np.where(X_IDX <= X_IDX[I18], np.interp(X_IDX, X_IDX[[0, I12, I18]], r[[0, I12, I18]]), r[I18])
      ys[side] = y
    w = ys["r"] - ys["l"]
    ol = ys["l"] - (ys["l"][0] - olt[i] if math.isfinite(olt[i]) else w[0])
    orr = ys["r"] + (ort[i] - ys["r"][0] if math.isfinite(ort[i]) else w[0])
    line = lambda y: NS(x=xs, y=y.tolist())  # noqa: E731, B023
    wz = k * vx
    ds8 = [0.0, float(turn[i]), 0.0, float(lch[i]), 0.0, 0.0, 0.0, 0.0]
    out.append(NS(
      action=NS(desiredCurvature=float(a[i])),
      position=NS(x=px.tolist(), y=py.tolist(), yStd=[0.01] * 33),
      orientationRate=NS(z=wz.tolist()), velocity=NS(x=vx.tolist()), orientation=NS(z=psi.tolist()),
      laneLines=[line(ol), line(ys["l"]), line(ys["r"]), line(orr)],
      laneLineProbs=[float(olp[i]), float(pl[i]), float(pr[i]), float(orp[i])],
      laneLineStds=[1.0, float(sl[i]), float(sr[i]), 1.0],
      roadEdges=[line(np.full(33, rel[i])), line(np.full(33, rer[i]))], roadEdgeStds=[float(rsl[i]), float(rsr[i])],
      meta=NS(laneChangeState=states[int(lcs[i]) % 4], laneChangeDirection=sides[int(lcd[i]) % 3], desireState=ds8)))
  tms = tm[i0:i1].copy()
  tms[0] = min(tms[0], T[n0])
  return tms, out


def start_integral(d, n0):
  """What the lane integral had learned at frame n0 (1/m): the median of what the recorded request had beyond the model's action on
  hands-off, near-straight frames within 10 s; 0 when lateral control was not on all the time or fewer than 3 s qualify. It holds
  its value for minutes, so a start from zero would leave a constant offset in the request for the whole stretch."""
  s = slice(max(n0 - 1000, 0), n0 + 1000)
  f = lambda k: np.nan_to_num(np.asarray(d[k], float)[s])  # noqa: E731
  if "k_ctrl" not in d or not (f("lat") > 0).all():
    return 0.0
  m = ((f("v") > 45.0) & (np.abs(f("k_model")) < 1e-3) & (np.abs(f("tq_s")) < 120.0) & (f("pressed") == 0) & (f("lcs") == 0)
       & (f("lb") == 0) & (f("rb") == 0))
  return float(np.clip(np.median((f("k_ctrl") - f("k_model"))[m]), -3e-4, 3e-4)) if m.sum() >= 300 else 0.0


def yaw_sign(d):
  """+1 when the archive's yaw rate has the sign of the curvature (+ = right), else -1"""
  y, k = np.nan_to_num(np.asarray(d["yaw"], float)), np.nan_to_num(np.asarray(d["k_meas"], float))
  m = np.asarray(d["v"], float) > 20.0
  return -1.0 if float(np.sum(y[m] * k[m])) < 0.0 else 1.0


# ---------------------------------------------------------------------------------------------------------------- panda
def build_panda(out, root=ROOT):
  """compile the safety library of the tree to the file out (outside the tree)"""
  obj = f"{out}.{os.getpid()}.o"; part = f"{out}.{os.getpid()}.so"
  inc = os.path.join(root, "opendbc_repo")
  subprocess.check_call(["cc", "-fPIC", "-nostdlib", "-fno-builtin", "-std=gnu11", "-Wno-pointer-to-int-cast", "-O0", "-w", "-I", inc,
                         "-c", os.path.join(inc, "opendbc/safety/tests/libsafety/safety.c"), "-o", obj])
  subprocess.check_call(["cc", "-shared", obj, "-o", part])
  os.remove(obj); os.replace(part, out)


class Panda:
  """the real safety code, set up as on the car (canfd, angle steering, MADS), lateral allowed"""

  def __init__(self, path):
    from opendbc.car import structs
    from opendbc.car.hyundai.values import HyundaiSafetyFlags as F
    from opendbc.safety import ALTERNATIVE_EXPERIENCE as A
    from opendbc.safety.tests.common import CANPackerSafety
    from opendbc.safety.tests.libsafety import libsafety_py as lib
    from opendbc.sunnypilot.car.hyundai.values import ANGLE_STEERING_MODEL_BY_CAR, encode_angle_model_id
    lib.load(path)
    self.S, self.packet, self.t = lib.libsafety, lib.make_CANPacket, 0
    self.pack = CANPackerSafety("hyundai_canfd_generated").make_can_msg_safety
    S = self.S
    S.set_current_safety_param_sp(encode_angle_model_id(ANGLE_STEERING_MODEL_BY_CAR["HYUNDAI_IONIQ_6_N"]))
    S.set_safety_hooks(structs.CarParams.SafetyModel.hyundaiCanfd,
                       int(F.EV_GAS | F.CANFD_LKA_STEER_MSG | F.CANFD_LKA_STEER_MSG_ALT | F.CANFD_ALT_BUTTONS | F.CCNC))
    S.init_tests()
    S.set_alternative_experience(A.ENABLE_MADS); S.mads_apply_alternative_experience(A.ENABLE_MADS)

  def verdict(self, v, wheel2, msgs):
    """1 accepted, 0 refused, -1 no LKAS_ALT in msgs"""
    S = self.S
    S.set_heartbeat_engaged_mads(True)
    S.safety_rx_hook(self.pack("SCC_CONTROL", 1, {"MainMode_ACC": 1, "ACCMode": 0}))
    S.safety_rx_hook(self.pack("WHEEL_SPEEDS", 1, {f"WHL_Spd{p}Val": v * 3.6 for p in ("FL", "FR", "RL", "RR")}))
    S.safety_rx_hook(self.pack("MDPS", 1, {"STEERING_ANGLE_2": wheel2}))
    self.t += 10000
    S.set_timer(self.t & 0xFFFFFFFF)
    for m in msgs:
      if int(m[0]) == 0x110:
        return int(bool(S.safety_tx_hook(self.packet(0x110, int(m[2]), bytes(m[1])))))
    return -1


# ------------------------------------------------------------------------------------------------------------- switches
def set_switches(pairs):
  """NAME=value (a constant of controlsd, also where a module it uses holds the name) and CC.NAME=value (CarControllerParams)"""
  import ast
  stand_ins()
  import openpilot.selfdrive.controls.controlsd as cd
  import openpilot.selfdrive.controls.lib.drive_helpers as dh
  from opendbc.car.hyundai.values import CarControllerParams as P
  for text in pairs:
    name, _, val = text.partition("=")
    try:
      val = ast.literal_eval(val)
    except (ValueError, SyntaxError):
      raise SystemExit(f"{text}: not a python value") from None
    if name.startswith("CC."):
      where = [P] if hasattr(P, name[3:]) else []
      name = name[3:]
    else:
      where = [m for m in (cd, dh) if hasattr(m, name)]
    if not where:
      raise SystemExit(f"no such switch: {text}")
    for m in where:
      setattr(m, name, val)


# ----------------------------------------------------------------------------------------------------------------- run
def run(d, n0, n1, panda=None, ripple=None, params=True, rain_w=0.0):
  """dict of per-frame columns of the frames n0..n1 of the archive columns d. ripple = (deg, phase in cycles, Hz);
  rain_w = the rain weight the car controller starts with (what an ended rain mode left)"""
  import opendbc.car.hyundai.carcontroller  # noqa: F401
  import replay_chain as chain
  rc = chain.rc
  n1 = min(n1, len(d["T"]))
  L = n1 - n0
  models = rebuild_models(d, n0, n1)
  held = {}
  T = np.asarray(d["T"], float)
  lpc = {k: np.asarray(d[c], float) for k, c in (("steerRatio", "lp_sr"), ("angleOffsetDeg", "lp_ao"), ("stiffnessFactor", "lp_stiff"),
                                                 ("roll", "lp_roll")) if c in d} if params else {}
  ex = {k: np.zeros(L, np.float32) for k in ("lane_p", "lane_i", "lane_e", "lane_f", "lane_w", "hand_gap")}
  ok = np.full(L, -1, np.int8)
  st = dict(j=0, rej=False)

  def vehicle(k):
    vp = held["s"].sm["vehicleParameters"]
    for name, c in lpc.items():
      x = float(c[k])
      if math.isfinite(x) and (name in ("angleOffsetDeg", "roll") or x > 0.1):
        setattr(vp, name, x)

  load0, route0 = rc.load_e184, rc.Route

  class Route(route0):
    def __init__(self, *_a, **_k):
      self.d, self.n = d, len(d["T"])
      self.series = {k for k, x in d.items() if np.ndim(x) and len(x) == self.n}
      self.cmd_col = "apply"
      self.mdps_col = ("mdps_ang2_hold" if "mdps_ang2_hold" in self.series and np.isfinite(d["mdps_ang2_hold"]).any()
                       else "mdps_ang_hold" if "mdps_ang_hold" in self.series else "mdps_ang")

    def inputs(self, k, gear):
      kw, wm, hod = super().inputs(k, gear)
      vehicle(k)
      if panda is not None:
        kw["tx_rejected"] = st["rej"]
      return kw, wm, hod

  def load1():
    e = load0()
    mk = e.mk_controls

    def make(*a, **k):
      r = mk(*a, **k); held["s"] = r[0]
      r[0]._lc_i = r[0]._lcb_ih = start_integral(d, n0)
      sc = r[1].Controls.state_control
      held["restore"] = (r[1].Controls, sc)
      if ripple is not None:
        amp, ph, hz = ripple

        def wrapped(s):
          CC, lg = sc(s)
          if CC.latActive:
            CC.actuators.steeringAngleDeg += amp * math.sin(2.0 * math.pi * (hz * float(T[n0 + st["j"]]) + ph))
          return CC, lg
        r[1].Controls.state_control = wrapped
      return r
    e.mk_controls = make
    # the message bytes are needed after the step: keep the car
    car0 = e.Car

    class Car(car0):
      def __init__(self):
        super().__init__(); held["car"] = self
        self.cc.rain_w = float(rain_w)
    e.Car = Car
    return e

  def trace(x, cc):
    j = st["j"]; s = held["s"]
    if panda is not None:
      wheel2 = x.get("mdps_angle_2")
      v = panda.verdict(x["v"], x["wheel"] if wheel2 is None else wheel2, held["car"].msgs)
      ok[j] = v; st["rej"] = v == 0
    for name, a in (("lane_p", "_lc_p"), ("lane_i", "_lc_i"), ("lane_e", "_lc_e"), ("lane_f", "_lc_f")):
      ex[name][j] = float(getattr(s, a, 0.0) or 0.0) * 1e5
    ex["lane_w"][j] = float(getattr(s, "_lc_wa", 1.0)); ex["hand_gap"][j] = float(getattr(s, "hand_gap_deg", 0.0) or 0.0)
    st["j"] = j + 1

  mz = "logged" if "mz_fast" in d and "mz_nb" in d and np.any(np.asarray(d["mz_fast"])[n0:n1] != 0) else "none"
  rc.load_e184, rc.Route = load1, Route
  try:
    o = chain.run("archive", win=f"{n0}:{n1}", mdps_zero=mz, models=models, replay_can_valid="can_valid" in d, trace=trace)
  finally:
    rc.load_e184, rc.Route = load0, route0
    if "restore" in held:
      held["restore"][0].state_control = held["restore"][1]
  seg = slice(n0, n1)
  a2 = np.asarray(d["mdps_ang2_hold"] if "mdps_ang2_hold" in d else d["ang"], np.float32)[seg]
  ang = np.asarray(d["ang"], np.float32)[seg]
  return dict(
    idx=o["idx"].astype(np.int64), bus=o["bus"], gain=np.where(o["bus_on"], o["gain"], 0.0).astype(np.float32), on=o["bus_on"],
    request=o["cmd"].astype(np.float32), driver_pressed=o["driver_pressed"], share=o["wh"], share_part=o["sh_wh"], share_inner=o["sh_in"],
    share_why=o["sh_why"], share_bus=o["sh_bus"], share_flags=o["sh_flags"], corner_add=o["add"], press_fade=o["fade"], **ex,
    msg_crc=o["ccrc"], state_hash=o["sth"], ctl_crc=o["crc"], panda=ok,
    # the recorded side of the frame, so that the comparisons need no archive
    v=np.asarray(d["v"], np.float32)[seg], ang=ang, ang2=np.where(np.isfinite(a2), a2, ang), tq=np.asarray(d["tq_s"], np.float32)[seg],
    flag=np.asarray(d["pressed"], bool)[seg], blink=(np.asarray(d["lb"], bool) | np.asarray(d["rb"], bool))[seg],
    lcs=np.asarray(d["lcs"], np.int8)[seg])
