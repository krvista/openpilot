"""Phase 166: open-loop replay of a route npz through the real CarController, the proof tool for 'bit-identical'.

The logged car / driver / controlsd signals of a drive (route_extract.py npz) go frame by frame through the real
hyundai CarController.create_canfd_msgs with the real packer (the e184 Car harness), for several configurations side by
side. Per frame and configuration it records
  crc   crc32 of every message sent (address, bus, bytes)
  sth   crc32 of the controller outputs that leave the process (STATE_FIELDS: what card.py copies to carStateSP and
        the reported angle). A change that no message shows (a latch that only moves a flag) shows here.
  dtu   step time (us)
and, against the reference configuration (--ref, default the first), the strict-frame ledger: on frames with the EPS
press flag, driver_pressed or raw |torque| >= 120 Nm not falling, is the message gain or gain x |bus angle - wheel|
larger than the reference's (a side whose LKAS_ALT is passive or absent has gain 0 and force 0, so a configuration that
steers where the reference does not counts as more). --full adds per-frame arrays (bus angle, message gain, flags, the
fed inputs; Phase 185: mf = the MZF_* bits, la / pt = the avoidance add and the pre-turn removal on the bus in 0.1 deg
steps, cut = one of these two steps holds the message gain down, lift = the Phase 184 climb back acted; Phase 198: lw =
the LSB_* bits, why the avoidance add on the bus is not the one requested; Phase 205: gst = the message gain at four
places of the chain, one byte each from the lowest (entering the post-steps, after the zero-offset and catch-up steps,
entering the two last steps, sent; gain / 0.004), gwy = the GC_* / HB_* bits, as card.py copies them to carStateSP;
gain_stages() splits gst; Phase 214: hlg = the hand confidence's record, one byte each from the lowest - confidence x 255,
the shadow gain / 0.004, |torque low-pass| / 4, the hold gain / 0.004 -, as card.py copies it; hand_stages() splits it). The summary
also gives the mean |bus angle - logged wire| per 60 s segment on frames active in both: how close the replay is to what
the car sent (not a pass / fail number: the tree replayed is not the build that drove). Phase 178: with an archive of
route_extract v19 the reference is the 0x110 each step really sent (tx_step_angle / tx_step_gain / tx_step_active), not the
'wire' / 'gain' interpolated at carState times, and the summary adds the exact shares (bus angle on the same 0.1 deg
step, gain on the same 0.004 step); wire_ref says which reference was used.

--cmd     the command fed to the car step: 'apply' (default, carControl interpolated at carState times, every archive) or
          'used' (route_extract v19 cc_used: the last carControl before the step, the one the car controller used).

--mdps    'auto' uses held bus-1 STEERING_ANGLE_2 and the peak CAN step (v22), falling back to held STEERING_ANGLE
          (v21), then interpolated mdps_ang. 'hold' requires held data. 'interp' and 'head@interp' keep the old
          interpolated angle and derive steps from it. The offset learner uses the selected angle.
          v22 also feeds carState.vEgoRaw (m/s) and the held 0xCB angle for every configuration.

What the car controller gets besides the command:
  --feed   CarControlSP.pressFadeDeg / cornerAhead / cornerAheadAddDeg as logged, and laneAvoidWithheldDeg (Phase 183;
           column cc_avoid_wh, route_extract v20 - an archive or sidecar without it does not feed that field, the stream
           of the earlier replays): 'auto' (default) = the npz's own cc_* columns (route_extract v18; none in an older
           npz -> not fed, which is the stream of the earlier scratch replays), a ccsp_sidecar.py file, or 'none'.
  --slip   CarControlSP.slipHoldSide: 'guard' (default) = the controlsd slip guard run offline on the npz, 'logged' (the
           feed's cc_slip) or 'none'.
  --mdps-zero  CarState.mdps_zero_fast: 'none' (default), 'learn' = the Phase 155 learner run offline over the whole
           drive from its first frame, 'logged' = the recorded mz_fast and mz_nb, a number (deg) or a .npy of the
           target per frame.
Configurations: NAME[@opt,...][:SWITCH=value;...] - CarControllerParams switches for that configuration only; options
nofeed (no --feed fields), nomz (no --mdps-zero), dry (no wiper input), interp (--mdps interp for this one). Names starting with 'dry' / 'plain' imply dry /
nofeed. Without one: 'head'.
--win a:b,c:d replays frame ranges (a fresh controller per window; the first 500 frames of a window that does not start
the drive are flagged warm), --win feed the ranges the feed covers. --census OUT.json records the executed lines of
carcontroller.py (--lines a-b,... prints the counts for ranges).

  PYTHONPATH=.:opendbc_repo python tools/i6nv3_bench/replay_cc.py ROUTE.npz OUT.npz [CFG ...] [options]
  PYTHONPATH=.:opendbc_repo python tools/i6nv3_bench/replay_cc.py --cmp A.npz B.npz      (exit 1 on any difference)

Run it from the root of the tree to replay: the controller comes from the working directory, so the same file run
from another worktree's root replays that tree (compare the two outputs with --cmp)."""
import argparse
import ast
import importlib.util
import json
import math
import os
import struct
import sys
import time
import zlib

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
WARM = 500           # frames flagged as warm-up at the start of a window
STRICT_NM = 120.0    # raw |torque| of a strict hand frame (values.py FAST_RETURN_NM), rising or steady
LKAS_ALT = 0x110
STATE_FIELDS = ("steer_debug_flags", "guard_flags", "hand_flags", "gw_flags", "lat_passive_reason", "lat_passive_indicated",
                "tx_angle_last", "rain_w", "rain_active", "mdps_zero_bus_deg", "mdps_zero_flags", "mdps_zero_comp_on")
LEDGER = ("both_act", "act_diff", "g_gt", "f_gt", "e_gt", "side")


def load_e184():
  spec = importlib.util.spec_from_file_location("e184_solo_identity", os.path.join(HERE, "probes", "qa", "e184_solo_identity.py"))
  e = importlib.util.module_from_spec(spec)
  spec.loader.exec_module(e)
  return e


def msg_crc(msgs):
  h = 0
  for m in msgs:
    h = zlib.crc32(b"%d,%d:" % (int(m[0]), int(m[2])) + bytes(m[1]), h)
  return h


def lkas_alt(msgs):
  """(active, bus angle deg, ACI gain) of the LKAS_ALT in msgs, decoded from its bytes; (False, nan, 0.0) without one."""
  for m in msgs:
    if int(m[0]) == LKAS_ALT:
      dd = bytes(m[1])
      raw = ((dd[10] >> 2) | (dd[11] << 6)) & 0x3FFF
      return ((dd[9] >> 4) & 0x3) == 2, (raw - 0x4000 if raw & 0x2000 else raw) * 0.1, dd[12] * 0.004
  return False, math.nan, 0.0


def state_out(cc):
  """STATE_FIELDS of a controller (fields a tree does not have read 0)."""
  bus, on = getattr(cc, "mdps_zero_bus_deg", None), getattr(cc, "mdps_zero_comp_on", None)
  return (int(cc.steer_debug_flags), int(getattr(cc, "guard_flags", 0)), int(getattr(cc, "hand_flags", 0)), int(cc.gw_flags),
          int(getattr(cc, "lat_passive_reason", 0)), bool(cc.lat_passive_indicated), float(cc.tx_angle_last),
          float(getattr(cc, "rain_w", 0.0) or 0.0), bool(getattr(cc, "rain_active", False)),
          float(bus()) if callable(bus) else 0.0, int(getattr(cc, "mdps_zero_flags", 0)), bool(on()) if callable(on) else False)


def gain_stages(gst):
  """Phase 205: the four gains (own, shift, last, sent) of a gst array, each as a float array of its shape."""
  g = np.asarray(gst, np.uint32)
  return tuple(((g >> (8 * i)) & 0xFF) * 0.004 for i in range(4))


def hand_stages(hlg):
  """Phase 214: (confidence 0-1, shadow gain, |torque low-pass| in Nm, hold gain) of an hlg array, float arrays of its shape."""
  h = np.asarray(hlg, np.uint32)
  return (h & 0xFF) / 255.0, ((h >> 8) & 0xFF) * 0.004, ((h >> 16) & 0xFF) * 4.0, ((h >> 24) & 0xFF) * 0.004


def state_hash(cc):
  """crc32 of state_out (floats by their bytes: -0.0 differs from 0.0, NaN equals NaN)."""
  return zlib.crc32(struct.pack("<5q?dd?dq?", *state_out(cc)))


def new_ledger():
  return {f"{s}{k}": 0 for s in ("", "strict_") for k in LEDGER} | {"max_g": 0.0, "max_f": 0.0, "strict_max_g": 0.0, "strict_max_f": 0.0}


def ledger_add(c, strict, ia, ibus, ig, ra, rbus, rg, wheel):
  """One frame of a configuration (active, bus angle, gain) against the reference's into its ledger c. A passive side has
  no authority (gain 0, force 0): active where the reference is passive counts in g_gt / f_gt."""
  ig, rg = (ig if ia else 0.0), (rg if ra else 0.0)
  ei, er = (abs(ibus - wheel) if ia else 0.0), (abs(rbus - wheel) if ra else 0.0)
  for s in (("", "strict_") if strict else ("",)):
    c[s + "act_diff"] += ia != ra
    if ia or ra:
      c[s + "g_gt"] += ig > rg + 1e-6; c[s + "f_gt"] += ig * ei > rg * er + 1e-6
      c[s + "max_g"] = max(c[s + "max_g"], ig - rg); c[s + "max_f"] = max(c[s + "max_f"], ig * ei - rg * er)
    if ia and ra:
      c[s + "both_act"] += 1
      c[s + "e_gt"] += ei > er + 0.05; c[s + "side"] += (ibus - wheel) * (rbus - wheel) < 0.0


class Route:
  """A route npz and the per-frame inputs of the car step (as e184 cc_route, plus wiper, HOD and the reject echo)."""

  def __init__(self, path, cmd="apply", mdps="auto"):
    self.d = d = dict(np.load(path, allow_pickle=True))
    self.n = n = len(d["T"])
    self.series = {k for k, v in d.items() if np.ndim(v) and len(v) == n}
    self.cmd_col = {"apply": "apply", "used": "cc_used"}.get(cmd)
    if self.cmd_col is None:
      raise SystemExit(f"--cmd {cmd}: 'apply' or 'used'")
    if mdps not in ("auto", "hold", "interp"):
      raise SystemExit(f"--mdps {mdps}: 'auto', 'hold' or 'interp'")
    self.mdps_col = "mdps_ang"
    if mdps != "interp":
      if "mdps_ang2_hold" in self.series and np.isfinite(d["mdps_ang2_hold"]).any():
        self.mdps_col = "mdps_ang2_hold"
      elif "mdps_ang_hold" in self.series:
        self.mdps_col = "mdps_ang_hold"
      elif mdps == "hold":
        raise SystemExit("--mdps hold: the npz has no mdps_ang_hold or mdps_ang2_hold")
    if self.cmd_col not in self.series:
      raise SystemExit(f"--cmd {cmd}: the npz has no {self.cmd_col} (route_extract v19)")

  def get(self, name, k, default=None):
    return self.d[name][k] if name in self.series else default

  def inputs(self, k, gear):
    """(Car.step keyword arguments, wiper lever mode, HOD state) of frame k."""
    d, g = self.d, self.get
    fin = lambda x: x is not None and math.isfinite(x)  # noqa: E731
    lfa, req, lvl, md, ld = g("lfa_sym", k), g("cb_req_hold" if "cb_req_hold" in self.series else "cb_req", k), g("cb_lvl2", k), g(self.mdps_col, k), g("lead_d", k)
    lane_min = float(d["lane_min"][k])
    wip = g("wiper", k, -1.0)
    kw = dict(v=float(d["v"][k]) / 3.6, tq=float(d["tq_s"][k]), wheel=float(d["ang"][k]), cmd=float(d[self.cmd_col][k]),
              lat_active=bool(d["lat"][k]), pressed=bool(d["pressed"][k]), blinker=bool(d["lb"][k]),
              blinker_right=bool(d["rb"][k]), a_ego=float(d["a_ego"][k]), gas=bool(d["gas"][k]),
              lane_prob_min=lane_min if fin(lane_min) else 0.0, bs_l=bool(d["bsl"][k]), bs_r=bool(d["bsr"][k]),
              wheel_rate=float(d["rate"][k]), lfa_state=int(lfa) if fin(lfa) else -1,
              gw_req_angle=float(req) if fin(req) else None, gw_req_lvl2=int(lvl) if fin(lvl) else 0,
              mads=bool(g("mads_enabled", k, False)), cruise_enabled=bool(g("cruise", k, False)),
              cruise_available=bool(g("cruise_avail", k, True)), gear=gear.get(int(g("gear", k, 2)), "drive"),
              lat_granted=bool(g("lat_granted", k, True)), gps_fix_seen=bool(g("gps_seen", k, 1)),
              lead_dist=(float(ld) if (bool(g("lead", k, False)) and fin(ld)) else None),
              mdps_angle_2=float(md) if fin(md) else None, tx_rejected=bool(g("tx_reject", k, 0)),
              cc_lc_active=bool(g("lcs", k, 0) == 2), wiper=(fin(wip) and wip > 0), wiper_stale=(not (fin(wip) and wip >= 0)))
    if fin(g("v_raw", k)):
      kw["v_raw"] = float(d["v_raw"][k])
    step = g("mdps_step_can", k)
    if self.mdps_col == "mdps_ang2_hold" and fin(step) and step >= 0:
      kw["mdps_step_can"] = int(step)
    b18 = g("wiper_b18", k)
    wm = int(b18) & 3 if (b18 is not None and b18 >= 0) else (int(wip) if wip >= 0 else 0)
    hod = g("hod", k, -1)
    return kw, wm, (int(hod) if fin(hod) else -1)


def learn_mdps_zero(R):
  """CarState.mdps_zero_fast per frame: carstate.py's MdpsZeroFast call (Phase 155) over the whole drive."""
  from opendbc.car.hyundai.interface import CarInterface
  from opendbc.car.hyundai.mdps_zero import MdpsZeroFast
  d = R.d
  for k in (R.mdps_col, "mdps_active"):
    if k not in R.series:
      raise SystemExit(f"--mdps-zero learn: the npz has no {k}")
  CP = CarInterface.get_non_essential_params("HYUNDAI_IONIQ_6_N")
  sr, wb = float(CP.steerRatio), float(CP.wheelbase)
  col = lambda k: d[k].astype(float).tolist()  # noqa: E731
  s2, ang, rate, tq, ae = col(R.mdps_col), col("ang"), col("rate"), col("tq_s"), col("a_ego")
  v = (d["v"].astype(float) / 3.6).tolist()
  mt = col("tq_eps" if "tq_eps" in R.series else "mdps_tq")
  pr = d["pressed"].astype(bool).tolist()
  act = (d["mdps_active"].astype(float) == 2).tolist()
  hod = d["hod"].astype(int).tolist() if "hod" in R.series else [-1] * R.n
  est = MdpsZeroFast()
  return [tuple(est.update(s2[k], ang[k], rate[k], tq[k], pr[k], hod[k], v[k], ae[k], mt[k], act[k], sr, wb)) for k in range(R.n)]


def mdps_zero_source(R, src):
  if src in (None, "", "none"):
    return None
  if src == "logged":
    if not {"mz_fast", "mz_nb"} <= R.series:
      raise SystemExit("--mdps-zero logged requires mz_fast and mz_nb")
    return [(float(x), float(x), int(nb)) for x, nb in zip(R.d["mz_fast"], R.d["mz_nb"], strict=True)]
  if src == "learn":
    return learn_mdps_zero(R)
  if src.endswith(".npy"):
    c = np.load(src).astype(float)
    if len(c) != R.n:
      raise SystemExit(f"{src}: {len(c)} frames, the route has {R.n}")
    return [(x, x, 0) for x in c.tolist()]
  c = float(src)
  return [(c, c, 0)] * R.n


def load_feed(R, feed):
  """dict of cc_fade / cc_corner / cc_corner_add / cc_slip / cc_ok per frame, or None (not fed). cc_avoid_wh only when
  the source has it (route_extract v20), cc_af_pct from v29, cc_hand_gap from v30."""
  if feed in (None, "", "none"):
    return None
  src = R.d if feed == "auto" else dict(np.load(feed))
  if "cc_fade" not in src:
    if feed == "auto":
      return None
    raise SystemExit(f"{feed}: no cc_fade (not a ccsp_sidecar.py file)")
  out = {}
  optional = tuple(k for k in ("cc_avoid_wh", "cc_af_pct", "cc_hand_gap") if k in src)
  for k in ("cc_fade", "cc_corner", "cc_corner_add", "cc_slip") + optional:
    out[k] = np.asarray(src[k], float)
    if len(out[k]) != R.n:
      raise SystemExit(f"feed {k}: {len(out[k])} frames, the route has {R.n}")
  out["cc_ok"] = np.asarray(src["cc_ok"], bool) if "cc_ok" in src else np.ones(R.n, bool)
  return out


def parse_cfg(text, P):
  head, _, ov = text.partition(":")
  name, _, opts = head.partition("@")
  opts = set(filter(None, opts.split(",")))
  if opts - {"nofeed", "nomz", "dry", "interp"}:
    raise SystemExit(f"{text}: unknown option {sorted(opts - {'nofeed', 'nomz', 'dry', 'interp'})}")
  kv = {}
  for x in filter(None, ov.split(";")):
    k, _, v = x.partition("=")
    if not hasattr(P, k):
      raise SystemExit(f"no such switch {k}")
    kv[k] = ast.literal_eval(v)
  return dict(name=name, kv=kv, dry="dry" in opts or name.startswith("dry"),
              feed="nofeed" not in opts and not name.startswith("plain"), mz="nomz" not in opts, interp="interp" in opts)


def parse_wins(text, n, feed):
  if text in (None, "", "full"):
    return [(0, n)]
  if text == "feed":
    if feed is None:
      raise SystemExit("--win feed needs a feed")
    e = np.flatnonzero(np.diff(np.r_[0, feed["cc_ok"].astype(np.int8), 0]))
    return [(int(a), int(b)) for a, b in e.reshape(-1, 2)]
  wins = []
  for w in text.split(","):
    a, _, b = w.partition(":")
    a, b = max(int(a), 0), min(int(b), n)
    if b > a:
      wins.append((a, b))
  return wins


class Census:
  """Executed lines of one source file (sys.settrace; several times slower - use it on windows)."""

  def __init__(self, code):
    self.fn, self.lines = code.co_filename, set()

  def _line(self, frame, event, arg):
    if event == "line":
      self.lines.add(frame.f_lineno)
    return self._line

  def _call(self, frame, event, arg):
    return self._line if frame.f_code.co_filename == self.fn else None

  def __enter__(self):
    sys.settrace(self._call)
    return self

  def __exit__(self, *a):
    sys.settrace(None)


def wire_reference(R):
  """(angle, gain, active) per frame of what the car sent: the v19 step values when the archive has them, else the
  interpolated 'wire' / 'gain' / 'tx_active'; plus the name of the reference ('tx_step', 'logged' or None)."""
  d = R.d
  if {"tx_step_angle", "tx_step_gain", "tx_step_active"} <= R.series:
    return d["tx_step_angle"], d["tx_step_gain"], d["tx_step_active"], "tx_step"
  if {"wire", "tx_active"} <= R.series:
    return d["wire"], (d["gain"] if "gain" in R.series else np.full(R.n, np.nan)), d["tx_active"], "logged"
  return None, None, None, None


def run(route_npz, cfg_text=("head",), win=None, feed="auto", slip="guard", mdps_zero="none", ref=None, full=False,
        census=False, cmd="apply", mdps="auto"):
  """Replay; returns the dict that main() saves (arrays over the replayed frames idx, plus summ = JSON summary)."""
  e = load_e184()
  import opendbc.car.hyundai.carcontroller as ccmod
  from opendbc.car.hyundai.values import CarControllerParams as P
  R = Route(route_npz, cmd, mdps)
  d, n = R.d, R.n
  cfgs = [parse_cfg(c, P) for c in cfg_text]
  names = [c["name"] for c in cfgs]
  m = len(cfgs)
  if ref and ref not in names:
    raise SystemExit(f"--ref {ref}: no such configuration")
  iref = names.index(ref) if ref else 0
  base = {k: getattr(P, k) for c in cfgs for k in c["kv"]}
  fd = load_feed(R, feed)
  mz = mdps_zero_source(R, mdps_zero)
  wins = parse_wins(win, n, fd)
  idx = np.concatenate([np.arange(a, b) for a, b in wins]) if wins else np.zeros(0, np.int64)
  L = len(idx)
  warm = np.zeros(L, np.int8)
  j = 0
  for a, b in wins:
    if a:
      warm[j:j + min(WARM, b - a)] = 1
    j += b - a
  if slip == "logged" and fd is None:
    raise SystemExit("--slip logged needs a feed")
  use_guard = slip == "guard"
  if use_guard:
    from openpilot.selfdrive.controls.lib.rain_guard import RainSlipGuard
  crc = np.zeros((m, L), np.uint32); sth = np.zeros((m, L), np.uint32); dtu = np.zeros((m, L), np.uint16)
  hold = np.zeros(L, np.int8); strict_a = np.zeros(L, np.int8)
  A = {}
  if full:
    A = {k: np.zeros((m, L), t) for k, t in (("sw", np.float32), ("sg", np.float32), ("act", np.int8), ("wn", np.float32),
         ("tx", np.float32), ("rw", np.float32), ("sf", np.int64), ("gf", np.int16), ("hf", np.int8), ("gw", np.int16),
         ("lpr", np.int16), ("lpi", np.int8), ("dp", np.int8), ("ff", np.int8), ("hon", np.int8), ("mk", np.int16),
         ("mf", np.int16), ("la", np.int16), ("pt", np.int16), ("cut", np.int8), ("lift", np.int8), ("lw", np.int16),
         ("gst", np.uint32), ("gwy", np.uint16), ("hlg", np.uint32))}
  led = [new_ledger() for _ in cfgs]
  werr = [{} for _ in cfgs]   # per 60 s segment of the drive: [sum |bus angle - logged wire|, frames], both active
  wex = np.zeros((m, 3), np.int64)   # frames (both active) with the bus angle / the gain on the logged step
  logged_wire, logged_gain, logged_act, wire_ref = wire_reference(R)
  # Count a lost active frame as a mismatch, even though it is absent from the both-active error metrics.
  logged_active = int(np.count_nonzero(logged_act[idx] == 2)) if logged_act is not None else 0
  tq_s, ang, pressed, T = d["tq_s"], d["ang"], d["pressed"], d["T"]
  cen = Census(ccmod.CarController.create_canfd_msgs.__code__) if census else None
  if cen:
    cen.__enter__()
  t0 = time.monotonic()
  j = 0
  try:
    for (a, b) in wins:
      cars = [e.Car() for _ in cfgs]
      guard = RainSlipGuard() if use_guard else None
      for k in range(a, b):
        kw, wm, hod = R.inputs(k, e.GEAR)
        side = 0
        if guard is not None:
          y, yv = R.get("yaw", k, math.nan), R.get("yaw_valid", k, -1)
          side = guard.update(kw["v"], float(R.get("k_meas", k, math.nan)), math.radians(float(y)) if math.isfinite(y) else math.nan,
                              bool(yv == 1), float(R.get("k_ctrl", k, math.nan)), kw["pressed"], int(R.get("lcs", k, 0) or 0) != 0,
                              kw["lat_active"])
        elif slip == "logged":
          side = int(fd["cc_slip"][k])
        hold[j] = side
        out = []
        for i, c in enumerate(cfgs):
          for kk, vv in base.items():
            setattr(P, kk, c["kv"].get(kk, vv))
          car = cars[i]
          x = dict(kw, wiper=False, wiper_stale=False, wiper_mode=0) if c["dry"] else dict(kw, wiper_mode=wm)
          if fd is not None and c["feed"]:   # frames the feed does not cover read 0
            x.update(press_fade_deg=fd["cc_fade"][k], corner_ahead=fd["cc_corner"][k], corner_ahead_add_deg=fd["cc_corner_add"][k])
            if "cc_avoid_wh" in fd:
              x["lane_avoid_withheld_deg"] = fd["cc_avoid_wh"][k]   # Phase 185 (route_extract v20)
            if "cc_af_pct" in fd:
              x["lane_avoid_first"] = fd["cc_af_pct"][k]
            if "cc_hand_gap" in fd:
              x["hand_gap_cdeg"] = fd["cc_hand_gap"][k]
          if mz is not None and c["mz"]:
            x["mdps_zero_fast"] = mz[k]
          if c["interp"] and R.mdps_col != "mdps_ang":
            md = R.get("mdps_ang", k)
            x.pop("mdps_step_can", None)
            x["mdps_angle_2"] = float(md) if (md is not None and math.isfinite(md)) else None
          t1 = time.perf_counter()
          car.step(slip_hold_side=side, hod_state=hod, **x)
          dtu[i, j] = min(int((time.perf_counter() - t1) * 1e6), 65535)
          cc = car.cc
          crc[i, j] = msg_crc(car.msgs); sth[i, j] = state_hash(cc)
          act, bus, gain = lkas_alt(car.msgs)
          out.append((act, bus, gain if act else 0.0, cc))
          if full:
            A["sw"][i, j] = bus; A["sg"][i, j] = gain; A["act"][i, j] = act; A["wn"][i, j] = getattr(cc, "wire_sent_last", cc.tx_angle_last)
            A["tx"][i, j] = cc.tx_angle_last; A["rw"][i, j] = getattr(cc, "rain_w", 0.0); A["sf"][i, j] = cc.steer_debug_flags
            A["gf"][i, j] = getattr(cc, "guard_flags", 0); A["hf"][i, j] = getattr(cc, "hand_flags", 0); A["gw"][i, j] = cc.gw_flags
            A["lpr"][i, j] = getattr(cc, "lat_passive_reason", 0); A["lpi"][i, j] = cc.lat_passive_indicated
            A["dp"][i, j] = cc.driver_pressed; A["ff"][i, j] = getattr(cc, "fr_falling", False)
            A["hon"][i, j] = getattr(cc, "hcf_on", False); A["mk"][i, j] = getattr(cc, "mzc_bus_c", 0)
            A["mf"][i, j] = getattr(cc, "mdps_zero_flags", 0); A["la"][i, j] = getattr(cc, "la_q", 0); A["pt"][i, j] = getattr(cc, "pto_c", 0)
            A["cut"][i, j] = bool(getattr(cc, "pto_lag", False)) or getattr(cc, "la_gain_cap", None) is not None
            A["lift"][i, j] = getattr(cc, "pcr_lifted", False)
            A["lw"][i, j] = getattr(cc, "la_why", 0)   # Phase 198 (log only; 0 in a tree without it)
            A["gst"][i, j], A["gwy"][i, j] = getattr(cc, "gain_log", (0, 0))   # Phase 205 (log only; 0 in a tree without it)
            A["hlg"][i, j] = (getattr(cc, "hand_log", None) or (0,) * 7)[6]   # Phase 214 (log only; 0 in a tree without it or with its kill)
          if act and logged_wire is not None and logged_act[k] == 2:
            w = werr[i].setdefault(int(T[k] // 60), [0.0, 0])
            w[0] += abs(bus - float(logged_wire[k])); w[1] += 1
            angle_ok, gain_ok = abs(bus - float(logged_wire[k])) < 0.05, abs(gain - float(logged_gain[k])) < 0.002
            wex[i, 0] += angle_ok
            wex[i, 1] += gain_ok
            wex[i, 2] += angle_ok and gain_ok
        for kk, vv in base.items():
          setattr(P, kk, vv)
        # strict-frame ledger against the reference configuration
        ra, rbus, rg, rcc = out[iref]
        wh, tqa = float(ang[k]), abs(float(tq_s[k]))
        for i, (ia, ibus, ig, icc) in enumerate(out):
          strict = (bool(pressed[k]) or bool(icc.driver_pressed) or bool(rcc.driver_pressed)
                    or (tqa >= STRICT_NM and not (getattr(icc, "fr_falling", False) and getattr(rcc, "fr_falling", False))))
          if i == iref:
            strict_a[j] = strict
            continue
          ledger_add(led[i], strict, ia, ibus, ig, ra, rbus, rg, wh)
        j += 1
  finally:
    if cen:
      cen.__exit__()
    for kk, vv in base.items():
      setattr(P, kk, vv)
  for c in led:
    for k, v in c.items():
      c[k] = float(v) if isinstance(v, float) else int(v)
  act_fr = int(np.sum(d["lat"][idx] > 0)) if L else 0
  summ = dict(route=os.path.basename(route_npz), carcontroller=os.path.abspath(ccmod.__file__), frames=L, lat_frames=act_fr,
              windows=wins, names=names, ref=names[iref],
              feed=("none" if fd is None else feed), feed_frames=int(fd["cc_ok"][idx].sum()) if fd is not None else 0,
              slip=slip, mdps_zero=str(mdps_zero), strict_frames=int(strict_a.sum()), seconds=round(time.monotonic() - t0, 1),
              cmd=R.cmd_col, wire_ref=wire_ref, mdps=R.mdps_col, logged_active=logged_active,
              raw_speed="v_raw" in R.series, held_gateway="cb_req_hold" in R.series,
              cfg={c["name"]: dict(kv={k: repr(v) for k, v in c["kv"].items()}, dry=c["dry"], feed=c["feed"], mz=c["mz"],
                                   mdps=("mdps_ang" if c["interp"] else R.mdps_col),
                                   crc_ne_ref=int((crc[i] != crc[iref]).sum()), state_ne_ref=int((sth[i] != sth[iref]).sum()),
                                   ledger=led[i] if i != iref else None, step_us_mean=round(float(dtu[i].mean()), 1) if L else 0.0,
                                   step_us_p99=float(np.percentile(dtu[i], 99)) if L else 0.0,
                                   active_exact_n=int(wex[i, 2]),
                                   active_exact_pct=round(100.0 * wex[i, 2] / logged_active, 3) if logged_active else None,
                                   wire_err_n=sum(w[1] for w in werr[i].values()),
                                   wire_err_deg=(round(sum(w[0] for w in werr[i].values()) / sum(w[1] for w in werr[i].values()), 4)
                                                 if werr[i] else None),
                                   wire_err_seg={sg: [round(w[0] / w[1], 4), w[1]] for sg, w in sorted(werr[i].items())},
                                   wire_exact_pct=(round(100.0 * wex[i, 0] / max(1, sum(w[1] for w in werr[i].values())), 2)
                                                   if werr[i] else None),
                                   gain_exact_pct=(round(100.0 * wex[i, 1] / max(1, sum(w[1] for w in werr[i].values())), 2)
                                                   if werr[i] else None))
                   for i, c in enumerate(cfgs)})
  res = dict(names=np.array(names), idx=idx, warm=warm, crc=crc, sth=sth, dtu=dtu, hold=hold, strict=strict_a, **A)
  if full:
    res.update(wheel=np.asarray(ang[idx], np.float32), tq=np.asarray(tq_s[idx], np.float32),
               cmd=np.asarray(d[R.cmd_col][idx], np.float32))
    if fd is not None:
      res.update({k: np.asarray(fd[k][idx], np.float32) for k in ("cc_fade", "cc_corner", "cc_corner_add", "cc_avoid_wh", "cc_af_pct", "cc_hand_gap") if k in fd},
                 cc_ok=fd["cc_ok"][idx])
    if mz is not None:
      res["mz_c"] = np.array([mz[k][0] for k in idx], np.float32)
  if cen:
    summ["census_file"] = cen.fn
    res["census"] = np.array(sorted(cen.lines), np.int32)
  res["summ"] = np.array(json.dumps(summ))
  return res


def settings(f):
  """What an output was made with (route, feed, slip, MDPS offset, tree), from its summary; {} for another tool's output."""
  try:
    s = json.loads(str(f["summ"]))
  except (KeyError, ValueError):
    return {}
  if not isinstance(s, dict):
    return {}
  out = {k: s[k] for k in ("route", "feed", "feed_frames", "slip", "mdps_zero", "carcontroller", "cmd", "wire_ref", "mdps") if k in s}
  if isinstance(s.get("cfg"), dict):   # per configuration: fed / offset / dry and its switches
    out["cfg"] = {n: {k: c[k] for k in ("feed", "mz", "dry", "kv") if k in c} for n, c in s["cfg"].items() if isinstance(c, dict)}
  return out


def compare(pa, pb):
  """Per-frame comparison of two outputs (configurations paired by name, else by position). Returns (rows, equal).
  equal = no message CRC difference and, when both outputs carry it, no state hash difference (a row whose
  state_mismatch is None compared messages only, which is not a bit-identity proof)."""
  a, b = np.load(pa, allow_pickle=True), np.load(pb, allow_pickle=True)
  na, nb = [str(x) for x in a["names"]], [str(x) for x in b["names"]]
  pairs = [(n_, na.index(n_), nb.index(n_)) for n_ in na if n_ in nb] or [(f"{x}|{y}", i, i) for i, (x, y) in enumerate(zip(na, nb, strict=False))]
  ia = a["idx"] if "idx" in a.files else np.arange(a["crc"].shape[1])
  ib = b["idx"] if "idx" in b.files else np.arange(b["crc"].shape[1])
  if len(ia) != len(ib) or (ia != ib).any():
    raise SystemExit(f"different frames: {len(ia)} vs {len(ib)}")
  ra, rb = settings(a).get("route"), settings(b).get("route")
  if ra and rb and ra != rb:
    raise SystemExit(f"different routes: {ra} vs {rb}")
  rows, equal = [], True
  for name, i, j in pairs:
    dc = a["crc"][i] != b["crc"][j]
    row = dict(config=name, frames=int(len(ia)), crc_mismatch=int(dc.sum()), first_crc=int(ia[np.argmax(dc)]) if dc.any() else None)
    if "sth" in a.files and "sth" in b.files:
      ds = a["sth"][i] != b["sth"][j]
      row.update(state_mismatch=int(ds.sum()), first_state=int(ia[np.argmax(ds)]) if ds.any() else None)
      equal = equal and not ds.any()
    else:
      row.update(state_mismatch=None)   # an output without the state hash (an earlier scratch replay): messages only
    if all(k in f.files for f in (a, b) for k in ("sw", "sg", "act", "wheel", "strict")):   # B against A on strict frames
      st = (a["strict"] > 0) | (b["strict"] > 0)
      aa, ab = a["act"][i] > 0, b["act"][j] > 0   # a passive side has no authority: gain 0, force 0
      ga, gb = np.where(aa, a["sg"][i], 0.0).astype(float), np.where(ab, b["sg"][j], 0.0).astype(float)
      fa = np.where(aa, ga * np.abs(np.where(aa, a["sw"][i], 0.0) - a["wheel"]), 0.0)
      fb = np.where(ab, gb * np.abs(np.where(ab, b["sw"][j], 0.0) - b["wheel"]), 0.0)
      row.update(strict_frames=int(st.sum()), strict_act_diff=int((st & (aa != ab)).sum()),
                 strict_gain_gt=int((st & (gb > ga + 1e-6)).sum()), strict_force_gt=int((st & (fb > fa + 1e-6)).sum()))
    equal = equal and not dc.any()
    rows.append(row)
  return rows, equal


def main():
  ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
  ap.add_argument("route", nargs="?"); ap.add_argument("out", nargs="?"); ap.add_argument("cfg", nargs="*")
  ap.add_argument("--cmp", nargs=2, metavar=("A", "B"))
  ap.add_argument("--feed", default=os.environ.get("FEED", "auto")); ap.add_argument("--slip", default="guard", choices=("guard", "logged", "none"))
  ap.add_argument("--mdps-zero", default="none"); ap.add_argument("--win", default="full"); ap.add_argument("--ref", default=None)
  ap.add_argument("--full", action="store_true"); ap.add_argument("--census", default=None); ap.add_argument("--lines", default="")
  ap.add_argument("--cmd", default="apply", choices=("apply", "used"))
  ap.add_argument("--mdps", default="auto", choices=("auto", "hold", "interp"))
  a = ap.parse_args()
  if a.cmp:
    rows, equal = compare(*a.cmp)
    for tag, path in zip("AB", a.cmp, strict=True):
      print(f"{tag}: {json.dumps(settings(np.load(path, allow_pickle=True)))}")
    for r in rows:
      print(json.dumps(r))
    print(("EQUAL" + (" (message CRC only: no state hash in one output)" if any(r["state_mismatch"] is None for r in rows) else ""))
          if equal else "DIFFERENT")
    raise SystemExit(0 if equal else 1)
  if not a.route or not a.out:
    ap.error("ROUTE.npz OUT.npz needed")
  res = run(a.route, a.cfg or ("head",), win=a.win, feed=a.feed, slip=a.slip, mdps_zero=a.mdps_zero, ref=a.ref, full=a.full,
            census=bool(a.census), cmd=a.cmd, mdps=a.mdps)
  np.savez_compressed(a.out, **res)
  s = json.loads(str(res["summ"]))
  print(f"{s['route']}: {s['frames']} frames ({s['lat_frames']} lateral, {s['strict_frames']} strict), feed {s['feed']} "
        f"({s['feed_frames']} fed), slip {s['slip']}, mdps-zero {s['mdps_zero']}, command {s['cmd']}, MDPS angle {s['mdps']}, wire reference "
        f"{s['wire_ref']}, {s['seconds']} s; {s['carcontroller']}")
  for nm, c in s["cfg"].items():
    print(f"  {nm}: crc != ref {c['crc_ne_ref']}, state != ref {c['state_ne_ref']}, step {c['step_us_mean']} us (p99 {c['step_us_p99']:.0f}), "
          f"wire error vs logged {c['wire_err_deg']} deg (n {c['wire_err_n']}, exact angle {c['wire_exact_pct']} %, gain "
          f"{c['gain_exact_pct']} %)" + (f", ledger {json.dumps(c['ledger'])}" if c["ledger"] else ""))
    if 0 < len(c["wire_err_seg"]) <= 8:
      print("    wire error per segment: " + ", ".join(f"{sg}: {w[0]} (n {w[1]})" for sg, w in c["wire_err_seg"].items()))
  if a.census:
    lines = [int(x) for x in res["census"]]
    json.dump(dict(file=s["census_file"], lines=lines), open(a.census, "w"))
    for r in filter(None, a.lines.split(",")):
      lo, _, hi = r.partition("-")
      print(f"  census {r}: {sum(int(lo) <= x <= int(hi) for x in lines)} lines executed")


if __name__ == "__main__":
  main()
