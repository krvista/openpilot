#!/usr/bin/env python3
"""Driving-model A/B comparison over extracted routes (route_extract.py npz, t186).

Groups routes by the driving model (route_extract v13 field model_name: the ModelManager_ActiveBundle short name;
'default(X)' = the build's built-in DEFAULT_MODEL X, read read-only with git show from the route's commit in the h2 tree
(MODEL_AB_TREE), 'default@<commit>' when that cannot be resolved; '' unknown -> 'unknown'), or by explicit --a / --b lists,
and compares the two models on the same definitions as the t183 outside-excursion census (z/t183/an/cen183.py, report §157
/ §160).

Model identity checks (v13 npz): a 'param' bundle whose minimumSelectorVersion (model_min_sel) differs from the build's
REQUIRED_JSON_VERSION at the route's commit (18 at 06e4bce73) is rejected by helpers._parse_active_bundle and the device runs
the built-in default: such a route is relabelled default(...) with a warning. Caveat (not checkable from the log): with a USB
GPU present the device runs the ModelManager_ActiveBundleUSBGPU slot (model_usbgpu), not model_name; routes with a USBGPU
bundle are flagged. A route whose initData list ('models') holds more than one model (a reboot after a model change) is
skipped unless it is --tag'ed: split it or tag it. Input files: only <8 hex>.npz basenames are read (000000cc.v11.npz,
*.truncated.npz are skipped); a route id that appears twice is an error; an unreadable npz is skipped with a note.

  position  fo = -(fcam_l + fcam_r) / 2 (+ = car right of lane centre), k = k_meas 0.5 s mean (+ = right turn), sk = sign(k)
            inside = sk * fo (> 0 = inside of the curve), outside = -inside
            outer-line margin = |outer factory line| - 0.94 m (outer = left line in a right turn), inner margin likewise
  valid     op steering (ADAS lvl2 + MDPS active + op lat, factory LFA not active), no FCA_ESA,
            |a_ego| <= 2.5 m/s2 (+-1.5 s), v > 5 km/h, finite curvature. For each measured line require quality >= 2,
            finite signed distance (left negative, right positive), magnitude strictly between 0 and 2 m.
            Centre / straight statistics need both lines. Inner and outer margins each use their own line for
            peak selection, exposure and GPS matching. x0 uses either valid line. No imputation of a clipped far line.
            *_sat_s counts usable seconds with the opposite high-quality line at or beyond the 2 m limit.
  busy      blinker / lane change +-3 s: excluded (frames, and events whose frames are busy for more than half)
  strict    pressed | (|tq_s| >= 120 and not falling); hands-off = not strict & no Phase-105 hand (tq over hold + 40) &
            HOD off & |tq| < 60; hands-on = the rest. ACC = cruise engaged, MADS = lateral without cruise
  events    condition true >= 0.5 s, gaps <= 0.3 s merged, on curve frames |k| >= 5e-4; event attributes (k, v, mode) at the
            peak outside frame, hands-off when >= half of its frames are; events are COUNTED (per route), never frame shares
  curve band  |k| >= 1e-3 (census 'k1'); radius-band tables use |k| >= 5e-4 so that R 500+ covers 500-2000 m

Metrics (per model, hands-off / hands-on, ALL / ACC / MADS, speed band <30 / 30-56 / 56-85 / 85+, radius band <60 / 60-167
/ 167-500 / 500+, left / right):
  curve inside mean / p90 (cm), share > 10 cm outside, events: outside > 10 / > 20 cm (o10 / o20), inside > 10 / > 20 cm
  (i10 / i20), outer margin < 0.30 / < 0.15 m (m30 / m15), outer crossing (m0, margin < 0), inner margin < 0.30 / < 0.15
  (im30 / im15), inner crossing (im0); any-side crossing on all valid frames (x0)
  straight (|k| < 3e-4, v > 20, hands-off): lateral position bias (mean fo) and spread p10-p90 (cm)
  plan lateral jerk RMS = d/dt(v^2 k_model) (0.25 s mean, m/s3) and steering-wheel rate RMS (deg/s), straights and curves
  corner re-winds (report §153 / t175 vsaw.py): hands-off corners (|LP0.4Hz(yaw/v)| >= 1.5e-3 for >= 2 s, extended to
  0.75e-3 same sign, hands-off part >= 3 s, mean v 30-130), re-wind = the 1.5 Hz low-passed wheel angle unwinds >= 1 deg
  and winds back >= 1 deg (into-corner sign); reported per corner
  im15_s / m15_s: 10 Hz exposure below 15 cm, including short approaches. tight = 20 <= v < 45 km/h, |k| >= 0.008.
            Tight events are detected again inside that band. x0_per_min uses time with at least one usable line.
  driver grabs per active minute: strict run >= 0.3 s (gaps < 1 s merged) starting on an op-active, non-busy, non-ESA
  frame; by the speed at the onset
  model lane-line probability: mean min(ll_p_l, ll_p_r) and share with both > 0.7 (v9+ logs)
  steerSaturated onsets and 'Turn Too Sharp' alert onsets per active hour

Same-road comparison: GPS 50 m grid x 8 heading sectors (45 deg; heading from the GPS track over 2 s, accepted only when
the displacement agrees with the speed, so frames before the first fix drop out). Fixed sectors split a road whose heading
sits near a sector boundary and curves that sweep sectors: that loses common cells but does not bias the pairing. Corners
are matched when any cell along the corner is common to both models; a corner's weight is the minimum over its common cells
of min(corners A, corners B) / own corners in that cell. Only cells driven by both models count;
each cell is weighted by min(exposure A, exposure B) of the metric's own frame subset (direct standardisation), so the
road mix is the same for both. CIs: route-level bootstrap (routes resampled within each model, common cells recomputed in
every replicate), 90 % percentile intervals.

Usage:
  model_ab.py /home/user/dl/n3/*.npz                           # auto-group by model_name (needs exactly 2 groups or --pair)
  model_ab.py --a A1.npz A2.npz --b B1.npz --label-a X --label-b Y
  model_ab.py ... --tag 000000b0=OPM10V3 --tag 000000c0=CD210   # label pre-v13 npz files
  options: --pair X Y, --out-md / --out-json (default /home/user/dl/z/t186/out/model_ab.{md,json}; never under the h2 tree),
           --boot 1000, --min-cell-s 1.0, --include-stock
"""
import argparse
import json
import os
import re
import subprocess
import sys
import warnings
import zipfile

sys.dont_write_bytecode = True    # hold_torque imports opendbc from the read-only h2 tree: no __pycache__ there

import numpy as np

HALF_W = 0.94          # Ioniq 6 body width 1.88 m
STOCK = {"00000097", "00000099", "0000009b", "0000009f"}   # factory LFA capture drives (the model does not steer)
SB = [(0, 30), (30, 56), (56, 85), (85, 999)]
RB = [(0, 60), (60, 167), (167, 500), (500, 1e9)]
GRID_M = 50.0
HBINS = 8
LAT0, LON0 = 37.5, 127.0          # fixed grid origin (all routes share one grid)
F10 = 10                          # frame tables are 10 Hz (every 10th 100 Hz frame, as the census)
TREE = os.environ.get("MODEL_AB_TREE", "/home/user/dl/w/h2")     # read only (git show)
OUT_DIR = "/home/user/dl/z/t186/out"
RID_RE = re.compile(r"^[0-9a-f]{8}\.npz$")
REQUIRED_JSON_VERSION_FALLBACK = 18
OUT_EV = ("o10", "o20", "m30", "m15", "m0")
IN_EV = ("i10", "i20", "im30", "im15", "im0")
EV_NAMES = OUT_EV + IN_EV
MARGIN_EVENTS = {"inner": ("im30", "im15", "im0"), "outer": ("m30", "m15", "m0")}
EVENT_LANE = {name: lane for lane, names in MARGIN_EVENTS.items() for name in names}
LINE_LIMIT_M = 2.0


# ---------------------------------------------------------------- helpers (identical to vlib.py / cen183.py)
def sm(x, n):
  return np.convolve(np.nan_to_num(np.asarray(x, float)), np.ones(n) / n, mode="same")


def delay(x, n):
  return np.r_[np.full(n, x[0]), x[:-n]] if n > 0 else x


def dil(m, n):
  c = np.concatenate([[0], np.cumsum(m)]); i = np.arange(len(m))
  return (c[np.minimum(i + n + 1, len(m))] - c[np.maximum(i - n, 0)]) > 0


def runs(m):
  e = np.diff(np.concatenate([[0], np.asarray(m).astype(int), [0]]))
  return list(zip(np.flatnonzero(e == 1), np.flatnonzero(e == -1), strict=True))


def merged_runs(m, gap, min_len):
  out = []
  for s, e in runs(m):
    if out and s - out[-1][1] <= gap:
      out[-1][1] = e
    else:
      out.append([s, e])
  return [(s, e) for s, e in out if e - s >= min_len]


_HOLD = None


def hold_torque(vm, la):
  """Phase 105 hold torque (opendbc carcontroller.compute_hold_torque) at 10 Hz, repeated; 120 Nm if unavailable."""
  global _HOLD
  n = len(vm)
  if _HOLD is None:
    try:
      sys.path.insert(0, os.environ.get("OPENDBC_REPO", "/home/user/dl/w/h2/opendbc_repo"))
      from opendbc.car.hyundai.carcontroller import compute_hold_torque
      _HOLD = compute_hold_torque
    except Exception as e:  # noqa: BLE001
      warnings.warn(f"compute_hold_torque unavailable ({e}); hands-on uses a 120 Nm hold", stacklevel=2)
      _HOLD = False
  if not _HOLD:
    return np.full(n, 120.0)
  return np.array([_HOLD(a, b) for a, b in zip(vm[::10], la[::10], strict=True)]).repeat(10)[:n]


def route_id(path):
  return os.path.basename(path).split(".")[0]


def _s(d, k, default=""):
  return str(d[k]) if k in d else default


_GIT = {}


def git_file(commit, paths):
  """first of paths at commit in TREE (git show, read only); None if unavailable. Cached."""
  for p in paths:
    key = (commit, p)
    if key not in _GIT:
      try:
        r = subprocess.run(["git", "-C", TREE, "show", f"{commit}:{p}"], capture_output=True, text=True, timeout=20)
        _GIT[key] = r.stdout if r.returncode == 0 else None
      except Exception:  # noqa: BLE001 - no git / no tree: unresolved
        _GIT[key] = None
    if _GIT[key] is not None:
      return _GIT[key]
  return None


def _py_const(src, name):
  m = re.search(rf"^{name}\s*=\s*(.+?)\s*(#.*)?$", src or "", re.M)
  return m.group(1).strip().strip("\"'") if m else None


def default_model_at(commit):
  """DEFAULT_MODEL of the build at commit (openpilot/sunnypilot/models/model_name.py), None if unknown."""
  if not commit:
    return None
  return _py_const(git_file(commit, ["openpilot/sunnypilot/models/model_name.py", "sunnypilot/models/model_name.py"]),
                   "DEFAULT_MODEL")


def required_json_version_at(commit):
  """REQUIRED_JSON_VERSION of the build at commit (sunnypilot/models/helpers.py); the 06e4bce73 value if unknown."""
  v = _py_const(git_file(commit, ["openpilot/sunnypilot/models/helpers.py", "sunnypilot/models/helpers.py"]),
                "REQUIRED_JSON_VERSION") if commit else None
  try:
    return int(v), True
  except (TypeError, ValueError):
    return REQUIRED_JSON_VERSION_FALLBACK, False


def default_label(commit):
  dm = default_model_at(commit)
  if dm:
    return f"default({dm})"
  return f"default@{commit}" if commit else "default"


def model_label(d, rid, tags, notes=None):
  """grouping label: --tag, else the bundle short name (if the build would accept it), else default(X) / unknown."""
  notes = notes if notes is not None else []
  commit = _s(d, "commit")
  if rid in tags:
    return tags[rid]
  name = _s(d, "model_name")
  if name:
    if _s(d, "model_usbgpu"):
      notes.append(f"USBGPU bundle {_s(d, 'model_usbgpu')} set: with a USB GPU present the device ran that, not {name}")
    if "model_min_sel" in d:
      ms = int(d["model_min_sel"]); req, known = required_json_version_at(commit)
      if ms != req:
        lab = default_label(commit)
        notes.append(f"bundle {name} minimumSelectorVersion {ms} != REQUIRED_JSON_VERSION {req}"
                     f"{'' if known else ' (assumed)'} at {commit or '?'}: rejected by the build, relabelled {lab}")
        return lab
    else:
      notes.append(f"bundle {name}: minimumSelectorVersion not in the npz (pre-fix v13), not checked")
    return name
  return default_label(commit) if _s(d, "model_src") == "default" else "unknown"


def gps_cells(lat, lon, v, n_half=100):
  """Cell id per 100 Hz frame (-1 = none): 50 m grid x 8 heading sectors, heading from the GPS track over +-1 s."""
  n = len(lat)
  cell = np.full(n, -1, np.int64)
  if n < 2 * n_half + 2:
    return cell
  lat = np.asarray(lat, float); lon = np.asarray(lon, float); v = np.nan_to_num(np.asarray(v, float))
  fin = np.isfinite(lat) & np.isfinite(lon)
  lat = np.where(fin, lat, LAT0); lon = np.where(fin, lon, LON0)      # no NaN reaches the integer casts
  y = (lat - LAT0) * 110540.0; x = (lon - LON0) * 111320.0 * np.cos(np.radians(LAT0))
  i0 = np.clip(np.arange(n) - n_half, 0, n - 1); i1 = np.clip(np.arange(n) + n_half, 0, n - 1)
  dx = x[i1] - x[i0]; dy = y[i1] - y[i0]; disp = np.hypot(dx, dy)
  exp = v / 3.6 * (i1 - i0) / 100.0
  ok = fin & fin[i0] & fin[i1] & (lat != 0) & (v > 10) & (disp > 0.5 * exp) & (disp < 1.5 * exp)
  hdg = np.degrees(np.arctan2(dx, dy)) % 360.0            # 0 = north, 90 = east
  hb = (np.floor((hdg + 360.0 / HBINS / 2) / (360.0 / HBINS)) % HBINS).astype(np.int64)
  ix = np.floor(x / GRID_M).astype(np.int64) + (1 << 20); iy = np.floor(y / GRID_M).astype(np.int64) + (1 << 20)
  cell[ok] = ((ix[ok] << 24) | iy[ok]) * HBINS + hb[ok]
  return cell


# ---------------------------------------------------------------- corner re-winds (t175 vsaw.py port)
def _zig(x, D):
  out = []; dirn = 0; ext = x[0]; ie = 0; x0 = x[0]
  for i in range(1, len(x)):
    y = x[i]
    if dirn == 0:
      if y - x0 >= D:
        dirn = 1; ext = y; ie = i
      elif x0 - y >= D:
        dirn = -1; ext = y; ie = i
      continue
    if dirn == 1:
      if y > ext:
        ext = y; ie = i
      elif ext - y >= D:
        out.append((ie, 1)); dirn = -1; ext = y; ie = i
    else:
      if y < ext:
        ext = y; ie = i
      elif y - ext >= D:
        out.append((ie, -1)); dirn = 1; ext = y; ie = i
  return out


def rewinds(x, D=1.0):
  """unwind >= D followed by re-wind >= D of an into-corner signal (local minima preceded by a maximum)."""
  return [i for j, (i, k) in enumerate(_zig(x, D)) if k == -1 and j > 0]


def corners(d, stock=False, tq=100.0, fs=20.0):
  """t175 vsaw.py corners (20 Hz grid) -> list of dict(t, v, dir, acc, dur, rw, lat, lon, i100)."""
  from scipy.signal import butter, sosfiltfilt
  T = d["T"]
  if len(T) < 200:
    return []
  tg = np.arange(T[0], T[-1], 1 / fs)
  ii = np.clip(np.searchsorted(T, tg), 0, len(T) - 1)

  def anyb(x):
    c = np.concatenate([[0], np.cumsum(np.asarray(x).astype(int))])
    return (c[np.searchsorted(T, tg + 0.025)] - c[np.searchsorted(T, tg - 0.025)]) > 0

  def num(k):
    return np.interp(tg, T, np.nan_to_num(np.asarray(d[k], float)))
  lp15 = butter(2, 1.5, "low", fs=fs, output="sos"); lpc = butter(2, 0.4, "low", fs=fs, output="sos")
  v = num("v"); vm = np.maximum(v / 3.6, 1.0)
  kyl = sosfiltfilt(lpc, np.deg2rad(num("yaw")) / vm)
  act = (d["lfa_sym"][ii] == 2) if stock else (anyb(d["lat"]) & ~anyb(d["lat_paused"]))
  press = anyb(d["pressed"]); blink = anyb(d["lb"]) | anyb(d["rb"]) | (d["lcs"][ii] != 0)
  bad = np.abs(num("a_ego")) > 2.5
  if "cb_esa" in d:
    bad |= d["cb_esa"][ii] != 0

  def dl(m, n):
    return np.convolve(m.astype(float), np.ones(2 * n + 1), "same") > 0 if n > 0 else m.copy()
  hoff = act & ~dl(press, 20) & ~dl(np.abs(num("tq_s")) >= tq, 10) & ~dl(blink, 60) & ~dl(bad, 40) & (v > 25)
  angL = sosfiltfilt(lp15, num("ang"))
  core = np.abs(kyl) >= 1.5e-3; ext = np.abs(kyl) >= 0.75e-3
  out = []
  for s0, e0 in runs(ext):
    if e0 - s0 < 40:
      continue
    sg = np.sign(kyl[s0:e0])
    if np.any(sg != sg[0]):
      continue
    for a, b in runs(hoff[s0:e0]):
      s, e = s0 + a, s0 + b
      if e - s < 60:
        continue
      cr = runs(core[s:e])
      if not cr or max(y - x for x, y in cr) < 40:
        continue
      vmn = float(v[s:e].mean())
      if vmn < 30 or vmn > 130:
        continue
      g = -np.sign(np.median(kyl[s:e]))     # +1 left corner: wheel angle positive into the corner
      mid = (s + e) // 2
      out.append(dict(t=float(tg[s]), v=vmn, dir="L" if g > 0 else "R", dur=(e - s) / fs,
                      acc=bool(np.mean(d["cruise"][ii[s:e]]) > 0.5), rw=len(rewinds(angL[s:e] * g, 1.0)),
                      i100=int(ii[mid]), i100s=int(ii[s]), i100e=int(ii[e - 1])))
  return out


# ---------------------------------------------------------------- one route
def lane_distances(fl, fr, ql, qr, k):
  """Positive distances in metres. Keep a good line when the opposite sensor saturates."""
  left, right = -np.asarray(fl, float), np.asarray(fr, float)
  lok = np.isfinite(left) & (left > 0) & np.isfinite(ql) & (np.asarray(ql) >= 2)
  rok = np.isfinite(right) & (right > 0) & np.isfinite(qr) & (np.asarray(qr) >= 2)
  lsat = lok & (left >= LINE_LIMIT_M)
  rsat = rok & (right >= LINE_LIMIT_M)
  left = np.where(lok & ~lsat, left, np.nan)
  right = np.where(rok & ~rsat, right, np.nan)
  turn_right = np.asarray(k) >= 0
  inner = np.where(turn_right, right, left)
  outer = np.where(turn_right, left, right)
  return ((left - right) / 2, inner - HALF_W, outer - HALF_W,
          np.where(turn_right, lsat, rsat), np.where(turn_right, rsat, lsat))


def load_route(path, tags=None, rw_tq=100.0):
  """Everything model_ab needs from one npz: 10 Hz frame table, events, grabs, saturation onsets, corners."""
  tags = tags or {}
  rid = route_id(path)
  d = dict(np.load(path, allow_pickle=True))
  n = len(d["T"]); T = d["T"]
  stock = rid in STOCK
  v = d["v"].astype(float); vm = v / 3.6
  lat_ = d["lat"].astype(bool); sym = d["lfa_sym"].astype(int)
  cmd = (d["cb_lvl2"].astype(int) == 2) & (d["mdps_active"].astype(int) == 2)
  cls = (cmd & ~lat_ & (sym == 2)) if stock else (cmd & lat_ & (sym != 2))
  hold = hold_torque(vm, np.abs(vm ** 2 * d["k_meas"]))
  pr = d["pressed"].astype(bool)
  hand = pr | (np.maximum(0, np.abs(d["tq_s"]) - hold) >= 40)
  busy = dil(d["lb"] | d["rb"] | (d["lcs"] > 0), 300)
  k = sm(d["k_meas"].astype(float), 50)
  sk = np.where(k >= 0, 1.0, -1.0)
  fo, imarg, marg, outer_sat, inner_sat = lane_distances(d["fcam_l"], d["fcam_r"], d["fcam_ql"], d["fcam_qr"], k)
  ins = sk * fo
  smarg = np.fmin(imarg, marg)  # closer of the observable lines, including straights
  a = np.abs(np.nan_to_num(d["tq_s"].astype(float)))
  fall = np.r_[0, np.diff(sm(a, 5))] < -0.5
  strict = pr | ((a >= 120) & ~fall)
  hod = d["hod"].astype(int) if "hod" in d else np.full(n, -1)
  hof = ~strict & ~hand & (hod <= 0) & (a < 60)
  excl = (np.nan_to_num(d.get("cb_esa", np.zeros(n))) != 0) | dil(np.abs(np.nan_to_num(d["a_ego"])) > 2.5, 150)
  active = cls & ~excl & (v > 5)
  usable = active & np.isfinite(d["k_meas"]) & np.isfinite(k)
  valid = usable & np.isfinite(fo)
  either = usable & np.isfinite(smarg)
  acc = d["cruise"].astype(bool)
  curve = usable & (np.abs(k) >= 5e-4)
  base = curve & valid
  cell = gps_cells(np.asarray(d.get("gps_lat", np.zeros(n)), float), np.asarray(d.get("gps_lon", np.zeros(n)), float), v)
  alat_p = vm ** 2 * sm(d["k_model"].astype(float), 25)
  jerk = np.gradient(alat_p) * 100.0
  rate = np.nan_to_num(d["rate"].astype(float))
  llp_l = d["ll_p_l"].astype(float) if "ll_p_l" in d else np.zeros(n)
  llp_r = d["ll_p_r"].astype(float) if "ll_p_r" in d else np.zeros(n)
  has_llp = bool(np.any(llp_l) or np.any(llp_r))
  llmin = np.minimum(llp_l, llp_r) if has_llp else np.full(n, np.nan)
  # ---- events (cen183 'act' variant, plus the inside / inner-line mirror)
  outv = -ins
  conds = dict(o10=(outv > 0.10, outv), o20=(outv > 0.20, outv),
               i10=(ins > 0.10, ins), i20=(ins > 0.20, ins))
  for lane, gap in (("inner", imarg), ("outer", marg)):
    for name, threshold in zip(MARGIN_EVENTS[lane], (0.30, 0.15, 0.0), strict=True):
      conds[name] = (gap < threshold, -gap)
  conds["x0"] = (smarg < 0.0, -smarg)
  EV = []
  def add_events(cn, hit, sev):
    for s, e in merged_runs(hit, 30, 50):
      # A short merged gap can contain a NaN, invalid sample or a larger excursion with steering off.
      pk = s + int(np.argmax(np.where(hit[s:e], sev[s:e], -np.inf)))
      EV.append((cn, pk, float(k[pk]), float(v[pk]), float(hof[s:e].mean()), bool(acc[pk]), float(busy[s:e].mean()),
                 int(cell[pk]), (e - s) / 100.0))
  tight = curve & (np.abs(k) >= 0.008) & (v >= 20) & (v < 45)
  for cn, (c, sev) in conds.items():
    add_events(cn, (either if cn == "x0" else curve) & c, sev)
    if cn != "x0":
      # A sustained approach can begin before the tight bend and peak outside the speed band.
      add_events("t" + cn, tight & c, sev)
  # driver grabs: strict runs >= 0.3 s, gaps < 1 s merged, starting on an active non-busy frame
  for s, e in merged_runs(strict, 99, 30):
    if active[s] and not busy[s]:
      EV.append(("grab", s, float(k[s]), float(v[s]), 0.0, bool(acc[s]), 0.0, int(cell[s]), (e - s) / 100.0))
  # saturation onsets during op steering
  for t, nm in (d["events"] if "events" in d else []):
    if nm == "steerSaturated":
      i = min(int(np.searchsorted(T, float(t))), n - 1)
      if active[i]:
        EV.append(("sat", i, float(k[i]), float(v[i]), float(hof[i]), bool(acc[i]), float(busy[i]), int(cell[i]), 0.0))
  for row in (d["alerts"] if "alerts" in d else []):
    if "Turn Too Sharp" in str(row[1]):
      i = min(int(np.searchsorted(T, float(row[0]))), n - 1)
      if active[i]:
        EV.append(("tts", i, float(k[i]), float(v[i]), float(hof[i]), bool(acc[i]), float(busy[i]), int(cell[i]), 0.0))
  ev = dict(name=np.array([x[0] for x in EV], dtype="U5"), i=np.array([x[1] for x in EV], np.int64),
            k=np.array([x[2] for x in EV]), v=np.array([x[3] for x in EV]), hof=np.array([x[4] for x in EV]),
            acc=np.array([x[5] for x in EV], bool), busy=np.array([x[6] for x in EV]),
            cell=np.array([x[7] for x in EV], np.int64), dur=np.array([x[8] for x in EV]))
  # ---- 10 Hz frame table: every 10th frame that is op-active (census frames = base & index % 10 == 0)
  idx = np.flatnonzero(active)
  idx = idx[idx % F10 == 0]
  fr_ = dict(i=idx, T=T[idx].astype(np.float32), v=v[idx].astype(np.float32), k=k[idx].astype(np.float32),
             ins=ins[idx].astype(np.float32), fo=fo[idx].astype(np.float32), marg=marg[idx].astype(np.float32),
             imarg=imarg[idx].astype(np.float32), hof=hof[idx], acc=acc[idx], busy=busy[idx], valid=valid[idx], base=base[idx],
             inner=curve[idx] & np.isfinite(imarg[idx]), outer=curve[idx] & np.isfinite(marg[idx]), either=either[idx],
             outer_sat=outer_sat[idx], inner_sat=inner_sat[idx],
             cell=cell[idx], jerk=jerk[idx].astype(np.float32), rate=rate[idx].astype(np.float32),
             llmin=llmin[idx].astype(np.float32))
  cor = corners(d, stock=stock, tq=rw_tq) if "yaw" in d else []
  for c in cor:
    c["cell"] = int(cell[c["i100"]])
    cs = np.unique(cell[c.get("i100s", c["i100"]):c.get("i100e", c["i100"]) + 1])
    c["cells"] = [int(x) for x in cs[cs >= 0]]
  notes = []
  label = model_label(d, rid, tags, notes)
  meta = dict(rid=rid, path=path, model=label, model_notes=notes, model_name=_s(d, "model_name"),
              models=[str(x) for x in d["models"]] if "models" in d else [], model_display=_s(d, "model_display"),
              model_min_sel=int(d["model_min_sel"]) if "model_min_sel" in d else None,
              model_runner=int(d["model_runner"]) if "model_runner" in d else None, model_usbgpu=_s(d, "model_usbgpu"),
              model_ref=_s(d, "model_ref"), model_src=_s(d, "model_src"), version=int(d["version"]) if "version" in d else -1,
              commit=_s(d, "commit"), build_desc=_s(d, "build_desc"), stock=stock, minutes=n / 6000.0,
              active_min=float(active.sum()) / 6000.0, has_llp=has_llp, has_gps_cells=bool((cell >= 0).any()))
  return dict(meta=meta, fr=fr_, ev=ev, cor=cor)


# ---------------------------------------------------------------- selections
def fsel(F, sub, hand=None, mode=None, sb=None, rb=None, dr=None, lane="base"):
  """Choose frame exposure. For curves, base requires both lines, inner and outer only their own line."""
  k = F["k"]; ak = np.abs(k); v = F["v"]
  if sub == "curve":
    m = F[lane] & ~F["busy"] & (ak >= 1e-3)
  elif sub == "tight":
    m = F[lane] & ~F["busy"] & (ak >= 0.008) & (v >= 20) & (v < 45)
  elif sub == "curve05":
    m = F[lane] & ~F["busy"]
  elif sub == "straight":
    m = F["valid"] & ~F["busy"] & (ak < 3e-4) & (v > 20)
  elif sub == "active":
    m = ~F["busy"]
  elif sub in ("valid", "either"):
    m = F[sub] & ~F["busy"]
  else:
    raise ValueError(sub)
  if hand == "off":
    m = m & F["hof"]
  elif hand == "on":
    m = m & ~F["hof"]
  if mode == "ACC":
    m = m & F["acc"]
  elif mode == "MADS":
    m = m & ~F["acc"]
  if sb is not None:
    m = m & (v >= SB[sb][0]) & (v < SB[sb][1])
  if rb is not None:
    R = 1 / np.maximum(ak, 1e-9); m = m & (R >= RB[rb][0]) & (R < RB[rb][1])
  if dr is not None:
    m = m & ((k > 0) == (dr == "R"))
  return m


def esel(E, names, sub, hand=None, mode=None, sb=None, rb=None, dr=None):
  """event mask with the census ev_mask rules (busy > 0.5 out, band / hand / mode / speed / radius / side at the peak)."""
  if sub == "tight":
    names = ["t" + name for name in names]
  m = np.isin(E["name"], names) & (E["busy"] <= 0.5)
  ak = np.abs(E["k"])
  if sub == "curve":
    m &= ak >= 1e-3
  elif sub == "curve05":
    m &= ak >= 5e-4
  elif sub == "straight":
    m &= ak < 3e-4
  if hand == "off":
    m &= E["hof"] >= 0.5
  elif hand == "on":
    m &= E["hof"] < 0.5
  if mode == "ACC":
    m &= E["acc"]
  elif mode == "MADS":
    m &= ~E["acc"]
  if sb is not None:
    m &= (E["v"] >= SB[sb][0]) & (E["v"] < SB[sb][1])
  if rb is not None:
    R = 1 / np.maximum(ak, 1e-9); m &= (R >= RB[rb][0]) & (R < RB[rb][1])
  if dr is not None:
    m &= (E["k"] > 0) == (dr == "R")
  return m


# ---------------------------------------------------------------- weighted statistics
def wq(x, w, q):
  """weighted quantile (q in 0..1, mid-point rule; = np.percentile for equal weights up to the interpolation); nan if empty."""
  m = np.isfinite(x) & (w > 0)
  if not m.any():
    return float("nan")
  x = x[m]; w = w[m]; o = np.argsort(x, kind="stable"); x = x[o]; w = w[o]
  p = (np.cumsum(w) - 0.5 * w) / w.sum()
  return float(np.interp(q, p, x))


def wmean(x, w):
  m = np.isfinite(x) & (w > 0)
  return float(np.sum(x[m] * w[m]) / np.sum(w[m])) if m.any() else float("nan")


class Pool:
  """Concatenated frames / events / corners of a list of routes (with multiplicity, for the bootstrap)."""

  def __init__(self, routes):
    self.routes = routes
    if not routes:
      self.F = None; return
    self.F = {key: np.concatenate([r["fr"][key] for r in routes]) for key in routes[0]["fr"]}
    self.F["rix"] = np.concatenate([np.full(len(r["fr"]["i"]), j) for j, r in enumerate(routes)])
    self.E = {key: np.concatenate([r["ev"][key] for r in routes]) for key in routes[0]["ev"]}
    self.E["rix"] = np.concatenate([np.full(len(r["ev"]["i"]), j) for j, r in enumerate(routes)])
    cs = [dict(c, rix=j) for j, r in enumerate(routes) for c in r["cor"]]
    self.C = dict(v=np.array([c["v"] for c in cs], float), rw=np.array([c["rw"] for c in cs], float),
                  dir=np.array([c["dir"] for c in cs], dtype="U1"), acc=np.array([c["acc"] for c in cs], bool),
                  cell=np.array([c["cell"] for c in cs], np.int64), rix=np.array([c["rix"] for c in cs], np.int64))
    self.C["cells"] = [c.get("cells") or ([c["cell"]] if c["cell"] >= 0 else []) for c in cs]


def cell_weights(cells_a, cells_b, w_a=None, w_b=None, min_n=1):
  """direct standardisation: weight per cell = min(n_A, n_B) over cells both have (>= min_n each). Returns a function
  that maps a group's cell array (+ its own per-cell exposure) to per-item weights."""
  ua, ca = np.unique(cells_a[cells_a >= 0], return_counts=True)
  ub, cb = np.unique(cells_b[cells_b >= 0], return_counts=True)
  common, ia, ib = np.intersect1d(ua, ub, return_indices=True)
  keep = (ca[ia] >= min_n) & (cb[ib] >= min_n)
  common = common[keep]; wc = np.minimum(ca[ia][keep], cb[ib][keep]).astype(float)
  return common, wc


def item_weights(cells, exp_cells, common, wc):
  """per-item weight = w_c / exposure_c (own group, exp_cells = cells of the exposure frames) for items in common cells."""
  out = np.zeros(len(cells))
  ue, ce = np.unique(exp_cells[exp_cells >= 0], return_counts=True)
  if not len(common) or not len(cells) or not len(ue):
    return out
  pos = np.clip(np.searchsorted(common, cells), 0, len(common) - 1)
  pe = np.clip(np.searchsorted(ue, cells), 0, len(ue) - 1)
  has = (common[pos] == cells) & (ue[pe] == cells)
  out[has] = wc[pos[has]] / ce[pe[has]]
  return out


def corner_weights(cells_a, cells_b):
  """corners (each a list of the cells along it) matched when any of their cells is common. Count per cell = corners that
  touch it; w_c = min(n_A, n_B); a corner's weight = min over its common cells of w_c / own n_c (0 if none common)."""
  def counts(cl):
    u, c = np.unique(np.array([x for cs in cl for x in set(cs)], np.int64), return_counts=True)
    return dict(zip(u.tolist(), c.tolist(), strict=True))
  na, nb = counts(cells_a), counts(cells_b)
  common = set(na) & set(nb)
  wc = {x: min(na[x], nb[x]) for x in common}

  def w(cl, own):
    out = np.zeros(len(cl))
    for j, cs in enumerate(cl):
      sh = [x for x in set(cs) if x in common]
      if sh:
        out[j] = min(wc[x] / own[x] for x in sh)
    return out
  return len(common), w(cells_a, na), w(cells_b, nb)


# ---------------------------------------------------------------- metric blocks
def curve_block(P, sub="curve", fw=None, ew=None, lane=None, **kw):
  """Unpaired tables include all lanes. Paired blocks use a distinct exposure for each lane."""
  F, E = P.F, P.E
  out, exposure = {}, {}
  for side in (("base", "inner", "outer") if lane is None else (lane,)):
    m = fsel(F, sub, lane=side, **kw)
    w = np.where(m, 1.0 if fw is None else fw, 0.0)
    exposure[side] = float(w.sum()) / 600.0
    if side == "base":
      ins = F["ins"].astype(float)
      out.update(min=exposure[side], n_routes=int(len(np.unique(F["rix"][m]))),
                 mean_ins_cm=wmean(ins, w) * 100, p90_ins_cm=wq(ins, w, 0.9) * 100, p10_ins_cm=wq(ins, w, 0.1) * 100,
                 share_o10=wmean((-ins > 0.10).astype(float), w) * 100, share_i20=wmean((ins > 0.20).astype(float), w) * 100)
    else:
      gap, opposite, prefix = ("imarg", "outer", "im") if side == "inner" else ("marg", "inner", "m")
      out[f"{side}_min"] = exposure[side]
      out[f"{side}_opposite_sat_s"] = float(w[F[f"{opposite}_sat"]].sum()) / 10.0
      near = float(w[F[gap] < 0.15].sum())
      out[f"{prefix}15_s"] = near / 10.0
      out[f"{prefix}15_pct"] = 100 * near / w.sum() if exposure[side] else float("nan")
  for cn in EV_NAMES:
    side = EVENT_LANE.get(cn, "base")
    if side not in exposure:
      continue
    em = esel(E, [cn], sub, **kw)
    we = np.where(em, 1.0, 0.0) if ew is None else np.where(em, ew, 0.0)
    out[f"{cn}_n"] = int(em.sum())
    out[f"{cn}_routes"] = int(len(np.unique(E["rix"][em]))) if em.any() else 0
    out[f"{cn}_per_min"] = float(we.sum() / exposure[side]) if exposure[side] else float("nan")
    out[f"{cn}_nw"] = int((we > 0).sum())     # events that carry weight (in common cells when paired)
  return out


def straight_block(P, fw=None, **kw):
  F = P.F
  m = fsel(F, "straight", **kw)
  w = np.where(m, 1.0, 0.0) if fw is None else np.where(m, fw, 0.0)
  fo = F["fo"].astype(float)
  return dict(min=float(m.sum()) / 600.0, bias_cm=wmean(fo, w) * 100,
              spread_cm=(wq(fo, w, 0.9) - wq(fo, w, 0.1)) * 100,
              jerk_rms=float(np.sqrt(wmean(F["jerk"].astype(float) ** 2, w * (F["v"] > 30)))),
              rate_rms=float(np.sqrt(wmean(F["rate"].astype(float) ** 2, w * (F["v"] > 30)))))


def dyn_block(P, fw=None, **kw):
  """plan lateral jerk / wheel rate RMS in curves (|k| >= 1e-3), v > 30."""
  F = P.F
  m = fsel(F, "curve", **kw) & (F["v"] > 30)
  w = np.where(m, 1.0, 0.0) if fw is None else np.where(m, fw, 0.0)
  return dict(curve_jerk_rms=float(np.sqrt(wmean(F["jerk"].astype(float) ** 2, w))),
              curve_rate_rms=float(np.sqrt(wmean(F["rate"].astype(float) ** 2, w))))


def active_block(P, fw=None, ew=None, mode=None, sb=None, crossings=False):
  """Grabs, saturation and alerts per active minute. Crossings use minutes with at least one valid line."""
  F, E = P.F, P.E
  m = fsel(F, "either" if crossings else "active", mode=mode, sb=sb)
  w = np.where(m, 1.0, 0.0) if fw is None else np.where(m, fw, 0.0)
  N = float(w.sum()) / 600.0
  out = dict(active_min=float(m.sum()) / 600.0)
  for cn in (("x0",) if crossings else ("grab", "sat", "tts")):
    em = esel(E, [cn], "any", mode=mode, sb=sb)
    we = np.where(em, 1.0, 0.0) if ew is None else np.where(em, ew, 0.0)
    out[f"{cn}_n"] = int(em.sum()); out[f"{cn}_per_min"] = float(we.sum() / N) if N > 0 else float("nan")
  if crossings:
    return dict(x0_min=N, x0_n=out["x0_n"], x0_per_min=out["x0_per_min"])
  if fw is None:
    out.update(active_block(P, mode=mode, sb=sb, crossings=True))
  ll = F["llmin"].astype(float)
  out["llp_mean"] = wmean(ll, w); out["llp_both07"] = wmean(np.where(np.isfinite(ll), (ll > 0.7).astype(float), np.nan), w) * 100
  return out


def corner_block(P, cw=None, sb=None):
  C = P.C
  m = np.ones(len(C["v"]), bool)
  if sb is not None:
    m &= (C["v"] >= SB[sb][0]) & (C["v"] < SB[sb][1])
  w = np.where(m, 1.0, 0.0) if cw is None else np.where(m, cw, 0.0)
  return dict(corners=int(m.sum()), rw_per_corner=wmean(C["rw"], w), rw_share=wmean((C["rw"] >= 1).astype(float), w) * 100)


# ---------------------------------------------------------------- same-road (paired, standardised) metrics
PAIRED = [  # (key, block, subset kwargs, metric keys)
  ("curve hands-off", "curve", dict(hand="off"), ["mean_ins_cm", "p90_ins_cm", "o10_per_min", "o20_per_min", "i20_per_min"]),
  ("curve hands-on", "curve", dict(hand="on"), ["mean_ins_cm", "p90_ins_cm", "o10_per_min", "o20_per_min"]),
  *[(f"{sub} {lane} hands-{hand}", sub, dict(hand=hand, lane=lane),
     [*(f"{cn}_per_min" for cn in names), f"{names[1]}_pct"])
    for sub in ("curve", "tight") for lane, names in MARGIN_EVENTS.items() for hand in ("off", "on")],
  ("straight hands-off", "straight", dict(hand="off"), ["bias_cm", "spread_cm", "jerk_rms", "rate_rms"]),
  ("curve dynamics hands-off", "dyn", dict(hand="off"), ["curve_jerk_rms", "curve_rate_rms"]),
  ("active", "active", {}, ["grab_per_min", "sat_per_min", "llp_mean"]),
  ("either line", "active", dict(crossings=True), ["x0_per_min"]),
  ("active 56-85", "active", dict(sb=2), ["grab_per_min"]),
  ("corners", "corner", {}, ["rw_per_corner"]),
]


def _block(P, blk, kw, fw=None, ew=None, cw=None):
  if blk in ("curve", "tight"):
    return curve_block(P, blk, fw=fw, ew=ew, **{"lane": "base", **kw})
  if blk == "straight":
    return straight_block(P, fw=fw, **kw)
  if blk == "dyn":
    return dyn_block(P, fw=fw, **kw)
  if blk == "active":
    return active_block(P, fw=fw, ew=ew, **kw)
  if blk == "corner":
    return corner_block(P, cw=cw, **kw)
  raise ValueError(blk)


def _exposure_mask(P, blk, kw):
  if blk in ("curve", "tight"):
    return fsel(P.F, blk, **kw)
  if blk == "straight":
    return fsel(P.F, "straight", **kw)
  if blk == "dyn":
    return fsel(P.F, "curve", **kw) & (P.F["v"] > 30)
  if blk == "active":
    return fsel(P.F, "either" if kw.get("crossings") else "active", **{k: v for k, v in kw.items() if k != "crossings"})
  return None


def paired(PA, PB, blk, kw, min_n):
  """standardised metrics of A and B over the cells both drove: returns (resA, resB, n_cells, min_A, min_B)."""
  if blk == "corner":
    nc, wa, wb = corner_weights(PA.C["cells"], PB.C["cells"])
    return (_block(PA, blk, kw, cw=wa), _block(PB, blk, kw, cw=wb), nc, float((wa > 0).sum()), float((wb > 0).sum()))
  ma, mb = _exposure_mask(PA, blk, kw), _exposure_mask(PB, blk, kw)
  ca = np.where(ma, PA.F["cell"], -1); cb = np.where(mb, PB.F["cell"], -1)
  common, wc = cell_weights(ca, cb, min_n=min_n)
  fa = item_weights(PA.F["cell"], ca, common, wc); fb = item_weights(PB.F["cell"], cb, common, wc)
  ea = item_weights(PA.E["cell"], ca, common, wc); eb = item_weights(PB.E["cell"], cb, common, wc)
  ra = _block(PA, blk, kw, fw=fa, ew=ea); rb = _block(PB, blk, kw, fw=fb, ew=eb)
  return ra, rb, len(common), float((ma & (fa > 0)).sum()) / 600, float((mb & (fb > 0)).sum()) / 600


def bootstrap(RA, RB, fn, B, seed=0):
  """route-level bootstrap of fn(PoolA, PoolB) -> dict of floats; returns {key: (p5, p95)}."""
  rng = np.random.default_rng(seed)
  acc = {}
  for _ in range(B):
    pa = Pool([RA[i] for i in rng.integers(0, len(RA), len(RA))])
    pb = Pool([RB[i] for i in rng.integers(0, len(RB), len(RB))]) if RB is not None else None
    with warnings.catch_warnings():
      warnings.simplefilter("ignore")
      res = fn(pa, pb)
    for key, x in res.items():
      acc.setdefault(key, []).append(x)
  return {key: (float(np.nanpercentile(x, 5)), float(np.nanpercentile(x, 95))) if np.isfinite(x).any() else (np.nan, np.nan)
          for key, x in ((k_, np.array(v_, float)) for k_, v_ in acc.items())}


# ---------------------------------------------------------------- report
def fmt(x, nd=1, sign=False):
  if x is None or (isinstance(x, float) and not np.isfinite(x)):
    return "-"
  return f"{x:+.{nd}f}" if sign else f"{x:.{nd}f}"


def run(RA, RB, la, lb, boot=1000, min_cell_s=1.0, seed=0):
  PA, PB = Pool(RA), Pool(RB)
  res = dict(groups={la: [r["meta"] for r in RA], lb: [r["meta"] for r in RB]}, definitions=__doc__, tables={}, paired={})
  T = res["tables"]
  # ---- per model, unpaired
  for lab, P in ((la, PA), (lb, PB)):
    t = T.setdefault(lab, {})
    for hand in ("off", "on"):
      t[f"tight|{hand}|ALL"] = curve_block(P, "tight", hand=hand)
      for mode in (None, "ACC", "MADS"):
        t[f"curve|{hand}|{mode or 'ALL'}"] = curve_block(P, "curve", hand=hand, mode=mode)
        for sb in range(4):
          t[f"curve|{hand}|{mode or 'ALL'}|v{sb}"] = curve_block(P, "curve", hand=hand, mode=mode, sb=sb)
      for rb in range(4):
        t[f"curve05|{hand}|ALL|R{rb}"] = curve_block(P, "curve05", hand=hand, rb=rb)
      for dr in "LR":
        t[f"curve|{hand}|ALL|{dr}"] = curve_block(P, "curve", hand=hand, dr=dr)
      t[f"straight|{hand}"] = straight_block(P, hand=hand)
      for sb in range(4):
        t[f"straight|{hand}|v{sb}"] = straight_block(P, hand=hand, sb=sb)
      t[f"dyn|{hand}"] = dyn_block(P, hand=hand)
    for mode in (None, "ACC", "MADS"):
      t[f"active|{mode or 'ALL'}"] = active_block(P, mode=mode)
    for sb in range(4):
      t[f"active|ALL|v{sb}"] = active_block(P, sb=sb)
    t["corners"] = corner_block(P)
    for sb in range(1, 4):
      t[f"corners|v{sb}"] = corner_block(P, sb=sb)
  # ---- per route (hands-off curve, active)
  res["routes"] = {}
  for lab, R in ((la, RA), (lb, RB)):
    for r in R:
      p1 = Pool([r]); cb = curve_block(p1, "curve", hand="off"); ab_ = active_block(p1)
      res["routes"][r["meta"]["rid"]] = dict(model=lab, curve_off_min=cb["min"], mean_ins_cm=cb["mean_ins_cm"], o10_n=cb["o10_n"],
                                             o20_n=cb["o20_n"], i20_n=cb["i20_n"], m30_n=cb["m30_n"], m0_n=cb["m0_n"],
                                             active_min=ab_["active_min"], grab_per_min=ab_["grab_per_min"],
                                             corners=len(r["cor"]), rewinds=int(sum(c["rw"] for c in r["cor"])))
  # ---- unpaired route-bootstrap CIs of the headline numbers
  HEAD = [("curve|off|ALL", lambda P: curve_block(P, "curve", hand="off")), ("curve|on|ALL", lambda P: curve_block(P, "curve", hand="on")),
          ("straight|off", lambda P: straight_block(P, hand="off")), ("active|ALL", lambda P: active_block(P)),
          ("corners", lambda P: corner_block(P))]
  res["ci"] = {}
  if boot:
    for lab, R in ((la, RA), (lb, RB)):
      def f(pa, _pb):
        out = {}
        for key, fn in HEAD:
          for mk, mv in fn(pa).items():
            out[f"{key}|{mk}"] = mv
        return out
      res["ci"][lab] = bootstrap(R, None, f, boot, seed)
  # ---- same road
  min_n = int(round(min_cell_s * 10))
  for key, blk, kw, keys in PAIRED:
    ra, rb, nc, ma_, mb_ = paired(PA, PB, blk, kw, min_n if blk != "corner" else 1)
    ent = dict(cells=nc, exposure_a=ma_, exposure_b=mb_, a={m: ra[m] for m in keys}, b={m: rb[m] for m in keys},
               diff={m: rb[m] - ra[m] for m in keys})
    if blk in ("curve", "tight"):
      ent["events_a"] = {m: ra[m.replace("_per_min", "_nw")] for m in keys if m.endswith("_per_min")}
      ent["events_b"] = {m: rb[m.replace("_per_min", "_nw")] for m in keys if m.endswith("_per_min")}
    res["paired"][key] = ent
  if boot:
    def g(pa, pb):
      out = {}
      for key, blk, kw, keys in PAIRED:
        x, y, *_ = paired(pa, pb, blk, kw, min_n if blk != "corner" else 1)
        out.update({f"{key}|{m}": y[m] - x[m] for m in keys})
      return out
    ci = bootstrap(RA, RB, g, boot, seed + 1)
    for key, _blk, _kw, keys in PAIRED:
      res["paired"][key]["diff_ci90"] = {m: ci[f"{key}|{m}"] for m in keys}
  return res


def markdown(res, la, lb):
  L = []; P = L.append
  T = res["tables"]
  P(f"# 모델 A/B 비교: A = {la}, B = {lb}\n")
  P("Definitions: model_ab.py docstring (census t183 cen183.py definitions; events >= 0.5 s counted per route).\n")
  P("## 주행 목록 (routes)\n")
  P("| model | route | version | model_src | bundle | initData models | min sel | runner | display | commit | min | active min | GPS cells | lane probs |")
  P("|---|---|---|---|---|---|---|---|---|---|---|---|---|---|")
  for lab, metas in res["groups"].items():
    for m in metas:
      ms = m.get("model_min_sel"); rn = m.get("model_runner")
      P(f"| {lab} | {m['rid']} | {m['version']} | {m['model_src'] or '-'} | {m.get('model_name') or '-'} | "
        f"{','.join(x or '?' for x in m.get('models', [])) or '-'} | {'-' if ms is None else ms} | {'-' if rn is None else rn} | "
        f"{m['model_display'] or '-'} | {m['commit']} | "
        f"{m['minutes']:.1f} | {m['active_min']:.1f} | {'y' if m['has_gps_cells'] else 'n'} | {'y' if m['has_llp'] else 'n'} |")
  P("")
  for lab, metas in res["groups"].items():
    cm = sorted({m["commit"] or "?" for m in metas})
    P(f"- {lab}: commits {', '.join(cm)}")
  notes = [(m["rid"], x) for metas in res["groups"].values() for m in metas for x in m.get("model_notes", [])]
  for rid, x in notes:
    P(f"- note {rid}: {x}")
  P("")
  ci = res.get("ci", {})

  def c(lab, key, mk, nd=1):
    x = ci.get(lab, {}).get(f"{key}|{mk}")
    return f" [{fmt(x[0], nd)}..{fmt(x[1], nd)}]" if x else ""
  P("### 주행별 요약 (hands-off |k| >= 1e-3; active = op 조향 분)\n")
  P("| route | model | curve min | mean ins cm | out>10 n | out>20 n | in>20 n | outer<0.30 n | outer cross n | active min | grabs/min | corners | re-winds |")
  P("|---|---|---|---|---|---|---|---|---|---|---|---|---|")
  for rid, x in res.get("routes", {}).items():
    P(f"| {rid} | {x['model']} | {x['curve_off_min']:.1f} | {fmt(x['mean_ins_cm'], 1, True)} | {x['o10_n']} | {x['o20_n']} | {x['i20_n']} | "
      f"{x['m30_n']} | {x['m0_n']} | {x['active_min']:.1f} | {fmt(x['grab_per_min'], 2)} | {x['corners']} | {x['rewinds']} |")
  P("")
  P("## 1. 곡선 위치 (|k| >= 1e-3, busy 제외) — 모델별 전체 도로\n")
  P("중앙 편차는 양쪽 선이 모두 유효한 구간에서 계산합니다. 안쪽과 바깥쪽 여유의 분당 건수는 각각 해당 선을 관측한 시간 기준입니다. "
    "x0는 한쪽 이상 관측한 시간 기준이며, 여유가 음수인 구간도 차체 반폭으로 추정한 값입니다.\n")
  P("| model | hands | mode | min | mean ins cm | p90 ins cm | out>10 share | out>10 ev | out>20 ev | in>20 ev | outer<0.30 ev | outer<0.15 ev | outer cross | inner<0.30 ev | inner<0.15 ev | inner cross |")
  P("|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|")
  for lab in (la, lb):
    for hand in ("off", "on"):
      for mode in ("ALL", "ACC", "MADS"):
        r = T[lab][f"curve|{hand}|{mode}"]
        def e(cn, r=r):
          return f"{r[cn + '_n']} ({r[cn + '_routes']}r) / {fmt(r[cn + '_per_min'], 2)}"
        cc = c(lab, f"curve|{hand}|ALL", "mean_ins_cm") if mode == "ALL" else ""
        P(f"| {lab} | {hand} | {mode} | {r['min']:.1f} | {fmt(r['mean_ins_cm'], 1, True)}{cc} | {fmt(r['p90_ins_cm'], 1, True)} | "
          f"{fmt(r['share_o10'])}% | {e('o10')} | {e('o20')} | {e('i20')} | {e('m30')} | {e('m15')} | {e('m0')} | {e('im30')} | {e('im15')} | {e('im0')} |")
  P("")
  P("### 차선별 관측 시간과 차체 여유 15 cm 미만 시간\n")
  P("tight는 20 이상 45 km/h 미만, 반경 125 m 이하입니다. 반대편 포화는 해당 선이 유효하고 반대편 고품질 신호의 거리가 2 m 이상인 시간입니다. "
    "근접 시간은 10 Hz로 합산하며 0.5초 미만도 포함합니다. 관측 시간이 0이면 비율을 표시하지 않습니다.\n")
  P("| model | hands | subset | both s | inner s | inner <15 s | outer saturated s | outer s | outer <15 s | inner saturated s |")
  P("|---|---|---|---|---|---|---|---|---|---|")
  for lab in (la, lb):
    for hand in ("off", "on"):
      for sub in ("curve", "tight"):
        r = T[lab][f"{sub}|{hand}|ALL"]
        P(f"| {lab} | {hand} | {sub} | {60*r['min']:.1f} | {60*r['inner_min']:.1f} | {r['im15_s']:.1f} | "
          f"{r['inner_opposite_sat_s']:.1f} | {60*r['outer_min']:.1f} | {r['m15_s']:.1f} | {r['outer_opposite_sat_s']:.1f} |")
  P("")
  for hand in ("off", "on"):
    P(f"### 1a. hands-{hand}: 속도대 · 반경대 · 방향\n")
    P("| model | band | min | mean ins | p90 ins | out>10 ev/min | out>20 ev/min | in>20 ev/min | outer<0.30 ev/min | outer cross n | inner<0.30 ev/min |")
    P("|---|---|---|---|---|---|---|---|---|---|---|")
    rows = [(f"curve|{hand}|ALL|v{i}", f"v {SB[i][0]}-{SB[i][1]}") for i in range(4)]
    rows += [(f"curve|{hand}|ACC|v{i}", f"ACC v {SB[i][0]}-{SB[i][1]}") for i in range(4)]
    rows += [(f"curve|{hand}|MADS|v{i}", f"MADS v {SB[i][0]}-{SB[i][1]}") for i in range(4)]
    rows += [(f"curve05|{hand}|ALL|R{i}", f"R {RB[i][0]}-{RB[i][1]:.0f}".replace("1000000000", "") + (" (|k|>=5e-4)")) for i in range(4)]
    rows += [(f"curve|{hand}|ALL|L", "left"), (f"curve|{hand}|ALL|R", "right")]
    for key, lbl in rows:
      for lab in (la, lb):
        r = T[lab][key]
        if max(r["min"], r["inner_min"], r["outer_min"]) < 0.05:
          continue
        P(f"| {lab} | {lbl} | {r['min']:.1f} | {fmt(r['mean_ins_cm'], 1, True)} | {fmt(r['p90_ins_cm'], 1, True)} | "
          f"{r['o10_n']}/{fmt(r['o10_per_min'], 2)} | {r['o20_n']}/{fmt(r['o20_per_min'], 2)} | {r['i20_n']}/{fmt(r['i20_per_min'], 2)} | "
          f"{r['m30_n']}/{fmt(r['m30_per_min'], 2)} | {r['m0_n']} | {r['im30_n']}/{fmt(r['im30_per_min'], 2)} |")
    P("")
  P("## 2. 직선 · 계획 매끄러움\n")
  P("| model | hands | band | min | bias cm (+ right) | spread p10-p90 cm | plan jerk RMS m/s3 | wheel rate RMS deg/s |\n|---|---|---|---|---|---|---|---|")
  for lab in (la, lb):
    for hand in ("off", "on"):
      for key, lbl in [(f"straight|{hand}", "all v>20")] + [(f"straight|{hand}|v{i}", f"v {SB[i][0]}-{SB[i][1]}") for i in range(1, 4)]:
        r = T[lab][key]
        if r["min"] < 0.05:
          continue
        cc = c(lab, "straight|off", "spread_cm") if key == "straight|off" else ""
        P(f"| {lab} | {hand} | {lbl} | {r['min']:.1f} | {fmt(r['bias_cm'], 1, True)} | {fmt(r['spread_cm'])}{cc} | {fmt(r['jerk_rms'], 3)} | {fmt(r['rate_rms'], 2)} |")
  P("\n| model | hands | curve plan jerk RMS (v>30) | curve wheel rate RMS |\n|---|---|---|---|")
  for lab in (la, lb):
    for hand in ("off", "on"):
      r = T[lab][f"dyn|{hand}"]
      P(f"| {lab} | {hand} | {fmt(r['curve_jerk_rms'], 3)} | {fmt(r['curve_rate_rms'], 2)} |")
  P("\n## 3. 운전자 개입 · 차선 확률 · 포화 · 되감김\n")
  P("| model | band | active min | grabs/min | sat n (/min) | Turn Too Sharp n | any-side crossings n | lane prob mean | both > 0.7 % |\n|---|---|---|---|---|---|---|---|---|")
  for lab in (la, lb):
    for key, lbl in [("active|ALL", "ALL"), ("active|ACC", "ACC"), ("active|MADS", "MADS")] + [(f"active|ALL|v{i}", f"v {SB[i][0]}-{SB[i][1]}") for i in range(4)]:
      r = T[lab][key]
      cc = c(lab, "active|ALL", "grab_per_min", 2) if key == "active|ALL" else ""
      P(f"| {lab} | {lbl} | {r['active_min']:.1f} | {fmt(r['grab_per_min'], 2)}{cc} | {r['sat_n']} ({fmt(r['sat_per_min'], 3)}) | {r['tts_n']} | {r['x0_n']} | "
        f"{fmt(r['llp_mean'], 3)} | {fmt(r['llp_both07'])} |")
  P("\n| model | band | hands-off corners | re-winds / corner | corners with >= 1 |\n|---|---|---|---|---|")
  for lab in (la, lb):
    for key, lbl in [("corners", "all")] + [(f"corners|v{i}", f"v {SB[i][0]}-{SB[i][1]}") for i in range(1, 4)]:
      r = T[lab][key]
      cc = c(lab, "corners", "rw_per_corner", 2) if key == "corners" else ""
      P(f"| {lab} | {lbl} | {r['corners']} | {fmt(r['rw_per_corner'], 2)}{cc} | {fmt(r['rw_share'])}% |")
  P("\n## 4. 같은 도로 비교 (GPS 50 m x 방위 8 칸, 두 모델 모두 달린 칸만, 칸 가중 = min(노출 A, 노출 B))\n")
  P("차이는 B - A입니다. 주행 단위로 재표집할 때마다 지표별 공통 격자를 다시 구해 90% 신뢰구간을 계산합니다. "
    "분당 건수는 표준화한 관측 시간 기준이며, 괄호 안은 공통 격자에서 발생한 실제 집계 건수입니다.\n")
  P(f"| subset | metric | cells | A min (corners) | B min (corners) | A = {la} | B = {lb} | B - A | 90% CI |\n|---|---|---|---|---|---|---|---|---|")
  for key, ent in res["paired"].items():
    for m in ent["a"]:
      ciq = ent.get("diff_ci90", {}).get(m)
      na = ent.get("events_a", {}).get(m); nb = ent.get("events_b", {}).get(m)
      sa = f" ({na})" if na is not None else ""; sb_ = f" ({nb})" if nb is not None else ""
      nd = 3 if ("jerk" in m or "per_min" in m or "llp" in m or "rw_" in m) else 1
      P(f"| {key} | {m} | {ent['cells']} | {fmt(ent['exposure_a'])} | {fmt(ent['exposure_b'])} | {fmt(ent['a'][m], nd)}{sa} | "
        f"{fmt(ent['b'][m], nd)}{sb_} | {fmt(ent['diff'][m], nd, True)} | {('[' + fmt(ciq[0], nd, True) + ', ' + fmt(ciq[1], nd, True) + ']') if ciq else '-'} |")
  P("\nNotes: event counts in the per-model tables are all events of the routes (unweighted). In the same-road table the count in "
    "parentheses is the events whose peak lies in a common cell; corners are matched by the cell of their midpoint (columns "
    "A / B = corner counts). A CI that spans 0 is no evidence of a difference; with few routes per model the bootstrap CI is "
    "itself rough. An event's k / v / side are taken at its peak frame (census rule), so a flat plateau peaks at its first frame.")
  return "\n".join(L) + "\n"


def _jsonable(o):
  if isinstance(o, dict):
    return {str(k): _jsonable(v) for k, v in o.items()}
  if isinstance(o, (list, tuple)):
    return [_jsonable(v) for v in o]
  if isinstance(o, (np.floating, float)):
    return None if not np.isfinite(o) else float(o)
  if isinstance(o, (np.integer,)):
    return int(o)
  if isinstance(o, np.bool_):
    return bool(o)
  return o


def main(argv=None):
  ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
  ap.add_argument("npz", nargs="*", help="npz files to auto-group by model")
  ap.add_argument("--a", nargs="*", default=[]); ap.add_argument("--b", nargs="*", default=[])
  ap.add_argument("--label-a", default=None); ap.add_argument("--label-b", default=None)
  ap.add_argument("--pair", nargs=2, default=None, help="the two model labels to compare in auto-group mode")
  ap.add_argument("--tag", action="append", default=[], help="ROUTE=MODEL label for npz files without the v13 field")
  ap.add_argument("--include-stock", action="store_true", help="keep factory-LFA capture routes (the model does not steer)")
  ap.add_argument("--boot", type=int, default=1000); ap.add_argument("--seed", type=int, default=0)
  ap.add_argument("--min-cell-s", type=float, default=1.0,
                  help="seconds of the metric's exposure each model needs in a common cell (a 50 m cell is ~3.6 s at 50 km/h)")
  ap.add_argument("--rw-tq", type=float, default=100.0, help="hands-off torque limit of the re-wind corners (§153: 100 / 250)")
  ap.add_argument("--out-md", default=os.path.join(OUT_DIR, "model_ab.md"))
  ap.add_argument("--out-json", default=os.path.join(OUT_DIR, "model_ab.json"))
  a = ap.parse_args(argv)
  tree = os.path.realpath(TREE)
  for o in (a.out_md, a.out_json):
    ro = os.path.realpath(o)
    if ro == tree or ro.startswith(tree + os.sep):
      raise SystemExit(f"refusing to write {o}: inside the read-only tree {TREE}")
  tags = dict(t.split("=", 1) for t in a.tag)
  tags = {(k if len(k) == 8 else k.zfill(8)): v for k, v in tags.items()}

  seen = {}

  def load_all(paths):
    out = []
    for p in paths:
      if not RID_RE.match(os.path.basename(p)):
        print(f"skip {p}: not a <8 hex>.npz route file (copies such as .v11 / .truncated are not read)", file=sys.stderr); continue
      rid = route_id(p)
      if rid in seen:
        raise SystemExit(f"route {rid} given twice: {seen[rid]} and {p}")
      seen[rid] = p
      if rid in STOCK and not a.include_stock:
        print(f"skip {rid}: factory LFA capture drive (--include-stock to keep)", file=sys.stderr); continue
      try:
        r = load_route(p, tags, a.rw_tq)
      except (zipfile.BadZipFile, KeyError, ValueError, OSError, EOFError) as e:
        print(f"skip {rid}: {type(e).__name__}: {e}", file=sys.stderr); continue
      ms = sorted({x for x in r["meta"]["models"] if x})
      if len(ms) > 1 and rid not in tags:
        print(f"skip {rid}: mixed models {','.join(ms)}: split the route or --tag it", file=sys.stderr); continue
      for x in r["meta"]["model_notes"]:
        print(f"warning {rid}: {x}", file=sys.stderr)
      out.append(r)
      print(f"{r['meta']['rid']}: model {r['meta']['model']}, {r['meta']['active_min']:.1f} active min, corners {len(r['cor'])}", file=sys.stderr)
    return out
  if a.a or a.b:
    RA, RB = load_all(a.a), load_all(a.b)
    la = a.label_a or "A"; lb = a.label_b or "B"
  else:
    R = load_all(a.npz)
    groups = {}
    for r in R:
      groups.setdefault(r["meta"]["model"], []).append(r)
    if a.pair:
      la, lb = a.pair
    elif len(groups) == 2:
      la, lb = sorted(groups)
    else:
      raise SystemExit(f"auto-group found models {sorted(groups)}: name two with --pair, or use --a / --b / --tag")
    RA, RB = groups.get(la, []), groups.get(lb, [])
  if not RA or not RB:
    raise SystemExit("both groups need at least one route")
  res = run(RA, RB, la, lb, boot=a.boot, min_cell_s=a.min_cell_s, seed=a.seed)
  for o in (a.out_md, a.out_json):
    os.makedirs(os.path.dirname(os.path.abspath(o)), exist_ok=True)
  with open(a.out_md, "w") as f:
    f.write(markdown(res, la, lb))
  with open(a.out_json, "w") as f:
    json.dump(_jsonable(res), f, indent=1)
  print(f"wrote {a.out_md}, {a.out_json}", file=sys.stderr)
  return res


if __name__ == "__main__":
  main()
