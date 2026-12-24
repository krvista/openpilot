#!/usr/bin/env python3
"""Standing steering-quality scorecard for route_extract.py archives (post-drive only, no car code).

  steer_scorecard.py <archive.npz ...> --history <dir> [--ref last5 | --ref-build <commit>] [--json-only]
  steer_scorecard.py --history <dir> --by-build [--builds N] [--places]

Per drive: one JSON in the history directory (exposure, every metric, event lists with T - T[0], the drive's passes
through the place cells) and a printed scorecard: 1 coverage, 2 gates (FAIL with the time), 3 the metrics of ten
dimensions with the reference, the same-place difference and a verdict, 4 the events with their place.

Conventions (as route_extract.py): wheel angle + = left; curvature + = right turn; lane line y + = right;
offset = car position in the lane, + = right of the centre. Rows are 100 Hz.

Masks
  TF ("torque-free", NOT hands-off: a resting hand below the thresholds is inside it): lateral on, no press flag within
    +-1 s, 0.5 s mean |torque| < 60, v > 1 km/h.  "clean" TF adds: no blinker / lane change within +-3 s.
  straight: 2 s mean of |1 s mean measured curvature| < 4e-4 1/m, v > 15;  bend: |1 s mean curvature| >= 1.5e-3, v > 15.
  light hand: lateral on, no press flag, 0.5 s mean |torque| in [60, 120), no blinker within +-3 s.
  The hands-on-detection label of the car is used for ONE printed line (the precision of the TF mask) and nowhere else.

Minimum exposure (below it a metric is "thin" and gets no verdict): 20 s per speed-band cell, 30 s of straight runs
for the lane position, 0.15 TF hours for rates, 5 corners / shocks / releases, 3 lane changes.

Verdicts (direction per metric: the METRICS table)
  continuous, same place: >= 40 cells that this drive and the reference both passed torque-free at +-10 km/h in the same
    rain state; the median paired difference is more than 10 % of the reference median AND a two-sided sign test over
    the cells gives p < 0.05 (neighbouring cells of one drive are correlated, so that p is optimistic).
  continuous, not enough cells: more than 2 robust SD away from the reference median (the last five earlier drives that
    have the metric, or the drives of --ref-build). Robust SD = 1.4826 MAD over the earlier drives of the history once
    eight have the metric, else the default of the METRICS table (from the 75-drive baseline).
  rates: one-sided Poisson test of the drive's count at its exposure against the pooled reference rate
    ((events + 0.5) / exposure), p < 0.05.
  shares of counted cases (corners, shocks): one-sided binomial test of the drive's count among its cases against the
    pooled reference share ((count + 0.5) / (cases + 1)), p < 0.05.
  otherwise SAME.

Places: 30 m cells x 8 headings from the archive's position columns, relative to a random origin that exists only in
<history>/places.json. Place ids are opaque counters. Nothing printed, and nothing outside the history directory,
holds a coordinate; the JSON files hold cell indices relative to that origin. Archives without position columns:
the place features print "no position" and the rest works.
"""
import argparse
import glob
import json
import math
import os
import sys
import time
import warnings

import numpy as np

HALF_W = 0.94                                    # half car width, m
BANDS = (("lo", 0, 30, "<30"), ("b30", 30, 60, "30-60"), ("b60", 60, 90, "60-90"), ("b90", 90, 1000, "90+"))
BAND_LABEL = {b[0]: b[3] for b in BANDS}
MIN_CELL_S = 20.0                                # seconds per band cell
MIN_LANE_S = 30.0                                # seconds of straight runs for the lane position
MIN_RATE_H = 0.15                                # TF hours for a rate
MIN_CORNERS = 5
MIN_LC = 3
CELL_M = 30.0
MIN_PAIR_CELLS = 40
PAIR_REL = 0.10
P_LEVEL = 0.05
GATE_FORCE_DEG = 1.6
CORE = ("T", "v", "ang", "lat", "pressed", "tq_s", "gain", "k_meas")

# key, dimension, label, unit, direction, kind, per band, (default robust SD: relative, absolute floor), pass quantity
#   direction: low = lower is better, high = higher is better, zero = |x| lower is better, one = |x - 1| lower is better
#   kind: cont (continuous), rate (count / exposure hours, Poisson rule), share (count / cases, binomial rule)
METRICS = (
  ("lane_sd", 1, "lane offset SD (straight runs)", "m", "low", "cont", True, (0.25, 0.005), None),
  ("lane_wander", 1, "lane wander RMS (1-10 s)", "m", "low", "cont", True, (0.20, 0.003), None),
  ("lane_bias", 1, "lane bias (+ right)", "m", "zero", "cont", True, (0.0, 0.03), None),
  ("in_en", 2, "corner inner margin P10, entry", "m", "high", "cont", False, (0.0, 0.08), None),
  ("in_mid", 2, "corner inner margin P10, middle", "m", "high", "cont", False, (0.0, 0.08), None),
  ("in_ex", 2, "corner inner margin P10, exit", "m", "high", "cont", False, (0.0, 0.08), None),
  ("out_en", 2, "corner outer margin P10, entry", "m", "high", "cont", False, (0.0, 0.08), None),
  ("out_mid", 2, "corner outer margin P10, middle", "m", "high", "cont", False, (0.0, 0.08), None),
  ("out_ex", 2, "corner outer margin P10, exit", "m", "high", "cont", False, (0.0, 0.08), None),
  ("in_lt02", 2, "corners with inner margin < 0.2 m", "share", "low", "share", False, None, None),
  ("out_lt02", 2, "corners with outer margin < 0.2 m", "share", "low", "share", False, None, None),
  ("bus_rev_all", 3, "bus reversals, TF > 30 km/h", "/min", "low", "cont", False, (0.10, 2.0), "brev"),
  ("wh_rev_all", 3, "wheel reversals, TF > 30 km/h", "/min", "low", "cont", False, (0.20, 1.0), "wrev"),
  ("ang15_all", 3, "wheel 1-5 Hz RMS, TF > 30 km/h", "deg", "low", "cont", False, (0.15, 0.005), "ang15"),
  ("jerk_all", 3, "lateral jerk RMS, TF > 30 km/h", "m/s3", "low", "cont", False, (0.15, 0.005), "jerk"),
  ("bus_rev_st", 3, "bus reversals, straight", "/min", "low", "cont", True, (0.10, 2.0), "brev"),
  ("wh_rev_st", 3, "wheel reversals, straight", "/min", "low", "cont", True, (0.20, 1.0), "wrev"),
  ("ang15_st", 3, "wheel 1-5 Hz RMS, straight", "deg", "low", "cont", True, (0.15, 0.005), "ang15"),
  ("jerk_st", 3, "lateral jerk RMS, straight", "m/s3", "low", "cont", True, (0.15, 0.005), "jerk"),
  ("bus_rev_bd", 3, "bus reversals, bend", "/min", "low", "cont", True, (0.15, 2.0), "brev"),
  ("wh_rev_bd", 3, "wheel reversals, bend", "/min", "low", "cont", True, (0.20, 1.0), "wrev"),
  ("ang15_bd", 3, "wheel 1-5 Hz RMS, bend", "deg", "low", "cont", True, (0.20, 0.01), "ang15"),
  ("jerk_bd", 3, "lateral jerk RMS, bend", "m/s3", "low", "cont", True, (0.20, 0.01), "jerk"),
  ("yaw_model", 4, "yaw / model action, mid-corner", "ratio", "one", "cont", False, (0.0, 0.04), None),
  ("t50_yaw_req", 4, "half rise: yaw after request", "s", "low", "cont", False, (0.0, 0.08), None),
  ("t50_req_model", 4, "half rise: request after model", "s", "zero", "cont", False, (0.0, 0.08), None),
  ("drift_share", 4, "corner entries drifting out > 0.15 m", "share", "low", "share", False, None, None),
  ("place_dev", 5, "|offset - place median|, repeat cells", "m", "low", "cont", False, (0.20, 0.004), "absoff"),
  ("shock_halve", 6, "shocks that halve the gain", "share", "low", "share", False, None, None),
  ("crest_rate", 6, "crest request swings > 1.0 m/s2", "/TF h", "low", "rate", False, None, None),
  ("interv_rate", 7, "interventions after TF driving", "/TF h", "low", "rate", False, None, None),
  ("release_rate", 7, "wheel rate P90 after release", "deg/s", "low", "cont", False, (0.30, 3.0), None),
  ("light_ratio", 7, "light hand / TF wheel 1-5 Hz RMS", "ratio", "low", "cont", False, (0.30, 0.3), None),
  ("gain_loss_rate", 8, "TF gain loss (gain < 0.3)", "/TF h", "low", "rate", False, None, None),
  ("tx_reject_rate", 8, "TX reject episodes", "/lat h", "low", "rate", False, None, None),
  ("opening_rate", 9, "lane-opening swings > 0.5 m/s2", "/TF h", "low", "rate", False, None, None),
  ("lc_press", 9, "lane change: press share of its time", "share", "low", "cont", False, (0.0, 0.10), None),
  ("pmin_lt05", 10, "time with line probability < 0.5", "share", "low", "cont", True, (0.50, 0.01), None),
  ("cdiff_rms", 10, "model vs factory lane centre, RMS", "m", "low", "cont", True, (0.25, 0.005), None),
  ("wdiff_rms", 10, "model vs factory lane width, RMS", "m", "low", "cont", True, (0.20, 0.01), None),
)
DIMS = {1: "D1 straight lane position", 2: "D2 corner line", 3: "D3 smoothness", 4: "D4 responsiveness", 5: "D5 consistency",
        6: "D6 disturbances", 7: "D7 driver interaction", 8: "D8 availability", 9: "D9 special situations", 10: "D10 perception"}
# columns a metric needs beyond the core ones; a missing one makes the metric "n/a"
FCAM = ("fcam_l", "fcam_r", "fcam_ql", "fcam_qr")
LINES = ("ll_y_l", "ll_y_r", "ll_p_l", "ll_p_r")
NEEDS = {"lane_sd": FCAM, "lane_wander": FCAM, "lane_bias": FCAM, "in_en": FCAM, "in_mid": FCAM, "in_ex": FCAM, "out_en": FCAM, "out_mid": FCAM,
         "out_ex": FCAM, "in_lt02": FCAM, "out_lt02": FCAM, "drift_share": FCAM, "place_dev": FCAM + ("gps_lat", "gps_lon"),
         "jerk_all": ("yaw",), "jerk_st": ("yaw",), "jerk_bd": ("yaw",), "yaw_model": ("k_model",), "t50_yaw_req": ("k_ctrl",),
         "t50_req_model": ("k_ctrl", "k_model"), "crest_rate": ("pose_pitch", "k_ctrl"), "tx_reject_rate": ("tx_reject",),
         "opening_rate": LINES + ("k_ctrl",), "lc_press": ("lcs",), "pmin_lt05": ("ll_p_l", "ll_p_r"), "cdiff_rms": FCAM + LINES, "wdiff_rms": FCAM + LINES}
EVENT_KINDS = (("corner_in", "corner: inner margin < 0.2 m"), ("corner_out", "corner: outer margin < 0.2 m"), ("drift", "corner entry: drifts out > 0.2 m"),
               ("intervention", "intervention after TF driving"), ("gain_loss", "TF gain loss"), ("opening", "lane opening with a request swing > 0.5 m/s2"),
               ("crest", "crest with a request swing > 1.0 m/s2"), ("shock", "shock that halves the gain"))


# ------------------------------------------------------------------ small helpers
def runs(m):
  """[(start, end)] of the True runs of a mask."""
  d = np.diff(np.r_[0, np.asarray(m, np.int8), 0])
  return list(zip(np.flatnonzero(d == 1), np.flatnonzero(d == -1), strict=True))


def ma(x, n):
  """Centred moving mean over n rows (NaN counted as 0), shortened at the ends."""
  n = int(n)
  x = np.asarray(x, float)
  if n <= 1:
    return x
  c = np.cumsum(np.r_[0.0, np.nan_to_num(x)])
  h = n // 2
  i0 = np.clip(np.arange(len(x)) - h, 0, len(x))
  i1 = np.clip(np.arange(len(x)) - h + n, 0, len(x))
  return (c[i1] - c[i0]) / np.maximum(i1 - i0, 1)


def dil(m, n):
  """True within +-n rows of a True row."""
  return ma(np.asarray(m, float), 2 * n + 1) > 0


def rms(x):
  x = np.asarray(x, float)
  x = x[np.isfinite(x)]
  return float(np.sqrt(np.mean(x * x))) if len(x) else None


def pct(x, p):
  x = np.asarray([v for v in x if v is not None], float) if isinstance(x, (list, tuple)) else np.asarray(x, float)
  x = x[np.isfinite(x)]
  return float(np.percentile(x, p)) if len(x) else None


def hyst_rev(x, h):
  """Row indices where x turns back by more than the hysteresis h after having moved the other way by more than h."""
  out = []
  if len(x) == 0:
    return np.array(out, int)
  lo = hi = ext = x[0]                                           # lo / hi: the range before the first direction is known
  d = 0
  for i, xi in enumerate(x.tolist()):
    if d == 0:
      lo, hi = min(lo, xi), max(hi, xi)
      if xi < hi - h:
        d, ext = -1, xi
      elif xi > lo + h:
        d, ext = 1, xi
    elif d > 0:
      if xi > ext:
        ext = xi
      elif xi < ext - h:
        out.append(i)
        d, ext = -1, xi
    else:
      if xi < ext:
        ext = xi
      elif xi > ext + h:
        out.append(i)
        d, ext = 1, xi
  return np.array(out, int)


def band_pass_1_5(x):
  """Zero-phase 2nd-order Butterworth band-pass 1-5 Hz at 100 Hz."""
  from scipy.signal import butter, sosfiltfilt
  if len(x) < 30:
    return np.zeros(len(x))
  return sosfiltfilt(butter(2, [1.0, 5.0], btype="band", fs=100, output="sos"), np.nan_to_num(x))


def poisson_p(k, mu):
  """(P(X >= k), P(X <= k)) for X ~ Poisson(mu)."""
  if mu <= 0:
    return (1.0 if k == 0 else 0.0), 1.0
  term = math.exp(-mu)
  le = 0.0
  for i in range(int(k) + 1):
    if i:
      term *= mu / i
    le += term
  return min(1.0, max(0.0, 1.0 - le + term)), min(1.0, le)


def binom_p(k, n, p):
  """(P(X >= k), P(X <= k)) for X ~ Binomial(n, p)."""
  p = min(max(p, 1e-12), 1 - 1e-12)
  pm = [math.exp(math.lgamma(n + 1) - math.lgamma(i + 1) - math.lgamma(n - i + 1) + i * math.log(p) + (n - i) * math.log(1 - p)) for i in range(n + 1)]
  return min(1.0, sum(pm[k:])), min(1.0, sum(pm[:k + 1]))


def sign_test_p(n_low, n_high):
  """Two-sided sign test: n_low cells where the drive is lower, n_high where it is higher (ties left out)."""
  n = n_low + n_high
  if n == 0:
    return 1.0
  k = min(n_low, n_high)
  logs = [math.lgamma(n + 1) - math.lgamma(i + 1) - math.lgamma(n - i + 1) - n * math.log(2.0) for i in range(k + 1)]
  return min(1.0, 2.0 * sum(math.exp(v) for v in logs))


def order_key(name):
  """Drives sort by their counter (the archive's file name read as a hexadecimal number), else by name."""
  try:
    return (0, int(name, 16), name)
  except ValueError:
    return (1, 0, name)


def mkey(key, band=None):
  return key if band is None else "%s.%s" % (key, band)


def metric_keys():
  for m in METRICS:
    for b in ([x[0] for x in BANDS] if m[6] else [None]):
      yield mkey(m[0], b), m[0], b


SPEC = {m[0]: m for m in METRICS}


# ------------------------------------------------------------------ one drive
class Cols:
  """Columns of an archive with defaults; remembers which were missing."""

  def __init__(self, d):
    self.d = d
    self.files = set(d.files if hasattr(d, "files") else d.keys())
    self.n = len(d["T"])
    self.missing = set()

  def has(self, k):
    return k in self.files and np.shape(self.d[k]) == (self.n,)

  def get(self, k, default=0.0, dtype=float):
    if self.has(k):
      a = np.asarray(self.d[k])
      try:
        return a.astype(dtype)
      except (TypeError, ValueError):
        pass
    self.missing.add(k)
    return np.full(self.n, default).astype(dtype)

  def scalar(self, k, default=""):
    if k in self.files:
      try:
        return str(np.asarray(self.d[k]).item() if np.ndim(self.d[k]) == 0 else self.d[k])
      except (TypeError, ValueError):
        pass
    return default


def analyse(d, name):
  """All per-drive numbers of one archive (a dict of arrays or an open npz). Returns the JSON record (no verdicts)."""
  with warnings.catch_warnings(), np.errstate(all="ignore"):
    warnings.simplefilter("ignore")
    return _analyse(d, name)


def _analyse(d, name):
  files = set(d.files if hasattr(d, "files") else d.keys())
  lost = [k for k in CORE if k not in files]
  if lost:
    raise ValueError("archive lacks core column(s) %s" % ", ".join(lost))
  c = Cols(d)
  n = c.n
  if n < 1000:
    raise TooShort("archive shorter than 10 s")
  T = np.asarray(d["T"], float)
  t = T - T[0]
  v = np.nan_to_num(c.get("v"))
  vm = np.maximum(v / 3.6, 0.1)
  ang = np.nan_to_num(c.get("ang"))
  lat = np.nan_to_num(c.get("lat")) > 0
  passive = c.scalar("passive", "False") == "True"
  if passive:                                                   # factory lane following drives: the factory system steers
    lat = (c.get("lfa_sym") == 2) & (np.nan_to_num(c.get("cb_gain")) > 0.3) & (v > 1)
  pr = np.nan_to_num(c.get("pressed")) > 0
  tq = np.nan_to_num(c.get("tq_s"))
  atq = np.abs(tq)
  tqm = ma(atq, 50)
  gain = np.nan_to_num(c.get("gain"))
  wire = np.nan_to_num(c.get("wire")) if c.has("wire") else ang
  bus = c.get("tx_step_angle", np.nan) if c.has("tx_step_angle") else np.full(n, np.nan)
  bus = np.where(np.isfinite(bus), bus, wire)
  if passive:
    bus = np.nan_to_num(c.get("cb_req"))
    gain = np.nan_to_num(c.get("cb_gain"))
  if c.has("tx_step_gain"):
    g2 = c.get("tx_step_gain")
    gain = np.where(np.isfinite(g2), g2, gain)
  kmeas = np.nan_to_num(c.get("k_meas"))
  kctrl = np.nan_to_num(c.get("k_ctrl"))
  kmod = np.nan_to_num(c.get("k_model"))
  yaw = np.radians(np.nan_to_num(c.get("yaw")))
  lcs = np.nan_to_num(c.get("lcs")) != 0
  blink = (np.nan_to_num(c.get("lb")) > 0) | (np.nan_to_num(c.get("rb")) > 0) | lcs
  if c.has("blink_state"):
    blink |= np.nan_to_num(c.get("blink_state")) > 0
  nolc = ~dil(blink, 300)
  fl, fr = c.get("fcam_l"), c.get("fcam_r")
  ql, qr = c.get("fcam_ql", -1), c.get("fcam_qr", -1)
  okl = (ql >= 2) & (fl < -0.3) & (fl > -2.02)
  okr = (qr >= 2) & (fr > 0.3) & (fr < 2.02)
  fok = okl & okr
  foff = np.where(fok, -(fl + fr) / 2, np.nan)
  fw = np.where(fok, fr - fl, np.nan)
  fv = fok & (fw > 2.5) & (fw < 4.3)
  yl, yr = c.get("ll_y_l", np.nan), c.get("ll_y_r", np.nan)
  pl, prr = c.get("ll_p_l", np.nan), c.get("ll_p_r", np.nan)
  pmin = np.minimum(pl, prr)
  mw = yr - yl
  moff = -(yl + yr) / 2
  hod = c.get("hod", -1, int) if c.has("hod") else np.full(n, -1)
  rain = np.zeros(n, bool)
  for k in ("wiper_mode", "wiper", "rain_act"):
    if c.has(k):
      rain |= np.nan_to_num(c.get(k)) > 0
  pitch = np.nan_to_num(c.get("pose_pitch"))
  brake = np.nan_to_num(c.get("brake")) > 0
  gear = np.nan_to_num(c.get("gear", 2))
  txrej = np.nan_to_num(c.get("tx_reject")) > 0
  fault = np.nan_to_num(c.get("mdps_fault")) != 0
  la, lo = c.get("gps_lat"), c.get("gps_lon")
  missing = sorted(c.missing)

  # ---- masks
  hand_near = dil(pr, 100)
  TF = lat & ~hand_near & (tqm < 60) & (v > 1)
  TFc = TF & nolc
  LH = lat & ~pr & (tqm >= 60) & (tqm < 120) & nolc
  kr = ma(np.where(v > 15, kmeas, 0), 100)
  kr2 = ma(np.abs(kr), 200)
  straight = (kr2 < 4e-4) & (v > 15)
  bend = (np.abs(kr) >= 1.5e-3) & (v > 15)

  # ---- derived series
  ang15 = band_pass_1_5(ang)
  ays = ma(yaw * vm, 20)
  jerk = np.r_[np.zeros(10), (ays[20:] - ays[:-20]) / 0.2, np.zeros(10)]
  wrate = np.r_[0, np.diff(ma(ang, 5))] * 100
  st = np.diff(np.round(bus * 10))
  nz = np.flatnonzero(st != 0)
  sg = np.sign(st[nz])
  brev = np.zeros(n, bool)
  brev[nz[1:][sg[1:] != sg[:-1]] + 1] = True                     # a 0.1 deg bus step against the previous step
  wrev = np.zeros(n, bool)
  wrev[hyst_rev(ang, 0.3)] = True                               # wheel reversal with 0.3 deg hysteresis
  actl = kctrl * vm * vm
  L = 19
  ferr = ang - np.r_[np.full(L, bus[0]), bus[:-L]]
  ferr_hp = ferr - ma(ferr, 300)

  M = {}

  def put(key, band, value, n_exp, enough=True):
    k = mkey(key, band)
    if any(x in missing for x in NEEDS.get(key, ())):
      M[k] = dict(v=None, st="n/a", n=0)
    elif not enough or value is None or not np.isfinite(value):
      M[k] = dict(v=None, st="thin", n=float(n_exp))
    else:
      M[k] = dict(v=float(value), st="ok", n=float(n_exp))

  def put_rate(key, count, hours):
    if any(x in missing for x in NEEDS.get(key, ())):
      M[key] = dict(v=None, st="n/a", n=0, k=0, e=0.0)
    else:
      ok = hours >= MIN_RATE_H
      M[key] = dict(v=float(count / hours) if ok else None, st="ok" if ok else "thin", n=float(hours), k=int(count), e=float(hours))

  def put_share(key, flags):
    cases = len(flags)
    if any(x in missing for x in NEEDS.get(key, ())):
      M[key] = dict(v=None, st="n/a", n=0, k=0)
    else:
      ok = cases >= MIN_CORNERS
      M[key] = dict(v=float(np.mean(flags)) if ok else None, st="ok" if ok else "thin", n=cases, k=int(np.sum(flags)))

  # ---- exposure
  tf_h = float(TF.sum() / 360000.0)
  lat_h = float(lat.sum() / 360000.0)
  X = dict(dur_min=float(t[-1] / 60), moving_s=float((v > 1).sum() / 100), lat_h=lat_h, tf_h=tf_h, tfc_h=float(TFc.sum() / 360000.0),
           light_s=float(LH.sum() / 100), press_s=float((pr & lat).sum() / 100), rain_share=float((rain & lat).sum() / max(lat.sum(), 1)), band={})
  for bn, a, b, _ in BANDS:
    vb = (v >= a) & (v < b)
    X["band"][bn] = dict(lat_s=float((lat & vb).sum() / 100), tf_s=float((TF & vb).sum() / 100), tfc_s=float((TFc & vb).sum() / 100))
  if (hod >= 0).any():                                           # the label: for this printout only
    m = lat & (hod >= 0) & (hod != 7) & (v > 1)
  if (hod >= 0).any() and m.any():
    X["label"] = dict(precision=float(((hod == 0) & TF & m).sum() / max((TF & m).sum(), 1)),
        recall=float(((hod == 0) & TF & m).sum() / max(((hod == 0) & m).sum(), 1)),
                      label_s=float(m.sum() / 100))
  info = {}

  # ---- D1, D3, D10 per band
  def smooth(m, band, tag):
    s = m.sum() / 100.0
    ok = s >= MIN_CELL_S
    mn = max(s / 60.0, 1e-9)
    put("bus_rev_" + tag, band, brev[m].sum() / mn if ok else None, s, ok)
    put("wh_rev_" + tag, band, wrev[m].sum() / mn if ok else None, s, ok)
    put("ang15_" + tag, band, rms(ang15[m]) if ok else None, s, ok)
    put("jerk_" + tag, band, rms(jerk[m]) if ok else None, s, ok)

  for bn, a, b, _ in BANDS:
    vb = (v >= a) & (v < b)
    smooth(TFc & vb & straight, bn, "st")
    smooth(TFc & vb & bend, bn, "bd")
    m = TFc & vb
    s = m.sum() / 100.0
    ok = s >= MIN_CELL_S
    put("pmin_lt05", bn, float((pmin[m] < 0.5).mean()) if ok else None, s, ok)
    mm = m & fok & np.isfinite(mw)
    ok2 = ok and mm.sum() > 500
    wd, cd = (mw - fw)[mm], (moff - foff)[mm]
    put("wdiff_rms", bn, rms(wd - np.median(wd)) if ok2 else None, mm.sum() / 100.0, ok2)
    put("cdiff_rms", bn, rms(cd - np.median(cd)) if ok2 else None, mm.sum() / 100.0, ok2)
    # lane position: clean TF straight runs of >= 10 s with both factory lines, 3 s cut at each end of the band-passed part
    m = TFc & vb & straight & fv
    offs, hps, cross, dur = [], [], 0, 0.0
    for i0, i1 in runs(m):
      if i1 - i0 < 1000:
        continue
      x = foff[i0:i1]
      xs = ma(x, 100)
      hp = (xs - ma(xs, 1000))[300:-300]
      if len(hp) < 300:
        continue
      offs.append(x)
      hps.append(hp)
      cross += int((np.diff(np.sign(hp)) != 0).sum())
      dur += len(hp) / 100.0
    ok = bool(offs) and dur >= MIN_LANE_S
    xo = np.concatenate(offs) if offs else np.zeros(0)
    put("lane_sd", bn, float(np.std(xo)) if ok else None, dur, ok)
    put("lane_wander", bn, rms(np.concatenate(hps)) if ok else None, dur, ok)
    put("lane_bias", bn, float(np.median(xo)) if ok else None, dur, ok)
    if ok:
      info["lane_period_s." + bn] = float(2 * dur / max(cross, 1))
      info["lane_run_s." + bn] = float(len(xo) / 100.0)
  smooth(TFc & (v >= 30), None, "all")

  # ---- corners (|1 s mean curvature| > 2e-3 for >= 2 s, v > 30, lateral on, no blinker)
  C = []
  for i0, i1 in runs((np.abs(kr) > 2e-3) & (v > 30)):
    if i1 - i0 < 200 or i0 < 400 or i1 > n - 400:
      continue
    if lat[i0 - 200:i1].mean() < 0.98 or blink[i0 - 300:i1 + 100].any():
      continue
    S = 1 if np.mean(kr[i0:i1]) > 0 else -1                      # +1 = right turn
    fin = np.where(fv, fr - HALF_W, np.nan) if S > 0 else np.where(fv, -fl - HALF_W, np.nan)
    fou = np.where(fv, -fl - HALF_W, np.nan) if S > 0 else np.where(fv, fr - HALF_W, np.nan)
    q1, q3 = i0 + (i1 - i0) // 4, i1 - (i1 - i0) // 4
    ph = dict(en=(i0 - 150, i0 + 50), mid=(q1, q3), ex=(i1 - 50, i1 + 150), all=(i0 - 150, i1 + 150))

    def p10(x, w):
      y0 = x[w[0]:w[1]]
      y = y0[np.isfinite(y0)]
      return float(np.percentile(y, 10)) if len(y) >= 0.6 * len(y0) and len(y) > 50 else None
    e = dict(t=float(t[i0]), dur=float((i1 - i0) / 100), S=S, v=float(v[i0:i1].mean()), ay=float(np.abs(kr[i0:i1] * vm[i0:i1] ** 2).max()),
             tf=float(TF[i0 - 200:i1].mean()), press=bool(pr[i0 - 100:i1 + 100].any()), rain=bool(rain[i0]), row=int((i0 + i1) // 2))
    for p_, w in ph.items():
      e["in_" + p_] = p10(fin, w)
      e["out_" + p_] = p10(fou, w)
    oo = -S * np.where(fok, foff, np.nan)                        # offset toward the outside of the turn
    w0 = oo[i0 - 250:i0 - 150]
    seg = oo[i0 - 50:i0 + 200]
    if np.isfinite(w0).sum() > 30 and np.isfinite(seg).sum() > 100:
      e["drift_out"] = float(np.nanmax(seg) - np.nanmedian(w0))
    km, kmo = np.median(kmeas[q1:q3]), np.median(kmod[q1:q3])
    e["yaw_model"] = float(km / kmo) if abs(kmo) > 1e-3 else None

    def t50(x):
      lev = 0.5 * abs(np.median(x[q1:q3]))
      w = np.flatnonzero(ma(x * S, 20)[i0 - 300:q3] > lev)
      return float((w[0] - 300) / 100) if len(w) and w[0] > 0 else None
    e["t50_model"], e["t50_ctrl"], e["t50_meas"] = t50(kmod), t50(kctrl), t50(kmeas)
    C.append(e)
  tfc_ = [e for e in C if e["tf"] >= 0.9 and not e["press"]]
  nc = len(tfc_)

  def cvals(k):
    return [e[k] for e in tfc_ if e.get(k) is not None]

  for side in ("in", "out"):
    for p_ in ("en", "mid", "ex"):
      x = cvals("%s_%s" % (side, p_))
      put("%s_%s" % (side, p_), None, pct(x, 10) if len(x) >= MIN_CORNERS else None, len(x), len(x) >= MIN_CORNERS)
    put_share(side + "_lt02", [x < 0.2 for x in cvals(side + "_all")])
  x = cvals("yaw_model")
  put("yaw_model", None, pct(x, 50), len(x), len(x) >= MIN_CORNERS)
  x = [e["t50_meas"] - e["t50_ctrl"] for e in tfc_ if e["t50_meas"] is not None and e["t50_ctrl"] is not None]
  put("t50_yaw_req", None, pct(x, 50), len(x), len(x) >= MIN_CORNERS)
  x = [e["t50_ctrl"] - e["t50_model"] for e in tfc_ if e["t50_model"] is not None and e["t50_ctrl"] is not None]
  put("t50_req_model", None, pct(x, 50), len(x), len(x) >= MIN_CORNERS)
  put_share("drift_share", [x > 0.15 for x in cvals("drift_out")])
  info["corners"] = len(C)
  info["corners_tf"] = nc

  # ---- press episodes (rising edge of the press flag, lateral on for 2 s before, v >= 20, merged over 3 s)
  P = []
  last = -1e9
  for i in np.flatnonzero(pr[1:] & ~pr[:-1]) + 1:
    if i < 300 or i > n - 300 or lat[i - 200:i].mean() < 0.95 or v[i] < 20:
      continue
    if t[i] - last < 3:
      last = t[i]
      continue
    last = t[i]
    j = i
    while j < n - 1 and (pr[j] or pr[j:j + 100].any()):
      j += 1
    F = np.abs(gain[i:j + 1] * (bus[i:j + 1] - ang[i:j + 1]))
    e = dict(t=float(t[i]), v=float(v[i]), dur=float((j - i) / 100), free2s=bool(TF[i - 320:i - 105].mean() > 0.95), blink=bool(blink[i - 300:i + 300].any()),
             bend=bool(np.abs(kr[i - 100:i + 50]).max() > 1.5e-3), tq_peak=float(atq[i:j + 1].max()), force_mean=float(np.mean(F)),
                 force_p95=float(np.percentile(F, 95)),
             rain=bool(rain[i]), row=int(i))
    if j < n - 400 and lat[j:j + 300].all() and not blink[j:j + 300].any():
      e["release_rate"] = float(np.abs(wrate[j:j + 200]).max())  # peak wheel rate in the 2 s after the hand leaves
    P.append(e)
  iv = [e for e in P if e["free2s"] and not e["blink"]]
  put_rate("interv_rate", len(iv), tf_h)
  x = [e["release_rate"] for e in P if "release_rate" in e]
  put("release_rate", None, pct(x, 90), len(x), len(x) >= MIN_CORNERS)
  ml = LH & (v >= 30)
  mt = TFc & (v >= 30)
  okl_ = ml.sum() >= MIN_CELL_S * 100 and mt.sum() >= MIN_CELL_S * 100
  put("light_ratio", None, (rms(ang15[ml]) / max(rms(ang15[mt]), 1e-6)) if okl_ else None, ml.sum() / 100.0, okl_)

  # ---- availability
  tfa = lat & ~pr & (tqm < 60) & (v > 30)
  prevmax = np.r_[np.zeros(100), np.maximum.reduce([gain[k:n - 100 + k] for k in range(0, 100, 10)])]
  GL = []
  for i0, i1 in runs(tfa & (gain < 0.3)):
    if i1 - i0 < 5 or i0 < 150 or prevmax[i0] < 0.6 or not lat[max(i0 - 100, 0):i0].all():
      continue
    GL.append(dict(t=float(t[i0]), dur=float((i1 - i0) / 100), gain_min=float(gain[i0:i1].min()), v=float(v[i0]), bend=bool(abs(kr[i0]) > 1.5e-3),
                   blink=bool(blink[i0 - 100:i1 + 100].any()), tq_peak=float(atq[max(i0 - 30, 0):i1].max()), row=int(i0)))
  put_rate("gain_loss_rate", sum(not e["blink"] for e in GL), tf_h)
  LE = []
  for _, i1 in runs(lat):
    if i1 >= n - 50 or v[i1 - 1] < 20:
      continue
    w = slice(max(i1 - 150, 0), min(i1 + 50, n))
    why = [k for k, m in (("brake", brake[w].any()), ("press", pr[w].any()), ("blinker", blink[w].any()), ("gear", len(np.unique(gear[w])) > 1)) if m]
    LE.append(dict(t=float(t[i1 - 1]), v=float(v[i1 - 1]), why=why, row=int(i1 - 1)))
  rr = runs(txrej)
  M["tx_reject_rate"] = (dict(v=None, st="n/a", n=0, k=0, e=0.0) if "tx_reject" in missing else
                         dict(v=float(len(rr) / lat_h) if lat_h >= MIN_RATE_H else None, st="ok" if lat_h >= MIN_RATE_H else "thin", n=lat_h, k=len(rr),
                             e=lat_h))
  info["tx_reject_rows"] = int(txrej.sum())
  info["mdps_fault_rows"] = int(fault.sum())
  info["mdps_fault_t"] = [float(t[a]) for a, b in runs(fault)][:20]

  # ---- shocks (torque step > 150 in 50 ms with no hand) and crests (1 s pitch change > 1 deg)
  SH = []
  dtq = np.abs(tq - np.r_[np.zeros(5), tq[:-5]])
  lastt = -9
  for i0, _ in runs(lat & ~hand_near & (v > 30) & (dtq > 150) & (ma(atq, 200) < 60)):
    if t[i0] - lastt < 2 or i0 < 300 or i0 > n - 300:
      continue
    lastt = t[i0]
    gpre = float(np.median(gain[i0 - 100:i0 - 10]))
    gmin = float(gain[i0:i0 + 80].min())
    SH.append(dict(t=float(t[i0]), v=float(v[i0]), tq_peak=float(atq[i0 - 5:i0 + 30].max()), gain_pre=gpre, gain_min=gmin,
        halved=bool(gpre > 0.5 and gmin < 0.5 * gpre),
                   wheel_excursion=float(np.abs(ferr_hp[i0:i0 + 100]).max()), row=int(i0)))
  put_share("shock_halve", [e["halved"] for e in SH])
  CR = []
  pc = np.degrees(pitch - np.r_[np.full(100, pitch[0]), pitch[:-100]])
  lastt = -9
  for i0, i1 in runs(TFc & (v > 50) & (np.abs(pc) > 1.0)):
    if t[i0] - lastt < 4 or i0 < 300 or i0 > n - 400:
      continue
    lastt = t[i0]
    CR.append(dict(t=float(t[i0]), v=float(v[i0]), pitch_change=float(pc[i0:i1].max() if pc[i0] > 0 else pc[i0:i1].min()),
                   swing=float(np.max(np.abs(actl[i0 - 100:i0 + 300] - np.median(actl[i0 - 200:i0 - 100])))), row=int(i0)))
  put_rate("crest_rate", sum(e["swing"] > 1.0 for e in CR), tf_h)

  # ---- lane openings (model lane width + 0.6 m within 2 s) and lane changes
  LO = []
  ws = ma(np.nan_to_num(np.where((pl > 0.3) & (prr > 0.3), mw, np.nan), nan=3.2), 30)
  dw = ws - np.r_[np.full(200, ws[0]), ws[:-200]]
  lastt = -9
  for i0, i1 in runs(lat & (v > 30) & (dw > 0.6)):
    if t[i0] - lastt < 5 or i0 < 400 or i0 > n - 400:
      continue
    lastt = t[i0]
    a1 = actl[i0 - 250:i0 + 250]
    LO.append(dict(t=float(t[i0]), v=float(v[i0]), widening=float(dw[i0:i1].max()), swing=float(np.max(np.abs(a1[100:] - a1[:-100]))),
                   tf=bool(TF[i0 - 250:i0 + 250].mean() > 0.9), blink=bool(blink[i0 - 300:i0 + 300].any()), row=int(i0)))
  put_rate("opening_rate", sum(e["tf"] and not e["blink"] and e["swing"] > 0.5 for e in LO), tf_h)
  LC = []
  for i0, i1 in runs(lcs & lat):
    if i1 - i0 < 100 or i0 < 300 or i1 > n - 300:
      continue
    LC.append(dict(t=float(t[i0]), dur=float((i1 - i0) / 100), v=float(v[i0]), press=float(pr[i0:i1].mean()), row=int(i0)))
  put("lc_press", None, float(np.mean([e["press"] for e in LC])) if len(LC) >= MIN_LC else None, len(LC), len(LC) >= MIN_LC)

  # ---- gates
  G = []
  for e in tfc_:
    for side, word in (("in", "inner"), ("out", "outer")):
      if e.get(side + "_all") is not None and e[side + "_all"] < 0:
        G.append(dict(gate="corner_" + side, t=e["t"], detail="TF corner at %.0f km/h: %s margin %.2f m" % (e["v"], word, e[side + "_all"])))
  for e in LE:
    if not e["why"]:
      G.append(dict(gate="lat_end", t=e["t"], detail="lateral ended at %.0f km/h without brake, press, blinker or gear change" % e["v"]))
  if fault.any():
    G.append(dict(gate="mdps_fault", t=float(t[np.flatnonzero(fault)[0]]), detail="MDPS fault in %d rows" % int(fault.sum())))
  for e in GL:
    if not e["blink"] and e["tq_peak"] < 120:
      G.append(dict(gate="gain_loss", t=e["t"], detail="TF gain %.2f for %.2f s at %.0f km/h, torque peak %.0f" % (e["gain_min"], e["dur"], e["v"],
          e["tq_peak"])))
  for e in P:
    if e["force_p95"] > GATE_FORCE_DEG:
      G.append(dict(gate="press_force", t=e["t"], detail="press at %.0f km/h: P95 of gain x |bus - wheel| %.2f deg" % (e["v"], e["force_p95"])))
  G.sort(key=lambda g: g["t"])

  # ---- 5 Hz reduced series -> passes through the place cells (raw positions never leave this function)
  s = slice(0, n, 20)
  red = dict(t=t[s], v=v[s], foff=ma(np.nan_to_num(foff), 20)[s], fok=ma(fok.astype(float), 20)[s] > 0.9, tf=ma(TFc.astype(float), 20)[s] > 0.95, kr=kr[s],
      rain=rain[s],
             ang15=np.sqrt(ma(ang15 ** 2, 100))[s], jerk=np.sqrt(ma(jerk ** 2, 100))[s], brev=ma(brev.astype(float), 500)[s] * 6000,
                 wrev=ma(wrev.astype(float), 500)[s] * 6000)
  has_pos = c.has("gps_lat") and c.has("gps_lon") and bool((np.isfinite(la) & (la != 0)).any())
  R = dict(drive=name, commit=c.scalar("commit", "?"), model=c.scalar("model_name", ""), version=int(float(c.scalar("version", "0") or 0)), passive=passive,
      rows=int(n),
           has_pos=has_pos, missing=missing, exposure=X, metrics=M, info=info, gates=G,
           events=dict(corners=C, presses=P, gain_loss=GL, lat_ends=LE, shocks=SH, crests=CR, openings=LO, lanechanges=LC))
  R["_red"] = red
  R["_pos"] = (la[s], lo[s]) if has_pos else None
  return R


# ------------------------------------------------------------------ places
def load_places(hdir, first_pos=None):
  """The place table of a history directory. The origin is the first position seen plus a random shift of up to
  +-0.2 degrees, drawn once; it is stored only here."""
  path = os.path.join(hdir, "places.json")
  if os.path.exists(path):
    with open(path) as f:
      return json.load(f)
  if first_pos is None:
    return None
  rng = np.random.default_rng()
  return dict(origin=[float(first_pos[0] + rng.uniform(-0.2, 0.2)), float(first_pos[1] + rng.uniform(-0.2, 0.2))], next=1, places=[])


def save_places(hdir, pt):
  with open(os.path.join(hdir, "places.json"), "w") as f:
    json.dump(pt, f)


def passes_of(R, pt):
  """Cuts the 5 Hz series into passes through cells (cell x, cell y, heading octant) and gives each event its cell."""
  red = R.pop("_red")
  pos = R.pop("_pos")
  keys = ("cx", "cy", "h", "t", "v", "tf", "rain", "kr", "ang15", "jerk", "brev", "wrev", "off")
  R["passes"] = {k: [] for k in keys}
  if pos is None or pt is None:
    R["has_pos"] = False
    return
  la, lo = pos
  la0, lo0 = pt["origin"]
  ok = np.isfinite(la) & np.isfinite(lo) & (la != 0) & (np.abs(la - la0) < 3)
  x = np.where(ok, (lo - lo0) * 111320 * np.cos(np.radians(la0)), 0.0)
  y = np.where(ok, (la - la0) * 110540, 0.0)
  dx = np.r_[np.zeros(5), x[5:] - x[:-5]]
  dy = np.r_[np.zeros(5), y[5:] - y[:-5]]
  step = np.hypot(dx, dy)
  mv = (step > 2.0) & (step < 60) & ok & np.r_[np.zeros(5, bool), ok[:-5]]
  ho = np.round(np.arctan2(dy, dx) / (np.pi / 4)).astype(int) % 8
  cx, cy = np.round(x / CELL_M).astype(int), np.round(y / CELL_M).astype(int)
  key = (cx * 100003 + cy) * 8 + ho
  key[~mv] = -1
  ch = np.r_[np.flatnonzero(np.r_[True, key[1:] != key[:-1]]), len(key)]
  P = R["passes"]
  for a, b in zip(ch[:-1], ch[1:], strict=True):
    if key[a] == -1 or b - a < 2:
      continue
    sl = slice(a, b)
    m = red["tf"][sl] & red["fok"][sl]
    off = float(red["foff"][sl][m].mean()) if m.sum() >= 2 and m.mean() > 0.8 else None
    vals = (int(cx[a]), int(cy[a]), int(ho[a]), round(float(red["t"][a]), 1), round(float(red["v"][sl].mean()), 1), bool(red["tf"][sl].mean() > 0.95),
        bool(red["rain"][sl].any()),
            round(float(red["kr"][sl].mean()), 6), round(float(red["ang15"][sl].mean()), 4), round(float(red["jerk"][sl].mean()), 4),
                round(float(red["brev"][sl].mean()), 1),
            round(float(red["wrev"][sl].mean()), 1), None if off is None else round(off, 3))
    for k, val in zip(keys, vals, strict=True):
      P[k].append(val)
  for evs in R["events"].values():
    for e in evs:
      i = min(max(int(e["row"]) // 20, 0), len(key) - 1)
      e["cell"] = [int(cx[i]), int(cy[i]), int(ho[i])] if mv[i] else None


def place_lookup(pt):
  return {(c[1], c[2], c[3]): c[0] for c in pt["places"]} if pt else {}


def place_of(cell, lut, pt=None):
  """Place id of a cell: an existing place within 2 cells and one heading octant, else (with pt) a new counter."""
  if cell is None:
    return None
  cx, cy, h = cell
  best = None
  for ddx in (0, -1, 1, -2, 2):
    for ddy in (0, -1, 1, -2, 2):
      for dh in (0, -1, 1):
        pid = lut.get((cx + ddx, cy + ddy, (h + dh) % 8))
        if pid is not None and (best is None or (abs(ddx) + abs(ddy) + abs(dh), pid) < best):
          best = (abs(ddx) + abs(ddy) + abs(dh), pid)
  if best is not None:
    return best[1]
  if pt is None:
    return None
  pid = pt["next"]
  pt["next"] += 1
  pt["places"].append([pid, cx, cy, h])
  lut[(cx, cy, h)] = pid
  return pid


def flagged_events(R):
  """(kind, event) of the events that are listed with their place."""
  ev = R["events"]
  for e in ev["corners"]:
    if e["tf"] >= 0.9 and not e["press"]:
      if e.get("in_all") is not None and e["in_all"] < 0.2:
        yield "corner_in", e
      if e.get("out_all") is not None and e["out_all"] < 0.2:
        yield "corner_out", e
      if e.get("drift_out") is not None and e["drift_out"] > 0.2:
        yield "drift", e
  for e in ev["presses"]:
    if e["free2s"] and not e["blink"]:
      yield "intervention", e
  for e in ev["gain_loss"]:
    if not e["blink"]:
      yield "gain_loss", e
  for e in ev["openings"]:
    if e["tf"] and not e["blink"] and e["swing"] > 0.5:
      yield "opening", e
  for e in ev["crests"]:
    if e["swing"] > 1.0:
      yield "crest", e
  for e in ev["shocks"]:
    if e["halved"]:
      yield "shock", e


def cell_index(drives):
  """{(cx, cy, h): [(drive index, pass index)]} over the passes of some drives."""
  idx = {}
  for di, r in enumerate(drives):
    p = r.get("passes") or {}
    for pi, k in enumerate(zip(p.get("cx", ()), p.get("cy", ()), p.get("h", ()), strict=True)):
      idx.setdefault(k, []).append((di, pi))
  return idx


def pair_cells(R, refs, quantity, band=None, klass=None, min_ref=1):
  """Same-place pairs (value of this drive's pass, median of the reference passes through the same cell at +-10 km/h,
  same rain state, torque-free both, v > 30). quantity "absoff" pairs |offset - reference median| with the reference's
  own median distance from it (needs 3 reference passes). band / klass ("st", "bd") restrict the cells."""
  p = R.get("passes") or {}
  if not p.get("cx") or not refs:
    return np.zeros((0, 2))
  idx = cell_index(refs)
  lo_, hi_ = next(((a, b) for bn, a, b, _ in BANDS if bn == band), (30, 1000))
  out = []
  q = "off" if quantity == "absoff" else quantity
  for i, k in enumerate(zip(p["cx"], p["cy"], p["h"], strict=True)):
    vi = p["v"][i]
    if not p["tf"][i] or vi <= 30 or not (lo_ <= vi < hi_) or p[q][i] is None or k not in idx:
      continue
    if klass == "st" and abs(p["kr"][i]) >= 4e-4 or klass == "bd" and abs(p["kr"][i]) < 1.5e-3:
      continue
    old = []
    for di, pi in idx[k]:
      rp = refs[di]["passes"]
      if rp["tf"][pi] and abs(rp["v"][pi] - vi) < 10 and rp["rain"][pi] == p["rain"][i] and rp[q][pi] is not None:
        old.append(rp[q][pi])
    if quantity == "absoff":
      if len(old) >= 3:
        mo = float(np.median(old))
        out.append((abs(p["off"][i] - mo), float(np.median(np.abs(np.array(old) - mo)))))
    elif len(old) >= min_ref:
      out.append((p[q][i], float(np.median(old))))
  return np.array(out, float).reshape(-1, 2)


def pair_stats(a):
  """Summary of same-place pairs: cells, medians, median difference, share of cells where the drive is lower, sign p."""
  if len(a) == 0:
    return dict(cells=0)
  dlt = a[:, 0] - a[:, 1]
  lowc, highc = int((dlt < 0).sum()), int((dlt > 0).sum())
  return dict(cells=int(len(a)), new=float(np.median(a[:, 0])), ref=float(np.median(a[:, 1])), delta=float(np.median(dlt)), lower=float(lowc / max(len(a), 1)),
              p=sign_test_p(lowc, highc))


# ------------------------------------------------------------------ history and verdicts
def load_history(hdir):
  out = []
  for f in sorted(glob.glob(os.path.join(hdir, "drive_*.json"))):
    try:
      with open(f) as fh:
        out.append(json.load(fh))
    except (OSError, ValueError):
      continue
  out.sort(key=lambda r: order_key(r["drive"]))
  return out


def _tr(direction, x):
  return abs(x) if direction == "zero" else abs(x - 1.0) if direction == "one" else x


def judge(R, earlier, ref_build=None):
  """Verdict rows of drive R against the earlier op drives of the history (a list sorted by drive order)."""
  with warnings.catch_warnings(), np.errstate(all="ignore"):
    warnings.simplefilter("ignore")
    return _judge(R, earlier, ref_build)


def _judge(R, earlier, ref_build):
  earlier = [r for r in earlier if not r.get("passive") and r["drive"] != R["drive"]]
  pool = [r for r in earlier if str(r["commit"]).startswith(ref_build)] if ref_build else earlier
  place_refs = pool if ref_build else pool[-5:]
  rows = []
  for k, key, band in metric_keys():
    _, dim, label, unit, direction, kind, per_band, rsd, pq = SPEC[key]
    m = R["metrics"].get(k) or dict(v=None, st="n/a", n=0)
    row = dict(key=k, dim=dim, label=label, band=band, unit=unit, value=m["v"], status=m["st"], n=m.get("n", 0), ref=None, n_ref=0, verdict=m["st"],
        rule="", pair=None)
    rows.append(row)
    have = [r for r in pool if (r["metrics"].get(k) or {}).get("st") == "ok"]
    refs = have if ref_build else have[-5:]
    if kind == "rate":
      rr = [r for r in (pool if ref_build else pool[-5:]) if (r["metrics"].get(k) or {}).get("st") in ("ok", "thin")]
      e_ref = sum(r["metrics"][k]["e"] for r in rr)
      k_ref = sum(r["metrics"][k]["k"] for r in rr)
      row["n_ref"] = len(rr)
      if e_ref > 0:
        row["ref"] = k_ref / e_ref
      if m["st"] != "ok":
        continue
      if e_ref < MIN_RATE_H:
        row["verdict"] = "no ref"
        continue
      mu = (k_ref + 0.5) / e_ref * m["e"]
      p_ge, p_le = poisson_p(m["k"], mu)
      row["rule"] = "Poisson: %d events, %.1f expected" % (m["k"], mu)
      row["verdict"] = "WORSE" if (m["k"] > mu and p_ge < P_LEVEL) else "BETTER" if (m["k"] < mu and p_le < P_LEVEL) else "SAME"
      continue
    if kind == "share":
      rr = [r for r in (pool if ref_build else pool[-5:]) if (r["metrics"].get(k) or {}).get("st") in ("ok", "thin")]
      n_ref = sum(r["metrics"][k]["n"] for r in rr)
      k_ref = sum(r["metrics"][k]["k"] for r in rr)
      row["n_ref"] = len(rr)
      if n_ref > 0:
        row["ref"] = k_ref / n_ref
      if m["st"] != "ok":
        continue
      if n_ref < MIN_CORNERS:
        row["verdict"] = "no ref"
        continue
      p0 = (k_ref + 0.5) / (n_ref + 1.0)
      p_ge, p_le = binom_p(m["k"], int(m["n"]), p0)
      row["rule"] = "binomial: %d of %d, %.1f expected" % (m["k"], m["n"], p0 * m["n"])
      row["verdict"] = "WORSE" if (m["v"] > p0 and p_ge < P_LEVEL) else "BETTER" if (m["v"] < p0 and p_le < P_LEVEL) else "SAME"
      continue
    vals = np.array([r["metrics"][k]["v"] for r in refs], float)
    row["n_ref"] = len(vals)
    if len(vals):
      row["ref"] = float(np.median(vals))
    if pq and m["st"] == "ok" and R.get("has_pos"):
      klass = "st" if key.endswith("_st") else "bd" if key.endswith("_bd") else None
      row["pair"] = pair_stats(pair_cells(R, earlier if pq == "absoff" and not ref_build else place_refs, pq, band, klass))
    if m["st"] != "ok":
      continue
    pr_ = row["pair"]
    if pr_ and pr_["cells"] >= MIN_PAIR_CELLS:
      big = abs(pr_["delta"]) > PAIR_REL * abs(pr_["ref"])
      row["rule"] = "same place: %d cells, p %.3f" % (pr_["cells"], pr_["p"])
      row["verdict"] = ("BETTER" if pr_["delta"] < 0 else "WORSE") if (big and pr_["p"] < P_LEVEL) else "SAME"
      continue
    if len(vals) < 3:
      row["verdict"] = "no ref"
      continue
    tv = _tr(direction, m["v"])
    tref = float(np.median([_tr(direction, x) for x in vals]))
    hist = np.array([_tr(direction, r["metrics"][k]["v"]) for r in have], float)
    default = max(rsd[0] * abs(tref), rsd[1])
    sd = max(1.4826 * float(np.median(np.abs(hist - np.median(hist)))), 0.25 * default) if len(hist) >= 8 else default
    worse = (tv - tref) if direction != "high" else (tref - tv)
    row["rule"] = "%.1f robust SD from the reference" % (abs(worse) / sd)
    row["verdict"] = "WORSE" if worse > 2 * sd else "BETTER" if worse < -2 * sd else "SAME"
  return rows


def place_metric(R, earlier):
  """D5: median |lane offset - place median| over the cells this drive shares with >= 3 earlier torque-free passes."""
  if "gps_lat" in R["missing"] or "gps_lon" in R["missing"] or any(k in R["missing"] for k in FCAM):
    R["metrics"]["place_dev"] = dict(v=None, st="n/a", n=0)
    return
  a = pair_cells(R, [r for r in earlier if not r.get("passive") and r["drive"] != R["drive"]], "absoff")
  ok = len(a) >= 20
  R["metrics"]["place_dev"] = dict(v=float(np.median(a[:, 0])) if ok else None, st="ok" if ok else "thin", n=float(len(a)))


def place_events(R, earlier, pt):
  """Gives every listed event its place id, the count of earlier drives with the same kind of event there, and the
  number of drives that passed the place (this one included)."""
  out = []
  if not R.get("has_pos") or pt is None:
    return out
  lut = place_lookup(pt)
  seen = {}
  passed = {}
  for r in earlier:
    if r["drive"] == R["drive"] or r.get("passive") or not r.get("has_pos"):
      continue
    for kind, e in flagged_events(r):
      pid = place_of(e.get("cell"), lut)
      if pid is not None:
        seen.setdefault((kind, pid), set()).add(r["drive"])
  for kind, e in flagged_events(R):
    pid = place_of(e.get("cell"), lut, pt)
    e["place"] = pid
    if pid is None:
      out.append(dict(kind=kind, t=e["t"], v=e.get("v"), place=None))
      continue
    if pid not in passed:
      cells = {(c[1] + ddx, c[2] + ddy, (c[3] + dh) % 8) for c in pt["places"] if c[0] == pid for ddx in (-1, 0, 1) for ddy in (-1, 0, 1) for dh in (-1, 0, 1)}
      cnt = 1
      for r in earlier:
        p = r.get("passes") or {}
        if r["drive"] != R["drive"] and not r.get("passive") and any(k in cells for k in zip(p.get("cx", ()), p.get("cy", ()), p.get("h", ()), strict=True)):
          cnt += 1
      passed[pid] = cnt
    nth = len(seen.get((kind, pid), ())) + 1
    out.append(dict(kind=kind, t=e["t"], v=e.get("v"), place=pid, nth=nth, passes=passed[pid]))
  return out


# ------------------------------------------------------------------ printing
def _ord(n):
  return "%d%s" % (n, "th" if 10 <= n % 100 <= 20 else {1: "st", 2: "nd", 3: "rd"}.get(n % 10, "th"))


def _num(x, unit=""):
  if x is None:
    return "-"
  return "%.1f" % x if unit in ("/min", "/TF h", "/lat h", "deg/s") else "%.3f" % x


def print_card(R, rows, placed, ref_name, out=None):
  w = (out or sys.stdout).write
  X = R["exposure"]
  w("=" * 118 + "\n")
  w("drive %s | build %s | model %s | extractor v%d%s\n" % (R["drive"], R["commit"], R["model"] or "?", R["version"],
      " | FACTORY system steering (not an op drive)" if R["passive"] else ""))
  w("1. Coverage\n")
  w("   lateral %.2f h, torque-free (TF) %.2f h (clean %.2f h), rain share of lateral time %.0f %%\n" % (X["lat_h"], X["tf_h"], X["tfc_h"],
      100 * X["rain_share"]))
  w("   TF hours by speed band: " + ", ".join("%s km/h %.2f" % (BAND_LABEL[b], X["band"][b]["tf_s"] / 3600) for b in BAND_LABEL) + "\n")
  if "label" in X:
    w("   TF mask against the hands-on-detection label (this line only): precision %.2f, recall %.2f over %.0f s; TF is torque-free, not hands-off\n" %
      (X["label"]["precision"], X["label"]["recall"], X["label"]["label_s"]))
  else:
    w("   TF mask precision: no hands-on-detection label in this archive; TF is torque-free, not hands-off\n")
  if R["missing"]:
    w("   columns missing in this archive (their metrics are n/a): %s\n" % ", ".join(R["missing"]))
  if not R.get("has_pos"):
    w("   places: no position\n")
  w("2. Gates: %s\n" % ("PASS" if not R["gates"] else "FAIL (%d)" % len(R["gates"])))
  for g in R["gates"]:
    w("   FAIL %-11s t %8.2f s  %s\n" % (g["gate"], g["t"], g["detail"]))
  if any(g["gate"] == "press_force" for g in R["gates"]):
    w("   (press_force is a proxy from the bus and wheel angles, not the rule-1 ledger: takeover_ledger.py is the judge of that rule)\n")
  w("3. Metrics (reference: %s; same place = median difference over shared cells)\n" % ref_name)
  w("   %-38s %-6s %9s %9s %-3s  %-30s %-7s %s\n" % ("metric", "band", "value", "ref", "n", "same place", "verdict", "rule"))
  dim = 0
  for r in rows:
    if r["dim"] != dim:
      dim = r["dim"]
      w("   -- %s\n" % DIMS[dim])
    if r["band"] and r["status"] != "ok" and r["ref"] is None:
      continue                                                 # an empty band cell with no reference: not printed
    pr_ = r["pair"]
    sp = ("%+.3f, %d cells, p %.3f" % (pr_["delta"], pr_["cells"],
        pr_["p"])) if pr_ and pr_["cells"] else ("no position" if SPEC[r["key"].split(".")[0]][8] and not R.get("has_pos") else "-")
    w("   %-38s %-6s %9s %9s %-3d  %-30s %-7s %s\n" % (r["label"][:38], BAND_LABEL.get(r["band"], ""), _num(r["value"], r["unit"]), _num(r["ref"],
        r["unit"]), r["n_ref"], sp,
                                                    r["verdict"], r["rule"]))
  for b in BAND_LABEL:
    if "lane_period_s." + b in R["info"]:
      w("   lane wander period %s km/h: %.1f s over %.0f s of straight runs\n" % (BAND_LABEL[b], R["info"]["lane_period_s." + b], R["info"]["lane_run_s." + b]))
  bad = [r for r in rows if r["verdict"] == "WORSE"]
  good = [r for r in rows if r["verdict"] == "BETTER"]
  w("   summary: BETTER %d, WORSE %d, SAME %d, thin %d, n/a %d, no reference %d\n" % (len(good), len(bad), sum(r["verdict"] == "SAME" for r in rows),
      sum(r["verdict"] == "thin" for r in rows),
                                                                                 sum(r["verdict"] == "n/a" for r in rows),
                                                                                     sum(r["verdict"] == "no ref" for r in rows)))
  w("4. Events (T - T[0]) and their places\n")
  names = dict(EVENT_KINDS)
  if not R.get("has_pos"):
    w("   no position: events are listed without a place\n")
  evs = placed if R.get("has_pos") else [dict(kind=k, t=e["t"], v=e.get("v"), place=None) for k, e in flagged_events(R)]
  for e in sorted(evs, key=lambda e: e["t"]):
    where = "place %d: %s occurrence in %d passes" % (e["place"], _ord(e["nth"]), e["passes"]) if e.get("place") is not None else "no position"
    w("   t %8.2f s %3.0f km/h  %-46s %s\n" % (e["t"], e.get("v") or 0, names[e["kind"]], where))
  if not evs:
    w("   none\n")


# ------------------------------------------------------------------ per build
def by_build(hist, n_builds=5, out=None):
  """Pools the op drives of the history per commit and compares each build with the one before it on shared cells."""
  w = (out or sys.stdout).write
  hist = [r for r in hist if not r.get("passive")]
  order = []
  groups = {}
  for r in hist:
    if r["commit"] not in groups:
      order.append(r["commit"])
    groups.setdefault(r["commit"], []).append(r)
  order = order[-n_builds:]
  w("per build (the last %d builds of the history; continuous metrics: median over the build's drives; rates: pooled)\n" % len(order))
  w("   %-12s %6s %6s %6s | %s\n" % ("build", "drives", "lat h", "TF h", "  ".join("%-9s" % x for x in ("busrev", "whrev", "ang15", "jerk", "sd60-90",
      "interv/h", "loss/h", "gates"))))
  for cmt in order:
    g = groups[cmt]

    def med(k):
      x = [r["metrics"][k]["v"] for r in g if (r["metrics"].get(k) or {}).get("st") == "ok"]
      return "%-9.3f" % np.median(x) if x else "%-9s" % "thin"

    def rate(k):
      e = sum((r["metrics"].get(k) or {}).get("e", 0) for r in g)
      return "%-9.1f" % (sum((r["metrics"].get(k) or {}).get("k", 0) for r in g) / e) if e >= MIN_RATE_H else "%-9s" % "thin"
    w("   %-12s %6d %6.2f %6.2f | %s\n" % (cmt[:12], len(g), sum(r["exposure"]["lat_h"] for r in g), sum(r["exposure"]["tf_h"] for r in g),
                                        "  ".join([med("bus_rev_all"), med("wh_rev_all"), med("ang15_all"), med("jerk_all"), med("lane_sd.b60"),
                                            rate("interv_rate"),
                                                   rate("gain_loss_rate"), "%-9d" % sum(len(r["gates"]) for r in g)])))
  w("same place (only cells both drove torque-free at +-10 km/h in the same rain state; "
    "'earlier' = every earlier build of the history, >= 3 of its passes in the cell):\n")
  w("   %-12s %-12s | %s\n" % ("build", "against", "quantity: cells, build, other, difference, share of cells lower, sign p"))
  res = []
  allb = list(groups)
  for a in order:
    before = [r for cmt in allb[:allb.index(a)] for r in groups[cmt]]
    prev = groups[allb[allb.index(a) - 1]] if allb.index(a) else []
    for other, refs, min_ref in ((allb[allb.index(a) - 1] if prev else "-", prev, 1), ("earlier", before, 3)):
      for q, lab in (("ang15", "wheel 1-5 Hz RMS deg"), ("jerk", "lateral jerk RMS"), ("brev", "bus reversals /min"), ("wrev", "wheel reversals /min")):
        parts = [pair_cells(r, refs, q, min_ref=min_ref) for r in groups[a]]
        st = pair_stats(np.concatenate(parts) if parts else np.zeros((0, 2)))
        res.append((a, other, q, st))
        if st["cells"] < MIN_PAIR_CELLS:
          w("   %-12s %-12s | %-22s thin (%d cells)\n" % (a[:12], other[:12], lab, st["cells"]))
        else:
          w("   %-12s %-12s | %-22s %4d cells, %.3f vs %.3f, %+.3f, lower in %2.0f %%, p %.3f\n" % (a[:12], other[:12], lab, st["cells"], st["new"],
              st["ref"], st["delta"],
                                                                                              100 * st["lower"], st["p"]))
  return res


# ------------------------------------------------------------------ command line
def place_report(hist, pt, out=None, top=5):
  """Where the listed events recur: per kind the events, their places, and the share held by places with >= 3 drives."""
  w = (out or sys.stdout).write
  w("recurring places (ids only; a place = cells within 2 x 30 m and one heading octant of the first event there)\n")
  if pt is None:
    w("   no position\n")
    return {}
  lut = place_lookup(pt)
  res = {}
  for kind, label in EVENT_KINDS:
    at = {}
    n_ev = 0
    for r in hist:
      if r.get("passive"):
        continue
      for k, e in flagged_events(r):
        pid = place_of(e.get("cell"), lut) if k == kind else None
        if pid is not None:
          at.setdefault(pid, []).append(r["drive"])
          n_ev += 1
    rec = {pid: v for pid, v in at.items() if len(set(v)) >= 3}
    held = sum(len(v) for v in rec.values())
    res[kind] = dict(events=n_ev, places=len(at), recurring=len(rec), held=held)
    best = sorted(at.items(), key=lambda kv: (-len(set(kv[1])), kv[0]))[:top]
    w("   %-46s %4d events at %3d places; %2d places with >= 3 drives hold %3d (%2.0f %%); most: %s\n" % (
      label, n_ev, len(at), len(rec), held, 100.0 * held / max(n_ev, 1), ", ".join("place %d (%d drives)" % (pid, len(set(v))) for pid, v in best) or "-"))
  return res


class TooShort(ValueError):
  pass


def drive_name(path):
  """Drive id = the archive's file name up to its first dot, without leading zeros (0000f7.v24.npz -> f7)."""
  return os.path.basename(path).split(".")[0].lstrip("0") or "0"


def pick_archives(paths):
  """One archive per drive: the highest extractor version, then the most rows. Returns ([(name, path)], [skipped path])."""
  best, skipped = {}, []
  for p in paths:
    try:
      with np.load(p, allow_pickle=True) as d:
        rank = (int(d["version"]) if "version" in d.files else 0, len(d["T"]) if "T" in d.files else 0)
    except Exception:
      rank = (-1, 0)                                             # unreadable: left to fail by name in the main loop
    nm = drive_name(p)
    if nm in best and best[nm][0] >= rank:
      skipped.append(p)
      continue
    if nm in best:
      skipped.append(best[nm][1])
    best[nm] = (rank, p)
  return sorted(((nm, v[1]) for nm, v in best.items()), key=lambda x: order_key(x[0])), skipped


def score_archive(path, hdir, hist, pt, ref_build=None):
  """Analyses one archive, stores its JSON in the history directory and returns (record, verdict rows, placed events,
  place table). hist is the loaded history (a list that this call updates in place)."""
  name = drive_name(path)
  with np.load(path, allow_pickle=True) as d:
    R = analyse(d, name)
  if pt is None and R["_pos"] is not None:
    la, lo = R["_pos"]
    ok = np.isfinite(la) & (la != 0)
    pt = load_places(hdir, (float(np.median(la[ok])), float(np.median(lo[ok]))))
  passes_of(R, pt)
  earlier = [r for r in hist if order_key(r["drive"]) < order_key(name)]
  place_metric(R, earlier)
  rows = judge(R, earlier, ref_build)
  placed = place_events(R, earlier, pt)
  R["verdicts"] = [dict(key=r["key"], value=r["value"], ref=r["ref"], n_ref=r["n_ref"], verdict=r["verdict"], pair=r["pair"]) for r in rows]
  R["reference"] = "build " + ref_build if ref_build else "last5"
  with open(os.path.join(hdir, "drive_%s.json" % name), "w") as f:
    json.dump(R, f)
  if pt is not None:
    save_places(hdir, pt)
  hist[:] = sorted([r for r in hist if r["drive"] != name] + [R], key=lambda r: order_key(r["drive"]))
  return R, rows, placed, pt


def main(argv=None):
  ap = argparse.ArgumentParser(description="Steering-quality scorecard of route_extract.py archives against a history directory.")
  ap.add_argument("archives", nargs="*", help="route_extract.py archives (.npz), scored in drive order")
  ap.add_argument("--history", required=True, help="directory with the per-drive JSON files and the place table (outside the repository)")
  ap.add_argument("--ref", default="last5", choices=("last5",), help="reference: the last five earlier drives (default)")
  ap.add_argument("--ref-build", default=None, help="reference: the history's drives of this commit (prefix)")
  ap.add_argument("--json-only", action="store_true", help="write the JSON files, print one line per drive")
  ap.add_argument("--by-build", action="store_true", help="print the per-build table of the history")
  ap.add_argument("--builds", type=int, default=5, help="number of builds in the per-build table")
  ap.add_argument("--places", action="store_true", help="print where the listed events recur (place ids only)")
  a = ap.parse_args(argv)
  os.makedirs(a.history, exist_ok=True)
  hist = load_history(a.history)
  pt = load_places(a.history)
  rc = 0
  todo, skipped = pick_archives(a.archives)
  for path in skipped:
    print("not used %s: another archive of drive %s has a newer extractor version or more rows" % (os.path.basename(path), drive_name(path)))
  for _, path in todo:
    t0 = time.monotonic()
    try:
      R, rows, placed, pt = score_archive(path, a.history, hist, pt, a.ref_build)
    except TooShort as ex:
      print("SKIPPED %s: %s" % (os.path.basename(path), ex))
      continue
    except Exception as ex:                                      # one bad archive must not stop the others
      print("FAILED %s: %s: %s" % (os.path.basename(path), type(ex).__name__, str(ex).replace(path, os.path.basename(path))))   # never the directory
      rc = 1
      continue
    if a.json_only:
      print("drive %s: build %s, TF %.2f h, gates %d, BETTER %d, WORSE %d, %.1f s" % (R["drive"], R["commit"], R["exposure"]["tf_h"], len(R["gates"]),
                                                                                  sum(r["verdict"] == "BETTER" for r in rows),
                                                                                      sum(r["verdict"] == "WORSE" for r in rows), time.monotonic() - t0))
    else:
      print_card(R, rows, placed, "build " + a.ref_build if a.ref_build else "last five earlier drives that have the metric")
  if a.by_build:
    by_build(hist, a.builds)
  if a.places:
    place_report(hist, pt)
  return rc


if __name__ == "__main__":
  sys.exit(main())
