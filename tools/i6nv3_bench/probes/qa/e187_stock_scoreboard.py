"""E187 (report §98.1 G1): the 'better than stock' scoreboard. openpilot steering alone (solo drives) against the factory
LFA steering alone (capture drives), per speed band 5-15 / 15-30 / 30-55 / 55-70 / 70-90 / 90+ km/h, on route npz v9
(model lane lines ll_y_* / ll_p_* and the factory camera 0x1B5 lines fcam_* are in the npz; + = right throughout).
Who steers is E156's classification: stock = MDPS in angle mode (cb_lvl2 = 2, mdps_active = 2), openpilot lateral not
active, factory LFA symbol = 2; op = MDPS in angle mode, openpilot lateral active, factory LFA symbol != 2.
'ok' = the class, no blinker / lane change within 3 s; 'off' = ok and hands off (E156: torque above the hold torque
>= 40 or steeringPressed). Rows (definitions of E156 / E159 / E163; the added rows are marked +):
  scatter     std of the model-line lane offset on straights (|model K| < 0.5e-3, both lines prob >= 0.6), off      lower
  scatter fc  the same by the factory camera lines (both quality >= 2, not clipped)                               lower
  wobble      RMS of the wheel angle band-passed 0.2-1 Hz, off                                                    lower
  wobble st + the same, only where |model K| < 1e-3 for +-1 s (road geometry out of it)                         lower
  jerk p95    |d(v * yaw rate)/dt| over 0.1 s, p95, ok                                                            lower
  approach/h  E156 line approaches (model edge margin < 0.15 m for 0.3 s, prob >= 0.6) per hands-off hour         lower
  grab/h      E156 grabs (torque above hold >= 150 for 0.3 s) per class hour                                     lower
  share       commanded time / engaged time (stock: factory LFA symbol >= 1; op: MADS enabled), all moving time  higher
  share np  + the same with the driver-pressed samples left out of both (the 5-15 row = low-speed availability)  higher
  max lacc    largest 1 s mean |lateral accel| while off (no CI: an extreme)                                      higher
  entry out   E159 corner entry (>= 30 km/h): median peak outward shift within 3 s, cm                            lower
  entry t50   E159: time from entry until the wheel has made 50 % of its 3 s change, ms                           lower
  pos mean    E163 factory-camera lane position, straight (|wheel| < 2 deg), off, |mean| (sign printed)          lower
  inside p5 + tight curves |model K| >= 6e-3, 30-70 km/h, off, no press within 1 s, inner line prob >= 0.5:
              p5 of (inner model line distance - 0.97 m) = inner tyre margin; 'fc' the same by the factory camera higher
  press gain+ cb_gain (ACI gain the MDPS receives) while steeringPressed in the class: p50 / p90                  lower
Win / lose by the point estimate; '*' = the 90 % block-bootstrap interval of the difference (60 s blocks, 200 draws,
20 Hz samples; events for corner rows) excludes zero. Stock data is another day / road mix / build: the '*' is about
sampling noise only, not about the road.
Also writes the stock (and op) in-lane position as a function of signed model curvature by band to argv[1].
argv: out.npz npz_dir   env: E187_STOCK (default 00000097,00000099,0000009b,0000009f), E187_OP (default 000000b0..b6)"""
import os
import sys
from collections import defaultdict
import numpy as np
sys.path.insert(0, "."); sys.path.insert(0, "opendbc_repo")
from opendbc.car.hyundai.carcontroller import compute_hold_torque  # noqa: E402

OUT, NPZ = sys.argv[1], sys.argv[2]
STOCK = os.environ.get("E187_STOCK", "00000097,00000099,0000009b,0000009f").split(",")
OPR = os.environ.get("E187_OP", ",".join(f"000000b{i}" for i in range(7))).split(",")
BANDS = [(5, 15), (15, 30), (30, 55), (55, 70), (70, 90), (90, 200)]
HW = 0.97                                                  # half track to the tyre (inside census)
KB = np.array([-15, -8, -6, -4, -3, -2, -1, -0.5, 0.5, 1, 2, 3, 4, 6, 8, 15]) * 1e-3   # signed K bins (+ = right curve)
DEC = 5; NB = 200; rng = np.random.default_rng(187)


def bp(x, lo, hi, dt=0.01):
  X = np.fft.rfft(x - np.mean(x)); f = np.fft.rfftfreq(len(x), dt)
  X[(f < lo) | (f >= hi)] = 0
  return np.fft.irfft(X, len(x))


def starts(m):
  return np.flatnonzero(np.diff(np.concatenate([[0], m.astype(int)])) == 1)


def win(m, n):                                             # any of m within +-n samples
  c = np.concatenate([[0], np.cumsum(m)]); i = np.arange(len(m))
  return (c[np.minimum(i + n + 1, len(m))] - c[np.maximum(i - n, 0)]) > 0


S = {c: [defaultdict(list) for _ in BANDS] for c in ("stock", "op")}   # samples: (values, block ids)
EV = {c: [defaultdict(list) for _ in BANDS] for c in ("stock", "op")}  # per-event values
CP = {c: [] for c in ("stock", "op")}                                   # curvature-position samples
for ri, r in enumerate(STOCK + OPR):
  c = "stock" if r in STOCK else "op"
  d = dict(np.load(f"{NPZ}/{r}.npz", allow_pickle=True)); T = d['T']; n = len(T)
  v = d['v']; vm = v / 3.6; lat = d['lat'].astype(bool); sym = d['lfa_sym'].astype(int)
  cmd = (d['cb_lvl2'].astype(int) == 2) & (d['mdps_active'].astype(int) == 2)
  cls = (cmd & ~lat & (sym == 2)) if c == "stock" else (cmd & lat & (sym != 2))
  eng = (sym >= 1) if c == "stock" else d['mads_enabled'].astype(bool)
  la = np.abs(vm ** 2 * d['k_meas'])
  hold = np.array([compute_hold_torque(a, b) for a, b in zip(vm[::10], la[::10])]).repeat(10)[:n]
  dd = np.maximum(0.0, np.abs(d['tq_s']) - hold); pressed = d['pressed'].astype(bool); hand = (dd >= 40) | pressed
  busy = win(d['lb'] | d['rb'] | (d['lcs'] > 0), 300)
  ok = cls & ~busy; off = ok & ~hand
  K = d['k_model']; l1, l2 = d['ll_y_l'], d['ll_y_r']; pr = np.minimum(d['ll_p_l'], d['ll_p_r'])
  offset = -(l1 + l2) / 2                                  # + = right of the model lane centre
  fl, fr = d['fcam_l'], d['fcam_r']
  fok = (d['fcam_ql'] >= 2) & (d['fcam_qr'] >= 2) & (np.abs(fl) < 2.0) & (np.abs(fr) < 2.0)
  fo = -(fl + fr) / 2                                      # factory truth, + = right of centre
  lacc = vm * np.radians(d['yaw']); jerk = np.zeros(n); jerk[10:] = np.abs(lacc[10:] - lacc[:-10]) / 0.1
  lacc1 = np.abs(np.convolve(lacc, np.ones(100) / 100, "same")); off1 = np.convolve(off.astype(float), np.ones(100), "same") >= 100
  wb = bp(np.nan_to_num(d['ang']), 0.2, 1.0)
  edge = np.minimum(-l1, l2) - 0.95
  nr = np.convolve((off & (pr >= 0.6) & (edge < 0.15)).astype(float), np.ones(30), "same") >= 29
  grab = np.convolve((dd >= 150).astype(float), np.ones(30), "same") >= 29
  right = K > 0
  yin = np.where(right, l2, -l1); pin = np.where(right, d['ll_p_r'], d['ll_p_l'])
  fin = np.where(right, fr, -fl); finq = np.where(right, d['fcam_qr'], d['fcam_ql']) >= 2
  tight = off & ~win(pressed, 100) & (np.abs(K) >= 6e-3) & (pin >= 0.5)
  blk = ri * 100000 + ((T - T[0]) // 60).astype(np.int64)
  straight = np.abs(K) < 0.5e-3; mov = v >= 5; st2 = ~win(np.abs(K) >= 1.0e-3, 100)
  for bi, (lo, hi) in enumerate(BANDS):
    vb = (v >= lo) & (v < hi); R = S[c][bi]; sl = slice(0, n, DEC)

    def put(nm, m, x):
      m = m[sl]; R[nm].append((x[sl][m], blk[sl][m]))
    put("min", ok & vb, np.ones(n)); put("offmin", off & vb, np.ones(n))
    put("scatter", off & vb & (pr >= 0.6) & straight, offset)
    put("scatter_fc", off & vb & fok & straight, fo)
    put("wobble", off & vb, wb); put("wobble_st", off & vb & st2, wb); put("jerk", ok & vb, jerk)
    R["near_n"].append((len(starts(nr & vb)), (off & vb).sum() / 6000, ri))
    R["grab_n"].append((len(starts(grab & ok & vb)), (ok & vb).sum() / 6000, ri))
    put("share", eng & vb & mov, cls.astype(float)); put("share_np", eng & vb & mov & ~pressed, cls.astype(float))
    R["lacc_max"].append(lacc1[off1 & vb].max() if (off1 & vb).any() else np.nan)
    put("pos", off & vb & fok & (np.abs(d['ang']) < 2.0), fo)
    if lo >= 30 and hi <= 70:
      put("inside", tight & vb, yin - HW); put("inside_fc", tight & vb & finq & (np.abs(fin) < 2.0), fin - HW)
    put("pgain", cls & pressed & vb, d['cb_gain'])
  # E159 corner entries (vectorised candidate search, same conditions, non-overlapping)
  aK = np.abs(K); good = cls & ~busy & ~hand & (pr >= 0.6) & (v >= 30); wh = d['mdps_ang']
  cg = np.concatenate([[0], np.cumsum(good)]); cK = np.concatenate([[0], np.cumsum(aK >= 1.0e-3)])
  k0 = np.arange(150, n - 320)
  cand = k0[(aK[k0] >= 1e-3) & (aK[k0 - 1] < 1e-3) & (aK[k0 - 100] < 0.5e-3) & (cg[k0 + 300] - cg[k0 - 100] == 400)
            & (cK[k0 + 150] - cK[k0] == 150)]
  last = -1
  for k in cand:
    if k < last + 300:
      continue
    bi = next((i for i, (lo, hi) in enumerate(BANDS) if lo <= v[k] < hi), None)
    if bi is None:
      continue
    last = k; s = np.sign(K[k])
    out = -(offset[k - 100:k + 301] - offset[k - 100]) * s
    EV[c][bi]["entry_out"].append(out[100:].max() * 100)
    dw = (wh[k - 100:k + 301] - wh[k - 100]) * -s
    if dw[-1] > 0.5:
      EV[c][bi]["entry_t50"].append((int(np.argmax(dw >= 0.5 * dw[-1])) - 100) * 10)
  m = off & fok & (v >= 5)
  CP[c].append(np.c_[v[m][::DEC], K[m][::DEC], fo[m][::DEC], fl[m][::DEC], fr[m][::DEC], offset[m][::DEC], l1[m][::DEC], l2[m][::DEC],
                     np.minimum(d['ll_p_l'], d['ll_p_r'])[m][::DEC]])
  print(f"{r} {c:5s} {n / 6000:5.1f} min, class {cls.mean():4.0%}, hands-off class {off.mean():4.0%}", file=sys.stderr)


def cat(L):
  if not L:
    return np.array([]), np.array([], np.int64)
  return np.concatenate([a for a, _ in L]), np.concatenate([b for _, b in L])


STAT = {"scatter": lambda x: np.std(x) * 100, "scatter_fc": lambda x: np.std(x) * 100, "wobble": lambda x: np.sqrt(np.mean(x ** 2)), "wobble_st": lambda x: np.sqrt(np.mean(x ** 2)),
        "jerk": lambda x: np.percentile(x, 95), "share": np.mean, "share_np": np.mean, "pos": lambda x: np.mean(x) * 100,
        "inside": lambda x: np.percentile(x, 5) * 100, "inside_fc": lambda x: np.percentile(x, 5) * 100,
        "pgain50": lambda x: np.percentile(x, 50), "pgain90": lambda x: np.percentile(x, 90)}
MINN = {"share": 600 // DEC * 10, "share_np": 600 // DEC * 10, "pgain50": 100, "pgain90": 100, "inside": 300 // DEC, "inside_fc": 300 // DEC}


def boot_samples(x, b, f):
  ub, inv = np.unique(b, return_inverse=True); order = np.argsort(inv, kind="stable"); cnt = np.bincount(inv)
  st = np.concatenate([[0], np.cumsum(cnt)]); out = []
  for _ in range(NB):
    pick = rng.integers(0, len(ub), len(ub))
    idx = np.concatenate([order[st[p]:st[p + 1]] for p in pick])
    out.append(f(x[idx]))
  return np.array(out)


def cell(c, bi, nm):
  """point estimate, bootstrap draws, sample size text"""
  R = S[c][bi]; E = EV[c][bi]
  if nm in ("near", "grab"):
    L = R[nm + "_n"]; cnt = np.array([a for a, _, _ in L]); mn = np.array([b for _, b, _ in L])
    if mn.sum() < 5:
      return np.nan, None, f"{mn.sum():.0f} min"
    p = cnt.sum() / mn.sum() * 60
    bs = []
    for _ in range(NB):                                      # resample routes (counts are per route)
      pick = rng.integers(0, len(cnt), len(cnt)); bs.append(cnt[pick].sum() / max(mn[pick].sum(), 1e-9) * 60)
    return p, np.array(bs), f"{cnt.sum()} in {mn.sum():.0f} min"
  if nm in ("entry_out", "entry_t50"):
    x = np.array(E[nm])
    if len(x) < 5:
      return np.nan, None, f"n={len(x)}"
    return np.median(x), np.array([np.median(rng.choice(x, len(x))) for _ in range(NB)]), f"n={len(x)}"
  if nm == "lacc_max":
    x = np.array(R["lacc_max"]); x = x[np.isfinite(x)]
    return (x.max() if len(x) else np.nan), None, f"{sum(len(a) for a, _ in R['offmin']) * DEC / 6000:.0f} min"
  src = "pgain" if nm.startswith("pgain") else nm
  x, b = cat(R[src])
  if len(x) < MINN.get(nm, 60 * 100 // DEC):
    return np.nan, None, f"{len(x) * DEC / 6000:.1f} min"
  f = STAT[nm]; p = f(x); bs = boot_samples(x, b, f)
  if nm == "pos":
    p, bs = abs(p), np.abs(bs)
  sz = f"{len(x) * DEC / 6000:.0f} min" if len(x) * DEC >= 6000 else f"{len(x) * DEC / 100:.0f} s"
  return p, bs, sz


ROWS = [("straight scatter cm (model)", "scatter", -1, "{:.1f}"), ("straight scatter cm (factory cam)", "scatter_fc", -1, "{:.1f}"),
        ("wheel wobble 0.2-1 Hz deg", "wobble", -1, "{:.2f}"), ("wheel wobble, straights only deg", "wobble_st", -1, "{:.2f}"), ("lat jerk p95 m/s3", "jerk", -1, "{:.2f}"),
        ("line approaches /h", "near", -1, "{:.0f}"), ("driver grabs /h", "grab", -1, "{:.0f}"),
        ("share steering (of engaged)", "share", 1, "{:.0%}"), ("share steering, pressed excluded", "share_np", 1, "{:.0%}"),
        ("max lat accel alone m/s2", "lacc_max", 1, "{:.2f}"), ("entry outward peak 3 s cm", "entry_out", -1, "{:+.1f}"),
        ("entry wheel 50 % ms", "entry_t50", -1, "{:+.0f}"), ("|in-lane mean| cm (factory cam)", "pos", -1, "{:.1f}"),
        ("tight-curve inner margin p5 cm (model)", "inside", 1, "{:+.0f}"), ("tight-curve inner margin p5 cm (factory)", "inside_fc", 1, "{:+.0f}"),
        ("press gain p50", "pgain50", -1, "{:.2f}"), ("press gain p90", "pgain90", -1, "{:.2f}")]
hdr = "| metric | better | " + " | ".join(f"{lo}-{hi if hi < 200 else '+'}" for lo, hi in BANDS) + " |"
print(hdr); print("|" + "---|" * (len(BANDS) + 2))
LOSE = []
for title, nm, sgn, fmt in ROWS:
  cells = []
  for bi, (lo, hi) in enumerate(BANDS):
    ps, bss, zs = cell("stock", bi, nm); po, bso, zo = cell("op", bi, nm)
    if not (np.isfinite(ps) and np.isfinite(po)):
      cells.append(f"stock {fmt.format(ps) if np.isfinite(ps) else '-'} ({zs}) / op {fmt.format(po) if np.isfinite(po) else '-'} ({zo})"); continue
    wins = (po - ps) * sgn > 0; tie = po == ps
    sig = ""
    if bss is not None and bso is not None:
      dlt = bso - bss; lo5, hi95 = np.percentile(dlt, [5, 95]); sig = "*" if (lo5 > 0 or hi95 < 0) else ""
    verdict = "tie" if tie else ("**WIN**" if wins else "LOSE")
    if not wins and not tie:
      LOSE.append((title, f"{lo}-{hi if hi < 200 else '+'}", fmt.format(ps), fmt.format(po), sig, zs, zo))
    cells.append(f"{verdict}{sig} op {fmt.format(po)} ({zo}) vs {fmt.format(ps)} ({zs})")
  print(f"| {title} | {'lower' if sgn < 0 else 'higher'} | " + " | ".join(cells) + " |")
# signed in-lane mean for the record
print("\nsigned factory-camera in-lane mean cm (+ = right of centre): " + "; ".join(
  f"{lo}-{hi}: stock {np.mean(cat(S['stock'][bi]['pos'])[0]) * 100:+.1f} op {np.mean(cat(S['op'][bi]['pos'])[0]) * 100:+.1f}"
  if len(cat(S['stock'][bi]['pos'])[0]) and len(cat(S['op'][bi]['pos'])[0]) else f"{lo}-{hi}: -" for bi, (lo, hi) in enumerate(BANDS)))
print("\nLOSING CELLS: " + str(len(LOSE)))
for x in LOSE:
  print(f"  {x[0]} @ {x[1]} km/h: stock {x[2]} ({x[5]}) op {x[3]} ({x[6]}) {'significant' if x[4] else 'not significant'}")

# in-lane position vs signed curvature (factory camera truth), per band
SAVE = {"bands": np.array(BANDS), "k_edges": KB, "hw": HW}
print("\nIN-LANE POSITION vs signed model curvature (factory camera; + = right; inner = line on the inside of the bend)")
for c in ("stock", "op"):
  A = np.concatenate(CP[c]); vv, kk, fo_, fl_, fr_, mo, ml, mr, mp = A.T
  nb = len(KB) - 1; shp = (len(BANDS), nb)
  N = np.zeros(shp, int); CO = np.full(shp, np.nan); CO25 = CO.copy(); CO75 = CO.copy(); IN = CO.copy(); IN10 = CO.copy()
  LD = CO.copy(); RD = CO.copy(); MO = CO.copy(); MIN_ = CO.copy()
  for bi, (lo, hi) in enumerate(BANDS):
    for j in range(nb):
      m = (vv >= lo) & (vv < hi) & (kk >= KB[j]) & (kk < KB[j + 1])
      N[bi, j] = m.sum()
      if m.sum() < 40:
        continue
      CO[bi, j], CO25[bi, j], CO75[bi, j] = np.median(fo_[m]), np.percentile(fo_[m], 25), np.percentile(fo_[m], 75)
      LD[bi, j], RD[bi, j] = np.median(-fl_[m]), np.median(fr_[m])
      kc = (KB[j] + KB[j + 1]) / 2
      if abs(kc) > 0.5e-3:
        inner = fr_[m] if kc > 0 else -fl_[m]; IN[bi, j], IN10[bi, j] = np.median(inner) - HW, np.percentile(inner, 10) - HW
        mi = (mr[m] if kc > 0 else -ml[m])[mp[m] >= 0.5]
        MIN_[bi, j] = np.median(mi) - HW if len(mi) >= 40 else np.nan
      MO[bi, j] = np.median(mo[m][mp[m] >= 0.6]) if (mp[m] >= 0.6).sum() >= 40 else np.nan
  for k_, a in (("n", N), ("centre_med", CO), ("centre_p25", CO25), ("centre_p75", CO75), ("inner_margin_med", IN), ("inner_margin_p10", IN10),
                ("left_dist_med", LD), ("right_dist_med", RD), ("model_centre_med", MO), ("model_inner_margin_med", MIN_)):
    SAVE[f"{c}_{k_}"] = a
  print(f"\n[{c}] cells: centre offset median cm [p25 p75] | inner-line margin to the inner tyre median / p10 cm | n (20 Hz)")
  print("| K bin 1e-3 (+ right) | " + " | ".join(f"{lo}-{hi if hi < 200 else '+'}" for lo, hi in BANDS) + " |")
  print("|" + "---|" * (len(BANDS) + 1))
  for j in range(nb):
    row = []
    for bi in range(len(BANDS)):
      if not np.isfinite(CO[bi, j]):
        row.append(f"- (n {N[bi, j]})" if N[bi, j] else "-"); continue
      s = f"{CO[bi, j] * 100:+.0f} [{CO25[bi, j] * 100:+.0f} {CO75[bi, j] * 100:+.0f}]"
      if np.isfinite(IN[bi, j]):
        s += f" in {IN[bi, j] * 100:.0f}/{IN10[bi, j] * 100:.0f}"
      row.append(s + f" n{N[bi, j]}")
    print(f"| {KB[j] * 1e3:+g}..{KB[j + 1] * 1e3:+g} | " + " | ".join(row) + " |")
np.savez(OUT, **SAVE)
print(f"\nsaved {OUT}")
