"""Phase 212: the place memory's offline twin. Runs openpilot/selfdrive/controls/lib/place_memory.py - the module the
car runs - over route archives in the order given, as if the car had learned drive by drive, and judges every
'would act' proposal against what the driver then did on that pass.

Per drive: the cells and trouble places known at its end, the proposals made, and for each proposal the place's id,
its passes and interventions so far, the learned bias, and what happened: did the driver intervene while it stood,
with the hand to which side, how far the car was moved, the smallest margins to the lane lines on that pass.
Then the totals for the rule the car logs with and for the other rules of RULES: places that qualify and after how
many drives, precision (proposals the driver answered with an intervention), recall (interventions that had a
proposal standing), how often the learned bias pointed the way the driver then moved the car, and proposals without
an intervention per hour of lateral control, and how many of those had a margin under MARGIN_SHORT_M on that pass.

Places are named by the table's serial numbers only. No position is printed, and none is written anywhere.

What the twin feeds that the car does not: the archive's position is interpolated to the 100 Hz grid, here sampled
every FIX_EVERY rows where the fix flag is set (the car gets its fixes at about 10 Hz); the car's curvature is the
archive's k_meas and the request's is k_ctrl; the pitch change over 1 s is taken from the pose's pitch. The factory
camera's lines are fed only with --fcam (the car does not have them in controlsd as shipped).

Usage: PYTHONPATH=. python tools/i6nv3_bench/place_memory_replay.py [--quiet] [--fcam] <archive.npz> ...
"""
import os
import sys

import numpy as np

from openpilot.selfdrive.controls.lib import place_memory as pm

FIX_EVERY = 10
# name -> (passes, interventions in one direction, their share of all, interventions per pass, margin rule)
RULES = {
  "logged": pm.RULE,
  "2 of 3, quarter": (3, 2, 0.67, 0.25, False),
  "3 of 3, half": (3, 3, 0.67, 0.5, False),
  "3 of 3, quarter": (3, 3, 0.67, 0.25, False),
  "4 of 4, half": (4, 4, 0.67, 0.5, False),
  "3 of 3, two thirds": (3, 3, 0.67, 0.67, False),
  "2 of 3, quarter, margin": (3, 2, 0.67, 0.25, True),
}
HOLD = int(round(pm.HOLD_S / pm.DT))


def _col(d, name, n, default):
  if name in d.files:
    a = np.asarray(d[name])
    if a.shape == (n,):
      return a
  return np.full(n, default)


def feed(mem, d, fcam: bool = False):
  """one archive through the memory. Returns (looks, interventions, info): looks = (step, summary) of every look-ahead
  change, interventions = the module's own rows of this drive (step, hand +1 left / -1 right, move m, curvature),
  info = the drive's sums and the margin columns."""
  n = len(d["T"])
  v = np.nan_to_num(np.asarray(d["v"], float)) / 3.6
  lat = np.asarray(d["lat"]).astype(bool)
  if "passive" in d.files and bool(d["passive"]):
    lat = np.zeros(n, bool)
  pressed = np.asarray(d["pressed"]).astype(bool)
  tq = np.nan_to_num(np.asarray(d["tq_s"], float))
  blink = np.asarray(d["lb"]).astype(bool) | np.asarray(d["rb"]).astype(bool) | (np.nan_to_num(_col(d, "lcs", n, 0.0).astype(float)) != 0)
  blink |= _col(d, "blink_state", n, 0) > 0
  k_car = np.nan_to_num(_col(d, "k_meas", n, 0.0).astype(float))
  k_req = np.nan_to_num(_col(d, "k_ctrl", n, 0.0).astype(float))
  pitch = np.nan_to_num(_col(d, "pose_pitch", n, 0.0).astype(float))
  dp = np.zeros(n)
  dp[100:] = np.degrees(pitch[100:] - pitch[:-100])
  yl, yr = _col(d, "ll_y_l", n, np.nan).astype(float), _col(d, "ll_y_r", n, np.nan).astype(float)
  pl, pr = _col(d, "ll_p_l", n, np.nan).astype(float), _col(d, "ll_p_r", n, np.nan).astype(float)
  has_lines = bool(np.isfinite(yl).any())
  la, lo = _col(d, "gps_lat", n, 0.0).astype(float), _col(d, "gps_lon", n, 0.0).astype(float)
  fx = _col(d, "gps_fix", n, -1)
  ok = (fx == 1) if (fx >= 0).any() else (la != 0)
  fc = None
  if fcam and "fcam_l" in d.files:
    fl, fr = np.asarray(d["fcam_l"], float), np.asarray(d["fcam_r"], float)
    fq = (_col(d, "fcam_ql", n, -1) >= 2) & (_col(d, "fcam_qr", n, -1) >= 2) & (fl < -0.3) & (fr > 0.3)
    fc = (fl, fr, fq)
  looks = []
  mem.hook = lambda step, look: looks.append((step, look))
  first = len(mem.events)
  n0 = mem.n
  step, fix = mem.step, mem.fix
  rows = zip(v.tolist(), lat.tolist(), pressed.tolist(), tq.tolist(), blink.tolist(), k_car.tolist(), k_req.tolist(), dp.tolist(),
             yl.tolist(), yr.tolist(), pl.tolist(), pr.tolist(), la.tolist(), lo.tolist(), ok.tolist())
  out = np.zeros((n, 6), np.int32)
  for i, (v_, lat_, pr_, tq_, bl_, kc_, kr_, dp_, yl_, yr_, pl_, pp_, la_, lo_, ok_) in enumerate(rows):
    if i % FIX_EVERY == 0:
      fix(la_, lo_, ok_)
    f = (fc[0][i], fc[1][i]) if fc is not None and fc[2][i] else None
    out[i] = step(v_, lat_, pr_, tq_, bl_, kc_, kr_, dp_, (yl_, yr_, pl_, pp_) if has_lines else None, f)
  mem.close()
  mem.hook = None
  ivs = [(e[0] - n0 - 1, e[3], e[4], e[5], e[2]) for e in mem.events[first:] if e[1] == "iv"]
  looks = [(s - n0 - 1, lk) for s, lk in looks]
  m_l = np.where(np.isfinite(yl) & (np.minimum(pl, pr) >= pm.LINE_PROB), -yl - pm.HALF_WIDTH_M, np.nan)
  m_r = np.where(np.isfinite(yr) & (np.minimum(pl, pr) >= pm.LINE_PROB), yr - pm.HALF_WIDTH_M, np.nan)
  info = dict(n=n, lat_h=float(lat.sum()) / 360000.0, m_l=m_l, m_r=m_r, out=out)
  return looks, ivs, info


def episodes(looks, rule, n):
  """the proposals of one rule: (first step, last step, summary at the start) - what the car would log with that rule"""
  eps = []
  for s, lk in looks:
    if not pm.would_act(lk, rule):
      continue
    if eps and s <= eps[-1][1]:
      eps[-1][1] = min(s + HOLD, n - 1)   # held on: the block ahead still qualifies (the id stays the first one's)
    else:
      eps.append([s, min(s + HOLD, n - 1), lk])
  return eps


def judge(eps, ivs, info):
  """every proposal against the interventions of the drive: rows (episode, intervention or None, margins)"""
  rows = []
  used = set()
  for a, b, lk in eps:
    hit = None
    for j, iv in enumerate(ivs):
      if a <= iv[0] <= b:
        hit = iv
        used.add(j)
        break
    with np.errstate(all="ignore"):
      sl = slice(a, b + 1)
      ml = float(np.nanmin(info["m_l"][sl])) if np.isfinite(info["m_l"][sl]).any() else float("nan")
      mr = float(np.nanmin(info["m_r"][sl])) if np.isfinite(info["m_r"][sl]).any() else float("nan")
    rows.append((a, b, lk, hit, ml, mr))
  return rows, used


def _side(x):
  return "left" if x > 0 else "right" if x < 0 else "none"


def run(paths, quiet: bool = False, fcam: bool = False, write=sys.stdout.write, rules=None):
  rules = dict(RULES if rules is None else rules)
  mem = pm.PlaceMemory(record=True)
  tot = {name: dict(places={}, prop=0, hit=0, iv=0, cov=0, agree=0, agree_n=0, hand=0, hand_n=0, short=0, by3=[[0, 0, 0, 0] for _ in range(3)]) for name in rules}
  lat_h = 0.0
  drives = 0
  third = max(1, -(-len(paths) // 3))
  for k, path in enumerate(paths):
    try:
      d = np.load(path, allow_pickle=True)
      need = [c for c in ("T", "v", "lat", "pressed", "tq_s", "lb", "rb") if c not in d.files]
      if need:
        write("%s: skipped (no %s)\n" % (os.path.basename(path), ", ".join(need)))
        continue
      looks, ivs, info = feed(mem, d, fcam)
    except Exception as e:
      write("%s: skipped (%s)\n" % (os.path.basename(path), type(e).__name__))
      continue
    drives += 1
    lat_h += info["lat_h"]
    name0 = os.path.splitext(os.path.basename(path))[0][-2:]
    for name, rule in rules.items():
      t = tot[name]
      eps = episodes(looks, rule, info["n"])
      rows, used = judge(eps, ivs, info)
      t["prop"] += len(rows)
      t["iv"] += len(ivs)
      t["cov"] += len(used)
      g = t["by3"][min(k // third, 2)]
      g[0] += len(rows)
      g[2] += len(ivs)
      g[3] += len(used)
      for a, b, lk, hit, ml, mr in rows:
        t["places"].setdefault(lk[5], drives)
        if hit is not None:
          t["hit"] += 1
          g[1] += 1
          if lk[6] != 0 and hit[2] == hit[2] and hit[2] != 0:
            t["agree_n"] += 1
            t["agree"] += (lk[6] > 0) == (hit[2] > 0)
          want = 1 if lk[1] > lk[2] else -1 if lk[2] > lk[1] else 0
          if want:
            t["hand_n"] += 1
            t["hand"] += want == hit[1]
        elif min(ml, mr) < pm.MARGIN_SHORT_M:
          t["short"] += 1
      if name == next(iter(rules)):
        write("drive %s: %.2f h lateral, cells %d, trouble places %d, interventions %d, proposals %d (answered %d)\n" % (
          name0, info["lat_h"], mem.cells(), len(mem.event), len(ivs), len(rows), sum(1 for r in rows if r[3] is not None)))
        if not quiet:
          for a, b, lk, hit, ml, mr in rows:
            what = "no intervention" if hit is None else "driver intervened, hand %s, moved the car %s" % (
              _side(hit[1]), "?" if hit[2] != hit[2] else "%+.2f m (%s)" % (hit[2], _side(hit[2])))
            write("   place %5d  passes %3d  interventions left %d right %d  bias %+.2f m (%s)  confidence %3d  -> %s; margins left %.2f right %.2f m\n" % (
              lk[5], lk[0], lk[1], lk[2], lk[6] * pm.MOVE_UNIT_M, _side(lk[6]), lk[7], what, ml, mr))
  write("\n%d drives, %.1f h of lateral control; table at the end: %d cells, %d trouble places\n" % (drives, lat_h, mem.cells(), len(mem.event)))
  write("rule = (passes, interventions in one hand direction, their share, interventions per pass, margin rule)\n")
  write("%-24s %-26s %6s %9s %9s %8s %6s %9s %9s %9s %8s %12s\n" % (
    "rule", "constants", "places", "first at", "proposals", "answered", "prec.", "recall", "bias way", "hand way", "false/h", "short margin"))
  res = {}
  for name, rule in rules.items():
    t = tot[name]
    first = sorted(t["places"].values())
    r = dict(places=len(first), first=first[0] if first else 0, proposals=t["prop"], answered=t["hit"], interventions=t["iv"], covered=t["cov"],
             precision=t["hit"] / t["prop"] if t["prop"] else float("nan"), recall=t["cov"] / t["iv"] if t["iv"] else float("nan"),
             bias_agree=t["agree"], bias_n=t["agree_n"], hand_agree=t["hand"], hand_n=t["hand_n"], short=t["short"],
             false_per_h=(t["prop"] - t["hit"]) / lat_h if lat_h else float("nan"), by3=t["by3"], drives=drives, lat_h=lat_h)
    res[name] = r
    write("%-24s %-26s %6d %9s %9d %8d %6.2f %4d/%-4d %4d/%-4d %4d/%-4d %8.2f %12d\n" % (
      name, str(tuple(rule)), r["places"], ("drive %d" % r["first"]) if first else "-", r["proposals"], r["answered"], r["precision"], r["covered"], r["interventions"],
      r["bias_agree"], r["bias_n"], r["hand_agree"], r["hand_n"], r["false_per_h"], r["short"]))
  write("by third of the drives (proposals, answered, interventions, covered):\n")
  for name in rules:
    write("  %-24s %s\n" % (name, "  |  ".join("%d, %d, %d, %d" % tuple(g) for g in tot[name]["by3"])))
  return res, mem


def main(argv):
  args = [a for a in argv if not a.startswith("--")]
  if not args:
    sys.stdout.write(__doc__)
    return 1
  run(args, quiet="--quiet" in argv, fcam="--fcam" in argv)
  return 0


if __name__ == "__main__":
  sys.exit(main(sys.argv[1:]))
