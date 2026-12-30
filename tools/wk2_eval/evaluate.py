#!/usr/bin/env python3
"""Score a WK2 steering change against a pinned commit on drive logs, always with the same rules.

  python tools/wk2_eval/evaluate.py --data DIR --baseline d5c41f5 --candidate HEAD
  python tools/wk2_eval/evaluate.py --data DIR --baseline d5c41f5 --candidate WORKTREE   # uncommitted changes too
  python tools/wk2_eval/evaluate.py --data DIR --baseline d5c41f5 --candidate HEAD --confirm --note "what and why"

Choose between candidates on the selection routes only. --confirm scores the one that was chosen on the routes held
back, and writes the result to ledger.jsonl: every look at those routes makes them a little less independent.
Method, limits and data: tools/WK2_STEERING.md, E.9."""
import argparse
import hashlib
import io
import json
import os
import pickle
import shutil
import subprocess
import sys
import tarfile
import tempfile
from collections import defaultdict
from datetime import UTC, datetime

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, "..", ".."))
LEDGER = os.path.join(HERE, "ledger.jsonl")
SELECTION = ("b4", "b5", "b6", "b7", "b8", "b9")  # everything newer is for confirmation

# Rules, fixed before looking at a result.
#   name: (label, unit, target, relative limit, absolute limit)
# Lower is better for all of them. A metric counts as changed only beyond BOTH limits.
METRICS = {
  "inside": ("curves: over 30 cm inside", "%", True, .05, .3),
  "outside": ("curves: over 20 cm outside", "%", False, .10, .3),
  "straight": ("straights: over 15 cm off centre", "%", True, .05, .5),
  "in_opp": ("press into the curve: torque against", "CAN*s", True, .05, .5),
  "in_ret": ("press into the curve: torque back, 3 s", "CAN*s", True, .05, .5),
  "out_opp": ("press out of the curve: torque against", "CAN*s", True, .05, .5),
  "out_ret": ("press out of the curve: torque back, 3 s", "CAN*s", True, .05, .5),
  "st_opp": ("press on a straight: torque against", "CAN*s", True, .05, .5),
  "st_ret": ("press on a straight: torque back, 3 s", "CAN*s", True, .05, .5),
}
RESAMPLES = 4000
FEW_DRIVES = 5  # with fewer, resampling them says little
ROUTE_SHARE = .5  # an improvement must show on at least this share of the routes

SCORED = ("selfdrive/controls/lib/curve_centering.py", "sunnypilot/modeld_v2/camera_offset_helper.py")
TORQUE_ONLY = ("selfdrive/controls/lib/latcontrol", "sunnypilot/selfdrive/controls/lib/latcontrol", "sunnypilot/selfdrive/controls/lib/nnlc/",
               "sunnypilot/neural_network_data/", "common/pid.py", "opendbc_repo/opendbc/car/torque_data/", "opendbc_repo/opendbc/car/vehicle_model.py")
EXPORT_DIRS = ("cereal", "common", "msgq_repo", "opendbc_repo", "openpilot", "selfdrive", "sunnypilot", "system", "tools")


def git(*args, text=True):
  return subprocess.run(["git", "-C", REPO, *args], check=True, capture_output=True, text=text).stdout


def resolve(ref):
  if ref == "WORKTREE":
    # a commit object of the tracked changes; the branch, index and files stay as they are
    return git("stash", "create").strip() or git("rev-parse", "HEAD").strip()
  return git("rev-parse", "--verify", f"{ref}^{{commit}}").strip()


def export(commit, dest):
  """Source files of a commit: Python, schemas and small data, no binaries."""
  names = []
  for line in git("ls-tree", "-r", "-l", commit).splitlines():
    meta, name = line.split("\t", 1)
    mode, _, _, size = meta.split()
    link = mode == "120000"
    if link or (name.split("/")[0] in EXPORT_DIRS and name.endswith((".py", ".json", ".capnp", ".dbc", ".toml")) and int(size) < 2_000_000):
      names.append(name)
  for i in range(0, len(names), 1000):
    data = git("archive", commit, "--", *names[i:i + 1000], text=False)
    with tarfile.open(fileobj=io.BytesIO(data)) as t:
      t.extractall(dest, filter="tar")


def segments(data):
  """{route: [(seg, path, logged commit)]}, segments too short to score left out."""
  routes = defaultdict(list)
  for name in sorted(os.listdir(data)):
    if name.endswith(".npz") and ".tmp" not in name:
      path = os.path.join(data, name)
      z = np.load(path)
      if len(z["tc"]) >= 300 and len(z["tl"]) >= 60:
        routes[str(z["route"])].append((int(z["seg"]), path, str(z["commit"])))
  return {r: sorted(s) for r, s in routes.items()}


class Log:
  """The parts of a segment that do not depend on the variant."""
  def __init__(self, path):
    from extract import CTRL, LANE
    z = np.load(path)
    c = {n: z["ctrl"][:, i].astype(float) for i, n in enumerate(CTRL)}
    m = {n: z["lane"][:, i].astype(float) for i, n in enumerate(LANE)}
    self.j = np.clip(np.searchsorted(z["tl"], z["tc"], side="right") - 1, 0, len(z["tl"]) - 1)
    v, n = c["v"], len(c["v"])
    accel = np.convolve(np.pad(c["mcurv"] * v ** 2, 7, "edge"), np.ones(15) / 15, "valid")
    self.sign = np.sign(accel)
    self.right = -(c["l1"] + c["l2"]) / 2  # car right of the model frame's lane centre (m)
    lat, pressed = c["lat"] > .5, c["pressed"] > .5
    calm = (c["lblink"] < .5) & (c["rblink"] < .5) & (m["lcs"][self.j] < .5)
    lines = (m["pr1"][self.j] >= .7) & (m["pr2"][self.j] >= .7) & (c["l2"] - c["l1"] > 2.5) & (c["l2"] - c["l1"] < 4.3)
    self.curve = lat & calm & ~pressed & lines & (v > 12) & (np.abs(accel) >= .3)
    self.straight = lat & calm & ~pressed & lines & (v > 12) & (np.abs(accel) < .25)
    self.presses = []
    edge = np.flatnonzero(np.diff(np.r_[0, pressed.astype(int), 0]))
    for s, e in zip(edge[::2], edge[1::2], strict=True):
      if e - s < 15 or s < 100 or e + 300 > n or v[s] < 12 or not (lat & calm)[s - 100:e + 300].all():
        continue
      side = np.sign(c["storque"][s:e].mean())
      kind = "st" if abs(accel[s]) < .25 else "in" if side * -self.sign[s] > 0 else "out"
      self.presses.append((s, e, side, kind))

  def score(self, r, driven):
    """Sums that can be added over segments."""
    # logged position in the road frame, plus what the variant moves the car by
    applied, follow = driven["shift"][self.j].T
    right = self.right - applied - (r["shift"][self.j, 1] - follow) - r["moved"]
    inside = right * self.sign
    out = defaultdict(float, curve_n=self.curve.sum(), inside=(inside[self.curve] > .3).sum(), outside=(inside[self.curve] < -.2).sum(),
                      straight_n=self.straight.sum(), straight=(np.abs(right[self.straight]) > .15).sum())
    for s, e, side, kind in self.presses:
      against = np.maximum(-side * r["torque"], 0.)
      out[kind + "_n"] += 1
      out[kind + "_opp"] += against[s:e].sum() * .01
      out[kind + "_ret"] += against[e:e + 300].sum() * .01
    return out


def run(commit, mode, routes, out_dir, tmp):
  """Run worker.py on `commit`'s own source in a process of its own."""
  os.makedirs(out_dir, exist_ok=True)
  with tempfile.TemporaryDirectory(dir=tmp) as d:
    root, job = os.path.join(d, "src"), os.path.join(d, "job.pkl")
    os.makedirs(root)
    export(commit, root)
    with open(job, "wb") as f:
      pickle.dump(routes, f)
    env = {k: v for k, v in os.environ.items() if k != "PYTHONPATH"} | {"OMP_NUM_THREADS": "1", "OPENBLAS_NUM_THREADS": "1", "PYTHONDONTWRITEBYTECODE": "1"}
    r = subprocess.run([sys.executable, "-W", "ignore", os.path.join(HERE, "worker.py"), root, mode, job, out_dir], cwd=d, env=env,
                       capture_output=True, text=True)
    if r.returncode:
      shutil.rmtree(out_dir)
      sys.exit(f"replay of {commit[:7]} failed:\n{r.stderr[-3000:]}")


def replay(commit, routes, logs, cache, tmp):
  """{(route, seg): (variant result, driven result)}, from the cache where the code, rules and log are the same."""
  h = hashlib.sha256()
  for name in ("worker.py", "stubs.py", "extract.py"):
    with open(os.path.join(HERE, name), "rb") as f:
      h.update(f.read())
  version = h.hexdigest()[:10]

  def missing(d, segs):
    return not all(os.path.exists(os.path.join(d, f"{r}_{s[0]:03d}.npz")) for r, s in segs)

  driven_dir = os.path.join(cache, f"driven_{version}")
  by_commit = defaultdict(dict)
  for r, segs in routes.items():
    if missing(driven_dir, [(r, s) for s in segs]):
      for logged in {s[2] for s in segs}:
        by_commit[logged][r] = [(s, p, False, None) for s, p, c in segs if c == logged]
  for logged, todo in by_commit.items():
    print(f"  driven by {logged[:7]}: {' '.join(todo)}", flush=True)
    run(logged, "driven", todo, driven_dir, tmp)

  def read(d, r, s):
    with np.load(os.path.join(d, f"{r}_{s:03d}.npz")) as z:
      return dict(z)

  driven = {(r, s[0]): read(driven_dir, r, s[0]) for r, segs in routes.items() for s in segs}
  out_dir = os.path.join(cache, f"{commit[:12]}_{version}")
  todo = {r: [(s, p, bool(logs[r, s].presses), driven[r, s]) for s, p, _ in segs]
          for r, segs in routes.items() if missing(out_dir, [(r, s) for s in segs])}
  if todo:
    print(f"  replay of {commit[:7]}: {' '.join(todo)}", flush=True)
    run(commit, "variant", todo, out_dir, tmp)
  return {k: (read(out_dir, *k), d) for k, d in driven.items()}


def total(sums):
  t = defaultdict(float)
  for s in sums:
    for k, v in s.items():
      t[k] += v
  r = {}
  for name in METRICS:
    if name in ("inside", "outside", "straight"):
      n = t["straight_n" if name == "straight" else "curve_n"]
      r[name] = 100. * t[name] / n if n else None
    else:
      n = t[name[:-3] + "n"]
      r[name] = t[name] / n if n else None  # per press
  return r, t


def change(name, base, cand):
  """-1 better, 0 no change that counts, 1 worse"""
  _, _, _, rel, absolute = METRICS[name]
  if base is None or cand is None or abs(cand - base) <= max(rel * base, absolute):
    return 0
  return 1 if cand > base else -1


def spread(base, cand):
  """{metric: 95 % range of the change in %}, from drawing whole drives again: segments of one drive are not independent.
  None where the draws do not give one. For reading only, the verdict does not use it."""
  routes = sorted(base)
  draw = np.random.default_rng(0).integers(len(routes), size=(RESAMPLES, len(routes)))
  b, c = ([total(d[r])[1] for r in routes] for d in (base, cand))
  out = {}
  for name in METRICS:
    count = {"inside": "curve_n", "outside": "curve_n", "straight": "straight_n"}.get(name, name[:-3] + "n")
    # the logged events are the same for both, so the counts cancel
    seen, x, y = (np.array([t[k] for t in d], float)[draw].sum(1) for d, k in ((b, count), (b, name), (c, name)))
    ok = (seen > 0) & (x > 0)
    out[name] = tuple(np.percentile(100 * (y[ok] / x[ok] - 1), (2.5, 97.5))) if len(routes) > 1 and ok.mean() > .95 else None
  return out


def judge(base, cand):
  """base, cand: {route: [sums]} -> (verdict, reasons, table rows)"""
  b, tb = total(s for v in base.values() for s in v)
  c, _ = total(s for v in cand.values() for s in v)
  worse, better, rows = [], [], []
  ranges = spread(base, cand)
  for name, (label, unit, target, _, _) in METRICS.items():
    ch = change(name, b[name], c[name])
    up = down = 0
    for r in base:
      x, y = total(base[r])[0][name], total(cand[r])[0][name]
      if x is not None and abs(y - x) > 1e-3 * max(x, 1e-9):
        up, down = up + (y > x), down + (y < x)
    if ch > 0:
      worse.append(label)
    elif ch < 0 and target:
      if down >= ROUTE_SHARE * len(base):
        better.append(label)
      else:
        ch = 0  # carried by a few routes
    rows.append((label, unit, b[name], c[name], ch, down, up, ranges[name]))
  return "FAIL" if worse else "PASS" if better else "NO CHANGE", worse or better, rows, tb


def unscored(base, cand):
  if base == cand:
    return [], []
  files = [f for f in git("diff", "--name-only", base, cand).splitlines()
           if f.split("/")[0] in EXPORT_DIRS and not f.startswith("tools/") and "/tests/" not in f and f not in SCORED]
  partly = [f for f in files if f.startswith(TORQUE_ONLY)]
  return partly, [f for f in files if f not in partly]


def main():
  shm = "/dev/shm" if os.access("/dev/shm", os.W_OK) else tempfile.gettempdir()
  p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
  p.add_argument("--data", required=True, help="npz directory made by extract.py")
  p.add_argument("--baseline", required=True, help="commit to compare with")
  p.add_argument("--candidate", required=True, help="commit, or WORKTREE for the uncommitted state of tracked files")
  p.add_argument("--confirm", action="store_true", help="score on the routes held back and write the ledger")
  p.add_argument("--note", default="", help="what is being tried (ledger, required with --confirm)")
  p.add_argument("--routes", nargs="+", help="only these routes; no verdict is written")
  p.add_argument("--cache", default=os.path.join(shm, "wk2_eval"))
  a = p.parse_args()
  if a.confirm and (a.routes or not a.note):
    p.error("--confirm needs --note, and always uses every route held back")

  base, cand = resolve(a.baseline), resolve(a.candidate)
  routes = segments(a.data)
  if a.routes:
    if lost := set(a.routes) - set(routes):
      p.error(f"no data for {' '.join(sorted(lost))}")
    routes = {r: routes[r] for r in a.routes}
  else:
    if lost := [r for r in SELECTION if r not in routes]:
      p.error(f"selection routes missing in --data: {' '.join(lost)}")
    routes = {r: s for r, s in routes.items() if (r in SELECTION) != a.confirm}
  if not routes:
    p.error("no routes to score")
  group = "chosen routes, for a look only" if a.routes else "confirmation" if a.confirm else "selection"

  os.makedirs(a.cache, exist_ok=True)
  logs = {(r, s[0]): Log(s[1]) for r, segs in routes.items() for s in segs}
  sums = []
  for commit in (base, cand):
    res = replay(commit, routes, logs, a.cache, a.cache)
    d = defaultdict(list)
    for (r, s), (x, driven) in res.items():
      d[r].append(logs[r, s].score(x, driven))
    sums.append(d)
  verdict, reasons, rows, n = judge(*sums)

  print(f"\n{group}: {' '.join(routes)}")
  print(f"curves {n['curve_n'] / 100:.0f} s, straights {n['straight_n'] / 100:.0f} s, presses in/out/straight {n['in_n']:.0f}/{n['out_n']:.0f}/{n['st_n']:.0f}")
  print(f"{'':42s}{a.baseline[:10]:>11s}{a.candidate[:10]:>11s}{'change':>9s}   {'95% range':16s}routes better/worse")
  for label, unit, x, y, ch, down, up, ci in rows:
    if x is None:
      print(f"{label:42s}{'no data':>11s}")
      continue
    pct = f"{100 * (y / x - 1):+.1f}%" if x else "-"
    print(f"{label:42s}{x:11.2f}{y:11.2f}{pct:>9s}   {f'{ci[0]:+.1f} .. {ci[1]:+.1f}' if ci else '-':16s}{down}/{up}   {unit}{('', '  WORSE', '  better')[ch]}"
          + ("  (range includes no change)" if ch and ci and round(ci[0], 1) <= 0 <= round(ci[1], 1) else ""))
  if len(routes) < FEW_DRIVES:
    print(f"only {len(routes)} drives: the ranges are rough and probably too narrow")
  partly, never = unscored(base, cand)
  if partly:
    print("\nonly scored through the torque while the driver presses:\n  " + "\n  ".join(partly))
  if never:
    print("\nNOT scored, needs its own check:\n  " + "\n  ".join(never))
  print(f"\n{verdict}" + (f": {'; '.join(reasons)}" if reasons else ""))

  if a.confirm:
    if a.candidate == "WORKTREE":
      cand = "uncommitted"
    seen = 0
    if os.path.exists(LEDGER):
      with open(LEDGER) as f:
        seen = sum(1 for _ in f)
    entry = {"time": datetime.now(UTC).strftime("%Y-%m-%dT%H:%MZ"), "baseline": base[:7], "candidate": cand[:11], "note": a.note,
             "routes": list(routes), "verdict": verdict, "reasons": reasons, "not_scored": never,
             "metrics": {k: [None if v is None else round(v, 3) for v in r[2:4]] for k, r in zip(METRICS, rows, strict=True)},
             "range_pct": {k: r[7] and [round(v, 1) for v in r[7]] for k, r in zip(METRICS, rows, strict=True)}}
    with open(LEDGER, "a") as f:
      f.write(json.dumps(entry, ensure_ascii=False) + "\n")
    print(f"look number {seen + 1} at the confirmation routes, written to {os.path.relpath(LEDGER, REPO)}")
  return {"PASS": 0, "NO CHANGE": 0, "FAIL": 1}[verdict]


if __name__ == "__main__":
  sys.exit(main())
