"""Run a tree over the road pieces.

  python run.py TAG [--tree DIR] [--set tun|held|all|quick] [--seed N] [--jobs N] [--roads r001_002,...]
                    [--sw NAME=VALUE ...]                       switches of the tree, e.g. --sw PLAN_SMOOTH=False
                    [--delay MS]     extra delay between the bus and the wheel
                    [--jump M]       one line reads M closer for 1.5 s at once, every 15 s
                    [--slow M]       one line drifts M closer within 3 s, back after 5 s, every 15 s
                    [--weak P]       one line's probability at most P for 6 s, every 15 s
                    [--weak-std M]   the stated uncertainty (laneLineStds) of that line at least M in the same 6 s
                    [--weak-err G]   the reading errors of that line times G in the same 6 s
                    [--push M]       the car is moved sideways by M within 1 s, every 15 s
  python run.py TAG --recorded       the recording itself as a run (to compare with a simulated one)

TREE (environment) or --tree: root of the tree to test. seed 0 = the recorded reading errors of the lines, 1, 2, ... = the
same errors from another moment. Results: work/runs/TAG/<road>.npz (columns: see loop.simulate) and run.json. A run into
an existing TAG with other settings is refused; with the same settings only the missing roads are run."""
import argparse
import ast
import importlib
import importlib.util
import json
import os
import re
import sys
import time
import types
import zlib

for _v in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS"):
  os.environ.setdefault(_v, "1")

import numpy as np

import common as C


class Tree:
  """the modules of a tree, with switches set"""

  def __init__(self, root, switches):
    root = os.path.abspath(root)
    sys.dont_write_bytecode = True
    sys.path[:0] = [root, os.path.join(root, "opendbc_repo"), os.path.join(root, "tools", "i6nv3_bench")]
    os.chdir(root)
    self.rc = importlib.import_module("replay_cc"); self.chain = importlib.import_module("replay_chain")
    self.e184 = self.rc.load_e184()
    self.rc.load_e184 = lambda: self.e184
    if importlib.util.find_spec("tinygrad") is None and not os.path.isdir(os.path.join(root, "tinygrad_repo", "tinygrad")):
      # controlsd takes one number from modeld, which needs the model runner: read it from the source instead
      with open(os.path.join(root, "openpilot", "selfdrive", "modeld", "modeld.py")) as f:
        num = re.search(r"^LAT_SMOOTH_SECONDS\s*=\s*([0-9.]+)", f.read(), re.M).group(1)
      m = types.ModuleType("openpilot.selfdrive.modeld.modeld"); m.LAT_SMOOTH_SECONDS = float(num)
      sys.modules[m.__name__] = m
    self.e184.mk_controls()
    from opendbc.car.hyundai.values import CarControllerParams
    import opendbc.car.hyundai.carcontroller as ccm
    import openpilot.selfdrive.controls.controlsd as cd
    import openpilot.selfdrive.controls.lib.drive_helpers as dh
    import openpilot.selfdrive.controls.lib.latcontrol_angle as lca
    assert os.path.abspath(cd.__file__).startswith(root + os.sep), "controlsd comes from another tree"
    for x in switches:
      name, _, val = x.partition("=")
      hit = [m for m in (cd, dh, lca, CarControllerParams, ccm) if hasattr(m, name)]
      if not hit:
        raise SystemExit(f"no such switch: {name}")
      for m in hit:
        old, new = getattr(m, name), ast.literal_eval(val)
        if isinstance(old, bool) != isinstance(new, bool) or isinstance(old, tuple) != isinstance(new, tuple):
          raise SystemExit(f"{name}: {new!r} does not fit the shipped {old!r}")
        setattr(m, name, new)


_W = {}


def _init(root, sw):
  _W["tree"] = Tree(root, sw) if root else None


def _one(job):
  import loop
  road, out, fit, seed, opt = job
  src = os.path.join(C.WORK, "roads", road + ".npz")
  r = loop.recorded(src) if opt is None else loop.simulate(src, _W["tree"], fit, seed, opt)
  tmp = out + ".part.npz"
  np.savez_compressed(tmp, **r)
  os.replace(tmp, out)
  return road, bool(r["lost"]), len(r["v"])


def pick(name, roads=""):
  with open(os.path.join(C.WORK, "roads", "index.json")) as f:
    rs = json.load(f)["roads"]
  if roads:
    return [r["road"] for r in rs if r["road"] in roads.split(",")]
  if name == "quick":          # about 15 min of road: pieces that are mostly of one class, in a fixed mixed order, one per
    out = []                    # drive and class before a second one
    for q, sec, share in (("compound", 300, 0.5), ("single", 240, 0.5), ("straight", 300, 0.9)):
      got, per = 0.0, {}
      cand = sorted((r for r in rs if r[q] > share * (r["sec"] - 5.0) and r["sec"] <= 75), key=lambda r: zlib.crc32(r["road"].encode()))
      for turn in range(9):
        for r in cand:
          if got < sec and r["road"] not in out and per.get(r["drive"], 0) == turn:
            out.append(r["road"]); got += r[q]; per[r["drive"]] = turn + 1
    return sorted(out)
  return [r["road"] for r in rs if name == "all" or r["held"] == (name == "held")]


def main():
  ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
  ap.add_argument("tag"); ap.add_argument("--tree", default=os.environ.get("TREE", os.getcwd()))
  ap.add_argument("--set", default="quick", choices=("tun", "held", "all", "quick")); ap.add_argument("--roads", default="")
  ap.add_argument("--seed", type=int, default=0); ap.add_argument("--jobs", type=int, default=1)
  ap.add_argument("--sw", nargs="+", action="extend", default=[]); ap.add_argument("--recorded", action="store_true")
  for x in ("delay", "jump", "slow", "weak", "push", "weak-std", "weak-err"):
    ap.add_argument("--" + x, type=float, default=0.0)
  a = ap.parse_args()
  names = [x.partition("=")[0] for x in a.sw]
  if len(set(names)) != len(names) or any("=" not in x for x in a.sw):
    raise SystemExit(f"switches must be NAME=VALUE, each once: {a.sw}")
  print(f"{a.tag}: set {a.set}, seed {a.seed}, switches {sorted(a.sw) or 'none (as shipped)'}", flush=True)
  opt = dict(delay_ms=a.delay, jump=a.jump, slow=a.slow, weak=a.weak, push=a.push, weak_std=a.weak_std, weak_err=a.weak_err)
  out = os.path.join(C.WORK, "runs", a.tag)
  os.makedirs(out, exist_ok=True)
  fit = None if a.recorded else C.fit_json()
  meta = dict(tree="" if a.recorded else os.path.abspath(a.tree), fit=zlib.crc32(json.dumps(fit, sort_keys=True).encode()),
              switches=sorted(a.sw), seed=a.seed, options=opt, recorded=a.recorded)
  mf = os.path.join(out, "run.json")
  if os.path.exists(mf) and json.load(open(mf)) != meta:
    raise SystemExit(f"{a.tag} exists with other settings: {open(mf).read()}")
  with open(mf, "w") as f:
    json.dump(meta, f)
  jobs = [(r, os.path.join(out, r + ".npz"), fit, a.seed, None if a.recorded else opt) for r in pick(a.set, a.roads)]
  jobs = [j for j in jobs if not os.path.exists(j[1])]
  root = None if a.recorded else a.tree
  t0, sec, lost = time.time(), 0.0, []
  if a.jobs > 1:
    import multiprocessing as mp
    with mp.get_context("spawn").Pool(a.jobs, _init, (root, a.sw)) as p:
      done = list(p.imap_unordered(_one, jobs))
  else:
    _init(root, a.sw)
    done = [_one(j) for j in jobs]
  for r, bad, n in done:
    sec += n * C.DT
    if bad:
      lost.append(r)
  print(f"{a.tag}: {len(done)} roads, {sec / 60:.1f} min of road in {time.time() - t0:.0f} s; left the recorded path by 2 m: {sorted(lost) or 'none'}")


if __name__ == "__main__":
  main()
