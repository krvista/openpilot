#!/usr/bin/env python3
"""rlog -> one small npz per segment for evaluate.py.

  python tools/wk2_eval/extract.py --data DIR b9 ba bf      # fetch these routes from the drive log repo (gh CLI)
  python tools/wk2_eval/extract.py --data DIR a.rlog.zst    # local files

Each rlog is fetched, read and deleted one at a time. Segments already extracted are skipped.
"""
import argparse
import io
import os
import re
import subprocess
import tempfile
from multiprocessing import Pool

import numpy as np

REPO, BRANCH = "krvista/drivelog", "wk2-drivelog"
ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
XI = (0, 4, 6, 8, 10)   # lane line points kept (0, 3, 6.75, 12, 18.75 m)
TI = (0, 6, 8, 10, 13)  # plan points kept
CTRL = ("v a angle rate pressed storque lat dcurv roll angoff stiff sr lag pitch tq_out l1 l2 mcurv lblink rblink").split()
LANE = ("v lat pressed storque lblink rblink lbsm rbsm lcs mcurv camoff pr1 pr2".split()
        + [f"ll{line}_{i}" for line in (1, 2) for i in XI] + [f"p{axis}{i}" for axis in "xy" for i in TI])
NAME = re.compile(r"_000000([0-9a-f]{2})--[0-9a-f]+--(\d+)--rlog\.zst$")

_log = None


def events(path):
  global _log
  import capnp
  import zstandard
  if _log is None:
    capnp.remove_import_hook()
    _log = capnp.load(f"{ROOT}/cereal/log.capnp", imports=[f"{ROOT}/cereal"])
  with open(path, "rb") as f:
    data = zstandard.ZstdDecompressor().stream_reader(io.BytesIO(f.read())).read()
  try:
    yield from _log.Event.read_multiple_bytes(data)
  except Exception:
    return  # truncated at power-off: keep what was read


def convert(path, out, route, seg):
  cs = cc = ctl = lp = ld = co = lane = None
  camoff, commit = 0.0, ""
  tc, ctrl, tl, lanes = [], [], [], []
  for e in events(path):
    w, t = e.which(), e.logMonoTime * 1e-9
    if w == "carState":
      cs = e.carState
    elif w == "controlsState":
      ctl = e.controlsState
    elif w == "liveParameters":
      lp = e.liveParameters
    elif w == "liveDelay":
      ld = e.liveDelay
    elif w == "carOutput":
      co = e.carOutput
    elif w == "initData":
      commit = e.initData.gitCommit
      for kv in e.initData.params.entries:
        if kv.key == "CameraOffset":
          try:
            camoff = float(kv.value)
          except ValueError:
            pass
    elif w == "carControl":
      cc = e.carControl
      if None in (cs, lp, ld, ctl, lane):
        continue
      ned = list(cc.orientationNED)
      tc.append(t)
      ctrl.append([cs.vEgo, cs.aEgo, cs.steeringAngleDeg, cs.steeringRateDeg, cs.steeringPressed, cs.steeringTorque, cc.latActive,
                   ctl.desiredCurvature, lp.roll, lp.angleOffsetDeg, lp.stiffnessFactor, lp.steerRatio, ld.lateralDelay,
                   ned[1] if len(ned) > 1 else 0., co.actuatorsOutput.torque if co is not None else 0., *lane, cs.leftBlinker, cs.rightBlinker])
    elif w == "modelV2":
      m = e.modelV2
      lines, probs = list(m.laneLines), list(m.laneLineProbs)
      ok = len(lines) == 4 and len(probs) == 4
      lane = (lines[1].y[0], lines[2].y[0], m.action.desiredCurvature) if ok else (0., 0., m.action.desiredCurvature)
      if cs is None or cc is None or ctl is None or not ok or len(m.position.y) < 33:
        continue
      tl.append(t)
      lanes.append([cs.vEgo, cc.latActive, cs.steeringPressed, cs.steeringTorque, cs.leftBlinker, cs.rightBlinker, cs.leftBlindspot,
                    cs.rightBlindspot, m.meta.laneChangeState.raw, m.action.desiredCurvature, camoff, probs[1], probs[2],
                    *(lines[k].y[i] for k in (1, 2) for i in XI), *(m.position.x[i] for i in TI), *(m.position.y[i] for i in TI)])
  save(out, route, seg, commit, tc, ctrl, tl, lanes)
  return commit, len(tc), len(tl)


def save(out, route, seg, commit, tc, ctrl, tl, lanes):
  tmp = f"{out}.tmp.npz"
  np.savez_compressed(tmp, route=route, seg=seg, commit=commit, tc=np.array(tc, np.float64), tl=np.array(tl, np.float64),
                      ctrl=np.array(ctrl, np.float32).reshape(-1, len(CTRL)), lane=np.array(lanes, np.float32).reshape(-1, len(LANE)))
  os.replace(tmp, out)


def job(args):
  src, data = args
  m = NAME.search(src)
  out = os.path.join(data, f"{m[1]}_{int(m[2]):03d}.npz")
  if os.path.exists(out):
    return None
  if os.path.exists(src):
    return os.path.basename(out), *convert(src, out, m[1], int(m[2]))
  with tempfile.TemporaryDirectory(dir=data) as d:
    path = os.path.join(d, "rlog.zst")
    for _ in range(4):
      with open(path, "wb") as f:
        r = subprocess.run(["gh", "api", "-H", "Accept: application/vnd.github.raw", f"repos/{REPO}/contents/{src}?ref={BRANCH}"], stdout=f)
      if r.returncode == 0:
        return os.path.basename(out), *convert(path, out, m[1], int(m[2]))
  raise RuntimeError(f"could not fetch {src}")


def main():
  p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
  p.add_argument("--data", required=True, help="directory for the npz files")
  p.add_argument("source", nargs="+", help="route ids (last two hex digits) or rlog files")
  a = p.parse_args()
  os.makedirs(a.data, exist_ok=True)
  files = [s for s in a.source if os.path.exists(s)]
  routes = set(a.source) - set(files)
  if routes:
    tree = subprocess.run(["gh", "api", f"repos/{REPO}/git/trees/{BRANCH}?recursive=1", "--jq", ".tree[].path"],
                          check=True, capture_output=True, text=True).stdout.split("\n")
    found = [f for f in tree if (m := NAME.search(f)) and m[1] in routes]
    missing = routes - {NAME.search(f)[1] for f in found}
    if missing:
      p.error(f"not in {REPO}: {' '.join(sorted(missing))}")
    files += found
  if bad := [f for f in files if not NAME.search(f)]:
    p.error(f"not an rlog name: {bad[0]}")
  with Pool(4) as pool:
    for r in pool.imap_unordered(job, [(f, a.data) for f in files]):
      if r:
        print(*r, flush=True)


if __name__ == "__main__":
  main()
