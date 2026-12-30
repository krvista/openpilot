#!/usr/bin/env python3
"""Replay one stretch of a drive for one arm. Run from the root of the tree to test.

  python arm.py OUT ARM DRIVE:SEG-SEG [NAME=value ...] [CC.NAME=value ...] [--ripple DEG,PHASE[,HZ]] [--no-panda] [--rain-w W]
  python arm.py --list OUTDIR ARM LISTFILE [NAME=value ...] [--part I/N]      every stretch of a list, in one process, resumable

OUT = the npz to write (the folder is made). NAME = a constant of controlsd, CC.NAME = a CarControllerParams switch, value = a
python literal. Environment: REPLAY_ARCHIVES (folder of the extracted drives), REPLAY_PANDA (the safety library; built there
when the file does not exist; without the variable it is built in a temporary folder). --rain-w = the rain weight at
the start of the stretch, as an ended rain mode leaves it."""
import argparse
import os
import sys
import tempfile
import time

import numpy as np

import replay_lib as rl


def write(path, o, meta):
  os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
  part = f"{path}.{os.getpid()}.part"
  with open(part, "wb") as f:
    np.savez_compressed(f, **o, meta=np.array(meta))
  os.replace(part, path)


def main():
  ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
  ap.add_argument("out"); ap.add_argument("arm"); ap.add_argument("stretch"); ap.add_argument("switches", nargs="*")
  ap.add_argument("--list", action="store_true"); ap.add_argument("--part", default="0/1")
  ap.add_argument("--ripple"); ap.add_argument("--no-panda", action="store_true")
  ap.add_argument("--rain-w", type=float, default=0.0)
  a = ap.parse_args()
  rl.set_switches(a.switches)
  rip = None
  if a.ripple:
    r = [float(x) for x in a.ripple.split(",")]
    rip = (r[0], r[1], r[2] if len(r) > 2 else 0.3)
  lib = None
  if not a.no_panda:
    lib = os.environ.get("REPLAY_PANDA") or os.path.join(tempfile.mkdtemp(), "libsafety.so")
    if not os.path.exists(lib):
      rl.build_panda(lib)
  if a.list:
    i, n = (int(x) for x in a.part.split("/"))
    with open(a.stretch) as f:
      jobs = [x.split()[0] for x in f if x.strip() and not x.startswith("#")][i::n]
    jobs = [(os.path.join(a.out, a.arm, j.replace(":", "_") + ".npz"), j) for j in jobs]
  else:
    jobs = [(a.out, a.stretch)]
  drive, d, bad = None, None, 0
  for out, text in jobs:
    if a.list and os.path.exists(out):
      continue
    name, s0, s1 = rl.parse_stretch(text)
    if name != drive:
      d = rl.load(name); drive = name
    n0, n1 = rl.frames(d, s0, s1)
    t = time.monotonic()
    try:
      o = rl.run(d, n0, n1, rl.Panda(lib) if lib else None, rip, rain_w=a.rain_w)
    except Exception as e:  # noqa: BLE001 - the other stretches of a list still run
      if not a.list:
        raise
      print(f"{text} {a.arm} FAILED {type(e).__name__}: {e}", flush=True); bad += 1
      continue
    write(out, o, f"arm {a.arm}; stretch {text}; switches {' '.join(a.switches) or '-'}; ripple {rip}")
    print(f"{text} {a.arm} {len(o['idx'])} frames, active {int(o['on'].sum())}, panda refused {int((o['panda'] == 0).sum())}, "
          f"{time.monotonic() - t:.0f} s", flush=True)
  sys.exit(1 if bad else 0)


if __name__ == "__main__":
  main()
