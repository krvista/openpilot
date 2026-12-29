"""How well a simulated run follows the recording.   python check.py RECORDED_TAG SIM_TAG

RMS of the lane offset, of the simulated minus the recorded offset, and wheel travel (0.1 s low-pass), by road class.
The simulated tree is best the build that drove; a newer build differs from the recording on purpose."""
import os
import sys

import numpy as np

import common as C
import score


def main():
  ta, tb = sys.argv[1:3]
  acc = {}
  sd = []
  for road, _ in score.roads_of(ta, tb):
    a, b = score.result(ta, road), score.result(tb, road)
    sd.append((np.std(b["off"][500:].astype(float) - a["off"][500:]), road))
    for q, i, j, _ in score.segments(a["k_lane"].astype(float), a["v"].astype(float)):
      x = acc.setdefault(q, np.zeros(8))
      oa, ob = a["off"][i:j].astype(float), b["off"][i:j].astype(float)
      wa, wb = C.smooth(a["wheel"], 0.1)[i:j], C.smooth(b["wheel"], 0.1)[i:j]      # without the 0.1 deg grid of the recording
      x += [j - i, (oa ** 2).sum(), (ob ** 2).sum(), ((ob - oa) ** 2).sum(), np.abs(np.diff(wa)).sum(), np.abs(np.diff(wb)).sum(), ((wb - wa) ** 2).sum(),
            (ob - oa).sum()]
  print("class      min   offset rms rec / sim cm   sim-rec rms, mean cm   wheel travel rec / sim deg/min   wheel sim-rec rms deg")
  for q in score.CLASSES:
    if q in acc:
      x = acc[q]; n = x[0]
      r = lambda y: 100 * np.sqrt(y / n)  # noqa: E731
      print(f"{q:9s} {n / 6000:5.1f}   {r(x[1]):5.1f} / {r(x[2]):5.1f}            {r(x[3]):5.1f} {100 * x[7] / n:+5.1f}            "
            f"{x[4] / n * 6000:6.1f} / {x[5] / n * 6000:6.1f}   {np.sqrt(x[6] / n):.2f}")
  sd.sort()
  print("farthest from the recording:", [(r, round(100 * float(s))) for s, r in sd[-4:]], "cm rms")


if __name__ == "__main__":
  main()
