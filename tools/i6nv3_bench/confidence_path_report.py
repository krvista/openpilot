"""Recompute matched comparisons from the published, de-identified trial tables."""
import argparse
import csv
from collections import defaultdict
import math
from pathlib import Path


def read(file):
  with file.open(encoding="utf-8") as f:
    return list(csv.DictReader(f))


def pooled(rows, key):
  # Use the valid sample count of the corresponding measurement, not clip count.
  band = key in {"tx", "md", "sensor", "sas", "sas_cont"}
  weight = "nband" if band else "n" + key
  data = [(float(r[key]), int(r[weight])) for r in rows if r[key] and int(r[weight])]
  if not data:
    return math.nan
  total = sum(n for _, n in data)
  if band:
    return math.sqrt(math.fsum(x * x * n for x, n in data) / total)
  return math.fsum(x * n for x, n in data) / total


def comparisons(trials, forks):
  table = {}
  by_group = defaultdict(list)
  for row in trials:
    key = row["trial"], row["arm"]
    if key in table:
      raise ValueError(f"duplicate {key}")
    table[key] = row
    if row["arm"] not in ("base", "watch"):
      by_group[row["method"], row["group"], row["arm"]].append(row)
  for (method, group, arm), run in sorted(by_group.items()):
    base = [table[row["trial"], "base"] for row in run]
    for r, b in zip(run, base, strict=True):
      watch = table[r["trial"], "watch"]
      for name in ("start", "end", "n", "nop", "noem", "nstraight_op", "nstraight_oem", "nband"):
        if r[name] != b[name]:
          raise ValueError(f"mismatched support for {name} in {r['trial']}")
      for name in ("op", "oem", "inner", "outer", "tx", "md", "sas", "txchanged", "gainchanged", "actchanged"):
        if watch[name] != b[name]:
          raise ValueError(f"control arm changed in {r['trial']}")
    summary = dict(method=method, group=group, arm=arm, windows=len(base))
    for col in ("n", "nband", "nop", "noem", "nstraight_op", "nstraight_oem", "used", "txchanged", "actchanged", "hard"):
      summary[col] = sum(int(r[col]) for r in run)
    for metric in ("op", "oem", "straight_op", "straight_oem", "tx", "md", "sensor", "sas", "sas_cont"):
      a = pooled(base, metric)
      b = pooled(run, metric)
      summary[metric + "_base"] = a
      summary[metric] = b
      if metric in ("op", "oem", "straight_op", "straight_oem"):
        summary[metric + "_diff"] = b - a
      else:
        summary[metric + "_pct"] = 100 * (b / a - 1) if a > 0 else math.nan
    selected = {r["trial"] for r in run}
    checks = [r for r in forks if r["trial"] in selected and r["arm"] == arm]
    summary["fork_windows"] = len({r["trial"] for r in checks})
    for col in ("n", "co", "hard", "both_hold", "slow", "lost", "active_changed", "press_changed"):
      summary["fork_" + col] = sum(int(r[col]) for r in checks) if checks else ""
    summary["max_extra_ms"] = max((float(r["max_extra_ms"]) for r in checks if r["max_extra_ms"]), default="")
    yield summary


def main():
  ap = argparse.ArgumentParser(description=__doc__)
  ap.add_argument("directory", type=Path, nargs="?", default=Path(__file__).resolve().parent / "confidence_path")
  args = ap.parse_args()
  trials = read(args.directory / "comparison.csv")
  forks = read(args.directory / "forks.csv")
  import sys
  writer = None
  for row in comparisons(trials, forks):
    if writer is None:
      writer = csv.DictWriter(sys.stdout, list(row))
      writer.writeheader()
    writer.writerow({k: round(v, 7) if isinstance(v, float) else v for k, v in row.items()})


if __name__ == "__main__":
  main()
