#!/usr/bin/env python3
"""Phase 148 (report §179 8.3 / §180): segment continuity of the drivelog branch.

Lists, per route, the rlog segments on the branch and the segment numbers MISSING between 0 and the highest one (e3 seg
12 and db 6-7 were lost that way: the push script uploads what the device has, and nothing noticed the hole before the
device's deleter removed the originals about two weeks later). Reads only the tree listing (git ls-tree --name-only: no
blob is fetched in a blobless clone). Routes pruned from the branch are gone from the tree and are not reported; a
pruned.txt (--pruned FILE, one file name per line) puts those segments back for the check. The device-side manifest
(drivelog.sh, manifest.txt on the branch) says which numbers the device itself still had.

Usage: seg_check.py [--repo DIR] [--ref REF] [--route 000000e3[,...]] [--all] [--pruned FILE] [--json]
  default: --repo /home/user/dl/repo --ref origin/ccnc-drivelog, routes with a gap only (--all: every route).
Exit status 1 when a route has a gap (0 otherwise)."""
import argparse
import json
import re
import subprocess
import sys
from collections import defaultdict

NAME_RE = re.compile(r'(?:^|/)(?P<dongle>[0-9a-f]{16})_(?P<route>[0-9a-f]{8}--[0-9a-f]{10})--(?P<seg>\d+)--rlog\.zst$')


def parse_names(names):
  """file names -> {route: set(segment numbers)} (route = '000000e3--2a9b9cea4d')"""
  out = defaultdict(set)
  for n in names:
    m = NAME_RE.search(n.strip())
    if m:
      out[m['route']].add(int(m['seg']))
  return out


def gaps(segs):
  """the numbers missing between 0 and max(segs)"""
  return [] if not segs else sorted(set(range(max(segs) + 1)) - set(segs))


def ranges(nums):
  """[3, 4, 5, 9] -> '3-5,9'"""
  out, i = [], 0
  while i < len(nums):
    j = i
    while j + 1 < len(nums) and nums[j + 1] == nums[j] + 1:
      j += 1
    out.append(str(nums[i]) if i == j else f'{nums[i]}-{nums[j]}')
    i = j + 1
  return ','.join(out)


def ls_tree(repo, ref):
  r = subprocess.run(['git', '-C', repo, 'ls-tree', '-r', '--name-only', ref], capture_output=True, text=True, check=True)
  return r.stdout.splitlines()


def check(names, pruned=(), only=None):
  """{route: dict(n, max, missing)} for the routes in `names` (pruned names count as present)"""
  have = parse_names(names)
  extra = parse_names(pruned)
  res = {}
  for route, segs in sorted(have.items()):
    if only and not any(route.startswith(o) for o in only):
      continue
    s = segs | extra.get(route, set())
    res[route] = {'n': len(segs), 'max': max(s), 'missing': gaps(s)}
  return res


def main(argv=None):
  ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
  ap.add_argument('--repo', default='/home/user/dl/repo')
  ap.add_argument('--ref', default='origin/ccnc-drivelog')
  ap.add_argument('--route', default='')
  ap.add_argument('--pruned', default='')
  ap.add_argument('--all', action='store_true')
  ap.add_argument('--json', action='store_true')
  a = ap.parse_args(argv)
  pruned = open(a.pruned).read().splitlines() if a.pruned else ()
  only = [r for r in a.route.split(',') if r]
  res = check(ls_tree(a.repo, a.ref), pruned, only)
  bad = {r: v for r, v in res.items() if v['missing']}
  if a.json:
    print(json.dumps(res if a.all else bad, indent=1))
  else:
    for r, v in res.items():
      if a.all or v['missing']:
        miss = f"  MISSING {ranges(v['missing'])}" if v['missing'] else ''
        print(f"{r}  segs {v['n']:3d}  0-{v['max']}{miss}")
    print(f"{len(res)} routes, {len(bad)} with a gap ({sum(len(v['missing']) for v in bad.values())} segments)")
  return 1 if bad else 0


if __name__ == '__main__':
  sys.exit(main())
