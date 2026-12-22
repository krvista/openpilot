"""e186 (Phases 92-94, report 131): whole-route open-loop replays with module switches overridden, and their comparison.

Run from the repo root of the tree under test (PYTHONPATH=$PWD:$PWD/opendbc_repo).

  python e186_switch_matrix_replay.py ctl NAME 'CONST=expr;CONST=expr|-' OUT_DIR ROUTE...
      the real controlsd.Controls.state_control over each route (e180 harness; env REPLAY_SCRATCH = its inputs).
      CONST is a controlsd constant, or lrc.CONST for lowconf_rate_cap. Writes OUT_DIR/rep_<ROUTE>_<NAME>.npz, columns:
      0 command curvature, 1 steer_flags, 2 dropout latched, 3 request before blend / hold, 4 cap input, 5 cap output,
      6 latActive, 7 held curvature, 8 trimmed model action, 9 actuators.steeringAngleDeg, 10 cap unwind counter,
      11 hold output  (10 and 11 fall back to 0 / column 7 on a tree without Phases 93 / 94)
  python e186_switch_matrix_replay.py cc ROUTE_NPZ OUT_NPZ REF_DIR CFG...
      the real CarController (e184 Car harness) over one extracted drive, several cars in one pass.
      CFG = name:tail:ctl   tail = ENGAGE_TAPER_TAIL_FRAMES of that car; ctl = '-' for the logged command, else the
      NAME of a ctl replay: the command is the logged one plus (column 9 of REF_DIR/rep_<ROUTE>_<ctl>.npz minus column 9
      of REF_DIR/rep_<ROUTE>_head.npz), so every frame the controlsd variant leaves alone is fed exactly as logged.
  python e186_switch_matrix_replay.py cmpctl ROUTE_DIR A_DIR A_NAME B_DIR B_NAME ROUTE...
  python e186_switch_matrix_replay.py cmpcc  ROUTE_DIR A_NPZ_PATTERN A_NAME B_NPZ_PATTERN B_NAME ROUTE...
      frames of B that differ from A (NaN equals NaN), how many at >= 60 / 70 / 80 km/h and while pressed, the fastest
      changed frame, and whether the two records are byte-identical. NPZ_PATTERN contains {r} for the route.

All of it is open loop: the wheel, the driver and the car are the logged ones and do not react to a changed command.
ROUTE_DIR holds the v9 extracts (<ROUTE>.npz with T, v [km/h], pressed, apply, ang, ...). In cmpctl / cmpcc a ROUTE may be
written file:tag when the records were saved under a shorter name (000000b6:b6)."""
import hashlib
import importlib.util
import math
import os
import sys
import time
import zlib

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
CTL_SHARED = 10   # columns present on every tree
CC_KEYS = ('tx', 'ap', 'gn', 'sf', 'crc', 'fsa')


def neq(a, b):
  return ~((a == b) | (np.isnan(a) & np.isnan(b)))


def ctl(name, spec, out_dir, routes):
  sys.path.insert(0, HERE)
  import e180_full_route_replay as E
  import openpilot.selfdrive.controls.lib.lowconf_rate_cap as lrc
  cd, R = E.cd, E.R
  assert cd.__file__.startswith(os.getcwd()), cd.__file__
  if spec not in ('', '-'):
    for kv in spec.split(';'):
      k, v = kv.split('=')
      mod = lrc if k.startswith('lrc.') else cd
      k = k[4:] if k.startswith('lrc.') else k
      assert hasattr(mod, k), k
      setattr(mod, k, eval(v))
  for route in routes:
    R.load(E.S, route)
    d, P, LD = R.d, R.P, R.LD
    lrc.LOWCONF_CAP_OWN_STATE = True
    s = R.H.mk_controls()
    s.VM = R.VM()
    rec = {}
    o_lc, o_el = cd.Controls._lane_center, cd.Controls._entry_lead

    def lc(self, mf, CS, k, ok, o_lc=o_lc, rec=rec):
      r = o_lc(self, mf, CS, k, ok)
      rec['k'] = k
      rec['lc'] = r
      return r

    def el(self, mf, CS, k, ok, o_el=o_el, rec=rec):
      r = o_el(self, mf, CS, k, ok)
      rec['el'] = r
      return r

    cd.Controls._lane_center, cd.Controls._entry_lead = lc, el
    o_up = s.lowconf_cap.update

    def up(new_k, *a, o_up=o_up, rec=rec, **kw):
      r = o_up(new_k, *a, **kw)
      rec['ci'] = new_k
      rec['co'] = r
      return r

    s.lowconf_cap.update = up
    Tr = d['T']
    n = len(Tr)
    cs = s.sm['carState']
    s.desired_curvature = float(d['k_ctrl'][0])
    out = np.full((n, 12), np.nan, dtype=np.float64)
    cur = -1
    m = None
    pi = np.maximum(np.searchsorted(P['T'], Tr, side='right') - 1, 0)
    ldi = np.maximum(np.searchsorted(LD[:, 0], Tr, side='right') - 1, 0) if LD is not None else None
    tic = time.time()
    for j in range(n):
      cs.vEgo = float(d['v'][j]) / 3.6
      cs.steeringAngleDeg = float(d['ang'][j])
      cs.steeringPressed = bool(d['pressed'][j])
      cs.steeringTorque = float(d['tq_s'][j])
      cs.leftBlinker = bool(d['lb'][j])
      cs.rightBlinker = bool(d['rb'][j])
      lat = bool(d['lat'][j])
      s.get_lat_active = (lambda sm, a=lat: a)
      s.sm['lateralDelay'].lateralDelay = float(LD[ldi[j], 1]) if LD is not None else 0.3
      i = pi[j]
      if i != cur:
        m = E.model_at(i)
        cur = i
        s.sm.logMonoTime['modelV2'] = i
      s.sm['modelV2'] = m
      rec.clear()
      CC, _ = cd.Controls.state_control(s)
      row = out[j]
      row[0] = float(CC.actuators.curvature)
      row[1] = s.steer_flags
      row[2] = float(s.lane_dropout)
      if 'k' in rec:
        row[3] = rec['k'] + rec['lc'] + rec.get('el', 0.0)
        row[8] = rec['k']
      if 'ci' in rec:
        row[4] = rec['ci']
        row[5] = rec['co']
      row[6] = float(CC.latActive)
      row[7] = s.lane_dropout_hold_k
      row[9] = float(CC.actuators.steeringAngleDeg)
      row[10] = float(getattr(s.lowconf_cap, 'unwind_n', 0))
      row[11] = float(getattr(s, 'lane_dropout_out', s.lane_dropout_hold_k))
    cd.Controls._lane_center, cd.Controls._entry_lead = o_lc, o_el
    print(f"{route} {name}: {n} frames in {time.time() - tic:.0f} s", flush=True)
    np.savez_compressed(os.path.join(out_dir, f"rep_{route}_{name}.npz"), T=Tr, O=out)


def cc(route_npz, out_npz, ref_dir, cfgs):
  cfgs = [c.split(':') for c in cfgs]
  argv, sys.argv = sys.argv, ['x']
  spec = importlib.util.spec_from_file_location('e184', os.path.join(HERE, 'e184_solo_identity.py'))
  e = importlib.util.module_from_spec(spec)
  spec.loader.exec_module(e)
  sys.argv = argv
  if 'engage_tail' not in e.DROPPED_CC:   # the state digest stays comparable with a tree from before Phase 92
    e.DROPPED_CC = tuple(e.DROPPED_CC) + ('engage_tail',)
  from opendbc.car.hyundai.values import CarControllerParams as P
  import opendbc.car.hyundai.carcontroller as ccm
  assert ccm.__file__.startswith(os.getcwd()), ccm.__file__
  ship = getattr(P, 'ENGAGE_TAPER_TAIL_FRAMES', None)
  route = os.path.basename(route_npz)[:-4]
  d = dict(np.load(route_npz, allow_pickle=True))
  n = len(d['T'])
  head = None
  cmds = []
  for name, _tail, ctl_name in cfgs:
    cmd = d['apply'].astype(np.float64).copy()
    if ctl_name != '-':
      if head is None:
        head = np.load(os.path.join(ref_dir, f'rep_{route}_head.npz'))['O'][:, 9]
      var = np.load(os.path.join(ref_dir, f'rep_{route}_{ctl_name}.npz'))['O'][:, 9]
      dif = var != head
      cmd[dif] = cmd[dif] + (var[dif] - head[dif])
      print(name, 'command frames differing from the log', int(dif.sum()), 'max |d| deg', float(np.abs(var - head).max()), flush=True)
    cmds.append(cmd)

  def has(k):
    return k in d and len(d[k]) == n

  def fin(x):
    return x is not None and math.isfinite(x)

  m = len(cfgs)
  cars = [e.Car() for _ in cfgs]
  tails = [int(c[1]) for c in cfgs]
  tx = np.zeros((m, n))
  ap = np.zeros((m, n))
  gn = np.zeros((m, n))
  sf = np.zeros((m, n), np.int64)
  crc = np.zeros((m, n), np.int64)
  fsa = np.zeros((m, n), np.int64)
  et = np.zeros((m, n), np.int8)
  fh = np.zeros((m, n), np.uint64)
  t0 = time.time()
  for k in range(n):
    def g(name, default=None, k=k):
      return d[name][k] if has(name) else default
    lfa, req, lvl, md, ld = g('lfa_sym'), g('cb_req'), g('cb_lvl2'), g('mdps_ang'), g('lead_d')
    lane_min = float(d['lane_min'][k])
    kw = dict(v=float(d['v'][k]) / 3.6, tq=float(d['tq_s'][k]), wheel=float(d['ang'][k]),
              lat_active=bool(d['lat'][k]), pressed=bool(d['pressed'][k]), blinker=bool(d['lb'][k]), blinker_right=bool(d['rb'][k]),
              a_ego=float(d['a_ego'][k]), gas=bool(d['gas'][k]), lane_prob_min=lane_min if fin(lane_min) else 0.0,
              bs_l=bool(d['bsl'][k]), bs_r=bool(d['bsr'][k]), wheel_rate=float(d['rate'][k]),
              lfa_state=int(lfa) if fin(lfa) else -1, gw_req_angle=float(req) if fin(req) else None,
              gw_req_lvl2=int(lvl) if fin(lvl) else 0, mads=bool(g('mads_enabled', False)), cruise_enabled=bool(g('cruise', False)),
              cruise_available=bool(g('cruise_avail', True)), gear=e.GEAR.get(int(g('gear', 2)), 'drive'),
              lat_granted=bool(g('lat_granted', True)), gps_fix_seen=bool(g('gps_seen', 1)),
              lead_dist=(float(ld) if (bool(g('lead', False)) and fin(ld)) else None), mdps_angle_2=float(md) if fin(md) else None,
              tx_rejected=bool(g('tx_reject', 0)), cc_lc_active=bool(g('lcs', 0) == 2))
    for i in range(m):
      if ship is not None:
        P.ENGAGE_TAPER_TAIL_FRAMES = tails[i]
      c = cars[i]
      c.step(cmd=float(cmds[i][k]), **kw)
      x = 0
      for mm in c.msgs:
        x = zlib.crc32(b"%d,%d:" % (int(mm[0]), int(mm[2])) + bytes(mm[1]), x)
      tx[i, k] = c.cc.tx_angle_last
      ap[i, k] = c.cc.apply_angle_last
      gn[i, k] = c.cc.aci_gain_last
      sf[i, k] = c.cc.steer_debug_flags
      crc[i, k] = x
      fsa[i, k] = c.cc.frames_since_apply_anchor
      et[i, k] = int(getattr(c.cc, 'engage_tail', False))
      hh = hashlib.sha256()
      c.fill(hh)
      fh[i, k] = int.from_bytes(hh.digest()[:8], 'little')
  if ship is not None:
    P.ENGAGE_TAPER_TAIL_FRAMES = ship
  np.savez_compressed(out_npz, names=np.array([c[0] for c in cfgs]), tx=tx, ap=ap, gn=gn, sf=sf, crc=crc, fsa=fsa, et=et, fh=fh)
  print(route, m, 'cars', n, 'frames', round(time.time() - t0), 's', flush=True)


def summary(tag, route, d, ch, ident):
  v = d['v']
  pr = d['pressed'].astype(bool)
  top = float(v[ch].max()) if ch.any() else float('nan')
  print(f"{tag} {route}: frames {len(v)} changed {int(ch.sum())} | >=60 {int((ch & (v >= 60)).sum())} >=70 {int((ch & (v >= 70)).sum())} "
        f">=80 {int((ch & (v >= 80)).sum())} | pressed {int((ch & pr).sum())} | fastest changed {top:.1f} km/h | identical {ident}", flush=True)
  return int(ch.sum()), int((ch & (v >= 80)).sum()), ident


def cmpctl(route_dir, a_dir, a_name, b_dir, b_name, routes):
  tot = [0, 0, 0]
  for r in routes:
    f, r = (r.split(':') + [r])[:2]
    d = np.load(os.path.join(route_dir, f + '.npz'), allow_pickle=True)
    A = np.load(os.path.join(a_dir, f'rep_{r}_{a_name}.npz'))['O']
    B = np.load(os.path.join(b_dir, f'rep_{r}_{b_name}.npz'))['O']
    ch = neq(A[:, :CTL_SHARED], B[:, :CTL_SHARED]).any(axis=1)
    c, hi, ident = summary(f'ctl {b_name} vs {a_name}', r, d, ch, A.tobytes() == B.tobytes())
    print(f"    command frames {int((A[:, 0] != B[:, 0]).sum())} | pressed with more |command| {int((ch & d['pressed'].astype(bool) & (np.abs(B[:, 0]) > np.abs(A[:, 0]))).sum())}")
    tot = [tot[0] + c, tot[1] + hi, tot[2] + int(ident)]
  print(f"TOTAL ctl {b_name} vs {a_name}: changed {tot[0]}, at >= 80 km/h {tot[1]}, identical records {tot[2]} of {len(routes)}")


def cmpcc(route_dir, a_pat, a_name, b_pat, b_name, routes):
  def load(pat, name, r):
    z = np.load(pat.format(r=r))
    i = [str(x) for x in z['names']].index(name) if 'names' in z else None
    alias = {'ap': 'ap', 'gn': 'gain' if 'gain' in z else 'gn'}
    return {k: (z[alias.get(k, k)][i] if i is not None else z[alias.get(k, k)]) for k in CC_KEYS + (('fh',) if 'fh' in z else ())}
  tot = [0, 0, 0, 0, 0]
  for r in routes:
    f, r = (r.split(':') + [r])[:2]
    d = np.load(os.path.join(route_dir, f + '.npz'), allow_pickle=True)
    A, B = load(a_pat, a_name, r), load(b_pat, b_name, r)
    ch = np.zeros(len(d['v']), bool)
    for k in CC_KEYS:
      ch |= A[k] != B[k]
    ident = all(np.array_equal(A[k], B[k]) for k in A if k in B)
    pr = d['pressed'].astype(bool)
    c, hi, ident = summary(f'cc {b_name} vs {a_name}', r, d, ch, ident)
    can = int((A['crc'] != B['crc']).sum())
    up = B['gn'] > A['gn']
    print(f"    CAN frames {can} | gain higher {int(up.sum())} (pressed {int((up & pr).sum())}) | digest compared {'fh' in A and 'fh' in B}")
    tot = [tot[0] + c, tot[1] + hi, tot[2] + int(ident), tot[3] + can, tot[4] + int((up & pr).sum())]
  print(f"TOTAL cc {b_name} vs {a_name}: changed {tot[0]} (CAN {tot[3]}), at >= 80 km/h {tot[1]}, gain higher while pressed {tot[4]}, identical records {tot[2]} of {len(routes)}")


if __name__ == "__main__":
  a = sys.argv[1:]
  if not a:
    raise SystemExit(__doc__)
  if a[0] == 'ctl':
    ctl(a[1], a[2], a[3], a[4:])
  elif a[0] == 'cc':
    cc(a[1], a[2], a[3], a[4:])
  elif a[0] == 'cmpctl':
    cmpctl(a[1], a[2], a[3], a[4], a[5], a[6:])
  elif a[0] == 'cmpcc':
    cmpcc(a[1], a[2], a[3], a[4], a[5], a[6:])
  else:
    raise SystemExit(__doc__)
