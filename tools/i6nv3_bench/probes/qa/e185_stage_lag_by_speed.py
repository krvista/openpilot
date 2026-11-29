"""E185: per-speed-band time lag between steering stages, from curve transitions with no driver input (report 130).
Stages: model request -> car path (yaw / v), command angle -> transmitted angle -> wheel, wheel -> path.
Usage: python e185_stage_lag_by_speed.py <dir with route_extract v9 npz files>"""
import sys, glob, numpy as np
from scipy.signal import butter, filtfilt
B, A = butter(2, 2.0 / 50.0)             # 2 Hz zero-phase, same on both signals of a pair
BANDS = [(15, 30), (30, 50), (50, 70), (70, 90), (90, 200)]
W = 400                                  # 4 s window
SH = np.arange(-20, 81)                  # -0.2 .. +0.8 s

def lag_of(x, y, i0):
  a = x[i0:i0 + W]; a = a - a.mean(); sa = np.sqrt((a * a).sum())
  best = (-2, 0)
  cs = []
  for s in SH:
    b = y[i0 + s:i0 + s + W]; b = b - b.mean(); sb = np.sqrt((b * b).sum())
    c = (a * b).sum() / (sa * sb + 1e-12); cs.append(c)
  cs = np.array(cs); j = int(cs.argmax())
  if j in (0, len(SH) - 1): return None, cs[j]
  y0, y1, y2 = cs[j - 1], cs[j], cs[j + 1]; d = 0.5 * (y0 - y2) / (y0 - 2 * y1 + y2 + 1e-12)   # sub-sample peak
  return (SH[j] + d) * 0.01, cs[j]

rows = []
for f in sorted(glob.glob(sys.argv[1] + '/*.npz')):
  d = np.load(f, allow_pickle=True); r = f.split('/')[-1][:8]
  v = d['v']; vms = np.maximum(v / 3.6, 1.0)
  kY = filtfilt(B, A, np.deg2rad(d['yaw']) / vms)
  sig = dict(km=filtfilt(B, A, d['k_model']), kY=kY, ap=filtfilt(B, A, d['apply']), an=filtfilt(B, A, d['ang']),
             wi=filtfilt(B, A, d['wire']), kc=filtfilt(B, A, d['k_ctrl']))
  ok = d['lat'] & ~d['pressed'] & (np.abs(d['tq_s']) < 150) & ~d['lb'] & ~d['rb'] & (d['yaw_valid'] > 0) & (d['lcs'] == 0)
  # keep only frames at least 1 s away from any not-ok frame
  bad = ~ok; k = np.ones(101); far = np.convolve(bad.astype(float), k, 'same') == 0
  n = len(v); i = 100
  while i + W + 100 < n:
    if not far[i - 20:i + W + 90].all(): i += 50; continue
    vb = v[i:i + W]; 
    if vb.max() - vb.min() > 15: i += 100; continue
    ap = sig['ap'][i:i + W]; span = ap.max() - ap.min()
    alat = np.abs(sig['km'][i:i + W]) * (vb / 3.6) ** 2
    if span < 3.0 or (alat.max() - alat.min()) < 0.4: i += 100; continue        # a real transition
    kind = 'entry' if abs(ap[-1]) > abs(ap[0]) else 'exit'
    for name, (x, y) in dict(model_path=('km', 'kY'), ctrl_path=('kc', 'kY'), cmd_wheel=('ap', 'an'), wire_wheel=('wi', 'an'), wheel_path=('an', 'kY'), cmd_wire=('ap', 'wi')).items():
      xs, ys = sig[x], sig[y] * (-1 if (x == 'an' and y == 'kY') else 1)     # angle + = left, curvature + = right
      t, c = lag_of(xs, ys, i)
      if t is not None and c >= 0.92: rows.append((r, d['T'][i], vb.mean(), kind, name, t, c, span))
    i += W
import collections
print(f"{'stage':11s} {'kind':5s} " + " ".join(f"{a:>3d}-{b:<3d} km/h      " for a, b in BANDS))
for name in ['model_path', 'ctrl_path', 'cmd_wire', 'wire_wheel', 'cmd_wheel', 'wheel_path']:
  for kind in ['entry', 'exit', 'all']:
    out = []
    for a, b in BANDS:
      x = np.array([t for (r, T, vm, kd, nm, t, c, sp) in rows if nm == name and a <= vm < b and (kind == 'all' or kd == kind)])
      out.append(f"{np.median(x):+.3f} [{np.percentile(x,25):+.2f},{np.percentile(x,75):+.2f}] n={len(x):<3d}" if len(x) >= 5 else f"   -   n={len(x):<3d}            ")
    print(f"{name:11s} {kind:5s} " + " ".join(out))
# per-route medians for the total chain, to see whether bands differ beyond route-to-route spread
print("per route, model_path all:")
for r in sorted({x[0] for x in rows}):
  out = []
  for a, b in BANDS:
    x = np.array([t for (rr, T, vm, kd, nm, t, c, sp) in rows if rr == r and nm == 'model_path' and a <= vm < b])
    out.append(f"{np.median(x):+.3f} n={len(x):<3d}" if len(x) >= 4 else "   -        ")
  print(r, " ".join(out))

