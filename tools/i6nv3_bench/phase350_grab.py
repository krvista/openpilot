"""Phase 350 (values.py GRAB_GAIN_FALL): how much of op's effort a sudden grab meets, and a closed loop of wheel and hand.

  python tools/i6nv3_bench/phase350_grab.py DRIVE.npz       per grab without a blinker: speed, peak effort, effort x time
                                                            until the hand is gone (at most 1 s), frames to the EPS flag
  python tools/i6nv3_bench/phase350_grab.py --loop 40       the closed loop, step on and off

Effort = gain x (bus angle - wheel) against the hand, the larger of the two wheel frames. A grab: the first frame with the
EPS flag, driver_pressed or raw |torque| >= 180 after 0.5 s without one, from below 60 within 10 frames, and raw >= 120 on 8
of its first 10 frames or a press flag within 1 s. Reads the record only; the touch sensor only names the row."""
import argparse
import math

import numpy as np

STRICT, SOFT = 180.0, 120.0


def grabs(d, gain=None, bus=None):
  """rows of the archive columns d; gain / bus = another build's message on the same drive (default: what was sent)"""
  col = lambda k: np.nan_to_num(np.asarray(d[k], float))  # noqa: E731
  tq, ang, v = col('tq_s'), col('ang'), col('v')
  ang2 = np.asarray(d['mdps_ang2_hold'], float) if 'mdps_ang2_hold' in d else ang
  ang2 = np.where(np.isfinite(ang2), ang2, ang)
  act = col('tx_step_active') == 2
  gain = np.where(act, col('tx_step_gain'), 0.0) if gain is None else gain
  bus = np.where(act, col('tx_step_angle'), ang) if bus is None else bus
  flag = (col('pressed') > 0) | ((col('hand_flags').astype(int) & 2) > 0)
  turn = (col('lb') > 0) | (col('rb') > 0) | (col('lcs') > 0)
  hod = col('hod') if 'hod' in d else np.zeros(len(tq))
  st = flag | (np.abs(tq) >= STRICT)
  rows = []
  for k in np.flatnonzero(st & ~np.r_[False, st[:-1]]):
    if k < 105 or k + 110 >= len(tq) or st[k - 50:k].any() or not act[k - 10:k].all() or turn[k - 50:k + 110].any():
      continue
    s = 1.0 if tq[k] > 0.0 else -1.0
    t = s * tq
    if t[k - 10:k].min() >= 60.0 or not ((t[k:k + 10] >= SOFT).sum() >= 8 or flag[k:k + 100].any()):
      continue
    n = 100
    for j in range(k, k + 100):                                  # the hand is there until 5 frames in a row below 120, no flag
      if not flag[j:j + 5].any() and (t[j:j + 5] < SOFT).all():
        n = max(j - k, 1)
        break
    e = np.maximum(gain[k:k + n] * (bus[k:k + n] - ang[k:k + n]) * -s, gain[k:k + n] * (bus[k:k + n] - ang2[k:k + n]) * -s)
    e = np.maximum(e, 0.0)
    rows.append(dict(k=int(k), v=float(v[k]), peak=float(e.max()), effort=float(e.sum() * 0.01), hand=bool(1 <= hod[k] <= 4),
                     flag=int(np.argmax(flag[k:k + 100])) if flag[k:k + 100].any() else None))
  return rows


def loop(seed, kind, n=1500):
  """The real car controller on a simple wheel: rate = -3.5 x angle + 50 x gain x (bus - wheel) + c x hand torque, first order,
  the message 40 ms late. kind 'rest': a hand that holds the wheel beside op's angle; 'grab': it comes and goes; 'shock':
  nobody, knocks of 180-430 that change sign. 15-45 km/h. Returns wheel, gain, request, hand torque per frame."""
  from phase_tests.harness import Sim
  g = np.random.default_rng(seed)
  s, v = Sim(), g.uniform(15, 45)
  at = g.uniform(-8, 8) if kind == 'rest' else g.uniform(-25, 25)
  wob, freq, stiff, damp = g.uniform(0, 2), g.uniform(.1, .5), g.uniform(20, 90), g.uniform(.3, 1.2)
  late, off, c = int(g.integers(1, 4)), g.choice([-1, 1]) * g.uniform(1, 10), g.uniform(.15, .3)
  tau, tremor = g.uniform(.03, .07), g.uniform(0, 40)
  noise = np.convolve(g.normal(0, 1, n), np.ones(5) / 5, 'same') * 2.2
  on, knock = np.zeros(n), np.zeros(n)
  if kind == 'rest':
    on[300:] = 1
  t = 300
  while kind == 'grab' and t < n:
    m = int(g.integers(20, 200))
    on[t:t + m] = 1
    t += m + int(g.integers(60, 250))
  while kind == 'shock' and t < n - 60:
    pk, h, q = g.uniform(180, 430), int(g.integers(2, 6)), g.choice([-1, 1])
    for j in range(int(g.integers(1, 5))):
      knock[t + j * h:t + j * h + h] = q * pk * .8 ** j
      q = -q
    t += int(g.integers(80, 200))
  w, rate, hold, past, sent, out = at, 0.0, 0.0, [(at, 0.0)] * 4, [(at, 0.0)] * 4, []
  for i in range(n):
    req = at + wob * math.sin(2 * math.pi * freq * i / 100)
    hold += float(np.clip(on[i] - hold, -.1, .1))
    hand = float(np.clip(stiff * (at + off - past[-late][0]) - damp * past[-late][1], -600, 600)) * hold + tremor * noise[i] * hold
    bus, gain = sent[0]
    want = float(np.clip(-3.5 * w * min(1.0, v / 40) + 50 * gain * (bus - w) + c * (hand + .5 * knock[i]), -250, 250))
    acc = (want - rate) / tau
    rate += acc * .01
    w += rate * .01
    s.step(v=v / 3.6, tq=round(hand - .02 * acc + knock[i]), wheel=round(w, 1), cmd=req, mdps_angle_2=round(w, 1))
    m = s.lkas_alt()
    act = m['LKAS_ANGLE_ACTIVE'] == 2
    now = float(m['ADAS_ACIAnglTqRedcGainVal']) if act else 0.0
    sent = sent[1:] + [(float(m['ADAS_StrAnglReqVal']) if act else w, now)]
    past = past[1:] + [(w, rate)]
    out.append((w, now, req, hand))
  return np.array(out)


def turns(x, amp):
  """direction changes of x of at least amp"""
  n, hi, lo, s = 0, x[0], x[0], 0
  for y in x:
    hi, lo = (max(hi, y) if s >= 0 else hi), (min(lo, y) if s <= 0 else lo)
    if s >= 0 and y <= hi - amp:
      s, lo, n = -1, y, n + 1
    elif s <= 0 and y >= lo + amp:
      s, hi, n = 1, y, n + 1
  return n


if __name__ == '__main__':
  ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
  ap.add_argument('drive', nargs='?')
  ap.add_argument('--loop', type=int, default=0, metavar='N')
  a = ap.parse_args()
  if a.loop:
    from phase_tests.harness import ccmod
    P = ccmod.CarControllerParams
    for kd in ('rest', 'grab', 'shock'):
      for P.GRAB_GAIN_FALL in (False, True):
        r = [loop(q, kd)[300:] for q in range(a.loop)]
        print(f"{kd:5s} {'on ' if P.GRAB_GAIN_FALL else 'off'} gain turns >= 0.2 a minute {np.mean([turns(x[:, 1], .2) for x in r]) * 5:.1f}, "
              f"wheel turns >= 0.3 deg {np.mean([turns(x[:, 0], .3) for x in r]) * 5:.1f}, wheel off the request at most "
              f"{np.mean([np.abs(x[:, 0] - x[:, 2]).max() for x in r]):.2f} deg, hand {np.mean([np.abs(x[:, 3]).mean() for x in r]):.0f}")
  elif a.drive:
    z = np.load(a.drive, allow_pickle=True)
    rows = grabs({k: z[k] for k in z.files if k in ('tq_s', 'ang', 'v', 'mdps_ang2_hold', 'tx_step_active', 'tx_step_gain', 'tx_step_angle',
                                                    'pressed', 'hand_flags', 'lb', 'rb', 'lcs', 'hod')})
    for r in rows:
      print(f"{r['k'] / 100:8.1f} s {r['v']:5.0f} km/h peak {r['peak']:5.2f} effort {r['effort']:.3f} flag {r['flag']} hand {r['hand']}")
    total = sum(r['effort'] for r in rows)
    print(f"{len(rows)} grabs, effort sum {total:.2f}, per grab {total / max(len(rows), 1):.3f}")
  else:
    ap.error('DRIVE.npz or --loop N')
