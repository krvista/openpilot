"""Open-loop steering scorecard. Only the logged car can supply measured position or wheel motion."""
import numpy as np


def sustained(t, active, gain, start, stop):
  valid = active[start:stop] & (gain[start:stop] >= .2)
  if len(valid) < 10:
    return -1
  runs = np.convolve(valid.astype(int), np.ones(10), 'valid')
  ids = np.flatnonzero(runs == 10)
  return round((t[start+ids[0]]-t[start])*1000) if len(ids) else -1


def score(data, base, trial):
  idx = base['idx']
  if len(idx) < 2 or not np.array_equal(idx, trial['idx']) or not np.all(np.diff(idx) == 1):
    raise ValueError('unaligned replays')
  def get(key):
    return data[key][idx]
  # Before the first MDPS packet the second angle is unknown. Never score that prefix.
  valid = np.flatnonzero(np.isfinite(get('mdps_ang2_hold')))
  if not len(valid) or len(idx) - valid[0] < 2:
    raise ValueError('missing second angle')
  skip = int(valid[0])
  if skip:
    idx = idx[skip:]
    base, trial = ({k: v[skip:] for k, v in run.items()} for run in (base, trial))
  t = get('T') - data['T'][0]
  wheel = np.stack([get('ang'), get('mdps_ang2_hold')])
  tq, v = get('tq_s'), get('v')
  if not all(np.isfinite(z).all() for z in [wheel, tq, t, v, *[x[k] for x in (base, trial) for k in ('bus', 'gain', 'cmd')]]):
    raise ValueError('missing measurements')
  lane = (get('lcs') > 0) | get('lb').astype(bool) | get('rb').astype(bool) | (get('blink_state') > 0)
  flags = get('pressed').astype(bool) | base['driver_pressed'].astype(bool) | trial['driver_pressed'].astype(bool)
  logged = get('pressed').astype(bool) | ((get('hand_flags').astype(int) & 2) != 0)
  flags |= logged
  strict = flags | (abs(tq) >= 180)
  ok = get('can_valid').astype(bool) & get('lat').astype(bool)
  ordinary = ok & ~strict & ~lane
  if np.any(np.diff(t) <= 0):
    raise ValueError('non-monotone timestamps')
  light = ordinary & (get('hod') >= 1) & (get('hod') <= 4) & (abs(tq) < 120)
  error = base['cmd'] - wheel[0]
  same = ordinary & (abs(tq) >= 60) & (abs(error) >= .5) & (tq * error > 0)
  opposite = ordinary & (abs(tq) >= 60) & (abs(error) >= .5) & (tq * error < 0)
  entry = light & (abs(base['cmd']) > abs(wheel[0]) + 1) & (base['cmd'] * wheel[0] >= 0)
  exit_turn = ordinary & (abs(wheel[0]) >= 3) & (abs(base['cmd']) + 1 < abs(wheel[0])) & (base['cmd'] * wheel[0] > 0)
  def support(x):
    return np.where(x['bus_on'], x['gain'], 0.) * (x['bus'] - wheel)
  a, b = support(base), support(trial)
  up = (abs(b) > abs(a) + 1e-6).any(axis=0)
  oppose_up = (np.maximum(-np.sign(tq)*b, 0) > np.maximum(-np.sign(tq)*a, 0) + 1e-6).any(axis=0)
  changed = (base['bus_on'] != trial['bus_on']) | (abs(base['bus']-trial['bus']) > .05) | (abs(base['gain']-trial['gain']) > 1e-6)
  onset = strict & ~np.r_[True, strict[:-1]] & np.r_[False, np.diff(t) <= .05]
  near = np.convolve(lane.astype(int), np.ones(51), 'full')[25:25+len(lane)] > 0
  center = 50 * abs(get('ll_y_l') + get('ll_y_r'))
  clear = light & (get('lane_min') >= .8) & np.isfinite(center)
  row = {'frames': len(t), 'skipped': skip, 'changed': changed.sum(), 'light_clear': clear.sum(),
         'logged_center_p95_cm': round(np.percentile(center[clear], 95), 3) if clear.any() else None,
         'strict': strict.sum(), 'strict_up': (strict & up).sum(), 'strict_oppose_up': (strict & oppose_up).sum(),
         'gain_up_strict': (strict & (trial['gain'] > base['gain']+1e-6)).sum(),
         'active_up_strict': (strict & trial['bus_on'] & ~base['bus_on']).sum(),
         'weak_oppose_up': (opposite & oppose_up).sum(), 'lane': lane.sum(), 'lane_change': (lane & changed).sum(),
         'lane_near_change': (near & changed).sum(),
         'invalid_change': (~ok & changed).sum(), 'onset': onset.sum()}
  logged_on = get('tx_step_active')
  samples = (logged_on >= 0) & np.isfinite(get('tx_step_angle')) & np.isfinite(get('tx_step_gain'))
  match = ((base['bus_on'] == (logged_on == 2)) & (abs(base['bus'] - get('tx_step_angle')) < .05) &
           (abs(base['gain'] - get('tx_step_gain')) < .002))
  row.update(tx_samples=samples.sum(), tx_exact=(samples & match).sum(),
             tx_active_diff=(samples & (base['bus_on'] != (logged_on == 2))).sum(),
             tx_changed_unmatched=(changed & ~(samples & match)).sum())
  for name, mask in [('light', light), ('same', same), ('entry', entry), ('exit', exit_turn)]:
    row[name] = mask.sum()
    row[name+'_changed'] = (changed & mask).sum()
  for label, x, effort in [('a_', base, a), ('b_', trial, b)]:
    low = ~x['bus_on'] | (x['gain'] < .2)
    for name, mask in [('light', light), ('same', same), ('entry', entry)]:
      row[label+name+'_low'] = (mask & low).sum()
    row[label+'exit_pull'] = (exit_turn & ((effort * np.sign(wheel) > .01).any(axis=0))).sum()
    row[label+'opposed_onset'] = (onset & ((effort * np.sign(tq) < -.01).any(axis=0))).sum()
    row[label+'strict_oppose_sum'] = round(float(np.maximum(-np.sign(tq)*effort, 0).max(axis=0)[strict].sum()), 4)
    row[label+'peak_step'] = round(float(np.max(abs(np.diff(np.where(x['bus_on'], x['gain'], 0.))))), 4)
  windows = []
  for i in np.flatnonzero(logged[:-1] & ~logged[1:]) + 1:
    if not ordinary[i] or not 15 <= v[i] < 60 or logged[max(0, i-20):i].sum() < 5:
      continue
    stop = min(len(t), t.searchsorted(t[i]+2))
    valid = ordinary[i:stop] & np.r_[True, (np.diff(t[i:stop]) > 0) & (np.diff(t[i:stop]) <= .05)]
    j = i + (np.flatnonzero(~valid)[0] if not valid.all() else len(valid))
    if j-i < 10:
      continue
    w = {'sec': round(t[i], 3), 'speed': round(v[i], 2), 'window_ms': round((t[j-1]-t[i])*1000),
         'straightening_deg': round(max(0., abs(wheel[0,i])-abs(wheel[0,i:j]).min()), 2)}
    for label, x in [('a_', base), ('b_', trial)]:
      on = x['bus_on'][i:j] & (x['gain'][i:j] > 0)
      above = on & (x['gain'][i:j] >= .2)
      w[label+'start_ms'] = round((t[i+np.argmax(on)]-t[i])*1000) if on.any() else -1
      w[label+'steady_ms'] = sustained(t, x['bus_on'], x['gain'], i, j)
      w[label+'drops'] = (above[:-1] & ~above[1:]).sum()
    windows.append(w)
  return row, windows
