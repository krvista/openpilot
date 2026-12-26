#!/usr/bin/env python3
"""i6n Phase 168 / 179 / 185 / 205: first-drive checks for Phase 154 (hold-freeze), 156 (MDPS zero-offset shift on), 158
(hand-test debounce), 160 (50 ms smoothing of the model output), the lane position in curves, Phases 182 - 184 (the
car-side steps) and the Phase 205 tables. Post-drive only, on route_extract archives; nothing here runs in the car.

  p156 <archives>
      The error boost of the ACI gain reads request - SAS, which on a straight is the start's MDPS zero offset b, so
      before Phase 156 a start with a large |b| drove straight at a gain near 1.0 instead of the base ceiling. With the
      shift on the error should go to about 0 and every start should sit at the ceiling. Per drive, on straight
      hands-off dry frames at 60 km/h and above: b (median MDPS angle - SAS, and the learned value if the archive has
      it), median gain and base ceiling, share of frames boosted (gain >= ceiling + 0.03), share with |wire - SAS| and
      |wire - MDPS angle| above the boost's error_start, and the small-signal wire -> MDPS-angle transfer and lag
      (0.15-1.5 Hz, 10 s windows above 70 km/h). The 27 drives before the shift are printed beside it (P156_STORED).
      The boost reads the controller's own angle, and with the shift on the bus angle carries the shift on top of it
      (bus - SAS stays near b), so the |wire - SAS| share is taken on the sent angle less the logged bus shift
      (mdpsZeroBusDeg); |wire - MDPS angle| stays on the bus angle, which is what the MDPS follows.
      Phase 179: a column with the mean (own angle - SAS), the boost's input (about b before the shift, about 0 with
      it); the drives are binned by the learned offset (mz_fast) where the archive has it; the expectation line is the
      |b| < 0.15 bin of the stored drives; and the same table at 40 km/h and above (urban drives have little at 60+).
  p154 <archives> [--replay OUT ...] [--slip ...]
      Replays each archive through the real CarController (replay_cc.py: the logged zero offset, the logged slip side,
      the used command of a v19 archive) as shipped and with the Phase 153 kill values (P153_KILL), or reads given
      replay_cc --full outputs with configurations 'head' and 'p153'. Holds (runs of the freeze) per lateral hour, the
      onset |torque| and speed, the |torque| at the release (< 80, 80-100, 100-120, >= 120 Nm), the frames from the
      release until the cap stops lowering the gain, and the strict-frame ledger of the shipped controller against
      Phase 153 with the op-active strict frames (both sending) as the denominator (the Phase 154 50 % floor is an
      owner-approved exception, Phase 175). With a v19 archive: agreement of the logged flag (sp_guard).
  p158 <archives> [--replay OUT ...] [--slip ...]
      The same replay with 'head', 'db0' (MDPS_ZERO_COMP_HAND_DEBOUNCE = 0) and 'off' (MDPS_ZERO_COMP = False): shift
      take-offs and gain dips (gain more than 0.05 below the shift off) as events and per hour, the hands-off full-shift
      share, strict ledgers against the shift off (the contract) and against the no-debounce controller, force on SAS
      and on STEERING_ANGLE_2, and the light-hand (60-119 Nm, not strict) frames with more force than the shift off.
  lane <archives> [--common]
      Hands-off op steering (no hand in the second before, |torque| < 60 Nm), factory-camera lines of quality 3 or more:
      the inner / outer line margin (line distance - 0.94 m) per corner phase (entry / mid / exit from the curvature
      run), turn direction and speed band, the inward offset, straights; the curve episodes whose inner margin fell
      under 0.30 m; fresh interventions at 30 km/h and above (into / against the curve, the accel yield in the second
      before, the gap |controller angle - SAS| at full gain). Turn sign: in these archives k_ctrl, k_model and k_meas
      > 0 is a RIGHT turn and SAS > 0 a left turn. --common keeps only the 50 m GPS cells with corner frames on every
      drive. Position requires unsaturated lines on every drive in the cell. Clipped widths <= 2.5 m are flagged
      separately as unconfirmed and still count toward margin thresholds.
  p160 <archives> [--start S] [--seconds N] [--no-replay] [--win-s 10.24]
      The logged model action is the output of the 20 Hz EMA, so the value before the smoothing is recovered exactly
      (ema_invert) - on the model's own 20 Hz values (model_k20 of a route_extract v19 archive, Phase 178); an older
      archive only has the action interpolated at carState times, taken at each model-frame change, which is near but
      not exact. The logged request is cc_used (v19: the command the car controller used) or else 'apply'. The request is rebuilt from it (request - G(v) x curvature difference, G fitted on the drive), the
      1-5 Hz request RMS of both is compared, and both requests are replayed through the real CarController on the
      same window: request -> wire lag at 0.1 / 0.3 Hz and wire direction reversals, paired (95 % interval by block
      bootstrap over windows). The 25 ms plan lead cannot be undone; it is a time shift only. No fixed baseline: on one
      build three drives differ by 26-51 ms. --tau is the filter time constant of the build that made the drive
      (default 0.050 s, Phase 160); the inversion is exact only for that single 20 Hz filter.
      Phase 179: 10.24 s windows (lags at 0.3 / 1 Hz; --win-s 20.48 gives the 0.1 / 0.3 Hz of Phase 168) from 30 km/h,
      per speed band (30-45, 45-60, 60-80, 80+) and over all, pooled over every archive given, with the send stage
      (each arm's own request -> wire) as a paired difference with its 95 % interval. A replay estimate: the request
      without the smoothing is rebuilt with the drive's fitted G(v).
  p263 <archives>
      Phase 263: seconds and events in which the bus stands 2 deg or more back from the request because of the hand-lane
      gap (Phase 115) without a press, split by the mean raw torque against the request (60 Nm): opposed / not opposed.
      Before the phase most of it had no hand against it; the build should leave the opposed part and little of the other.
  p182 <new archives> [--earlier <archives of drives before the build>] [--no-replay] [--save-replay DIR | --replay OUT ...]
      Phases 182 (corner pre-turn add off the bus angle), 183 (the lane terms the avoidance release withheld, back on it)
      and 184 (gain cuts end faster), on archives of route_extract v20 (extract again: the withheld share, cc_avoid_wh, is
      new; the corner entries of 5 read the model's lane lines ll_y_* / ll_p_* where the archive has them). The replay is the real controller of this tree on the logged inputs, as shipped and with the three steps off
      (P182_OFF = the build before them); without it (--no-replay) 4 is left out and the sizes in 6 are estimated.
      1 share of the sending frames with each step on (mdpsZeroFlags bits 2 / 3; 184 has no bit: replay), the sizes, and
        the share of quiet frames with something to do on which the step acted (100 % expected: a wiring check);
      2 the message gain lowered by 182 / 183: how often, how long, with a held hand (EPS flag, 90 Nm for 3 rows, 60 Nm
        for 5) or without one. The log's bit 1 is shared with the zero-offset shift and the catch-up step, so the logged
        count is an upper bound and the replay names the cuts of these two steps and their depth;
      3 rejected 0x110 echoes while steering, start of the drive apart (START_S), against the earlier drives;
      4 strict hand frames with more gain or more gain x |bus - wheel| than the build without the steps would send (0
        expected), and how much of the drive the replay reproduces exactly;
      5 corner entries of report 206 (no hand; smallest inner margin of the entry), each against the same entry on the
        earlier drives - curve start within 50 m, heading within 30 deg, same turn, speed within 15 km/h, nearest one per
        drive and mutual - with the same comparison of every earlier drive against the others as the scatter to beat;
        A second or cut archive of the same drive is left out, a drive with the steps on is named. Phase 192: the inner
        line is judged by itself (a far line on the camera's 2.0248 m limit is 'at least that far', the width then
        comes from the model's lines, the camera's last width or is a bound); the lines under 5 say where the widths
        came from, how many rows gave no margin and why, on how many the model's line differs, and where the smallest
        plausible margin is under the reported one (corner_entries);
      6 the parts of avoidances (the release acting, controlsd steerFlags bit 15) driven without a hand: on a straight how
        far the add pulled the car back against its own move, in a curve the shift outward / inward (simulated from the add
        on the bus, _lateral_shift; a mean of 12 runs, below about 2 cm it says nothing). These episodes open on bit 15
        only; a withheld share published with the release off (the curve share of Phase 186, the inner-margin share of
        Phase 189) is counted apart in the last line of 6 (inner_margin_shares): rows, episodes without a hand, the
        side of the curve they point to and whether the bus carried the add.
      What a line has no data for (a column the archive lacks, no hand, no STEERING_ANGLE_2, no steering, no lines) is said
      there; a 0 is a count over the frames named beside it.
  p205 <archives> [--place REFERENCE SECONDS ...] [--place-half-s 4]
      Phase 205: six tables from the root-cause analysis of the drives of 12-22 / 12-23, on the logged columns only (no
      replay; a few seconds per drive; archives of v20 and later, the newer columns are read where the archive has them).
      a opposed hand: runs of 0.5 s where a hand under the press thresholds (10-row mean torque 100 or more, no press
        flag) meets gain 0.5 or more and a bus 0.5 deg or more beyond the wheel against it, with the wheel read by SAS,
        by the MDPS angle (STEERING_ANGLE_2 held, else the interpolated angle) and by SAS less the column twist fitted
        on the drive (SAS - MDPS angle per 100 torque units: that much of the SAS frame's "opposing degrees" is the
        hand's own torque); beside each the share under 45 km/h, with the hold-freeze flag, the mean press fade, and
        the runs a press flag followed within 1 s. Then every press onset: how long the torque had been at 100 or more
        before the flag, and the peak gain x opposing degrees of the second before in both frames.
      b straight calm: 4 s windows at 80 km/h and above selected by straightness (slow bus angle under 1 deg and under
        1 deg/s) and without a hand: RMS at 1-2, 2-5 and 1-5 Hz of request, bus, MDPS angle and SAS, bus reversals per
        minute, and the model action's own content in the same bands (k_model at a fixed scale) - compare two builds
        only at equal model noise. The band powers come from Hann-weighted windows, not from a filter run over the drive
        (such a filter reads 15-20 % lower on the same rows: compare this table with itself only).
      c hands-off gain cuts: the message gain falling 0.25 or more within 3 rows after a quiet half second (strict: torque
        under 60; relaxed: under 90 less the last 3 rows), with the cause from the stage gains and cause flags of a v24
        archive (sp_gain_own / shift / last / sent, sp_gain_why; a fall to the gain sent with bit 15 is the count-form
        freeze of Phase 204, one on a row with mz_flags bit 4 the pull-away cut of Phase 203), else only which
        post-steps marked a hand frame.
      d releases: per release the wheel's run from the request, the passive rows (wheel-outrun passive), the time until
        the bus and the wheel are back, and the smallest lane margin of the next 2.5 s by camera and by model.
      e crest-aware lane margins: where the pitch changes by more than 0.6 deg over 1 s (the model reads the lane narrow
        on a crest, wide in a sag) and the factory camera's lines are readable, the nearer margin is scored with them;
        the time under 0.20 m and under 0 m is printed both ways.
      f fixed places: --place gives a reference archive and the time of its pass of a bend (s from its first row); every
        pass of this drive within 25 m of that point on the same heading is printed beside the reference pass (speed,
        turn, inner margin by both systems, press, torque, lowest gain, largest request - SAS, pitch change). The place
        exists only in the archives given at run time.
      The hands-on label (hod) is printed in columns and read by no selection.
  p214 <archives> [--replay REPLAY.npz ...]
      Phase 214 (log only): the hand confidence with memory (carStateSP.handConfidence) and the gain one authority law
      driven by it would send (handShadowGain = min(gain sent, 1 - confidence)) against the gain sent. The rows come
      from the v28 columns of the archive, from a replay of the whole drive (replay_cc.py --full, a tree with Phase 214)
      or, for an archive of a build without the fields, from the same law computed here on the logged torque, press
      marks and gain stages (hand_conf_law; the head line says which). The hands-on label (hod) selects rows in this
      table only - the car's law never reads it.
      1 the confidence against the label by speed: rows, AUC, the share of label-on / label-off rows with a confidence
        above 0 and at 0.5 or more, and of strict rows (EPS flag, driver_pressed, raw torque 120 or more) as the yardstick;
      2 driver manoeuvres (press rows and the half second around them): gain reversals of 0.25 or more, the gain against
        the hand on the rows between the presses (rows and gain x |bus - wheel|) - sent, shadow and hold -, rows from
        the first strict row to half the gain - sent and shadow;
      3 after a let-go: rows to half the settled gain, sent and shadow, and until the shadow is the gain sent again;
      4 a light resting hand (label on, no press, 20-row mean torque 60-119): mean gain sent, shadow, the controller's
        own gain and the hold gain (handHoldGain), for the rows with no strict row in the last 100 - there the shadow
        is the gain sent by construction, and the table stops with an error if it is not - and for all of them; then
        what holds the gain of these rows down today, by speed: the hands-off level of the band, the fall per stage of
        the chain and the laws marked on those rows;
      5 hands off: how often the confidence leaves 0 and the shadow stands 0.05 or more under the gain sent.
  p206 <archives>
      Phase 206: entry timing - does the wheel turn on time at a corner entry? Needs the v25 columns (the plan's
      curvature around the action time, logged by modeld from Phase 206 on); an older archive prints that the plan is
      not logged. Hands-off corner entries: the plan's curvature at the action time (k_plan, between model frames in a
      straight line) rises in size through 1/800 m after 2 s below it, at 30 km/h or more, and a highway set through
      1/2000 m from 70 km/h; lateral on and sending, no press flag, torque under 60 (5-row running minimum), no blinker
      or lane change from 1.5 s before to 2 s after, the turn goes on to 4/3 of the level. Per speed band 30-50 / 50-70 /
      70-90 / 90+ km/h:
      1 the time after the entry at which the plan's curvature at the action time, the request, the bus angle, the wheel
        (STEERING_ANGLE_2 and SAS) and the car's curvature (yaw rate / speed) reach 25 / 50 / 75 % of their own turn-in
        (from the level of 2-1 s before the entry to the signal's own peak in the 4 s after it; medians). Each signal
        has its own end of the turn-in: read against one common end, a signal that is still rising there reads early
        by (1 - the fraction) of its lag;
      2 the car's curvature against the plan's curvature AT THE SAME ROAD TIME: the plan value logged at time t was
        made for the road time t - the camera frame's age + the action time, so it is moved there and the two are
        compared at 25 / 50 / 75 % (their mean per entry): median, quartiles, n, in ms. A positive value = the car is
        late, a negative one = the car turns before the plan asks. The same against the plan 0.1 s before and after the
        action time, each moved to its own road time (three readings of one plan: they agree when the plan does not
        change from frame to frame);
      3 the car's offset to the outside of the turn 0.5 s and 1.0 s after the entry, from the model's lane lines, against
        2-1 s before it (cm; the lines must read 0.5 or more on 90 % of the rows).
      The camera frame's age is the drive's median of frame_age_ms where that is plausible, else the 50 ms modeld assumes.

Run from the repository root with PYTHONPATH=.:opendbc_repo (the replay imports the car controller)."""
import argparse
import importlib.util
import math
import os
import sys

import numpy as np

LAT_SMOOTH_S = 0.050                        # Phase 160: modeld smooths the action curvature with this time constant


def ema_alpha(tau=LAT_SMOOTH_S, dt=0.05):
  """The weight of the new frame in modeld's smooth_value at 20 Hz frames (1 = no smoothing)."""
  return 1.0 - math.exp(-dt / tau) if tau > 0 else 1.0


EMA_ALPHA = ema_alpha()
MIN_LAT_SPEED_KPH = 0.3 * 3.6               # modeld holds the previous action at or below this speed
SPEED_BP = [0, 20, 40, 120]
BASE_CEILING_V = [0.18, 0.30, 0.75, 0.95]   # compute_torque_reduction_gain: hands-off ceiling (km/h)
ERROR_START_V = [1.25, 0.5, 0.3, 0.2]       # ... and the |request - SAS| (deg) where the error boost starts
# The 27 drives before Phase 156 (shift off): minutes, b, median gain, median ceiling, boosted share,
# share |wire - SAS| > error_start, share |wire - MDPS angle| > error_start
P156_STORED = (
  (1.0, -0.00, 0.892, 0.844, 0.547, 0.445, 0.299), (2.1, +0.10, 0.909, 0.831, 0.643, 0.506, 0.319), (0.7, -0.10, 0.927, 0.859, 0.563, 0.565, 0.360),
  (0.9, +0.20, 0.985, 0.881, 0.812, 0.652, 0.458), (1.0, -0.60, 1.000, 0.827, 0.945, 0.883, 0.296), (1.1, -0.01, 0.864, 0.823, 0.478, 0.484, 0.353),
  (1.0, -0.10, 0.900, 0.823, 0.608, 0.534, 0.321), (0.6, -0.10, 0.844, 0.825, 0.431, 0.585, 0.532), (21.7, -0.30, 0.981, 0.879, 0.692, 0.614, 0.222),
  (20.2, -0.00, 0.892, 0.891, 0.296, 0.236, 0.137), (48.6, -0.20, 0.911, 0.880, 0.475, 0.403, 0.175), (0.9, +0.10, 0.899, 0.829, 0.570, 0.560, 0.278),
  (0.7, +0.10, 0.876, 0.812, 0.513, 0.554, 0.377), (0.5, +0.20, 0.904, 0.822, 0.623, 0.586, 0.229), (1.2, -0.10, 0.879, 0.833, 0.544, 0.435, 0.273),
  (1.0, +0.10, 0.947, 0.810, 0.727, 0.633, 0.422), (1.1, -0.30, 0.963, 0.843, 0.720, 0.679, 0.319), (9.7, -0.10, 0.868, 0.863, 0.425, 0.349, 0.188),
  (33.1, +0.10, 0.895, 0.865, 0.461, 0.376, 0.183), (14.3, +0.23, 0.967, 0.883, 0.683, 0.593, 0.178), (0.5, -0.30, 0.967, 0.844, 0.747, 0.634, 0.317),
  (9.8, -0.50, 1.000, 0.889, 0.946, 0.909, 0.131), (1.6, -0.00, 0.933, 0.855, 0.600, 0.490, 0.322), (1.8, +0.60, 1.000, 0.812, 0.925, 0.867, 0.299),
  (1.6, +0.10, 0.941, 0.830, 0.696, 0.534, 0.345), (1.1, +1.00, 1.000, 0.827, 0.979, 0.999, 0.256), (1.2, +0.00, 0.921, 0.819, 0.644, 0.564, 0.358))
P156_BINS = (('|b| < 0.15', 0.0, 0.15), ('0.15-0.40', 0.15, 0.40), ('>= 0.40', 0.40, 99.0))


def ema_forward(x, alpha=EMA_ALPHA, held=None):
  """modeld's smoothing: y[n] = alpha x[n] + (1 - alpha) y[n-1]; frames with held[n] keep y[n-1]. y[0] = x[0]."""
  x = np.asarray(x, float)
  y = np.empty_like(x)
  p = x[0] if len(x) else 0.0
  for i in range(len(x)):
    if held is None or not held[i]:
      p = alpha * x[i] + (1.0 - alpha) * p
    y[i] = p
  return y


def ema_invert(y, alpha=EMA_ALPHA, held=None):
  """The exact inverse: x[n] = (y[n] - (1 - alpha) y[n-1]) / alpha. Held frames carry no input, they return y[n]."""
  y = np.asarray(y, float)
  x = y.copy()
  x[1:] = (y[1:] - (1.0 - alpha) * y[:-1]) / alpha
  if held is not None:
    h = np.asarray(held, bool)
    x[h] = y[h]
  return x


def _runs(m):
  d = np.diff(np.r_[0, np.asarray(m, int), 0])
  return list(zip(np.flatnonzero(d == 1), np.flatnonzero(d == -1)))


def _mask(d, v_min, tq_max):
  v = d['v']
  m = d['lat'] & ~d['pressed'] & (np.abs(d['tq_s']) < tq_max) & ~d['lb'] & ~d['rb'] & (d['lcs'] == 0) & (v > v_min)
  if 'hod' in d:
    m &= d['hod'] == 0
  if 'rain_w' in d:
    m &= d['rain_w'] < 0.001
  return m


def _bandpass(lo, hi, fs=100.0):
  from scipy.signal import butter, filtfilt
  b, a = butter(2, [lo / (fs / 2), hi / (fs / 2)], btype='band')
  return lambda x: filtfilt(b, a, x)


def servo_windows(d, n=1024, hop=512):
  """Small-signal wire -> MDPS angle on straight hands-off windows above 70 km/h: (lag ms, transfer) per window, from the
  cross-correlation peak of the 0.15-1.5 Hz parts (windows with wire sd above 0.03 deg and correlation above 0.85)."""
  bp = _bandpass(0.15, 1.5)
  v = d['v']
  ms = _mask(d, 70.0, 150.0) & (np.abs(d['k_meas']) * (v / 3.6) ** 2 < 0.3)
  rows = []
  for s, e in _runs(ms):
    if e - s < n + 200:
      continue
    wf, af = bp(d['wire'][s:e]), bp(d['mdps_ang'][s:e])
    for i in range(100, e - s - 100 - n + 1, hop):
      x, y = wf[i:i + n], af[i:i + n]
      if x.std() <= 0.03:
        continue
      c = np.array([np.dot(x[:n - 60], y[k:n - 60 + k]) for k in range(61)])
      k = int(np.argmax(c))
      xx = np.dot(x[:n - 60], x[:n - 60])
      den = c[k - 1] - 2 * c[k] + c[k + 1] if 0 < k < 60 else 0.0
      if den != 0.0 and c[k] / math.sqrt(xx * np.dot(y[k:n - 60 + k], y[k:n - 60 + k])) > 0.85:
        rows.append(((k + 0.5 * (c[k - 1] - c[k + 1]) / den) * 10.0, c[k] / xx))
  return np.array(rows).reshape(-1, 2)


def p156_row(d, servo=True, v_min=60.0):
  """One drive -> the Phase 156 row (None with under 30 s of straight hands-off dry driving at v_min km/h and above).
  Phase 179: own_sas = mean (controller's own angle - SAS), the input of the error boost (about b before the shift, about
  0 with it), and bin_b = the |b| the drive is binned by: the learned offset (mz_fast) when the archive has it - the
  median of MDPS angle - SAS sits on the 0.1 deg grid of both angles and read +0.1 on a drive that learned +0.28."""
  if 'mdps_ang' not in d:
    return None
  v = d['v']
  m = _mask(d, v_min, 100.0) & (np.abs(d['k_meas']) * (v / 3.6) ** 2 < 0.3)
  if m.sum() < 3000:
    return None
  g, vm = d['gain'][m], v[m]
  base, es = np.interp(vm, SPEED_BP, BASE_CEILING_V), np.interp(vm, SPEED_BP, ERROR_START_V)
  wire = d['wire'][m]
  own = wire - np.nan_to_num(d['mz_bus'][m]) if 'mz_bus' in d else wire   # the angle the boost reads (module doc)
  r = dict(minutes=m.sum() / 6000.0, b=float(np.median(d['mdps_ang'][m] - d['ang'][m])), gain=float(np.median(g)),
           base=float(np.median(base)), gain_minus_base=float(np.median(g) - np.median(base)),
           boosted=float(np.mean(g >= base + 0.03)), err_sas=float(np.mean(np.abs(own - d['ang'][m]) > es)),
           err_mdps=float(np.mean(np.abs(wire - d['mdps_ang'][m]) > es)), learned=float('nan'), shift=float('nan'),
           lag_ms=float('nan'), transfer=float('nan'), windows=0, own_sas=float(np.mean(own - d['ang'][m])),
           mean_gain_minus_base=float(np.mean(g - base)), v_min=float(v_min))
  for key, names in (('learned', ('mz_fast',)), ('shift', ('mz_bus', 'mz_comp'))):   # shift: what is on the bus
    for name in names:
      if name in d and np.isfinite(d[name][m]).any():
        r[key] = float(np.nanmedian(d[name][m]))
        break
  r['bin_b'] = r['learned'] if (math.isfinite(r['learned']) and r['learned'] != 0.0) else r['b']
  if servo:
    w = servo_windows(d)
    r['windows'] = len(w)
    if len(w) >= 5:
      r['lag_ms'], r['transfer'] = float(np.median(w[:, 0])), float(np.median(w[:, 1]))
  return r


def p156_bins(rows):
  """Time-weighted means by |b| bin of rows (minutes, b, gain, base, boosted, err_sas, err_mdps)."""
  o = np.array(rows, float).reshape(-1, 7)
  out = []
  for name, lo, hi in P156_BINS:
    k = (np.abs(o[:, 1]) >= lo) & (np.abs(o[:, 1]) < hi)
    w = o[k, 0]
    out.append((name, int(k.sum()), float(w.sum())) + (tuple(float(np.average(c, weights=w)) for c in
                                                             (o[k, 2] - o[k, 3], o[k, 4], o[k, 5], o[k, 6])) if k.any() else (math.nan,) * 4))
  return out


def p156_expectation():
  """The expectation line with the shift on: every |b| bin reads like the |b| < 0.15 bin of the stored drives (the boost
  still answers ordinary request - SAS errors; Phase 168 had printed 'about 0 to +0.03 and 0.2', below that level)."""
  small = p156_bins(P156_STORED)[0]
  return (f"expected with the shift on: every |b| bin like the |b| < 0.15 bin before the shift (gain - ceiling {small[3]:+.3f}, "
          f"boosted {small[4]:.2f}, |wire - SAS| > start {small[5]:.2f});")


def print_p156(named_rows, stored=True):
  v_min = named_rows[0][1]['v_min'] if named_rows else 60.0
  print(f'straight hands-off dry frames at {v_min:.0f} km/h and above')
  print('drive            min     b  learned shift  own-SAS   gain  ceiling  boosted  |wire-SAS|>start  |wire-MDPS|>start  servo lag ms  transfer (windows)')
  for name, r in named_rows:
    print(f"{name:14s} {r['minutes']:5.1f} {r['b']:+5.2f}  {r['learned']:+6.2f} {r['shift']:+5.2f}  {r['own_sas']:+6.2f}  {r['gain']:.3f}   {r['base']:.3f}     {r['boosted']:.2f}"
          f"            {r['err_sas']:.2f}               {r['err_mdps']:.2f}        {r['lag_ms']:6.0f}     {r['transfer']:.3f} ({r['windows']})")
  new = p156_bins([(r['minutes'], r['bin_b'], r['gain'], r['base'], r['boosted'], r['err_sas'], r['err_mdps']) for _, r in named_rows])
  if not stored:
    print('\n|b| bin (learned b)  drives   min  gain-ceiling boosted |w-SAS|>st |w-MDPS|>st')
    for x in new:
      print(f'{x[0]:19s}  {x[1]:5d} {x[2]:6.1f}    {x[3]:+.3f}     {x[4]:.2f}     {x[5]:.2f}      {x[6]:.2f}')
    return
  print('\n|b| bin      before the shift (27 drives)                               |  these drives (binned by the learned b)')
  print('             drives   min  gain-ceiling boosted |w-SAS|>st |w-MDPS|>st  |  drives   min  gain-ceiling boosted |w-SAS|>st |w-MDPS|>st')
  for a, b in zip(p156_bins(P156_STORED), new):
    print(f'{a[0]:11s}' + '  |'.join(f'  {x[1]:5d} {x[2]:6.1f}    {x[3]:+.3f}     {x[4]:.2f}     {x[5]:.2f}      {x[6]:.2f}    ' for x in (a, b)))
  print('|wire-SAS| is taken on the sent angle less the logged bus shift (the angle the boost reads).\n'
        + p156_expectation() + '\nkill MDPS_ZERO_COMP = False if the straight-line response is judged slower.')


def logged_request(d):
  """The logged request per row: route_extract v19 cc_used (the command the car controller used in that step) when the
  archive has it, else 'apply' (carControl interpolated at carState times)."""
  return d['cc_used'] if 'cc_used' in d else d['apply']


def model_frames(d, alpha=EMA_ALPHA):
  """(y20, x20, idx): the logged 20 Hz action curvature, the same before the smoothing (ema_invert) and, per 100 Hz row,
  the model frame it belongs to (-1 before the first). Phase 178: from model_k20 / model_t20 (route_extract v19, the
  model's own values, every frame once) when the archive has them; else the first 100 Hz row of every model_frame
  change of the interpolated k_model, which is only near the model's value."""
  v = d['v']
  if 'model_k20' in d and 'model_t20' in d and len(d['model_k20']):
    y20, t20 = np.nan_to_num(np.asarray(d['model_k20'], float)), np.asarray(d['model_t20'], float)
    held = np.interp(t20, d['T'], v) <= MIN_LAT_SPEED_KPH
    idx = np.searchsorted(t20, d['T'], side='right') - 1
  else:
    mf = d['model_frame']
    chg = np.r_[0, np.flatnonzero(np.diff(mf) != 0) + 1]   # first 100 Hz row of every model frame
    y20 = np.nan_to_num(d['k_model'][chg])
    held = v[chg] <= MIN_LAT_SPEED_KPH
    idx = np.searchsorted(chg, np.arange(len(v)), side='right') - 1
  return y20, ema_invert(y20, alpha, held=held), idx


def recover_request(d, alpha=EMA_ALPHA):
  """The request (deg) the same drive would have had without the 50 ms smoothing: the 20 Hz action curvature is inverted
  (ema_invert) and the difference is applied to the logged request with the drive's own request gain G(v) (deg per 1/m,
  fitted on 0.2-2 Hz). Returns (request, G fit)."""
  v, lat = d['v'], d['lat']
  y20, x20, idx = model_frames(d, alpha)
  diff = np.where(idx >= 0, x20[np.clip(idx, 0, len(x20) - 1)] - y20[np.clip(idx, 0, len(y20) - 1)], 0.0)
  req = logged_request(d)
  bp = _bandpass(0.2, 2.0)
  ok = lat & ~d['pressed'] & (v > 20)
  ap, kc = bp(req), bp(d['k_ctrl'])
  vb = np.arange(25, 140, 10)
  G = np.array([-(ap[m] @ kc[m]) / (kc[m] @ kc[m]) if m.sum() > 3000 else np.nan for m in (ok & (np.abs(v - c) < 5) for c in vb)])
  good = np.isfinite(G)
  if good.sum() < 2:
    raise ValueError('too little steering for the request gain fit')
  fit = np.polyfit((vb[good] / 3.6) ** 2, G[good], 1)
  return req + np.where(lat, -np.polyval(fit, (v / 3.6) ** 2) * diff, 0.0), fit


def replay_wire(d, request, a, b):
  """Rows a..b of the drive through the real CarController (the e184 Car harness, open loop) with the given request.
  Returns (sent angle, sending). HOD, the rain guard, the learned zero offset and the logged CarControlSP fields
  (pressFadeDeg / cornerAhead / cornerAheadAddDeg, the cc_* columns of a v18 archive) are not fed: both arms of a paired
  comparison get the same inputs, and the comparison is made on dry hands-off frames. Use v22 bus-1 MDPS samples and raw speed
  when available, with the same v21 / older fallbacks as replay_cc.Route."""
  here = os.path.dirname(os.path.abspath(__file__))
  spec = importlib.util.spec_from_file_location('e184_solo_identity', os.path.join(here, 'probes', 'qa', 'e184_solo_identity.py'))
  argv, sys.argv = sys.argv, ['x']
  try:
    e = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(e)
  finally:
    sys.argv = argv
  import opendbc.car.hyundai.carcontroller as ccmod
  n = len(d['v'])
  car = e.Car()

  def col(name, default):
    return d[name] if name in d and np.ndim(d[name]) and len(d[name]) == n else np.full(n, default)
  fin = math.isfinite
  md = col('mdps_ang2_hold', math.nan)
  use_s2 = np.isfinite(md).any()
  if not use_s2:
    md = col('mdps_ang_hold' if 'mdps_ang_hold' in d else 'mdps_ang', math.nan)
  raw, step = col('v_raw', math.nan), col('mdps_step_can', -1)
  req = col('cb_req_hold' if 'cb_req_hold' in d else 'cb_req', math.nan)
  lfa, lvl, ld, lead = col('lfa_sym', -1), col('cb_lvl2', 0), col('lead_d', math.nan), col('lead', False)
  wiper, b18 = col('wiper', -1.0), col('wiper_b18', -1)
  wire, act = np.zeros(b - a), np.zeros(b - a, bool)
  for k in range(a, b):
    wp = float(wiper[k])
    car.step(cmd=float(request[k]), v=float(d['v'][k]) / 3.6, tq=float(d['tq_s'][k]), wheel=float(d['ang'][k]), lat_active=bool(d['lat'][k]),
             pressed=bool(d['pressed'][k]), blinker=bool(d['lb'][k]), blinker_right=bool(d['rb'][k]), a_ego=float(d['a_ego'][k]),
             gas=bool(d['gas'][k]), lane_prob_min=float(d['lane_min'][k]) if fin(d['lane_min'][k]) else 0.0, bs_l=bool(d['bsl'][k]),
             bs_r=bool(d['bsr'][k]), wheel_rate=float(d['rate'][k]), lfa_state=int(lfa[k]) if fin(lfa[k]) else -1,
             gw_req_angle=float(req[k]) if fin(req[k]) else None, gw_req_lvl2=int(lvl[k]) if fin(lvl[k]) else 0,
             mads=bool(col('mads_enabled', False)[k]), cruise_enabled=bool(col('cruise', False)[k]),
             cruise_available=bool(col('cruise_avail', True)[k]), gear=e.GEAR.get(int(col('gear', 2)[k]), 'drive'),
             lat_granted=bool(col('lat_granted', True)[k]), gps_fix_seen=bool(col('gps_seen', 1)[k]),
             v_raw=float(raw[k]) if fin(raw[k]) else None, mdps_step_can=int(step[k]) if use_s2 and fin(step[k]) and step[k] >= 0 else None,
             lead_dist=float(ld[k]) if (bool(lead[k]) and fin(ld[k])) else None, mdps_angle_2=float(md[k]) if fin(md[k]) else None,
             tx_rejected=bool(col('tx_reject', 0)[k]), cc_lc_active=bool(d['lcs'][k] == 2), wiper=fin(wp) and wp > 0,
             wiper_stale=not (fin(wp) and wp >= 0), wiper_mode=(int(b18[k]) & 3 if b18[k] >= 0 else (int(wp) if wp >= 0 else 0)))
    cc = car.cc
    wire[k - a] = cc.rpf_sent if (getattr(ccmod.CarControllerParams, 'RAIN_POSTFILTER', False) and hasattr(cc, 'rpf_sent')) else cc.wire_sent_last
    act[k - a] = bool(cc.steer_debug_flags & ccmod.SF_WIRE_ACTIVE)
  return wire, act


def paired_lag(ref, wires, mask, v, n=2048, hop=1024, seed=0, boot=600):
  """Request -> wire lag of several wires against one reference request, on the same windows (Hann, detrended; hands-off
  rows of mask, mean speed 60 km/h and above). Returns {name: dict(lag ms at 0.1 / 0.3 Hz, reversals and steps per
  minute)} plus 'windows', 'minutes', and for every wire after the first the lag difference to the first with a 95 %
  block-bootstrap interval ('d0.1', 'd0.3')."""
  win = np.hanning(n + 1)[:n]
  f = np.fft.rfftfreq(n, 0.01)
  t = np.arange(n)
  names = list(wires)
  W = []
  for s, e in _runs(mask):
    for i in range(s, e - n + 1, hop):
      sl = slice(i, i + n)
      if v[sl].mean() < 60.0:
        continue

      def F(x):
        return np.fft.rfft((x - np.polyval(np.polyfit(t, x, 1), t)) * win)
      X0 = F(ref[sl])
      rec = dict(P=np.abs(X0) ** 2)
      for nm in names:
        w = wires[nm][sl]
        nz = np.diff(w)
        nz = nz[nz != 0]
        rec[nm] = (np.conj(X0) * F(w), len(nz), int((np.sign(nz[1:]) != np.sign(nz[:-1])).sum()) if len(nz) > 1 else 0)
      W.append(rec)

  def at(p, f0):
    k = int(round(f0 / f[1]))
    return p[k - 1:k + 2].sum()

  def lag(ii, nm, f0):
    h = sum(at(W[j][nm][0], f0) for j in ii) / sum(at(W[j]['P'], f0) for j in ii)
    return -math.degrees(np.angle(h)) / 360.0 / f0 * 1000.0
  out = dict(windows=len(W), minutes=len(W) * n / 2 / 100 / 60)
  if len(W) < 4:
    return out
  ii = range(len(W))
  for nm in names:
    out[nm] = {'0.1': lag(ii, nm, 0.1), '0.3': lag(ii, nm, 0.3), 'rev_per_min': sum(W[j][nm][2] for j in ii) / out['minutes'] / 2,
               'steps_per_min': sum(W[j][nm][1] for j in ii) / out['minutes'] / 2}
  rng = np.random.default_rng(seed)
  blocks = [list(ii)[k:k + 2] for k in range(0, len(W), 2)]   # windows overlap by half: resample pairs
  for nm in names[1:]:
    for f0 in (0.1, 0.3):
      B = []
      for _ in range(boot):
        jj = [j for p in rng.integers(0, len(blocks), len(blocks)) for j in blocks[p]]
        B.append(lag(jj, nm, f0) - lag(jj, names[0], f0))
      out[nm]['d%.1f' % f0] = (out[nm]['%.1f' % f0] - out[names[0]]['%.1f' % f0], *np.percentile(B, [2.5, 97.5]))
  return out


P160_BANDS = (('30-45', 30.0, 45.0), ('45-60', 45.0, 60.0), ('60-80', 60.0, 80.0), ('80+', 80.0, 999.0))
WIN_S = 10.24                               # Phase 179: 10.24 s windows (urban drives gave 0-1 windows of 20.48 s at 60+)
P160_DIFFS = (('total', 'before', 'after'), ('send', 'before', 'own_after'))


def lag_freqs(n):
  """The two frequencies a window of n rows (100 Hz) resolves well: 0.1 / 0.3 Hz from 20.48 s windows, else 0.3 / 1 Hz."""
  return (0.1, 0.3) if n >= 2048 else (0.3, 1.0)


def lag_windows(pairs, wires, mask, v, n=1024, hop=None, bands=P160_BANDS, tag=''):
  """Hann windows (detrended, hop n / 2) on the runs of mask. pairs = {name: (reference request, wire)}: per window the
  speed band of its mean speed and, per pair, the cross spectrum reference x wire and the reference power; wires =
  {name: wire}: direction reversals and steps. Windows below the lowest band are dropped."""
  hop = hop or n // 2
  win = np.hanning(n + 1)[:n]
  t = np.arange(n)

  def F(x):
    return np.fft.rfft((x - np.polyval(np.polyfit(t, x, 1), t)) * win)
  W = []
  for s, e in _runs(mask):
    for i in range(s, e - n + 1, hop):
      sl = slice(i, i + n)
      vm = float(np.mean(v[sl]))
      band = next((b for b, lo, hi in bands if lo <= vm < hi), None)
      if band is None:
        continue
      rec = dict(band=band, tag=tag, start=int(i))
      spec = {}
      for nm, (ref, w) in pairs.items():
        if id(ref) not in spec:
          spec[id(ref)] = F(ref[sl])
        X0 = spec[id(ref)]
        rec[nm] = (np.conj(X0) * F(w[sl]), np.abs(X0) ** 2)
      for nm, w in wires.items():
        nz = np.diff(w[sl])
        nz = nz[nz != 0]
        rec['rs_' + nm] = (len(nz), int((np.sign(nz[1:]) != np.sign(nz[:-1])).sum()) if len(nz) > 1 else 0)
      W.append(rec)
  return W


def lag_stats(W, n, diffs=P160_DIFFS, seed=0, boot=600):
  """Lags (ms) pooled over the windows W for every pair at lag_freqs(n), reversals / steps per minute per wire, and for
  each (name, a, b) of diffs the difference b - a with a 95 % block-bootstrap interval (blocks of two neighbouring
  windows, which overlap by half)."""
  f = np.fft.rfftfreq(n, 0.01)
  fr = lag_freqs(n)

  def at(p, f0):
    k = int(round(f0 / f[1]))
    return p[max(k - 1, 1):k + 2].sum()

  def lag(ii, nm, f0):
    h = sum(at(W[j][nm][0], f0) for j in ii) / sum(at(W[j][nm][1], f0) for j in ii)
    return -math.degrees(np.angle(h)) / 360.0 / f0 * 1000.0
  out = dict(windows=len(W), minutes=len(W) * n / 2 / 100 / 60, freqs=fr)
  if len(W) < 4:
    return out
  ii = list(range(len(W)))
  for nm, x in W[0].items():
    if isinstance(x, tuple) and nm.startswith('rs_'):
      out[nm[3:] + '_steps_per_min'] = sum(W[j][nm][0] for j in ii) / out['minutes'] / 2
      out[nm[3:] + '_rev_per_min'] = sum(W[j][nm][1] for j in ii) / out['minutes'] / 2
    elif isinstance(x, tuple):
      out[nm] = {str(f0): lag(ii, nm, f0) for f0 in fr}
  rng = np.random.default_rng(seed)
  blocks = [ii[k:k + 2] for k in range(0, len(W), 2)]
  for name, a, b in diffs:
    out[name] = {}
    for f0 in fr:
      B = []
      for _ in range(boot):
        jj = [j for p in rng.integers(0, len(blocks), len(blocks)) for j in blocks[p]]
        B.append(lag(jj, b, f0) - lag(jj, a, f0))
      out[name][str(f0)] = (out[b][str(f0)] - out[a][str(f0)], *[float(x) for x in np.percentile(B, [2.5, 97.5])])
  return out


def p160_drive(d, start_s=0.0, seconds=None, replay=True, tau=LAT_SMOOTH_S, win_s=WIN_S, tag=''):
  """One drive: the request RMS numbers (hands-off, 60 km/h and above, as Phase 168) and, with the replay, its lag
  windows (hands-off, 30 km/h and above, both arms sending). Returns (numbers, windows)."""
  n = len(d['v'])
  a = min(int(start_s * 100), n)
  b = n if seconds is None else min(n, a + int(seconds * 100))
  rec, fit = recover_request(d, ema_alpha(tau))
  log = logged_request(d)
  m = _mask(d, 60.0, 150.0)
  m[:a] = False
  m[b:] = False
  bp = _bandpass(1.0, 5.0)
  r1, r0 = bp(log)[m], bp(rec)[m]
  out = dict(rows=int(m.sum()), rms_logged=float(np.sqrt(np.mean(r1 ** 2))) if m.any() else math.nan,
             rms_recovered=float(np.sqrt(np.mean(r0 ** 2))) if m.any() else math.nan, gain_fit=[float(x) for x in fit])
  out['rms_change_pct'] = 100.0 * (out['rms_logged'] / out['rms_recovered'] - 1.0) if m.any() else math.nan
  print(f"{tag or 'drive'}: hands-off rows at 60 km/h and above: {out['rows']} ({out['rows'] / 6000:.1f} min); request 1-5 Hz RMS "
        f"without the smoothing {out['rms_recovered']:.4f} deg, logged {out['rms_logged']:.4f} deg ({out['rms_change_pct']:+.1f} %)")
  W = []
  if replay:
    w0, a0 = replay_wire(d, rec, a, b)
    w1, a1 = replay_wire(d, log, a, b)
    mk = _mask(d, 30.0, 150.0)[a:b] & a0 & a1
    mk[:1000] = False
    W = lag_windows(dict(before=(rec[a:b], w0), after=(rec[a:b], w1), own_after=(log[a:b], w1)), dict(before=w0, after=w1), mk,
                    d['v'][a:b], n=int(round(win_s * 100)), tag=tag)
  return out, W


def p160_table(W, win_s=WIN_S, seed=0):
  """Per speed band and over every band: lag_stats of the pooled windows."""
  n = int(round(win_s * 100))
  return {b: lag_stats([w for w in W if b == 'all' or w['band'] == b], n, seed=seed) for b in [x[0] for x in P160_BANDS] + ['all']}


def print_p160(T, win_s=WIN_S):
  print(f"Phase 160 replay estimate ({win_s:.2f} s windows, hands-off, both arms sending; the un-smoothed request is rebuilt "
        f"with the drive's fitted G(v), the 25 ms plan lead is not undone)")
  print('band     windows  min | un-smoothed request -> wire, before / after the smoothing, difference [95 %] | '
        'send stage (own request -> wire) difference [95 %] | wire reversals / min before -> after')
  for b, s in T.items():
    if 'total' not in s:
      print(f"{b:7s} {s['windows']:7d} {s['minutes']:5.1f} | too few windows")
      continue
    cells = []
    for f0 in s['freqs']:
      k = str(f0)
      tt, ss = s['total'][k], s['send'][k]
      cells.append(f"{f0:g} Hz {s['before'][k]:5.1f} / {s['after'][k]:5.1f} ms, {tt[0]:+5.1f} [{tt[1]:+.1f}, {tt[2]:+.1f}] | "
                   f"send {ss[0]:+5.1f} [{ss[1]:+.1f}, {ss[2]:+.1f}]")
    print(f"{b:7s} {s['windows']:7d} {s['minutes']:5.1f} | " + ' ; '.join(cells)
          + f" | {s['before_rev_per_min']:.0f} -> {s['after_rev_per_min']:.0f}")


def p160(d, start_s=0.0, seconds=None, replay=True, tau=LAT_SMOOTH_S, win_s=WIN_S):
  """The Phase 160 check of one drive; prints and returns the numbers (the band table under 'bands' with the replay)."""
  out, W = p160_drive(d, start_s, seconds, replay, tau, win_s)
  if replay:
    out['bands'] = p160_table(W, win_s)
    print_p160(out['bands'], win_s)
  return out


# ------------------------------------------------------------------ Phase 154 / 158 (replays of the real controller)
GF_HOLD_FREEZE = 1 << 4                    # carcontroller.py: the hold-climb freeze lowered the message gain this frame
P153_KILL = 'p153:HOLD_CLIMB_RELEASE_FRAMES=1;HOLD_CLIMB_RELEASE_HARD_NM=0.0;HOLD_CLIMB_RATCHET_FLOOR=0.0;HOLD_CLIMB_REGRAB_FRAMES=0'
P158_CFGS = ('head', 'db0:MDPS_ZERO_COMP_HAND_DEBOUNCE=0', 'off:MDPS_ZERO_COMP=False')
RELEASE_BINS = ((0.0, 80.0), (80.0, 100.0), (100.0, 120.0), (120.0, 1e9))


def _replay_cc():
  here = os.path.dirname(os.path.abspath(__file__))
  spec = importlib.util.spec_from_file_location('replay_cc_fdc', os.path.join(here, 'replay_cc.py'))
  m = importlib.util.module_from_spec(spec)
  spec.loader.exec_module(m)
  return m


def run_replay(path, cfgs, ref=None, slip=None):
  """replay_cc.run of an archive with --full, the logged zero offset (mz_fast) as the per-frame target, the logged slip
  side when the archive has it, and the command the car used (cc_used) on a v19 archive."""
  import tempfile
  rc = _replay_cc()
  with np.load(path, allow_pickle=True) as z:
    files = set(z.files)
    mz = z['mz_fast'].astype(float) if 'mz_fast' in files else None
  tmp, src = None, 'none'
  if mz is not None:
    fd, tmp = tempfile.mkstemp(suffix='.npy')
    os.close(fd)
    np.save(tmp, mz)
    src = tmp
  try:
    return rc.run(path, cfgs, full=True, slip=slip or ('logged' if 'cc_slip' in files else 'guard'), mdps_zero=src, ref=ref,
                  cmd='used' if 'cc_used' in files else 'apply')
  finally:
    if tmp:
      os.remove(tmp)


def _onsets(m):
  return int(np.sum(np.diff(np.r_[0, np.asarray(m, np.int8)]) == 1))


def _ledger(res, i, j, wheel, mask):
  """Frames of mask where configuration i sends more gain / more gain x |bus - wheel| than j (a passive side has 0)."""
  ai, aj = res['act'][i] > 0, res['act'][j] > 0
  gi, gj = np.where(ai, res['sg'][i], 0.0).astype(float), np.where(aj, res['sg'][j], 0.0).astype(float)
  fi = np.where(ai, gi * np.abs(res['sw'][i].astype(float) - wheel), 0.0)
  fj = np.where(aj, gj * np.abs(res['sw'][j].astype(float) - wheel), 0.0)
  dg, df = np.where(mask, gi - gj, 0.0), np.where(mask, fi - fj, 0.0)
  return dict(frames=int(mask.sum()), gain_gt=int((dg > 1e-6).sum()), force_gt=int((df > 1e-4).sum()),
              either_gt=int(((dg > 1e-6) | (df > 1e-4)).sum()),
              max_gain=float(dg.max()) if mask.any() else 0.0, max_force=float(df.max()) if mask.any() else 0.0)


def p154_stats(res, d, head='head', ref='p153'):
  """Phase 154 hold-freeze from a replay with the shipped controller and the Phase 153 kill: holds (runs of hcf_on) per
  lateral hour, onset |torque| and speed, |torque| at the release (bins), frames from the release until the cap stops
  lowering the gain (GF_HOLD_FREEZE), and the strict-frame ledger of the shipped controller against Phase 153 with the
  op-active strict frames (both sending) as the denominator."""
  names = [str(x) for x in res['names']]
  H, R = names.index(head), names.index(ref)
  idx = res['idx']
  L = len(idx)
  tq = np.abs(np.asarray(d['tq_s'], float)[idx])
  v = np.asarray(d['v'], float)[idx]
  hrs = float(np.sum(np.asarray(d['lat'])[idx] > 0)) / 360000.0
  hon = res['hon'][H] > 0
  bound = (res['gf'][H].astype(np.int64) & GF_HOLD_FREEZE) > 0
  holds, rel_tq, cap = _runs(hon), [], []
  for s, e in holds:
    if e < L:
      rel_tq.append(tq[e])
      k = e
      while k < L and bound[k]:
        k += 1
      cap.append(k - e)
  strict = res['strict'] > 0
  both = (res['act'][H] > 0) & (res['act'][R] > 0)
  den = strict & both
  led = _ledger(res, H, R, res['wheel'].astype(float), den)
  if 'mdps_ang' in d:
    s2 = np.asarray(d['mdps_ang'], float)[idx]
    led['force_gt_s2'] = _ledger(res, H, R, s2, den & np.isfinite(s2))['force_gt']
  out = dict(hours=hrs, holds=len(holds), holds_per_hour=len(holds) / hrs if hrs else math.nan,
             onset_tq=float(np.median([tq[s] for s, _ in holds])) if holds else math.nan,
             onset_v=float(np.median([v[s] for s, _ in holds])) if holds else math.nan,
             hold_s=float(np.median([(e - s) / 100.0 for s, e in holds])) if holds else math.nan,
             release_bins=[int(sum(lo <= x < hi for x in rel_tq)) for lo, hi in RELEASE_BINS],
             cap_frames_median=float(np.median(cap)) if cap else math.nan, cap_frames_p90=float(np.percentile(cap, 90)) if cap else math.nan,
             cap_frames_max=int(max(cap)) if cap else 0, strict_op=int(den.sum()), ledger=led,
             gain_gt_share=led['gain_gt'] / max(1, int(den.sum())), force_gt_share=led['force_gt'] / max(1, int(den.sum())))
  if 'sp_guard' in d:   # v19: the logged flag of the controller's step two rows earlier
    lg = (np.asarray(d['sp_guard'], np.int64) & GF_HOLD_FREEZE) > 0
    k = np.arange(2, L)
    ok = idx[k] - idx[k - 2] == 2
    out['logged_flag_agree'] = float(np.mean(lg[idx[k[ok]]] == bound[k[ok] - 2])) if ok.any() else math.nan
  return out


def print_p154(name, s):
  led = s['ledger']
  print(f"{name}: lateral {s['hours'] * 60:.1f} min, holds {s['holds']} ({s['holds_per_hour']:.0f} per hour), onset |torque| median "
        f"{s['onset_tq']:.0f} Nm at {s['onset_v']:.0f} km/h, hold median {s['hold_s']:.2f} s")
  print('  |torque| at the release  <80: %d  80-100: %d  100-120: %d  >=120: %d' % tuple(s['release_bins'])
        + f"; frames from the release until the cap stops lowering the gain: median {s['cap_frames_median']:.0f}, p90 "
        f"{s['cap_frames_p90']:.0f}, max {s['cap_frames_max']}")
  print(f"  strict frames, both sending (op-active): {s['strict_op']}; shipped gain > Phase 153: {led['gain_gt']} "
        f"({100 * s['gain_gt_share']:.1f} %, max +{led['max_gain']:.2f}); gain x |bus - SAS| > Phase 153: {led['force_gt']} "
        f"({100 * s['force_gt_share']:.1f} %, max +{led['max_force']:.2f})" + (f"; against STEERING_ANGLE_2 {led['force_gt_s2']}" if 'force_gt_s2' in led else ''))
  if 'logged_flag_agree' in s:
    print(f"  logged hold flag (v19 sp_guard) = replay flag two rows earlier on {100 * s['logged_flag_agree']:.2f} % of rows")


def p158_stats(res, d, head='head', nodb='db0', off='off'):
  """Phase 158 hand-test debounce from a replay with the shipped controller, the debounce off and the shift off: shift
  take-offs (onsets of the shift stepping toward the wheel) and gain dips (gain below the shift-off gain by more than
  0.05), as events and per hour; the hands-off full-shift share; strict ledgers of the shipped controller against the
  shift off and against the no-debounce controller, the force on SAS and on STEERING_ANGLE_2; the light-hand (60-119 Nm,
  not strict) frames where the shipped force is above the shift off."""
  names = [str(x) for x in res['names']]
  H, D0, OFF = names.index(head), names.index(nodb), names.index(off)
  idx = res['idx']
  sg, mk = res['sg'].astype(float), res['mk'].astype(int)
  both = (res['act'][H] > 0) & (res['act'][D0] > 0) & (res['act'][OFF] > 0)
  hrs = both.sum() / 360000.0
  pressed = np.asarray(d['pressed'], bool)[idx]
  hod = np.asarray(d['hod'], int)[idx] if 'hod' in d else np.zeros(len(idx), int)
  tq = np.abs(np.asarray(d['tq_s'], float)[idx])
  strict = res['strict'] > 0
  c = res['mz_c'].astype(float) if 'mz_c' in res else np.zeros(len(idx))
  tgt = np.floor(np.abs(c) * 10 + 1e-6)
  need = both & ~pressed & (hod == 0) & (tgt >= 1)
  out = dict(hours=hrs, need_min=need.sum() / 6000.0)
  for nm, i in (('head', H), ('db0', D0)):
    dip = both & (sg[i] < sg[OFF] - 0.05)
    tko = both & np.r_[False, np.abs(mk[i][1:]) < np.abs(mk[i][:-1])]
    out[nm] = dict(dips=_onsets(dip), takeoffs=_onsets(tko), full_shift=float(np.mean(np.abs(mk[i][need]) >= tgt[need])) if need.any() else math.nan)
    out[nm].update(dips_per_hour=out[nm]['dips'] / hrs if hrs else math.nan, takeoffs_per_hour=out[nm]['takeoffs'] / hrs if hrs else math.nan)
  wheels = dict(SAS=res['wheel'].astype(float))
  if 'mdps_ang' in d:
    wheels['S2'] = np.nan_to_num(np.asarray(d['mdps_ang'], float)[idx])
  light = both & ~strict & (tq >= 60) & (tq < 120)
  for ref_nm, j in (('off', OFF), ('db0', D0)):
    for wn, wh in wheels.items():
      out[f'strict_vs_{ref_nm}_{wn}'] = _ledger(res, H, j, wh, strict & both)
  for wn, wh in wheels.items():
    lg = _ledger(res, H, OFF, wh, light)
    out[f'light_{wn}'] = dict(frames=lg['frames'], force_gt=lg['force_gt'], share=lg['force_gt'] / max(1, lg['frames']))
  return out


def print_p158(name, s):
  h, z = s['head'], s['db0']
  print(f"{name}: all three sending {s['hours'] * 60:.1f} min; no debounce -> shipped: shift take-offs {z['takeoffs']} -> "
        f"{h['takeoffs']} ({z['takeoffs_per_hour']:.0f} -> {h['takeoffs_per_hour']:.0f} per hour), gain dips {z['dips']} -> "
        f"{h['dips']} ({z['dips_per_hour']:.0f} -> {h['dips_per_hour']:.0f} per hour), hands-off full shift "
        f"{100 * z['full_shift']:.0f} -> {100 * h['full_shift']:.0f} % (of {s['need_min']:.1f} min)")
  for ref_nm in ('off', 'db0'):
    for wn in ('SAS', 'S2'):
      k = f'strict_vs_{ref_nm}_{wn}'
      if k in s:
        g = s[k]
        print(f"  strict frames {g['frames']}: shipped above {ref_nm} ({wn}): gain {g['gain_gt']} (max +{g['max_gain']:.2f}), "
              f"force {g['force_gt']} (max +{g['max_force']:.2f}), either {g['either_gt']}")
  for wn in ('SAS', 'S2'):
    if f'light_{wn}' in s:
      g = s[f'light_{wn}']
      print(f"  light hand (60-119 Nm, not strict) {g['frames']} frames: shipped force above shift off ({wn}) on {g['force_gt']} "
            f"({100 * g['share']:.1f} %)")


# ------------------------------------------------------------------ lane: margins, curve episodes, GPS cells, grabs
HALF_W = 0.94                               # half the car's width (m): margin = line distance - HALF_W
CELL_M = 50.0


def _sm(x, n):
  return np.convolve(np.nan_to_num(np.asarray(x, float)), np.ones(n) / n, 'same')


def _dil(m, n):
  return np.convolve(np.asarray(m, float), np.ones(2 * n + 1), 'same') > 0.5


def _prior(m, n):
  c = np.r_[0, np.cumsum(np.asarray(m, int))]
  i = np.arange(len(m))
  return (c[i + 1] - c[np.maximum(i + 1 - n, 0)]) > 0


def _merge_runs(m, gap, mn):
  out = []
  for s, e in _runs(m):
    if out and s - out[-1][1] <= gap:
      out[-1][1] = e
    else:
      out.append([s, e])
  return [(s, e) for s, e in out if e - s >= mn]


def gps_cells(d, cell=CELL_M):
  """A 50 m GPS cell id per row (-1 without a position): the same curve on two drives falls in the same cells."""
  lat, lon = np.asarray(d['gps_lat'], float), np.asarray(d['gps_lon'], float)
  ok = np.isfinite(lat) & np.isfinite(lon) & (lat != 0.0)
  la, lo = np.where(ok, lat, 0.0), np.where(ok, lon, 0.0)
  y = np.floor(np.radians(la) * 6371000.0 / cell)
  # the east-west scale of the cell's own row, not of the drive (a per-drive median latitude put the same place in
  # cells hundreds of metres apart on two drives, so --common found almost no shared cells)
  c = np.cos((y + 0.5) * cell / 6371000.0)
  x = np.floor(np.radians(lo) * 6371000.0 * c / cell)
  return np.where(ok, (x.astype(np.int64) << 32) ^ (y.astype(np.int64) & 0xFFFFFFFF), -1)


def lane_frames(d):
  """Per row: hands-off op steering with both factory-camera lines (base), the corner phase (0 straight, 1 entry, 2 mid,
  3 exit, 4 other), the turn direction (+1 right, -1 left: in these archives k > 0 is a RIGHT turn - k_meas
  anti-correlates with SAS and with the GPS heading rate), inner / outer line margins (m) and the inward offset (m).
  Saturated distances bound clearance from below. The centre offset is unknown if either side is saturated."""
  n = len(d['T'])
  v = np.asarray(d['v'], float)
  op = np.asarray(d['lat'], bool) & (v > 5)
  for k, val in (('cb_lvl2', 2), ('mdps_active', 2)):
    if k in d:
      op &= np.asarray(d[k]).astype(int) == val
  if 'lfa_sym' in d:
    op &= np.asarray(d['lfa_sym']).astype(int) != 2
  tq = np.nan_to_num(np.asarray(d['tq_s'], float))
  hod = np.asarray(d['hod'], int) if 'hod' in d else np.zeros(n, int)
  handy = np.asarray(d['pressed'], bool) | (np.abs(tq) >= 120) | (hod > 0)
  busy = _dil(np.asarray(d['lb'], bool) | np.asarray(d['rb'], bool) | (np.asarray(d['lcs']) > 0), 300)
  ho = op & ~_prior(handy, 100) & (np.abs(tq) < 60) & ~busy & (np.abs(np.nan_to_num(np.asarray(d['a_ego'], float))) < 2.5)
  fl, fr = np.asarray(d['fcam_l'], float), np.asarray(d['fcam_r'], float)
  W = fr - fl
  fok = (np.asarray(d['fcam_ql']) >= 3) & (np.asarray(d['fcam_qr']) >= 3) & np.isfinite(fl) & np.isfinite(fr) & (W < 4.2)
  fok &= (fl < 0) & (fr > 0) & (np.maximum(-fl, fr) <= FCAM_SAT_M + FCAM_LSB_M / 2)
  bound_l, bound_r = -fl >= FCAM_SAT_M - FCAM_LSB_M / 2, fr >= FCAM_SAT_M - FCAM_LSB_M / 2
  # A clipped sum is only a lower bound. A close near line can still establish a crossing.
  fok &= (W > 2.5) | bound_l | bound_r
  k = _sm(d['k_meas'], 100)
  ph = np.where(np.abs(k) < 5e-4, 0, 4).astype(np.int8)
  cd = np.zeros(n, np.int8)
  runs = []
  for s, e in _merge_runs(np.abs(k) >= 1e-3, 50, 150):
    pk = np.abs(k[s:e]).max()
    hi = np.flatnonzero(np.abs(k[s:e]) >= 0.8 * pk) + s
    a, b = hi[0], hi[-1] + 1
    s0, e1 = max(0, s - 150), min(n, e + 150)
    ph[s0:a] = np.where(ph[s0:a] == 2, 2, 1)
    ph[a:b] = 2
    ph[b:e1] = np.where(ph[b:e1] == 2, 2, 3)
    cd[s0:e1] = int(np.sign(np.median(k[s:e])))
    runs.append((s0, e1))
  ml, mr = -fl - HALF_W, fr - HALF_W
  pos = np.where(fok & ~bound_l & ~bound_r, (fl + fr) / 2, np.nan)  # + = left
  inner, outer = np.where(cd > 0, mr, ml), np.where(cd > 0, ml, mr)
  return dict(base=ho & fok, width_unconfirmed=fok & (W <= 2.5), op=op, ph=ph, cd=cd, inner=inner, outer=outer,
              outer_bound=np.where(cd > 0, bound_l, bound_r), inner_bound=np.where(cd > 0, bound_r, bound_l), inoff=-pos * cd, ml=ml, mr=mr, pos=pos, v=v, runs=runs)


def fresh_grabs(d):
  """Driver interventions at 30 km/h and above with no hand in the 2 s before (no strict frame, no HOD and no 60 Nm
  until 0.3 s before): every strict onset, and those of 0.2 s or more or with the press flag ('grabs'). Per grab: into
  or against the curve (|k| >= 1e-3; torque > 0 turns left, k > 0 is a right turn), the accel yield (SF bit 15) in the
  second before, and at full gain (>= 0.95) the gap |controller angle - SAS|."""
  v = np.asarray(d['v'], float)
  eng = np.asarray(d['lat'], bool) & (v >= 30)
  tq = np.nan_to_num(np.asarray(d['tq_s'], float))
  pr = np.asarray(d['pressed'], bool)
  hod = np.asarray(d['hod'], int) if 'hod' in d else np.zeros(len(v), int)
  strict = pr | (np.abs(tq) >= 120)
  busy = _dil(np.asarray(d['lb'], bool) | np.asarray(d['rb'], bool) | (np.asarray(d['lcs']) > 0), 300)
  k = _sm(d['k_meas'], 50)
  sf = np.asarray(d['sf_cc'], np.int64) if 'sf_cc' in d else np.zeros(len(v), np.int64)
  own = np.asarray(d['wire'], float) - (np.nan_to_num(np.asarray(d['mz_bus'], float)) if 'mz_bus' in d else 0.0)
  ev = []
  for s, e in _merge_runs(strict, 10, 1):
    if not eng[s] or busy[s] or s < 200:
      continue
    if strict[s - 200:s].any() or (hod[s - 200:s - 30] > 0).any() or (np.abs(tq[s - 200:s - 30]) >= 60).any():
      continue
    sg = np.sign(np.mean(tq[s:e]))
    kind = 'straight' if abs(k[s]) < 1e-3 else ('into' if sg == -np.sign(k[s]) else 'against')
    g0 = float(d['gain'][s - 20])
    ev.append(dict(t=float(d['T'][s]), v=float(v[s]), k=float(k[s]), dur=(e - s) / 100.0, tq_max=float(np.abs(tq[s:e]).max()),
                   grab=bool(e - s >= 20 or pr[s:e].any()), kind=kind, yield_=bool(((sf[s - 100:s + 1] >> 15) & 1).any()),
                   gain=g0, gap=float(abs(own[s] - d['ang'][s])) if g0 >= 0.95 else math.nan))
  return ev, float(eng.sum()) / 360000.0


def lane_stats(d, keep_cells=None, keep_pos_cells=None):
  """The lane check of one drive. Position rows must also fall in keep_pos_cells when supplied."""
  F = lane_frames(d)
  base, ph, cd, v = F['base'], F['ph'], F['cd'], F['v']
  cells = gps_cells(d)
  if keep_cells is not None:
    base = base & np.isin(cells, list(keep_cells))
  tab, pos_n, unconfirmed_n = {}, {}, {}
  exact = np.isfinite(F['pos'])
  if keep_pos_cells is not None:
    exact &= np.isin(cells, list(keep_pos_cells))
  for lo, hi in ((30, 60), (60, 999)):
    for p, pn in ((1, 'entry'), (2, 'mid'), (3, 'exit')):
      for sgn, sn in ((1, 'R'), (-1, 'L')):
        q = base & (ph == p) & (cd == sgn) & (v >= lo) & (v < hi)
        unconfirmed_n[f'{sn}_{pn}_{lo}'] = int((q & F['width_unconfirmed']).sum())
        pos_n[f'{sn}_{pn}_{lo}'] = int((q & exact).sum())
        tab[f'{sn}_{pn}_{lo}'] = [int(q.sum()), int((q & (F['inner'] < .30)).sum()), int((q & (F['inner'] < 0)).sum()),
                                  int((q & (F['outer'] < .30)).sum()), float(np.sum(F['inoff'][q & exact]))]
    q = base & (ph == 0) & (v >= lo) & (v < hi)
    unconfirmed_n[f'S_straight_{lo}'] = int((q & F['width_unconfirmed']).sum())
    pos_n[f'S_straight_{lo}'] = int((q & exact).sum())
    tab[f'S_straight_{lo}'] = [int(q.sum()), int((q & (np.minimum(F['ml'], F['mr']) < .30)).sum()), 0, 0, float(np.sum(F['pos'][q & exact]))]
  eps = []
  for s0, e1 in F['runs']:
    q = base[s0:e1] & (v[s0:e1] >= 30)
    if q.sum() < 50:
      continue
    j = s0 + int(np.argmin(np.where(q, F['inner'][s0:e1], np.inf)))
    if F['inner'][j] < 0.30:
      eps.append(dict(t=float(d['T'][j]), v=float(v[j]), dir='R' if cd[j] > 0 else 'L', phase=('', 'entry', 'mid', 'exit', '')[int(ph[j])],
                      inner=float(F['inner'][j]), outer=float(F['outer'][j]), outer_bound=bool(F['outer_bound'][j]),
                      width_unconfirmed=bool(F['width_unconfirmed'][j])))
  ev, hrs = fresh_grabs(d)
  corners = base & (ph >= 1) & (ph <= 3) & (v >= 30)
  return dict(tab=tab, pos_n=pos_n, unconfirmed_n=unconfirmed_n, episodes=eps, grabs=ev, eng_hours=hrs,
              cells=cells[corners], pos_cells=cells[corners & exact])


def print_lane(name, s):
  print(f"{name}: hands-off op steering, factory-camera margins (m to the line from the car's side; inner = the curve's inside)")
  print('  key             s    inner<0.30  inner<0   outer<0.30  inward offset cm (position rows)')
  for k, (nq, ni, n0, no, off) in s['tab'].items():
    if nq < 300:
      print(f"  {k:13s} {nq / 100:5.0f}  (few)")
      continue
    npos = s['pos_n'][k]
    off_cm = f"{100 * off / npos:+6.1f}" if npos else "   n/a"
    if k.startswith('S_'):
      print(f"  {k:13s} {nq / 100:5.0f}  either<0.30 {100 * ni / nq:5.1f} %                         position {off_cm} ({npos}) (+ = left)")
    else:
      print(f"  {k:13s} {nq / 100:5.0f}  {100 * ni / nq:8.1f} % {100 * n0 / nq:7.1f} % {100 * no / nq:9.1f} %   {off_cm} ({npos})")
  uncertain = {k: n for k, n in s['unconfirmed_n'].items() if n}
  if uncertain:
    print(f"  included margin rows with unconfirmed width (clipped sum <= 2.5 m): {uncertain}")
  print(f"  curve episodes with the inner margin under 0.30 m: {len(s['episodes'])}")
  for e in sorted(s['episodes'], key=lambda x: x['inner'])[:10]:
    print(f"    T {e['t']:7.1f} (seg {int(e['t'] // 60)} +{e['t'] % 60:4.1f} s) {e['v']:3.0f} km/h {e['dir']} {e['phase']:5s} inner {e['inner']:+.2f} m, "
          f"outer {'>=' if e['outer_bound'] else ''}{e['outer']:+.2f} m" + (" (width unconfirmed)" if e['width_unconfirmed'] else ""))
  g = s['grabs']
  gr = [x for x in g if x['grab']]
  h = s['eng_hours']
  print(f"  fresh interventions at 30 km/h and above ({h * 60:.1f} min): strict onsets {len(g)} ({len(g) / h if h else math.nan:.0f} per hour), "
        f"grabs (0.2 s or more, or pressed) {len(gr)} ({len(gr) / h if h else math.nan:.0f} per hour); "
        f"onsets into / against the curve / on a straight {sum(x['kind'] == 'into' for x in g)} / {sum(x['kind'] == 'against' for x in g)} / "
        f"{sum(x['kind'] == 'straight' for x in g)}, with the accel yield in the second before {sum(x['yield_'] for x in g)}")
  for x in gr:
    print(f"    grab T {x['t']:7.1f} {x['v']:3.0f} km/h k {x['k'] * 1e3:+.2f}e-3 {x['kind']:8s} {x['dur']:.2f} s max {x['tq_max']:.0f} Nm, gain "
          f"{x['gain']:.2f}" + (f", |controller angle - SAS| {x['gap']:.2f} deg" if math.isfinite(x['gap']) else '') + (', accel yield' if x['yield_'] else ''))


# ------------------------------------------------------------------ Phases 182-184: the car-side steps of build 43eaf6ff56
MZF_HAND, MZF_PRETURN, MZF_AVOID = 1 << 1, 1 << 2, 1 << 3   # carcontroller.py (carStateSP.mdpsZeroFlags, column mz_flags)
MZF_PULL = 1 << 4                           # ... Phase 203: the pull-away cut lowered the message gain on this step
FLAG_LAG = 2                                # a carStateSP column's row k holds the controller after the step of row k - 2
STEER_FLAG_LANE_AVOID = 1 << 15             # controlsd.py: the Phase 83 release acts (sf_ctl)
P182_OFF = 'off:CORNER_PRETURN_OFF_WIRE=False;LANE_AVOID_RELEASE_OFF_WIRE=False;POST_STEP_CUT_RISE=0.0'   # = 6629c4257b
AVOID_MAX_DEG = 3.0                         # values.py LANE_AVOID_OFF_WIRE_MAX_DEG
MATCH_M, MATCH_HDG, MATCH_KPH = 50.0, 30.0, 15.0   # the same corner entry on another drive
CI_MIN_N = 5                                # a resampled interval of fewer places than this is far too narrow (of one: 0 wide)
P182_COLS = ('T', 'v', 'lat', 'pressed', 'tq_s', 'ang', 'lb', 'rb', 'lcs', 'a_ego', 'k_meas', 'fcam_l', 'fcam_r', 'fcam_ql', 'fcam_qr',
             'gps_lat', 'gps_lon', 'cb_lvl2', 'mdps_active', 'lfa_sym', 'hod', 'cb_esa', 'sf_ctl', 'cc_corner_add', 'cc_avoid_wh',
             'mz_flags', 'mz_bus', 'tx_reject', 'tx_active', 'tx_step_angle', 'tx_step_gain', 'tx_step_active', 'rain_w', 'rain_act',
             'mdps_ang', 'version', 'commit', 'll_y_l', 'll_y_r', 'll_p_l', 'll_p_r', 'bsl', 'bsr',
             'cc_share_wh', 'cc_share_in', 'cc_share_why', 'sp_share_bus', 'sp_pto_bus', 'sp_share_flags')   # v23, optional
# Phase 198: the reason bits of the lane share (controlsd.py LIS_*, column cc_share_why; carcontroller.py LSB_*, sp_share_flags)
LIS_NAMES = ('unusable', 'not in a curve', 'speed', 'lane prob', 'blind spot', 'width', 'plan leaves lane', 'car outside centre',
             'limited by the request', 'margin not short', "Phase 186's weight", 'acceleration cap', 'inside the backlash')
LSB_NAMES = ('held hand', 'hard hand frame', 'gated', 'limited by the wheel', 'limited by the window', 'fading / quiet time', 'step limit / play')
LIS_UNUSABLE, LIS_NO_CURVE = 1 << 0, 1 << 1
SHARE_COLS = ('cc_share_why', 'sp_share_flags', 'cc_share_wh', 'cc_share_in', 'sp_share_bus', 'sp_pto_bus')
BS_ROWS = 2                                 # a blind spot counts from its third row on: carControlSP row k is controlsd's step on
#                                             carState k - 1 (one row more for a late step)


def _load_cols(path, cols=P182_COLS):
  """Only the columns the p182 check reads (a whole archive is 200 columns)."""
  with np.load(path, allow_pickle=True) as z:
    return {k: z[k] for k in cols if k in z.files}


def _col(d, name, default=0.0):
  n = len(d['T'])
  return np.nan_to_num(np.asarray(d[name], float), nan=default) if name in d and np.ndim(d[name]) and len(d[name]) == n else np.full(n, float(default))


def step_flags(d):
  """mz_flags on the rows of the steps they describe (row k = the controller's step k; the last two rows read 0)."""
  f = _col(d, 'mz_flags').astype(np.int64)
  return np.r_[f[FLAG_LAG:], np.zeros(min(FLAG_LAG, len(f)), np.int64)]


def _sending(d):
  """Rows whose 0x110 went out active and whose flags are known (not the last FLAG_LAG rows)."""
  on = _col(d, 'tx_step_active' if 'tx_step_active' in d else 'tx_active') == 2
  on[-FLAG_LAG:] = False
  return on


def _held_hand(d):
  """Rows with a held hand: the EPS flag, |torque| >= 90 Nm for 3 rows or >= 60 Nm for 5 rows in a row (the avoidance
  add's own hand test). A one- or two-row road shock is not one."""
  tq = np.abs(_col(d, 'tq_s'))
  m = _col(d, 'pressed') > 0
  for nm, n in ((90.0, 3), (60.0, 5)):
    for s, e in _runs(tq >= nm):
      if e - s >= n:
        m[s + n - 1:e] = True
  return m


def bus_moves(d, res=None):
  """(pre, av): what the pre-turn removal and the avoidance add moved the bus angle by per row (deg, + = left). From the
  replay's own registers when it covers the drive, else estimated from the log: minus the logged pre-turn add / the
  logged withheld share where their bits are set (above the true value while a step fades in or a hand held it back).
  Zero on a drive whose log never set a bit: the car did not have the steps, whatever a replay of this tree would do."""
  if not (step_flags(d) & (MZF_PRETURN | MZF_AVOID)).any():
    return np.zeros(len(d['T'])), np.zeros(len(d['T']))
  if res is not None and 'la' in res and len(res['idx']) == len(d['T']):
    i = [str(x) for x in res['names']].index('head')
    return res['pt'][i] / 10.0, res['la'][i] / 10.0
  F = step_flags(d)
  pre = np.where(F & MZF_PRETURN, -np.round(_col(d, 'cc_corner_add') * 10) / 10, 0.0)
  return pre, np.where(F & MZF_AVOID, np.round(np.clip(_col(d, 'cc_avoid_wh'), -AVOID_MAX_DEG, AVOID_MAX_DEG) * 10) / 10, 0.0)


def _size(x):
  return dict(n=int(len(x)), median=float(np.median(x)), p90=float(np.percentile(x, 90)), max=float(np.max(x))) if len(x) else dict(n=0)


def step_shares(d, res=None):
  """Share of the sending frames with each step on (182 / 183 from the logged bits; 184 has no bit: from the replay), the
  sizes, and - the wiring check - the share of quiet frames with something to do on which the step did act."""
  F, on = step_flags(d), _sending(d)
  tq = np.abs(_col(d, 'tq_s'))
  hand = _held_hand(d) | (tq >= 60)
  quiet = on & ~_prior(hand, 150) & ~_prior(~on, 150)
  add, wh = np.abs(_col(d, 'cc_corner_add')), np.abs(_col(d, 'cc_avoid_wh'))
  busy = _prior((_col(d, 'lb') > 0) | (_col(d, 'rb') > 0) | (_col(d, 'lcs') > 0), 300)
  rain = _prior((_col(d, 'rain_act') > 0) | (_col(d, 'rain_w') >= 0.001), 150)
  n = max(1, int(on.sum()))
  out = dict(sending_min=on.sum() / 6000.0, quiet_min=quiet.sum() / 6000.0, bits_seen=int(np.bitwise_or.reduce(F)) if len(F) else 0)
  for key, bit, x, todo in (('pre', MZF_PRETURN, add, quiet & (add >= 0.15) & (_col(d, 'lfa_sym') != 2)),
                            ('avoid', MZF_AVOID, wh, quiet & (wh >= 0.15) & ~busy & ~rain)):
    m = on & (F & bit > 0)
    # (the last 3 rows must ask for it too: the step follows the field within the panda window)
    todo = todo & np.r_[np.zeros(3, bool), x[:-3] >= 0.15] if len(x) > 3 else todo
    out[key] = dict(frames=int(m.sum()), share=float(m.sum()) / n, onsets=_onsets(m), size=_size(x[m]),
                    todo=int(todo.sum()), done=float(np.mean(F[todo] & bit > 0)) if todo.any() else math.nan)
  if res is not None and 'lift' in res:
    i = [str(x) for x in res['names']].index('head')
    lift = res['lift'][i] > 0
    out['lift'] = dict(frames=int(lift.sum()), share=float(lift.sum()) / max(1, int((res['act'][i] > 0).sum())), onsets=_onsets(lift))
  return out


def gain_cuts(d, res=None, gap=5, after=50):
  """The message gain lowered by the two angle steps. From the log: rows with bit 1 and bit 2 or 3, the event running on
  while bit 1 stays set (the climb back). Bit 1 is also set where the zero-offset shift or the catch-up step yielded to a
  hand, so this is an upper bound; the replay (register 'cut' of the shipped controller, and the gain below the build
  without the steps) says which of them these steps lowered, and by how much. Per event: length, whether a held hand came
  (from the onset to 'after' rows after the end) and whether one was there in the second before."""
  F, on = step_flags(d), _sending(d)
  hand, n = _held_hand(d), len(F)
  hrs = float(on.sum()) / 360000.0
  both = on & (F & MZF_HAND > 0)
  mark = both & (F & (MZF_PRETURN | MZF_AVOID) > 0)
  T, v, tq = d['T'], _col(d, 'v'), np.abs(_col(d, 'tq_s'))

  def events(m, depth=None):
    ev = []
    for s, e in _merge_runs(m, gap, 1):
      ev.append(dict(t=float(T[s]), v=float(v[s]), dur=(e - s) / 100.0, hand=bool(hand[s:min(n, e + after)].any()),
                     hand_before=bool(hand[max(0, s - 100):s].any()), tq=float(tq[s:e].max()),
                     depth=float(depth[s:e].max()) if depth is not None else math.nan))
    return ev
  log = [(s, e) for s, e in _runs(both) if mark[s:e].any()]
  m = np.zeros(n, bool)
  for s, e in log:
    m[s:e] = True
  out = dict(hours=hrs, log_frames=int(mark.sum()), log=events(m))
  if res is not None and 'cut' in res:
    nm = [str(x) for x in res['names']]
    H, O = nm.index('head'), nm.index('off')
    idx = res['idx']
    cut, dg = np.zeros(n, bool), np.zeros(n)
    cut[idx] = (res['cut'][H] > 0) & (res['act'][H] > 0) & (res['act'][O] > 0)
    dg[idx] = np.where(cut[idx], np.maximum(res['sg'][O].astype(float) - res['sg'][H], 0.0), 0.0)
    out.update(rep_frames=int(cut.sum()), rep=events(cut, dg), marked_and_cut=int((mark & cut).sum()))
  return out


START_S = 3.0                               # rejected echoes up to this long after the first steering are the drive's start


def blocked(d):
  """The panda's rejected 0x110 echoes while openpilot steers, as events (gaps of 10 rows merged) per lateral hour, with
  the state of the steps around. The start of a drive (up to START_S after steering first came on: the panda is not ready,
  the drives before the build have 1 to 49 there) and the rows with steering off are counted apart."""
  rj, lat = _col(d, 'tx_reject') > 0, _col(d, 'lat') > 0
  F, T, v, tq = step_flags(d), d['T'], _col(d, 'v'), np.abs(_col(d, 'tq_s'))
  on = np.flatnonzero(lat)
  near = _dil(lat, 5) & (T > T[on[0]] + START_S if len(on) else False)
  ev = []
  for s, e in _merge_runs(rj & near, 10, 1):
    w = slice(max(0, s - 10), e + 1)
    ev.append(dict(t=float(T[s]), v=float(v[s]), frames=int(rj[s:e].sum()), tq=float(tq[w].max()),
                   steps=int(np.bitwise_or.reduce(F[w]) & (MZF_PRETURN | MZF_AVOID)), first_second=not bool(lat[max(0, s - 100):s].all())))
  return dict(hours=float(lat.sum()) / 360000.0, frames=int((rj & near).sum()), off_frames=int((rj & ~near).sum()), events=ev)


def rate_tail(n, h, n0, h0):
  """P(n or more of the n + n0 events fall into h of the h + h0 hours) if the rate did not change (binomial)."""
  N, p = n + n0, h / (h + h0)
  return float(sum(math.comb(N, i) * p ** i * (1.0 - p) ** (N - i) for i in range(n, N + 1)))


def p182_ledger(res, d):
  """Strict hand frames: the shipped controller against the same tree with the three steps off, both on the logged inputs
  ('replay'; force on SAS and on STEERING_ANGLE_2). With a v19 archive also how much of the drive the replay reproduces
  exactly (the 0x110 really sent: angle and gain on the same step) and, on the strict frames it does not reproduce, how
  many logged messages are above the build without the steps - replay error or a real excess, to be looked at one by one."""
  nm = [str(x) for x in res['names']]
  H, O = nm.index('head'), nm.index('off')
  idx, wheel = res['idx'], res['wheel'].astype(float)
  strict = (res['strict'] > 0) & ((res['act'][H] > 0) | (res['act'][O] > 0))
  s2 = np.asarray(d['mdps_ang'], float)[idx] if 'mdps_ang' in d else np.full(len(idx), np.nan)
  act_diff = (res['act'][H] > 0) != (res['act'][O] > 0)
  out = dict(strict=int(strict.sum()), act_diff=int((strict & act_diff).sum()), SAS=_ledger(res, H, O, wheel, strict),
             S2=_ledger(res, H, O, np.nan_to_num(s2), strict & np.isfinite(s2)),
             differ=int((strict & ((np.abs(res['sg'][H] - res['sg'][O]) > 1e-6) | (np.abs(np.nan_to_num(res['sw'][H] - res['sw'][O])) > 0.05))).sum()),
             top=[])
  gh, go = np.where(res['act'][H] > 0, res['sg'][H], 0.0).astype(float), np.where(res['act'][O] > 0, res['sg'][O], 0.0).astype(float)
  fh, fo = gh * np.abs(np.nan_to_num(res['sw'][H].astype(float)) - wheel), go * np.abs(np.nan_to_num(res['sw'][O].astype(float)) - wheel)
  x = np.where(strict, np.maximum(gh - go, fh - fo), 0.0)
  for k in np.argsort(-x)[:5]:
    if x[k] > 1e-4:
      out['top'].append(dict(t=float(d['T'][idx[k]]), v=float(d['v'][idx[k]]), tq=float(d['tq_s'][idx[k]]), gain=float(gh[k]), gain_off=float(go[k]),
                             force=float(fh[k]), force_off=float(fo[k])))
  if 'tx_step_gain' in d:
    la, lg, ls = (np.asarray(d[k], float)[idx] for k in ('tx_step_angle', 'tx_step_gain', 'tx_step_active'))
    ok = (ls == 2) & (res['act'][H] > 0)
    same = ok & (np.abs(la - res['sw'][H]) < 0.05) & (np.abs(lg - res['sg'][H]) < 0.002)
    fl = np.where(ok, lg * np.abs(la - wheel), 0.0)
    odd = strict & ok & ~same
    over = odd & ((lg > go + 0.002) | (fl > fo + 0.02))
    out.update(sent=int(ok.sum()), reproduced=float(same.sum()) / max(1, int(ok.sum())), strict_sent=int((strict & ok).sum()),
               strict_reproduced=float((strict & same).sum()) / max(1, int((strict & ok).sum())), odd=int(odd.sum()), odd_over=int(over.sum()),
               odd_max_gain=float((lg - go)[over].max()) if over.any() else 0.0, odd_max_force=float((fl - fo)[over].max()) if over.any() else 0.0)
  return out


# --- the same corner entry on other drives
def _gps_track(d):
  """x, y (m, one fixed origin for every drive) and the heading (deg, 0 north, clockwise; NaN where the track over +-1 s
  does not fit the speed)."""
  la, lo, n = _col(d, 'gps_lat'), _col(d, 'gps_lon'), len(d['T'])
  y, x = (la - 37.5) * 110540.0, (lo - 127.0) * 111320.0 * math.cos(math.radians(37.5))
  i0, i1 = np.clip(np.arange(n) - 100, 0, n - 1), np.clip(np.arange(n) + 100, 0, n - 1)
  dx, dy = x[i1] - x[i0], y[i1] - y[i0]
  want = _col(d, 'v') / 3.6 * (i1 - i0) / 100.0
  disp = np.hypot(dx, dy)
  ok = (la != 0) & (la[i0] != 0) & (la[i1] != 0) & (disp > 0.5 * want) & (disp < 1.5 * want) & (want > 5.0)
  return x, y, np.where(ok, np.degrees(np.arctan2(dx, dy)) % 360.0, np.nan)


def _hold_hand(d):
  """|torque| 40 Nm or more over the lane-keeping hold torque of the car controller (Phase 105), at 10 Hz."""
  from opendbc.car.hyundai.carcontroller import compute_hold_torque
  vm = _col(d, 'v') / 3.6
  la = np.abs(vm ** 2 * _col(d, 'k_meas'))
  hold = np.array([compute_hold_torque(a, b) for a, b in zip(vm[::10], la[::10], strict=True)]).repeat(10)[:len(vm)]
  return np.maximum(0.0, np.abs(_col(d, 'tq_s')) - hold) >= 40


FCAM_LSB_M = 0.0039625                      # FR_CMR_03_50ms Info_LftLnPosVal / Info_RtLnPosVal: one step (m)
FCAM_SAT_M = 511 * FCAM_LSB_M               # 2.0248 m, the largest value the signal takes: a line there is that far OR FARTHER
#   (drives ec / ed / f0: 8.7k - 13.7k rows per side on exactly this value, none above; the quality stays 3 on 90 % of them)
FCAM_JUMP_M = 0.30                          # a line that moves more than this between two rows is another line (the camera
#   sends at 20 Hz; 99.9 % of its steps on those drives are under 0.19 m)
FCAM_JUMP_ROWS = 30                         # rows left out on each side of such a jump
FCAM_JUMP_HOLD = 300                        # ... and after it until the new level is confirmed, at most this many
LINE_AGREE_M = 0.15                         # camera line against the model's line at the car
LINE_MODEL_P = 0.5                          # the model's line counts from this probability
WIDTH_HOLD_ROWS = 300                       # a width measured by the camera is carried for 3 s
LANE_W = (2.5, 4.3)                         # lane widths the entries accept (m)
W_SRC = ('none', 'camera', 'model', 'held', 'at least')


def _lane_side(d, side):
  """One line of the factory camera by itself. Returns (dist, seen, ok, far, why): dist = distance from the car's centre
  (m, >= 0), seen = the camera reads the line (quality >= 2, a value, the right side of the car, not in or after a
  jump), far = seen
  and on the saturation value (FCAM_SAT_M: at least that far, never an exact distance), ok = seen and not saturated:
  a distance; off = ok, but the model's line is more than LINE_AGREE_M away (a model line under LINE_MODEL_P or an
  archive without the model's lines contradicts nothing), why = per row 0 measured, 1 not read (quality / no value),
  2 jump, 3 measured with the model's line elsewhere, 4 saturated. Also the model's distance to its line (NaN where
  it has none). The camera is the instrument and the model is what the car steers by: a row on which the two differ
  stays a measurement (the car is close to a line exactly where the model has it wrong) and is counted."""
  sg = -1.0 if side == 'l' else 1.0
  raw = np.asarray(d['fcam_' + side], float) if 'fcam_' + side in d else np.zeros(len(d['T']))
  x = sg * raw
  read = (_col(d, 'fcam_q' + side) >= 2) & np.isfinite(x) & (x > 0.0)
  step = np.r_[False, (np.abs(np.diff(np.nan_to_num(x))) > FCAM_JUMP_M) & read[1:] & read[:-1]]
  mdl = np.full(len(x), np.nan)
  if 'll_y_' + side in d and 'll_p_' + side in d:
    y, p = sg * np.asarray(d['ll_y_' + side], float), np.asarray(d['ll_p_' + side], float)
    mdl = np.where(np.isfinite(y) & (np.nan_to_num(p) >= LINE_MODEL_P) & (y > 0.0), y, np.nan)
  # after a jump the camera may be on another marking (drive f0, T 787: the right line 1.39 -> 0.66 m and creeping back
  # over 1.5 s while the model's line stays): the new level counts again once it is back near the old one or the
  # model's line confirms it, at the latest after FCAM_JUMP_HOLD rows
  wait = np.zeros(len(x), bool)
  near = np.abs(x - np.nan_to_num(mdl, nan=np.inf)) <= LINE_AGREE_M
  for i in np.flatnonzero(step):
    e = min(len(x), i + FCAM_JUMP_HOLD)
    back = np.flatnonzero((np.abs(x[i:e] - x[i - 1]) <= FCAM_JUMP_M) | near[i:e] | ~read[i:e])
    wait[i:i + (int(back[0]) if len(back) else e - i)] = True
  jump = (_dil(step, FCAM_JUMP_ROWS) | wait) & read
  seen = read & ~jump
  far = seen & (x >= FCAM_SAT_M - FCAM_LSB_M / 2)
  ok = seen & ~far
  off = ok & np.isfinite(mdl) & (np.abs(x - np.nan_to_num(mdl)) > LINE_AGREE_M)
  why = np.where(~read, 1, np.where(jump, 2, np.where(far, 4, np.where(off, 3, 0)))).astype(np.int8)
  return dict(dist=np.where(read, np.minimum(x, FCAM_SAT_M), np.nan), read=read, seen=seen, ok=ok, far=far, off=off, why=why, model=mdl)


def lane_width(d, L=None, R=None):
  """The lane width per row and where it comes from (index into W_SRC): 1 both camera lines measured; 2 one of them
  saturated or not read and the model has both lines; 3 the camera's last width, up to WIDTH_HOLD_ROWS old; 4 a line
  on the saturation value and nothing else to go by: the width is AT LEAST the returned one; 0 unknown (NaN). A width
  of 2 / 3 next to a saturated line is never taken below what the saturation allows."""
  L, R = L or _lane_side(d, 'l'), R or _lane_side(d, 'r')
  n = len(d['T'])
  both = L['seen'] & R['seen'] & ~L['far'] & ~R['far']
  W, src = np.where(both, L['dist'] + R['dist'], np.nan), both.astype(np.int8)
  # (a bound needs both lines read, one of them saturated)
  floor = np.where(L['seen'] & R['seen'] & (L['far'] | R['far']), np.nan_to_num(L['dist']) + np.nan_to_num(R['dist']), 0.0)
  mw = L['model'] + R['model']
  m = (src == 0) & np.isfinite(mw)
  W[m], src[m] = np.maximum(mw[m], floor[m]), 2
  last = np.maximum.accumulate(np.where(both, np.arange(n), -1))
  m = (src == 0) & (last >= 0) & (np.arange(n) - last <= WIDTH_HOLD_ROWS)
  W[m], src[m] = np.maximum(W[last[m]], floor[m]), 3
  m = (src == 0) & (floor > 0.0)
  W[m], src[m] = floor[m], 4
  return W, src


def curves_driven(d):
  """How many curves the entries are picked from (|k| >= 1e-3 for 1 s and more, begun at 30 km/h or above, steering on at
  the start), and how many of those have the camera's two lines at the start."""
  v, lat = _col(d, 'v'), _col(d, 'lat') > 0
  fok = (_col(d, 'fcam_ql') >= 2) & (_col(d, 'fcam_qr') >= 2)
  C = [s for s, _ in _merge_runs(np.abs(_sm(_col(d, 'k_meas'), 50)) >= 1e-3, 50, 100) if v[s] >= 30 and lat[s]]
  return len(C), int(sum(fok[s] for s in C))


def corner_entries(d, moves=None, drops=None):
  """The corner entries of report 206: |k| (0.5 s mean) >= 1e-3 for 1 s and more, begun at 30 km/h or above, driven by
  openpilot without a hand, blinker or lane change from 2 s before the entry window to the row with the smallest inner
  margin (factory camera, m from the car's side); the window runs from 1.5 s before the curve to its middle. Each with
  its place (GPS position and heading at the start of the curve) and, with moves (bus_moves), the largest move of the bus
  angle by each step in the 2 s before that row.

  Phase 192: the INNER line is judged by itself (_lane_side). Before, a row needed both lines under 2 m, and the far
  line of a wide lane sits on the camera's saturation value exactly when the car is closest to the inner one: those
  rows were thrown away and the minimum was read from the rows left (3.5 m lane, 20 cm: 56.6 cm reported, or the entry
  dropped). Now a saturated far line only makes the width a bound or an estimate (lane_width; 'w_src' says which), and
  per entry there are
    inner       the smallest margin on rows where the inner line is measured (read, no jump); 'inner_bound' = that
                row is itself on the saturation value: at least this much; 'model_at_min' = the model's line at that
                row 'agrees' (within LINE_AGREE_M), 'differs' or there is 'none',
    inner_agreed  the same over the rows where the model's line does not differ (NaN without such a row),
    inner_cons  the smallest plausible one: also the rows left out for a jump, by the camera's value, and the model's
                line on the rows where it differs or the camera has no distance (never above inner),
    outer       the margin on the other side at that row, 'outer_bound' = from a saturated line or width: at least,
    lost        the rows of the window that give no inner margin, by reason: state (not sending / braking), unread,
                jump; 'disputed' = measured rows on which the model's line differs.
  drops (a list) receives (curve start row, reason) of every curve at speed that is not an entry."""
  n = len(d['T'])
  v, kmr = _col(d, 'v'), _col(d, 'k_meas')
  k = _sm(kmr, 50)
  lat = _col(d, 'lat') > 0
  cls = (_col(d, 'cb_lvl2') == 2) & (_col(d, 'mdps_active') == 2) & lat & (_col(d, 'lfa_sym') != 2)
  a = np.abs(_col(d, 'tq_s'))
  pr = _col(d, 'pressed') > 0
  busy = _dil((_col(d, 'lb') > 0) | (_col(d, 'rb') > 0) | (_col(d, 'lcs') > 0), 300)
  S = dict(l=_lane_side(d, 'l'), r=_lane_side(d, 'r'))
  W, wsrc = lane_width(d, S['l'], S['r'])
  fall = np.r_[0, np.diff(_sm(a, 5))] < -0.5
  strict = pr | ((a >= 120) & ~fall)
  hof = ~strict & ~pr & ~_hold_hand(d) & (_col(d, 'hod', -1) <= 0) & (a < 60)
  excl = (_col(d, 'cb_esa') != 0) | _dil(np.abs(_col(d, 'a_ego')) > 2.5, 150)
  base = cls & ~excl & np.isfinite(np.asarray(d['k_meas'], float)) & (v > 5)
  rel = (_col(d, 'sf_ctl').astype(np.int64) & STEER_FLAG_LANE_AVOID) > 0
  add = np.abs(_col(d, 'cc_corner_add'))
  x, y, hdg = _gps_track(d)
  out = []

  def drop(s, why):
    if drops is not None:
      drops.append((int(s), why))
  for s, e in _merge_runs(np.abs(k) >= 1e-3, 50, 100):
    sg = int(np.sign(np.median(k[s:e])))
    a0, a1 = max(0, s - 150), min(s + max((e - s) // 2, 100), n - 1)
    if v[s] < 30 or v[a0:a1].min() < 25:
      continue
    I, O = (S['r'], S['l']) if sg > 0 else (S['l'], S['r'])
    # the inner line is there (read; rows around a jump give no margin but do not unmake the entry: lost['jump'])
    valid = base & I['read']
    if valid[a0:a1].mean() < 0.8:
      drop(s, 'state' if base[a0:a1].mean() < 0.8 else 'inner line')
      continue
    meas = base & (I['ok'] | I['far'])
    if not meas[a0:a1].any():
      drop(s, 'inner line')
      continue
    j = a0 + int(np.argmin(np.where(meas[a0:a1], I['dist'][a0:a1], 9.0)))
    hw = slice(max(0, a0 - 200), j + 1)
    if not valid[a0:j + 1].mean() > 0.9:
      drop(s, 'inner line')
      continue
    if not (hof[hw].mean() > 0.8 and not busy[hw].any() and not strict[hw].any()):
      drop(s, 'hand / blinker')
      continue
    if not (wsrc[j] and W[j] <= LANE_W[1] and (wsrc[j] == 4 or W[j] >= LANE_W[0])):
      drop(s, 'width')
      continue
    inner = float(I['dist'][j] - HALF_W)
    w = slice(a0, a1)
    cam = np.where(base[w] & I['read'][w] & ~I['far'][w], I['dist'][w], np.inf)
    mdl = np.where(base[w] & (I['off'][w] | ~I['ok'][w]) & ~I['far'][w] & np.isfinite(I['model'][w]), np.nan_to_num(I['model'][w]), np.inf)
    cons = min(inner, float(min(cam.min(), mdl.min())) - HALF_W)
    agr = np.where(meas[w] & ~I['off'][w], I['dist'][w], np.inf).min() - HALF_W
    if O['ok'][j]:
      outer, ob = float(O['dist'][j] - HALF_W), False
    else:                                                   # from the width (a bound where that is one, or the line is far)
      outer, ob = float(W[j] - I['dist'][j] - HALF_W), bool(wsrc[j] == 4 or O['far'][j])
      if O['far'][j]:
        outer = max(outer, FCAM_SAT_M - HALF_W)
    why = np.where(base[w], I['why'][w], 5)
    pre = slice(max(0, j - 200), j + 1)
    r = dict(s=int(s), j=int(j), t=float(d['T'][j]), sg=sg, v=float(v[j]), inner=inner, outer=outer, x=float(x[s]), y=float(y[s]),
             hdg=float(hdg[s]) if np.isfinite(hdg[s]) else math.nan, release=float(rel[pre].mean()), add=float(add[pre].max()),
             inner_cons=cons, inner_bound=bool(I['far'][j]), outer_bound=ob, w=float(W[j]), w_src=W_SRC[int(wsrc[j])], rows=int(a1 - a0),
             lost=dict(state=int((why == 5).sum()), unread=int((why == 1).sum()), jump=int((why == 2).sum())), disputed=int((why == 3).sum()),
             inner_agreed=float(agr) if np.isfinite(agr) else math.nan,
             model_at_min='differs' if I['off'][j] else 'agrees' if np.isfinite(I['model'][j]) else 'none',
             far_rows=int((base[w] & O['far'][w]).sum()))
    if moves is not None:
      r.update(pre_move=float(np.abs(moves[0][pre]).max()), av_move=float(np.abs(moves[1][pre]).max()))
    out.append(r)
  return out


def match_entries(new, earlier, r_m=MATCH_M, hdg=MATCH_HDG, dv=MATCH_KPH):
  """For every entry of new the entry of each earlier drive at the same place: curve start within r_m, heading within hdg
  deg, the same turn direction, speed within dv km/h; the nearest one per drive, and only where that one has no nearer
  entry in new (two curves of one road close together). Returns [(entry, [(drive, entry)])]."""
  def dist(a, b):
    if b['sg'] != a['sg'] or not abs(b['v'] - a['v']) <= dv or not abs((b['hdg'] - a['hdg'] + 180.0) % 360.0 - 180.0) <= hdg:
      return math.inf                                       # (no heading: NaN fails the test)
    m = math.hypot(b['x'] - a['x'], b['y'] - a['y'])
    return m if m <= r_m else math.inf
  hits = [[] for _ in new]
  for nm, E in earlier.items():
    D = np.array([[dist(a, b) for b in E] for a in new], float).reshape(len(new), len(E))
    for i in range(len(new)):
      if len(E):
        j = int(np.argmin(D[i]))
        if math.isfinite(D[i, j]) and int(np.argmin(D[:, j])) == i:
          hits[i].append((nm, E[j]))
  return list(zip(new, hits, strict=True))


def _mean_ci(x, boot=2000, seed=0):
  x = np.asarray(x, float)
  if not len(x):
    return dict(n=0, mean=math.nan, lo=math.nan, hi=math.nan)
  b = np.random.default_rng(seed).integers(0, len(x), (boot, len(x)))
  m = x[b].mean(1)
  return dict(n=int(len(x)), mean=float(x.mean()), lo=float(np.percentile(m, 2.5)), hi=float(np.percentile(m, 97.5)))


def same_place(new, earlier):
  """The inner margin at the matched entries: per place new - median(earlier) (m, + = farther from the inner line), all
  places, the places where a step moved the bus by 0.3 deg or more, and the places whose earlier median was under
  0.30 m. Choosing places by their earlier margin alone makes any drive look better there, and one drive differs from
  another anyway, so the same numbers are made for every earlier drive against the other earlier drives ('floor')."""
  def rows(E, others):
    out = []
    for a, h in match_entries(E, others):
      if h:
        m = float(np.median([b['inner'] for _, b in h]))
        out.append(dict(a, earlier=m, n=len(h), lo=min(b['inner'] for _, b in h), hi=max(b['inner'] for _, b in h),
                        v_earlier=float(np.median([b['v'] for _, b in h])), diff=a['inner'] - m))
    return out
  sets = dict(all=lambda r: True, moved=lambda r: max(r.get('pre_move', 0.0), r.get('av_move', 0.0)) >= 0.3, inside=lambda r: r['earlier'] < 0.30)
  R = [dict(r, drive=nm) for nm, E in new.items() for r in rows(E, earlier)]
  out = dict(rows=R, entries=sum(len(E) for E in new.values()), entry_sets=(list(new.values()), list(earlier.values())), stats={k: _mean_ci([r['diff'] for r in R if f(r)]) for k, f in sets.items()}, floor={})
  L = {nm: rows(E, {k: x for k, x in earlier.items() if k != nm}) for nm, E in earlier.items()}
  for k in ('all', 'inside'):
    per = {nm: [r['diff'] for r in v if sets[k](r)] for nm, v in L.items()}
    flat = [x for v in per.values() for x in v]
    means = [float(np.mean(v)) for v in per.values() if len(v) >= 3]
    out['floor'][k] = dict(n=len(flat), mean=float(np.mean(flat)) if flat else math.nan, sd=float(np.std(flat)) if flat else math.nan,
                           drive_means=(min(means), max(means)) if means else (math.nan, math.nan), drives=len(means))
  return out


# --- avoidances
SHIFT_PHASES = 12                           # start phases averaged by _lateral_shift
PULL_CM = 2.0                               # shifts under this are within the scatter of that average


def _lateral_shift(k_diff, v_ms, phases=SHIFT_PHASES):
  """The lateral shift (cm, + = right) that an extra command curvature (100 Hz, + = right) makes, closed loop on the
  calibrated simulator (CAL_G1, straight road, nominal model), as report 213 - but averaged over start phases: the
  simulated car weaves a few cm by itself (0.1 deg steps, play), and one run of a small add reads that weave (0.1 deg for
  2.4 s at 98 km/h: -7 to +9 cm, by the start alone; the mean 4 cm). Returns (mean curve, the runs' sd at its peak)."""
  p = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'roadsim_cal')
  if p not in sys.path:
    sys.path.append(p)
  import cal
  import roadsim_cal as rs
  P = rs.params(**cal.PRESETS['CAL_G1'])
  dly, m, Y = int(round(0.33 / rs.DT)), len(k_diff), []
  n = int((30.0 + 1.7 * phases) / rs.DT) + m + dly + 100
  base = dict(name='cl', v=np.full(n, v_ms), k_road=np.zeros(n), d=np.zeros(n))
  e0 = rs.simulate(base, P=P, ens='nominal', drive='none', noise=False)['e']
  for i in range(phases):
    pre = int((30.0 + 1.7 * i) / rs.DT)
    x = np.zeros(n)
    x[pre + dly:pre + dly + m] = k_diff
    Y.append((rs.simulate(dict(base, d=x), P=P, ens='nominal', drive='none', noise=False)['e'] - e0)[pre:pre + m] * 100.0)
  y = np.mean(Y, axis=0)
  return y, float(np.std([q[np.argmax(np.abs(y))] for q in Y]))


def avoidances(d, moves):
  """The parts of the Phase 83 release (sf_ctl bit 15) that openpilot drove alone: steering on, 30 km/h and above, no hand
  in the second before (the EPS flag, or 120 Nm for 3 rows - a road shock is not one), no blinker / lane change in the
  3 s before; gaps up to 0.3 s merged, 0.3 s and longer. (Report 211-7 dropped a whole episode for a hand or a blinker at
  any time in it.) Straight = |k| < 5e-4 from 2 s before and 40 km/h and above, else in a curve. Each with the largest
  add, the lateral shift it makes up to 3 s after or to the next hand (_lateral_shift) and, on a straight, how much of it
  points against the car's own move away from its place (factory camera); in a curve 'outward' / 'inward' are the
  largest shifts to the outside and to the inside of it. Returns (rows, release episodes of any kind)."""
  from opendbc.car.hyundai.interface import CarInterface
  from opendbc.car.vehicle_model import VehicleModel
  n = len(d['T'])
  rel = (_col(d, 'sf_ctl').astype(np.int64) & STEER_FLAG_LANE_AVOID) > 0
  v, k, lat = _col(d, 'v'), _sm(_col(d, 'k_meas'), 50), _col(d, 'lat') > 0
  hand = _col(d, 'pressed') > 0
  for s, e in _runs(np.abs(_col(d, 'tq_s')) >= 120):
    if e - s >= 3:
      hand[s:e] = True
  bad = ~lat | (v < 30) | _prior(hand, 100) | _prior((_col(d, 'lb') > 0) | (_col(d, 'rb') > 0) | (_col(d, 'lcs') > 0), 300)
  stop = ~lat | hand
  fL, fR = _col(d, 'fcam_l'), _col(d, 'fcam_r')
  pos = (fL + fR) / 2.0                                     # + = the car is LEFT of the lane centre
  # (a line the camera does not read is 0.0 in the archive: half a lane of false move if such a row were used)
  fok = (_col(d, 'fcam_ql') >= 2) & (_col(d, 'fcam_qr') >= 2) & (fR - fL >= 2.5) & (fR - fL <= 4.3)
  # Phase 192: a line on the saturation value does not move with the car, so the mean of the two shows half the move.
  # Such rows are read from the other line alone (its change is the car's move as long as the lane keeps its width).
  satL, satR = np.abs(fL) >= FCAM_SAT_M - FCAM_LSB_M / 2, np.abs(fR) >= FCAM_SAT_M - FCAM_LSB_M / 2
  av = np.where(_sending(d), moves[1], 0.0)
  vm, ev = None, []
  for s, e in _merge_runs(rel & ~bad, 30, 30):
    a0 = max(0, s - 200)
    w = np.flatnonzero(bad[a0:s])
    a0 += int(w[-1]) + 1 if len(w) else 0
    b = min(n, e + 300)
    w = np.flatnonzero(stop[e:b])
    b = e + int(w[0]) if len(w) else b
    straight = bool(np.abs(k[a0:e]).max() < 5e-4 and v[a0:e].min() >= 40)
    r = dict(t=float(d['T'][s]), dur=(e - s) / 100.0, v=float(v[s:e].mean()), straight=straight, add=float(av[s:b][np.argmax(np.abs(av[s:b]))]),
             add_s=float((av[s:b] != 0).sum()) / 100.0, shift=0.0, sd=0.0, against=0.0, against_5cm_s=0.0, outward=0.0, inward=0.0, moved=math.nan)
    g = np.flatnonzero(fok[a0:e]) + a0
    if fok[a0:e].mean() > 0.8 and (g >= s).any():
      one = None if not (satL[g].any() or satR[g].any()) else fR if not satR[g].any() else fL if not satL[g].any() else False
      if one is not False:                                  # (both lines saturated at some time: no move to read)
        q = pos if one is None else one
        disp = -(q[g[g >= s]] - q[g[0]])                    # + = the car moved right
        r['moved'] = float(disp[np.argmax(np.abs(disp))] * 100.0)
        r['moved_by'] = 'both lines' if one is None else 'right line' if one is fR else 'left line'
    if r['add'] != 0.0:
      if vm is None:
        vm = VehicleModel(CarInterface.get_non_essential_params('HYUNDAI_IONIQ_6_N'))
      f = np.array([vm.calc_curvature(1.0, max(float(x) / 3.6, 1.0), 0.0) for x in v[a0:b]])
      yy, r['sd'] = _lateral_shift(-f * np.radians(av[a0:b]), max(r['v'], 1.0) / 3.6)   # (a bus angle + = left, a curvature + = right)
      r['shift'] = float(yy[np.argmax(np.abs(yy))])         # + = right
      if not straight:                                      # each row by the side of its own curve (an S has both)
        o = np.where(np.abs(k[a0:b]) >= 5e-4, -np.sign(k[a0:b]) * yy, 0.0)
        r['outward'], r['inward'] = abs(float(max(o.max(), 0.0))), abs(float(min(o.min(), 0.0)))
      elif abs(np.nan_to_num(r['moved'])) > 3.0 and r['shift'] * r['moved'] < 0:   # (else the add went with the car's move)
        ag = -np.sign(r['moved']) * yy                      # back toward the place the car left
        r['against'], r['against_5cm_s'] = float(max(ag.max(), 0.0)), float((ag >= 5.0).sum()) / 100.0
    ev.append(r)
  return ev, len(_merge_runs(rel & lat, 30, 30))


def inner_margin_shares(d):
  """The withheld share published while the Phase 83 release is OFF (cc_avoid_wh non-zero, sf_ctl bit 15 clear): the
  inner-margin share of Phase 189 and the curve share of Phase 186 by themselves. avoidances() opens its episodes on
  bit 15 only and does not see these. Episodes as there (steering on, 30 km/h and above, no hand in the second before,
  no blinker / lane change in the 3 s before; gaps up to 0.3 s merged, 0.3 s and longer), each with its largest share,
  the side of the curve it points to and whether the bus carried an add (mdpsZeroFlags bit 3). Returns dict(rows = such
  rows of the drive, on_bus_rows, ev = the episodes, has_field)."""
  wh = _col(d, 'cc_avoid_wh')
  rel = (_col(d, 'sf_ctl').astype(np.int64) & STEER_FLAG_LANE_AVOID) > 0
  v, k, lat = _col(d, 'v'), _sm(_col(d, 'k_meas'), 50), _col(d, 'lat') > 0
  hand = _col(d, 'pressed') > 0
  for s, e in _runs(np.abs(_col(d, 'tq_s')) >= 120):
    if e - s >= 3:
      hand[s:e] = True
  bad = ~lat | (v < 30) | _prior(hand, 100) | _prior((_col(d, 'lb') > 0) | (_col(d, 'rb') > 0) | (_col(d, 'lcs') > 0), 300)
  on = (np.abs(wh) >= 0.05) & ~rel
  bus = (step_flags(d) & MZF_AVOID) > 0
  ev = []
  for s, e in _merge_runs(on & ~bad, 30, 30):
    i = s + int(np.argmax(np.abs(wh[s:e])))
    km = float(np.median(k[s:e]))
    # (wh + = left, k + = a right turn: a share to the left in a right turn points to the outside of the curve)
    side = 'straight' if abs(km) < 5e-4 else 'outward' if wh[i] * km > 0 else 'inward'
    ev.append(dict(t=float(d['T'][s]), dur=(e - s) / 100.0, v=float(v[s:e].mean()), share=float(wh[i]), side=side, on_bus=float(bus[s:e].mean())))
  return dict(rows=int((on & lat).sum()), on_bus_rows=int((on & lat & bus).sum()), ev=ev, has_field='cc_avoid_wh' in d)


def _held(x, n):
  """Rows on which x is set and was set on each of the n rows before."""
  out = np.asarray(x, bool).copy()
  for i in range(1, n + 1):
    out[i:] &= np.asarray(x, bool)[:-i]
    out[:i] = False
  return out


def share_parts(d):
  """Phase 198 (archive v23): the lane share by part and what reached the bus, on rows whose 0x110 went out active.
  Published = cc_avoid_wh and its parts cc_share_wh (Phases 183 / 186) / cc_share_in (Phase 189); on the bus =
  sp_share_bus (the car controller's add alone, on the rows of the steps it describes); requested of the car = the sum
  on its 0.1 deg grid inside +-AVOID_MAX_DEG. Returns dict(has_field; s = seconds with a request of 0.1 deg or more;
  parts = {name: (seconds at 0.05 deg or more, mean |deg| over them)}; bus_s; ratio = the bus's share along the request
  over the request (sums over the request rows); short_s = seconds of them with less on the bus than requested;
  lost = {car reason: seconds of short_s with its bit}; lost_deg_s = {car reason: deg x s missing on those rows};
  unusable_s = seconds of steering rows with controlsd's 'unusable' bit (blinker / lane change / press / dropout /
  unreadable: it is set before the curve is judged, so these rows are not counted as in a curve or not); inner_s =
  seconds of the other steering rows in a curve; inner = {controlsd reason: seconds of inner_s with its bit}; pto_s =
  seconds with the pre-turn removal on the bus; has_bs = the archive has bsl / bsr; bs_s = seconds with a blind spot
  occupied; bs_wh_rows / bs_in_rows = rows on which the withheld / the inner part (0.05 deg or more, + = left) points to
  a side whose blind spot has been occupied for BS_ROWS rows (Phase 198 publishes neither part there; a build before it
  published the withheld part, and the inner part ran out with a time constant of 0.2 s: 0.05 deg or more for up to
  about 0.9 s)). Rows may carry several reasons, but controlsd
  stops at the first of: not in a curve, blind spot, a lane-line or speed weight of 0 - a 'blind spot' row says nothing
  about speed or lane (the bit is also set while the blind-spot weight of the inner part is below 1: the second after
  the flag). An archive without the
  columns, or of a build without the fields (all of them 0 on every row): has_field False and nothing else."""
  if not any(_col(d, k).any() for k in SHARE_COLS):
    return dict(has_field=False)
  lag = lambda x: np.r_[x[FLAG_LAG:], np.zeros(min(FLAG_LAG, len(x)), x.dtype)]  # noqa: E731
  pub, bus = _col(d, 'cc_avoid_wh'), lag(_col(d, 'sp_share_bus'))
  flags, why = lag(_col(d, 'sp_share_flags').astype(np.int64)), _col(d, 'cc_share_why').astype(np.int64)
  on = _sending(d)
  req = np.round(np.clip(pub, -AVOID_MAX_DEG, AVOID_MAX_DEG) * 10) / 10
  act = on & (np.abs(req) >= 0.1)
  along = bus * np.sign(req)
  miss = np.abs(req) - np.clip(along, 0.0, None)
  short = act & (miss > 0.05)
  parts = {}
  for name, col in (('sum', pub), ('withheld (183 / 186)', _col(d, 'cc_share_wh')), ('inner margin (189)', _col(d, 'cc_share_in'))):
    m = on & (np.abs(col) >= 0.05)
    parts[name] = (m.sum() / 100.0, float(np.abs(col[m]).mean()) if m.any() else 0.0)
  steer = on & (_col(d, 'lat') > 0)
  curve = steer & ((why & (LIS_UNUSABLE | LIS_NO_CURVE)) == 0)
  bs = [_held(_col(d, k) > 0, BS_ROWS) for k in ('bsl', 'bsr')]
  toward = lambda col: on & (((col >= 0.05) & bs[0]) | ((col <= -0.05) & bs[1]))  # noqa: E731
  return dict(has_field=True, s=act.sum() / 100.0, parts=parts, bus_s=(on & (bus != 0)).sum() / 100.0,
              bus_mean=float(np.abs(bus[act]).mean()) if act.any() else 0.0, req_mean=float(np.abs(req[act]).mean()) if act.any() else 0.0,
              ratio=float(along[act].sum() / np.abs(req[act]).sum()) if act.any() else math.nan, short_s=short.sum() / 100.0,
              lost={n: (short & ((flags >> i & 1) > 0)).sum() / 100.0 for i, n in enumerate(LSB_NAMES)},
              lost_deg_s={n: float(miss[short & ((flags >> i & 1) > 0)].sum()) / 100.0 for i, n in enumerate(LSB_NAMES)},
              no_reason_s=(short & ((flags & ((1 << len(LSB_NAMES)) - 1)) == 0)).sum() / 100.0,
              unusable_s=(steer & ((why & LIS_UNUSABLE) > 0)).sum() / 100.0,
              inner_s=curve.sum() / 100.0, inner={n: (curve & ((why >> i & 1) > 0)).sum() / 100.0 for i, n in enumerate(LIS_NAMES)},
              pto_s=(on & (lag(_col(d, 'sp_pto_bus')) != 0)).sum() / 100.0,
              has_bs='bsl' in d and 'bsr' in d, bs_s=(on & ((_col(d, 'bsl') > 0) | (_col(d, 'bsr') > 0))).sum() / 100.0,
              bs_wh_rows=int(toward(_col(d, 'cc_share_wh')).sum()), bs_in_rows=int(toward(_col(d, 'cc_share_in')).sum()))


def print_share_parts(h):
  if h is None:
    return
  if not h.get('has_field'):
    print('    the lane share by part (Phase 198): all six columns are 0 on every row (a build without the laneShare* fields, or an archive '
          'older than route_extract v23)')
    return
  print(f"    the lane share by part (Phase 198), rows sending: requested 0.1 deg or more for {h['s']:.1f} s, on the bus for {h['bus_s']:.1f} s "
        f"(pre-turn removal on the bus {h['pto_s']:.1f} s)")
  print('      part                     seconds   mean |deg|')
  for n, (sec, deg) in h['parts'].items():
    print(f"      {n:<24s} {sec:7.1f}   {deg:6.2f}")
  print(f"      on the bus while requested: mean {h['bus_mean']:.2f} of {h['req_mean']:.2f} deg, ratio {h['ratio']:.2f}; "
        f"less than requested for {h['short_s']:.1f} s")
  print('      car reason (rows may carry several)   seconds   deg x s missing')
  for n in LSB_NAMES:
    if h['lost'][n]:
      print(f"      {n:<36s} {h['lost'][n]:7.1f}   {h['lost_deg_s'][n]:7.2f}")
  if h['no_reason_s']:
    print(f"      {'(no reason bit)':<36s} {h['no_reason_s']:7.1f}")
  print(f"      inner share: unusable for {h['unusable_s']:.1f} s (blinker / lane change / press / dropout / unreadable; the curve is not judged there), "
        f"{h['inner_s']:.1f} s of the rest in a curve - seconds by reason it is 0 or reduced (a blind spot is named alone, before speed and lane): "
        + ', '.join(f"{n} {v:.1f}" for n, v in h['inner'].items() if v))
  if h['has_bs']:
    print(f"      blind spot occupied for {h['bs_s']:.1f} s; a part of 0.05 deg or more pointing to the occupied side: withheld {h['bs_wh_rows']} "
          f"rows, inner margin {h['bs_in_rows']} rows (Phase 198: neither; a build before it published the withheld part, and the inner "
          "part ran out with a time constant of 0.2 s: 0.05 deg or more for up to about 0.9 s)")


def p182_drive(d, res=None):
  mv = bus_moves(d, res)
  out = dict(commit=str(d.get('commit', '')), version=int(d['version']) if 'version' in d else 0, has_field='cc_avoid_wh' in d,
             shares=step_shares(d, res), cuts=gain_cuts(d, res), blocked=blocked(d), entries=corner_entries(d, mv), avoid=avoidances(d, mv),
             curves=curves_driven(d), inner_share=inner_margin_shares(d), share_parts=share_parts(d),
             wh_rows=int((np.abs(_col(d, 'cc_avoid_wh')) >= 0.05).sum()),
             lacks=[k for k in ('tx_reject', 'mz_flags', 'sf_ctl', 'cc_corner_add', 'fcam_l', 'gps_lat') if k not in d])
  if res is not None:
    out['ledger'] = p182_ledger(res, d)
    i = [str(x) for x in res['names']].index('head')
    F, m = step_flags(d)[res['idx']], MZF_PRETURN | MZF_AVOID
    on = _sending(d)[res['idx']] & (res['act'][i] > 0)
    out['bits_agree'] = float(np.mean((F[on] & m) == (res['mf'][i][on] & m))) if on.any() else math.nan
    out['controller'] = str(res.get('controller', ''))
  return out


def _pct(x):
  return f"{100 * x:.2f} %"


def print_p182(name, s):
  h, c, b = s['shares'], s['cuts'], s['blocked']
  print(f"{name}: commit {s['commit']}, archive v{s['version']}, sending {h['sending_min']:.1f} min, of it quiet (no 60 Nm for 1.5 s) {h['quiet_min']:.1f} min")
  if not s['has_field']:
    print('  NOTE: no cc_avoid_wh column - extract the drive again with route_extract v20 (the avoidance add cannot be fed or sized)')
  if s['lacks']:
    print(f"  NOTE: the archive has no {', '.join(s['lacks'])}: what is read from there shows as 0 below and is NOT a measurement")
  if not h['sending_min']:
    print(f"  openpilot sent no active 0x110 on this drive ({b['hours'] * 60:.1f} min with steering on): nothing to check, lines 1 - 6 have no data")
    return
  if not h['bits_seen'] & (MZF_PRETURN | MZF_AVOID) and s['wh_rows']:
    print(f"  WARNING: controlsd published a withheld share on {s['wh_rows']} rows (so this is a build with the steps) and no step ever moved the angle: "
          'the wiring or a switch, see the share of quiet frames in 1')
  elif not h['bits_seen'] & (MZF_PRETURN | MZF_AVOID):
    print('  NOTE: neither step was ever on (mdpsZeroFlags bits 2 / 3): a build before Phase 182, or its switches are off. What the replay adds below is '
          'what this tree would have done on the drive, not what the car did')
  print(' 1. steps on (share of the sending frames)')
  for key, lab, fld in (('pre', 'pre-turn removal (182, bit 2)', 'pre-turn add'), ('avoid', 'avoidance add (183, bit 3)', 'withheld share')):
    x = h[key]
    z = x['size']
    print(f"    {lab:31s} {_pct(x['share']):>8s} {x['frames']:6d} frames, {x['onsets']} times"
          + (f"; |{fld}| median {z['median']:.2f}, p90 {z['p90']:.2f}, max {z['max']:.2f} deg" if z['n'] else '')
          + (f"; acted on {100 * x['done']:.1f} % of the {x['todo']} quiet frames with 0.15 deg or more to do" if x['todo'] else '; no quiet frame had anything to do'))
  if 'lift' in h:
    print(f"    fast climb back (184, replay)   {_pct(h['lift']['share']):>8s} {h['lift']['frames']:6d} frames, {h['lift']['onsets']} times (it has no bit in the log)")
  else:
    print('    fast climb back (184): no bit in the log, needs the replay')
  print(' 2. message gain lowered by the two angle steps')

  def cuts(ev, lab):
    if not ev:
      print(f'    {lab}: none')
      return
    du = np.array([x['dur'] for x in ev])
    print(f"    {lab}: {len(ev)} times ({len(ev) / c['hours'] if c['hours'] else math.nan:.1f} per hour of steering), length median {np.median(du):.2f} s, p90 "
          f"{np.percentile(du, 90):.2f} s, max {du.max():.2f} s; a held hand came with {sum(x['hand'] for x in ev)} of them "
          f"({sum(x['hand'] and not x['hand_before'] for x in ev)} newly), {sum(not x['hand'] for x in ev)} without one (road shock)")
    for x in sorted(ev, key=lambda x: -(x['depth'] if math.isfinite(x['depth']) else x['dur']))[:6]:
      print(f"      T {x['t']:7.1f} {x['v']:3.0f} km/h {x['dur']:.2f} s" + (f", gain down by up to {x['depth']:.2f}" if math.isfinite(x['depth']) else '')
            + f", max {x['tq']:.0f} Nm, {'hand' if x['hand'] else 'no hand'}{' (already there)' if x['hand'] and x['hand_before'] else ''}")
  cuts(c['log'], f"log, bit 1 with bit 2 / 3 ({c['log_frames']} frames; upper bound, bit 1 also marks the zero-offset shift yielding)")
  if 'rep' in c:
    cuts(c['rep'], f"replay, these steps' own cut ({c['rep_frames']} frames, {c['marked_and_cut']} of them marked in the log)")
  print(' 3. blocked frames: no data (no tx_reject column)' if 'tx_reject' in s['lacks'] else
        f" 3. blocked frames (rejected echo) while steering: {b['frames']} in {len(b['events'])} events, {b['hours'] * 60:.1f} min of steering"
        f" ({len(b['events']) / b['hours'] if b['hours'] else math.nan:.1f} events per hour); {b['off_frames']} more at the start of the drive or with steering off")
  for x in b['events'][:12]:
    print(f"      T {x['t']:7.1f} {x['v']:3.0f} km/h {x['frames']} frames, max {x['tq']:.0f} Nm, steps on around it: "
          f"{' + '.join(n for n, m in (('182', MZF_PRETURN), ('183', MZF_AVOID)) if x['steps'] & m) or 'none'}{', first second of steering' if x['first_second'] else ''}")
  if 'ledger' in s:
    g = s['ledger']
    print(f" 4. strict hand frames, replay with the logged inputs, shipped against the three steps off: {g['strict']} frames with steering on, message differs on {g['differ']}"
          + ('' if g['strict'] else ' - no hand on this drive, nothing was tested'))
    for wn in ('SAS', 'S2'):
      q = g[wn]
      if not q['frames']:
        print(f'    force on {wn}: no data')
        continue
      print(f"    force on {wn} ({q['frames']} frames): gain above {q['gain_gt']} (max +{q['max_gain']:.3f}), gain x |bus - wheel| above {q['force_gt']} (max +{q['max_force']:.3f})"
            + (f"; one sends and the other does not on {g['act_diff']}" if wn == 'SAS' else ''))
    for x in g['top']:
      print(f"      T {x['t']:7.1f} {x['v']:3.0f} km/h {x['tq']:.0f} Nm: gain {x['gain']:.3f} / off {x['gain_off']:.3f}, force {x['force']:.3f} / off {x['force_off']:.3f}")
    if not g.get('sent'):
      print('    no frame to compare with the 0x110 really sent' + ('' if 'reproduced' in g else ' (an archive before route_extract v19)'))
    else:
      print(f"    the replay sends exactly what the car sent on {100 * g['reproduced']:.1f} % of {g['sent']} frames (strict: {100 * g['strict_reproduced']:.1f} % of "
            f"{g['strict_sent']}); of the {g['odd']} strict frames it does not reproduce, the message really sent is above the build without the steps on "
            f"{g['odd_over']} (max gain +{g['odd_max_gain']:.3f}, force +{g['odd_max_force']:.3f}): replay error or a real excess, not told apart here")
    print(f"    bits 2 / 3 of the replay equal the logged ones on {100 * s['bits_agree']:.2f} % of the sending frames" if math.isfinite(s['bits_agree'])
          else '    bits 2 / 3: no frame to compare')
  else:
    print(' 4. strict hand frames: needs the replay')
  print(f" 5. corner entries without a hand: {len(s['entries'])} of {s['curves'][0]} curves begun with steering on at 30 km/h or above ({s['curves'][1]} with both camera "
        f"lines at the start){', ' + str(sum(not math.isfinite(x['hdg']) for x in s['entries'])) + ' without a GPS heading (cannot be matched)' if any(not math.isfinite(x['hdg']) for x in s['entries']) else ''}"
        + ('; compared with the earlier drives below' if s['entries'] else ': nothing to compare'))
  E = s['entries']
  if E:
    lost = {k: sum(x['lost'][k] for x in E) for k in ('state', 'unread', 'jump')}
    src = {k: sum(x['w_src'] == k for x in E) for k in W_SRC[1:]}
    gap = [x for x in E if x['inner'] - x['inner_cons'] > 0.03]
    print(f"    inner line judged by itself (a far line on the camera's {FCAM_SAT_M:.3f} m limit is 'at least that far'): width at the closest row from "
          + ', '.join(f"{k} {n}" for k, n in src.items() if n) + f"; {sum(x['far_rows'] > 0 for x in E)} entries had rows with the far line on the limit "
          f"(dropped or read too wide before Phase 192)")
    print(f"    rows of the entry windows without an inner margin: {sum(lost.values())} of {sum(x['rows'] for x in E)} (not sending / braking {lost['state']}, line not read "
          f"{lost['unread']}, jump {lost['jump']}); measured with the model's line over {LINE_AGREE_M * 100:.0f} cm away: {sum(x['disputed'] for x in E)} rows, at the closest row "
          f"of {sum(x['model_at_min'] == 'differs' for x in E)} entries (no model line there: {sum(x['model_at_min'] == 'none' for x in E)}); the smallest plausible margin is "
          f"more than 3 cm under the reported one in {len(gap)} entries" + (f", {sum(x['inner_bound'] for x in E)} entries are a bound (inner line on the limit)" if any(x['inner_bound'] for x in E) else ''))
    for x in sorted(gap, key=lambda x: x['inner_cons'] - x['inner'])[:5]:
      print(f"      T {x['t']:7.1f} {x['v']:3.0f} km/h: inner {x['inner'] * 100:.0f} cm, smallest plausible {x['inner_cons'] * 100:.0f} cm (lost rows {x['lost']}, disputed {x['disputed']})")
  ev, total = s['avoid']
  st, cu = [x for x in ev if x['straight']], [x for x in ev if not x['straight']]
  wi, wc = [x for x in st if x['add'] != 0.0], [x for x in cu if x['add'] != 0.0]
  pb = [x for x in wi if x['against'] >= PULL_CM]
  print(f" 6. avoidances (the release acting): {total} episodes; driven without a hand or blinker: straight {len(st)}, in a curve {len(cu)}")
  print(f"    straight: add on the bus in {len(wi)}" + (f", pulled the car back by {PULL_CM:.0f} cm or more in {len(pb)}" if wi else ': no pull back to measure')
        + (f" (mean {np.mean([x['against'] for x in pb]):.1f}, max {max(x['against'] for x in pb):.1f} cm; 5 cm or more in {sum(x['against'] >= 5 for x in pb)}, "
           f"10 cm or more in {sum(x['against'] >= 10 for x in pb)})" if pb else '')
        + (f"; {sum(not abs(x['moved']) > 3.0 for x in wi)} without a move of its own over 3 cm (no side to judge)" if wi else ''))
  for x in sorted(wi, key=lambda x: -x['against'])[:10]:
    print(f"      T {x['t']:7.1f} {x['v']:3.0f} km/h {x['dur']:.1f} s, car moved " + (f"{abs(x['moved']):.0f} cm {'right' if x['moved'] > 0 else 'left'}" if math.isfinite(x['moved']) else '(no lines)')
          + f", add up to {x['add']:+.1f} deg for {x['add_s']:.1f} s, pull back {x['against']:.1f} cm (+-{x['sd']:.0f} from run to run; {x['against_5cm_s']:.1f} s at 5 cm or more)")
  if wc:
    print(f"    in a curve: add on the bus in {len(wc)}; shift outward by {PULL_CM:.0f} cm or more (the plan's corner cut held back, wanted) in {sum(x['outward'] >= max(PULL_CM, x['inward']) for x in wc)}, "
          f"inward in {sum(x['inward'] >= PULL_CM and x['inward'] > x['outward'] for x in wc)}")
    for x in sorted(wc, key=lambda x: -abs(x['shift']))[:10]:
      print(f"      T {x['t']:7.1f} {x['v']:3.0f} km/h {x['dur']:.1f} s, add up to {x['add']:+.1f} deg for {x['add_s']:.1f} s, shift outward {x['outward']:.1f} / inward {x['inward']:.1f} cm (+-{x['sd']:.0f})")


  h = s.get('inner_share')
  if h is not None:
    ev = h['ev']
    if not h['has_field']:
      print('    shares outside the release (Phases 186 / 189): not counted, the archive has no cc_avoid_wh')
    else:
      print(f"    NOT in the episodes above (they open on steerFlags bit 15 only): a withheld share published with the release off (Phases 186 / 189) on {h['rows']} rows, "
            f"{h['on_bus_rows']} of them with the add on the bus; without a hand or blinker {len(ev)} episodes"
            + (f" (outward {sum(x['side'] == 'outward' for x in ev)}, inward {sum(x['side'] == 'inward' for x in ev)}, straight {sum(x['side'] == 'straight' for x in ev)}; "
               f"|share| median {np.median([abs(x['share']) for x in ev]):.2f}, max {max(abs(x['share']) for x in ev):.2f} deg; add on the bus in {sum(x['on_bus'] > 0 for x in ev)})" if ev else ''))
  print_share_parts(s.get('share_parts'))


def print_p182_earlier(new, earlier, place):
  """The two comparisons with the earlier drives: blocked frames and the inner margin at the same corner entries."""
  print(f"\nagainst {len(earlier)} earlier drives")
  if not earlier:
    print(' none left to compare with')
    return
  he, ne = sum(b['hours'] for b in earlier.values()), sum(len(b['events']) for b in earlier.values())
  hn, nn = sum(s['blocked']['hours'] for s in new.values()), sum(len(s['blocked']['events']) for s in new.values())
  if he and hn:
    print(f" 3. blocked-frame events while steering: these drives {nn} in {hn:.2f} h ({nn / hn:.2f} per hour), earlier {ne} in {he:.2f} h ({ne / he:.2f} per hour; at most "
          f"{max(len(b['events']) for b in earlier.values())} in a drive); chance of {nn} or more at an unchanged rate {rate_tail(nn, hn, ne, he):.2f}")
  else:
    print(f" 3. blocked-frame events: no data ({hn:.2f} h of steering on these drives, {he:.2f} h on the earlier ones)")
  R, S = place['rows'], place['stats']
  en, eo = [np.array([x['inner'] for E in A for x in E]) for A in place['entry_sets']]
  if len(en) and len(eo):
    print(' 5. smallest inner margin of the corner entries, wherever they are: '
          + ', '.join(f"under {m:.2f} m {int((en < m).sum())} of {len(en)} ({100 * np.mean(en < m):.0f} %; earlier {int((eo < m).sum())} of {len(eo)}, {100 * np.mean(eo < m):.0f} %)" for m in (0.30, 0.20, 0.10)))
  print(f"    at the same entries (curve start within {MATCH_M:.0f} m, heading within {MATCH_HDG:.0f} deg, same turn, speed within {MATCH_KPH:.0f} km/h): "
        f"{len(R)} of {place['entries']} entries have a match")
  for r in sorted(R, key=lambda r: r['earlier']):
    print(f"      {r['drive']} T {r['t']:7.1f} {r['v']:3.0f} km/h {'R' if r['sg'] > 0 else 'L'}: inner {r['inner']:+.2f} m, earlier median {r['earlier']:+.2f} ({r['lo']:+.2f} to "
          f"{r['hi']:+.2f}, {r['n']} drives, {r['v_earlier']:.0f} km/h): {100 * r['diff']:+.0f} cm; pre-turn {r['add']:.2f} deg, steps moved the bus {r.get('pre_move', 0.0):.1f} / {r.get('av_move', 0.0):.1f} deg")
  for k, lab in (('all', 'all matched places'), ('moved', 'places where a step moved the bus by 0.3 deg or more'), ('inside', 'places with an earlier margin under 0.30 m')):
    q = S[k]
    f = place['floor'].get(k)
    ci = f" (95 % {100 * q['lo']:+.1f} to {100 * q['hi']:+.1f})" if q['n'] >= CI_MIN_N else f' (under {CI_MIN_N} places: no interval)'
    print(f"    {lab}: {q['n']}" + (f", mean {100 * q['mean']:+.1f} cm" + ci if q['n'] else ', nothing to compare')
          + (f"; an earlier drive against the others: mean {100 * f['mean']:+.1f}, single place sd {100 * f['sd']:.1f} cm (n {f['n']})" if f and f['n'] else '')
          + (f", drive means {100 * f['drive_means'][0]:+.1f} to {100 * f['drive_means'][1]:+.1f} cm ({f['drives']} drives)" if f and f['drives'] else ''))


def _drive_id(d, n=2000):
  """The first rows of a drive (log times in ns, speed, torque, wheel, a camera line): equal in two archives of the same
  drive, whatever their version, and in one of its first segments."""
  return b''.join(np.round(np.nan_to_num(np.asarray(d[k][:n], float)), 6).tobytes() for k in ('T', 'v', 'tq_s', 'ang', 'fcam_l'))


def p182(archives, earlier=(), replay=None, no_replay=False, save=None, slip=None, name=os.path.basename):
  """The check of the build with Phases 182-184 (see the module doc). Returns the numbers."""
  new, seen = {}, {}
  full = name

  def name(p, D=new):                                       # two archives whose short names are the same must not replace each other
    return full(p) if full(p) not in D else os.path.basename(p) if os.path.basename(p) not in D else str(p)
  for i, p in enumerate(archives):
    d = _load_cols(p)
    key = _drive_id(d)
    if key in seen:
      raise SystemExit(f'{p} and {seen[key]} are the same drive')
    seen[key] = p
    res = None
    if replay is not None:
      res = _load(replay[i])
      if len(res['idx']) == 0 or res['idx'][-1] >= len(d['T']) or (np.abs(np.nan_to_num(res['wheel']) - np.nan_to_num(d['ang'][res['idx']])) > 0.01).any():
        raise SystemExit(f'{replay[i]} is not a replay of {p}')
    elif not no_replay:
      res = run_replay(p, ('head', P182_OFF), ref='off', slip=slip)
      if save:
        os.makedirs(save, exist_ok=True)
        np.savez_compressed(os.path.join(save, 'p182_' + os.path.basename(p)), **res)
    nm = name(p)
    new[nm] = p182_drive(d, res)
    print_p182(nm, new[nm])
  out = dict(drives=new)
  if earlier:
    old, left_out, stepped = {}, [], []
    for p in earlier:
      d = _load_cols(p)
      key = _drive_id(d)                                    # (a second or a cut archive of a drive would be its own earlier drive)
      if key in seen:
        left_out.append(f'{os.path.basename(p)} = {os.path.basename(seen[key])}')
        continue
      seen[key] = p
      if (step_flags(d) & (MZF_PRETURN | MZF_AVOID)).any():
        stepped.append(os.path.basename(p))
      old[name(p, old)] = (blocked(d), corner_entries(d))
    if left_out:
      print(f"\nleft out of the earlier drives (the same drive again): {', '.join(left_out)}")
    if stepped:
      print(f"\nNOTE: the steps were on in {', '.join(stepped)}: not a drive before the build, the comparison below is diluted")
    out['earlier_blocked'] = {k: v[0] for k, v in old.items()}
    out['place'] = same_place({k: s['entries'] for k, s in new.items()}, {k: v[1] for k, v in old.items()})
    print_p182_earlier(new, out['earlier_blocked'], out['place'])
  else:
    print('\nno --earlier drives: no comparison of the blocked frames and of the inner margin at the same corners')
  return out


# ------------------------------------------------------------------ Phase 205: the tables of the root-cause analysis of 12-23
HAND_PRESS = 1 << 1                         # carStateSP.handFlags: the controller's own press (column hand_flags)
STRICT_NM = 120.0                           # raw column torque of a strict frame
OPP_NM, OPP_GAIN, OPP_DEG, OPP_ROWS = 100.0, 0.5, 0.5, 50   # an opposed-hand run: 10-row mean torque, gain, bus beyond the wheel, rows
ONSET_KPH, ONSET_GAP = 20.0, 200            # press onsets from this speed; onsets this close are one
CALM_KPH, CALM_ROWS, CALM_HOP = 80.0, 400, 100   # straight calm: speed, window (4 s) and hop
CALM_DEG, CALM_DEG_S = 1.0, 1.0             # ... the slow bus angle and its rate stay under these
CALM_BANDS = ((1.0, 2.0), (2.0, 5.0), (1.0, 5.0))
CALM_SIGNALS = ('request', 'bus', 'MDPS angle', 'SAS', 'model')
MODEL_DEG_PER_K = 3400.0                    # table unit of the model's action: deg of wheel per 1/m at these speeds (fixed scale)
CUT_DROP, CUT_WIN, CUT_QUIET, CUT_SKIP, CUT_KPH = 0.25, 3, 50, 3, 15.0   # a hands-off gain cut (see handsoff_cuts)
CUT_NM = (60.0, 90.0)                       # ... its quiet half second: the strict and the relaxed torque level
GAIN_STAGES = (('own', 'sp_gain_own', "the controller's own (before the post-steps)"), ('shift', 'sp_gain_shift', 'zero-offset / catch-up step'),
               ('last', 'sp_gain_last', 'between the shift and the two last steps'), ('sent', 'sp_gain_sent', 'the two last steps'))
GC_NAMES = ('last step: across a wheel sensor', "last step: on a sensor's count", 'last step: force ratio', 'lane share', 'Phase 107 / 120 ratio',
            'zero-offset step', 'catch-up step', 'fast-return aftermath', 'Phase 184 lift', 'last step holds', 'freeze on', 'engage taper',
            'taper tail', 'Phase 172 passive', 'Phase 176 lift', 'count-form freeze')   # carStateSP.gainCauseFlags, bit 0 first
GC_HOLD_COUNTS = 1 << 15                    # carcontroller.py (Phase 204): the count-form freeze's cap lowered the gain sent
COUNT_FREEZE_STAGE = 'the count-form freeze'   # ... the name of a fall from 'last' to 'sent' on a row with that bit
# Phase 203: the pull-away cut runs after the two last steps and before that cap, and the cause word has no free bit: its
# bit is MZF_PULL in mz_flags. A fall from 'last' to 'sent' on a row with it (and without the cap's bit: with both the
# gain sent is the cap) is named as that step, and the mark is added to the flags printed.
PULL_STAGE, PULL_NAME = 'the pull-away cut', 'pull-away cut'
REL_NM, REL_QUIET_NM, REL_KPH = 250.0, 100.0, 30.0   # a release: the hand (EPS flag or this torque) ends, 40 quiet rows follow
REL_AT_DEG = 1.5                            # ... 'at the request' before it: the wheel within this of the request 0.1 s before
CREST_DEG = 0.6                             # pitch change over 1 s beyond this: a crest (-) or a sag (+)
PLACE_M, PLACE_HDG, PLACE_HALF_S = 25.0, 30.0, 4.0   # a pass of a fixed place: within this of the reference point, heading within this


def gc_names(bits):
  """The names of the set cause flags in bit order; a set bit this table has no name for is printed as 'bit N'."""
  bits = int(bits)
  return [GC_NAMES[b] if b < len(GC_NAMES) else 'bit %d' % b for b in range(max(bits.bit_length(), 0)) if bits >> b & 1]


def _raw(d, names, default=np.nan):
  n = len(d['T'])
  for nm in names:
    if nm in d and np.ndim(d[nm]) and len(d[nm]) == n:
      return np.asarray(d[nm], float)
  return np.full(n, float(default))


def _p205(d):
  """The row signals of the Phase 205 tables, with the fallbacks for archives older than v22 / v24."""
  T = np.asarray(d['T'], float)
  bus, g = _raw(d, ('tx_step_angle', 'wire')), _raw(d, ('tx_step_gain', 'gain'), 0.0)
  fl, fr = _raw(d, ('fcam_l',)), _raw(d, ('fcam_r',))
  return dict(n=len(T), t=T - T[0], v=_col(d, 'v'), tq=_col(d, 'tq_s'), eps=_col(d, 'pressed') > 0, lat=_col(d, 'lat') > 0,
              press=(_col(d, 'pressed') > 0) | ((_col(d, 'hand_flags').astype(np.int64) & HAND_PRESS) > 0),
              act=_raw(d, ('tx_step_active', 'tx_active'), 0.0) == 2, bus=np.where(np.isfinite(bus), bus, _raw(d, ('wire',))),
              gain=np.where(np.isfinite(g), g, _raw(d, ('gain',), 0.0)), sas=_raw(d, ('ang',)), s2=_raw(d, ('mdps_ang2_hold', 'mdps_ang')),
              s2_name='STEERING_ANGLE_2 (held)' if 'mdps_ang2_hold' in d else 'MDPS angle (interpolated)' if 'mdps_ang' in d else None,
              req=_raw(d, ('cc_used', 'apply')), busy=(_col(d, 'lb') > 0) | (_col(d, 'rb') > 0) | (_col(d, 'lcs') > 0),
              hod=_col(d, 'hod', -1).astype(int), has_hod='hod' in d, k=_col(d, 'k_meas'),
              yl=_raw(d, ('ll_y_l',)), yr=_raw(d, ('ll_y_r',)), pl=_col(d, 'll_p_l'), pr=_col(d, 'll_p_r'), fl=fl, fr=fr,
              fq=(_col(d, 'fcam_ql') >= 2) & (_col(d, 'fcam_qr') >= 2))


def _lagged(d, name):
  """A carStateSP flag column on the rows of the steps it describes (row k = the step of row k)."""
  f = _col(d, name).astype(np.int64)
  return np.r_[f[FLAG_LAG:], np.zeros(min(FLAG_LAG, len(f)), np.int64)]


def column_twist(d, P=None):
  """SAS - MDPS angle = a + b x torque over op-steering rows above 10 km/h: the hand's own torque twists the column
  between the two sensors. -> (a, b per 100 torque units), or None without an MDPS angle."""
  P = P or _p205(d)
  ok = np.isfinite(P['s2']) & np.isfinite(P['sas']) & P['lat'] & (P['v'] > 10.0)
  if ok.sum() < 1000:
    return None
  co = np.linalg.lstsq(np.vstack([np.ones(int(ok.sum())), P['tq'][ok]]).T, (P['sas'] - P['s2'])[ok], rcond=None)[0]
  return float(co[0]), float(co[1] * 100.0)


def opposed_hand(d, P=None):
  """Runs of 0.5 s or longer where a hand under the press thresholds (10-row mean torque of 100 or more, no press flag)
  is opposed: gain 0.5 or more and the bus 0.5 deg or more beyond the wheel against the hand - with the wheel read by
  SAS, by the MDPS angle, and by SAS less the column twist of the hand's own torque. Beside each: the share of its rows
  under 45 km/h, with the hold-freeze flag (sp_guard) and the mean press fade (cc_fade), and the runs followed by a press
  flag within 1 s."""
  P = P or _p205(d)
  tqm = np.convolve(P['tq'], np.ones(10) / 10, 'same')
  sg = np.sign(tqm)
  base = (np.abs(tqm) >= OPP_NM) & ~P['press'] & (P['gain'] >= OPP_GAIN) & P['lat']
  frz, fade = (_lagged(d, 'sp_guard') & GF_HOLD_FREEZE) > 0, np.abs(_col(d, 'cc_fade'))
  tw = column_twist(d, P)
  frames = [('SAS', P['sas'])]
  if P['s2_name']:
    frames.append((P['s2_name'], P['s2']))
  if tw is not None:
    frames.append(('SAS less the twist', P['sas'] - tw[1] / 100.0 * P['tq']))
  out = dict(twist=tw, frames={}, lat_s=float(P['lat'].sum()) / 100.0)
  for nm, wheel in frames:
    m = base & (sg * (wheel - P['bus']) >= OPP_DEG)
    R = [(s, e) for s, e in _runs(m) if e - s >= OPP_ROWS]
    rows = np.zeros(P['n'], bool)
    for s, e in R:
      rows[s:e] = True
    k = max(int(rows.sum()), 1)
    out['frames'][nm] = dict(runs=len(R), s=float(rows.sum()) / 100.0, slow=float((rows & (P['v'] < 45.0)).sum()) / k,
                             freeze=float((rows & frz).sum()) / k, fade=float(fade[rows].mean()) if rows.any() else 0.0,
                             pressed_after=sum(bool(P['press'][e:e + 100].any()) for _, e in R),
                             list=[(float(P['t'][s]), (e - s) / 100.0, float(P['v'][s])) for s, e in R])
  return out


def press_onsets(d, P=None):
  """Every onset of the press flag (either flag) with op steering, from 20 km/h, onsets within 2 s as one: the time the
  torque of the flag's sign had been at 100 or more before it (followed back up to 3 s), and the peak of gain x degrees
  of the bus beyond the wheel against the hand in the second before, in both sensor frames."""
  P = P or _p205(d)
  press, tq, g = P['press'], P['tq'], P['gain']
  on = []
  for i in np.flatnonzero(press[1:] & ~press[:-1]) + 1:
    if P['lat'][i - 1] and P['v'][i] >= ONSET_KPH and (not on or i - on[-1] > ONSET_GAP):
      on.append(int(i))
  rows = []
  for i in on:
    sg, j, a = np.sign(tq[i]), i, max(0, i - 300)
    while j > a and sg * tq[j - 1] >= OPP_NM:
      j -= 1
    w = slice(max(a, i - 100), i)
    pk = [float(np.nanmax(g[w] * np.maximum(0.0, sg * (x[w] - P['bus'][w])))) if np.isfinite(x[w]).any() else math.nan for x in (P['sas'], P['s2'])]
    rows.append(dict(i=i, t=float(P['t'][i]), v=float(P['v'][i]), lead=(i - j) / 100.0, peak_sas=pk[0], peak_s2=pk[1],
                     hod_on=float((P['hod'][max(0, i - 200):max(1, i - 100)] > 0).mean())))
  return rows


def _band_powers(x, bands=CALM_BANDS):
  """Band powers of one window (line removed, Hann weights; the powers of all bands of a signal sum to its variance)."""
  n = len(x)
  i = np.arange(n)
  x = x - np.polyval(np.polyfit(i, x, 1), i)
  w = np.hanning(n)
  p = np.abs(np.fft.rfft(x * w)) ** 2 * 2.0 / (np.sum(w ** 2) * n)
  f = np.fft.rfftfreq(n, 0.01)
  return [float(p[(f >= lo) & (f < hi)].sum()) for lo, hi in bands]


def bus_reversals(bus):
  """Rows where the bus angle steps against its previous step (0.1 deg counts)."""
  c = np.round(np.nan_to_num(bus) * 10.0)
  nz = np.flatnonzero(np.diff(c) != 0)
  s = np.sign(np.diff(c)[nz])
  out = np.zeros(len(bus), bool)
  out[nz[1:][s[1:] != s[:-1]] + 1] = True
  return out


def straight_calm(d, P=None, v_min=CALM_KPH):
  """Straight-road calm: 4 s windows (1 s hop) of op steering at v_min and above with the message active, no blinker or
  lane change, the slow bus angle (2 s mean) under 1 deg and moving under 1 deg/s on every row, and no hand in the
  window (no press flag, no held hand by _held_hand: a one- or two-row road shock is not one; the count of rows at
  120 and above that stay in is given). RMS at 1-2, 2-5 and 1-5 Hz of the request, the bus, the MDPS angle,
  SAS and the model's action (k_model x MODEL_DEG_PER_K, the scene's own noise: compare builds at equal values of it),
  pooled over the windows; bus reversals per minute; the share of the rows with the hands-on label (a column only).
  The band powers are sums over Hann-weighted 4 s windows (the estimator of the 12-23 analysis and of its factory
  benchmark): content just under 1 Hz leaks into the 1-2 Hz band, so these read higher than a band-pass filter run
  over the drive (on the first road drive of the Phase 190 build 15-20 % higher on the same rows). Compare tables of
  this tool with each other, not with filtered figures."""
  P = P or _p205(d)
  slow = _sm(P['bus'], 201)
  rate = np.gradient(slow) * 100.0
  base = P['lat'] & P['act'] & (P['v'] >= v_min) & ~P['busy'] & (np.abs(slow) < CALM_DEG) & (np.abs(rate) < CALM_DEG_S)
  hand = P['press'] | _held_hand(d)
  sig = {'request': P['req'], 'bus': P['bus'], 'MDPS angle': P['s2'], 'SAS': P['sas'], 'model': -MODEL_DEG_PER_K * _raw(d, ('k_model',))}
  pw = {k: [] for k in sig}
  rows, wins, dropped = np.zeros(P['n'], bool), 0, 0
  for a, b in _runs(base):
    for s in range(a, b - CALM_ROWS + 1, CALM_HOP):
      if hand[s:s + CALM_ROWS].any():
        dropped += 1
        continue
      wins += 1
      rows[s:s + CALM_ROWS] = True
      for k, x in sig.items():
        if np.isfinite(x[s:s + CALM_ROWS]).all():
          pw[k].append(_band_powers(x[s:s + CALM_ROWS]))
  rms = {k: [float(np.sqrt(np.mean([p[j] for p in v]))) if v else math.nan for j in range(len(CALM_BANDS))] for k, v in pw.items()}
  n = int(rows.sum())
  km = _raw(d, ('k_model',))
  fit = math.nan
  if n and np.isfinite(km[rows]).all() and np.isfinite(P['req'][rows]).all() and np.ptp(km[rows]) > 0:
    fit = float(-np.polyfit(km[rows], P['req'][rows], 1)[0])
  return dict(windows=wins, dropped=dropped, s=n / 100.0, rms=rms, rev_min=float(bus_reversals(P['bus'])[rows].sum()) / (n / 6000.0) if n else math.nan,
              hod=float((P['hod'][rows] > 0).mean()) if n and P['has_hod'] else math.nan, v=float(np.median(P['v'][rows])) if n else math.nan,
              fit=fit, v_min=v_min, shock_rows=int((rows & (np.abs(P['tq']) >= STRICT_NM)).sum()))


def handsoff_cuts(d, P=None):
  """Hands-off gain cuts (the definition of the 12-23 analysis): the message gain falls 0.25 or more within 3 rows with
  the message active, from 15 km/h, no press flag in the 0.5 s before, and |torque| under 90 in that half second less its
  last 3 rows (the shock's own rise); 'strict' where it stayed under 60. Per cut the level before, the lowest level, the
  rows until the gain is back within 0.02, the largest |torque| of the fall, the hands-on label before (a column only),
  the time to a press flag within 1 s (a cut with one is the start of a grab), and the cause: from the stage gains and cause flags of a v24 archive where it has them (the stage of the chain
  where the gain fell most, 0.02 or more under the one before, and the flags set during the fall; a fall to the gain sent on a row with the count-form freeze's bit is named
  as that freeze, Phase 204, not as the two last steps; one on a row with the pull-away cut's mark, mz_flags bit 4 of
  Phase 203, and without the freeze's bit as that cut - with both the gain sent is the freeze's cap), else only the marks of the step flags (mz_flags: which post-steps saw a hand
  frame during the fall - a mark, not proof of which law cut the most)."""
  P = P or _p205(d)
  act, tq, press, v, n = P['act'], np.abs(P['tq']), P['press'], P['v'], P['n']
  g = np.where(act, np.nan_to_num(P['gain']), 0.0)
  F = step_flags(d)
  stage = {k: _lagged_f(d, c) for k, c, _ in GAIN_STAGES}
  why = _lagged(d, 'sp_gain_why')
  staged = bool((stage['sent'] > 0).any())
  fall = np.flatnonzero((g[1:] < g[:-1]) & act[1:] & act[:-1]) + 1
  ev, nxt = [], CUT_QUIET + CUT_SKIP
  for i in fall.tolist():
    if i < nxt:
      continue
    j0 = max(i - CUT_WIN, 0)
    if not act[j0:i].all() or g[j0:i].max() - g[i] < CUT_DROP:
      continue
    o = i
    while o - 1 > j0 and g[o - 1] < g[o - 2]:
      o -= 1
    pre = slice(max(o - CUT_QUIET - CUT_SKIP, 0), o - CUT_SKIP)
    if not (tq[pre] < CUT_NM[1]).all() or press[max(o - CUT_QUIET - CUT_SKIP, 0):o].any() or not act[pre].all() or v[o] < CUT_KPH:
      continue
    g0, j, lo, at = g[o - 1], i, g[i], i
    while j < n and j - o < 400 and act[j] and g[j] < g0 - 0.02:
      if g[j] < lo:
        lo, at = g[j], j
      j += 1
    if staged:
      prev, first, most = g0, None, 0.02
      for k, _, nm in GAIN_STAGES:
        if prev - stage[k][at] > most:
          # (Phase 204: the count-form freeze's cap is the last min, after the two last steps - with its bit on this row
          # the gain sent is that cap, so the fall to 'sent' is the freeze's and not those steps')
          # (Phase 203: the pull-away cut stands between those steps and that cap - with its mark on this row and
          # without the cap's bit the gain sent is that step's)
          first, most = (nm if k != 'sent' else COUNT_FREEZE_STAGE if int(why[at]) & GC_HOLD_COUNTS else
                         PULL_STAGE if int(F[at]) & MZF_PULL else nm), prev - stage[k][at]
        prev = stage[k][at]
      bits = int(np.bitwise_or.reduce(why[o:at + 1]))
      pull = [PULL_NAME] if int(np.bitwise_or.reduce(F[o:at + 1])) & MZF_PULL else []
      cause = (first or 'no stage under the one before') + ' [' + ', '.join(gc_names(bits) + pull) + ']'
    else:
      bits = int(np.bitwise_or.reduce(F[o:at + 1]))
      cause = ('steps 182 / 183 marked' if bits & MZF_HAND and bits & (MZF_PRETURN | MZF_AVOID) else
               'shift or catch-up step marked' if bits & MZF_HAND else 'no step marked (before the post-steps)')
      if bits & MZF_PULL:                                        # (Phase 203: after the post-steps)
        cause = 'pull-away cut marked' if not bits & MZF_HAND else cause + ', pull-away cut marked'
    ev.append(dict(i=int(o), t=float(P['t'][o]), v=float(v[o]), g0=float(g0), low=float(lo), rows=int(j - o), tq=float(tq[o:at + 1].max()),
                   strict=bool((tq[pre] < CUT_NM[0]).all()), hod=int(P['hod'][max(0, o - 1)]), cause=cause,
                   flag_s=float(np.argmax(press[o:o + 100])) / 100.0 if press[o:o + 100].any() else math.nan))
    nxt = max(j, i + 1)
  m = act & (v >= CUT_KPH)
  return dict(cuts=ev, staged=staged, hours=float(m.sum()) / 360000.0)


def _lagged_f(d, name):
  x = _col(d, name)
  return np.r_[x[FLAG_LAG:], np.zeros(min(FLAG_LAG, len(x)))]


def releases(d, P=None):
  """Releases: a hand episode (the EPS flag, or |torque| of 250 or more; at least 20 such rows in the 1.5 s before) ends
  and 40 rows with |torque| under 100 and no flag follow within 0.6 s, op steering for the next 1.5 s, from 30 km/h, no
  blinker or lane change from 1 s before to 1.5 s after. Per release: the wheel and the request 0.1 s before, the wheel's
  largest distance from the request up to 0.5 s after ('run'), the passive rows from 0.15 s before to 0.5 s after (the
  wheel-outrun passive), the time until the bus is within 0.5 deg of the request and until the wheel is within 1 deg,
  and the smallest lane margin of the next 2.5 s by the factory camera (both qualities 2 or more throughout) and by the
  model's lines (rows with both probabilities 0.5 or more)."""
  P = P or _p205(d)
  n, t, tq, sas, req, bus, v = P['n'], P['t'], P['tq'], P['sas'], P['req'], P['bus'], P['v']
  act = P['act']
  hand = P['eps'] | (np.abs(tq) >= REL_NM)
  quiet = (np.abs(tq) < REL_QUIET_NM) & ~P['eps']
  blk = (_col(d, 'blink_state') > 0) if 'blink_state' in d else ((_col(d, 'lb') > 0) | (_col(d, 'rb') > 0))
  lcs = _col(d, 'lcs') > 0
  mm = np.fmin(-P['yl'], P['yr']) - HALF_W
  mok = (P['pl'] >= 0.5) & (P['pr'] >= 0.5) & np.isfinite(mm)
  out, i = [], 1
  while i < n - 250:
    if hand[i - 1] and not hand[i]:
      j, ok = i, False
      while j < i + 60 and j < n - 250:
        if quiet[j:j + 40].all():
          ok = True
          break
        if hand[j]:
          break
        j += 1
      if (ok and P['lat'][j:j + 150].all() and v[j] >= REL_KPH and j >= 100 and not blk[j - 100:j + 150].any() and not lcs[j - 100:j + 150].any()
          and hand[max(j - 150, 0):j].sum() >= 20):
        r0 = j
        pas = np.flatnonzero(~act[r0 - 15:r0 + 60])
        k0 = (r0 - 15 + pas[-1] + 1) if len(pas) else r0
        tb = tw = math.nan
        for m in range(k0, min(k0 + 300, n)):
          if act[m] and abs(bus[m] - req[m]) <= 0.5:
            tb = float(t[m] - t[r0])
            break
        for m in range(max(r0, k0), min(r0 + 300, n)):
          if abs(sas[m] - req[m]) <= 1.0:
            tw = float(t[m] - t[r0])
            break
        w = slice(r0, r0 + 250)
        fm = min(np.min(np.abs(P['fl'][w])), np.min(np.abs(P['fr'][w]))) - HALF_W if P['fq'][w].all() and np.isfinite(P['fl'][w]).all() else math.nan
        out.append(dict(i=int(r0), t=float(t[r0]), v=float(v[r0]), wheel=float(sas[r0 - 10]), req=float(req[r0 - 10]),
                        run=float(np.nanmax(np.abs(sas[r0 - 10:r0 + 50] - req[r0 - 10:r0 + 50]))), passive=int((~act[r0 - 15:r0 + 50]).sum()),
                        t_bus=tb, t_wheel=tw, margin_f=float(fm), margin_m=float(mm[w][mok[w]].min()) if mok[w].any() else math.nan))
        i = j + 40
        continue
    i += 1
  return dict(releases=out, active_min=float(act.sum()) / 6000.0)


def pitch_change(d):
  """The change of the car's pitch over 1 s (deg): the 0.5 s mean of the calibrated pitch (column pose_pitch) 0.5 s
  later less 0.5 s earlier. An archive without it uses the logged cc_pitch_d1s of a v24 archive read 0.5 s later: that
  column is the pitch now less 1 s ago, so 50 rows on it is the same centred change (without the 0.5 s means), else NaN."""
  n = len(d['T'])
  if 'pose_pitch' in d and np.isfinite(np.asarray(d['pose_pitch'], float)).any():
    c = np.cumsum(np.r_[0.0, np.degrees(np.nan_to_num(np.asarray(d['pose_pitch'], float)))])
    i = np.arange(n)
    lo, hi = np.clip(i - 25, 0, n), np.clip(i + 26, 0, n)
    pit = (c[hi] - c[lo]) / (hi - lo)                                     # the mean of the rows there are (no pull to 0 at the ends)
    dp = np.full(n, np.nan)
    dp[50:n - 50] = pit[100:] - pit[:n - 100]
    return dp
  x = _raw(d, ('cc_pitch_d1s',))
  return np.r_[x[50:], np.full(min(50, len(x)), np.nan)]


def crest_margins(d, P=None):
  """Crest-aware lane margins on hands-off op steering from 30 km/h (no press flag or held hand in the second before,
  |torque| under 120, no blinker or lane change). The model reads the lane narrow where the road falls away (pitch change over 1 s beyond -0.6 deg, a
  crest) and wide in a sag (+0.6 deg), so there the nearer margin is scored with the factory camera's lines where they
  are readable (both qualities 2 or more, under 2.0 m, width 2.4-4.2 m). Per class (flat: within 0.3 deg): seconds with
  both systems reading, the median of model width - factory width, and the time under 0.20 m / under 0 m by each; then
  the drive's totals by the model alone and crest-aware (factory lines on crest and sag rows, the model's elsewhere)."""
  P = P or _p205(d)
  dp = pitch_change(d)
  wf, wm = P['fr'] - P['fl'], P['yr'] - P['yl']
  fok = P['fq'] & (np.abs(P['fl']) < 2.0) & (np.abs(P['fr']) < 2.0) & (wf > 2.4) & (wf < 4.2)
  mok = (np.minimum(P['pl'], P['pr']) >= 0.5) & (wm > 1.8) & (wm < 5.0)
  rows = P['lat'] & ~_prior(P['press'] | _held_hand(d), 100) & (np.abs(P['tq']) < STRICT_NM) & ~P['busy'] & (P['v'] >= 30.0) & np.isfinite(dp)
  mm, fm = np.fmin(-P['yl'], P['yr']) - HALF_W, np.fmin(-P['fl'], P['fr']) - HALF_W
  cls = {'crest': dp <= -CREST_DEG, 'sag': dp >= CREST_DEG, 'flat': np.abs(dp) < 0.3}
  out = dict(classes={}, rows_s=float(rows.sum()) / 100.0, has_pitch=bool(np.isfinite(dp).any()), has_fcam='fcam_l' in d)
  for nm, c in cls.items():
    k = rows & c & fok & mok
    out['classes'][nm] = dict(s=float(k.sum()) / 100.0, dw=float(np.median((wm - wf)[k])) if k.any() else math.nan,
                              m20=float((k & (mm < 0.20)).sum()) / 100.0, m0=float((k & (mm < 0.0)).sum()) / 100.0,
                              f20=float((k & (fm < 0.20)).sum()) / 100.0, f0=float((k & (fm < 0.0)).sum()) / 100.0)
  swap = rows & (cls['crest'] | cls['sag']) & fok
  aware, ok = np.where(swap, fm, mm), swap | (rows & mok)
  base = rows & mok
  out['model'] = dict(s=float(base.sum()) / 100.0, u20=float((base & (mm < 0.20)).sum()) / 100.0, u0=float((base & (mm < 0.0)).sum()) / 100.0)
  out['aware'] = dict(s=float(ok.sum()) / 100.0, u20=float((ok & (aware < 0.20)).sum()) / 100.0, u0=float((ok & (aware < 0.0)).sum()) / 100.0,
                      swapped_s=float(swap.sum()) / 100.0)
  return out


def _pass_stats(d, P, a, b, dp=None):
  """One pass of a place, rows a..b: speed, the turn, the inner-line margin by both systems, hands, gain, request - wheel."""
  w = slice(max(a, 0), min(b, P['n']))
  k = _sm(P['k'], 51)[w]
  kp = float(k[np.argmax(np.abs(k))]) if len(k) else 0.0
  right = kp > 0                                                          # k > 0 is a right turn: the inner line is the right one
  im = (P['yr'][w] if right else -P['yl'][w]) - HALF_W
  mok = (P['pr'][w] if right else P['pl'][w]) >= 0.5
  fline = P['fr'][w] if right else -P['fl'][w]
  fok = P['fq'][w] & (np.abs(fline) < 2.0)
  dpw = (dp if dp is not None else pitch_change(d))[w]
  return dict(a=int(w.start), b=int(w.stop), t=float(P['t'][w.start]), v=float(np.median(P['v'][w])), k=kp * 1e3, turn='right' if right else 'left',
              inner_m=float(im[mok].min()) if mok.any() else math.nan, inner_f=float((fline[fok] - HALF_W).min()) if fok.any() else math.nan,
              u20_m=float((mok & (im < 0.20)).sum()) / 100.0, u20_f=float((fok & (fline - HALF_W < 0.20)).sum()) / 100.0,
              press=float(P['press'][w].sum()) / 100.0, tq=float(np.abs(P['tq'][w]).max()), gain=float(np.nanmin(np.where(P['act'][w], P['gain'][w], 0.0))),
              gap=float(np.nanmax(np.abs(P['req'][w] - P['sas'][w]))), pitch=float(np.nanmax(np.abs(dpw))) if np.isfinite(dpw).any() else math.nan,
              hod=float((P['hod'][w] > 0).mean()) if P['has_hod'] else math.nan)


def place_ref(ref, t_ref, half_s=PLACE_HALF_S):
  """A fixed place from a reference archive and the time of its pass (s from the archive's first row): the position and
  heading there, the positions half_s before and after, and the reference pass's own numbers. None without a position."""
  P = _p205(ref)
  x, y, hdg = _gps_track(ref)
  i = int(np.searchsorted(P['t'], t_ref))
  a, b = i - int(half_s * 100), i + int(half_s * 100)
  la = _col(ref, 'gps_lat')
  if a < 0 or b >= P['n'] or la[i] == 0 or la[a] == 0 or la[b] == 0:
    return None
  return dict(x=float(x[i]), y=float(y[i]), hdg=float(hdg[i]), xa=float(x[a]), ya=float(y[a]), xb=float(x[b]), yb=float(y[b]), half=int(half_s * 100),
              t_ref=float(t_ref), stats=_pass_stats(ref, P, a, b))


def place_passes(d, place, P=None, r_m=PLACE_M, hdg_tol=PLACE_HDG):
  """The drive's passes of a place: runs of rows within r_m of the reference point (heading within hdg_tol where both
  are known), each from the row nearest the reference's start point to the row nearest its end point (the reference's
  own time span around the closest row where the track does not come within r_m of those)."""
  P = P or _p205(d)
  x, y, hdg = _gps_track(d)
  have = _col(d, 'gps_lat') != 0
  dist = np.where(have, np.hypot(x - place['x'], y - place['y']), np.inf)
  dh = np.abs((hdg - place['hdg'] + 180.0) % 360.0 - 180.0)
  near = (dist <= r_m) & ~(dh > hdg_tol)                                   # an unknown heading (NaN) passes
  dp, out = pitch_change(d), []
  for s, e in _merge_runs(near, 300, 1):
    j = s + int(np.argmin(dist[s:e]))
    lo, hi = max(0, j - 3 * place['half']), min(P['n'], j + 3 * place['half'])
    da = np.where(have[lo:j + 1], np.hypot(x[lo:j + 1] - place['xa'], y[lo:j + 1] - place['ya']), np.inf)
    db = np.where(have[j:hi], np.hypot(x[j:hi] - place['xb'], y[j:hi] - place['yb']), np.inf)
    a = lo + int(np.argmin(da)) if len(da) and da.min() <= r_m else j - place['half']
    b = j + int(np.argmin(db)) if len(db) and db.min() <= r_m else j + place['half']
    if b - a < 50:
      continue
    out.append(dict(_pass_stats(d, P, a, b, dp), off_m=float(dist[j]), t_mid=float(P['t'][j])))
  return out


def p205_drive(d, places=()):
  P = _p205(d)
  return dict(opposed=opposed_hand(d, P), onsets=press_onsets(d, P), calm=straight_calm(d, P), cuts=handsoff_cuts(d, P), releases=releases(d, P),
              crest=crest_margins(d, P), places=[(pl, place_passes(d, pl, P)) for pl in places], has_hod=P['has_hod'])


def _nf(x, fmt='%5.2f', none='    -'):
  return fmt % x if x is not None and np.isfinite(x) else none


def _print_pass(tag, s, off=None):
  print(f"     {tag:12s} {s['t']:8.1f} {(s['b'] - s['a']) / 100.0:5.1f} {s['v']:5.1f} {s['turn']:5s} {s['k']:+6.2f} | {_nf(s['inner_m'], '%+5.2f')} {s['u20_m']:4.1f} "
        f"{_nf(s['inner_f'], '%+5.2f')} {s['u20_f']:4.1f} | {s['press']:5.2f} {s['tq']:5.0f} {s['gain']:4.2f} {s['gap']:5.1f} {_nf(s['pitch'], '%4.1f', '   -')} "
        f"{_nf(100 * s['hod'], '%3.0f', '  -')} {_nf(off, '%4.0f', '   -')}")


def print_p205(name, s):
  print(f'== Phase 205 tables  {name}')
  o = s['opposed']
  tw = o['twist']
  print(f" (a) opposed hand under the press thresholds (mean torque >= {OPP_NM:.0f}, no press flag, gain >= {OPP_GAIN}, bus >= {OPP_DEG} deg beyond the wheel "
        f"against the hand, >= {OPP_ROWS / 100.0} s); op steering {o['lat_s']:.0f} s")
  print('     SAS - MDPS angle = ' + (f'{tw[0]:+.2f} {tw[1]:+.2f} deg per 100 torque units (the column twist: that much of the SAS frame is the hand itself)'
                                       if tw else 'not fitted (no MDPS angle in this archive)'))
  print('     wheel read by                runs      s  under 45 km/h  freeze flag  press fade  press flag within 1 s')
  for nm, f in o['frames'].items():
    print(f"     {nm:27s} {f['runs']:4d} {f['s']:6.1f}       {100 * f['slow']:3.0f} %        {100 * f['freeze']:3.0f} %    {f['fade']:5.2f} deg   {f['pressed_after']:3d} of {f['runs']}")
  r = s['onsets']
  if r:
    lead, ps, p2 = np.array([x['lead'] for x in r]), np.array([x['peak_sas'] for x in r]), np.array([x['peak_s2'] for x in r])
    print(f"     press onsets from {ONSET_KPH:.0f} km/h: {len(r)}; torque >= {OPP_NM:.0f} before the flag: median {np.median(lead):.2f} s, p90 {np.percentile(lead, 90):.2f} s, "
          f"0.5 s or longer {int((lead >= 0.5).sum())}")
    print(f"     peak gain x opposing degrees in the second before: SAS median {np.nanmedian(ps):.2f} (>= 1.0: {int((ps >= 1.0).sum())}), "
          + (f"MDPS angle median {np.nanmedian(p2):.2f} (>= 1.0: {int((p2 >= 1.0).sum())})" if np.isfinite(p2).any() else 'no MDPS angle')
          + (f"; hands-on label on 1-2 s before: {sum(x['hod_on'] > 0.5 for x in r)}" if s['has_hod'] else '')
          + f"; under 45 km/h: {sum(x['v'] < 45.0 for x in r)}")
  else:
    print(f'     no press onset from {ONSET_KPH:.0f} km/h with op steering')
  c = s['calm']
  print(f" (b) straight calm at {c['v_min']:.0f} km/h and above: {c['windows']} windows of 4 s over {c['s']:.0f} s ({c['dropped']} more with a hand left out; "
        f"{c['shock_rows']} rows of |torque| >= {STRICT_NM:.0f} without a held hand stay in)")
  if c['windows']:
    print('     RMS deg     request    bus   MDPS    SAS  model')
    for j, (lo, hi) in enumerate(CALM_BANDS):
      print(f'     {lo:.0f}-{hi:.0f} Hz      ' + ' '.join(_nf(c['rms'][k][j], '%6.3f', '     -') for k in CALM_SIGNALS))
    print(f"     bus reversals {c['rev_min']:.0f} per minute; median speed {c['v']:.0f} km/h; hands-on label on {_nf(100 * c['hod'], '%.0f', '-')} % of the rows; "
          f"request per model curvature fitted {_nf(c['fit'], '%.0f', '-')} deg per 1/m (table scale {MODEL_DEG_PER_K:.0f})")
  g = s['cuts']
  ev = g['cuts']
  print(f" (c) hands-off gain cuts (fall >= {CUT_DROP} within {CUT_WIN} rows, quiet half second before): {len(ev)} in {g['hours']:.3f} h of active message from "
        f"{CUT_KPH:.0f} km/h ({sum(x['strict'] for x in ev)} strict: torque under {CUT_NM[0]:.0f}); cause from "
        + ('the stage gains and cause flags' if g['staged'] else 'the step-flag marks only (no stage columns in this archive)'))
  if ev:
    print('          t    row    v   from  low rows  |tq| strict HOD flag(s)  cause')
  for x in ev:
    print(f"     {x['t']:8.2f} {x['i']:6d} {x['v']:4.0f}  {x['g0']:4.2f} {x['low']:4.2f} {x['rows']:4d} {x['tq']:5.0f}  {'yes' if x['strict'] else ' no'}   {x['hod']:2d}  {_nf(x['flag_s'])}   {x['cause']}")
  rl = s['releases']
  R = rl['releases']
  big = [x for x in R if x['run'] >= 3.0 and abs(x['wheel'] - x['req']) <= REL_AT_DEG]
  print(f" (d) releases: {len(R)} in {rl['active_min']:.1f} active minutes; the wheel was within {REL_AT_DEG} deg of the request and then ran 3 deg or more from it: "
        f"{len(big)}, of those with 5 or more passive rows: {sum(x['passive'] >= 5 for x in big)}; time until the wheel is back, median: all "
        f"{_nf(np.nanmedian([x['t_wheel'] for x in R]) if R else math.nan, '%.2f', '-')} s, those {_nf(np.nanmedian([x['t_wheel'] for x in big]) if big else math.nan, '%.2f', '-')} s")
  if R:
    print('          t    row     v  wheel    req   run passive  bus back wheel back  margin 2.5 s: camera model')
  for x in R:
    print(f"     {x['t']:8.2f} {x['i']:6d} {x['v']:5.1f} {x['wheel']:+6.1f} {x['req']:+6.1f} {x['run']:5.1f} {x['passive']:5d}     {_nf(x['t_bus'])}      {_nf(x['t_wheel'])}"
          f"                 {_nf(x['margin_f'], '%+5.2f')} {_nf(x['margin_m'], '%+5.2f')}")
  cr = s['crest']
  print(f" (e) crest-aware lane margins, hands-off op steering from 30 km/h ({cr['rows_s']:.0f} s)"
        + ('' if cr['has_pitch'] else ': no pitch in this archive') + ('' if cr['has_fcam'] else ': no factory-camera lines in this archive'))
  print('     pitch change over 1 s      both read  model - camera width   model: <0.20 m  <0 m   camera: <0.20 m  <0 m')
  for nm, lab in (('crest', f'crest (<= -{CREST_DEG} deg)'), ('flat', 'flat (within 0.3 deg)'), ('sag', f'sag (>= +{CREST_DEG} deg)')):
    x = cr['classes'][nm]
    print(f"     {lab:24s} {x['s']:8.1f} s          {_nf(x['dw'], '%+5.2f')} m           {x['m20']:6.1f} s {x['m0']:5.1f} s          {x['f20']:6.1f} s {x['f0']:5.1f} s")
  print(f"     nearer margin, model lines alone: {cr['model']['s']:.0f} s read, under 0.20 m {cr['model']['u20']:.1f} s, under 0 m {cr['model']['u0']:.1f} s; "
        f"crest-aware ({cr['aware']['swapped_s']:.1f} s scored by the camera): {cr['aware']['s']:.0f} s read, under 0.20 m {cr['aware']['u20']:.1f} s, "
        f"under 0 m {cr['aware']['u0']:.1f} s")
  if s['places']:
    print(' (f) fixed places (inner line of the turn; reference pass first)')
    print('     pass            from s   dur     v turn  k1e3  | model inner <0.20  camera <0.20 | press  |tq| gain   gap pitch HOD%  off m')
  for n, (pl, passes) in enumerate(s['places']):
    _print_pass(f'place {n + 1} ref', pl['stats'])
    for q in passes:
      _print_pass('  this drive', q, q['off_m'])
    if not passes:
      print('       this drive does not pass it')
  return s


def p205(archives, places=(), half_s=PLACE_HALF_S, name=os.path.basename):
  """places: (reference archive, time of the reference pass in s from its first row) pairs."""
  refs = []
  for path, t_ref in places:
    pl = place_ref(_load_cols(path, P205_COLS), t_ref, half_s)
    if pl is None:
      print(f'place at {t_ref:.0f} s of {name(path)}: no position there, left out')
    else:
      refs.append(pl)
  out = {}
  for p in archives:
    out[name(p)] = print_p205(name(p), p205_drive(_load_cols(p, P205_COLS), refs))
  return out


# ---- Phase 206: entry timing -------------------------------------------------------------------------------------------

ENTRY_SETS = (('1/800 m from 30 km/h', 1.0 / 800.0, 30.0), ('1/2000 m from 70 km/h', 1.0 / 2000.0, 70.0))
ENTRY_BANDS = ((30.0, 50.0), (50.0, 70.0), (70.0, 90.0), (90.0, 400.0))
ENTRY_LEVELS = (25, 50, 75)
ENTRY_TQ = 60.0                  # a hand: the 5-row running minimum of |torque| at this or more (or a press flag)
ENTRY_BEFORE, ENTRY_AFTER = 300, 500     # rows of an entry's window
ENTRY_FRAME_AGE_MS = 50.0        # modeld's own figure for the age of the camera frame when the message goes out
ENTRY_FRAME_AGE_OK = (5.0, 250.0)        # a measured age outside this is not believed
ENTRY_PLAN_GAP_S = 0.25          # no plan value for longer than this: no plan there
ENTRY_SIGNALS = (('plan', 'plan at the action time'), ('req', 'request'), ('bus', 'bus angle'), ('s2', 'wheel (STEERING_ANGLE_2)'),
                 ('sas', 'wheel (SAS)'), ('car', 'car (yaw rate / speed)'))
ENTRY_ROAD = (('k', 'the plan at the action time'), ('b', 'the plan 0.1 s before it'), ('a', 'the plan 0.1 s after it'))


def entry_plan(d):
  """The logged plan of a v25 archive on the archive's rows: at = k_plan at log time, in a straight line between model
  frames; road[k / b / a] = the three logged curvatures moved to the road time they are for (message time - the camera
  frame's age + the action time, - / + 0.1 s). None = the plan is not logged."""
  if not all(k in d for k in ('k_plan', 'plan_t_ms', 'plan_age_ms')) or not np.asarray(d['plan_t_ms']).any():
    return None
  T = np.asarray(d['T'], float)
  ta, age = _col(d, 'plan_t_ms'), _col(d, 'plan_age_ms', -1.0)
  new = np.r_[True, np.diff(age) < 0] & (age >= 0) & (ta > 0)        # the first row of each model message that has a plan
  if new.sum() < 2:
    return None
  fa = _col(d, 'frame_age_ms', -1.0)
  fok = (fa > ENTRY_FRAME_AGE_OK[0]) & (fa < ENTRY_FRAME_AGE_OK[1])
  frame_age, measured = (float(np.median(fa[fok])), True) if fok.sum() > 100 else (ENTRY_FRAME_AGE_MS, False)
  tm = T[new] - age[new] / 1e3

  def onto(t, y):
    x = np.interp(T, t, y, left=np.nan, right=np.nan)
    i = np.clip(np.searchsorted(t, T), 1, len(t) - 1)
    return np.where(t[i] - t[i - 1] > ENTRY_PLAN_GAP_S, np.nan, x)
  kb, k0, ka = (_col(d, n)[new] for n in ('k_plan_b', 'k_plan', 'k_plan_a'))
  tr = tm + (ta[new] - frame_age) / 1e3
  return dict(at=onto(tm, k0), road=dict(k=onto(tr, k0), b=onto(tr - 0.1, kb), a=onto(tr + 0.1, ka)), frames=int(new.sum()),
              t_a=(float(np.median(ta[new])), float(ta[new].min()), float(ta[new].max())), frame_age=frame_age, measured=measured)


def _turn_in(x):
  """x turned so that its turn-in is a rise, and the row of its peak in the 4 s after the entry (from 0.5 s before it)."""
  lo = np.nanmedian(x[100:200])
  y = x * (1.0 if np.nanmean(x[ENTRY_BEFORE:700]) >= lo else -1.0)
  return y, 250 + int(np.argmax(y[250:700])) if np.isfinite(y[250:700]).all() else 250


def _cross(y, f, ip):
  """Row time (s from the entry) at which y last rises through the fraction f of its own turn-in: from the median of 2-1 s
  before the entry to its peak at row ip."""
  lo, hi = np.nanmedian(y[100:200]), y[ip]
  if not np.isfinite(lo + hi) or hi - lo <= 0:
    return np.nan
  lev, j = lo + f * (hi - lo), ip
  while j > 50 and y[j] > lev:
    j -= 1
  if j <= 50 or not np.isfinite(y[j] + y[j + 1]):
    return np.nan
  return (j - ENTRY_BEFORE) * 0.01 + (lev - y[j]) / (y[j + 1] - y[j] + 1e-12) * 0.01


def entry_timing(d, k0, v_min, P=None, plan=None):
  """The hands-off corner entries of one set (the plan's curvature at the action time rising through k0, from v_min km/h)
  -> a list of dicts (v, t0, the crossing times per signal, lag_k / lag_b / lag_a in ms, out05 / out10 in m); None = the
  plan is not logged."""
  plan = plan or entry_plan(d)
  if plan is None:
    return None
  P = P or _p205(d)
  n, T, v = P['n'], np.asarray(d['T'], float), P['v']
  km = plan['at']
  a = np.abs(km)
  tqm = np.abs(P['tq'])
  hand = P['press'] | (np.minimum.reduce([np.roll(tqm, k) for k in range(-2, 3)]) >= ENTRY_TQ)
  bad = hand | ~P['act'] | ~P['lat'] | P['busy'] | (v < v_min) | ~np.isfinite(km)
  car = np.radians(_raw(d, ('yaw',))) / np.maximum(v / 3.6, 1.0)
  out, last = [], -1e9
  for i in np.where((a[1:] >= k0) & (a[:-1] < k0))[0] + 1:
    if i < ENTRY_BEFORE or i + ENTRY_AFTER >= n or T[i] - last < 3.0:
      continue
    w = slice(i - ENTRY_BEFORE, i + ENTRY_AFTER)
    sg = np.sign(km[i])
    if (not np.all(np.diff(T[w]) < 0.05) or not np.isfinite(km[w]).all() or a[i - 200:i - 1].max() >= k0
        or (km[i:i + 400] * sg).max() < k0 * 4.0 / 3.0 or bad[i - 150:i + 200].any()):
      continue
    last = T[i]
    e = dict(v=float(v[i]), t0=float(T[i] - T[0]), row=int(i))
    nan = np.full(ENTRY_BEFORE + ENTRY_AFTER, np.nan)
    sig = dict(plan=km[w], req=P['req'][w], bus=P['bus'][w], s2=P['s2'][w], sas=P['sas'][w], car=car[w])
    for nm, x in sig.items():
      sig[nm] = y, ip = _turn_in(_sm(x, 31 if nm == 'car' else 11)) if np.isfinite(x).all() else (nan, 250)
      for f in ENTRY_LEVELS:
        e['%s_%d' % (nm, f)] = _cross(y, f / 100.0, ip)
    for nm, r in plan['road'].items():                               # the car against the plan at the same road time
      y, ip = _turn_in(_sm(r[w], 11)) if np.isfinite(r[w]).all() else (nan, 250)
      dts = [_cross(*sig['car'][:1], f / 100.0, sig['car'][1]) - _cross(y, f / 100.0, ip) for f in ENTRY_LEVELS]
      e['lag_' + nm] = 1e3 * float(np.mean(dts)) if np.isfinite(dts).all() else np.nan
    yl, yr = P['yl'][w], P['yr'][w]
    e['out05'] = e['out10'] = np.nan
    if ((P['pl'][w] > 0.5) & (P['pr'][w] > 0.5))[100:600].mean() >= 0.9 and np.isfinite(P['sas'][w]).all():
      left = np.mean(P['sas'][w][ENTRY_BEFORE:700]) > np.nanmedian(P['sas'][w][100:200])   # the wheel angle (+ = left) rises: a left turn
      off = -(yl + yr) / 2.0                                         # + = the car right of the lane centre
      o = _sm(off if left else -off, 21)
      base = np.nanmedian((off if left else -off)[100:200])
      e['out05'], e['out10'] = float(o[ENTRY_BEFORE + 50] - base), float(o[ENTRY_BEFORE + 100] - base)
    out.append(e)
  return out


def _q3(xs):
  xs = np.array([x for x in xs if x is not None and np.isfinite(x)], float)
  return (np.nan, np.nan, np.nan, 0) if not len(xs) else (float(np.median(xs)), float(np.percentile(xs, 25)), float(np.percentile(xs, 75)), len(xs))


def entry_table(rows):
  """Per speed band: n, the median crossing times (ms), the three lags and the outward offsets as (median, q25, q75, n)."""
  out = []
  for lo, hi in ENTRY_BANDS:
    r = [e for e in rows if lo <= e['v'] < hi]
    b = dict(band=(lo, hi), n=len(r))
    for nm, _ in ENTRY_SIGNALS:
      b[nm] = tuple(1e3 * _q3([e['%s_%d' % (nm, f)] for e in r])[0] for f in ENTRY_LEVELS)
    for nm, _ in ENTRY_ROAD:
      b['lag_' + nm] = _q3([e['lag_' + nm] for e in r])
    b['out05'], b['out10'] = _q3([100 * e['out05'] for e in r]), _q3([100 * e['out10'] for e in r])
    out.append(b)
  return out


def print_p206(name, d):
  print(f'== Phase 206 entry timing  {name}')
  plan = entry_plan(d)
  if plan is None:
    print(' the plan is not logged in this archive (k_plan / plan_t_ms of extractor v25, from a build with Phase 206): no table')
    return None
  P = _p205(d)
  print(f" plan logged on {plan['frames']} model frames; action time {plan['t_a'][0]:.0f} ms on the plan's clock (median; {plan['t_a'][1]:.0f} to "
        f"{plan['t_a'][2]:.0f}); camera frame's age {plan['frame_age']:.0f} ms ({'measured, median' if plan['measured'] else 'not in the archive: the figure modeld assumes'})")
  res = {}
  head = '                                   ' + ''.join('%-27s' % ('%.0f-%.0f km/h' % b if b[1] < 400 else '%.0f+ km/h' % b[0]) for b in ENTRY_BANDS)
  for title, k0, v_min in ENTRY_SETS:
    rows = entry_timing(d, k0, v_min, P, plan)
    tab = res[title] = entry_table(rows)
    print(f' hands-off corner entries, the plan through {title}: {len(rows)}')
    print(head)
    print('   entries                         ' + ''.join('%-27d' % b['n'] for b in tab))
    print('   1 ms after the entry to 25 / 50 / 75 % of the turn-in (medians)')
    for nm, label in ENTRY_SIGNALS:
      print('     %-30s' % label + ''.join('%-27s' % ' / '.join(_nf(x, '%4.0f', '   -') for x in b[nm]) for b in tab))
    print('   2 the car against the plan at the same road time, ms (+ = the car is late): median [quartiles] n')
    for nm, label in ENTRY_ROAD:
      print('     %-30s' % label + ''.join('%-27s' % ('%s [%s, %s] n %d' % (_nf(b['lag_' + nm][0], '%+4.0f', '   -'), _nf(b['lag_' + nm][1], '%+4.0f', '   -'),
                                                                        _nf(b['lag_' + nm][2], '%+4.0f', '   -'), b['lag_' + nm][3])) for b in tab))
    print('   3 offset to the outside of the turn against 2-1 s before, cm: median [quartiles] n')
    for nm, label in (('out05', '0.5 s after the entry'), ('out10', '1.0 s after the entry')):
      print('     %-30s' % label + ''.join('%-27s' % ('%s [%s, %s] n %d' % (_nf(b[nm][0], '%+4.0f', '   -'), _nf(b[nm][1], '%+4.0f', '   -'),
                                                                        _nf(b[nm][2], '%+4.0f', '   -'), b[nm][3])) for b in tab))
  return res


def p206(archives, name=os.path.basename):
  return {name(p): print_p206(name(p), _load_cols(p, P206_COLS)) for p in archives}


P205_COLS = ('T', 'v', 'tq_s', 'pressed', 'hand_flags', 'lat', 'lb', 'rb', 'lcs', 'blink_state', 'ang', 'mdps_ang2_hold', 'mdps_ang', 'k_meas', 'k_model',
             'll_y_l', 'll_y_r', 'll_p_l', 'll_p_r', 'fcam_l', 'fcam_r', 'fcam_ql', 'fcam_qr', 'gain', 'tx_step_gain', 'tx_step_active', 'tx_active',
             'tx_step_angle', 'wire', 'cc_used', 'apply', 'hod', 'sp_guard', 'cc_fade', 'mz_flags', 'pose_pitch', 'gps_lat', 'gps_lon',
             'sp_gain_own', 'sp_gain_shift', 'sp_gain_last', 'sp_gain_sent', 'sp_gain_why', 'cc_pitch_d1s')


# Phase 214 (log only): the hand confidence with memory and its shadow gain. The constants of the car's law (values.py
# HAND_CONF_*; phase_tests/test_phase214.py holds the two equal): low-pass frames, band, the two decays, the memory's leak
# and full level, the quiet level and frames, the hold gain's block length, block count, rise and frames after a strict frame.
HAND_CONF = dict(ema=3.0, lo=120.0, hi=220.0, fast=0.12, slow=0.01, tau=100.0, full=30.0, quiet_nm=40.0, quiet=12, block=50, blocks=6, rise=0.04, after=100)
P214_STRICT_NM = 120.0                      # raw |torque| of a strict frame (values.py FAST_RETURN_NM)
P214_BANDS = ((0.0, 30.0), (30.0, 60.0), (60.0, 90.0), (90.0, 999.0))   # km/h
P214_LIGHT_NM = (60.0, 120.0)               # a light hand: the 20-row mean |torque| in this band, no press
P214_MEMORY = 100                           # rows after a strict frame in which the confidence can be above 0 (1 / slow)
P214_REV, P214_TEETH = 0.25, 0.05           # a gain reversal's swing; 'gain against the hand' above this
P214_COLS = P205_COLS + ('sp_hand_conf', 'sp_hand_shadow', 'sp_hand_ema', 'sp_hand_hold')


def hand_conf_law(tq, strict, sent, sending, K=None):
  """The car's law (carcontroller _hand_conf_step) over arrays, one row = one control step: raw torque, the strict
  mark (EPS press flag, driver_pressed, raw |torque| >= 120), the gain sent and whether the message is active. Returns
  the four bytes the car logs: confidence x 255, shadow gain / 0.004, |low-pass| / 4, hold gain / 0.004."""
  K = K or HAND_CONF
  n = len(tq)
  out = np.zeros((4, n), np.uint8)
  ema, conf, mem, quiet, hold, cnt, since = 0.0, 0.0, 0.0, 0, 0.0, 0, K['after'] + 1
  blk = [0.0] * K['blocks']
  for i in range(n):
    ema = ema + (float(tq[i]) - ema) / K['ema']
    if -1e-9 < ema < 1e-9:
      ema = 0.0
    m = abs(ema)
    ev = min(max((m - K['lo']) / (K['hi'] - K['lo']), 0.0), 1.0) if strict[i] else 0.0
    mem = mem + ev - mem / K['tau']
    if mem < 1e-9:
      mem = 0.0
    quiet = min(quiet + 1, K['quiet']) if m < K['quiet_nm'] else 0
    dec = K['fast'] + (K['slow'] - K['fast']) * min(1.0, mem / K['full'])
    if quiet >= K['quiet']:
      dec = K['fast']
    conf = max(ev, conf - dec)
    s = float(sent[i]) if sending[i] else 0.0
    s = s if s == s else 0.0
    s = max(0, min(int(math.floor(s / 0.004 + 0.5)), 250)) * 0.004
    since = 0 if strict[i] else min(since + 1, K['after'] + 1)
    if not sending[i]:
      hold, cnt, blk = 0.0, 0, [0.0] * K['blocks']
    else:
      cnt = cnt + 1 if cnt + 1 < K['blocks'] * K['block'] else 0
      j = cnt // K['block']
      blk[j] = s if cnt % K['block'] == 0 else max(blk[j], s)
      if since == 0:
        hold = s
      elif since <= K['after']:
        hold = max(s, min(max(blk) * (1.0 - conf), hold + K['rise']))
      else:
        hold = max(s, hold - K['rise'])
    out[0, i] = max(0, min(int(math.floor(conf * 255.0 + 0.5)), 255))
    out[1, i] = max(0, min(int(math.floor(min(s, 1.0 - conf) / 0.004 + 0.5)), 250))
    out[2, i] = max(0, min(int(math.floor(m / 4.0 + 0.5)), 255))
    out[3, i] = max(0, min(int(math.floor(hold / 0.004 + 0.5)), 250))
  return out


def _gain_reversals(g, amp=P214_REV):
  """Direction reversals of a gain trace with a swing of amp or more (zig-zag count)."""
  n, ext, d = 0, float(g[0]), 0
  for x in g[1:]:
    x = float(x)
    if d == 0:
      if x - ext >= amp:
        d, ext = 1, x
      elif ext - x >= amp:
        d, ext = -1, x
    elif d == 1:
      if x > ext:
        ext = x
      elif ext - x >= amp:
        d, ext, n = -1, x, n + 1
    else:
      if x < ext:
        ext = x
      elif x - ext >= amp:
        d, ext, n = 1, x, n + 1
  return n


def _auc(score, label):
  """Area under the ROC curve of score against a boolean label (ties share their rank); nan without both classes."""
  label = np.asarray(label, bool)
  n1, n0 = int(label.sum()), int((~label).sum())
  if not n1 or not n0:
    return float('nan')
  _, inv, cnt = np.unique(score, return_inverse=True, return_counts=True)
  rank = (np.cumsum(cnt) - (cnt - 1) / 2.0)[inv]
  return float((rank[label].sum() - n1 * (n1 + 1) / 2.0) / (n1 * n0))


def _trail(m, k):
  """m now or on one of the k rows before."""
  return np.convolve(np.asarray(m, float), np.r_[np.zeros(k), np.ones(k + 1)], 'same') > 0


def _box(m, k):
  return np.convolve(np.asarray(m, float), np.ones(2 * k + 1), 'same') >= 2 * k + 1


def _ma(x, k):
  return np.convolve(x, np.ones(k) / k, 'same')


def p214_signals(d, res=None):
  """The rows of the p214 table. With a replay (replay_cc.py --full of the whole drive, its first configuration) the
  car's own record of every step; else the logged v28 columns on the rows of their steps; else (an archive of a build
  without them) the same law computed here from the logged torque, press marks and gain stages. src says which."""
  P = _p205(d)
  n, tq, eps = P['n'], P['tq'], P['eps']
  why = _lagged(d, 'sp_gain_why')
  if res is not None:
    rc = _replay_cc()
    if len(res['idx']) != n or 'hlg' not in res:
      raise SystemExit('p214: the replay must cover the whole drive and come from a tree with Phase 214 (--full)')
    act, dp, bus = np.asarray(res['act'][0]) > 0, np.asarray(res['dp'][0]) > 0, np.asarray(res['sw'][0], float)
    own, shift, last, sent = (np.where(act | (k < 3), g, 0.0) for k, g in enumerate(rc.gain_stages(res['gst'][0])))
    hb = np.asarray(res['hlg'][0], np.uint32)
    hb = np.stack([hb & 0xFF, (hb >> 8) & 0xFF, (hb >> 16) & 0xFF, (hb >> 24) & 0xFF]).astype(np.uint8)
    why, src = np.asarray(res['gwy'][0], np.int64), 'replay'
    press = eps | dp
  else:
    act, bus, press = P['act'], P['bus'], P['press']
    own, shift, last, sent = (_lagged_f(d, c) for _, c, _ in GAIN_STAGES)
    if not (sent > 0).any():
      sent = np.where(act, np.nan_to_num(P['gain']), 0.0)
      own = shift = last = sent
    hb = np.stack([np.rint(_lagged_f(d, 'sp_hand_conf') * 255.0), np.rint(_lagged_f(d, 'sp_hand_shadow') / 0.004),
                   np.rint(_lagged_f(d, 'sp_hand_ema') / 4.0), np.rint(_lagged_f(d, 'sp_hand_hold') / 0.004)]).astype(np.uint8)
    src = 'logged'
    if not hb.any():
      hb, src = hand_conf_law(tq, press | (np.abs(tq) >= P214_STRICT_NM), sent, act), 'computed'
  strict = press | (np.abs(tq) >= P214_STRICT_NM)
  sb = np.clip(np.floor(np.nan_to_num(sent) / 0.004 + 0.5), 0, 250).astype(np.uint8)
  return dict(P, src=src, act=act, bus=bus, press=press, strict=strict, own=own, shift=shift, last=last, sent=sent, sent_b=sb,
              why=why, conf=hb[0] / 255.0, conf_b=hb[0], shadow=hb[1] * 0.004, shadow_b=hb[1], ema=hb[2] * 4.0,
              hold=hb[3] * 0.004, hold_b=hb[3])


def _q(x, q):
  return float(np.percentile(x, q)) if len(x) else float('nan')


def p214_drive(d, res=None):
  """The Phase 214 table of one drive (see the module text). The hands-on label (hod) is read here only: it selects
  the rows of the offline table, the car's law never sees it. Raises AssertionError where the shadow gain of a light
  resting hand with no strict frame in the memory differs from the gain sent, or where it is above the gain sent."""
  S = p214_signals(d, res)
  n, v, tq, act, press, strict = S['n'], S['v'], np.abs(S['tq']), S['act'], S['press'], S['strict']
  sent, shadow, conf, hod = S['sent_b'] * 0.004, S['shadow'], S['conf'], S['hod']
  lat, busy = S['lat'], S['busy']
  F = np.abs(np.nan_to_num(S['bus'] - S['sas']))
  out = dict(src=S['src'], rows=n, active_h=float(act.sum()) / 360000.0, has_hod=bool(S['has_hod']))
  if int((S['shadow_b'] > S['sent_b']).sum()):
    raise AssertionError('p214: the shadow gain is above the gain sent on %d rows' % int((S['shadow_b'] > S['sent_b']).sum()))
  # 1 the confidence against the label, by speed
  roc = []
  for lo, hi in P214_BANDS:
    m = act & lat & (hod >= 0) & (v >= lo) & (v < hi)
    on = hod[m] > 0
    c, st = conf[m], strict[m]
    roc.append(dict(band=(lo, hi), on=int(on.sum()), off=int((~on).sum()), auc=_auc(S['conf_b'][m], on),
                    tpr0=float((c[on] > 0).mean()) if on.any() else float('nan'), fpr0=float((c[~on] > 0).mean()) if (~on).any() else float('nan'),
                    tpr5=float((c[on] >= 0.5).mean()) if on.any() else float('nan'), fpr5=float((c[~on] >= 0.5).mean()) if (~on).any() else float('nan'),
                    tprs=float(st[on].mean()) if on.any() else float('nan'), fprs=float(st[~on].mean()) if (~on).any() else float('nan')))
  out['roc'] = roc
  # 2 driver manoeuvres: press rows and the half second around them
  man = dict(n=0, rev=[0, 0, 0], teeth=[0, 0, 0], force=[0.0, 0.0, 0.0], half=[[], []])
  for a, b in _runs(np.convolve(press, np.ones(101), 'same') > 0):
    if press[a:b].sum() < 50 or not act[a:b].all() or v[a] < 15.0:
      continue
    man['n'] += 1
    o = a + int(np.argmax(press[a:b]))
    s0 = max(o - 100, 0)
    s0 = s0 + int(np.argmax(strict[s0:o + 1]))
    for k, g in enumerate((sent, shadow, S['hold'])):
      man['rev'][k] += _gain_reversals(g[a:b])
      mm = (g[a:b] > P214_TEETH) & ~press[a:b]
      man['teeth'][k] += int(mm.sum())
      man['force'][k] += float((g[a:b] * F[a:b])[mm].sum() * 0.01)
      lvl = float(sent[max(s0 - 30, 0):s0 + 1].max())
      if k < 2 and lvl >= 0.3:
        kk = np.flatnonzero(g[s0:b] <= 0.5 * lvl)
        man['half'][k].append(int(kk[0]) if len(kk) else b - s0)
  out['man'] = man
  # 3 after a let-go
  rel = dict(half=[[], []], equal=[])
  for i in (np.flatnonzero(press[:-1] & ~press[1:]) + 1).tolist():
    if i > n - 250 or i < 50 or press[i:i + 200].any() or not act[i - 20:i + 200].all() or busy[i - 50:i + 200].any() or v[i] < 30.0:
      continue
    if not (hod[i:i + 100] == 0).any() or tq[i + 20:i + 100].mean() >= 60.0:
      continue
    lvl = float(np.median(sent[i + 150:i + 200]))
    if lvl < 0.6:
      continue
    for k, g in enumerate((sent, shadow)):
      kk = np.flatnonzero(g[i:i + 200] >= 0.5 * lvl)
      rel['half'][k].append(int(kk[0]) if len(kk) else 200)
    eq = S['shadow_b'][i:i + 220] == S['sent_b'][i:i + 220]
    kk = [j for j in range(200) if eq[j:j + 20].all()]
    rel['equal'].append(kk[0] if kk else 200)
  out['rel'] = rel
  # 4 a light resting hand
  tq20 = _ma(tq, 20)
  light = _box(hod > 0, 50) & ~press & act & (tq20 >= P214_LIGHT_NM[0]) & (tq20 < P214_LIGHT_NM[1]) & (v > 30.0)
  mem = P214_MEMORY + (0 if S['src'] != 'logged' else FLAG_LAG + 2)
  clear = light & ~_trail(strict, mem)
  bad = int((S['shadow_b'][clear] != S['sent_b'][clear]).sum())
  if bad or int((S['conf_b'][clear] > 0).sum()):
    raise AssertionError('p214: a light resting hand with no strict frame in the memory: shadow != sent on %d rows, confidence > 0 on %d'
                         % (bad, int((S['conf_b'][clear] > 0).sum())))
  hrs = max(out['active_h'], 1e-9)
  lh = {}
  for nm, m in (('clear', clear), ('all', light)):
    lh[nm] = dict(rows=int(m.sum()), s_h=float(m.sum()) / 100.0 / hrs, sent=float(sent[m].mean()) if m.any() else float('nan'),
                  shadow=float(shadow[m].mean()) if m.any() else float('nan'), hold=float(S['hold'][m].mean()) if m.any() else float('nan'),
                  own=float(S['own'][m].mean()) if m.any() else float('nan'), differ=int((S['shadow_b'][m] != S['sent_b'][m]).sum()))
  out['light'] = lh
  # ... and what holds its gain down today, by speed: against the hands-off level of the band (the median gain sent on
  # label-0 rows with the 50-row mean torque under 60 and no press), the fall per stage and the laws marked
  free = lat & ~press & (_ma(tq, 50) < 60.0) & _box(hod == 0, 100) & act
  recent = _trail(strict, P214_MEMORY)
  cause = []
  for lo, hi in P214_BANDS[1:]:
    b = (v >= lo) & (v < hi)
    m, f = light & b, free & b
    if not m.any():
      cause.append(dict(band=(lo, hi), rows=0))
      continue
    ref = float(np.median(sent[f])) if f.any() else float('nan')
    w = S['why'][m]
    cause.append(dict(band=(lo, hi), rows=int(m.sum()), s_h=float(m.sum()) / 100.0 / hrs, ref=ref, sent=float(sent[m].mean()),
                      d_own=float((ref - S['own'][m]).mean()), d_shift=float((S['own'][m] - S['shift'][m]).mean()),
                      d_last=float((S['shift'][m] - S['last'][m]).mean()), d_sent=float((S['last'][m] - sent[m]).mean()),
                      zero=float((w >> 5 & 1).mean()), catch=float((w >> 6 & 1).mean()), p107=float((w >> 4 & 1).mean()),
                      last=float((w >> 9 & 1).mean()), freeze=float((w >> 10 & 1).mean()), counts=float((w >> 15 & 1).mean()),
                      recent=float(recent[m].mean()), own_low=float((S['own'][m] < ref - 0.05).mean()) if f.any() else float('nan')))
  out['cause'] = cause
  # 5 hands-off pulses
  low = free & (v > 30.0)
  ep_c = [(a, b) for a, b in _runs(low & (conf > 0))]
  ep_g = [(a, b) for a, b in _runs(low & (shadow < sent - 0.05))]
  out['off'] = dict(h=float(low.sum()) / 360000.0, conf_ep=len(ep_c), conf_rows=int((low & (conf > 0)).sum()), low_ep=len(ep_g),
                    low_rows=int((low & (shadow < sent - 0.05)).sum()),
                    deepest=float((sent - shadow)[low].max()) if low.any() else 0.0,
                    hold_rows=int((low & (S['hold'] > sent + 0.05)).sum()))
  return out


def print_p214(name, s):
  f = lambda x, p=2: '-' if x != x else ('%.' + str(p) + 'f') % x  # noqa: E731
  print(f"=== {name}: Phase 214, hand confidence with memory and its shadow gain ({s['src']}; {s['rows']} rows, {s['active_h']:.2f} h sending)")
  if not s['has_hod']:
    print('  the archive has no hands-on label: tables 1, 3, 4 and 5 select nothing')
  print('  1 confidence against the hands-on label (label: offline only)   km/h | rows on / off | AUC | conf > 0: on / off % | conf >= 0.5: on / off % | strict now: on / off %')
  for r in s['roc']:
    print(f"      {r['band'][0]:3.0f}-{r['band'][1]:3.0f} | {r['on']:7d} / {r['off']:7d} | {f(r['auc'], 3)} | {f(100 * r['tpr0'], 1)} / {f(100 * r['fpr0'], 2)} | "
          f"{f(100 * r['tpr5'], 1)} / {f(100 * r['fpr5'], 2)} | {f(100 * r['tprs'], 1)} / {f(100 * r['fprs'], 2)}")
  m = s['man']
  print(f"  2 driver manoeuvres (press rows +- 0.5 s, 50 press rows or more, sending, from 15 km/h): {m['n']}")
  print(f"      gain reversals of {P214_REV} or more: sent {m['rev'][0]}, shadow {m['rev'][1]}, hold {m['rev'][2]}")
  print(f"      gain above {P214_TEETH} on rows without a press: sent {m['teeth'][0]} rows, {m['force'][0]:.1f} deg*s of gain x |bus - wheel|; shadow {m['teeth'][1]} rows, {m['force'][1]:.1f} deg*s; "
        f"hold {m['teeth'][2]} rows, {m['force'][2]:.1f} deg*s")
  print(f"      rows from the first strict row to half the gain before it (median / P90): sent {f(_q(m['half'][0], 50), 0)} / {f(_q(m['half'][0], 90), 0)}, "
        f"shadow {f(_q(m['half'][1], 50), 0)} / {f(_q(m['half'][1], 90), 0)} (n {len(m['half'][0])})")
  r = s['rel']
  print(f"  3 after a let-go (press ends, 2 s without one, label 0 within 1 s, torque under 60): {len(r['equal'])}")
  print(f"      rows to half the settled gain (median / P90): sent {f(_q(r['half'][0], 50), 0)} / {f(_q(r['half'][0], 90), 0)}, shadow {f(_q(r['half'][1], 50), 0)} / {f(_q(r['half'][1], 90), 0)}; "
        f"rows until the shadow is the gain sent: {f(_q(r['equal'], 50), 0)} / {f(_q(r['equal'], 90), 0)}")
  print(f"  4 a light resting hand (label on +- 0.5 s, no press, 20-row mean torque {P214_LIGHT_NM[0]:.0f}-{P214_LIGHT_NM[1]:.0f}, over 30 km/h)")
  for nm, txt in (('clear', f'no strict row in the last {P214_MEMORY}'), ('all', 'all of them')):
    x = s['light'][nm]
    print(f"      {txt}: {x['rows']} rows ({x['s_h']:.0f} s/h); mean gain sent {f(x['sent'], 3)}, shadow {f(x['shadow'], 3)}, own {f(x['own'], 3)}, hold {f(x['hold'], 3)}; "
          f"rows with shadow != sent {x['differ']}" + (' (equal by construction: checked)' if nm == 'clear' else ''))
  print('    what holds it down today   km/h | s/h | hands-off level | gain sent | fall: own law / zero-offset + catch-up / to the last steps / last steps + cuts | '
        'rows %: own gain 0.05 under the level, zero-offset mark, catch-up mark, Phase 107 ratio, last step, freeze on, count freeze, a strict row in the last 1 s')
  for c in s['cause']:
    if not c['rows']:
      print(f"      {c['band'][0]:3.0f}-{c['band'][1]:3.0f} | none")
      continue
    print(f"      {c['band'][0]:3.0f}-{c['band'][1]:3.0f} | {c['s_h']:5.0f} | {f(c['ref'], 3)} | {f(c['sent'], 3)} | {f(c['d_own'], 3)} / {f(c['d_shift'], 3)} / {f(c['d_last'], 3)} / {f(c['d_sent'], 3)} | "
          f"{f(100 * c['own_low'], 0)}, {100 * c['zero']:.0f}, {100 * c['catch']:.0f}, {100 * c['p107']:.0f}, {100 * c['last']:.0f}, {100 * c['freeze']:.0f}, {100 * c['counts']:.0f}, {100 * c['recent']:.0f}")
  o = s['off']
  h = max(o['h'], 1e-9)
  print(f"  5 hands off (label 0 +- 1 s, no press, 50-row mean torque under 60, over 30 km/h): {o['h']:.2f} h; confidence above 0: {o['conf_ep']} runs "
        f"({o['conf_ep'] / h:.1f} / h, {o['conf_rows']} rows); shadow 0.05 or more under the gain sent: {o['low_ep']} runs ({o['low_ep'] / h:.1f} / h, {o['low_rows']} rows), deepest {o['deepest']:.2f}; "
        f"hold 0.05 or more above it: {o['hold_rows']} rows")
  return s


def p214(archives, replay=None, name=os.path.basename):
  out = {}
  for i, p in enumerate(archives):
    res = _load(replay[i]) if replay else None
    out[name(p)] = print_p214(name(p), p214_drive(_load_cols(p, P214_COLS), res))
  return out


P206_COLS = P205_COLS + ('yaw', 'k_plan_b', 'k_plan', 'k_plan_a', 'plan_t_ms', 'plan_age_ms', 'frame_age_ms')


P263_HELD_DEG = 2.0      # held back from the request by at least this
P263_TOL_DEG = 1.0       # the bus stands within the allowed gap plus this of the wheel: the gap holds it, not a rate limit
P263_OPPOSED_NM = 60.0   # an event is opposed with this mean raw torque against the request's side
P263_MIN_S = 0.1
P263_GAIN = 0.1          # rows below this gain are a yielding frame, not the gap
P263_AFTER_PRESS = 41    # rows from a press on: the Phase 106 press fade returns over 0.4 s in the same field


def p263_drive(d):
  """Phase 263: where the hand-lane gap (Phase 115, the fade in CarControlSP.pressFadeDeg) holds the bus back from the
  request without a press: sending, no EPS flag, no driver_pressed (nor within 0.4 s after), no blinker. Held = P263_HELD_DEG or more of the request
  not on the bus, at most the fade, while the bus stands within the allowed gap (request - wheel less the fade) of the wheel;
  a bus the panda's rate keeps short of the request farther out than that is not counted. An upper bound: the log has no
  angle without the fade, so rows in which the chain's own angle stands near the wheel (just after a latch) count as well. Rows less than 0.2 s apart are one
  event; opposed = its mean raw torque pushes against the request. HOD only describes the event. None without the columns."""
  if not {'cc_fade', 'cc_used', 'tx_step_angle', 'tx_step_gain', 'tx_step_active', 'hand_flags'} <= set(d):
    return None
  col = lambda n: np.nan_to_num(np.asarray(d[n], float))  # noqa: E731
  ang, req, fade, bus, tq = col('ang'), col('cc_used'), col('cc_fade'), col('tx_step_angle'), col('tq_s')
  side = np.sign(fade)
  send = d['lat'].astype(bool) & (col('tx_step_active') == 2) & (col('tx_step_gain') >= P263_GAIN) & np.isfinite(np.asarray(d['tx_step_angle'], float))
  press = d['pressed'].astype(bool) | ((_lagged(d, 'hand_flags').astype(int) & 2) > 0)
  held = np.minimum(np.abs(fade), (req - bus) * side)
  allowed = np.maximum((req - ang) * side - np.abs(fade), 0.0)
  m = (send & ~_prior(press, P263_AFTER_PRESS) & ~d['lb'].astype(bool) & ~d['rb'].astype(bool) & (np.abs(fade) >= P263_HELD_DEG)
       & (held >= P263_HELD_DEG) & ((bus - ang) * side <= allowed + P263_TOL_DEG))
  opp = -side * tq
  hod = np.asarray(d['hod'], float) if 'hod' in d else np.full(len(m), np.nan)
  ev = []
  for a, b in _merge_runs(m, 20, int(P263_MIN_S * 100)):
    k = np.arange(a, b)[m[a:b]]
    ev.append(dict(t=float(d['T'][a]), s=len(k) / 100.0, deg=float(held[k].max()), deg_s=float(held[k].sum() / 100.0), v=float(d['v'][a]),
                   opp=float(opp[k].mean()), opposed=bool(opp[k].mean() >= P263_OPPOSED_NM), hod0=float((hod[k] == 0).mean())))
  o = dict(events=ev, n=len(ev), n_opposed=sum(x['opposed'] for x in ev), n_free=sum(not x['opposed'] for x in ev), lat_s=float(send.sum() / 100.0))
  for key, f in (('opposed', True), ('free', False)):
    o[key + '_s'] = sum(x['s'] for x in ev if x['opposed'] == f)
    o[key + '_deg_s'] = sum(x['deg_s'] for x in ev if x['opposed'] == f)
  return o


def print_p263(name, h):
  if h is None:
    print(f'{name}: no cc_fade / cc_used / tx_step_* / hand_flags columns (route_extract v19)')
    return
  print(f"{name}: {h['lat_s'] / 60.0:.1f} min sending; the bus held {P263_HELD_DEG:.0f} deg or more back by the hand-lane gap without a press: "
        f"opposed {h['n_opposed']} events {h['opposed_s']:.1f} s {h['opposed_deg_s']:.1f} deg s, not opposed {h['n_free']} events "
        f"{h['free_s']:.1f} s {h['free_deg_s']:.1f} deg s")
  for x in h['events']:
    print(f"    {x['t']:8.2f} s {x['v']:5.1f} km/h  {x['s']:5.2f} s  up to {x['deg']:5.1f} deg  torque against the request {x['opp']:6.0f}  "
          f"HOD 0 {100.0 * x['hod0']:3.0f} %  {'opposed' if x['opposed'] else 'not opposed'}")


def _load(path):
  with np.load(path, allow_pickle=True) as z:
    return {k: z[k] for k in z.files}


def main(argv=None):
  ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
  sub = ap.add_subparsers(dest='cmd', required=True)
  s1 = sub.add_parser('p156', help='Phase 156 table per drive beside the 27 earlier drives, then the same at 40 km/h')
  s1.add_argument('archives', nargs='+')
  s1.add_argument('--no-servo', action='store_true', help='skip the wire -> MDPS-angle windows')
  s2 = sub.add_parser('p160', help='Phase 160 request RMS and paired replay, windows pooled over the drives')
  s2.add_argument('archives', nargs='+')
  s2.add_argument('--start', type=float, default=0.0, help='window start (s from the first row)')
  s2.add_argument('--seconds', type=float, default=None)
  s2.add_argument('--no-replay', action='store_true')
  s2.add_argument('--tau', type=float, default=LAT_SMOOTH_S, help='smoothing time constant of the drive\'s build (s)')
  s2.add_argument('--win-s', type=float, default=WIN_S, help='window length (s); 20.48 gives the 0.1 / 0.3 Hz lags of Phase 168')
  for nm, hl in (('p154', 'Phase 154 hold-freeze: holds, release, cap, strict ledger against the Phase 153 kill'),
                 ('p158', 'Phase 158 debounce: take-offs, dips, full shift, strict ledgers, light-hand excess')):
    sp = sub.add_parser(nm, help=hl)
    sp.add_argument('archives', nargs='+')
    sp.add_argument('--replay', nargs='*', default=None, help='replay_cc --full outputs to use instead of replaying (one per archive)')
    sp.add_argument('--slip', default=None, choices=('guard', 'logged', 'none'))
  s5 = sub.add_parser('lane', help='inner / outer margins, curve episodes, fresh grabs; --common: only GPS cells all drives share')
  s5.add_argument('archives', nargs='+')
  s5.add_argument('--common', action='store_true')
  s6 = sub.add_parser('p182', help='Phases 182-184 (car-side steps): shares, gain cuts, blocked frames, strict ledger, same corners, avoidances')
  s6.add_argument('archives', nargs='+')
  s6.add_argument('--earlier', nargs='*', default=[], help='archives of drives before the build (blocked frames, the same corner entries)')
  s6.add_argument('--replay', nargs='*', default=None, help='saved replays (--save-replay) to use instead of replaying, one per archive')
  s6.add_argument('--no-replay', action='store_true', help='log only: no ledger, sizes estimated from the logged fields')
  s6.add_argument('--save-replay', default=None, metavar='DIR', help='keep the replays there as p182_<archive>')
  s6.add_argument('--slip', default=None, choices=('guard', 'logged', 'none'))
  s7 = sub.add_parser('p205', help='Phase 205 tables: opposed hand, straight calm, hands-off gain cuts, releases, crest-aware margins, fixed places')
  s7.add_argument('archives', nargs='+')
  s7.add_argument('--place', nargs=2, action='append', default=[], metavar=('REFERENCE', 'SECONDS'),
                  help='a fixed place: a reference archive and the time of its pass there (s from its first row); may be given several times')
  s7.add_argument('--place-half-s', type=float, default=PLACE_HALF_S, help='the pass is read this long before and after that time')
  s8 = sub.add_parser('p206', help='Phase 206 entry timing: the car against the logged plan at corner entries, by speed band')
  s8.add_argument('archives', nargs='+')
  s9 = sub.add_parser('p214', help='Phase 214: the hand confidence with memory and its shadow gain against the gain sent')
  s9.add_argument('archives', nargs='+')
  s9.add_argument('--replay', nargs='*', default=None, help='replay_cc.py --full outputs of the whole drives (one per archive): the table reads the replayed record')
  s10 = sub.add_parser('p263', help='Phase 263: the bus held back from the request by the hand-lane gap without a press, opposed / not opposed')
  s10.add_argument('archives', nargs='+')
  a = ap.parse_args(argv)
  name = lambda p: os.path.basename(p)[:14]  # noqa: E731
  if a.cmd == 'p214':
    if a.replay is not None and len(a.replay) != len(a.archives):
      ap.error('--replay needs one output per archive')
    return p214(a.archives, a.replay, name)
  if a.cmd == 'p263':
    out = {name(p): p263_drive(_load(p)) for p in a.archives}
    for n, h in out.items():
      print_p263(n, h)
    return out
  if a.cmd == 'p206':
    return p206(a.archives, name)
  if a.cmd == 'p205':
    return p205(a.archives, [(p, float(t)) for p, t in a.place], a.place_half_s, name)
  if a.cmd == 'p182':
    if a.replay is not None and len(a.replay) != len(a.archives):
      ap.error('--replay needs one output per archive')
    return p182(a.archives, a.earlier, a.replay, a.no_replay, a.save_replay, a.slip, name)
  if a.cmd == 'p156':
    out = {}
    for v_min, stored in ((60.0, True), (40.0, False)):
      rows = []
      for p in a.archives:
        r = p156_row(_load(p), servo=not a.no_servo and v_min == 60.0, v_min=v_min)
        if r is not None:
          rows.append((name(p), r))
      if rows:
        print_p156(rows, stored=stored)
      else:
        print(f'no drive has 30 s of straight hands-off dry driving at {v_min:.0f} km/h and above')
      print()
      out[v_min] = rows
    return out
  if a.cmd == 'p160':
    W, outs = [], []
    for p in a.archives:
      o, w = p160_drive(_load(p), a.start, a.seconds, replay=not a.no_replay, tau=a.tau, win_s=a.win_s, tag=name(p))
      outs.append(o)
      W += w
    if a.no_replay:
      return outs
    T = p160_table(W, a.win_s)
    print_p160(T, a.win_s)
    return T
  if a.cmd in ('p154', 'p158'):
    if a.replay is not None and len(a.replay) != len(a.archives):
      ap.error('--replay needs one output per archive')
    res_all = {}
    for i, p in enumerate(a.archives):
      d = _load(p)
      if a.replay is not None:
        res = _load(a.replay[i])
      elif a.cmd == 'p154':
        res = run_replay(p, ('head', P153_KILL), ref='p153', slip=a.slip)
      else:
        res = run_replay(p, P158_CFGS, slip=a.slip)
      if a.cmd == 'p154':
        s = p154_stats(res, d)
        print_p154(name(p), s)
      else:
        s = p158_stats(res, d)
        print_p158(name(p), s)
      res_all[name(p)] = s
    return res_all
  ds = {name(p): _load(p) for p in a.archives}
  keep = keep_pos = None
  if a.common:
    for d in ds.values():
      s = lane_stats(d)
      cells, pos_cells = set(s['cells'].tolist()) - {-1}, set(s['pos_cells'].tolist()) - {-1}
      keep = cells if keep is None else keep & cells
      keep_pos = pos_cells if keep_pos is None else keep_pos & pos_cells
    print(f'GPS cells of {CELL_M:.0f} m with corner frames on every drive: {len(keep)} margin, {len(keep_pos)} position')
  out = {}
  for nm, d in ds.items():
    out[nm] = lane_stats(d, keep, keep_pos)
    print_lane(nm, out[nm])
  return out


if __name__ == '__main__':
  main(sys.argv[1:])
