# roadsim_cal — calibrated roadsim (report §171, evaluation standard from Phase 144)

`roadsim_cal.py` is `../sim/roadsim.py` with extra actuator-chain knobs fitted to the logs (report §171, t195).
It reads the controller constants from this tree's `openpilot/selfdrive/controls/controlsd.py` (relative to this
directory); set `RS_CONTROLSD` to read another tree. **With default parameters it is bit-identical to `../sim/roadsim.py`**
(e, wheel and margins were checked).

**Evaluation rule (STEERING_RULES §10, owner decision 12-11):** a change that touches the steering delay or the loop gain
at or above 100 km/h is judged with the presets `CAL_HI_G1` and `CAL_SMALL_G1` and with the `lagged` model (ENSEMBLE),
not with the OLD chain alone. Transients (S-bends) use `CAL_G1` / `CAL_G097` (CAL's gain 0.92 exaggerates transient error).
Compare the candidate's margins with the HEAD table below (stored in `margins_*.json`).

## Run (from the repository root or anywhere; no PYTHONPATH needed)

```
python tools/i6nv3_bench/roadsim_cal/margins.py CAL_HI_G1 CAL_SMALL_G1     # -> margins_CAL_HI_G1_CAL_SMALL_G1.json + table (4 processes, minutes)
python tools/i6nv3_bench/roadsim_cal/validate.py CAL                        # the log estimator on simulated driving
```

In Python:

```
import sys; sys.path.insert(0, "tools/i6nv3_bench/roadsim_cal"); import roadsim_cal as rs, cal
P = rs.params(**cal.PRESETS["CAL_HI_G1"])                      # add the candidate's chain / controller change here
m = rs.margins(120, P=P, ens="lagged")                          # straight 120 km/h, lagged model
print(m["gain_margin"], m["delay_margin_s"])                    # HEAD: 1.41 / 0.18
```

A candidate control law is passed as `controller=` (see the docstring of `roadsim_cal.py`); `margins.py` uses HEAD's.

## Files

| file | what |
|---|---|
| `roadsim_cal.py` | Simulator with the extra chain knobs. |
| `cal.py` | Presets. |
| `validate.py` | Runs the same window estimator on simulated driving (winding road + straight, noise on), so a preset can be compared with the log numbers through the same estimator. |
| `margins.py` | HEAD gain/delay margins at the standard scenarios: straights 50-120, curves R40-500, S-bends. Outputs `margins_*.json` and a table. |
| `margins_OLD_CAL_CAL_HI_CAL_SMALL.json`, `margins_CAL_G1_CAL_G097_CAL_HI_G1_CAL_SMALL_G1.json`, `margins_out*.txt` | HEAD margins (report §171). |

The log measurement scripts (window extraction from the route npz files, per-band fit) are not in the repository; they
stay with the report §171 work files. Their windows: hod == 0 where logged and max \|tq_s\| over ±0.5 s < 150 (< 100 on
b0-bb, which have no hod), lat, tx/mdps active, no press, blinker, lane change or pause, gain ≥ 0.5, v ≥ 25 km/h; 10.24 s
windows by speed band × wire-amplitude class; delay Td + first-order lag tau per stage, route-bootstrap CI, eq = Td + tau.

Chain in `roadsim_cal`:

command → jerk limit / CC backlash / 0.1° quantisation / TX rate (as before) → **car-controller lag CC_TAU_S** → wire → transport delay ACT_DELAY_S → MDPS lag WHEEL_TAU_S → **MDPS play MDPS_BL_DEG** → MDPS angle → **VEH_TAU_S (or a speed table)** × ACT_GAIN → path curvature.

The output-only SAS angle `sas` is `SAS_GAIN` × the lag `SAS_TAU_S` of the MDPS angle (column twist). New result arrays are `wire` and `sas`.

## Log measurement

There are 31 routes with usable windows (16 dev, 15 held-out) and 1583 windows of 10.24 s. Results below are for 0.1-1.6 Hz. Each value is eq s [95 % CI over routes], and K is the gain.

| stage | all amplitudes | large (wire sd > 0.6°) | small (< 0.25°) | old sim |
|---|---|---|---|---|
| command → wire (car controller) | 0.05 [0.05, 0.06], K 0.91 | 0.05 | 0.08 | 0 (non-linear only) |
| wire → MDPS angle | 0.17 [0.17, 0.18] (Td 0.12 + tau 0.05), K 0.96 | 0.16, K 0.98 | 0.20, K 0.84 | 0.20 (0.14 + 0.06) |
| MDPS angle → yaw curvature | 0.12 [0.11, 0.13], K 1.04 | 0.11 | 0.15 | 0.09 |
| **command → yaw curvature** | **0.33 [0.32, 0.35], K 0.91** | 0.30 [0.29, 0.32] | 0.42 [0.39, 0.44] | 0.29 |
| held-out only, command → yaw | 0.33 [0.31, 0.36] | 0.31 | 0.42 | |
| MDPS → SAS (column twist, not in the loop) | tau 0.09, K 0.89 | 0.07, K 0.92 | 0.12, K 0.69 | none |

Command → yaw by speed band, all amplitudes:

| speed | eq | K |
|---|---|---|
| 25-50 km/h | 0.33 [0.30, 0.36] | |
| 50-70 km/h | 0.34 [0.33, 0.35] | |
| 70-90 km/h | 0.31 [0.29, 0.34] | |
| 90-110 km/h | 0.37 [0.34, 0.39] | 0.81 |
| ≥ 110 km/h | not measurable (1 window) | |

Static twist: ang − mdps_ang ≈ 0.0024° per tq_s unit − 0.065 to −0.083° per MDPS Nm + 2 % of the angle. This holds on c7, b6, a1 and ca.

Validation through the same estimator on the simulator:

| preset | command → yaw | wire → MDPS |
|---|---|---|
| OLD | 0.30-0.31 | 0.19 |
| CAL | 0.33-0.35 | 0.15-0.16 |
| CAL + MDPS_BL 0.1 | 0.36 | 0.17 |

On large windows the closed-loop bias of the estimator is small. The simulator produces almost no small-amplitude windows: its straight-road weave is larger than the real one. So the small-amplitude numbers are not reproduced, and the MDPS play is not identified (0.1° is a guess).

**Why §170 found "+0.2 s".** It compared wire with the **SAS** angle, which adds 0.07-0.13 s of column twist that is not in the loop. It also used small-signal straight-road windows in the 1-6 s band, where low-frequency closed-loop effects and play dominate. The loop-relevant chain to yaw is only +0.04 s slower than the old sim (CI +0.03 to +0.06). It is +0.08 s at 90-110 km/h and +0.13 s for sub-0.25° motion.

## Presets (`cal.py`)

| preset | eq | gain | what it represents |
|---|---|---|---|
| OLD | 0.29 | 1.0 | `../sim/roadsim.py` chain |
| CAL | 0.335 | 0.92 | fitted gain |
| CAL_G1 | 0.335 | 1.0 | CAL with gain 1.0 |
| CAL_G097 | 0.335 | 0.97 | CAL with the §161 steady-arc MDPS-frame ratio |
| CAL_HI_G1 | 0.40 | 1.0 | 90-110 km/h band and CI tops |
| CAL_SMALL_G1 | 0.42 | 1.0 | sub-0.25° linear stand-in |
| CAL_BLx | | | adds MDPS play x° |

The gain-1 variants isolate the effect of the delay.

The fitted K 0.92 is band-limited (0.1-1.6 Hz). In steady arcs §161 found 0.97, and paramsd learns the steer ratio. Treat 0.92 as a lower edge.

With 0.92, the R60 S-bend at 40 km/h tracks badly: 1.0 m peak versus 0.42 m with OLD. That comes from the gain, not the delay. Use G1 or G097 for transients.

## HEAD margins (`margins_out.txt`, `margins_out_g1.txt`)

Values are extra delay s / gain factor. The linear chain is used, with no noise. Delay margin is the delay added on top of each preset's own chain.

| scenario | model | OLD | CAL_G1 | CAL_HI_G1 | CAL_SMALL_G1 |
|---|---|---|---|---|---|
| straight 60 | nominal | 0.53 / 3.54 | 0.50 / 3.16 | 0.44 / 2.61 | 0.42 / 2.50 |
| straight 100 | nominal | 0.44 / 2.72 | 0.40 / 2.45 | 0.33 / 2.07 | 0.33 / 2.01 |
| straight 120 | nominal | 0.37 / 2.39 | 0.33 / 2.18 | 0.27 / 1.85 | 0.25 / 1.79 |
| straight 120 | stiff | 0.29 / 2.01 | 0.25 / 1.85 | 0.20 / 1.57 | 0.18 / 1.52 |
| straight 120 | lagged | 0.27 / 1.79 | 0.23 / 1.63 | 0.18 / 1.41 | 0.16 / 1.36 |
| curve R500 @100 | nominal | 0.34 / 2.49 | 0.30 / 2.24 | 0.25 / 1.86 | 0.23 / 1.78 |
| curve R500 @100 | lagged | 0.25 / 1.83 | 0.20 / 1.64 | 0.15 / 1.40 | 0.13 / 1.34 |
| curve R250 @80 | lagged | 0.30 / 2.08 | 0.26 / 1.89 | 0.19 / 1.59 | 0.17 / 1.53 |
| curve R40-80 @30-50 | all models | ≥ 0.35 / ≥ 1.48 | ≥ 0.35 / ≥ 1.48 | ≥ 0.30 / ≥ 1.48 | ≥ 0.28 / ≥ 1.48 |

The gain margin of 1.48 at R40 is the same in every preset. It is the existing tight-curve limit.

S-bends use a peak-doubling or non-decaying criterion. This is a transient criterion, not a stability one. Even OLD/lagged is only 0.09-0.15 s, and the calibrated presets are not worse than OLD under the lagged model.

Non-linear weave with no noise (`rs.limit_cycle`):

| preset | 100-120 km/h |
|---|---|
| OLD | 7-9 cm |
| CAL_G1 | 8-10 cm |
| CAL_HI_G1 | 9-12 cm |
| + MDPS play 0.1° | 11-13 cm |

## MDPS step limit (Phase 146, report 178)

The ADAS controller re-sends op's request to the MDPS (0xCB) in steps of at most about 2.3 deg per 10 ms frame, about two
frames later (report 177 ccnc-2: b6-5 rlog, n3 83 routes; sunnypilot's "MDPS 2.33 deg step check"). Options:

| knob | default | what |
|---|---|---|
| `MDPS_STEP_DEG` | 0 (off) | per-frame slew of the request after the wire; non-linear chain only (`LINEAR` drops it like the other rate limits) |
| `MDPS_RELAY_FRAMES` | 0 | frames of relay delay added on top of `ACT_DELAY_S` |

`simulate()` returns `mdps_step_frames` (frames where the limit bound). Presets `<preset>_STEP` (2.3 deg) and
`<preset>_STEP_R2` (2.3 deg + 2 frames) exist for CAL, CAL_G1, CAL_HI_G1 and CAL_SMALL_G1. The fitted wire -> MDPS delay
already contains the relay, so `_STEP` is the reference and `_STEP_R2` is a sensitivity case.

Result: the HEAD margins do not change. They use the linear chain (108 of 108 values of `CAL_HI_G1_STEP` /
`CAL_SMALL_G1_STEP` equal the table above), and in non-linear runs (S-bends 20-80 km/h, curves R20 @25 and R560 @70, straight
110 km/h; nominal and lagged) the limit never binds because the sim's TX rate limit is tighter. `_STEP_R2` lowers the
delay margins by 0.02-0.04 s (straight 120 lagged 0.18 -> 0.16 / 0.16 -> 0.14, R500 lagged 0.15 -> 0.13 / 0.13 -> 0.11).
Stored in `margins_CAL_HI_G1_STEP_CAL_SMALL_G1_STEP_CAL_HI_G1_STEP_R2_CAL_SMALL_G1_STEP_R2.json`. With the defaults the
simulator is bit-identical to before.

## Limits

- The estimator is open-loop (H = Sxy/Sxx) on closed-loop data. On the simulator it is unbiased for large windows; small windows are unverified.
- There is no data at 110 km/h or above. Margins at 110/120 are extrapolated.
- 90-110 km/h rests on only 4 routes per group (b4, b5, b6, c7, c8 dominate).
- Yaw comes from liveLocationKalman, so its filter delay is inside the "vehicle" stage.
- The b0-bb routes use a torque-only hands-off rule.
- The MDPS play value is a guess.
- The real car controller's wire can step up to 5 deg per frame (TX governor, re-anchor); the sim's chain cannot, so the
  MDPS step limit only matters for a candidate controller that steps the wire.
- Driver hands, aligning moment, and the ACI gain below 1 are not modelled. Hands-off gain is 0.84-0.95.
