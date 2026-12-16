"""roadsim_cal/cal.py - chain presets for roadsim_cal (log fit of report 171, see README.md).
All values are 'curvature-sign' and use roadsim's DEG_PER_K table; eq = low-frequency phase delay command -> path curvature.
  OLD       the chain of tools/i6nv3_bench/sim/roadsim.py: eq 0.29 s (0.14 + 0.06 + 0.09), gain 1.0
  CAL       log fit, all hands-off windows, 31 routes (dev + held-out): car controller lag 0.05, MDPS 0.13 + 0.035,
            vehicle 0.12 -> eq 0.335 s (log kc->ky 0.33 [0.32, 0.35]); delivered/commanded 0.92 (log 0.91 [0.88, 0.93]);
            MDPS play MDPS_BL_DEG (fit to the small-amplitude windows through validate.py); column twist (output only)
  CAL_HI    upper edge: the slowest speed band (90-110 km/h, log 0.37 [0.34, 0.39]) and the CI tops -> eq 0.40 s
  CAL_SMALL linear stand-in for sub-0.25 deg wire motion (straight-road weave): eq 0.42 s (log small windows 0.42 [0.39, 0.44])
"""
OLD = {}
CAL = dict(CC_TAU_S=0.05, ACT_DELAY_S=0.13, WHEEL_TAU_S=0.035, VEH_TAU_S=0.12, ACT_GAIN=0.92, MDPS_BL_DEG=0.0,
           SAS_TAU_S=0.09, SAS_GAIN=0.89)
CAL_HI = dict(CAL, CC_TAU_S=0.08, ACT_DELAY_S=0.15, WHEEL_TAU_S=0.045, VEH_TAU_S=0.125)
CAL_SMALL = dict(CAL, CC_TAU_S=0.08, ACT_DELAY_S=0.16, WHEEL_TAU_S=0.04, VEH_TAU_S=0.14, ACT_GAIN=0.86)
PRESETS = dict(OLD=OLD, CAL=CAL, CAL_HI=CAL_HI, CAL_SMALL=CAL_SMALL)
for _b in (0.1, 0.2, 0.3, 0.4):
  PRESETS[f"CAL_BL{_b:.1f}"] = dict(CAL, MDPS_BL_DEG=_b)
# gain-neutral variants: the same delays with delivered/commanded 1.0 (isolates the delay effect) and 0.97 (steady-arc
# MDPS-frame ratio of report 161)
PRESETS["CAL_G1"] = dict(CAL, ACT_GAIN=1.0)
PRESETS["CAL_G097"] = dict(CAL, ACT_GAIN=0.97)
PRESETS["CAL_HI_G1"] = dict(CAL_HI, ACT_GAIN=1.0)
PRESETS["CAL_SMALL_G1"] = dict(CAL_SMALL, ACT_GAIN=1.0)
# Phase 146 (report 178): the MDPS / ADAS DRV per-frame step limit (~2.3 deg / frame, roadsim_cal MDPS_STEP_DEG). The fitted
# wire -> MDPS delay already contains the DRV relay, so the _STEP presets add no delay; _STEP_R2 is the sensitivity case
# that adds the measured ~2-frame relay on top (as if the fit had not contained it).
for _k in ("CAL", "CAL_G1", "CAL_HI_G1", "CAL_SMALL_G1"):
  PRESETS[_k + "_STEP"] = dict(PRESETS[_k], MDPS_STEP_DEG=2.3)
  PRESETS[_k + "_STEP_R2"] = dict(PRESETS[_k], MDPS_STEP_DEG=2.3, MDPS_RELAY_FRAMES=2)
