# Closed-loop road test

The real lateral code of a tree (controlsd and the car controller) steers a simulated car over recorded roads. Use it to
compare two trees or a switch: wheel movement by road class, turn-in, and the curb test per bend.

## Use

```
export REFEREE_RX=<folder with the drives of route_extract.py>  REFEREE_WORK=<folder for results>  TREE=<tree to test>
python roads.py                       # road pieces from the drives; run again after new drives: it only adds
python fit.py                         # wheel, car and model answer -> fit.json; keep it fixed while comparing
python run.py REC --recorded --set all
python run.py NOW --set quick --jobs 2                 # today
python run.py NEW --set quick --jobs 2 --tree DIR      # a candidate tree, or --sw NAME=VALUE for a switch
python score.py NOW NEW               # ratios NEW / NOW per road class, index with 95 % interval, turn-in delay
python curb.py NOW NEW                # curb test R3 per bend; exit code 1 when a bend fails
python check.py REC NOW               # how far the simulation is from the recording
```

Sets: `quick`, `tun` (two thirds of the drives), `held` (the rest, for the last check only), `all`. Curb test: repeat with
`--seed 0/1/2`, `--delay 100/150`, `--weak 0.35`, `--jump 0.4`, `--slow 0.4`, `--push 0.3`; both runs with the same options.
Uncertain lines: `--weak 0.6 --weak-std 0.3 --weak-err 3` (probability, stated uncertainty and real reading error of one
line in 6 s out of 15 s). The definitions (road classes, measures, curb rule) are at the top of score.py and curb.py, the
model of car and plan at the top of loop.py. Speed: about 18 s of road per second and core.

## What it cannot tell

- The network is not run again. Its answer to the car's place is a linear fit (offset and heading); the plan beyond the
  action time is built from the driven path, only its slope around the action time was checked against logs.
- Differences under about 2 cm in one bend, the real distance to a curb (the lines are camera readings), hands on the
  wheel, blinkers, lane changes, speeds and roads that are not in the drives.
- Hands-off pieces only: places where the driver took over are missing, so the hardest bends are under-represented.
- Road shocks, wind and the 0.1 deg grid of the wheel sensor above about 0.3 Hz are not simulated: wheel travel and jerk
  are lower than recorded. Use ratios, not levels.
- Pieces need both lines at 0.5 or more; weak lines exist only through the options.

## Validation (51 drives, 35 with usable roads: 367 pieces, 279 min; 9.5 min scored in compound bends, 44 single, 193 straight)

| Check | Result |
|---|---|
| Fitted wheel (bus to wheel) | 0.15 s delay + 0.06 s lag, gain 0.93, 3 % of the variance not explained |
| Fitted model answer | 0.51 m/s2 per m of offset; 0.69 / 0.80 / 0.97 / 1.08 m/s2 per m/s sideways at 44 / 61 / 81 / 105 km/h |
| Offset, recorded / simulated with the build that drove (78 min) | compound 12.9 / 14.2, single 10.7 / 11.2, straight 6.5 / 6.6 cm rms |
| Difference of the two at the same moment | 6.9 / 8.2 / 3.9 cm rms, worst road 16 cm |
| Wheel travel, simulated against recorded | -4 / -12 / -11 % |
| Same run twice, one or two processes | identical |
| PLAN_SMOOTH on against off, all roads | wheel travel straight -19.1 % [-22.0, -16.6], single -4.6, compound -1.7; sway on straights +18.6 % |
| Index | straight -6.0 [-7.8, -4.6], single -2.3 [-4.4, -0.4], compound -2.0 [-3.7, -0.9] % |
| Curb test, PLAN_SMOOTH on against off | 239 bends, 0 fail; quick set with seeds 1 / 2 and six disturbances: 42 bends each, 0 fail |

The quick set has only 5-6 min per class: its index interval is about +-3 % (compound), +-4 to 9 % (single) and
+-5 to 10 % (straight). It finds large effects and curb failures; check small gains on `all`, then once on `held`.
