# Replay comparison of two builds on recorded drives

Open loop: the car, the driver and the model are the recording's, the real controlsd (`state_control`) and the real car controller
of the tree in the working directory answer them frame by frame, and the real panda safety code checks every LKAS_ALT. The wheel
does not react to a changed request; use the closed-loop rig for that.

    export REPLAY_ARCHIVES=...   folder of the drives extracted with tools/i6nv3_bench/route_extract.py (v31)
    export REPLAY_OUT=...        folder for the results
    python stretches.py $REPLAY_OUT/stretches.txt                      choose the standard stretches (fixed rules, no random numbers)
    run_arms.sh TREE base 2                                            all stretches as shipped -> $REPLAY_OUT/base/on/*.npz
    run_arms.sh TREE new 2 on off:NEW_SWITCH=False cc_off:CC.NEW=False rip0:@0.1,0 rip1:@0.1,0.333 rip2:@0.1,0.667
    python ident.py  $REPLAY_OUT/new/off $REPLAY_OUT/base/on           is the switch off bit-identical?
    python ledger.py $REPLAY_OUT/new/on  $REPLAY_OUT/base/on           more gain or force on a hand?
    python ledger.py $REPLAY_OUT/new/rip0 $REPLAY_OUT/base/on          the same for a purposeless ripple of 0.1 deg
    python against_record.py $REPLAY_OUT/base/on                       replay against what the car sent on the road
    cd TREE; PYTHONPATH=.:opendbc_repo python .../arm.py OUT.npz ARM DRIVE:A-B [NAME=value] [CC.NAME=value] [--ripple DEG,PHASE[,HZ]]

NAME is a constant of controlsd (or drive_helpers), CC.NAME one of CarControllerParams. A constant that other constants are
computed from when the module is loaded does not change those. PHASE is in cycles, HZ defaults to 0.3.

Columns of a result (one row per 100 Hz frame, idx = row of the archive): bus (deg), gain, on (active bit), request (controlsd's
wheel angle), driver_pressed, share / share_part / share_inner / share_why (lane share handed to the car controller, its parts and
reasons), share_bus / share_flags (on the bus), lane_p / lane_i / lane_e / lane_f (lane terms, 1e-5 1/m), lane_w (avoidance
weight), corner_add, press_fade, hand_gap; msg_crc (all messages), state_hash (controller outputs), ctl_crc (CarControl, lateral log,
curvature state); panda (1 accepted, 0 refused, -1 no message; a refused frame is handed back as tx_rejected); and from the
recording v, ang (MDPS), ang2 (STEERING_ANGLE_2), tq, flag, blink, lcs.

What is not the recording: the archives hold the model's action, the own lane lines at 0 / 12 / 18.75 m, probabilities, std, road
edges and lane-change state, not its plan nor the lines further ahead. replay_lib.rebuild_models rebuilds these from what followed.
Two builds see the same input, so the comparison of builds is not touched; the size of an effect that lives on the plan (PLAN_SMOOTH,
lane terms) is approximate. Position std is a constant 0.01, the learned MDPS offset is the recorded one. The controller
state starts fresh at the start of each stretch, but for the lane integral: it starts from the recorded request (start_integral).
