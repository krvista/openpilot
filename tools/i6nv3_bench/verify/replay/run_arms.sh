#!/bin/bash
# run_arms.sh TREE TAG N [ARM[:NAME=value[,NAME=value...]] ...]
# The standard stretches through TREE: the arm 'on' (as shipped) and one arm per switch set, N processes at a time.
#   run_arms.sh ~/tree new 2 on keep_off:CC.GRAB_GAIN_PAUSE_KEEP=False smooth_off:PLAN_SMOOTH=False rip0:@0.1,0,0.3
# '@DEG,PHASE[,HZ]' instead of switches = that ripple on the request. Without an arm: on.
# Environment: REPLAY_ARCHIVES (drives), REPLAY_OUT (results: REPLAY_OUT/TAG/ARM/STRETCH.npz), REPLAY_LIST (default: stretches.txt
# in REPLAY_OUT). Resumable: a finished stretch is kept; a result gets its name only when it is complete.
here=$(cd "$(dirname "$0")" && pwd); T=$(cd "$1" && pwd) || exit 2; tag=$2; N=${3:-1}; shift 3
: "${REPLAY_ARCHIVES:?}" "${REPLAY_OUT:?}"
export PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=.:opendbc_repo OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
L=${REPLAY_LIST:-$REPLAY_OUT/stretches.txt}; O=$REPLAY_OUT/$tag; mkdir -p "$O"; [ $# = 0 ] && set -- on
[ -s "$L" ] || { echo "no list $L"; exit 2; }
if [ -e "$O/stretches.txt" ]; then cmp -s "$L" "$O/stretches.txt" || { echo "$O holds the results of another list"; exit 2; }; else cp "$L" "$O/stretches.txt"; fi
export REPLAY_PANDA=$O/libsafety.so
cd "$T" || exit 2
[ -e "$REPLAY_PANDA" ] || python -B -c "import sys; sys.path.insert(0, '$here'); import replay_lib as r; r.build_panda('$REPLAY_PANDA')" || exit 2
one() {   # HERE OUT N LIST NAME PART SWITCHES
  local a=() s=()
  case $7 in @*) a=("--ripple=${7#@}") ;; ?*) IFS=, read -r -a s <<< "$7" ;; esac
  nice -n 10 python -B "$1/arm.py" --list --part "$6/$3" "${a[@]}" "$2" "$5" "$4" "${s[@]}" >> "$2/$5.$6.log" 2>&1
}
export -f one
for arm in "$@"; do
  name=${arm%%:*}; sw=; [ "$name" != "$arm" ] && sw=${arm#*:}
  for i in $(seq 0 $((N - 1))); do printf '%s\0' "$here" "$O" "$N" "$O/stretches.txt" "$name" "$i" "$sw"; done
done | xargs -0 -n 7 -P "$N" bash -c 'one "$@"' _
want=$(grep -vc '^#\|^$' "$L"); bad=0
for arm in "$@"; do name=${arm%%:*}; got=$(find "$O/$name" -name '*.npz' 2>/dev/null | wc -l); echo "$tag/$name $got of $want"; [ "$got" = "$want" ] || bad=1; done
exit $bad
