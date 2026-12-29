#!/bin/bash
# fetch_extract.sh DRIVE : fetch the rlogs of one drive into an own object store, extract them, remove the raw data.
# LOGS = clone of the log repository (git clone --filter=blob:none --no-checkout --depth=1), TREE = checkout with route_extract.py,
# OUT = folder for the archives, SCRATCH = folder for the raw data while it is read
set -u
r=${1:?drive}; O=${OUT:?}/$r.npz; [ -e "$O" ] && exit 0
T=${SCRATCH:?}/drive_$r; mkdir -p "$SCRATCH"; mkdir "$T" || { echo "$T exists: remove it first"; exit 1; }
clean() { rm -r "${SCRATCH:?}/drive_${r:?}"; }
mkdir -p "$T/obj/info" "$T/wt"; echo "${LOGS:?}/.git/objects" > "$T/obj/info/alternates"
cd "$T/wt" || exit 1
g() { GIT_OBJECT_DIRECTORY=$T/obj GIT_INDEX_FILE=$T/idx GIT_WORK_TREE=$T/wt GIT_DIR=$LOGS/.git git "$@"; }
g ls-tree -r HEAD drivelog/ | grep -- "_$r--" | cut -f2 > "$T/l"
for k in 1 2 3; do g checkout HEAD --pathspec-from-file="$T/l" > "$T/err" 2>&1 && break; sleep 5; done
n=$(ls "$T/wt/drivelog" | wc -l)
if [ "$n" != "$(wc -l < "$T/l")" ]; then echo "FETCH $r: $n of $(wc -l < "$T/l")"; tail -2 "$T/err"; clean; exit 1; fi
cd "${TREE:?}" && PYTHONPATH=.:opendbc_repo PYTHONDONTWRITEBYTECODE=1 OMP_NUM_THREADS=1 nice -n 10 python -B tools/i6nv3_bench/route_extract.py "$r" "$O" "$T/wt/drivelog" 2>&1 | tail -3
clean
