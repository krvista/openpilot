#!/bin/bash
# suite.sh TREE OUT N : every phase test file as an own job; finished files are kept, so it can be resumed
W=$1; export O=$2; mkdir -p $O; cd $W || exit 2
export PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=.:opendbc_repo OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
ls -S phase_tests/test_*.py > $O/files.lst; rm -f $O/*.part
xargs -P $3 -I{} bash -c 'f=$O/$(basename {} .py).log; [ -e $f ] && exit 0; nice -n 8 python -B -m pytest -q -p no:cacheprovider {} > $f.part 2>&1; echo "exit $? {}" >> $f.part; mv $f.part $f' < $O/files.lst
{ grep -h "^FAILED\|^ERROR" $O/test_*.log; grep -h "^exit [1-9]" $O/test_*.log; echo "files $(ls $O/test_*.log | wc -l) of $(wc -l < $O/files.lst)"; grep -ohE "[0-9]+ (passed|failed|skipped|errors?)" $O/test_*.log | awk '{c[$2]+=$1} END{for(k in c) print k,c[k]}'; date; } > $O/done.txt
