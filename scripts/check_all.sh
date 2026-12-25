#!/bin/bash
# Full check of this tree: workspace tests, then the eight fuzzers in release, on three cores.
# Usage: bash scripts/check_all.sh <label> [folder for the logs]. Ends with "verdict=ok" or "verdict=fail".
export PATH=$HOME/.cargo/bin:$PATH CARGO_BUILD_JOBS=3 RUST_TEST_THREADS=3 COSHAPE_THREADS=3
L=$1
OUT=${2:-target/check}
cd "$(dirname "$0")/.." || exit 1
mkdir -p "$OUT"
run() { nice -n 19 taskset -c 0-2 "$@"; }
run cargo test --workspace > $OUT/${L}_tests.txt 2>&1
T=$?
echo "tests exit=$T"
grep -E '^test result' $OUT/${L}_tests.txt | awk '{p+=$4; f+=$6; i+=$8} END {print "passed",p,"failed",f,"ignored",i}'
grep -E '^test .* FAILED' $OUT/${L}_tests.txt | head
if [ $T -ne 0 ]; then echo verdict=fail; exit 1; fi
run cargo build --release -q -p coreshape --example fuzz --example fuzz_features --example fuzz_blends --example fuzz_sheets --example fuzz_sweeps > $OUT/${L}_fuzzbuild.txt 2>&1 || { echo "fuzz build failed"; echo verdict=fail; exit 1; }
run cargo build --release -q -p coreshape-document --example fuzz_holes --example fuzz_sheet_metal >> $OUT/${L}_fuzzbuild.txt 2>&1 || { echo "fuzz build failed"; echo verdict=fail; exit 1; }
B=target/release/examples
# The first three use every core they're given; the rest use one each, so they go three at a time.
run $B/fuzz 2000 > $OUT/${L}_f_bool.txt 2>&1; e1=$?
SPLINES=1 run $B/fuzz 500 > $OUT/${L}_f_spl.txt 2>&1; e2=$?
run $B/fuzz_blends 200 > $OUT/${L}_f_blend.txt 2>&1; e4=$?
run $B/fuzz_features 300 > $OUT/${L}_f_feat.txt 2>&1 & p3=$!
run $B/fuzz_sheets 500 > $OUT/${L}_f_sheet.txt 2>&1 & p5=$!
run $B/fuzz_sweeps 300 > $OUT/${L}_f_sweep.txt 2>&1 & p6=$!
wait $p5; e5=$?
wait $p6; e6=$?
run $B/fuzz_holes 500 > $OUT/${L}_f_hole.txt 2>&1 & p7=$!
run $B/fuzz_sheet_metal 500 > $OUT/${L}_f_metal.txt 2>&1 & p8=$!
wait $p7; e7=$?
wait $p8; e8=$?
wait $p3; e3=$?
echo "fuzz exits: $e1 $e2 $e3 $e4 $e5 $e6 $e7 $e8"
W=0
for f in bool spl; do
  grep -E '^[A-Za-z]+ +[0-9]+ +[0-9]+ +[0-9]+ ' $OUT/${L}_f_$f.txt | sed "s/^/[$f] /"
  w=$(grep -E '^[A-Za-z]+ +[0-9]+ +[0-9]+ +[0-9]+ ' $OUT/${L}_f_$f.txt | awk '{s+=$4} END {print s+0}'); W=$((W+w))
done
for f in feat blend sheet sweep hole metal; do
  grep -E '[0-9]+ wrong' $OUT/${L}_f_$f.txt | sed "s/^/[$f] /" | cut -c1-200
  w=$(grep -oE '[0-9]+ wrong' $OUT/${L}_f_$f.txt | awk '{s+=$1} END {print s+0}'); W=$((W+w))
done
echo "total wrong=$W"
if [ $W -eq 0 ] && [ $e1 -eq 0 ] && [ $e2 -eq 0 ] && [ $e3 -eq 0 ] && [ $e4 -eq 0 ] && [ $e5 -eq 0 ] && [ $e6 -eq 0 ] && [ $e7 -eq 0 ] && [ $e8 -eq 0 ]; then echo verdict=ok; else echo verdict=fail; fi
