#!/bin/bash
# Optional argument is an extracted copy of the earlier active-balance study.
set -euo pipefail
old="${1:?Path to original active-balance}"
scratch=$(mktemp -d)
trap 'rm -rf "$scratch"' EXIT
g++ -std=c++17 -O3 -ffp-contract=off -fopenmp "$old/fast/main.cpp" -o build/control
export OMP_NUM_THREADS=1
for exe in control model; do
    d=$scratch/$exe
    mkdir "$d"
    build/$exe inputs/dev_cal.csv "$d/fit.csv" 4 "$d" - 0 5
    build/$exe inputs/dev_deploy.csv "$d/deploy.csv" 6 "$d" - 0 5
done
diff -qr "$scratch/control" "$scratch/model"
echo "Original and refactored four-parameter fit, raw profiles, diagnostics and Lite deployment CSVs match on 192 development designs." | tee results/regression.txt
