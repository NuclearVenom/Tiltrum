#!/bin/bash
set -euo pipefail
export OMP_NUM_THREADS=${OMP_NUM_THREADS:-4}
mkdir -p build results
g++ -O3 -std=c++17 -ffp-contract=off -fopenmp fast/main.cpp -o build/model
g++ -O3 -std=c++17 qualify.cpp -o build/qualify
export SCRATCH=$(mktemp -d)
trap 'rm -rf -- "$SCRATCH"' EXIT
for group in reduced fresh weak fault;do
    case "$group" in
        reduced)
        python3 -u run.py reduced single
        mkdir -p "$SCRATCH/regression"
        build/model inputs/reduced_cal.csv "$SCRATCH/check.csv" 8 "$SCRATCH/regression" - 0 5
        sed 's/,8,/,9,/' "$SCRATCH/check.csv" |cmp - results/reduced_legacy_fit.csv
        echo 'Original calibration outputs match on the reduced regression panel.';;
        fault) python3 -u run.py "$group" stress;;
        *) python3 -u run.py "$group" all;;
    esac
    tar czf "${group}_profiles.tar.gz" -C "$SCRATCH" "profiles/$group"
done
