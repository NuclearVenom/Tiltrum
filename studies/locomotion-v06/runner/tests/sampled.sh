#!/bin/bash
# Host UB diagnostic over 12 tasks on different held-out designs and loads.
set -euo pipefail
p=build/sanitized
mkdir -p "$p"/{inputs,results,build}
ln -sfn "$(realpath build/cache)" "$p/build/cache"
awk -F, 'NR==1||int($1/12)%5==int($1/60)%5' inputs/test_motion.csv >"$p"/inputs/test_motion.csv
g++ -std=c++17 -ffp-contract=off -O2 -fsanitize=undefined -fno-sanitize-recover=all -fopenmp mobile.cpp -o "$p"/mobile
(cd "$p"; ./mobile test)
awk -F, 'NR==1||int($1/12)%5==int($1/60)%5' results/test_new_motion.csv |cmp - "$p/results/test_motion.csv"
wc -l "$p/results/test_motion.csv"
