#!/bin/bash
set -euo pipefail
mkdir -p build results
flags=(-std=c++17 -O3 -ffp-contract=off -fopenmp)
g++ "${flags[@]}" fast/main.cpp -o build/model
g++ "${flags[@]}" qualify.cpp -o build/qualify
g++ "${flags[@]}" rate.cpp -o build/rate
export SCRATCH="$PWD/build/cache"
mkdir -p "$SCRATCH"
for group in "$@"; do
 python3 -u run.py "$group" all
 tar czf "$group"_profiles.tar.gz --exclude='*.raw' -C "$SCRATCH" profiles/"$group"
done
