#!/bin/bash
set -euo pipefail
mkdir -p build results
flags=(-std=c++17 -O3 -ffp-contract=off -fopenmp)
g++ "${flags[@]}" fast/main.cpp -o build/model
g++ "${flags[@]}" qualify.cpp -o build/qualify
if [ "$1" != learn ];then g++ "${flags[@]}" rate.cpp -o build/rate;fi
export SCRATCH=$(mktemp -d)
trap 'rm -rf "$SCRATCH"' EXIT
python3 -u run.py "$1" all
tar czf "$1"_profiles.tar.gz -C "$SCRATCH" profiles/"$1"
