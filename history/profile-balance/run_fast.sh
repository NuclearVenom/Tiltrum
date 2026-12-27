#!/bin/bash
set -eo pipefail
mkdir -p build results
g++ -std=c++17 -O3 -Wall -Wextra -fopenmp fast/main.cpp -o build/fast-run
export OMP_NUM_THREADS=${OMP_NUM_THREADS:-3}
build/fast-run cal fast
build/fast-run deploy fast
build/fast-run deploy fast 20
build/fast-run deploy fast 0 64 10
python3 extensions.py
