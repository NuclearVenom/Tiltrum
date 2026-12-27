#!/bin/bash
# Run inside the Jazzy container with the project mounted at /sim.
set -eo pipefail
cd "$(dirname "$0")"
source /opt/ros/jazzy/setup.bash
mkdir -p results
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j2
case "${1:-check}" in
    check) python3 -u checks.py 2>&1 | tee results/checks.txt ;;
    smoke) python3 -u run.py smoke --n 1 --workers 1 --sub 5 --trace ;;
    all)
        python3 -u checks.py 2>&1 | tee results/checks.txt
        python3 -u run.py main --n 100 --sub 5
        python3 -u run.py population --n 1536 --sub 2
        python3 -u run.py asymmetric --n 100 --sub 5 --scenarios 056 --asym .05 --size 6
        python3 -u run.py monitor --n 100 --sub 2 --policies 0
        python3 clearance.py 2>results/clearance_times.txt | tee results/clearance_log.txt
        python3 analysis.py
        ;;
    *) python3 run.py "$@" ;;
esac
