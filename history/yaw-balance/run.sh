#!/bin/bash
set -eo pipefail
cd "$(dirname "$0")"
source /opt/ros/jazzy/setup.bash
mkdir -p results
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release >work-config.log
cmake --build build -j2
case "${1:-check}" in
  check)
    g++ -std=gnu++11 -Os -Wall -Wextra tests.cpp -o build/tests
    build/tests | tee results/tests.txt
    python3 -u checks.py 2>&1 | tee results/checks.txt ;;
  smoke) python3 -u run.py smoke --n 1 --workers 1 --trace --asym .05 ;;
  all)
    sha256sum src/TwoWheelYaw.h | tee results/controller.sha256
    python3 -u run.py mismatch --scenarios 056 --asym .05 --size 6
    python3 -u run.py feedback --scenarios 056 --asym .05 --size 6 --policies 3
    python3 -u run.py nominal
    python3 -u run.py unseen --fresh --policies 12 --size 8
    sha256sum -c results/controller.sha256
    ;;
  *) python3 -u run.py "$@" ;;
esac
