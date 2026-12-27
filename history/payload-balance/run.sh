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
    g++ -std=gnu++11 -Os -Wall -Wextra tests_traction.cpp -o build/tests_traction
    build/tests_traction | tee results/traction_tests.txt
    python3 -u checks.py 2>&1 | tee results/checks.txt
    python3 -u traction_replay.py ;;
  smoke) python3 -u run.py smoke --n 1 --workers 1 --trace --asym .05 ;;
  all)
    sha256sum src/TwoWheelPayload.h | tee results/controller.sha256
    sha256sum src/TwoWheelLoad.h | tee results/traction.sha256
    python3 -u run.py baseline --fresh --policies 2
    python3 -u run.py updated --fresh --policies 4
    python3 -u run.py prior --prior --policies 4
    python3 -u run.py ablation --fresh --policies 56 --scenarios 46 --size 8
    python3 -u run.py confirm_old --confirm --policies 2
    python3 -u run.py confirm_new --confirm --policies 7 --binary build/traction
    sha256sum -c results/traction.sha256
    sha256sum -c results/controller.sha256
    ;;
  *) python3 -u run.py "$@" ;;
esac
