#!/bin/bash
set -euo pipefail
python3 stress.py
if [[ "${1:-all}" != gz ]];then
  (cd build/stress;mkdir -p build;ln -sfn ../../cache build/cache
   g++ -std=c++17 -O3 -ffp-contract=off -fopenmp mobile.cpp -o build/mobile
   build/mobile test)
  cp build/stress/results/test_motion.csv results/test_stress.csv
fi
if [[ "${1:-all}" != fast ]];then
  c="${GZ_CONTAINER:-tw-payload-lab}"
  d=$(cat build/gz.path)
  (cd build/stress;tar cf - gazebo src CMakeLists.txt rate.cpp qualify.cpp worlds.py Mission.h gzmove.py inputs/gztest_motion.csv)|docker exec -i "$c" bash -ec '
    cd "$1"
    export SCRATCH="$(cat temp.path)/stress"
    mkdir -p "$SCRATCH" stress/results
    ln -sfn ../profiles "$SCRATCH/profiles"
    cd stress;tar xf -
    source /opt/ros/jazzy/setup.bash
    export TMPDIR="$SCRATCH" ROS_LOG_DIR="$SCRATCH/logs"
    cmake -S . -B build -DCMAKE_BUILD_TYPE=Release >cfg.txt
    cmake --build build -j2
    python3 -u gzmove.py
  ' -- "$d"
  docker exec "$c" cat "$d/stress/results/gztest_motion.csv" >results/gztest_stress.csv
  (cd build/stress; docker exec "$c" bash -ec 'cd "$1/stress";sha256sum src/* gazebo/* inputs/gztest_motion.csv CMakeLists.txt Mission.h worlds.py gzmove.py' -- "$d"|sha256sum -c - )>results/gz_stress_files.txt
fi
