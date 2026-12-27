#!/bin/bash
set -euo pipefail
container="${GZ_CONTAINER:-tw-payload-lab}"
root=$(docker exec "$container" mktemp -d /tmp/center-XXXXXX)
echo "Gazebo build: $root"
mkdir -p results build/cache
tar cf - src gazebo CMakeLists.txt qualify.cpp rate.cpp worlds.py run.py distribution.py inputs/gztest_*.csv | docker exec -i "$container" bash -ec '
    cd "$1"
    tar xf -
    source /opt/ros/jazzy/setup.bash
    export SCRATCH=$(mktemp -d /dev/shm/center-XXXXXX)
    export TMPDIR="$SCRATCH" ROS_LOG_DIR="$SCRATCH/logs"
    echo "$SCRATCH" > temp.path
    cmake -S . -B build -DCMAKE_BUILD_TYPE=Release >cfg.txt
    cmake --build build -j2
    export GZ_WORKERS=4
    python3 -u run.py gztest all
' -- "$root"
docker exec "$container" bash -ec 'cd "$1"; sha256sum src/* gazebo/* inputs/gztest*.csv *.cpp *.py CMakeLists.txt' -- "$root" | sha256sum -c - >results/gz_files.txt
docker exec "$container" bash -ec 'cd "$1";tar cf - results/gztest_*.csv' -- "$root" | tar xf -
docker exec "$container" bash -ec 'cd "$1";tar cf - -C "$(cat temp.path)" profiles/gztest' -- "$root" | tar xf - -C build/cache
tar czf gztest_profiles.tar.gz --exclude='*.raw' -C build/cache profiles/gztest
docker exec "$container" bash -ec 'cd "$1";rm -rf -- "$(cat temp.path)" "$1"' -- "$root"
