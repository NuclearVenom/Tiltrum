#!/bin/bash
set -euo pipefail
container="${GZ_CONTAINER:-tw-payload-lab}"
root=$(docker exec "$container" mktemp -d /tmp/load-XXXXXX)
echo "Gazebo build: $root"
tar cf - src gazebo CMakeLists.txt qualify.cpp rate.cpp worlds.py run.py distribution.py inputs/gztest_*.csv | docker exec -i "$container" bash -ec '
    cd "$1"
    tar xf -
    source /opt/ros/jazzy/setup.bash
    cmake -S . -B build -DCMAKE_BUILD_TYPE=Release >cfg.txt
    cmake --build build -j2
    export GZ_WORKERS=4
    export SCRATCH=$(mktemp -d /dev/shm/load-XXXXXX)
    python3 -u run.py gztest all
    tar czf gztest_profiles.tar.gz -C "$SCRATCH" profiles/gztest
    rm -rf -- "$SCRATCH"
' -- "$root"
docker exec "$container" bash -ec 'cd "$1"; sha256sum src/* gazebo/* inputs/gztest*.csv *.cpp *.py CMakeLists.txt' -- "$root" | sha256sum -c - >results/gz_files.txt
docker exec "$container" bash -ec 'cd "$1";tar cf - results/gztest_*.csv gztest_profiles.tar.gz' -- "$root" | tar xf -
docker exec "$container" rm -rf -- "$root"
