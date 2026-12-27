#!/bin/bash
set -eo pipefail
root="${GZ_DIR:-/wk/five26}"
container="${GZ_CONTAINER:-tw-payload-lab}"
tar cf - src gazebo CMakeLists.txt qualify.cpp worlds.py run.py distribution.py inputs/gazebo_*.csv | docker exec -i "$container" bash -ec '
    mkdir -p "$1";cd "$1"
    tar xf -
    source /opt/ros/jazzy/setup.bash
    cmake -S . -B build -DCMAKE_BUILD_TYPE=Release >cfg.txt
    cmake --build build -j2
    export GZ_WORKERS=4
    export SCRATCH=$(mktemp -d /dev/shm/bench-XXXXXX)
    python3 -u run.py gazebo all
    tar czf gazebo_profiles.tar.gz -C "$SCRATCH" profiles/gazebo
    rm -rf -- "$SCRATCH"
' -- "$root"
docker exec "$container" bash -ec 'cd "$1";tar cf - results/gazebo_*.csv gazebo_profiles.tar.gz' -- "$root" | tar xf -
