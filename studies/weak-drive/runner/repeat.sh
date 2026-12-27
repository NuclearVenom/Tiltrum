#!/bin/bash
# Run while a built Jazzy simulator folder still exists, or build a new one.
set -euo pipefail
container="${GZ_CONTAINER:-tw-payload-lab}"
root=$(docker exec "$container" mktemp -d /tmp/rep-XXXXXX)
echo "$root"
tar cf - src gazebo CMakeLists.txt qualify.cpp worlds.py distribution.py inputs/gzweak_cal.csv repeat.py | docker exec -i "$container" bash -ec '
    cd "$1";tar xf -
    source /opt/ros/jazzy/setup.bash
    if [[ -n "$2" ]];then
       mkdir build;cp "$2"/build/restart build/
    else
       cmake -S . -B build -DCMAKE_BUILD_TYPE=Release >cfg.txt
       cmake --build build -j2
    fi
    export CHECK_DIR=$(mktemp -d /dev/shm/rep-XXXXXX)
    python3 -u repeat.py
    rm -rf -- "$CHECK_DIR"
' -- "$root" "${1:-}"
docker exec "$container" bash -ec 'cd "$1";tar cf - results/repeat*.csv' -- "$root" | tar xf -
docker exec "$container" rm -rf -- "$root"
