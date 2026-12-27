#!/bin/bash
set -euo pipefail
container="${GZ_CONTAINER:-tw-payload-lab}"
if [[ -n "${1:-}" ]];then
    docker exec "$container" cat "$1"/results/gztest_capacity.csv >results/gztest_capacity.csv
fi
for panel in test gztest;do python3 repeat.py "$panel" make;done
p=$(mktemp -d)
trap 'rm -rf "$p"' EXIT
tar xzf test_profiles.tar.gz -C "$p"
build/model inputs/test_extra.csv results/test_extra.csv 10 "$p"/profiles/test/single/approved - 0 5
dir=$(docker exec "$container" mktemp -d /tmp/extra-XXXXXX)
echo "Gazebo supplementary directory $dir"
tar cf - src gazebo CMakeLists.txt qualify.cpp rate.cpp worlds.py run.py distribution.py inputs/gztest_extra.csv repeat.py | docker exec -i "$container" bash -ec '
    cd "$1";tar xf -
    source /opt/ros/jazzy/setup.bash
    mkdir results build
    if [[ -n "$2" ]];then
       cp "$2"/build/restart build/
       cp -r "$3"/profiles/gztest/single/approved .
    else
       cmake -S . -B build -DCMAKE_BUILD_TYPE=Release >cfg.txt
       cmake --build build -j2
    fi
' -- "$dir" "${1:-}" "${2:-}"
if [[ -z "${1:-}" ]];then
    docker exec -i "$container" bash -ec 'cd "$1";tar xzf - profiles/gztest/single/approved;mv profiles/gztest/single/approved .' -- "$dir" <gztest_profiles.tar.gz
fi
docker exec "$container" bash -ec '
    cd "$1"
    source /opt/ros/jazzy/setup.bash
    export SCRATCH=$(mktemp -d /dev/shm/extra-XXXXXX)
    export PROFILE_DIR="$1/approved"
    export VALIDATE=""
    python3 -u repeat.py gztest run
    rm -rf -- "$SCRATCH"
' -- "$dir"
docker exec "$container" cat "$dir"/results/gztest_extra.csv >results/gztest_extra.csv
docker exec "$container" rm -rf -- "$dir"
