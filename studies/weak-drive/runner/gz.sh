#!/bin/bash
set -euo pipefail
container="${GZ_CONTAINER:-tw-payload-lab}"
root=$(docker exec "$container" mktemp -d /tmp/safety-XXXXXX)
echo "For this run the Gazebo folder is $root"
tar cf - src gazebo CMakeLists.txt qualify.cpp worlds.py run.py distribution.py inputs/gazebo_*.csv inputs/gzweak_*.csv inputs/gzfault_cal.csv | docker exec -i "$container" bash -ec '
    cd "$1"
    tar xf -
    source /opt/ros/jazzy/setup.bash
    cmake -S . -B build -DCMAKE_BUILD_TYPE=Release >cfg.txt
    cmake --build build -j2
' -- "$root"
for job in 'gazebo single' 'gzfault stress' 'gzweak all'; do
    set -- $job
    docker exec "$container" bash -ec '
        cd "$1"
        source /opt/ros/jazzy/setup.bash
        export GZ_WORKERS=4
        export SCRATCH=$(mktemp -d /dev/shm/bench-XXXXXX)
        python3 -u run.py "$2" "$3"
        tar czf "$2"_profiles.tar.gz -C "$SCRATCH" profiles/"$2"
        rm -rf -- "$SCRATCH"
    ' -- "$root" "$1" "$2"
    docker exec "$container" bash -ec 'cd "$1";tar cf - results/"$2"_*.csv "$2"_profiles.tar.gz' -- "$root" "$1" | tar xf -
done
docker exec "$container" rm -rf -- "$root"
