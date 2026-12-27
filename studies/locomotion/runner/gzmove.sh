#!/bin/bash
set -euo pipefail
c="${GZ_CONTAINER:-tw-payload-lab}"
d=$(cat build/gz.path)
tar cf - src gazebo CMakeLists.txt Mission.h worlds.py gzmove.py |docker exec -i "$c" bash -ec '
    cd "$1"
    tar xf -
    source /opt/ros/jazzy/setup.bash
    export SCRATCH=$(cat temp.path)
    export TMPDIR="$SCRATCH" ROS_LOG_DIR="$SCRATCH/logs"
    cmake --build build -j2
    python3 -u gzmove.py
' -- "$d"
docker exec "$c" bash -ec 'cd "$1";sha256sum src/* gazebo/* inputs/gztest_*.csv CMakeLists.txt Mission.h worlds.py gzmove.py' -- "$d"|sha256sum -c - >results/gz_files.txt
docker exec "$c" bash -ec 'cd "$1";tar cf - results/gztest_motion.csv results/gztest_pose.csv' -- "$d"|tar xf -
