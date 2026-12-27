#!/bin/bash
set -euo pipefail
c="${GZ_CONTAINER:-tw-payload-lab}"
mkdir -p build results build/cache
d=$(docker exec "$c" mktemp -d /tmp/move-XXXXXX)
echo "$d" >build/gz.path
tar cf - src gazebo CMakeLists.txt Mission.h qualify.cpp rate.cpp worlds.py run.py distribution.py inputs/gztest*.csv |docker exec -i "$c" bash -ec '
  cd "$1"
  export SCRATCH=$(mktemp -d /dev/shm/move-XXXXXX)
  echo "$SCRATCH" >temp.path
  tar xf -
  source /opt/ros/jazzy/setup.bash
  export TMPDIR="$SCRATCH" ROS_LOG_DIR="$SCRATCH/logs"
  cmake -S . -B build -DCMAKE_BUILD_TYPE=Release >cfg.txt
  cmake --build build -j2
  python3 -u run.py gztest all
' -- "$d"
docker exec "$c" bash -ec 'cd "$1";tar cf - results/gztest*.csv' -- "$d"|tar xf -
docker exec "$c" bash -ec 'cd "$1";tar cf - --exclude="*.raw" -C "$(cat temp.path)" profiles/gztest' -- "$d"|tar xf - -C build/cache
tar czf gztest_profiles.tar.gz -C build/cache profiles/gztest
