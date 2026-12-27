#!/bin/bash
# Paired evaluation. All plant and feedback settings identical across versions.
set -euo pipefail
v=$1
c=${GZ_CONTAINER:-tw-payload-lab}
mkdir -p build results
python3 stress.py
if [ "$v" = old ]; then
  d=$(docker exec "$c" mktemp -d /tmp/rover-XXXXXX)
  s=$(docker exec "$c" mktemp -d /dev/shm/rover-XXXXXX)
  printf '%s\n%s\n' "$d" "$s" > build/docker-paths
else
  readarray -t paths <build/docker-paths
  d=${paths[0]};s=${paths[1]}
fi
tar cf - src gazebo CMakeLists.txt Mission.h Original.h qualify.cpp rate.cpp worlds.py run.py distribution.py gzmove.py inputs/gztest*.csv build/stress/Mission.h build/stress/inputs/gztest_motion.csv |docker exec -i "$c" bash -ec '
  cd "$2"
  export TMPDIR=$2 ROS_LOG_DIR="$2/logs" SCRATCH="$2"
  tar xf -
  if [[ "$3" = old ]];then cp Original.h src/Motion.h;fi
  source /opt/ros/jazzy/setup.bash
  mkdir -p results
  cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DCMAKE_RUNTIME_OUTPUT_DIRECTORY="$1" >cfg.txt
  for what in restart qualify rate; do ln -sf "$1/$what" build/$what;done
  touch Mission.h src/Motion.h
  cmake --build build -j2
  if [[ "$3" = old ]];then python3 -u run.py gztest all;fi
  for phase in motion stress;do
    if [[ "$phase" = stress ]]; then
      cp build/stress/inputs/gztest_motion.csv inputs/
      cp build/stress/Mission.h .
      cmake --build build -j2
    fi
    export SCRATCH="$2/$3-$phase"
    mkdir -p "$SCRATCH";ln -sfn ../profiles "$SCRATCH/profiles"
    sha256sum src/Motion.h Mission.h inputs/gztest_motion.csv >results/"$3"-"$phase".sha256
    python3 -u gzmove.py
    mv results/gztest_motion.csv "results/gztest_${3}_${phase}.csv"
    mv results/gztest_pose.csv "results/gztest_${3}_${phase}_pose.csv"
  done
' -- "$d" "$s" "$v"
docker exec "$c" bash -ec 'cd "$1";tar cf - results' -- "$s" |tar xf -
docker exec "$c" bash -ec 'cd "$1";tar czf - --exclude="*.raw" profiles/gztest' -- "$s" >gztest_profiles.tar.gz
