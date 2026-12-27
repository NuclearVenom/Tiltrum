#!/bin/bash
set -euo pipefail
python3 edges.py
a=build/edges
if [[ "$1" = fast ]];then
  cp -r src Mission.h "$a/"
  cp results/test_edges.csv "$a/"
  mkdir -p "$a"/{inputs,build,results}
  cp "$a"/test_motion.csv "$a/inputs/"
  ln -sfn "$(realpath build/cache)" "$a/build/cache"
  (cd "$a"
   g++ -O3 -std=c++17 -fopenmp -ffp-contract=off mobile.cpp -o build/edge
   for mode in mapped varied varied_mapped;do
     EDGE_MODE="$mode" build/edge test
   done)
  cp "$a"/results/test*.csv results/
else
  readarray -t paths <build/docker-paths
  c=${GZ_CONTAINER:-tw-payload-lab}
  tar cf - Mission.h src gazebo build/edges/{worlds.py,controller.cpp,gztest_motion.csv} results/gztest_edges.csv |docker exec -i "$c" bash -ec '
    cd "$1"
    source /opt/ros/jazzy/setup.bash
    tar xf -
    cp results/gztest_edges.csv .
    cp build/edges/worlds.py .
    cp build/edges/controller.cpp gazebo/
    cp build/edges/gztest_motion.csv inputs/
    export TMPDIR="$1" ROS_LOG_DIR="$1/logs"
    touch Mission.h
    cmake --build build -j2
    sha256sum src/Motion.h Mission.h gztest_edges.csv gazebo/controller.cpp worlds.py >results/gzedges.sha256
    for mode in mapped varied varied_mapped;do
        export SCRATCH="$1/new-$mode" EDGE_MODE="$mode"
        mkdir -p "$SCRATCH";ln -sfn ../profiles "$SCRATCH/profiles"
        python3 -u gzmove.py
        mv results/gztest_motion.csv results/gztest_"$mode".csv
        mv results/gztest_pose.csv results/gztest_"$mode"_pose.csv
    done
  ' -- "${paths[1]}"
  docker exec "$c" bash -ec 'cd "$1";tar cf - results' -- "${paths[1]}"|tar xf -
fi
