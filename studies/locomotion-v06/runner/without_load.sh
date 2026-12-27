#!/bin/bash
# Exploratory ablation of only the new dynamic trim signal on sliding payloads.
set -euo pipefail
p=build/without
mkdir -p "$p"/{inputs,results,build}
cp -r src fast mobile.cpp Mission.h "$p/"
sed -i 's/help+=correction;/help+=0.f; \/\/ Disable only the extra tilt term./' "$p/src/Motion.h"
grep -q 'Disable only the extra tilt term' "$p/src/Motion.h"
for g in test gztest;do awk -F, 'NR==1||$1%60>=48' inputs/${g}_motion.csv >"$p"/inputs/${g}_motion.csv;done
if [[ "$1" == fast ]];then
 ln -sfn "$(realpath build/cache)" "$p/build/cache"
 (cd "$p";g++ -O3 -std=c++17 -ffp-contract=off -fopenmp mobile.cpp -o build/mobile;build/mobile test)
 cp "$p/results/test_motion.csv" results/test_without.csv
else
 readarray -t paths <build/docker-paths
 c=${GZ_CONTAINER:-tw-payload-lab}
 (cd "$p";tar cf - src inputs/gztest_motion.csv Mission.h) |docker exec -i "$c" bash -ec 'cd "$1"; tar xf -' -- "${paths[1]}"
 tar cf - worlds.py gazebo |docker exec -i "$c" bash -ec '
   cd "$1"; tar xf -
   source /opt/ros/jazzy/setup.bash
   export TMPDIR="$1" ROS_LOG_DIR="$1/logs" SCRATCH="$1/without"
   touch Mission.h gazebo/controller.cpp src/Motion.h
   cmake --build build -j2
   mkdir -p "$SCRATCH";ln -sfn ../profiles "$SCRATCH/profiles"
   sha256sum src/Motion.h Mission.h gazebo/controller.cpp worlds.py >results/without.sha256
   python3 -u gzmove.py
   mv results/gztest_motion.csv results/gztest_without.csv
   mv results/gztest_pose.csv results/gztest_without_pose.csv
 ' -- "${paths[1]}"
 docker exec "$c" bash -ec 'cd "$1";tar cf - results' -- "${paths[1]}"|tar xf -
fi
