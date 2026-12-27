#!/bin/bash
set -eo pipefail
source /opt/ros/jazzy/setup.bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j2
python3 -u gazebo_run.py
python3 -u gazebo_extra.py
