#!/bin/bash
set -eu
python3 validate_tuning.py
sha256sum src/* fast/*.cpp fast/*.h gazebo/* PLAN.md qualify.cpp run.py distribution.py worlds.py population.py generate.py tune.py CMakeLists.txt > results/frozen.sha256
python3 generate.py reduced gazebo
sha256sum inputs/*.csv > results/inputs.sha256
