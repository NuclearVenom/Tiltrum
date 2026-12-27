#!/bin/bash
# Reproduce both models in a new workspace without overwriting the recorded run.
set -euo pipefail
cd "$(dirname "$0")"
dest=$(mktemp -d "$PWD/replay-XXXXXXXX")
echo "Rerun directory is $dest"
cp -r *.py *.h CMakeLists.txt Dockerfile .dockerignore run_fast.sh run_gazebo.sh src gazebo fast report tests "$dest"/
mkdir -p "$dest/avr" "$dest/results"
cp avr/*.py avr/*.sh avr/*.cjs avr/*.cpp "$dest/avr/"
cp results/uno.txt results/avr_*.json "$dest/results/"
cd "$dest"
python3 population.py
bash run_fast.sh
docker image inspect tw-balance:jazzy-harmonic >/dev/null 2>&1 || docker build -t tw-balance:jazzy-harmonic .
docker run --rm -v "$PWD:/sim" -w /sim tw-balance:jazzy-harmonic bash run_gazebo.sh
python3 avr/prepare.py cal fixed hybrid adaptive
python3 export.py gazebo 0
g++ -std=c++17 -O2 tests/checks.cpp -o build/checks
build/checks | tee results/checks.txt
python3 analysis.py
python3 report.py
echo "Rebuilt score tables and report. This command retained original AVR timings. See METHODS.md to remeasure."
