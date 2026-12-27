#!/usr/bin/env bash
set -euo pipefail
mkdir -p build
for target in extract replay;do g++ -std=c++17 -O3 -ffp-contract=off "$target".cpp -o build/"$target";done
if [[ ${1:-} == train ]];then
    build/extract dev >results/dev_observe.csv
    python3 train.py |tee results/training.log
    sha256sum -c --quiet results/frozen.sha256
    g++ -std=c++17 -O3 -ffp-contract=off replay.cpp -o build/replay
fi
for panel in dev test gztest;do
    build/replay "$panel" 2>&1|tee results/"$panel"_verify.log
done
python3 assess.py |tee results/analysis.log
