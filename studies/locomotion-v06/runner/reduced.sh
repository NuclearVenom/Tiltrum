#!/bin/bash
set -euo pipefail
v=$1
mkdir -p build results
if [ "$v" = old ]; then
  bash calibrate.sh test
fi
python3 stress.py
run(){
  dir="build/run-$v-$1"
  mkdir -p "$dir"
  cp -r "$2"/{mobile.cpp,Mission.h,fast,src} "$dir/"
  if [[ "$v" == old ]];then cp Original.h "$dir/src/Motion.h";fi
  ln -sfn "$(realpath "$2"/inputs)" "$dir/inputs"
  mkdir -p "$dir"/{build,results}
  ln -sfn "$(realpath build/cache)" "$dir/build/cache"
  (cd "$dir";g++ -std=c++17 -ffp-contract=off -O3 -fopenmp mobile.cpp -o build/mobile
    sha256sum src/Motion.h Mission.h inputs/test_motion.csv >../../results/"$v"-"$1"-fast.sha256
    build/mobile test 0)
  cp "$dir/results/test_motion.csv" results/"test_${v}_$1.csv"
  wc -l results/"test_${v}_$1.csv"
}
run motion .
run stress build/stress
