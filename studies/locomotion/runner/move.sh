#!/bin/bash
set -euo pipefail
mkdir -p build results
g++ -std=c++17 -O3 -fopenmp -ffp-contract=off mobile.cpp -o build/mobile
for group in dev test; do
  build/mobile "$group" 0
  echo 'id,time,x,y,yaw,rx,ry,rh,speed,rate' >"results/${group}_pose.csv"
  for j in {0..11};do cat "build/trail$j.csv">>"results/${group}_pose.csv";done
  wc -l results/"${group}"_motion.csv
done
