#!/bin/bash
set -eu
mkdir -p build
for pair in 'tune tune' 'main model'; do
 set -- $pair
 g++ -O3 -std=c++17 -ffp-contract=off -fopenmp fast/$1.cpp -o build/$2
done
g++ -std=c++17 -O3 qualify.cpp -o build/qualify
