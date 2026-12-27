#!/bin/sh
set -eu
mkdir -p results
g++ -std=c++17 -fopenmp -Wall -Wextra -O2 checks.cpp -o checks
./checks >results/checks.txt
python3 -u evaluate.py >results/run.txt
python3 -u endurance.py >results/endurance.log
python3 -u convergence.py >results/convergence.log
python3 validate.py >results/validation.txt
python3 replay.py
python3 figures.py
cat results/run.txt results/validation.txt
