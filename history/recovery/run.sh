#!/bin/sh
set -eu
mkdir -p results
python3 single_header.py
g++ -std=c++11 -Wall -Wextra -pedantic -Os example.cpp -o example
./example
g++ -std=c++17 -Wall -Wextra -fopenmp -O2 checks.cpp -o checks
./checks >results/checks.txt
python3 -u compare.py >results/runs.log
python3 -u sensitivity.py >results/sensitivity.log
python3 timings.py
python3 checkpoint.py >results/checkpoint.log
python3 validate.py >results/validation.txt
python3 figures.py
cat results/validation.txt
