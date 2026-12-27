#!/bin/bash
set -euo pipefail
mkdir -p build
g++ -std=c++17 -fopenmp -O3 -Wall -Wextra fast/main.cpp -o build/model
g++ -std=c++17 -O2 qualify.cpp -o build/qualify_local
