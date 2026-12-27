#!/bin/bash
set -euo pipefail
mkdir -p build results
g++ -O1 -g -std=c++11 -fsanitize=undefined -fno-sanitize-recover=all tests/guards.cpp -o build/guards
build/guards |tee results/guards.txt
