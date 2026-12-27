#!/bin/bash
# Optional development runs. Outputs can be compared to the archived screens.
set -euo pipefail
mkdir -p build
for n in pilot refine geometry;do
    g++ -std=c++17 -O3 -ffp-contract=off -fopenmp fast/$n.cpp -o build/$n
    build/$n >build/$n.csv
    cmp build/$n.csv results/$n.csv
done
