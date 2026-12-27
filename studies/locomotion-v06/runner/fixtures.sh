#!/bin/bash
# Rebuild AVR replay records on development design zero only.
set -euo pipefail
mkdir -p build tests/replays results
test -s build/cache/profiles/dev/single/approved/0.bin
sed 's/    route::Score score;/    if(getenv("HINT")\&\&id==11)controller.planSill(.52f,true);\n    route::Score score;/' mobile.cpp >build/fixture.cpp
g++ -I. -O3 -ffp-contract=off -std=c++17 -fopenmp build/fixture.cpp -o build/fixture
HINT=1 build/fixture dev 0 1
gzip -nc build/move11.raw >tests/replays/hint.raw.gz
build/fixture dev 0 1
for id in 2 7 11 30 51 56;do gzip -nc "build/move$id.raw" >"tests/replays/move$id.raw.gz";done
