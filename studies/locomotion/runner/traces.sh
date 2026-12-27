#!/bin/bash
set -euo pipefail
# Record additional payloads without changing either the scoring or study CSV.
sed -e 's/if(trace==id\/60 \&\& id%60<12)/if(trace==id\/60)/' -e 's@"results/"+g+"_motion.csv"@"build/traced_check.csv"@' mobile.cpp >build/trace.cpp
g++ -I. -std=c++17 -O3 -fopenmp -ffp-contract=off build/trace.cpp -o build/trace
build/trace test 0 1
head -61 results/test_motion.csv |cmp - build/traced_check.csv
echo 'id,time,x,y,yaw,rx,ry,rh,speed,rate' >results/test_pose.csv
for j in {0..59};do cat "build/trail$j.csv">>results/test_pose.csv;done
for f in tests/replays/*.raw.gz;do gzip -dc "$f"|cmp - "build/$(basename "$f" .gz)";done
