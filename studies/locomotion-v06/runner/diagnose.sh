#!/bin/bash
# Exploratory diagnostic only, after primary scores. Does not replace any result.
set -euo pipefail
p=build/high-load
mkdir -p "$p"/{results,inputs,build}
cp -r src mobile.cpp Mission.h fast "$p/"
ln -sfn "$(realpath build/cache)" "$p/build/cache"
awk -F, 'NR==1||int($1/60)==138' inputs/test_motion.csv >"$p"/inputs/test_motion.csv
for mode in noTrim noPulse neither;do
 cp src/Motion.h "$p/src/"
 if [[ "$mode" != noPulse ]];then sed -i 's/help+=correction;/help+=0.f;/' "$p/src/Motion.h";fi
 if [[ "$mode" != noTrim ]];then sed -i 's/help+=.027f\*dir;/help+=0.f;/' "$p/src/Motion.h";fi
 (cd "$p";g++ -std=c++17 -ffp-contract=off -O3 -fopenmp mobile.cpp -o build/diagnose
 build/diagnose test)
 cp "$p/results/test_motion.csv" "results/case138_${mode}.csv"
done
python3 - <<'PY'
import csv
out=open('results/high_case.csv','w'); w=csv.writer(out)
w.writerow(['version','all_passes','all_stops','high_passes','high_stops'])
for mode in ['test_old_motion','test_new_motion','case138_noTrim','case138_noPulse','case138_neither']:
    rows=[r for r in csv.DictReader(open('results/'+mode+'.csv')) if int(r['id'])//60==138]
    assert len(rows)==60
    high=rows[24:36]
    w.writerow([mode]+[v for panel in [rows,high] for v in [sum(int(r['success']) for r in panel),sum(r['completed']=='0' for r in panel)]])
out.close()
PY
cat results/high_case.csv
