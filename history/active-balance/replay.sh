#!/bin/bash
# Rebuild in a separate directory. Preserve the recorded experiment.
set -euo pipefail
cd "$(dirname "$0")"
dest=$(mktemp -d "$PWD/replay-XXXXXXXX")
echo "Working directory: $dest"
mkdir -p "$dest"/{results,inputs,avr}
cp -r *.py *.cpp *.h src gazebo fast tests report reference Dockerfile .dockerignore CMakeLists.txt build_fast.sh "$dest/"
cp inputs/{restart_deploy,gazebo_restart_deploy}.csv "$dest/inputs/"
cp results/{core.sha256,avr_*.json,uno.txt} "$dest/results/"
cp avr/{*.cpp,*.py,*.sh,*.cjs} "$dest/avr/"
cd "$dest"
sha256sum -c results/core.sha256
python3 prepare.py
bash build_fast.sh
export OMP_NUM_THREADS=${OMP_NUM_THREADS:-3}
for g in new fast; do
    for mode in fit lite float hybrid fixed; do python3 -u run.py "$g" "$mode"; done
done
python3 run.py new prior
python3 run.py new cold

# Pass the sources over standard input so rootless Docker needs no writable mount.
if [[ -n "${GZ_CONTAINER:-}" ]]; then
    invoke=(docker exec -i "$GZ_CONTAINER")
else
    docker image inspect tw-balance:jazzy-harmonic >/dev/null 2>&1 || docker build -t tw-balance:jazzy-harmonic .
    invoke=(docker run --rm -i tw-balance:jazzy-harmonic)
fi
tar cf - CMakeLists.txt distribution.py diagnose.py gazebo inputs/gazebo_*.csv src qualify.cpp worlds.py run.py |
"${invoke[@]}" bash -ec '
    d=$(mktemp -d)
    trap "rm -rf -- \"$d\"" EXIT
    cd "$d"
    tar xf -
    source /opt/ros/jazzy/setup.bash
    cmake -S . -B build -DCMAKE_BUILD_TYPE=Release >&2
    cmake --build build -j2 >&2
    for stage in fit float lite; do python3 -u run.py gazebo "$stage" >&2;done
    python3 diagnose.py >&2
    tar cf - results/gazebo_*.csv results/robot32.csv profiles/gazebo work/gazebo/*.trace
' | tar xf -
python3 avr/prepare.py
python3 export.py gazebo 0
bash tests/run.sh
python3 analysis.py
python3 report.py
echo "Physics rerun finished in $dest. Timing figures are retained until the separate AVR replay is run."
