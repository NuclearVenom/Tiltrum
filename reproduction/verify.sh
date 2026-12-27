#!/usr/bin/env bash
# Check the supplement in a temporary workspace. No firmware is flashed.
set -euo pipefail
cd "$(dirname "$0")"
root=$PWD
export PYTHONDONTWRITEBYTECODE=1
scratch=$(mktemp -d)
trap 'rm -rf "$scratch"' EXIT
export MPLCONFIGDIR="$scratch/plots"
sha256sum -c --quiet SHA256SUMS
(cd Replays && sha256sum -c --quiet SHA256SUMS)
cp -R Article "$scratch/"
tar -xJf Replays/mobility-study.tar.xz -C "$scratch"
unzip -q Replays/two-wheel-comparison.zip -d "$scratch"
tar -xJf Replays/weak-drive-study.tar.xz -C "$scratch"
echo "Checking archived stationary tables and all controller families"
(
    cd "$scratch/compare"
    sha256sum -c --quiet results/frozen.sha256 results/inputs.sha256
    python3 analyze.py > "$scratch/stationary.log"
    python3 extra.py >> "$scratch/stationary.log"
    for panel in reduced gazebo; do
        for k in summary differences; do
            cmp "results/${panel}_${k}.csv" "$root/Article/evidence/compare/${panel}_${k}.csv"
        done
        for k in designs single_deploy four_deploy; do
            cmp "results/${panel}_${k}.csv" "$root/Article/data/${panel}_${k}.csv"
        done
    done
)
echo "Checking guarded commissioning"
(
    cd "$scratch/safety"
    sha256sum -c --quiet SHA256SUMS
    python3 analyze.py > "$scratch/guard.log"
    for k in summary paired; do
        cmp "results/$k.csv" "$root/Article/evidence/weak-drive/$k.csv"
    done
)
echo "Checking motion outcomes and safety guards"
(
    cd "$scratch/mobility-study"
    bash verify.sh
    cmp results/paired.csv "$root/Article/evidence/locomotion-v06/paired.csv"
    for panel in test gztest; do
        for k in single_qualification old_motion new_motion; do
            cmp "results/${panel}_${k}.csv" "$root/Article/data/${panel}_${k}.csv"
        done
    done
)
(
    cd "$scratch/Article"
    python3 reanalyse.py
    python3 check.py ../mobility-study
    python3 plots.py ../mobility-study
    for f in *.csv; do cmp "$f" "$root/Article/$f"; done
    echo 'All analysis CSV files match the archived results.'
)
if [[ ${1:-} == '--fields' ]]; then
    mkdir "$scratch/active"
    tar -xzf Replays/field-inputs.tar.gz -C "$scratch/active"
    python3 Replays/profile_test.py "$scratch/active" "$scratch/generated"
    python3 Replays/fields.py "$scratch/active" "$scratch/generated"
    for k in personal nominal pooled length_only height_only; do
        cmp "Article/data/${k}_deploy.csv" "$scratch/generated/${k}_deploy.csv"
    done
    cmp Article/data/fields.csv "$scratch/generated/fields.csv"
    echo 'Retrospective field substitutions reproduced.'
fi
echo 'Checks passed.'
