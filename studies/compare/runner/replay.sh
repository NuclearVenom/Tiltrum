#!/bin/bash
# Run in a clean copy. GZ_CONTAINER must name a running Jazzy/Harmonic container.
set -euo pipefail
cd "$(dirname "$0")"
sha256sum -c results/frozen.sha256
python3 generate.py dev reduced gazebo
sha256sum -c results/inputs.sha256
bash build.sh
export SCRATCH=$(mktemp -d)
trap 'rm -rf "$SCRATCH"' EXIT
OMP_NUM_THREADS=4 python3 -u run.py reduced all
tar czf reduced_profiles.tar.gz -C "$SCRATCH" profiles/reduced
export GZ_DIR=/tmp/twstudy-$$
bash gz.sh
python3 analyze.py
bash tests/test.sh
python3 extra.py
