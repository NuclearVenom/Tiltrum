#!/bin/bash
# Run in an extracted copy with a running Jazzy/Harmonic GZ_CONTAINER.
set -euo pipefail
sha256sum -c results/frozen.sha256 >/dev/null
python3 generate.py dev reduced gazebo
python3 challenges.py dev test
sha256sum -c results/inputs.sha256 >/dev/null
bash reduced.sh
bash gz.sh
bash tests/test.sh reduced fresh weak
python3 analyze.py
python3 postcheck.py
