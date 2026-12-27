#!/bin/bash
# From a fresh extraction, verify, replay the analysis and check host guards.
set -euo pipefail
sha256sum -c --quiet SHA256SUMS
python3 panels.py test gztest
sha256sum -c --quiet results/panels.sha256
python3 stress.py
python3 edges.py
python3 audit.py
python3 compare.py
bash tests/check.sh
sha256sum -c --quiet SHA256SUMS
