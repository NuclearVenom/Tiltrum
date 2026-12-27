#!/bin/bash
# Rebuild numerical tables and artifacts for a complete run.
set -euo pipefail
mkdir -p build
sha256sum -c results/frozen.sha256 >/dev/null
sha256sum -c results/inputs.sha256 >/dev/null
python3 analyze.py
python3 postcheck.py
python3 report.py
python3 package.py
