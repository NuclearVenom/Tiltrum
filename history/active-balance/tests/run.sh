#!/bin/bash
set -euo pipefail
cd "$(dirname "$0")/.."
mkdir -p build
python3 - <<'PY'
from pathlib import Path
import gzip
from export import header
path=Path('avr/traces/commission_000.gz')
Path('build/session.dat').write_bytes(gzip.decompress(path.read_bytes())[1:])
assert Path('RobotProfile.h').read_text()==header('gazebo',0)
for idx in (5,33,10000):
    try:header('gazebo',idx)
    except ValueError:pass
    else:raise AssertionError('Unapproved or missing profile')
PY
g++ -std=c++17 -O2 -Wall -Wextra -fsanitize=undefined -fno-sanitize-recover=all tests/checks.cpp -o build/checks
build/checks |tee results/checks.txt
