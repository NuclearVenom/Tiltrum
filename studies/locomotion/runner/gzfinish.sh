#!/bin/bash
set -eu
c="${GZ_CONTAINER:-tw-payload-lab}"
d=$(cat build/gz.path)
test -s results/gztest_pose.csv
test "$(wc -l < results/gztest_motion.csv)" -eq 1201
docker exec "$c" python3 -c 'from pathlib import Path
import shutil,sys
d=Path(sys.argv[1]);s=Path((d/"temp.path").read_text().strip())
assert d.parent==Path("/tmp") and d.name.startswith("move-") and s.parent==Path("/dev/shm") and s.name.startswith("move-")
shutil.rmtree(s);shutil.rmtree(d)' "$d"
