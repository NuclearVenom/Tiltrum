#!/bin/bash
# Remove only the two temporary directories created by gaz.sh for this study.
set -euo pipefail
c=${GZ_CONTAINER:-tw-payload-lab}
readarray -t paths <build/docker-paths
docker exec "$c" python3 -c 'from pathlib import Path
import sys,shutil
for name,parent in zip(sys.argv[1:],["/tmp","/dev/shm"]):
    d=Path(name)
    assert d.parent==Path(parent) and d.name.startswith("rover-") and len(d.name)==12
    shutil.rmtree(d)' "${paths[@]}"
