#!/bin/bash
set -eo pipefail
cd "$(dirname "$0")"
source setup.bash
bash configure.sh > logs/configure.log 2>&1 || { tail -50 logs/configure.log; exit 1; }
nice -n 10 ninja -C build/classic -k 5 -j "${SCOUT_BUILD_JOBS:-4}" gzserver libgazebo_client
cmake --install build/classic > logs/install.log 2>&1 || { tail -45 logs/install.log; exit 1; }
bash finalize.sh
