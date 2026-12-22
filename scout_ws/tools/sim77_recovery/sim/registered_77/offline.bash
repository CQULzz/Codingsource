#!/usr/bin/env bash
# Read-only. No ROS context, device, launch or new experiment directory.
set -eo pipefail
cd "$(dirname "$0")/../../.."
study="${2:-$PWD/evidence/exploration/tunnel120_study}"
build="$study/build_frozen"
export PYTHONDONTWRITEBYTECODE=1 OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=77 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
source /opt/ros/humble/setup.bash
if [[ "$1" = installed ]]; then
   test -f "$study/checked.json" && test -f "$study/tare_indoor.json" || { echo 'Missing approved installation or adapter manifest' >&2; exit 2; }
   source "$build/install/local_setup.bash"
fi
exec /usr/bin/python3 -B "$PWD/evidence/sim/registered_77/offline.py" "$1" "$study"
