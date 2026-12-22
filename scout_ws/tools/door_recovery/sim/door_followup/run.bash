#!/usr/bin/env bash
set -eo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
cd "$here/../../.."
export ROS_DOMAIN_ID=77 ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1
export SCOUT_CACHE_DIR=/tmp/scout77dev/mapper_cache ROS_HOME=/tmp/scout77dev/ros ROS_LOG_DIR=/tmp/scout77dev/ros/log
source /opt/ros/humble/setup.bash
source "$here/frozen/install/local_setup.bash"
if [[ "${1:-}" == "--preflight" ]]; then exec /usr/bin/python3 -B "$here/preflight.py"; fi
exec /usr/bin/python3 -B "$here/run.py" "$@"
