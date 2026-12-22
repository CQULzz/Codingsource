#!/usr/bin/env bash
# Run once per policy against one independently built, archived source snapshot.
set -eo pipefail
study="$(cd "$(dirname "$0")" && pwd)"
: "${SCOUT_FROZEN_PREFIX:=/tmp/scout77dev/study39}"
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=77 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1
export SCOUT_CACHE_DIR=/tmp/scout77dev/mapper_cache ROS_HOME=/tmp/scout77dev/ros ROS_LOG_DIR=/tmp/scout77dev/ros/log
source /opt/ros/humble/setup.bash
source "$SCOUT_FROZEN_PREFIX/install/setup.bash"
export SCOUT_FROZEN_PREFIX
cd "$SCOUT_FROZEN_PREFIX"
sha256sum --check --quiet "$study/sources.sha256"
exec /usr/bin/python3 -B "$study/run.py" "$@"
