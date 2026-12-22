#!/usr/bin/env bash
set -eo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
cd "$here/../../.."
study="$PWD/evidence/exploration/frontier_study"
build="$study/build_frozen"
scripts="$build/src/scout_exploration/test"
export ROS_DOMAIN_ID=77 ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 NUMEXPR_NUM_THREADS=1
export PYTHONDONTWRITEBYTECODE=1 ROS_HOME=/tmp/scout77dev/ros ROS_LOG_DIR=/tmp/scout77dev/ros/log
source /opt/ros/humble/setup.bash
source "$build/install/local_setup.bash"
exec /usr/bin/python3 -B "$here/trial.py" "$@"
