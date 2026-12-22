#!/usr/bin/env bash
# Run only from a clean shell. Offline operations never create a ROS context.
set -eo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
cd "$here/../../.."
if [[ -n ${ROS_DISCOVERY_SERVER:-} || -n ${CYCLONEDDS_URI:-} || -n ${ROS_DOMAIN_ID:-} || -n ${SCOUT_GAZEBO_SESSION:-} ]]; then
    echo 'Use a clean environment' >&2
    exit 2
fi
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1
export ROS_DOMAIN_ID=79 ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export ROS_LOG_DIR="$here/.build/roslogs" ROS_HOME="$here/.build/ros"
export CUPY_CACHE_DIR="$here/.build/cupy_cache" CUDA_CACHE_PATH="$here/.build/cuda_cache"
source /opt/ros/humble/setup.bash
source install/setup.bash
export PYTHONPATH="$here/.build/active:$PYTHONPATH"
case "${1:-inspect}" in
  inspect|seal|close|execute) exec /usr/bin/python3 -B "$here/study.py" "${1:-inspect}" ;;
  audit) exec /usr/bin/python3 -B "$here/assess.py" ;;
  *) exit 2 ;;
esac
