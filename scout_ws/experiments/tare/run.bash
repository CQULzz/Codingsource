#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/../.."
label="${1:-real15}"
if [[ ! "$label" =~ ^[a-zA-Z0-9_-]+$ ]]; then echo "invalid label" >&2; exit 2; fi
out="$PWD/evidence/tare/$label"
mkdir -p "$PWD/evidence/tare"
exec 9>"$PWD/evidence/tare/.domain81.lock"
flock -n 9 || { echo "another TARE replay is running" >&2; exit 1; }
mkdir "$out"
mkdir "$out"/{home,log,tmp}
export HOME="$out/home" ROS_HOME="$out/home" ROS_LOG_DIR="$out/log" TMPDIR="$out/tmp"
export XDG_CACHE_HOME="$out/home" PYTHONDONTWRITEBYTECODE=1
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 NUMEXPR_NUM_THREADS=1
export ROS_DOMAIN_ID=81 ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
unset ROS_DISCOVERY_SERVER ROS_STATIC_PEERS CYCLONEDDS_URI
ulimit -c 0
source /opt/ros/humble/setup.bash
export PYTHONPATH="$PWD/src/scout_perception:$PYTHONPATH"
exec nice -n 15 /usr/bin/python3 -B experiments/tare/replay.py "$out" "${@:2}"
