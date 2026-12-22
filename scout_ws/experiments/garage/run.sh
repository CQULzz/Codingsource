#!/bin/bash
# One headless, locally isolated AEDE session. No ROS daemon or global build.
set -eo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
cd "$here/../.."
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=79 PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
export ROS_LOG_DIR="$here/.build/roslogs" ROS_HOME="$here/.build/ros"
export CUPY_CACHE_DIR="$here/.build/cupy_cache" CUDA_CACHE_PATH="$here/.build/cuda_cache"
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
if [[ -n ${ROS_DISCOVERY_SERVER:-} || -n ${CYCLONEDDS_URI:-} ]]; then
  echo "Use a clean local DDS environment" >&2
  exit 2
fi
source /opt/ros/humble/setup.bash
source install/setup.bash
mkdir -p "$ROS_LOG_DIR" "$ROS_HOME"
mode=${1:?use sample, probe, navigation, exploration or manual}
spawn=${2:?use slope, flat or upper}
shift 2
name=${GARAGE_RUN_NAME:-${mode}_${spawn}_$(date +%Y%m%d_%H%M%S)}
[[ $name =~ ^[a-zA-Z0-9_]+$ ]] || exit 2
record="$PWD/evidence/garage/$name"
if [[ -e $record ]]; then echo "Choose a new GARAGE_RUN_NAME, $record exists" >&2; exit 2; fi
echo "GARAGE_OUTPUT $record"
for arg in "$@"; do
  [[ $arg != mode:=* && $arg != sim_record_dir:=* && $arg != spawn:=* ]] || exit 2
done
if [[ ! -r $here/.build/libgarage_aede.so ]]; then
    echo "Build the Garage plugin first with $here/build.sh" >&2
    exit 2
fi
ros2 launch "$here/garage.launch.py" mode:="$mode" spawn:="$spawn" sim_record_dir:="$record" "$@" |& tee "$here/.build/$name.log"
grep -E 'SCOUT_|GARAGE_DONE|finished cleanly|127\.0\.0\.1|terrain_profile|GPU init|process has died|Traceback' "$here/.build/$name.log" > "$record/server.log"
grep -q '^GARAGE_DONE ' "$record/finish.log"

if [[ $mode == navigation || $mode == exploration ]]; then
    python3 -B "$here/collect_timing.py" "$record" "$here/.build/$name.log"
fi
